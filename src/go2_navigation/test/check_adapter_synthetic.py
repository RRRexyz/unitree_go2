#!/usr/bin/env python3
"""Exercise exact-stamp synchronization, correction isolation and timeouts through ROS."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField, LaserScan
from tf2_msgs.msg import TFMessage
import yaml

from check_stage_b_replay import ROOT, transform, matrix_error
from ros2bag_extract.pose_utils import quat_from_matrix


def stamp_ns(message):
    return message.sec * 1000000000 + message.nanosec


def header(message, stamp, frame):
    message.header.stamp.sec = stamp // 1000000000
    message.header.stamp.nanosec = stamp % 1000000000
    message.header.frame_id = frame


def pose_message(matrix, stamp, frame):
    message = Odometry()
    header(message, stamp, frame)
    message.child_frame_id = 'body'
    p, q = matrix[:3, 3], quat_from_matrix(matrix[:3, :3])
    message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z = p
    (message.pose.pose.orientation.x, message.pose.pose.orientation.y,
     message.pose.pose.orientation.z, message.pose.pose.orientation.w) = q
    return message


def planar(x, y, yaw, z=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0., x], [s, c, 0., y], [0., 0., 1., z], [0., 0., 0., 1.]])


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('output_dir', type=Path)
    args = cli.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load((ROOT / 'src/go2_navigation/config/adapter.yaml').read_text())
    params = config['nav_adapter']['ros__parameters']
    params['body_in_imu_translation'] = [0., 0., 0.]
    params['body_in_imu_quaternion_xyzw'] = [0., 0., 0., 1.]
    params['ground']['estimate'] = False
    params['scan']['filter_self'] = False
    params['scan']['min_raw_points'] = 1
    params['scan']['min_observed_bins'] = 1
    config_path = out / 'synthetic.yaml'
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))
    alignment = yaml.safe_load((ROOT / 'data/go2/nav_map/alignment.yaml').read_text())['T_map_nav_map']
    map_nav_map = transform((alignment['translation'], alignment['quaternion_xyzw']))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.setdefault('ROS_DOMAIN_ID', '118')
    os.environ['ROS_LOG_DIR'] = str(out / 'ros')
    rclpy.init(args=[])
    node = rclpy.create_node('stage_b_synthetic_check')
    odom, scans, global_tf, statuses = {}, {}, {}, []

    def tf_callback(message):
        for tf in message.transforms:
            if tf.header.frame_id == 'map_nav' and tf.child_frame_id == 'odom_nav':
                t, q = tf.transform.translation, tf.transform.rotation
                global_tf[stamp_ns(tf.header.stamp)] = transform(((t.x, t.y, t.z), (q.x, q.y, q.z, q.w)))

    def status_callback(message):
        for status in message.status:
            if status.name == 'nav_adapter':
                statuses.append({v.key: v.value for v in status.values})

    subscriptions = [
        node.create_subscription(Odometry, '/odom_nav', lambda m: odom.update({stamp_ns(m.header.stamp): m}), 30),
        node.create_subscription(LaserScan, '/scan', lambda m: scans.update({stamp_ns(m.header.stamp): m}), qos_profile_sensor_data),
        node.create_subscription(TFMessage, '/tf', tf_callback, 50),
        node.create_subscription(DiagnosticArray, '/nav_adapter/status', status_callback, 30),
    ]
    raw_pub = node.create_publisher(Odometry, '/Odometry', 20)
    global_pub = node.create_publisher(Odometry, '/localization', 20)
    gravity_pub = node.create_publisher(Vector3Stamped, '/lio/gravity', 20)
    extrinsic_pub = node.create_publisher(TransformStamped, '/lio/lidar_in_body', 20)
    cloud_pub = node.create_publisher(PointCloud2, '/cloud_registered_body', 20)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    log_path = out / 'adapter.log'
    with log_path.open('w') as log:
        process = subprocess.Popen(['ros2', 'launch', 'go2_navigation', 'nav_adapter.launch.py',
                                    f'adapter_params:={config_path}', 'preview_map:=true'],
                                   cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 15.0
        while not statuses and time.monotonic() < deadline and process.poll() is None:
            spin(0.1)
        assert statuses, 'Adapter did not start'
        while raw_pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            spin(0.1)
        spin(0.5)
        expected = {}
        last_global = None
        for k in range(14):
            stamp = 10000000000 + k * 100000000
            yaw = math.pi - 0.03 + 0.02 * k
            local = planar(-0.1 * k, 0.0, yaw)
            if k < 6:
                correction = planar(10.0 + (1.0 if k >= 3 else 0.0), 5.0, 0.5 if k >= 3 else 0.0)
                global_pose = correction @ local
                global_pose[2, 3] = params['initial_imu_height_m']
                last_global = pose_message(np.linalg.inv(map_nav_map) @ global_pose, stamp, 'map')
                expected[stamp] = correction
            # Repeat old global poses during a deliberate global input timeout.
            global_pub.publish(last_global)
            global_pub.publish(last_global)

            cloud = PointCloud2()
            header(cloud, stamp, 'body')
            cloud.width, cloud.height = 2, 1
            cloud.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                            for i, name in enumerate('xyz')]
            cloud.point_step, cloud.row_step = 12, 24
            cloud.data = np.asarray([[1.0, 0.05, -0.1], [2.0, 0.10, -0.1]], dtype='<f4').tobytes()
            cloud.is_dense = True
            cloud_pub.publish(cloud)

            raw_pub.publish(pose_message(local, stamp, 'camera_init'))
            extrinsic = TransformStamped()
            header(extrinsic, stamp, 'body')
            extrinsic.child_frame_id = 'livox_frame'
            extrinsic.transform.rotation.w = 1.0
            extrinsic_pub.publish(extrinsic)
            gravity = Vector3Stamped()
            header(gravity, stamp, 'camera_init')
            gravity.vector.z = -9.81
            gravity_pub.publish(gravity)
            spin(0.12)
        assert len(odom) == len(scans) == 14, (len(odom), len(scans))
        assert len(global_tf) == 6, len(global_tf)
        errors = [matrix_error(global_tf[stamp], correction) for stamp, correction in expected.items()]
        assert max(error[0] for error in errors) < 0.001 and max(error[1] for error in errors) < 0.01
        twist = odom[11300000000].twist.twist
        assert abs(twist.angular.z - 0.2) < 1e-6 and 0.9 < twist.linear.x < 1.1
        assert any(s['local_ready'] == 'true' and s['global_ready'] == 'false'
                   and s['global_stamp_ns'] == '10500000000' for s in statuses), 'Duplicate global messages refreshed stale TF'
        spin(0.55)
        assert statuses[-1]['local_ready'] == statuses[-1]['scan_ready'] == 'false'
        raw_pub.publish(pose_message(np.eye(4), 10000000000, 'camera_init'))
        spin(0.35)
        assert statuses[-1]['reset_required'] == 'true'
        result = {'passed': True, 'odom_frames': len(odom), 'scan_frames': len(scans),
                  'unique_global_transforms': len(global_tf),
                  'max_global_error_m_deg': [max(err[i] for err in errors) for i in range(2)],
                  'yaw_rate_radps_after_wrap': twist.angular.z,
                  'stale_global_while_local_fresh': True, 'stale_local_and_scan': True, 'backward_time_invalidated': True}
        (out / 'synthetic_result.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2))
    finally:
        # Only signal the launch process; it forwards SIGINT to the two nodes.
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if 'Traceback' in log_path.read_text() or 'process has died' in log_path.read_text():
        raise RuntimeError('Stage B launch did not shut down cleanly')


if __name__ == '__main__':
    main()
