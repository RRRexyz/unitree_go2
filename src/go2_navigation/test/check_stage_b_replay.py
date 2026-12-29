#!/usr/bin/env python3
"""Run the existing localization stack and verify Stage B navigation inputs on a bag."""

import argparse
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped, Vector3Stamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/btc_desc/test'))
import check_relocalization as baseline
from go2_navigation.build_map import horizontal_rotation
from go2_navigation.map_io import read_aligned_grid
from ros2bag_extract.pose_utils import quat_to_matrix, quat_from_matrix


def transform(value):
    position, quaternion = value
    result = np.eye(4)
    result[:3, :3] = quat_to_matrix(quaternion)
    result[:3, 3] = position
    return result


def planar(value):
    yaw = math.atan2(value[1, 0], value[0, 0])
    result = np.eye(4)
    result[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    result[:2, 3] = value[:2, 3]
    return result


def pose_tuple(matrix):
    return tuple(matrix[:3, 3]), tuple(quat_from_matrix(matrix[:3, :3]))


def matrix_error(left, right):
    return baseline.pose_error(pose_tuple(left), pose_tuple(right))


def xyz(message):
    fields = {field.name: field for field in message.fields}
    shape = (message.height, message.width)
    points = np.empty((*shape, 3), dtype=np.float32)
    for index, name in enumerate('xyz'):
        points[..., index] = np.ndarray(shape, dtype=('>' if message.is_bigendian else '<') + 'f4',
                                        buffer=message.data, offset=fields[name].offset,
                                        strides=(message.row_step, message.point_step))
    return points.reshape(-1, 3)


def scan_bins(points, odom_imu, odom_footprint, imu_body, imu_lidar, config):
    """Independently reconstruct the scan from a sampled original body cloud."""
    valid = points[np.isfinite(points).all(axis=1)]
    options = config['scan']
    if options['filter_self']:
        inverse_body = np.linalg.inv(imu_body)
        body = valid @ inverse_body[:3, :3].T + inverse_body[:3, 3]
        valid = valid[~((body >= options['self_min']).all(axis=1) & (body <= options['self_max']).all(axis=1))]
    world = valid @ odom_imu[:3, :3].T + odom_imu[:3, 3]
    ground = config['ground']
    if ground['estimate']:
        sensor = odom_imu[:3, 3]
        relative = world - sensor
        radius = np.linalg.norm(relative[:, :2], axis=1)
        expected = sensor[2] - config['initial_imu_height_m']
        low, high = expected - ground['search_half_height_m'], expected + ground['search_half_height_m']
        candidate = relative[(world[:, 2] >= low) & (world[:, 2] <= high)
                             & (radius >= ground['min_radius_m']) & (radius <= ground['max_radius_m'])]
        count = math.ceil((high - low) / ground['bin_height_m'])
        ids = np.minimum(count - 1, np.floor((candidate[:, 2] + sensor[2] - low) /
                                             ground['bin_height_m']).astype(int))
        histogram = np.bincount(ids, minlength=count)
        peak = np.argmax(np.convolve(histogram, np.ones(3, dtype=int), mode='same'))
        level = low + (peak + 0.5) * ground['bin_height_m'] - sensor[2]
        inliers = candidate[np.abs(candidate[:, 2] - level) <= ground['inlier_height_m']]
        design = np.column_stack((inliers[:, :2], np.ones(len(inliers))))
        plane, *_ = np.linalg.lstsq(design, inliers[:, 2], rcond=None)
        ground_z = sensor[2] + plane[2]
    else:
        ground_z = ground['fixed_z_m']
    footprint_odom = np.linalg.inv(odom_footprint)
    lidar_position = (footprint_odom @ odom_imu @ imu_lidar)[:2, 3]
    xy = (world @ footprint_odom[:3, :3].T + footprint_odom[:3, 3])[:, :2] - lidar_position
    ranges = np.linalg.norm(xy, axis=1)
    height = world[:, 2] - ground_z
    valid = ((ranges >= options['range_min']) & (ranges <= options['range_max'])
             & (height >= options['min_height']) & (height <= options['max_height']))
    angles = np.arctan2(xy[valid, 1], xy[valid, 0])
    angles[angles >= math.pi] -= 2.0 * math.pi
    indices = np.minimum(options['bins'] - 1, np.floor((angles + math.pi) /
                         (2.0 * math.pi / options['bins'])).astype(int))
    expected = np.full(options['bins'], np.inf)
    np.minimum.at(expected, indices, ranges[valid])
    return expected


class Observer(baseline.Observer):
    def __init__(self, config, grid, map_yaml, alignment):
        super().__init__()
        self.config = config
        self.grid = grid
        self.map_yaml = map_yaml
        self.alignment = alignment
        self.raw_odometry = {}
        self.world_cloud = set()
        self.gravity = {}
        self.extrinsic = {}
        self.nav_odom = {}
        self.nav_twist = {}
        self.scans = {}
        self.nav_tf = defaultdict(dict)
        self.parents = defaultdict(set)
        self.statuses = []
        self.sampled_clouds = {}
        self.sample_bucket = None
        self.output_arrivals = defaultdict(list)
        self.bad_scan_metadata = 0
        self.map_received = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.subs.extend([
            self.create_subscription(PointCloud2, '/cloud_registered', self.on_world, 20),
            self.create_subscription(Vector3Stamped, '/lio/gravity', self.on_gravity, 100),
            self.create_subscription(TransformStamped, '/lio/lidar_in_body', self.on_extrinsic, 100),
            self.create_subscription(Odometry, '/odom_nav', self.on_nav_odom, 100),
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data),
            self.create_subscription(TFMessage, '/tf_static', self.on_tf, qos),
            self.create_subscription(DiagnosticArray, '/nav_adapter/status', self.on_adapter_status, 100),
            self.create_subscription(OccupancyGrid, '/map', self.on_map, qos),
        ])

    def on_odom(self, message):
        super().on_odom(message)
        stamp, pose = self.read_pose('raw_odometry', 'camera_init', message)
        self.store('raw_odometry', self.raw_odometry, stamp, pose)

    def on_cloud(self, message):
        super().on_cloud(message)
        stamp = baseline.stamp_ns(message.header.stamp)
        bucket = stamp // 1000000000
        if bucket != self.sample_bucket:
            self.sample_bucket = bucket
            self.sampled_clouds[stamp] = xyz(message)

    def on_world(self, message):
        self.world_cloud.add(baseline.stamp_ns(message.header.stamp))

    def on_gravity(self, message):
        self.gravity[baseline.stamp_ns(message.header.stamp)] = [
            message.vector.x, message.vector.y, message.vector.z]

    def on_extrinsic(self, message):
        stamp = baseline.stamp_ns(message.header.stamp)
        self.extrinsic[stamp] = baseline.pose_value(message.transform.translation, message.transform.rotation)

    def on_nav_odom(self, message):
        stamp, pose = self.read_pose('odom_nav', 'odom_nav', message)
        if message.child_frame_id != 'base_footprint':
            self.invalid['odom_nav_child'] += 1
        self.store('odom_nav', self.nav_odom, stamp, pose)
        twist = message.twist.twist
        self.nav_twist[stamp] = [twist.linear.x, twist.linear.y, twist.angular.z]
        self.output_arrivals['odom_nav'].append((time.monotonic(), stamp))

    def on_scan(self, message):
        stamp = baseline.stamp_ns(message.header.stamp)
        ranges = np.asarray(message.ranges, dtype=np.float32)
        options = self.config['scan']
        increment = 2 * math.pi / options['bins']
        wrong = (message.header.frame_id != 'scan_nav' or len(ranges) != options['bins']
                 or abs(message.angle_min + math.pi) > 1e-5
                 or abs(message.angle_increment - increment) > 1e-7
                 or abs(message.angle_max - (-math.pi + (options['bins'] - 1) * increment)) > 1e-5
                 or message.time_increment != 0.0 or message.scan_time <= 0
                 or np.isnan(ranges).any() or np.isneginf(ranges).any()
                 or (ranges[np.isfinite(ranges)] < message.range_min - 1e-5).any()
                 or (ranges[np.isfinite(ranges)] > message.range_max + 1e-5).any())
        self.bad_scan_metadata += int(wrong)
        self.scans[stamp] = ranges
        self.output_arrivals['scan'].append((time.monotonic(), stamp))

    def on_tf(self, message):
        super().on_tf(message)
        for tf in message.transforms:
            parent, child = tf.header.frame_id, tf.child_frame_id
            self.parents[child].add(parent)
            if (parent, child) in [('map_nav', 'map'), ('body', 'base_link'),
                                   ('map_nav', 'odom_nav'), ('odom_nav', 'base_footprint'),
                                   ('base_footprint', 'scan_nav')]:
                stamp = baseline.stamp_ns(tf.header.stamp)
                pose = baseline.pose_value(tf.transform.translation, tf.transform.rotation)
                self.store(f'{parent}->{child}', self.nav_tf[(parent, child)], stamp, pose)

    def on_adapter_status(self, message):
        for status in message.status:
            if status.name == 'nav_adapter':
                self.statuses.append({'observer_s': time.monotonic() - self.started,
                                      'message': status.message, **{v.key: v.value for v in status.values}})

    def on_map(self, message):
        received = np.asarray(message.data, dtype=np.int8).reshape(message.info.height, message.info.width)
        self.map_received = {
            'frame': message.header.frame_id, 'width': message.info.width, 'height': message.info.height,
            'resolution': message.info.resolution, 'origin': [message.info.origin.position.x, message.info.origin.position.y],
            'counts': {str(v): int((received == v).sum()) for v in (-1, 0, 100)},
            'exact_grid_match': bool(np.array_equal(received, self.grid)),
        }

    def verify(self, output):
        issues = []
        errors = defaultdict(list)
        if not self.nav_odom or not self.scans or not self.localization:
            raise RuntimeError('Missing navigation odometry, scans or global localization')
        first = min(self.nav_odom)
        first_raw = transform(self.raw_odometry[first])
        up = -np.asarray(self.gravity[first])
        up /= np.linalg.norm(up)
        rotation = horizontal_rotation(up, [1., 0., 0.])
        imu_body = transform((self.config['body_in_imu_translation'],
                              self.config['body_in_imu_quaternion_xyzw']))
        odom_camera = np.eye(4)
        odom_camera[:3, :3] = rotation
        odom_camera[:2, 3] = -(rotation @ (first_raw @ imu_body)[:3, 3])[:2]
        odom_camera[2, 3] = self.config['initial_imu_height_m'] - (rotation @ first_raw[:3, 3])[2]
        map_transform = self.alignment['T_map_nav_map']
        map_nav_map = transform((map_transform['translation'], map_transform['quaternion_xyzw']))
        static = self.nav_tf[('map_nav', 'map')]
        if not static:
            issues.append('Missing static map_nav -> map')
        else:
            errors['map_alignment'].append(matrix_error(transform(next(iter(static.values()))), map_nav_map))

        local_tf = self.nav_tf[('odom_nav', 'base_footprint')]
        global_tf = self.nav_tf[('map_nav', 'odom_nav')]
        scan_tf = self.nav_tf[('base_footprint', 'scan_nav')]
        coverage = Counter()
        for stamp, pose in self.nav_odom.items():
            if stamp not in self.raw_odometry or stamp not in self.gravity or stamp not in local_tf:
                coverage['local_missing_input'] += 1
                continue
            expected = planar(odom_camera @ transform(self.raw_odometry[stamp]) @ imu_body)
            errors['local_projection'].append(matrix_error(transform(pose), expected))
            errors['local_tf'].append(matrix_error(transform(pose), transform(local_tf[stamp])))
        for stamp, correction in global_tf.items():
            if stamp not in self.localization or stamp not in self.nav_odom:
                coverage['global_missing_input'] += 1
                continue
            expected = planar(map_nav_map @ transform(self.localization[stamp]) @ imu_body)
            actual = transform(correction) @ transform(self.nav_odom[stamp])
            errors['global_composition'].append(matrix_error(actual, expected))
        samples_checked = 0
        sample_range_errors = []
        sample_bin_mismatches = 0
        for stamp, ranges in self.scans.items():
            if not (stamp in scan_tf and stamp in self.cloud and stamp in self.extrinsic and stamp in self.nav_odom):
                coverage['scan_missing_input'] += 1
                continue
            raw = odom_camera @ transform(self.raw_odometry[stamp])
            footprint = transform(self.nav_odom[stamp])
            lidar = transform(self.extrinsic[stamp])
            expected = np.eye(4)
            expected[:2, 3] = (np.linalg.inv(footprint) @ raw @ lidar)[:2, 3]
            errors['scan_origin'].append(matrix_error(transform(scan_tf[stamp]), expected))
            if stamp in self.sampled_clouds:
                expected_ranges = scan_bins(self.sampled_clouds[stamp], raw, footprint, imu_body, lidar, self.config)
                finite = np.isfinite(ranges) & np.isfinite(expected_ranges)
                sample_bin_mismatches += int((np.isfinite(ranges) != np.isfinite(expected_ranges)).sum())
                if finite.any():
                    sample_range_errors.append(float(np.max(np.abs(ranges[finite] - expected_ranges[finite]))))
                samples_checked += 1
        max_errors = {name: [max(x[0] for x in values), max(x[1] for x in values)]
                      for name, values in errors.items() if values}
        for name in ('map_alignment', 'local_projection', 'local_tf', 'global_composition', 'scan_origin'):
            if name not in max_errors or baseline.exceeds_tolerance(max_errors[name]):
                issues.append(f'Invalid transform comparison: {name}')
        if coverage or self.bad_scan_metadata or len(self.scans) != len(scan_tf) or len(self.nav_odom) != len(local_tf):
            issues.append('Navigation input, TF or scan metadata mismatch')
        if samples_checked < 10 or sample_bin_mismatches or (sample_range_errors and max(sample_range_errors) > 0.001):
            issues.append('Sampled LaserScan nearest-ray reconstruction mismatch')
        if any(len(parents) != 1 for parents in self.parents.values()):
            issues.append('A TF child has multiple parent frames')
        if not self.map_received or not self.map_received['exact_grid_match'] or self.map_received['frame'] != 'map_nav':
            issues.append('Preview map grid does not match the verified map file')

        ready = [status for status in self.statuses if status.get('ready_for_replay') == 'true']
        navigation_ready = [status for status in self.statuses if status.get('navigation_ready') == 'true']
        if not ready or navigation_ready or (self.statuses and self.statuses[-1].get('ready_for_replay') != 'false'):
            issues.append('Unexpected replay readiness, calibration or input timeout status')
        if not any(np.linalg.norm(twist) > 0.01 for twist in self.nav_twist.values()):
            issues.append('No derived local motion velocities observed')
        raw_triplets = self.cloud & self.odom & self.world_cloud
        if not raw_triplets or not global_tf:
            issues.append('Original localization chain unavailable')

        def hz(stamps):
            return (len(stamps) - 1) * 1e9 / (max(stamps) - min(stamps)) if len(stamps) > 1 else None

        report = {
            'passed': not issues, 'issues': issues,
            'counts': {'raw_triplets': len(raw_triplets), 'raw_odometry': len(self.raw_odometry),
                       'gravity': len(self.gravity), 'extrinsic': len(self.extrinsic),
                       'localization': len(self.localization), 'odom_nav': len(self.nav_odom),
                       'scan': len(self.scans), 'global_tf': len(global_tf),
                       'local_tf': len(local_tf), 'scan_tf': len(scan_tf)},
            'measurement_hz': {'raw_odometry': hz(self.raw_odometry), 'odom_nav': hz(self.nav_odom),
                               'localization': hz(self.localization), 'scan': hz(self.scans), 'global_tf': hz(global_tf)},
            'missing_inputs': dict(coverage), 'tf_max_errors_m_deg': max_errors,
            'scan_samples_checked': samples_checked, 'sample_scan_bin_mismatches': sample_bin_mismatches,
            'sample_scan_max_range_error_m': max(sample_range_errors) if sample_range_errors else None,
            'scan_obstacle_bins': list(map(float, np.percentile([np.isfinite(r).sum() for r in self.scans.values()],
                                                              [0, 50, 95, 100]))),
            'bad_scan_metadata': self.bad_scan_metadata, 'tf_parents': {k: sorted(v) for k, v in self.parents.items()},
            'map': self.map_received, 'ready_status_samples': len(ready), 'status_sample_count': len(self.statuses),
            'navigation_ready_samples': len(navigation_ready), 'last_status': self.statuses[-1] if self.statuses else None,
            'status_reasons': dict(Counter(status['message'] for status in self.statuses)),
        }
        for name, payload in [('report.json', report), ('adapter_status.json', self.statuses),
                              ('replay_poses.json', {'odom_nav': self.nav_odom, 'twist': self.nav_twist,
                               'raw_odometry': self.raw_odometry, 'localization': self.localization,
                               'gravity': self.gravity, 'extrinsic': self.extrinsic,
                               'nav_tf': {parent + '->' + child: v for (parent, child), v in self.nav_tf.items()}})]:
            (output / name).write_text(json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
        stamps = sorted(self.scans)
        np.savez_compressed(output / 'scans.npz', stamps=np.asarray(stamps, dtype=np.int64),
                            ranges=np.stack([self.scans[stamp] for stamp in stamps]))
        print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)
        return report


def run(args):
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load((ROOT / 'src/go2_navigation/config/adapter.yaml').read_text())['nav_adapter']['ros__parameters']
    grid, map_yaml, alignment = read_aligned_grid(args.alignment)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ.setdefault('ROS_DOMAIN_ID', '117')
    os.environ['ROS_LOG_DIR'] = str(output / 'ros')
    os.environ['TMPDIR'] = str(output / 'tmp')
    os.environ.setdefault('OMP_NUM_THREADS', '2')
    (output / 'ros').mkdir(exist_ok=True)
    (output / 'tmp').mkdir(exist_ok=True)
    rclpy.init(args=[])
    observer = Observer(config, grid, map_yaml, alignment)
    processes = {}

    def stop(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, stop)

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(observer, timeout_sec=0.05)

    def start(name, command):
        with (output / f'{name}.log').open('w') as log:
            process = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        processes[name] = process
        print(f'Started {name} PID {process.pid}', flush=True)

    def wait_log(name, marker, timeout=60.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if marker in (output / f'{name}.log').read_text(errors='replace'):
                print(f'Ready {name}', flush=True)
                return
            if processes[name].poll() is not None:
                break
            spin_for(0.1)
        raise RuntimeError(f'{name} did not become ready; see its log')

    try:
        spin_for(1.0)
        if len(observer.get_node_names_and_namespaces()) > 1:
            raise RuntimeError('Use an unused local ROS testing domain')
        start('prior', ['ros2', 'launch', 'prior_map_localization', 'localization.launch.py'])
        wait_log('prior', '有效初始位姿')
        start('lio', ['ros2', 'launch', 'fast_lio', 'mapping.launch.py',
                      'config_file:=mid360_localization.yaml', 'rviz:=false'])
        wait_log('lio', 'Node init finished')
        start('btc', ['ros2', 'launch', 'btc_desc', 'btc_relocalization.launch.py',
                      'params_file:=src/btc_desc/config/relocalization_t1.yaml'])
        wait_log('btc', '已识别定位节点的初值订阅')
        start('adapter', ['ros2', 'launch', 'go2_navigation', 'nav_adapter.launch.py',
                          f'map_alignment:={args.alignment.resolve()}', 'preview_map:=true'])
        wait_log('adapter', 'Navigation adapter loaded map')
        wait_log('adapter', 'Published Stage B map preview')
        spin_for(2.0)
        start('bag', ['ros2', 'bag', 'play', str(args.bag.resolve()), '--topics', '/livox/lidar', '/livox/imu'])
        begin = time.monotonic()
        next_progress = begin + 10.0
        while processes['bag'].poll() is None:
            spin_for(0.2)
            now = time.monotonic()
            if now >= next_progress:
                print(f'{now - begin:.0f}s: raw={len(observer.odom)}, global={len(observer.localization)}, '
                      f'odom_nav={len(observer.nav_odom)}, scan={len(observer.scans)}', flush=True)
                next_progress += 15.0
            if now - begin > 180.0:
                raise RuntimeError('Replay exceeded 180 seconds')
        spin_for(3.0)
        if processes['bag'].returncode != 0:
            raise RuntimeError('Bag player failed')
        for name in ('prior', 'lio', 'btc', 'adapter'):
            if processes[name].poll() is not None or 'process has died' in (output / f'{name}.log').read_text():
                raise RuntimeError(f'{name} exited during playback; see its log')
        report = observer.verify(output)
        handoff = observer.finish('live', observer.first_input is None, output / 'btc.log')
        (output / 'handoff.json').write_text(json.dumps(handoff, ensure_ascii=False, indent=2, allow_nan=False))
        print(f'Stage A handoff passed: {handoff["passed"]}, Stage B data passed: {report["passed"]}', flush=True)
        return 0 if report['passed'] and handoff['passed'] else 1
    finally:
        observer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for process in reversed(list(processes.values())):
            if process.poll() is None:
                try:
                    # Launch forwards the shutdown signal to its child nodes.
                    process.send_signal(signal.SIGINT)
                except ProcessLookupError:
                    pass
        for process in processes.values():
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--bag', type=Path, default=ROOT / 'data/go2/t2.db3')
    parser.add_argument('--alignment', type=Path, default=ROOT / 'data/go2/nav_map/alignment.yaml')
    return run(parser.parse_args())


if __name__ == '__main__':
    raise SystemExit(main())
