#!/usr/bin/env python3
"""Observe a complete dry run or live handoff in an isolated ROS 2 graph."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import re
import shlex
import subprocess
import tempfile
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage


POSITION_TOLERANCE_M = 0.001
ROTATION_TOLERANCE_DEG = 0.01
RELOCALIZER = '/btc_relocalization_node'
TF_EDGES = (('map', 'camera_init'), ('camera_init', 'body'))
COUNTERS = (
    'sync_count', 'btc_count', 'hit_count', 'icp_count', 'fallback_count', 'verified_count',
    'dropped_stale', 'dropped_replaced', 'sync_evicted', 'sync_duplicate_or_old', 'sent_count',
)
PARAMETERS = (
    'dry_run', 'method', 'setting_path', 'btc_db_file', 'map_pcd_file', 'btc_min_score',
    'accept_fitness', 'accept_rmse', 'max_result_age_s', 'consensus_count', 'consensus_window_s',
    'consensus_translation_m', 'consensus_rotation_deg', 'btc_rate_hz', 'icp_rate_hz',
)


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def pose_value(position, orientation):
    xyz = (position.x, position.y, position.z)
    quat = (orientation.x, orientation.y, orientation.z, orientation.w)
    norm = math.hypot(*quat)
    if not all(map(math.isfinite, xyz + quat)) or norm < 1e-9 or not math.isfinite(norm):
        return None
    return xyz, tuple(v / norm for v in quat)


def pose_pair(a, b):
    """Compose T_A_B and T_B_C using (translation, quaternion_xyzw)."""
    t1, (x, y, z, w) = a
    t2, (i, j, k, r) = b
    u = (y * t2[2] - z * t2[1], z * t2[0] - x * t2[2], x * t2[1] - y * t2[0])
    v = (y * u[2] - z * u[1], z * u[0] - x * u[2], x * u[1] - y * u[0])
    translation = tuple(p + q + 2 * (w * s + d) for p, q, s, d in zip(t1, t2, u, v))
    quat = (w * i + x * r + y * k - z * j, w * j - x * k + y * r + z * i,
            w * k + x * j - y * i + z * r, w * r - x * i - y * j - z * k)
    return translation, quat


def pose_error(a, b):
    t1, q1 = a
    t2, q2 = b
    distance = math.hypot(*(p - q for p, q in zip(t1, t2)))
    dot = abs(sum(p * q for p, q in zip(q1, q2))) / (math.hypot(*q1) * math.hypot(*q2))
    return distance, math.degrees(2 * math.acos(min(1.0, dot)))


def exceeds_tolerance(error):
    return error[0] > POSITION_TOLERANCE_M or error[1] > ROTATION_TOLERANCE_DEG


def percentiles(values):
    if not values:
        return None
    ordered = sorted(values)
    def interpolated(fraction):
        index = (len(ordered) - 1) * fraction
        low, high = math.floor(index), math.ceil(index)
        return ordered[low] + (index - low) * (ordered[high] - ordered[low])
    return {'samples': len(values), 'p50_ms': interpolated(0.5), 'p90_ms': interpolated(0.9)}


def task_summary(log_path, first_wall_time):
    records = {}
    errors = []
    if log_path is not None:
        with log_path.open(encoding='utf-8', errors='replace') as stream:
            for line in stream:
                if 'process has died' in line or '[ERROR]' in line:
                    errors.append(line.strip())
                if 'RELOC_TASK ' not in line:
                    continue
                try:
                    fields = dict(item.split('=', 1) for item in shlex.split(line.split('RELOC_TASK ', 1)[1]))
                    stamp = re.search(r'\[(\d{9,}\.\d+)\]', line)
                    fields['wall_time_s'] = float(stamp[1]) if stamp else None
                    records[fields['stage'], int(fields['epoch']), int(fields['seq'])] = fields
                except (ValueError, KeyError) as exc:
                    errors.append(f'Bad task record {exc} {line.strip()}')
    latencies = {stage: [] for stage in ('btc', 'icp')}
    rejects = Counter()
    first_hit = None
    for (stage, _, _), record in records.items():
        if record.get(f'{stage}_ms'):
            latencies[stage].append(float(record[f'{stage}_ms']))
        if record.get('reject') and record['reject'] != 'NONE':
            rejects.update([record['reject']])
        moment = record['wall_time_s']
        if stage == 'btc' and record.get('btc_score') and moment is not None and first_wall_time is not None:
            delay = moment - first_wall_time
            if first_hit is None or delay < first_hit:
                first_hit = delay
    return {
        'latencies': {stage: percentiles(values) for stage, values in latencies.items()},
        'rejects': dict(rejects),
        'first_btc_hit_s_from_log': first_hit,
        'task_records': len(records),
        'first_node_error': errors[0] if errors else None,
    }


class Observer(Node):
    def __init__(self):
        super().__init__('btc_relocalization_check')
        self.started = time.monotonic()
        self.first_input = None
        self.first_input_wall = None
        self.cloud = set()
        self.odom = set()
        self.verified = {}
        self.initial = []
        self.localization = {}
        self.localization_arrival = []
        self.transforms = {edge: {} for edge in TF_EDGES}
        self.tf_arrival = Counter()
        self.status = []
        self.conflicts = Counter()
        self.conflict_examples = {}
        self.invalid = Counter()
        self.subs = [
            self.create_subscription(PointCloud2, '/cloud_registered_body', self.on_cloud, 20),
            self.create_subscription(Odometry, '/Odometry', self.on_odom, 200),
            self.create_subscription(DiagnosticArray, RELOCALIZER + '/status', self.on_status, 100),
            self.create_subscription(PoseWithCovarianceStamped, RELOCALIZER + '/verified_pose', self.on_verified, 20),
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial, 20),
            self.create_subscription(Odometry, '/localization', self.on_localization, 200),
            self.create_subscription(TFMessage, '/tf', self.on_tf, 200),
        ]

    def record_input(self, message, collection):
        stamp = stamp_ns(message.header.stamp)
        if stamp > 0:
            collection.add(stamp)
            if self.first_input is None:
                self.first_input = time.monotonic()
                self.first_input_wall = time.time()

    def on_cloud(self, message):
        self.record_input(message, self.cloud)

    def on_odom(self, message):
        self.record_input(message, self.odom)

    def on_status(self, array):
        for status in array.status:
            fields = {item.key: item.value for item in status.values}
            if 'state' in fields and 'sent_count' in fields:
                self.status.append((time.monotonic(), fields))

    def read_pose(self, topic, expected_frame, message):
        stamp = stamp_ns(message.header.stamp)
        value = pose_value(message.pose.pose.position, message.pose.pose.orientation)
        if stamp <= 0 or message.header.frame_id != expected_frame or value is None:
            self.invalid.update([topic])
            value = None
        return stamp, value

    def store(self, name, storage, stamp, value):
        if value is None:
            return
        if stamp in storage:
            error = pose_error(storage[stamp], value)
            if exceeds_tolerance(error):
                self.conflicts.update([name])
                examples = self.conflict_examples.setdefault(name, [])
                if len(examples) < 10:
                    examples.append({'stamp_ns': stamp, 'error_m_deg': error})
        storage[stamp] = value

    def on_verified(self, message):
        stamp, value = self.read_pose('verified_pose', 'map', message)
        self.store('verified_pose', self.verified, stamp, value)

    def on_initial(self, message):
        stamp, value = self.read_pose('initialpose', 'map', message)
        self.initial.append((time.monotonic(), stamp, value))

    def on_localization(self, message):
        stamp, value = self.read_pose('localization', 'map', message)
        if message.child_frame_id != 'body':
            self.invalid.update(['localization'])
            return
        if value is not None and stamp not in self.localization:
            self.localization_arrival.append((time.monotonic(), stamp))
        self.store('localization', self.localization, stamp, value)

    def on_tf(self, message):
        for transform in message.transforms:
            edge = (transform.header.frame_id, transform.child_frame_id)
            if edge not in self.transforms:
                continue
            name = ' → '.join(edge)
            self.tf_arrival.update([name])
            pose = pose_value(transform.transform.translation, transform.transform.rotation)
            stamp = stamp_ns(transform.header.stamp)
            if stamp > 0 and pose is not None:
                self.store(name, self.transforms[edge], stamp, pose)
            else:
                self.invalid.update([name])

    def finish(self, mode, startup_timeout, node_log):
        now = time.monotonic()
        task_data = task_summary(node_log, self.first_input_wall)
        issues = []
        if startup_timeout:
            issues.append('启动等待超时，未收到点云或里程计')
        latest = self.status[-1][1] if self.status else {}
        counts = {key: int(latest.get(key) or 0) for key in COUNTERS}
        if not latest:
            issues.append('未收到重定位状态')
        elif now - self.status[-1][0] > 3.0:
            issues.append('观测结束前重定位状态已停止更新')
        if latest.get('dry_run') != ('true' if mode == 'dry' else 'false'):
            issues.append('节点运行模式与验收模式不符')
        if any(counts[key] == 0 for key in ('sync_count', 'btc_count', 'icp_count')):
            issues.append('同步、BTC 或 ICP 缺少处理证据')
        if not self.verified:
            issues.append('未验证自动初始化，未收到可用的 verified_pose')
        if self.invalid:
            issues.append(f'收到非法消息 {dict(self.invalid)}')
        if self.conflicts:
            issues.append(f'同一时标有冲突位姿 {dict(self.conflicts)}')
        if task_data['first_node_error']:
            issues.append(task_data['first_node_error'])

        handoff = {}
        if mode == 'dry':
            if self.initial or counts['sent_count'] != 0:
                issues.append('试跑期间出现正式初值')
        else:
            handoff = self.check_live(counts, issues)

        matched_input = self.cloud & self.odom
        input_span = (max(matched_input) - min(matched_input)) / 1e9 if matched_input else None
        positive_status = [(moment, item) for moment, item in self.status if int(item.get('hit_count') or 0) > 0]
        stable_samples = [(moment, int(status['rss_kib'])) for moment, status in self.status
                          if status.get('rss_kib') and self.first_input is not None and moment - self.first_input >= 10]
        rss = [value for _, value in stable_samples]
        first_hit = task_data['first_btc_hit_s_from_log']
        if first_hit is None and positive_status and self.first_input is not None:
            first_hit = positive_status[0][0] - self.first_input

        return {
            'passed': not issues,
            'mode': mode,
            'version': git_version(),
            'parameters': {key: latest[key] for key in PARAMETERS if key in latest},
            'first_error': issues[0] if issues else None,
            'issues': issues,
            'repeated_stamp_conflicts': self.conflict_examples,
            'counts': dict(counts, clouds=len(self.cloud), odometry=len(self.odom),
                           observed_synced=len(matched_input), verified_poses=len(self.verified),
                           initialposes=len(self.initial), localization_stamps=len(self.localization),
                           tf_messages=dict(self.tf_arrival)),
            'delays': {'first_btc_hit_s': first_hit, **handoff},
            'verified_results': [
                {'stamp_ns': stamp, 'position_m': value[0], 'orientation_xyzw': value[1]}
                for stamp, value in sorted(self.verified.items())
            ],
            'observer_wall_s': now - self.started,
            'replay_wall_s': now - self.first_input if self.first_input is not None else None,
            'sensor_span_s': input_span,
            'performance': task_data,
            'peak_pending': {key: max((int(status.get(key) or 0) for _, status in self.status), default=0)
                             for key in ('peak_pending_btc', 'peak_pending_icp', 'pending_cloud', 'pending_odom')},
            'steady_rss_kib': {'start': rss[0], 'end': rss[-1], 'min': min(rss), 'max': max(rss)} if rss else None,
            'status_snapshots': [
                dict(status, observer_s=round(moment - self.started, 3)) for moment, status in self.status
            ],
        }

    def check_live(self, counts, issues):
        if len(self.initial) != 1 or counts['sent_count'] != 1:
            issues.append('正式验收需要恰好一条 /initialpose 和 sent_count=1')
        if not self.initial:
            return {}
        received, initial_stamp, initial_pose = self.initial[0]
        if initial_stamp not in self.cloud or initial_stamp not in self.odom:
            issues.append('初值时标缺少同一纳秒的点云或里程计')
        matching = self.verified.get(initial_stamp)
        error = pose_error(initial_pose, matching) if initial_pose is not None and matching is not None else None
        if error is None or exceeds_tolerance(error):
            issues.append('初值与同一时标的 verified_pose 不一致')

        post = [(moment, stamp) for moment, stamp in self.localization_arrival
                if moment >= received and stamp >= initial_stamp]
        increasing = []
        for moment, stamp in post:
            if not increasing or stamp > increasing[-1][1]:
                increasing.append((moment, stamp))
        if len(increasing) < 3:
            issues.append('交接后严格递增的定位时标少于 3 个')
        missing_tf = []
        tf_errors = []
        T_map_odom, T_odom_body = (self.transforms[edge] for edge in TF_EDGES)
        for _, stamp in post:
            if stamp not in T_map_odom or stamp not in T_odom_body:
                missing_tf.append(stamp)
                continue
            composed = pose_pair(T_map_odom[stamp], T_odom_body[stamp])
            tf_errors.append((stamp, *pose_error(composed, self.localization[stamp])))
        if missing_tf or len(tf_errors) < 3:
            issues.append(f'同一时标的完整 TF 链缺样 {len(missing_tf)} 个，已比对 {len(tf_errors)} 个')
        invalid_tf = [item for item in tf_errors if exceeds_tolerance(item[1:])]
        if invalid_tf:
            issues.append(f'{len(invalid_tf)} 个时标的 TF 复合与 /localization 不一致')

        standby = [(moment, item) for moment, item in self.status if item['state'] == 'STANDBY']
        if len(standby) < 2 or standby[-1][0] - standby[0][0] < 0.9:
            issues.append('STANDBY 后的观测不足')
        elif any((item['btc_count'], item['icp_count']) != (standby[0][1]['btc_count'], standby[0][1]['icp_count'])
                 for _, item in standby[1:]):
            issues.append('进入 STANDBY 后计算计数仍在增加')
        return {
            'initialpose_s': received - self.first_input if self.first_input is not None else None,
            'handoff_s': standby[0][0] - self.first_input if standby and self.first_input is not None else None,
            'stamp_ns': initial_stamp,
            'initialpose': initial_pose,
            'initialpose_vs_verified_error_m_deg': error,
            'increasing_localization_stamps': len(increasing),
            'tf_compared': len(tf_errors),
            'tf_missing_stamps': missing_tf,
            'tf_conflicts': invalid_tf,
            'tf_max_error_m_deg': [max(item[i] for item in tf_errors) for i in (1, 2)] if tf_errors else None,
        }


def git_version():
    repo = Path(__file__).resolve().parents[3]
    def git(*args):
        try:
            return subprocess.check_output(['git', '-C', str(repo), *args], text=True,
                                           stderr=subprocess.DEVNULL, timeout=3).strip()
        except (OSError, subprocess.SubprocessError):
            return None
    status = git('status', '--porcelain')
    return {'commit': git('rev-parse', 'HEAD'), 'dirty': bool(status) if status is not None else None}


def positive_seconds(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError('Expected a positive duration in seconds')
    return value


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--mode', choices=('dry', 'live'), required=True)
    cli.add_argument('--timeout-s', type=positive_seconds, default=120)
    cli.add_argument('--startup-timeout-s', type=positive_seconds, default=60)
    cli.add_argument('--report', type=Path)
    cli.add_argument('--node-log', type=Path, help='Collect deduplicated stage timings from the node log')
    args = cli.parse_args()
    if args.node_log is not None and not args.node_log.is_file():
        cli.error('--node-log must be a readable file')

    rclpy.init(args=[])
    observer = Observer()
    print('验收订阅已就绪', flush=True)
    startup_timed_out = False
    interrupted = False
    try:
        while rclpy.ok():
            now = time.monotonic()
            if observer.first_input is None:
                if now - observer.started >= args.startup_timeout_s:
                    startup_timed_out = True
                    break
            elif now - observer.first_input >= args.timeout_s:
                break
            rclpy.spin_once(observer, timeout_sec=0.1)
        else:
            interrupted = True
    except KeyboardInterrupt:
        interrupted = True
    finally:
        observer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    report = observer.finish(args.mode, startup_timed_out, args.node_log)
    if interrupted:
        report['passed'] = False
        report['issues'].append('观测提前结束')
        report['first_error'] = report['first_error'] or '观测提前结束'
    output = args.report or Path(tempfile.mkdtemp(prefix='btc-relocalization-check.')) / 'report.json'
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    counts = report['counts']
    print(f'{args.mode} {"通过" if report["passed"] else "证据不足或失败"} '
          f'同步 {counts["sync_count"]} BTC {counts["btc_count"]} ICP {counts["icp_count"]} '
          f'验证位姿 {counts["verified_poses"]} 正式初值 {counts["initialposes"]}')
    for issue in report['issues']:
        print(f'- {issue}')
    print(f'报告 {output}')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
