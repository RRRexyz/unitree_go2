"""从 ROS 2 bag 提取 BTC 回环检测所需的输入数据，或导出时间对齐的点云/图像。

BTC 输入目录约定（与 btc_desc 的 launch 文件一致）::

    <out>/<name>/velodyne/000000.pcd ...   点云（lidar 系，binary PCD，x y z）
    <out>/<name>/pose.txt                  每行 time x y z qx qy qz qw

``quicktest`` 会把序列从中间切开：前半段留在 ``<name>/`` 当作建库序列，
后半段挪到 ``<name>_query/`` 当作查询序列，并打印后续的建库/查询命令。

``export`` 是独立的一步，不涉及位姿，按点云帧抽帧、给每帧配时间最近的图像::

    <out>/<name>/velodyne/000000.pcd
    <out>/<name>/image/000000.jpg          原始 JPEG 字节，不做重新编码
    <out>/<name>/index.csv                 index,lidar_stamp,image_stamp,dt_ms,points
"""

# pyright: reportAttributeAccessIssue=false
import argparse
import shutil
import sys
import time
from pathlib import Path

import numpy as np

from .bag_reader import BagReader
from .custom_msg import parse_custom_msg
from .image_msg import parse_compressed_image
from .pcd_io import write_pcd
from .pose_utils import (
    default_extrinsic,
    load_extrinsic,
    load_odometry,
    nearest_index,
    quat_from_matrix,
    quat_multiply,
    quat_to_matrix,
)

CUSTOM_MSG_TYPE = 'livox_ros_driver2/msg/CustomMsg'
POINT_CLOUD2_TYPE = 'sensor_msgs/msg/PointCloud2'
LIDAR_TYPES = f'{CUSTOM_MSG_TYPE} 或 {POINT_CLOUD2_TYPE}'
IMAGE_MSG_TYPE = 'sensor_msgs/msg/CompressedImage'


def main_extract(argv=None):
    """入口：``ros2 run ros2bag_extract extract``。"""
    return _run('extract', argv)


def main_quicktest(argv=None):
    """入口：``ros2 run ros2bag_extract quicktest``。"""
    return _run('quicktest', argv)


def main_export(argv=None):
    """入口：``ros2 run ros2bag_extract export``。"""
    return _run('export', argv)


def _run(mode, argv):
    args = _parse_args(mode, argv)
    try:
        if mode == 'export':
            out_root, name, kept = export(args)
            _log(f'完成：{kept} 对点云/图像 -> {out_root / name}')
            return 0
        out_root, name, frames = extract(args)
        if mode == 'quicktest':
            db_frames, query_frames = split_sequence(
                out_root, name, args.split, args.force)
            _log(f'快捷测试数据就绪：{name} 建库 {db_frames} 帧，'
                 f'{name}_query 查询 {query_frames} 帧')
            _print_next_steps(out_root, name)
        else:
            _log(f'完成：{frames} 帧 -> {out_root / name}')
        return 0
    except (FileNotFoundError, KeyError, ValueError) as error:
        print(f'[ros2bag_extract] 错误：{error}', file=sys.stderr)
        return 1


def _parse_args(mode, argv):
    if mode == 'export':
        parser = argparse.ArgumentParser(
            prog='ros2bag_extract export',
            description='从 ROS 2 bag 导出时间对齐的点云（PCD）与图像（JPEG）')
        parser.add_argument('--bag', required=True, help='.db3 文件或 bag 目录')
        parser.add_argument('--lidar-topic', default='/livox/lidar',
                            help=f'点云话题，自动识别 {LIDAR_TYPES}')
        parser.add_argument('--image-topic', default='/camera/image/compressed',
                            help='图像话题，类型必须是 sensor_msgs/msg/CompressedImage（JPEG）')
        parser.add_argument('--sync-tol', type=float, default=0.03,
                            help='点云与图像的最大时间差（秒），超过就丢弃该帧')
        parser.add_argument('--every-n', type=int, default=1,
                            help='点云每 N 帧取一帧，图像跟着取时间最近的一帧')
        parser.add_argument('--max-range', type=float, default=0.0,
                            help='只保留该距离内的点（米），0 表示不裁剪')
        parser.add_argument('--max-frames', type=int, default=0,
                            help='最多处理原 bag 的 N 帧点云，0 表示全部（调试用）')
        parser.add_argument('--out', default='',
                            help='输出根目录，默认 <bag 所在目录>/frame_export')
        parser.add_argument('--name', default='', help='序列名，默认取 bag 文件名')
        parser.add_argument('--force', action='store_true', help='目标目录已存在时删除重建')
        args = parser.parse_args(argv)
        if args.every_n < 1:
            parser.error('--every-n 必须 >= 1')
        if args.max_range < 0.0 or args.sync_tol <= 0.0:
            parser.error('--max-range 不能为负，--sync-tol 必须为正')
        return args

    parser = argparse.ArgumentParser(
        prog=f'ros2bag_extract {mode}',
        description='从 ROS 2 bag 提取 BTC 回环检测输入（PCD + pose.txt）')
    parser.add_argument('--bag', required=True, help='.db3 文件或 bag 目录')
    parser.add_argument('--lidar-topic', default='/livox/lidar',
                        help=f'点云话题，自动识别 {LIDAR_TYPES}')
    parser.add_argument('--odom-bag', default='', help='里程计所在 bag，默认与 --bag 相同')
    parser.add_argument('--odom-topic', default='/Odometry',
                        help='里程计话题，类型必须是 nav_msgs/msg/Odometry')
    parser.add_argument('--extrinsic', default='',
                        help='lidar->IMU 外参 yaml（campus.yaml 或 FAST-LIO 配置）；'
                             '不给则用 MID360 典型外参 '
                             'extrinsic_T=[-0.011, -0.02329, 0.04412]、extrinsic_R=I')
    parser.add_argument('--sync-tol', type=float, default=0.03,
                        help='点云与 odom 的最大时间差（秒），超过就丢弃该帧')
    parser.add_argument('--every-n', type=int, default=1, help='每 N 帧取一帧')
    parser.add_argument('--min-dist', type=float, default=0.0,
                        help='相邻保留帧的最小位移（米），0 表示不限制')
    parser.add_argument('--max-range', type=float, default=0.0,
                        help='只保留该距离内的点（米），0 表示不裁剪')
    parser.add_argument('--max-frames', type=int, default=0,
                        help='最多处理原 bag 的 N 帧，0 表示全部（调试用）')
    parser.add_argument('--out', default='', help='输出根目录，默认 <bag 所在目录>/btc_input')
    parser.add_argument('--name', default='', help='序列名，默认取 bag 文件名')
    parser.add_argument('--force', action='store_true', help='目标目录已存在时删除重建')
    if mode == 'quicktest':
        parser.add_argument('--split', type=float, default=0.5,
                            help='前多少比例的帧用于建库，其余用于查询')
    args = parser.parse_args(argv)
    if args.every_n < 1:
        parser.error('--every-n 必须 >= 1')
    if args.min_dist < 0.0 or args.max_range < 0.0 or args.sync_tol <= 0.0:
        parser.error('--min-dist / --max-range 不能为负，--sync-tol 必须为正')
    if mode == 'quicktest' and not 0.0 < args.split < 1.0:
        parser.error('--split 必须在 (0, 1) 之间')
    return args


def _lidar_parser(bag, topic):
    """按话题类型选择解析器，两种点云都用 header.stamp 做时间对齐。"""
    type_name = bag.type_of(topic)
    if type_name == CUSTOM_MSG_TYPE:
        return parse_custom_msg
    if type_name == POINT_CLOUD2_TYPE:
        from .point_cloud2 import parse_point_cloud2
        return parse_point_cloud2
    raise ValueError(f'{topic} 的类型是 {type_name}，本包支持 {LIDAR_TYPES}')


def _empty_output(target_dir, subdirs):
    """允许复用旧版类型检查失败时留下的空目录，拒绝文件和符号链接。"""
    if target_dir.is_symlink() or not target_dir.is_dir():
        return False
    for path in target_dir.iterdir():
        if path.name not in subdirs or path.is_symlink() or not path.is_dir():
            return False
        if any(path.iterdir()):
            return False
    return True


def _prepare_output(target_dir, force, *, with_images=False):
    """话题类型检查通过后再创建或覆盖输出目录。"""
    subdirs = ('velodyne', 'image') if with_images else ('velodyne',)
    if target_dir.exists():
        if force:
            shutil.rmtree(target_dir)
        elif not _empty_output(target_dir, subdirs):
            raise ValueError(f'{target_dir} 已存在，加 --force 覆盖，或用 --out/--name 换位置')
    for name in subdirs:
        (target_dir / name).mkdir(parents=True, exist_ok=True)


def extract(args):
    """按参数提取一个序列，返回 ``(out_root, name, 帧数)``。"""
    bag_path = Path(args.bag).expanduser()
    out_root = Path(args.out).expanduser() if args.out else _default_out(bag_path)
    name = args.name or _default_name(bag_path)
    odom_bag = args.odom_bag or str(bag_path)
    tolerance_ns = int(round(args.sync_tol * 1e9))

    _log(f'点云 bag：{bag_path}')
    _log(f'里程计 bag：{odom_bag}（{args.odom_topic}）')
    if args.extrinsic:
        rotation_il, translation_il = load_extrinsic(args.extrinsic)
        _log(f'外参：{args.extrinsic}，t_i_l={np.round(translation_il, 5).tolist()}')
    else:
        rotation_il, translation_il = default_extrinsic()
        _log('未提供 --extrinsic，用 MID360 典型外参：'
             f't_i_l={np.round(translation_il, 5).tolist()}，extrinsic_R=I'
             '（FAST-LIO2 mid360.yaml；若 LIO 端开了 extrinsic_est_en，实际值有厘米级偏差）')
    quaternion_il = quat_from_matrix(rotation_il)

    odom_stamps, odom_positions, odom_quaternions = load_odometry(
        odom_bag, args.odom_topic)
    _log(f'里程计 {len(odom_stamps)} 条，'
         f'{_format_stamp(odom_stamps[0])} .. {_format_stamp(odom_stamps[-1])}')

    target_dir = out_root / name
    velodyne_dir = target_dir / 'velodyne'

    pose_lines = []
    kept = 0
    no_odom = 0
    near_skipped = 0
    empty_frames = 0
    raw_points = 0
    kept_points = 0
    last_position = None
    frame_index = 0
    start = time.time()

    with BagReader(bag_path) as bag:
        parse_cloud = _lidar_parser(bag, args.lidar_topic)
        _prepare_output(target_dir, args.force)
        total = bag.count(args.lidar_topic)
        limit = total if not args.max_frames else min(total, args.max_frames)
        _log(f'点云 {args.lidar_topic}：{total} 帧，本次处理 {limit} 帧')
        for _, blob in bag.iter_messages(args.lidar_topic):
            if args.max_frames and frame_index >= args.max_frames:
                break
            if frame_index % args.every_n:
                frame_index += 1
                continue
            frame_index += 1
            cloud = parse_cloud(blob)

            index = nearest_index(odom_stamps, cloud.stamp_ns)
            if index < 0 or abs(int(odom_stamps[index]) - cloud.stamp_ns) > tolerance_ns:
                no_odom += 1
                continue
            position = (odom_positions[index]
                        + quat_to_matrix(odom_quaternions[index]) @ translation_il)
            quaternion = quat_multiply(odom_quaternions[index], quaternion_il)

            if args.min_dist > 0.0 and last_position is not None:
                if np.linalg.norm(position - last_position) < args.min_dist:
                    near_skipped += 1
                    continue

            xyz = _filter_points(cloud.xyz, args.max_range)
            if len(xyz) == 0:
                empty_frames += 1
                continue
            write_pcd(velodyne_dir / f'{kept:06d}.pcd', xyz)
            pose_lines.append(_format_pose(cloud.stamp_ns, position, quaternion))
            raw_points += len(cloud.xyz)
            kept_points += len(xyz)
            kept += 1
            last_position = position
            if kept % 100 == 0:
                _progress(kept, limit, start)

    if kept == 0:
        raise ValueError('没有提取到任何帧，检查 --lidar-topic、--odom-bag、--sync-tol')
    (target_dir / 'pose.txt').write_text(
        '\n'.join(pose_lines) + '\n', encoding='ascii')

    elapsed = time.time() - start
    _log(f'点云 -> {velodyne_dir}（{kept} 帧）')
    _log(f'位姿 -> {target_dir / "pose.txt"}（{len(pose_lines)} 行）')
    _log(f'保留 {kept_points}/{raw_points} 点，平均 {kept_points / kept:.0f} 点/帧')
    if no_odom:
        _log(f'WARN {no_odom} 帧在 {args.sync_tol * 1e3:.0f} ms 内找不到 odom，已丢弃')
    if near_skipped:
        _log(f'按 --min-dist={args.min_dist} m 跳过 {near_skipped} 帧')
    if empty_frames:
        _log(f'WARN {empty_frames} 帧过滤后没有有效点，已丢弃')
    _log(f'耗时 {elapsed:.1f}s')
    return out_root, name, kept


def export(args):
    """导出时间对齐的点云/图像对，返回 ``(out_root, name, 帧对数)``。"""
    bag_path = Path(args.bag).expanduser()
    out_root = Path(args.out).expanduser() if args.out else _default_export_out(bag_path)
    name = args.name or _default_name(bag_path)
    tolerance_ns = int(round(args.sync_tol * 1e9))

    _log(f'bag：{bag_path}')
    target_dir = out_root / name
    velodyne_dir = target_dir / 'velodyne'
    image_dir = target_dir / 'image'

    rows = ['index,lidar_stamp,image_stamp,dt_ms,points']
    kept = 0
    no_image = 0
    empty_frames = 0
    raw_points = 0
    kept_points = 0
    frame_index = 0
    start = time.time()

    with BagReader(bag_path) as bag:
        parse_cloud = _lidar_parser(bag, args.lidar_topic)
        image_type = bag.type_of(args.image_topic)
        if image_type != IMAGE_MSG_TYPE:
            raise ValueError(f'{args.image_topic} 的类型是 {image_type}，'
                             f'本命令只支持 {IMAGE_MSG_TYPE}')

        image_ids = []
        image_stamps = []
        for message_id, stamp in bag.iter_index(args.image_topic):
            image_ids.append(message_id)
            image_stamps.append(stamp)
        if not image_stamps:
            raise ValueError(f'{args.image_topic} 里没有消息')
        _prepare_output(target_dir, args.force, with_images=True)
        image_stamps_ns = np.asarray(image_stamps, dtype=np.int64)
        _log(f'图像 {args.image_topic}：{len(image_ids)} 帧，'
             f'{_format_stamp(image_stamps[0])} .. {_format_stamp(image_stamps[-1])}')

        total = bag.count(args.lidar_topic)
        limit = total if not args.max_frames else min(total, args.max_frames)
        _log(f'点云 {args.lidar_topic}：{total} 帧，本次处理 {limit} 帧')
        for _, blob in bag.iter_messages(args.lidar_topic):
            if args.max_frames and frame_index >= args.max_frames:
                break
            if frame_index % args.every_n:
                frame_index += 1
                continue
            frame_index += 1
            cloud = parse_cloud(blob)

            position = int(np.searchsorted(image_stamps_ns, cloud.stamp_ns))
            candidates = [i for i in (position - 1, position)
                          if 0 <= i < len(image_stamps_ns)]
            best = min(candidates,
                       key=lambda i: abs(int(image_stamps_ns[i]) - cloud.stamp_ns))
            if abs(int(image_stamps_ns[best]) - cloud.stamp_ns) > tolerance_ns:
                no_image += 1
                continue

            xyz = _filter_points(cloud.xyz, args.max_range)
            if len(xyz) == 0:
                empty_frames += 1
                continue

            image_stamp_ns, jpeg = parse_compressed_image(bag.fetch(image_ids[best]))
            if abs(image_stamp_ns - cloud.stamp_ns) > tolerance_ns:
                no_image += 1
                continue

            write_pcd(velodyne_dir / f'{kept:06d}.pcd', xyz)
            (image_dir / f'{kept:06d}.jpg').write_bytes(jpeg)
            rows.append(
                f'{kept},{cloud.stamp_ns * 1e-9:.6f},{image_stamp_ns * 1e-9:.6f},'
                f'{(image_stamp_ns - cloud.stamp_ns) / 1e6:.3f},{len(xyz)}')
            raw_points += len(cloud.xyz)
            kept_points += len(xyz)
            kept += 1
            if kept % 100 == 0:
                _progress(kept, limit, start)

    if kept == 0:
        raise ValueError('没有提取到任何点云/图像对，'
                         '检查 --lidar-topic、--image-topic、--sync-tol')

    (target_dir / 'index.csv').write_text('\n'.join(rows) + '\n', encoding='ascii')
    elapsed = time.time() - start
    _log(f'点云 -> {velodyne_dir}（{kept} 帧）')
    _log(f'图像 -> {image_dir}（{kept} 个 JPEG）')
    _log(f'索引 -> {target_dir / "index.csv"}')
    _log(f'保留 {kept_points}/{raw_points} 点，平均 {kept_points / kept:.0f} 点/帧')
    if no_image:
        _log(f'WARN {no_image} 帧在 {args.sync_tol * 1e3:.0f} ms 内找不到图像，已丢弃')
    if empty_frames:
        _log(f'WARN {empty_frames} 帧过滤后没有有效点，已丢弃')
    _log(f'耗时 {elapsed:.1f}s')
    return out_root, name, kept


def split_sequence(out_root, name, split, force=False):
    """把已提取的序列按比例切成建库序列和查询序列，返回两段帧数。"""
    source = out_root / name
    destination = out_root / f'{name}_query'
    pcds = sorted((source / 'velodyne').glob('*.pcd'))
    if len(pcds) < 2:
        raise ValueError('帧数少于 2，无法切成建库/查询两段')
    pose_path = source / 'pose.txt'
    pose_lines = pose_path.read_text(encoding='ascii').strip().splitlines()
    if len(pose_lines) != len(pcds):
        raise ValueError(f'pose.txt 有 {len(pose_lines)} 行，PCD 有 {len(pcds)} 个，不一致')

    split_index = int(round(len(pcds) * split))
    split_index = min(max(split_index, 1), len(pcds) - 1)
    if destination.exists():
        if not force:
            raise ValueError(f'{destination} 已存在，先删掉或加 --force')
        shutil.rmtree(destination)

    velodyne_dir = destination / 'velodyne'
    velodyne_dir.mkdir(parents=True)
    for index, pcd in enumerate(pcds[split_index:]):
        pcd.rename(velodyne_dir / f'{index:06d}.pcd')
    pose_path.write_text('\n'.join(pose_lines[:split_index]) + '\n', encoding='ascii')
    (destination / 'pose.txt').write_text(
        '\n'.join(pose_lines[split_index:]) + '\n', encoding='ascii')
    return split_index, len(pcds) - split_index


def _print_next_steps(out_root, name):
    root = out_root.resolve()
    print('')
    print('[ros2bag_extract] 下一步（先 colcon build 并 source 工作区）：')
    if name == 'campus1':
        print(f'  ros2 launch btc_desc btc_desc_get.launch.py data_root:={root}')
        print(f'  mkdir -p {root / "campus1_db"} && '
              f'cp {root / "campus1" / "btc_db.bin"} {root / "campus1_db"}/')
        print(f'  ros2 launch btc_desc btc_desc_query.launch.py data_root:={root} '
              f'no_pose:=true')
        print(f'  回环结果：{root / "campus1_query" / "loop_result.csv"}')
        return

    setting_path = _btc_setting_path()
    db_dir = root / f'{name}_db'
    query_dir = root / f'{name}_query'
    print('  ros2 run btc_desc btc_desc_get_node --ros-args \\')
    print(f'    -p setting_path:={setting_path} \\')
    print(f'    -p pcds_dir:={root / name / "velodyne"} \\')
    print(f'    -p pose_file:={root / name / "pose.txt"} \\')
    print(f'    -p btc_db_file:={root / name / "btc_db.bin"}')
    print(f'  mkdir -p {db_dir} && cp {root / name / "btc_db.bin"} {db_dir}/')
    print('  ros2 run btc_desc btc_desc_query_node --ros-args \\')
    print(f'    -p setting_path:={setting_path} \\')
    print(f'    -p btc_db_file:={db_dir / "btc_db.bin"} \\')
    print(f'    -p query_pcds_dir:={query_dir / "velodyne"} \\')
    print(f'    -p output_csv:={query_dir / "loop_result.csv"} \\')
    print('    -p no_pose:=true')
    print('  说明：序列名不是 campus1，不能用 btc_desc 的 launch（路径里写死了 campus1）')


def _btc_setting_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('btc_desc')
        return str(Path(share) / 'config' / 'config_outdoor.yaml')
    except Exception:  # noqa: BLE001 - 只是打印提示，拿不到路径就占位
        return '<btc_desc_share>/config/config_outdoor.yaml'


def _filter_points(xyz, max_range):
    """去掉 NaN/inf、全零点，并按需裁剪距离。"""
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    xyz = xyz[np.any(xyz != 0.0, axis=1)]
    if max_range > 0.0:
        xyz = xyz[np.linalg.norm(xyz, axis=1) <= max_range]
    return xyz


def _format_pose(stamp_ns, position, quaternion):
    seconds = stamp_ns * 1e-9
    return (f'{seconds:.6f} '
            f'{position[0]:.9f} {position[1]:.9f} {position[2]:.9f} '
            f'{quaternion[0]:.9f} {quaternion[1]:.9f} {quaternion[2]:.9f} '
            f'{quaternion[3]:.9f}')


def _progress(kept, total, start):
    elapsed = time.time() - start
    rate = kept / max(elapsed, 1e-9)
    remaining = max(total - kept, 0) / max(rate, 1e-9)
    _log(f'进度 {kept}/{total} 帧，已用 {elapsed:.1f}s，'
         f'预计还要 {remaining:.1f}s')


def _default_out(bag_path):
    base = bag_path if bag_path.is_dir() else bag_path.parent
    return base / 'btc_input'


def _default_export_out(bag_path):
    base = bag_path if bag_path.is_dir() else bag_path.parent
    return base / 'frame_export'


def _default_name(bag_path):
    if bag_path.is_dir():
        return bag_path.resolve().name
    if bag_path.name.endswith('.db3'):
        return bag_path.name[:-4]
    return bag_path.stem


def _format_stamp(stamp_ns):
    return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(stamp_ns * 1e-9))


def _log(message):
    print(f'[ros2bag_extract] {message}', flush=True)
