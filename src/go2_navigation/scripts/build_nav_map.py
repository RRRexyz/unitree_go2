#!/usr/bin/env python3
"""Generate map_nav.pgm, map_nav.yaml and alignment.yaml from registered Go2 data."""

import argparse
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from go2_navigation.build_map import build_map


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-pcd', type=Path, default=Path('src/FAST_LIO/PCD/map.pcd'))
    parser.add_argument('--btc-db', type=Path, default=Path('data/go2/btc_db.bin'))
    parser.add_argument('--mapping-bag', type=Path, required=True)
    parser.add_argument('--mapping-odom', type=Path, required=True,
                        help='Mapping /Odometry sqlite3 bag file')
    parser.add_argument('--observations', type=Path, required=True,
                        help='Extracted mapping pose.txt and velodyne/ PCD directory')
    parser.add_argument('--config', type=Path,
                        help='Map build calibration and region YAML (defaults to the installed configuration)')
    parser.add_argument('--output-dir', type=Path, default=Path('data/go2/nav_map'))
    args = parser.parse_args()
    config = args.config or Path(get_package_share_directory('go2_navigation')) / 'config/map_build.yaml'
    build_map(args.map_pcd, args.btc_db, args.mapping_bag, args.mapping_odom,
              args.observations, config, args.output_dir)


if __name__ == '__main__':
    main()
