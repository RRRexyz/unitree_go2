source /opt/ros/foxy/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install \
  --packages-select btc_desc fast_robust_icp --executor sequential
source install/setup.bash

CAMPUS_ROOT=/home/rex/data/campus/btc_input
FRICP_RUN=$(mktemp -d /tmp/campus-fricp.XXXXXX)
BTC_CONFIG="$(ros2 pkg prefix btc_desc)/share/btc_desc/config/config_outdoor.yaml"

ros2 run btc_desc btc_desc_query_node --ros-args \
  -p "setting_path:=$BTC_CONFIG" \
  -p "btc_db_file:=$CAMPUS_ROOT/campus1_db/btc_db.bin" \
  -p "query_pcds_dir:=$CAMPUS_ROOT/campus1_query/velodyne" \
  -p no_pose:=true -p skip_near_num:=-1 \
  -p "output_csv:=$FRICP_RUN/loop_result.csv"

OMP_NUM_THREADS=2 ros2 launch fast_robust_icp fricp_reloc.launch.py \
  "loop_csv:=$FRICP_RUN/loop_result.csv" \
  "map_pcd_dir:=$CAMPUS_ROOT/campus1/velodyne" \
  "map_pose_file:=$CAMPUS_ROOT/campus1/pose.txt" \
  "query_pcd_dir:=$CAMPUS_ROOT/campus1_query/velodyne" \
  "output_csv:=$FRICP_RUN/reloc_result.csv" \
  "out_trans_dir:=$FRICP_RUN/reloc_trans" save_transforms:=true