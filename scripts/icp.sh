source install/setup.bash
ros2 launch fast_robust_icp fricp_reloc.launch.py \
  loop_csv:=/home/rex/data/campus/btc_input/campus1_query/loop_result.csv \
  map_pcd_dir:=/home/rex/data/campus/btc_input/campus1/velodyne \
  map_pose_file:=/home/rex/data/campus/btc_input/campus1/pose.txt \
  query_pcd_dir:=/home/rex/data/campus/btc_input/campus1_query/velodyne \
  output_csv:=/home/rex/data/campus/btc_input/campus1_query/reloc_result.csv \
  out_trans_dir:=/home/rex/data/campus/btc_input/campus1_query/reloc_trans \
  save_transforms:=true