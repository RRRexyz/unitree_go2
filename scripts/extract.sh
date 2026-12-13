source install/setup.bash
# ros2 run ros2bag_extract quicktest \
#   --bag /home/rex/data/campus/campus1.db3 \
#   --odom-bag /home/rex/data/campus/lio_campus1 \
#   --extrinsic /home/rex/data/campus/campus.yaml \
#   --out /home/rex/data/campus/btc_input

ros2 run ros2bag_extract extract \
  --bag /home/rex/data/go2/map.db3 \
  --odom-bag /home/rex/data/go2/lio_map