source install/setup.bash
ros2 launch btc_desc btc_desc_get.launch.py data_root:=/home/rex/data/campus/btc_input
mkdir -p /home/rex/data/campus/btc_input/campus1_db && cp /home/rex/data/campus/btc_input/campus1/btc_db.bin /home/rex/data/campus/btc_input/campus1_db/
ros2 launch btc_desc btc_desc_query.launch.py data_root:=/home/rex/data/campus/btc_input no_pose:=true