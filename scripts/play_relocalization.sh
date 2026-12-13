source scripts/relocalization_env.bash || exit 1
cd ~/data/go2/
ros2 bag play t1.db3 --topics /livox/lidar /livox/imu
