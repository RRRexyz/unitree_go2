source install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 bag record -o "mid360_$(date +%Y%m%d_%H%M%S)" /livox/lidar /livox/imu