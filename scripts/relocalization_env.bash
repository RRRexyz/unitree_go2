source install/setup.bash || return 1

export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}" OMP_NUM_THREADS=2
export ROS_LOG_DIR="$PWD/log/t1-relocalization/ros"
export TMPDIR="$PWD/log/t1-relocalization/tmp"
mkdir -p "$ROS_LOG_DIR" "$TMPDIR"
