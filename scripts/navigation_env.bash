# Source this from Bash before building or launching Stage C.
go2_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || return 1
source "$go2_workspace/install/setup.bash" || return 1

# Foxy packages can be installed system-wide or extracted into this workspace.
go2_nav2_root="$go2_workspace/install/nav2_foxy"
go2_nav2_prefix="$go2_nav2_root/opt/ros/foxy"
if [[ -d "$go2_nav2_prefix/share/nav2_bringup" ]]; then
    export AMENT_PREFIX_PATH="$go2_nav2_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export CMAKE_PREFIX_PATH="$go2_nav2_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
    export PYTHONPATH="$go2_nav2_prefix/lib/python3.8/site-packages${PYTHONPATH:+:$PYTHONPATH}"
    export LD_LIBRARY_PATH="$go2_nav2_prefix/lib:$go2_nav2_root/usr/lib:$go2_nav2_root/usr/lib/$(uname -m)-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export ROS_LOG_DIR="${ROS_LOG_DIR:-$go2_workspace/log/navigation_stage_c/ros}"
mkdir -p "$ROS_LOG_DIR" || return 1
unset go2_workspace go2_nav2_root go2_nav2_prefix
