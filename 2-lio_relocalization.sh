source scripts/relocalization_env.bash || exit 1
ros2 launch fast_lio mapping.launch.py config_file:=mid360_localization.yaml rviz:=false
