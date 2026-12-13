source scripts/relocalization_env.bash || exit 1
exec ros2 launch prior_map_localization rviz_relocalization.launch.py
