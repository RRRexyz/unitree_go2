source scripts/relocalization_env.bash || exit 1
ros2 launch btc_desc btc_relocalization.launch.py params_file:=src/btc_desc/config/relocalization_t1.yaml
