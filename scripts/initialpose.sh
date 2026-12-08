# 零时间戳使用首个同步帧的里程计，发布时保持机器人静止。
ros2 topic pub --once --qos-reliability reliable --qos-durability volatile \
  /initialpose geometry_msgs/msg/PoseWithCovarianceStamped '
header:
  frame_id: map
  stamp: {sec: 0, nanosec: 0}
pose:
  pose:
    position: {x: 1.0, y: 2.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
'
