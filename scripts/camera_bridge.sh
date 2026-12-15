#!/bin/bash
# Camera + clock bridge: Gazebo -> ROS 2 (SAR pipeline).
# Usage:  bash camera_bridge.sh            (workspace defaults to ~/ardu_ws; override with ARDU_WS=...)
# Requires Gazebo running with iris_hilly_sar_terrain.sdf.
source "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash" 2>/dev/null

CAM=/world/iris_hilly_sar/model/iris_sar/link/camera_mount_link/sensor/camera/image

ros2 run ros_gz_bridge parameter_bridge \
  "${CAM}@sensor_msgs/msg/Image[gz.msgs.Image" \
  "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
  --ros-args -r "${CAM}:=/camera/image"
