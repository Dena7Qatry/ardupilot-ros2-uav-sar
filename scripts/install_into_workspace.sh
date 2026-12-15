#!/bin/bash
# Copy this project's files into an ArduPilot ROS 2 / Gazebo workspace.
#
# Usage:  bash scripts/install_into_workspace.sh [WORKSPACE]   (default: ~/ardu_ws)
#
#  * sar_thesis/                -> WORKSPACE/src/sar_thesis            (ROS 2 package)
#  * gazebo/worlds/*            -> WORKSPACE/src/ardupilot_gazebo/worlds/
#  * gazebo/models/*            -> WORKSPACE/src/ardupilot_gazebo/models/
#      (hilly_terrain + person_standing are new; the iris/gimbal model.sdf files
#       overwrite the upstream ones: fixed nadir camera + model:// URIs)
#  * config/sar_frame.parm      -> WORKSPACE/sar_frame.parm
#  * scripts/camera_bridge.sh   -> WORKSPACE/camera_bridge.sh
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${1:-$HOME/ardu_ws}"
GZ="$WS/src/ardupilot_gazebo"

[ -d "$GZ" ] || { echo "ERROR: $GZ not found - set up the ArduPilot workspace first (see README)."; exit 1; }

rm -rf "$WS/src/sar_thesis"
cp -r "$REPO/sar_thesis" "$WS/src/sar_thesis"
cp -r "$REPO/gazebo/worlds/." "$GZ/worlds/"
cp -r "$REPO/gazebo/models/." "$GZ/models/"
cp "$REPO/config/sar_frame.parm" "$WS/sar_frame.parm"
cp "$REPO/scripts/camera_bridge.sh" "$WS/camera_bridge.sh"
echo "Installed into $WS. Next: cd $WS && colcon build --packages-up-to ardupilot_sitl ardupilot_gazebo sar_thesis"
