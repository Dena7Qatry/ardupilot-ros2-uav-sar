#!/bin/bash
# Runs inside the uav-sar container: executes the README "Run" terminals
# (Gazebo, SITL, camera bridge, mission) in the background on a virtual
# display, and records the Gazebo view + onboard camera view.
#
# Output: /out/logs/*.log, /out/gazebo.mp4, /out/onboard.mp4, /out/times.txt

OUT=/out; mkdir -p $OUT/logs
LOG=$OUT/logs
RECORD=${RECORD:-1}
TIMEOUT_MIN=${TIMEOUT_MIN:-60}
RES=${RES:-1920x1080}
# MODE=readme : run the README commands exactly (single `gz sim`, MAVProxy console)
# MODE=record : same pipeline for the demo video: Gazebo server renders headless on
#               the GPU, no GUI / MAVProxy console; a chase camera added to a copy of
#               the world (docker/chase_cam_model.sdf) follows the drone
MODE=${MODE:-readme}

cd ~/ardu_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

which xdotool >/dev/null || (sudo apt-get update -qq && sudo apt-get install -y -qq xdotool >/dev/null)

export DISPLAY=:99
Xvfb :99 -screen 0 ${RES}x24 +extension GLX +render -noreset > $LOG/xvfb.log 2>&1 &
sleep 2

pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 5; pkill -f "gz sim"; pkill -f arducopter; pkill -f mavproxy; }
trap cleanup EXIT

stamp() { echo "$1 $(date +%s.%N)" >> $OUT/times.txt; echo "[$(date +%T)] $1"; }

# ---- Terminal 1: Gazebo ------------------------------------------------------
stamp gazebo_start
WORLD=src/ardupilot_gazebo/worlds/iris_hilly_sar_terrain.sdf
if [ "$MODE" = record ]; then
  # same world + a chase camera model (recording only); server renders headless on the GPU, no GUI
  python3 - $WORLD ~/ardupilot-ros2-uav-sar/docker/chase_cam_model.sdf /tmp/iris_hilly_sar_record.sdf <<'PY'
import sys; w = open(sys.argv[1]).read(); m = open(sys.argv[2]).read(); i = w.rindex("</world>")
open(sys.argv[3], "w").write(w[:i] + m + w[i:])
PY
  env -u DISPLAY gz sim -v4 -r -s --headless-rendering /tmp/iris_hilly_sar_record.sdf > $LOG/t1_gazebo.log 2>&1 &
  pids+=($!)
  CONSOLE=False
else
  gz sim -v4 -r $WORLD > $LOG/t1_gazebo.log 2>&1 &
  pids+=($!)
  CONSOLE=True
fi
for i in $(seq 120); do gz topic -l 2>/dev/null | grep -q camera_mount_link && break; sleep 2; done
gz topic -l | grep -q camera_mount_link || { echo "FAIL: Gazebo camera topic not up"; exit 1; }
stamp gazebo_ready

# ---- Terminal 2: SITL + micro_ros_agent + MAVProxy ---------------------------
ros2 launch ardupilot_sitl sitl_dds_udp.launch.py \
  transport:=udp4 \
  synthetic_clock:=True \
  wipe:=False \
  model:=JSON \
  speedup:=1 \
  slave:=0 \
  instance:=0 \
  defaults:=$(ros2 pkg prefix ardupilot_sitl)/share/ardupilot_sitl/config/default_params/copter.parm,$(ros2 pkg prefix ardupilot_sitl)/share/ardupilot_sitl/config/default_params/dds_udp.parm,$HOME/ardu_ws/sar_frame.parm \
  sim_address:=127.0.0.1 \
  master:=tcp:127.0.0.1:5760 \
  sitl:=127.0.0.1:5501 \
  console:=$CONSOLE \
  map:=False > $LOG/t2_sitl.log 2>&1 &
pids+=($!)

# ---- Terminal 3: camera + clock bridge ---------------------------------------
bash ~/ardu_ws/camera_bridge.sh > $LOG/t3_bridge.log 2>&1 &
pids+=($!)

# ---- Terminal 4: sanity checks -------------------------------------------------
for i in $(seq 90); do ros2 service list 2>/dev/null | grep -q /ap/arm_motors && break; sleep 2; done
ros2 service list | grep /ap/ | tee $LOG/t4_services.txt
grep -q /ap/arm_motors $LOG/t4_services.txt || { echo "FAIL: /ap services missing"; exit 1; }
timeout 15 ros2 topic hz /camera/image 2>&1 | tail -3 | tee $LOG/t4_camera_hz.txt
stamp sitl_ready

# ---- Gazebo GUI (readme mode): maximise window and follow the drone -------------
if [ "$MODE" != record ]; then
  WID=$(xdotool search --name "Gazebo Sim" 2>/dev/null | head -1)
  [ -n "$WID" ] && xdotool windowmove "$WID" 0 0 windowsize "$WID" ${RES%x*} ${RES#*x}
  gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: "iris_sar"' > $LOG/follow.log 2>&1
  gz service -s /gui/follow/offset --reqtype gz.msgs.Vector3d --reptype gz.msgs.Boolean --timeout 3000 --req 'x: -7, y: -7, z: 5' >> $LOG/follow.log 2>&1
fi

# ---- Recording -------------------------------------------------------------------
if [ "$RECORD" = 1 ]; then
  stamp record_start
  if [ "$MODE" = record ]; then
    python3 ~/ardupilot-ros2-uav-sar/scripts/chase_recorder.py $OUT/gazebo.mp4 15 > $LOG/chase_rec.log 2>&1 &
  else
    ffmpeg -loglevel error -y -f x11grab -framerate 15 -video_size $RES -i :99 \
           -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p $OUT/gazebo.mp4 > $LOG/ffmpeg.log 2>&1 &
  fi
  FF=$!
  python3 ~/ardupilot-ros2-uav-sar/scripts/record_debug_view.py $OUT/onboard.mp4 15 > $LOG/onboard_rec.log 2>&1 &
  REC=$!
fi

# ---- Terminal 5: mission + YOLO ----------------------------------------------------
stamp mission_start
ros2 launch sar_thesis sar_mission.launch.py > $LOG/t5_mission.log 2>&1 &
pids+=($!)

# ---- wait for mission end ------------------------------------------------------------
END=$(( $(date +%s) + TIMEOUT_MIN * 60 ))
while [ $(date +%s) -lt $END ]; do
  grep -q "Mission complete" $LOG/t5_mission.log && break
  sleep 5
done
if grep -q "Mission complete" $LOG/t5_mission.log; then
  stamp mission_complete; echo "RESULT: mission complete"
  # keep recording until touchdown (altitude within 0.5 m of the 584 m ground origin), max 10 min
  for i in $(seq 120); do
    alt=$(timeout 10 ros2 topic echo --once /ap/geopose/filtered 2>/dev/null | awk '/altitude:/{print $2; exit}')
    [ -n "$alt" ] && python3 -c "import sys; sys.exit(0 if $alt < 584.5 else 1)" && break
    sleep 5
  done
  stamp landed; sleep 8
else
  stamp timeout; echo "RESULT: TIMEOUT"
fi
ros2 topic echo --once /ap/geopose/filtered > $LOG/final_pose.txt 2>&1 &
sleep 5

if [ "$RECORD" = 1 ]; then
  kill -INT $FF; kill -TERM $REC; wait $FF $REC 2>/dev/null
  stamp record_stop
fi
grep -E "victim|VICTIM|Mission complete|report" $LOG/t5_mission.log | tail -20
