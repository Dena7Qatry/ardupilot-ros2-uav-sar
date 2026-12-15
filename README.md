# ArduPilot–ROS 2 Autonomous UAV Search and Rescue

Code, simulation world and report for the MSc dissertation:

> **Vision-Based Autonomous UAV Search and Rescue with ArduPilot SITL and ROS 2: Integration of Person Detection, Mission Verification and Victim Localisation**
> Dena Qatry — MSc Artificial Intelligence, Berlin School of Business and Innovation (BSBI) / University for the Creative Arts (UCA), 2026
> Supervisor: Dr. Abhilash Bandam

📄 **Full report:** [`docs/QATRY_Dissertation_BSBI_UCA.pdf`](docs/QATRY_Dissertation_BSBI_UCA.pdf)

---

## Demo

<!-- VIDEO -->
![Demo preview: the UAV searching, verifying a detection and reporting a victim](media/demo_preview.gif)

▶️ **[Download the full demo video (2:38, MP4)](https://github.com/Dena7Qatry/ardupilot-ros2-uav-sar/raw/main/media/sar_demo.mp4)**: a time-lapse of the whole mission. The main view is a chase camera. The top-right inset shows the onboard camera with YOLOv8n-pose detections and the live mission log.

The UAV autonomously takes off, flies a 12-waypoint lawnmower search over hilly terrain, pauses to verify YOLOv8n-pose person detections, publishes geo-located victim reports, returns home and lands — with no manual intervention.

---

## Overview

An end-to-end autonomous search-and-rescue pipeline, fully in simulation:

| Layer | Technology |
|---|---|
| Flight control | ArduPilot Copter (SITL), connected to ROS 2 through **AP_DDS** (micro-ROS agent, `/ap/...` services & topics) |
| Physics & sensors | **Gazebo Harmonic** with a custom hilly SAR world, 3 victims at known ground-truth positions, and a body-fixed nadir camera on the Iris quadcopter |
| Middleware | **ROS 2 Humble** |
| Mission | `sar_mission_node` — non-blocking finite state machine |
| Perception | `yolo_detection_node` — pretrained **YOLOv8n-pose** on the simulated camera feed (CPU) |

```
 Gazebo (iris_hilly_sar_terrain.sdf)
   │  camera image + clock                 ▲ JSON/UDP physics
   ▼  (ros_gz_bridge)                      │
 /camera/image ──► yolo_detection_node     ArduPilot SITL (Copter) ◄─ AP_DDS ─► micro_ros_agent
                        │ /sar/detections                                         │ /ap/arm_motors, /ap/mode_switch,
                        ▼                                                         │ /ap/experimental/takeoff,
                  sar_mission_node  ◄───────────── /ap/geopose/filtered ──────────┤ /ap/cmd_gps_pose
                        │  ─────────────── waypoints / services ─────────────────►┘
                        ▼
                 /sar/victim_report (JSON: lat, lon, confidence, detections)
```

### Mission state machine

```
WAIT_FOR_SERVICES → ARM → GUIDED → TAKEOFF → CLIMB
  → SEARCH (lawnmower, one waypoint at a time)
      └─ detection ≥ trigger_conf → VERIFY (hover, accumulate evidence)
            ├─ enough evidence → REPORT (estimate victim lat/lon, publish, resume SEARCH)
            └─ otherwise       → resume SEARCH
  → RETURN_HOME → LAND
```

### Key results (final mission, from Chapter 4)

* Fully autonomous take-off, 12-waypoint search, verification, reporting, return-to-home and landing — all waypoints reached within the 3 m acceptance radius.
* 6 detection-triggered verifications → 3 confirmed victim reports, 3 rejected candidates.
* Localisation error of reports vs. ground truth: **≈ 5.0 – 6.4 m** (nadir-camera projection assumption); 2 of 3 victims located, one victim reported twice.
* Raising altitude from 10 m to 15 m reduced detection coverage; 2× digital zoom increased confidence but reduced effective search coverage.

**Reproduction runs (Dec 2026, clean Docker container, CPU-only, ~17–24 % real-time factor):** the full mission completed autonomously in both runs. All 12 waypoints were reached within 1.8–2.9 m and the drone returned to within 2.2 m of home. Run 1 located all 3 victims and run 2 located 2 of 3. Localisation errors were 3–11 m, with more duplicate reports of the same victim than in the thesis run. The slower simulation increases the lag between camera frames and drone pose, which affects the nadir-projection localisation discussed in Chapter 4.

---

## Repository structure

```
.
├── sar_thesis/                  ROS 2 (ament_python) package
│   ├── sar_thesis/sar_mission_node.py     mission FSM, lawnmower search, verification, localisation
│   ├── sar_thesis/yolo_detection_node.py  YOLOv8n-pose → vision_msgs/Detection2DArray
│   └── launch/sar_mission.launch.py       launches both nodes
├── gazebo/
│   ├── worlds/iris_hilly_sar_terrain.sdf  ★ final SAR world (terrain, trees, rocks, debris, 3 victims)
│   ├── worlds/make_hilly_sar_*.py         scripts that generated the heightmap / terrain mesh
│   ├── worlds/*.sdf                       earlier world iterations
│   └── models/
│       ├── hilly_terrain/                 terrain mesh model (new)
│       ├── person_standing/               victim model (Gazebo Fuel, see credits)
│       └── iris_with_gimbal/ …            modified upstream model.sdf files (see below)
├── config/
│   ├── sar_frame.parm                     ArduPilot params: X-frame quad, DDS enabled
│   └── sitl_params_final_run.parm         full parameter dump from the final run (reference)
├── scripts/
│   ├── install_into_workspace.sh          copies everything into ~/ardu_ws
│   ├── camera_bridge.sh                   Gazebo → ROS 2 camera + clock bridge
│   └── record_debug_view.py, chase_recorder.py, make_demo_video.sh   demo-video recording tools
├── docker/                                Dockerfile + scripts that run the whole mission headless
├── docs/QATRY_Dissertation_BSBI_UCA.pdf   dissertation report
├── media/                                 demo video
├── archive/                               earlier development versions of the nodes
└── ros2_gz.repos                          upstream repositories used for the workspace
```

**Changes to upstream `ardupilot_gazebo` models**

* `iris_with_gimbal/model.sdf` — adds a rigid, body-fixed **nadir camera** (`camera_mount_link`, 640×480, HFOV 1.0 rad). The stock gimbal retracts after arming (no gimbal params configured), so its camera never looks at the ground in flight.
* `gimbal_small_3d/model.sdf` — gimbal camera sensor removed (replaced by the one above).
* `iris_with_standoffs`, `gimbal_small_2d`, `gimbal_small_3d` — mesh URIs changed from `package://ardupilot_gazebo/...` to `model://...` so they resolve when launching `gz sim` directly.

---

## Running the simulation

Developed on **Ubuntu 22.04**, **ROS 2 Humble**, **Gazebo Harmonic**, ArduPilot `master` (Sept 2026). CPU-only is fine.
The steps below were re-verified from scratch in December 2026 in a clean Ubuntu 22.04 container ([`docker/Dockerfile`](docker/Dockerfile) runs them one by one): the full mission — take-off, 12-waypoint search, verification, victim reports, return-to-home and landing — completes autonomously.

### Quick start with Docker (any Linux host, e.g. Ubuntu 24.04)

```bash
git clone https://github.com/Dena7Qatry/ardupilot-ros2-uav-sar.git && cd ardupilot-ros2-uav-sar
docker build -t uav-sar -f docker/Dockerfile .      # ~30-60 min: installs and builds everything below
bash docker/run.sh                                   # runs the whole mission headless; logs + videos in ./demo_output
docker run -it --rm --device /dev/dri -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix uav-sar bash   # interactive shell with GUI (run `xhost +local:` first)
```

`docker/run.sh` executes the terminals of step 4 automatically (`MODE=record bash docker/run.sh` is the variant used to record the demo video).

### 1. Set up the ArduPilot ROS 2 + Gazebo workspace (once)

This follows the official ArduPilot guides — refer to them if anything has changed:
[ROS 2](https://ardupilot.org/dev/docs/ros2.html) · [ROS 2 with Gazebo](https://ardupilot.org/dev/docs/ros2-gazebo.html).

```bash
# ROS 2 Humble must already be installed: https://docs.ros.org/en/humble/Installation.html
sudo apt install -y python3-vcstool python3-rosdep python3-colcon-common-extensions default-jre git
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic && echo "export GZ_VERSION=harmonic" >> ~/.bashrc

# Gazebo Harmonic (https://gazebosim.org/docs/harmonic/install_ubuntu)
sudo wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update && sudo apt install -y gz-harmonic

# Workspace + upstream sources
mkdir -p ~/ardu_ws/src && cd ~/ardu_ws
vcs import --recursive --input https://raw.githubusercontent.com/ArduPilot/ardupilot_gz/main/ros2_gz.repos src

# Gazebo Harmonic rosdep keys + dependencies
sudo wget https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list \
     -O /etc/ros/rosdep/sources.list.d/00-gazebo.list
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# ArduPilot build prerequisites (log out / in afterwards)
cd ~/ardu_ws/src/ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y

# Micro-XRCE-DDS-Gen (needed to build AP_DDS)
cd ~/ardu_ws
git clone --recurse-submodules https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git
cd Micro-XRCE-DDS-Gen && ./gradlew assemble
echo "export PATH=\$PATH:$PWD/scripts" >> ~/.bashrc && source ~/.bashrc

# Python tools
python3 -m pip install -U MAVProxy pexpect ultralytics "numpy<2" "opencv-python<4.10"   # pins: ROS 2 Humble cv_bridge needs NumPy 1.x / OpenCV 4
sudo apt install -y ros-humble-rqt-image-view ros-humble-vision-msgs ros-humble-cv-bridge
```

### 2. Add this project to the workspace

```bash
git clone https://github.com/Dena7Qatry/ardupilot-ros2-uav-sar.git ~/ardupilot-ros2-uav-sar
bash ~/ardupilot-ros2-uav-sar/scripts/install_into_workspace.sh ~/ardu_ws
```

### 3. Build

```bash
cd ~/ardu_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to ardupilot_sitl ardupilot_gazebo ardupilot_gz_bringup sar_thesis --parallel-workers 2
```

> The first build compiles ArduPilot SITL and takes a while. `--parallel-workers 2` keeps RAM usage manageable on a laptop.

### 4. Run (one terminal each)

In every new terminal first run:

```bash
cd ~/ardu_ws && source install/setup.bash
```

**Terminal 1 — Gazebo world**

```bash
gz sim -v4 -r src/ardupilot_gazebo/worlds/iris_hilly_sar_terrain.sdf
```

**Terminal 2 — ArduPilot SITL + micro-ROS agent + MAVProxy**

```bash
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
  console:=True \
  map:=False
```

> `sar_frame.parm` sets `FRAME_CLASS 1` / `FRAME_TYPE 1` (quad **X**, matching the Iris model) and `DDS_ENABLE 1`. Without it, the stock `copter.parm` uses `FRAME_TYPE 0` (plus).

**Terminal 3 — camera + clock bridge (Gazebo → ROS 2)**

```bash
bash ~/ardu_ws/camera_bridge.sh
```

**Terminal 4 — sanity checks (optional)**

```bash
ros2 service list | grep /ap/      # /ap/arm_motors, /ap/mode_switch, /ap/experimental/takeoff present?
ros2 topic hz /camera/image        # camera frames arriving?
```

**Terminal 5 — SAR mission + YOLO detection**

```bash
ros2 launch sar_thesis sar_mission.launch.py
# options: use_yolo:=false   model_path:=/path/to/yolov8n-pose.pt
```

The YOLOv8n-pose weights (`yolov8n-pose.pt`) are downloaded automatically by `ultralytics` on the first run.

**Terminal 6 — monitoring (optional)**

```bash
ros2 run rqt_image_view rqt_image_view     # pick /sar/debug_image for annotated detections
ros2 topic echo /sar/victim_report         # victim reports (JSON)
ros2 topic echo /ap/geopose/filtered       # UAV position
```

### Manual flight test (without the mission node)

```bash
ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch "{mode: 4}"          # GUIDED
ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors "{arm: true}"
ros2 service call /ap/experimental/takeoff ardupilot_msgs/srv/Takeoff "{alt: 10.0}"
```

### Main parameters (`launch/sar_mission.launch.py`)

| Node | Parameter | Value | Meaning |
|---|---|---|---|
| mission | `takeoff_alt_agl` | 10.0 m | search altitude |
| mission | `trigger_conf` | 0.40 | detection confidence that interrupts the search |
| mission | `confirm_conf` | 0.50 | best confidence required to confirm a victim |
| mission | `verify_duration` | 5.0 s | hover time spent verifying |
| mission | `min_verif_detections` | 3 | detections needed during verification |
| yolo | `confidence` | 0.35 | publish threshold |
| yolo | `imgsz` | 960 | inference resolution (small aerial targets are missed at 640) |
| yolo | `process_every_n` | 2 | run inference on every 2nd frame |

### Troubleshooting

* **`gz sim` can't find `model://...`**: make sure you `source install/setup.bash` (it sets `GZ_SIM_RESOURCE_PATH`), or `export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:~/ardu_ws/src/ardupilot_gazebo/models:~/ardu_ws/src/ardupilot_gazebo/worlds`.
* **No `/ap/...` services**: check `DDS_ENABLE 1` (in MAVProxy: `param show DDS_ENABLE`), then `reboot`.
* **No `/camera/image`**: Gazebo must be running the `iris_hilly_sar_terrain.sdf` world (the bridge topic is world/model specific).
* **`cv_bridge` errors after installing ultralytics**: ROS 2 Humble's `cv_bridge` is built against NumPy 1.x — `python3 -m pip install "numpy<2"`.
* **Stale parameters**: SITL keeps parameters between runs (`wipe:=False`). Use `wipe:=True` once to reset.

---

## Credits

* [ArduPilot](https://github.com/ArduPilot/ardupilot), [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo), [ardupilot_gz](https://github.com/ArduPilot/ardupilot_gz)
* [ros_gz](https://github.com/gazebosim/ros_gz), [micro-ROS Agent](https://github.com/micro-ROS/micro-ROS-Agent)
* [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics)
* `person_standing` model by Marina Kollmitz ([Gazebo Fuel, OpenRobotics](https://app.gazebosim.org/OpenRobotics/fuel/models/Standing%20person))

## Citation

```bibtex
@mastersthesis{qatry2026uavsar,
  author = {Qatry, Dena},
  title  = {Vision-Based Autonomous UAV Search and Rescue with ArduPilot SITL and ROS 2:
            Integration of Person Detection, Mission Verification and Victim Localisation},
  school = {Berlin School of Business and Innovation},
  year   = {2026},
  type   = {MSc Dissertation}
}
```
