# Reproducible environment for the SAR simulation:
# Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic + ArduPilot SITL + this project.
# Every RUN step mirrors a step of the README "Running the simulation" section.
#
# Build (from the repository root):
#   docker build -t uav-sar -f docker/Dockerfile .
# Run: see docker/run.sh
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
ARG UID=1000
RUN apt-get update && apt-get install -y --no-install-recommends \
      sudo wget curl lsb-release gnupg git \
      python3-vcstool python3-rosdep python3-colcon-common-extensions python3-pip default-jre \
      ffmpeg xvfb x11-utils xdotool \
    && rm -rf /var/lib/apt/lists/*
RUN (userdel -r ubuntu 2>/dev/null || true) \
 && useradd -m -u ${UID} -s /bin/bash user \
 && echo "user ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/user
USER user
WORKDIR /home/user
SHELL ["/bin/bash", "-c"]
ENV GZ_VERSION=harmonic

# --- README step 1: Gazebo Harmonic --------------------------------------
RUN sudo wget -q https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null \
 && sudo apt-get update && sudo apt-get install -y gz-harmonic && sudo rm -rf /var/lib/apt/lists/*

# --- README step 1: workspace + upstream sources --------------------------
RUN mkdir -p ~/ardu_ws/src && cd ~/ardu_ws \
 && vcs import --recursive --input https://raw.githubusercontent.com/ArduPilot/ardupilot_gz/main/ros2_gz.repos src

# --- README step 1: rosdep -------------------------------------------------
RUN sudo wget -q https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list \
      -O /etc/ros/rosdep/sources.list.d/00-gazebo.list \
 && sudo apt-get update && rosdep update \
 && source /opt/ros/humble/setup.bash \
 && rosdep install --from-paths ~/ardu_ws/src --ignore-src -r -y \
 && sudo rm -rf /var/lib/apt/lists/*

# --- README step 1: ArduPilot prerequisites --------------------------------
RUN cd ~/ardu_ws/src/ardupilot && USER=user Tools/environment_install/install-prereqs-ubuntu.sh -y \
 && sudo rm -rf /var/lib/apt/lists/*

# --- README step 1: Micro-XRCE-DDS-Gen ------------------------------------
RUN cd ~/ardu_ws \
 && git clone --recurse-submodules https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git \
 && cd Micro-XRCE-DDS-Gen && ./gradlew assemble \
 && echo "export PATH=\$PATH:$PWD/scripts" >> ~/.bashrc
ENV PATH=/home/user/ardu_ws/Micro-XRCE-DDS-Gen/scripts:/home/user/.local/bin:$PATH

# --- README step 1: Python tools --------------------------------------------
RUN python3 -m pip install -U MAVProxy pexpect ultralytics "numpy<2" "opencv-python<4.10" \
 && sudo apt-get update \
 && sudo apt-get install -y ros-humble-rqt-image-view ros-humble-vision-msgs ros-humble-cv-bridge \
 && sudo rm -rf /var/lib/apt/lists/*

# --- README step 2: add this project ----------------------------------------
COPY --chown=user:user . /home/user/ardupilot-ros2-uav-sar
RUN bash ~/ardupilot-ros2-uav-sar/scripts/install_into_workspace.sh ~/ardu_ws

# --- README step 3: build -----------------------------------------------------
RUN cd ~/ardu_ws && source /opt/ros/humble/setup.bash \
 && colcon build --packages-up-to ardupilot_sitl ardupilot_gazebo ardupilot_gz_bringup sar_thesis --parallel-workers 4

RUN echo "source /opt/ros/humble/setup.bash && source ~/ardu_ws/install/setup.bash" >> ~/.bashrc
WORKDIR /home/user/ardu_ws
