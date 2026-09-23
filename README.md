# ArduPilot–ROS 2 Autonomous UAV Search and Rescue

Code accompanying the master's dissertation "Autonomous UAV Search and Rescue: An Integrated ROS 2, Gazebo and ArduPilot SITL Pipeline with YOLO-Based Human Detection" (Berlin School of Business & Innovation, M.Sc. Artificial Intelligence – Robotics Concentration, 2026).


## Overview

An autonomous UAV search-and-rescue pipeline built on:

* ArduPilot (Copter firmware, SITL) for flight control, connected to ROS 2 via the AP_DDS interface
* Gazebo (gz-sim) for physics and sensor simulation, including a custom hilly search-and-rescue world
* ROS 2 as the middleware layer, with two decoupled nodes:
  - a mission node implementing a finite state machine for takeoff, boustrophedon-pattern search, detection-triggered verification, victim reporting, and return-to-home
  - a perception node running a pretrained YOLOv8n-pose model on the simulated gimbal camera feed
* Python (rclpy) throughout the ROS 2 layeron (rclpy) throughout the ROS 2 layer
