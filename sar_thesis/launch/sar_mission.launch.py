#!/usr/bin/env python3
"""Launch the SAR demo: mission FSM node + YOLO detection node.

Prerequisites (running separately):
  1. Gazebo world:   gz sim -r src/ardupilot_gazebo/worlds/iris_hilly_sar_terrain.sdf
  2. ArduPilot SITL + micro_ros_agent: ardupilot_sitl sitl_dds_udp.launch.py
     (-> /ap/... services and topics)
  3. Camera + clock bridge: scripts/camera_bridge.sh (-> /camera/image)
See the repository README for the full commands.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_yolo = LaunchConfiguration("use_yolo")
    model_path = LaunchConfiguration("model_path")

    mission = Node(
        package="sar_thesis",
        executable="sar_mission_node",
        name="sar_mission_node",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "takeoff_alt_agl": 10.0,
            "trigger_conf": 0.40,
            "confirm_conf": 0.50,
            "verify_duration": 5.0,
            "min_verif_detections": 3,
        }],
    )

    yolo = Node(
        package="sar_thesis",
        executable="yolo_detection_node",
        name="yolo_detection_node",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "model_path": model_path,
            "image_topic": "/camera/image",
            "confidence": 0.35,
            "process_every_n": 2,
            "debug_every_n": 1,
            "imgsz": 960,
        }],
        condition=IfCondition(use_yolo),
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_yolo", default_value="true"),
        DeclareLaunchArgument(
            "model_path", default_value="yolov8n-pose.pt",
            description="YOLOv8 weights; the bare name is auto-downloaded "
                        "by ultralytics on first run"),
        mission,
        yolo,
    ])
