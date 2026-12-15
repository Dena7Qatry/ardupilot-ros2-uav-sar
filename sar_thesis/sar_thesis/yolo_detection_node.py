#!/usr/bin/env python3
"""
YOLOv8-Pose detection node.

Subscribes to the gimbal camera image (bridged from Gazebo), runs a
pretrained YOLOv8n-pose model on every Nth frame, and publishes person
detections as vision_msgs/Detection2DArray on /sar/detections.

The sar_mission_node consumes that topic: a detection above its trigger
confidence interrupts the lawnmower search for the verification phase.

Topics:
  in:  /camera/image            sensor_msgs/Image   (from ros_gz_bridge)
  out: /sar/detections          vision_msgs/Detection2DArray
  out: /sar/debug_image         sensor_msgs/Image   (annotated, optional)

Requires:  pip install ultralytics   (brings torch; CPU inference is
fine for yolov8n-pose at a few Hz).
"""

import os
os.environ["CUDA_VISIBLE_DEVICES"] = "-1"   # CPU-only: no CUDA/NVML probing

import warnings
warnings.filterwarnings("ignore", message=".*Can't initialize NVML.*")
warnings.filterwarnings("ignore", message=".*CUDA initialization.*")

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, \
    ObjectHypothesisWithPose

try:
    from ultralytics import YOLO
except ImportError as exc:
    raise SystemExit(
        "ultralytics is not installed. Run:  pip install ultralytics"
    ) from exc

import cv_bridge


class YoloDetectionNode(Node):
    """Run YOLOv8-pose on the camera stream and publish detections."""

    def __init__(self):
        super().__init__("yolo_detection_node")

        # ------------------------------------------------------
        # Parameters
        # ------------------------------------------------------
        self.declare_parameter(
            "model_path", "yolov8n-pose.pt")
        self.declare_parameter("image_topic", "/camera/image")
        self.declare_parameter("detections_topic", "/sar/detections")
        self.declare_parameter("confidence", 0.35)   # publish threshold
        self.declare_parameter("iou", 0.45)
        self.declare_parameter("process_every_n", 2)  # 1 = every frame
        # Inference resolution: the model is blind to small aerial targets
        # at the default 640; 960 px detects a lying person at 10 m (conf
        # ~0.55, ~0.9 s/frame on CPU). Empirically established.
        self.declare_parameter("imgsz", 960)
        # debug overlay is expensive (draw + encode + publish); throttle it
        self.declare_parameter("debug_every_n", 4)

        model_path = self.get_parameter("model_path").value
        image_topic = self.get_parameter("image_topic").value
        det_topic = self.get_parameter("detections_topic").value
        self.conf = self.get_parameter("confidence").value
        self.iou = self.get_parameter("iou").value
        self.every_n = max(1, int(self.get_parameter("process_every_n").value))
        self.imgsz = int(self.get_parameter("imgsz").value)
        self.debug_every_n = max(1, int(self.get_parameter("debug_every_n").value))

        # ------------------------------------------------------
        # Model
        # ------------------------------------------------------
        self.get_logger().info(f"Loading YOLOv8 model: {model_path}")
        self.model = YOLO(model_path)

        # ------------------------------------------------------
        # ROS I/O
        # ------------------------------------------------------
        self._bridge = cv_bridge.CvBridge()

        # Camera images from gz are best-effort; match that.
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=1)
        self._img_sub = self.create_subscription(
            Image, image_topic, self._image_cb, qos_sensor)

        self._det_pub = self.create_publisher(Detection2DArray, det_topic, 10)
        self._dbg_pub = self.create_publisher(Image, "/sar/debug_image", 10)

        self._frame_count = 0
        self._proc_count = 0
        self._last_results = None

        self.get_logger().info(
            f"YOLO node ready: '{image_topic}' -> '{det_topic}' "
            f"(conf>={self.conf}, every {self.every_n} frame(s))")

    # ========================================================
    # Inference
    # ========================================================

    def _image_cb(self, msg: Image):
        """Convert, run YOLO, publish detections."""
        self._frame_count += 1
        if (self._frame_count - 1) % self.every_n != 0:
            # Still publish the last known detections so the mission
            # node's VERIFY phase sees a continuous stream.
            if self._last_results is not None:
                self._det_pub.publish(self._last_results)
            return

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:      # noqa: BLE001
            self.get_logger().error(f"cv_bridge failed: {e}")
            return

        # person = class 0 in the COCO-trained pose model
        self._proc_count += 1

        results = self.model.predict(
            frame, verbose=False, conf=self.conf, iou=self.iou,
            imgsz=self.imgsz, classes=[0])

        det_array = Detection2DArray()
        det_array.header = msg.header

        annotated = None
        for result in results:
            boxes = result.boxes
            if boxes is None:
                continue
            if self._proc_count % self.debug_every_n == 0:
                annotated = result.plot()   # boxes + keypoints
            for box in boxes:
                det = Detection2D()
                det.header = msg.header
                xyxy = box.xyxy[0].tolist()   # x1, y1, x2, y2 pixels
                det.bbox.center.position.x = (xyxy[0] + xyxy[2]) / 2.0
                det.bbox.center.position.y = (xyxy[1] + xyxy[3]) / 2.0
                det.bbox.size_x = xyxy[2] - xyxy[0]
                det.bbox.size_y = xyxy[3] - xyxy[1]
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = "person"
                hyp.hypothesis.score = float(box.conf[0])
                det.results.append(hyp)
                det_array.detections.append(det)

        self._last_results = det_array
        self._det_pub.publish(det_array)

        if annotated is not None:
            try:
                dbg = self._bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                dbg.header = msg.header
                self._dbg_pub.publish(dbg)
            except Exception as e:      # noqa: BLE001
                self.get_logger().warn(f"debug image failed: {e}")

        if det_array.detections:
            best = max(float(d.results[0].hypothesis.score)
                       for d in det_array.detections)
            self.get_logger().info(
                f"{len(det_array.detections)} person(s), "
                f"best conf {best:.2f}",
                throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
