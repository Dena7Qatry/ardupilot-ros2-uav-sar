#!/usr/bin/env python3
"""Record the onboard view for the demo video.

Writes an MP4 at a constant wall-clock frame rate that shows the latest
/sar/debug_image (YOLO detections) or /camera/image, with a text panel of
the mission node's log lines and victim reports underneath.

Usage:  python3 record_debug_view.py OUTPUT.mp4 [FPS]
Stop with Ctrl+C / SIGINT / SIGTERM.
"""
import collections
import json
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

W, H_IMG, H_TXT = 640, 480, 200


class Recorder(Node):
    def __init__(self, out, fps):
        super().__init__("demo_recorder")
        self.bridge = CvBridge()
        self.frame = np.zeros((H_IMG, W, 3), np.uint8)
        self.have_debug = False
        self.lines = collections.deque(maxlen=7)
        self.reports = []
        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "/sar/debug_image", self.on_debug, 10)
        self.create_subscription(Image, "/camera/image", self.on_cam, be)
        self.create_subscription(Log, "/rosout", self.on_log, 50)
        self.create_subscription(String, "/sar/victim_report", self.on_report, 10)
        self.writer = cv2.VideoWriter(
            out, cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H_IMG + H_TXT))
        self.t0 = time.time()
        self.get_logger().info(f"recording to {out} (start_epoch={self.t0:.3f})")
        self.create_timer(1.0 / fps, self.write)

    def _img(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        return cv2.resize(img, (W, H_IMG))

    def on_debug(self, msg):
        self.have_debug = True
        self.frame = self._img(msg)

    def on_cam(self, msg):
        if not self.have_debug:
            self.frame = self._img(msg)

    def on_log(self, msg):
        if msg.name in ("sar_mission_node",):
            self.lines.append(msg.msg[:95])

    def on_report(self, msg):
        try:
            r = json.loads(msg.data)
            self.reports.append(
                f"VICTIM #{len(self.reports) + 1}: lat {r['latitude']:.6f} "
                f"lon {r['longitude']:.6f}  conf {r['confidence']:.2f}")
        except (ValueError, KeyError):
            pass

    def write(self):
        panel = np.full((H_TXT, W, 3), 20, np.uint8)
        y = 18
        for line in list(self.lines):
            cv2.putText(panel, line, (6, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                        (220, 220, 220), 1, cv2.LINE_AA)
            y += 18
        for rep in self.reports[-3:]:
            y += 4
            cv2.putText(panel, rep, (6, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (80, 220, 255), 1, cv2.LINE_AA)
            y += 18
        top = self.frame.copy()
        cv2.putText(top, "Onboard camera  |  YOLOv8n-pose", (8, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        self.writer.write(np.vstack([top, panel]))


def main():
    out = sys.argv[1]
    fps = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
    rclpy.init()
    node = Recorder(out, fps)
    stop = lambda *_: (_ for _ in ()).throw(KeyboardInterrupt)
    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.writer.release()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
