#!/usr/bin/env python3
"""Chase-camera recorder for the demo video.

Moves the `chase_cam` model (docker/chase_cam_model.sdf) behind the drone
with the world's set_pose service, and writes the camera's frames to an MP4
at a constant wall-clock frame rate (same timeline as record_debug_view.py).

Usage:  python3 chase_recorder.py OUTPUT.mp4 [FPS] [WORLD] [MODEL]
Stop with SIGINT / SIGTERM.
"""
import math
import signal
import sys
import threading
import time

import cv2
import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

OUT = sys.argv[1]
FPS = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
WORLD = sys.argv[3] if len(sys.argv) > 3 else "iris_hilly_sar"
MODEL = sys.argv[4] if len(sys.argv) > 4 else "iris_sar"
OFFSET = (-4.5, -4.5, 2.0)   # camera position relative to the drone, world frame (m)
AIM_UP = 1.0                 # look this far above the drone, so the horizon stays in view
ALPHA = 0.3                  # smoothing of the followed position per update

lock = threading.Lock()
state = {"target": None, "frame": None}


def on_pose(msg):
    for p in msg.pose:
        if p.name == MODEL:
            with lock:
                state["target"] = (p.position.x, p.position.y, p.position.z)
            return


def on_image(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]
    with lock:
        state["frame"] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)


def look_at_quat(cam, tgt):
    dx, dy, dz = (t - c for t, c in zip(tgt, cam))
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))   # positive = looking down
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


def main():
    node = Node()
    node.subscribe(Pose_V, f"/world/{WORLD}/pose/info", on_pose)
    node.subscribe(Image, "/chase_cam", on_image)
    writer = None
    smooth = None
    running = [True]
    signal.signal(signal.SIGTERM, lambda *_: running.__setitem__(0, False))
    signal.signal(signal.SIGINT, lambda *_: running.__setitem__(0, False))
    t0 = time.time()
    print(f"recording to {OUT} (start_epoch={t0:.3f})", flush=True)
    n = 0
    while running[0]:
        with lock:
            target, frame = state["target"], state["frame"]
        if target is not None:
            smooth = target if smooth is None else tuple(
                s + ALPHA * (t - s) for s, t in zip(smooth, target))
            cam = tuple(s + o for s, o in zip(smooth, OFFSET))
            q = look_at_quat(cam, (smooth[0], smooth[1], smooth[2] + AIM_UP))
            req = Pose()
            req.name = "chase_cam"
            req.position.x, req.position.y, req.position.z = cam
            req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = q
            node.request(f"/world/{WORLD}/set_pose", req, Pose, Boolean, 200)
        if frame is not None:
            if writer is None:
                h, w = frame.shape[:2]
                writer = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (w, h))
            writer.write(frame)
        n += 1
        time.sleep(max(0.0, t0 + n / FPS - time.time()))
    if writer is not None:
        writer.release()


if __name__ == "__main__":
    main()
