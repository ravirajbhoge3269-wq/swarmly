#!/usr/bin/env python3
"""Continuous AprilTag detection test.

Shows tag ID and pixel error from center. Press Ctrl+C to stop.

Run:  /home/swarmly/all_about_swarmly/apriltag-env/bin/python3 apriltag_live.py
"""

import cv2
import signal
import sys
from pupil_apriltags import Detector

DEVICE = "/dev/video0"
WIDTH, HEIGHT = 640, 480   # native C270 resolution (no upscaling needed)
EXPOSURE = 100
GAIN = 200

running = True

def signal_handler(sig, frame):
    global running
    running = False

signal.signal(signal.SIGINT, signal_handler)

cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
cap.set(cv2.CAP_PROP_EXPOSURE, EXPOSURE)
cap.set(cv2.CAP_PROP_GAIN, GAIN)
# Try uncompressed YUYV to avoid MJPG corruption warnings
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))

detector = Detector(families="tag36h11", nthreads=4,
                    quad_decimate=1.5, refine_edges=1, decode_sharpening=0.5)

print("=== AprilTag Live Detection ===")
print("Camera:", DEVICE, f"{WIDTH}x{HEIGHT}")
print("Hold up a printed tag36h11 AprilTag to the camera.")
print("Press Ctrl+C to stop.\n")

frames = 0
tags_seen = 0

try:
    while running:
        ret, frame = cap.read()
        if not ret:
            continue
        frames += 1

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        tags = detector.detect(gray)

        if tags:
            tags_seen += 1
            for t in tags:
                cx, cy = map(int, t.center)
                err_x = cx - WIDTH // 2
                err_y = cy - HEIGHT // 2
                print(f"tag {t.tag_id}  err=({err_x:+4d},{err_y:+4d})")
except KeyboardInterrupt:
    pass
finally:
    cap.release()
    cv2.destroyAllWindows()
    elapsed = frames / 30.0 if frames > 0 else 0
    print(f"\nDone. Frames: {frames}, Tags seen: {tags_seen}")