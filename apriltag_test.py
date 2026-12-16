#!/usr/bin/env python3
"""Quick AprilTag detection test for Logitech C270 on /dev/video0.

Run:  source /home/swarmly/all_about_swarmly/apriltag-env/bin/activate
      python3 /home/swarmly/all_about_swarmly/apriltag_test.py
"""

import cv2
import time
from pupil_apriltags import Detector

DEVICE = "/dev/video0"
WIDTH, HEIGHT, FPS = 1920, 1080, 30
EXPOSURE = 100   # 0.1 ms units → 10 ms
GAIN = 200       # 0-255


def main():
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    # Manual exposure/gain for sharp frames while moving
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)   # 1 = manual
    cap.set(cv2.CAP_PROP_EXPOSURE, EXPOSURE)
    cap.set(cv2.CAP_PROP_GAIN, GAIN)

    detector = Detector(families="tag36h11", nthreads=4,
                        quad_decimate=1.5, refine_edges=1, decode_sharpening=0.5)

    t0 = time.time()
    frames = 0
    tag_found = False

    try:
        while time.time() - t0 < 5.0:
            ret, frame = cap.read()
            if not ret:
                time.sleep(0.01)
                continue
            frames += 1
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            tags = detector.detect(gray)
            if tags:
                t = tags[0]
                cx, cy = map(int, t.center)
                err_x = cx - WIDTH // 2
                err_y = cy - HEIGHT // 2
                print(f"tag {t.tag_id}  err=({err_x:+4d},{err_y:+4d})")
                tag_found = True
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()

    elapsed = time.time() - t0
    print(f"Elapsed: {elapsed:.1f}s, Frames: {frames}, FPS approx: {frames/elapsed:.1f}")
    print(f"Tag found: {tag_found}")


if __name__ == "__main__":
    main()