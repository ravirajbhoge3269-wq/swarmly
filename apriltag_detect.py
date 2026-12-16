#!/usr/bin/env python3
"""Low-latency AprilTag detection (tag36h11) for a USB webcam.

Run:  python3 apriltag_detect.py            (with video window)
      python3 apriltag_detect.py --headless (print only)

Tuning: if the image is too dark, raise EXPOSURE (more blur) or add light.
"""
import subprocess
import sys
import threading
import time

import cv2
from pupil_apriltags import Detector

DEVICE = "/dev/video0"     # Logitech C270
WIDTH, HEIGHT, FPS = 1920, 1080, 30   # forced: frames are resized to this if the camera gives less
EXPOSURE = 100             # units of 0.1 ms -> 100 = 10 ms. Lower = less blur, darker
GAIN = 200                 # 0-255, brightens image to compensate for short exposure
SHOW = "--headless" not in sys.argv


def set_camera_controls():
    """Fixed short exposure = sharp frames while moving; no FPS drop in low light."""
    ctrls = {
        "auto_exposure": 1,                 # 1 = manual
        "exposure_dynamic_framerate": 0,    # don't slow down in low light
        "exposure_time_absolute": EXPOSURE,
        "gain": GAIN,
    }
    for k, v in ctrls.items():
        subprocess.run(["v4l2-ctl", "-d", DEVICE, "-c", f"{k}={v}"],
                       stderr=subprocess.DEVNULL)


class LatestFrame:
    """Grabs frames in a background thread and keeps only the newest one (no lag)."""

    def __init__(self, cap):
        self.cap = cap
        self.frame = None
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.running:
            ok, f = self.cap.read()
            if ok:
                with self.lock:
                    self.frame = f

    def read(self):
        with self.lock:
            f, self.frame = self.frame, None
        return f

    def stop(self):
        self.running = False


def main():
    cap = cv2.VideoCapture(DEVICE, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    if not cap.isOpened():
        sys.exit("Could not open camera")
    set_camera_controls()   # after open, or the driver may reset them
    cam_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    cam_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    if (cam_w, cam_h) != (WIDTH, HEIGHT):
        print(f"Camera gives {cam_w}x{cam_h}; forcing {WIDTH}x{HEIGHT} by resizing")

    detector = Detector(families="tag36h11", nthreads=4,
                        quad_decimate=1.5, refine_edges=1, decode_sharpening=0.5)
    grabber = LatestFrame(cap)

    t0, frames, fps = time.time(), 0, 0.0
    try:
        while True:
            frame = grabber.read()
            if frame is None:
                time.sleep(0.002)
                continue
            if frame.shape[1] != WIDTH or frame.shape[0] != HEIGHT:
                frame = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_LINEAR)

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            tags = detector.detect(gray)

            for t in tags:
                cx, cy = map(int, t.center)
                # Error from image centre: this is what the pan/tilt servos will correct
                err_x, err_y = cx - WIDTH // 2, cy - HEIGHT // 2
                print(f"tag {t.tag_id}  err=({err_x:+4d},{err_y:+4d})")
                if SHOW:
                    pts = t.corners.astype(int).reshape(-1, 1, 2)
                    cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
                    cv2.putText(frame, f"id {t.tag_id}", (cx - 20, cy),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

            frames += 1
            if time.time() - t0 >= 1.0:          # FPS over the last second
                fps = frames / (time.time() - t0)
                t0, frames = time.time(), 0
                print(f"--- {fps:.1f} FPS")

            if SHOW:
                cv2.drawMarker(frame, (WIDTH // 2, HEIGHT // 2), (255, 0, 0),
                               cv2.MARKER_CROSS, 20, 1)
                cv2.putText(frame, f"{fps:.0f} FPS", (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
                cv2.imshow("AprilTags", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        grabber.stop()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
