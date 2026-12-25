#!/usr/bin/env python3
"""Finds AprilTags on the floor and says where they are relative to the wheel axle.

Calibrate once, with the wheel axle on tag 0 and the bot facing tag 1, 60 cm
straight ahead (moves the pan/tilt servos, not the wheels):
    apriltag-env/bin/python3 floor_camera.py calibrate
Check it:
    apriltag-env/bin/python3 floor_camera.py look
"""
import json
import os
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
from pupil_apriltags import Detector

HERE = os.path.dirname(os.path.abspath(__file__))
LENS_FILE = os.path.join(HERE, 'calibration/camera_calibration.npz')
MOUNT_FILE = os.path.join(HERE, 'calibration/camera_mount.json')

TAG_CM = 6.0
CAMERA_FORWARD_CM = 20.0     # camera ahead of the axle: first guess, calibration finds it
CAMERA_HEIGHT_CM = 18.0      # first guess too
CALIBRATION_TAG, CALIBRATION_CM = 1, 60.0     # use the real tag spacing
PAN_US, TILT_HOME_US = 1420, 2380
TILT_MIN_US, TILT_MAX_US = 1700, 2450
PAN_MIN_US, PAN_MAX_US = 1120, 1720
US_PER_DEG = 11.4            # higher pan = left, lower tilt = down

_lens = np.load(LENS_FILE)
K, DIST = _lens['camera_matrix'], _lens['dist_coeffs']


def rotation(tilt, yaw, roll):
    """Camera axes -> robot axes (forward, right, down). Degrees; tilt is downward."""
    t, y, r = np.radians([tilt, yaw, roll])
    base = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
    pitch = np.array([[np.cos(t), 0, -np.sin(t)], [0, 1, 0], [np.sin(t), 0, np.cos(t)]])
    turn = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    spin = np.array([[np.cos(r), -np.sin(r), 0], [np.sin(r), np.cos(r), 0], [0, 0, 1]])
    return turn @ pitch @ base @ spin


def pixels_to_floor(pixels, mount):
    """Image points -> (forward, right) in cm from the wheel axle."""
    pts = np.asarray(pixels, float).reshape(-1, 1, 2)
    flat = cv2.undistortPoints(pts, K, DIST).reshape(-1, 2)
    rays = np.c_[flat, np.ones(len(flat))] @ rotation(mount['tilt'], mount['yaw'], mount['roll']).T
    if (rays[:, 2] < 0.05).any():
        raise ValueError('point is above the floor')
    floor = rays[:, :2] / rays[:, 2:] * mount['height']
    return floor + [mount['forward'], 0]


def fit_mount(corners, tilt_guess):
    """Find where the camera is and where it points, from the calibration tag.

    Known: the tag's size and that its centre is CALIBRATION_CM straight ahead.
    Assumes the camera is on the bot's centre line. The tag may be slightly twisted.
    """
    half = TAG_CM / 2
    # Corner order of the detector: top right, top left, bottom left, bottom right
    real = np.array([[half, half], [half, -half], [-half, -half], [-half, half]])
    names = ['tilt', 'yaw', 'roll', 'height', 'forward', 'tag_twist']
    p = np.array([tilt_guess, 0, 0, CAMERA_HEIGHT_CM, CAMERA_FORWARD_CM, 0], float)

    def error(v):
        a = np.radians(v[5])
        tag = real @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]) + [CALIBRATION_CM, 0]
        return (pixels_to_floor(corners, dict(zip(names, v))) - tag).ravel()

    for _ in range(30):
        e = error(p)
        J = np.array([(error(p + d) - e) / 0.01 for d in np.eye(6) * 0.01]).T
        step = np.linalg.lstsq(J, -e, rcond=None)[0]
        p += np.clip(step, -5, 5)
        if np.abs(step).max() < 1e-5:
            break
    rms = float(np.sqrt(np.mean(error(p) ** 2)))
    return {**dict(zip(names, map(float, p))), 'rms_cm': rms}


class Servos:
    """Pan/tilt through the PCA9685."""
    ADDR = 0x40

    def __init__(self):
        import smbus2
        self.bus = smbus2.SMBus(1)
        w = self.bus.write_byte_data
        if self.bus.read_byte_data(self.ADDR, 0xFE) != 121 or self.bus.read_byte_data(self.ADDR, 0) & 0x10:
            w(self.ADDR, 0, 0x10)        # sleep, needed to set 50 Hz
            w(self.ADDR, 0xFE, 121)
            w(self.ADDR, 1, 4)
            w(self.ADDR, 0, 0)
            time.sleep(0.01)

    def _read(self, channel):
        lo = self.bus.read_byte_data(self.ADDR, 8 + 4 * channel)
        hi = self.bus.read_byte_data(self.ADDR, 9 + 4 * channel)
        us = ((hi & 0x0F) << 8 | lo) * 20000 / 4096
        return us if not hi & 0x10 and 500 <= us <= 2500 else None

    def _write(self, channel, us):
        ticks = round(us * 4096 / 20000)
        for i, v in enumerate((0, 0, ticks & 255, ticks >> 8)):
            self.bus.write_byte_data(self.ADDR, 6 + 4 * channel + i, v)

    def move(self, channel, target):
        """Slow ramp, so nothing jerks."""
        now = self._read(channel) or target
        while abs(target - now) > 10:
            now += 10 if target > now else -10
            self._write(channel, now)
            time.sleep(0.02)
        self._write(channel, target)

    def look(self, pan, tilt):
        self.move(0, max(PAN_MIN_US, min(PAN_MAX_US, pan)))
        self.move(1, max(TILT_MIN_US, min(TILT_MAX_US, tilt)))
        time.sleep(0.4)


class FloorCamera:
    def __init__(self, device=0):
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        for prop, v in ((cv2.CAP_PROP_FRAME_WIDTH, 640), (cv2.CAP_PROP_FRAME_HEIGHT, 480), (cv2.CAP_PROP_FPS, 30)):
            self.cap.set(prop, v)
        if not self.cap.isOpened():
            raise RuntimeError('Camera not found. Check the USB cable.')
        # Automatic exposure: we only measure while standing still, so blur is no problem
        for c in ('auto_exposure=3', 'exposure_dynamic_framerate=0'):
            subprocess.run(['v4l2-ctl', '-d', '/dev/video0', '-c', c], stderr=subprocess.DEVNULL)
        self.detector = Detector(families='tag36h11', nthreads=4, quad_decimate=1.0)
        self.frame, self.stamp = None, 0
        self.fresh = threading.Condition()
        self.running = True
        self.thread = threading.Thread(target=self._grab, daemon=True)
        self.thread.start()
        try:                             # the first picture can take a few seconds
            _, stamp = self.next_frame(0, 10)
            self.next_frame(stamp + 0.7) # let the exposure settle
        except RuntimeError:
            self.close()
            raise

    def _grab(self):
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with self.fresh:
                self.frame, self.stamp = frame, time.monotonic()
                self.fresh.notify_all()

    def close(self):
        self.running = False
        self.thread.join(2)
        self.cap.release()

    def next_frame(self, after, timeout=3):
        with self.fresh:
            if not self.fresh.wait_for(lambda: self.stamp > after, timeout):
                raise RuntimeError('The camera stopped sending pictures.')
            return self.frame, self.stamp

    def corners(self, tag_id, frames=8, settle=0.3):
        """Average corners of one tag while standing still, or None if not seen."""
        seen, stamp = [], time.monotonic() + settle
        for _ in range(frames):
            frame, stamp = self.next_frame(stamp)
            for t in self.detector.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)):
                if t.tag_id == tag_id and t.hamming <= 1 and t.decision_margin > 20:
                    seen.append(t.corners)
        return np.median(seen, axis=0) if len(seen) >= frames / 2 else None


def load_mount():
    try:
        with open(MOUNT_FILE) as f:
            mount = json.load(f)
        # A camera aimed for another tag spacing would miss the tags
        return mount if mount.get('calibrated_cm') == CALIBRATION_CM else None
    except (FileNotFoundError, ValueError):
        return None


def locate(corners, mount):
    """(distance cm, bearing deg) from axle to tag centre. Bearing: right = positive."""
    forward, right = pixels_to_floor(corners, mount).mean(axis=0)
    return float(np.hypot(forward, right)), float(np.degrees(np.arctan2(right, forward)))


def calibrate():
    servos, camera = Servos(), FloorCamera()
    try:
        # Search, then turn the camera until the tag is in the middle of the picture
        for pan, tilt in ((p, t) for p in (PAN_US, PAN_US + 150, PAN_US - 150) for t in (2200, 2300, 2100, 2380, 2000)):
            servos.look(pan, tilt)
            corners = camera.corners(CALIBRATION_TAG, 3, 0.1)
            if corners is not None:
                break
        else:
            sys.exit(f'Tag {CALIBRATION_TAG} was not found. Is it {CALIBRATION_CM:g} cm ahead of the axle and well lit?')
        for _ in range(4):
            dx, dy = np.degrees((corners.mean(axis=0) - [320, 240]) / K[0, 0])
            if abs(dx) < 1 and abs(dy) < 1:
                break
            pan, tilt = round(pan - dx * US_PER_DEG), round(tilt - dy * US_PER_DEG)
            servos.look(pan, tilt)
            corners = camera.corners(CALIBRATION_TAG, 4)
            if corners is None:
                sys.exit('Lost sight of the tag while centring it.')
        pan = max(PAN_MIN_US, min(PAN_MAX_US, pan))
        tilt = max(TILT_MIN_US, min(TILT_MAX_US, tilt))
        corners = camera.corners(CALIBRATION_TAG, 25)
        if corners is None:
            sys.exit('Lost sight of the tag. Try again with better light.')
    finally:
        camera.close()
    mount = {**fit_mount(corners, 25), 'pan_us': pan, 'tilt_us': tilt, 'calibrated_cm': CALIBRATION_CM}
    print({k: round(v, 2) for k, v in mount.items()})
    if mount['rms_cm'] > 0.2 or not 12 < mount['height'] < 26 or not 12 < mount['forward'] < 30 \
            or abs(mount['yaw']) > 15 or abs(mount['roll']) > 10 or abs(mount['tag_twist']) > 15:
        sys.exit('That does not look right, so nothing was saved. Check the tag: 60 mm black square, flat, '
                 f'{CALIBRATION_CM:g} cm ahead of the axle, label side nearest the bot.')
    with open(MOUNT_FILE, 'w') as f:
        json.dump(mount, f, indent=2)
    print('Saved', MOUNT_FILE)


def look():
    mount = load_mount()
    if not mount:
        sys.exit('Run "floor_camera.py calibrate" first.')
    servos, camera = Servos(), FloorCamera()
    try:
        servos.look(mount['pan_us'], mount['tilt_us'])
        for tag in range(8):
            c = camera.corners(tag, 4, 0)
            if c is not None:
                print('tag %d: %.1f cm away, %+.1f degrees' % (tag, *locate(c, mount)))
    finally:
        camera.close()


if __name__ == '__main__':
    actions = {'calibrate': calibrate, 'look': look}
    if len(sys.argv) != 2 or sys.argv[1] not in actions:
        sys.exit(__doc__)
    actions[sys.argv[1]]()
