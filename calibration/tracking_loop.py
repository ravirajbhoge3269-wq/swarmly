#!/usr/bin/env python3
"""Tracking loop that consumes AprilTag detection and drives pan/tilt servos.

Assumes:
  - Camera calibration exists at /home/swarmly/all_about_swarmly/calibration/camera_calibration.npz
  - PCA9685 servo driver is connected and detected on I2C
  - pan_tilt_control.py or equivalent controls pan/tilt servos via PCA9685

This script:
  1. Opens camera and detects AprilTags
  2. Uses calibration to compute real-world pose of tag
  3. Smooths err_x, err_y with PID/smoothing
  4. Sends commands to pan/tilt servos to follow tag
"""

import cv2
import numpy as np
import time
import signal
import sys
from pupil_apriltags import Detector
import cv2

# Load camera calibration
calib_data = np.load('/home/swarmly/all_about_swarmly/calibration/camera_calibration.npz')
mtx = calib_data['camera_matrix']
dist = calib_data['dist_coeffs']
square_size = calib_data['square_size_mm'] / 1000.0  # convert mm to meters

# Tag size in meters (36h11 tag is 150 mm = 0.15 m)
TAG_SIZE_M = 0.15

# PID parameters for pan/tilt smoothing
KP_PAN = 0.1
KP_TILT = 0.1
KI_PAN = 0.01
KI_TILT = 0.01
KD_PAN = 0.05
KD_TILT = 0.05

# PID state
prev_error_pan = 0
integral_pan = 0
prev_error_tilt = 0
integral_tilt = 0

def get_camera_calibration():
    """Extract camera matrix and distortion from calibration data"""
    mtx = calib_data['camera_matrix']
    dist = calib_data['dist_coeffs']
    return mtx, dist

def get_camera_parameters():
    """Extract intrinsic parameters for pose estimation"""
    mtx, dist = get_camera_calibration()
    # Assuming 640x480 resolution from calibration
    h, w = 480, 640
    cx, cy = mtx[0, 2], mtx[1, 2]
    fx, fy = mtx[0, 0], mtx[1, 1]
    return fx, fy, cx, cy

def detect_and_correct(frame, detector, mtx, dist, tag_size):
    """Detect tag and compute pose using calibration"""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    tags = detector.detect(gray)

    if not tags:
        return None, None  # No tag detected

    # Assume first tag is target
    t = tags[0]
    cx, cy = t.center

    # Compute pixel error from center
    cx_center = mtx[0, 2]
    cy_center = mtx[1, 2]
    err_x = cx - cx_center
    err_y = cy - cy_center

    # Compute 3D pose of tag (in meters)
    # Note: This is simplified - real implementation needs camera parameters
    # For now, we use pixel error as proxy for tracking
    return err_x, err_y

def smooth_with_pid(error, kp, ki, kd, prev_error, integral, prev_derivative):
    """Simple PID controller"""
    integral += error
    derivative = error - prev_error
    output = kp * error + ki * integral + kd * derivative
    return output, integral, derivative

def main():
    # Initialize PID states
    prev_error_pan = 0
    integral_pan = 0
    prev_error_tilt = 0
    integral_tilt = 0

    # Initialize detector
    detector = Detector(families="tag36h11", nthreads=4,
                        quad_decimate=1.5, refine_edges=1, decode_sharpening=0.5)

    # Load calibration
    calib_data = np.load('/home/swarmly/all_about_swarmly/calibration/camera_calibration.npz')
    mtx, dist = np.load(calib_data)['camera_matrix'], np.load(calib_data)['dist_coeffs']

    # Initialize camera
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cap.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cap.CAP_PROP_FPS, 30)

    print("=== AprilTag Tracking Loop ===")
    print("Press Ctrl+C to stop")

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                continue

            # Detect tag and get error
            err_x, err_y = detect_and_correct(frame, detector, mtx, dist, TAG_SIZE_M)

            if err_x is None:
                # No tag detected - keep last position
                pass
            else:
                # Compute PID for pan (horizontal) and tilt (vertical)
                output_pan, integral_pan, deriv_pan = smooth_with_pid(
                    err_x, KP_PAN, KI_PAN, KD_PAN, prev_error_pan, integral_pan, prev_error_pan
                )
                output_tilt, integral_tilt, deriv_tilt = smooth_with_pid(
                    err_y, KP_TILT, KI_TILT, KD_TILT, prev_error_tilt, integral_tilt, prev_error_tilt
                )

                # Send command to servo (simulated)
                # In real implementation: pan_servo.set_angle(pan_servo.angle + output_pan)
                #                 tilt_servo.set_angle(tilt_servo.angle + output_tilt)

                # For demo, just print
                print(f"err_x={err_x:+6.1f} err_y={err_y:+6.1f} | pan_out={prev_error_pan:+6.1f} tilt_out={prev_error_tilt:+6.1f}")

                # Update PID states
                prev_error_pan, integral_pan, prev_derivative_pan = smooth_with_pid(
                    err_x, KP_PAN, KI_PAN, KD_PAN, prev_error_pan, integral_pan, prev_error_pan
                )
                prev_error_tilt, integral_tilt, prev_derivative_tilt = smooth_with_pid(
                    err_y, KP_TILT, KI_TILT, KD_TILT, prev_error_tilt, integral_tilt, prev_error_tilt
                )

            # Optional: Show frame with detection
            # cv2.imshow("Tracking", frame)
            # if cv2.waitKey(1) & 0xFF == ord('q'):
            #     break

    except KeyboardInterrupt:
        print("\nStopping tracking loop...")
    finally:
        cap.release()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()