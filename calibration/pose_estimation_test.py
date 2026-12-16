#!/usr/bin/env python3
"""AprilTag pose estimation test using camera calibration.

Uses calibration + known tag size (150mm) to compute 6-DOF pose.

Run:  /home/swarmly/all_about_swarmly/apriltag-env/bin/python3 calibration/pose_estimation_test.py
"""

import cv2
import numpy as np
from pupil_apriltags import Detector

# Load calibration
calib_data = np.load('/home/swarmly/all_about_swarmly/calibration/camera_calibration.npz')
mtx = calib_data['camera_matrix']
dist = calib_data['dist_coeffs']

# Tag size in meters (150 mm)
TAG_SIZE_M = 0.15

# Camera parameters for pose estimation
fx, fy = mtx[0, 0], mtx[1, 1]
cx, cy = mtx[0, 2], mtx[1, 2]
camera_params = (fx, fy, cx, cy)

detector = Detector(families="tag36h11", nthreads=4,
                    quad_decimate=1.5, refine_edges=1, decode_sharpening=0.5)

cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))

print("=== AprilTag Pose Estimation ===")
print(f"Tag size: {TAG_SIZE_M*1000:.0f} mm")
print(f"Camera matrix:\n{mtx}")
print(f"Distortion: {dist.ravel()}")
print("Hold up a tag36h11 tag (150mm). Press 'q' to quit.\n")

while True:
    ret, frame = cap.read()
    if not ret:
        continue

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detect with pose estimation
    tags = detector.detect(gray, estimate_tag_pose=True, camera_params=camera_params, tag_size=TAG_SIZE_M)

    for t in tags:
        # Translation vector (meters) - tag position in camera frame
        tx, ty, tz = t.pose_t.flatten()

        # Rotation matrix -> Euler angles (degrees)
        R = t.pose_R
        # Convert rotation matrix to roll, pitch, yaw
        sy = np.sqrt(R[0,0]**2 + R[1,0]**2)
        if sy > 1e-6:
            roll = np.degrees(np.arctan2(R[2,1], R[2,2]))
            pitch = np.degrees(np.arctan2(-R[2,0], sy))
            yaw = np.degrees(np.arctan2(R[1,0], R[0,0]))
        else:
            roll = np.degrees(np.arctan2(-R[1,2], R[1,1]))
            pitch = np.degrees(np.arctan2(-R[2,0], sy))
            yaw = 0

        # Draw detection
        corners = t.corners.astype(int)
        cv2.polylines(frame, [corners.reshape(-1,1,2)], True, (0, 255, 0), 2)
        cx, cy = map(int, t.center)
        cv2.putText(frame, f"id {t.tag_id}", (cx-20, cy-10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # Print pose
        print(f"tag {t.tag_id} | pos: ({tx:+.3f}, {ty:+.3f}, {tz:+.3f}) m  | rot: roll={roll:+.1f}° pitch={pitch:+.1f}° yaw={yaw:+.1f}°")
        # Overlay pose on frame
        overlay_text = f"z={tz:.2f}m yaw={yaw:.1f}°"
        cv2.putText(frame, overlay_text, (10,30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,0), 2)
    cv2.imshow("Pose Estimation", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()