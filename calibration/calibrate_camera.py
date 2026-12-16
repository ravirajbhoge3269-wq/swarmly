#!/usr/bin/env python3
"""Camera calibration using checkerboard.

Print calibration/checkerboard_A4.pdf at 100% scale (10x7 squares, 25 mm).
Capture ~15-20 images at different angles/distances.
Press SPACE to capture, ESC to finish and compute.

Run:  /home/swarmly/all_about_swarmly/apriltag-env/bin/python3 calibration/calibrate_camera.py
"""

import cv2
import numpy as np
import os

# Checkerboard: 10x7 squares = 9x6 inner corners, 25 mm squares
CHECKERBOARD = (9, 6)  # inner corners
SQUARE_SIZE_MM = 25.0  # mm

DEVICE = "/dev/video0"
WIDTH, HEIGHT = 640, 480

# Prepare object points (0,0,0), (1,0,0), (2,0,0) ... in mm
objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2)
objp *= SQUARE_SIZE_MM

objpoints = []  # 3D points in real world space
imgpoints = []  # 2D points in image plane

cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
cap.set(cv2.CAP_PROP_FPS, 30)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))

print("=== Camera Calibration ===")
print(f"Checkerboard: {CHECKERBOARD[0]}x{CHECKERBOARD[1]} inner corners, {SQUARE_SIZE_MM} mm squares")
print(f"Camera: {DEVICE} at {WIDTH}x{HEIGHT}")
print("\nInstructions:")
print("  - Hold checkerboard flat, fill frame at different angles/distances")
print("  - Press SPACE to capture a good frame (corners detected)")
print("  - Need 15-20 good captures")
print("  - Press ESC when done to compute calibration")
print()

captured = 0

while True:
    ret, frame = cap.read()
    if not ret:
        continue

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, CHECKERBOARD, None)

    display = frame.copy()
    if found:
        cv2.drawChessboardCorners(display, CHECKERBOARD, corners, found)
        cv2.putText(display, "CHECKERBOARD DETECTED - Press SPACE", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    else:
        cv2.putText(display, "No checkerboard detected", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    cv2.putText(display, f"Captured: {captured}/20", (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
    cv2.putText(display, "SPACE=capture  ESC=compute & exit", (10, HEIGHT - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

    cv2.imshow("Calibration", display)
    key = cv2.waitKey(1) & 0xFF

    if key == 27:  # ESC
        break
    elif key == 32 and found:  # SPACE
        # Refine corners
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        corners_refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        objpoints.append(objp)
        imgpoints.append(corners_refined)
        captured += 1
        print(f"Captured {captured}")

cap.release()
cv2.destroyAllWindows()

if len(objpoints) < 10:
    print(f"\nOnly {len(objpoints)} captures - need at least 10. Exiting.")
    exit(1)

print(f"\nComputing calibration with {len(objpoints)} images...")

# Calibrate
ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
    objpoints, imgpoints, gray.shape[::-1], None, None
)

print(f"RMS reprojection error: {ret:.4f}")
print(f"Camera matrix:\n{mtx}")
print(f"Distortion coeffs: {dist.ravel()}")

# Save
calib_dir = os.path.dirname(os.path.abspath(__file__))
out_file = os.path.join(calib_dir, "camera_calibration.npz")
np.savez(out_file,
         camera_matrix=mtx,
         dist_coeffs=dist,
         rms_error=ret,
         image_size=(WIDTH, HEIGHT),
         square_size_mm=SQUARE_SIZE_MM,
         checkerboard=CHECKERBOARD)

print(f"\nSaved calibration to: {out_file}")

# Also save as YAML for easy reading
yaml_file = os.path.join(calib_dir, "camera_calibration.yaml")
fs = cv2.FileStorage(yaml_file, cv2.FILE_STORAGE_WRITE)
fs.write("camera_matrix", mtx)
fs.write("dist_coeffs", dist)
fs.write("image_width", WIDTH)
fs.write("image_height", HEIGHT)
fs.write("square_size_mm", SQUARE_SIZE_MM)
fs.release()
print(f"Also saved as YAML: {yaml_file}")