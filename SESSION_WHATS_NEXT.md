# What's Next — AprilTag Robot Project
**Last session:** 2026-12-16

## Pending Hardware
- PCA9685 servo driver not connected (I2C bus 1 empty)
- Wire: SDA→GPIO 2, SCL→GPIO 3, VCC/GND
- Verify with: `i2cdetect -y 1` → should show 0x40

## Ready-to-Run Code (when hardware connected)
1. `python3 /home/swarmly/all_about_swarmly/apriltag_detect.py` — detection window
2. `python3 /home/swarmly/all_about_swarmly/calibration/tracking_loop.py` — PID tracking loop
3. `python3 /home/swarmly/all_about_swarmly/calibration/pose_estimation_test.py` — metric pose (already verified)

## Calibration Files (preserved)
- `camera_calibration.npz/.yaml` — final (backup #2)
- `camera_calibration_20241216_1.*` — first run
- `camera_calibration_20241216_2.*` — second run

## Session Summary
- See: `SESSION_SUMMARY.md`

---
Run `cat /home/swarmly/all_about_swarmly/SESSION_SUMMARY.md` to review.