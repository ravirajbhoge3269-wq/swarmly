# swarmly — AprilTag Robot Project

## Overview
Building an AprilTag-based autonomous navigation robot on **Raspberry Pi 5** (Debian trixie) with a **Logitech C270** USB webcam (`/dev/video0`).

## Current Hardware
- **Pi 5** — main compute
- **Logitech C270** — USB webcam, 1920x1080 @ 30 FPS (MJPEG)
- **PCA9685** — I2C servo driver (pan on channel 0, tilt on channel 1)
- **Servos** — standard hobby servos (500–2500 µs pulse width)

## Code Layout (all in `/home/swarmly`)

| File | Purpose |
|------|---------|
| `apriltag_detect.py` | **Core detection** — low-latency AprilTag (tag36h11) detection at ~30 FPS. Outputs pixel error from image center (`err_x`, `err_y`) for servo tracking. Uses background thread for zero-lag frames, manual exposure/gain for sharp frames while moving. |
| `apriltag_detect.py.bak` | Backup of detection script |
| `pan_tilt_control.py` | **Manual control** — curses/WASD interface to drive pan/tilt servos via PCA9685 |
| `servo_test.py` | Simple sweep test for pan servo (0→90→180→90) |
| `calibration/` | Camera calibration assets |
| `apriltag-env/` | Python venv with `opencv-python`, `pupil-apriltags`, `adafruit-circuitpython-pca9685`, `adafruit-circuitpython-motor` |

## Calibration Assets (in `calibration/`)
- `checkerboard_A4.pdf` — 10×7 squares (9×6 inner corners), 25 mm squares
- `checkerboard_A4.png` — PNG version
- `apriltags_A4.pdf` — tag36h11 IDs 0–3, 150 mm black squares

## Current Status (2026-12-16)
- ✅ AprilTag detection working at 30 FPS (640×480 native C270)
- ✅ **Camera calibration completed** (`calibration/camera_calibration.npz`) — intrinsic matrix + distortion
- ✅ **Pose estimation verified** (`calibration/pose_estimation_test.py`) — metric 6-DOF pose (m, °)
- ❌ **PCA9685 not connected** (I2C bus 1 empty; tracking loop pending hardware)
- 🔄 **Next: connect PCA9685, wire pan/tilt servos, run PID tracking loop**

## Key Parameters (from `apriltag_detect.py`)
```python
DEVICE = "/dev/video0"
WIDTH, HEIGHT, FPS = 640, 480, 30   # C270 native resolution
EXPOSURE = 100   # 0.1 ms units → 10 ms
GAIN = 200       # 0-255
```

## Servo Config (from `pan_tilt_control.py`)
```python
pan = servo.Servo(pca.channels[0], min_pulse=500, max_pulse=2500)
tilt = servo.Servo(pca.channels[1], min_pulse=500, max_pulse=2500)
# Center = 90°
```

## Run Commands
```bash
# Detection with video window
source ~/apriltag-env/bin/activate
python3 apriltag_detect.py

# Detection headless (prints only)
python3 apriltag_detect.py --headless

# Manual pan/tilt control
python3 pan_tilt_control.py

# Servo sweep test
python3 servo_test.py
```

## Next Tasks (Priority Order)
1. **Connect PCA9685** — wire I2C (SDA=GPIO2, SCL=GPIO3), power, verify `i2cdetect -y 1` shows 0x40
2. **Write/run tracking loop** — consume `err_x, err_y` from detection, drive pan/tilt servos with PID
3. **Mount camera on pan-tilt rig** — mechanical integration
4. **Autonomous navigation** — move robot base toward tag using pose estimates (calibration + tag size = metric pose)

## Notes
- Uses `v4l2-ctl` for camera controls (exposure, gain, manual mode)
- Detection runs in background thread (`LatestFrame` class) to avoid frame lag
- Print format: `tag <id>  err=(+XXX,+YYY)` — positive = tag right/below center
- No git repo initialized in `/home/swarmly`