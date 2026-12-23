#!/usr/bin/env python3
"""AprilTag tracking loop that drives pan/tilt servos via PCA9685.

Consumes err_x, err_y from real-time AprilTag detection,
uses PID to smooth servo positioning, and sends PWM commands to PCA9685.

Assumes:
  - PCA9685 servo driver is connected on I2C bus 1 at address 0x40
  - pan on channel 0, tilt on channel 1
  - Camera calibration exists at calibration/camera_calibration.npz

Usage:
    python3 calibration/tracking_loop.py

Keyboard:
  q - quit

The servos will start in the DEFAULT position at initialization.
Adjust DEFAULT_PULSE_US_PAN and DEFAULT_PULSE_US_TILT below to set
your desired "home" position. On quit, servos reset to these defaults.
"""

import cv2
import numpy as np
import time
import sys
import argparse
import subprocess

from pupil_apriltags import Detector
import smbus2

# --- PCA9685 constants ---
PCA9685_ADDR = 0x40
MODE1 = 0x00
MODE2 = 0x01
PRESCALE = 0xFE
LED0_ON_L = 0x06
LED0_ON_H = 0x07
LED0_OFF_L = 0x08
LED0_OFF_H = 0x09


# --- User-configurable defaults ---
# Set these to your desired "home" / neutral pulse widths (in µs).
# These values are sent to the servos at startup and on quit.
# Typical range: 500-2500 µs; center/90° is typically ~1500 µs.
# Adjust these until the servos point where you want them at startup.
# YOUR CALIBRATED VALUES (from find_servo_position.py):
DEFAULT_PULSE_US_PAN = 1420     # Pan servo default pulse width (µs)
DEFAULT_PULSE_US_TILT = 2380    # Tilt servo default pulse width (µs)

# --- Tracking sensitivity ---
MICROS_PER_DEGREE = 11.1
KP_DEG_PER_PIX = 0.03  # Even gentler tracking
EMA_ALPHA = 0.15       # Much heavier smoothing (filter out square hunting)
DEADBAND_PIXELS = 30   # Large deadband to ignore tag center jitter

# --- Target Lock ---
# Lock onto the tag ID that was last seen to avoid jumping between tags
target_tag_id = None

# --- Direction inversion ---
# Set to -1 if servo moves opposite to expected direction.
# Standard: tag right (+err_x) -> servo right (+pulse), tag down (+err_y) -> servo down (+pulse)
PAN_INVERT = -1    # Inverted: tag left/right matches servo movement
TILT_INVERT = -1   # Inverted: tag up/down matches servo movement


# --- PCA9685 functions ---

def pca9685_write(bus, addr, reg, value):
    """Write a byte to a PCA9685 register."""
    bus.write_byte_data(addr, reg, value)


def pca9685_read(bus, addr, reg):
    """Read a byte from a PCA9685 register."""
    return bus.read_byte_data(addr, reg)


def pca9685_reset(bus):
    """Reset PCA9685."""
    pca9685_write(bus, PCA9685_ADDR, MODE1, 0x00)


def pca9685_set_freq_hz(bus, freq_hz):
    """Set the PWM frequency in Hz. Must enter sleep mode to write PRESCALE."""
    prescale_val = 25000000.0 / (4096.0 * float(freq_hz)) - 1.0
    prescale = int(round(prescale_val))

    # 1. Read current MODE1 register
    old_mode = pca9685_read(bus, PCA9685_ADDR, MODE1)
    # 2. Go to sleep (set bit 4 to 1)
    new_mode = (old_mode & 0x7F) | 0x10
    pca9685_write(bus, PCA9685_ADDR, MODE1, new_mode)
    # 3. Write PRESCALE while in sleep
    pca9685_write(bus, PCA9685_ADDR, PRESCALE, prescale)
    # 4. Restore old mode (exit sleep)
    pca9685_write(bus, PCA9685_ADDR, MODE1, old_mode & 0xEF)
    # 5. Wait 5ms then restart PCA9685
    time.sleep(0.005)
    pca9685_write(bus, PCA9685_ADDR, MODE1, (old_mode & 0xEF) | 0x80)


def pca9685_set_pwm(bus, channel, on, off):
    """Set PWM for a channel (on and off ticks)."""
    pca9685_write(bus, PCA9685_ADDR, LED0_ON_L + 4 * channel, on & 0xFF)
    pca9685_write(bus, PCA9685_ADDR, LED0_ON_H + 4 * channel, on >> 8)
    pca9685_write(bus, PCA9685_ADDR, LED0_OFF_L + 4 * channel, off & 0xFF)
    pca9685_write(bus, PCA9685_ADDR, LED0_OFF_H + 4 * channel, off >> 8)


def pca9685_set_pulse_us(bus, channel, pulse_us, freq_hz=50):
    """Set pulse width in microseconds for a servo channel.

    PCA9685 has 4096 tick resolution at a given frequency.
    For 50 Hz (20 ms period): tick = 20000us / 4096 ≈ 4.88 us/tick
    Pulse range: 500-2500 us → tick range ≈ 102-512
    """
    ticks = int(round(pulse_us * 4096 / 20000))
    ticks = max(102, min(512, ticks))
    pca9685_set_pwm(bus, channel, 0, ticks)


def pca9685_init(bus):
    """Initialize PCA9685 for 50 Hz (servo) frequency."""
    pca9685_write(bus, PCA9685_ADDR, MODE1, 0x00)  # Reset
    pca9685_set_freq_hz(bus, 50)                   # 50 Hz for servos
    pca9685_write(bus, PCA9685_ADDR, MODE2, 0x04)  # Totem pole output


# --- PID controller ---

class PIDController:
    """Simple PID controller for pan/tilt smoothing.

    Includes a deadband: when error is within deadband_width,
    the integral is reset AND output is forced to 0 so the servo
    stays exactly at center position. This prevents drift when
    the tag is centered.
    """

    def __init__(self, kp, ki, kd, output_min=-100, output_max=100,
                 deadband_width=5):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.deadband_width = deadband_width
        self.prev_error = 0
        self.integral = 0

    def compute(self, error):
        """Compute PID output from error. Returns clamped output.

        If |error| <= deadband_width: output = 0, integral reset.
        This forces servo to exact center when tag is near center.
        """
        # Deadband: force output to 0 and reset integral
        if abs(error) <= self.deadband_width:
            self.integral = 0
            self.prev_error = error
            return 0.0

        # Normal PID computation outside deadband
        self.integral += error
        derivative = error - self.prev_error
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.prev_error = error
        # Clamp output
        return max(self.output_min, min(self.output_max, output))


# --- Camera calibration helper ---

def load_calibration(calib_path):
    """Load camera intrinsic matrix and distortion coefficients."""
    calib_data = np.load(calib_path)
    mtx = calib_data['camera_matrix']
    dist = calib_data['dist_coeffs']
    return mtx, dist


def detect_tags(frame, detector):
    """Detect AprilTags in a frame, return list of tag objects."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return detector.detect(gray)


# --- Main tracking loop ---

def main():
    parser = argparse.ArgumentParser(description='AprilTag pan/tilt tracking')
    parser.add_argument('--headless', action='store_true',
                        help='Run without display window')
    args = parser.parse_args()

    # Initialize PCA9685 on I2C bus 1
    bus = smbus2.SMBus(1)
    pca9685_init(bus)

    # Send default/neutral pulse widths to servos at startup
    # These become the "home" position until the loop modifies them
    pca9685_set_pulse_us(bus, 0, DEFAULT_PULSE_US_PAN)   # pan on channel 0
    pca9685_set_pulse_us(bus, 1, DEFAULT_PULSE_US_TILT)  # tilt on channel 1
    print(f"Servos initialized to default position: "
          f"pan={DEFAULT_PULSE_US_PAN}µs, tilt={DEFAULT_PULSE_US_TILT}µs")

    # --- Incremental gimbal state ---
    # Current servo positions (pulse µs) - updated incrementally
    pan_pulse = DEFAULT_PULSE_US_PAN
    tilt_pulse = DEFAULT_PULSE_US_TILT

    # EMA smoothed pulse positions (for ultra-smooth output)
    pan_pulse_smooth = float(pan_pulse)
    tilt_pulse_smooth = float(tilt_pulse)

    # Target lock - stays on one tag until lost
    target_tag_id = None

    # Max angular velocity (degrees per frame) to prevent square hunting
    MAX_DEG_PER_FRAME = 0.3

    print("Tracking started. Deadband: {} pixels. KP: {} deg/px. EMA: {}"
          .format(DEADBAND_PIXELS, KP_DEG_PER_PIX, EMA_ALPHA))

    # Load camera calibration
    mtx, dist = load_calibration('/home/swarmly/all_about_swarmly/calibration/camera_calibration.npz')

    # AprilTag detector
    detector = Detector(families="tag36h11", nthreads=4,
                        quad_decimate=1.5, refine_edges=1, decode_sharpening=0.5)

    # Camera setup
    WIDTH, HEIGHT, FPS = 640, 480, 30
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)

    # Set camera controls for sharp frames
    ctrls = {
        "auto_exposure": 1,
        "exposure_dynamic_framerate": 0,
        "exposure_time_absolute": 100,
        "gain": 200,
    }
    for k, v in ctrls.items():
        subprocess.run(["v4l2-ctl", "-d", "/dev/video0", "-c", f"{k}={v}"],
                       stderr=subprocess.DEVNULL)

    t0 = time.time()
    frame_count = 0

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("Failed to grab frame")
                time.sleep(0.01)
                continue

            frame_count += 1
            if time.time() - t0 >= 1.0:
                print(f"--- {frame_count} FPS")
                t0 = time.time()
                frame_count = 0

            # Detect AprilTags
            tags = detect_tags(frame, detector)

            if tags:
                # Target Lock: prefer the tag we were tracking; fallback to first
                if target_tag_id is not None:
                    matching = [tg for tg in tags if tg.tag_id == target_tag_id]
                    t = matching[0] if matching else tags[0]
                else:
                    t = tags[0]
                target_tag_id = t.tag_id

                cx, cy = map(int, t.center)

                # Pixel error from image center
                err_x = cx - WIDTH // 2
                err_y = cy - HEIGHT // 2

                # --- Incremental tracking with EMA + Velocity Limiting ---
                # 1. Deadband: zero command inside deadband
                if abs(err_x) <= DEADBAND_PIXELS:
                    dx_deg = 0.0
                else:
                    dx_deg = KP_DEG_PER_PIX * err_x * PAN_INVERT

                if abs(err_y) <= DEADBAND_PIXELS:
                    dy_deg = 0.0
                else:
                    dy_deg = KP_DEG_PER_PIX * err_y * TILT_INVERT

                # 2. Velocity limiting (prevents square hunting)
                max_step = MAX_DEG_PER_FRAME
                if dx_deg > max_step: dx_deg = max_step
                if dx_deg < -max_step: dx_deg = -max_step
                if dy_deg > max_step: dy_deg = max_step
                if dy_deg < -max_step: dy_deg = -max_step

                # 3. Convert degrees to pulse width adjustment
                dx_us = dx_deg * MICROS_PER_DEGREE
                dy_us = dy_deg * MICROS_PER_DEGREE

                # 4. Accumulate position (incremental tracking)
                pan_pulse += dx_us
                tilt_pulse += dy_us

                # 5. Clamp to servo limits
                pan_pulse = max(500, min(2500, pan_pulse))
                tilt_pulse = max(500, min(2500, tilt_pulse))

                # 6. Heavy EMA smoothing for buttery-smooth motion
                pan_pulse_smooth = EMA_ALPHA * pan_pulse + (1.0 - EMA_ALPHA) * pan_pulse_smooth
                tilt_pulse_smooth = EMA_ALPHA * tilt_pulse + (1.0 - EMA_ALPHA) * tilt_pulse_smooth

                # 7. Send smoothed pulses to servos
                pca9685_set_pulse_us(bus, 0, pan_pulse_smooth)
                pca9685_set_pulse_us(bus, 1, tilt_pulse_smooth)

                # Print status
                print(f"tag {t.tag_id}  err=({err_x:+4d},{err_y:+4d}) | "
                      f"pan={pan_pulse_smooth:.0f}µs tilt={tilt_pulse_smooth:.0f}µs")

                if not args.headless:
                    # Draw results
                    pts = t.corners.astype(int).reshape(-1, 1, 2)
                    cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
                    cv2.putText(frame, f"id {t.tag_id}", (cx - 20, cy),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                    cv2.drawMarker(frame, (WIDTH // 2, HEIGHT // 2),
                                  (255, 0, 0), cv2.MARKER_CROSS, 20, 1)
            else:
                # No tag detected
                if frame_count % 30 == 0:  # Every ~1 second at 30 FPS
                    print("No tag detected")

            # Display window
            if not args.headless:
                cv2.imshow("AprilTag Tracking", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break

    except KeyboardInterrupt:
        print("\nStopping tracking loop...")

    finally:
        # Reset servos to default position on exit
        pca9685_set_pulse_us(bus, 0, DEFAULT_PULSE_US_PAN)
        pca9685_set_pulse_us(bus, 1, DEFAULT_PULSE_US_TILT)

        cap.release()
        cv2.destroyAllWindows()
        bus.close()


if __name__ == "__main__":
    main()