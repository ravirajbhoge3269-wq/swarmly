#!/usr/bin/env python3
"""Interactive servo pulse width finder.

Use keyboard to adjust pulse widths and see exact values.
Find the pulse widths where servos point to your desired "home" position.

Controls:
  a/d = Pan left/right (adjust by STEP µs)
  w/s = Tilt up/down (adjust by STEP µs)
  A/D = Pan fast left/right (adjust by FAST_STEP µs)
  W/S = Tilt fast up/down (adjust by FAST_STEP µs)
  c = Center both to 1500 µs
  p = Print current pulse widths (copy these as defaults)
  q = Quit

Usage:
    python3 find_servo_position.py
"""

import sys

# Try Adafruit library
try:
    import board
    import busio
    from adafruit_pca9685 import PCA9685
    from adafruit_motor import servo as motor_servo
    USING_LIBRARY = True
except ImportError:
    USING_LIBRARY = False
    import smbus2

# Configuration
STEP = 10         # µs per keypress (fine)
FAST_STEP = 50    # µs per keypress (coarse)
PULSE_MIN = 500
PULSE_MAX = 2500
DEFAULT_CENTER = 1500

# State
pan_pulse = DEFAULT_CENTER
tilt_pulse = DEFAULT_CENTER

def clamp(val, lo=PULSE_MIN, hi=PULSE_MAX):
    return max(lo, min(hi, val))

def print_status():
    print(f"\rPan: {pan_pulse:4d} µs  |  Tilt: {tilt_pulse:4d} µs  ", end="", flush=True)

def send_pulses_library(pca):
    """Send pulses using Adafruit library."""
    pan_servo = motor_servo.Servo(pca.channels[0], min_pulse=500, max_pulse=2500)
    tilt_servo = motor_servo.Servo(pca.channels[1], min_pulse=500, max_pulse=2500)

    # Convert pulse to angle for library
    # angle = 180 * (pulse - 500) / 2000
    pan_angle = 180 * (pan_pulse - 500) / 2000
    tilt_angle = 180 * (tilt_pulse - 500) / 2000
    pan_servo.angle = pan_angle
    tilt_servo.angle = tilt_angle

def send_pulses_raw(bus):
    """Send pulses using raw I2C."""
    def set_pulse(channel, pulse_us):
        ticks = int(round(pulse_us * 4096 / 20000))
        ticks = max(102, min(512, ticks))
        reg_base = 6 + 4 * channel
        # ON registers (pulse starts at 0)
        bus.write_byte_data(0x40, reg_base, 0)       # ON_L = 0
        bus.write_byte_data(0x40, reg_base + 1, 0)   # ON_H = 0
        # OFF registers (pulse ends at ticks)
        bus.write_byte_data(0x40, reg_base + 2, ticks & 0xFF)     # OFF_L
        bus.write_byte_data(0x40, reg_base + 3, ticks >> 8)       # OFF_H

    set_pulse(0, pan_pulse)
    set_pulse(1, tilt_pulse)

def main():
    global pan_pulse, tilt_pulse

    print("=" * 60)
    print("Interactive Servo Position Finder")
    print("=" * 60)
    print(f"Controls:")
    print(f"  a/d  = Pan left/right  ({STEP} µs)")
    print(f"  w/s  = Tilt up/down    ({STEP} µs)")
    print(f"  A/D  = Pan fast        ({FAST_STEP} µs)")
    print(f"  W/S  = Tilt fast       ({FAST_STEP} µs)")
    print(f"  c    = Center both (1500 µs)")
    print(f"  p    = Print current values")
    print(f"  q    = Quit")
    print("=" * 60)
    print()
    print("Adjust until servos point to your desired 'home' position.")
    print("Then press 'p' to see the exact pulse widths to use as defaults.")
    print()

    if USING_LIBRARY:
        i2c = busio.I2C(board.SCL, board.SDA)
        pca = PCA9685(i2c)
        pca.frequency = 50
    else:
        import time
        bus = smbus2.SMBus(1)
        # Proper PCA9685 init for 50 Hz
        bus.write_byte_data(0x40, 0x00, 0x00)  # Reset
        # Sleep mode to set prescale
        old_mode = bus.read_byte_data(0x40, 0x00)
        bus.write_byte_data(0x40, 0x00, (old_mode & 0x7F) | 0x10)
        bus.write_byte_data(0x40, 0xFE, 121)   # 50 Hz
        bus.write_byte_data(0x40, 0x00, old_mode & 0xEF)
        time.sleep(0.005)
        bus.write_byte_data(0x40, 0x00, (old_mode & 0xEF) | 0x80)
        bus.write_byte_data(0x40, 0x01, 0x04)  # Totem pole

    # Start at center
    if USING_LIBRARY:
        send_pulses_library(pca)
    else:
        send_pulses_raw(bus)

    print_status()

    try:
        while True:
            # Simple input (works in terminal)
            key = sys.stdin.read(1)

            if key == 'q':
                break
            elif key == 'a':
                pan_pulse = clamp(pan_pulse - STEP)
            elif key == 'd':
                pan_pulse = clamp(pan_pulse + STEP)
            elif key == 'w':
                tilt_pulse = clamp(tilt_pulse + STEP)  # w = up
            elif key == 's':
                tilt_pulse = clamp(tilt_pulse - STEP)  # s = down
            elif key == 'A':
                pan_pulse = clamp(pan_pulse - FAST_STEP)
            elif key == 'D':
                pan_pulse = clamp(pan_pulse + FAST_STEP)
            elif key == 'W':
                tilt_pulse = clamp(tilt_pulse + FAST_STEP)
            elif key == 'S':
                tilt_pulse = clamp(tilt_pulse - FAST_STEP)
            elif key == 'c':
                pan_pulse = DEFAULT_CENTER
                tilt_pulse = DEFAULT_CENTER
            elif key == 'p':
                print()
                print(f"DEFAULT_PULSE_US_PAN  = {pan_pulse}")
                print(f"DEFAULT_PULSE_US_TILT = {tilt_pulse}")
                print("(Copy these values to tracking_loop.py)")
            else:
                continue

            # Send updated pulses
            if USING_LIBRARY:
                send_pulses_library(pca)
            else:
                send_pulses_raw(bus)

            print_status()

    except KeyboardInterrupt:
        pass
    finally:
        # Reset to center on exit
        pan_pulse = DEFAULT_CENTER
        tilt_pulse = DEFAULT_CENTER
        if USING_LIBRARY:
            send_pulses_library(pca)
            pca.deinit()
        else:
            send_pulses_raw(bus)
            bus.close()
        print()
        print("Servos centered on exit. Done.")

if __name__ == "__main__":
    main()