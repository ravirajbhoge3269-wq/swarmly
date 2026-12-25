#!/usr/bin/env python3
"""Simple test: set PCA9685 servos to 1500 µs and hold.

This bypasses the PID and AprilTag detection entirely,
just sending 1500 µs pulses to see if the servos
move to the expected center position.
"""

import sys
import os

# Try Adafruit library first
try:
    import board
    import busio
    from adafruit_pca9685 import PCA9685
    USING_LIBRARY = True
except ImportError:
    USING_LIBRARY = False
    import smbus2

def set_pulse_library(channel, pulse_us):
    """Set pulse using Adafruit CircuitPython PCA9685 library."""
    # For scanning, we'll use angle approach
    from adafruit_motor import servo
    # Can't easily set arbitrary pulse with library, use raw instead
    return None

def set_pulse_raw(bus, channel, pulse_us):
    """Set pulse using raw I2C to PCA9685."""
    ticks = int(round(pulse_us * 4096 / 20000))
    ticks = max(102, min(512, ticks))
    reg_base = 6 + 4 * channel
    bus.write_byte_data(0x40, reg_base, ticks & 0xFF)
    bus.write_byte_data(0x40, reg_base + 1, ticks >> 8)

def main():
    print("=== Simple PCA9685 1500 µs Test ===")
    print("This will set both servos to 1500 µs (center) and hold")
    print("for 10 seconds. Observe servo positions.")
    print()

    if USING_LIBRARY:
        import board
        import busio
        from adafruit_pca9685 import PCA9685
        i2c = busio.I2C(board.SCL, board.SDA)
        pca = PCA9685(i2c)
        pca.frequency = 50

        # Use the library's servo control
        from adafruit_motor import servo as motor_servo
        pan_servo = motor_servo.Servo(pca.channels[0], min_pulse=500, max_pulse=2500)
        tilt_servo = motor_servo.Servo(pca.channels[1], min_pulse=500, max_pulse=2500)

        print("Setting pan and tilt to angle 90 (center)...")
        pan_servo.angle = 90
        tilt_servo.angle = 90
        print("Servos set to 90° (center). Holding for 10 seconds...")

        import time
        time.sleep(10)

        # Reset to center
        pan_servo.angle = 90
        tilt_servo.angle = 90
        print("Reset to center complete.")

        pca.deinit()
    else:
        # Raw I2C
        bus = smbus2.SMBus(1)

        print("Setting both channels to 1500 µs via raw I2C...")
        set_pulse_raw(bus, 0, 1500)  # pan
        set_pulse_raw(bus, 1, 1500)  # tilt
        print("Pulses set to 1500 µs. Holding for 10 seconds...")

        import time
        time.sleep(10)

        # Verify by reading back
        reg0 = bus.read_byte_data(0x40, 6)
        reg1 = bus.read_byte_data(0x40, 6 + 1)
        print(f"Channel 0 registers: ON_L={reg0}, ON_H={reg1}")

        bus.close()

    print("Done. Observe servo positions above.")

if __name__ == "__main__":
    main()