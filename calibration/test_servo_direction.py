#!/usr/bin/env python3
"""Verify servo directions and test tracking logic.

This will:
1. Show which way each servo moves with increasing/decreasing pulse
2. Test if the coordinate system is inverted
3. Help find the correct signs for tracking
"""

import sys
sys.path.insert(0, '/home/swarmly/all_about_swarmly/calibration')

# Use raw I2C for direct control
import smbus2

PCA9685_ADDR = 0x40

def set_pulse(bus, channel, pulse_us):
    ticks = int(round(pulse_us * 4096 / 20000))
    ticks = max(102, min(512, ticks))
    reg_base = 6 + 4 * channel
    bus.write_byte_data(0x40, reg_base, ticks & 0xFF)
    bus.write_byte_data(0x40, reg_base + 1, ticks >> 8)
    bus.write_byte_data(0x40, reg_base + 2, 0)
    bus.write_byte_data(0x40, reg_base + 3, 0)

def main():
    bus = smbus2.SMBus(1)

    pan_center = 2330
    tilt_center = 1460

    print("=" * 60)
    print("SERVO DIRECTION TEST")
    print("=" * 60)
    print(f"Pan center:  {pan_center} µs")
    print(f"Tilt center: {tilt_center} µs")
    print()
    print("This test will move each servo +100 µs and -100 µs from center.")
    print("Watch which direction the servo moves.")
    print()

    input("Press Enter to start PAN test (+100 µs = higher pulse)...")

    # Test PAN: +100 µs
    print(f"Moving PAN to {pan_center + 100} µs (+100 from center)...")
    set_pulse(bus, 0, pan_center + 100)
    input("Which way did it move? (left/right/none) Press Enter to continue...")

    # Test PAN: -100 µs
    print(f"Moving PAN to {pan_center - 100} µs (-100 from center)...")
    set_pulse(bus, 0, pan_center - 100)
    input("Which way did it move? (left/right/none) Press Enter to continue...")

    # Return to center
    print(f"Returning PAN to center ({pan_center} µs)...")
    set_pulse(bus, 0, pan_center)

    input("Press Enter to start TILT test (+100 µs = higher pulse)...")

    # Test TILT: +100 µs
    print(f"Moving TILT to {tilt_center + 100} µs (+100 from center)...")
    set_pulse(bus, 1, tilt_center + 100)
    input("Which way did it move? (up/down/none) Press Enter to continue...")

    # Test TILT: -100 µs
    print(f"Moving TILT to {tilt_center - 100} µs (-100 from center)...")
    set_pulse(bus, 1, tilt_center - 100)
    input("Which way did it move? (up/down/none) Press Enter to continue...")

    # Return to center
    print(f"Returning TILT to center ({tilt_center} µs)...")
    set_pulse(bus, 1, tilt_center)

    print()
    print("=" * 60)
    print("RESULTS")
    print("=" * 60)
    print("Based on your answers:")
    print("- If PAN +pulse = RIGHT, then positive err_x (tag right) needs +pulse")
    print("- If PAN +pulse = LEFT, then positive err_x (tag right) needs -pulse (INVERT)")
    print("- If TILT +pulse = UP, then positive err_y (tag down) needs -pulse (INVERT)")
    print("- If TILT +pulse = DOWN, then positive err_y (tag down) needs +pulse")
    print("=" * 60)

    bus.close()

if __name__ == "__main__":
    main()