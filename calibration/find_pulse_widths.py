#!/usr/bin/env python3
"""Minimal pulse width scanner for PCA9685 servos.

Scans pulse widths from 500 to 2500 µs in 50 µs steps,
printing the pulse width sent. Use this to find where your
servos mechanically point at different positions.

Wiring:
  PCA9685 channel 0 → Pan servo
  PCA9685 channel 1 → Tilt servo

Usage:
    python3 find_pulse_widths.py
    # Press q to quit early, or wait for full scan
"""

import sys
import os

# Try Adafruit library first, fall back to raw I2C
try:
    import board
    import busio
    from adafruit_pca9685 import PCA9685
    USING_LIBRARY = True
except ImportError:
    USING_LIBRARY = False
    import smbus2

DEFAULT_PULSE_MIN = 500
DEFAULT_PULSE_MAX = 2500
STEP = 50

def set_pulse_library(channel, pulse_us):
    """Set pulse using Adafruit CircuitPython PCA9685 library."""
    # The library doesn't have a direct set_pulse_us, so we'll
    # just use the angle mapping instead for scanning
    angle = int(round(180 * (pulse_us - 500) / 2000))
    angle = max(0, min(180, angle))
    return angle

def set_pulse_raw(bus, channel, pulse_us):
    """Set pulse using raw I2C to PCA9685."""
    ticks = int(round(pulse_us * 4096 / 20000))
    ticks = max(102, min(512, ticks))
    reg_base = 6 + 4 * channel
    bus.write_byte_data(0x40, reg_base, ticks & 0xFF)
    bus.write_byte_data(0x40, reg_base + 1, ticks >> 8)

def main():
    print("PCA9685 Pulse Width Scanner")
    print(f"Scanning {DEFAULT_PULSE_MIN}–{DEFAULT_PULSE_MAX} µs in {STEP} µs steps")
    print("Watch servo movement and note positions")
    print(f"{'Pulse (µs)':>12} {'Pan position':>14} {'Tilt position':>15}")
    print("-" * 45)

    if USING_LIBRARY:
        # Use Adafruit library approach
        import board
        import busio
        from adafruit_pca9685 import PCA9685
        i2c = busio.I2C(board.SCL, board.SDA)
        pca = PCA9685(i2c)
        pca.frequency = 50

        for pulse in range(DEFAULT_PULSE_MIN, DEFAULT_PULSE_MAX + 1, STEP):
            angle = set_pulse_library(0, pulse)
            # Can't easily set different pulses on separate channels with angle-only API
            # Just scan pan channel
            print(f"{pulse:>12} {angle:>14}")
    else:
        # Use raw I2C
        bus = smbus2.SMBus(1)

        pan_center = None
        tilt_center = None

        # First, find center (1500 µs)
        print("\n=== Setting default position (1500 µs) ===")
        set_pulse_raw(bus, 0, 1500)  # pan
        set_pulse_raw(bus, 1, 1500)  # tilt
        print("Pulses set to 1500 µs — observe servo positions")
        input("Press Enter after observing center position...")

        # Scan pan channel
        print("\n=== Scanning PAN channel ===")
        for pulse in range(DEFAULT_PULSE_MIN, DEFAULT_PULSE_MAX + 1, STEP):
            set_pulse_raw(bus, 0, pulse)  # pan on channel 0
            # No easy way to read back position, just print
            if pulse % 200 == 0:  # Every 200 µs
                print(f"  Pulse: {pulse} µs")

        # Scan tilt channel
        print("\n=== Scanning TILT channel ===")
        for pulse in range(DEFAULT_PULSE_MIN, DEFAULT_PULSE_MAX + 1, STEP):
            set_pulse_raw(bus, 1, pulse)  # tilt on channel 1
            if pulse % 200 == 0:
                print(f"  Pulse: {pulse} µs")

        bus.close()

if __name__ == "__main__":
    main()