#!/usr/bin/env python3
"""Simple PCA9685 pulse verification test - FIXED.

Correctly sets both ON and OFF registers.
"""

import smbus2

bus = smbus2.SMBus(1)
PCA9685_ADDR = 0x40

# Initialize PCA9685 for 50 Hz
bus.write_byte_data(PCA9685_ADDR, 0x00, 0x00)  # Exit sleep
bus.write_byte_data(PCA9685_ADDR, 0xFE, 121)   # Prescale for 50 Hz
bus.write_byte_data(PCA9685_ADDR, 0x00, 0x00)  # Restart

print("PCA9685 initialized for 50 Hz")
print()

def set_pulse(channel, pulse_us):
    """Set pulse correctly - ON=0, OFF=ticks"""
    ticks = int(round(pulse_us * 4096 / 20000))
    ticks = max(102, min(512, ticks))

    reg_base = 6 + 4 * channel
    # ON registers (pulse starts at 0)
    bus.write_byte_data(PCA9685_ADDR, reg_base, 0)       # ON_L = 0
    bus.write_byte_data(PCA9685_ADDR, reg_base + 1, 0)   # ON_H = 0
    # OFF registers (pulse ends at ticks)
    bus.write_byte_data(PCA9685_ADDR, reg_base + 2, ticks & 0xFF)     # OFF_L
    bus.write_byte_data(PCA9685_ADDR, reg_base + 3, ticks >> 8)       # OFF_H

    return ticks

def read_pulse(channel):
    """Read back pulse from registers"""
    reg_base = 6 + 4 * channel
    on_l = bus.read_byte_data(PCA9685_ADDR, reg_base)
    on_h = bus.read_byte_data(PCA9685_ADDR, reg_base + 1)
    off_l = bus.read_byte_data(PCA9685_ADDR, reg_base + 2)
    off_h = bus.read_byte_data(PCA9685_ADDR, reg_base + 3)

    on_val = on_l | (on_h << 8)
    off_val = off_l | (off_h << 8)
    return on_val, off_val

# Test channel 0 (pan)
print("=== Channel 0 (PAN) ===")
test_pulses = [1000, 1500, 2000, 2330, 2430, 2230]

for pulse in test_pulses:
    ticks = set_pulse(0, pulse)
    on_val, off_val = read_pulse(0)
    actual_pulse = off_val * 20000 / 4096

    print(f"Req: {pulse:4d} µs | Ticks: {ticks:4d} | ON={on_val:4d} OFF={off_val:4d} | Actual: {actual_pulse:.1f} µs")

    import time
    time.sleep(1)

# Test channel 1 (tilt)
print("\n=== Channel 1 (TILT) ===")
test_pulses_tilt = [1000, 1460, 1560, 1360, 2000]

for pulse in test_pulses_tilt:
    ticks = set_pulse(1, pulse)
    on_val, off_val = read_pulse(1)
    actual_pulse = off_val * 20000 / 4096

    print(f"Req: {pulse:4d} µs | Ticks: {ticks:4d} | ON={on_val:4d} OFF={off_val:4d} | Actual: {actual_pulse:.1f} µs")

    time.sleep(1)

# Return to "center"
print("\nReturning to center (pan=2330, tilt=1460)...")
set_pulse(0, 2330)
set_pulse(1, 1460)

bus.close()
print("Done. Did any servo move?")