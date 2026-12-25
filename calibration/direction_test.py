#!/usr/bin/env python3
"""Interactive direction test.
Moves servos ±100 µs and asks for direction.
"""
import smbus2
import time

bus = smbus2.SMBus(1)
PCA9685_ADDR = 0x40

# Init
bus.write_byte_data(0x40, 0x00, 0x00)
bus.write_byte_data(0x40, 0xFE, 121)
bus.write_byte_data(0x40, 0x00, 0x00)

def set_pulse(channel, pulse_us):
    ticks = int(round(pulse_us * 4096 / 20000))
    ticks = max(102, min(512, ticks))
    reg_base = 6 + 4 * channel
    bus.write_byte_data(0x40, reg_base, 0)
    bus.write_byte_data(0x40, reg_base + 1, 0)
    bus.write_byte_data(0x40, reg_base + 2, ticks & 0xFF)
    bus.write_byte_data(0x40, reg_base + 3, ticks >> 8)

pan_center = 2330
tilt_center = 1460

print(f"Centering: Pan={pan_center}, Tilt={tilt_center}")
set_pulse(0, pan_center)
set_pulse(1, tilt_center)
time.sleep(2)

print("\n--- PAN Direction Test ---")
print("Moving Pan to 2430 (+100)...")
set_pulse(0, 2430)
time.sleep(2)
print("Moving Pan back to 2330...")
set_pulse(0, 2330)
time.sleep(2)
print("Moving Pan to 2230 (-100)...")
set_pulse(0, 2230)
time.sleep(2)
set_pulse(0, 2330)

print("\n--- TILT Direction Test ---")
print("Moving Tilt to 1560 (+100)...")
set_pulse(1, 1560)
time.sleep(2)
print("Moving Tilt back to 1460...")
set_pulse(1, 1460)
time.sleep(2)
print("Moving Tilt to 1360 (-100)...")
set_pulse(1, 1360)
time.sleep(2)
set_pulse(1, 1460)

print("\nDone. Please tell me:")
print("1. Did PAN +100 move it LEFT or RIGHT?")
print("2. Did TILT +100 move it UP or DOWN?")
bus.close()