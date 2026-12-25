#!/usr/bin/env python3
"""Test PID output values without camera or tags.

This simply runs the PID controller with various error values
to show what outputs it produces, and verifies the default
pulse width behavior.
"""

import sys
import argparse

# Import PID from tracking_loop module
sys.path.insert(0, '/home/swarmly/all_about_swarmly/calibration')
from tracking_loop import PIDController

pid_pan = PIDController(kp=0.1, ki=0.01, kd=0.05, output_min=-50, output_max=50)
pid_tilt = PIDController(kp=0.1, ki=0.01, kd=0.05, output_min=-50, output_max=50)

print("=" * 60)
print("PID OUTPUT TEST (no hardware needed)")
print("=" * 60)
print()
print("PID: Kp=0.1, Ki=0.01, Kd=0.05, output clamped ±50")
print()

# Test various error values
test_errors = [0, 10, -10, 50, -50, 100, -100, 200, -200]

print(f"{'Error':>8} {'Pan Out':>9} {'Pulse adj':>11} {'Tilt Out':>9} {'Tilt adj':>11}")
print("-" * 55)

for err in test_errors:
    pan_out = pid_pan.compute(err)
    tilt_out = pid_tilt.compute(err)
    pan_adj = pan_out * 10.0  # pulse_scale
    tilt_adj = tilt_out * 10.0
    print(f"{err:>8} {pan_out:>9.1f} {pan_adj:>11.1f} {tilt_out:>9.1f} {tilt_adj:>11.1f}")

print()
print("=" * 60)
print("Key insight:")
print("- With error=0: output ≈ small value (integral builds over time)")
print("- After many calls with same error: integral grows, output can clamp")
print("- pulse_scale=10 means PID output ±50 → pulse adj ±500 µs")
print("- DEFAULT 1500 µs + (±500 µs) = range 1000–2000 µs")
print("=" * 60)