#!/usr/bin/env python3
"""Test PID with deadband behavior."""

import sys
sys.path.insert(0, '/home/swarmly/all_about_swarmly/calibration')
from tracking_loop import PIDController

pid_pan = PIDController(kp=0.1, ki=0.01, kd=0.05, output_min=-50, output_max=50, deadband_width=5)
pid_tilt = PIDController(kp=0.1, ki=0.01, kd=0.05, output_min=-50, output_max=50, deadband_width=5)

print("=" * 60)
print("PID WITH DEADBAND TEST")
print("=" * 60)
print("deadband_width=5 means: |error| <= 5 → integral resets")
print()

# Simulate: error of 10, then 0, then 10, then 0...
print("Scenario: error=10, then error=0 (tag centered), repeat")
print()

for cycle in range(6):
    # Cycle 1: error = 10
    out1 = pid_pan.compute(10)
    print(f"Cycle {cycle+1}, error=10: pan_out={out1:.1f}, integral={pid_pan.integral:.1f}")

    # Cycle 2: error = 0 (tag centered - deadband triggers integral reset)
    out2 = pid_pan.compute(0)
    print(f"       error=0:   pan_out={out2:.1f}, integral={pid_pan.integral:.1f}")

    # Cycle 3: error = 10 again
    out3 = pid_pan.compute(10)
    print(f"       error=10:  pan_out={out3:.1f}, integral={pid_pan.integral:.1f}")

    # Cycle 4: error = 0
    out4 = pid_pan.compute(0)
    print(f"       error=0:   pan_out={out4:.1f}, integral={pid_pan.integral:.1f}")

print()
print("Key: integral resets to 0 when |error| <= 5 (deadband)")
print("This keeps the servo at center when tag is tracked.")