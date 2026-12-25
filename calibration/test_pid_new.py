#!/usr/bin/env python3
"""Test updated PID with new settings."""

import sys
sys.path.insert(0, '/home/swarmly/all_about_swarmly/calibration')
from tracking_loop import PIDController, PULSE_SCALE, DEADBAND_PIXELS

pid_pan = PIDController(kp=0.1, ki=0.01, kd=0.05, output_min=-50, output_max=50, deadband_width=DEADBAND_PIXELS)

print("=" * 60)
print("UPDATED PID TEST")
print(f"PULSE_SCALE = {PULSE_SCALE} µs/PID unit")
print(f"DEADBAND_PIXELS = {DEADBAND_PIXELS}")
print(f"DEFAULT_PULSE_US_PAN = 1500 µs")
print("=" * 60)
print()

# Simulate: error of 10, then 0, then 10, then 0...
print("Scenario: error=10, then error=0 (tag centered), repeat")
print(f"Pulse width = 1500 + output * {PULSE_SCALE}")
print()

for cycle in range(4):
    # Cycle 1: error = 10 (tag 10 pixels off-center)
    out1 = pid_pan.compute(10)
    pulse1 = 1500 + out1 * PULSE_SCALE
    print(f"Cycle {cycle+1}, err=10: out={out1:>5.1f} → pulse={pulse1:>6.1f} µs (integral={pid_pan.integral:.1f})")

    # Cycle 2: error = 0 (tag centered - deadband triggers integral reset)
    out2 = pid_pan.compute(0)
    pulse2 = 1500 + out2 * PULSE_SCALE
    print(f"       err=0:   out={out2:>5.1f} → pulse={pulse2:>6.1f} µs (integral={pid_pan.integral:.1f})")

    # Cycle 3: error = -10 (tag 10 pixels off-center other side)
    out3 = pid_pan.compute(-10)
    pulse3 = 1500 + out3 * PULSE_SCALE
    print(f"       err=-10:  out={out3:>5.1f} → pulse={pulse3:>6.1f} µs (integral={pid_pan.integral:.1f})")

    # Cycle 4: error = 0
    out4 = pid_pan.compute(0)
    pulse4 = 1500 + out4 * PULSE_SCALE
    print(f"       err=0:   out={out4:>5.1f} → pulse={pulse4:>6.1f} µs (integral={pid_pan.integral:.1f})")

print()
print("Larger errors:")
for err in [20, 50, 100, 200]:
    out = pid_pan.compute(err)
    pulse = 1500 + out * PULSE_SCALE
    print(f"  err={err:>3}: out={out:>5.1f} → pulse={pulse:>6.1f} µs")

print()
print("Pulse width range: 1500 ± (max_output * PULSE_SCALE) = 1500 ± 250 µs = 1250–1750 µs")
print("This is much smaller than the old 1000–2000 µs range!")