import curses
import time
import board
import busio
from adafruit_pca9685 import PCA9685
from adafruit_motor import servo

i2c = busio.I2C(board.SCL, board.SDA)
pca = PCA9685(i2c)
pca.frequency = 50

pan = servo.Servo(pca.channels[0], min_pulse=500, max_pulse=2500)
tilt = servo.Servo(pca.channels[1], min_pulse=500, max_pulse=2500)

pan_angle = 90
tilt_angle = 90
pan.angle = pan_angle
tilt.angle = tilt_angle

STEP = 5  # degrees per keypress

def clamp(val, lo=0, hi=180):
    return max(lo, min(hi, val))

def main(stdscr):
    global pan_angle, tilt_angle
    curses.cbreak()
    stdscr.keypad(True)
    stdscr.nodelay(False)
    stdscr.addstr(0, 0, "WASD to move, Q to quit")
    stdscr.addstr(1, 0, f"Pan: {pan_angle}  Tilt: {tilt_angle}")
    stdscr.refresh()

    while True:
        key = stdscr.getch()

        if key == ord('a'):
            pan_angle = clamp(pan_angle - STEP)
        elif key == ord('d'):
            pan_angle = clamp(pan_angle + STEP)
        elif key == ord('w'):
            tilt_angle = clamp(tilt_angle + STEP)
        elif key == ord('s'):
            tilt_angle = clamp(tilt_angle - STEP)
        elif key == ord('q'):
            break

        pan.angle = pan_angle
        tilt.angle = tilt_angle

        stdscr.addstr(1, 0, f"Pan: {pan_angle}  Tilt: {tilt_angle}   ")
        stdscr.refresh()

curses.wrapper(main)
