import time
import board
import busio
from adafruit_pca9685 import PCA9685
from adafruit_motor import servo

i2c = busio.I2C(board.SCL, board.SDA)
pca = PCA9685(i2c)
pca.frequency = 50

pan = servo.Servo(pca.channels[0], min_pulse=500, max_pulse=2500)

pan.angle = 0
time.sleep(1)
pan.angle = 90
time.sleep(1)
pan.angle = 180
time.sleep(1)
pan.angle = 90
