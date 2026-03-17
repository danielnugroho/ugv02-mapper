import time
import board
import busio
from adafruit_bno08x.i2c import BNO08X_I2C
from adafruit_bno08x import BNO_REPORT_ROTATION_VECTOR

i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
bno = BNO08X_I2C(i2c)
bno.enable_feature(BNO_REPORT_ROTATION_VECTOR)

print("Rotate the robot slowly and watch the quaternion change...")
for _ in range(200):
    quat = bno.quaternion
    if quat:
        print(f"Quat: i={quat[0]:.3f} j={quat[1]:.3f} k={quat[2]:.3f} real={quat[3]:.3f}")
    time.sleep(0.25)
