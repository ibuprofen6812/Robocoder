from servo import Servo
import time

SERVO = Servo(pin_id=4)

for angle in (90, 0, 90, 180, 90):
    print(angle)
    SERVO.write(angle)
    time.sleep(2)