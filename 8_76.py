import machine
from machine import Pin, PWM
import time
from servo import Servo #ignore error
#initialise sensors
S1 = Pin(13, Pin.IN, Pin.PULL_DOWN)
S2 = Pin(12, Pin.IN, Pin.PULL_DOWN)
S3 = Pin(11, Pin.IN, Pin.PULL_DOWN)
S4 = Pin(10, Pin.IN, Pin.PULL_DOWN)
S5 = Pin(9, Pin.IN, Pin.PULL_DOWN)
BASE_SPEED = 65000
MAX_SPEED = 65535
weight = [-2.5,-1,0,1,2.5]
Kp = 29000
Kd = 12000
error = 0
last_error = 0
D = 0
angle = {"left" : 180,
         "right" : 0,
         "skip":90}
plan = [("left", 500),("right", 500), ("skip", 0), ("left", 9000), ("left", 0)]
junction = 0
last_seen = time.ticks_ms()
passed_at = time.ticks_ms()
HOLD = 500         # ms to keep the arm out after a junction



#------------------------setup-----------------------------
#Left motor
LF = machine.PWM(Pin(19)) 
LB = machine.PWM(Pin(18))
LF.freq(5000) #5000 HZ, change speed of robot
LB.freq(5000)
#Right motor
RF = machine.PWM(Pin(17))
RB = machine.PWM(Pin(16))
RF.freq(5000)
RB.freq(5000)
SERVO = Servo(pin_id=4)
def left(speed):
    if speed >= 0:
        LF.duty_u16(0)
        LB.duty_u16(speed)
    else:
        LF.duty_u16(-speed)
        LB.duty_u16(0)
def right(speed):
    if speed >= 0:
        RF.duty_u16(0)
        RB.duty_u16(speed)
    else:
        RF.duty_u16(-speed)
        RB.duty_u16(0)

def clamp(x):
    return int(max(-MAX_SPEED, min(MAX_SPEED, x)))  # duty_u16 needs an int

while True:
    s = (S1.value(), S2.value(), S3.value(), S4.value(), S5.value())
    now = time.ticks_ms()
    if s == (0, 0, 0, 0, 0):
        if time.ticks_diff(now, last_seen) > 500:
            junction += 1
            passed_at = now
            print("junction", junction)
        last_seen = now
    since = time.ticks_diff(now, passed_at)
    side, delay = plan[junction] if junction < len(plan) else ("skip", 0)
    if junction == 0 or junction == 4 or since > HOLD:
        SERVO.write(angle[side] if since >= delay else 90)

    # after the last junction: keep driving straight, sensors ignored
    if junction >= len(plan):
        left(BASE_SPEED)
        right(BASE_SPEED)
        continue              # skip the line following below
    active = []
    total = 0
    for i in range(5):
        if s[i] == 0:
            active.append(i)

    for i in active:
        total = total + weight[i]
    
    if active:
        error = total/len(active)
    elif error > 0: 
        error = 3        # line lost: turn hard
    elif error < 0:
        error = -3
    
    P = Kp * error
    D = 0.9 * D + Kd * (error - last_error)    # each kick fades over several loops
    last_error = error
    correction = P + D 

    speed = BASE_SPEED - 5000 * error
    left(clamp(speed + correction))
    right(clamp(speed - correction))
    time.sleep_us(2500)




