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
BASE_SPEED = 62000
MAX_SPEED = 65535
weight = [-2.0,-0.85,0,0.85,2.0]
Kp = 26000
Kd = 13000 
error = 0
last_error = 0
smooth = 0
angle = {"left" : 180,
         "right" : 0,
         "skip":90}
plan = [("left", 500),("right", 500), ("skip", 0), ("left", 9000), ("left", 0)]
junction = 0
last_seen = time.ticks_ms()
passed_at = time.ticks_ms()
HOLD = 500         # ms to keep the arm out after a junction
STOP_DELAY = 300   # ms to keep driving after the last junction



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

def log(text):
    print(text)
    with open("log.txt", "a") as f:    # saved on the Pico, so it can be read after a run
        f.write(text + "\n")

log("new run")
start_time = time.ticks_ms()   # start the stopwatch

while True:
    s = (S1.value(), S2.value(), S3.value(), S4.value(), S5.value())
    now = time.ticks_ms()
    if s == (0, 0, 0, 0, 0):
        if time.ticks_diff(now, last_seen) > 500:
            junction += 1
            passed_at = now
            log("junction " + str(junction) + " at " + str(time.ticks_diff(now, start_time)) + " ms")
        last_seen = now
    since = time.ticks_diff(now, passed_at)
    side, delay = plan[junction] if junction < len(plan) else ("skip", 0)
    if junction == 0 or junction == 4 or since > HOLD:
        SERVO.write(angle[side] if since >= delay else 90)

    # after the last junction: go straight a little, then stop
    if junction >= len(plan):
        if since < STOP_DELAY:
            left(BASE_SPEED)      # same speed on both wheels, sensors ignored
            right(BASE_SPEED)
            continue              # skip the line following below
        left(0)
        right(0)
        run_time = time.ticks_diff(passed_at, start_time) / 1000   # seconds to the last junction
        print("run time:", run_time, "s")
        with open("times.txt", "a") as f:    # "a" adds to the file, keeping old times
            f.write(str(run_time) + " s\n")
        break
    active = []
    total = 0
    D = 0
    for i in range(5):
        if s[i] == 0:
            active.append(i)

    for i in active:
        total = total + weight[i]
    
    if active:
        error = total/len(active)
    elif error > 0:
        error = 4        # line lost: turn hard
    elif error < 0:
        error = -4
    
    smooth = 0.7 * smooth + 0.3 * error    # ease toward the new error

    P = Kp * smooth
    D = Kd * (smooth - last_error)
    last_error = smooth
    correction = P + D

    speed = BASE_SPEED - 5000 * abs(smooth)
    left(clamp(speed + correction))
    right(clamp(speed - correction))
    time.sleep_ms (5)




