from machine import Pin, PWM
import time
from servo import Servo

MAX_SPEED = 65535
Kp = 30000
Kp_corner = 10000
Kd = 30000
D_KEEP = 0.95
start_wait = 0
start_gap =250
stop_delay = 300
finish = 5
weight = [-2,-0.83,0,0.83,2]
angle = {"left" : 180, "centre" : 90, "right" : 0}
plan = [("left", 500),("right", 500), ("centre", 0), ("left", 0), ("left", 0)]

def motor_pin(pin_number):
    motor = PWM(Pin(pin_number))
    motor.freq(5000)
    motor.duty_u16(0)
    return motor

sensors = [Pin(n, Pin.IN, Pin.PULL_DOWN) for n in (13,12,11,10,9)]
LF = motor_pin(19)
LB = motor_pin(18)
RF = motor_pin(17)
RB = motor_pin(16) 

arm = Servo(pin_id=4) 

def clamp(x):
    return int(max(-MAX_SPEED, min(MAX_SPEED, x)))

def left(speed):
    speed = clamp(speed)
    if speed >= 0:
        LF.duty_u16(0)
        LB.duty_u16(speed)
    else:
        LF.duty_u16(-speed)
        LB.duty_u16(0)
def right(speed):
    speed = clamp(speed) 
    if speed >= 0:
        RF.duty_u16(0)
        RB.duty_u16(speed)
    else:
        RF.duty_u16(-speed)
        RB.duty_u16(0)

def run():
    start = time.ticks_ms()
    last_seen = start
    next_loop = time.ticks_ms()
    last_error = 0
    D = 0
    last_side = 0
    after_bar = 100

    while True:
        now = time.ticks_ms()
        s = [p.value() for p in sensors]
        black = s.count(0)
        if black == 5:
            after_bar = 0
        else:
            after_bar += 1
        if black == 0 and after_bar < 40:
            left(MAX_SPEED)
            right(MAX_SPEED)
            time.sleep_ms(300)
            return 
        if black > 0:
            total = 0
            for i in range(5):
                if s[i] == 0:
                    total += weight[i]
                error = total/black

            if s[4] == 0 and s[0] == 1: 
                    last_side = 1
            elif s[0] == 0 and s[4] == 1:
                    last_side = -1
        else:
            error = 3 * last_side

        P = Kp * error + Kp_corner*error*abs(error)
        D = D * D_KEEP + Kd*(error - last_error)
        last_error = error
        correction = P + D
        if correction >=0:
            left(MAX_SPEED)
            right(MAX_SPEED - correction)
        else: 
            left(MAX_SPEED + correction)
            right(MAX_SPEED)

        time.sleep_us(700)


try:
    left(0) 
    right(0)
    time.sleep_ms(start_wait)
    run()
finally: 
    left(0)
    right(0)