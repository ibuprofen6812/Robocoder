import machine
from machine import Pin, PWM
import time
from servo import Servo #ignore error
import math 
#initialise sensors
S1 = Pin(13, Pin.IN, Pin.PULL_DOWN)
S2 = Pin(12, Pin.IN, Pin.PULL_DOWN)
S3 = Pin(11, Pin.IN, Pin.PULL_DOWN)
S4 = Pin(10, Pin.IN, Pin.PULL_DOWN)
S5 = Pin(9, Pin.IN, Pin.PULL_DOWN)
weight = [-2,-1,0,1,2]
Kp = 30000
Kd = 0 
error = 0
last_error = 0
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
BASE_SPEED = 40000
MAX_SPEED = 65535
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
    active = []
    total = 0

    for i in range(5):
        if s[i] == 0:
            active.append(i)

    for i in active:
        total = total + weight[i]
    
    if active:
        error = total/len(active)
    
    P = Kp * error
    D = Kd * (error - last_error)
    last_error = error
    correction = P + D 



    left(clamp(BASE_SPEED + correction))
    right(clamp(BASE_SPEED - correction))
    time.sleep_ms (5)




