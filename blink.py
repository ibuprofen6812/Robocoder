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

#------------------------setup-----------------------------
#Left motor
LF = machine.PWM(Pin(19)) 
LB = machine.PWM(Pin(18))
LF.freq(5000) #5000 HZ, change speed of robot
LB.freq(5000)
#Right motor
RF = machine.PWM(Pin(16))
RB = machine.PWM(Pin(17))
RF.freq(5000)
RB.freq(5000)
SERVO = Servo(pin_id=4)

#servo = PWM(Pin(4))
#servo.freq(50)

BASE_SPEED = 40000
SLOW_SPEED = 25000
TURN_SPEED = 35000
def right(speed):
    if speed >= 0:
        LF.duty_u16(0)
        LB.duty_u16(speed)
    else:
        LF.duty_u16(-speed)
        LB.duty_u16(0)
def left(speed):
    if speed >= 0:
        RF.duty_u16(0)
        RB.duty_u16(speed)
    else:
        RF.duty_u16(-speed)
        RB.duty_u16(0)
def MoveMotors(left_speed, right_speed):
    left(left_speed)
    right(right_speed)
def Forward():
    MoveMotors(BASE_SPEED, BASE_SPEED)
def stop():
    LF.duty_u16(0)
    LB.duty_u16(0)
    RF.duty_u16(0)
    RB.duty_u16(0)
def reverse():
    MoveMotors(-BASE_SPEED, -BASE_SPEED)

# left() drives the right wheels, right() drives the left wheels
def soft_left():
    left(BASE_SPEED)
    right(SLOW_SPEED)
def hard_left():
    left(TURN_SPEED)
    right(-TURN_SPEED)
def soft_right():
    right(BASE_SPEED)
    left(SLOW_SPEED)
def hard_right():
    right(TURN_SPEED)
    left(-TURN_SPEED)

while True: 
    s = (S1.value(),S2.value(),S3.value(),S4.value(),S5.value()) #check the sequence
    if s in ((1,1,0,1,1),(1,0,0,0,1),(0,0,1,0,0),(0,1,0,1,0),(0,1,1,1,0),(1,0,1,0,1)):
        Forward()
    elif s in ((1,0,1,1,1),(1,0,0,1,1)):
        soft_left()
    elif s in ((0,1,1,1,1),(0,0,1,1,1),(0,0,0,1,1),(0,0,0,0,1),(0,0,0,1,0),(0,0,1,1,0),(0,0,1,0,1),(0,1,0,0,1),(0,1,0,1,1),(0,1,1,0,1)):
        hard_left()
    elif s in ((1,1,1,0,1),(1,1,0,0,1)):
        soft_right()
    elif s in ((1,1,1,1,0),(1,1,1,0,0),(1,1,0,0,0),(1,0,0,0,0),(0,1,0,0,0),(0,1,1,0,0),(1,0,1,0,0),(1,0,0,1,0),(1,1,0,1,0),(1,0,1,1,0)):
        hard_right()
    elif s == (0,0,0,0,0): 
        stop()
        time.sleep(1) 
    else:
        stop()