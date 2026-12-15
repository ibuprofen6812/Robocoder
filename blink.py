import machine
from machine import Pin 
import time
from servo import Servo

#------------------------setup-----------------------------
#Left motor
LF = machine.PWM(Pin(19)) 
LB = machine.PWM(Pin(18))
LF.freq(5000)#5000 HZ, change speed of robot
LB.freq(5000)
#Right motor
RF = machine.PWM(Pin(16))
RB = machine.PWM(Pin(17))
RF.freq(5000)
RB.freq(5000)

BASE_SPEED = 40000
SLOW_SPEED = 25000
TURN_SPEED = 35000
def MoveLeft(speed):
    if speed >= 0:
        LF.duty_u16(0)
        LB.duty_u16(speed)
    else:
        LF.duty_u16(-speed)
        LB.duty_u16(0)
def MoveRight(speed):
    if speed >= 0:
        RF.duty_u16(0)
        RB.duty_u16(speed)
    else:
        RF.duty_u16(-speed)
        RB.duty_u16(0)
def MoveMotors(left, right):
    MoveLeft(left)
    MoveRight(right)
def Forward():
    MoveMotors(BASE_SPEED, BASE_SPEED)

while True:
    Forward()
    time.sleep_ms(500)
    LF.duty_u16(0)
    LB.duty_u16(0)
    RF.duty_u16(0)
    RB.duty_u16(0)
    time.sleep_ms(500)

chiah weijie
