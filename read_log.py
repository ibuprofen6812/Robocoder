from machine import Pin, PWM

# main.py may have been running, so turn the motors off first
for pin in (16, 17, 18, 19):
    PWM(Pin(pin)).duty_u16(0)

try:
    print(open("log.txt").read())
except OSError:
    print("no log saved yet")
