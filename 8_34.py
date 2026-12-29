from machine import Pin, PWM
import time
from servo import Servo

MAX_SPEED = 65535
Kp = 30000            # normal steering
Kp_corner = 40000     # extra steering at corners
STRAIGHT = 0.8        # steering strength on straights: 1 = full, smaller = smoother
TRIM = 1500           # fixes a robot that pulls to one side: + if it drifts left, - if right
INSIDE = 0.4          # how far to the inside of a bend to drive (0 = middle of the line)
INSIDE_STEP = 0.005   # how gently it moves there, per loop (smaller = smoother)
BRAKE = True          # True = brake the slower wheel, False = let it coast (old way)
start_wait = 0        # SET TO 2500 FOR THE CHALLENGE
start_gap = 250
junction_gap = 500
stop_delay = 300
weight = [-2, -0.83, 0, 0.83, 2]
angle = {"left": 180, "centre": 90, "right": 0}
plan = [("left", 500), ("right", 500), ("centre", 500), ("centre", 0), ("left", 0)]
finish = len(plan)    # junctions 1 to 4, then FINISH = 5


def motor_pin(pin_number):
    motor = PWM(Pin(pin_number))
    motor.freq(5000)
    motor.duty_u16(0)
    return motor


sensors = [Pin(n, Pin.IN, Pin.PULL_DOWN) for n in (13, 12, 11, 10, 9)]
LF = motor_pin(18)    # left forwards
LB = motor_pin(19)    # left backwards
RF = motor_pin(16)    # right forwards
RB = motor_pin(17)    # right backwards

arm = Servo(pin_id=4)


def clamp(x):
    return int(max(-MAX_SPEED, min(MAX_SPEED, x)))


# With BRAKE on, both pins get the same extra power. That brakes the wheel,
# so a wheel that has to slow down really slows down.
def left(speed):
    speed = clamp(speed)
    extra = 0
    if BRAKE:
        extra = MAX_SPEED - abs(speed)
    if speed >= 0:
        LF.duty_u16(speed + extra)
        LB.duty_u16(extra)
    else:
        LF.duty_u16(extra)
        LB.duty_u16(-speed + extra)


def right(speed):
    speed = clamp(speed)
    extra = 0
    if BRAKE:
        extra = MAX_SPEED - abs(speed)
    if speed >= 0:
        RF.duty_u16(speed + extra)
        RB.duty_u16(extra)
    else:
        RF.duty_u16(extra)
        RB.duty_u16(-speed + extra)


def run():
    last_side = 0
    junction = 0              # black bars passed so far
    target = 0                # where the line should be: 0 = middle, + right, - left
    bends = 0                 # after junction 3: 1 = left bends, 2 = past the 90 degree corner
    arm_side = "centre"       # where the arm is now
    last_seen = time.ticks_ms()    # last time a black bar was seen
    passed_at = last_seen          # when the last junction was passed

    while True:
        now = time.ticks_ms()
        s = [p.value() for p in sensors]
        black = s.count(0)

        # Between junctions 3 and 4: has it passed the 90 degree corner yet?
        if junction == 3:
            if bends == 0 and s[0] == 0 and s[2] == 1:
                bends = 1
            elif bends == 1 and s[4] == 0 and black == 1:
                bends = 2
        at_corner = (junction == 3 and bends < 2)

        # Count junctions
        if black == 5 and not at_corner:
            if junction == 0:
                gap = start_gap
            else:
                gap = junction_gap
            if time.ticks_diff(now, last_seen) > gap:
                junction += 1
                passed_at = now
            last_seen = now

        # Finish: drive on to hit the last alien, then stop
        if junction == finish:
            left(MAX_SPEED)
            right(MAX_SPEED)
            time.sleep_ms(stop_delay)
            return

        # Move the arm
        side, delay = plan[junction]
        since = time.ticks_diff(now, passed_at)
        if since >= delay and side != arm_side:
            arm.write(angle[side])
            arm_side = side

        # Find the line
        if black > 0:
            total = 0
            for i in range(5):
                if s[i] == 0:
                    total += weight[i]
            error = total / black

            if s[4] == 0 and s[0] == 1:
                last_side = 1
            elif s[0] == 0 and s[4] == 1:
                last_side = -1
        else:
            error = 3 * last_side

        # Inside line: drive on the inner edge of the bends, because it's shorter
        if junction < 2 or junction == 4:
            goal = 0                  # straight parts: middle of the line
        elif junction == 3 and bends == 1:
            goal = INSIDE             # left bends: robot to the left of the line
        else:
            goal = -INSIDE            # right bends: robot to the right of the line

        # Move there gently instead of all at once
        if target < goal:
            target = min(goal, target + INSIDE_STEP)
        elif target > goal:
            target = max(goal, target - INSIDE_STEP)

        # Steer. 3 or more black sensors = crossing a bar, so go straight over it
        # (except at the 90 degree corner, where it has to turn)
        if black >= 3 and not (junction == 3 and bends == 1):
            correction = 0
        else:
            error = error - target
            correction = Kp * error + Kp_corner * error * abs(error)

            # Steer gently on the straights, so small errors don't cause jerks
            if junction < 2 or (junction == 4 and since > 300):
                correction = correction * STRAIGHT

        correction = correction + TRIM

        if correction >= 0:
            left(MAX_SPEED)
            right(MAX_SPEED - correction)
        else:
            left(MAX_SPEED + correction)
            right(MAX_SPEED)

        time.sleep_us(700)


try:
    left(0)
    right(0)
    arm.write(angle["centre"])
    time.sleep_ms(start_wait)
    run()
finally:
    left(0)
    right(0)
