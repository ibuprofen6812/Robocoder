from machine import Pin, PWM
import time
from array import array
from servo import Servo

# ---------------- steering ----------------
MAX_SPEED = 65535
Kp = 11000            # normal steering in the bends
Kp_corner = 28000     # extra steering in the bends when far off
Kp_straight = 18000   # steering on the straights (same as the 8.36 s version)
Kp_far = 24000        # extra steering on the straights when far off
LOST = 2.7            # error used when no sensor sees the line
TRIM = 1500           # + if the robot drifts left, - if it drifts right
BRAKE = True          # True = brake the slower wheel, False = let it coast
TARGET_SPEED = 0.005  # how quickly it moves to a new racing line, per ms
LOOP_US = 1200        # shortest time for one loop
RACE = 1.0            # racing line strength: 0.7 now, then 0.9, then 1.0

# ---------------- recorder ----------------
RECORD = True         # saves each run to run_log.txt after the robot has stopped
SIZE = 900
rec_time = array("H", [0] * SIZE)     # when the sensors changed (ms)
rec_seen = array("B", [0] * SIZE)     # what they saw: S1=16, S2=8, S3=4, S4=2, S5=1
bars = []                             # ms from the start to each junction

# ---------------- racing plan ----------------
# All times are in "laps": 1 lap = the time from junction 1 to junction 2.
# So the plan still fits when the battery is lower and the robot is slower.

# Racing line: (junction, from, until, where the line should be under the robot)
# minus = line on the robot's left, plus = line on its right, 0 = middle
RACING_LINE = [
    (2, 0.00, 9.00, -1.50),    # right bends: drive on the inside
    (3, 0.00, 1.05, -1.25),    # right U-turn
    (3, 1.05, 1.84, 2.50),     # left U-turn
    (3, 1.84, 9.00, -0.50),    # 90 degree right corner
]

# Planned turns: (junction, from, until, push), plus = right, minus = left
TURNS = [
    (2, 0.20, 0.67, 23000),
    (3, 0.35, 1.00, 35000),
    (3, 1.48, 1.95, -24500),
    (3, 2.30, 2.37, 21500),
]
CORNER_FROM = 1.84    # the 90 degree corner comes after this...
CORNER_UNTIL = 2.53   # ...and junction 4 only counts after this

# ---------------- timing and arm ----------------
start_wait = 2500        # SET TO 2500 FOR THE CHALLENGE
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


# Looks up the value for this junction and progress in one of the plan tables
def look_up(table, junction, progress):
    for where, start, end, value in table:
        if where == junction and start <= progress < end:
            return value
    return 0


def save_run(count, loops):
    with open("run_log.txt", "a") as f:
        f.write("RACE %s TRIM %s lap %d loops %d\n" % (RACE, TRIM, bars[1] - bars[0], loops))
        f.write("bars %s\n" % bars)
        for i in range(count):
            f.write("%d:%d " % (rec_time[i], rec_seen[i]))
        f.write("\n\n")
    print("run time:", bars[-1] / 1000, "s   lap:", bars[1] - bars[0], "ms")


def run():
    last_side = 0
    junction = 0              # black bars passed so far
    target = 0                # where the line should be under the robot
    lap = 1350                # ms from junction 1 to 2, measured during the run
    arm_side = "centre"       # where the arm is now
    last_seen = time.ticks_ms()    # last time a black bar was seen
    passed_at = last_seen          # when the last junction was passed
    start = last_seen
    before = -1               # what the sensors saw last time
    count = 0                 # changes recorded so far
    loops = 0
    last_loop = time.ticks_us()

    while True:
        loop_start = time.ticks_us()
        loop_ms = time.ticks_diff(loop_start, last_loop) / 1000    # how long the last loop took
        last_loop = loop_start
        now = time.ticks_ms()
        s = [p.value() for p in sensors]
        black = s.count(0)

        # Recorder: only notes the moments when the sensors change
        loops += 1
        code = 31 - (s[0] * 16 + s[1] * 8 + s[2] * 4 + s[3] * 2 + s[4])
        if code != before and count < SIZE:
            rec_time[count] = time.ticks_diff(now, start)
            rec_seen[count] = code
            count += 1
            before = code

        since = time.ticks_diff(now, passed_at)
        progress = since / lap     # how far through this section, in laps

        # Is it near the 90 degree corner? That can look like junction 4.
        at_corner = (junction == 3 and CORNER_FROM <= progress < CORNER_UNTIL)
        too_early = (junction == 3 and progress < CORNER_UNTIL)

        # Count junctions
        if black == 5 and not too_early:
            if junction == 0:
                gap = start_gap
            else:
                gap = junction_gap
            if time.ticks_diff(now, last_seen) > gap:
                junction += 1
                if junction == 2:
                    lap = since       # this robot's own speed, today
                passed_at = now
                bars.append(time.ticks_diff(now, start))
                since = 0
                progress = 0
            last_seen = now

        # Finish: drive on to hit the last alien, then stop
        if junction == finish:
            left(MAX_SPEED)
            right(MAX_SPEED)
            time.sleep_ms(stop_delay)
            return count, loops

        # Move the arm
        side, delay = plan[junction]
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
            error = LOST * last_side

        # Move gently towards the racing line for this part of the track
        goal = 0                          # straights: middle of the line
        push = 0
        if junction == 2 or junction == 3:
            goal = look_up(RACING_LINE, junction, progress) * RACE
            push = look_up(TURNS, junction, progress) * RACE

        if target < goal:
            target = min(goal, target + TARGET_SPEED * loop_ms)
        elif target > goal:
            target = max(goal, target - TARGET_SPEED * loop_ms)

        # Steer
        if black >= 3 and not at_corner:
            correction = 0                # crossing a bar: go straight over it
        else:
            error = error - target
            if black == 5:
                error = LOST              # the 90 degree corner goes right
            if junction < 2 or (junction == 4 and since > 300):
                correction = Kp_straight * error + Kp_far * error * abs(error)
            else:
                correction = Kp * error + Kp_corner * error * abs(error) + push

        correction = correction + TRIM

        if correction >= 0:
            left(MAX_SPEED)
            right(MAX_SPEED - correction)
        else:
            left(MAX_SPEED + correction)
            right(MAX_SPEED)

        # Only wait if this loop was quicker than LOOP_US
        spare = LOOP_US - time.ticks_diff(time.ticks_us(), loop_start)
        if spare > 0:
            time.sleep_us(spare)


result = None
try:
    left(0)
    right(0)
    arm.write(angle["centre"])
    time.sleep_ms(start_wait)
    result = run()
finally:
    left(0)
    right(0)

if RECORD and result:          # only after the motors have stopped
    save_run(result[0], result[1])
