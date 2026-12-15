# Robocoder

Line follower robot with knock down target

MicroPython code for a two-motor robot on a Raspberry Pi Pico.

## What `blink.py` does

Drives both motors forward for 0.5 s, stops for 0.5 s, and repeats until you stop it.

**The robot moves as soon as the script runs.** Lift the wheels off the table for the first test.

## Wiring

| Motor | Pin (F) | Pin (B) |
|-------|---------|---------|
| Left  | GP19    | GP18    |
| Right | GP16    | GP17    |

## Setup

1. Install MicroPython on the Pico.
2. Open this folder in VS Code and install the recommended extensions, including MicroPico.
3. Connect the Pico over USB.
4. `blink.py` imports a `servo` module that is not part of this repo. Make sure `servo.py` is on the Pico, or the script fails with `ImportError`.
5. Open `blink.py` and run **MicroPico: Run current file on Pico** from the command palette.
