# PID Line Follower Robot (Arduino)

A two-wheeled Arduino robot that follows a black line on a white surface using
5 infrared sensors and a PID controller. It handles turns, circles and other
complex track shapes, and is tuned for smooth, stable driving.

## Hardware

| Part | Details |
|---|---|
| Controller | Arduino Uno (or compatible ATmega328P board) |
| Motor driver | L298N-style dual H-bridge |
| Drive | 2 driven front wheels (differential drive) + rear caster wheel |
| Sensors | 5 analog IR reflectance sensors on a U-shaped mount at the front, spread over ~45–60° |
| Track | Black line on a white surface |

## Wiring

| Component | Driver / Arduino pin |
|---|---|
| Right motor | OUT1 (red) / OUT2 (black) → **ENA = D10**, **IN1 = D9**, **IN2 = D8** |
| Left motor | OUT3 (red) / OUT4 (black) → **ENB = D5**, **IN3 = D7**, **IN4 = D6** |
| IR sensors (left → right) | **A0, A1, A2, A3, A4** |

The Arduino GND and the motor driver GND must be connected together.

## Repository layout

```
line-follower-robot/
├── line_follower_new/
│   └── line_follower_new.ino   # main PID line-follower sketch
├── tools/
│   └── LeftMotorTest/
│       └── LeftMotorTest.ino   # drives only the left motor, for fault-finding
├── README.md
└── .gitignore
```

Each sketch sits in a folder with the same name, as the Arduino IDE requires.

## How to use

1. Open `line_follower_new/line_follower_new.ino` in the Arduino IDE.
2. Select your board and port, then upload.
3. Place the robot with the **middle sensor (A2) over the black line**.
4. Power on:
   - LED blinks slowly for 1.5 s – take your hands off.
   - The robot swings left/right to calibrate the sensors (LED blinks fast).
   - It re-centres on the line, waits 0.5 s, then starts following.
5. A **very fast blinking LED** means calibration failed. Open the Serial Monitor
   (115200 baud) to see which sensor had too little contrast.

## How it works

- **Line position:** the five sensor readings are combined into one value from
  −2000 (line under A0) to +2000 (line under A4); 0 means centred.
- **Calibration:** each sensor's black and white levels are measured at start-up,
  and the code detects whether the sensors read high or low on black.
- **PID control:** a fixed 250 Hz loop with a filtered derivative and an
  integral limit steers the robot by adding/subtracting a correction from each wheel.
- **Stability:** automatic slow-down in curves, motor slew-rate limiting and
  motor dead-band compensation.
- **Line loss:** drives straight over short gaps, spins toward the side where the
  line was last seen, and stops if the line is lost for 4 s.

## Tuning

All settings are at the top of the sketch under `USER SETTINGS`.
Set `#define DEBUG 1` to print sensor values and PID output to the Serial Monitor.

| Setting | Effect |
|---|---|
| `INVERT_LEFT` / `INVERT_RIGHT` | Flip a wheel that turns the wrong way |
| `DEADBAND_LEFT` / `DEADBAND_RIGHT` | Lowest PWM at which each wheel starts turning |
| `BASE_SPEED` / `CURVE_SPEED` | Speed on straights / in sharp curves |
| `MAX_REVERSE` | How hard the inner wheel may reverse in tight turns |
| `Kp` | Steering strength – raise until it follows curves with slight wobble |
| `Kd` | Damping – raise to remove wobble; too high causes twitching |
| `Ki` | Fixes a constant offset from the line; keep small |
| `D_FILTER` | Derivative smoothing – lower for smoother, less twitchy steering |

Suggested order: start with `Kd = 0` and `Ki = 0`, tune `Kp`, then `Kd`, then
raise `BASE_SPEED` step by step. Tune with a fully charged battery.

## Motor test tool

`tools/LeftMotorTest/LeftMotorTest.ino` runs only the left motor at full power
(right motor off). Serial commands at 115200 baud:
`f` forward, `b` backward, `s` stop, `+`/`-` change PWM, `m` max, `t` test cycle.
