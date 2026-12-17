# ECE 528/L - Robotics and Embedded Systems with Lab
**CSU Northridge**

**Department of Electrical and Computer Engineering**

## Line Follower Lab
The Line Follower lab interfaces with the following:

* User LEDs of the TI MSP432 LaunchPad
* Pololu Gearmotor with Encoder - [Product Link](https://www.pololu.com/product/3675)
* 8-Channel QTRX Sensor Array - [Product Link](https://www.pololu.com/product/3672)

## What this version does

The robot follows a black line with a **PID controller** (really just PD) instead of the
lab's original state machine. The same controller steers on straights, curves and
90° corners. At the T-intersection the robot turns around once, follows the line back, and
stops where the line ends.


## How it works

* **Timing:** Timer A1 ticks every 1 ms and reads the sensor bar every `SAMPLE_PERIOD_MS`
  (5 ms). SysTick (1 ms) runs the state machine; the PID runs once per new reading.
* **Error:** the line position, -334 (far left) to +334 (far right), the average weight of the
  sensors that see black.
* **Steering:** `correction = Kp·e + Ki·Σe + Kd·Δe`;
  left wheel = `PWM_BASE + correction`, right wheel = `PWM_BASE - correction`, each clamped
  to ±`PWM_MAX`. Wheels can run backward, so a large correction becomes a pivot.
* **Softer center gain:** on the smallest step off center (|error| ≤ `CENTER_ZONE`) the P term
  is scaled by `CENTER_GAIN_NUM / CENTER_GAIN_DEN`. This removes the small jerky turns on
  straights without slowing the response in curves.
* **Corners:** when the line disappears, the robot remembers which side an outer sensor last
  saw it on and gives the PID a fake error of ±`LOST_LINE_ERROR`, so it pivots toward the new
  line. D is only computed between two real readings, so finding the line again causes no kick in the other direction.
* **T-intersection:** `T_INTERSECTION_SAMPLES` all-black readings start a turn-around of at
  least `TURN_AROUND_MIN_MS`, which ends once the line is centered again.
* **Stop:** after the T, losing the line straight ahead for `DEAD_END_STOP_SAMPLES` readings
  stops the robot.
* **Speed ramp:** each wheel's speed changes by at most `RAMP_STEP_PER_MS` per ms. Intended to smoothen movments but caused too much delay to keep enabled.

## Main settings (top of `main.c`)

| Setting | Value | Meaning |
|---|---|---|
| `PWM_BASE` | 4000 | Forward speed on a straight (PWM period is 15000) |
| `PWM_MAX` | 7000 | Speed limit for either wheel, forward or backward |
| `KP_NUM` / `KI_NUM` / `KD_NUM` | 45 / 0 / 75 | PID gains (each divided by its `_DEN`) |
| `CENTER_GAIN_NUM` / `_DEN` | 1 / 2 | P gain multiplier for the first step off center |
| `ERROR_FILTER_DIV` | 1 | Error smoothing; 1 = off (smoothing added lag and wobble) |
| `LOST_LINE_ERROR` | 280 | Error used to pivot toward a lost line |
| `LOST_LINE_MEMORY_SAMPLES` | 60 | How recently (in readings, ~300 ms) an outer sensor must have seen the line for a loss to count as a corner rather than a dead end |
| `RAMP_ENABLE` / `RAMP_STEP_PER_MS` | 0 / 300 | Wheel speed ramp on, max change per ms |
| `SAMPLE_PERIOD_MS` | 5 | Sensor read and PID period (minimum 2) |
| `T_INTERSECTION_SAMPLES` | 2 | All-black readings needed to detect the T |
| `TURN_AROUND_MIN_MS` | 900 | Minimum spin time at the T |
| `DEBUG_PRINT` | 1 | Serial debug log on/off |

If you change `SAMPLE_PERIOD_MS`, scale `KD_NUM` and every `*_SAMPLES` setting with it.

## Debug log

With `DEBUG_PRINT` on, one line is printed every `DEBUG_PRINT_PERIOD_MS` (100 ms):

```
data=00011100 pos=  47 err=  47 corr=  1057 L= 5057 R= 2943 outL= 5057 outR= 2943 state=LINE_FOLLOW
```

`data` is the sensor pattern, `pos` the line position,
`err`/`corr` the PID error and correction, `L`/`R` the commanded wheel speeds, `outL`/`outR`
the speeds actually applied after the ramp, and `state` the state machine's state.
