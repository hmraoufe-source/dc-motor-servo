# DC Motor Identification and Position Control with ESP32

Nonlinear identification (Hammerstein structure) and position control of a low-cost geared DC motor with a quadrature encoder, using an ESP32 and MATLAB.

## Video

Demonstration on the real motor with lead compensator A:

[![Video: demonstration on the real motor](https://img.youtube.com/vi/x1l5smo0L5M/hqdefault.jpg)](https://youtu.be/x1l5smo0L5M)

**[Watch the video on YouTube](https://youtu.be/x1l5smo0L5M)**

## Hardware

| Item | Description |
|---|---|
| Controller | ESP32 |
| Motor | Geared DC motor with quadrature encoder (rated 1260 rpm) |
| Driver | L298N H-bridge: IN3 = GPIO 26, IN4 = GPIO 27, ENB = GPIO 25 (20 kHz, 8-bit PWM) |
| Power supply | 12 V for the motor driver (current limit 2 A in the diagram), ESP32 over USB |
| Encoder | A = GPIO 32, B = GPIO 13 (x4 decoding) |
| Counts per revolution | about 193.7 (used by the position controller) |
| Sample time | 20 ms |

## Wiring

![Wiring diagram](docs/wiring_diagram.png)

| From | To |
|---|---|
| Power supply + (12 V) | L298N 12V |
| Power supply - | L298N GND and ESP32 GND (common ground) |
| ESP32 GPIO 26, 27, 25 | L298N IN3, IN4, ENB |
| L298N OUT3, OUT4 | Motor terminals |
| Encoder VCC, GND | ESP32 3V3, GND |
| Encoder A, B | ESP32 GPIO 32, GPIO 13 |

Remove the ENB jumper on the L298N so that the PWM from GPIO 25 controls the speed. Power the encoder from 3.3 V: ESP32 inputs are not 5 V tolerant.

## Identification experiment

| Phase | Input | Samples | Use |
|---|---|---|---|
| 1 | 13 PWM steps from 70 to 250, 2 s each | 1300 | Static curve |
| 2 | Constant PWM at 90, 125, 160, 195, 230 | 500 | Settling |
| 3 | PRBS, amplitude +/-20 around each point | 1575 | Estimation |
| 4 | Same PRBS sequence, second period | 1575 | Validation |

## Model used in this project

**Model 1 is the basis of everything that follows:** the ESP32 firmware, compensators A and B, and their comparison.

```
x    = u / 255
f(u) = 419.9 + 2856.4 x + 4965.8 x^2 - 4472.1 x^3      [counts/s]
G(s) = 1 / (tau s + 1),   tau = 0.147 s
```

On phase 4, Model 1 reaches a FIT of 91.1 % (RMSE 62.8 counts/s).

![Model 1 result](identification/model1_result.png)

### Modelling improvement (not used for control)

A second model with a time constant depending on the PWM (`motor_model_v2.m`) raises the FIT on phase 4 from 91.1 % to 95.2 % (RMSE from 62.8 to 33.5 counts/s). It is a study of the modelling only: neither the firmware nor the compensators use it.

![Model comparison](identification/model_comparison.png)

## Position control

- Discrete lead compensator (Tustin): `Kc = 4.5`, `zc = 4.5 rad/s`, `pc = 16 rad/s`
- Numerical inverse of the static curve (Newton-Raphson)
- Friction compensation: minimum PWM plus a gradual boost when the motor is stalled before the target
- Stop zone of 2 deg with hysteresis (3 deg)

The firmware uses the static curve of Model 1, identified from `data_complet.csv`, and compensator A.

## Compensator calculations

The design uses the following frequency-domain formulas:

```
Phase margin        PM = 180 deg + arg L(j wc),   with |L(j wc)| = 1
Phase lead          R(s) = (1 + alpha tau s) / (1 + tau s),   alpha > 1
Maximum phase       phi_max = asin((alpha - 1) / (alpha + 1))
At frequency        w_max = 1 / (tau sqrt(alpha))
Rise time           tr ~ 3 / wc
```

Plant used (Model 1, position in counts, after inverting the static curve):

```
Gp(s) = 1 / (s (0.147 s + 1))          (identified value: tau = 0.1466 s)
```

Two compensators of the form `C(s) = Kc (s + zc) / (s + pc)` are compared:

| Compensator | How the parameters were obtained | Kc | zc (rad/s) | pc (rad/s) |
|---|---|---|---|---|
| A | chosen manually | 4.5 | 4.5 | 16 |
| B | calculated from specifications | 10.67 | 4.49 | 8.01 |

### A. Compensator A: manual choice, analysed on Model 1

The values of A were chosen by hand, not derived from specifications. Their properties are:

```
K         = Kc zc / pc            = 1.266
tau       = 1 / pc                = 0.0625 s
alpha     = pc / zc               = 3.556
phi_max   = asin((alpha - 1) / (alpha + 1))  = 34.1 deg
w_max     = sqrt(zc pc)           = 8.49 rad/s
wc        (abs(C Gp) = 1)         = 1.29 rad/s
PM                                = 90.7 deg
```

The maximum phase of A (8.49 rad/s) is far from its crossover (1.29 rad/s), where it adds only about 11 deg.

### B. Compensator B: calculated design

Specifications: `tr = 0.5 s`, `PM = 65 deg`.

| Step | Formula | Value |
|---|---|---|
| 1. Crossover wc (rad/s) | 3 / tr | 6 |
| 2. K0 | 1 / abs(Gp(j wc)) | 7.99 |
| 3. PM0 (deg) | 180 - 90 - atan(0.1466 wc) | 48.7 |
| 4. Phase to add phi (deg) | PM - PM0 | 16.3 |
| 5. alpha | (1 + sin phi) / (1 - sin phi) | 1.783 |
| 6. tau / alpha tau (s) | tau = 1 / (wc sqrt(alpha)) | 0.1248 / 0.2225 |
| 7. K | K0 / sqrt(alpha) | 5.98 |
| Result: zc, pc (rad/s), Kc | 1 / (alpha tau),  1 / tau,  K alpha | 4.49, 8.01, 10.67 |

Here the maximum phase falls at the crossover.

### C. Discretisation (Tustin, Ts = 0.02 s)

`s = (2 / Ts) (z - 1) / (z + 1)` gives `v[k] = b0 e[k] + b1 e[k-1] - a1 v[k-1]`

| Compensator | b0 | b1 | a1 |
|---|---|---|---|
| A (in the firmware) | 4.054 | -3.705 | -0.724 |
| B | 10.32 | -9.43 | -0.852 |

### Serial commands (115200 baud)

| Command | Action |
|---|---|
| `A:90` | Go to 90 deg |
| `KC:6` | Change the controller gain |
| `ZERO` | Set the current position as zero |
| `CAL` | Measure the minimum PWM in both directions |

The minimum PWM values default to 50. Results of `CAL` are not saved after a reset.

## Experimental results

Closed-loop session recorded on the motor (`results/servo_log.csv`, 28 target changes, firmware with `STOP_ERR_DEG = 2.0`). All values are measured by the encoder.

| Metric (28 moves) | Median | Range |
|---|---|---|
| Final error (deg) | 1.9 | 0.15 to 2.9 |
| Time to reach 90 % of the step (s) | 0.23 | 0.08 to 1.0 |
| Time to stay within +/-3 deg (s) | 0.42 | 0.12 to 1.6 |
| Overshoot (deg) | 20 | 5 to 46 |

21 of the 28 moves ended within 2 deg, and all ended within 3 deg (the hysteresis limit).

![Experimental results](results/servo_results.png)

The motor reaches the target quickly and then overshoots, with a few direction reversals before stopping. The PWM stays at the minimum value (50) or above until the stop zone is reached, which is a likely cause. Reducing this overshoot is the next improvement. These measured times are much shorter than the linear estimate for A (see the comparison below), because the friction compensation dominates the motion.

## Comparison of compensators A (manual) and B (calculated): theory and practice

Compensator B was tested on the motor (`results/servo_log_B.csv`) by setting `Kc = 10.67`, `zc = 4.49`, `pc = 8.01` in `updateLeadCoeffs`, with the same 2 deg stop zone.

### Theory (Model 1, linear, with the gains used on the motor)

| Quantity | A | B |
|---|---|---|
| Crossover wc (rad/s) | 1.29 | 6.0 |
| PM, continuous / with half-sample delay (deg) | 90.7 / 89.9 | 65.0 / 61.6 |
| Rise time 10-90 % (s) | 1.70 | 0.22 |
| Settling time 5 % (s) | 2.38 | 0.52 |
| Overshoot (%) | 0 | 6 |

Rise time, settling time and overshoot come from a linear simulation with Ts = 0.02 s.

### Practice (moves from 0 to 90 deg, medians)

| Quantity | A (8 moves) | B (5 moves) |
|---|---|---|
| Delay until 10 % of the step (s) | 0.28 | 0.90 |
| Rise time 10-90 % (s) | 0.11 | 0.10 |
| Settling time 5 % (s) | 0.66 | 1.35 (4 moves; 1 did not settle) |
| Overshoot (%) | 26 | 27 |
| Final error (deg) | 1.1 | 1.1 |

Over the whole B session, for the 33 moves lasting more than 1.5 s, the median final error was 1.9 deg (0 to 9.3), 29 ended within 3 deg and the median overshoot was 27 deg (15 to 81).

![Compensators A and B](results/lead_A_vs_B.png)

### Interpretation

- In theory B is much faster than A. On the motor, both have almost the same rise time and overshoot.
- The reason is the friction compensation: during moves the PWM is almost always set by the minimum PWM plus the boost (all active samples with A, about 98 % with B), because `f^-1(vcmd)` usually stays below that value. The linear model does not include this.
- The two sessions used different command sequences and the sample is small. These tests show no advantage for B. A is kept in the firmware, and it is the compensator shown in the video.

## Repository structure

```
docs/
    wiring_diagram.png
identification/
    motor_identification/motor_identification.ino   test signal firmware
    motor_identification.m                          acquisition and Model 1
    motor_model_v2.m                                Model 1 vs Model 2
    data_complet.csv                                measured data
    model_comparison.png
    model1_result.png
firmware/angle_servo_fixed/angle_servo_fixed.ino    position controller
matlab/matlab_angle_servo_ui.m                      live interface
results/
    servo_log.csv                                   recorded session, compensator A
    servo_results.png
    servo_log_B.csv                                 recorded session, compensator B
    lead_A_vs_B.png
```

## How to run

**Reproduce the models (no hardware needed):** open the `identification` folder in MATLAB and run `motor_model_v2`.

**Record new data:** upload `motor_identification.ino`, set the COM port, then run `motor_identification.m` (requires Control System Toolbox). Warning: this overwrites `data_complet.csv`.

**Position control:** upload `angle_servo_fixed.ino`, set the COM port, then run `matlab_angle_servo_ui`. Each session is logged automatically to `servo_log_<date>_<time>.csv` in the current MATLAB folder.

## Limitations

- In the logged sessions, the PWM value during moves was almost always set by the minimum PWM plus the friction boost (all active samples with A, about 98 % with B), because `f^-1(vcmd)` usually stays below that value. The compensator therefore has little influence on the PWM magnitude.
- Identified only for forward rotation and PWM between 70 and 250, under the supply and load conditions of the test.
- Start-up from rest and static friction are not captured by the model.
- Phase 4 repeats the PRBS of phase 3, and the structure of the second model was selected using phase 4. A new independent test is needed.
- With the encoder resolution used, one count is about 1.86 deg. Gearbox backlash may not be observed by the encoder.

## Future work

- Slow PWM ramps in both directions to identify breakaway and stopping thresholds
- Validation with a different input signal
- Reduce the overshoot caused by the minimum PWM
