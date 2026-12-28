# Robot futsal: five motion controllers compared

A MATLAB/Simulink study of motion control for a differential-drive futsal robot driven from a phone, with an ESP32 on board.

**Team:** Mohammed Nabil and Abdul Haleem, BS Mechatronics Engineering, UET Peshawar.

> All physical parameters and controller gains are **assumed and untuned**, and the model has not been validated against the robot. The results are comparative and provisional.

## Controllers

| Code | Controller |
| --- | --- |
| R | Open-loop mapping |
| P | PID on speed and yaw rate |
| F | Fuzzy PI |
| PL | PID with a fixed slew-rate limiter |
| H1 | PID with a fuzzy supervisor |

They are compared over six manoeuvres (launch, reversal, sharp turn, spot turn, slalom, ball hit) and a 20-sample Monte Carlo test on the slalom.

## Main finding

PID with a fixed slew-rate limiter (PL) is recommended for general use. Plain PID (P) is preferred when tracking accuracy matters most. In the launch manoeuvre:

| Controller | Time to 90 % (s) | Peak current (A) |
| --- | --- | --- |
| P | 0.358 | 4.72 |
| PL | 0.632 | 1.47 |

![Launch response](results/Fig1_launch.png)
![Metric heat map](results/Fig5_metric_heatmap.png)

## Run

Needs MATLAB R2021a or newer, Simulink and Fuzzy Logic Toolbox.

```matlab
cd matlab
futsal_study_part1        % builds the models, runs the study, draws the figures
futsal_gui                % browse the saved results
```

## Contents

- `matlab/`: study script and results explorer (`futsal_gui.m` with `futsal_gui.html`)
- `results/`: figures and nominal metrics
- `report/`: [full report](report/robot-futsal-report.pdf), which also covers the final multi-criteria comparison (its script is not included here)
