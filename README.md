# Robust PID Tuning with systune - Double Integrator Plant

[![Open in MATLAB Online](https://www.mathworks.com/images/responsive/global/open-in-matlab-online.svg)](https://matlab.mathworks.com/open/github/v1?repo=simorxb/systune-pid-tuning)

## Summary
This project demonstrates how to tune a PID controller with filtered derivative action for a double-integrator plant using MATLAB's `systune`. The design is formulated as a constrained optimisation problem over four tunable parameters ($K_p$, $K_i$, $K_d$, $T_f$), shaped by frequency-domain tuning goals for tracking, input-disturbance rejection, control effort, and disk-based stability margins. The repository contains a single MATLAB script that builds the closed-loop model, runs the tuner, and produces verification plots.

## Project Overview
Tuning a PID controller for a pure double integrator $G(s) = 1/s^2$ is a classic benchmark. The plant has no damping, two poles at the origin, and is only marginally stable in open loop. A PI controller alone cannot stabilise it — derivative action is required to provide the phase lead that recovers a positive phase margin around crossover. This makes it a useful test case to showcase how `systune` automatically trades off bandwidth, robustness, and control effort under explicit frequency-domain specifications.

The controller is parameterised in the standard "PID with filtered derivative" form

$$
C(s) = K_p + \frac{K_i}{s} + \frac{K_d \cdot s}{T_f \cdot s + 1}
$$

with all four gains exposed to the tuner. Physical constraints are enforced through the `Minimum` field of each tunable parameter: $K_p, K_i, K_d \geq 0$ and $T_f > 0$. The closed loop is assembled with `AnalysisPoint` blocks at the plant input (`AP_u`) and output (`AP_y`) so that the same tuned model can be queried for input-disturbance and control-effort transfer functions during verification, and so that the stability margins can be evaluated at the plant output.

The tuning problem is split into soft goals (tracking, input-disturbance rejection, reference-to-actuator gain) and hard goals (disk-based gain and phase margins). `systune` minimises the worst-case soft goal subject to the hard constraints being satisfied.

### Key Features
- **`tunablePID` with `'pidf'` form**: four tunable parameters ($K_p$, $K_i$, $K_d$, $T_f$) directly mapped to the standard filtered-PID transfer function.
- **Parameter constraints**: non-negativity for the gains and a strictly positive lower bound on the filter time constant.
- **Frequency-shaped tuning goals**: tracking-error envelope, input-disturbance gain envelope, and a hard cap on reference-to-actuator gain.
- **Disk-based stability margins** enforced as hard requirements (20 dB / 60°).
- **Verification suite**: step responses and goal-versus-achieved plots for each tuning requirement.

## Plant Model
The plant is a pure double integrator:

$$
G(s) = \frac{1}{s^2}
$$

Where:
- The two open-loop poles sit at the origin, so the system has no natural damping.
- Any constant disturbance at the input integrates twice into the output, which makes input-disturbance rejection an important design objective.

## PID Controller Design

### Controller Structure
The controller is built with `tunablePID('C','pidf')`, which produces

$$
C(s) = K_p + \frac{K_i}{s} + \frac{K_d \cdot s}{T_f \cdot s + 1}
$$

Where:
- $K_p$: proportional gain.
- $K_i$: integral gain.
- $K_d$: derivative gain.
- $T_f$: derivative-filter time constant.

### Parameter Constraints
- **$K_p$**: $\geq 0$
- **$K_i$**: $\geq 0$
- **$K_d$**: $\geq 0$
- **$T_f$**: $\geq 10^{-4}$ s (strictly positive lower bound, since `systune` only supports closed bounds)

### Tuning Goals

**Soft goals** (minimised by `systune`):
- **Tracking** (`TuningGoal.Tracking` from `r` to `y`): error envelope `[0.001, 0.1, 1, 1]` at `[0, 0.5, 2, 10]` rad/s, requiring tight tracking at low frequency and relaxing it around the closed-loop bandwidth.
- **Input-disturbance rejection** (`TuningGoal.Gain` from `AP_u` to `y`): gain envelope `[0.001, 0.5, 0.5]` at `[0, 1, 100]` rad/s.
- **Reference-to-actuator gain** (`TuningGoal.Gain` from `r` to `AP_u`): flat cap at 20 to limit control effort.

**Hard goals** (must be satisfied):
- **Disk-based stability margins** (`TuningGoal.Margins` at `AP_y`): 20 dB gain margin, 60° phase margin.

## Simulation Setup
- A unit step is applied from the reference `r` to the output `y` over 20 s.
- The same tuned model is queried with `getIOTransfer` to obtain the step responses from input disturbance (`AP_u` to `y`) and from reference to control input (`r` to `AP_u`).
- All tuning goals are re-plotted with the tuned closed loop using `viewGoal(goal, CL)` for direct goal-versus-achieved verification.
- The tuned PID parameters are printed to the console via `showTunable(CL)`.

## Author
This project is developed by Simone Bertoni. Learn more about my work on my personal website - [Simone Bertoni - Control Lab](https://simonebertonilab.com/).

## Contact
For further communication, connect with me on [LinkedIn](https://www.linkedin.com/in/simone-bertoni-control-eng/).
