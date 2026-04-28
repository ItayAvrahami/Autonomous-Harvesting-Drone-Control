# Extended Control Design Notes

## 1. Full Development of the Motion Equations

This section derives a minimal control-oriented model around hover.

### 1.1 Coordinates, Variables, and Assumptions

- World frame: inertial frame with axes `X, Y, Z`.
- Drone pitch angle: `theta` (rotation around body lateral axis).
- Horizontal motion of interest: `x`.
- Control input for pitch channel: torque `tau`.
- Mass: `m`.
- Pitch inertia: `I`.
- Gravity: `g`.
- Spoon length from drone center to tip: `L`.

Assumptions:

- Near-hover operation.
- Small-angle approximation: `sin(theta) ~ theta`, `cos(theta) ~ 1`.
- 2D reduced model for presentation and control design (`x-theta`).

### 1.2 Rotational Dynamics (Pitch)

From rigid-body rotational dynamics:

`I * theta_ddot = tau`

Laplace form:

`Theta(s) / Tau(s) = 1 / (I s^2)`

So the pitch plant is:

`G_theta(s) = 1 / (I s^2)`

### 1.3 Translational Dynamics (Horizontal)

For small pitch around hover, horizontal acceleration is approximated by:

`x_ddot ~ g * theta`

Laplace form:

`X(s) / Theta(s) = g / s^2`

So the position-from-angle plant is:

`G_x|theta(s) = g / s^2`

### 1.4 Tip Kinematics

Mission variable is spoon-tip position, not only drone COM.

For small angles:

`x_tip ~ x + L * theta`

Tip error relative to fruit center at `x_fruit`:

`e_tip = x_fruit - x_tip`

This directly links angle quality to mission success.

## 2. Full Development of the Transfer Functions

Controller structure is cascade:

- Inner loop: angle (`theta`).
- Outer loop: position (`x`), commanding `theta_ref`.

### 2.1 Inner Loop

Controller:

`C_theta(s) = Kd_theta * s + Kp_theta`

Plant:

`G_theta(s) = 1 / (I s^2)`

Open-loop:

`L_inner(s) = C_theta(s) * G_theta(s) = (Kd_theta s + Kp_theta) / (I s^2)`

Closed-loop (unity feedback):

`T_theta(s) = L_inner(s) / (1 + L_inner(s))`

Equivalent explicit form:

`T_theta(s) = (Kd_theta s + Kp_theta) / (I s^2 + Kd_theta s + Kp_theta)`

### 2.2 Outer Loop

Outer controller:

`C_x(s) = Kd_x * s + Kp_x`

Effective outer plant includes the closed inner loop:

`G_outer(s) = G_x|theta(s) * T_theta(s)`

So:

`G_outer(s) = [g / s^2] * [(Kd_theta s + Kp_theta) / (I s^2 + Kd_theta s + Kp_theta)]`

Outer open-loop:

`L_outer(s) = C_x(s) * G_outer(s)`

Outer closed-loop (unity feedback):

`T_x(s) = L_outer(s) / (1 + L_outer(s))`

Equivalent explicit form:

`T_x(s) = [g (Kd_x s + Kp_x)(Kd_theta s + Kp_theta)] / [s^2 (I s^2 + Kd_theta s + Kp_theta) + g (Kd_x s + Kp_x)(Kd_theta s + Kp_theta)]`

## 3. Control Design Requirements and Engineering Rationale

The goal is to move from "many possible solutions" to a narrow set that is physically reliable.

### 3.1 Stability and Robustness

1. Closed-loop poles in left-half plane for inner and outer loops.
Reason: unstable angle loop invalidates all position/tip objectives.

2. Phase margin target (per loop): typically `>= 50 deg`.
Reason: practical robustness to modeling error and delay.

### 3.2 Bandwidth Hierarchy

3. Inner-loop bandwidth at least `3x` outer-loop bandwidth.
Reason: avoids loop conflict and keeps angle correction faster than position shaping.

### 3.3 Mission Error Constraints

4. Steady-state tip error bound: `|e_tip(ss)| <= e_ss_max`.
Reason: final positioning accuracy.

5. Peak tip error under disturbance: `max |e_tip(t)| <= e_peak_max`.
Reason: prevents unsafe transient deviation near fruit.

6. Time-out-of-band metric: total time with `|e_tip| > e_safe` is limited.
Reason: transient spikes are mission-critical even if final error is small.

### 3.4 Actuator and Command Feasibility

7. Respect torque and angle-command limits (`tau_max`, `theta_ref_max`).
Reason: impossible commands create hidden instability and misleading simulations.

8. Saturation duration constraint.
Reason: long saturation indicates loss of effective control authority.

## 4. Position Constraint Relative to Fruit (No-Crossing Rule)

To avoid pushing the fruit, impose a one-sided constraint along approach axis.

Assume approach along `+X` toward fruit at `x_fruit`.

Safety constraint:

`x_tip(t) <= x_fruit - d_safe`

where `d_safe > 0` is a guard distance.

Practical implementation idea:

- Clamp reference so commanded tip target never exceeds `x_fruit - d_safe`.
- Use slow approach mode near target to reduce overshoot risk.

Note: the same concept extends to 3D with a keep-out surface around fruit.

## 5. Proposed State-Based Solution

A supervisory finite-state machine manages mission phases, while the same cascade controller structure runs underneath.

### 5.1 States

1. `APPROACH_FAST`
- Goal: reduce large distance quickly.
- Controller: cascade with stronger outer gains.

2. `APPROACH_SLOW`
- Goal: enter near-fruit zone with low overshoot.
- Controller: cascade with reduced outer aggressiveness and command rate limiting.

3. `TRANSITION_HOLD`
- Goal: settle before final hold/action.
- Controller: high damping settings, low command activity.
- Exit only after dwell-time stability conditions.

4. `HOLD_NEAR_FRUIT`
- Goal: hold position inside safe band without crossing fruit.
- Controller: conservative outer loop, fast stable inner loop.

5. `ABORT_RETREAT`
- Trigger: no-crossing violation risk, prolonged saturation, or excessive attitude.
- Goal: move back to safe region and reattempt.

### 5.2 Transition Logic (Example)

- `APPROACH_FAST -> APPROACH_SLOW` when distance to fruit is below `d_slow_enter`.
- `APPROACH_SLOW -> TRANSITION_HOLD` when distance is below `d_hold_enter`.
- `TRANSITION_HOLD -> HOLD_NEAR_FRUIT` when `|e_tip|`, `|x_dot|`, `|theta|` are below thresholds for `T_dwell`.
- Any state -> `ABORT_RETREAT` on safety trigger.

This structure is simple, explainable, and compatible with classical control.

## 6. Disturbances and Model/Environment Uncertainties

Recommended disturbance set for realistic validation:

1. Side-wind force disturbance `F_wind(t)`.
2. Torque disturbance `tau_d(t)` on attitude channel.
3. Sensor noise on `x` and `theta` measurements.
4. Actuator saturation (`tau_max`) and command saturation (`theta_ref_max`).
5. Parameter uncertainty in `m`, `I`, and effective `g` mapping.
6. Optional pick-phase mass change as future extension (`m_before` -> `m_after`).

Recommended reporting per disturbance:

- Peak `|e_tip|`.
- Final `e_tip`.
- Time outside safe band.
- Saturation time ratio.
- Whether no-crossing constraint was violated.

## Scope Note

For this project stage, focus on approach and safe hold near fruit.
Full contact/picking force control is a larger problem and can be listed as future work.

## 7. Two Explicit Extended Modeling Modes

The following two modes are optional extensions that preserve the same control architecture but stress model validity.

### 7.1 Mode A: Assembly Misalignment

Physical meaning:

- The arm is not perfectly aligned with the intended body-frame direction due to assembly tolerances.
- The tip offset vector is `r_tip = r_nom + delta_r`, where `delta_r` is a fixed installation error.

Control impact:

- Constant geometric bias in measured/estimated tip position.
- Increased risk of violating the no-crossing margin near fruit.
- Possible direction coupling (a command in one axis creates motion error in another).

What to test:

1. Static offsets in arm direction and tip position.
2. Peak and final `|e_tip|` under the same disturbance cases.
3. Whether `x_tip <= x_fruit - d_safe` still holds.

### 7.2 Mode B: Arm With Non-Negligible Mass

Physical meaning:

- The arm mass is not negligible and must be included in rotational dynamics.
- Effective pitch inertia becomes:
`I_total = I_drone + m_arm * r_arm^2 + m_payload * r_tip^2`

Control impact:

- Slower attitude response for the same available torque.
- Higher chance of saturation and larger transient tip error under disturbance.
- Existing gains may lose desired bandwidth hierarchy.

What to test:

1. Parameter sweep on `m_arm`, `m_payload`, and `I_total`.
2. Inner/outer bandwidth ratio and phase margin under each case.
3. Disturbance metrics: peak `|e_tip|`, time outside safe band, saturation time.

### 7.3 Engineering Use of the Two Modes

- Mode A addresses geometric/modeling errors from real assembly.
- Mode B addresses dynamic mismatch from added inertia and payload effects.
- Together they form a defendable robustness story without moving to full nonlinear contact/picking control.

## 8. Critical Scenario: Discrete-Time Implementation Effects

The control design is developed in continuous time, but real implementation is digital.
This gap must be tested explicitly before deployment.

### 8.1 Why This Is Critical

In practice, control runs at discrete update times and introduces:

1. Sample-and-hold behavior (ZOH).
2. Computation and communication delay.
3. Quantization and sensor discretization.
4. Timing jitter (non-constant control period).

These effects add phase lag and can degrade damping, overshoot, and disturbance rejection.

### 8.2 Minimal Discrete Scenario to Add

For each simulation run, include:

1. Control period `Ts`.
2. One-step or two-step delay in control command application.
3. Quantized measurements for `x` and `theta`.
4. Optional jitter: `Ts +/- delta_T`.

Keep the same cascade architecture and state machine; only the implementation timing model changes.

### 8.3 Design Rules for Sampling

Use a conservative sampling rule relative to inner-loop bandwidth:

1. `f_s >= 20 to 30 * f_bw_inner`.
2. Equivalent: `Ts <= 1 / (20 to 30 * f_bw_inner)`.

This helps preserve phase margin and practical robustness.

### 8.4 What to Re-Validate in Discrete Time

1. Stability and effective damping.
2. Peak `|e_tip|` under disturbance.
3. Time outside safe band.
4. No-crossing rule violations.
5. Mode-transition smoothness (no chatter/jump behavior).

### 8.5 Engineering Interpretation

If continuous-time results are good but discrete-time results fail, the issue is usually implementation lag, not controller concept.
This scenario turns the project from "theoretically correct" to "deployment-aware."

## 9. Bonus Task: Interactive Simulator and Episode-Based Auto-Tuning

This bonus task turns the analysis into a practical pre-field validation workflow.

### 8.1 Objective

Build a lightweight 2D simulator that:

1. Runs the same cascade controller and state machine used in the analysis.
2. Injects realistic disturbances and constraints.
3. Tunes controller gains between runs when mission criteria fail.

The goal is not a game for visuals only, but a repeatable engineering validation tool.

### 8.2 Scope and Architecture

Core simulation loop:

1. Plant integration (`x, x_dot, theta, theta_dot`).
2. State machine logic (`APPROACH_FAST`, `APPROACH_SLOW`, `TRANSITION_HOLD`, `HOLD_NEAR_FRUIT`, `ABORT_RETREAT`).
3. Cascade controller execution with saturations (`theta_ref_max`, `tau_max`).
4. Disturbance injection (wind, torque, noise, saturation stress).
5. Safety checks (no-crossing and attitude/command limits).

The same modeling assumptions from this document are preserved, so the simulator stays traceable to the control design.

### 8.3 Why Episode-Based Auto-Tuning (Not Online Adaptive Tuning)

Use retuning between runs, not during a single run:

1. Better stability and reproducibility.
2. Easier oral defense and debugging.
3. Clear comparison of "before tuning" vs "after tuning" behavior.

### 8.4 Suggested Cost Function and Constraints

For each episode, compute:

`J = w1 * peak_abs_e_tip + w2 * time_out_of_safe_band + w3 * saturation_ratio + w4 * overshoot_penalty`

Hard constraints (must pass):

1. No-crossing rule is not violated.
2. Closed-loop stability checks remain valid.
3. Bandwidth hierarchy remains acceptable (inner loop faster than outer loop).

Only gain sets that satisfy constraints are eligible, then minimize `J`.

### 8.5 Tuning Variables

Tune only classical parameters:

1. Inner loop: `Kp_theta`, `Kd_theta`.
2. Outer loop: `Kp_x`, `Kd_x`.
3. Optional per-mode values or gain scaling factors.

Keep search ranges bounded to physically safe values.

### 8.6 Validation Scenarios

Run tuning candidate gains against a fixed scenario suite:

1. Nominal tracking.
2. Wind disturbance profile.
3. Torque disturbance profile.
4. Saturation + sensor-noise profile.
5. Extended uncertainty modes from Section 7.

Report per scenario:

1. Peak `|e_tip|`.
2. Final `e_tip`.
3. Time outside safe band.
4. Saturation time ratio.
5. Pass/fail for no-crossing.

### 8.7 Deliverables

1. Simulator script with deterministic seed support.
2. CSV/JSON run logs for each tuning episode.
3. Comparison table: baseline gains vs tuned gains.
4. One summary plot set showing mission metrics improvement.

### 8.8 Engineering Value

This bonus task creates a bridge from theoretical analysis to deployment readiness:

1. It reduces manual trial-and-error in gain selection.
2. It stress-tests the state machine under repeatable disturbance conditions.
3. It provides objective evidence before real-world testing.
