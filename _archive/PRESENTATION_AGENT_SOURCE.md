# Presentation Build Source (Agent Input)

## Goal
Create a professional 11-13 slide presentation for:

**Drone control challenge for fruit picking: bring spoon tip to fruit target**

The story must be technical, clear, and defendable in an interview setting.

## Core Message
The control challenge is **tip accuracy**, not only drone-center positioning.  
Because `x_tip ≈ x + L*theta`, small angle errors propagate directly to tip error.

---

## Slide-by-Slide Content

### Slide 1: Title
- Title: *Drone Fruit-Picking Control Challenge: Tip Positioning*
- Subtitle: Classical cascade control with disturbance analysis
- Presenter name placeholder

### Slide 2: Problem Definition
- Mission objective: bring spoon tip to fruit center
- Given:
  - `L = 0.5 m`
  - `r_fruit = 0.04 m`
- Define:
  - `e_tip = x_fruit - x_tip`

### Slide 3: Why This Is Not Trivial
- Tip is offset from center of mass
- Both position and angle matter
- Key relation: `x_tip ≈ x + L*theta`
- Numeric intuition:
  - `theta = 0.08 rad (~4.6°)` gives `L*theta = 0.04 m` (already fruit-radius scale)

### Slide 4: Scope and Modeling Assumptions
- 2D model
- One horizontal axis (`x`)
- Hover operating point
- Small-angle linearization
- Cascade control architecture
- Out of scope: full 3D coupling, advanced nonlinear control

### Slide 5: Dynamic Model
- Angle channel: `I*theta_ddot = tau`
- Horizontal channel: `x_ddot ≈ g*theta`
- Transfer functions:
  - `Theta(s)/Tau(s) = 1/(I*s^2)`
  - `X(s)/Theta(s) = g/s^2`

### Slide 6: Control Architecture
- Inner loop: angle PD
- Outer loop: position PD
- Hierarchy: inner loop faster than outer loop
- Explain physical reason: horizontal acceleration comes from attitude

### Slide 7: Controller Selection and Parameters
- Inner PD:
  - `Kp_theta = 8.0`
  - `Kd_theta = 2.5`
- Outer PD:
  - `Kp_x = 0.8`
  - `Kd_x = 0.9`
- Practical limits:
  - Torque saturation and angle-reference clipping were included

### Slide 8: Root Locus Results
- Show inner and outer loop Root Locus plots
- Main interpretation:
  - Pole movement supports stable, damped responses with chosen gains
- Figures:
  - `outputs/plots/root_locus_inner_marked.png`
  - `outputs/plots/root_locus_outer_marked.png`

### Slide 9: Bode Results
- Show open-loop Bode of inner and outer loops
- Report margins:
  - Inner phase margin: `81.02 deg`
  - Outer phase margin: `58.63 deg`
  - Inner crossover: `20.248 rad/s`
  - Outer crossover: `9.310 rad/s`
- Figures:
  - `outputs/plots/bode_inner_marked.png`
  - `outputs/plots/bode_outer_marked.png`

### Slide 10: Nominal Time-Domain Performance
- Show nominal tracking figure:
  - `outputs/plots/time_nominal.png`
- Metrics (`x_tip` tracking `x_ref`):
  - Overshoot: `0.08%`
  - Settling time (2%): `4.010 s`
  - Final steady-state error: `0.0002 m`

### Slide 11: Disturbance Scenarios
- Wind disturbance:
  - Figure: `outputs/plots/time_wind_disturbance.png`
  - Final `e_tip`: `0.0010 m`
  - Peak `|e_tip|` after transient start: `0.1528 m`
- Torque disturbance:
  - Figure: `outputs/plots/time_torque_disturbance.png`
  - Final `e_tip`: `0.0002 m`
  - Peak `|e_tip|` after transient start: `0.1528 m`
- Saturation + noise:
  - Figure: `outputs/plots/time_saturation_noise.png`
  - Final `e_tip`: `-0.0003 m`
  - Peak `|e_tip|` after transient start: `0.1439 m`

### Slide 12: Success Criterion and Discussion
- Criterion: `|e_tip| <= 0.04 m`
- Nominal final criterion is satisfied:
  - Nominal final `|e_tip| = 0.0002 m`
- Disturbance note:
  - Peak transient errors exceed fruit radius before re-convergence
- Engineering interpretation:
  - Design is stable and accurate at steady state
  - Transient robustness can be improved (e.g., gain retuning, lead-lag, feedforward)

### Slide 13: Conclusion and Next Steps
- Key conclusion:
  - Tip-based formulation is essential
  - Cascade PD gives clear, defendable baseline
  - Classical tools (Root Locus + Bode) justify the design
- Next steps:
  - Improve transient disturbance rejection
  - Extend to second axis and eventually 3D
  - Validate against higher-fidelity simulation/hardware

---

## Mandatory Assets to Include
1. `outputs/plots/root_locus_inner_marked.png`
2. `outputs/plots/root_locus_outer_marked.png`
3. `outputs/plots/bode_inner_marked.png`
4. `outputs/plots/bode_outer_marked.png`
5. `outputs/plots/time_nominal.png`
6. `outputs/plots/time_wind_disturbance.png`
7. `outputs/plots/time_torque_disturbance.png`
8. `outputs/plots/time_saturation_noise.png`

## Data Source Files
1. `outputs/analysis_results.md`
2. `outputs/analysis_results.json`
3. `analyze_tevel_control.py`

## Speaker Notes Guidance
- Keep each slide to one question and one answer.
- Emphasize physical interpretation over equation density.
- Explicitly separate:
  - Nominal performance
  - Disturbance transient behavior
  - Final steady-state behavior
