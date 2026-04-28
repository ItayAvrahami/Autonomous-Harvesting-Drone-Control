# Analysis Results (Structured Workflow)

## 1) Transfer Function Build Stages
- Stage A: physical plants were defined (angle and horizontal motion).
- Stage B: PD controller structures were defined.
- Stage C: inner and outer loop transfer functions were built.
- Stage D: tip transfer function was built for mission-level analysis.

## 2) Stability Checks (Before Performance Analysis)
- Inner loop stable: True
- Outer loop stable: True
- Tip transfer stable: True
- Inner gain stable interval (approx): {'stable_exists': True, 'k_min': 0.01, 'k_max': 100.0}
- Outer gain stable interval (approx): {'stable_exists': True, 'k_min': 0.01, 'k_max': 100.0}
- Inner Routh first column: [0.125, 2.5, 8.0]
- Outer Routh first column: [1.0, 20.0, 204.4792, 672.88905, 502.272]

## 3) Second-Order Time-Domain Metrics (Nominal Tip Tracking)
- Rise time (10-90%): 2.33
- Overshoot [%]: 0.083
- Peak time [s]: 7.740
- Settling time 2% [s]: 4.010
- Steady-state error [m]: 0.000170

## 4) Damping Interpretation
- Damping ratio zeta (dominant): 1.2
- Natural frequency wn [rad/s] (dominant): 1.0062089653586888
- Damping class: overdamped

## 5) Frequency-Domain Results
- Inner PM [deg]: 81.019, wc [rad/s]: 20.248
- Outer PM [deg]: 58.635, wc [rad/s]: 9.310
- Tip closed-loop bandwidth [rad/s]: 2.5894444770729983

## 6) Disturbance Results
- Wind final e_tip [m]: 0.000987, peak |e_tip| after 2s [m]: 0.152795
- Torque final e_tip [m]: 0.000245, peak |e_tip| after 2s [m]: 0.152795
- Saturation+noise final e_tip [m]: -0.000328, peak |e_tip| after 2s [m]: 0.143884

## 7) Marked Plots Produced
- root_locus_inner_marked.png
- root_locus_outer_marked.png
- bode_inner_marked.png
- bode_outer_marked.png
- time_nominal.png
- time_nominal_marked_metrics.png
- time_wind_disturbance.png
- time_torque_disturbance.png
- time_saturation_noise.png
- damping_pole_map.png