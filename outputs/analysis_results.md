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
- Inner Routh first column: [0.125, 3.125, 12.5]
- Outer Routh first column: [1.0, 25.0, 277.561, 1008.41284, 784.8]

## 3) Second-Order Time-Domain Metrics (Nominal Tip Tracking)
- Rise time (10-90%): 2.29
- Overshoot [%]: 0.000
- Peak time [s]: N/A (overdamped; outer CL ζ≈1.20, inner design ζ=1.25)
- Settling time 2% [s]: 4.380
- Steady-state error [m]: 0.000011

## 4) Damping Interpretation
- Damping ratio zeta (dominant, outer CL): 1.20  — inner design ζ = 1.25 (by construction: Kd/(2√(I·Kp)) = 3.125/2.5)
- Natural frequency wn [rad/s] (outer CL geometric mean of dominant poles): 1.866  — inner design ωn = 10 rad/s (by construction: √(Kp/I) = √100)
- Damping class: overdamped

## 5) Frequency-Domain Results
- Inner PM [deg]: 81.019, wc [rad/s]: 25.310
- Outer PM [deg]: 63.960, wc [rad/s]: 9.600
- Tip closed-loop bandwidth [rad/s]: 2.577541122425862

## 6) Disturbance Results
- Wind final e_tip [m]: -0.000133, peak |e_tip| after 2s [m]: 0.196969
- Torque final e_tip [m]: 0.000000, peak |e_tip| after 2s [m]: 0.196969
- Saturation+noise final e_tip [m]: -0.000186, peak |e_tip| after 2s [m]: 0.147482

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