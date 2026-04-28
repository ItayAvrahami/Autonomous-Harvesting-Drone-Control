# TEVEL Drone — Design Comparison: Numerical Results

> All tip-error values in **cm**. d_safe = 2 cm (no-crossing guard).

> **No-Cross**: tip must not exceed fruit surface. FAIL = safety violation.


| Scenario | A Peak [cm] | A Final [cm] | A NC | B Peak [cm] | B Final [cm] | B NC | C Peak [cm] | C Final [cm] | C NC | D Peak [cm] | D Final [cm] | D NC | A→C Δ | A→D Δ |
|---|---:|---:|:---:|---:|---:|:---:|---:|---:|:---:|---:|---:|:---:|---:|---:|
| 1 Baseline (No FSM) | 2.62 | 2.000 | OK | 2.13 | 2.000 | OK | N/A | N/A | N/A | N/A | N/A | N/A | N/A | N/A |
| 2 FSM Nominal | 2.62 | 2.000 | OK | 2.13 | 2.000 | OK | 3.49 | 2.016 | OK | 2.49 | 2.051 | OK | -33% | +5% |
| 3 FSM + Wind X | 41.34 | 2.295 | OK | 42.31 | 2.030 | OK | 41.97 | 2.835 | **FAIL** | 42.06 | 2.160 | OK | -2% | -2% |
| 4 FSM + Wind Y | 2.62 | 2.000 | OK | 2.13 | 2.000 | OK | 3.49 | 2.015 | OK | 2.49 | 1.993 | OK | -33% | +5% |
| 5 FSM + Wind XY | 41.59 | 2.244 | OK | 41.75 | 2.011 | OK | 42.10 | 2.798 | **FAIL** | 42.02 | 2.142 | OK | -1% | -1% |
| 6 FSM + Torque | 41.31 | 2.150 | OK | 41.86 | 2.012 | OK | 41.47 | 2.640 | OK | 41.59 | 2.037 | OK | -0% | -1% |
| 7 FSM + Noise+Sat | 2.61 | 1.996 | OK | 2.12 | 1.997 | OK | 3.49 | 2.022 | OK | 2.49 | 2.028 | OK | -34% | +5% |
| 8 Mode A: Misalignment | 1.62 | 1.000 | OK | 1.13 | 1.000 | OK | 2.62 | 1.018 | OK | 1.88 | 1.144 | OK | -62% | -16% |
| 9 Mode B: Arm Mass | 2.61 | 2.000 | OK | 2.26 | 2.000 | OK | 3.47 | 2.015 | OK | 2.49 | 2.051 | OK | -33% | +4% |
| 10 Discrete-Time | 2.62 | 2.025 | OK | 2.13 | 2.028 | OK | 3.46 | 2.042 | OK | 2.52 | 2.049 | OK | -32% | +4% |
| 11 Discrete + Wind XY | 41.63 | 2.317 | OK | 42.69 | 2.042 | OK | 42.25 | 2.858 | **FAIL** | 42.35 | 2.175 | OK | -1% | -2% |

**Legend:**
- **A** = Initial analytical design (root locus / Bode, single fixed set)
- **B** = Tuned single gain set (best compromise, no FSM)
- **C** = Tuned FSM per-state gains (full design)
- **D** = Design C + ki_x per FSM state (auto-tuned) + Y-axis FSM + inner gain scheduling for Mode B (arm mass)
- **Δ** = improvement from A: positive = C/D better, negative = C/D worse
- **NC** = no-crossing check (tip must not enter fruit surface)
