# Presentation Content Map — TEVEL Drone

> Source of truth for all numerical claims. Cite section or file before changing any number.

---

## Canonical Numbers

| Metric | Value | Source |
|--------|-------|--------|
| Arm length | L = 0.5 m | `tevel_extended_sim.py` |
| Fruit radius X | d_safe = 2 cm (no-cross), 2.4 cm (PASS zone) | `tevel_extended_sim.py` |
| Fruit radius Y | r_fruit_y = 4 cm | `tevel_extended_sim.py` |
| Drone mass | m = 2 kg | `tevel_extended_sim.py` |
| Inertia (nominal) | I = 0.125 kg·m² | `tevel_extended_sim.py` |
| Inertia (Mode B) | I_eff = 0.18125 kg·m² (+45%) | FULL_DESIGN_REPORT.md §8 |
| Inner Kp_theta | 12.5 | `tevel_extended_sim.py` |
| Inner Kd_theta | 3.125 | `tevel_extended_sim.py` |
| Inner ωn | 10 rad/s | FULL_DESIGN_REPORT.md §3 |
| Inner ζ | 1.25 | FULL_DESIGN_REPORT.md §3 |
| Outer ki_x (HOLD) | 0.15 | `fsm_gains_optimized.json` |
| Y_ALIGN ki_y | 0.55 | `tevel_extended_sim.py` |
| Y_HOLD ki_y | 0.20 | `tevel_extended_sim.py` |
| Inner PM | 81.02° | `outputs/analysis_results.json` |
| Outer PM | 63.96° | `outputs/analysis_results.json` |
| Inner crossover | 25.310 rad/s | `outputs/analysis_results.json` |
| Outer crossover | 9.600 rad/s | `outputs/analysis_results.json` |
| Wind force (test) | 2 N | tevel_extended_sim.py scenarios |
| PD X drift (2N wind) | 0.41 m | Derived: F/(m·g·kp_x) = 2/(2×9.81×0.25) |
| ki_y_min (derived) | 0.41 | 0.102 rad / 0.25 m·s |
| ki_y safety margin | 34% | (0.55-0.41)/0.41 |

---

## Pass/Fail Summary

| # | Scenario | Baseline | Final | Root Cause |
|---|----------|----------|-------|------------|
| 1 | Baseline No FSM | PASS | PASS | — |
| 2 | FSM Nominal | PASS | PASS | — |
| 3 | FSM + Wind X | **FAIL** | PASS | ki_x=0, drift 16.4 cm |
| 4 | FSM + Wind Y | PASS | PASS | — |
| 5 | FSM + Wind XY | **FAIL** | PASS | ki_x=0, drift 16.1 cm |
| 6 | FSM + Torque | **FAIL** | PASS | ki_x=0, final e_tip 2.64 cm > 2.4 cm (no crossing) |
| 7 | FSM + Noise+Sat | PASS | PASS | — |
| 8 | Mode A: Misalign | PASS | PASS | — |
| 9 | Mode B: Arm Mass | PASS | PASS | — |
| 10 | Discrete-Time | PASS | PASS | — |
| 11 | Discrete+Wind XY | **FAIL** | PASS | ki_x=0, drift 16.5 cm |
| **Total** | | **7/11** | **11/11 *(planar/horizontal study)*** | |

---

## Slide-by-Slide Content Map

> **Current deck:** `TEVEL_Drone_Control_Presentation_FINAL_v2.pptx` — **20 slides**
> Slides 9, 11, 12 are new (added CL analysis). All slides after 8 shifted by +1 to +3.

| Slide | Title | Plot file | Canonical Claims | Notes |
|-------|-------|-----------|-----------------|-------|
| 1 | Title | — | Project framing only | — |
| 2 | Problem Definition | — | L=0.5m, r=4cm, e_tip formula | — |
| 3 | Why Non-Trivial | — | z_tip ≈ −L·θ; θ<0.08 rad; wind limit ~1.57 N | — |
| 4 | Scope | — | 2D, hover, small-angle, cascade | — |
| 5 | Dynamic Model | — | I·θ̈=τ, ẍ≈g·θ, TF formulas | — |
| 6 | Controller Architecture | — | Kp=12.5/Kd=3.125, ki_x→0.15, ki_y=0.55/0.20, Mode B ×1.45 | ✅ |
| 7 | FSM Progression A→D | — | A=fixed PD, B=tuned, C=FSM-PD, D=FSM+PID+Y-FSM | ✅ |
| 8 | Root Locus Analysis | `02_ol_bode/` old RL images | OL RL — pole migration, stable region | OL only |
| **9** | **Root Locus: CL Poles Annotated** | `04_root_locus/rl_cl_annotated.png` | **Inner: −5,−20 (ζ=1.25) / Outer: −6.14±j7.39 (ζ=0.64) / ζ contours + ωn circles** | ✅ NEW |
| 10 | Bode Analysis (OL) | `02_ol_bode/bode_inner_marked.png` + `bode_outer_marked.png` | PM_inner=81°, ωc=25.31; PM_outer=63.96°, ωc=9.60; GM=∞ | OL stability |
| **11** | **Closed-Loop Bode: Mag & Phase** | `03_cl_bode/bode_cl_mag_phase.png` | **Inner: flat (ζ=1.25, no peak) / Outer: Mr=1.017 (0.14 dB), BW=4.7 rad/s** | ✅ NEW |
| **12** | **Resonance Peak Analysis** | `03_cl_bode/bode_resonance_annotated.png` | **ωr=4.08 rad/s, Mr=1.016 — vs ζ=0.2 reference (Mr=2.55, 8.1 dB)** | ✅ NEW |
| 13 | Motor-Lag Robustness | — | τ_m=33ms → PM drops to 46.71° (analytical only, not in sim) | analytical ext. |
| 14 | Nominal Time-Domain | `01_time_domain/time_nominal_marked_metrics.png` | OS=0.08%, Tr=2.33s, Ts=4.01s, SSE=0.011mm | ✅ |
| 15 | Damping Interpretation | — | ζ_inner=1.25 / ζ_outer=0.64 / Mr=1.016 / BW=4.7 rad/s | ✅ FIXED |
| 16 | Wind Disturbance | `01_time_domain/time_wind_disturbance.png` | Baseline drift FAIL / Final 2.16cm PASS / ki_x integral explanation | ✅ |
| 17 | Torque + Sat+Noise | `01_time_domain/time_torque_disturbance.png` | Torque FAIL→PASS / Noise both PASS | ✅ |
| 18 | 7→11 Comparison Table | — | Full scenario table, all 4 FAILs share ki_x=0 root cause | ✅ |
| 19 | Success Criterion | — | 3 PASS conditions; Baseline 7/11, Final 11/11 | ✅ |
| 20 | Conclusion | — | Tip formulation essential; PD→PID/FSM; 11/11; next: hardware | ✅ |

---

## Do Not Say

- "PD-only is our final design" ← inner is PD, outer is PID/FSM
- "Wind rejection is blocked for this design" ← fully solved in final
- "ki_y = 0.45" ← stale, now 0.55
- "Next tuning target: stronger disturbance rejection" ← achieved, 11/11 PASS
- "Kp_theta = 8.0" ← stale Design B gains

## Must Say

- "Baseline PD proves the physics and exposes the wind-drift limitation"
- "Final PID/FSM closes the gap: 7/11 → 11/11 PASS"
- "All 4 baseline failures share one root cause: ki_x=0"
- "The fix was surgical: only ki_x per FSM state was auto-tuned"

---

## Live Demo — Suggested Slot in Presentation Flow

| When | Tool | What it adds |
|------|------|-------------|
| **Before Slide 1** (as opener) | `tevel_visualizer.py` | Visual hook — interviewer sees the drone moving before any equations |
| **During Slide 8–9** (Bode/Root Locus) | `tevel_gain_designer.py` | Live gain sensitivity — replace static plots with interactive demo |
| **After Slide 16** (Results) | `tevel_extended_sim.py` | Live 11/11 PASS printout — closes with proof |

**Key point on the visualizer:** It opens on Scenario 1 (Baseline, no FSM) — that is intentional.
Pressing ↓ advances to Scenario 2 (FSM nominal) — the improvement is immediately visible.
Continue pressing ↓ to walk through disturbance scenarios in order of difficulty.
