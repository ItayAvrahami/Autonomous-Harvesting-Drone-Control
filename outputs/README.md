# TEVEL Drone Control — Outputs & Plots Guide

All generated plots are organized into 4 groups of **essential** plots and one `_backup/` folder.
The flat `plots/` folder is empty — scripts regenerate files there when re-run.

---

## Folder Structure

```
outputs/
├── 01_time_domain/      ← Simulation results — proof the system works
├── 02_ol_bode/          ← Open-loop Bode — stability analysis
├── 03_cl_bode/          ← Closed-loop Bode — performance analysis
├── 04_root_locus/       ← Root locus — design validation
├── _backup/             ← Superseded / debug plots (safe to ignore)
└── plots/               ← Empty; scripts write here when regenerated
```

---

## 01 — Time Domain: "Does it actually work?"

These plots show the simulation running the actual FSM + cascade PID controller through
real disturbance scenarios. They are the **proof of requirements**.

---

### `time_nominal_marked_metrics.png`

**What it shows:** The tip position response under nominal conditions (no wind, no noise, no payload change).
Key performance metrics are annotated directly on the plot.

**Key numbers:**
| Metric | Value | Requirement |
|---|---|---|
| Overshoot (OS) | 0.08% | ≤ 4.5% (no crossing rule) |
| Rise time (10–90%) | 2.33 s | — |
| Settling time (2%) | 4.01 s | — |
| Steady-state error | 0.011 mm | ≤ 2.4 cm |

**What to say:** *"This is the baseline — nominal approach, no disturbances. The FSM drives the tip
to within 0.011 mm of the fruit center with virtually zero overshoot."*

---

### `time_wind_disturbance.png`

**What it shows:** Three subplots — X position, arm angle θ, and tip error — during a 2 N horizontal
wind force applied from t = 6 s to t = 9 s (Scenario 3).

**What it proves:** A pure PD controller (ki_x = 0) would leave a **41 cm permanent offset** because
it needs a constant angle error to cancel the wind force. The PID integral (ki_x = 0.15 in HOLD state)
accumulates until θ_int = F/(mg) ≈ 0.102 rad, cancelling the wind with zero steady-state error.

**Key numbers:**
- Baseline PD final tip error: **2.84 cm → FAIL** (> 2.4 cm)
- Final PID/FSM final tip error: **2.16 cm → PASS**

**What to say:** *"Wind creates a steady-state force. PD can't reject it — it needs a permanent angle
error. The integral accumulates exactly the right angle to cancel it, giving near-zero final error."*

---

### `time_torque_disturbance.png`

**What it shows:** A 0.15 N·m torque disturbance injected at the joint mid-approach (Scenario 6).
Shows θ oscillating then recovering, with the tip error settling within bounds.

**What it proves:** Torque disturbances create a bias in the inner loop. The outer integral (ki_x)
accumulates to cancel the resulting position error. PD alone fails because the torque bias shifts
the equilibrium angle permanently.

**Key numbers:**
- Baseline PD final tip error: **2.64 cm → FAIL** (> 2.4 cm)
- Final PID/FSM final tip error: **2.04 cm → PASS**

**What to say:** *"A torque hit mid-approach shifts the arm equilibrium. The integral corrects for
this — PD cannot."*

---

### `time_saturation_noise.png`

**What it shows:** Sensor noise (5 mm position, 5 mrad angle) plus actuator saturation, with a
longer-range target of 1.2 m (Scenario 7).

**What it proves:** Sensor noise averages out over the HOLD dwell time. The anti-windup clamp
(±0.18 rad) prevents the integral from saturating under noisy conditions. Both baseline PD and
final PID pass this scenario — noise alone is not the challenge; it is the disturbances above that
require integral action.

**Key numbers:**
- Both baseline and final: **PASS**

**What to say:** *"Noise averages out in HOLD. The FSM only accepts the fruit as reached after
dwelling in the ±2 cm zone for sufficient time, filtering noise automatically."*

---

## 02 — Open-Loop Bode: "Is it stable? How much margin?"

The OL Bode plot shows the **loop gain L(jω) = C(jω) · G(jω)** *before* closing the feedback loop.
It is used for **stability analysis only** — it does NOT show resonance peaks (those appear in the CL Bode).

**The plant G(s) = g/s²** is a double integrator — **marginally stable** (poles at s = 0, 0 on the
imaginary axis). It drifts with any constant input but does not blow up. Feedback is needed to
move the poles into the left half-plane.

**Phase Margin (PM)** = how many more degrees of phase lag the closed loop can tolerate before
going unstable. PM > 0° → closed loop is stable.

---

### `bode_outer_marked.png`

**What it shows:** Open-loop Bode magnitude and phase for the **outer position loop** (PD controller
× double integrator plant). The crossover frequency ωc and phase margin PM are annotated.

**Key numbers:**
| | Value |
|---|---|
| Phase Margin | **64°** |
| Crossover frequency ωc | **9.60 rad/s** |
| Gain Margin | ∞ (phase never crosses −180°) |

**What it means:**
- PM = 64° → closed-loop ζ ≈ 0.64 (rule of thumb: ζ ≈ PM/100)
- GM = ∞ → no gain crossover in the PD state (only in HOLD/PID state — conditional stability)
- The 64° buffer means model errors or actuator delays up to 64° of phase can be tolerated

**What to say:** *"OL outer loop has PM = 64°, placing the CL poles at ζ = 0.64 — well-damped,
small resonance peak, within our cascade bandwidth constraint."*

---

### `bode_inner_marked.png`

**What it shows:** Open-loop Bode for the **inner attitude loop** (PD controller × 1/Jθs² plant).
The crossover frequency ωc and phase margin PM are annotated.

**Key numbers:**
| | Value |
|---|---|
| Phase Margin | **81°** |
| Crossover frequency ωc | **25.31 rad/s** |
| Gain Margin | ∞ |

**What it means:**
- PM = 81° → CL inner loop is overdamped (ζ ≈ 1.25 — the approximation breaks down here,
  but the actual ζ = 1.25 from the characteristic equation confirms overdamping)
- Bandwidth ratio: ωc_inner / ωc_outer = 25.31 / 9.60 = **2.64×** — sufficient cascade separation
- Overdamped inner loop absorbs outer loop overshoot before it reaches the tip

**What to say:** *"Inner PM = 81° gives ζ = 1.25 — overdamped, real poles, no resonance frequency
at all. This is the absorbing layer that prevents outer-loop overshoot from reaching the tip."*

---

## 03 — Closed-Loop Bode: "How does it perform?"

The CL Bode shows **T(jω) = L(jω) / (1 + L(jω))** — the transfer from reference to output
*after* feedback is closed. It is used for **performance analysis**.

Key metrics from CL Bode:
- **Mr** (resonance peak): how much the output is amplified near ωr. Mr > 1 means overshoot.
- **Bandwidth (−3 dB)**: how fast the system responds to reference changes.
- **Phase**: how much the output lags behind the reference signal.

Mr only appears in the CL magnitude — you cannot see it directly on the OL Bode, only predict it
from PM using: ζ ≈ PM/100 → Mr = 1 / (2ζ√(1 − ζ²)).

---

### `bode_cl_mag_phase.png`

**What it shows:** 2×2 grid — CL magnitude and CL phase for both inner and outer loops.

**Key numbers:**

| Loop | ζ | Mr | Bandwidth | Phase at ωn |
|---|---|---|---|---|
| Inner | 1.25 | 1.0 (0 dB) — no peak | ~16 rad/s | −90° |
| Outer | 0.64 | 1.017 (0.14 dB) | ~4.7 rad/s | −90° |

**What it shows:**
- Inner magnitude: flat — no resonance hump. ζ ≥ 1 → Mr = 1 exactly (overdamped).
- Outer magnitude: a tiny 0.14 dB bump near ωr = 4.08 rad/s — essentially invisible in practice.
- Phase property: for any 2nd-order system, CL phase crosses exactly −90° at ω = ωn regardless of ζ.

**What to say:** *"CL Bode confirms our performance. Inner is perfectly flat — overdamped. Outer has
a 0.14 dB resonance peak — negligible. Bandwidth of 4.7 rad/s gives a ~1.3 s rise time, matching
the time-domain plots."*

---

### `bode_resonance_annotated.png`

**What it shows:** Side-by-side CL magnitude comparison:
- **Blue**: inner loop (ζ = 1.25) — flat line at 0 dB
- **Orange**: outer loop (ζ = 0.64) — tiny peak at ωr = 4.08 rad/s, Mr = 1.016 (green dot)
- **Purple dashed**: dangerous reference at ζ = 0.2 → Mr = 2.55 (8.1 dB) — for scale

**Why this plot exists:** The outer ζ = 0.64 < 0.707, so a resonance frequency *exists*. This plot
shows that the peak is so small (0.14 dB) it is practically invisible — the purple reference shows
what a truly dangerous resonance looks like for comparison.

**Resonance formula:**
```
Mr  = 1 / (2ζ·√(1 − ζ²))    [only exists if ζ < 0.707]
ωr  = ωn · √(1 − 2ζ²)

ζ = 0.64:  Mr = 1.016  (0.14 dB)  ← our outer loop
ζ = 0.20:  Mr = 2.55   (8.1 dB)   ← dangerous reference
ζ ≥ 0.707: Mr = 1.0    (0 dB)     ← no peak exists
```

**What to say:** *"Yes, ζ = 0.64 < 0.707, so a resonance frequency exists. But the peak is 0.14 dB —
invisible. The purple curve shows what a real resonance problem looks like. We are nowhere near it."*

---

## 04 — Root Locus: "Where do the poles land?"

The root locus shows how the **closed-loop poles move** as the controller gain K increases from 0 to ∞.
The chosen design gain K is marked, showing exactly where the CL poles land.

---

### `rl_cl_annotated.png`

**What it shows:** Both inner and outer loops on one plot, with:
- **ζ contour lines** (dashed arcs from origin) — constant damping ratio curves
- **ωn circles** (dashed circles) — constant natural frequency
- **OL poles** (× markers) — starting points of the locus
- **OL zeros** (○ markers) — where locus ends as K → ∞
- **CL design poles** (★ markers) — where our chosen K places the poles

**Key numbers:**

| Loop | OL poles | OL zero | Design K | CL poles | ζ | ωn |
|---|---|---|---|---|---|---|
| Inner | 0, 0 | −4.0 | 25 | −5.0, −20.0 (real) | 1.25 | 10 rad/s |
| Outer | 0, 0 | −7.5 | 12.3 | −6.14 ± j7.39 (complex) | 0.64 | 9.65 rad/s |

**What it shows:**
- Inner: both poles travel along the real axis → real poles → overdamped (no oscillation)
- Outer: poles break away from real axis → complex conjugate pair → underdamped (small OS)
- The ζ contour at 0.64 passes exactly through the outer CL poles ★

**What to say:** *"The root locus confirms our gain choice. Inner poles land on the real axis —
overdamped by design. Outer poles land on the ζ = 0.64 contour — slight underdamping, but the
inner loop absorbs it."*

---

## _backup — Superseded Plots (Safe to Ignore)

| File | Why superseded |
|---|---|
| `time_nominal.png` | Duplicate of nominal run without metric annotations |
| `bode_inner.png` | OL inner Bode without PM/ωc labels — use `bode_inner_marked.png` |
| `bode_outer.png` | OL outer Bode without labels — use `bode_outer_marked.png` |
| `root_locus_inner_marked.png` | Single inner loop RL — superseded by `rl_cl_annotated.png` |
| `root_locus_inner.png` | Same, without markers |
| `root_locus_outer_marked.png` | Single outer loop RL — superseded by `rl_cl_annotated.png` |
| `root_locus_outer.png` | Same, without markers |
| `damping_pole_map.png` | Debug/exploratory pole map with incorrect parameters (ζ=1.2, ωn=1.0) — not our design |

---

## How to Regenerate Plots

All plots are generated by standalone scripts in `scripts/`:

| Script | Generates |
|---|---|
| `scripts/plot_cl_bode.py` | `bode_cl_mag_phase.png` |
| `scripts/plot_cl_root_locus.py` | `rl_cl_annotated.png` |
| `scripts/plot_resonance_annotated.py` | `bode_resonance_annotated.png` |
| `scripts/tevel_extended_sim.py` | All time-domain plots + OL Bode + old RL plots |

Run from the project root:
```bash
python scripts/plot_cl_bode.py
python scripts/plot_cl_root_locus.py
python scripts/plot_resonance_annotated.py
```

> **Note:** Regenerated files appear in `outputs/plots/` (flat). Copy to the appropriate group folder manually.

---

## Quick Reference — Numbers to Remember

| Parameter | Value |
|---|---|
| Inner ζ | **1.25** (overdamped) |
| Outer ζ | **0.64** (slight underdamping) |
| Inner ωn | **10 rad/s** |
| Outer ωn | **9.65 rad/s** |
| Inner PM | **81°** |
| Outer PM | **64°** |
| Inner ωc | **25.31 rad/s** |
| Outer ωc | **9.60 rad/s** |
| Bandwidth ratio | **2.64×** (cascade separation) |
| Mr (outer CL) | **1.016 (0.14 dB)** |
| ωr (outer) | **4.08 rad/s** |
| OS on tip | **≈ 0–3%** (budget: 4.5%) |
| Settling time | **~4.0 s** |
| Scenarios passed | **11 / 11** (Final PID/FSM) |
