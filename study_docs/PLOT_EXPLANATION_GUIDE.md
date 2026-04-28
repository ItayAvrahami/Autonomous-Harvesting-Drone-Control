# Plot Explanation Guide (What To Say for Each Figure)

> **Folder structure** (as of latest reorganization):
> - `outputs/01_time_domain/` — 4 essential time-domain plots
> - `outputs/02_ol_bode/`     — 2 OL Bode plots (stability analysis)
> - `outputs/03_cl_bode/`     — 2 CL Bode plots (performance analysis)
> - `outputs/04_root_locus/`  — 1 annotated combined RL plot
> - `outputs/_backup/`        — superseded/debug plots (do not present)

## How to present any plot (short formula)
For every graph, say these 3 lines:
1. **What it is** (loop/variable/axis).
2. **What changed** (marker, pole movement, margin, transient feature).
3. **Why it matters** for tip accuracy.

---

## GROUP A — Root Locus (Pole Placement Proof)

## 1) `04_root_locus/rl_cl_annotated.png`  ← USE THIS (primary RL figure)
### What the graph is
Combined root locus for **both inner and outer loops** on one annotated plot. Shows:
- OL poles (×) and zeros (○) — where the locus starts and ends
- ζ contour lines (dashed arcs) — constant damping ratio curves
- ωn circles (dashed) — constant natural frequency rings
- CL design poles (★) — where chosen gain K places the closed-loop poles

### What you should point out
1. **Inner poles (★)** land on the **real axis** at −5 and −20 → overdamped (ζ = 1.25), no oscillation
2. **Outer poles (★)** break away from real axis → complex pair at −6.14 ± j7.39 → underdamped (ζ = 0.64)
3. The outer ★ sits exactly on the ζ = 0.64 contour line — design verified graphically
4. Both loops remain in the left half-plane at the chosen K

### Why it matters
One picture proves: inner absorbs disturbances (real poles = no oscillation), outer tracks reference (complex poles, controlled OS).

### Typical questions
*"How do you know this loop is robust?"*
> "PM = 81° (inner) and PM = 64° (outer) confirm 64-81° of phase buffer before CL would start oscillating."

*"Could larger gain make it unstable?"*
> "Yes — the RL shows the locus eventually enters the RHP at high K. Our chosen K is well below that crossing point."

---

## 1b) ~~`root_locus_inner_marked.png`~~ and ~~`root_locus_outer_marked.png`~~ → moved to `_backup/`
Superseded by `rl_cl_annotated.png`. Do not present these.

---

## GROUP B — Open-Loop Bode (Stability Analysis)

## 2) `02_ol_bode/bode_inner_marked.png`
### What the graph is
Open-loop Bode of the **inner loop** (angle), with annotated crossover frequency and phase margin.

### What you should point out
1. Phase margin **PM = 81°** — extremely robust (rule of thumb: > 45° is good, > 60° is excellent)
2. Crossover frequency **ωc = 25.31 rad/s** — fast inner loop response
3. Gain margin = ∞ (phase never crosses −180° → always stable for all gains)

### Why it matters
A robust inner loop reduces angle-induced tip error sensitivity. PM = 81° means huge perturbation resistance.

### Typical question
*"Why not push bandwidth higher?"*
> "Higher ωc increases noise sensitivity and actuator effort. 25.31 rad/s gives sufficient speed while staying conservative."

---

## 3) `02_ol_bode/bode_outer_marked.png`
### What the graph is
Open-loop Bode of the **outer loop** (position), with annotated crossover and phase margin.

### What you should point out
1. Phase margin **PM = 64°** — healthy for a tracking loop
2. Crossover frequency **ωc = 9.60 rad/s** — slower than inner (2.64× separation)
3. Cascade hierarchy preserved: outer is slower than inner, avoiding controller conflict

### Why it matters
Loop hierarchy avoids controller conflict. Outer must be slower so inner stabilizes attitude before outer issues new position commands.

### Typical question
*"Why is outer loop slower?"*
> "Translation is generated via attitude. Inner attitude must settle faster before outer position commands update aggressively — this is the cascade design principle."

---

## GROUP C — Closed-Loop Bode (Performance Analysis)

## 4) `03_cl_bode/bode_cl_mag_phase.png`  ← NEW
### What the graph is
2×2 grid — **closed-loop** magnitude and phase for both inner and outer loops.
This is performance analysis (not stability — use OL Bode for that).

### What you should point out
1. **Inner magnitude**: flat at 0 dB — overdamped (ζ=1.25), no resonance peak exists at all
2. **Outer magnitude**: tiny 0.14 dB bump near ωr = 4.08 rad/s — Mr = 1.017, negligible
3. **Bandwidth**: outer CL −3 dB crossover at ~4.7 rad/s → rise time ≈ 1.3 s (matches time-domain)
4. **Phase property**: both loops cross −90° exactly at ωn — exact 2nd-order system property

### Why it matters
Proves performance. Mr only appears in CL magnitude, not OL Bode. Confirms resonance peak is negligible.

### Typical question
*"Why do you need CL Bode if you already have OL Bode?"*
> "OL Bode tells us about stability (PM/GM). CL Bode tells us about performance — bandwidth, resonance peak Mr, and phase lag in the closed loop. Mr cannot be read directly from OL Bode."

---

## 5) `03_cl_bode/bode_resonance_annotated.png`  ← NEW
### What the graph is
Side-by-side CL magnitude comparison:
- Blue: inner loop (ζ=1.25) — completely flat
- Orange: outer loop (ζ=0.64) — tiny peak, **green dot marks ωr = 4.08 rad/s, Mr = 1.016**
- Purple dashed: dangerous reference at ζ = 0.2 → Mr = 2.55 (8.1 dB)

### What you should point out
1. Outer ζ=0.64 < 0.707, so a resonance frequency exists — but the peak is only 0.14 dB
2. The purple ζ=0.2 curve shows what a real resonance danger looks like — 8.1 dB amplification
3. Our system is nowhere near problematic resonance

### Why it matters
Directly answers the "but ζ < 0.707 means resonance" objection with a visual comparison.

### Typical question
*"You said ζ=0.64 < 0.707. Aren't you at resonance?"*
> "A resonance frequency exists, but the peak magnitude Mr=1.016 (0.14 dB) is essentially flat. The purple curve shows what dangerous resonance looks like. We are orders of magnitude away from it."

---

## GROUP D — Time Domain (Performance Proof)

## 6) `01_time_domain/time_nominal_marked_metrics.png`  ← USE THIS (supersedes `time_nominal.png`)
### What the graph is
Nominal time response with three panels (x/theta/e_tip). Key metrics annotated directly on the plot:
OS, Tr, Ts, SSE.

### What you should point out
1. OS = 0.08%, Tr = 2.33 s, Ts = 4.01 s, SSE = 0.011 mm — all requirements met
2. Final tip error (0.011 mm) is 2000× below the 24 mm PASS threshold
3. This is the baseline — four scenarios still fail with PD only (ki_x = 0)

### Typical question
*"Is nominal enough?"*
> "No — nominal proves the physics is correct and the controller is stable. The real engineering test is disturbance rejection, where PD alone fails."

---

## 7) `01_time_domain/time_wind_disturbance.png`
### What the graph is
Time response under 2 N lateral wind force (Scenario 3/5/11).

### What you should point out
1. PD-only: steady drift of 16 cm — FAIL (ki_x = 0, cannot reject constant force)
2. PID final: integral builds up and cancels bias, tip returns to 2.16 cm — PASS
3. ABORT_RETREAT activates if x overshoots too far during wind, then re-approaches

### Typical question
*"Does this pass mission requirement?"*
> "Yes — final error 2.16 cm < 2.4 cm PASS threshold. The integral action is what makes the difference."

---

## 8) `01_time_domain/time_torque_disturbance.png`
### What the graph is
Time response under disturbance torque (angle perturbation, Scenario 6).

### What you should point out
1. Angle disturbance directly propagates into tip error via z_tip = −L·θ geometry
2. System re-stabilizes; final error 2.04 cm — PASS
3. This validates why angle control is mission-critical

### Typical question
*"Why not control tip directly then?"*
> "Direct tip control is possible, but cascade with the geometric coupling provides a cleaner, more interpretable baseline — and is standard practice in flight control."

---

## 9) `01_time_domain/time_saturation_noise.png`
### What the graph is
Time response with actuator saturation (±8 Nm) and measurement noise (Scenario 7).

### What you should point out
1. Non-idealities degrade transient quality but system remains bounded
2. Final tip error still within PASS zone
3. Saturation/noise realism was explicitly tested, not ignored

### Typical question
*"Is this hardware-ready?"*
> "Not yet — this is a simulation baseline. Hardware validation would require HIL testing, real actuator models, and sensor characterization."

---

## 10) Stability-first storyline (recommended presentation order)
Use this exact sequence when walking through plots:
1. "First I built transfer functions and verified stability — OL Bode (PM/GM) + Root Locus"
2. "Then I analyzed CL performance — CL Bode (Mr, bandwidth) confirms design specs"
3. "Then I validated time-domain — nominal metrics and 11 disturbance scenarios"
4. "All four baseline failures share one root cause: ki_x = 0. The fix was surgical: integral action per FSM state."

---

## 11) Numbers you must memorize

| Parameter | Value |
|---|---|
| Inner PM | **81°** (GM = ∞) |
| Outer PM | **64°** (canonical: 63.96°) |
| Inner ωc | **25.31 rad/s** |
| Outer ωc | **9.60 rad/s** |
| Bandwidth ratio | **2.64×** (cascade separation) |
| Inner ζ | **1.25** (overdamped — no resonance) |
| Outer ζ | **0.64** (slight underdamping) |
| Inner CL poles | **−5, −20** (real axis) |
| Outer CL poles | **−6.14 ± j7.39** (complex pair) |
| Mr (outer CL) | **1.016 (0.14 dB)** — negligible |
| ωr | **4.08 rad/s** |
| Nominal OS | **0.08%** |
| Nominal Ts | **4.01 s** |
| Nominal SSE | **0.011 mm** |
| Fruit PASS zone | **2.4 cm** |
| Scenarios passed | **11 / 11** (Final PID/FSM) |

---

## Q&A Appendix

**Q1: Why is the inner loop identical across FSM states?**

The inner loop controls attitude (θ, φ) whose dynamics are: θ̈ = τ / I_eff.
This physics doesn't change across FSM states — APPROACH_FAST and HOLD_NEAR_FRUIT have the same rotational inertia and gravity.
FSM states represent behavioral phases, not different physical plants.
The outer loop changes per state because the performance requirement changes (aggressive vs precise).
One well-tuned inner bandwidth serves all outer loop states.

---

**Q2: Why does arm mass affect X/Y but not Z?**

Trace the sim code:
- Arm mass → I_eff = I + m_arm * r_arm² (rotational inertia only)
- Bigger I_eff → attitude responds slower (θ̈ = τ / I_eff)
- Slower θ → slower X (x̄ = g·θ)

The arm extends horizontally so it rotates around the pitch axis — that's rotational inertia, not translational weight.
Z dynamics use p.m (total mass). Arm mass is NOT added to p.m in this model — it is a rotational-only perturbation.
In hardware, arm mass would also increase hover thrust demand, but that is a separate (well-compensated) effect.
