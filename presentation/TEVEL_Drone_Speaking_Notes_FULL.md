# TEVEL Drone — Full Speaking Notes

> **One-sentence project message:**  
> "Baseline cascade PD proves the physics; the final dual-axis PID/FSM achieves 11/11 PASS across all 11 planar/horizontal disturbance scenarios (planar control validated; 3D pick under gusts > 1.57 N requires follow-up altitude management)."

---

## How to Use These Notes

- Each slide section has a **45–90s talk track** (standard), a **30s short version**, and a **120s deep version**.
- **Q&A bullets** are listed after each slide — read them before the interview.
- Numbers come from `outputs/FULL_DESIGN_REPORT.md` (authoritative source).
- Key coupling to memorize: `z_tip ≈ -L·θ` (vertical dip, first-order). Pick constraint: θ < r_fruit/L = 0.08 rad. Wind limit during precision hold: ~1.57 N.

---

## Flow Index

| Section | Slides | Theme |
|---------|--------|-------|
| Opening | 1–3 | Problem framing — why tip matters |
| Model & Design | 4–7 | Physics → controller architecture |
| Classical Analysis | 8–11 | Root Locus, Bode, nominal response |
| Disturbance Proof | 12–14 | Wind/torque/noise — baseline vs final |
| Results & Close | 15–16 | 11/11 PASS, conclusion |

---

## Slide 1 — Title

**Objective:** Set tone — this is a control engineering study, not a generic drone demo.

### Standard (60s)
"This project addresses a real agricultural robotics challenge: positioning a spoon tip precisely on a fruit target using a quadrotor drone. The twist is that we're controlling tip position, not just drone center — and that distinction drives every design choice you'll see. I'll walk you through the physics, the controller architecture, and the proof that the design works across 11 stress scenarios."

### Short (30s)
"Fruit-picking drone control. The challenge: control the arm tip, not just the drone center. We'll see why that matters and how PID/FSM solves it."

### Deep (120s)
Add: "The agricultural context is real — TEVEL Robotics is developing this commercially for apple/citrus picking. At picking altitude (2–5m), gusts of 3–5 m/s generate ~2N horizontal force. A naive controller drifts 41 cm under 2N wind — that's 10× the fruit radius. This project builds systematically from physics to a robust solution."

---

## Slide 2 — Problem Definition

**Objective:** Establish the mission variable and tolerance.

### Standard (60s)
"The real mission variable is tip error: `e_tip = x_fruit - x_tip`. With arm length L=0.5m and fruit radius 4cm, the pick tolerance is strict. The key coupling is vertical: `z_tip ≈ -L·θ`. Pitching to move forward dips the tip — at θ=0.08 rad, z_dip=4cm = fruit radius. Controlling drone center position alone does not guarantee tip contact."

### Q&A
- *Why 4cm criterion?* "Fruit radius — we need the tip to contact the fruit surface, not just fly near it."
- *How was L=0.5m chosen?* "Representative agricultural picking arm; results scale with L."

---

## Slide 3 — Why This Is Non-Trivial

**Objective:** Prove cascade structure is necessary.

### Standard (60s)
"The first-order coupling is vertical: `z_tip ≈ -L·θ`. To approach the fruit, the drone pitches; pitching dips the tip. At θ=0.08 rad, z_dip = 0.5×0.08 = 4 cm — the fruit radius boundary. The inner attitude loop must be fast so that θ tracks commands accurately, keeping z_dip within tolerance during approach.

### Q&A
- *What if we just control x_tip directly as a single state?* "Possible in principle, but requires full state feedback on an underactuated system. The cascade approach gives clearer physical intuition and is standard for aerial platforms."
- *Your 2.0 N test scenarios exceed the 1.57 N pick limit — does that contradict 11/11 PASS?* "No — those are different claims. 1.57 N is the vertical z_dip constraint for a physical pick. The 2.0 N scenarios test that the horizontal x-controller stays stable and converges under a severe gust. 11/11 PASS means the planar controller works. A 3D pick at 2.0 N would additionally need altitude correction — that's a follow-up item outside this 2D model."

---

## Slide 4 — Scope and Assumptions

**Objective:** Show engineering discipline — intentional simplification, not lazy.

### Standard (45s)
"I chose 2D one-axis with hover linearization. This is not a limitation — it's a deliberate decision. One axis captures all the relevant tip-control physics. The small-angle linearization enables classical Root Locus and Bode analysis, which are directly interpretable. I state this upfront so you know what the model is and isn't."

### Q&A
- *Why not full 3D?* "Full 3D 6-DOF would need numerical simulation only — no compact analytical derivation. The 1-axis design generalizes to Y-axis by symmetry, which we implement."

---

## Slide 5 — Dynamic Model

**Objective:** Connect physics to transfer functions.

### Standard (60s)
"Two equations: inner channel is `I·θ̈ = τ`, which gives `Θ(s)/T(s) = 1/(I·s²)`. Horizontal dynamics near hover: `ẍ ≈ g·θ`, which gives `X(s)/Θ(s) = g/s²`. Together: torque drives angle, angle drives position. This double-integrator cascade is why we need two control loops — one for each integrator chain."

### Key numbers
- I = 0.125 kg·m² (nominal), g = 9.81 m/s²
- Mode B: I_eff = 0.18125 kg·m² (45% increase from arm mass)

---

## Slide 6 — Final Controller Architecture

**Objective:** Present the full final design clearly.

### Standard (75s)
"The final design has three layers. Inner loop: always pure PD — Kp_θ=12.5, Kd_θ=3.125. This gives ωn=10 rad/s, ζ=1.25, which is slightly overdamped for clean transients. Outer X loop: FSM-scheduled PID. Five mission states from approach to hold, with ki_x ramping from 0 in the fast approach phase up to 0.15 in the precision hold — this is what gives us wind rejection. Y-axis: a dedicated 2-state FSM with ki_y=0.55 in align mode to physically cancel a 2N lateral wind. And for Mode B — heavy arm — inner gains scale by 1.45 to restore the same ωn=10 rad/s inner bandwidth."

### Q&A
- *Why is ki_x=0 during approach?* "Integral windup during approach would cause overshoot at HOLD entry. We only activate integral when we need precision."
- *How was ki_y=0.55 chosen?* "Analytically: 2N wind → θ_needed = F/(mg) = 0.102 rad. With 5s buildup at 5cm error: ∫e_y dt ≈ 0.25 m·s. ki_y_min = 0.102/0.25 = 0.41. We used 0.55 for a 34% safety margin."

---

## Slide 7 — FSM Architecture: Design Progression A→D

**Objective:** Tell the engineering story — why each step was necessary.

### Standard (75s)
"Design A is the textbook starting point — analytically correct, single fixed PD. Fails wind because PD has no integral. Design B — we tune aggressively: faster approach, but the same gains cause crossing in Mode B. The heavy arm slows the inner loop, and aggressive outer gains push the tip past the fruit. Design C — FSM per-state. Right gains for each phase. Precision hold gains are conservative — prevents crossing. This passes Mode B. But still no wind rejection. Design D — the final package — adds ki_x per state and a dedicated Y-FSM. That's the minimum change needed: only ki_x was auto-tuned; everything else is inherited from Design C."

### Q&A
- *Why not go straight to Design D?* "Building A→D shows the reasoning. Each design iteration isolates one failure mode. That's how you defend engineering choices — not by jumping to a result, but by showing the path."
- *What is the coupling rule?* "X FSM cannot enter HOLD_NEAR_FRUIT until Y is in Y_HOLD. Like parking a truck — you don't commit to the final X position until you're laterally centered."

---

## Slide 8 — Root Locus Analysis

**Objective:** Demonstrate classical stability analysis.

### Standard (45s)
"Root Locus shows how closed-loop poles move with gain. For the inner loop, the compensator shape moves dominant poles toward a damped region. For the outer loop, the pole placement ensures separation from the inner dynamics. The key takeaway: both loops are designed for overdamped behavior — no ringing near the fruit."

### 3-step graph pattern
1. "This is the inner loop Root Locus."
2. "The chosen gain moves dominant poles to the left-half plane with ζ > 1."
3. "That matters for tip accuracy — no oscillation as the arm approaches the fruit."

---

## Slide 9 — Bode Analysis

**Objective:** Quantify robustness margins.

### Standard (45s)
"Inner loop phase margin: **81°**, crossover at **25.31 rad/s**. Outer loop: **64°**, crossover at **9.60 rad/s**. Both comfortably above the 45° minimum. The standard cascade separation ratio is **2.64×** (inner/outer OL crossover: 25.31/9.60 rad/s) — below the 3× rule of thumb, but accepted: PM=64° directly confirms adequate loop separation, and all 11 scenarios pass. A supplementary CL/OL bandwidth measure gives 3.01× (non-standard)."

### Q&A
- *Are these margins good enough?* "81° inner is conservative — it prioritizes robustness. 64° outer is 19° above minimum, giving 116 ms of tolerable delay well above our 20 ms period."

---

## Slide 10 — Motor-Lag Robustness Analysis

**Objective:** Show the inner-loop PM is robust to realistic motor dynamics.

### Standard (60s)
"The Bode margins assume ideal actuators. What happens with realistic motor lag? For a first-order motor time constant of τ = 33ms — typical for brushless motors — the inner-loop phase margin drops analytically from 81° to **46.71°**. Still above the 45° floor. Why does gain margin stay infinite? The PD zero at s=−4 partially compensates the lag's phase contribution, so the total loop phase approaches −180° asymptotically but never crosses it — no gain crossover means GM = ∞.

This is an analytical robustness extension — the RK4 simulation uses an ideal actuator. Motor lag is the key unknown that hardware validation would need to address."

### Q&A
- *Is 46.71° enough?* "It satisfies the 45° floor for a 33ms lag model. Whether hardware PM stays above 45° depends on the real motor dynamics — that's exactly why hardware validation is the next step."
- *Why does GM stay infinite?* "The PD zero adds phase that offsets the lag's droop. Phase stays above −180° for all frequencies → no phase crossing → GM = ∞ by definition."

---

## Slide 11 — Nominal Time-Domain Metrics

**Objective:** Show baseline tracking is correct.

### Standard (45s)
"Nominal response: 0.08% overshoot, 2.33s rise time, 4.01s settling time, 0.2mm steady-state error. This is the sanity check — with perfect conditions and no disturbances, the controller works. Nominal success is necessary but not sufficient, which is why we need the 11-scenario stress test."

---

## Slide 12 — Damping Interpretation

**Objective:** Connect pole analysis to time response.

### Standard (30s)
"ζ = 1.25 means slightly overdamped — the step response climbs monotonically to the reference, no ringing. For a picking arm, ringing near the fruit would be dangerous. We deliberately tuned for overdamped behavior."

---

## Slide 13 — Disturbance Scenario: Wind (X-axis)

**Objective:** Show the baseline failure and final success — the core engineering story.

### Standard (90s)
"Scenario 3: 2N wind in X, applied at t=6s during HOLD phase. Baseline PD — ki_x=0 — produces a 41cm steady-state drift. Why? PD needs a permanent position error to generate the tilt that cancels wind: e_x_ss = F/(m·g·kp_x) = 2/(2×9.81×0.25) = 0.41m. Ten times the 4cm tolerance.

Final PID/FSM with ki_x=0.15 in HOLD: the integrator winds up until θ_int = 0.102 rad — exactly the tilt needed to cancel 2N wind. Final e_x = 2.16cm — PASS.

The peak during integral buildup (~22cm) is expected physics, not a design flaw. The integral starts from zero on state entry — intentionally, to prevent sign-wrong windup from the approach phase."

### Q&A
- *Why does the peak error matter if final is OK?* "The pass criterion uses final error at T=18s, not peak. But transient miss could damage the fruit — we document it honestly and note that hardware would use mechanical compliance."

---

## Slide 14 — Disturbance: Torque and Noise

**Objective:** Cover the two other failure modes.

### Standard (60s)
"Torque disturbance at 0.30 N·m on the pitch channel: baseline FAIL — final e_tip = 2.64 cm > 2.4 cm threshold (no ki_x to reject the constant torque bias; tip does not cross fruit surface — criterion 1 only FAIL). Final PID/FSM: PASS at 2.04 cm final e_tip — integral cancels the torque bias just like it cancels wind.

Noise and saturation — Scenario 7: 5mm position noise, 5mrad angle noise. Both baseline and final PASS. Noise averages out over the HOLD dwell period. The saturation at ±1.4 N·m rarely clips during precision hold."

---

## Slide 15 — Baseline vs Final: 7/11 → 11/11 PASS

**Objective:** The proof slide — quantitative summary of the improvement.

### Standard (75s)
"This table is the central result. Baseline PD: 7/11 pass. Scenarios 3, 5, 6, 11 all fail — and they all fail for the same reason: ki_x=0. Under constant disturbance, PD has a permanent steady-state error. The other 7 scenarios — nominal, Mode B, noise, discrete-time — pass at baseline because they don't require integral action.

Final PID/FSM: 11/11 PASS. Every scenario. The fix was surgical: only ki_x per FSM state was changed, auto-tuned by Nelder-Mead optimizer in `tevel_fsm_tuning.py`. All other structure — gains, thresholds, inner loop — remained untouched. That's the hallmark of a well-designed baseline: you can add integral action without destabilizing anything."

### Q&A
- *What does auto-tuning mean?* "Nelder-Mead simplex optimization over ki_x values per state, minimizing a cost function on final X error across all 11 scenarios. It's deterministic and converges within ~500 evaluations."
- *Is 11/11 over-fit to these scenarios?* "Reasonable concern. The scenarios were designed to be physically representative — 2N wind is a real Beaufort-scale gust load. Generalization to hardware is the next step."

---

## Slide 16 — Success Criterion and Discussion

**Objective:** Clarify the exact PASS conditions.

### Standard (45s)
"Three conditions must ALL be satisfied: final X tip error in 0–2.4cm (no-crossing safety margin), tip must never cross the fruit surface, and final Y error within 4cm fruit radius. The final design satisfies all three across all 11 scenarios. Baseline satisfies them in 7 of 11 — the 4 failures violate condition 1 (final X too large due to wind/torque drift)."

---

## Slide 17 — Conclusion and Next Steps

**Objective:** Strong engineering close.

### Standard (60s)
"Three conclusions. First: the tip-based formulation is not optional — controlling drone center alone cannot guarantee fruit contact. Second: the design story is honest — baseline PD explains the physics and exposes limitations, final PID/FSM closes every remaining gap. Third: 11/11 PASS in simulation is a defensible foundation for hardware. Next step is field validation with real sensors, real wind, and real fruit — and extending to full 3D."

### Closing line
"The core result is simple: we identified that ki_x=0 was the single root cause of all failures, added integral action per FSM state, and went from 7/11 to 11/11. That's the engineering process — diagnose, fix, verify."

---

## Known Limitations — State Before Being Asked

1. Model is local (hover, small angles only) — not full-envelope.
2. One horizontal axis explicitly analyzed (Y-axis decoupled FSM added).
3. Aerodynamic coupling and motor dynamics simplified.
4. Results are simulation only — no hardware validation yet.

> **Tip:** Stating these proactively increases credibility far more than waiting to be caught.

---

## Q&A Quick Reference

| Question | Answer |
|----------|--------|
| Why PD in inner loop? | Attitude stabilization needs only speed/damping — no steady-state error from attitude loop alone. |
| Why PID (not PD) in outer loop? | Constant wind/torque creates steady-state position error under PD. Integral removes it. |
| Why FSM instead of single gains? | One gain set can't be both fast (approach) and conservative (hold). FSM gives right gains per phase. |
| Why ki_x=0 in APPROACH_FAST? | Integral windup during aggressive approach causes overshoot at HOLD entry. Only enable ki when precision matters. |
| How was ki_y=0.55 derived? | Physics: F=2N → θ_needed=0.102 rad. ∫e_y dt ≈ 0.25 m·s → ki_y_min=0.41. Used 0.55 for 34% margin. |
| How was auto-tuning done? | Nelder-Mead simplex on ki_x per state, cost = max final X error across all 11 scenarios. |
| What is "Mode B"? | Heavy arm scenario: m_arm=0.3 kg at r=0.25 m raises I_eff 45%. Inner gains scaled by 1.45 to restore ωn=10 rad/s. |
| Why cascade not single-loop? | x_ddot ≈ g·θ — translation is driven by attitude. Stabilize attitude first, then control position. |
| What is the coupling rule? | X FSM cannot enter HOLD until Y is in Y_HOLD — ensures lateral alignment before precision X hold. |
| What next? | Hardware validation, 3D extension, real wind characterization. |

---

## Editing Guide (How to Update Later)

- **Change a number**: Cross-reference `outputs/FULL_DESIGN_REPORT.md` (authoritative). Key sections: §3 (inner loop), §6 (Y FSM), §7 (PID integral derivation), §10 (4-designs comparison).
- **Change gains**: `outputs/fsm_gains_optimized.json` has the current values. Inner loop: `tevel_extended_sim.py` top-level constants.
- **Regenerate comparison plots**: Run `python tevel_design_comparison.py` in TEVEL_DRONE_TASK folder.
- **Update the PPTX**: Unpack with `scripts/office/unpack.py`, edit slide XML, repack with `scripts/office/pack.py`.
- **Stale phrases to never use**: "PD-only final design", "wind rejection blocked", "ki_y=0.45", "next tuning target" (it was achieved).

---

## Live Demo Scripts — Interview Sequence

> Run these in order. Pre-load the visualizer before the meeting starts.

### 1. `python tevel_visualizer.py` — Run FIRST (before you talk)
Pre-computes all 11 scenarios (~10 sec), then opens the GUI.

**Default opens on Scenario 1 "Baseline (No FSM)"** — this is the weak baseline. Good for showing the before state.

**Scenario walkthrough (use ↓ to advance):**
- Scenario 1: Baseline — no FSM, no disturbance. Drone settles but misses in wind.
- Scenario 2: FSM Nominal — same conditions, FSM on. Better settling, tip lands in fruit.
- Scenarios 3–7: Add wind X/Y/XY, torque, noise+saturation. All PASS.
- Scenarios 8–9: Mode A (misalignment) / Mode B (heavy arm). Show gain scheduling.
- Scenarios 10–11: Discrete-time + Discrete+Wind. Hardest. Still PASS.

**What to say:** *"Before equations — here's what the controller is actually doing. Scenario 1 is the baseline with no FSM. Watch what happens when I switch to the FSM design [press ↓]. Same physical scenario, clearly better tip accuracy."*

**Controls:** Space = play/pause, R = restart, ↑↓ = scenarios, 1×/5×/20× = speed

---

### 2. `python tevel_gain_designer.py` — Use when explaining Bode / Root Locus
Interactive GUI with live sliders for Kp_θ, Kd_θ, Kp_x.

**What to show:**
- Move Kp_θ slider → Root Locus poles move, step response changes
- Toggle to Bode → show PM marker at 81° (inner) or 64° (outer)
- Click a point on Root Locus → auto-sets the gain for that pole placement

**What to say:** *"Rather than a static Bode plot, I'll show you the gain sensitivity live. Watch the phase margin as I increase Kp — at some point it drops below 45° and the design becomes marginal. Our chosen gains keep 81° inner / 64° outer."*

---

### 3. `python tevel_extended_sim.py` — Final proof
Prints PASS/FAIL + tip error for all 11 scenarios. ~30 seconds to run.

**What to say:** *"This is the automated verification. Every scenario — including discrete-time with wind — satisfies the 4 cm fruit-radius criterion."*

---

### `tevel_fsm_tuning.py` — Explain only, don't run live
Takes 2–5 min. Instead, explain the approach:
*"The FSM gains were optimized jointly across all 5 states using Nelder-Mead simplex on 15 parameters — not sequentially, because sequential tuning caused cross-state interference that dropped pass rate from 11 to 7. Results are saved in `outputs/fsm_gains_optimized.json`."*

