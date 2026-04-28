# TEVEL — Interview Cheat Sheet
> **Battle card. Dense. One pass before interview. Not a study guide.**
> Companion docs: `INTERVIEW_STUDY_GUIDE.md` (full Q&A) · `TEVEL_PROJECT_DEEP_UNDERSTANDING_GUIDE.md` (intuition)

---

## 1 · 30-Second Project Summary

> "Cascade PD/PID controller for a drone-arm fruit-harvesting system.
> Challenge: position a rigid arm tip within **2.4 cm** of a fruit despite wind, underactuation, and geometric coupling.
> Solution: fast inner PD stabilizes pitch (~25 rad/s crossover); slow outer FSM-PID controls horizontal COM position (~9.6 rad/s crossover).
> Result: **11/11 PASS** across all disturbance scenarios — in **planar simulation**.
> Scope: 2D horizontal plane only. Not 3D, not hardware, not deployment-ready.
> Phase margins of **81° / 64°** (inner/outer nominal); analytically **46.7° / ~48°** with first-order motor lag. All above 45° floor."

---

## 2 · Most Important Numbers

| # | Value | What it means | If asked |
|---|-------|---------------|----------|
| Inner PM (nominal) | **81°** | Pitch loop very stable, large disturbance headroom | "Inner PD on double integrator — healthy margin" |
| Inner PM (motor lag) | **46.7°** | τ_m = 30 ms adds ~37° phase loss at crossover | "Just above 45° floor — analytically, not simulated directly" |
| Outer PM | **64°** | Position loop — 116 ms tolerable sensor delay | "Well above 45°, even with motor lag ~48°" |
| Gain Margin | **∞ (both loops)** | PD zero prevents phase ever reaching −180° | "By construction — PD on integrator plant" |
| Inner crossover | **25.31 rad/s** | Inner OL bandwidth | Numerator of cascade ratio |
| Outer crossover | **9.60 rad/s** | Outer OL bandwidth | Denominator of cascade ratio |
| Cascade sep (primary) | **2.64×** | OL/OL standard metric | "Below 3× guideline — PM + simulation evidence justify it" |
| Cascade sep (supplementary) | **3.01×** | CL inner / OL outer — non-standard, never primary | "Supplementary only; mixes CL/OL quantities" |
| Tip error threshold | **2.4 cm** | 1.2 × 2 cm safety guard — soft zone | "Physically derived; not cherry-picked" |
| Wind test limit | **2.0 N** | Tested in Sc3, Sc5, Sc11 — planar rejection | Horizontal stress test, not 3D pick claim |
| Wind pick limit | **1.57 N** | 3D operational bound: θ ≥ 0.08 rad → z_dip > r_fruit | "Above this, vertical dip exceeds fruit radius" |
| z_dip equation | **z_dip ≈ L·θ** | First-order approximation at pick angle | "At θ = 0.08 rad → z_dip = 4 cm = r_fruit" |
| Motor lag | **τ_m = 30 ms** | Assumed first-order lag — analytical only | "Not in RK4 sim; first bench-test target" |
| Sc3 tip result | **2.16 cm** | Final x-tip error under 2.0 N wind (18 s) | "Finite-time planar result — not converged steady-state" |
| Inner Kp / Kd | **12.5 / 3.125** | Nominal inner gains | Standard tier |

---

## 3 · Top Trap Questions

**Q: "The simulation uses 2.0 N wind but your 3D limit is 1.57 N. Are those PASSes valid?"**
- *Danger:* conflates two different claims — horizontal rejection vs. 3D pick feasibility
- *Strong answer:* "Valid with scope. The PASS tests horizontal position control. 2.0 N exceeds the pick limit — at that wind, steady-state pitch creates ~5.1 cm vertical dip, exceeding r_fruit. The scenarios are planar stress tests, not pick claims."
- *Never say:* "Yes, the pick succeeds under 2.0 N wind."

**Q: "The cascade ratio is 2.64× — below the 3× rule. Why should I trust it?"**
- *Danger:* sounds like the design fails its own criterion
- *Strong answer:* "The 3× is a guideline, not a law. We accept 2.64× and justify it with: outer PM = 64° — direct evidence the inner loop looks transparent at outer frequencies — plus 11/11 simulation scenarios. The 3.01× supplementary number mixes CL/OL and is non-standard; I cite it only as context."
- *Never say:* "3.01× clears the rule." (It's non-standard — an interviewer can dismiss it immediately.)

**Q: "With motor lag, inner PM drops to 46.7° — that's extremely tight. Do you trust it?"**
- *Danger:* sounds like the design is borderline
- *Strong answer:* "Tight but above the floor — analytically. The key caveat: this is an analytical result using an assumed τ_m = 30 ms; the RK4 simulation does not include motor dynamics directly. Bench-characterizing the real τ_m is the first hardware experiment."
- *Never say:* "43.8°" (old incorrect value) or "the inner loop barely passes."

**Q: "What exactly does the outer integrator integrate?"**
- *Danger:* most people say "tip error" — wrong
- *Strong answer:* "COM position error. `e_x_int += (x_ref − x) * dt`. The reference x_ref already has arm offset pre-subtracted. Under wind, steady-state pitch creates a geometric cos(θ) shortfall — so true tip error at steady state is larger than COM error. The 2.16 cm Scenario 3 result is a finite-time planar number, not a converged steady-state tip guarantee."
- *Never say:* "The integrator drives tip error to zero."

**Q: "11/11 PASS — isn't that just a finite-time simulation result?"**
- *Danger:* sounds like overclaiming
- *Strong answer:* "Exactly right — and I'd say it that way too. 11/11 is a finite-time planar simulation result, within a stated 18-second horizon, with no hardware, no 3D effects, no sensor dynamics. It demonstrates the controller logic is correct and the margins are adequate within the model."
- *Never say:* "11/11 proves the system works."

**Q: "Why is GM infinite? That seems suspicious."**
- *Danger:* sounds like an error or a claim too good to be true
- *Strong answer:* "It follows from structure. A PD controller adds a zero; the plant (pitch channel) has two integrators. The loop phase starts below −180°, the zero brings it back above, and it approaches −180° asymptotically — never crosses. No phase crossover → no finite gain margin. This holds for both loops. It is structural, not lucky."

---

## 4 · Fast Answers Under Pressure

| Question | Fast strong answer |
|---|---|
| What is it? | Cascade PD/PID controller for drone-arm fruit picking. Validates planar tip positioning within 2.4 cm under wind and uncertainty. |
| Why cascade? | Inner loop must look settled before outer loop leans on it. One feedback loop cannot independently control pitch and position simultaneously — underactuation forces hierarchy. |
| Why PID (not PD)? | PD cannot reject constant force disturbances (wind) to zero steady-state error. Adding ki_x was the single structural change that converted all 4 wind-scenario FAILs to PASSes. |
| Why 2.64× acceptable? | Outer PM = 64° directly shows inner loop appears transparent at outer frequencies. PM is the real criterion; 3× is a rule of thumb. 11/11 simulation confirms it. |
| What does 11/11 PASS mean? | Finite-time planar result: tip error stays within 2.4 cm, no surface crossing, Y within fruit radius — across all 11 scenarios. Does NOT mean 3D pick success or deployment readiness. |
| What does the simulation prove? | That the controller logic is correct within the planar model, the margins are adequate, and the gains survive all modeled disturbance types. |
| What does it NOT prove? | 3D behavior, hardware performance, motor dynamics (lag only analytical), sensor noise effects on real hardware, or real-time scheduling. |
| Why is motor lag a concern? | τ_m = 30 ms assumed. Adds ~37° phase loss at inner crossover. Drops inner PM from 81° → 46.7° analytically. If real τ_m > 30 ms, inner PM could fall below 45°. |
| Why not deployment-ready? | No hardware test. Motor lag uncharacterized. No inner integral (ki_θ = 0). No state estimator. No safety monitor. 3D not validated. |
| Biggest remaining limitation? | Motor lag is uncharacterized on real hardware. Also: outer integrator regulates COM, not tip — so under persistent wind, geometric tip shortfall grows even as COM converges. |

---

## 5 · High-Risk Confusions — Do Not Mix Up

| Wrong | Correct | Memory hook |
|---|---|---|
| Inner PM = 43.8° | Inner PM with lag = **46.7°** (crossover shifts; penalty is ~32.7°, not 37° at nominal ω) | 46.7° = just above floor. 43.8° was the naive subtraction estimate. |
| "The simulation includes motor lag" | Motor lag is **analytical extension only** — not in RK4 plant | "Lag lives in the Bode math, not the simulator." |
| 3.01× is the cascade metric | **2.64×** is primary (OL/OL); 3.01× is supplementary (CL/OL — non-standard) | "2.64× is the honest number." |
| Outer PM = 84° | Outer PM = **64°** (84° is simplified; assumes inner = unity gain) | "64° is the real full-cascade value." |
| Integrator drives tip error to zero | Integrator drives **COM error** to zero; tip has geometric residual | "Integrator doesn't know the arm exists." |
| 2.0 N wind proves 3D pick success | 2.0 N tests **planar rejection**; 3D pick limit is 1.57 N | "2.0 N = stress test; 1.57 N = pick gate." |
| Sc3 2.16 cm = steady-state tip | It is a **finite-time result at t = 18 s** | "18 s snapshot, not converged geometry." |
| 2.64× fails the 3× rule | 2.64× is **accepted on PM + simulation evidence** | "PM is the real criterion; 3× is the guideline." |
| PD rejects constant wind | **PD cannot reject constant disturbance to zero SSE**; integral is required | "D doesn't remember; I remembers." |
| Inner Kp_θ = 12.5 is always used | **Three gain tiers**: nominal (12.5), running (~18), optimized (higher) — FSM selects | "Mode A/B/C have different gains." |

---

## 6 · Safe vs Dangerous Wording

### ✅ Say This
- "Planar disturbance rejection result"
- "11/11 PASS in planar simulation, within stated scope"
- "Analytical motor-lag extension — not modeled in the RK4 simulator"
- "Finite-time result at t = 18 s, not converged steady-state"
- "2.64× is the primary cascade metric; we accept it on PM and simulation evidence"
- "Inner PM drops to 46.7° analytically — just above the 45° floor"
- "SIL-validated control study, not a deployment-ready system"
- "The outer integrator drives COM error to zero; tip has a geometric residual under wind"

### ❌ Never Say This
- "The simulation proves the pick works" (overclaims 3D)
- "The simulation includes motor lag" (it doesn't — only analytical)
- "43.8° inner PM" (old wrong estimate — replaced by 46.7°)
- "The outer loop phase margin is 84°" (simplified; real full-cascade is 64°)
- "3.01× cascade ratio proves we meet the 3× rule" (non-standard metric)
- "The integrator drives tip error to zero" (it drives COM error to zero)
- "11/11 proves deployment readiness" (it doesn't)
- "The pick is feasible at 2.0 N wind" (only planar control passes; 3D pick limit is 1.57 N)

---

## 7 · Memory Hooks

- **"Pitch to translate."** Drone tilts to move horizontally — underactuation is the whole challenge.
- **"81 → 46.7 → still above 45."** PM chain under motor lag.
- **"2.64× honest; 3.01× supplementary."** Always lead with 2.64×.
- **"Wind in, COM out, arm geometry left over."** Why tip error ≠ COM error under wind.
- **"PD forgets; PID remembers."** Why ki_x was the missing piece.
- **"1.57 N picks; 2.0 N tests."** Two different wind limits, two different purposes.
- **"11/11 is a planar snapshot, not a 3D promise."**
- **"Motor lag lives in math, not the simulator."**
- **"GM = ∞ by structure."** PD zero prevents phase crossover on integrator plant.
- **"FSM = gain scheduler."** Different gain tiers for different distance modes. Not a complexity violation.
- **"64° = 116 ms of delay tolerance."** Outer loop is very robust to sensor latency.
- **"Arm balance = first hardware prerequisite."** No ki_θ — arm must be statically balanced.

---

## 8 · Emergency Recovery Lines

> **If you don't know the exact number:**
> "The exact figure is in the report — what I can tell you is the order of magnitude and whether it's within spec."

> **If you get cornered on a scope issue:**
> "That is a valid concern — it's exactly one of the named production gaps in §7.3 of the report. We validated within planar SIL scope and named every boundary explicitly."

> **If you're challenged on a simplification:**
> "That simplification is intentional and bounded. The model assumes [X], which is valid for [Y]. The production version would need [Z] — and that's in the future-work section."

> **If pushed on the 2.64× cascade ratio:**
> "We accept 2.64× and justify it with direct evidence: outer PM = 64°. Phase margin is the real robustness measure; the 3× rule of thumb is a starting heuristic. All 11 scenarios pass."

> **If you forget a number under pressure:**
> "Let me be careful here — I want to give you the correct figure, not guess." *(Then reconstruct from what you know: inner crossover ≈ 25 rad/s, outer ≈ 9.6 rad/s, ratio ≈ 2.6.)*

> **If challenged on whether the result is real:**
> "It's a rigorous simulation-in-the-loop result. Not hardware. Every assumption is named, every margin is quantified, every production gap is documented. That's the honest framing."

---

## 9 · Visual Behavior Q&A — What You See in the Simulator and Why

> These are intuitive observation questions. An interviewer can point at the screen and ask any of these.
> Each answer is short, causal, and physically grounded.

---

**Q1: "Why does the drone tilt (pitch) as it moves toward the fruit?"**
> The drone is underactuated — there's no direct horizontal thruster. The only way to accelerate in X is to tilt: `x_ddot = g·θ`. So pitch *is* the horizontal control input. The outer loop commands a pitch reference (`θ_ref`) proportional to position error; the inner loop executes it.

---

**Q2: "Why does the arm tip lag behind the drone body during approach?"**
> The tip is at `x_tip = x + L·cos(θ)`. When the drone pitches forward to accelerate, cos(θ) decreases — pitch foreshortens the arm's X-reach. So even as the drone body moves forward, the tip temporarily retreats slightly until the drone levels off. It's geometry, not a control delay.

---

**Q3: "Why does the drone slow down as it gets close to the fruit?"**
> The FSM transitions: APPROACH_FAST → APPROACH_SLOW → TRANSITION_HOLD. Each transition reduces `kp_x` and `kd_x`. The gains are deliberately lower in precision phases to reduce overshoot near the fruit surface. The 8 cm threshold triggers the slowdown.

---

**Q4: "Why does the Y (lateral) path overshoot and then correct back?"**
> The drone starts at Y=0; the fruit is at Y=0.30 m. To move in Y, the drone must roll (`y_ddot = g·φ`). The outer PID commands a large roll angle for the 0.30 m initial error, the drone builds up lateral velocity, overshoots Y=0.30 m, then corrects. Classic underdamped second-order response. The PASS criterion checks only final Y error — not the transient path.

---

**Q5: "Why does the arm tip dip downward (Z) during approach in the side view?"**
> The tip's vertical position is `z_tip = −L·sin(θ)`. As the drone pitches forward (positive θ), the arm dips downward. This is the z_dip coupling. At θ = 0.08 rad: z_dip = 0.5 × 0.08 = 4 cm — exactly the fruit radius. This is why the operational wind limit is 1.57 N; above that, the tip misses the fruit vertically even if X is perfect.

---

**Q6: "In wind scenarios (Sc3/5), why does the drone maintain a permanent tilt even after settling?"**
> To balance a constant wind force `F_wind_x`, the drone must hold a steady-state pitch angle: `θ_ss = F_wind / (m·g)`. At 2 N wind: `θ_ss = 2 / (2.5 × 9.81) ≈ 0.082 rad`. The controller *intentionally* holds this tilt — it's the only way to counteract the wind with no horizontal thruster. The permanent tilt is the correct steady state.

---

**Q7: "Why does the tip error under wind not go all the way to zero, even after a long time?"**
> The outer integrator drives **COM position** to the reference, not the tip. Under wind, a steady-state pitch of 0.082 rad creates a geometric cos(θ) shortfall in arm reach. So even when `e_x_com → 0`, `e_x_tip` has a small residual from the pitch-induced foreshortening. The 2.16 cm final Sc3 result is this residual — it's finite-time, not a converged zero.

---

**Q8: "What happens during the Abort/Retreat scenario — why does the drone suddenly back up?"**
> If the tip overshoots and crosses the fruit surface (or Y error exceeds the retreat threshold in a precision phase), the FSM triggers ABORT_RETREAT. The controller sets `x_ref` 50 cm behind the fruit and uses high gains (kp=2.0, kd=2.0) for maximum authority emergency pullback. Once safely retreated and speed < 0.15 m/s, it re-enters APPROACH_FAST and tries again.

---

**Q9: "In Scenario 6 (torque disturbance), why does the drone pitch but then recover?"**
> The torque disturbance (`tau_d`) is added directly to `theta_ddot = (tau + tau_d) / I`. This forces an unwanted pitch, which shifts the tip in X. The inner PD loop responds by commanding counter-torque. With PID on the outer loop, the integrator also builds up to compensate the sustained position error. Once the torque burst ends, the stored integral pushes the drone back to reference.

---

**Q10: "Why does Scenario 9 (arm mass / payload) behave more sluggishly than the nominal?"**
> The arm mass increases effective inertia `I_eff`. With higher inertia, the same torque produces less angular acceleration (`theta_ddot = tau / I_eff`). The inner loop crossover frequency drops, so pitch responses are slower. The FSM Mode B gain set (`kp_θ × 1.45`) compensates by commanding more torque for the same error — restoring the inner loop's effective bandwidth.

---

**Q11: "In Scenario 10 (discrete-time), why is the path slightly jittery compared to the smooth nominal?"**
> In discrete mode, the controller only updates every `Ts = 20 ms` (ZOH), and measurements are quantized (1 mm resolution). Between updates the plant evolves continuously with a stale control signal — creating small steps in the command torque. The quantization adds ±0.5 mm noise to every measurement. These effects introduce small-amplitude oscillations, but they stay within the tip-error threshold.

---

**Q12: "Why does the drone body reach X=fruit position before the tip does?"**
> The X reference for the drone COM is `x_ref_hold = x_fruit − L − d_safe`. The arm extends L=0.5 m in front; d_safe = 2 cm safety gap. So the drone body stops ~52 cm before the fruit — the tip then lands 2 cm from the surface. You're watching the drone body stop at its reference, not the fruit position.

---

**Q13: "Why does the side view show the drone body staying at constant height (Z=0) even during approach?"**
> Altitude (Z) is controlled by a separate thrust loop (net thrust = mg) not shown in the plots. The model assumes perfect altitude hold — any tilt-induced vertical force is compensated instantly by throttle. In the side view, the drone always stays at the hover Z level; only the arm tip dips (z_tip = −L·sin(θ)) due to pitch.

---

**Q14: "Why do the gains change between FSM states — can't one gain set handle everything?"**
> One gain set is a fundamental tradeoff: high gains give fast approach but overshoot near the fruit; low gains give safe final positioning but crawl during approach. The FSM gain-schedules by state: aggressive during APPROACH_FAST (large position error, speed priority), gentle during HOLD_NEAR_FRUIT (small error, precision priority). Scenario 1 (Baseline, no FSM) shows what happens with fixed gains — 4 FAILs on wind scenarios.

---

**Q15: "In Sc5 (combined X+Y wind), why does the drone struggle more than Sc3 (X only)?"**
> X wind requires pitch; Y wind requires roll. Both are needed simultaneously. The two channels share the same inner loop bandwidth budget, and cross-coupling effects (pitch slightly affects Y dynamics) add a small perturbation. The integrators in both channels must fight their respective winds independently. The extra Y axis error adds 0.30 m of initial offset on top of X rejection, making the total transient larger.

---

**Q16: "Why does the Y FSM use only 2 states (ALIGN/HOLD) while the X FSM has 5?"**
> X control is mission-critical — the tip must stop exactly at the fruit surface without crossing. That needs staged deceleration (FAST → SLOW → HOLD) plus an abort path. Y only needs to align the drone laterally within the fruit radius (4 cm) — a simple attract-and-hold. Two states (align aggressively, then hold gently) are sufficient. The asymmetry reflects engineering priorities, not arbitrary design.

---

**Q17: "After ABORT_RETREAT, why does the drone re-approach more carefully the second time?"**
> It doesn't — it re-enters APPROACH_FAST at the same gains. The re-approach is identical in logic. What changes is the starting condition: the drone re-approaches from 50 cm out, giving the FSM a full FAST → SLOW → HOLD deceleration sequence from a safe distance. The purpose of retreating 50 cm (not 30 cm) is specifically to guarantee this full deceleration run before the next hold attempt.

---

---

## 10 · Per-Scenario Visual Q&A

> 3–5 questions for each of the 11 scenarios. Focus: what you can SEE and WHY it happens physically.

---

### Sc1 — Baseline (No FSM, No Disturbances)
*Fixed gains throughout, no FSM, no wind, ki_x = 0.*

**Q: Why is there no background color-banding like in other scenarios?**
> The FSM is OFF (`use_fsm=False`). Gain-state colors only appear when the FSM is active. Sc1 runs a single fixed gain set from start to finish.

**Q: Why does the drone approach at constant speed instead of slowing down near the fruit?**
> Without FSM gain scheduling there's no deceleration phase. The same high-authority approach gains (kp_x, kd_x) are used the entire run. No threshold at 30 cm or 8 cm triggers a gain reduction.

**Q: Why does Sc1 still PASS even without PID or FSM?**
> No sustained disturbance means no constant force pushing the drone off reference. PD is enough to reject a step initial error. The steady-state position error converges close enough to pass the 2.4 cm threshold when there's nothing continuously forcing the system.

**Q: Compared to Sc2, what is visually different about how the tip arrives near the fruit?**
> Sc1 arrives faster but with more overshoot — it may briefly dip closer to the fruit surface before settling. Sc2 decelerates through APPROACH_SLOW and TRANSITION_HOLD, arriving more precisely with less residual oscillation.

---

### Sc2 — FSM Nominal (5-State, No Disturbances)
*Clean baseline: FSM active, full PID, no external forcing.*

**Q: Why do you see color-band transitions in the background?**
> Each color corresponds to one FSM state: APPROACH_FAST → APPROACH_SLOW → TRANSITION_HOLD → HOLD_NEAR_FRUIT. As the tip-to-fruit distance crosses 30 cm and 8 cm thresholds, the FSM switches state and the background color changes.

**Q: Why does the drone visibly slow its forward motion before reaching the fruit?**
> At 30 cm from the fruit, APPROACH_SLOW engages with lower kp_x (0.462 vs 0.886). At 8 cm, TRANSITION_HOLD drops it further (0.358). Less proportional gain = smaller commanded pitch = less horizontal acceleration = slower approach. Deliberate staged deceleration.

**Q: Why is the Y path almost perfectly smooth in this scenario?**
> No Y disturbance. The Y-FSM runs a clean PID correction from Y=0 to Y=0.30 m — one overshoot, one correction, then Y_HOLD. No wind perturbs the Y channel after alignment.

**Q: Why does the tip arrive very close to zero error — nearly touching the threshold line?**
> Full PID with ki_x active in HOLD phase: the integrator accumulates the small residual error and drives COM position to exactly x_ref_hold. No sustained forcing means the final error is the integration residual, which is very small.

---

### Sc3 — FSM + Wind X (2.0 N, t = 6–9 s)
*X-axis wind pulse. Hardest single-axis X test.*

**Q: At t = 6 s, why does the drone suddenly tilt more steeply?**
> The 2.0 N wind force pushes the drone in +X. To maintain its reference position, the controller must command a larger counter-pitch (lean into the wind). The pitch reference θ_ref jumps to compensate, creating a visible increase in tilt angle at exactly t = 6 s.

**Q: During t = 6–9 s, why does the tip error grow before the integrator pulls it back?**
> The proportional term alone can't fully cancel a constant force — it can only respond to position error already present. The integrator (`e_x_int`) needs time to accumulate: it takes several seconds for ki_x × ∫e dt to grow large enough to cancel the 2 N offset. The tip error peaks, then falls as the integral builds.

**Q: At t = 9 s when wind stops, why does the drone briefly overshoot in the opposite direction?**
> When the 2 N force disappears, the integrator has built up a large stored value to oppose it. That integral now pushes the drone too far in the correction direction for a moment — classic integrator windup effect. The controller then damps it back to reference.

**Q: Why does the drone maintain a small permanent tilt even after wind ends?**
> It doesn't — after wind ends, the integrator discharges (since e_x_int was built for the wind), and the drone returns to near-zero pitch. The small residual tilt you might see is the PD term reacting to residual velocity, not a permanent offset.

**Q: Why does this scenario PASS despite the visible tip-error spike?**
> The spike stays below 2.4 cm because ki_x = 0.163 in HOLD state is strong enough to suppress the 2 N disturbance before the error crosses the threshold. The PASS criterion is the final tip error at t = 18 s, not the peak during the pulse.

---

### Sc4 — FSM + Wind Y (2.0 N, t = 6–9 s)
*Y-axis wind only. Tests lateral alignment robustness.*

**Q: Why does the X path look nearly unaffected while the Y path gets visibly kicked?**
> Wind Y adds `F_wind_y / m` to y_ddot but zero to x_ddot. The two axes (pitch/X and roll/Y) are decoupled in the linearized model. X approach continues normally while Y fights its own disturbance.

**Q: At t = 6 s, why does the drone visibly roll sideways?**
> The lateral wind pushes the drone off its Y reference (Y=0.30 m). The Y outer loop commands a larger roll angle (φ_ref) to fight back: `y_ddot = g·φ`. The increased φ is the visible sideways tilt in the top view.

**Q: Why does the Y-FSM possibly switch back from Y_HOLD to Y_ALIGN during the wind pulse?**
> Y_HOLD exits when `|e_y| > 1.3 × r_fruit_y = 1.3 × 4 cm = 5.2 cm`. A 2 N lateral gust can push the drone more than 5 cm off center in a few seconds, triggering the Y_HOLD → Y_ALIGN re-engagement. The Y FSM then ramps up its aggressive gains to fight back.

**Q: Why might an X-FSM abort trigger fire even though the wind is only in Y?**
> If in precision phase and Y error exceeds `y_retreat_threshold × 1.5`, the Y-FSM sends a `trigger_retreat` signal to the X-FSM. The X-FSM then retreats to 50 cm back, even though X position is fine. Y misalignment is considered a safety risk during precision hold.

---

### Sc5 — FSM + Wind XY (1.5 N each, t = 6–9 s)
*Simultaneous X and Y wind. Note: 1.5 N each, NOT 2.0 N.*

**Q: Why is the wind force 1.5 N here but 2.0 N in Sc3/Sc4 separately?**
> Combined X+Y loading stresses both integrators simultaneously. 1.5 N in each axis still represents a realistic combined gust while keeping the total disturbance power in a testable range. It's a design choice — the worst-case single-axis test uses 2.0 N; the combined test uses 1.5 N each.

**Q: Why do you see BOTH increased tilt AND sideways roll at t = 6 s?**
> X wind → pitch response (drone leans into X wind). Y wind → roll response (drone leans into Y wind). Both happen independently and simultaneously because the two control channels are decoupled.

**Q: Why is the tip error during Sc5 larger than either Sc3 or Sc4 alone?**
> Both integrators must accumulate simultaneously under their respective winds. The X and Y transient errors don't cancel — they add. The path overshoot looks larger because you're seeing both X and Y error components at once.

**Q: After t = 9 s (wind ends), why does the drone oscillate more before settling than in Sc3?**
> Two integrators both discharge simultaneously — the X integral overshoot in +X and Y integral overshoot in +Y occur together. The combined correction produces a visible two-axis wobble before both damp out.

---

### Sc6 — FSM + Torque Disturbance (0.30 N·m, t = 6–9 s)
*A torque applied directly to the pitch channel — not a force on the drone body.*

**Q: Why does the drone pitch unexpectedly at t = 6 s even though it hasn't moved in X?**
> The torque disturbance (`tau_d = 0.30 N·m`) adds directly to `theta_ddot = (tau + tau_d) / I`. It forces the pitch angle to deviate from the inner loop's commanded θ_ref — independently of the drone's X position. The pitch changes before the X position responds.

**Q: Why does an X-position error appear shortly after the pitch disturbance starts?**
> `x_ddot = g·θ`. If pitch is forced off reference, horizontal acceleration changes — so X position drifts. The pitch disturbance couples into the X channel through gravity. First you see pitch go wrong, then X position drifts a moment later.

**Q: Why can the inner PD loop reject this disturbance but not perfectly?**
> The inner loop applies counter-torque `tau = kp_θ·(θ_ref - θ) + kd_θ·(-θ_dot)`. But `tau_d` is unknown — the controller doesn't observe it directly. The PD term only reacts to the resulting angle error, so there's always a lag: angle moves first, correction follows. There's no inner integral to null it to zero in steady state.

**Q: At t = 9 s when torque ends, why does the drone rapidly return to reference?**
> The accumulated outer-loop integrator (ki_x × ∫e_x dt) was fighting the position drift during t = 6–9 s. When the torque disappears, the inner loop immediately corrects angle, and the accumulated outer integral quickly drives position back — often with a small overshoot.

---

### Sc7 — FSM + Noise + Saturation (sensor noise, no extra disturbance)
*noise_x_std = 3 mm, noise_theta_std = 2 mrad — persistent throughout.*

**Q: Why does the tip path look slightly "fuzzy" throughout the entire run?**
> Every measurement is corrupted by Gaussian noise (±3 mm in X, ±2 mrad in θ). The controller reacts to this noise every step — commanding small oscillating corrections. At the visualizer frame rate these appear as a slightly blurry or trembling path rather than a clean line.

**Q: Why don't the oscillations grow unstable even though noise is injected every timestep?**
> The kd terms amplify high-frequency components (derivative of noisy signal = amplified noise). But the kd values were chosen with noise sensitivity in mind, and the actuator saturation clamps command spikes. The saturation acts as a natural limiter on noise-driven torque spikes.

**Q: Why is there no sharp disturbance event at a specific time — it looks noisy from the start?**
> Noise is not a pulse — it's present on every measurement from t = 0. `noise_x_std` and `noise_theta_std` are applied to every RK4 measurement step, not just during a window. This is persistent sensor realism, not a shock.

**Q: What does the "Sat" part of this scenario test?**
> When noise creates a large measurement spike, the commanded torque `tau` can momentarily exceed the actuator limit `tau_max`. The scenario verifies that saturation clipping doesn't destabilize the loop — the controller recovers cleanly after each clipped spike.

---

### Sc8 — Mode A: Misalignment (δr = +10 mm)
*The physical arm is 1 cm longer than the controller believes.*

**Q: Why does the drone body stop at the expected position but the tip ends up slightly different from Sc2?**
> The controller uses nominal L = 0.50 m to compute `x_ref_hold = x_fruit - L_nom - d_safe = 0.48 m`. But the actual arm is L_actual = 0.51 m. So the tip lands at `0.48 + 0.51·cos(θ) ≈ 0.99 m` — 1 cm closer to the fruit than the controller intended. The drone body stopped correctly; the tip is offset by the misalignment.

**Q: Why doesn't the controller detect and correct the misalignment?**
> The controller only measures drone COM position (x) and pitch angle (θ). It computes tip position as `x + L_nom·cos(θ)`, not the true tip. The 1 cm arm extension is invisible to it. This is a model-plant mismatch — a calibration error in the physical arm length.

**Q: Does this scenario PASS or FAIL, and why?**
> It PASSes — the 10 mm misalignment shifts the tip 10 mm closer to the fruit. The safety gap d_safe = 20 mm shrinks to 10 mm effective, but the tip still doesn't cross the fruit surface. If δr were larger (≥ 20 mm), the tip would penetrate and trigger a FAIL on the no-crossing criterion.

**Q: What does this tell you about the importance of arm calibration in hardware?**
> A 1 cm arm-length error is within the design's tolerance, but it uses up half the safety margin. In production, arm length must be characterized to better than ±10 mm, or the controller must include a tip-position feedback loop rather than relying on dead-reckoning geometry.

---

### Sc9 — Mode B: Arm Mass (m_arm = 0.30 kg, m_payload = 0.15 kg)
*Effective inertia increases: I_eff = I + m_arm·r_arm² + m_payload·r_tip² ≈ 0.125 + 0.019 + 0.038 = 0.181 kg·m²*

**Q: Why does the drone pitch more sluggishly in Sc9 than in Sc2?**
> `theta_ddot = tau / I_eff`. With I_eff ≈ 0.181 vs nominal 0.125, the same commanded torque produces ~31% less angular acceleration. The inner loop is slower to achieve its θ_ref, so the X approach also slows.

**Q: Why don't the gains need to be manually re-tuned for this scenario?**
> The FSM Mode B gain set (`kp_θ × 1.45` scaling) was designed for this case. When I_eff increases, the inner closed-loop bandwidth drops. The Mode B gain set increases kp_θ to partially restore the crossover frequency. The FSM detects payload mode (via a flag or the gain set selection) and switches automatically.

**Q: Why might you see slightly more pitch oscillation during the approach phase compared to Sc2?**
> Higher inertia means the inner loop's effective damping ratio changes. The pole locations shift — the overdamped response (poles at −5 and −20) gets modified by I_eff, and the increased kp_θ moves the poles. The transient may show a brief underdamped oscillation before the new poles damp out.

**Q: Why is the final tip error still within spec despite the inertia increase?**
> The outer PID integrator doesn't care about inertia — it accumulates COM position error until it's zero. Inner loop sluggishness slows the transient but doesn't change where the system settles. Steady-state position is set by the reference and the integrator, not the inertia.

---

### Sc10 — Discrete-Time (Ts = 20 ms, 1-step delay, quantization)
*ZOH controller: updates every 20 ms. 1 step (20 ms) measurement delay. 1 mm position quantization.*

**Q: Why does the path have a slightly "stepped" character rather than a smooth curve?**
> The controller torque command only updates every 20 ms (ZOH — zero-order hold). Between updates, the plant evolves continuously with a constant stale torque. This creates small straight-line segments in the state trajectory, visible as steps in the plotted path.

**Q: What is the 1-step delay doing, and can you see its effect?**
> Each control update uses measurements from 20 ms ago (`delay_steps = 1`). This adds an effective 20 ms dead time to the loop. Combined with the 20 ms sampling period, the total delay is ~40 ms — equivalent to a phase loss of ω × 0.04 rad = ~1° at outer crossover. Small effect, but visible as slightly more sluggish disturbance rejection.

**Q: Why does quantization (1 mm resolution) cause the path to look slightly grainy near HOLD?**
> In HOLD state the tip error is < 2.4 cm. A 1 mm quantization step is ~4% of that range. Each position reading rounds to the nearest mm — the PD derivative term sees a "staircase" signal rather than a smooth one, creating small chatter in the commanded torque.

**Q: Why doesn't the 20 ms sample period destabilize the loop?**
> The outer crossover is ~9.6 rad/s → period ~654 ms. The sample period (20 ms) is ~33× faster than the control bandwidth. Nyquist requires at least 2× — 33× is very safe. The phase penalty at 9.6 rad/s is only `9.6 × 0.02 rad = 0.192 rad ≈ 11°` — small relative to the 64° PM.

---

### Sc11 — Discrete + Wind XY (2.0 N each, t = 6–9 s)
*Hardest scenario: full wind in both axes on top of discrete-time effects.*

**Q: Why is Sc11 considered the hardest scenario of all 11?**
> It stacks every implementation stress simultaneously: ZOH sampling, 1-step delay, 1 mm quantization, AND full 2.0 N wind in both X and Y. Every mechanism that degrades margins is active at once. If the design holds here, it's robust to real-world digital implementation under worst-case wind.

**Q: Why does the tip-error spike look larger at t = 6 s in Sc11 than in Sc3?**
> In Sc3 (continuous, wind X only), the controller reacts smoothly and the integrator starts accumulating immediately. In Sc11, the ZOH controller only updates every 20 ms, so the first correction is delayed by up to 40 ms (sample + delay). The wind acts for one full sample period with no correction — producing a larger initial spike before the integrator catches up.

**Q: Why does the drone manage to PASS Sc11 despite combining all worst-case effects?**
> Each individual margin was designed with headroom: PM = 64° outer (above 45° floor), discrete penalty only ~11°, motor lag handled analytically. The margins are not additive — the 64° PM absorbs both the 11° discretization penalty and leaves plenty of headroom for the wind transient. The integrators still drive COM error to near-zero within the 18 s window.

**Q: After t = 9 s when wind ends in Sc11, does the settling look different from Sc5?**
> Yes — the settling is slightly more oscillatory because the stale ZOH control commands create a coarser deceleration when the integrators discharge. In Sc5 the continuous controller discharges smoothly; in Sc11 the 20 ms steps make the discharge look like a brief stepped oscillation before final convergence.

**Q: What would happen if Ts were increased to 50 ms in Sc11?**
> The discrete phase penalty scales as ω × Ts. At 50 ms: penalty = 9.6 × 0.05 ≈ 27.5° at outer crossover. Inner crossover: 25.31 × 0.05 ≈ 73° — the inner loop would lose most of its phase margin. Combined with the 2 N wind, the design would likely FAIL, possibly go unstable in the inner loop first.

---

*Document suite: `INTERVIEW_CHEAT_SHEET.md` (this) · `INTERVIEW_STUDY_GUIDE.md` · `TEVEL_PROJECT_DEEP_UNDERSTANDING_GUIDE.md` · `FULL_DESIGN_REPORT.md`*


---

## Section 11 · Design Choice Q&A — Configuration & Frequency Analysis

---

### Q: Why is X-config used instead of + config? What changes dynamically?

**Short answer:**
> "X config is the industry standard — fault-tolerant, better FOV, symmetric inertia. The 30% torque penalty is absorbed by scaling gains by √2."

**Key differences:**

| Property | + config | X config |
|---|---|---|
| Pitch/roll mixing | Decoupled (2 motors each) | All 4 motors contribute |
| Effective torque arm | Full L | 0.707 × L |
| Fault tolerance | Lose 1 motor = lose 1 axis | Lose 1 motor = degraded but alive |
| Forward FOV | Arm blocks camera | Clear — no arm ahead |
| Ixx vs Iyy | May differ | Equal (symmetric) → same gains for x and y |
| Motor load sharing | 2 motors per maneuver | 4 motors per maneuver → less heat, longer life |

**Effect on our controller:**
- Inner plant `P_i(s) = 1/(I·s²)` is unchanged — but effective torque gain drops by √2 in X config
- To keep same PM=81° and bandwidth: `kp_theta` and `kd_theta` must increase by ~√2 (~41%)
- `x_ddot ≈ g·θ` linearization stays valid for both configs (small-angle, config-independent)
- Our model already assumes `Ixx = Iyy` → consistent with X config

**Memory hook:** *"X = cross-coupled but cross-survivable."*

---

### Q: Which FSM state is most at risk of instability or failure?

**Three candidates — each dangerous for a different reason:**

| State | Risk | Why |
|---|---|---|
| **APPROACH_FAST** | Wind overshoot | Largest gains (kp_x=0.886) → highest bandwidth → most sensitive to gusts |
| **FSM switching moment** | Gain discontinuity | Gains drop suddenly at state transition → brief transient spike — nonlinear, Bode can't capture |
| **HOLD_NEAR_FRUIT** | Wind accumulation + precision | Original 4 failure scenarios; lowest gains; integrator wind-up risk |

**Frequency domain evidence:**
- APPROACH_FAST: PM=64.6°, ωc=8.56 rad/s
- HOLD: PM=72.1°, ωc=7.58 rad/s (higher PM = more robust)
- Both: GM=∞ (PD zero structure)
- Inner loop: PM=81° — **identical across ALL states** (gains never change)

**Memory hook:** *"Fast approach, fast to overshoot. HOLD was the original crime scene."*

---

### Q: Is the Bode analysis valid for all 11 scenarios?

**Short answer:** Partially.

- **Inner loop**: YES — gains fixed, PM=81°/GM=∞ applies to every scenario
- **Outer loop**: Only for the state being analyzed (HOLD or APPROACH_FAST — different gain sets)
- **FSM transitions**: NO — gain switching is a nonlinear event; Bode plots are linear tools

**Safe wording:**
> "The Bode analysis was done for the HOLD state — most critical for precision. Inner loop margins are identical across all scenarios. Outer loop margins vary per FSM state but all were verified stable through 11-scenario simulation."

---

## Section 12 - What You Actually See in the Plots: Path-Grounded Q&A

Every question below is anchored to something visually observable in the simulation plots.
Numbers are from the actual SimResult fields. Use these when an interviewer asks "walk me through what you see."

---

### Sc1 - Baseline No-FSM

Q: In the X-body plot, why is there no slope change - the curve rises then flattens with no kinks?
> Because there is no FSM. The reference is a single fixed value x_ref = 0.48 m from the start. The outer PD just drives straight to it. No intermediate references -> no slope breaks. Compare this to Sc2 where you can count 3 distinct kinks.

Q: In the FSM state plot, both green (X) and pink (Y) lines sit flat at the bottom for the whole run. What does that mean?
> APPROACH_FAST is the lowest state (value = 0). Both FSMs stay in APPROACH_FAST forever - the machine never transitions because there is no FSM logic to evaluate. This confirms the "No FSM" label.

Q: In the top view, the body path and tip path look like two separate diagonal tracks. Why are they parallel and offset?
> The arm is rigid, length L = 0.5 m along the X-world axis. At steady state theta ~0, so x_tip ~= x_body + 0.5. The tip track is a horizontal copy of the body track, shifted ~0.5 m to the right. Both converge to the same Y because the arm has no Y component.

Q: The final tip error is 2.00 cm and peak is 2.07 cm - just 0.33 cm under the 2.4 cm threshold. Why is the margin so small?
> Without FSM deceleration, the drone drives full approach gain all the way to HOLD. This creates more overshoot in x and less precise settling than Sc2. The 2.00 cm result just passes - a slightly wrong gain or larger initial error would push it over. The FSM in Sc2 exists precisely to improve this margin.

Q: Theta oscillates +/-10 degrees at the start then damps out cleanly. What causes that specific shape?
> The outer loop commands theta_ref proportional to x-error. At t = 0 the drone is far -> large theta_ref. As it accelerates and overshoots, theta_ref flips sign. The inner PD damps it. The decaying sinusoid is the impulse response of the inner closed-loop poles.

---

### Sc2 - FSM Nominal

Q: The x_body plot shows 3 visible kinks (slope changes). What causes each one?
> Each kink is a FSM transition changing the active x_ref:
> 1. t ~= 1 s: APPROACH_FAST -> APPROACH_SLOW - x_ref steps closer, deceleration kink.
> 2. t ~= 2 s: APPROACH_SLOW -> TRANSITION_HOLD - another step closer.
> 3. t ~= 4 s: TRANSITION_HOLD -> HOLD_NEAR_FRUIT - final fine-positioning reference.

Q: The green FSM line steps through 4 levels: bottom -> 2nd -> 3rd -> top. What are these states?
> APPROACH_FAST (0) -> APPROACH_SLOW (1) -> TRANSITION_HOLD (2) -> HOLD_NEAR_FRUIT (3). All 4 FSM states execute in the nominal scenario.

Q: Y still overshoots to 0.40 m (fruit is at 0.30 m) even in the FSM scenario. Why?
> The Y channel has no multi-stage deceleration during the early approach - only a final hold state. The overshoot is a natural second-order response of the Y PD controller. The FSM mainly manages X deceleration and safety.

Q: The tip error plot shows a large initial spike (~47 cm) then clean monotonic decay to 2.02 cm. What is the spike?
> At t = 0 the drone is at x = 0, y = 0. The tip is 0.5 m behind the body -> x_tip ~= -0.5 m. The large initial distance from the fruit creates the spike. It decays as the arm approaches the fruit.

---

### Sc3 - FSM + Wind X (2.0 N, t = 6-9 s)

Q: The x_body plot shows the body rising to 0.44 m, then dropping sharply to near 0 at t ~= 6 s. What is happening?
> This is ABORT_RETREAT. The 2.0 N wind pushes the drone back from HOLD_NEAR_FRUIT. The X FSM detects position error exceeding the retreat threshold and transitions to ABORT_RETREAT, setting x_ref = 0 (safe retreat position). The controller actively drives the drone back to x ~= 0.

Q: The x_ref (white dotted line) also drops to near 0 at t = 6 s. What does that mean?
> x_ref reflects the FSM's current reference. When the FSM enters ABORT_RETREAT it sets x_ref to the retreat position. The controller is not fighting to hold 0.44 m - it is actively retreating.

Q: In the top view, the body path traces a rectangular shape. Describe it and explain why.
> The body approaches diagonally from (0, 0) to (0.44, 0.30). Then wind triggers ABORT_RETREAT: the body moves LEFT (-X) while Y stays at 0.30 m (Y controller keeps Y stable). This creates a horizontal leftward track at y = 0.30. After wind the body moves RIGHT again along the same y = 0.30 line. Result: three sides of a rectangle.

Q: The tip error spikes to ~45 cm during the wind window. Why so large?
> During ABORT_RETREAT the drone retreats from x = 0.44 m back toward x = 0. The fruit is still at x = 1.0 m. The tip drops from x ~= 0.94 m to x ~= 0.5 m. |e_tip| ~= |1.0 - 0.5| = 0.5 m = 50 cm. The spike is purely geometric - the drone is far from the fruit during retreat.

Q: After wind ends at t = 9 s, which FSM path does the re-approach take?
> The FSM resets to APPROACH_FAST and goes through the full sequence again: APPROACH_FAST -> APPROACH_SLOW -> TRANSITION_HOLD -> HOLD_NEAR_FRUIT. The green FSM line steps back through the same 4 levels after t ~= 10 s.

Q: The Y body path is completely unaffected during the X wind. Explain why.
> The 2.0 N force acts along X-world. F_x creates x_ddot = g*theta (pitch). Pitch has no first-order coupling into Y. The Y PD controller sees no Y disturbance - Y stays at 0.30 m throughout.

---

### Sc4 - FSM + Wind Y (2.0 N, t = 6-9 s)

Q: The x_body plot is flat and clean throughout. Why is X completely unaffected by the Y wind?
> Y wind creates roll (phi) not pitch (theta). x_ddot = g*theta - only pitch drives X. Roll is decoupled from X. The X controller sees no error and holds x = 0.44 m cleanly.

Q: In the angles plot, phi (blue dashed) shows large +/-10 deg oscillation during t = 6-9 s while theta (red) is nearly flat. What does this pattern confirm?
> It confirms Y-wind -> roll coupling. Y wind forces the drone laterally; the roll controller fights it. Theta (pitch) stays near zero because X is holding fine. This is the opposite of Sc3 where theta oscillated and phi was quiet.

Q: In the top view, the body path shows a vertical excursion at x ~= 0.44 m. Why vertical?
> X stays locked at 0.44 m by the X controller. Wind disturbs only Y. The body moves up/down in Y while x is constant -> vertical line in top view. Geometrically different from Sc3 where the body moved horizontally (X-only retreat).

Q: The tip error during the wind window stays surprisingly low. Why doesn't Y wind spike the X tip error?
> e_tip = x_fruit - x_tip. Y wind doesn't disturb X -> x_tip stays at ~0.94 m -> tip error stays near 2 cm. The Y disturbance affects e_y_tip (lateral tip error), not e_tip (X direction). These are separate metrics.

---

### Sc5 - FSM + Wind XY (1.5 N each, t = 6-9 s)

Q: In the top view, the body path traces a complex looping shape. Why a loop rather than the clean rectangle of Sc3?
> In Sc3 only X retreated while Y was stable -> rectangular path. In Sc5 BOTH X retreats (ABORT_RETREAT) AND Y is disturbed by 1.5 N simultaneously. As the body retreats in -X, the Y wind also pushes it in +/-Y. The diagonal retreat + Y oscillation creates a curved, looping path.

Q: Both theta AND phi oscillate simultaneously during t = 6-10 s. How is this different from Sc3 and Sc4?
> Sc3: only theta oscillates (X wind -> pitch). Sc4: only phi oscillates (Y wind -> roll). Sc5: BOTH oscillate simultaneously because both X and Y wind act at the same time.

Q: The Y plot shows multiple peaks after t = 6 s. Why so many Y oscillations?
> The Y disturbance (1.5 N) and the X ABORT_RETREAT interact. Y FSM resets its state during the disturbance. The Y integrator must discharge multiple times as FSM resets. Each reset re-initializes Y control -> multiple partial overshoots.

---

### Sc6 - FSM + Torque (0.30 N*m, t = 6-9 s)

Q: In the top view, Sc6 shows the same rectangular retreat pattern as Sc3. But Sc6 uses torque not force. How does torque cause the same rectangular path?
> Torque acts on theta_ddot directly -> pitch angle deviates from theta_ref -> via x_ddot = g*theta, a position error grows -> X FSM detects error exceeding abort threshold -> ABORT_RETREAT fires -> body retreats to x ~= 0. The causal chain is longer but the end behavior is the same. Y is unaffected because the torque acts in the pitch plane only.

Q: The theta oscillation in Sc6 vs Sc3 during the disturbance window - what is different?
> In Sc3 (force disturbance), theta responds to position error accumulating over time - the oscillation builds gradually. In Sc6 (torque disturbance), theta is forced directly - angle moves first, immediately, before position drifts. The theta oscillation in Sc6 starts sharper and earlier relative to the position error than in Sc3.

Q: The tip error peak in Sc6 (42.84 cm) is slightly lower than Sc3 (44.88 cm). Why?
> Torque takes longer to create a large enough position error to trigger ABORT_RETREAT (torque -> theta -> x, two integrations). Force acts on x more directly (one integration to position). Sc6 has a slightly delayed trigger -> the body has drifted less before retreating -> marginally shorter retreat distance -> slightly smaller peak.

---

### Sc7 - FSM + Noise + Saturation

Q: Sc7 looks visually identical to Sc2 in all 6 plots. If there is sensor noise, why can't you see it?
> Noise is 3 mm (position) and 2 mrad (angle). The X plot range is 0-1.0 m (1000 mm). The noise is 0.3% of the plot range - invisible at this scale. To see it, zoom into a 100 ms window of the HOLD phase and look at residual angle oscillation at the 0.01 degree level.

Q: The tip error final (2.00 cm) and peak (2.22 cm) are nearly identical to Sc2. What does this confirm?
> The design has enough robustness (81 deg nominal PM) that 3 mm position noise and occasional torque clipping don't move the performance metrics. The design is not noise-sensitive at realistic sensor noise levels.

---

### Sc8 - Mode A: Misalignment (delta_r = +10 mm)

Q: In the X path plot, x_body settles at the same ~0.44 m as Sc2 but x_tip (yellow dashed) sits slightly higher. How much higher, and why?
> x_tip = x_body + L_actual * cos(theta). With L_actual = 0.51 m at theta ~= 0: x_tip ~= 0.44 + 0.51 = 0.95 m instead of 0.94 m. The tip is ~1 cm closer to the fruit because the arm is 1 cm longer. The body path is identical - the controller stopped where it always does.

Q: The final tip error is 1.02 cm vs 2.02 cm in Sc2. The arm is longer - why does a longer arm REDUCE the tip error?
> Controller commands x_ref_hold = x_fruit - L_nom - d_safe = 1.0 - 0.50 - 0.02 = 0.48 m. Body stops at 0.48 m. With longer arm (0.51 m), tip reaches 0.48 + 0.51 = 0.99 m. Fruit is at 1.0 m. Error = 1.0 - 0.99 = 0.01 m = 1 cm. A longer arm overshoots the intended safety gap and gets the tip closer to the fruit.

Q: The misalignment PASSES with wide margin (1.02 cm << 2.4 cm). Does this mean misalignment is always safe?
> Not unconditionally. delta_r = +10 mm makes the tip 10 mm closer - using up half the 20 mm safety margin. If delta_r were +25 mm, the tip would land at 0.48 + 0.525 = 1.005 m, penetrating the fruit. The test passes for this specific 10 mm case but tolerance is bounded: <= 20 mm is the hard limit.

---

### Sc9 - Mode B: Arm Mass

Q: In the X path plot, the x_body rise looks more gradual (shallower slope in early approach) compared to Sc2. Why?
> Higher I_eff (0.181 vs 0.125 kg*m^2) means theta_ddot = tau / I_eff is smaller for the same torque. The drone pitches more slowly. Less pitch -> less x acceleration. The approach takes longer. The rise slope is noticeably shallower during APPROACH_FAST than in Sc2.

Q: The theta oscillation in Sc9 shows more visible cycles before settling compared to Sc2. What changed?
> With I_eff = 0.181, the effective pole locations shift - natural frequency decreases and damping ratio changes. The inner loop is still stable but the decay takes more oscillation cycles. The Mode B gain set partially compensates by scaling kp_theta up, but some extra oscillation remains.

Q: HOLD_NEAR_FRUIT is reached slightly later in Sc9 than Sc2. How does this show in the FSM plot?
> The green FSM line steps through the same 4 levels but the final HOLD_NEAR_FRUIT step occurs at t ~= 5 s instead of t ~= 4 s. The slower X approach takes ~1 s longer to satisfy each FSM transition condition.

---

### Sc10 - Discrete-Time (Ts = 20 ms)

Q: Sc10 looks visually identical to Sc2. If there is 20 ms sampling and a 1-step delay, why is nothing visible?
> Outer loop crossover ~9.6 rad/s -> control period ~654 ms. The 20 ms sample period is 33x faster than the control bandwidth. Each ZOH step is so small relative to the system dynamics that the staircase effect is sub-pixel in these plots. Zoom into a 100 ms window - the staircase would appear then.

Q: The tip error final is 2.04 cm vs 2.02 cm in Sc2. Why is the discrete version slightly worse?
> The 1-step delay (20 ms) adds effective dead time. At outer crossover (9.6 rad/s), this is 9.6 * 0.02 ~= 0.19 rad ~= 11 deg of phase loss. The outer loop's effective PM drops from 64 deg to ~53 deg. The loop is slightly less tight -> marginally more residual error at HOLD. The 0.02 cm difference confirms the discretization is well within stability margins.

---

### Sc11 - Discrete + Wind XY (2.0 N each, t = 6-9 s)

Q: The angles plot shows theta reaching +/-15 degrees - the LARGEST angles in all 11 scenarios. Why?
> Sc11 stacks two sources: (1) ABORT_RETREAT in X causes large theta oscillation (as in Sc3). (2) The 2.0 N Y wind forces large phi oscillation simultaneously. Plus the ZOH delay means each correction is 40 ms stale - the controller fights the disturbance with old information, allowing error to grow larger before each correction. Combined, both theta and phi reach their extremes simultaneously.

Q: In the top view, the body path has a complex looping shape with a slightly "boxy" or stepped quality. What causes the stepped quality?
> The ZOH controller holds its output for 20 ms between updates. During retreat, both X and Y commands are held constant for 20 ms while the plant evolves continuously. This creates small straight-line micro-segments in the path - subtle ZOH staircase overlaid on the Sc5-like looping pattern.

Q: The Y plot shows Y moving during the X retreat. Why does Y move when the drone is retreating in X?
> The X ABORT_RETREAT sends the body toward x = 0. During this retreat the Y controller still tries to hold y = 0.30 m. But the 2.0 N Y wind simultaneously pushes Y. The Y FSM resets its state during the disturbance. Two channels fight two separate large disturbances at the same time -> multiple Y oscillation cycles.

Q: Sc11 is the hardest scenario. Yet the final tip error (1.82 cm) is lower than some cleaner scenarios. How?
> After ABORT_RETREAT and re-approach, the drone re-executes the full FSM sequence under post-wind calm conditions (wind ends at t = 9 s, recovery by t ~= 13 s). The ZOH and delay effects add only 11 deg of phase penalty - well within the 64 deg outer PM. The integrator builds up precisely during re-approach. The final 1.82 cm is the result of a clean re-approach, not the turbulent retreat period.

---

Document suite: INTERVIEW_CHEAT_SHEET.md (this) | INTERVIEW_STUDY_GUIDE.md | TEVEL_PROJECT_DEEP_UNDERSTANDING_GUIDE.md | FULL_DESIGN_REPORT.md
