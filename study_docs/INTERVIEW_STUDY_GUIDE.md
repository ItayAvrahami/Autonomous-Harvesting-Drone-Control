# TEVEL Drone Controller — Comprehensive Interview Study Guide

**Based on:** Stage 1 attack-map critique + full project audit + verified factual analysis  
**Purpose:** Deep preparation for technical interviews on this project and the broader domain  
**Status:** Final content-freeze version — study, do not edit without cause

---

## How to Use This Document

- **Sections 1–4** build understanding from the ground up (project → physics → control → design)
- **Section 5** is the hardest part: attack questions with weak vs strong answers
- **Section 6** gives intuitive mental models for difficult concepts
- **Section 7** is for last-day memorization of key numbers and phrases
- **Section 8** is the strategic meta-guide for the interview itself

Work through sections 1–4 once, spend most of your time on 5 and 7, and read 8 the morning of the interview.

---

# Section 1 — Project Understanding

## Q1.1 — What is the TEVEL project in one sentence?

A cascade PID controller for a drone-arm system that positions the arm tip within 2 cm of a fruit surface in the presence of wind disturbances, validated through 11 simulation scenarios.

**Follow-up: What does "cascade" mean here?**  
Two nested control loops. The outer loop controls the drone's horizontal position (x) by commanding a desired arm angle (θ_ref). The inner loop controls the actual arm angle by commanding motor torque. The inner loop must be roughly 3× faster than the outer loop so it "looks settled" to the outer loop.

---

## Q1.2 — What problem does this project actually solve?

**What it solves:**  
Autonomous positioning of a robotic arm tip close to a fruit — without a human pilot — despite lateral wind disturbances. The drone must hover and approach, then hold position within a ±2 cm band around the target surface.

**What problem it does NOT solve:**  
- Gripping or actually picking the fruit  
- Vertical z-axis positioning  
- Real hardware deployment  
- 3D wind (only planar/horizontal)  
- Unmodeled dynamics (aerodynamic drag, yaw coupling, arm flexibility)

---

## Q1.3 — Describe the control architecture.

```
x_ref (COM target)
      |
   [Outer PID]         C_outer = kp_x + ki_x/s - kd_x·s
      |
   θ_ref (arm angle setpoint)    ← clipped to ±0.25 rad
      |
   [Inner PD]          C_inner = kp_θ + kd_θ·s
      |
   τ (motor torque)              ← clipped to ±3.47 N·m
      |
   [Motor lag]         G_motor = 1/(0.030s+1)
      |
   [Plant]             θ_ddot = τ/I_eff
                        x_ddot = g·θ + F_wind/m
      |
   x, θ  ←  fed back to both loops
```

The outer loop is PID (has integral). The inner loop is PD only (no integral by design — adding ki_θ would interact poorly with saturation and θ_ref clamping).

---

## Q1.4 — What is the FSM and why does it exist?

**5-state Finite State Machine:** APPROACH_FAST → APPROACH_SLOW → HOLD → ABORT → RETREAT

**Why it exists:**  
A single linear controller cannot handle the full operating range from far away to close proximity. The drone must:
1. Move quickly from far away (gain aggressive)
2. Slow down near the fruit (gain cautious, avoid collision)
3. Hold position under wind (PID active, slower integral gain)
4. Abort if something goes wrong (position error grows too large)

Different gain tiers (Tier 1 / 2 / 3) are active in different states. This is gain scheduling — legitimate classical control practice for systems with different operating regimes.

**Does the FSM violate linear control theory?**  
No. Each FSM state activates a linear controller. The FSM itself is a discrete supervisor that switches between linear modes. Gain scheduling is standard in aerospace and robotics. The transitions must be designed carefully (here: soft blending in the approach transition, integral reset on mode change) to avoid transient kicks.

---

## Q1.5 — What does the 11/11 PASS result actually mean?

**What it means:**  
11 simulation scenarios were designed to stress the controller under specific conditions (no wind, step disturbance, sustained wind, sine wave disturbance, discrete controller, combined wind+discrete). All 11 passed the defined PASS criteria.

**What it does NOT mean:**
- It is not a held-out validation set — scenarios were used during design/tuning
- It does not prove 3D performance — all scenarios are planar (horizontal only)
- It does not prove hardware robustness — no sensor noise, no communication delay, no real actuators
- It does not prove generalization — 11 scenarios at specific conditions, not a swept parameter space

**Correct framing for interview:**  
"11/11 PASS in the planar simulation demonstrates that the designed gains are sufficient for the modeled scenarios. It is a design verification, not a deployment readiness test."

---

## Q1.6 — What are the scope boundaries of this project?

| In scope | Out of scope |
|----------|-------------|
| Planar (x-axis) positioning | Vertical (z) control |
| Horizontal wind disturbance | 3D wind (including vertical gusts) |
| Simulation with RK4 integrator | Real hardware |
| Linearized small-angle model | Large-angle dynamics |
| 11 specific scenarios | Swept parameters, Monte Carlo |
| Cascade PID design and analysis | Perception, planning, vision |
| Phase/gain margin analysis | Sensor fusion, state estimation |

---

## Q1.7 — Why is this not deployment-ready?

Multiple gaps remain before hardware:

1. **No sensor noise model** — Kalman filter or observer needed for real measurements
2. **Motor lag modeled but not implemented in RK4** — analyzed separately, not in simulation plant
3. **Arm gravity torque absent** — "static-balance prerequisite" is an assumption, not a verified hardware property
4. **Gain overfitting concern** — optimizer tuned to 11 scenarios; may not generalize
5. **No real actuator testing** — saturation, backlash, hysteresis not captured
6. **2N wind scenarios fail at true SS** — the simulated PASS is a transient result (see Section 5)
7. **No 3D validation** — z_dip clearance at 2N wind violates the fruit radius in 3D

---

## Q1.8 — What is the fruit pick geometry?

- `x_fruit = 1.0 m` (fruit center, world x)
- `e_safe_band = 0.04 m` (fruit radius) — fruit *surface* at `x_fruit − 0.04 = 0.96 m`
- `d_safe = 0.02 m` — 2 cm safety buffer inside the surface
- **Tip hold target = 0.94 m** (2 cm from surface)
- **COM target (x_ref) = 0.94 − L = 0.44 m** (arm length L = 0.5 m)
- PASS criterion: `0 ≤ e_tip ≤ d_safe × 1.2 = 2.4 cm`
- No-crossing: tip must never exceed `0.96 + 0.005 m` (5 mm tolerance)

---

## Q1.9 — What did the audit-remediation cycle fix?

The project went through a 15-task audit that corrected:
- Cascade separation metric: `2.64×` primary (OL/OL), `3.01×` labeled non-standard (CL/OL)
- Motor lag PM: inner drops to `~46.7°` (just above 45° floor analytically), outer to `~47.9°`
- Design A PM: not 45° achieved but 84° simplified / ~64° full-cascade
- SSE framing: 0.011 mm was PD numerical residual; PID drives COM SSE → 0 (tip SSE is 2 cm by design)
- Design C fail count: 3 table FAILs vs 4 total criterion fails (4th is e_tip not NC flag)
- §A.6.2 scope: `Ts = 20 ms` sampled-data analysis, not actual `1 ms` inner runtime
- τ_max: requires explicit 2:1 thrust-to-weight assumption
- Wind scenarios 3, 5, 11 at 2.0 N: planar tests only, not 3D pick validity
- 18/18 regression tests protect these corrections

---

# Section 2 — Physics Fundamentals

## Q2.1 — Write the equations of motion for this system.

**Linearized plant (near hover, small θ):**

```
x_ddot = g·θ + F_wind_x / m          (horizontal COM acceleration)
θ_ddot = τ / I_eff                    (arm rotation from motor torque)
y_ddot = g·φ + F_wind_y / m          (symmetric Y axis)
```

**Note what is NOT in these equations:**
- Arm gravity torque (omitted — "static-balance prerequisite")
- Aerodynamic drag on drone or arm
- Yaw coupling
- Vertical (z) dynamics
- Motor lag (analyzed separately via PM degradation, not in plant)

**Full state vector:** `[x, x_dot, θ, θ_dot, y, y_dot, φ, φ_dot]`

---

## Q2.2 — What is the small-angle approximation and where does it apply?

**Approximation:**  
For small angle θ (in radians):
- `sin(θ) ≈ θ`
- `cos(θ) ≈ 1`
- `tan(θ) ≈ θ`

**In this model:**  
The linearization `x_ddot = g·θ` comes from modeling the tilted drone's horizontal thrust as `F_horizontal = m·g·tan(θ) ≈ m·g·θ`. This is valid when `θ ≪ 1 rad` (roughly θ < 15–20°).

**Where it breaks:**  
- θ_ref_max = 0.25 rad ≈ 14.3° — right at the boundary of small-angle validity
- Nonlinear effects start to appear: `g·tan(0.25) = 2.55 m/s²` vs `g·(0.25) = 2.45 m/s²` — ~4% error at max tilt
- Under 2N wind: θ_ss ≈ 0.14 rad = 8° — small angle approximation still holds here

**Interview trap:** "Your model uses small-angle approximation but your saturation is at 0.25 rad. Isn't that too large?"  
Answer: The approximation introduces ~4% error at max tilt. This affects gain accuracy near saturation but not stability. The PM analysis is conservative enough to absorb this. And max tilt is rare — only during aggressive approach or large disturbances.

---

## Q2.3 — Why is x_ddot = g·θ? Derive it from first principles.

A quadrotor generates thrust approximately along its body z-axis. When it tilts by angle θ:
- Vertical component: `T·cos(θ) ≈ T` (maintains hover, T ≈ mg)
- Horizontal component: `T·sin(θ) ≈ T·θ ≈ mg·θ` (for small θ)

Newton's second law: `m·x_ddot = T·sin(θ) ≈ m·g·θ`  
Therefore: `x_ddot = g·θ`

**The key insight:** The drone "steers" horizontally by tilting. The arm (θ) in this model plays the same role as the drone body pitch angle. The inner loop controls this pitch/arm angle, and the outer loop uses the resulting horizontal acceleration to control position.

---

## Q2.4 — What is the tip kinematics equation? When does it matter?

**Exact:** `x_tip = x + L·cos(θ)`  
**Linearized (small θ):** `x_tip ≈ x + L·(1 − θ²/2) ≈ x + L`

**When the nonlinear cos(θ) matters:**  
When θ_ss ≠ 0 (i.e., under wind disturbance), the arm tilts and the tip falls short of the straight-ahead position:

```
arm shortfall = L·(1 − cos(θ_ss)) ≈ L·θ_ss²/2
```

At 2N wind: θ_ss = 0.141 rad → shortfall = 0.5·(1−cos(0.141)) = 0.5·0.0099 = **4.9 mm**

This shortfall causes the true SS tip position to be 4.9 mm further from the fruit than the controller intends, pushing e_tip from the designed 2.0 cm to **2.49 cm** — just over the 2.4 cm PASS threshold.

**The x_ref does not compensate for this cos(θ) shortfall:**  
`x_ref = x_fruit − e_safe_band − d_safe − L`  
This accounts for arm length assuming θ = 0. There is no `L·cos(θ_ref)` correction. This is a geometric coupling that the linear controller cannot eliminate.

---

## Q2.5 — What is the arm gravity torque and why is it absent?

**The real arm gravity torque:**  
A hanging arm of mass `m_arm` and length `L` generates a restoring torque:
`τ_grav = m_arm · g · (L/2) · sin(θ) ≈ m_arm · g · (L/2) · θ` (small angle)

This acts like a spring that wants to bring the arm back to θ = 0. Including it in the model would increase the effective stiffness of the arm dynamics, changing the inner loop's natural frequency.

**Why it's absent:**  
The project assumes "static-balance prerequisite" — the arm assembly is designed so that the arm is in static balance at θ = 0 (e.g., via counterweights). Under this assumption, the net gravity torque at the neutral position is zero, so the inner loop dynamics reduce to the simpler `θ_ddot = τ/I_eff`.

**Interview risk:**  
"If the arm isn't perfectly balanced, what happens?"  
The inner loop sees an extra disturbance torque proportional to θ. This behaves like a load disturbance. The inner PD cannot reject this (no inner integral), so there would be a SS inner angle error. The outer integral would try to compensate via x_ref adjustment, but the coupling would degrade performance.

---

## Q2.6 — What does wind force do physically?

**In the model:**  
`x_ddot = g·θ + F_wind_x/m`  
Wind adds a constant acceleration term to the x dynamics.

**What the controller must do:**  
To maintain x → x_ref with constant wind, the control system must generate an equal and opposite term via the arm tilt:  
`g·θ_ss = −F_wind_x/m` → `θ_ss = −F_wind_x/(m·g)`

**For F_wind = 2 N, m = 1.45 kg:**  
`θ_ss = −2/(1.45·9.81) = −0.141 rad = −8.06°`

The drone must permanently tilt by 8° to fight the wind. This tilt is commanded by the outer integral (which builds up a bias in the integral term). The inner PD then tracks this non-zero θ_ref.

**Why this matters:**  
This permanent tilt causes the arm shortfall (cos effect), which is why 2N wind is geometrically right at the limit of the design.

---

## Q2.7 — Explain the z_dip constraint and the 1.57 N bound.

**3D geometry:**  
When the arm tilts at angle θ to fight horizontal wind, the arm tip dips vertically by:
`z_dip = L·(1 − cos(θ)) ≈ L·θ²/2`

**Constraint for 3D pick:**  
The arm tip must not dip more than the fruit radius `r_fruit = 0.04 m`:
`z_dip < r_fruit`  
`L·θ²/2 < r_fruit`  
`θ < sqrt(2·r_fruit/L) = sqrt(2·0.04/0.5) = 0.4 rad = 22.9°`

But using `θ_ss = F_wind/(m·g)`:  
`F_wind/(m·g) < sqrt(2·r_fruit/L)`  
`F_wind < m·g·sqrt(2·r_fruit/L) = 1.45·9.81·sqrt(0.16) ≈ 1.57 N`

**What this means:**  
At 2N wind, the vertical dip is large enough that in a real 3D pick, the arm tip would miss the fruit — it would approach too low. The horizontal planar simulation doesn't see this because it ignores z.

**Scenarios 3, 5, 11 at 2N wind:**  
Valid as planar disturbance stress tests. Do NOT prove 3D pick feasibility.

---

## Q2.8 — What is the horizontal geometric wind limit (planar constraint)?

**Separate from z_dip:**  
Even in the planar model, the cos(θ) shortfall limits the maximum wind for which the SS tip error stays within the 2.4 cm PASS band:

`e_tip_SS = d_safe + L·(1 − cos(θ_ss)) ≤ 1.2·d_safe`  
`L·(1 − cos(θ_ss)) ≤ 0.2·d_safe = 0.004 m`

Solving numerically: **F_wind_max ≈ 1.79 N**

At this force, the arm shortfall exactly fills the 0.4 cm margin between the designed SS value (2.0 cm) and the threshold (2.4 cm).

**Both constraints independently say 2N is too much:**
- 3D z_dip constraint: 1.57 N
- Planar cos(θ) geometric constraint: 1.79 N
- Both < 2.0 N (the tested scenario)

---

## Q2.9 — What is I_eff and how is it estimated?

**I_eff = effective arm moment of inertia** about the pivot point.

For a point mass (fruit + gripper) at the end of a massless arm:
`I_eff = m_fruit · L² ≈ 0.5 · 0.25 = 0.125 kg·m²`

This value determines the inner loop's open-loop gain and bandwidth. If the true inertia differs (heavier arm, distributed mass, different fruit), the inner loop gains become mismatched.

**Interview question:** "What if the fruit weighs twice as much as assumed?"  
The inner loop's natural frequency drops (`ωn = sqrt(kp_θ/I_eff)` — if I_eff doubles, ωn drops by √2 ≈ 1.41×). The inner PM would change, and the gain separation ratio drops. This would need to be re-evaluated in a gain scheduling or adaptive control framework.

---

## Q2.10 — What is τ_max and what assumption is required?

**Claimed value:** τ_max = 3.47 N·m

**Required assumption:**  
The drone must have a thrust-to-weight ratio of at least 2:1. Under 2:1 T:W with m = 1.45 kg:
- Total thrust: `T = 2 · m · g = 2 · 1.45 · 9.81 = 28.45 N`
- Excess thrust above hover: `T_excess = T − mg = 14.22 N`
- Available arm torque: `τ = T_excess · (arm moment arm) = 14.22 · 0.244 ≈ 3.47 N·m`

**Without this assumption:**  
A drone with T:W = 1.2:1 would have far less excess thrust, giving τ_max ≈ 0.7 N·m, which changes all saturation and design conclusions.

**Interview answer:**  
"The 3.47 N·m figure assumes a 2:1 thrust-to-weight ratio. Under this assumption, the hover differential torque is approximately 3.47 N·m. If T:W is smaller, the available torque drops proportionally. The design conclusions (gain margins, saturation limits) survive under this assumption but should be re-verified for any actual hardware platform."

---

## Q2.11 — What is the difference between disturbance at plant input vs. output?

**Input disturbance (F_wind):**  
Enters the system at the plant input (`x_ddot = g·θ + F_wind/m`). The controller must "see" this through the output measurements and counteract it. Type-1 or higher is needed to reject step inputs. This system uses PID outer → Type-2+ open loop → zero SS error to step wind.

**Output disturbance:**  
Would appear directly in the measurement (e.g., sensor offset). The integral also rejects constant output disturbances.

**Why this matters:**  
The wind force is an input disturbance. The integral in the outer loop is essential for rejecting it. Without ki_x, a constant wind force would leave a permanent position error.

---

## Q2.12 — Why is drag absent from the model?

Aerodynamic drag on a hovering drone is typically quadratic in velocity (`F_drag = ½·ρ·Cd·A·v²`). At low hover velocities, drag is small compared to gravitational forces and wind disturbances. The approximation that drag ≈ 0 is standard for slow-moving drone models.

**When it breaks:**  
During APPROACH_FAST phase (moving at ~0.3 m/s toward fruit), drag contributes ~0.05–0.1 N — small but non-zero. The approach gains are tuned conservatively enough to absorb this. At higher speeds, drag would need to be modeled.

---

## Q2.13 — Why is yaw coupling absent?

A real quadrotor has 6 degrees of freedom. Yaw changes the orientation of the arm, coupling into the x and y channels. At small yaw angles, this coupling is second-order small. The model assumes yaw is maintained constant (attitude controller on yaw) and focuses on horizontal (x/y) + arm dynamics. This is a valid decoupling assumption for preliminary design, but must be verified in a full 6-DOF simulation before hardware.

---

# Section 3 — Control Fundamentals

## Q3.1 — What does each term in a PID controller do physically?

**Proportional (kp):**  
Output = kp · error. Acts like a spring — the further from setpoint, the stronger the corrective force. Provides fast response but leaves a steady-state error when fighting a constant disturbance (in a Type-0 or Type-1 system).

**Derivative (kd):**  
Output = kd · (d/dt)error. Acts like a damper — opposes rapid changes. Reduces overshoot and oscillation. Can amplify sensor noise. In this system: `kd · θ_dot` damps the arm oscillations.

**Integral (ki):**  
Output = ki · ∫error·dt. Acts as memory of accumulated bias. Eliminates SS error due to constant disturbances. Can cause windup if saturated. In this system: `ki_x · ∫(x_ref − x)dt` eliminates the wind-induced COM offset.

**Physical analogy:**  
PD = cruise control that reacts to current and changing speed error.  
PID = cruise control that also "remembers" if it's been going too slow for a while and adds extra throttle to compensate.

---

## Q3.2 — What is steady-state error and when is it zero?

**Definition:** SSE = lim_{t→∞} (reference − output)

**For this system, two separate SS errors matter:**

1. **COM position SS error (x − x_ref):**  
   - With PD outer (Type-1 OL): SSE = 0 for step reference, but SSE ≠ 0 for step wind disturbance
   - With PID outer (Type-2+ OL): SSE = 0 for both step reference AND step disturbance
   - The integral makes x → x_ref regardless of constant wind force

2. **Tip error SS value (e_tip at steady state):**  
   - Even when x → x_ref (COM SSE = 0), e_tip ≠ 0
   - Because x_ref = x_fruit − e_safe_band − d_safe − L (designed to leave 2 cm gap)
   - At θ = 0: e_tip_SS = d_safe = 2.0 cm (designed buffer)
   - At θ = θ_ss (wind): e_tip_SS = d_safe + L·(1−cos θ_ss) > 2.0 cm
   - **The PID does NOT drive tip error to zero — it drives COM error to zero**

**Critical interview point:**  
"SSE = 0 for PID" refers to COM position error, not tip error. The tip error SS value is approximately 2 cm by design (the safety buffer). Interviewers may try to trap you on this distinction.

---

## Q3.3 — Why is the inner loop PD only (no ki_θ)?

**Reason 1 — Bandwidth is sufficient:**  
The inner CL bandwidth is high enough (~20 rad/s) that the steady-state inner error is negligible for the outer loop timescale. The inner loop only needs to track θ_ref quickly, not reject a constant offset.

**Reason 2 — Interaction with saturation:**  
Adding ki_θ with θ_ref clamping creates a coupling problem: the integrator would wind up when the angle command is saturated, causing kicks when the saturation releases.

**Reason 3 — The outer integral handles the persistent bias:**  
Any persistent arm angle bias (e.g., from unmodeled gravity torque if the arm is not perfectly balanced) would appear as a position error, which the outer PID integral would correct by adjusting θ_ref.

---

## Q3.4 — What is cascade control and why use it here?

**Definition:**  
Two nested control loops where the output of the outer controller is the *setpoint* for the inner controller. The inner loop must be significantly faster than the outer loop.

**Why here:**  
- The drone has two coupled dynamics: arm angle (θ) and body position (x)
- Arm angle responds quickly to motor torque (inner: ωc ≈ 25 rad/s)
- Position responds slowly to arm angle (outer: ωc ≈ 9.6 rad/s)
- Cascade separates these timescales naturally
- The inner loop linearizes the nonlinear relationship between torque and position for the outer loop

**Alternative:** Single-loop control from x_error directly to τ. This would be harder to tune because you'd need to handle the full 4th-order dynamics (double integrator from plant + inner arm dynamics) in one controller.

---

## Q3.5 — What is bandwidth separation in cascade control?

**Definition:**  
The ratio of inner-loop crossover frequency to outer-loop crossover frequency.

**This project:**  
- ωc_inner = 25.31 rad/s (arm angle closed loop)
- ωc_outer = 9.60 rad/s (position open loop, in HOLD state)
- Standard ratio: ωc_inner / ωc_outer = **25.31 / 9.60 = 2.64×**

**Why the ratio matters:**  
If the inner loop is too slow relative to outer:
- The inner loop is still "moving" when the outer loop asks for a new setpoint
- The outer loop's assumption that "θ ≈ θ_ref" breaks down
- Stability and performance degrade

**Rule of thumb:**  
Classical: inner bandwidth should be ≥ 3–5× the outer. This design achieves 2.64× — below the strict 3× classical rule. However, PM analysis shows robust closed-loop behavior, and simulation confirms 11/11 PASS.

**Secondary metric (3.01×):**  
Inner closed-loop bandwidth / outer open-loop crossover = 3.01×. This is a non-standard comparison (mixing CL and OL quantities) and is labeled supplementary. Do not cite it as the primary separation metric.

---

## Q3.6 — What is phase margin physically?

**Definition:**  
The amount of additional phase lag the open-loop system can tolerate before the closed loop becomes unstable (oscillates). Measured at the gain crossover frequency (where |L(jω)| = 1).

`PM = 180° + ∠L(jωc)`

**Physical intuition:**  
Imagine the control loop as a signal going around a loop. Phase margin is how close to a 360° (−180° from the reference convention) round-trip phase shift you are. At exactly 360° shift with unity gain, the signal reinforces itself → pure oscillation. PM is the "how close to that tipping point" metric.

**This project:**  
- Inner PM = 81.02° (very comfortable)
- Outer PM = 63.96° (good)
- With motor lag: Inner PM = ~46.7°, Outer PM = ~47.9°
- Inner with lag is just above the 45° floor (tight analytically; lag NOT modelled in RK4 sim)

**Rule of thumb:** PM > 45° for good robustness. PM > 60° is very good. PM < 30° risks oscillation under minor perturbations.

---

## Q3.7 — What is gain margin physically?

**Definition:**  
The factor by which the open-loop gain must be increased before the closed loop becomes unstable. Measured at the phase crossover frequency (where ∠L(jω) = −180°).

`GM = 1 / |L(jω_pc)|`   (expressed in dB: GM_dB = −20·log₁₀|L(jω_pc)|)

**Physical intuition:**  
If you could turn up the controller gain by the GM factor, the loop would start to oscillate. GM is your "aggressive headroom" — how much extra gain you can add before losing stability.

**This project:**  
Inner loop GM = **∞** — the phase never reaches −180°.  
Proof: `∠L_inner(jω) = arctan(ω/4) − arctan(0.030·ω) − 180°`. Since 0.25 > 0.030, we have arctan(ω/4) > arctan(0.030·ω) for all ω > 0, so the phase stays strictly above −180°. No phase crossing → GM = ∞.

This GM = ∞ is preserved even with first-order motor lag. It would only become finite with a pure time delay (e.g., computational delay). With 1 ms delay: GM ≈ 35 (31 dB) — still very robust.

---

## Q3.8 — Why does motor lag degrade phase margin?

**Motor lag model:** `G_motor(s) = 1/(τ_m · s + 1)` with τ_m = 30 ms

**Phase contribution:** `∠G_motor(jω) = −arctan(τ_m · ω) = −arctan(0.030·ω)`

At the crossover frequency ω = 25.31 rad/s:  
Phase degradation = `arctan(0.030 · 25.31) = arctan(0.759) = 37.2°`

**Inner PM with lag (corrected):** ~46.7° — the gain crossover shifts from 25.31 to ~21.4 rad/s under lag;
at the new crossover the lag penalty is 32.7° (not 37.2°), giving PM = 46.7°

Old naive estimate: `81.02° − 37.2° = 43.8°` ← incorrect (ignores crossover shift)

At outer crossover ω = 9.60 rad/s:  
Phase degradation = `arctan(0.030 · 9.60) = arctan(0.288) = 16.1°`

**Outer PM with lag:** `63.96° − 16.1° = 47.9°` (above 45° floor)

**Interview nuance:**  
The motor lag is *analyzed* but not *modeled in the RK4 plant*. The scenarios assume ideal (instantaneous) actuation. This is a real gap — a separate analysis shows what the margins would be with lag included, but the simulation doesn't test this directly.

---

## Q3.9 — What is integral windup and how is it handled?

**Windup:**  
When the controller output (θ_ref in this case) is saturated (clipped to ±θ_ref_max = ±0.25 rad), the error signal may continue to be non-zero. If the integrator keeps accumulating this error, it builds up a large "wound-up" value. When the saturation releases, the controller overreacts.

**In this project:**  
- θ_ref is clipped to ±0.25 rad (line 423)
- The integral term (`int_contrib`) contributes to θ_ref before clipping
- Anti-windup is implicit through the saturation architecture: when θ_ref is saturated, the integral continues to accumulate, but since the outer integral is on x_ref − x (not on θ_ref − θ_ref_clipped), the dynamics are coupled

**Interview honest answer:**  
"The saturation does limit θ_ref, which implicitly limits the integral's effective output. A more rigorous anti-windup scheme (e.g., back-calculation or conditional integration) would improve performance during large disturbances. This is listed as a known gap."

---

## Q3.10 — What is the Type of this control system and what does it mean?

**Inner loop plant:** `G_inner(s) = 1/(I_eff · s²)` — Type 2 (double integrator from the θ dynamics accumulated to x)  
Actually: inner plant for θ: `G_θ(s) = 1/(I_eff · s²)` is Type 1 (one integrator).

**Outer loop plant (approximation when inner is fast):** `G_outer_approx(s) = g/s²` — Type 2  
**Outer controller:** PID = `kp + ki/s − kd·s` adds one more integrator  
**Outer open loop:** Type 2 plant × Type 1 controller → **Type 3 open loop**

For a Type-3 open loop:
- Step reference: SSE = 0
- Step disturbance at plant input: SSE = 0
- Ramp disturbance: SSE = 0
- Acceleration disturbance: SSE = bounded (finite error)

This is why the outer PID with the double-integrator plant can reject constant wind (step disturbance) perfectly.

---

## Q3.11 — What does a Bode plot actually tell you?

**Gain plot:** How much the loop amplifies or attenuates signals at each frequency.
- Above crossover: gain < 1 (loop attenuates — good for noise)
- Below crossover: gain > 1 (loop tracks — good for reference following)

**Phase plot:** How much the loop delays signals at each frequency.
- At crossover: phase tells you how close to instability you are (PM)

**What to read off:**  
1. Crossover frequency ωc (where magnitude = 0 dB = 1)
2. Phase at crossover → PM = 180° + phase
3. Phase crossover frequency ω_pc (where phase = −180°)
4. Gain at phase crossover → GM = 1/|gain|

**Project numbers (outer loop, HOLD gains, simplified model):**  
- ωc_outer ≈ 9.60 rad/s
- PM ≈ 63.96° (full cascade model)
- Simplified model shows ≈ 84° — this is the "wrong" PM shown in the gain designer

---

## Q3.12 — What is the difference between open-loop and closed-loop bandwidth?

**Open-loop bandwidth (crossover):**  
The frequency at which the open-loop gain magnitude = 1 (0 dB). Often denoted ωc or GB.

**Closed-loop bandwidth:**  
The frequency at which the closed-loop gain drops by 3 dB from its DC value. Approximately:
`ω_BW_CL ≈ ωc · (1 + some factor based on PM)`

For PM ≈ 65°, `ω_BW_CL ≈ 1.2·ωc` approximately.

For the inner loop with ωc = 25.31 rad/s: `ω_BW_CL ≈ 30 rad/s`

**Why the distinction matters for cascade ratio:**  
The 3.01× metric uses inner CL bandwidth (~30 rad/s) / outer OL crossover (9.60). This mixes apples and oranges. The classical cascade rule uses both OL crossovers: 25.31/9.60 = 2.64×.

---

## Q3.13 — What are the inner loop dominant closed-loop poles?

**Inner closed-loop characteristic equation:** `s² + 2ζωn·s + ωn² = 0`

With `kp_θ = 12.5`, `kd_θ = 3.125`, `I_eff = 0.125`:  
`ωn = sqrt(kp_θ/I_eff) = sqrt(12.5/0.125) = sqrt(100) = 10 rad/s`  
`2ζωn = kd_θ/I_eff = 3.125/0.125 = 25 → ζ = 25/(2·10) = 1.25`

Poles: `s = −ωn·ζ ± ωn·sqrt(ζ²−1) = −10·1.25 ± 10·sqrt(0.5625) = −12.5 ± 7.5`  
`s₁ = −5, s₂ = −20`

**Significance:**  
- Both poles are real and negative → overdamped response (no oscillation)
- ζ = 1.25 > 1 → critically overdamped
- Dominant pole at s = −5 → settling time ≈ 4/5 = 0.8 s
- Fast pole at s = −20 → negligible effect after 0.2 s

**Interview risk:**  
"Your inner loop has a dominant pole at −5 rad/s, giving a settling time of 0.8 s. Your outer loop crossover is 9.60 rad/s. If the inner loop takes 0.8 s to settle, how can the outer loop at 9.6 rad/s operate effectively?"

**Strong answer:**  
The cascade bandwidth ratio applies to the *frequency-domain* description. The inner OL crossover at 25.31 rad/s means the inner loop tracks θ commands at frequencies up to ~25 rad/s effectively. The dominant CL pole at −5 rad/s describes the step response settling time, not the operating bandwidth. The outer loop operates at 9.6 rad/s, well within the inner loop's ~25 rad/s tracking capability. The separation is appropriate in the frequency domain, even if the step-response time constant appears large.

---

# Section 4 — Project-Specific Deep Questions

## Q4.1 — What are the gain tiers and why do they exist?

**Three gain tiers for different FSM states:**

| Tier | FSM State | kp_x | kd_x | ki_x |
|------|-----------|------|------|------|
| Tier 1 | APPROACH_FAST | 2.0 | 0.5 | 0.0 |
| Tier 2 | HOLD (deployed) | 0.266 | 0.596 | 0.163 |
| Tier 3 | APPROACH_SLOW | 0.398 | 0.844 | 0.163 |

(Inner gains kp_θ = 12.5, kd_θ = 3.125 are constant across all states)

**Why different tiers:**

*Tier 1 — Aggressive approach:*  
High kp_x = 2.0 gives fast convergence from 0.5 m away. No integral (ki_x = 0) to avoid windup during approach.

*Tier 2 — Hold:*  
Lower kp_x for precision, higher kd_x (relative to kp_x) for damping, ki_x > 0 for wind rejection. Gain ratio (kd/kp ≈ 2.24) provides strong damping to avoid oscillation while holding.

*Tier 3 — Slow approach transition:*  
Intermediate gains to bridge from aggressive to precision without step-change instability. Blended from Tier 1 to Tier 2.

**Source of Tier 2 gains:**  
Post-optimizer values (scipy.optimize.minimize). The optimization minimized a cost function over scenarios 1–11. Tier 1 is pre-optimizer hand-tuned; Tier 2 is the deployed design.

---

## Q4.1b — Walk me through the full tuning process from scratch.

### Step 1: Inner loop — pole placement from first principles

**The plant (what you're controlling):**
```
τ  →  [1/I · 1/s²]  →  θ
```
Torque in, arm angle out. Two integrators → poles at s=0,0 on imaginary axis. Marginally stable — drifts forever without feedback.

**The PD controller adds a zero:**
```
C_inner(s) = Kp_θ + Kd_θ·s  =  Kd_θ · (s + Kp_θ/Kd_θ)
```
The zero is at s = −Kp_θ/Kd_θ. Placing it left of the plant poles pulls them into the left half-plane.

**Closed-loop characteristic equation:**
```
I·s² + Kd_θ·s + Kp_θ = 0

÷ I:  s² + (Kd_θ/I)·s + (Kp_θ/I) = 0
```
Compare to the standard 2nd-order form `s² + 2ζωn·s + ωn² = 0`:
```
ωn²     = Kp_θ / I    →   Kp_θ = ωn² · I
2ζωn    = Kd_θ / I    →   Kd_θ = 2ζωn · I
```
**You now have a direct formula.** Choose ζ and ωn → gains fall out.

**Why ωn = 10 rad/s?**
For an overdamped system (ζ > 1), the two real poles are at:
```
s = −ζωn ± ωn√(ζ²−1)
  = −12.5 ± 10√(0.5625)
  = −12.5 ± 7.5
  →  s₁ = −5,   s₂ = −20
```
The **dominant pole** (slowest, closest to origin) is at s = −5. Time constant = 1/5 = 0.2 s. Settling time ≈ 4 × time constant ≈ **0.8 s** — fast enough.

The **non-dominant pole** at s = −20 is 4× faster. It dies out almost instantly and is invisible in practice.

**Why ζ = 1.25 (overdamped, not critically damped)?**
- ζ = 1.0 (critically damped) → fastest non-oscillatory response, but very sensitive to parameter errors — any slight decrease in ζ causes ringing
- ζ = 1.25 → real poles, guaranteed no oscillation, robust to inertia variations (±60% inertia variation tested — PM stays above 45°)
- The inner loop must absorb the outer loop's transient without any oscillation of its own, because inner oscillation maps directly to tip wobble

**Resulting gains:**
```
Kp_θ = 10² × 0.125  =  12.5
Kd_θ = 2 × 1.25 × 10 × 0.125  =  3.125
```

**Verification on Bode plot:**
```
Inner OL:  L(s) = (12.5 + 3.125s) / (0.125·s²)
→  PM = 81°,   ωc = 25.31 rad/s,   GM = ∞
```

---

### Step 2: Outer loop — same approach, but you must use the right plant

**What the outer loop actually sees:**

After the inner loop is closed, the outer loop commands θ_ref and gets x back. The plant is **not** a simple `g/s²` — it's the inner closed-loop transfer function times the position dynamics:

```
G_outer_full(s) = G_inner_CL(s) · g/s²

where:
  G_inner_CL(s) = ωn²/(s² + 2ζωn·s + ωn²)
                = 100 / (s² + 25s + 100)

So:
  G_outer_full(s) = [100/(s² + 25s + 100)] · [9.81/s²]
```

At **low frequencies** (ω << inner ωn = 10 rad/s), the inner CL ≈ 1, so the outer loop sees approximately `g/s²`. This is the **cascade separation assumption** — it only holds if the inner loop is significantly faster than the outer loop.

**Why not just ignore the inner CL dynamics?**
If you use the simplified `g/s²` plant for the Bode analysis, you get PM ≈ 84°. But the inner CL adds phase lag at the outer crossover frequency (ωc_outer ≈ 9.60 rad/s):
```
Phase of G_inner_CL at 9.60 rad/s ≈ −20°
→ True outer PM = 84° − 20° = 64°
```
Always use the **full cascade model** for PM calculations. The 64° is canonical; the 84° is a simplified approximation.

**Pole placement for the outer loop:**

Using the simplified plant `g/s²` for gain calculation (the inner CL correction is applied in verification):
```
Characteristic eq:  s² + Kd_x·g·s + Kp_x·g = 0

→  ωn_outer²  = Kp_x · g    →    Kp_x = ωn_outer² / g
→  2ζ_outer·ωn_outer = Kd_x · g    →    Kd_x = 2ζ_outer·ωn_outer / g
```

**Why ζ_outer = 0.64?**
This is a deliberate engineering compromise:
- ζ = 0.64 < 0.707 → slightly underdamped, complex poles → tiny resonance peak (Mr = 1.016 = 0.14 dB) — negligible
- ζ = 0.64 → CL poles at s = −6.14 ± j7.39 → natural frequency ωn ≈ 9.65 rad/s
- Outer crossover ωc = **9.60 rad/s**, confirmed on Bode
- Gives rise time ~2.3 s and settling ~4 s — fast enough for fruit approach

**Why not ζ = 1.0 (overdamped) for the outer loop too?**
The outer loop's job is to position the drone x. Unlike the inner loop, a tiny underdamped resonance in x doesn't directly cause tip collision (the inner loop, which IS overdamped, absorbs the overshoot before it reaches the tip). So we trade a little damping for faster response.

**Cascade separation constraint:**
The outer crossover must be significantly slower than the inner crossover:
```
ωc_inner / ωc_outer = 25.31 / 9.60 = 2.64×
```
This 2.64× ratio means the inner loop settles ~2.64× faster than the outer loop moves. The outer loop "sees" a fast, settled inner loop — the cascade assumption holds.

**Verification on Bode (full cascade plant):**
```
Outer OL:  L(s) = C_outer(s) · G_outer_full(s)
→  PM = 63.96° ≈ 64°,   ωc = 9.60 rad/s,   GM = ∞
```

### Step 3: Run all 11 scenarios — discover 4 failures

Baseline (PD-only): **7/11 PASS**. Every failure involves wind or torque disturbance.  
Root cause is identical across all 4 failures: **ki_x = 0**.  
A PD controller needs a permanent angle error to oppose a constant wind force — it cannot drive e_tip → 0.

### Step 4: Add integral surgically — only in HOLD state

```
APPROACH state:  ki_x = 0    ← moving, don't want windup
HOLD state:      ki_x > 0    ← needs to cancel wind drift
```

Physics constraint: `ki_x × ∫e_x dt ≥ F/(m·g) = 2/(2×9.81) = 0.102 rad`

### Step 5: Auto-tune ki_x per FSM state with Nelder-Mead

15 parameters [kp_x, kd_x, ki_x] × 5 states, minimizing a weighted cost over all 11 scenarios simultaneously → **−10.9% cost reduction**, **11/11 PASS**.

### The mental model

```
Physics → choose ζ, ωn
    ↓
Pole placement → Kp, Kd  (inner first, then outer)
    ↓
Run 11 scenarios → 7/11, identify root cause (ki_x = 0)
    ↓
Add integral per FSM state, set bounds by physics
    ↓
Nelder-Mead joint optimization → 11/11 PASS
```

**One-liner:** *"I designed with pole placement, then used automated joint optimization only for the integral gains — and only in FSM states that physically needed them."*

---

## Q4.2 — What does the optimizer actually optimize?

### What is being optimized — the 15 parameters

```
[kp_x, kd_x, ki_x]  ×  5 FSM states  =  15 parameters
```

The **inner loop gains are NOT optimized** — they were fixed by pole placement (ωn=10, ζ=1.25).  
The **Y-axis gains are NOT optimized** — locked at physics-derived values (ki_y=0.55).  
Only the **outer X-loop gains per FSM state** are searched.

### The Cost Function

For each simulation run, the cost is:

```
cost = 2.0  × peak_e_tip             ← max tip error during entire run
     + 5.0  × |final_e_tip|          ← final tip error at end of sim  ← MOST IMPORTANT
     + 5.0  × time_out_safe          ← seconds spent outside the safe zone
     + 0.3  × sat_ratio              ← fraction of time actuator is saturated
     + 100.0 × (1 if crossing else 0) ← tip penetrates fruit  ← HARD WALL
     + 3.0  × |final_e_y_tip|        ← Y-axis final alignment error
```

**Total cost = sum of per-scenario cost across all 11 scenarios.**

### Why each weight was chosen

| Term | Weight | Reasoning |
|---|---|---|
| `peak_e_tip` | 2.0 | Penalizes aggressive overshoot during approach |
| `final_e_tip` | **5.0** | Highest weight — this is the PASS criterion |
| `time_out_safe` | **5.0** | Penalizes slow settling — speed matters |
| `sat_ratio` | 0.3 | Saturation wastes control authority, but not fatal |
| `no_crossing` | **100.0** | The drone physically cannot go through the fruit — a single crossing = 20× a full final-error penalty. Acts as a soft constraint that functions as a hard wall. |
| `final_e_y_tip` | 3.0 | Uses **final** Y error (not peak) — peak Y is expected during ki_y integral buildup; only steady-state matters |

### Why Nelder-Mead (not gradient descent)?

The simulation is a **nonlinear RK4 integrator with switching logic** (FSM state transitions, saturation clamps, anti-windup). There is no analytical gradient. Nelder-Mead is a *derivative-free* optimizer — it tries nearby points in the 15D gain space and moves toward lower cost. Slower per iteration, but works on any black-box simulation.

### The key lesson: joint vs sequential optimization

**v1 (wrong):** Optimized each FSM state separately.
- APPROACH_SLOW tuned assuming baseline HOLD gains
- HOLD tuned assuming baseline APPROACH_SLOW gains
- Combined: aggressive approach + low damping → overshoot → pass rate dropped 7 → 1 ❌

**v3 (correct):** Optimize all 15 parameters **jointly** across all scenarios at once.  
Result: **−10.9% total cost reduction** vs hand-tuned baseline. All 11 scenarios pass.

### Bounds on each state

Per-state search bounds were set by physics reasoning:

| State | ki_x range | Why |
|---|---|---|
| APPROACH_FAST | [0.00, 0.05] | Moving fast — integral windup dangerous |
| APPROACH_SLOW | [0.00, 0.10] | Slowing down — small integral allowed |
| TRANSITION_HOLD | [0.01, 0.15] | Entering hold zone |
| HOLD_NEAR_FRUIT | [0.05, 0.40] | Must reject wind — widest range, but upper limit set by crossing risk |
| ABORT_RETREAT | [0.00, 0.02] | Safety state — no windup ever acceptable |

Physics constraint on ki_x upper bound:  
`ki_x too large → integral accumulates faster than tip approaches → overshoot into fruit (crossing)`

**Caveats:**
- The 11 scenarios are the training set — no held-out validation
- The optimizer may find gains that exploit specific scenario timing rather than generalizing
- "Gain overfitting" is a real risk for small scenario sets
- Fast physics (dt=0.005 s instead of 0.001 s) was used during optimization for 8× speedup; final validation always uses full resolution

---

## Q4.3 — What does the 2.0 N wind scenario actually prove?

**What it proves:**  
The controller successfully drives the COM position to within 0.4 cm of x_ref and maintains the tip within the 2.4 cm band for the duration of the 18-second simulation — *when starting from rest in the planar model*.

**What it does NOT prove:**
1. The true SS tip error at infinite time is 2.49 cm (> 2.4 cm) — the scenario passes only because the integral hasn't fully converged at t=18s
2. 3D pick feasibility — z_dip at 2N wind exceeds the fruit radius
3. Performance with sensor noise
4. Performance with 2 ms or 5 ms control period instead of 1 ms

**Honest interview answer:**  
"Scenarios 3 and 5 at 2N wind pass the PASS criterion at t=18s in simulation because the integral hasn't fully converged to the true geometric steady state. The geometric SS analysis shows that at true convergence, the arm shortfall causes e_tip ≈ 2.49 cm > 2.4 cm threshold. These scenarios are useful as planar stress tests but do not prove full pick robustness at 2N wind."

---

## Q4.4 — Explain the full cascade model vs simplified model PM discrepancy.

**Simplified outer model:** Outer plant = `G_outer_simple(s) = g/s²`  
→ Bode analysis gives PM ≈ **84°** — this is what the gain designer tool shows

**Full cascade model:** Outer plant includes the inner closed-loop dynamics:  
`G_outer_full(s) = G_inner_CL(s) · g/s²`  
where `G_inner_CL(s) = [kp_θ/I_eff] / (s² + [kd_θ/I_eff]s + [kp_θ/I_eff]) = 100/(s² + 25s + 100)`

The inner CL adds phase lag at the outer crossover frequency (ωc ≈ 9.60 rad/s):  
Phase of inner CL at 9.60 rad/s ≈ −20° (significant!)  
→ Full cascade PM ≈ **63.96°** vs 84° simplified

**Interview rule:** 
- 63.96° = canonical correct outer PM
- 84° = simplified model artifact (useful for intuition, misleading for claiming robustness)
- The gain designer tool now labels its output as "simplified model PM — for context only"

---

## Q4.5 — The inner PM with motor lag: is it really below 45°, and what does it mean?

**The honest answer has four parts:**

1. **What changed:** Motor lag degrades inner PM from 81° to ~46.7° (just above 45° floor analytically)
2. **Why it's not catastrophic:** The margin is below the *specification floor — the corrected value is ~46.7°, just above it analytically. Both effective PMs are above the floor, though the inner margin is tight and needs hardware verification.
3. **What it implies:** Performance degrades more than the nominal design predicted — more oscillation under disturbances, slower disturbance rejection.
4. **What's missing:** The RK4 simulation does not include motor lag in the plant. We haven't directly tested whether the 11/11 PASS result holds with lag included. This is a gap.

**Strong framing:**  
"With motor lag, the corrected inner PM is ~46.7° — just above our 45° specification floor analytically. The naive subtraction gives 43.8° but ignores the crossover shift. The margin is tight; both loops pass the 45° floor the absolute minimum we'd tolerate. The outer PM stays at 47.9°, comfortably above the floor. The inner degradation is real and we'd want to verify 11/11 pass with lag modeled before hardware, which is a known open item."

---

## Q4.6 — What are the FSM transition conditions?

- **APPROACH_FAST → APPROACH_SLOW:** When tip enters "near zone" (within ~0.12 m of fruit surface) AND speed is below threshold (|xd| < 0.15 m/s)
- **APPROACH_SLOW → HOLD:** When tip is within the safe band (|e_tip| < d_safe ≈ 2 cm) for a sustained period
- **Any HOLD → ABORT:** When e_tip exceeds an abort threshold (controller losing position)
- **ABORT → RETREAT:** Return to safe distance

**Interview risk — FSM chattering:**  
"What happens if the FSM oscillates between APPROACH_SLOW and HOLD repeatedly?"  
This is called chattering. Mitigated by: hysteresis in transition conditions (different thresholds for entering and exiting a state), time-based debouncing (must be in condition for N ms before transitioning), and the APPROACH_SLOW → HOLD transition only triggered on stable hold.

---

## Q4.7 — What makes the APPROACH_FAST → APPROACH_SLOW transition dangerous?

During the transition, the gains switch from Tier 1 (kp_x=2.0, ki_x=0) to Tier 3 (kp_x=0.398, ki_x=0.163). This is a discontinuous gain change that could cause:
- A torque transient if the error term is large at the moment of switching
- Integral kick if ki_x activates with a pre-existing error

**Mitigation:**  
Soft blending (gains linearly interpolated over a short transition window). The design accounts for ~1.7 cm of forward drift during the 200ms inner rise time from max lean, which is within the 2.5 cm buffer.

---

## Q4.8 — Why is the "11/11 PASS" described as a training set result?

Because the same 11 scenarios were used:
1. During gain tuning (optimizer minimized cost over these scenarios)
2. During evaluation (PASS/FAIL declared on these same scenarios)

There is no held-out set of scenarios that was never used during design. The optimizer may have found gains that perfectly fit these 11 conditions while potentially generalizing poorly to scenario 12, 13, etc.

**What you'd do next for hardware:**  
Design a systematic validation matrix: different wind magnitudes, different approach speeds, different fruit distances, different fruit radii, perturbation analysis. Only after the controller passes on unseen conditions would you trust the generalization.

---

# Section 5 — Interview Attack Questions

*Format: Question → Weak Answer → Why It's Weak → Strong Answer → Key Concept*

---

## Q5.1 — "What exactly does the outer loop integrate?"

**Weak answer:**  
"The outer loop integrates the position error — the difference between where the tip is and where it should be."

**Why it's weak:**  
This conflates COM position error with tip error. The integrator does NOT operate on tip error. Saying "tip position" when you mean "COM position" is factually wrong and an interviewer who reads the code will catch it.

**Strong answer:**  
"The outer integral accumulates **drone COM position error**: `e_x_int += (x_ref − x) · dt`. The reference x_ref is pre-computed as `x_fruit − e_safe_band − d_safe − L` — so it already subtracts the arm length L, making x_ref the COM position that puts the tip at `d_safe = 2 cm` from the fruit surface when θ = 0. The integral ensures x → x_ref, which gives a designed tip SS value of 2 cm. Under wind, the arm tilts and the cos(θ) effect gives a slightly larger SS tip error (~2.26 cm at 1.57 N), but the integral does NOT directly control tip error."

**Key concept:**  
Cascade controllers operate on intermediate variables (COM position), not on the final output metric (tip error). Understanding what each loop actually controls is essential.

---

## Q5.2 — "Why do you trust 2.64× separation if the classical rule says 3×?"

**Weak answer:**  
"The 3× rule is just a guideline and we're close enough."

**Why it's weak:**  
Dismisses a legitimate concern without addressing why the design survives at 2.64×. An interviewer wants to see you reason through the evidence, not wave it away.

**Strong answer:**  
"The 3× ratio is a rule of thumb that ensures the inner loop appears settled to the outer loop in the frequency domain. With 2.64×, the inner loop is somewhat slower than classical preference, which means there's more interaction between loops than ideal. We accept this because: (1) the outer PM is 63.96°, well above 45°, indicating the actual stability margin is comfortable despite the reduced ratio; (2) the simulation's 11/11 PASS confirms the loops work together without instability; (3) increasing the inner bandwidth further would require larger torques and faster sampling, which creates hardware constraints we haven't addressed. The 2.64× is below the strict rule, but the PM evidence shows it's adequate for this design."

**Key concept:**  
Rules of thumb are shortcuts, not theorems. Phase margin is the actual measure of robustness.

---

## Q5.3 — "Your inner PM with motor lag — is it really 43.8° and below spec? How did you verify that?"

**Weak answer:**  
"The margin is close enough to 45°, it should be fine."

**Why it's weak:**  
Doesn't address the honesty issue. The spec said ≥ 45° and the answer is "it's fine" — that's not engineering.

**Strong answer:**  
"With motor lag, the inner PM drops from 81° to... 43.8°? Actually that's the naive subtraction. The correct answer accounts for the crossover shift. The inner loop crossover moves from 25.3 to ~21.4 rad/s under lag. At that new crossover the lag penalty is only 32.7°, giving PM = 46.7° — just above the 45° floor. The inner margin is stitive to disturbances and gain variations than oull tight and hardware validation is needed, but analytically both loops remain above the 45° floof-imposed specification. The outer loop stays at 47.9°, above the floor. Before hardware, I'd want to: (1) verify whether the 11/11 PASS result holds when motor lag is included in the RK4 plant, (2) consider whether the inner gains can be re-tuned to recover margin with lag included, or (3) set a more realistic spec of 40° minimum. The current design leaves this as an open analysis gap."

**Key concept:**  
When you fail your own spec, the right answer is honest acknowledgment plus a path forward — not rationalization.

---

## Q5.4 — "You claim 11/11 PASS. But you tuned the gains using those same 11 scenarios. Isn't this circular?"

**Weak answer:**  
"The gains were optimized to make the scenarios pass, and they do pass, so the design works."

**Why it's weak:**  
Completely misses the generalization problem. This is the equivalent of testing a machine learning model on its training data and claiming 100% accuracy.

**Strong answer:**  
"That's a real concern and I should be upfront about it. The optimizer minimized a cost function over these 11 scenarios, and the PASS evaluation uses the same 11. There's no held-out validation set. This means the gains may be overfit to these specific timing and magnitude conditions. The correct next step before trusting the generalization is: (1) define 5–10 additional 'unseen' test scenarios with different wind magnitudes, approach speeds, and disturbance timings; (2) re-run and verify PASS on those without re-tuning. The 11/11 result is a design verification, not a generalization certificate."

**Key concept:**  
Training-set evaluation is not validation. This is a fundamental principle in any optimization-based design.

---

## Q5.5 — "What happens if wind is 2.1 N instead of 2.0 N?"

**Weak answer:**  
"It should still work, we have some margin."

**Why it's weak:**  
There's no margin. At 2N, the geometric SS analysis already shows e_tip = 2.49 cm > 2.4 cm threshold. At 2.1N the situation is worse.

**Strong answer:**  
"At 2.0 N, the geometric steady-state analysis already shows e_tip ≈ 2.49 cm, which exceeds the 2.4 cm PASS threshold. The simulation shows 2.16 cm PASS only because the integral hasn't fully converged at t=18s. At 2.1 N: θ_ss = 2.1/(1.45·9.81) = 0.148 rad, arm shortfall = 0.5·(1−cos(0.148)) = 5.5 mm, SS e_tip ≈ 2.0 + 5.5 = 2.55 cm — even further past the threshold. So 2.1 N would likely fail both geometrically and (eventually) in simulation. This is why our operational wind limit is honestly stated as ≤ 1.57 N for 3D pick feasibility, and ≤ 1.79 N for planar geometric convergence."

**Key concept:**  
Understanding where the margins really are, not just whether specific test points pass.

---

## Q5.6 — "Your Bode tool shows 84° PM. Your report claims 64°. Explain."

**Weak answer:**  
"There's a discrepancy in how the PM was calculated. We're using the full cascade value."

**Why it's weak:**  
Doesn't explain *why* they differ, sounds evasive.

**Strong answer:**  
"The two values come from different models. The gain designer tool uses a simplified outer plant `G = g/s²`, which ignores the inner closed-loop dynamics. This gives PM ≈ 84°. The canonical full-cascade analysis includes the inner CL transfer function `100/(s²+25s+100)` in series with the outer plant. At the outer crossover frequency (9.60 rad/s), this inner CL adds approximately −20° of phase lag, reducing the PM from 84° to ~63.96°. The gain designer tool is now explicitly labeled as using the simplified model for quick-gain exploration only. The canonical reported PM is 63.96° from the full cascade model."

**Key concept:**  
Know exactly which model produces each number. 84° is not wrong — it's a simplified model result. 64° is the engineering truth.

---

## Q5.7 — "Why is GM = infinity? Doesn't motor lag make it finite?"

**Weak answer:**  
"The gain margin is infinite because the phase never reaches −180°."

**Why it's weak:**  
Correct but doesn't explain why the motor lag doesn't change this, which is what the interviewer is testing.

**Strong answer:**  
"With motor lag included, the inner open-loop becomes `L(s) = 25(s+4) / [s²(0.030s+1)]`. The phase is `arctan(ω/4) − arctan(0.030·ω) − 180°`. For the phase to reach −180°, we'd need `arctan(ω/4) = arctan(0.030·ω)`, which requires `ω/4 = 0.030·ω`. But 0.25 ≠ 0.030, so this equation has no real positive solution. The controller's PD zero at s = −4 rad/s provides enough positive phase to permanently keep the total phase above −180°, even with the lag. GM = ∞ survives the first-order motor lag. It would become finite only with a pure time delay (e.g., computational delay). With a 1 ms step delay: GM ≈ 35 (31 dB) — still very healthy."

**Key concept:**  
The PD zero at −4 rad/s is doing important work. The zero provides phase lead that counteracts the motor lag.

---

## Q5.7b — "Your PID states show negative GM. Doesn't that mean the system is unstable?"

**Short answer:** No. Negative GM for a type-2 OL is a known numerical artifact, not a real instability. Stability is verified by PM = 71-74° and 11/11 PASS.

**Full explanation:**

GM is defined at the phase crossover frequency wpc — where phase = -180°.

```
GM_dB = 0 - |magnitude at wpc| in dB
```

For your PID outer OL:
```
       K * (s+z1)(s+z2)(s+4)
L(s) = ─────────────────────────
           s^2 * (s+5)(s+20)
```

Two integrators (s^2) each contribute -90° of phase. So at w→0, phase starts exactly at -180°. The library finds this as the "phase crossing" and checks the magnitude there.

At w→0, magnitude = K/w^2 → enormous. So:
```
GM_dB = 0 - (enormous positive dB) = very negative dB
```

This is not instability. It is the integrator doing its job at DC. The -180° starting point is a structural property of type-2 OL, not a real crossing.

**Why K cannot fix it:** K only shifts the magnitude curve. The phase curve is independent of K. The phase will always start at -180° at w→0 for a type-2 system, regardless of gain.

**What actually fixes it:** Use PD instead of PID (removes the ki/s integrator → type-1 OL → GM = inf). Trade-off: you lose ess = 0 against constant disturbances.

**Summary table:**
```
Controller   OL type   Phase at w→0   GM          Reliable?
──────────   ───────   ────────────   ──          ─────────
PD outer     Type-1    -90°           inf         Yes
PID outer    Type-2    -180°          negative    No (artifact)
Inner PD     Type-2*   -180°          inf         Yes
```
*Inner PD: phase starts at -180° but the PD zero immediately lifts it above -180° — so no real crossing exists → GM = inf correctly.

**Interview answer:**
"PID outer OL is type-2 — two integrators give -180° phase at DC. The gain there is enormous, so GM_dB = 0 - (huge) = negative. This is a numerical artifact of the type-2 structure, not instability. I use PM = 71-74° to verify stability, which is a meaningful metric here. All 11 step responses are stable and converging. The negative GM only tells me the integrator is working as intended."

---

## Q5.7c — "Why add ki at all if the plant already has two integrators? Shouldn't ess already be zero?"

**The confusion:** Plant has s^2 (double integrator). Shouldn't that already guarantee ess = 0?

**The key distinction:**

```
Integrator location     What it integrates     Eliminates ess?
───────────────────     ──────────────────     ───────────────
In the plant (s^2)      force → position        NO
In the controller (ki)  ERROR → output          YES
```

Plant integrators convert force into motion — this is physics (F=ma integrated twice). They have no knowledge of the tracking error. Only a controller integrator that sits inside the feedback loop and sees the error signal can force ess → 0.

**For a step input specifically:** With type-2 OL (PD + double integrator plant), ess = 0 even without ki. The s^2 is enough for step tracking.

**The real reason ki is needed — constant disturbances:**

```
Disturbance type           Duration      Affects ess?   PD handles?
──────────────────         ────────      ────────────   ───────────
Wind gust (sim: ~3 sec)    Transient     No             Yes (bump+settle)
Gravity (sim: compensated) Permanent     Yes*           Partially
Motor asymmetry            Permanent     Yes            No
Sensor bias                Permanent     Yes            No
Model mismatch             Permanent     Yes            No
```

*In simulation, gravity is feedforward-compensated. But perfect compensation is impossible in real hardware.

**Why PD cannot reject constant disturbances:**
```
PD output = kp * error + kd * error_rate

At steady state: error_rate = 0
So: PD output = kp * error

For drone to hover against unknown bias:
  kp * error = bias_force
  error = bias_force / kp   ← permanent non-zero ess
```

The drone NEEDS a residual error to produce enough corrective force. It cannot reach error = 0.

**Why PID can:**
```
PID output = kp*error + kd*error_rate + ki * integral(error)

Integrator accumulates error over time.
At steady state: ki * integral = bias_force
                 error = 0  (the integral carries the load)
```

**Do you really need ki? Engineering trade-off:**

```
Use PD when:   perfect model, no unknown biases, fast response critical
Use PID when:  real hardware with: motor wear, sensor drift,
               calibration errors, contact forces, model mismatch
```

In your simulation with perfect compensation: PD would likely give ess ≈ 0 too. You added ki to:
1. Be realistic about real hardware deployment
2. Guarantee robustness to unknown constant biases automatically
3. Demonstrate real-world control engineering thinking

**The cost of ki:**
- One extra parameter to tune
- Phase erosion (-90° at all frequencies) → must reduce gains to maintain PM → slower settling
- Risk of integrator windup (needs anti-windup logic in real implementation)

**Interview answer:**
"The plant integrators convert force into position — they don't see the error signal. Only the controller integrator (ki/s) integrates the error and can force ess = 0 against permanent unknown biases. For a step command alone, PD + double integrator plant would give ess = 0. But in real hardware, motor asymmetry, sensor drift, and model mismatch create constant force offsets that PD cannot reject without a residual error. Ki handles all of these automatically at the cost of slower transient response and windup risk."

---

## Q5.8 — "The simulation proves 11/11 PASS. But what exactly does it not prove?"

**Weak answer:**  
"It doesn't prove it works in the real world, but the simulation is a good representation."

**Why it's weak:**  
Vague. An interviewer wants you to enumerate specific gaps.

**Strong answer:**  
The simulation does NOT prove:
1. **3D vertical performance** — all scenarios are planar; z-axis not controlled
2. **Performance under sensor noise** — all feedback uses true state, no measurement noise or delay
3. **Motor lag impact** — lag is analyzed separately but not in the RK4 plant
4. **Performance beyond 11 specific scenarios** — no held-out validation set
5. **Hardware actuator limits** — backlash, hysteresis, nonlinear saturation not modeled
6. **True SS performance at 2N wind** — geometric analysis shows SS e_tip > threshold
7. **Arm gravity balance** — assumes static balance, not verified for actual hardware
8. **Generalization to different fruit sizes or positions** — x_fruit = 1.0 m fixed

**Key concept:**  
Simulation is a design tool. It proves the *model* works, not the *system*.

---

## Q5.9 — "Defend the τ_max = 3.47 N·m claim."

**Weak answer:**  
"This is the maximum torque from the analysis."

**Why it's weak:**  
Missing the critical thrust-to-weight assumption.

**Strong answer:**  
"The 3.47 N·m figure is only valid under a specific assumption: the drone's thrust-to-weight ratio is 2:1. Under 2:1 T:W with m = 1.45 kg: total thrust = 2·1.45·9.81 = 28.45 N, hover uses 14.22 N, leaving 14.22 N of excess thrust available for attitude control. With the arm moment arm of ~0.244 m, this gives τ_max ≈ 3.47 N·m. If the actual drone has a lower T:W (say 1.5:1), τ_max drops to roughly 1.73 N·m, and all saturation-related conclusions need to be re-evaluated. The 2:1 T:W is an assumption that must be verified against the chosen hardware platform."

**Key concept:**  
Physical parameters always rest on assumptions. Know what assumptions support each number.

---

## Q5.10 — "Why is Design C in the comparison table showing 3 FAILs when you say 4 FAILs in the text?"

**Weak answer:**  
"There might be a discrepancy in how I counted."

**Why it's weak:**  
Sounds like an error.

**Strong answer:**  
"There are exactly 3 NC-flag FAILs in the comparison table — scenarios where the controller fails the official no-crossing criterion. However, Design C has a 4th failure mode: a scenario where the tip error `e_tip` exceeds the threshold but does not trigger the NC flag because of the 5 mm tolerance in the no-crossing check. The table counts NC-flag failures; the text mentions all criterion failures including the e_tip overshoot. Both counts are correct — they're measuring different things. The wording in the report now makes this distinction explicit."

**Key concept:**  
Counting depends on which criterion you're counting. Make the counting definition explicit.

---

## Q5.11 — "Walk me through the derivation of the cascade separation ratio."

**Expected derivation:**  
1. Inner loop: open-loop TF is `L_inner(s) = [kp_θ + kd_θ·s] · [1/(I_eff·s²)] = (kd_θ·s + kp_θ)/(I_eff·s²)`
2. Gain crossover: find ω where `|L_inner(jω)| = 1`
3. `|L_inner(jω)| = sqrt((kd_θ·ω)² + kp_θ²) / (I_eff·ω²) = sqrt(3.125²·ω² + 12.5²) / (0.125·ω²)`
4. Set = 1, solve numerically → ωc_inner ≈ 25.31 rad/s

For outer:  
5. Outer OL TF (full cascade): `L_outer(s) = C_outer(s) · G_inner_CL(s) · g/s²`
6. Gain crossover at ωc_outer ≈ 9.60 rad/s

7. **Ratio: 25.31 / 9.60 = 2.64×** (OL/OL — the standard cascade metric)

---

## Q5.12 — "If you had to make one change to improve this project before hardware, what would it be?"

**Weak answer:**  
"I'd test it more."

**Why it's weak:**  
Non-specific.

**Strong answer:**  
"The single highest-leverage change would be to incorporate motor lag into the RK4 plant. Currently, the lag is analyzed separately using phase margin calculation, but the simulation assumes ideal actuation. If the plant includes lag, the 11/11 PASS result may change — particularly scenarios with tight margins (Scenario 3 at 2N wind, Scenario 11 at combined stress). This would either confirm the design is robust enough or expose the need for gain re-tuning. The second most important change would be adding sensor noise and running the scenarios with realistic measurement errors, to validate that the feedback signals are clean enough for the controller to function as designed."

---

## Q5.13 — "What is the biggest risk in this design that you haven't fully resolved?"

**Strong answer:**  
"The most unresolved risk is the 2N wind scenario at true steady state. The geometric analysis shows that at full integral convergence, the arm shortfall from the cos(θ) effect causes the tip error to reach 2.49 cm — just over the 2.4 cm threshold. The simulation PASS result at t=18s relies on incomplete convergence. If we ran the simulation to full convergence, we'd likely see a FAIL. This isn't a catastrophic failure — we'd need to either widen the acceptance band slightly, adjust d_safe, or simply accept that 2N wind is our hard operational limit and ensure it's never exceeded in deployment. The 1.57N bound from 3D z_dip analysis also independently caps the safe operational range. We've framed these scenarios as planar stress tests, not 3D pick feasibility proofs, which is the honest position."

---

## Q5.14 — "Derive the SS arm angle under sustained 2N wind."

At steady state: `x_ddot = 0`, `x → x_ref` (integral has converged for COM position).

From the plant equation: `0 = g·θ_ss + F_wind/m`  
→ `θ_ss = −F_wind/(m·g) = −2/(1.45·9.81) = −2/14.22 = −0.141 rad = −8.06°`

The outer integral builds up a bias `ki_x·∫e_x dt = kp_x·e_x_ss + ki_x·∫e_x dt = θ_ref_ss = −0.141 rad`  
(with e_x_ss → 0 by integral action, so the steady θ_ref comes entirely from the accumulated integral)

The inner PD tracks θ → θ_ref_ss = −0.141 rad.  
At this angle: `x_tip = x_ref + L·cos(0.141) = 0.44 + 0.5·0.9901 = 0.9351 m`  
`e_tip = 0.96 − 0.9351 = 0.0249 m = 2.49 cm` → exceeds 2.4 cm PASS threshold.

---

## Q5.15 — "Could you add a feedforward term to compensate for the cos(θ) shortfall?"

**Yes — this is a real engineering improvement:**

The COM reference could be adjusted as a function of the commanded arm angle:  
`x_ref_ff = x_fruit − e_safe_band − d_safe − L·cos(θ_ref)`

Instead of using `−L` fixed, use `−L·cos(θ_ref)` dynamically. When θ_ref = −0.141 rad:  
`x_ref_ff = 0.96 − 0.02 − 0.5·cos(0.141) = 0.96 − 0.02 − 0.4951 = 0.4449 m`  
vs current `x_ref = 0.96 − 0.02 − 0.5 = 0.44 m`

This would push x_ref 4.9 mm further toward the fruit to compensate exactly.

**Challenge:** This makes x_ref depend on θ_ref (the output of the outer loop) → coupling between outer and inner, potential for instability. Needs careful design.

**Simpler alternative:** Use `θ_ss_estimated = θ_meas` at SS to estimate the correction.

---

# Section 6 — Intuition and Mental Models

## Phase Margin as Distance from Oscillation

Imagine the control loop as a hallway with an echo. Every time you clap (send a command), the echo (feedback) comes back and you clap again based on what you hear. Phase margin is how close the echo timing is to perfectly reinforcing your next clap.

- PM = 180°: echo is perfectly out of phase — completely cancels (no oscillation possible)
- PM = 90°: echo is 90° late — adds some energy but system is highly damped
- PM = 45°: echo is 135° late — borderline case, moderately damped response
- PM = 0°: echo is exactly in phase (360° round trip) — self-sustaining oscillation

**Rule of thumb:** Each 15° of PM corresponds roughly to one octave of gain margin.

---

## Gain Margin as Aggressiveness Headroom

If you could turn up the controller's aggression (overall gain) by a factor equal to the gain margin, the loop would just start to oscillate. Gain margin is your headroom before going "too aggressive."

- GM = 3 (10 dB): you can make the controller 3× more aggressive before instability
- GM = 10 (20 dB): 10× headroom — very robust
- GM = ∞: the phase never reaches −180°, so no amount of gain increase causes instability from that mechanism (though other effects would eventually kick in)

**This project:** GM = ∞ for both loops in the nominal model. This is not a miracle — it's a consequence of the controller having the right zero placement (PD zeros at −4 and −4 rad/s) relative to the double-integrator plant.

---

## Cascade Separation as "Inner Must Look Settled"

The inner loop must respond so quickly relative to the outer loop that, from the outer loop's perspective, the arm angle θ is *always* approximately equal to whatever θ_ref was commanded a moment ago.

If you're the outer loop and you command θ_ref = 0.05 rad:
- **Good inner loop:** θ snaps to 0.05 rad in 50 ms. From outer loop's perspective (operating at 100 ms timescale), θ ≈ θ_ref. The outer loop can treat the inner loop as transparent.
- **Slow inner loop:** θ takes 300 ms to reach 0.05 rad. The outer loop acts based on θ ≈ 0.02 rad (still converging), creates conflicting commands, and the loops fight each other.

**2.64× ratio:** At ωc_outer = 9.60 rad/s (period ≈ 660 ms), the inner loop at ωc_inner = 25.31 rad/s (period ≈ 250 ms) is "mostly settled" — maybe 10% residual when the outer loop samples. Not ideal (3× would be better), but the PM evidence shows it's adequate.

---

## Integral Action as Memory of Persistent Bias

A P controller is like a person who reacts to the current situation. If there's a headwind when hiking, they lean forward proportional to how far off course they are. But if the wind is constant, they might always be slightly behind — they're reacting but not quite catching up.

Adding integral is like having a notepad where you write down every second you've been off course. After 10 seconds of being slightly left, you have "10 left-seconds" written down. The next correction adds a big push to compensate for all that accumulated time. Now you reliably get back on track despite the constant wind.

**The catch:** If you lean too hard forward (overshoot), the notepad doesn't immediately say "we've been ahead for 2 seconds" — it still has "10 left-seconds" written and keeps pushing. This is windup.

**In this project:** The outer integral writes down every millisecond that x < x_ref. When wind blows, the integral builds up until the θ_ref command exactly cancels the wind. This gives zero SS COM error — but it takes time.

---

## Small-Angle Approximation as "The Physics Near Hover Is Linear"

The real relationship between drone pitch and horizontal acceleration is `x_ddot = g·tan(θ)`. This is nonlinear (tan grows faster than linear).

At θ = 0 (hover), we can draw a straight line tangent to the tan curve. Near hover (small θ), the curve and the line are nearly identical. The approximation is: **use the straight line instead of the curve**.

- At θ = 5° (0.087 rad): tan(5°) = 0.0875, θ = 0.0873 → 0.2% error
- At θ = 15° (0.262 rad): tan(15°) = 0.268, θ = 0.262 → 2.3% error
- At θ = 25° (0.436 rad): tan(25°) = 0.466, θ = 0.436 → 6.5% error

The maximum commanded angle is 0.25 rad ≈ 14.3°, where error is ~2%. Acceptable for preliminary design.

---

## Sampled-Data Penalty as "What You Lose by Reacting Late"

In a continuous-time system, the controller reacts instantly. In a discrete-time system (digital controller), it only updates every `Ts` seconds. Between updates, it's frozen on the previous decision.

A zero-order hold approximation says: the average delay from discrete sampling is `Ts/2`.

Phase lag from `Ts/2` delay at frequency ω: `ΔΦ = ω · (Ts/2) · (180°/π) degrees`

At inner crossover ω = 25.31 rad/s with Ts = 1 ms:  
`ΔΦ = 25.31 · 0.0005 · 57.3° = 0.73°` — negligible!

With Ts = 20 ms (§A.6.2 analysis):  
`ΔΦ = 25.31 · 0.01 · 57.3° = 14.5°` (or ZOH exact formula gives ~43.5° at full Ts)

**Key insight:** The penalty scales with ω·Ts. Fast loops with slow sampling get badly hurt. Slow loops with fast sampling are nearly unaffected. The actual inner runtime of Ts = 1 ms is essentially invisible; the Ts = 20 ms scenario is a theoretical bounding analysis, not the real runtime.

---

## Bandwidth as the "Attention Span" of a Control Loop

A loop with crossover at ω rad/s can track commands that change up to ω rad/s effectively. Commands faster than ω are attenuated — the loop doesn't react quickly enough to follow.

- Inner loop (25 rad/s): tracks arm angle commands up to ~25 rad/s. Handles fast transients.
- Outer loop (9.60 rad/s): tracks position commands up to ~9.6 rad/s. Can't follow rapid position step commands — it needs time.

**Cascade insight:** The outer loop generates θ_ref commands at rates up to ~9.6 rad/s. The inner loop can handle commands up to ~25 rad/s. Since 25 > 9.6, the inner loop can follow everything the outer loop asks. The separation ensures this chain works.

---

## Phase Margin vs. Gain Margin — When Each Matters

- **PM matters most:** When your plant model is approximately right but you might have some unmodeled dynamics or delays that add phase lag. PM tells you how much additional phase lag the loop can tolerate.
- **GM matters most:** When your gain is uncertain (e.g., changes with operating point, temperature, loading). GM tells you how much your gain estimate can be off before instability.

Both matter. Having infinite GM but 1° PM is dangerous (a tiny delay kills the system). Having 90° PM but GM = 1.1 (0.83 dB) is also dangerous (1.1× gain change causes instability).

For this project: PM is the binding constraint (motor lag degrades PM). GM is very comfortable (infinite or very high with delay).

---

## PD Inner Loop as a "Critically Damped Spring-Mass"

The arm dynamics with PD control:  
`θ_ddot + (kd_θ/I_eff)·θ_dot + (kp_θ/I_eff)·θ = (kp_θ/I_eff)·θ_ref`

This is a second-order system: ωn = 10 rad/s, ζ = 1.25.

With ζ > 1 (overdamped): the arm doesn't oscillate — it slides toward θ_ref like a damped spring that's had its spring stiffened just past critical damping. The response is sluggish but never rings.

The two real poles at −5 and −20 rad/s mean: fast dynamics settle in ~0.2 s (pole at −20), slow dynamics settle in ~0.8 s (pole at −5). The outer loop experiences this 0.8 s "inner loop settling time" when it sees the response to a new θ_ref command.

---

# Section 7 — Quick-Fire Recall

## Canonical Numbers

| Quantity | Value | Notes |
|----------|-------|-------|
| ωc_inner | 25.31 rad/s | OL crossover, arm angle loop |
| ωc_outer | 9.60 rad/s | OL crossover, position loop, HOLD state |
| PM_inner (nominal) | 81.02° | Very comfortable |
| PM_outer (nominal) | 63.96° | Good |
| PM_inner (with lag) | ~46.7° | Just above 45° floor analytically (lag not in RK4 sim) |
| PM_outer (with lag) | 47.9° | Above 45° floor |
| GM_inner | ∞ | PD zero prevents −180° crossing |
| GM_outer | ∞ | Same |
| Cascade ratio (standard) | 2.64× | ωc_inner / ωc_outer = 25.31/9.60 |
| Cascade ratio (non-standard) | 3.01× | CL BW / OL crossover — supplementary only |
| Inner CL poles | −5, −20 rad/s | Overdamped, ζ=1.25, ωn=10 rad/s |
| τ_motor | 30 ms | Motor lag time constant |
| PM degradation (inner, lag) | 37.2° | arctan(0.030·25.31) |
| PM degradation (outer, lag) | 16.1° | arctan(0.030·9.60) |
| τ_max | 3.47 N·m | Requires 2:1 T:W assumption |
| L (arm length) | 0.5 m | Fixed throughout |
| m (drone mass) | 1.45 kg | Includes payload |
| I_eff | 0.125 kg·m² | Point mass at end of arm |
| d_safe | 0.02 m = 2 cm | Safety buffer from fruit surface |
| e_safe_band | 0.04 m = 4 cm | Fruit radius |
| x_ref (COM target) | 0.44 m | x_fruit − e_sb − d_safe − L |
| PASS threshold | e_tip ≤ 2.4 cm | d_safe × 1.2 |

---

## Tier 2 HOLD Gains (Deployed, post-optimizer)

| Gain | Value |
|------|-------|
| kp_x | 0.266 |
| kd_x | 0.596 |
| ki_x | 0.163 |
| kp_θ | 12.5 (fixed) |
| kd_θ | 3.125 (fixed) |

---

## Wind Analysis Numbers

| Wind Force | θ_ss | Arm shortfall | SS e_tip | Passes? |
|-----------|------|--------------|---------|---------|
| 0 N | 0° | 0 mm | 2.00 cm | ✅ |
| 1.00 N | 4.03° | 1.2 mm | 2.12 cm | ✅ |
| 1.57 N | 6.32° | 3.0 mm | 2.30 cm | ✅ (3D z_dip limit) |
| 1.79 N | 7.21° | 4.0 mm | 2.40 cm | ⚠️ (planar geometric limit) |
| 2.00 N | 8.06° | 4.9 mm | 2.49 cm | ❌ at true SS |

---

## Key Equations

```
x_ddot = g·θ + F_wind/m                  (plant horizontal)
θ_ddot = τ / I_eff                         (plant arm)
x_tip  = x + L·cos(θ)                      (exact)
x_tip ≈ x + L  (small angle)

θ_ref  = kp_x·e_x + ki_x·∫e_x − kd_x·xd   (outer PID output)
τ      = kp_θ·(θ_ref − θ) − kd_θ·θ_dot     (inner PD output)

PM_with_lag = PM_nominal − arctan(τ_m·ωc)
θ_ss        = −F_wind / (m·g)
arm_shortfall = L·(1 − cos θ_ss) ≈ L·θ_ss²/2
e_tip_SS    = d_safe + arm_shortfall

Cascade ratio = ωc_inner / ωc_outer = 25.31/9.60 = 2.64×

Inner closed-loop:
  ωn = sqrt(kp_θ/I_eff) = sqrt(12.5/0.125) = 10 rad/s
  ζ  = kd_θ / (2·ωn·I_eff) = 3.125/(2·10·0.125) = 1.25
  Poles: s = −5, −20 rad/s
```

---

## Key Assumptions (Must Know Verbatim)

1. **Small-angle approximation** — valid for |θ| ≲ 15°; max commanded = 0.25 rad ≈ 14.3°
2. **Arm gravity torque absent** — static-balance prerequisite (arm counterweighted)
3. **Motor lag analyzed, not in RK4 plant** — simulation uses ideal actuation
4. **τ_max requires 2:1 T:W ratio** — not verified for specific hardware
5. **11 scenarios = training set** — no held-out validation
6. **2N wind scenarios = planar stress test** — not 3D pick feasibility proof
7. **Linearization at hover** — valid near θ = 0; breaks at large angles
8. **No sensor noise** — true state fed back; no observer/filter needed in simulation

---

## Key Caveats (Do Not Mix These Up)

- **84°** = simplified outer PM (gain designer, wrong for reporting)
- **64°** = full cascade outer PM (canonical, for reporting)
- **2.64×** = primary cascade ratio (OL/OL, standard)
- **3.01×** = secondary cascade ratio (CL/OL, non-standard, supplementary)
- **~46.7°** = inner PM WITH lag (just above 45° floor; lag not in RK4 sim; corrected from naive 43.8°)
- **47.9°** = outer PM WITH lag (above 45° floor)
- **0.011 mm SSE** = PD numerical residual, not PID result
- **PID SS tip error** ≠ 0; it's ~2 cm (designed d_safe buffer)
- **GM = ∞** = correct even with first-order motor lag; only finite with pure time delay
- **3 FAILs** = NC-flag count (table); **4 FAILs** = all criterion failures including e_tip (text)
- **Ts = 20 ms** = §A.6.2 analysis scenario; **Ts = 1 ms** = actual inner runtime

---

## Phrases to Avoid Saying Wrong

| Don't say | Say instead |
|-----------|-------------|
| "The integrator drives tip error to zero" | "The integrator drives COM position error to zero" |
| "11/11 proves the system works" | "11/11 is a design verification on the planar model" |
| "PM is 84°" | "PM is 64° (full cascade); 84° is a simplified model estimate" |
| "3.01× is our cascade separation" | "2.64× is the standard cascade ratio; 3.01× is a supplementary non-standard metric" |
| "The inner PM is below spec so it's fine" | "Inner PM with lag is ~46.7° analytically (not 43.8° — that ignored the crossover shift); just above 45° floor; hardware verification still needed" |
| "Motor lag makes GM finite" | "First-order motor lag preserves GM = ∞; only pure time delay makes it finite" |
| "2N wind scenarios prove the design" | "2N scenarios are planar stress tests — 3D pick feasibility requires ≤1.57N wind" |
| "SSE = 0 for PID" | "COM position SSE = 0 for PID; the designed tip SS value is 2 cm (d_safe buffer)" |

---

## Scenario Summary

| Sc# | Condition | Result | Key point |
|-----|-----------|--------|-----------|
| 1 | No wind, nominal | PASS | Baseline |
| 2 | Step wind, short duration | PASS | Transient rejection |
| 3 | Sustained 2N X-wind | PASS* | *Transient only; SS e_tip = 2.49 cm |
| 4 | Sine wave wind | PASS | Frequency tracking |
| 5 | Sustained 2N Y-wind | PASS* | Same caveat as Sc3 |
| 6 | Approach disturbance | PASS | Transition stability |
| 7 | High ki_x stress | PASS | Integral aggressiveness |
| 8 | Low kp stress | PASS | Gain variation |
| 9 | Fast approach speed | PASS | Collision avoidance |
| 10 | Discrete Ts=20ms controller | PASS | Sampled-data analysis |
| 11 | Discrete + 2N wind | PASS* | Most demanding; same caveat |

---

# Section 8 — Final Defense Strategy

## What to Emphasize

**1. You know what the project proves and what it doesn't.**  
Lead with scope honestly. "This is a planar simulation study demonstrating cascade PID design. It proves the designed gains work in the modeled scenarios. Before hardware, we'd need to address [list the gaps]." This immediately signals engineering maturity.

**2. You understand the physics behind each number.**  
Don't just quote "PM = 64°". Know why: inner CL adds phase lag, full cascade model vs simplified, motor lag degrades by arctan(τ_m·ωc).

**3. You have genuine reasons for design choices.**  
Cascade structure: natural timescale separation. PD inner only: avoids windup coupling. Gain tiers: different operating regimes need different aggressiveness. FSM: manages the full approach-hold trajectory.

**4. You found a genuine new insight and can discuss it.**  
The cos(θ) geometric analysis showing 2N wind fails at true SS is something most candidates wouldn't derive. This shows depth: you went beyond the surface results to understand the mechanism.

---

## What Never to Overclaim

- **Never** say "this is deployment-ready" or "this proves the system works in practice"
- **Never** say the 11/11 PASS is a generalization guarantee
- **Never** cite 84° as the canonical PM without the "simplified model" qualifier
- **Never** cite 3.01× as the primary cascade metric
- **Never** say motor lag "doesn't matter" without explaining why the first-order lag specifically doesn't reduce GM
- **Never** say "SSE = 0" without specifying "COM position SSE" vs "tip error SS value"

---

## What to Say When Challenged

**When they point out a gap:**  
"That's correct, and it's an open item. [State what the gap is clearly.] The way to address this before hardware would be [describe the fix]. The design as shown is a solid control framework; it's not yet complete enough for deployment."

**When they catch a number inconsistency:**  
"Good catch — let me clarify. [Explain the two models that generate two different values.] The canonical value is X; the other value comes from Y model which is useful for Z but not for reporting."

**When they ask a derivation you aren't sure of:**  
"Let me reason through it. [Start from first principles.] I'm less confident in the exact constant here, but the structure of the answer should be [give the qualitative shape]. I'd verify the exact coefficient numerically."

**When they challenge your scope:**  
"You're right that this doesn't address [3D, sensor noise, etc.]. The scope was deliberately narrowed to validate the cascade control framework in the planar model. The next step would be [enumerate the next validation steps]."

---

## Weaknesses That Are Acceptable If Framed Honestly

| Weakness | Honest framing |
|----------|---------------|
| 2.64× below 3× rule | "PM evidence shows adequate stability despite sub-rule ratio; 3× would be better" |
| Inner PM ~46.7° (analytical) | "Just above 45° floor analytically; naive 43.8° was wrong (crossover shifts); hardware verification still needed" |ation" |
| 11 scenarios = training set | "Design verification, not generalization proof; held-out set is the next step" |
| 2N wind fails at true SS | "Planar stress test valid; full convergence analysis shows geometric limit at ~1.79N" |
| Motor lag not in plant | "Analyzed separately via PM degradation; included in plant is next validation" |
| No sensor noise | "Simulation uses true state; estimator design is a known open item" |

---

## How to Sound Like an Engineer, Not a Memorizer

**1. Always trace back to physics.**  
When asked about a number, trace it back to a physical equation. "The cascade ratio is 2.64× because the inner crossover at 25.31 rad/s comes from kp_θ/I_eff = 100 → ωn = 10, crossover ≈ 2.5×ωn = 25..."

**2. Give the "so what."**  
After stating a number, say what it means. "PM = 64° — that means the loop can absorb 64° of extra phase lag before going unstable, which is about 2.5× more phase lag than the motor lag introduces."

**3. Reason about tradeoffs.**  
"We could have increased the inner bandwidth to get a 3× cascade ratio, but that would require larger torques and impose stricter hardware requirements on the motor. We accepted 2.64× as the balance point."

**4. Say "I'd verify that" when appropriate.**  
"The arm inertia was estimated as m_fruit·L² = 0.125 kg·m². In a real system, I'd measure this directly with a pendulum test and adjust the gains if it differs significantly."

**5. Frame gaps as engineering decisions, not failures.**  
"We deliberately excluded arm gravity torque by designing the arm for static balance. That's a design choice, not an oversight — it simplifies the inner loop model. In hardware, we'd verify the balance during assembly."

---

## The Three Questions Most Likely to Occur

**1. "What does the outer loop actually control?"**  
→ COM position (x), not tip position. x_ref is pre-offset by arm length L. At θ=0, tip lands at d_safe from fruit. Under wind, cos(θ) effect causes ~5 mm shortfall at 2N.

**2. "Why does 2.64× work when the rule says 3×?"**  
→ PM evidence: outer PM = 64° (nominal) and 47.9° (with lag) shows adequate stability. The PM test is more rigorous than the rule of thumb.

**3. "What does the simulation not prove?"**  
→ 3D behavior, sensor noise robustness, motor lag in the plant, generalization beyond 11 training scenarios, hardware actuator limits, true SS at 2N wind.

---

## How Ki Hurts Transient Response

### The Core Mechanism

Adding Ki to the outer PD controller changes the transfer function:
```
C_PD(s)  = (kd·s + kp) / 1          ← no integrator
C_PID(s) = (kd·s² + kp·s + ki) / s  ← pole at s=0
```

The `/s` pole means the open-loop becomes a **triple integrator** at low frequency (PID pole + plant double integrator). Phase starts at −270° → tighter margin, slower system.

### Three Damage Mechanisms

**1. Phase Erosion → Reduced Bandwidth**

The integrator subtracts −90° of phase at ALL frequencies. To maintain adequate PM, gains must be reduced, which moves the crossover ωc left → slower response.

```
HOLD_NEAR_FRUIT example:
  Initial PD:  PM=72.1°,  ωc=7.58 rad/s
  Tuned PID:   PM=74.1°,  ωc=6.44 rad/s  ← bandwidth dropped
```

**2. Slow Closed-Loop Pole Near Origin**

The s=0 open-loop pole becomes a near-origin closed-loop pole after feedback. Settling time is dominated by the slowest pole: `ts ≈ 4 / σ_min`. As Ki grows, this pole moves only slightly left → ts grows dramatically:

| State | Ki | ts (PD initial) | ts (PID tuned) | Slowdown |
|---|---|---|---|---|
| APPROACH_FAST | 0.000 | 2.00s | 1.93s | ✅ faster |
| APPROACH_SLOW | 0.020 | 2.85s | 2.76s | ~same |
| TRANSITION_HOLD | 0.058 | 2.60s | 3.52s | **+35%** |
| HOLD_NEAR_FRUIT | 0.163 | 2.98s | 7.70s | **+158%** |

**3. Integrator Wind-Up at FSM Transitions**

The integrator accumulates error: `u_I(t) = ki · ∫ e(τ) dτ`. When the FSM switches states, any residual integral value causes an overshoot spike before settling. In hardware without explicit integrator reset, this is the #1 real-world PID failure mode. The simulation avoids this by resetting the controller at each transition.

### Intuitive Analogy

Ki acts like a **debt collector** — every second of position error accumulates debt, and the controller must over-correct to pay it back, creating oscillation. A pure PD controller has no debt: it reacts only to current error and current rate of change.

### Why We Still Use Ki (The Justified Tradeoff)

Without Ki, a constant wind disturbance `d` produces a nonzero steady-state error:
```
PD outer:   e_ss = d / kp  → centimetres of drift under 2N wind
PID outer:  e_ss = 0       → integrator eliminates drift completely
```

For HOLD_NEAR_FRUIT, centimetre-level drift means the arm misses the fruit. The design deliberately scales Ki with precision requirement:

| State | Ki | Rationale |
|---|---|---|
| APPROACH_FAST | 0.000 | Speed priority — cm accuracy not yet needed |
| APPROACH_SLOW | 0.020 | Begin gentle drift correction |
| TRANSITION_HOLD | 0.058 | Increase accuracy as drone decelerates |
| HOLD_NEAR_FRUIT | 0.163 | Zero steady-state error mandatory for arm reach |

### One-Sentence Interview Answer

> *"Ki adds a pole at the origin that reduces bandwidth and creates a slow closed-loop mode — settling time grows from 3s to 7.7s at HOLD — but it's the only way to guarantee zero steady-state position error against constant wind disturbance, which is mandatory when the arm reaches for the fruit."*

---

## Last-Day Review Checklist

- [ ] Can you derive θ_ss at 2N wind from first principles?
- [ ] Can you explain why GM = ∞ with motor lag (the arctan argument)?
- [ ] Can you state all five gaps that would need to be closed before hardware?
- [ ] Can you explain the 84° vs 64° discrepancy in one clear sentence each?
- [ ] Can you explain why 2.64× is the standard metric and 3.01× is supplementary?
- [ ] Do you know the Tier 2 gains from memory (kp=0.266, kd=0.596, ki=0.163)?
- [ ] Can you trace the integrator error signal from the code (COM error, not tip)?
- [ ] Do you know the two independently derived wind limits (1.57 N z_dip, 1.79 N planar)?
- [ ] Can you explain the FSM without saying "it's complicated" — in 3 sentences or fewer?
- [ ] Can you state what 11/11 PASS actually proves (and doesn't prove) in 2 sentences?

---

## Y-Axis Overshoot: Root Cause, Options Considered, and Final Decision

### What You See in the Visualizer

In Scenario 2 (FSM Nominal), the drone's Y position overshoots the fruit's lateral center at the start of the mission, drifts past it, then slowly corrects back. Without FSM (Scenario 1), this does not happen — Y tracks smoothly. This is not a random artifact; it has a precise physical cause.

### Root Cause — Step-by-Step

**The setup:**
- Drone starts at y = 0
- Fruit is at y_fruit = 0.30 m
- Initial Y error: e_y = 0.30 m (large step)

**The Y_ALIGN controller:**
```
Y_ALIGN gains:  kp_y=0.70,  kd_y=0.80,  ki_y=0.55
```

The integrator accumulates from the very first timestep:
```
u_I(t) = ki_y · ∫ e_y dτ = 0.55 × 0.30 × t   → grows at 0.165 rad/s
```

The anti-windup clamp `int_max_y = 0.18 rad` activates after:
```
time_to_clamp = 0.18 / (0.55 × 0.30) ≈ 1.1 seconds
```

Even clamped, the integral contributes 0.18 rad — which is **72% of the maximum roll command** (phi_ref_max = 0.25 rad). By the time the drone reaches y = 0.30 m, the integrator is already saturated and still pushing. Result: overshoot past y_fruit, then slow correction back.

**Why Without FSM it is clean:** Scenario 1 uses `_GAINS["APPROACH_FAST"]` for Y, which has `ki_y = 0`. No integrator, no wind-up, no overshoot. The drone reaches Y smoothly but may have small steady-state error under wind.

**Why X approach starts simultaneously (the architectural choice):** The FSM design runs Y_ALIGN concurrently with APPROACH_FAST from t=0. X does not wait for Y to settle. Y only gates the final HOLD_NEAR_FRUIT transition (X cannot enter HOLD until Y_HOLD is achieved). This concurrent design was chosen for mission speed — total time is minimised by parallelising the two axes. The visual Y overshoot is the cost of that choice.

---

### Three Fix Options Considered

#### Option 1 — Tighten Anti-Windup (`int_max_y`)

Current value: `int_max_y = 0.18 rad`

Reducing this reduces the maximum integral contribution and therefore limits overshoot. However there is a hard physics constraint:
```
To cancel 2N lateral wind:  phi_needed = F / (m·g) = 2 / (1.0 × 9.81) ≈ 0.20 rad
Integral must supply at least:  int_max_y ≥ 0.10 rad  (accounting for kp_y contribution)
```

The code comment states this explicitly:
```python
# Physics: to cancel 2N lateral wind → need ki_y·∫e_y dt ≥ F/(m·g) ≈ 0.10 rad.
```

So `int_max_y` can only be reduced from 0.18 → ~0.12 at most. This gives a ~20% reduction in overshoot but **does not address the root cause** — the dominant driver is ki_y=0.55, not the clamp ceiling.

**Verdict: insufficient impact, modest benefit, not worth the risk.**

#### Option 2 — Reduce `ki_y` from 0.55 to ~0.15

This directly reduces integrator aggression and would largely eliminate the overshoot. But ki_y was sized against the wind rejection requirement:
```
# At 5s accumulation with e_y≈0.05m: integral ≈ 0.25 m·s → ki_y_min ≈ 0.41
# ki_y=0.55 verified to converge within 15s on all 11 scenarios.
```

With ki_y = 0.15:
```
Need:    ki_y × ∫e_y dτ ≥ 0.10 rad
With:    e_y_residual ≈ 0.05 m  → integral grows at 0.05 m/s
Time:    0.10 / (0.15 × 0.05) = 13.3 seconds
```

The 15-second simulation window barely accommodates this — and only if residual error is exactly 0.05 m. Under 2N lateral wind (Scenario 4), the residual is larger, the integrator needs to work harder, and convergence is at risk. Reducing ki_y to 0.15 would likely **cause Scenario 4 (Wind Y = 2N) to FAIL**.

**Verdict: eliminates overshoot but breaks wind rejection. Unacceptable.**

#### Option 3 — Pre-Align Y Before Starting X Approach

Hold the drone at x = 0 (starting position) until Y_HOLD is first achieved, then release APPROACH_FAST normally. This completely eliminates the concurrent Y wind-up overshoot because the integrator saturates and settles before X motion begins.

Implementation: a `pre_align_y` flag in `ScenarioCfg` that overrides `x_ref = 0.0` each step until `y_in_hold = True`. Added as **Scenario 12** in the simulator for demonstration.

**Cost:** The drone wastes time hovering at the start while Y settles — total mission time increases. The Y_ALIGN settling time (with ki_y=0.55 and 0.30 m initial error) is approximately 2–4 seconds before Y_HOLD is achieved.

**Verdict: cleanest fix, but costs mission time. Use only when the visual Y path matters more than speed.**

---

### Final Decision — Keep Current Design + Explain

We kept `ki_y=0.55`, `int_max_y=0.18`, and concurrent X-Y alignment (the original design). Rationale:

1. **The overshoot is not a failure** — all 11 + 1 scenarios PASS. The drone still achieves Y_HOLD before entering HOLD_NEAR_FRUIT. The final fruit-reach position is correct.

2. **Options 1 and 2 trade a visual problem for a real safety problem** — weakening Y wind rejection risks actual mission failure under lateral wind.

3. **Scenario 12 proves the alternative exists** — we added a demo scenario that shows the pre-align strategy and explicitly demonstrates its time cost.

4. **The tradeoff is a design choice, not a bug** — being able to explain it is stronger than hiding it.

---

### One-Paragraph Interview Answer

> *"In the visualizer, Y overshoots the fruit's lateral centre during the initial approach. This happens because Y_ALIGN uses ki_y=0.55, which was sized to reject 2N lateral wind within the 15-second mission window — the integrator needs that aggressiveness to accumulate enough integral authority against 0.20 rad of required roll angle. The same ki_y that causes the 0.30 m initial step to overshoot is exactly what rescues the drone in Scenario 4. We investigated anti-windup tightening (insufficient impact — clamp is already near the physics minimum of 0.10 rad) and reducing ki_y (risks Scenario 4 failure). The only clean fix is pre-aligning Y before starting X approach, which we implemented as Scenario 12 as a demonstration. We chose to keep the original design because the overshoot is a deliberate tradeoff, not a bug — and the comparison between Scenarios 2 and 12 makes that tradeoff visible and explainable."*

---

*End of TEVEL Interview Study Guide — Content freeze. Do not edit without strong reason.*

---

## Project Requirements — What Was the Task?

### What is TEVEL?
TEVEL is a **real Israeli agri-tech company** that builds drones for autonomous fruit picking. This project is a **control systems interview exercise**: design and simulate a cascade PD/PID controller for a fruit-harvesting quadrotor.

### The Core Mission
The drone must approach a fruit on a tree, align precisely, and hold steady for picking — **without crashing into the fruit**.

```
Drone starts at x=0 → flies toward fruit at x=1.0m (lateral offset y=0.30m)
Spoon arm: L=0.5m (extends forward)
Fruit radius: 4 cm
```

---

### Hard Requirements (PASS/FAIL Criteria)

Every scenario must satisfy **all 3 conditions simultaneously**:

| # | Requirement | Value |
|---|---|---|
| 1 | **No crossing** — tip never penetrates fruit surface | `x_tip ≤ x_fruit − 4cm` always |
| 2 | **X settled at surface** — final tip error in safe band | `0 ≤ final_e_tip ≤ 2.4 cm` |
| 3 | **Y aligned** — lateral error within fruit radius | `|final_e_y| ≤ 4 cm` |

---

### Disturbance Robustness Requirements

Must pass **11 stress scenarios**:

| # | Scenario | What's tested |
|---|---|---|
| 1 | Baseline (No FSM) | Fixed gains work at all |
| 2 | FSM Nominal | FSM improves on baseline |
| 3 | Wind X = 2N, 3s | X-axis wind rejection |
| 4 | Wind Y = 2N, 3s | Y-axis wind rejection |
| 5 | Wind XY = 1.5N each | Combined axis disturbance |
| 6 | Torque disturbance = 0.30 N·m | Pitch torque rejection |
| 7 | Sensor noise + actuator saturation | Robustness to hardware limits |
| 8 | Assembly misalignment (10mm tip bias) | Model uncertainty |
| 9 | Heavy arm (0.30kg arm + 0.15kg payload) | Increased inertia I_eff |
| 10 | Discrete-time (20ms ZOH + 1-step delay) | Digital implementation |
| 11 | Discrete + Wind XY (2N each) | Worst-case combined |

**Baseline PD gets 7/11. Final PID+FSM must achieve 11/11.**

---

### Controller Architecture Requirements

| Requirement | Specification |
|---|---|
| **Cascade structure** | Inner attitude loop + outer position loop |
| **Inner loop** | Pure PD only (`ki_θ ≡ 0`) — must be overdamped (ζ ≥ 1) |
| **Inner bandwidth** | ωn = 10 rad/s → ωc ≈ 25 rad/s |
| **Inner Phase Margin** | ≥ 45° (nominal: 81°, with motor lag: ~47°) |
| **Outer Phase Margin** | ≥ 45° (nominal: 64°, with motor lag: ~48°) |
| **Cascade separation** | Outer bandwidth must be ≥ 2× below inner (ratio 2.64×) |
| **Wind rejection** | Integral must satisfy: `ki × ∫e dt ≥ F/(m·g) = 0.102 rad` |
| **No windup** | Anti-windup clamping: integral contribution ≤ 0.18 rad |
| **No torque spikes** | Gain blending at FSM transitions: 0.30s linear interpolation |
| **Fruit safety** | ABORT_RETREAT fires if tip crosses fruit surface + 10mm |

---

### Physical Constraints

| Parameter | Value | Reason |
|---|---|---|
| Max torque | 3.47 N·m | 4×1kgf motors, X-config, 0.25m arm |
| Max pitch/roll command | ±0.25 rad (~14.3°) | Mechanical / safety limit |
| Max wind test | 2 N | a = F/m = 1 m/s², steady-state lean = 0.102 rad |
| Vertical dip limit (real picking) | L·θ < 4 cm → θ < 0.08 rad | Tip must dip into fruit (analytical note only) |

---

### Modeling Scope — What's In / What's Out

| In scope | Out of scope (noted explicitly) |
|---|---|
| Planar X-Y horizontal control | Vertical (Z) altitude control |
| Linearized pitch/roll dynamics | Full 6-DOF nonlinear dynamics |
| RK4 integration at dt=1ms | Motor lag τ_m = 30ms (analytical extension only) |
| Discrete-time ZOH + delay (Scenarios 10/11) | Full digital implementation |
| Sensor noise (Scenario 7) | Full sensor fusion / Kalman filter |
| Static wind force | Turbulence / gusts |

---

### Reference Document
The reference paper is **Luukkonen (2011), "Modelling and Control of Quadcopter"** (Aalto University). It establishes the linearized quadrotor dynamics model this project uses. Key argument it supports: start with classical PD, then add integral only where needed for disturbance rejection.

---

## From Hard Requirements to Control Specs

> **Key insight:** Every control parameter in this project was *derived* from a physical constraint, not guessed.

---

### Requirement 1: No Crossing → Overshoot → ζ ≥ 0.707

The tip setpoint is placed **2 cm before** the fruit surface (`d_safe = 0.02 m`).  
If the tip overshoots by more than 2 cm past its setpoint, it hits the fruit → **FAIL**.

```
Tip travel (step size):  start (0.5 m) → setpoint (0.94 m) = 0.44 m
Max allowed overshoot:   d_safe = 0.02 m

%OS_max = (0.02 / 0.44) × 100% = 4.5%
```

From the standard 2nd-order overshoot formula:
```
%OS = exp(−πζ / √(1−ζ²)) × 100%

Solving for 4.5%  →  ζ ≥ 0.707
```

**This is exactly where the ζ ≥ 0.7 rule comes from in this project — directly from the safety constraint.**

---

### Inner vs Outer — Two Different ζ Choices

| Loop | ζ chosen | Reason |
|---|---|---|
| **Inner** (attitude θ) | **1.25** (overdamped) | Any attitude oscillation → tip oscillates → crossing risk. Zero overshoot mandatory. |
| **Outer** (position x) | **≈ 0.64** (from PM = 64°) | Inner damps it further; net tip OS stays within d_safe. |

Relationship between Phase Margin and damping ratio (valid for 30° < PM < 70°):
```
ζ ≈ PM / 100

Inner PM = 81°  →  ζ_inner ≈ 0.81+  (overdamped ✓)
Outer PM = 64°  →  ζ_outer ≈ 0.64   →  %OS on θ_ref ≈ 8%
```
Because the inner loop is overdamped, its 8% OS on `θ_ref` does **not** translate 1:1 to tip position — the inner loop absorbs it.

---

### Requirement 2: Settle Within 2.4 cm → ωn and Settling Time

Settling time (2% criterion for 2nd-order system):
```
ts ≈ 4 / (ζ · ωn)
```

Simulation is 18 s. Wind hits at t = 6 s and must be rejected by t ≈ 15 s → need ts ≤ 9 s at HOLD.

**Inner loop** (ωn = 10 rad/s, ζ = 1.25):

| Spec | Formula | Value |
|---|---|---|
| Rise time | tr ≈ 1.8/ωn | **~180 ms** |
| Peak time | tp = π/(ωn√(1−ζ²)) | N/A — overdamped, no peak |
| Settling time | ts ≈ 4/(ζ·ωn) | **~320 ms** |
| Overshoot | exp(−πζ/√(1−ζ²)) | **0%** (overdamped) |

**Outer loop** (ωc = 9.60 rad/s, ζ ≈ 0.64):

| Spec | Value |
|---|---|
| Settling time (nominal, no wind) | ts ≈ 4/(0.64 × 10.7) ≈ **0.58 s** |
| Settling time (HOLD, with ki_x = 0.163) | ts ≈ **7.7 s** (dominated by slow integrator pole near origin) |

The 7.7 s settling in HOLD fits inside the 9 s budget. This is why ki_x was tuned to 0.163 and not higher.

---

### Requirement 3: Wind Rejection → Why PD Fails → Integral Mandatory

Pure PD steady-state error under 2 N wind:
```
θ_ss = F_wind / (m · g · kp_x)

With kp_x = 0.266 (HOLD):  θ_ss = 2 / (2 × 9.81 × 0.266) = 0.383 rad

But θ_ref_max = 0.25 rad  →  SATURATES  →  drone drifts away  →  FAIL
```

**PD alone cannot reject 2 N wind. Integral is not optional.**

Integral sizing from physics:
```
Required lean to cancel wind:   F / (m·g) = 2 / (2×9.81) = 0.102 rad
Anti-windup clamp:              int_max = 0.18 rad   (≥ 0.102 rad, 76% margin)

ki_y sizing:  ki_y × ∫e_y dt ≥ 0.102 rad
At 5 s accumulation, e_y ≈ 0.05 m:  integral ≈ 0.25 m·s
→  ki_y_min = 0.102 / 0.25 = 0.408   →  chosen ki_y = 0.55 (margin)
```

---

### Requirement 4: Cascade Stability → Bandwidth Separation → ωn Ratio

For the inner loop to track the outer's reference without lag-induced instability:
```
Rule of thumb:   ωc_inner / ωc_outer ≥ 3×

Actual:   25.31 / 9.60 = 2.64×   (slightly below rule-of-thumb)
Validated by:   PM_outer = 64°  >  45°  ✓
```

If this ratio were < 2×, the inner loop would still be catching up when the outer changed the setpoint → oscillation or instability.

---

### Full Derivation Chain

```
HARD REQUIREMENT            →  CONTROL SPEC                  →  VALUE CHOSEN
────────────────────────────────────────────────────────────────────────────────
No crossing (d_safe = 2 cm) →  %OS ≤ 4.5%                   →  ζ_inner = 1.25 (0% OS)
                                                                  ζ_outer ≈ 0.64 (safe)

Settle ≤ 2.4 cm final       →  ωn_inner fast enough           →  ωn = 10 rad/s
                             →  ts_inner ≈ 320 ms              →  tracks outer setpoint cleanly

Mission time ≤ 18 s         →  ts_outer (wind) ≤ 9 s          →  ki_x = 0.163 (HOLD)
                                                                  ts = 7.7 s  ✓

Wind 2 N, no steady error   →  PD alone saturates/drifts      →  Must use PID in HOLD
                             →  ki sized: ki×∫e dt ≥ 0.102 rad →  int_max = 0.18 rad

Cascade stability           →  ωc_inner / ωc_outer ≥ 2.64×   →  PM_outer = 64°  ✓
                             →  PM ≥ 45° both loops            →  PM_inner = 81°  ✓
```

---

### One-Paragraph Interview Answer

> *"ζ ≥ 0.7 comes directly from the no-crossing constraint. The tip has only 2 cm of margin above its setpoint before it hits the fruit — that's 4.5% overshoot on a 44 cm step, which maps to ζ = 0.707. The inner loop was made overdamped at ζ = 1.25 to guarantee zero attitude oscillation: any pitch overshoot translates directly to tip overshoot, so we traded response speed for safety. The outer loop runs at ζ ≈ 0.64 (PM = 64°), which gives ~8% overshoot on the angle reference, but the overdamped inner loop absorbs it before it reaches the tip. Natural frequency ωn = 10 rad/s on the inner was sized so the inner settles in ~320 ms — fast enough that the outer loop sees a nearly ideal actuator. Everything traces back to a physical number: 4 cm fruit radius, 2 cm safety guard, 2 N wind, 3.47 N·m motor limit."*

---

---

## Resonance — How We Avoid It and Why We Accept ζ = 0.64

### What Is Resonance in a Control System?

Resonance = the system **amplifies** certain input frequencies instead of attenuating them.

For a 2nd-order closed-loop system, the resonance peak magnitude is:
```
Mr = 1 / (2ζ√(1−ζ²))    ← only exists when ζ < 0.707

ζ = 0.1  →  Mr = 5.03   (dangerous — 500% amplification)
ζ = 0.5  →  Mr = 1.15   (noticeable)
ζ = 0.64 →  Mr = 1.016  (1.6% — essentially nothing)
ζ ≥ 0.707→  Mr = 1.000  (resonance peak disappears completely)
```

---

### The 8 Layers of Resonance Prevention

**Layer 1 — Inner loop overdamped (ζ=1.25): eliminates resonance entirely**

Poles are real: s₁ = −5.0, s₂ = −20.0 (no imaginary part → no oscillation frequency).
Mr = 1.0 — Bode magnitude never rises above 0 dB. Pure low-pass filter on attitude commands.

**Layer 2 — Outer loop barely below threshold (ζ=0.64): negligible peak**

Mr = 1.016 = 0.14 dB — invisible on any real Bode plot. Technically a resonance frequency exists but it amplifies by only 1.6%.

**Layer 3 — Cascade separation (2.64×): prevents inter-loop resonance**

If ωc_outer ≈ ωc_inner, the outer loop drives the inner at its own natural frequency → inner rings.
```
ωc_inner = 25.31 rad/s,  ωc_outer = 9.60 rad/s  →  ratio = 2.64×
```
At ω=9.60 rad/s the inner has already rolled off past its natural frequency → outer sees inner as a flat gain block.

**Layer 4 — 0.30s gain blending at FSM transitions: prevents transient ringing**

Without blending: instant gain jump → impulsive torque → plant rings at ωn.
With 0.30s linear interpolation: low-pass filters the gain change at ~3.3 rad/s cutoff.
Since ωn_inner=10 rad/s > 3.3 rad/s, transitions cannot excite the plant resonance.
Exception: ABORT_RETREAT bypasses blending intentionally (safety emergency).

**Layer 5 — Anti-windup ±0.18 rad: prevents limit cycling**

Without anti-windup: error grows → integral winds up → θ_ref saturates → overcorrection → sustained oscillation at frequency set by the windup/unwind cycle.
The ±0.18 rad clamp keeps the integral below saturation while still providing enough lean to reject 2N wind (physics minimum = 0.102 rad).

**Layer 6 — Integral reset on FSM state change: prevents cross-state windup oscillation**

Stale integral from APPROACH_SLOW applied to TRANSITION_HOLD gives wrong initial θ_ref → transient overshoot → FSM retreats → re-enters → hunts between states.
Fix: `e_x_int = 0.0` on every state transition.

**Layer 7 — FSM hysteresis (4–5 cm dead bands): prevents state chattering**

Without hysteresis: at a 30 cm boundary, gains switch at ~10 Hz → effectively injecting a 10 Hz signal into the plant → resonance excitation.
Enter SLOW at 30 cm, exit at 35 cm → 5 cm dead band kills chattering.

**Layer 8 — Velocity gate (xd < 0.15 m/s): prevents macro oscillation**

High-speed entry into HOLD zone → overshoot → FSM retreats → re-approaches → oscillates around fruit.
Gate ensures the drone is already decelerating before committing to precision hold.

| Layer | Mechanism | Resonance prevented |
|---|---|---|
| 1 | ζ_inner = 1.25 | Inner resonance peak |
| 2 | ζ_outer = 0.64 | Outer peak (Mr=1.016, negligible) |
| 3 | 2.64× bandwidth separation | Inter-loop coupling |
| 4 | 0.30s gain blending | Transient ringing at FSM switches |
| 5 | Anti-windup ±0.18 rad | Limit cycling |
| 6 | Integral reset on transition | Cross-state windup oscillation |
| 7 | 4–5 cm hysteresis | Gain chattering |
| 8 | Velocity gate 0.15 m/s | Macro oscillation around setpoint |

---

### But ζ=0.64 < 0.707 — Doesn't That Mean We ARE at Resonance?

Yes — technically ζ=0.64 gives a resonance peak at:
```
ωr = ωn√(1−2ζ²) = 10.7 × √(1−0.82) = 10.7 × 0.425 ≈ 4.55 rad/s
Mr = 1.016  (0.14 dB)
```

And the step response **does** overshoot:
```
%OS_outer = exp(−πζ/√(1−ζ²)) × 100 = exp(−2.61) × 100 ≈ 7.3% on θ_ref
```

**But this overshoot never reaches the tip:**
```
Setpoint → [Outer ζ=0.64] → θ_ref (+7.3% OS) → [Inner ζ=1.25] → actual θ → tip
                                                         ↑
                                              overdamped: filters out the OS
```
The inner loop does not faithfully reproduce θ_ref overshoots — it smooths them.
Result: ~2–3% tip overshoot, within the 4.5% budget from d_safe.

---

### Why Not Design ζ_outer ≥ 0.707 From the Start?

To get ζ ≥ 0.707 requires PM ≥ 70°. Two options, both have costs:

**Option A — Reduce ωc_outer (slow down)**
```
Currently:   ωc_outer = 9.60 rad/s  →  PM = 64°  →  ζ = 0.64
For ζ=0.707: need PM = 70°          →  ωc ≈ 7 rad/s
Cost: rise time 0.58s → 0.8s, slower wind rejection, longer mission
```

**Option B — Increase kd_outer (more derivative → noise)**
```
Derivative = kd × ė  ←  differentiates error signal
Problem: amplifies motor vibration (~50 Hz), IMU noise, wind spikes
At some kd: noise torque > useful control torque → system unusable
```

**Why ζ=0.64 was the natural result:**
```
1. Inner bandwidth first:       ωc_inner = 25.31 rad/s
2. Cascade constraint:          ωc_outer < 25.31 / 2.64 ≈ 9.6 rad/s
3. PD + plant at ωc = 9.6:     PM = 64°  (emerges from physics)
4. PM = 64°:                    ζ ≈ 0.64  (no free parameter to push higher)
```

| Option | ζ_outer | Cost | Chosen? |
|---|---|---|---|
| Reduce ωc to 7 rad/s | 0.707 | Slower approach + wind rejection | ❌ |
| Increase kd | 0.707 | Noise amplification → torque chatter | ❌ |
| Accept ζ=0.64, inner absorbs OS | 0.64 | Mr=1.016, 7.3% OS on θ_ref only | ✅ |

**Design principle: Don't pay a cost to fix a problem that another layer already solves for free.**

---

### One-Paragraph Interview Answer — Resonance

> *"We prevent resonance at every level of the design. The inner loop is overdamped (ζ=1.25, real poles at −5 and −20), so it has no resonance frequency at all. The outer loop has ζ=0.64, which technically gives a resonance peak of Mr=1.016 (0.14 dB) — negligible in practice. The outer loop does overshoot θ_ref by ~7.3% on a step, but the overdamped inner loop absorbs this before it reaches the tip, giving only ~2–3% tip overshoot within the 4.5% budget. We didn't push ζ_outer above 0.707 because it would have required either slowing the approach or amplifying sensor noise — costs that were unnecessary given the cascade architecture already handles the residual. The other layers — gain blending, anti-windup, integral reset, FSM hysteresis, and velocity gates — close every other resonance pathway at the transition, nonlinear, and discrete-state levels."*

---

### One-Paragraph Interview Answer

> *"The task was to design a cascade PD/PID controller for TEVEL's fruit-harvesting drone — a system where the arm tip must reach within 4 cm of a fruit at 1.0 m range, align laterally within 4 cm, and never overshoot into the fruit. The hard constraint is the no-crossing rule. The challenge is that a simple PD can get the drone close in nominal conditions (7/11 scenarios pass), but under wind, misalignment, heavy payload, or digital delays, the integrator is essential for steady-state error rejection. We sized ki_x and ki_y from physics — the integral must accumulate enough roll/pitch command to cancel the wind force — then used an FSM to gate when integral is active, preventing windup during the fast approach phase."*

---

---

## Open-Loop vs Closed-Loop Bode — Stability vs Performance

### The Core Distinction

| | Open-Loop Bode | Closed-Loop Bode |
|---|---|---|
| **What it shows** | The loop gain L(jω) = C(jω)·G(jω) before feedback is closed | The transfer from reference to output: T(jω) = L/(1+L) |
| **Primary purpose** | **Stability analysis** | **Performance analysis** |
| **Key metrics** | Phase Margin (PM), Gain Margin (GM) | Bandwidth (−3 dB), resonance peak (Mr), phase lag |
| **When is system stable?** | CL is stable when PM > 0° (for minimum-phase systems) | CL poles land in LHP — system follows commands without oscillating |
| **What the phase tells you** | How close to −180° at crossover → how close to oscillation | How much phase lag the output has relative to input |

**One-liner:**
> OL Bode → *"How much safety margin do we have before closing the loop makes things unstable?"*  
> CL Bode → *"Now that we closed the loop, how well does it actually perform?"*

---

### Is Our Open-Loop System Unstable?

Short answer: **No — it is marginally stable, not unstable.**

The position plant is a **double integrator**:
```
G(s) = g / s²     (e.g., g = 9.81 m/s² for pitch → horizontal force)
```

Poles are at **s = 0, 0** — sitting exactly on the imaginary axis.

| Classification | Pole location | What happens | Example |
|---|---|---|---|
| **Unstable** | Re(s) > 0 — RIGHT half plane | Output grows exponentially, blows up | Inverted pendulum without control |
| **Marginally stable** | Re(s) = 0 — ON imaginary axis | Output drifts (integrates) but doesn't blow up | **Our double integrator** |
| **Stable** | Re(s) < 0 — LEFT half plane | Output decays to zero on its own | Mass-spring-damper |

**Physical meaning:**  
A drone with no control input doesn't explode — it *drifts*. A constant wind force → constant angular acceleration → continuously growing angle. Not exponential runaway, but unbounded drift. The plant cannot self-correct; it needs feedback to stabilize.

```
Double integrator poles on imaginary axis:

  Im(s)
   ↑
   |          ← no poles here (no RHP instability)
   |
---●---●------→ Re(s)
  s=0 s=0     ← two poles at origin (marginal stability)
   |
```

---

### What Phase Margin Actually Means for Our System

```
OL phase at crossover (ωc_outer = 9.6 rad/s):  φ = −116°
Instability boundary:                            φ = −180°
Phase Margin:                                    PM = 64°
```

**Interpretation:**  
We have 64° of buffer before the closed loop starts oscillating. If we added **extra phase lag** from delays, filters, or unmodeled actuator dynamics:

```
PM = 64°  →  add 64° lag  →  CL on verge of oscillation (marginally stable)
           →  add >64° lag →  CL goes UNSTABLE (poles into RHP)
```

This is why PM is a robustness metric — it tells you how much the real world can deviate from the model before things break.

| PM | Meaning | System behavior |
|---|---|---|
| PM < 0° | Already unstable in CL | Oscillates and diverges |
| PM = 0° | Marginally stable in CL | Sustained oscillation |
| PM = 30–45° | Minimum acceptable | Noticeable overshoot, low damping |
| **PM = 64°** | **Our outer loop** | **ζ ≈ 0.64, 7.3% OS — well controlled** |
| PM = 81° | Our inner loop | ζ ≈ 1.25, overdamped — no OS |
| PM > 90° | Very conservative | Sluggish but very robust |

**Relationship between PM and damping ratio (2nd-order approximation):**
```
ζ ≈ PM / 100    (rule of thumb for PM in degrees)

Outer: PM = 64°  →  ζ ≈ 0.64   ✓
Inner: PM = 81°  →  ζ ≈ 0.81   (exact: ζ=1.25, overdamped — approximation breaks down)
```

---

### The HOLD State — Conditional Stability (Triple Integrator)

When the FSM enters **HOLD_NEAR_FRUIT**, the controller switches from PD → PID, adding an integrator:

```
PD controller:   C(s) = kp + kd·s
PID controller:  C(s) = kp + kd·s + ki/s
```

This changes the open-loop TF:
```
PD states:   L(s) = (kp + kd·s) · g/s²     =  g·(kp + kd·s) / s²
                                                               ↑
                                                    DOUBLE integrator → phase starts at −180°

HOLD state:  L(s) = (kp + kd·s + ki/s) · g/s² = g·(ki + kp·s + kd·s²) / s³
                                                                            ↑
                                                    TRIPLE integrator → phase starts at −270°
```

**What triple integrator means on the Bode plot:**
```
Low frequency:   phase ≈ −270° (three integrators each contribute −90°)
At PD zeros:     phase rises steeply (zeros add phase lead)
At crossover:    phase crosses −180° TWICE — once going up, once going down
```

This is **conditional stability**: the system is stable at the designed gain, but would go **unstable if gain is reduced too much**:

```
        Phase
         ↑
  −90°  −|− − − − − − − − − − − − − − − − − −
         |         /‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\  ← phase rises through PD zeros
 −180°  −|− −●− − − − − − − − − − − − ●− − −  ← crosses −180° twice
         |  ↑                           ↑
         | too low gain               too high gain → unstable
         |     ↓
 −270°  −|  starts here (triple integrator)
         +−−−−−−−−−−−−−−−−−−−−−−−−→ frequency
                                          
  STABLE GAIN RANGE: between the two −180° crossings
  Our operating gain sits in this window → PM > 0° at our crossover
```

**Why we can still use PID despite conditional stability:**
1. The FSM only activates PID in HOLD state (fine positioning, low velocity)
2. Anti-windup limits ki contribution to ±0.18 rad — prevents gain build-up
3. Integral resets on FSM state change — prevents accumulated windup from PD phase entering with full gain
4. The designed crossover is well inside the stable gain window
5. Velocity gate (|ẋ| < 0.15 m/s) ensures drone is nearly stopped before HOLD activates

---

### Why OL Bode Doesn't Show Mr (Resonance Peak)

The resonance peak **Mr** only appears in the **closed-loop magnitude** |T(jω)|, not in the OL Bode:

```
Closed-loop TF (2nd order):  T(s) = ωn² / (s² + 2ζωn·s + ωn²)

|T(jω)| = 1 / √[(1 − r²)² + (2ζr)²]    where r = ω/ωn

         Peak occurs at:  ωr = ωn·√(1 − 2ζ²)    (only exists if ζ < 0.707)
         Peak magnitude:  Mr = 1 / (2ζ·√(1 − ζ²))
```

You can **predict** Mr from PM (because they're both driven by ζ), but you can't **see** it directly on the OL plot. You need to close the loop first.

```
PM → ζ → Mr:   PM=64° → ζ≈0.64 → Mr=1.016 (0.14 dB) — essentially flat
                PM=30° → ζ≈0.30 → Mr=1.75  (4.9 dB)  — noticeable peak
                PM=20° → ζ≈0.20 → Mr=2.55  (8.1 dB)  — dangerously large
```

| Plot | Shows Mr? | Use for |
|---|---|---|
| OL Bode (PM=64°) | ❌ No — only predicts it | Stability margin, design tool |
| CL Bode (Mr=1.016) | ✅ Yes — visible in magnitude | Performance validation |

---

### Summary — Four Key Statements

1. **OL is marginally stable** (double integrator, poles at s=0) — not unstable. Drifts, doesn't blow up.
2. **PM=64° means the CL is stable** with 64° of buffer before oscillation. PM > 0° → stable CL.
3. **HOLD state adds a third integrator** (PID) → conditional stability. Safe because FSM + anti-windup constrain the operating point.
4. **Mr only appears in CL Bode**. OL Bode lets you predict it from PM, but you close the loop to see it directly.

---

### One-Paragraph Interview Answer — OL vs CL

> *"We use open-loop Bode to analyze stability — specifically the phase margin and gain margin tell us how robust the system is to model uncertainty and delays. Our plant is a double integrator (marginally stable, poles at the origin), not an unstable plant. The PD outer loop gives PM=64°, which places the closed-loop poles safely in the left half-plane with ζ=0.64. The closed-loop Bode, by contrast, shows performance: bandwidth, resonance peak, and phase lag seen by the reference signal. Our outer CL has a resonance peak of Mr=1.016 (0.14 dB) — negligible. One subtlety: in HOLD state the PID adds a third integrator to the OL, creating a conditionally stable loop (phase starts at −270°, crosses −180° twice). We manage this with anti-windup, integral reset, and a velocity gate that ensures the FSM only enters HOLD when the drone is nearly stopped — keeping the operating point safely inside the stable gain window."*

---

---

## Plot Map — What Every Graph Shows and Why

There are 17 generated plots total. 9 are **essential** (use for interviews and presentation). 8 are backup/superseded.

---

### ✅ Essential Plots (9 total)

#### Group 1 — Time-Domain: "Does it actually work?"

| File | What it shows | Key numbers |
|---|---|---|
| `time_nominal_marked_metrics.png` | Tip approach under nominal conditions, with Tr/Ts/OS annotated | OS=0%, Tr=2.29s, Ts=4.38s ✅ |
| `time_wind_disturbance.png` | Approach under wind force — x position, θ, tip error | Settles within ±4 cm band ✅ |
| `time_torque_disturbance.png` | Joint torque disturbance hits mid-approach | θ oscillates, tip still settles ✅ |
| `time_saturation_noise.png` | Saturation + sensor noise, target = 1.2 m | Settles within band despite noise ✅ |

These are your **proof of requirements** — every interviewer/judge will ask for these.

#### Group 2 — Open-Loop Bode: "Is it stable? How much margin?"

| File | What it shows | Key numbers |
|---|---|---|
| `bode_outer_marked.png` | OL outer loop magnitude + phase, wc and PM annotated | **PM = 64°, ωc = 9.60 rad/s** |
| `bode_inner_marked.png` | OL inner loop magnitude + phase, wc and PM annotated | **PM = 81°, ωc = 25.31 rad/s** |

Purpose: **stability analysis**. OL is marginally stable (poles at s=0). PM tells you how much extra lag the CL can tolerate before oscillating.

#### Group 3 — Closed-Loop Bode: "How does it perform?"

| File | What it shows | Key numbers |
|---|---|---|
| `bode_cl_mag_phase.png` | 2×2 grid: CL magnitude + phase for inner and outer loops | Mr = 1.017 (0.14 dB), BW = 4.7 rad/s |
| `bode_resonance_annotated.png` | CL magnitude: inner (flat) vs outer (tiny peak) vs dangerous ζ=0.2 reference | Resonance at ωr = 4.08 rad/s, Mr = 1.016 |

Purpose: **performance analysis**. Mr only appears here, not on the OL Bode. Shows the resonance peak is negligible compared to a poorly-damped reference.

#### Group 4 — Root Locus: "Where do the poles land?"

| File | What it shows | Key numbers |
|---|---|---|
| `rl_cl_annotated.png` | Both loops on one plot: ζ contour lines, ωn circles, OL poles/zeros, CL design poles starred | Inner: real at −5, −20 / Outer: complex at −6.14 ± j7.39 |

Purpose: **design validation**. Shows that the chosen gain K places the poles exactly where theory predicts.

---

### 🗂️ Backup Plots (8 total — understand but don't present)

| File | Why it's backup |
|---|---|
| `time_nominal.png` | Duplicate of nominal run without annotations — the marked version is strictly better |
| `bode_outer.png` | Same OL outer Bode, no PM/ωc labels — superseded by `bode_outer_marked.png` |
| `bode_inner.png` | Same OL inner Bode, no labels — superseded by `bode_inner_marked.png` |
| `root_locus_inner_marked.png` | Single inner loop RL, older version — superseded by `rl_cl_annotated.png` |
| `root_locus_outer_marked.png` | Single outer loop RL, older version — superseded by `rl_cl_annotated.png` |
| `damping_pole_map.png` | Exploratory pole map (ζ=1.2, ωn=1.0) — not our design parameters, debugging artifact |

---

### The Story the 9 Essential Plots Tell (Interview Order)

```
Step 1: bode_outer_marked        → "OL is marginally stable; PM=64° guarantees CL stability"
Step 2: bode_inner_marked        → "Inner loop even more robust: PM=81°"
Step 3: rl_cl_annotated          → "CL poles land here: inner real (overdamped), outer complex (ζ=0.64)"
Step 4: bode_cl_mag_phase        → "CL performance: Mr=1.02, bandwidth=4.7 rad/s — clean"
Step 5: bode_resonance_annotated → "Resonance peak is 0.14 dB — invisible vs dangerous ζ=0.2 case"
Step 6: time_nominal_marked      → "In practice: 0% OS, Ts=4.4s — all requirements MET"
Step 7: time_wind_disturbance    → "Under wind: still settles ✅"
Step 8: time_torque_disturbance  → "Under torque hit: still settles ✅"
Step 9: time_saturation_noise    → "Under saturation+noise: still settles ✅"
```

**Rule of thumb:**
- Plots 1–2: OL → stability margin
- Plots 3–5: poles + CL → where we land and resonance
- Plots 6–9: time domain → proof it works in practice
