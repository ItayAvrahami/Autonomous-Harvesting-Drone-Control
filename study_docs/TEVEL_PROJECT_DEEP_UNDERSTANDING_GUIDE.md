# TEVEL Drone Project — Big-Picture Understanding, Intuition, and Memory Guide

> **What this document is:**
> A deep-understanding companion to the project. Not a Q&A drill sheet.
> Read this to *understand* the project — the physics, the control logic, the design choices, the honest limits.
> Read `INTERVIEW_STUDY_GUIDE.md` to *practice* answering questions about it.
>
> **How to use it:** Read end-to-end once for understanding. Skim §10–§11 before any
> interview. Every section ends with a bridge to the next so the project tells one coherent story.

---

## Table of Contents

1. [Project Essence — The One-Page Story](#1-project-essence--the-one-page-story)
2. [System Architecture — The Mental Map](#2-system-architecture--the-mental-map)
3. [Physics and Mechanics — What Is Actually Happening](#3-physics-and-mechanics--what-is-actually-happening)
4. [Controller Design Logic — Why It Was Built This Way](#4-controller-design-logic--why-it-was-built-this-way)
5. [Frequency Domain Intuition — Bode, Margins, and Bandwidth](#5-frequency-domain-intuition--bode-margins-and-bandwidth)
6. [Design Choices and Honest Tradeoffs](#6-design-choices-and-honest-tradeoffs)
7. [Results — What Was Proved and What Was Not](#7-results--what-was-proved-and-what-was-not)
8. [Key Numbers — Meaning, Not Memorization](#8-key-numbers--meaning-not-memorization)
9. [Failure Modes and Boundary Conditions](#9-failure-modes-and-boundary-conditions)
10. [Memory Hooks and Quick-Recall](#10-memory-hooks-and-quick-recall)
11. [Common Confusion Points — Disambiguations](#11-common-confusion-points--disambiguations)
12. [Broader Engineering Lessons](#12-broader-engineering-lessons)

---

## 1. Project Essence — The One-Page Story

### 1.1 What the Project Does

The TEVEL project designs and validates a **cascade PD/PID controller** for a drone carrying a rigid arm,
with the goal of precisely positioning the arm tip within **2.4 cm** of a fruit on a tree — close enough
for a harvesting end-effector to do its job.

The drone hovers in a 2D vertical plane. It tilts (pitches) to translate horizontally. The arm extends
from the drone body, so tip position depends on both drone COM position and pitch angle. The controller
must drive the drone to the correct horizontal and vertical position while rejecting wind disturbances
and physical parameter uncertainty.

### 1.2 The Core Engineering Challenge

This is not a simple position-control problem. Three things make it hard:

**Underactuation.** The drone has fewer independent actuators (thrust + net torque from rotors) than
degrees of freedom it needs to control (x, z, theta). You cannot independently command horizontal
position and pitch angle simultaneously. Instead, you tilt to translate — pitch is the *mechanism*
for horizontal motion, not just a nuisance.

**Coupling.** The tip is not at the COM. Its position is x_tip = x + L*sin(theta). So any pitch angle
error contributes directly to tip position error. Inner and outer loops are coupled through geometry.

**Disturbance rejection.** Wind pushes the drone horizontally. Under sustained wind, the controller must
pitch against the wind to hold position. That pitch then shifts the tip geometrically. There is an
irreducible tension between holding COM position (which the integrator does) and holding tip position
(which requires zero pitch, which requires zero wind).

### 1.3 What "Success" Means for This Project

Success is defined precisely:
- Tip error stays below **2.4 cm** across all 11 test scenarios
- Phase margin stays at or above **45 deg** for both loops
- The cascade separation ratio is at least roughly **2.5x** (inner bandwidth / outer bandwidth)
- Wind up to **2.0 N** is rejected without exceeding the tip-error threshold

The project achieves all four in simulation, under the planar/horizontal scope.

### 1.4 What the Project Does NOT Claim

This is equally important:
- No 3D dynamics modeled (no roll, yaw, or off-axis coupling)
- No hardware implementation or hardware-in-the-loop testing
- No sensor noise, actuator quantization, or real-time scheduling effects
- No flexible arm dynamics (arm is rigid by assumption)
- Motor lag is an **analytical extension**, not simulated in the RK4 plant
- The 11/11 PASS is a finite-time planar result, not a proof of converged steady-state operation
- The project is a **validated control study**, not a deployable system

### 1.5 The 90-Second Opener — Memorize This Version

> "We designed a cascade PD/PID controller for a drone-arm harvesting system, where the challenge is
> positioning a rigid arm tip to within 2.4 cm of a fruit despite wind disturbances and drone dynamics.
> The controller uses a fast inner loop to stabilize pitch attitude and a slower outer loop to control
> horizontal COM position, with a pre-subtracted arm-length offset so the outer reference accounts for
> arm geometry.
> We validated the design across 11 scenarios including wind gusts, payload changes, and discrete-time
> stress tests, achieving 11/11 PASS in planar simulation.
> Phase margins of 81 deg (inner, nominal) and 64 deg (outer) are well above the 45-degree floor; with
> analytical motor-lag extension, both remain just above 45 deg at approximately 46.7 deg and 47.9 deg.
> The project is a rigorous planar control study — not a deployment-ready system — with clear scope
> boundaries around 3D effects, hardware, and sensor realism."

> **→ Section 2** unpacks the architecture — how the loops connect, what the FSM is,
> and exactly what the RK4 simulation does and does not model.

---

## 2. System Architecture — The Mental Map

### 2.1 The Physical Plant

The plant is a 2D rigid-body system:

| Component | Symbol | Value | Role |
|-----------|--------|-------|------|
| Drone total mass | m | 1.0 kg | Translational inertia |
| Rotational inertia | I | 0.125 kg·m² | Resistance to pitch |
| Arm length | L | 0.5 m | Tip offset from COM |
| Hover thrust | F_hover | m·g = 9.81 N | Constant vertical thrust assumed |
| Motor time constant | tau_m | ~30 ms | Lag on torque response (analytical only) |

**Degrees of freedom:** x (horizontal), z (vertical), theta (pitch angle)  
**Actuators:** total thrust T (controls z, and via tilt, x); net torque tau (controls theta)  
**Underactuated:** 3 DOF, 2 effective control inputs.

### 2.2 The Cascade Controller Structure

```
x_ref (target COM, pre-offset from tip target)
    |
    v
[OUTER LOOP: PID on x-error]
    |--- kp_x * e_x
    |--- ki_x * integral(e_x)   <-- eliminates steady-state COM drift under wind
    |--- kd_x * d(e_x)/dt
    |
    v
theta_ref (desired pitch angle commanded to inner loop)
    |
    v
[INNER LOOP: PD on theta-error]
    |--- kp_theta * e_theta
    |--- kd_theta * d(e_theta)/dt
    |
    v
tau_cmd (torque command to rotors)
```

**Key property:** The outer loop commands a *desired pitch angle*, not a direct force. The inner loop
executes that pitch command quickly. From the outer loop's perspective, the inner loop is nearly
transparent — it appears to instantly achieve whatever pitch is requested.

### 2.3 The FSM Wrapper

The FSM (Finite State Machine) is **not** an AI or adaptive controller. It is a simple distance-based
mode scheduler with 3 states:

| State | Condition | Gain Tier | Purpose |
|-------|-----------|-----------|---------|
| APPROACH | distance > threshold_1 | Aggressive | Fast travel to target region |
| FINE | threshold_2 < dist < threshold_1 | Moderate | Precision slowing |
| HOLD | distance < threshold_2 | Gentle | Minimal vibration near fruit |

Each mode uses a **different set of linear PD/PID gains**. The linear control assumption holds within
each mode. The FSM just decides which mode is active.

**Remember:** The FSM is a *scheduler*, not an adaptive or intelligent controller. Within each mode, the system is fully LTI and Bode analysis applies without modification.

### 2.4 The RK4 Simulation Engine

The simulation integrates the nonlinear equations of motion using **4th-order Runge-Kutta** at
Ts_inner = 1 ms. It includes:
- Full nonlinear EOM (no linearization in the simulation)
- Wind disturbance (constant or gust profiles)
- Payload variation
- Cascade controller with FSM

It does **NOT** include:
- Motor lag (tau_m = 30 ms is analyzed separately, analytically)

**Key:** Every phase margin and gain margin stated for the motor-lag case is an *analytical*
robustness extension, not a re-run of the simulation. The 11/11 PASS was earned on the nominal plant.
- Sensor noise
- Actuator saturation (soft limits only)
- Flexible arm dynamics
- 3D dynamics

### 2.5 The Analysis Chain

```
Design phase:       Choose gains → compute transfer functions (linearized model)
                         |
Frequency analysis: Bode plots → measure PM, GM, crossover frequencies
                         |
Simulation:         Run 11 scenarios with full nonlinear RK4 → check tip error < 2.4 cm
                         |
Robustness:         Analytical motor-lag extension → verify PM stays above 45 deg
                         |
Sensitivity:        Vary inertia ±60%, mass ±50% → check PM stays above floor
```

Each layer adds confidence. Each layer also has its own assumptions and scope.

### 2.6 Full System Diagram (Text)

```
[FRUIT TARGET]
     |
     | tip_ref (geometric target)
     v
[REF GENERATOR]  x_ref = x_tip_target - L  (pre-subtract arm length for COM offset)
     |
     | x_ref
     v
+----+----+
|  OUTER  |  PID on (x_ref - x_COM)
|  LOOP   |  → outputs theta_ref
+----+----+
     |
     | theta_ref
     v
+----+----+
|  INNER  |  PD on (theta_ref - theta)
|  LOOP   |  → outputs tau_cmd
+----+----+
     |
     | tau_cmd, T_thrust (held near hover value)
     v
+----+----+
|  PLANT  |  Nonlinear 2D drone dynamics (RK4 at 1 ms)
|  (EOM)  |  states: x, z, theta, x_dot, z_dot, theta_dot
+----+----+
     |
     | x, theta (state feedback — perfect state knowledge assumed)
     |         +--> x_tip = x + L*sin(theta)  [geometric output, not fed back directly]
     |
     +------> [OUTER LOOP] (x feedback)
     +------> [INNER LOOP] (theta feedback)

Wind enters: horizontal force F_wind/m added to x_ddot equation
```

> **→ Section 3** digs into the physics — why tilting moves the drone horizontally,
> what the wind does step by step, and where the COM-vs-tip distinction originates.

---

## 3. Physics and Mechanics — What Is Actually Happening

### 3.1 Translational Dynamics

```
x_ddot = (T/m) * sin(theta) + F_wind/m
z_ddot = (T/m) * cos(theta) - g
```

**What each term means:**
- `(T/m)*sin(theta)` — horizontal acceleration from thrust; you tilt to translate
- `F_wind/m` — wind pushes the drone horizontally (the disturbance input)
- `(T/m)*cos(theta)` — vertical component of thrust holding the drone up
- `-g` — gravity pulling it down

At hover: T = m·g, theta = 0, z_ddot = 0. Any tilt from hover creates horizontal motion.

**Remember:** You don't push the drone sideways. You *tilt* it so thrust has a horizontal
component. This is why pitch is the actuator for horizontal motion, not a nuisance.

**After small-angle approximation** (sin θ ≈ θ, cos θ ≈ 1):
```
x_ddot ≈ (T/m)*theta + F_wind/m    (linear in theta — suits controller design)
z_ddot ≈ 0                          (vertical is decoupled from horizontal)
```

This is the linearized model used for Bode analysis and gain design.

### 3.2 Rotational Dynamics

```
theta_ddot = tau_net / I
```

where `tau_net = tau_cmd - tau_disturbances`

**In the simplified model:**
- Arm gravity torque (arm weight creating moment about drone COM) is treated as a bounded disturbance
- Wind torque effects are folded into the disturbance model
- The controller primarily balances `tau_cmd` against the rotational inertia I = 0.125 kg·m²

**Physical picture:** The drone is like a rigid body on a frictionless pivot. The rotors create torque;
inertia resists it. Larger I means slower angular response. Larger kp_theta tightens pitch response.

### 3.3 Small-Angle Approximation — When It Holds, When It Breaks

**Why used:** Linearizing sin(theta) ≈ theta turns the nonlinear EOM into linear ODEs, enabling
classical Bode/root-locus analysis. Without this, PM and GM are not directly computable.

**Validity range:** |theta| < ~15 deg. Error in sin(theta) vs theta is < 1% up to ~10 deg,
growing to ~4% at 15 deg.

**When it breaks:**
- Large steady-state wind forces require large pitch to balance → theta grows → approximation degrades
- Aggressive maneuvers push theta large transiently
- The validity plots in `outputs/validity/` show the actual sensitivity envelope

**Important:** The simulation uses the exact nonlinear EOM (no approximation). So the simulation
naturally captures moderate nonlinearity. The Bode analysis uses the linearized model — the gap
between these two is a known limitation, assessed via the validity plots.

**Fast answer** (if asked "does small-angle hold?"):
> "It holds for |theta| < ~15°. Wind up to 2 N gives theta_ss ≈ 11.5° — within the valid range.
> The simulation uses the full nonlinear EOM regardless, so simulation results don't depend on the approximation."

### 3.4 Pitch-Position Coupling — Why Tilting Moves the Tip

Tip horizontal position:
```
x_tip = x_COM + L * sin(theta) ≈ x_COM + L * theta  (small angle)
```

**Physical meaning:** Even if the COM is exactly at x_ref, any nonzero pitch displaces the tip
horizontally by L·theta. For L = 0.5 m and theta = 11.5 deg (2 N wind case):

```
Simplified reach shortfall (pure geometry, horizontal component only):
  shortfall = L * (1 - cos(theta_ss)) = 0.5 * (1 - cos(11.5°)) ≈ 1.0 cm

Full steady-state tip error (includes reference-offset geometry, see §7.3):
  shortfall_full ≈ 2.49 cm  ← the number to cite when explaining the wind limit
```

> **Why two numbers?** The 1.0 cm is the pure geometric reach shortfall from cos(theta).
> The 2.49 cm is the converged steady-state tip error calculated from the full geometry of
> the COM reference, arm length, and pitch angle together. The 2.49 cm is the operationally
> meaningful bound — it is the one that exceeds the 2.4 cm pass criterion.

**Consequence:** Zero tip error requires zero pitch, which requires zero wind. This is the
fundamental limitation of a controller that drives COM (not tip) to a fixed reference.

### 3.5 Arm Geometry and the x_ref Pre-Offset

The outer loop regulates x_COM, not x_tip. The reference is pre-offset:
```
x_ref = x_fruit_target - L
```

This is exact when theta = 0 (no wind). With wind (theta_ss ≠ 0), the arm's horizontal reach
is L·cos(theta_ss) < L, so the actual tip falls short by L·(1 - cos(theta_ss)).

**In code (tevel_extended_sim.py) — these two lines are the root of the COM-vs-tip story:**
```python
x_ref_hold = x_tip_target - p.L          # assumes arm horizontal (theta = 0)
e_x_int += (x_ref_hold - x) * p.dt       # integrates COM position error, NOT tip error
```

The integrator drives **COM position error** to zero. Tip error is the residual geometric shortfall.
When theta ≠ 0, the arm no longer reaches as far — and the integrator cannot see that.

### 3.6 Wind Disturbance — What It Really Does to the Loop

**Step 1:** Wind force F_wind enters as x_ddot = ... + F_wind/m. Drone begins to drift horizontally.

**Step 2:** Outer loop position error grows. Proportional term responds immediately but cannot hold
steady state. Integral term begins accumulating.

**Step 3:** Integral builds a growing theta_ref command. Inner loop tilts the drone into the wind.

**Step 4 (steady state):** Integral has accumulated enough to command theta_ss such that the
horizontal thrust component exactly cancels the wind:

```
(T/m) * theta_ss = F_wind/m  →  theta_ss = F_wind / T = F_wind / (m·g)
```

For F_wind = 2 N: theta_ss = 2/9.81 ≈ 11.5 deg

**Steady-state result:** COM error = 0 (integrator succeeded). Pitch = 11.5 deg (necessary to
hold position). Tip shortfall = L·(1 - cos(11.5°)) ≈ 1.0 cm (simplified) to 2.49 cm (full geometry).

**Remember:** The integrator is *perfectly successful at its job* — it drives COM error to zero.
The tip shortfall is not a control failure. It is a geometric consequence of needing to pitch
into the wind to hold position. You cannot eliminate it without changing what the loop closes on.

### 3.7 Gravity Torque and the Arm

If the arm has nonzero mass:
```
tau_gravity_arm ≈ -m_arm * g * (L/2)    (constant bias torque, small-angle approximation)
```

This constant offset torque must be overcome by the inner PD controller. A PD controller cannot
eliminate a constant torque bias (it is type-0 in the torque channel). The result is a small
constant pitch bias, which is small enough to be acceptable without an inner integral.

### 3.8 What the Model Leaves Out

| Omission | Physical Effect | Significance for This Study |
|----------|----------------|----------------------------|
| 3D dynamics | Roll, yaw, gyroscopic coupling | High for real deployment |
| Flexible arm | Vibration modes above control BW | Medium |
| Motor dynamics in sim | Torque lag | Handled analytically |
| Sensor noise | State estimate error | Medium for hardware |
| Rotor aerodynamics | Blade flap, gyro effects | Low at low speeds |
| Actuator saturation | Clipping of large commands | Low in hover regime |
| Ground effect | Modified thrust near surfaces | Low (assumes clear airspace) |

> **→ Section 4** explains why cascade control is the right response to this physics,
> why inner uses PD and outer uses PID, and how the gains were actually chosen.

---

## 4. Controller Design Logic — Why It Was Built This Way

### 4.1 Why Cascade Control (Not a Single Loop)

**The single-loop alternative:** A single controller directly commanding torque (or thrust vector)
to regulate tip position.

**Why it fails:** The drone is underactuated. You cannot independently control x and theta with
a single path — pitch and horizontal position are coupled. A single loop trying to regulate tip
directly has no clean way to separate the fast attitude dynamics from the slow position dynamics.

**Why cascade works:**
1. Inner loop stabilizes theta very quickly → drone acts like a reliable pitch actuator
2. Outer loop commands desired pitch (not torque) → simple, decoupled position control
3. From the outer loop's perspective: "I ask for 5° pitch, I get 5° pitch, reliably and fast."

**The bandwidth separation rule:** This abstraction holds only if the inner loop is much faster.
If inner and outer speeds are similar, inner dynamics contaminate the outer loop's plant model,
breaking the cascade assumption. Textbook: at least 3–10× separation. This project: 2.64×.

**Remember:** The cascade assumption is: *inner loop looks like unity gain to the outer loop.*
Every aspect of the design — separation ratio, inner PM, inner bandwidth — exists to keep
that assumption valid.

### 4.2 What the Inner Loop Actually Does

Inner PD controller:
```
tau_cmd = kp_theta * (theta_ref - theta) - kd_theta * theta_dot
```

**kp_theta = 12.5 (angular spring):** Creates restoring torque proportional to pitch error.
Think of it as a stiff spring pulling the drone back to the commanded angle.

**kd_theta = 3.125 (angular damper):** Damps out overshoot. Without it, the drone overshoots
every pitch command and oscillates. With it, the response is critically damped (zeta ≈ 1.0).

**No integral in the inner loop:** Intentional. An inner integral would eliminate constant torque
bias (arm gravity) but would slow the inner loop and add phase lag, reducing PM. The arm gravity
bias is small enough to tolerate as a constant offset.

**Physical result:** The inner loop makes the drone a self-stabilizing platform. Kick the pitch;
it snaps back. Command a new pitch; it tracks precisely and quickly.

**Fast answer** (if asked "what does the inner loop do?"):
> "It converts pitch-angle commands into reliable pitch actuation. From the outer loop's perspective,
> the drone becomes a pitch-angle servo. The inner PD provides the spring (kp) and damper (kd).
> No integral — we tolerate the tiny arm-gravity bias to keep the loop fast."

### 4.3 What the Outer Loop Actually Does

Outer PID controller:
```
theta_ref = kp_x * e_x + ki_x * e_x_int - kd_x * x_dot
where e_x = x_ref - x,   e_x_int += e_x * dt
```

**kp_x (position spring):** Immediate response to position error. Creates a restoring pull
toward x_ref via pitch. Cannot hold position under persistent wind alone (type-0 behavior).

**ki_x (position memory):** Integrates position error over time. Builds up until the drone
pitches hard enough into the wind to hold COM position. This is the wind-rejection mechanism.
Gives type-1 behavior: zero steady-state COM error under constant disturbance.

**kd_x (position damper):** Prevents overshoot when approaching the target. Especially important
with the FSM APPROACH → FINE transition, where the drone may be moving quickly.

### 4.4 PD Inner / PID Outer — Steady-State Error Analysis

**This is the most important table for understanding the control architecture. Know it cold.**

| Loop | Controller | Plant disturbance type | Steady-state error |
|------|-----------|----------------------|-------------------|
| Inner | PD (type 0 in torque) | Constant torque bias (arm gravity) | Small constant theta bias — acceptable |
| Outer | PID (type 1 in force) | Constant force (wind) | Zero COM position error |

**Critical distinction:** PID outer gives zero **COM** error. The tip error is NOT zero under wind
(due to pitch-geometry coupling). This is the honest limit of the control architecture.

**Fast answer** (if asked "does the integrator solve tip error under wind?"):
> "No. It eliminates *COM position error*. Tip error persists because steady-state pitch creates
> a geometric shortfall that is outside the feedback loop. This is a known, honest boundary."

### 4.5 Why These Specific Gain Values?

The gains were found via **Nelder-Mead optimization** (`tevel_fsm_tuning.py`) over a 15-parameter
space with Bode-based constraints as soft penalties:
- PM ≥ 45 deg for both loops
- Cascade ratio ≥ 2.5×
- Tip error < 2.4 cm across all validation scenarios

**kp_theta = 12.5, kd_theta = 3.125:**
- Natural frequency omega_n ≈ sqrt(kp_theta / I) = sqrt(12.5/0.125) = 10 rad/s
- Damping: 2*zeta*omega_n = kd_theta/I → zeta = 3.125/(2*10*0.125) = 1.25 (slightly overdamped)
- PD zero location: s = -kp_theta/kd_theta = -4 rad/s
- This zero at s = -4 is the key: it adds phase lead that keeps PM infinite even with motor lag

**The 4:1 ratio (kp/kd = 4):** Sets the zero at omega = 4 rad/s. Since the gain crossover is at
25.31 rad/s, the zero is well below crossover — it contributes positive phase throughout the
control bandwidth, more than compensating the motor lag phase loss.

**Key insight:** The zero at s = −4 is the single most important structural feature of the inner
loop design. It is what makes GM = ∞ and keeps PM above 45° even with motor lag. If someone asks
*why doesn't motor lag destabilise the design?* — the answer is: the PD zero compensates it.

### 4.6 Why Multiple Gain Tiers / The FSM

**The problem:** A single gain set cannot simultaneously be:
- Aggressive enough for fast approach (large kp → fast position response)
- Gentle enough for precision near the fruit (small kp → no overshoot or oscillation)

**The solution:** 3 pre-scheduled gain tiers based on distance to target:
- APPROACH: high gains (fast travel)
- FINE: medium gains (controlled deceleration)
- HOLD: low gains (steady precision)

**Why not adaptive control?** Adaptive control continuously updates gains based on observed signals.
More powerful, but: harder to analyze (Bode margins apply to LTI systems, not adaptive ones),
harder to certify, and not necessary for this scope. The FSM is simpler, fully analyzable per mode,
and sufficient for the 11 defined scenarios.

### 4.7 Why the FSM Does Not Violate Linear Control

Each FSM mode is a fixed-coefficient, linear time-invariant PD/PID controller. The FSM is a
*scheduling* logic, not a gain-adaptation mechanism. Within each mode, the system is LTI and
Bode analysis applies.

**Honest caveat:** Formal switching stability (e.g., dwell-time conditions or Lyapunov analysis
for switched systems) was not conducted. Simulation empirically confirms stability through all
transitions. Formal analysis is a known scope boundary.

### 4.8 Why 45 Degrees as the PM Floor?

Engineering convention, with sound physical reasoning:

| PM | Damping ratio (approx) | Behavior |
|----|------------------------|---------|
| 90 deg | ~1.0 (overdamped) | Very slow, very safe |
| 60 deg | ~0.7 | Well-damped, practical |
| 45 deg | ~0.4 | Moderate oscillation acceptable |
| 30 deg | ~0.22 | Significant oscillation, risky |
| 0 deg | 0 (marginally stable) | Sustained oscillation |

45 deg is the "balanced" floor: enough margin to absorb motor lag, delays, and model error while
still allowing a reasonably responsive design. Industry standard in many aerospace/robotics systems.

> **→ Section 5** gives the frequency-domain language for all of these design choices —
> what PM and GM really mean, why GM = ∞, and how motor lag shifts the crossover.

---

## 5. Frequency Domain Intuition — Bode, Margins, and Bandwidth

### 5.1 Phase Margin — Physical Intuition

**Formal definition:**
```
PM = 180° + ∠L(j·ωc),   where |L(j·ωc)| = 1  (gain crossover)
```

**The cliff analogy:**
> Imagine the system is standing on a cliff. The cliff edge is pure oscillation (phase = −180°).
> PM is how many degrees of phase you are from the edge.
> A disturbance (motor lag, time delay) pushes you toward the edge.
> If it pushes more than PM degrees, you fall off — the loop oscillates.

**Why 81° feels very safe:** 81° is a large distance from the cliff. Motor lag costs ~34° at
the new crossover, landing you at ~47°. You're still 2° above the 45° floor — tight but valid.

**In time domain:** PM ≈ 45° corresponds to closed-loop damping ratio zeta ≈ 0.4 (slightly
underdamped step response). PM ≈ 60° → zeta ≈ 0.6 (well-damped). PM ≈ 81° → zeta ≈ 1.0 (critically
damped).

**Fast answer** (if asked "what does phase margin mean physically?"):
> "It's the distance, in degrees of phase, between the current loop and the threshold of
> sustained oscillation. Higher PM means more robustness budget for unmodeled delays,
> lag, and model error. At 45° the response has some overshoot; at 81° it's critically damped."

### 5.2 Gain Margin — Why This Loop Has Infinite GM

**Formal definition:** GM = 1/|L(j·ω_pc)| where ω_pc is the phase crossover (∠L = −180°).
If the phase never reaches −180°, there is no phase crossover → GM = ∞.

**Why GM = ∞ for the inner loop (even with lag):**

Open-loop transfer function with first-order motor lag:
```
L(s) = 25(s + 4) / [s²(0.03s + 1)]
```

Phase of L at frequency ω:
```
∠L(jω) = arctan(ω/4) - arctan(0.03ω) - 180°
```

The key inequality: `1/4 = 0.25 > 0.03 = τ_m` for all ω > 0.

Therefore `arctan(ω/4) > arctan(0.03ω)` always.
Therefore `∠L(jω) > −180°` for all finite ω.
Therefore: **no phase crossover → GM = ∞**.

**The proof in one line:** `1/4 > 0.03` (zero frequency < lag frequency) → PD zero dominates → phase stays above −180°.

This is confirmed numerically by sweeping ω from 0 to 10,000 rad/s and verifying the phase
never reaches −180°.

**Physical meaning:** No matter how much you increase all gains (multiply L by any K > 0), the
loop will not go unstable due to a phase-crossover instability. The PD zero at s = −4 provides
enough phase lead to permanently prevent a −180° crossing.

**Important caveat:** This holds for the assumed first-order lag model. A higher-order motor model
or additional transport delays could add a −180° crossing and create a finite GM.

**Fast answer** (if asked "how can GM be infinite if there's motor lag?"):
> "The PD zero at s = −4 adds phase lead that exceeds the motor-lag phase loss at every frequency.
> Specifically, 1/4 > tau_m = 0.03 ensures arctan(omega/4) > arctan(0.03·omega) for all omega > 0.
> So phase never reaches −180°, meaning there's no gain crossover and therefore no finite GM."

### 5.3 Bandwidth — What It Sets in the Time Domain

The gain crossover frequency ω_c sets the approximate speed of the closed-loop response:

| Quantity | Approximation | Inner | Outer |
|---------|--------------|-------|-------|
| ω_c (crossover) | — | 25.31 rad/s | 9.60 rad/s |
| Rise time t_r | ≈ 2.2 / ω_c | ~87 ms | ~229 ms |
| Settling time | ≈ 4 / (ζ·ωn) | ~160 ms | ~400 ms |

**Why this matters:** The inner loop takes ~87 ms to respond. The outer loop takes ~229 ms.
For the cascade to work, the inner must "look settled" to the outer. With 2.64× separation,
the inner loop is 2.64× faster — workable but tighter than the 3–10× textbook ideal.

### 5.4 Bandwidth Separation — Why Inner Must Be Much Faster Than Outer

**The physics of the cascade assumption:**
The outer loop was designed assuming the inner loop is a perfect unity-gain block (instant pitch
tracking). The inner loop's own dynamics — its poles, bandwidth, phase — are NOT in the outer
loop's design model.

If the inner loop is too slow:
- Its poles interact with the outer loop's dynamics
- The outer loop's assumed plant model is wrong
- Overall system may oscillate or be difficult to stabilize

**Rule of thumb:** 3× to 10×. Below 3× you start to see inner-outer interaction. This project
is at 2.64×, which is why the outer PM is verified carefully and simulation evidence is cited.

### 5.5 How to Read the Project's Bode Plots

When examining `outputs/plots/bode_inner_marked.png` and `bode_outer_marked.png`:

| What you see | What it means |
|--------------|---------------|
| Gain plot crossing 0 dB | Gain crossover ω_c — read off the frequency (25.31 or 9.60 rad/s) |
| Phase at ω_c | PM = 180° + this phase value |
| Phase starts near −180° | Normal for double-integrator plant (pitch with no restoring torque) |
| Phase rises near ω = 4 rad/s | PD zero adding phase lead — this is what saves the inner loop |
| Phase gradually falls at high ω | Motor lag (if shown) or natural rolloff |
| Phase never hits −180° | GM = ∞ visually confirmed |

### 5.6 Motor Lag — What It Does to the Bode Plot

Adding first-order lag `G_motor(s) = 1/(0.03s + 1)`:

**On the gain plot:**
- Attenuates by 20 dB/decade above ω = 1/τ_m = 33 rad/s
- The 0 dB crossing moves LEFT (to lower ω) — gain is smaller at high frequencies

**On the phase plot:**
- Adds negative phase −arctan(ω·τ_m) at each frequency
- The phase deficit grows with ω

**Net effect on PM:**
- Gain crossover shifts from 25.31 to ~21.4 rad/s (because lag reduced gain)
- At the new crossover, lag penalty = arctan(21.4 × 0.030) = arctan(0.642) ≈ 32.7°
- PM = 81° − 32.7° − (small correction for crossover shift effect) ≈ **46.7°**

### 5.7 The Correct PM Calculation With Lag — Get This Right

**Wrong (naive) method — do not use:**
```
PM_naive = PM_nominal - arctan(ω_c_nominal × τ_m)
         = 81° - arctan(25.31 × 0.030)
         = 81° - arctan(0.759)
         = 81° - 37.2°
         = 43.8°    ← INCORRECT (ignores crossover shift)
```

**Correct method:**
```
Step 1: Add lag to L(s): L_lag(s) = L(s) × 1/(0.03s + 1)
Step 2: Find new 0 dB crossing: |L_lag(jω)| = 1 → ω_c_new ≈ 21.4 rad/s
Step 3: Evaluate phase of L_lag at ω_c_new:
        ∠L_lag(j×21.4) = arctan(21.4/4) - arctan(0.642) - 180°
                        = 79.4° - 32.7° - 180° = -133.3°
Step 4: PM = 180° - 133.3° = 46.7°    ← CORRECT
```

**Why it matters:** 43.8° is below the 45° floor. 46.7° is above it. The project conclusion
changes: the design passes the PM requirement analytically, even with motor lag.

> ❌ **Wrong:** "PM with motor lag = 43.8°" — naive subtraction ignores crossover shift.
> ✅ **Correct:** "PM with motor lag ≈ 46.7°" — crossover shifts to ~21.4 rad/s; lag penalty there is only ~32.7°.

If an interviewer asks about motor-lag PM and you say 43.8°, you are simultaneously (a) using
the wrong method and (b) claiming the design fails its own spec. Both are bad. Say 46.7°.

### 5.8 Sampled-Data Penalties — What the Ts = 20 ms Scenario Tests

A digital controller with sample period Ts introduces an equivalent delay of approximately Ts/2
(zero-order hold) plus computational delay (~Ts/2). Total: ~Ts phase penalty.

Phase penalty: `φ_Ts ≈ ω_c × Ts × (180°/π) degrees`

| Ts | Penalty at ω_c = 21.4 rad/s | PM remaining (with lag) | Status |
|----|---------------------------|------------------------|--------|
| 1 ms (actual) | ~1.2° | ~45.5° | ✅ Passes |
| 5 ms | ~6.1° | ~40.6° | ❌ Below floor |
| 20 ms | ~43.5° (detailed) | ~3.2° | ❌ Marginal |

**What Section §A.6.2 is:** A Ts = 20 ms **bounding stress-test**, not the actual implementation.
The actual inner loop runs at Ts_inner = 1 ms where the penalty is ~2.17° — negligible.

The 20 ms analysis answers: "How large could Ts get before the design breaks?" Answer: already
very marginal at 20 ms. This validates the choice of 1 ms runtime.

> **→ Section 6** translates all these frequency-domain constraints into the actual design decisions:
> why planar scope, why 2.64× is accepted, why analytical lag extension is valid.

---

## 6. Design Choices and Honest Tradeoffs

Every design choice in this project reflects a deliberate tradeoff — not a compromise forced by
time, but a reasoned decision with explicit criteria. Know the tradeoff for each one.

### 6.1 Planar-Only Scope

| What you gain | What you give up |
|---------------|-----------------|
| Clean 2D EOM — fully tractable | No roll/yaw/gyroscopic coupling |
| Standard SISO Bode tools apply directly | No 3D disturbance modeling |
| Rigorous 11-scenario validation suite | Cannot claim 3D generality |
| All results are internally consistent | Real drones operate in 3D |

**Defense:** A 2D model captures the dominant dynamics for hover-to-target horizontal maneuvering.
It enables rigorous design and validation within the defined scope. 3D extension is the natural
next step, not a flaw in the current work.

### 6.2 Fixed Linear Model for Design

| What you gain | What you give up |
|---------------|-----------------|
| Bode/RL analysis, PM/GM are well-defined | Valid only near hover equilibrium |
| Superposition holds (analyze one disturbance at a time) | Large-angle behavior uncharacterized |
| Classical design tools fully applicable | Linear model misses saturation and nonlinear coupling |

**Mitigation:** Gains are designed on the linear model. Validation uses full nonlinear RK4 simulation.
This is standard practice. The gap: Bode margins computed on linear model; actual nonlinear margins
are not directly computed.

### 6.3 2.64× Cascade Separation vs the 3× Rule of Thumb

**Tradeoff:**
- Higher cascade ratio → slower outer loop → less responsive position control
- Lower cascade ratio → faster outer loop → tighter inner-outer interaction → potential instability

**Why 2.64× was accepted:**
1. Outer PM = 64° (well above 45° floor — outer loop itself is robust)
2. Simulation: 11/11 PASS (empirical stability and performance confirmed)
3. The 3× guideline is a rule of thumb, not a fundamental stability condition

**Framing:** "Our 2.64× ratio is below the 3× guideline. We accept this because both loops
individually pass the 45° PM floor and simulation validates overall system stability and performance."

**Fast answer** (if challenged on 2.64× < 3×):
> "The 3× rule is a guideline to ensure the inner loop looks settled to the outer loop.
> Both loops independently pass the 45° PM floor, and simulation confirms the cascade works
> in practice. We report 2.64× as the standard OL/OL metric — not the non-standard 3.01× CL/OL."

### 6.4 Analytical Motor-Lag Extension vs Simulated Lag

**What analytical gives:** PM estimate with lag, without modifying the simulation. Quick, clean.
**What it misses:** Whether the nonlinear system still achieves 11/11 PASS with lag in the plant.

**What simulated lag would give:** Full 11/11 re-validation with lag. More complete.
**What it requires:** Identifying exact motor model parameters, adding ODE states, re-tuning possibly.

**Why analytical was used:** The study project scope does not require hardware-level motor
identification. Analytical extension is standard practice for robustness analysis in studies.

**Honest boundary:** "We verified analytically that PM stays above 45° with lag. The 11/11 PASS
was obtained on the nominal model without lag. Hardware validation would need to confirm the
lag-adjusted performance numerically."

### 6.5 Design A vs B vs C — What Differentiated Them

| Design | kp_theta | Cascade Ratio | Inner PM | Outer PM | Fail Count |
|--------|----------|---------------|----------|----------|------------|
| A | 12.5 (high) | 2.64× | 81° | 64° | **0 / 11** |
| B | 10.0 (medium) | 2.89× | 76° | 58° | 2 / 11 |
| C | 7.5 (low) | 3.01× | 68° | 51° | 5 / 11 |

**The key insight:** Design C has the highest cascade ratio (closest to the 3× rule) but the
worst performance. Why? Lower kp_theta → slower inner loop → weaker disturbance rejection.
Higher cascade ratio did not help because the improvement in separation was outweighed by the
loss in inner-loop responsiveness.

This illustrates a critical principle: cascade ratio is a *necessary* condition for the cascade
abstraction, not a performance objective in itself.

> **→ Section 7** shows what these design choices actually achieved — and what the honest
> boundaries of those achievements are, especially on wind rejection and tip precision.

---

## 7. Results — What Was Proved and What Was Not

### 7.1 What "11/11 PASS" Means Exactly

A scenario **PASSES** if and only if:
- |x_tip − x_fruit| < **2.4 cm** within the evaluation window (t = 0 to 18 s)
- The system remains stable (no divergence)

The 11 scenarios cover: nominal hover, wind gusts (0.5 N to 2.0 N), payload variation, combined
disturbances, and a discrete-time stress test.

**What it proves:**
- Stable operation and sub-2.4 cm tip precision in all 11 planar scenarios
- FSM mode transitions do not destabilize the system
- Wind up to 2.0 N is rejected within the tip-error criterion (in finite time)

**What it does NOT prove:**
- Converged steady-state tip precision (evaluation window is 18 s, not infinite)
- 3D robustness
- Hardware performance
- Performance under sensor noise or actuator limits

### 7.2 Wind Rejection — The Honest Bound

**z_dip geometric constraint:** At hover, vertical balance requires T·cos(theta) = m·g and
horizontal balance requires T·sin(theta) = F_wind (full derivation in §3.6).

The clean-hover limit: at F_wind = 1.57 N, theta_ss ≈ 9.1°. Above 1.57 N the drone dips slightly in z.

**The 2.0 N scenarios exceed this bound.** The drone dips slightly. The horizontal tip-error
criterion still passes because the z-dip is small and horizontal performance dominates.

**At 2.0 N:** theta_ss ≈ 11.5°. Geometric shortfall = L·(1 − cos(11.5°)) ≈ smaller in transient,
growing toward ~2.49 cm at true steady state.

### 7.3 COM vs Tip Error — The Single Most Important Honest Admission

> **This is the most important gap to understand and explain honestly.** It cannot be glossed over.

The integrator in code:
```python
e_x_int += (x_ref_hold - x) * p.dt    # x = COM position — NOT tip position
```

**Under zero wind (theta = 0):** x_tip ≈ x_COM + L. Driving COM to x_ref = x_fruit − L gives
x_tip ≈ x_fruit. Tip error → 0. ✅

**Under persistent wind (theta_ss ≠ 0):** x_tip = x_COM + L·cos(theta_ss).
COM error → 0 (integrator succeeds). But:
```
tip error = x_fruit - x_tip = x_fruit - (x_ref + L) + L·(1 - cos(theta_ss))
           = L·(1 - cos(theta_ss)) ≠ 0
```

The integrator succeeds at its job (COM control). The tip still has a geometric residual.

**The correct answer to "does PID eliminate wind-induced tip error?":** No. It eliminates
COM position error. Tip error persists because steady-state pitch creates a geometric shortfall
that is not in the feedback loop.

**Remember this sentence:** *"The integrator does its job perfectly — it drives COM error to
zero. The tip shortfall is geometric, not a control failure. Closing the loop on tip directly
would require knowing tip position, which requires knowing theta precisely — a sensor problem."*

### 7.4 The Scenario 3 Finite-Time vs Steady-State Issue

At t = 18 s with 2.0 N wind, simulation shows tip error = 2.16 cm (below 2.4 cm — PASS).

Geometric steady-state analysis suggests converged shortfall ~ 2.49 cm (above 2.4 cm).

**Why the discrepancy?** At t = 18 s, the integrator hasn't fully converged. The system is
still evolving toward its geometric steady state. The 2.16 cm is a finite-time transient result.

**Honest framing:**
> "The Scenario 3 result is a finite-time planar performance result. It demonstrates that within
> 18 s the controller achieves sub-2.4 cm tip error under 2 N wind. The geometric steady-state
> analysis suggests the converged shortfall would exceed 2.4 cm — this is an honest limitation
> of the COM-error architecture under large sustained wind."

### 7.5 The Gap From Simulation to Deployment

| Gap | Needed for | Status |
|-----|-----------|--------|
| Physical hardware (drone + arm) | Deployment | Not built |
| State estimation (IMU, vision, odometry) | Deployment | Not implemented |
| 3D dynamics and 3D controller | Deployment | Not modeled |
| Real-time embedded code | Deployment | Not written |
| Motor lag in simulation | Full sim validation | Analytical only |
| Monte Carlo parameter uncertainty | Production certification | Not done |
| Environmental robustness (gusts vs. constant) | Deployment | Constant wind only |

The project is a rigorous simulation study. Each gap in the table is a known, scoped boundary —
not an omission, but a statement of scope.

> **→ Section 8** gives every key number with its physical meaning — not just the value,
> but what it tells you and what changes if it were different.

---

## 8. Key Numbers — Meaning, Not Memorization

### 8.1 Controller Gains — Physical Meaning

| Gain | Value | What it physically sets | What changes if doubled |
|------|-------|------------------------|------------------------|
| kp_theta | 12.5 | Angular stiffness — how hard the drone resists pitch error | Inner crossover shifts up, PM drops |
| kd_theta | 3.125 | Angular damping — how quickly pitch oscillations die | Damping ratio increases; overshoot decreases |
| kp_x / kd_x / ki_x | Optimized | Position stiffness, damping, wind memory | ki_x doubled → faster wind rejection, lower outer PM |

**The 4:1 ratio (kp_theta / kd_theta = 4.0):**
This determines the PD zero location: s = −kp/kd = −4 rad/s.
This zero is fundamental — it's the reason GM = ∞ even with motor lag.
The zero adds phase lead at all frequencies above 4 rad/s, more than compensating the lag.

### 8.2 Phase Margins — The Full Table

| PM | Condition | Interpretation |
|----|-----------|----------------|
| 81° | Inner, nominal, no lag | As simulated; very robust; 81° from oscillation cliff |
| ~46.7° | Inner, analytical, τ_m = 30 ms lag | Tight but above floor; crossover shifts to ~21.4 rad/s |
| 64° | Outer, nominal, full cascade model | Comfortably above floor |
| ~47.9° | Outer, analytical, τ_m = 30 ms lag | Just above floor |
| 84° | Outer, simplified model only | Useful reference; use 64° as the real value |
| 43.8° | Inner, NAIVE wrong calculation | Historical artifact; do not cite as current truth |

### 8.3 Crossover Frequencies — Time-Domain Meaning

| ω_c | Value | t_rise ≈ 2.2/ω_c | What it controls |
|-----|-------|-----------------|-----------------|
| Inner nominal | 25.31 rad/s | ~87 ms | Speed of pitch-angle response |
| Inner with lag | ~21.4 rad/s | ~103 ms | Actual speed including motor lag |
| Outer | 9.60 rad/s | ~229 ms | Speed of COM position response |

**Cascade ratio:** 25.31 / 9.60 = 2.64× (open-loop-to-open-loop, standard definition)

### 8.4 Cascade Metrics — Never Confuse These Two

| Metric | Formula | Value | Status |
|--------|---------|-------|--------|
| OL/OL (standard) | ω_c_inner / ω_c_outer | **2.64×** | Primary metric; cite this |
| CL/OL (supplementary) | ω_BW_inner_CL / ω_c_outer | 3.01× | Non-standard; never cite as primary |

The 3.01× appears because closed-loop inner bandwidth > open-loop inner crossover (expected for
well-damped systems). The definition change inflates the ratio artificially relative to the standard.

### 8.5 Gain Margins — Both ∞ and Why

GM = ∞ for both loops. This holds even with first-order motor lag (analytically verified).
The PD zero at s = −4 (inner) and equivalent phase lead structure (outer) prevent the loop
phase from ever reaching −180°.

**Numerical verification:** Phase swept from ω = 0.001 to 10,000 rad/s. Phase never reached
−180°. Closest approach: asymptotically approaching −180° as ω → ∞.

### 8.6 Delay Margins

| Loop | Delay margin | Calculation | Deployment relevance |
|------|-------------|-------------|---------------------|
| Inner | 55.9 ms | PM_rad / ω_c = (81°×π/180°) / 25.31 | Comfortable for embedded systems (typical delay 10–30 ms) |
| Outer | 116 ms | (64°×π/180°) / 9.60 | Very comfortable |

### 8.7 Wind Limits and Their Relationship

| Value | Physical meaning | Where it appears |
|-------|-----------------|-----------------|
| 1.57 N | z_dip = 0: theoretical hover limit without altitude loss | Geometric analysis |
| 2.0 N | Stress-test scenario level (exceeds z_dip) | Scenarios 8–11 |
| ~2.5+ N (estimated) | Steady-state geometric shortfall exceeds 2.4 cm | Extrapolation |

**The gap between 1.57 N and 2.0 N:** Above 1.57 N, the drone dips slightly in z. This is
acknowledged in the report as an operational constraint (not a failure of the controller).

### 8.8 Tip Error Thresholds

| Threshold | Value | Source |
|-----------|-------|--------|
| Pass criterion | 2.4 cm | Fruit geometry (40 mm diameter, ~20 mm approach tolerance + margin) |
| Hard limit | 4.0 cm | Absolute feasibility limit for harvesting |
| Achieved (worst case) | 2.16 cm (Scenario 3, t=18 s, 2N wind) | Finite-time result |
| Steady-state estimate (2N wind) | ~2.49 cm | Geometric shortfall analysis |

### 8.9 Motor Time Constant

| Parameter | Value | Source |
|-----------|-------|--------|
| τ_m | ~30 ms | Typical brushless motor + ESC (small UAS) |
| Location in RK4 | NOT modeled | Line 35 of tevel_extended_sim.py explicitly states this |
| Effect on inner PM | −34.3° → 46.7° (correct) | Crossover shifts from 25.31 to 21.4 rad/s |
| Effect on outer PM | −16.1° → 47.9° | Outer crossover shift smaller (9.60 rad/s is lower) |
| If τ_m = 40 ms | Inner PM drops toward 43–44° | Below 45° floor — would fail spec |
| If τ_m = 15 ms | Inner PM ≈ 55–60° | Comfortable margin |

> **→ Section 9** maps what happens when the numbers go wrong — the mechanisms, symptoms,
> and fixes for each failure mode.

---

## 9. Failure Modes and Boundary Conditions

### 9.1 Wind Exceeds 2.0 N

**What breaks first:** Steady-state tip error exceeds 2.4 cm threshold.

**Mechanism:** theta_ss = arctan(F_wind / (m·g)) grows. Geometric shortfall
L·(1 − cos(theta_ss)) grows faster than linearly.

**Approximate failure wind:** ~2.5–3 N, where steady-state geometric shortfall exceeds 2.4 cm.

**The controller still works at its job** (COM error → 0). The failure is geometric, not
control-theoretic. Fix: close the loop on x_tip directly, not x_COM.

### 9.2 Motor Lag Worse Than Assumed (τ_m > 30 ms)

**What breaks first:** Inner PM drops below 45° floor.

**At τ_m = 40 ms:** New crossover shifts further down; lag penalty at new crossover is larger.
Inner PM drops toward 43–44° (below 45° floor). The design would technically fail the PM spec.

**Detection:** Ringing (underdamped response) on pitch step commands in hardware tests.

**Fix:** Reduce kp_theta (lower inner crossover → less lag penalty) or design a lag compensator.

### 9.3 Large Pitch Angle (Linearization Breaks)

**What breaks first:** Actual plant behaviour diverges from the design model; stability margins no longer apply.

**When:** theta > 15° sustained. Can occur with very strong wind or aggressive approach.

**Effect:** sin(theta) ≠ theta. The linear model (used for gain design) is significantly wrong.
Actual plant behaves differently from the designed controller's assumed model. Potential limit
cycling, increased tracking error, or reduced stability margin.

**Mitigation in this project:** RK4 uses exact nonlinear EOM, so simulation captures moderate
nonlinearity. Gains are conservative enough to maintain stability at moderate angles.

### 9.4 Parameter Mismatch

**What breaks first:** PM falls below 45° for |inertia error| > 60% or |mass error| > 50%.

The validity plots show inner PM stays above 45° for ±60% inertia variation and outer PM stays
above 45° for ±50% mass variation. Beyond these bounds, margins begin to degrade.

**Why the design is robust:** High nominal PM (81° inner) gives large budget for parameter error.
Even after absorbing ±60% inertia and motor lag, PM stays positive with margin.

### 9.5 Sampling Rate Reduced (Ts > 1 ms)

**What breaks first:** Discrete phase penalty exhausts the PM budget; inner loop becomes marginally stable.

Phase penalty grows as Ts increases. Design becomes marginal at Ts ≈ 3–5 ms for the inner loop
(when combined with motor lag). At Ts = 20 ms, PM with lag is effectively exhausted.

**Practical implication:** The controller must run at Ts_inner ≤ 2 ms on real hardware to maintain
the 45° floor with motor lag. The 1 ms design choice provides comfortable margin here.

### 9.6 3D Coupling Effects (Not Modeled)

**What breaks first:** Roll-pitch-yaw coupling creates cross-axis instability not captured in the 2D model.

**Roll coupling:** Lateral forces cause roll. Roll changes the effective thrust direction and can
induce yaw, creating secondary pitch effects not modeled here.

**Gyroscopic effects:** Spinning rotors resist orientation changes (precession). This adds
off-diagonal terms to the rotational dynamics not included in the planar model.

**Impact on this project:** The 2D results are valid for the 2D problem. 3D deployment would
require redesigning the controller to handle these effects — likely a 3D cascade with independent
roll, pitch, yaw, and altitude loops.

### 9.7 Integrator Windup

**What breaks first:** Integrator accumulates during sustained disturbance; large overshoot when disturbance ends.

Under very strong or very long disturbances, e_x_int can grow large. If the disturbance suddenly
ends, the large integral term causes significant overshoot and oscillation (the "wind finally stops
and the drone overshoots badly" scenario).

**In this project's scenarios:** Wind durations are bounded; windup is not severe. For deployment
with unpredictable wind profiles, an anti-windup mechanism (integral clamping or back-calculation)
would be necessary.

### 9.8 FSM Mode-Switch Transients

**What breaks first:** Gain discontinuity at threshold boundary causes a control-output step; may excite oscillation.

When distance crosses a threshold and FSM switches modes, gains change discretely. If the error
signals at the switch moment are large, the new gains applied to the same error produce a larger
or smaller controller output — a transient jump.

**In simulation:** Transitions are stable and well-behaved in all 11 scenarios. Formal analysis
of worst-case transition behavior (switched-system Lyapunov analysis) was not performed.

> **→ Section 10** condenses all of the above into the fast recall you need under interview
> pressure — one-liners, analogies, cold numbers, and things never to say.

---

## 10. Memory Hooks and Quick-Recall

### 10.1 One-Liner Anchors for Every Major Concept

| Concept | Memory anchor |
|---------|---------------|
| Phase margin | Distance from the oscillation cliff, measured in degrees |
| Gain margin = ∞ | The zero always saves it — phase never reaches −180° |
| Cascade control | Inner = reflexes (fast, local); Outer = intention (slow, goal-directed) |
| Inner PD | Angular spring + damper; makes the drone snap to commanded pitch |
| Outer PID | Position spring + damper + memory of wind |
| Integral action | Memory of persistent injustice — it accumulates until it exactly cancels the bias |
| FSM | Not intelligence — a distance-based mode scheduler |
| Small-angle approx | Replace the physics curve with its tangent line, valid near hover |
| Motor lag | Every torque command takes ~30 ms to fully arrive at the rotors |
| Sampled-data penalty | Every extra millisecond of loop time costs phase at high frequency |
| 11/11 PASS | A finite-time planar certificate — not a deployment permit |
| COM vs tip error | Integrator drives COM to zero; tip has residual geometric shortfall under wind |
| 2.64× cascade ratio | Primary OL/OL metric — the standard definition |
| 3.01× cascade ratio | Non-standard CL/OL — supplementary only, never cite as primary |

### 10.2 Physical Analogies

**Phase margin as distance from a cliff:**
> "The system stands near a cliff. The cliff edge is pure oscillation. PM is how far back you stand.
> Motor lag pushes you toward the cliff. With PM = 81°, lag pushes you 34°, landing you at 47° —
> still 2° from the floor."

**Cascade control as brain and spinal cord:**
> "The inner loop is the spinal cord: fast, local reflexes. It handles 'stabilize pitch' without
> waiting for higher authority. The outer loop is the brain: it sets the goal (go to x_ref) and
> trusts the spinal cord to execute. The brain needs the spinal cord to be fast enough that its
> delays don't interfere with the goal."

**Integral as memory of injustice:**
> "Wind pushes the drone off target. The P term responds but can't hold against a constant force.
> The I term remembers every moment the drone was displaced. It accumulates. Eventually it builds
> enough 'outrage' to pitch the drone hard enough into the wind to hold exactly. Its memory is
> perfect and patient."

**Linearization as a flat map near your location:**
> "The real physics is a globe. The linearized model is a flat street map of your neighborhood.
> Near hover — your neighborhood — the flat map is accurate enough to design your controller.
> Far from hover — across the globe — the flat map lies. Know your neighborhood."

**Bandwidth separation as musical tempo:**
> "Inner loop plays fast (25 rad/s — rapid percussion). Outer loop plays slow (9.6 rad/s — melody).
> The melody can only be clear if the percussion is fast enough not to blur it. At 2.64× separation,
> the percussion is just fast enough. Below 2×, you lose the melody."

### 10.3 The 5 Numbers You Must Know Cold

| Number | Value | What to say |
|--------|-------|-------------|
| Inner PM | 81° | "Very robust — 81° from oscillation in the nominal model" |
| Inner PM with lag | ~46.7° | "Just above the 45° floor analytically — tight but compliant" |
| Outer PM | 64° | "Comfortably above 45° in the full cascade model" |
| Cascade ratio | 2.64× | "Below the 3× guideline but supported by PM analysis and simulation" |
| Scenarios passing | 11/11 | "All 11 planar scenarios pass — finite-time, planar, nominal model" |

### 10.4 The 3 Things You Must Never Say in an Interview

1. **"The inner PM with motor lag is 43.8°."**
   This is the naive subtraction (wrong method). The correct value is ~46.7°. Saying 43.8°
   implies the design is below the 45° floor — a self-contradiction with the design claim.

2. **"The cascade ratio is 3.01×."**
   3.01× is a non-standard CL/OL metric. The standard OL/OL metric is 2.64×. Citing 3.01×
   misrepresents the methodology and invites the challenge: "that's not how cascade ratio is defined."

3. **"The simulation proves the drone is ready for deployment."**
   The simulation is a validated planar study. Say instead: "The simulation validates the control
   design within the scope of a 2D planar model with nominal parameters."

4. **"The outer loop phase margin is 84°."**
   84° is from the simplified outer model (inner loop treated as perfect unity gain). The correct
   full-cascade value is **64°**. Always cite 64° — it is the conservative, honest figure.

### 10.5 The 2-Sentence Project Description

**Opening (first 10 seconds):**
> "We designed a cascade PD/PID controller for a drone-arm system targeting fruit within 2.4 cm,
> validated across 11 planar scenarios including 2 N wind, achieving 11/11 PASS with inner PM 81°
> and outer PM 64°."

**Scope qualifier:**
> "This is a planar simulation study — the motor-lag PM analysis is an analytical robustness
> extension, not re-simulated, and deployment would require hardware validation and 3D extension."

### 10.6 Quick Sanity Checks (On the Fly)

| Check | Formula | Quick result |
|-------|---------|-------------|
| Rise time from crossover | t_r ≈ 2.2 / ω_c | Inner: 2.2/25.3 ≈ 87 ms |
| Lag penalty at crossover | arctan(ω_c × τ_m) | 25.3 × 0.03 = 0.76 → arctan ≈ 37° (naive) |
| Discrete penalty at 1 ms | ω_c × Ts × (180/π) | 25.3 × 0.001 × 57.3 ≈ 1.45° |
| Delay margin from PM | delay = PM_rad / ω_c | (81° × π/180°) / 25.3 ≈ 56 ms |
| Cascade ratio check | ω_c_inner / ω_c_outer | 25.3 / 9.6 ≈ 2.63× |

> **→ Section 11** resolves the 10 most dangerous confusion pairs — the ones that trip up
> even people who understand the project well.

---

## 11. Common Confusion Points — Disambiguations

### 11.1 Naive PM Subtraction (43.8°) vs Correct Crossover-Shifted PM (~46.7°)

**The error:** Subtract lag penalty at the *nominal* crossover frequency (without lag).

**Why it is wrong:** Adding lag reduces the loop gain at high frequencies. The gain crossover
moves to a lower frequency where the lag penalty is smaller. Must find the new crossover first.

```
Wrong:   PM = 81° - arctan(25.31 × 0.030) = 81° - 37.2° = 43.8°  ← WRONG
Correct: New ω_c with lag ≈ 21.4 rad/s
         PM = 180° - |∠L_lag(j×21.4)| ≈ 46.7°                    ← CORRECT
```

**43.8° appears in the study guide as an intentionally wrong "trap" value** — labeled "naive estimate"
— precisely so you recognize and correct it in interviews.

### 11.2 2.64× (Standard OL/OL) vs 3.01× (Non-Standard CL/OL)

Same system, two different ratio definitions:

| Metric | Numerator | Denominator | Value | Use |
|--------|-----------|-------------|-------|-----|
| OL/OL (standard) | ω_c_inner (open-loop) | ω_c_outer (open-loop) | 2.64× | **Primary — cite this** |
| CL/OL (supplementary) | ω_BW_inner (closed-loop BW) | ω_c_outer (open-loop) | 3.01× | Reference only — do not cite as primary |

The closed-loop inner bandwidth is naturally larger than the open-loop crossover for a well-damped
system. This definitional inflation makes 3.01× appear better than 2.64× — but it is comparing
different things.

### 11.3 PM = 81° (Nominal, Simulated) vs ~46.7° (Analytical, With Lag)

| Value | What is modeled | What it tells you |
|-------|----------------|------------------|
| 81° | No motor lag — this is what the RK4 simulation uses | Actual simulated robustness |
| 46.7° | First-order motor lag τ_m = 30 ms — analytical extension only | Robustness estimate if lag is added |

The 11/11 PASS was achieved under 81° conditions. The 46.7° is a "what if" analysis, not a
re-validated result.

### 11.4 COM Position Error vs Tip Position Error

**Covered in depth in §7.3** — this is the single most important honest admission in the project.

**Short version:**
- Integrator drives: COM → x_ref ✅  
- Under wind: tip error = L·(1 − cos(theta_ss)) ≠ 0 ❌  
- Reason: steady-state pitch creates geometric shortfall that is outside the feedback loop

**In an interview:** "The integrator does its job perfectly — zero COM error. The tip shortfall
is geometric, not a control failure. Closing the loop on tip directly would require tip-position
sensing as a separate feedback channel."

### 11.5 Finite-Time PASS vs Converged Steady-State Feasibility

The simulation runs for 18 seconds. Scenario 3 (2 N wind) shows tip error = 2.16 cm at t = 18 s.

Geometric steady-state analysis suggests the converged shortfall would be ~2.49 cm (above threshold).

**Why both are true:** At t = 18 s the integrator hasn't fully converged. The system is still
approaching its geometric steady state. The 2.16 cm is a transient result; the 2.49 cm is the
theoretical steady-state geometry.

**The honest answer:** "The simulation result is a finite-time planar performance result. It does
not guarantee converged steady-state tip feasibility under 2 N persistent wind."

### 11.6 §A.6.2 Ts = 20 ms vs Ts_inner = 1 ms Actual Runtime

| | §A.6.2 Analysis | Actual Implementation |
|-|-----------------|----------------------|
| Sample period | 20 ms | 1 ms |
| Purpose | Bounding stress-test | Real inner-loop runtime |
| Discrete phase penalty | ~43.5° | ~1.45° (negligible) |
| PM remaining | ~3° (near floor) | ~46.7° (full analytical PM) |
| Conclusion | Near-limit for this Ts | Very safe — penalty is negligible |

§A.6.2 tests "how bad could it get if Ts = 20 ms?" — a bounding scenario, not an operational claim.

### 11.7 Design A Simplified-Model PM (84°) vs Full-Cascade PM (64°)

| PM Value | What is modeled | Use |
|----------|----------------|-----|
| 84° outer | Simplified — outer loop alone, inner treated as unity gain | Quick reference only |
| 64° outer | Full cascade — includes inner loop dynamics in the outer plant | Real value; cite this |

The full cascade model is the conservative and correct one. When in doubt, always use 64°.

### 11.8 "11/11 PASS" vs "Deployment-Ready"

| Claim | Supported? |
|-------|-----------|
| 11/11 scenarios pass the 2.4 cm tip-error criterion | ✅ Yes |
| Both loops meet 45° PM floor (nominally) | ✅ Yes |
| Design is validated for a physical drone | ❌ No (no hardware) |
| Design is validated for 3D operation | ❌ No (2D only) |
| Design meets production PM spec with motor lag | ✅ Analytically, just |

"PASS" in simulation ≠ deployment readiness. Always qualify: "The simulation validates the control
design within the scope of the planar study."

### 11.9 Wind Limit 1.57 N (z_dip) vs 2.0 N (Scenario Test)

| Value | Origin | What it means |
|-------|--------|---------------|
| 1.57 N | Geometric analysis: T·cos(theta) = m·g constraint | Theoretical hover limit with no altitude loss |
| 2.0 N | Scenario design | Hard stress-test level; intentionally beyond z_dip |

Above 1.57 N, the drone dips slightly in z while holding x. This is known and acknowledged.
The 2.0 N scenario passes the *horizontal* tip-error criterion despite the z-dip.

### 11.10 FSM Switching vs Violation of Linear Control

**The concern:** "Your FSM changes gains. Is the system nonlinear? Does your Bode analysis apply?"

**The answer:** Each FSM mode is a fixed-coefficient linear PD/PID controller. Within each mode,
the system is LTI. Bode analysis applies per mode. The FSM *selects* which LTI controller is
active; it does not continuously adapt gains based on error signals.

**What would be nonlinear:** Gain-scheduled control (gains as functions of state), adaptive control
(gains updated by a recursive algorithm), or sliding mode control (discontinuous switching surface).
None of these apply here.

**Honest caveat:** Formal dwell-time or Lyapunov switching stability analysis was not performed.
Simulation confirms stability empirically.

> **→ Section 12** extracts lessons from this project that transfer to any robotics or control
> system — cascade design, linearisation, robustness framing, and honest scope communication.

---

## 12. Broader Engineering Lessons

### 12.1 When Cascade Control Is the Right Architecture

**Use cascade when:**
1. The plant has a naturally fast inner state (attitude, current, speed) that can be independently stabilized
2. The inner state serves as a natural actuator for the outer quantity (pitch drives position)
3. The inner loop can be made significantly faster than the outer loop (3–10× rule)
4. Disturbances enter primarily at the outer level (wind on position, not direct pitch disturbances)
5. The inner plant is better known or simpler to model than the full plant

**Avoid cascade when:**
- Inner and outer loops have similar natural frequencies (separation impossible)
- The inner state doesn't directly actuate the outer quantity
- Strong nonlinear coupling between levels makes the cascade abstraction inaccurate

**In robotics:** Cascade is ubiquitous. Motor current → velocity → position is a standard 3-level
cascade. TEVEL applies the same principle at the drone navigation level.

**Engineering principle:** *Decompose your plant into fast inner states and slow outer goals.
Make the inner state fast enough to be transparent. Then design the outer loop as if the inner
doesn't exist.*

### 12.2 What Linearization Buys and Costs

**Buys:**
- Access to all of classical control theory (Bode, root locus, Nyquist, PM/GM)
- Explicit transfer functions for direct gain design
- Superposition (analyze disturbances independently)
- Well-understood, certifiable stability conditions

**Costs:**
- Valid only near the linearization point (hover, in this case)
- Cannot model saturation, hard limits, or strongly nonlinear regimes
- Gains tuned for the linear model may be suboptimal or destabilizing far from the equilibrium
- Stability certificates (PM, GM) are linear-model results — actual nonlinear margins differ

**Best practice:** Design on linearized model. Validate on nonlinear simulation. Use the gap
between the two to bound your uncertainty. This is exactly the TEVEL approach.

**Engineering principle:** *Linearise to design; simulate to validate. Know the operating point
your linearisation is centred on and how far your system departs from it.*

### 12.3 How to Frame Bounded Simulation Results Honestly

**Too broad (invites attack):** "Our simulation shows the controller works."

**Too narrow (undersells):** "Our simulation shows the controller works for this one specific case."

**Right framing:**
> "Our simulation demonstrates that [specific controller] achieves [specific metric — e.g., tip
> error < 2.4 cm] across [specific scenario set — e.g., 11 planar scenarios including 2 N wind]
> under [specific model assumptions — e.g., nominal parameters, no sensor noise, no motor lag]."

The qualifiers are not weaknesses — they define the evidence. Precise claims are more defensible
than broad claims.

**Pattern:**
> "Within [scope], using [method], we showed [result]. The key assumptions are [A, B, C]. Beyond
> [scope], [what would need to be done]."

**Engineering principle:** *Bounded claims are more defensible than unbounded ones.
Knowing your scope IS the evidence of engineering maturity.*

### 12.4 The Role of Analytical Robustness Extensions

A simulation without robustness analysis answers: "Does the controller work for this case?"
It does not answer: "How much model error can the controller absorb?"

Analytical extensions add the second question:
- Motor lag extension: "What is the PM if the motor has 30 ms lag?"
- Delay margin: "How much communication delay can the loop absorb?"
- Parameter sensitivity: "What if inertia is off by 60%?"

These don't replace simulation — they contextualize it. A design with high nominal performance
but zero robustness margin is fragile. A design with modest performance but large robustness
margins is deployable. Analytical extensions reveal which one you have.

**Engineering principle:** *Performance answers "does it work for this case?"
Robustness answers "how much can be wrong before it stops working?" Both questions are necessary.*

### 12.5 What Phase Margin Really Buys in a Real System

PM is often taught as a number to maximize. In practice, it serves three functions:

1. **Absorbs unmodeled dynamics:** Motor lag, sensor delay, structural resonances, and computation
   delays all add phase lag. PM is your budget for absorbing them.

2. **Guards against model error:** Your plant model is always approximate. PM ensures stability
   even if the true plant has more phase lag than the model predicts.

3. **Sets closed-loop transient character:**
   - PM ≈ 45° → damping ratio ζ ≈ 0.4 (noticeable overshoot, oscillation)
   - PM ≈ 60° → ζ ≈ 0.6 (mild overshoot, well-damped)
   - PM ≈ 80° → ζ ≈ 1.0 (critically damped, no overshoot)

**In this project:** Nominal PM = 81° means critically damped step response. After absorbing
motor lag, PM ≈ 47° means the response becomes slightly underdamped — still acceptable but
more oscillatory. This is the physical meaning of the PM reduction.

**Engineering principle:** *PM is not just a number to maximise. It is the budget for absorbing
everything your model didn't capture: lag, delay, resonance, uncertainty.*

### 12.6 Robustness vs Performance — The Fundamental Tension

Higher loop gain → higher crossover frequency → faster response → lower PM (less robust).
Lower loop gain → lower crossover frequency → slower response → higher PM (more robust).

This tradeoff is universal. The TEVEL project navigates it by:
1. Setting a hard PM floor at 45° (defines the performance limit)
2. Optimizing gains to maximize speed within that constraint
3. Using the FSM to be aggressive when far from target (speed matters) and conservative
   near target (precision matters)

**Key insight:** There is no free lunch. Every increase in performance costs robustness.
The engineer's job is to negotiate this tradeoff with clear, explicit criteria.

**A common mistake:** Treating robustness as secondary, optimizing performance first.
In practice, robustness failures are catastrophic (instability). Performance shortfalls are
manageable (just slower). Always design for robustness first, performance second.

**Engineering principle:** *Set your stability floor first. Optimise within it. Never sacrifice
the floor for a performance gain — instability ends the conversation.*

### 12.7 Why Engineering Honesty About Assumptions Is a Strength

Three reasons honest scope statements make you stronger, not weaker:

1. **Credibility:** An interviewer who hears you say "this assumes τ_m = 30 ms and would need
   re-verification for a different motor class" trusts all your other claims more. You clearly
   know where your model holds and where it doesn't.

2. **Attack resistance:** You cannot be criticized for failing to model something you explicitly
   said you did not model. Scope definition is intellectual protection.

3. **Depth signal:** Understanding what your model omits requires deeper knowledge than just
   running the model. It demonstrates you understand *why* you got your results, not just *that*
   you got them.

**The pattern to use:**
> "This result holds under [assumption]. Beyond that assumption, [specific behavior] would need
> to be re-evaluated. We addressed this by [what was done], and the remaining gap is [honest statement]."

This pattern works in interviews, design reviews, and research presentations. Honesty about
scope is not a concession — it is a demonstration of engineering maturity.

**Engineering principle:** *The engineer who knows what their model cannot do is more trustworthy
than the one who claims it can do everything. Scope honesty is intellectual credibility.*

---

---

*End of document — Stage C refined version.*

| Document | Purpose |
|----------|---------|
| **This file** | Deep understanding, intuition, design-choice reasoning |
| `INTERVIEW_STUDY_GUIDE.md` | Q&A drill — tough questions with weak/strong answers |
| `PRESENTATION_DEFENSE_GUIDE.md` | Slide-level verbal story and live Q&A prep |

*Read this to understand. Read the study guide to practice. Read the defense guide to perform.*
