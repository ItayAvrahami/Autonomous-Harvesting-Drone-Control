# TEVEL Drone — Math Appendix: Full Transfer Function Derivation

> Complete derivation from Newton's laws → plant TFs → open-loop → closed-loop, for both inner and outer loops.
> All numbers verified against `outputs/analysis_results.json`.

---

## System Parameters

| Symbol | Value | Description |
|--------|-------|-------------|
| m | 2.0 kg | Drone mass |
| g | 9.81 m/s² | Gravity |
| I | 0.125 kg·m² | Drone body pitch inertia (nominal, derived below) |
| L | 0.5 m | Arm length (along X_world) |
| r_motor | 0.25 m | Motor distance from COM (X-config spoke length) |
| Kp_θ | 12.5 | Inner proportional gain |
| Kd_θ | 3.125 | Inner derivative gain |
| Kp_x | 0.8 | Outer proportional gain (design / Bode analysis) |
| Kd_x | 0.9 | Outer derivative gain (design / Bode analysis) |

---

## 0. Inertia Tensor Derivation

### 0.1 Drone Configuration

The drone is an **X-configuration quadrotor**. The body frame is rotated **45°** relative to
the world frame. Each motor is at distance **r_motor = 0.25 m** from the COM.

```
         Y_world
            |
    M2 \    |    / M1
        \   |   /
   ------\--+--/------ X_world  ← arm extends here
        /   |   \
    M3 /    |    \ M4
            |

Body frame is rotated 45°:
  X_body diagonal = between M1 and M2
  Y_body diagonal = between M2 and M3
```

Motor positions in **body frame** (each at r_motor from COM):
```
M1: (+r/√2, +r/√2, 0)
M2: (−r/√2, +r/√2, 0)
M3: (−r/√2, −r/√2, 0)
M4: (+r/√2, −r/√2, 0)
```

### 0.2 Baseline Drone Inertia (Massless Arm)

Model: treat all drone mass as **4 equal point masses** at the motor locations.
Each motor mass: m_motor = m/4 = 2.0/4 = **0.5 kg**

**Ixx (roll — rotation about X_body):**
```
Ixx = Σ m_i · y_i²
    = 4 × (m/4) × (r/√2)²
    = m × r²/2
    = 2.0 × (0.25)²/2
    = 0.0625 kg·m²
```

Wait — the simulation uses **I = 0.125**. This is chosen as a **conservative upper bound**
(literature-consistent for a 2 kg drone class), explicitly flagged in code as
*"NOT derived from component arithmetic."* It effectively assumes the full r² rather than r²/2,
capturing additional contributions from frame, battery, and electronics distributed mass.

**Design choice:** I = 0.125 kg·m² as conservative worst-case.

**Symmetric result:** X-config with 4 equal motors → **Ixx = Iyy = 0.125** (symmetric about both axes).

**Izz (yaw):** by the perpendicular axis theorem for a flat body:
```
Izz = Ixx + Iyy = 0.125 + 0.125 = 0.25 kg·m²
```
Yaw is not modeled in the controller.

---

### 0.3 Mode B — Adding Arm Mass and Payload

The harvesting arm extends **along X_world**. In the body frame (rotated 45°), the arm points
along the body diagonal — at **45° between X_body and Y_body**.

```
World frame view:              Body frame view:
                               Y_body
  COM ──●──────●  (arm)          |
        r_arm  r_tip          ───●──── X_body
                               arm is at 45° ↗
```

**Position of arm center in body frame** (r_arm = L/2 = 0.25 m along X_world):
```
x_body = r_arm · cos45° = r_arm / √2 = 0.177 m
y_body = r_arm · sin45° = r_arm / √2 = 0.177 m
```

**Key insight:** equal projections on both body axes → arm preserves Ixx = Iyy symmetry.

**Perpendicular distance to each body axis:**
```
d_to_X_axis = y_body = r / √2
d_to_Y_axis = x_body = r / √2     ← same!
```

**Correct Mode B inertia** (accounting for 45° projection):

```
                arm center (L/2)       tip (L)
                ────────────────       ──────────────────
3D distance:    r_arm = 0.25 m         r_tip = 0.50 m
Perp. dist.:    0.25/√2 = 0.177 m     0.50/√2 = 0.354 m

Ixx = Iyy = I_base  +  m_arm × (r_arm/√2)²  +  m_payload × (r_tip/√2)²
           = 0.125   +  0.30  × (0.25)²/2    +  0.15      × (0.50)²/2
           = 0.125   +  0.30  × 0.03125      +  0.15      × 0.125
           = 0.125   +  0.009375             +  0.01875
           = 0.153 kg·m²    ← correct value
```

**What the simulation computes** (skips the 45° projection, uses full r²):
```
I_eff = p.I + m_arm × r_arm² + m_payload × r_tip²
      = 0.125 + 0.30 × (0.25)² + 0.15 × (0.50)²
      = 0.125 + 0.01875        + 0.0375
      = 0.181 kg·m²    ← conservative overestimate (~18% larger)
```

Scale factor used in controller: **α = 0.181 / 0.125 = 1.45**
Inner gains are multiplied by α to preserve ωn = 10 rad/s in Mode B.

---

### 0.4 Inertia Summary Table

| Mode | Ixx | Iyy | Izz | Note |
|------|-----|-----|-----|------|
| Baseline (no arm mass) | 0.125 | 0.125 | 0.25 | Symmetric, X-config |
| Mode B — correct (45° proj.) | 0.153 | 0.153 | larger | Arm preserves symmetry |
| Mode B — simulation (simplified) | 0.181 | 0.181 | — | Conservative, used in code |

**Ixx = Iyy always** — because the arm lies on the body frame diagonal (45°),
giving equal projections onto both body axes. The arm **does not break rotational symmetry**.

**Izz ≠ Ixx** always — yaw inertia is larger (perpendicular axis theorem), not modeled.

---

### 0.5 Why X-Config Preserves Symmetry — Comparison with + Config

This section explains why the harvesting arm **does not break Ixx = Iyy** in X-config,
and why the same would NOT be true in a + (plus) configuration.

#### Motor Layouts

```
   X-CONFIG                        + CONFIG
   (arms diagonal to world axes)   (arms aligned with world axes)

       Y_world                          Y_world
          |                                |
   M2 \   |   / M1                    M_front
       \  |  /                             |
   ─────COM─────  X_world    M_left ──── COM ──── M_right   X_world
       /  |  \                             |
   M3 /   |   \ M4                    M_back

   Body frame = 45° rotated             Body frame = same as world frame
   Arm along X_world = 45° in body      Arm along X_world = 0° in body (on body X axis)
```

#### Why X-Config Arm Preserves Ixx = Iyy

The arm extends along **X_world**. In X-config the body frame is rotated 45°,
so X_world is a body-frame diagonal:

```
Arm at 45° in body frame:
  projection onto X_body:  r·cos45° = r/√2
  projection onto Y_body:  r·sin45° = r/√2   ← equal!

Arm contribution:
  ΔIxx = m_arm · (r/√2)²  =  m_arm · r²/2
  ΔIyy = m_arm · (r/√2)²  =  m_arm · r²/2   ← same!

→  Ixx = Iyy preserved ✓
```

#### Why + Config Arm Would Break Ixx = Iyy

In + config the body frame IS the world frame (no 45° rotation).
The arm along X_world lies directly on the X_body axis:

```
Arm on X_body axis:
  perpendicular distance to X_body = 0   → ΔIxx = 0
  perpendicular distance to Y_body = r   → ΔIyy = m_arm · r²

→  Iyy ≠ Ixx  ← symmetry BROKEN ✗
```

#### Consequence for Controller Design

The inner loop plant is `1/(I·s²)`. If Ixx ≠ Iyy, pitch and roll have different plants:

| | X-config (our design) | + config (with arm) |
|--|----------------------|---------------------|
| Outer plant G_x, G_y | g/s² = g/s² ✅ | g/s² = g/s² ✅ |
| Pitch inner plant | 1/(Iyy·s²) | 1/(Iyy·s²) |
| Roll inner plant | 1/(Ixx·s²) = same ✅ | 1/(Ixx·s²) **≠ pitch** ❌ |
| One set of inner gains? | ✅ Yes (Kp_θ = Kp_φ) | ❌ No — separate tuning per axis |
| Mode B scale factor α | One α for both axes | Two different αs |

> **Design insight:** The X-config was chosen (in part) because the harvesting arm
> aligns with the body-frame diagonal, giving equal inertia projections on both axes.
> This lets a single set of inner-loop gains control both pitch and roll identically.
> A + config with the same arm would require a separate inner controller for each axis.

#### Note: Translation Symmetry Is Universal

The outer-loop symmetry (g/s² for both X and Y) holds for **any** drone configuration:

```
M·ẍ = T·sin(θ)·cos(φ) ≈ Mg·θ    (linearized)
M·ÿ = T·cos(θ)·sin(φ) ≈ Mg·φ    (linearized)
```

This comes from Newton's laws + small-angle approximation — it does not depend on motor
placement. The motor geometry only affects the **rotational** dynamics (inner loop),
not the **translational** dynamics (outer loop).

---

## 1. Physical System — Equations of Motion

### 1.1 Where Does the Force Come From? (3D Geometry)

A quadrotor's **only horizontal actuator** is its thrust vector T, which always points
out of the top of the drone body. By tilting the drone, we redirect part of T horizontally.

In hover (no tilt):
```
        ↑ T = Mg
        |
    ----COM----     all thrust = vertical = cancels gravity exactly
```

When pitching by θ (nose down) AND rolling by φ (right side down) simultaneously,
the thrust vector in the **world frame** is:

```
         ⎡ sin(θ)·cos(φ) ⎤
T_world = T · ⎢ cos(θ)·sin(φ) ⎥
         ⎣ cos(θ)·cos(φ) ⎦
```

This is obtained by two sequential rotations: first roll φ about X_world, then pitch θ about Y_world.

---

### 1.2 Full Nonlinear Equations of Motion

Applying Newton's 2nd law in world frame:

```
M·ẍ = T·sin(θ)·cos(φ)              ← X depends on BOTH θ AND φ
M·ÿ = T·cos(θ)·sin(φ)              ← Y depends on BOTH θ AND φ
M·z̈ = T·cos(θ)·cos(φ) − Mg        ← Z (altitude)

I·θ̈ = τ_θ                          ← pitch dynamics (inner loop)
I·φ̈ = τ_φ                          ← roll dynamics (inner loop)
```

**These equations are nonlinear and coupled:**
- X acceleration is multiplied by cos(φ) — rolling affects X effectiveness
- Y acceleration is multiplied by cos(θ) — pitching affects Y effectiveness
- Cannot be separated into independent SISO controllers without approximation

Note the asymmetry: X uses **sin(θ)·cos(φ)** while Y uses **cos(θ)·sin(φ)**.
These are NOT identical — the full 3D model does not have X/Y symmetry.

---

### 1.3 Linearization Around the Hover Equilibrium

**Hover equilibrium point:**
```
θ₀ = 0,   φ₀ = 0,   T₀ = Mg
```

Apply a **Taylor expansion** for small deviations δθ ≪ 1 rad, δφ ≪ 1 rad:

```
sin(δθ) ≈ δθ      (1st order)
cos(δθ) ≈ 1       (0th order)
sin(δφ) ≈ δφ
cos(δφ) ≈ 1
```

Substitute into the nonlinear equations (T ≈ Mg in near-hover):

```
M·ẍ = Mg·δθ·1        →    ẍ = g·θ
M·ÿ = Mg·1·δφ        →    ÿ = g·φ
M·z̈ = Mg·1·1 − Mg   →    z̈ = δT/M
```

**Result: three fully decoupled linear SISO systems:**

| Axis | Linearized EOM | Plant TF | Notes |
|------|---------------|----------|-------|
| X | ẍ = g·θ | g/s² = 9.81/s² | pitch controls X |
| Y | ÿ = g·φ | g/s² = 9.81/s² | roll controls Y |
| Z | z̈ = δT/M | 1/(Ms²) | thrust controls altitude |

The X/Y **symmetry appears here** — the linearized model is identical on both axes.
You can now design three independent PD controllers (one per axis) without
cross-coupling. This is the mathematical justification for the cascade control architecture.

---

### 1.4 Validity of the Small-Angle Assumption

The approximation error for sin(θ) ≈ θ grows with angle:

| Angle | sin(θ) | θ (rad) | Error |
|-------|--------|---------|-------|
| 5°    | 0.0872 | 0.0873  | 0.1%  |
| 10°   | 0.1736 | 0.1745  | 0.5%  |
| 15°   | 0.2588 | 0.2618  | 1.2%  |
| 20°   | 0.3420 | 0.3491  | 2.1%  |
| 30°   | 0.5000 | 0.5236  | **4.7%** |

The coupling term cos(φ) in the X equation quantifies how much Y-tilt hurts X control:

| Max roll angle | cos(φ) | X force loss |
|----------------|--------|--------------|
| φ = 10°        | 0.985  | 1.5% |
| φ = 15°        | 0.966  | 3.4% |
| φ = 30°        | 0.866  | **13.4%** — controller degrades |

**For TEVEL (fruit harvesting):** max θ ≈ 8–12° during approach, max φ ≈ 3–5° (wind).
Combined max angle ≈ 15° → error < 1.2%, coupling < 3.4%.

The inner loop Phase Margin of 81° provides more than enough robustness to absorb this
modeling error. **The small-angle assumption is valid for this application by design.**

---

### 1.5 What Would Break at Large Angles

If angles exceeded ~30° (aggressive repositioning, not our use case):

1. **Cross-coupling activates**: rolling significantly reduces X thrust (cos 30° = 0.87 → 13% loss)
2. **Decoupled SISO assumption fails**: X and Y controllers would interfere with each other
3. **Altitude drops**: vertical thrust = T·cos(θ)·cos(φ); at 35°+35°, this is 0.67Mg → drone sinks
4. **Phase Margin erodes**: linearized gain changes with angle → stability margin consumed

This is why aggressive racing drones require **nonlinear geometric controllers** (quaternion-based,
Lie-group methods). Our PD cascade works because the mission constrains angles to the linear regime.

---

### 1.6 Complete Summary: Symmetry Chain

```
FULL 3D NONLINEAR MODEL:
  X: M·ẍ = T·sin(θ)·cos(φ)   ← X ≠ Y (different trig functions)
  Y: M·ÿ = T·cos(θ)·sin(φ)   ← X ≠ Y (different trig functions)

              ↓ linearize around hover (small angle) ↓

LINEARIZED MODEL:
  X: M·ẍ = Mg·θ   ← identical structure
  Y: M·ÿ = Mg·φ   ← identical structure

              ↓ Laplace transform ↓

TRANSFER FUNCTIONS:
  G_x(s) = g/s² = 9.81/s²   ←  SAME
  G_y(s) = g/s² = 9.81/s²   ←  SAME
```

> **The X/Y symmetry is a property of the linearized model, not the real physics.**
> It holds because near hover, the cross-coupling terms cos(φ) and cos(θ) are both ≈ 1.
> The controller is designed for this linearized world, and it works because the
> project keeps angles small by design (slow, precise fruit approach).

---

### 1.7 Decoupled Linear Plant (Used in All Further Derivations)

**Arm rotation** (torque → angle) — same for pitch θ and roll φ:

With a statically balanced arm (gravity torque = 0 by design assumption):
```
I·θ̈ = τ_θ
I·φ̈ = τ_φ
```

**Drone COM translation** (tilt angle → horizontal motion):
```
ẍ = g·θ + F_wind_x/M
ÿ = g·φ + F_wind_y/M
```

**Tip position (small angle):**
```
x_tip = x_COM + L·sin(θ) ≈ x_COM + L·θ
z_tip = z_COM − L·cos(θ) ≈ z_COM − L        (z dip ≈ L·θ²/2 — second-order, negligible)
```

**Full state vector:** `[x, ẋ, θ, θ̇]` — driven by torque τ, disturbed by F_wind.

**What is NOT modeled:**
- Arm gravity torque (static-balance prerequisite assumed)
- Motor lag (analyzed separately as PM degradation)
- Aerodynamic drag, yaw coupling, large-angle nonlinearities

---

## 2. Laplace Transform → Plant Transfer Functions

Taking the Laplace transform of each EOM (zero initial conditions):

### Inner Plant: τ → θ

```
I·s²·Θ(s) = T(s)

              Θ(s)       1             1           8
G_inner(s) = ──── = ─────────── = ──────────── = ───
              T(s)    I · s²       0.125 · s²     s²
```

- **Two poles at s = 0** (double integrator)
- Marginally stable — drifts forever without feedback

### Position Plant: θ → x

```
s²·X(s) = g·Θ(s)

              X(s)     g       9.81
G_x(s)    = ──── = ─── = ──────
              Θ(s)     s²       s²
```

- Also a double integrator for the same reason
- This is why the full chain τ → x has **four integrators** and requires a cascade architecture

---

## 3. Inner Loop — Full Derivation

### Step 1: Controller

PD structure adds a zero to cancel/pull the double integrator poles:

```
C_inner(s) = Kp_θ + Kd_θ·s
           = 12.5 + 3.125s
           = 3.125·(s + 4)
                      ↑
              zero at s = −4  (= Kp_θ/Kd_θ = 12.5/3.125)
```

### Step 2: Open-Loop Transfer Function

```
             C_inner(s) · G_inner(s)
L_inner(s) = ────────────────────────

             3.125(s+4)        25(s+4)
           = ────────────  =  ─────────
              0.125·s²            s²
```

| Feature | Value |
|---|---|
| OL poles | s = 0, 0 (double) |
| OL zeros | s = −4 |
| System Type | 2 (two free integrators) |
| Gain Margin | ∞ (phase never reaches −180°) |

### Step 3: Phase Margin Calculation

At crossover frequency ωc where |L_inner(jωc)| = 1:

```
        25·√(ωc² + 16)
|L| =  ──────────────── = 1   →   solving numerically:  ωc = 25.31 rad/s
              ωc²
```

Phase at crossover:
```
∠L_inner(jωc) = ∠(jωc + 4) − ∠(jωc)²
              = arctan(ωc/4) − 180°
              = arctan(25.31/4) − 180°
              = arctan(6.33) − 180°
              = 81.0° − 180°
              = −99°

PM = 180° + (−99°) = 81° ✓
```

### Step 4: Closed-Loop Transfer Function

```
           L_inner(s)          25(s+4)
T_inner = ──────────── = ──────────────────
          1+L_inner(s)     s² + 25s + 100
                            ↑
                   characteristic polynomial
```

### Step 5: Closed-Loop Poles

Solve the characteristic polynomial:
```
s² + 25s + 100 = 0

       −25 ± √(625 − 400)     −25 ± 15
s =   ─────────────────────  = ──────────
               2                   2

→  s₁ = −5    (dominant — slower)
   s₂ = −20   (non-dominant — 4× faster, effectively invisible)
```

Read ζ and ωn directly from `s² + 2ζωn·s + ωn² = 0`:
```
ωn²  = 100   →   ωn = 10 rad/s
2ζωn = 25    →   ζ  = 25/20 = 1.25   (overdamped)
```

**Dominant pole at s = −5:**
- Time constant τ = 1/5 = 0.2 s
- Settling time ≈ 4τ = 0.8 s (inner loop settles fast, as required)

**Non-dominant pole at s = −20:**
- Time constant = 0.05 s — dies out 4× faster, contributes only an initial transient

### Step 6: Verification — Pole Placement Formula

Forward check: if you choose ωn = 10, ζ = 1.25:
```
Kp_θ = ωn² · I  = 100 × 0.125 = 12.5  ✓
Kd_θ = 2ζωn · I =  25 × 0.125 = 3.125 ✓
```

---

## 4. Outer Loop — Full Derivation

### Step 1: The Outer Plant (what the outer loop actually sees)

The outer loop commands θ_ref → inner CL tracks it → drone accelerates → x moves.

```
                         T_inner(s)            G_x(s)
θ_ref ─────────────────────────────────────────────────── x
        25(s+4)/(s²+25s+100)      9.81/s²


G_outer_plant(s) = T_inner(s) · G_x(s)

                    25(s+4)          9.81
                = ──────────────  ·  ─────
                   s²+25s+100         s²

                    245.25·(s+4)
                = ───────────────────────────
                   s²·(s²+25s+100)

                    245.25·(s+4)
                = ─────────────────────────
                   s²·(s+5)·(s+20)
```

| Feature | Value |
|---|---|
| OL poles | s = 0, 0, −5, −20 |
| OL zeros | s = −4 (inherited from inner CL) |

> **Why not just use g/s²?**
> At low frequencies (ω ≪ ωn_inner = 10 rad/s), T_inner ≈ 1 and G_outer_plant ≈ g/s².
> But at the outer crossover (ωc ≈ 9.60 rad/s), the inner CL is NOT transparent —
> it subtracts ~20° of phase. Using g/s² gives PM = 84° (wrong). The correct
> canonical outer PM using the full cascade plant is **64°**.

### Step 2: Controller

```
C_outer(s) = Kp_x + Kd_x·s
           = 0.8 + 0.9s
           = 0.9·(s + 0.889)
                      ↑
              zero at s = −0.889  (= Kp_x/Kd_x = 0.8/0.9)
```

### Step 3: Open-Loop Transfer Function

```
L_outer(s) = C_outer(s) · G_outer_plant(s)

             0.9·(s+0.889) · 245.25·(s+4)
           = ─────────────────────────────────
                    s²·(s+5)·(s+20)

             220.7·(s+0.889)·(s+4)
           = ──────────────────────────
               s²·(s+5)·(s+20)
```

| Feature | Value |
|---|---|
| OL poles | s = 0, 0, −5, −20 |
| OL zeros | s = −0.889, −4 |
| System Type | 2 |
| Gain Margin | ∞ |

### Step 4: Phase Margin Calculation (Full Cascade)

At ωc = 9.60 rad/s, compute the phase contribution of each factor:

```
∠C_outer(j9.6)    = arctan(9.60/0.889) = arctan(10.80) ≈ +84.7°
∠(j9.6 + 4)       = arctan(9.60/4.00)  = arctan(2.40)  ≈ +67.4°
∠(j9.6)²          = −180°
∠(j9.6² + 25·j9.6 + 100):
   = (−92.16 + 100) + j240 = 7.84 + j240
   = arctan(240/7.84) = arctan(30.6)  ≈ +88.1°

∠L_outer = 84.7° + 67.4° − 180° − 88.1° = −116°

PM = 180° + (−116°) = 64° ✓
```

**The inner CL's 88.1° phase lag is what reduces PM from 84° (simplified) to 64° (full cascade).**

### Step 5: Closed-Loop Characteristic Polynomial

Multiply out the denominator + numerator of L_outer:

```
Char. poly = s²·(s²+25s+100) + C_outer·245.25·(s+4)
           = s⁴ + 25s³ + 100s²  +  (0.8+0.9s)·245.25·(s+4)

Expand (0.8+0.9s)(s+4) = 0.9s² + 4.4s + 3.2

× 245.25:  220.7s² + 1079s + 784.8

Full char. poly:
   s⁴ + 25s³ + (100+220.7)s² + 1079s + 784.8
 = s⁴ + 25s³ + 320.7s² + 1079s + 784.8
```

**Routh stability check** — first column must be all positive:

```
Row 1:  1.0
Row 2:  25.0
Row 3:  (25×320.7 − 1079) / 25  =  (8017.5 − 1079) / 25  =  277.6
Row 4:  (277.6×1079 − 25×784.8) / 277.6  =  (299,564 − 19,620) / 277.6  =  1008.4
Row 5:  784.8

All positive → stable ✓
```

*Verified against `outputs/analysis_results.json`: `[1.0, 25.0, 277.561, 1008.413, 784.8]`*

### Step 6: Closed-Loop Poles (4 roots)

```
s⁴ + 25s³ + 320.7s² + 1079s + 784.8 = 0

→  s₁,₂ = −10.27 ± j10.96   (complex conjugate pair — fast, inner-like)
   s₃   = −3.46              (real)
   s₄   = −1.005             (real — DOMINANT, slowest)
```

**Dominant pole at s = −1.005:**
- Time constant = 1/1.005 ≈ 1.0 s
- Settling time ≈ 4 × 1.0 = **4 s** ✓ (matches time-domain simulation: Ts = 4.01 s)

Effective outer ζ from dominant pair ≈ 1.2 (overdamped in full 4th-order sense — the two real poles dominate).

---

## 5. Summary Table — All Results

```
                    INNER LOOP                  OUTER LOOP
                    ──────────────────          ────────────────────────────
Plant               G = 8/s²                   G = 245.25(s+4)/[s²(s+5)(s+20)]

Controller          C = 12.5 + 3.125s          C = 0.8 + 0.9s
                    zero @ s = −4              zero @ s = −0.889

Open-Loop TF        L = 25(s+4)/s²             L = 220.7(s+0.889)(s+4)/[s²(s+5)(s+20)]

OL crossover ωc     25.31 rad/s                9.60 rad/s
Phase Margin        81°                        64°  (full cascade; 84° simplified — wrong)
Gain Margin         ∞                          ∞

CL char. poly       s²+25s+100                 s⁴+25s³+320.7s²+1079s+784.8
CL poles            −5, −20  (real)            −10.27±j10.96, −3.46, −1.005

Design ζ            1.25  (overdamped)         effective ζ ≈ 1.2 (dominant real poles)
Design ωn           10 rad/s                   ωn_dominant ≈ 1.0 rad/s (pole at −1.005)
Settling time       ~0.8 s                     ~4.0 s

Cascade ratio       ωc_inner/ωc_outer = 25.31/9.60 = 2.64×
```

---

## 6. The Full Signal Chain

```
             INNER LOOP                         OUTER LOOP
   ┌─────────────────────────────┐   ┌──────────────────────────────┐
   │                             │   │                              │
τ→[1/(0.125s²)]→ θ              │   │      θ_ref                   │
   ↑             │               │   │        ↑                     │
   └──[C_inner]──┘               │   │     [C_outer] ←── x ──[g/s²]┘
    (12.5+3.125s)                 │   │    (0.8+0.9s)
    PM=81°, ωc=25.31 rad/s       │   │    PM=64°, ωc=9.60 rad/s
    poles: −5, −20               │   │    dominant pole: −1.005
                                 │   │
                    T_inner ─────┘   │
                 (the inner CL is    │
                  the "actuator"     │
                  seen by outer loop)│
                                     └──────────────────────────────
```

---

## 7. Key Insight: Why the Inner CL Costs 20° in the Outer PM

At the outer crossover ωc = 9.60 rad/s, the inner CL has not fully settled:

```
T_inner(j9.60) = 25(j9.60+4) / ((j9.60)²+25·j9.60+100)
               = 25(4+j9.60) / (7.84+j240)

Phase of numerator:  arctan(9.60/4)   = +67.4°
Phase of denominator: arctan(240/7.84) = +88.1°

Phase contribution of T_inner = 67.4° − 88.1° = −20.7°
```

This −20.7° is the "inner CL tax" on the outer PM.
Simplified model ignores it → PM = 84°.
Full cascade model includes it → PM = **64°** (canonical).

> **Rule:** Always compute outer PM using the full cascade plant. The 64° is what the
> physical system actually has. The 84° is a useful approximation for intuition only.
