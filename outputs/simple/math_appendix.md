# Math Appendix — Simple Cascade PD Controller
### TEVEL Drone Fruit Harvesting — Baseline Analysis

---

## 1. Physical Parameters

| Symbol | Value | Description |
|--------|-------|-------------|
| m | 2.0 kg | Drone mass |
| g | 9.81 m/s² | Gravity |
| I | 0.125 kg·m² | Moment of inertia about pitch axis |
| L_motor | 0.25 m | Motor arm length from CG |
| F_max | 9.81 N (1 kgf) | Max thrust per motor |
| θ_max | 0.25 rad | Max angle reference (safety saturation) |
| τ_max | 3.47 N·m | Max pitch torque (X config) |
| kp_θ | 8.0 | Inner proportional gain |
| kd_θ | 2.5 | Inner derivative gain |
| kp_x | 0.8 | Outer proportional gain |
| kd_x | 0.9 | Outer derivative gain |

---

## 2. Motor Operating Point

At hover, total thrust = weight:

$$F_{total} = m \cdot g = 2.0 \times 9.81 = 19.62 \text{ N}$$

With 4 motors:

$$F_{hover} = \frac{m \cdot g}{4} = \frac{19.62}{4} = 4.905 \text{ N per motor}$$

Hover throttle:

$$\text{throttle}_{hover} = \frac{F_{hover}}{F_{max}} = \frac{4.905}{9.81} = 50\%$$

> **Key property:** Hovering at exactly 50% throttle means the motor has equal headroom up and down — full symmetric torque range available in both pitch directions. No capacity is wasted.

---

## 3. Pitch Torque: + Config vs X Config

### 3.1 Plus (+) Configuration

In + config, only the **front and back motors** contribute to pitch torque. Left and right motors are on the roll axis only.

```
        Front (F_f)
           |
Left ——— CG ——— Right      (left/right do NOT contribute to pitch)
           |
        Back (F_b)
```

$$\tau_{pitch}^{+} = (F_{front} - F_{back}) \times L_{motor}$$

At maximum (front at F_max, back at zero):

$$\tau_{max}^{+} = F_{max} \times L_{motor} = 9.81 \times 0.25 = \mathbf{2.45 \text{ N·m}}$$

Since the drone hovers at 50%, symmetric differential gives the same result:

$$\tau_{max}^{+} = 2 \times \Delta F_{max} \times L_{motor} = 2 \times 4.905 \times 0.25 = 2.45 \text{ N·m}$$

### 3.2 Cross (X) Configuration

In X config, **all 4 motors** contribute to pitch. Each motor is at 45° to the pitch axis, so its effective moment arm is:

```
  FL(↑)      FR(↑)
     \  45°  /
      \  CG  /        effective arm = L × cos(45°)
      /      \
  BL(↓)      BR(↓)
```

$$L_{eff} = L_{motor} \times \cos(45°) = 0.25 \times 0.707 = 0.177 \text{ m}$$

$$\tau_{pitch}^{X} = (F_{FL} + F_{FR} - F_{BL} - F_{BR}) \times L_{eff}$$

At maximum (front pair at F_max, back pair at zero):

$$\tau_{max}^{X} = 2 \times F_{max} \times L_{eff} = 2 \times 9.81 \times 0.177 = \mathbf{3.47 \text{ N·m}}$$

### 3.3 Why X Config Has More Torque

Although each motor arm is shorter by cos(45°) ≈ 0.707, four motors contribute instead of two. Net effect:

$$\frac{\tau_{max}^{X}}{\tau_{max}^{+}} = \frac{4 \times \cos(45°)}{2} = 2 \times 0.707 = \sqrt{2} \approx 1.41$$

**X config provides √2 ≈ 41% more pitch torque than + config with identical hardware.**

> **Intuition:** Like opening a door — pushing with 4 fingers at a slight angle beats pushing with 2 fingers straight on, because the extra fingers outweigh the small angle penalty.

---

## 4. Motor-Constrained Maximum Natural Frequency

### 4.1 Derivation

The inner PD controller outputs a torque command:

$$\tau(t) = k_{p\theta} \cdot e_\theta(t) + k_{d\theta} \cdot \dot{e}_\theta(t)$$

At the **first instant** of a step reference command (t = 0⁺), angular velocity is zero, so:

$$\tau(0^+) = k_{p\theta} \cdot e_\theta(0^+) = k_{p\theta} \cdot \theta_{max}$$

(The largest possible initial error equals θ_max — the maximum reference the outer loop commands.)

For the motor **not to saturate**, this must stay within the physical limit:

$$k_{p\theta} \cdot \theta_{max} \leq \tau_{motor}$$

$$k_{p\theta} \leq \frac{\tau_{motor}}{\theta_{max}}$$

The inner closed-loop natural frequency is defined by:

$$\omega_n^2 = \frac{k_{p\theta}}{I} \quad \Rightarrow \quad k_{p\theta} = \omega_n^2 \cdot I$$

Substituting:

$$\omega_n^2 \cdot I \leq \frac{\tau_{motor}}{\theta_{max}}$$

$$\boxed{\omega_{n,max} = \sqrt{\frac{\tau_{motor}}{I \cdot \theta_{max}}}}$$

### 4.2 Numerical Results

| Config | τ_motor | ωn_max | Our ωn | Usage |
|--------|---------|--------|--------|-------|
| **+** | 2.45 N·m | √(2.45 / 0.125×0.25) = √78.5 = **8.86 rad/s** | 8.0 | 90% |
| **X** | 3.47 N·m | √(3.47 / 0.125×0.25) = √111 = **10.54 rad/s** | 8.0 | 76% |

Our design: **ωn = 8.0 rad/s** — operating at 90% of the + config ceiling and 76% of the X config ceiling.

### 4.3 Torque Demand at Design Point

At max step input (θ_ref = θ_max = 0.25 rad):

$$\tau_{demand} = k_{p\theta} \cdot \theta_{max} = 8.0 \times 0.25 = 2.00 \text{ N·m}$$

| Config | τ_available | τ_demand | Margin |
|--------|-------------|----------|--------|
| + | 2.45 N·m | 2.00 N·m | 0.45 N·m (18%) |
| X | 3.47 N·m | 2.00 N·m | 1.47 N·m (42%) |

> **Physical intuition:** ωn_max is the exact boundary where the motor's maximum push perfectly matches the maximum torque demand at the first instant of the largest possible reference step. Above it: motor saturates, linear model breaks down. Below it: linear, predictable, safe.

---

## 5. Inner Loop — KGH Derivation

### 5.1 Plant

Torque to angle (rigid body rotation):

$$G_\theta(s) = \frac{\theta(s)}{\tau(s)} = \frac{1}{I \cdot s^2} = \frac{1}{0.125 \cdot s^2} = \frac{8}{s^2}$$

### 5.2 Controller

PD controller:

$$C_\theta(s) = k_{p\theta} + k_{d\theta} \cdot s = k_{d\theta}\left(s + \frac{k_{p\theta}}{k_{d\theta}}\right) = 2.5\left(s + 3.2\right)$$

### 5.3 Open-Loop Transfer Function (KGH)

$$L_{in}(s) = C_\theta \cdot G_\theta = \frac{k_{d\theta}}{I} \cdot \frac{s + k_{p\theta}/k_{d\theta}}{s^2} = K \cdot \frac{s + 3.2}{s^2}$$

where **K = kd_θ / I = 2.5 / 0.125 = 20**.

- OL poles: double pole at **{0, 0}** (double integrator)
- OL zero: at **s = −3.2**

### 5.4 Closed-Loop Analysis

Characteristic equation:

$$s^2 + k_{d\theta}/I \cdot s + k_{p\theta}/I = s^2 + 20s + 64 = 0$$

Closed-loop poles:

$$s = \frac{-20 \pm \sqrt{400 - 256}}{2} = \frac{-20 \pm 12}{2} \Rightarrow s = -4, \; s = -16$$

System parameters:

$$\omega_n = \sqrt{64} = 8 \text{ rad/s}, \quad \zeta = \frac{20}{2 \times 8} = 1.25 \quad \text{(overdamped)}$$

$$\%OS = 0\%, \quad t_s \approx \frac{4}{|\text{dominant pole}|} = \frac{4}{4} = 1 \text{ s}$$

### 5.5 Root Locus Story

| K value | Behavior |
|---------|----------|
| K = 0 | Both poles at origin (double integrator) |
| 0 < K < 12.8 | Complex conjugate pair → underdamped |
| K = 12.8 | Break-in at s = −6.4 → critically damped |
| **K = 20 (design)** | **Real poles at −4 and −16 → overdamped, 0% OS** |

Critical gain: K_crit = (kp_θ/kd_θ)² × I / 4 = 12.8

---

## 6. Outer Loop — KGH Derivation

### 6.1 Effective Plant

With the inner loop closed, the drone attitude tracks θ_ref approximately as unity. The position plant seen by the outer controller is:

$$G_x(s) = \frac{x(s)}{\theta_{ref}(s)} = \frac{g}{s^2} \cdot T_{in}(s)$$

where T_in(s) is the inner closed-loop transfer function:

$$T_{in}(s) = \frac{k_{d\theta}/I \cdot (s + 3.2)}{s^2 + 20s + 64} = \frac{20(s+3.2)}{(s+4)(s+16)}$$

So:

$$G_x^{eff}(s) = \frac{g/I \cdot k_{d\theta} \cdot (s+3.2)}{s^2(s+4)(s+16)}$$

### 6.2 Outer Controller

$$C_x(s) = k_{p_x} + k_{d_x} \cdot s = k_{d_x}\left(s + \frac{k_{p_x}}{k_{d_x}}\right) = 0.9\left(s + 0.889\right)$$

### 6.3 Outer Open-Loop KGH

$$L_{out}(s) = K_{out} \cdot \frac{(s+0.889)(s+3.2)}{s^2(s+4)(s+16)}$$

where:

$$K_{out} = k_{d_x} \cdot \frac{g}{I} \cdot k_{d\theta} = 0.9 \times 78.48 \times 2.5 = 176.58$$

- OL poles: **{0, 0, −4, −16}**
- OL zeros: **{−0.889, −3.2}**

### 6.4 Closed-Loop Poles (at K_out = 176.58)

| Pole | Nature |
|------|--------|
| s = −1.006 | Dominant real pole (governs ts) |
| s = −2.844 | Real pole (faster) |
| s = −8.07 ± j10.50 | Complex pair (ζ = 0.61, fast, ωn = 13.2 rad/s) |

Dominant pole → ts_outer ≈ 4/1.006 ≈ **4 s**

---

## 7. Stability Margins

| Loop | Phase Margin | Gain Margin | Crossover ωc |
|------|-------------|-------------|--------------|
| Inner | **81°** | ∞ (no GM crossing) | 20.2 rad/s |
| Outer | **58.6°** | ~12 dB | 9.3 rad/s |

Cascade separation ratio: ωc_inner / ωc_outer = 20.2 / 9.3 = **2.2×**

---

## 8. Bode Form Expressions

### 8.1 Inner Loop — Open Loop

```
              kd_th/I * (1 + jw / (kp_th/kd_th))
L_in(jw) = ─────────────────────────────────────────
                        (jw)^2

  K    = kd_th / I          = 2.5 / 0.125       = 20
  z1   = kp_th / kd_th      = 8.0 / 2.5         = 3.2

|L_in| dB = 20*log(K/z1) + 20*log|1 + jw/z1| - 40*log(w)
angle L_in = arctan(w/z1) - 180 deg
```

Double integrator gives -180 deg base phase. Zero at z1=3.2 adds phase lead back.
Result: PM = 81 deg at wc = 20.2 rad/s.

---

### 8.2 Inner Loop — Closed Loop

Overdamped (zeta=1.25) — factors into two real poles:

```
                              1
T_in(jw) = ───────────────────────────────────────────────
            (1 + jw/p1) * (1 + jw/p2)

  wn   = sqrt(kp_th / I)              = sqrt(8/0.125)      = 8 rad/s
  zeta = kd_th / (2*wn*I)             = 2.5 / (2*8*0.125)  = 1.25
  p1   = wn*(zeta - sqrt(zeta^2-1))   = 8*(1.25-0.75)      = 4
  p2   = wn*(zeta + sqrt(zeta^2-1))   = 8*(1.25+0.75)      = 16

|T_in| dB = -20*log|1 + jw/p1| - 20*log|1 + jw/p2|
angle T_in = -arctan(w/p1) - arctan(w/p2)
```

DC gain = 0 dB. No resonance peak (overdamped). BW = 23.1 rad/s.

---

### 8.3 Outer Loop — Open Loop

```
           K_out * (1 + jw/z_x) * (1 + jw/z_in)
L_out(jw) = ──────────────────────────────────────────────
             (jw)^2 * (1 + jw/p1) * (1 + jw/p2)

  K_out = kd_x * (g/I) * kd_th   = 0.9*(9.81/0.125)*2.5  = 176.58
  z_x   = kp_x / kd_x            = 0.8 / 0.9              = 0.889
  z_in  = kp_th / kd_th          = 8.0 / 2.5              = 3.2
  p1    = 4   (inner CL dominant pole)
  p2    = 16  (inner CL fast pole)

  DC gain = K_out / (z_x * z_in)
          = 176.58 / (0.889 * 3.2)
          = 62.1  ->  35.9 dB

|L_out| dB = 20*log(K_out/(z_x*z_in))
           + 20*log|1 + jw/z_x|
           + 20*log|1 + jw/z_in|
           - 40*log(w)
           - 20*log|1 + jw/p1|
           - 20*log|1 + jw/p2|

angle L_out = arctan(w/z_x) + arctan(w/z_in)
            - 180 deg
            - arctan(w/p1) - arctan(w/p2)
```

PM = 58.6 deg at wc = 9.3 rad/s.

---

### 8.4 Outer Loop — Closed Loop

Three factors: dominant real pole + second real pole + complex pair:

```
              1                  1                        1
T_out = ──────────── * ──────────────── * ──────────────────────────────────
        (1+jw/pd1)     (1+jw/pd2)         1-(w/wn_c)^2 + j*2*zeta_c*w/wn_c

  pd1    = dominant outer CL pole  (set by kp_x, kd_x, kp_th, kd_th, I, g) = 1.006
  pd2    = second real pole                                                  = 2.844
  wn_c   = complex pair natural frequency                                    = 13.2 rad/s
  zeta_c = complex pair damping ratio                                        = 0.61

  All four poles are roots of the characteristic equation:
    s^4 + (p1+p2)*s^3 + (p1*p2)*s^2 + K_out*(z_x+z_in)*s + K_out*z_x*z_in = 0

  Numerically:
    s^4 + 20*s^3 + 64*s^2 + 176.58*(0.889+3.2)*s + 176.58*(0.889*3.2) = 0

|T_out| dB = -20*log|1 + jw/pd1|
           - 20*log|1 + jw/pd2|
           - 20*log|1 - (w/wn_c)^2 + j*2*zeta_c*w/wn_c|

angle T_out = -arctan(w/pd1)
            - arctan(w/pd2)
            - arctan( 2*zeta_c*(w/wn_c) / (1-(w/wn_c)^2) )
```

DC gain = 0 dB. Dominant pole at pd1=1.006 sets BW = 15.15 rad/s.
Complex pair (zeta_c=0.61) causes slight peaking around w~10 rad/s, negligible in time response.

---

## 9. Summary: Design Constraint Chain

$$\underbrace{\tau_{motor}}_{\text{hardware}} \geq \underbrace{k_{p\theta} \cdot \theta_{max}}_{\text{peak demand}} = \underbrace{\omega_n^2 \cdot I \cdot \theta_{max}}_{\text{control spec}}$$

$$\Downarrow$$

$$\omega_n \leq \sqrt{\frac{\tau_{motor}}{I \cdot \theta_{max}}} = \begin{cases} 8.86 \text{ rad/s} & \text{(+ config)} \\ 10.54 \text{ rad/s} & \text{(X config)} \end{cases}$$

$$\Downarrow$$

$$\text{Design choice: } \omega_n = 8.0 \text{ rad/s} \Rightarrow k_{p\theta} = \omega_n^2 \cdot I = 64 \times 0.125 = 8 \checkmark$$

$$\Downarrow$$

$$\zeta = \frac{k_{d\theta}}{2\omega_n I} = \frac{2.5}{2 \times 8 \times 0.125} = 1.25 \Rightarrow \text{overdamped, } \%OS = 0\% \checkmark$$
