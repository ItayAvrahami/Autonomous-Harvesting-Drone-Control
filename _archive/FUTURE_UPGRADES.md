# TEVEL Drone Simulator — Future Upgrades Roadmap

> **Status:** Current sim is complete and working (final controller: dual-axis PID/FSM, 11/11 scenarios pass).  
> **Geometry fix applied:** `e_tip` is now measured from fruit SURFACE (not center). Tip holds at 0.94 m (2 cm outside fruit surface). See `outputs/FULL_DESIGN_REPORT.md` §0 for full details.  
> **Note:** The “Gain Design & Auto-Tune Workflow” section below is historical (already completed). Keep only later-phase items as active roadmap.

---

## 🟢 COMPLETED (Historical) — Gain Design & Auto-Tune Workflow

**Goal:** Replace hand-tuned gains with a validated, simulation-backed optimal design.  
**Status:** Completed.

### Step 0 — Baseline Snapshot ✅ (Do First — Rollback Point)
- Copy all current `extended_sim/` outputs → `extended_sim/baseline_v1/`
- Export current gains → `extended_sim/baseline_v1/gains_v1.json`
- **Test:** Folder exists with `results.json`, `gains_v1.json`, all plots
- **Script:** `save_baseline.py`

### Step 1 — Global Optimal Gain Search ✅
- Grid search + Nelder-Mead across ALL 11 scenarios simultaneously
- Cost = `2*peak_e + 5*final_e + 0.5*sat + 2*peak_e_y + 100*(no_crossing_fail)`
- **Goal:** Find single gain set where wind scenarios (3,4,9) pass
- **Test:** `autotune_result.json` has lower cost than baseline; wind scenarios pass
- **Script:** `tevel_autotune.py`

### Step 2 — Per-FSM-State Gain Tuning ✅
- Optimize each FSM state independently (FAST→speed, SLOW/HOLD→precision, ABORT→safety)
- **Test:** Per-state cost lower than global optimal; no regression on passing scenarios
- **Script:** `tevel_fsm_tuning.py` (or extend `tevel_autotune.py`)

### Step 3 — Interactive Design Tool ✅
- Single Tkinter window: Root Locus + Bode (live) → Run Sim → Auto-Tune
- User picks poles/zeros on plot → gains update → click "Run" → see all 11 scenario results
- Auto-Tune button: Nelder-Mead from current slider gains → before/after comparison
- **Test:** UI launches, sim runs in <30s, auto-tune converges
- **Script:** `tevel_gain_designer.py`

**⚠️ Rule:** `tevel_extended_sim.py` is never modified — all new scripts import from it.

---

---

## Phase 1 — Physical Controller Design (Before Simulation)

**The gap today:** Gains were chosen by intuition and trial-and-error.  
**The upgrade:** Show the physics → derive gain constraints analytically → pick gains from feasible region → then simulate.

### 1A. Inner Loop Analysis (Pitch / Roll)

The inner loop plant is:
```
G_inner(s) = 1 / (I·s²)    (double integrator)
```

**Tools to implement:**
- **Root Locus** of the PD controller `C(s) = kp_θ + kd_θ·s`  
  Show how closed-loop poles move as kp_θ and kd_θ vary.  
  Mark the current operating point (kp_θ=12.5, kd_θ=3.125).  
  Mark the stability boundary and the critically-damped line (ζ=1).

- **Bode plot** of open-loop `C(s)·G_inner(s)`  
  Show gain margin, phase margin.  
  Highlight the current design (PM = 81° — comfortably overdamped; the range 45–80° covers good transient behavior).

- **Feasible region plot (2D heatmap)**  
  Axes: kp_θ vs kd_θ  
  Color: phase margin (green = 45°–70°, red = unstable)  
  Overlay the current gains and suggest better region.

**Script to create:** `tevel_inner_loop_analysis.py`  
Output: 3-panel matplotlib figure saved as `inner_loop_analysis.png`

---

### 1B. Outer Loop Analysis (Position X / Y)

The outer loop sees the closed inner loop as a fast attitude actuator.  
Approximate outer plant (assuming inner loop is fast):
```
G_outer(s) ≈ g / s²    (gravity-coupled double integrator)
```

**Tools to implement:**
- **Root Locus** of outer PD `C_outer(s) = kp_x + kd_x·s`  
  Show how closed-loop poles move as kp_x varies (kd_x fixed) and vice versa.

- **Bandwidth / settling time contours**  
  2D plot: kp_x vs kd_x  
  Contours: settling time ts (color), overshoot % (dashed lines)  
  Mark current gains per FSM state with labeled dots:  
  `AF(0.80,0.90)`, `AS(0.40,0.60)`, `TH(0.30,0.80)`, `HNF(0.25,0.70)`, `AR(0.60,0.80)`

- **Sensitivity to wind**: Add disturbance rejection curve  
  Show how much steady-state error a 2N wind causes at each gain setting  
  → justifies WHY we need the FSM (soft gains near fruit → worse disturbance rejection → acceptable because FSM aborts)

**Script to create:** `tevel_outer_loop_analysis.py`  
Output: `outer_loop_analysis.png`

---

### 1C. Interactive Gain Picker (Optional — impressive demo)

A Tkinter/matplotlib widget:
- Sliders for kp_θ, kd_θ, kp_x, kd_x
- Live Root Locus and Bode update as sliders move
- Color indicator: GREEN (stable, good PM) / YELLOW (marginal) / RED (unstable)
- "Run Simulation" button → passes current slider gains to `run_scenario()` → shows result immediately

**Script to create:** `tevel_gain_picker.py`

---

## Phase 2 — Auto-Tune Demo

**Goal:** Start from the current hand-tuned gains (initial guess), run an automated search, and show the improvement in a before/after visualization. Very impressive for presentations.

### 2A. Cost Function Definition

```python
def cost(gains: np.ndarray) -> float:
    kp_x, kd_x, kp_theta, kd_theta = gains

    total = 0.0
    for cfg in build_scenarios():
        r = run_scenario_with_gains(cfg, kp_x, kd_x, kp_theta, kd_theta)
        total += (
            w1 * r.peak_e_tip        # penalize large overshoot
          + w2 * r.final_e_tip       # penalize steady-state error
          + w3 * r.sat_ratio         # penalize actuator saturation
          + w4 * r.peak_e_y_tip      # Y-axis overshoot
          + w5 * (1 if not r.no_crossing_ok else 0)  # hard penalty for crossing
        )
    return total

# Suggested weights:
# w1=2.0, w2=5.0, w3=0.5, w4=2.0, w5=100.0
```

### 2B. Search Methods (implement in order of complexity)

| Method | Complexity | Notes |
|--------|-----------|-------|
| **Grid Search** | Low | Sweep kp_x ∈ [0.2,1.2], kd_x ∈ [0.4,1.4], 20×20 grid. Slow but shows full landscape |
| **Nelder-Mead** | Medium | `scipy.optimize.minimize(cost, x0, method='Nelder-Mead')`. Fast, no gradients needed |
| **Differential Evolution** | Medium | `scipy.optimize.differential_evolution`. Global search, better than Nelder-Mead |
| **Bayesian Optimization** | High | `scikit-optimize` or `optuna`. Best for expensive black-box functions |

**Start with Grid Search** for the visual — then Nelder-Mead for the "live converging" demo.

### 2C. Auto-Tune Visualizer

**Script to create:** `tevel_autotune.py`

```
Layout:
┌──────────────────────────────────────────┐
│  COST LANDSCAPE (2D heatmap kp_x vs kd_x)│
│  - color = total cost                    │
│  - white dot = current best              │
│  - red dot = initial guess               │
│  - trajectory of search shown            │
├──────────────────────────────────────────┤
│  CONVERGENCE PLOT                        │
│  - cost vs iteration                     │
│  - horizontal line = initial cost        │
├──────────────────────────────────────────┤
│  BEFORE / AFTER comparison table        │
│  Scenario | peak_eX (before) | (after)  │
│  ---------|-----------------|-----------|│
│  Wind X   |   27.3 cm       |  14.1 cm  │
└──────────────────────────────────────────┘
```

**Animation:** Show the optimizer dot moving across the cost landscape in real-time  
**Output:** Print final optimized gains, save `autotune_result.json`

### 2D. Per-FSM-State Tuning (Advanced)

Instead of tuning one global gain set, tune each FSM state independently:
- APPROACH_FAST: optimize for speed (minimize settling time)
- APPROACH_SLOW: optimize for low overshoot (minimize peak_e)
- HOLD_NEAR_FRUIT: optimize for disturbance rejection while holding
- ABORT_RETREAT: optimize for retreat speed

This is a **multi-objective problem** — show Pareto front between speed and safety.

---

## Phase 3 — Richer Physics Model

**Goal:** Make the simulation more realistic — currently it is a linearized hover model.

### 3A. Full Nonlinear Dynamics

Currently:
```
ẍ = g·θ   (linearized: sin(θ) ≈ θ)
```

Upgrade to:
```
ẍ = g·sin(θ)·cos(φ)   (full nonlinear, coupled roll-pitch)
ÿ = g·sin(φ)·cos(θ)
z̈ = F_thrust/m − g    (add altitude channel)
```

**New state:** 12D `[x, ẋ, y, ẏ, z, ż, φ, φ̇, θ, θ̇, ψ, ψ̇]`  
**Controller:** Need altitude PID loop added

### 3B. Arm Flexibility (Not Rigid)

Current model: arm is perfectly rigid.  
Upgrade: add a bending mode (spring-damper at attachment point):
```
τ_bend = k_flex·(θ_tip − θ_drone) + c_flex·(θ̇_tip − θ̇_drone)
```
Effect: tip vibrates when drone changes attitude quickly → harder to control near fruit.

### 3C. Wind Gust Model

Current: rectangular pulse wind force.  
Upgrade: Dryden turbulence model (standard aerospace gust model):
```python
# Band-limited white noise passed through Dryden filter
# W_u(s) = σ_u * sqrt(2·L_u/π·V) / (1 + L_u/V · s)
```
Shows how controller handles realistic continuous turbulence vs. step gust.

### 3D. Motor Dynamics

Current: torque is instantaneous.  
Upgrade: first-order motor lag:
```
τ_actual(s) = τ_cmd(s) / (τ_motor·s + 1)   where τ_motor ≈ 0.05s
```
This reduces effective bandwidth and makes aggressive gains less stable.

---

## Phase 4 — Visualizer Upgrades

### 4A. 3D View (matplotlib or pyOpenGL)

Replace the two 2D views with a single interactive 3D scene:
- Drone body as 3D X-config frame
- Arm as a 3D cylinder
- Fruit as a 3D sphere
- Camera can be rotated with mouse drag

**Library options:** `matplotlib` with `mpl_toolkits.mplot3d` (easy) or `pyOpenGL` (smooth)

### 4B. Trajectory Trail

Show the last N seconds of drone path and tip path as fading colored trail  
→ makes it immediately obvious when the drone oscillates vs converges smoothly.

### 4C. Real-Time Plots Panel

Below the views, add live-updating time-series plots:
- `x_tip` vs time (with x_fruit line)
- `θ` vs time
- `τ` vs time (with saturation band)
- FSM state vs time (color-coded bar)

These update during animation playback, not just in the metrics panel.

### 4D. Export to Video

Add "Record" button → saves animation frames → generates MP4 using `imageio` or `ffmpeg`  
Useful for presentations and homework submission.

---

## Phase 5 — Presentation / Report Extras

### 5A. Auto-Generate Report

Script that runs all 11 scenarios and generates a PDF report with:
- System description
- Controller architecture diagram
- Root locus / Bode plots
- Results table (all 11 scenarios, pass/fail)
- Trajectory plots

**Library:** `reportlab` or `matplotlib` multi-page PDF

### 5B. Sensitivity Analysis

For each scenario, show how much the final error changes when each gain is ±10%:
```
Scenario 3 (Wind X):
  kp_x +10% → peak_e: 27.3 → 24.1 cm  (better)
  kd_x +10% → peak_e: 27.3 → 22.8 cm  (better, more sensitive)
  kp_θ +10% → peak_e: 27.3 → 25.9 cm  (marginal)
```
Shows which gains matter most → guides tuning effort.

### 5C. FSM State Machine Diagram

Auto-generate a visual FSM diagram (using `graphviz` or `matplotlib` patches):
- Nodes = 5 states (colored by type: approach / hold / abort)
- Edges = transitions with conditions labeled
- Active state highlighted in real-time during animation

---

## Implementation Priority

| Phase | Effort | Impressiveness | Do First? |
|-------|--------|---------------|-----------|
| 1A Inner loop (Root Locus + Bode) | Low | High ⭐⭐⭐ | ✅ Yes |
| 1B Outer loop (feasible region) | Low | High ⭐⭐⭐ | ✅ Yes |
| 2B Grid search + landscape | Medium | Very high ⭐⭐⭐⭐ | ✅ Yes |
| 2C Auto-tune visualizer | Medium | Very high ⭐⭐⭐⭐ | ✅ Yes |
| 4C Real-time plots | Low | Medium ⭐⭐ | Maybe |
| 4D Export to video | Low | High ⭐⭐⭐ | Maybe |
| 3A Full nonlinear | High | Medium ⭐⭐ | Later |
| 3C Dryden turbulence | Medium | Medium ⭐⭐ | Later |
| 5A Auto PDF report | Medium | High ⭐⭐⭐ | Later |

---

## Suggested Next Session Start

1. **Run** `python tevel_visualizer.py` — verify current state
2. **Create** `tevel_inner_loop_analysis.py` — Root Locus + Bode for inner loop (Phase 1A)
3. **Create** `tevel_outer_loop_analysis.py` — feasible gain region (Phase 1B)
4. **Create** `tevel_autotune.py` — grid search + Nelder-Mead + before/after (Phase 2B+2C)

---

*Written at end of design session. See `outputs/FULL_DESIGN_REPORT.md` for current system state.*
