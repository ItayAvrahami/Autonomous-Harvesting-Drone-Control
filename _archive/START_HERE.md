# TEVEL Drone — New Agent Start Here

> **Read this file first.** It tells you what this project is, what is already done,
> where every important file lives, and what to read next depending on your task.

---

## Project in One Sentence

Agricultural fruit-picking quadrotor drone with a **cascade PD/PID controller and dual-axis decoupled FSM**,
built as a job interview demo. Key result: baseline PD achieves **7/11 PASS** → final PID/FSM achieves **11/11 PASS (planar/horizontal control study)**
across 11 disturbance stress scenarios. Real picking feasibility additionally requires the vertical tip-dip constraint `L·θ < r_fruit = 4 cm`, which bounds operational wind to **~1.57 N** at pick time.

---

## Project Folder

```
C:\Users\itay-a\Desktop\ai-course\AI preformance NEBIUS\homework\TEVEL_DRONE_TASK\
```

---

## Read This Depending on Your Task

| Your task | Read this file |
|-----------|----------------|
| Understand the full control design | `outputs/FULL_DESIGN_REPORT.md` (authoritative, ~3000 lines) |
| Work on the presentation / PPTX | `presentation/AGENT_BUILD_GUIDE.md` ← **complete spec + speaker notes** |
| Prepare for Q&A / interview defense | `PRESENTATION_DEFENSE_GUIDE.md` |
| Understand the simulation code | `tevel_extended_sim.py` (top-level constants + FSM + scenarios) |
| Understand the FSM structure | `outputs/FULL_DESIGN_REPORT.md` §6 (Y-FSM) and §7 (PID integral) |
| Run a comparison across designs A/B/C/D | `python tevel_design_comparison.py` → outputs to `outputs/comparison/` |
| Run the full simulation | `python tevel_extended_sim.py` |
| Run the auto-tuner | `python tevel_fsm_tuning.py` → writes `outputs/fsm_gains_optimized.json` |
| Understand plot outputs | `PLOT_EXPLANATION_GUIDE.md` |
| Check future planned upgrades | `FUTURE_UPGRADES.md` |

---

## Controller Architecture (Final — Do Not Change Without Justification)

```
┌──────────────────────────────────────────────────────┐
│  INNER LOOP (always pure PD)                         │
│  Kp_theta = 12.5,  Kd_theta = 3.125                 │
│  → ωn = 10 rad/s,  ζ = 1.25 (overdamped)            │
│  Mode B (heavy arm): gains × 1.45 to restore ωn     │
├──────────────────────────────────────────────────────┤
│  OUTER X LOOP (FSM-scheduled PID)                    │
│  ki_x ramps: 0 (APPROACH) → 0.15 (HOLD)             │
│  5 FSM states: IDLE→APPROACH_FAST→APPROACH_SLOW      │
│               →ALIGN_Y→HOLD_NEAR_FRUIT               │
├──────────────────────────────────────────────────────┤
│  Y-AXIS (decoupled 2-state FSM)                      │
│  Y_ALIGN: ki_y = 0.55                               │
│  Y_HOLD:  ki_y = 0.20                               │
│  Coupling rule: X cannot enter HOLD until Y_HOLD    │
└──────────────────────────────────────────────────────┘
```

---

## Key Numbers (Canonical — Cross-Check in `outputs\analysis_results.md` and `outputs\FULL_DESIGN_REPORT.md`)

| Parameter | Value |
|-----------|-------|
| Arm length | L = 0.5 m |
| Drone mass | m = 2 kg |
| Inertia (nominal) | I = 0.125 kg·m² |
| Inertia (Mode B) | I_eff = 0.18125 kg·m² |
| Inner Kp_theta | **12.5** |
| Inner Kd_theta | **3.125** |
| ki_x in HOLD | **0.15** |
| ki_y ALIGN | **0.55** |
| ki_y HOLD | **0.20** |
| Inner PM | 81.02° |
| Outer PM | 63.96° |
| Baseline result | **7/11 PASS** |
| Final result | **11/11 PASS** |

### Values That Were Previously Wrong — Never Revert

| ❌ Wrong | ✅ Correct |
|---------|----------|
| ki_y = 0.45 | 0.55 |
| Kp_theta = 8.0 | 12.5 |
| Kd_theta = 2.5 | 3.125 |
| "Wind rejection blocked" | Fully solved |
| "Next tuning target: disturbance rejection" | Achieved — 11/11 PASS |

---

## Pass/Fail Summary (All 11 Scenarios)

| # | Scenario | Baseline | Final |
|---|----------|----------|-------|
| 1 | Baseline No FSM | PASS | PASS |
| 2 | FSM Nominal | PASS | PASS |
| 3 | FSM + Wind X | **FAIL** | PASS |
| 4 | FSM + Wind Y | PASS | PASS |
| 5 | FSM + Wind XY | **FAIL** | PASS |
| 6 | FSM + Torque | **FAIL** | PASS |
| 7 | FSM + Noise+Sat | PASS | PASS |
| 8 | Mode A: Misalign | PASS | PASS |
| 9 | Mode B: Arm Mass | PASS | PASS |
| 10 | Discrete-Time | PASS | PASS |
| 11 | Discrete+Wind XY | **FAIL** | PASS |

All 4 baseline FAILs share one root cause: **ki_x = 0** → no integral to reject constant disturbances.
Fix: add ki_x per FSM state (auto-tuned by Nelder-Mead in `tevel_fsm_tuning.py`).

### PASS Criteria (All 3 Required)
1. Final X tip error: 0 ≤ e_x ≤ 2.4 cm
2. No crossing: tip never crosses fruit surface
3. Final Y error: |e_y| ≤ 4 cm

---

## File Map

```
TEVEL_DRONE_TASK/
├── START_HERE.md                      ← YOU ARE HERE
├── tevel_extended_sim.py              ← Main simulation (run this)
├── tevel_fsm_tuning.py                ← Auto-tuner (Nelder-Mead ki_x)
├── tevel_design_comparison.py         ← Design A/B/C/D comparison
├── tevel_visualizer.py                ← Visualization tool
├── tevel_gain_designer.py             ← Interactive gain design tool
│
├── outputs/
│   ├── FULL_DESIGN_REPORT.md          ← AUTHORITATIVE TECHNICAL REPORT
│   ├── fsm_gains_optimized.json       ← Current auto-tuned ki_x values
│   ├── analysis_results.md            ← Scenario results summary
│   └── comparison/
│       ├── comparison_table.md        ← Design A/B/C/D scenario table
│       └── design_conclusions.md      ← Design conclusions
│
├── presentation/
│   ├── AGENT_BUILD_GUIDE.md           ← FULL PRESENTATION BUILD SPEC (start here for pptx work)
│   ├── TEVEL_Drone_Control_Presentation_UPDATED.pptx  ← Final 16-slide deck
│   ├── TEVEL_Drone_Speaking_Notes_FULL.md             ← Full speaking script
│   └── presentation_content_map.md   ← Canonical numbers + do/don't-say
│
├── PRESENTATION_DEFENSE_GUIDE.md      ← Interview Q&A preparation
├── PLOT_EXPLANATION_GUIDE.md          ← How to read the output plots
├── FUTURE_UPGRADES.md                 ← Planned next steps
├── PRD.md                             ← Product requirements document
└── task_tevel_summary.md              ← Original task summary
```

---

## What Is Already Complete

| Area | Status |
|------|--------|
| Physics model + cascade architecture | ✅ Complete |
| Inner loop (PD, Root Locus, Bode) | ✅ Complete |
| Outer X loop (FSM-PID, 5 states) | ✅ Complete |
| Y-axis decoupled FSM | ✅ Complete |
| Mode B (heavy arm) gain scaling | ✅ Complete |
| Auto-tuner (ki_x Nelder-Mead) | ✅ Complete |
| 11/11 PASS across all scenarios | ✅ Verified |
| Full Design Report | ✅ Written (~3000 lines) |
| 16-slide PPTX presentation | ✅ Built + verified |
| Speaking notes (30s/60s/120s per slide) | ✅ Written |
| Agent build guide | ✅ This folder |

---

## How to Run the Project

```bash
cd "C:\Users\itay-a\Desktop\ai-course\AI preformance NEBIUS\homework\TEVEL_DRONE_TASK"

# Run full simulation (all 11 scenarios)
python tevel_extended_sim.py

# Run auto-tuner (optimize ki_x per FSM state)
python tevel_fsm_tuning.py

# Run design comparison (A/B/C/D)
python tevel_design_comparison.py

# Launch interactive gain designer
python tevel_gain_designer.py

# Read the presentation content
python -m markitdown presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx
```

---

## For a New Agent: What To Do First

1. **Read this file** (done ✓)
2. **Read `outputs/FULL_DESIGN_REPORT.md`** — especially §3 (inner loop), §6 (Y-FSM), §9 (scenarios), §10 (4-designs comparison)
3. **If working on presentation** → read `presentation/AGENT_BUILD_GUIDE.md` instead (it has everything including speaker notes)
4. Ask the user what task they want to work on next
