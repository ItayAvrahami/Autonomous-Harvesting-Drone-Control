# TEVEL Drone Task — Navigation Guide

> **Start here if you don't know where to look.**  
> Every file in this project is listed below with a clear "read / skip / run" label.

---

## 📊 Selected Control Results

These two figures give a quick visual summary of the classical-control design used in the project.

### Annotated Bode Plot

Quick frequency-domain view used to discuss crossover, bandwidth, and stability margin.

![Annotated Bode Plot](../outputs/bode_annotated.png)

### Annotated Root Locus

Quick stability view used to discuss pole motion and why the selected gain region is safe.

![Annotated Root Locus](../outputs/rl_annotated.png)

> **Quick takeaway:** the final design combines strong nominal margins with an interpretable pole-placement story that is easy to defend in an interview.

---

## 🟢 The Three Things You Actually Need to Read

| # | File | What it is |
|---|------|-----------|
| 1 | `START_HERE.md` | One-page project summary — canonical numbers, file map, quick start |
| 2 | `PRESENTATION_DEFENSE_GUIDE.md` | Interview Q&A, verbal story, known limits, engineering decisions |
| 3 | `outputs/FULL_DESIGN_REPORT.md` | The full technical report (~2,800 lines) — read sections, not all at once |

---

## 📋 Root-Level Files — Read or Skip?

| File | Label | Why |
|------|-------|-----|
| `START_HERE.md` | **READ FIRST** | Entry point, canonical numbers |
| `PRESENTATION_DEFENSE_GUIDE.md` | **READ** | Interview prep backbone |
| `task_tevel.txt` | **READ** | The original assignment text |
| `task_tevel.pdf` | **READ** | Same — PDF version |
| `task_tevel_summary.md` | **SKIM** | Short 1-page summary of the assignment |
| `PLOT_EXPLANATION_GUIDE.md` | **READ** | How to talk about each plot during the interview |
| `INTERVIEW_STUDY_GUIDE.md` | **READ (deep prep)** | Large structured Q&A: physics, control theory, trap questions, weak/strong answers, quick-recall, defense strategy |
| `INTERVIEW_REVIEW.md` | **SKIP (historical)** | Pre-fix audit snapshot — documents contradictions that were corrected; kept as historical record only |
| `FUTURE_UPGRADES.md` | **SKIP** | Future ideas list, not needed for interview |
| `PRD.md` | **SKIP** | Internal product doc, not relevant for interview |
| `plan.md` | **SKIP** | Copilot session planning notes |
| `task.md` | **SKIP** | Copilot task tracker |

---

## 🐍 Python Files — What Runs What?

| File | Label | What it does |
|------|-------|-------------|
| `tevel_extended_sim.py` | **MAIN SIM** | Run this → 11/11 scenarios PASS *(planar/horizontal study — see note below)* |
| `tevel_gain_designer.py` | **🎯 LIVE DEMO** | Interactive GUI — sliders move gains, Bode + Root Locus update live. Best live demo for interview. |
| `tevel_visualizer.py` | **🎯 LIVE DEMO** | Animated dual-view (side + top) of drone approaching fruit. Best visual for interview. |
| `tevel_design_comparison.py` | **COMPARISON** | Generates baseline vs final comparison plots into `outputs/comparison/` |
| `tevel_fsm_tuning.py` | **EXPLAIN, don't run** | Nelder-Mead 15-param optimizer — explain the approach, show `outputs/fsm_gains_optimized.json` result |
| `outputs/generate_validity_plots.py` | **SKIP live** | Ran once, outputs saved in `outputs/validity/` — just open the PNGs |

**To verify everything works:**
```
python tevel_extended_sim.py          # → 11/11 PASS
python .\tests\test_project_consistency.py -v   # → 18/18 green
```

**Live demo order for interview:**
```
python tevel_visualizer.py      # 1st — show the drone moving (visual hook)
python tevel_gain_designer.py   # 2nd — show Bode/Root Locus updating live
python tevel_extended_sim.py    # 3rd — show 11/11 PASS
```

---

## 📁 outputs/ — The Key Artifacts

```
outputs/
├── FULL_DESIGN_REPORT.md        ← MAIN REPORT (read this)
├── analysis_results.json        ← Canonical numbers (source of truth for PM, crossover, etc.)
├── analysis_results.md          ← Human-readable version of the above
│
├── plots/                       ← Classical control plots (Bode, Root Locus, time-domain)
│   ├── bode_inner_marked.png    ← Inner loop Bode with PM annotated
│   ├── bode_outer_marked.png    ← Outer loop Bode with PM annotated
│   ├── root_locus_inner_marked.png
│   ├── root_locus_outer_marked.png
│   ├── damping_pole_map.png
│   └── time_*.png               ← Step response under different disturbances
│
├── comparison/                  ← Baseline vs final FSM comparison
│   ├── comparison_etip_*.png    ← Tip error comparison plots
│   └── comparison_table.md      ← Summary table
│
└── validity/                    ← Phase 1 sensitivity plots (model validity envelope)
    ├── small_angle_error.png    ← Linearization error vs θ
    ├── inner_pm_vs_inertia.png  ← Inner PM over ±60% inertia variation
    └── outer_bw_vs_mass.png     ← Outer PM/BW over ±50% mass variation
```

---

## 📁 presentation/ — Interview Materials

| File | Label | What it is |
|------|-------|-----------|
| `TEVEL_Drone_Control_Presentation_UPDATED.pptx` | **USE THIS** | Latest slide deck |
| `TEVEL_Drone_Speaking_Notes_FULL.md` | **READ** | Full speaking notes per slide |
| `presentation_content_map.md` | **SKIM** | Outline of what each slide covers |
| `AGENT_BUILD_GUIDE.md` | **SKIP** | Internal build instructions |
| `TEVEL_Drone_Control_Presentation.pptx` | **SKIP** | Old version — replaced by UPDATED |
| `unpacked/` | **SKIP** | Raw XML extracted from pptx — ignore |

---

## 🗑️ Skip Entirely (Archives / Old Versions)

| Folder | Why |
|--------|-----|
| `_archive/` | Old scripts and outputs from earlier sessions |
| `baseline_v2/` | Old simulation backups |
| `extended_sim/` | Superseded by `outputs/` — old results folder |

---

## 📖 Suggested Reading Order

**If you have 5 minutes (pre-interview):**
1. `START_HERE.md` — numbers and story
2. `PRESENTATION_DEFENSE_GUIDE.md` §12 — the 1-2 min verbal narrative

**If you have 30 minutes (full prep):**
1. `START_HERE.md`
2. `PRESENTATION_DEFENSE_GUIDE.md` (full)
3. `PLOT_EXPLANATION_GUIDE.md`
4. Open `TEVEL_Drone_Control_Presentation_UPDATED.pptx`, scan slides

**If you want to go deep on the engineering:**
1. `outputs/FULL_DESIGN_REPORT.md` — focus on §§ 1, 8, 14, 18, 19, 20
2. `outputs/analysis_results.json` — verify key numbers
3. Run `python tevel_extended_sim.py` to see 11/11 PASS live

**If you want to prepare for hard interview questions:**
1. `INTERVIEW_STUDY_GUIDE.md` — 8 sections: physics, control theory, trap Q&A, quick-recall, defense strategy

---

## 🔑 Canonical Numbers (Quick Reference)

| Parameter | Value | Notes |
|-----------|-------|-------|
| Inner loop PM | **81°** | Nominal (no motor lag); as simulated in RK4 |
| Inner loop PM with motor lag | **~46.7°** | Analytical extension only — τ_m = 30 ms not in RK4 plant |
| Outer loop PM | **64°** | Nominal (simplified model) |
| Outer loop PM with motor lag | **~47.9°** | Analytical extension only |
| Inner crossover | 25.31 rad/s | Without lag; shifts to ~21.4 rad/s with lag |
| Outer crossover | 9.60 rad/s | |
| Gain margin (both loops) | ∞ | Phase never crosses −180°; confirmed numerically |
| Max tolerable delay (inner) | 55.9 ms | |
| Max tolerable delay (outer) | 116 ms | |
| Motor asymmetry tip bias (15%) | 4.8 mm (vs 40 mm fruit) | |
| Cascade separation ratio | 2.64× (OL/OL, **primary**); 3.01× (CL/OL, supplementary) | 3.01× is non-standard — do not cite as canonical |
| Scenarios passing | 11 / 11 *(planar/horizontal study)* | Finite-time transient result; not converged 3D steady-state |

> **Modeling boundary:** The 46.7° / 47.9° motor-lag PM values are *analytical robustness extensions*.
> The RK4 simulation runs without motor lag (line 35 of `tevel_extended_sim.py`).
> The 11/11 PASS was achieved on the nominal (lag-free) model. Both loops still exceed the 45° floor analytically.
