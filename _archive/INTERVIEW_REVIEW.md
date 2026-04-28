# TEVEL Drone Controller — Interviewer-Level Audit Report

> **HISTORICAL DOCUMENT.** This is a pre-fix audit snapshot. All CRITICAL and HIGH issues
> listed here were subsequently corrected. Do not read values here as current project claims.


**Date:** 2026-04-16  
**Scope:** All project files — `.py`, `.md`, `.json`, `.pptx`, plots, tests  
**Method:** Full independent review from interviewer perspective  
**Status:** Show-only — no fixes applied yet

---

## Summary

| Severity | Count | Highest Risk |
|----------|-------|-------------|
| 🔴 CRITICAL | 5 | C-3 (wrong arithmetic), C-1 (self-contradiction on 45°), C-4 (1.07× cascade) |
| 🟠 HIGH | 9 | H-2 (live demo shows wrong PM), H-1 (gains mismatch), H-4 (wind violates z_dip) |
| 🟡 MEDIUM | 9 | M-4 (wrong ki_x memorized), M-9 (tests miss real bugs) |
| 🔵 LOW | 6 | Polish and minor doc drift |

### 💀 Three Questions Most Likely to Cause Instant Interview Failure

1. **"Walk me through `10 rad/s ÷ 9.6 rad/s = 2.6×`"** — C-3 (wrong arithmetic in the first concept block)
2. **"Your Bode demo shows 84°. You said 64°. Explain."** — H-2 (live contradiction on screen)
3. **"You said wind limit is 1.57 N. Your test uses 2.0 N. What happens to the arm tip?"** — H-4

---

## 🔴 CRITICAL — Mathematically wrong; dangerous in an interview

---

### C-1 | `FULL_DESIGN_REPORT.md` §0 Concept 5 — Self-contradicts on "43.8° > 45°" — ✅ RESOLVED (corrected to ~46.7°)

**Location:** Line ~153, §0 Concept 5  
**Quote:** *"these drop to 43.8° and 47.9° — both still above the 45% minimum"*

**Problem (HISTORICAL):** 43.8 < 45. The report at the time computed 43.8° (naive subtraction) and stated the wrong conclusion.

> **RESOLVED:** The naive subtraction was wrong — it ignored the gain-crossover shift. The corrected inner PM with 30 ms lag is **~46.7°** (just above the 45° floor). The report §§19.4, §§0.2, and all defense materials have been updated.

**Internal contradiction:**
- §19.3 table correctly uses spec `> 30°` for the inner loop
- Defense guide (lines 300, 524, 539) correctly says *"borderline **below** the 45° specification floor"*
- §0 Concept 5 says the opposite

An interviewer reading §0 first gets the wrong answer. Quoting §0 in the interview while the defense guide says the opposite will look inconsistent.

**Also:** "45%" should be "45°" — percent sign typo in a critical margin claim.

---

### C-2 | `FULL_DESIGN_REPORT.md` §2.2 — τ_max = 3.47 N·m is physically wrong at hover

**Location:** §2.2 and §17.2  
**Formula:** `τ_max = 2 × 9.81 N × (0.25/√2) = 3.47 N·m`

**Problem:** This assumes each motor pair can deliver a full 9.81 N differential thrust. But at hover, each motor already produces `T_hover = mg/4 = 4.905 N`. The available symmetric differential is:

```
δT_max = min(T_max − T_hover, T_hover) = 4.905 N   (assuming T:W = 2:1)
τ_max_hover = 2 × 4.905 × (0.25/√2) = 1.734 N·m   ← half the reported value
```

The formula is only correct if the motor thrust-to-weight ratio is explicitly stated (T:W ≥ 3:1 assumed). The report never states this assumption.

**Mitigating factor:** The commanded torques at saturation (θ_err = 0.35 rad) stay well within 1.734 N·m, so the design conclusion likely survives — but the formula is physically wrong without the T:W assumption stated.

**An aerospace interviewer will verify this in 30 seconds.**

---

### C-3 | `FULL_DESIGN_REPORT.md` §0 Concept 7 — "10 ÷ 9.6 = 2.6×" — arithmetic is wrong

**Location:** §0 Concept 7  
**Quote:** *"inner ωn = 10 rad/s, outer ωc = 9.6 rad/s → ratio ≈ 2.6×"*

**Problem:** 10 ÷ 9.6 = **1.04**, not 2.6.

The real 2.64× comes from:
```
ωc_inner (OL crossover) / ωc_outer (OL crossover) = 25.31 / 9.60 = 2.64×
```

The paragraph uses `ωn_inner = 10` (closed-loop natural frequency) instead of `ωc_inner = 25.31` (open-loop crossover) to generate the larger-looking ratio. This is the most instantly verifiable arithmetic error in the document — it is in the first concept block.

---

### C-4 | `FULL_DESIGN_REPORT.md` §A.5.3 — HOLD cascade ratio = 1.07× (system looks unstable)

**Location:** §A.5.3 HOLD_NEAR_FRUIT cascade row

**Three independent errors in one table row:**
1. **Wrong inner quantity:** uses `ωn_inner = 10` (CL natural frequency) instead of `ωc_inner = 25.31` (OL crossover)
2. **Wrong outer value:** 9.31 rad/s is the FAST-state crossover copied into the HOLD row
3. **Result:** `10 / 9.31 = 1.07×` — an interviewer seeing this ratio calls the design unstable

**Correct value for HOLD state:**
```
ωc_inner / ωc_outer_HOLD = 25.31 / 7.59 ≈ 3.34×   ← passes the 3× rule
```

---

### C-5 | `FULL_DESIGN_REPORT.md` §12.3 + §A.5.3 — HOLD outer crossover = 9.31 rad/s is wrong

**Location:** §12.3 bandwidth table, HOLD_NEAR_FRUIT row  
**Claimed:** `ωc_outer ≈ 9.31 rad/s` for HOLD_NEAR_FRUIT  

**Problem:** HOLD gains are `kp_x=0.25, kd_x=0.70`. The actual outer crossover with these gains is:
- Full plant (with T_inner): **~7.59 rad/s**
- Simplified (plant only): **~6.88 rad/s**

Neither is 9.31. The 9.31 value appears to be the FAST-state crossover copied into the HOLD row by mistake.

---

## 🟠 HIGH — Factually wrong or internally inconsistent

---

### H-1 | Documented "final" outer gains don't match the running simulation

**Files:** `FULL_DESIGN_REPORT.md` §7 vs `tevel_extended_sim.py` `_GAINS` dict

| State | Doc (§7 / §0) | Sim actual | Differ? |
|-------|--------------|------------|---------|
| APPROACH_FAST | kp=0.80, kd=0.90 | kp=0.886, kd=0.790 | ✗ |
| APPROACH_SLOW | kp=0.40, kd=0.60 | kp=0.462, kd=0.530 | ✗ |
| TRANSITION_HOLD | kp=0.30, kd=0.80 | kp=0.358, kd=0.735 | ✗ |
| HOLD_NEAR_FRUIT | kp=0.25, kd=0.70 | kp=0.266, kd=0.596 | ✗ |

Every single gain differs. The Bode analysis (PM=63.96°, ωc=9.60 rad/s) uses the documented gains. The 11/11 PASS results use the sim gains. These are different systems. `fsm_gains_optimized.json` adds a **fourth** ki_x value (0.167) that appears nowhere in the report.

---

### H-2 | Live Bode demo will show ~84° PM; report claims 64°

**File:** `tevel_gain_designer.py` outer Bode (`_outer_ol()` function)

`tevel_gain_designer.py` uses the simplified plant `G(s) = g/s²` (no inner CL dynamics). This gives:
```
Outer PM (simplified, kp=0.80, kd=0.90) ≈ 84.3°
Outer PM (canonical, full cascade)       = 63.96°
Gap = 20.3°
```

If the candidate says "outer phase margin is 64°" while showing the live Bode demo, the interviewer sees **84° on screen**. The code and README have no comment explaining this discrepancy.

**Same issue:** `outputs/generate_validity_plots.py` Plot 3 (Outer PM vs Mass) also shows ~84° at nominal mass without labeling it as "simplified model."

---

### H-3 | SSE = 0.011 mm is fictitious for a PID design

**Files:** `FULL_DESIGN_REPORT.md` §13, `outputs/analysis_results.json`

With any `ki_x > 0`, the Final Value Theorem guarantees **SSE = 0 exactly** for a step reference input — not 0.011 mm. The 0.011 mm was computed from the PD outer loop step response (`analysis_results.json` uses `ki_x` defaulting to 0). 

The real SSE for the implemented PID design (ki_x = 0.163) is exactly **0 mm**. The claim of "effectively zero, 0.011 mm" is simultaneously wrong and understating the actual result.

---

### H-4 | Wind scenarios 3, 5, 11 violate the stated z_dip safety constraint

**Files:** `FULL_DESIGN_REPORT.md` §1.4 vs `tevel_extended_sim.py` scenario definitions

Report §1.4 states the operational wind limit:
```
θ < 0.08 rad → z_dip < r_fruit = 4 cm → F_wind_max = m·g·tan(0.08) ≈ 1.57 N
```

Scenarios 3, 5, and 11 apply **F_wind = 2.0 N > 1.57 N**. At 2 N:
```
θ_ss = F / (m·g) = 2.0 / (2 × 9.81) = 0.102 rad
z_dip = L × θ_ss = 0.5 × 0.102 = 5.1 cm   >  r_fruit = 4 cm
```

The arm tip would miss the fruit vertically in 3D. The 2D planar simulation never checks z_dip, so all 3 scenarios pass. The report does not explicitly state that Scenarios 3, 5, and 11 exceed the vertical clearance constraint and would fail in 3D.

---

### H-5 | Design A PM "≈45° designed" is unexplained and wrong

**File:** `FULL_DESIGN_REPORT.md` §10 comparison table  
**Claim:** Design A labeled as "PM≈45° designed"

Design A (kp_x=0.42, kd_x=0.64) gives:
- Full-plant PM: **~71.2°**
- Simplified PM: **~84°**

Neither is 45°. No section in the report shows a calculation that produces 45° for Design A.

---

### H-6 | Comparison table shows 3 Design C FAILs; report claims 4

**File:** `outputs/comparison/comparison_table.md`

The NC (no-crossing) FAIL column shows Design C failing Sc3, Sc5, Sc11 — three failures. The report consistently states **4 FAILs** in Design C (lines 218, 1230, 1233, 1667). The 4th failure (Sc6 torque: e_tip=2.64 cm > 2.4 cm threshold) does not trigger an NC flag because the tip doesn't cross the fruit surface. An interviewer counting table rows will challenge the "4 FAILs" claim.

---

### H-7 | Cascade ratio 3.01× mixes heterogeneous quantities to barely clear the spec

**Files:** Defense guide, README, §12

```
3.01× = inner CL -3dB BW (28.93 rad/s) / outer OL crossover (9.60 rad/s)
```

These are different types of quantities (closed-loop bandwidth vs open-loop crossover). The standard cascade separation metric uses both OL crossovers:

```
Standard: ωc_inner / ωc_outer = 25.31 / 9.60 = 2.64×   ← FAILS the 3× rule
Non-standard: CL_BW_inner / ωc_outer = 28.93 / 9.60 = 3.01×   ← barely passes
```

The 3.01× "barely meets the rule" only by using the non-standard definition. An interviewer applying the classical definition will say "2.64× fails the 3× rule."

---

### H-8 | Defense guide covers 13 slides; deck has 16

**Files:** `PRESENTATION_DEFENSE_GUIDE.md` vs `TEVEL_Drone_Control_Presentation_UPDATED.pptx`

The defense guide has detailed Q&A bullets for Slides 1–13. The actual deck has 16 slides:
- Slide 14: "Baseline vs Final: 7/11 → 11/11 PASS" — **no Q&A prep**
- Slide 15: "Success Criterion and Discussion" — **no Q&A prep**
- Slide 16: "Conclusion" — **no Q&A prep**

---

### H-9 | §A.6.2 — Discrete + motor lag together imply near-zero PM; never analyzed

**File:** `FULL_DESIGN_REPORT.md` §A.6.2

§A.6.2 computes discrete reduction at Ts=20ms inner loop:
```
φ_ZOH   = ωc_inner × (Ts/2) = 25.31 × 0.010 = 14.5°
φ_delay = ωc_inner × Ts      = 25.31 × 0.020 = 29.0°
Total discrete reduction = 43.5°
```

Motor lag (§19.4) adds another 37.2° reduction.

**If both apply simultaneously:**
```
Inner PM_effective = 81° − 43.5° − 37.2° = 0.3°   ← nearly unstable
```

The report never analyzes the simultaneous case. The real inner loop runs at dt=1ms (making discrete reduction ~2°), but this is never stated in context of the 43.5° calculation. Scenario 10 (discrete at 20ms) passes, but the combined motor-lag + discrete case is never tested.

---

## 🟡 MEDIUM — Misleading, unclear, or needs qualification

---

### M-1 | Inner and outer Bode in gain designer use inconsistent plant assumptions

`tevel_gain_designer.py` inner Bode: plant = `(kd·s + kp) / (I·s²)` — correct for inner loop.  
Outer Bode: plant = `g/s²` — simplified, ignores T_inner.  
No label in the UI distinguishes these. A demo showing both Bode plots looks inconsistent.

---

### M-2 | APPROACH_SLOW ωc inconsistent with the pure-P formula used for FAST

**File:** `FULL_DESIGN_REPORT.md` §12.3

FAST: `√(g × kp_fast) = √(9.81 × 0.80) = 2.80 rad/s` ✓  
SLOW (same formula): `√(9.81 × 0.40) = 1.98 rad/s`  
Table shows: `1.50 rad/s` — inconsistent with the formula applied to FAST.

---

### M-3 | Two cascade-ratio tables use different inner frequencies — 2.5× discrepancy for HOLD

- §12.3 uses `ωc_inner = 25.31 rad/s` (OL crossover) — correct metric
- §A.5.3 uses `ωn_inner = 10 rad/s` (natural frequency) — wrong metric

For the HOLD state: §12.3 gives 2.7×, §A.5.3 gives 1.07×. Same system, same state, 2.5× numerical difference. An interviewer cross-referencing these tables will flag the contradiction.

---

### M-4 | §0.4 "Numbers to Memorize" — ki_x = 0.15 is not what runs in the code

**Three different ki_x values exist simultaneously:**
- §0.4 (memorize): **0.15**
- Sim `_GAINS` (running code): **0.163**
- `fsm_gains_optimized.json` (optimizer output): **0.167**

If the candidate memorizes §0.4 and then demos the sim, they will state the wrong number for the most important integral gain.

---

### M-5 | Outer CL ζ ≈ 1.20 — not noted as dominant-pole approximation of 4th-order system

The outer closed-loop has 4 poles: two real (-1.00, -3.46) and one complex pair (-10.26 ± 10.96j). The ζ=1.20 uses only the dominant real poles. The complex pair at ω≈15 rad/s is not negligible in frequency response. Should be labeled as a dominant-pole approximation.

---

### M-6 | I = 0.125 kg·m² — no physical derivation; basic estimates diverge

- Point-mass at motor tips: `I = 4 × 0.5 kg × (0.25 m)² = 0.125 kg·m²` (all mass at extremities — unrealistic)
- Uniform disc: `I = m·r²/2 = 2 × 0.25²/2 = 0.0625 kg·m²`

The report admits the value is not derived, but provides no physical justification for choosing 0.125 over other estimates. The interview answer "conservative estimate consistent with DJI-class literature" is correct but should be stated explicitly.

---

### M-7 | Comparison table Design C legend says "full design" — that's Design D

**File:** `outputs/comparison/comparison_table.md`

Column C legend: *"Tuned FSM per-state gains (full design)"*  
Design D is described throughout the report as the "full design." Design C is the FSM PD baseline without integral. Mislabeling confuses any reader scanning the table.

---

### M-8 | x_ref_hold uses constant L offset; actual tip x-position depends on cos(θ)

**File:** `tevel_extended_sim.py`

`x_ref_hold = (x_fruit - e_safe - d_safe) - L`  
Actual tip position: `x_tip = x_drone + L·cos(θ)`  
Approximation error: `L·(1 - cos θ) ≈ L·θ²/2 = 0.5 × 0.0032 = 1.6 mm` at θ=0.08 rad

This is 8% of the 2 cm pass threshold. Not documented as a systematic bias source.

---

### M-9 | Test suite missing assertions for the most critical project claims

**File:** `tests/test_project_consistency.py` (6 tests)

**What is tested:** File references, PM/ωc strings in markdown, inner gains, physical constants, ki_y.

**What is NOT tested:**
- Outer loop gains per FSM state (the largest inconsistency in the project — H-1)
- Whether documented gains match sim `_GAINS` dict
- Whether outer PM in gain designer matches canonical 64°
- Cascade ratio consistency (2.64× vs 3.01×)
- Motor lag PM degradation (~46.7°/~47.9°) — [corrected from naive 43.81°]
- Whether simulation actually achieves 11/11 PASS (no integration test)
- Whether the 2.0 N wind scenarios exceed the z_dip constraint (H-4)

A regression would not catch C-2, C-3, H-1, H-2, or H-4.

---

## 🔵 LOW — Polish issues

---

### L-1 | README claims "~2,800 lines" report; actual = 2,768 lines

Not interview-fatal, but shows documentation wasn't re-validated after edits.

---

### L-2 | §0 Concept 5 — "45% minimum" (percent sign instead of degree sign)

Located in the first concept block where first impressions matter.

---

### L-3 | §A.2.2 — "arctan(ωc/4)" phrasing is ambiguous

The denominator 4 = ω_zero = kp/kd = 12.5/3.125. The formula is correct but loses physical meaning. Should read `arctan(ωc / ω_zero)` with ω_zero defined explicitly.

---

### L-4 | `presentation_content_map.md` lists 3.01× as the cascade separation without explanation

The content map presents 3.01× as the canonical metric. Without context, an interviewer using the standard ωc/ωc definition will challenge it (gets 2.64×). The distinction is explained in the defense guide but not in the content map.

---

### L-5 | `tevel_extended_sim.py` — same as M-8 (x_ref_hold constant-L bias)

Documented for completeness.

---

### L-6 | §A.6.3 — Design A discrete analysis uses simplified (84°) PM as the base value

Section derives ΔPM = 10.83° from PM_Design_A = 84° (simplified, no T_inner). Full-plant Design A outer PM is 71.2°. The section mixes simplified and full-cascade analyses without noting the inconsistency.

---

## Fix Priority Order

| Priority | Issue | File | Effort |
|----------|-------|------|--------|
| 1 | C-3: Fix "10/9.6 = 2.6×" → correct ωc ratio | `FULL_DESIGN_REPORT.md` §0 | Low |
| 2 | C-1: Fix "both above 45°" → inner is below | `FULL_DESIGN_REPORT.md` §0 | Low |
| 3 | C-4+C-5: Fix §A.5.3 HOLD cascade table | `FULL_DESIGN_REPORT.md` §A.5.3/12.3 | Medium |
| 4 | H-2: Add "simplified model" label to gain designer outer Bode | `tevel_gain_designer.py`, `generate_validity_plots.py` | Low |
| 5 | H-4: Add explicit 3D z_dip caveat for Sc3/5/11 | `FULL_DESIGN_REPORT.md`, speaking notes | Low |
| 6 | C-2: Add T:W ratio assumption to τ_max derivation | `FULL_DESIGN_REPORT.md` §2.2 | Low |
| 7 | H-1: Reconcile doc gains vs sim gains with clear "pre/post optimizer" framing | `FULL_DESIGN_REPORT.md` §7 | Medium |
| 8 | H-7: Clarify 2.64× (standard) vs 3.01× (non-standard) — stop leading with 3.01× | Multiple files | Medium |
| 9 | H-8: Add defense Q&A for slides 14/15/16 | `PRESENTATION_DEFENSE_GUIDE.md` | Medium |
| 10 | M-4: Update §0.4 ki_x to show 0.163 (sim) as the running value | `FULL_DESIGN_REPORT.md` §0.4 | Low |
| 11 | M-9: Add gain-consistency and motor-lag assertions to test suite | `tests/test_project_consistency.py` | High |
| 12 | H-5: Fix or remove "Design A PM≈45°" | `FULL_DESIGN_REPORT.md` §10 | Low |
| 13 | H-6: Reconcile "3 vs 4 FAILs" — add note about Sc6 e_tip criterion | Comparison table + report | Low |
| 14 | H-3: Fix SSE claim — PID gives 0 mm; PD gives 0.011 mm | `FULL_DESIGN_REPORT.md` §13 | Low |
| 15 | H-9: Document that §A.6.2 discrete analysis uses Ts=20ms inner loop, not 1ms | `FULL_DESIGN_REPORT.md` §A.6.2 | Low |

---

*Generated by full interviewer-level audit — April 2026*
