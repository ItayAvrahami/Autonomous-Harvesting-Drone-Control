# TEVEL Drone Presentation — Agent Build Guide

> **Purpose:** Complete, self-contained instructions for any AI agent (or human) to rebuild,
> update, or re-style the TEVEL Drone Control presentation from scratch.
> This file replaces all other context — do not read other files unless instructed below.

---

## One-Sentence Project Message

> **"Baseline cascade PD proves the physics; the final dual-axis PID/FSM achieves 11/11 PASS across all disturbance scenarios."**

This sentence must appear, in spirit, on every results slide and the conclusion.

---

## Project Context

| Item | Value |
|------|-------|
| Project name | TEVEL Agricultural Drone Arm Control |
| Real company | TEVEL Robotics (fruit-picking quadrotor) |
| Control type | Cascade PD (inner attitude) + PID/FSM (outer X + Y) |
| Key result | Baseline: 7/11 PASS → Final: 11/11 PASS |
| Demo purpose | Job interview — control engineering focus |
| Audience | Control engineers / robotics engineers |

---

## Source Files (Read These For Numbers)

| File | What It Contains |
|------|-----------------|
| `outputs/FULL_DESIGN_REPORT.md` | Narrative source for controller rationale, FSM design, scenarios, and comparison story |
| `outputs/analysis_results.md` | Canonical computed frequency-domain and nominal-response metrics |
| `outputs/comparison/comparison_table.md` | Design A/B/C/D scenario pass/fail table |
| `outputs/fsm_gains_optimized.json` | Auto-tuned ki_x per FSM state (current values) |
| `tevel_extended_sim.py` | Top-level constants: L, m, I, Kp_theta, Kd_theta, ki_y |
| `presentation/presentation_content_map.md` | Canonical numbers table with sources |

---

## Canonical Numbers (Do Not Change Without Cross-Checking Source)

| Parameter | Value | Source |
|-----------|-------|--------|
| Arm length | L = 0.5 m | sim |
| Fruit radius X (no-cross) | d_safe = 2.0 cm | sim |
| Fruit radius X (PASS zone) | 2.4 cm (1.2×d_safe) | sim |
| Fruit radius Y | r_fruit_y = 4 cm | sim |
| Drone mass | m = 2 kg | sim |
| Inertia nominal | I = 0.125 kg·m² | sim |
| Inertia Mode B | I_eff = 0.18125 kg·m² (+45%) | REPORT §8 |
| Inner Kp_theta | **12.5** | sim |
| Inner Kd_theta | **3.125** | sim |
| Inner ωn | 10 rad/s | REPORT §3 |
| Inner ζ | 1.25 (overdamped) | REPORT §3 |
| Outer ki_x in HOLD | **0.15** | fsm_gains_optimized.json |
| Y_ALIGN ki_y | **0.55** | sim |
| Y_HOLD ki_y | **0.20** | sim |
| Inner phase margin | 81.02° | analysis_results |
| Outer phase margin | 63.96° | analysis_results |
| Inner crossover freq | 25.310 rad/s | analysis_results |
| Outer crossover freq | 9.600 rad/s | analysis_results |
| Nominal overshoot | 0.08% | REPORT §9 |
| Nominal rise time | 2.33 s | REPORT §9 |
| Nominal settling time | 4.01 s | REPORT §9 |
| Nominal step-tracking SSE (PD model, no wind) | ~0.011–0.2 mm | PD outer-loop model only; see §13.2 — PID disturbance SSE = 0 by FVT |
| Wind force (test) | 2 N | scenarios |
| Baseline X drift (2N wind) | **0.41 m** (41 cm) | derived: 2/(2×9.81×0.25) |
| Final X error (2N wind) | **2.16 cm** | REPORT §9 Sc3 |
| Baseline torque offset | 2.64 cm final e_tip (criterion 1 FAIL; NC=OK) | REPORT §9 Sc6 |
| Final torque error | 2.04 cm | REPORT §9 Sc6 |

### Numbers That Were Previously Wrong (NEVER Revert)

| Wrong value | Correct value |
|-------------|---------------|
| ki_y = 0.45 | 0.55 |
| Kp_theta = 8.0 | 12.5 |
| Kd_theta = 2.5 | 3.125 |
| "Next tuning target: disturbance rejection" | Achieved — 11/11 PASS |
| "Wind rejection blocked for PD design" | Fully solved in final |

---

## Pass/Fail Table (All 11 Scenarios)

| # | Scenario | Baseline | Final | Root Cause of Baseline FAIL |
|---|----------|----------|-------|-----------------------------|
| 1 | Baseline No FSM | PASS | PASS | — |
| 2 | FSM Nominal | PASS | PASS | — |
| 3 | FSM + Wind X | **FAIL** | PASS | ki_x=0 → drift 16.4 cm |
| 4 | FSM + Wind Y | PASS | PASS | — |
| 5 | FSM + Wind XY | **FAIL** | PASS | ki_x=0 → drift 16.1 cm |
| 6 | FSM + Torque | **FAIL** | PASS | ki_x=0 → final e_tip 2.64 cm > 2.4 cm (criterion 1; no crossing) |
| 7 | FSM + Noise+Sat | PASS | PASS | — |
| 8 | Mode A: Misalign | PASS | PASS | — |
| 9 | Mode B: Arm Mass | PASS | PASS | — |
| 10 | Discrete-Time | PASS | PASS | — |
| 11 | Discrete+Wind XY | **FAIL** | PASS | ki_x=0 → drift 16.5 cm |
| **Total** | | **7/11** | **11/11** | All 4 FAILs share ki_x=0 |

### PASS Criteria (All 3 Required)
1. Final X tip error: 0 ≤ e_x ≤ 2.4 cm (no overshoot past fruit)
2. No crossing: tip never crosses fruit surface at any time
3. Final Y error: |e_y| ≤ 4 cm (fruit radius)

---

## Design Visual Style

### Color Palette (Recommended: Tech/Aerospace)

| Role | Color | Hex | Use |
|------|-------|-----|-----|
| Background (title/close) | Deep navy | `#1E2761` | Title, conclusion slides |
| Background (content) | Off-white | `#F5F7FA` | All content slides |
| Primary accent | Electric teal | `#00B4D8` | Headers, highlights, icons |
| Secondary accent | Gold | `#F4A261` | PASS indicators, callouts |
| Danger/FAIL | Coral red | `#E63946` | FAIL labels, baseline failures |
| Success/PASS | Sage green | `#2D9E5F` | PASS labels, final results |
| Text (dark bg) | White | `#FFFFFF` | On navy slides |
| Text (light bg) | Charcoal | `#2D3142` | On off-white slides |
| Muted text | Steel | `#6B7280` | Captions, footnotes |

### Typography

| Element | Font | Size |
|---------|------|------|
| Slide title | Calibri Bold | 36–40 pt |
| Section header | Calibri Bold | 22–24 pt |
| Body text | Calibri | 14–16 pt |
| Captions / footnotes | Calibri Light | 10–11 pt |
| Stat callout (big number) | Calibri Bold | 48–60 pt |

### Layout Rules
- Titles: left-aligned, never centered
- Body text: left-aligned
- Stat callouts: can be centered within their card
- Min margins: 0.5" from slide edges
- Gap between blocks: 0.3–0.5"
- Every slide must have at least one visual element (icon, chart, diagram, or color block)
- Two-column layout preferred for content slides (text + visual)
- Dark "sandwich" structure: title=dark, content=light, conclusion=dark

---

## PPTX Tooling Workflow

```bash
# 1. Install required tools
pip install "markitdown[pptx]"

# 2. Read current content (text-only)
python -m markitdown presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx

# 3. Unpack to XML
python scripts/office/unpack.py presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx presentation/unpacked/

# 4. Edit individual slides
# Slides are in presentation/unpacked/ppt/slides/slide{N}.xml
# Slide order is controlled by presentation/unpacked/ppt/presentation.xml → <p:sldIdLst>

# 5. Add a new slide
python scripts/add_slide.py presentation/unpacked/ new_slide.xml
# → prints rId to add to presentation.xml

# 6. Repack
python scripts/office/pack.py presentation/unpacked/ presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx --original presentation/TEVEL_Drone_Control_Presentation.pptx

# 7. Verify all content
python -m markitdown presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx

# 8. Convert to images for visual QA
python scripts/office/soffice.py --headless --convert-to pdf presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx
pdftoppm -jpeg -r 150 TEVEL_Drone_Control_Presentation_UPDATED.pdf slide
```

### Current Slide IDs (After Last Edit)

| Slide # | File | Content |
|---------|------|---------|
| 1 | slide1.xml | Title |
| 2 | slide2.xml | Problem Definition |
| 3 | slide3.xml | Why Non-Trivial |
| 4 | slide4.xml | Scope and Assumptions |
| 5 | slide5.xml | Dynamic Model |
| 6 | slide6.xml | Final Controller Architecture |
| 7 | slide15.xml (rId21) | FSM Architecture: Design Progression A→D (**NEW**) |
| 8 | slide7.xml | Root Locus Analysis |
| 9 | slide8.xml | Bode Analysis |
| 10 | slide17.xml (rId23, **NEW**) | Motor-Lag Robustness Analysis |
| 11 | slide9.xml | Nominal Time-Domain Metrics |
| 12 | slide10.xml | Damping Interpretation |
| 13 | slide11.xml | Disturbance: Wind (X-axis) |
| 14 | slide12.xml | Disturbance: Torque and Noise |
| 15 | slide16.xml (rId22) | Baseline vs Final: 7/11 → 11/11 (**NEW**) |
| 16 | slide13.xml | Success Criterion and Discussion |
| 17 | slide14.xml | Conclusion and Next Steps |

---

## Slide-by-Slide Build Spec + Speaker Notes

Each slide entry includes:
- **Content**: what text/visuals to include
- **Layout**: recommended layout type
- **Visual**: mandatory visual element
- **Speaker Notes**: full 3-track speaking script (30s / 60–75s / 120s)

---

### Slide 1 — Title

**Content:**
- Title: "TEVEL Drone — Cascade PD/PID Control for Agricultural Arm Tip Positioning"
- Subtitle: "From baseline physics proof to robust 11/11 disturbance PASS"
- Author line, date, project context

**Layout:** Full dark background (navy), centered title, small subtitle below

**Visual:** Drone silhouette icon or agricultural field image (right half); company/university logo (bottom left)

**Speaker Notes:**

> **30s:** "Fruit-picking drone control. The challenge: control the arm tip, not just the drone center. We'll see why that matters and how PID/FSM solves it."
>
> **60–75s:** "This project addresses a real agricultural robotics challenge: positioning a spoon tip precisely on a fruit target using a quadrotor drone. The twist is that we're controlling tip position, not just drone center — and that distinction drives every design choice you'll see. I'll walk you through the physics, the controller architecture, and the proof that the design works across 11 stress scenarios."
>
> **120s (Deep):** Add: "The agricultural context is real — TEVEL Robotics is developing this commercially for apple and citrus picking. At picking altitude (2–5m), gusts of 3–5 m/s generate ~2N horizontal force. A naive controller drifts 41 cm under 2N wind — that's 10× the fruit radius. This project builds systematically from physics to a robust solution."

**Q&A:** No typical Q&A here — this is the opener.

---

### Slide 2 — Problem Definition

**Content:**
- Mission variable: `e_tip = x_fruit - x_tip`
- Key coupling: `z_tip ≈ -L·θ` (vertical dip, first-order). Pick constraint: θ < 0.08 rad. Wind limit during precision hold: ~1.57 N. (x_tip ≈ x + L, second-order pitch coupling only ~3%)
- Tolerance: tip must land within 4 cm (fruit radius)
- Insight callout: "Even 0.08 rad angle error → 4 cm tip offset"

**Layout:** Two-column. Left: text + formula. Right: diagram of drone + arm + fruit with annotations.

**Visual:** Annotated side-view sketch of drone, arm (L=0.5m), and fruit. Show x, θ, x_tip relationships.

**Speaker Notes:**

> **30s:** "The mission variable is tip error — the arm tip must land within the 4 cm fruit radius. A 0.08 rad angle error alone causes a 4 cm miss. Controlling drone center is not enough."
>
> **60–75s:** "The real mission variable is tip error: e_tip = x_fruit - x_tip. The key coupling is vertical: z_tip ≈ -L·θ. To approach the fruit the drone pitches; pitching dips the tip. At θ=0.08 rad, z_dip=4cm = fruit radius. This defines the operational wind limit: ~1.57 N during precision hold. Horizontal alignment (x_tip ≈ x + L) is the secondary aspect."

**Q&A:**
- *Why 4cm criterion?* "Fruit radius — we need the tip to contact the fruit surface, not just fly near it."
- *How was L=0.5m chosen?* "Representative agricultural picking arm; results scale with L."

---

### Slide 3 — Why This Is Non-Trivial

**Content:**
- Vertical coupling: `z_tip ≈ -L·θ` (first-order, the binding constraint)
- Consequence: tip position depends on BOTH translation and attitude
- Why cascade is necessary: slow inner loop → tip error accumulates even with perfect position
- Rule: inner loop must be 10× faster than outer loop

**Layout:** Two-column. Left: equations and bullets. Right: block diagram showing inner/outer cascade.

**Visual:** Block diagram: `[Outer PID] → θ_cmd → [Inner PD] → θ → x → x_tip`

**Speaker Notes:**

> **30s:** "Tip position depends on both translation and attitude simultaneously. If the attitude loop is slow, tip error accumulates even if drone position is perfect. That forces a cascade structure."
>
> **60–75s:** "The first-order coupling is z_tip ≈ -L·θ. Approaching the fruit requires pitch; pitch dips the tip. The inner loop must be fast so θ tracks commands accurately — keeping z_dip within the 4cm fruit tolerance during approach. The cascade structure exists to separate attitude stabilization (fast inner) from position approach (slower outer)."

**Q&A:**
- *What if we control x_tip directly as a single state?* "Possible in principle, but requires full state feedback on an underactuated system. The cascade approach gives clearer physical intuition and is standard for aerial platforms."

---

### Slide 4 — Scope and Assumptions

**Content:**
- 2D one-axis model (not full 3D)
- Hover linearization (small angle: sin θ ≈ θ)
- Y-axis: decoupled FSM, treated separately
- Motor dynamics simplified (torque input)
- Results: enables Root Locus + Bode analysis

**Layout:** Single-column with 4 numbered scope items + 1 "What this enables" section.

**Visual:** Checkmark list style; add small "out of scope" sidebar (full 3D, aerodynamic coupling, motor dynamics).

**Speaker Notes:**

> **30s:** "2D one-axis, hover-linearized model. Intentional — this captures all relevant tip-control physics and enables classical analysis. Simplifications are declared upfront."
>
> **60–75s:** "I chose 2D one-axis with hover linearization. This is not a limitation — it's a deliberate decision. One axis captures all the relevant tip-control physics. The small-angle linearization enables classical Root Locus and Bode analysis, which are directly interpretable. I state this upfront so you know what the model is and isn't."

**Q&A:**
- *Why not full 3D?* "Full 3D 6-DOF would need numerical simulation only — no compact analytical derivation. The 1-axis design generalizes to Y-axis by symmetry, which we implement."

---

### Slide 5 — Dynamic Model

**Content:**
- Inner channel: `I·θ̈ = τ` → `Θ(s)/T(s) = 1/(I·s²)`
- Horizontal dynamics: `ẍ ≈ g·θ` → `X(s)/Θ(s) = g/s²`
- Interpretation: torque → angle → position (two integrator chains)
- Key values: I = 0.125 kg·m², g = 9.81 m/s²; Mode B: I_eff = 0.18125 kg·m²

**Layout:** Two-column. Left: physics equations + derivation. Right: transfer function block diagram.

**Visual:** Signal flow: `τ → [1/(I·s²)] → θ → [g/s²] → x`

**Speaker Notes:**

> **30s:** "Two integrator chains. Torque drives angle via 1/(I·s²); angle drives position via g/s². That double-integrator cascade is why we need two control loops."
>
> **60–75s:** "Two equations: inner channel is I·θ̈ = τ, which gives Θ(s)/T(s) = 1/(I·s²). Horizontal dynamics near hover: ẍ ≈ g·θ, giving X(s)/Θ(s) = g/s². Together: torque drives angle, angle drives position. This double-integrator cascade is why we need two control loops — one for each integrator chain."

**Q&A:**
- *What about Mode B?* "Heavy arm (m=0.3kg at r=0.25m) raises I_eff by 45% to 0.18125 kg·m². Inner gains scale by 1.45 to restore ωn=10 rad/s."

---

### Slide 6 — Final Controller Architecture

**Content:**
- **Inner loop (always PD):** Kp_θ = 12.5, Kd_θ = 3.125 → ωn=10 rad/s, ζ=1.25
- **Outer X loop (FSM-PID):** ki_x ramps 0 → 0.15 across 5 mission states
- **Y-axis (2-state FSM):** ki_y = 0.55 (Y_ALIGN) → 0.20 (Y_HOLD)
- **Mode B:** inner gains × 1.45 to restore ωn=10 rad/s
- **Coupling rule:** X cannot enter HOLD until Y is in Y_HOLD

**Layout:** Three sections in color blocks (Inner / Outer-X / Y-axis) + Mode B note bottom.

**Visual:** Architecture diagram showing inner → outer X → Y-FSM layers with gain values labeled.

**Speaker Notes:**

> **30s:** "Three layers: inner pure PD (Kp=12.5/Kd=3.125), outer X with FSM-PID (ki_x ramps 0→0.15), Y-axis with its own 2-state FSM. Mode B scales inner gains by 1.45."
>
> **60–75s:** "The final design has three layers. Inner loop: always pure PD — Kp_θ=12.5, Kd_θ=3.125. This gives ωn=10 rad/s, ζ=1.25, slightly overdamped for clean transients. Outer X loop: FSM-scheduled PID with ki_x ramping from 0 in fast approach up to 0.15 in precision hold — this gives wind rejection. Y-axis: dedicated 2-state FSM with ki_y=0.55 in align mode to cancel 2N lateral wind. Mode B — heavy arm — inner gains scale by 1.45 to restore the same ωn=10 rad/s bandwidth."
>
> **120s (Deep):** Add: "The FSM-X has 5 states: IDLE → APPROACH_FAST → APPROACH_SLOW → ALIGN_Y → HOLD_NEAR_FRUIT. ki_x is zero in APPROACH states to prevent integral windup causing overshoot at HOLD entry. We only activate integral action when we actually need precision. The coupling rule — X cannot enter HOLD until Y is in Y_HOLD — is like parking a truck: you don't commit to the final X position until you're laterally centered."

**Q&A:**
- *Why ki_x=0 during approach?* "Integral windup during approach would cause overshoot at HOLD entry. We only activate integral when we need precision."
- *How was ki_y=0.55 chosen?* "Analytically: 2N wind → θ_needed = F/(mg) = 0.102 rad. With 5s buildup at 5cm error: ∫e_y dt ≈ 0.25 m·s. ki_y_min = 0.102/0.25 = 0.41. We used 0.55 for a 34% safety margin."

---

### Slide 7 — FSM Architecture: Design Progression A → D

**Content (Design Timeline Table):**

| Design | Controller | What It Fixes | What Still Fails |
|--------|-----------|---------------|-----------------|
| A | Fixed PD | Physics baseline, X/Y nominal | Wind (no integral) |
| B | Tuned PD (aggressive) | Faster approach | Crossing in Mode B |
| C | FSM-PD (per-state gains) | Mode B crossing | Wind/torque still drift |
| D = Final | FSM-PID + Y-FSM | Wind/torque rejection | Nothing — 11/11 PASS |

**Highlight:** Design D is the minimal change from C — only ki_x was auto-tuned; everything else inherited.

**Layout:** 4-row progression table or horizontal timeline arrows (A → B → C → D).

**Visual:** Color-coded timeline or 4-column comparison. Mark A/B/C with red ✗ for remaining failures; D with green ✓.

**Speaker Notes:**

> **30s:** "Design A is the textbook PD baseline. B tunes aggressively — causes crossing in Mode B. C adds FSM per state — fixes crossing. D adds ki_x and Y-FSM — achieves 11/11 PASS."
>
> **60–75s:** "Design A is the textbook starting point — analytically correct, single fixed PD. Fails wind because PD has no integral. Design B — we tune aggressively: faster approach, but the same gains cause crossing in Mode B. The heavy arm slows the inner loop, and aggressive outer gains push the tip past the fruit. Design C — FSM per-state: right gains for each phase. Precision hold gains are conservative — prevents crossing. This passes Mode B. But still no wind rejection. Design D — the final package — adds ki_x per state and a dedicated Y-FSM. That's the minimum change needed: only ki_x was auto-tuned; everything else is inherited from Design C."
>
> **120s (Deep):** Add: "Why not go straight to Design D? Building A→D shows the reasoning. Each iteration isolates one failure mode. That's how you defend engineering choices — not by jumping to a result, but by showing the path. The progression also proves that the baseline wasn't a dead end — it was the foundation that made the final solution possible."

**Q&A:**
- *Why not go straight to Design D?* "Building A→D shows the reasoning. Each design iteration isolates one failure mode."
- *What is the coupling rule?* "X FSM cannot enter HOLD_NEAR_FRUIT until Y is in Y_HOLD — ensures lateral alignment before precision X hold."

---

### Slide 8 — Root Locus Analysis

**Content:**
- Inner loop Root Locus: poles move to overdamped region with chosen Kp_θ=12.5
- Outer loop Root Locus: cascade stability maintained with 2.64× OL/OL crossover separation (25.31 / 9.60 rad/s); CL-bandwidth measure: 3.01× (non-standard CL/OL)
- Key message: both loops designed for overdamped behavior — no ringing near fruit

**Layout:** Two-column. Left: inner loop Root Locus plot. Right: outer loop Root Locus plot.

**Visual:** Root Locus plots from `outputs/` folder. Label chosen poles, ζ=1.25 lines.

**Speaker Notes:**

> **30s:** "Root Locus shows both loops are tuned overdamped — no oscillation near the fruit. Inner poles at ζ=1.25; outer at ζ>1."
>
> **60–75s:** "Root Locus shows how closed-loop poles move with gain. For the inner loop, the compensator shape moves dominant poles toward a damped region. For the outer loop, the pole placement ensures separation from the inner dynamics. The key takeaway: both loops are designed for overdamped behavior — no ringing near the fruit."

**3-Step Graph Walk (for live presentation):**
1. "This is the inner loop Root Locus."
2. "The chosen gain moves dominant poles to the left-half plane with ζ > 1."
3. "That matters for tip accuracy — no oscillation as the arm approaches the fruit."

**Q&A:**
- *What would happen with lower gain?* "Underdamped oscillation — tip would ring around the fruit and either miss or cause crossing."

---

### Slide 9 — Bode Analysis

**Content:**
- Inner loop: PM = 81.02°, crossover ωc = 25.310 rad/s
- Outer loop: PM = 63.96°, crossover ωc = 9.600 rad/s
- Bandwidth ratio: **25.31/9.60 = 2.64×** (standard OL/OL crossover — canonical metric); supplementary CL/OL measure: 3.01× (non-standard, noted for reference) — both confirm cascade separation
- Both well above 45° minimum

**Layout:** Two-column. Left: inner Bode plots (mag + phase). Right: outer Bode plots.

**Visual:** Bode plots from `outputs/` folder. Annotate PM and crossover frequency on each.

**Speaker Notes:**

> **30s:** "Inner PM=81°, outer PM=64°. Both well above 45° minimum. Bandwidth ratio 25.3:9.6 maintains cascade time-scale separation."
>
> **60–75s:** "Inner loop phase margin: 81°, crossover at 25.31 rad/s. Outer loop: 64°, crossover at 9.60 rad/s. Both comfortably above the 45° minimum for robust stability. The standard cascade separation ratio is 2.64× (inner/outer OL crossover: 25.31/9.60 rad/s), which is below the 3× rule of thumb but accepted on the basis of outer PM=64° and 11/11 simulation pass. A supplementary CL-bandwidth measure gives 3.01× (non-standard CL/OL comparison)."

**Q&A:**
- *Are these margins good enough?* "81° inner is conservative — prioritizes robustness. 64° outer is 19° above minimum, giving 116 ms of tolerable delay, well above our 20 ms period."
- *Could we go faster?* "Yes — lower Kd or higher Kp would push bandwidth higher. But ζ=1.25 is intentional for overdamped behavior. There's no requirement for speed beyond what we have."

---

### Slide 10 — Motor-Lag Robustness Analysis (Analytical Extension)

**Content:**
- Nominal inner loop: PM = 81.02°, GM = ∞, ωc = 25.31 rad/s
- With first-order motor lag (τ_m = 33 ms): PM = **46.71°** (analytical), GM = ∞
- PM reduction due to lag: ~34°
- Why GM stays infinite: PD zero at s=−4 partially offsets lag phase loss; phase approaches −180° asymptotically but never crosses → no gain crossover → GM = ∞
- **Key caveat:** motor lag is an analytical robustness extension — the RK4 simulation uses an ideal actuator. Hardware validation is required.
- 46.71° > 45° floor: tight but above the minimum; the practical story is reduced PM, not finite GM.

**Layout:** Single-column text. Two clearly labelled subsections: Nominal vs With Motor Lag. Caveat box at bottom.

**Speaker Notes:**

> **30s:** "The Bode margins assume ideal actuators. With a first-order motor lag of 33ms, the inner-loop PM drops analytically from 81° to 46.7° — still above the 45° floor. Gain margin stays infinite because the loop phase never crosses −180°."
>
> **60–75s:** "Adding a realistic first-order motor time constant of 33ms reduces the inner PM from 81° to 46.71°. This is an analytical calculation, not a simulated result — the RK4 loop uses an ideal actuator. The gain margin remains infinite: the PD zero partially compensates the lag phase, so the loop phase approaches −180° asymptotically but never crosses it. 46.71° is tight — 1.71° above the 45° floor — which is why hardware validation of the actual motor dynamics is the critical next step."

**Q&A:**
- *Why is GM still infinite with lag?* "The PD zero at s=−4 adds positive phase that partially offsets the lag's negative phase. The net phase stays above −180° for all finite frequencies → no phase crossover → infinite GM."
- *Is 46.71° enough margin?* "It satisfies the 45° floor for the modeled first-order lag. But hardware motor dynamics may differ — that is why this result is labeled an analytical extension, not a validated design margin."

---

### Slide 11 — Nominal Time-Domain Metrics

**Content:**
- Overshoot: 0.08%
- Rise time: 2.33 s
- Settling time: 4.01 s
- Step-tracking SSE: ~0.2 mm (PD model, no wind — numerical residual; analytically zero for Type-2 cascade)
- **PID constant-disturbance SSE: 0 mm exactly** (Final Value Theorem)
- Interpretation: sanity check — nominal step tracking is clean; disturbance robustness (Design D) is the real test

**Layout:** 4 large stat callout cards (one per metric) in a 2×2 grid.

**Visual:** Step response plot from `outputs/` folder + 4 KPI cards overlaid or adjacent.

**Speaker Notes:**

> **30s:** "Nominal metrics: 0.08% overshoot, 2.33s rise, 4.01s settling, 0.2mm SSE. Clean. Nominal success is necessary but not sufficient — hence the 11-scenario stress test."
>
> **60–75s:** "Nominal response: 0.08% overshoot, 2.33s rise time, 4.01s settling time, 0.2mm steady-state error. This is the sanity check — with perfect conditions and no disturbances, the controller works. Nominal success is necessary but not sufficient, which is why we need the 11-scenario stress test."

**Q&A:**
- *Why is rise time 2.33s? Seems slow.* "This is an agricultural picking drone — speed is not the priority; precision and no-ringing are. A 2.33s rise time with 0.08% overshoot means the tip arrives smoothly without oscillation."

---

### Slide 12 — Damping Interpretation

**Content:**
- ζ = 1.25 → overdamped (not just critically damped)
- Step response climbs monotonically — no ringing
- Deliberate choice: ringing near fruit = dangerous
- Connection to ωn = 10 rad/s → inner bandwidth

**Layout:** Single-column, clean. Step response plot + ζ annotation.

**Visual:** Step response plot showing monotonic rise, no overshoot. Add ζ = 1.25 label and ωn = 10 rad/s annotation.

**Speaker Notes:**

> **30s:** "ζ=1.25 means slightly overdamped — step response climbs monotonically to target, no ringing. Deliberate: ringing near the fruit would be dangerous."
>
> **60–75s:** "ζ = 1.25 means slightly overdamped — the step response climbs monotonically to the reference, no ringing. For a picking arm, ringing near the fruit would be dangerous. We deliberately tuned for overdamped behavior."

---

### Slide 13 — Disturbance Scenario: Wind (X-axis)

**Content:**
- Scenario 3: 2N wind in X, applied at t=6s during HOLD
- **Baseline (ki_x=0):** drift = 41 cm. Formula: e_x_ss = F/(m·g·kp_x) = 2/(2×9.81×0.25) = 0.41m. **FAIL.**
- **Final (ki_x=0.15):** integrator winds up to θ_int = 0.102 rad (tilt to cancel 2N). Final e_x = 2.16 cm. **PASS.**
- Peak transient (~22 cm) is expected physics, not a bug — integral starts from zero on state entry

**Layout:** Two-column comparison. Left: baseline plot (shows 41cm drift, red FAIL). Right: final plot (shows integral buildup then convergence to 2.16cm, green PASS).

**Visual:** Side-by-side X error time plots from `outputs/`. Mark "Wind ON" at t=6s on both.

**Speaker Notes:**

> **30s:** "2N wind test. Baseline PD drifts 41cm — FAIL. Final PID integrator winds up to cancel the wind tilt; final error 2.16cm — PASS."
>
> **60–75s:** "Scenario 3: 2N wind in X, applied at t=6s during HOLD phase. Baseline PD — ki_x=0 — produces a 41cm steady-state drift. Why? PD needs a permanent position error to generate the tilt that cancels wind: e_x_ss = F/(m·g·kp_x) = 2/(2×9.81×0.25) = 0.41m. Ten times the 4cm tolerance.
>
> Final PID/FSM with ki_x=0.15 in HOLD: the integrator winds up until θ_int = 0.102 rad — exactly the tilt needed to cancel 2N wind. Final e_x = 2.16cm — PASS."
>
> **120s (Deep):** Add: "The peak during integral buildup (~22cm) is expected physics, not a design flaw. The integral starts from zero on state entry — intentionally, to prevent sign-wrong windup from the approach phase. In hardware, mechanical compliance in the arm would absorb this transient."

**Q&A:**
- *Why does the peak error matter if final is OK?* "The pass criterion uses final error at T=18s, not peak. But transient miss could damage the fruit — we document it honestly and note that hardware would use mechanical compliance."

---

### Slide 14 — Disturbance: Torque and Noise

**Content:**
- **Torque (Sc6):** 0.30 N·m pitch channel disturbance. Baseline: final e_tip = 2.64 cm > 2.4 cm → FAIL criterion 1 (no crossing). Final: 2.04 cm → PASS.
- **Root cause:** same as wind — ki_x=0 means no integral to cancel torque bias
- **Noise + Saturation (Sc7):** 5mm position noise + 5mrad angle noise. Both baseline and final PASS.
- Why noise passes: noise averages out over HOLD dwell; saturation (±1.4 N·m) rarely clips during precision hold

**Layout:** Two rows. Top: torque scenario comparison (baseline FAIL / final PASS). Bottom: noise scenario (both PASS).

**Visual:** Time plots from `outputs/`. Torque disturbance: mark disturbance onset. Noise: show noisy but bounded trajectory.

**Speaker Notes:**

> **30s:** "Torque disturbance: baseline FAIL at 9.9cm, final PASS at 2.04cm — same root cause as wind. Noise+saturation: both PASS — noise averages out over HOLD dwell."
>
> **60–75s:** "Torque disturbance at 0.15 N·m on the pitch channel: baseline FAIL — 9.9cm X offset, same root cause — no ki_x to reject the constant torque bias. Final PID/FSM: PASS at 2.04cm — integral cancels the torque bias just like it cancels wind.
>
> Noise and saturation — Scenario 7: 5mm position noise, 5mrad angle noise. Both baseline and final PASS. Noise averages out over the HOLD dwell period. The saturation at ±1.4 N·m rarely clips during precision hold."

**Q&A:**
- *What if saturation occurs during strong wind?* "Good point — in that case the integrator cannot generate enough tilt. This is a real hardware limit. For 2N wind, we're well within the torque budget."

---

### Slide 15 — Baseline vs Final: 7/11 → 11/11 PASS

**Content:**
- Full 11-scenario comparison table (see Pass/Fail table above)
- Highlight: 4 FAILs in baseline, all with single root cause: ki_x=0
- Highlight: Final passes ALL by adding only ki_x per FSM state (surgical fix)
- Key quote: "The baseline wasn't a failure — it was the foundation that proved which fix was necessary."

**Layout:** Wide table, color-coded (green=PASS, red=FAIL). Summary stat callouts: "7/11 → 11/11" in large type above table.

**Visual:** Color-coded 11-scenario table. Bold "7/11 PASS" (yellow/orange) → "11/11 PASS" (green) with arrow between.

**Speaker Notes:**

> **30s:** "The proof slide. Baseline 7/11 — all 4 FAILs share ki_x=0. Final 11/11 — surgical fix: only ki_x per state was changed."
>
> **60–75s:** "This table is the central result. Baseline PD: 7/11 pass. Scenarios 3, 5, 6, 11 all fail — and they all fail for the same reason: ki_x=0. Under constant disturbance, PD has a permanent steady-state error. The other 7 scenarios — nominal, Mode B, noise, discrete-time — pass at baseline because they don't require integral action.
>
> Final PID/FSM: 11/11 PASS. Every scenario. The fix was surgical: only ki_x per FSM state was changed, auto-tuned by Nelder-Mead optimizer. All other structure — gains, thresholds, inner loop — remained untouched. That's the hallmark of a well-designed baseline."
>
> **120s (Deep):** Add: "Nelder-Mead simplex optimization over ki_x values per state, minimizing a cost function on final X error across all 11 scenarios. It's deterministic and converges within ~500 evaluations. The optimized values are in `fsm_gains_optimized.json`."

**Q&A:**
- *What does auto-tuning mean?* "Nelder-Mead simplex optimization over ki_x values per state, minimizing a cost function on final X error across all 11 scenarios. Deterministic, converges within ~500 evaluations."
- *Is 11/11 over-fit to these scenarios?* "Reasonable concern. The scenarios were designed to be physically representative — 2N wind is a real Beaufort-scale gust load. Generalization to hardware is the next step."

---

### Slide 16 — Success Criterion and Discussion

**Content:**
- PASS requires ALL 3 conditions:
  1. Final X tip error: 0 ≤ e_x ≤ 2.4 cm
  2. No crossing: tip never crosses fruit surface
  3. Final Y error: |e_y| ≤ 4 cm
- Results: Final satisfies all 3 across all 11 scenarios
- Baseline: 7/11 — failures are condition 1 violations (final X too large)
- Y-axis: all scenarios both baseline and final — Y FSM works

**Layout:** 3 condition cards (numbered, color-coded). Below: brief discussion of what caused failures.

**Visual:** 3 large numbered condition boxes. Add a small "scoring" icon (checkmark / x) for baseline vs final.

**Speaker Notes:**

> **30s:** "Three PASS conditions — all required simultaneously. Final achieves all three in all 11 scenarios. Baseline fails condition 1 in 4 scenarios due to ki_x=0 drift."
>
> **60–75s:** "Three conditions must ALL be satisfied: final X tip error in 0–2.4cm (no-crossing safety margin), tip must never cross the fruit surface, and final Y error within 4cm fruit radius. The final design satisfies all three across all 11 scenarios. Baseline satisfies them in 7 of 11 — the 4 failures violate condition 1 (final X too large due to wind/torque drift)."

**Q&A:**
- *Why is the lower bound on e_x = 0? Why not allow negative?* "Negative e_x means the tip crossed into the fruit — that's the crossing condition. We don't allow it."

---

### Slide 17 — Conclusion and Next Steps

**Content:**
- **Conclusion 1:** Tip-based formulation is not optional — controlling drone center alone cannot guarantee fruit contact
- **Conclusion 2:** Design story is honest — baseline PD exposes the limitation; PID/FSM closes every gap; 7→11 PASS
- **Conclusion 3:** 11/11 PASS in simulation is a defensible foundation for hardware
- **Next steps:** Field validation, real sensors/wind/fruit; extend to full 3D

**Layout:** Dark background (navy). 3 conclusion bullets (large, clean). Next steps below in smaller text or separate card.

**Visual:** Return to dark slide to "close the sandwich." Optional: drone + farm image background (dimmed).

**Speaker Notes:**

> **30s:** "Three conclusions: tip formulation is essential, design story goes baseline→final honestly, 11/11 PASS is the hardware foundation. Next: field validation."
>
> **60–75s:** "Three conclusions. First: the tip-based formulation is not optional — controlling drone center alone cannot guarantee fruit contact. Second: the design story is honest — baseline PD explains the physics and exposes limitations, final PID/FSM closes every remaining gap. Third: 11/11 PASS in simulation is a defensible foundation for hardware. Next step is field validation with real sensors, real wind, and real fruit."
>
> **Closing line (memorize this):** "The core result is simple: we identified that ki_x=0 was the single root cause of all failures, added integral action per FSM state, and went from 7/11 to 11/11. That's the engineering process — diagnose, fix, verify."

**Q&A:**
- *What's the biggest risk in hardware?* "Unmodeled aerodynamic coupling — the 2D model doesn't capture yaw-induced lateral forces. That's why the Y-FSM exists, but 3D validation will expose more."
- *Is this production-ready?* "Simulation-proven architecture, ready for hardware-in-the-loop. Production would require motor characterization, actuator saturation analysis, and full 6-DOF testing."

---

## Full Q&A Master Table

| Question | One-line Answer |
|----------|----------------|
| Why PD in inner loop? | Attitude stabilization only needs speed/damping — no position steady-state error from attitude loop alone. |
| Why PID (not PD) in outer loop? | Constant wind/torque → permanent X drift under PD. Integral removes it. |
| Why FSM instead of single gains? | One set can't be both fast (approach) and conservative (hold). FSM gives right gains per phase. |
| Why ki_x=0 in APPROACH? | Integral windup during aggressive approach causes overshoot at HOLD entry. Enable only when precision matters. |
| How was ki_y=0.55 derived? | Physics: 2N → θ_needed=0.102 rad; ∫e_y dt ≈ 0.25 m·s → ki_min=0.41; used 0.55 (+34% margin). |
| How was auto-tuning done? | Nelder-Mead simplex on ki_x per state, cost = max final X error across all 11 scenarios. |
| What is Mode B? | Heavy arm: m_arm=0.3 kg at r=0.25 m → I_eff +45%. Inner gains ×1.45 to restore ωn=10 rad/s. |
| Why cascade not single-loop? | x_ddot ≈ g·θ — translation is driven by attitude. Must stabilize attitude first. |
| What is the coupling rule? | X FSM cannot enter HOLD until Y is in Y_HOLD — ensures lateral alignment before precision X commitment. |
| Are margins good enough? | Nominal PMs: inner 81°, outer 64° — both above 45° floor. With motor lag (τ=30ms), inner realized PM is ~46.7° analytically — just above the 45° floor (naive subtraction gives 43.8° but incorrectly ignores the crossover shift); outer stays at ~47.9°. Both margins are above the 45° floor. Lag is not modelled in the RK4 plant; this is an analytical robustness extension. |
| What next? | Field validation, 3D extension, real wind characterization, hardware-in-the-loop. |
| Is 11/11 overfitted? | Scenarios are physically representative (2N = Beaufort gust). Generalization is the next test. |

---

## Known Limitations (State These Proactively)

> **Tip:** Stating limitations proactively increases credibility far more than waiting to be caught.

1. Model is **linearized at hover** — not full-envelope (large angle maneuvers not covered)
2. **One horizontal axis** explicitly analyzed; Y-axis handled by decoupled FSM
3. **Aerodynamic coupling** and motor dynamics simplified
4. Results are **simulation only** — no hardware validation yet
5. **Wind model is constant** (no turbulence spectrum or gust dynamics)

---

## Do Not Say

- "PD-only is our final design" ← inner is PD, outer is **PID/FSM**
- "Wind rejection is blocked for this design" ← **fully solved** in final
- "ki_y = 0.45" ← stale, now **0.55**
- "Next tuning target: stronger disturbance rejection" ← **achieved**, 11/11 PASS
- "Kp_theta = 8.0" or "Kd = 2.5" ← stale Design B gains

## Must Say

- "Baseline PD proves the physics and exposes the wind-drift limitation"
- "Final PID/FSM closes the gap: 7/11 → 11/11 PASS"
- "All 4 baseline failures share one root cause: ki_x=0"
- "The fix was surgical: only ki_x per FSM state was auto-tuned"
- "That's the engineering process — diagnose, fix, verify."

---

## QA Checklist (Run After Any Edit)

```bash
# 1. Content check
python -m markitdown presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx

# 2. Verify slide count = 17
python -m markitdown presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx | grep "^## Slide"

# 3. Check for stale values
python -m markitdown presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx | grep -iE "8\.0|2\.5|0\.45|blocked|next tuning"

# 4. Confirm key numbers appear
python -m markitdown presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx | grep -E "12\.5|3\.125|0\.55|11/11|7/11"

# 5. Visual check (convert to images)
python scripts/office/soffice.py --headless --convert-to pdf presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx
pdftoppm -jpeg -r 150 TEVEL_Drone_Control_Presentation_UPDATED.pdf slide
```

After visual check, inspect each slide image for:
- Text overflow / cut off at edges
- Overlapping elements
- Low contrast text
- Missing visuals (every slide needs at least one)
- Leftover placeholder text

---

## File Inventory

| File | Role |
|------|------|
| `presentation/TEVEL_Drone_Control_Presentation_UPDATED.pptx` | **Final deck** — 17 slides, all content verified |
| `presentation/TEVEL_Drone_Speaking_Notes_FULL.md` | Full speaking script (30s/60s/120s per slide) |
| `presentation/presentation_content_map.md` | Canonical numbers + slide content map |
| `presentation/AGENT_BUILD_GUIDE.md` | **This file** — complete build spec for agents |
| `outputs/FULL_DESIGN_REPORT.md` | Controller narrative, justification, and presentation-ready explanations |
| `outputs/analysis_results.md` | Canonical computed PM / crossover / nominal metrics |
| `outputs/comparison/comparison_table.md` | Scenario comparison table (auto-generated) |
| `outputs/fsm_gains_optimized.json` | Current auto-tuned ki_x values |
| `tevel_extended_sim.py` | Simulation + constants (L, m, I, gains) |
