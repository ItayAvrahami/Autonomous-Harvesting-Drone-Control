# TEVEL Drone Project — Deep Technical Review

A comprehensive technical review of the TEVEL cascade PD/PID controller for fruit-harvesting drones. This document provides honest, critical assessment across physics, control theory, simulation validity, documentation, and interview preparation.

---

## Section A — What Is Already Strong

### 1. Physics and equations of motion are correct

The RK4 plant implements the exact hover-linearized 2D Newton-Euler dynamics:
- `x_ddot = g·θ + F_wind/m`
- `θ_ddot = τ/I_eff`

The simulation uses the exact tip position formula `x_tip = x + L·cos(θ)`, while the analysis uses the linearized form. The approximation error at θ=0.08 rad is only 1.6 mm, negligible for the application. The small-angle regime is quantified (§18.1 of FULL_DESIGN_REPORT), bounded, and respected throughout.

**Verdict:** Do not change.

---

### 2. Inner loop gain derivation is rigorous and verifiable

The inner loop design is mathematically airtight:
- Natural frequency: `ωn = √(kp/I) = √(100) = 10 rad/s`
- Damping ratio: `ζ = kd/(2ωnI) = 1.25` (overdamped)
- Closed-loop poles: `{−5, −20}`
- Phase margin: `PM = 81.02°` (verified numerically at ωc = 25.31 rad/s)
- Gain margin: `GM = ∞` by structure (PD zero prevents phase from reaching −180°)

All calculations are verifiable against `analysis_results.json`. The gain margin result, while seemingly surprising, is structurally justified.

**Verdict:** Do not change.

---

### 3. The "PD can't reject wind" proof is the project's strongest technical argument

This proof, based on the Final Value Theorem applied to PD + double-integrator plant, gives:
```
e_ss = F/(mg·kp) = 41 cm (at 2N wind)
```

This is a mathematical theorem, not a simulation artifact. The narrative of four scenarios that FAIL → PASS when `ki_x` is added (Sc2, Sc3, Sc5, Sc6) is the most compelling evidence for the design methodology.

**Verdict:** Do not change.

---

### 4. Internal numerical consistency is excellent

Cross-check of PM values, crossover frequencies, gains, cascade ratios, motor lag PM values, and scenario counts across all 8 key documents (FULL_DESIGN_REPORT, presentation_content_map, INTERVIEW_STUDY_GUIDE, INTERVIEW_CHEAT_SHEET, PLOT_EXPLANATION_GUIDE, analysis_results.json, tevel_extended_sim.py, tevel_full_analysis.py):

- All primary numbers match perfectly
- Stale values (43.8°, `ki_y=0.45`, `Kp=8.0`) appear only in "do not say" warnings or explicit "naive incorrect" examples
- Test consistency checks pass

**Verdict:** Do not change.

---

### 5. Scope boundaries and limitations are honestly documented

The project explicitly states:
- 11/11 PASS scenarios are planar-only (horizontal plane)
- 2N wind test exceeds the 3D pick envelope (1.57 N limit)
- Motor lag is analyzed *analytically* only—not included in RK4 simulation
- Arm gravity modeling assumes static balance prerequisite
- All 11 gains are tuned to these specific 11 scenarios

These statements appear consistently in §14, §18, §20 of the design report, and in the study guide (Q1.5, Q1.7, Q5.13). This level of honesty is unusual for a student project and is a significant strength.

**Verdict:** Do not dilute this. It is a strength.

---

### 6. Anti-windup and saturation logic is well-designed

The implementation uses three-level clamping:
1. Integral clamp (limits `ki` accumulation)
2. Angle reference clamp (limits `θ_ref` to ±0.25 rad)
3. Torque clamp (limits `τ` to ±3.47 N·m)

The clamps are applied in correct cascade order. Integral state is explicitly reset on FSM transitions. The `ki` integrators are active only in HOLD states (HOLD_NEAR_FRUIT and Y_HOLD), preventing unnecessary integration during fast approach phases.

**Verdict:** Do not change.

---

### 7. Study guide Q5.7b and Q5.7c are excellent

These sections handle the two hardest follow-up questions about the PID states with mathematical precision:

- **Q5.7b** (negative GM): Explains that negative GM in type-2 open-loop systems is a structural artifact, not instability. Correctly invokes Nyquist stability and proves that PM = 64-74° guarantees closed-loop stability regardless of GM sign.

- **Q5.7c** (why ki is needed): Correctly distinguishes plant integrators (s² in the equations of motion) from controller integrators (`ki` in the PID law). Shows why adding `ki_x` is needed to reject constant wind disturbances.

Both answers demonstrate deep understanding. The distinction "plant integrators ≠ controller integrators" is exactly the right insight.

**Verdict:** Do not change.

---

## Section B — What Truly Needs Improvement

### B1. Simulation docstring has stale motor lag PM value

**Issue:**
Line 37 of `tevel_extended_sim.py` reads:
```python
PM impact is documented analytically in FULL_DESIGN_REPORT §19.4 (81°→43.8° inner,
```

The design report correctly identifies:
- 43.8° as the **naive incorrect** calculation (shown in §19.4 as the initial error)
- 46.7° as the **corrected value** (the right answer)

The docstring cites the old number as if it were canonical.

**Why it matters:**
If an interviewer reads the source code, they see 43.8° in the docstring, contradicting the 46.7° you will say during the interview. This creates a credibility gap.

**Severity:** **MUST FIX**

**Type:** Stale documentation in code (inconsistency)

**Fix:**
Change line 37 to:
```python
PM impact is documented analytically in FULL_DESIGN_REPORT §19.4 (81°→~46.7° inner,
```
or more precisely:
```python
PM impact is documented analytically in FULL_DESIGN_REPORT §19.4 (81°→~46.7° inner, 64°→~47.9° outer)
```

**Do not change:**
The design report's treatment is correct—leave §19.4 as-is. The report properly explains why 43.8° was the naive estimate and why the corrected value is 46.7°.

**Risk if ignored:**
Interviewer reads the code, finds the wrong number, and questions whether you truly understand your own design.

---

### B2. θ_ref_max inconsistency: 0.25 rad (code) vs 0.35 rad (report)

**Issue:**
The simulation hard-codes:
```python
theta_ref_max = 0.25  # line 93 of tevel_extended_sim.py
```

The design report states `θ_ref_max = 0.35 rad` in multiple locations:
- §2.2 (parameter definition)
- §3.1 (torque demand calculation)
- §A.2 (appendix parameter table)
- §3.1 parameter summary table (lines 378, 460, 2415, 2572)

**Why it matters:**
If asked "What is your pitch saturation limit?", you will cite one number while the code enforces a different one. This is a factual inconsistency.

**Impact on results:**
Peak actual pitch angle is θ_peak ≈ 0.02 rad, well below both limits. The inconsistency does not affect simulation results or 11/11 PASS outcome. However, it is a documentation defect.

**Severity:** **SHOULD FIX**

**Type:** Documentation/code inconsistency

**Recommended fix:**
Update the design report to state `θ_ref_max = 0.25 rad`, aligning with the code (the code is the source of truth). The parameters that actually appear in the torque demand calculation (§3.2) should match the enforced limit.

**Alternatively:**
If 0.35 rad was the originally intended limit, update `tevel_extended_sim.py` line 93 to `theta_ref_max = 0.35`.

**Do not change:**
Gain values, simulation behavior, or any results.

**Risk if ignored:**
Minor credibility impact if someone cross-references code and report. Easily avoidable.

---

### B3. The 2N wind steady-state issue needs a prepared 30-second explanation

**Issue:**
This is not a documentation flaw—the study guide (Q5.13, lines 903-909) already explains it clearly. However, this is the **single most likely interview failure point**, and the answer is subtle:

- Sc3 and Sc5 report `e_tip = 2.16 cm` PASS at `t = 18s`
- At true geometric steady-state (infinite time), the analysis predicts `e_tip ≈ 2.49 cm` > 2.4 cm threshold
- The PASS relies on **incomplete integral convergence** during the 18-second simulation window
- This is documented and honest throughout the study guide

If you cannot explain this fluently in 30 seconds, the interviewer concludes you don't understand your own results.

**Why it matters:**
This is the hardest question about the design. If you fumble the explanation, it sounds like you're hiding something—even though you've been transparent all along.

**Severity:** **MUST PREPARE**

**Type:** Interview-risk flaw (not a code issue—a personal preparation item)

**Prepared answer (30 seconds):**
> "Sc3 passes at t=18s because the integral error hasn't fully converged yet. At true steady state, the arm dynamics create a `cos(θ)` shortfall: the tip is at `x + L·cos(θ)`, not `x + L`. At θ_ss ≈ 0.102 rad, this adds roughly 2.6 mm to the COM error, pushing tip error to about 2.49 cm—just over the 2.4 cm threshold.
>
> So 2N is our geometric ceiling, not a safe operating point. The honest operational limits are 1.57 N for 3D missions, or 1.79 N for planar convergence. We frame 2N scenarios as stress tests, not feasibility proofs."

**Risk if unprepared:**
This is the single most probable point of interview failure. A fumbled answer here will be remembered.

---

### B4. Outer loop ζ = 0.64 is applied to a 4th-order system

**Issue:**
The design report and study materials describe the outer closed-loop with:
- `ζ = 0.64`
- `ωn ≈ 9.65 rad/s`

This framing implies a 2nd-order system. However, the cascaded outer closed-loop is actually **4th-order** with poles at:
```
{−10.27 ± j10.96, −3.46, −1.00}
```

The damping ratio `ζ = 0.64` doesn't straightforwardly describe a 4-pole system.

**Why it matters:**
A control-theory-trained interviewer will notice this and ask: "You have 4 closed-loop poles. Which ζ are you talking about?" If you cannot explain dominant-pole approximation clearly, this becomes a weakness.

**Severity:** **SHOULD PREPARE**

**Type:** Explanation flaw / interview-risk

**Prepared explanation:**
> "The ζ = 0.64 is a simplified 2nd-order model extracted from the outer loop phase margin using the approximation ζ ≈ PM/100. The full cascaded closed-loop is 4th-order with 4 poles.
>
> Two of those poles—{−3.46, −1.00}—are real and overdamped. They dominate the step response. The other pair, {−10.27 ± j10.96}, are dominated by the fast inner loop and decay quickly.
>
> The effective tip response *behaves* like a well-damped 2nd-order system because the fast poles die out in the first ~0.2 seconds. The time-domain plots confirm this behavior. So ζ = 0.64 is an acceptable engineering shorthand, as long as I acknowledge it's a simplification of the full 4-pole system."

**Do not change:**
The ζ = 0.64 label in the design report. It's acceptable shorthand if you can explain what it actually represents.

---

### B5. test_project_consistency.py checks for wrong motor lag PM value

**Issue:**
Line 140 of `test_project_consistency.py` asserts:
```python
assert "43.8°" in self.report
```

This assertion passes because the design report mentions 43.8° as the **naive incorrect example** (shown in line 2766 as a pedagogical "this is what you get if you forget to account for plant lag properly").

The test's intended purpose appears to be verifying that motor lag PM is documented, but it's checking for the **wrong value** (43.8° instead of the correct 46.7°).

**Why it matters:**
If someone edits the design report to remove the naive 43.8° example during cleanup, this test breaks—but for the wrong reason. The test should be checking that the *correct* value (46.7°) is present.

**Severity:** **SHOULD FIX**

**Type:** Test correctness / test fragility

**Fix:**
Change the assertion to check for "46.7°" (the correct value):
```python
assert "46.7°" in self.report
```

Optionally, keep a secondary check that the naive "43.8°" appears as a counterexample:
```python
assert "46.7°" in self.report  # Corrected value
assert "43.8°" in self.report  # Naive (incorrect) value for teaching
```

**Risk if ignored:**
Silent test fragility. The test passes for the wrong reason, creating a hidden technical debt.

---

## Section C — What Does NOT Need to Be Changed

### 1. Cascade separation ratio 2.64× (below 3× guideline)

This looks questionable but is acceptable:

- The measured OL/OL ratio is 25.31 / 9.60 = 2.64×
- The 3× rule of thumb is a heuristic, not a hard stability requirement
- Direct verification: outer PM = 64° proves the inner loop is transparent at outer frequencies
  - If the inner loop were degrading outer performance, the outer PM would drop below 45°
  - 64° > 45°, so separation is adequate
- The 11/11 simulation PASS provides empirical confirmation

The design report is already transparent about this ratio and provides the PM justification. Changing the gains to achieve 3× would require significantly slowing the outer loop, degrading system performance without clear benefit.

**Verdict:** Do not change. The PM argument is stronger than the ratio argument anyway.

---

### 2. Gain margin = ∞ for PID states

This sounds "too good to be true" but is **mathematically correct by structure**:

- A PD zero lifts the open-loop phase above −180° for all frequencies ω > 0
- The Nyquist criterion requires encirclement of −1; a phase that never reaches −180° prevents encirclement
- GM = ∞ is not luck; it is a structural property of any PD or PID outer loop

The study guide (Q5.7b, INTERVIEW_CHEAT_SHEET §3) has a strong, prepared answer that explains this precisely.

**Verdict:** Leave it unchanged. The explanation already exists and is excellent.

---

### 3. Motor lag not included in RK4 plant

This is a modeling scope choice, not an error:

- Including lag would change all closed-loop poles and require complete retuning
- The analytical PM analysis (46.7° inner, 47.9° outer) correctly accounts for lag in the frequency-domain design
- For a simulation-level course project, this split (analytical design with lag, RK4 verification without lag) is standard practice
- The hardware validation roadmap (§20.5) correctly lists "include motor lag in plant model" as the #1 bench test

Adding motor lag to the RK4 now would create unnecessary rework and distract from core demonstration.

**Verdict:** Do not add lag to the plant. The analytical approach is correct.

---

### 4. Nelder-Mead tuning against the same 11 scenarios

Yes, this is technically "training on the test set." But:

- The study guide already acknowledges this explicitly (Q5.6)
- The ±60% inertia robustness analysis (§17.1) provides evidence of generalization beyond the tuned scenarios
- Formal robust analysis (H∞, μ-synthesis) is out of scope for a course project
- Running Monte Carlo testing with random scenarios would show diminishing returns

The acknowledgment of the limitation is more credible than hiding it. Do not add robustness testing now.

**Verdict:** Do not add Monte Carlo or H∞ analysis. The current approach is appropriately scoped.

---

### 5. Y-axis (lateral) decoupling assumption

The decoupling of X (forward) and Y (lateral) axes is valid to O(θ²):

- Cross-coupling at the test condition θ=φ=0.08 rad is 0.64% of gravity—negligible
- §18.3 of the design report documents the order of magnitude
- Adding cross-coupling terms would complicate the plant and require re-analysis

The linearization is accurate enough for the application.

**Verdict:** Do not add cross-coupling terms.

---

### 6. The 1.2× factor in the PASS criterion (2.4 cm vs 2.0 cm)

The PASS criterion is `e_tip ≤ 2.4 cm`, which is 1.2× the mission requirement (2.0 cm):

- This provides headroom for numerical precision and transient overshoot
- It is a design choice, not a defect
- The criterion is consistently applied across all scenarios

The choice is justified and transparent. Do not second-guess it.

**Verdict:** Leave unchanged.

---

### 7. Arm gravity / static balance prerequisite

The design assumes the arm is statically balanced (gravity torque ≈ 0):

- This is an explicit design assumption, clearly documented in §14.3
- Mitigation path is defined: if gravity becomes an issue, add `ki_θ ≈ 0.5` to the inner loop (tested in sensitivity analysis)
- Adding full gravity modeling now would require plant redesign and complete retuning

The assumption is appropriately scoped for a simulation-level project.

**Verdict:** Do not add gravity modeling now.

---

## Section D — Highest-Priority Fixes

Ranked by actual interview value:

| Rank | Issue | Why High Priority | Payoff | Risk if Ignored |
|------|-------|-------------------|--------|-----------------|
| **1** | **Practice the 2N steady-state explanation (B3)** | Most likely single-question failure point | Confident, fluent 30-second answer to the hardest technical question | Fumbled answer → interviewer concludes you don't understand your own results |
| **2** | **Fix sim docstring 43.8° → 46.7° (B1)** | Direct code/interview number mismatch | Eliminates obvious inconsistency if interviewer reads source | Interviewer reads code, finds wrong number, credibility damage |
| **3** | **Prepare 4th-order vs ζ=0.64 explanation (B4)** | Any control-theory-trained interviewer will notice | Shows depth of understanding beyond textbook shortcuts | Sounds like rote application: "I just used ζ ≈ PM/100" |
| **4** | **Fix θ_ref_max 0.25 vs 0.35 (B2)** | Cross-reference vulnerability | Clean, consistent parameter set across code and docs | Minor credibility hit if noticed during document review |
| **5** | **Fix test assertion 43.8° → 46.7° (B5)** | Test integrity | Test checks the right thing going forward | Silent fragility; test passes for wrong reason |

---

## Section E — What I Must Know Cold

### E1. The cos(θ) arm shortfall at steady state

**What:**
Under sustained wind, the integral drives the COM position error to zero, but the tip is not at `x + L`. The tip is at `x + L·cos(θ)`. At steady state with 2N wind, `θ_ss ≈ 0.102 rad`, creating an arm shortfall of:
```
L·(1 − cos(0.102)) ≈ 0.5·(1 − 0.995) ≈ 2.6 mm
```
Combined with the geometry of `d_safe = 2 cm`, this pushes total tip error to approximately 2.49 cm—just above the 2.4 cm PASS threshold.

**Why:**
This is the deepest technical subtlety in the project. It explains why COM tracking succeeds (integral drives COM error to zero) but tip accuracy fails at high wind (arm geometry introduces irreducible error). This is where mathematical analysis and physical reality diverge.

**Weak answer:**
"The integral makes the error go to zero."

**Strong answer:**
"The integral drives the *COM position error* to zero. But the tip is located at `x + L·cos(θ)`, not `x + L`. At 2N wind, the steady-state pitch angle is 0.102 rad, creating a 2.6 mm arm shortfall. This shifts the true steady-state tip error to approximately 2.49 cm—just above the 2.4 cm threshold. So 2N is our geometric ceiling, not a safe operating point."

---

### E2. Why PD cannot reject constant wind disturbances

**What:**
At steady state, the error derivative is zero (`ė = 0`), so PD output equals only `kp·e`. To balance a constant wind force `F`, force balance requires:
```
m·g·θ = F
θ = kp·e

Therefore: e_ss = F/(m·g·kp) = 2 N / (19.62 × 0.25) ≈ 41 cm
```
This is a permanent, nonzero error.

**Why:**
This is the foundational proof for why PID was required. It must be instant recall and automatic.

**Weak answer:**
"PD doesn't have an integral so it can't track."

**Strong answer:**
"At steady state, the derivative term is zero. A PD controller needs a nonzero error to produce any force at all. Force balance at steady state gives `e_ss = F/(m·g·kp) = 2/(19.62×0.25) = 41 cm`. Only an integrator can maintain the required constant force at zero error."

---

### E3. Why the inner loop has no integral (ki_θ = 0)

**What:**
The inner loop uses PD only (no `ki_θ`) despite the outer loop using PID. Adding `ki_θ` would create a third integrator in the cascade (the plant already has s² from hover dynamics; adding `ki` adds another 1/s).

**Why:**
This is a natural follow-up question: "Why not PID everywhere?"

**Weak answer:**
"We didn't need it."

**Strong answer:**
"Three reasons:
1. Adding `ki_θ` creates a *third* integrator in the cascade (plant has s², plus `ki` adds another 1/s). This makes the outer loop conditionally stable and harder to tune.
2. The inner loop is extremely fast (ωc = 25.31 rad/s), so the inner steady-state error is negligible (sub-millirad).
3. The `θ_ref` clamp at ±0.25 rad would cause integral windup—the integral would accumulate error beyond the clamp limit.

The inner loop's job is *speed*. The outer integral handles *DC rejection*. Separating these roles is correct design."

---

### E4. The cascade separation ratio (2.64× vs 3×)

**What:**
The open-loop crossover frequency ratio is 25.31 / 9.60 = 2.64×. The textbook guideline is 3×.

**Why:**
This will be challenged in the interview.

**Weak answer:**
"But we have 3.01× using the closed-loop bandwidth." (Sounds like excuse-making; mixing different definitions.)

**Strong answer:**
"2.64× is below the textbook 3× guideline—I acknowledge that. The 3× rule exists to ensure the inner loop looks transparent at outer frequencies. I verify this directly using phase margin: if the inner loop were degrading outer performance, the outer PM would drop significantly. Instead, outer PM = 64°, which is > 45° (the minimum acceptable threshold). The 11/11 simulation result further confirms that the inner loop is transparent—the system passes all scenarios without instability. I cite the supplementary 3.01× CL/OL ratio only as additional context, though it mixes different frequency definitions and is non-standard."

---

### E5. What the FSM (finite state machine) actually does and why

**What:**
The system uses gain scheduling via a 5-state X-FSM:
```
APPROACH_FAST (PD, aggressive)
  ↓
APPROACH_SLOW (PID, conservative)
  ↓
TRANSITION_HOLD (PID, dwell gate to verify fruit position)
  ↓
HOLD_NEAR_FRUIT (full PID, maximum precision)
  ↓
ABORT_RETREAT (fast exit)
```
Plus a 2-state Y-FSM (Y_ALIGN → Y_HOLD).

**Why:**
"Isn't gain scheduling just a hack?" is a common challenge.

**Weak answer:**
"We needed different gains for different situations."

**Strong answer:**
"A single linear controller cannot serve both 'approach quickly from 0.5 m away' and 'hold within 2 cm under wind.' Gain scheduling is standard practice in aerospace and robotics. Each FSM state activates a different linear controller, tuned for that phase of operation. Transitions use soft gain blending (0.3 s linear ramp) to avoid torque spikes. Integral state is explicitly reset on FSM transitions to prevent windup carryover. This is a principled approach, not a hack."

---

### E6. Critical numbers to recall instantly

| Item | Value | Context |
|------|-------|---------|
| Inner PM | 81° | Phase margin at inner loop OL crossover |
| Outer PM | 64° | Phase margin at outer loop OL crossover |
| Inner ωc | 25.31 rad/s | Inner loop open-loop crossover frequency |
| Outer ωc | 9.60 rad/s | Outer loop open-loop crossover frequency |
| Cascade ratio | 2.64× (OL/OL) | Below 3× guideline but justified by PM |
| Inner ζ | 1.25 | Overdamped, poles {−5, −20} |
| Inner poles | −5, −20 | Real poles, no overshoot |
| kp_θ / kd_θ | 12.5 / 3.125 | Inner PD gains |
| ωn inner | 10 rad/s | Natural frequency derived from kp |
| Wind drift (PD only) | 41 cm at 2N | Theoretical SS error without ki |
| 3D wind limit | 1.57 N | Envelope constraint from pick requirements |
| Motor lag PM | ~46.7° inner, ~47.9° outer | Analytical estimate; not in RK4 |
| Scenarios | 7/11 baseline → 11/11 final | Impact of adding ki_x to PID states |
| I (inertia) | 0.125 kg·m² | Conservative engineering assumption; ±60% robust |
| L (arm length) | 0.5 m | Fruit picker reach |
| m (mass) | 2 kg | Vehicle plus arm mass |
| τ_max (torque limit) | 3.47 N·m | Motor saturation limit |
| d_safe (safety margin) | 2 cm (no-cross), 2.4 cm (PASS zone) | Margin between no-cross point and PASS |

---

## Section F — Optional Improvement Artifacts

### F1. Create a "What I Must Know Cold" standalone Markdown file

**What it should contain:**
- Section E above, distilled to a single dense page
- The 30-second 2N steady-state explanation
- The 6 must-know concepts with weak/strong answer pairs
- The critical numbers table
- No fluff, no context, no explanations—just the essential facts

**Why worth creating:**
- The main study guide is 1800+ lines—too long to review before an interview
- The cheat sheet is dense but still covers many topics
- A 1-page "last 10 minutes before the interview" card with *only* the things that would cause failure if fumbled—that's high value
- This would be your final reference before walking into the interview

**Verdict:** **High value.** Would take ~5 minutes to create from Section E. Strong recommendation to build this artifact.

---

### F2. No other artifacts are needed

The existing documentation suite is already comprehensive:
- **INTERVIEW_STUDY_GUIDE.md** — 1800+ lines covering Q1-Q5 with deep explanations
- **INTERVIEW_CHEAT_SHEET.md** — Dense quick-reference organized by topic
- **PLOT_EXPLANATION_GUIDE.md** — What to say about each of the 4 analysis plots
- **FULL_DESIGN_REPORT.md** — Complete technical documentation

A separate "confusion points" file would duplicate study guide Section 5. A "numbers battle card" would duplicate cheat sheet §2. A "top-risk Q&A" file would duplicate cheat sheet §3.

Creating additional files would fragment the material without adding signal.

**Verdict:** Do not create additional artifacts. One "must know cold" page (F1) is sufficient.

---

## Summary Verdict

**This is a strong project.**

The physics is correct. The control theory is rigorous. The documentation is unusually honest about limitations and scope boundaries. The numbers are internally consistent across ~8 documents.

**The project has two real issues:**

1. A stale number in a code docstring (43.8° → 46.7°)
2. A parameter inconsistency (θ_ref_max 0.25 vs 0.35)

Both are 2-minute fixes.

**The main interview risk is not in the project itself—it's in your fluency and preparation:**

1. Can you explain the 2N steady-state subtlety (cos(θ) shortfall) in 30 seconds, fluently?
2. Do you understand that ζ = 0.64 is a simplified 2nd-order model of a 4th-order system?
3. Can you recite the critical numbers instantly without hesitation?

These require **practiced verbal delivery**, not code changes.

---

## Recommended Next Steps

1. **Fix the two code inconsistencies** (B1, B2) — 5 minutes total
2. **Fix the test assertion** (B5) — 1 minute
3. **Practice the 2N explanation** out loud, 30 seconds, multiple times — Essential
4. **Build the "must know cold" page** from Section E — 5 minutes, high value
5. **Review E1-E6 cold before the interview** — Last 10 minutes

Do not make any other changes. The project is defensible as-is, and further changes risk introducing new inconsistencies without clear benefit.

