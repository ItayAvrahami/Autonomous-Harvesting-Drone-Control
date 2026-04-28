# Work Plan

## Goal
Deliver a complete, defensible project package for technical presentation:
1. Technical analysis document
2. Slide deck (11-13 slides)
3. Oral defense Q&A

## Workstreams and Tasks

### Workstream 1: Scope and Requirement Freeze
Tasks:
1. Finalize mission definition at spoon-tip level (`e_tip` as primary controlled objective).
2. Freeze analysis boundaries (2D, one horizontal axis, hover, small angles).
3. Freeze success criteria (`|e_tip| <= 0.04 m`, stability and robustness expectations).
4. Freeze deliverable definition (report, presentation, Q&A).

Verification gates:
1. Scope statement approved.
2. In-scope and out-of-scope lists are explicit.
3. No unresolved ambiguity in success criteria.

Outputs:
1. Scope summary page.
2. Assumptions and constraints table.

### Workstream 2: Physical Model Definition
Tasks:
1. Derive and document angle dynamics (`I*theta_ddot = tau`).
2. Derive and document horizontal dynamics (`x_ddot ≈ g*theta`).
3. Define tip geometry mapping (`x_tip ≈ x + L*theta`).
4. Build first control-oriented block diagram.

Verification gates:
1. Unit consistency check passes.
2. Physical interpretation is documented for each equation.
3. Model chain from torque to tip error is explicit.

Outputs:
1. Model equations section.
2. Initial block diagram.

### Workstream 3: Control Architecture and Controller Selection
Tasks:
1. Define cascade architecture with loop responsibilities.
2. Define bandwidth hierarchy (inner angle loop faster than outer position loop).
3. Select controller candidates:
   - Inner loop: PD or Lead
   - Outer loop: PD or Lead/Lag
4. Document design rationale tied to mission objective.

Verification gates:
1. Architecture can be justified physically and mathematically.
2. Each controller choice has a clear reason.
3. Controller structure is simple enough for oral defense.

Outputs:
1. Final architecture section.
2. Controller definitions and rationale.

### Workstream 4: Classical Analysis
Tasks:
1. Generate Root Locus analysis for the relevant loops.
2. Generate Bode analysis (crossover, phase margin, bandwidth).
3. Run baseline time-domain responses (step, overshoot, settling behavior).
4. Interpret all plots in mission terms (impact on tip accuracy).

Verification gates:
1. Plot interpretations support design decisions.
2. Stability margins are explicitly stated.
3. Trade-off discussion is complete (speed vs robustness/noise).

Outputs:
1. Root Locus figures + engineering interpretation.
2. Bode figures + engineering interpretation.
3. Time-domain result summary.

### Workstream 5: Disturbance and Robustness Validation
Tasks:
1. Evaluate side-wind disturbance effect.
2. Evaluate torque/angle disturbance effect.
3. Evaluate one additional practical non-ideality (noise, delay, or saturation).
4. Quantify impact on `x`, `theta`, `x_tip`, and `e_tip`.

Verification gates:
1. At least 2-3 disturbance scenarios are completed.
2. Robustness conclusions are specific and defendable.
3. Tip-accuracy criterion is explicitly checked under disturbance.

Outputs:
1. Disturbance analysis section.
2. Robustness conclusion table.

### Workstream 6: Technical Story Consolidation
Tasks:
1. Build a single coherent engineering narrative:
   - Problem -> model -> controller -> disturbances -> conclusion.
2. Define one central message repeated across report and slides.
3. Add limitations and extension path (to 3D/nonlinear future work).

Verification gates:
1. Narrative can be delivered clearly in 8-12 minutes.
2. Every section answers one explicit technical question.
3. Limitations are acknowledged without weakening core claim.

Outputs:
1. Final report draft.
2. Speaker narrative outline.

### Workstream 7: Presentation Development
Tasks:
1. Build 11-13 slides from approved technical content.
2. Keep one main message per slide.
3. Include mandatory assets:
   - System sketch
   - Core equations
   - Tip mapping equation
   - Control block diagram
   - Root Locus figure
   - Bode figure
   - Disturbance slide
   - Final conclusions slide

Verification gates:
1. Slide flow is coherent and non-redundant.
2. No overloaded slides.
3. Technical claims are traceable to analysis outputs.

Outputs:
1. Presentation deck v1.
2. Presentation deck v2 (after review).

### Workstream 8: Oral Defense Preparation
Tasks:
1. Build Q&A bank for expected technical questions.
2. Prepare concise answers for all key assumptions.
3. Rehearse transitions and timing.
4. Rehearse limitation discussions and extension answers.

Verification gates:
1. Can defend model simplifications confidently.
2. Can explain controller choices without script.
3. Can answer disturbance and robustness questions clearly.

Outputs:
1. Q&A sheet.
2. Final speaking notes.

## Milestones
1. M1: Scope frozen and approved.
2. M2: Model complete and consistent.
3. M3: Controller architecture finalized.
4. M4: Classical analysis complete.
5. M5: Disturbance validation complete.
6. M6: Presentation finalized.
7. M7: Oral defense ready.

## Risks and Controls
1. Risk: Scope creep into full 3D and advanced control.
   - Control: strict one-axis classical-control boundary.
2. Risk: Analysis without a clear story.
   - Control: enforce one-question-per-section and one-message-per-slide.
3. Risk: Weak oral defense of assumptions.
   - Control: assumption-to-justification Q&A mapping.

## Definition of Done
1. Report is complete, coherent, and technically defensible.
2. Presentation is complete (11-13 slides) and story-driven.
3. Disturbance robustness is analyzed and explained.
4. Tip-accuracy criterion is explicitly evaluated.
5. Oral defense material is prepared and rehearsable.
