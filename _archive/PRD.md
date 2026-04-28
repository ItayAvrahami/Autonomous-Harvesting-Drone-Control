# Product Requirements Document (PRD)

## Project Title
Drone Control Challenge for Fruit Picking: Tip Positioning to Fruit Target

## 1. Purpose
Build a clear, defensible control-analysis project for a fruit-picking drone task, focused on bringing the spoon tip to the fruit with sufficient accuracy.

The project goal is not a full autonomous 3D drone product. The goal is a rigorous classical-control analysis that can be presented and defended in an interview or technical meeting.

## 2. Problem Statement
The mission-critical variable is the spoon-tip position, not only the drone center-of-mass position.

- Spoon-arm length: `L = 0.5 m`
- Fruit radius: `r_f = 0.04 m`
- Small-angle tip model: `x_tip ≈ x + L*theta`
- Tip error: `e_tip = x_fruit - x_tip`

Engineering implication: both position error and angle error directly affect mission success.

## 3. Objectives
1. Derive and justify a simplified physical model around hover.
2. Design a classical cascade controller (inner angle loop, outer position loop).
3. Use Root Locus and Bode to justify stability and performance.
4. Analyze key disturbances and robustness trade-offs.
5. Build a professional presentation and oral-defense package.

## 4. Scope
### In Scope
- 2D analysis
- One horizontal axis (`x`) with symmetry assumption for `y`
- Hover operating point, small-angle linearization
- Linear classical controllers (PD / Lead / Lag)
- Cascade control architecture
- Disturbance analysis (wind, angle disturbance, sensor/latency/saturation at practical level)

### Out of Scope
- Full 3D nonlinear 6-DoF model
- Full cross-axis coupling model
- Detailed motor/propeller aerodynamics
- Advanced control (LQR, MPC, backstepping)
- Heavy analysis that cannot be clearly defended verbally

## 5. Assumptions and Parameters
### System Assumptions
- Standard quadrotor
- Mass: `m = 2 kg`
- Max thrust per motor: `1 kgf ≈ 9.81 N`
- Motor arm from center: `0.25 m`
- Spoon-arm length: `L = 0.5 m`
- Fruit radius: `r_f = 0.04 m`

### Dynamic Assumptions
- Operation near hover
- Small pitch angles
- Linearized dynamics are valid in the analyzed range
- Second horizontal axis behaves similarly (approximate symmetry)

## 6. Functional Requirements
1. Model must include both angle and horizontal position channels.
2. Tip-position relation must be explicit in the control story.
3. Controller architecture must be cascade with clear loop responsibilities.
4. Classical analysis must include at least one Root Locus and one Bode result per relevant loop.
5. Disturbance scenarios must be explicitly defined and tested.

## 7. Performance and Success Criteria
Primary success criterion:

- `|e_tip| <= 0.04 m` (at or below fruit-radius scale)

Supporting criteria:

- Stable closed-loop behavior
- Fast, well-damped transient response
- Low overshoot
- Small steady-state error
- Reasonable disturbance rejection

## 8. Control Strategy Requirements
### Inner Loop (Angle)
- Controller type: PD or Lead
- Purpose: fast angle stabilization, high damping, reduced tip error sensitivity

### Outer Loop (Position)
- Controller type: PD or Lead/Lag
- Purpose: position tracking and low-frequency disturbance rejection

### Architecture Rule
- Inner loop bandwidth must be higher than outer loop bandwidth.

## 9. Disturbance Analysis Requirements
Mandatory disturbance set:
1. Side wind (horizontal force disturbance)
2. Angle disturbance / torque disturbance
3. At least one of: sensor noise, measurement delay, actuator saturation

Expected output:
- Disturbance impact on `x`, `theta`, and `x_tip`
- Control trade-off explanation (speed vs robustness/noise sensitivity)

## 10. Deliverables
1. Technical report (model, assumptions, control design, analysis, disturbances, conclusions)
2. Presentation deck (11-13 slides)
3. Oral defense prep (Q&A list and concise answers)

## 11. Presentation Acceptance Criteria
The presentation is considered ready when it includes:
- Problem framing around spoon-tip accuracy
- Simplified but valid model and assumptions
- Cascade architecture rationale
- Controller choice rationale
- Root Locus and Bode interpretation
- Disturbance robustness story
- Clear final conclusion and limitations

## 12. Risks and Mitigation
1. Over-complex model scope
   - Mitigation: keep 2D, one-axis core analysis
2. Equation-heavy story without engineering narrative
   - Mitigation: each slide must answer one clear question
3. Weak oral defense of assumptions
   - Mitigation: prepare explicit rationale for each simplification

## 13. Executive Summary
This project addresses a focused control problem: precision positioning of a drone-mounted spoon tip to a small fruit target. Because tip position depends on both drone translation and angle (`x_tip ≈ x + L*theta`), angle errors become mission-critical. A defendable, simplified 2D cascade-control design with classical tools (Root Locus, Bode, disturbance analysis) is used to produce a coherent technical story and a strong interview-ready presentation.
