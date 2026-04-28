# Plan System Overview

## 1. System Context
A quadrotor carries a rigid spoon arm and must place the spoon tip on a fruit target. The system objective is defined at the tip, not at the drone center.

## 2. Physical Quantities
- `x`: drone horizontal position [m]
- `theta`: drone pitch angle [rad]
- `x_tip`: spoon tip horizontal position [m]
- `x_fruit`: fruit horizontal target position [m]
- `e_tip = x_fruit - x_tip`: mission error [m]

Key geometry:
- `x_tip ≈ x + L*theta`, `L = 0.5 m`

## 3. Simplified Dynamics (Hover, Small Angles)
### Angle channel
- `I * theta_ddot = tau`
- Transfer function: `Theta(s)/Tau(s) = 1/(I*s^2)`

### Horizontal channel
- `m * x_ddot ≈ m*g*theta`
- `x_ddot ≈ g*theta`
- Transfer function: `X(s)/Theta(s) = g/s^2`

## 4. Control Architecture (Cascade)
### Inner loop: angle control
- Input: `theta_ref`
- Output: `theta`
- Goal: fast stabilization, strong damping, disturbance suppression in attitude

### Outer loop: position control
- Input: `x_ref` (or tip-driven equivalent)
- Output: `theta_ref`
- Goal: position tracking and low-frequency disturbance rejection

Bandwidth rule:
- Inner angle loop faster than outer position loop.

## 5. Why This Architecture Fits the Task
- Horizontal motion is generated via attitude.
- Tip error depends on both `x` and `theta`; therefore attitude quality is critical.
- Cascade structure separates fast rotational dynamics from slower translational behavior.

## 6. Disturbance Model
Planned disturbances:
1. Side wind force in horizontal axis
2. Torque disturbance causing angle deviation
3. At least one practical non-ideal effect:
   - Sensor noise, or
   - Measurement/actuation delay, or
   - Actuator saturation

Disturbance outputs to monitor:
- `x(t)`, `theta(t)`, `x_tip(t)`, `e_tip(t)`

## 7. Analysis Stack
1. Root Locus
   - Pole migration with gain/compensator
   - Damping and relative stability interpretation
2. Bode
   - Crossover, phase margin, bandwidth
   - Speed vs robustness/noise trade-off
3. Time-domain checks
   - Step response, overshoot, settling time
   - Disturbance recovery behavior

## 8. System Interfaces (Project Artifacts)
### Inputs
- Physical assumptions and numeric constants
- Target performance criteria (`|e_tip| <= 0.04 m`)

### Internal outputs
- Dynamic model equations
- Controller transfer functions
- Stability/performance plots

### Final outputs
- Report-ready figures and explanations
- Slide-ready architecture and results story
- Oral defense argument map

## 9. Technical Limits (Declared)
- Valid near hover and small angles only
- One-axis dynamics only (symmetry assumption for second axis)
- No full nonlinear 3D coupling

## 10. Validation Logic
The system overview is considered validated if:
1. The model-to-control chain is consistent (`theta -> x -> x_tip`).
2. Inner/outer loop roles are clear and physically justified.
3. Disturbance effects on tip accuracy are explicitly demonstrated.
4. Results are explainable under interview-level technical questioning.
