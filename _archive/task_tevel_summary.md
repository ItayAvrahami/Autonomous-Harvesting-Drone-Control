# task_tevel Paper Summary

## Source
- File: `task_tevel.pdf`
- Title: *Modelling and control of quadcopter*
- Author: Teppo Luukkonen (Aalto University, 2011)

## Main Topics
1. Quadcopter dynamics fundamentals
- Defines inertial and body frames.
- Uses Euler angles (`phi`, `theta`, `psi`) and translational coordinates (`x`, `y`, `z`).
- Formulates kinematics and dynamics with standard rigid-body assumptions.

2. Two derivation paths for the model
- Newton-Euler formulation.
- Euler-Lagrange formulation.
- The paper shows both to build confidence in the dynamic equations.

3. Simplified aerodynamic and propulsion assumptions
- Uses a practical baseline model rather than full aerodynamic complexity.
- Notes that omitted effects can matter in aggressive or real-world flight.

4. Simulation-based validation in MATLAB
- Tests the model behavior with rotor-speed inputs.
- Demonstrates that the model reproduces expected position/attitude trends.

5. Attitude stabilization with PD control
- Presents a PD-based stabilization approach.
- Shows it can stabilize altitude/attitude in simulation.
- Highlights limitation: stabilization alone does not fully control horizontal trajectory.

6. Trajectory generation via a heuristic method
- Builds trajectory commands through a smooth jounce/jerk shaping approach.
- Emphasizes practicality and simplicity over strict optimality.
- Connects planned motion derivatives to thrust/torque and then to rotor commands.

7. Integrated PD + heuristic trajectory control
- Adds PD correction on top of the heuristic trajectory method.
- Improves disturbance handling and tracking in simulations.
- Shows sensitivity to gain tuning and actuator feasibility limits.

8. Disturbances and realism gaps
- Discusses unmodeled disturbances (e.g., wind), sensor inaccuracies, and motor dynamics.
- States that purely simulation-based validation is insufficient for final confidence.
- Recommends hardware experiments for stronger validation.

## Key Takeaways for TEVEL_DRONE_TASK
1. Keep a defendable baseline model first, then add complexity only if justified.
2. Use hierarchical thinking: attitude loop quality strongly impacts trajectory quality.
3. Disturbance analysis and gain feasibility are as important as nominal tracking.
4. Explicitly state model limits and what would be needed for real-flight transfer.

## Suggested Reuse in Your Project
1. Use the paper as support for choosing simple classical control first (PD/Lead).
2. Reuse its argument structure: model -> simulation -> controller -> disturbance limits.
3. In your presentation, explicitly separate "works in simulation" from "ready for hardware".
