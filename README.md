# Autonomous Harvesting Drone Control System

Classical-control design project for a fruit-harvesting drone equipped with a robotic arm. The work focuses on stable flight and precision positioning under disturbances, using a cascaded control architecture backed by frequency-domain analysis, simulation, and technical reporting.

## Why This Project Matters

- Models a real engineering tradeoff: accurate tracking while carrying a moving arm payload.
- Uses interpretable control design instead of black-box tuning.
- Includes analysis artifacts that are easy to present in an interview: Bode plots, root locus, disturbance-response studies, and simulation outputs.

## Repository Highlights

- Cascaded PID-style control workflow for inner and outer loops.
- Classical-control analysis in both frequency and pole-domain views.
- Simulation, comparison, and tuning utilities under `scripts/`.
- Full documentation, presentation material, and design report in the repository.

## Selected Results

### Annotated Bode Analysis

Frequency-response view used to reason about crossover, stability margin, and bandwidth.

![Annotated Bode Plot](./outputs/bode_annotated.png)

### Annotated Root Locus

Pole-movement view used to explain why the selected gain region remains stable and defensible.

![Annotated Root Locus](./outputs/rl_annotated.png)

## Repository Map

- [`INSTALL.md`](./INSTALL.md) - environment setup and dependencies.
- [`QUICKSTART.md`](./QUICKSTART.md) - fastest path to running the main demos.
- [`scripts/`](./scripts) - simulation, visualization, and control-analysis entry points.
- [`outputs/`](./outputs) - generated plots, analysis summaries, and the full design report.
- [`task_reference/README.md`](./task_reference/README.md) - detailed navigation guide for the full project.
- [`outputs/FULL_DESIGN_REPORT.md`](./outputs/FULL_DESIGN_REPORT.md) - long-form technical report.
- [`presentation/`](./presentation) - presentation-ready material and speaking support.

## Suggested Entry Points

- `python .\scripts\tevel_extended_sim.py` - run the main simulation workflow.
- `python .\scripts\tevel_visualizer.py` - launch the visualization demo.
- `python .\scripts\tevel_gain_designer.py` - inspect gain effects interactively.

## Quick Start Docs

- For setup, start with [`INSTALL.md`](./INSTALL.md).
- For the shortest runnable path, use [`QUICKSTART.md`](./QUICKSTART.md).

## Interview-Friendly Story

If someone opens this repository for the first time, the best path is:

1. Read the top-level overview in this README.
2. Open [`task_reference/README.md`](./task_reference/README.md) for the file map.
3. Review the plots in [`outputs/`](./outputs).
4. Use [`outputs/FULL_DESIGN_REPORT.md`](./outputs/FULL_DESIGN_REPORT.md) for technical depth.

## Status

This repository is presentation-ready and intended to serve as a portfolio project, not just a raw course submission.
