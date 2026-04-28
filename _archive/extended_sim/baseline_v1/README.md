# TEVEL Baseline v1

**Created:** 2026-04-14T12:06:16

This folder is the **rollback point** for the TEVEL drone project.
It was snapshot before any auto-tune or gain optimization was applied.

## Contents
| Item | Description |
|------|-------------|
| `tevel_extended_sim.py` | Physics sim + FSM + all 9 scenarios |
| `tevel_visualizer.py` | Tkinter animated dual-view visualizer |
| `analyze_tevel_control.py` | Analytical control design pipeline |
| `drone_controller_visualizer.py` | Controller architecture diagram |
| `outputs/` | Bode, Root Locus, time-domain plots + JSON/MD results |
| `scenario_plots/` | Per-scenario 4-panel simulation plots |
| `results.json` | 9-scenario metrics table |
| `results.csv` | Same, CSV format |
| `comparison_etip*.png` | All e_tip traces overlaid |
| `gains_v1.json` | All PhysParams + FSM GainSets (machine-readable) |

## Rollback
To restore: copy files back to their original locations and restore `extended_sim/` from the snapshots here.
**Do NOT modify this folder.**
