"""save_baseline.py
==================
Snapshot the current working state of the TEVEL drone project into
extended_sim/baseline_v1/ — the permanent rollback point.

What is saved:
  - tevel_extended_sim.py       (physics sim + FSM + all scenarios)
  - tevel_visualizer.py         (animated Tkinter dual-view visualizer)
  - analyze_tevel_control.py    (analytical control design pipeline)
  - drone_controller_visualizer.py
  - outputs/                    (Bode, Root Locus, time-domain plots + JSON results)
  - extended_sim/results.json   (9-scenario metrics)
  - extended_sim/results.csv
  - extended_sim/plots/         (per-scenario 4-panel plots)
  - extended_sim/comparison_etip*.png
  - gains_v1.json               (current PhysParams + GainSet values, machine-readable)

Run:
    python save_baseline.py

The baseline_v1 folder is NEVER overwritten by any optimizer or new script.
"""

import json
import shutil
from pathlib import Path
from datetime import datetime

BASE_DIR = Path(__file__).parent
BASELINE  = BASE_DIR / "extended_sim" / "baseline_v1"


# ── Files and directories to snapshot ────────────────────────────────────────

# Individual source files to copy into baseline root
SOURCE_FILES = [
    "tevel_extended_sim.py",
    "tevel_visualizer.py",
    "analyze_tevel_control.py",
    "drone_controller_visualizer.py",
]

# Directories to copy recursively into baseline (name preserved)
SOURCE_DIRS = [
    "outputs",                          # Bode, Root Locus, analysis JSON/MD
    "extended_sim/plots",               # per-scenario 4-panel plots (kept flat in baseline/plots/)
]

# Individual files from extended_sim/ to copy into baseline root
EXTENDED_SIM_FILES = [
    "extended_sim/results.json",
    "extended_sim/results.csv",
    "extended_sim/comparison_etip.png",
    "extended_sim/comparison_etip_zoomed.png",
]


# ── Current gain values (machine-readable snapshot) ──────────────────────────

GAINS_V1 = {
    "_note": "Snapshot of PhysParams + per-FSM GainSet as of baseline creation.",
    "timestamp": "",          # filled at runtime
    "PhysParams": {
        "m": 2.0, "g": 9.81, "I": 0.125, "L": 0.5,
        "x_fruit": 1.0, "y_fruit": 0.30,
        "d_safe": 0.02, "e_safe_band": 0.04,
        "kp_theta": 8.0, "kd_theta": 2.5,
        "kp_x": 0.8,    "kd_x": 0.9,
        "kp_phi": 8.0,  "kd_phi": 2.5,
        "kp_y": 0.8,    "kd_y": 0.9,
        "tau_max": 1.4,
        "theta_ref_max": 0.25,
        "phi_ref_max": 0.25,
        "d_slow_enter": 0.30,
        "d_hold_enter": 0.08,
        "T_dwell": 0.5,
        "dt": 0.001, "T_sim": 18.0,
        "Ts": 0.020, "quant_x": 0.001, "quant_theta": 0.001,
    },
    "FSM_GainSets": {
        "APPROACH_FAST":   {"kp_x": 0.80, "kd_x": 0.90, "kp_theta": 8.0, "kd_theta": 2.5, "kp_y": 0.80, "kd_y": 0.90, "kp_phi": 8.0, "kd_phi": 2.5},
        "APPROACH_SLOW":   {"kp_x": 0.40, "kd_x": 0.60, "kp_theta": 8.0, "kd_theta": 2.5, "kp_y": 0.40, "kd_y": 0.60, "kp_phi": 8.0, "kd_phi": 2.5},
        "TRANSITION_HOLD": {"kp_x": 0.30, "kd_x": 0.80, "kp_theta": 8.0, "kd_theta": 2.5, "kp_y": 0.30, "kd_y": 0.80, "kp_phi": 8.0, "kd_phi": 2.5},
        "HOLD_NEAR_FRUIT": {"kp_x": 0.25, "kd_x": 0.70, "kp_theta": 8.0, "kd_theta": 2.5, "kp_y": 0.25, "kd_y": 0.70, "kp_phi": 8.0, "kd_phi": 2.5},
        "ABORT_RETREAT":   {"kp_x": 0.60, "kd_x": 0.80, "kp_theta": 8.0, "kd_theta": 2.5, "kp_y": 0.60, "kd_y": 0.80, "kp_phi": 8.0, "kd_phi": 2.5},
    },
    "scenario_results_summary": []      # filled at runtime from results.json
}


# ─────────────────────────────────────────────────────────────────────────────

def copy_file(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)
    print(f"  [file]  {src.relative_to(BASE_DIR)}  →  {dst.relative_to(BASELINE)}")


def copy_dir(src: Path, dst: Path) -> None:
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(src, dst)
    n = sum(1 for _ in dst.rglob("*") if _.is_file())
    print(f"  [dir]   {src.relative_to(BASE_DIR)}  →  {dst.relative_to(BASELINE)}  ({n} files)")


def main() -> None:
    print("=" * 60)
    print("TEVEL Baseline Snapshot — saving to baseline_v1/")
    print("=" * 60)

    if BASELINE.exists():
        print(f"\n⚠️  baseline_v1 already exists at:\n   {BASELINE}")
        answer = input("   Overwrite? [y/N] ").strip().lower()
        if answer != "y":
            print("Aborted — existing baseline preserved.")
            return
        shutil.rmtree(BASELINE)
        print("   Old baseline removed.")

    BASELINE.mkdir(parents=True)
    print(f"\nDestination: {BASELINE}\n")

    # Individual source files
    print("── Source scripts ──")
    for name in SOURCE_FILES:
        src = BASE_DIR / name
        if src.exists():
            copy_file(src, BASELINE / name)
        else:
            print(f"  [SKIP]  {name} not found")

    # outputs/ directory (Bode, Root Locus, analysis JSON/MD)
    print("\n── outputs/ (analysis results) ──")
    src_out = BASE_DIR / "outputs"
    if src_out.exists():
        copy_dir(src_out, BASELINE / "outputs")
    else:
        print("  [SKIP]  outputs/ not found")

    # extended_sim/plots → baseline/scenario_plots/
    print("\n── extended_sim/plots/ (scenario plots) ──")
    src_plots = BASE_DIR / "extended_sim" / "plots"
    if src_plots.exists():
        copy_dir(src_plots, BASELINE / "scenario_plots")
    else:
        print("  [SKIP]  extended_sim/plots/ not found")

    # Individual extended_sim files
    print("\n── extended_sim/ results ──")
    for rel in EXTENDED_SIM_FILES:
        src = BASE_DIR / rel
        if src.exists():
            copy_file(src, BASELINE / Path(rel).name)
        else:
            print(f"  [SKIP]  {rel} not found")

    # Build and save gains_v1.json
    print("\n── gains_v1.json ──")
    gains = dict(GAINS_V1)
    gains["timestamp"] = datetime.now().isoformat(timespec="seconds")

    results_src = BASE_DIR / "extended_sim" / "results.json"
    if results_src.exists():
        with open(results_src) as f:
            gains["scenario_results_summary"] = json.load(f)

    gains_path = BASELINE / "gains_v1.json"
    with open(gains_path, "w") as f:
        json.dump(gains, f, indent=2)
    print(f"  [file]  gains_v1.json  ({gains_path.stat().st_size} bytes)")

    # Write a README so the folder is self-explanatory
    readme = BASELINE / "README.md"
    readme.write_text(
        f"# TEVEL Baseline v1\n\n"
        f"**Created:** {gains['timestamp']}\n\n"
        f"This folder is the **rollback point** for the TEVEL drone project.\n"
        f"It was snapshot before any auto-tune or gain optimization was applied.\n\n"
        f"## Contents\n"
        f"| Item | Description |\n"
        f"|------|-------------|\n"
        f"| `tevel_extended_sim.py` | Physics sim + FSM + all 9 scenarios |\n"
        f"| `tevel_visualizer.py` | Tkinter animated dual-view visualizer |\n"
        f"| `analyze_tevel_control.py` | Analytical control design pipeline |\n"
        f"| `drone_controller_visualizer.py` | Controller architecture diagram |\n"
        f"| `outputs/` | Bode, Root Locus, time-domain plots + JSON/MD results |\n"
        f"| `scenario_plots/` | Per-scenario 4-panel simulation plots |\n"
        f"| `results.json` | 9-scenario metrics table |\n"
        f"| `results.csv` | Same, CSV format |\n"
        f"| `comparison_etip*.png` | All e_tip traces overlaid |\n"
        f"| `gains_v1.json` | All PhysParams + FSM GainSets (machine-readable) |\n\n"
        f"## Rollback\n"
        f"To restore: copy files back to their original locations and "
        f"restore `extended_sim/` from the snapshots here.\n"
        f"**Do NOT modify this folder.**\n"
    )
    print(f"  [file]  README.md")

    # Final summary
    total = sum(1 for _ in BASELINE.rglob("*") if _.is_file())
    print(f"\n{'=' * 60}")
    print(f"✅  Baseline saved — {total} files in {BASELINE}")
    print(f"{'=' * 60}\n")


if __name__ == "__main__":
    main()
