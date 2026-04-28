# TEVEL Installation Guide

This document covers the minimal local setup required to run the TEVEL drone-control project.

## Requirements

- Python 3.10+
- A local virtual environment
- Standard scientific Python packages such as `numpy`, `scipy`, and `matplotlib`

## Setup

PowerShell:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install numpy scipy matplotlib pandas
```

If additional imports fail during execution, install them into the same environment.

## Recommended Check

After setup, run one of the main entry points:

```powershell
python .\scripts\tevel_extended_sim.py
```

If plots open and the script completes without import errors, the environment is ready.

## Main Files After Setup

- [`QUICKSTART.md`](./QUICKSTART.md) - best first run sequence
- [`scripts/`](./scripts) - executable analysis and simulation entry points
- [`outputs/`](./outputs) - generated artifacts and reports
