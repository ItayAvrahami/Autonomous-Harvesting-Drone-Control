"""
plot_resonance_annotated.py
============================
Generates a side-by-side comparison of the CLOSED-LOOP magnitude response
for the inner and outer loops, with the resonance peak (Mr) annotated.

Also includes a "dangerous reference" curve (zeta=0.2) to show context.

To run:
    python scripts/plot_resonance_annotated.py

Output:
    outputs/plots/bode_resonance_annotated.png

Key parameters to edit:
    zeta_i / wn_i   — inner loop damping + natural frequency
    zeta_o / wn_o   — outer loop damping + natural frequency
    zeta_danger     — reference "bad" damping ratio to show for comparison
"""

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path

# ── Output path ───────────────────────────────────────────────────────
OUT = Path(__file__).parent.parent / "outputs" / "plots" / "bode_resonance_annotated.png"

# ── Parameters ────────────────────────────────────────────────────────
zeta_i, wn_i   = 1.25, 10.0    # inner loop
zeta_o, wn_o   = 0.64,  9.60   # outer loop
zeta_danger    = 0.20           # dangerous reference

w = np.logspace(-1.5, 2, 2000)


# ── Helpers ───────────────────────────────────────────────────────────
def cl_mag_dB(w, wn, zeta):
    r = w / wn
    return 20 * np.log10(1.0 / np.sqrt((1 - r**2)**2 + (2 * zeta * r)**2))


def resonance_peak(wn, zeta):
    """Return (wr, Mr_dB) if zeta < 1/sqrt(2), else None."""
    if zeta >= 1 / np.sqrt(2):
        return None
    wr  = wn * np.sqrt(1 - 2 * zeta**2)
    Mr  = 1 / (2 * zeta * np.sqrt(1 - zeta**2))
    return wr, 20 * np.log10(Mr)


# ── Figure ────────────────────────────────────────────────────────────
fig, axes = plt.subplots(1, 2, figsize=(14, 6))
fig.suptitle("Closed-Loop Magnitude Response — Where Resonance Lives",
             fontsize=14, fontweight="bold")

# ── LEFT: Inner loop ─────────────────────────────────────────────────
ax = axes[0]
ax.semilogx(w, cl_mag_dB(w, wn_i, zeta_i), color="#1f77b4", lw=2.5,
            label=f"Inner CL  zeta={zeta_i}")
ax.axhline(0, color="gray", ls="--", lw=0.8)

ax.text(0.5, 0.68,
        f"zeta = {zeta_i}  >  0.707\n\n"
        "No resonance peak\nMr = 1.00  (0 dB)\n\n"
        "Both poles are REAL\ns1 = -5.0,   s2 = -20.0",
        transform=ax.transAxes, fontsize=11,
        bbox=dict(boxstyle="round,pad=0.5", fc="#d5e8d4", ec="#82b366"),
        va="center", ha="center")

ax.set_title(f"Inner Loop  (wn={wn_i} rad/s,  PM=81 deg)", fontsize=12)
ax.set_xlabel("Frequency [rad/s]", fontsize=11)
ax.set_ylabel("Closed-Loop Magnitude [dB]", fontsize=11)
ax.set_ylim(-25, 5)
ax.set_xlim(w[0], w[-1])
ax.legend(fontsize=10)
ax.grid(True, which="both", alpha=0.3)

# ── RIGHT: Outer loop ────────────────────────────────────────────────
ax = axes[1]
ax.semilogx(w, cl_mag_dB(w, wn_o, zeta_o), color="#d62728", lw=2.5,
            label=f"Outer CL  zeta={zeta_o}")
ax.axhline(0, color="gray", ls="--", lw=0.8)

# Our design — tiny peak
peak = resonance_peak(wn_o, zeta_o)
if peak:
    wr, Mr_dB = peak
    ax.axvline(wr, color="#2ca02c", ls="--", lw=1.5, alpha=0.8,
               label=f"wr = {wr:.2f} rad/s  (our design)")
    ax.plot(wr, Mr_dB, "o", color="#2ca02c", ms=10, zorder=5)
    ax.annotate(
        f"Resonance peak\nwr = {wr:.2f} rad/s\n"
        f"Mr = {10**(Mr_dB/20):.4f}  ({Mr_dB:.2f} dB)\n~1.6% amplification\n(barely visible!)",
        xy=(wr, Mr_dB), xytext=(wr * 4, Mr_dB - 5.5), fontsize=10,
        arrowprops=dict(arrowstyle="->", color="black", lw=1.5),
        bbox=dict(boxstyle="round,pad=0.5", fc="#fff2cc", ec="#d6b656"),
        ha="left", va="top",
    )
    ax.text(0.04, 0.15,
            f"zeta = {zeta_o}  <  0.707\n\n"
            f"Peak EXISTS but tiny:\nMr = {10**(Mr_dB/20):.4f}  ({Mr_dB:.2f} dB)\n\n"
            "PM = 64 deg  ->  zeta ~ 0.64",
            transform=ax.transAxes, fontsize=10,
            bbox=dict(boxstyle="round,pad=0.5", fc="#ffe6cc", ec="#d79b00"),
            va="bottom", ha="left")

# Dangerous reference
ax.semilogx(w, cl_mag_dB(w, wn_o, zeta_danger), color="purple", lw=1.5,
            ls=":", alpha=0.7,
            label=f"Reference: zeta={zeta_danger}  (dangerous — large peak)")
peak_d = resonance_peak(wn_o, zeta_danger)
if peak_d:
    wr_d, Mr_dB_d = peak_d
    ax.plot(wr_d, Mr_dB_d, "^", color="purple", ms=8, zorder=5)
    ax.annotate(
        f"zeta={zeta_danger} peak\nMr={10**(Mr_dB_d/20):.2f} ({Mr_dB_d:.1f} dB)",
        xy=(wr_d, Mr_dB_d), xytext=(wr_d * 0.35, Mr_dB_d - 2.5), fontsize=9,
        color="purple",
        arrowprops=dict(arrowstyle="->", color="purple", lw=1),
        ha="right",
    )

ax.set_title(f"Outer Loop  (wn={wn_o} rad/s,  PM=64 deg)", fontsize=12)
ax.set_xlabel("Frequency [rad/s]", fontsize=11)
ax.set_ylabel("Closed-Loop Magnitude [dB]", fontsize=11)
ax.set_ylim(-25, 10)
ax.set_xlim(w[0], w[-1])
ax.legend(fontsize=9, loc="lower left")
ax.grid(True, which="both", alpha=0.3)

fig.tight_layout()
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=150, bbox_inches="tight")
print(f"Saved: {OUT}")
