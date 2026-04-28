"""
TEVEL Drone — Physics Credibility Envelope Plots
=================================================
Generates three figures documenting the model validity bounds (Section 18 of FULL_DESIGN_REPORT.md):

  1. small_angle_error.png  — linearization error vs θ, design saturation region highlighted
  2. inner_pm_vs_inertia.png — inner-loop phase margin over ±60% inertia variation
  3. outer_bw_vs_mass.png   — outer-loop crossover frequency and phase margin over ±50% mass variation

Run from the project root:
    python outputs/generate_validity_plots.py
"""

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import os

OUT_DIR = os.path.join(os.path.dirname(__file__), "validity")
os.makedirs(OUT_DIR, exist_ok=True)

# ── shared style ────────────────────────────────────────────────────────────
plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 11,
    "axes.titlesize": 13,
    "axes.labelsize": 11,
    "legend.fontsize": 10,
    "figure.dpi": 120,
})

# ── nominal design parameters ────────────────────────────────────────────────
I_NOM    = 0.125   # kg·m² — pitch inertia
KP_THETA = 12.5    # inner proportional gain
KD_THETA = 3.125   # inner derivative gain
KP_X     = 0.80    # outer proportional gain — Design D APPROACH_FAST / FAST-state canonical
KD_X     = 0.90    # outer derivative gain  — Design D APPROACH_FAST / FAST-state canonical
G        = 9.81    # m/s²
THETA_SAT = 0.25   # rad — design saturation limit

# ════════════════════════════════════════════════════════════════════════════
# PLOT 1 — Small-angle linearization error vs θ
# ════════════════════════════════════════════════════════════════════════════

theta = np.linspace(0, np.pi / 4, 500)  # 0 → 45°

sin_error_pct  = (theta - np.sin(theta)) / np.maximum(np.sin(theta), 1e-9) * 100
thrust_loss_pct = (1 - np.cos(theta)) * 100

fig, ax1 = plt.subplots(figsize=(8, 4.5))
ax2 = ax1.twinx()

l1, = ax1.plot(np.degrees(theta), sin_error_pct,  color="#1f77b4", lw=2, label="sin(θ) approx error [%]")
l2, = ax2.plot(np.degrees(theta), thrust_loss_pct, color="#d62728", lw=2, ls="--", label="Vertical thrust loss [%]")

# highlight design operating region
ax1.axvspan(0, np.degrees(THETA_SAT), alpha=0.12, color="green", label="_valid region")
ax1.axvline(np.degrees(THETA_SAT), color="green", lw=1.5, ls=":", label=f"Design limit θ={np.degrees(THETA_SAT):.1f}°")
ax1.axvline(np.degrees(0.35),      color="orange", lw=1.5, ls=":", label="Marginal limit θ=20.1°")
ax1.axvline(np.degrees(0.52),      color="red",    lw=1.5, ls=":", label="Invalid θ=30°")

ax1.set_xlabel("Pitch angle θ [degrees]")
ax1.set_ylabel("sin(θ) approximation error [%]", color="#1f77b4")
ax2.set_ylabel("Vertical thrust loss [%]", color="#d62728")
ax1.tick_params(axis="y", labelcolor="#1f77b4")
ax2.tick_params(axis="y", labelcolor="#d62728")
ax1.set_xlim(0, 46)
ax1.set_ylim(0, None)
ax2.set_ylim(0, None)
ax1.set_title("Small-Angle Linearization Error vs Pitch Angle")

lines = [l1, l2]
from matplotlib.lines import Line2D
extra = [
    Line2D([0], [0], color="green",  ls=":", lw=1.5, label=f"Design limit ({np.degrees(THETA_SAT):.1f}°)"),
    Line2D([0], [0], color="orange", ls=":", lw=1.5, label="Marginal (20.1°)"),
    Line2D([0], [0], color="red",    ls=":", lw=1.5, label="Invalid (30°)"),
]
ax1.legend(handles=lines + extra, loc="upper left", framealpha=0.9)
ax1.grid(True, alpha=0.3)

# annotation box at design limit
at = np.degrees(THETA_SAT)
err_at = (THETA_SAT - np.sin(THETA_SAT)) / np.sin(THETA_SAT) * 100
tl_at  = (1 - np.cos(THETA_SAT)) * 100
ax1.annotate(
    f"θ={at:.1f}°\nsin err={err_at:.2f}%\nthrust loss={tl_at:.1f}%",
    xy=(at, err_at), xytext=(at + 4, err_at + 0.5),
    arrowprops=dict(arrowstyle="->", color="black"),
    fontsize=9, bbox=dict(boxstyle="round,pad=0.3", fc="lightyellow", ec="gray"),
)

fig.tight_layout()
fig.savefig(os.path.join(OUT_DIR, "small_angle_error.png"), bbox_inches="tight")
plt.close(fig)
print("✓  small_angle_error.png")


# ════════════════════════════════════════════════════════════════════════════
# PLOT 2 — Inner-loop Phase Margin vs Inertia variation
# ════════════════════════════════════════════════════════════════════════════
# Phase margin for a PD-controlled double integrator:
#   G(s) = 1 / (I·s²),  C(s) = Kp + Kd·s
#   Open-loop: L(s) = C(s)·G(s) = (Kp + Kd·s) / (I·s²)
#   PM = phase of L(jωc) + 180°  where |L(jωc)| = 1
#   Closed-loop poles: I·s² + Kd·s + Kp = 0
#   ωn = sqrt(Kp/I),  ζ = Kd/(2*sqrt(Kp*I))
#   PM ≈ arctan(2ζ / sqrt(-1+sqrt(1+4ζ²)))  — exact for a 2nd-order system

def inner_pm_and_wn(I):
    wn  = np.sqrt(KP_THETA / I)
    zeta = KD_THETA / (2 * np.sqrt(KP_THETA * I))
    # PM from open-loop phase at crossover frequency of |L(jw)|=1
    # For C·G = (Kp+Kd*s)/(I*s²): crossover w where |(Kp+j·w·Kd)/(I·w²)|=1
    # Solve numerically:
    def mag_sq(w):
        return (KP_THETA**2 + (KD_THETA*w)**2) / (I*w**2)**2 - 1
    from scipy.optimize import brentq
    try:
        wc = brentq(mag_sq, 0.1, 1000)
        phase_ol = np.angle((KP_THETA + 1j*wc*KD_THETA) / (I*(1j*wc)**2), deg=True)
        pm = 180 + phase_ol
    except Exception:
        # fallback: approximate PM ≈ atan2(2ζ, sqrt(-1+sqrt(1+4ζ²))) * 180/π
        denom = np.sqrt(-1 + np.sqrt(1 + 4*zeta**2))
        pm = np.degrees(np.arctan2(2*zeta, denom))
    return pm, wn, zeta

inertia_factors = np.linspace(0.40, 1.80, 120)
I_vals = I_NOM * inertia_factors
pms, wns, zetas = [], [], []
for I in I_vals:
    pm, wn, z = inner_pm_and_wn(I)
    pms.append(pm); wns.append(wn); zetas.append(z)

pms   = np.array(pms)
wns   = np.array(wns)
zetas = np.array(zetas)

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)

pct_change = (inertia_factors - 1) * 100
ax1.plot(pct_change, pms,  color="#1f77b4", lw=2)
ax1.axhline(45, color="red",    lw=1.2, ls="--", label="PM = 45° (minimum)")
ax1.axhline(60, color="orange", lw=1.2, ls="--", label="PM = 60° (design target)")
ax1.axvline(0,  color="black",  lw=1,   ls=":",  label="Nominal")
ax1.axvline(45, color="green",  lw=1.2, ls="-.", label="+45% (Mode B)")
ax1.fill_between(pct_change, pms, 45, where=(pms < 45), alpha=0.25, color="red", label="PM < 45° (danger)")
ax1.set_ylabel("Inner-loop PM [°]")
ax1.set_title("Inner-Loop Phase Margin vs Inertia Variation (nominal gains)")
ax1.legend(loc="upper right", fontsize=9)
ax1.set_ylim(30, 100)
ax1.grid(True, alpha=0.3)

ax2.plot(pct_change, wns, color="#2ca02c", lw=2, label="ωn_inner [rad/s]")
ax2.plot(pct_change, zetas * 10, color="#9467bd", lw=2, ls="--", label="ζ × 10")
# Cascade rule: inner ωc (not ωn) should be ≥ 3× outer ωc.
# At nominal: inner ωc = 25.31 rad/s, outer ωc = 9.60 rad/s → 2.64× separation.
# The 3× target for ωn would require ωn_inner ≥ 3 × 9.60 = 28.8 rad/s (above this plot range).
# Show the inner ωc / 3 threshold relevant to outer crossover design: 25.31 / 3 = 8.44 rad/s
# Note: ωn (plotted) ≠ ωc (crossover); for this overdamped design, ωc_inner ≈ 2.53 × ωn_inner.
ax2.axhline(10.0, color="blue", lw=1, ls=":", label="Nominal ωn = 10 rad/s (ωc_inner = 25.31 at this point)")
ax2.axhline(28.8, color="red",  lw=1, ls="--", label="3× outer ωc = 28.8 rad/s (3× rule target for inner ωn — above chart range)")
ax2.axvline(0,   color="black", lw=1, ls=":", label="_nom")
ax2.axvline(45,  color="green", lw=1.2, ls="-.", label="_modeB")
ax2.set_xlabel("Inertia change vs nominal [%]")
ax2.set_ylabel("ωn [rad/s] / ζ × 10")
ax2.legend(loc="upper right", fontsize=9)
ax2.grid(True, alpha=0.3)

# annotate nominal and Mode B points
i_nom_idx = np.argmin(np.abs(pct_change))
i_modeB_idx = np.argmin(np.abs(pct_change - 45))
for ax in [ax1, ax2]:
    ax.axvspan(-60, -60, alpha=0)  # invisible, just force range
ax1.annotate(f"Nominal\nPM={pms[i_nom_idx]:.1f}°",
             xy=(0, pms[i_nom_idx]), xytext=(-40, pms[i_nom_idx]-10),
             arrowprops=dict(arrowstyle="->"), fontsize=8,
             bbox=dict(boxstyle="round", fc="lightyellow", ec="gray"))
ax1.annotate(f"Mode B (+45%)\nPM={pms[i_modeB_idx]:.1f}°",
             xy=(45, pms[i_modeB_idx]), xytext=(55, pms[i_modeB_idx]-10),
             arrowprops=dict(arrowstyle="->"), fontsize=8,
             bbox=dict(boxstyle="round", fc="lightcyan", ec="gray"))

fig.tight_layout()
fig.savefig(os.path.join(OUT_DIR, "inner_pm_vs_inertia.png"), bbox_inches="tight")
plt.close(fig)
print("✓  inner_pm_vs_inertia.png")


# ════════════════════════════════════════════════════════════════════════════
# PLOT 3 — Outer-loop crossover frequency and PM vs mass variation
# ════════════════════════════════════════════════════════════════════════════
# Outer-loop plant (after inner-loop closes and appears as unity gain for slow signals):
#   G_outer(s) = g / s²   (position under horizontal acceleration g·θ, mass cancels)
#   C_outer(s) = Kp_x - Kd_x · s   (PD, derivative on measurement)
#   L_outer(s) = C_outer(s) · G_outer(s)
#
# Mass affects: (a) hover thrust usage → τ_max_effective shrinks, (b) motor authority
# Outer-loop crossover: |L_outer(jω)| = 1  solved numerically.
# PM ≈ from open-loop phase at crossover.
#
# The indirect mass effect: effective Kp_x budget shrinks because motor authority is partly
# used for hovering.  Model: τ_max_eff = τ_max - m*g / (4 * (1/0.25))
# This reduces effective max angle → saturation at smaller θ.

TAU_MAX  = 3.47   # N·m — full motor authority
M_NOM    = 2.0    # kg
MOTOR_FORCE_EACH = 9.81  # N per motor (1 kgf)
ARM_L    = 0.25   # m (motor arm)

def outer_pm_and_wc(m):
    # Residual motor differential authority after hover:
    # Each motor produces up to 1 kgf. For hover, total thrust = m*g.
    # All 4 motors must share hover thrust equally: each at m*g/4 N.
    # Remaining thrust headroom per motor: (MOTOR_FORCE_EACH - m*g/4) N
    # Max differential torque in X-config: 2 * headroom * arm / sqrt(2)
    hover_per_motor = m * G / 4
    headroom_per_motor = max(MOTOR_FORCE_EACH - hover_per_motor, 0)
    tau_eff = 2 * headroom_per_motor * ARM_L / np.sqrt(2)
    # Max pitch angle from actuator authority at inner loop:
    # I·ωn²·θ_max_eff = tau_eff  →  θ_max_eff = tau_eff / (I·ωn²)
    # Use nominal inner loop ωn = 10 rad/s
    theta_eff = min(tau_eff / (I_NOM * 10**2 / KP_THETA), THETA_SAT)

    # Outer open-loop: L(s) = (Kp_x + Kd_x·s) · g / s²
    # (PD controller C(s) = kp + kd·s, positive derivative on error)
    # Crossover: |L(jw)| = 1
    # |L(jw)|² = (Kp_x² + (Kd_x·w)²) * g² / w⁴ = 1
    # w⁴ = g²·(Kp_x² + Kd_x²·w²)  → solve iteratively
    w = np.logspace(-2, 3, 5000)
    mag = np.sqrt((KP_X**2 + (KD_X * w)**2)) * G / w**2
    # find crossover
    idx = np.argmin(np.abs(mag - 1))
    wc = w[idx]
    phase_ol = np.degrees(np.angle(complex(KP_X, KD_X * wc) * G / (1j * wc)**2))
    pm = 180 + phase_ol
    return pm, wc, tau_eff, theta_eff

mass_factors = np.linspace(0.70, 1.60, 100)
M_vals = M_NOM * mass_factors
outer_pms, outer_wcs, tau_effs, theta_effs = [], [], [], []
for m in M_vals:
    pm, wc, te, the = outer_pm_and_wc(m)
    outer_pms.append(pm); outer_wcs.append(wc)
    tau_effs.append(te); theta_effs.append(np.degrees(the))

outer_pms   = np.array(outer_pms)
outer_wcs   = np.array(outer_wcs)
tau_effs    = np.array(tau_effs)
theta_effs  = np.array(theta_effs)

pct_m = (mass_factors - 1) * 100

fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)

ax1, ax2, ax3 = axes

ax1.plot(pct_m, outer_pms, color="#1f77b4", lw=2)
ax1.axhline(45, color="red",    lw=1.2, ls="--", label="PM = 45° minimum")
ax1.axhline(60, color="orange", lw=1.2, ls="--", label="PM = 60° design target")
ax1.axhline(63.96, color="#8B0000", lw=1.4, ls=":",
            label="Full-cascade nominal PM = 63.96° (canonical — T_inner included)")
ax1.axvline(0,  color="black",  lw=1,   ls=":",  label="Nominal")
ax1.fill_between(pct_m, outer_pms, 45, where=(outer_pms < 45), alpha=0.25, color="red")
ax1.set_ylabel("Outer-loop PM [°]")
ax1.set_title(
    "Outer-Loop Stability vs Mass Variation (nominal gains)\n"
    "[simplified outer plant: T_inner ≡ 1 — canonical full-cascade PM = 63.96°]")
ax1.legend(fontsize=8)
ax1.grid(True, alpha=0.3)
ax1.set_ylim(30, 95)

ax2.plot(pct_m, outer_wcs, color="#2ca02c", lw=2)
ax2.axhline(25.31 / 3, color="purple", lw=1.2, ls="--",
            label="1/3 × inner ωc = 8.44 rad/s (cascade separation target for outer ωc)")
ax2.axvline(0,  color="black", lw=1, ls=":")
ax2.set_ylabel("Outer crossover ωc [rad/s]")
ax2.legend(fontsize=9)
ax2.grid(True, alpha=0.3)

ax3.plot(pct_m, tau_effs,   color="#ff7f0e", lw=2, label="Effective τ_max [N·m]")
ax3.plot(pct_m, theta_effs, color="#9467bd", lw=2, ls="--", label="Effective θ_sat [°]")
ax3.axvline(0, color="black", lw=1, ls=":")
ax3.axhline(14.3, color="green", lw=1, ls=":", label=f"Design θ_sat = {np.degrees(THETA_SAT):.1f}°")
ax3.set_xlabel("Mass change vs nominal [%]")
ax3.set_ylabel("τ_max [N·m] / θ_sat [°]")
ax3.legend(fontsize=9)
ax3.grid(True, alpha=0.3)

# annotate nominal
i_nom = np.argmin(np.abs(pct_m))
ax1.annotate(
    f"Nominal (simplified)\nPM = {outer_pms[i_nom]:.1f}°\n"
    f"↓ Full-cascade: 63.96°",
    xy=(0, outer_pms[i_nom]), xytext=(-25, outer_pms[i_nom] + 5),
    arrowprops=dict(arrowstyle="->"), fontsize=8,
    bbox=dict(boxstyle="round", fc="lightyellow", ec="orange", alpha=0.9))

fig.tight_layout()
fig.savefig(os.path.join(OUT_DIR, "outer_bw_vs_mass.png"), bbox_inches="tight")
plt.close(fig)
print("✓  outer_bw_vs_mass.png")

print(f"\nAll plots saved to: {OUT_DIR}")
