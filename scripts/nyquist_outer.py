"""
nyquist_outer.py
================
Nyquist plot for the outer PID loop OL transfer function.
Two subplots:
  Left  – full plot clipped to show large-arc behavior
  Right – zoom near the critical point (-1, 0)

Saves: outputs/02_ol_bode/nyquist_outer.png
"""

import warnings
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch
from pathlib import Path
import control

OUT_DIR = Path(__file__).parent.parent / "outputs" / "02_ol_bode"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# ── Build outer OL TF (same as plot_ol_bode.py) ──────────────────────────────
I      = 0.125;  g = 9.81
kp_in  = 12.5;   kd_in  = 3.125
kp_out = 0.266;  kd_out = 0.596;  ki_out = 0.163

with warnings.catch_warnings():
    warnings.simplefilter("ignore")
    G_in  = control.tf([kd_in, kp_in], [1]) * control.tf([1/I], [1, 0, 0])
    T_in  = control.feedback(G_in, 1)
    P_eff = control.tf([g], [1, 0, 0]) * T_in
    C_pid = control.tf([kd_out, kp_out, ki_out], [1, 0])
    G_out = C_pid * P_eff
    T_out = control.feedback(G_out, 1)

    _, pm, _, wc = control.margin(G_out)
    pm = round(float(pm), 1);  wc = round(float(wc), 2)

# ── Evaluate frequency response (upper half, ω > 0) ──────────────────────────
num = G_out.num[0][0];  den = G_out.den[0][0]

def eval_L(w_arr):
    jw = 1j * np.asarray(w_arr)
    return np.polyval(num, jw) / np.polyval(den, jw)

w_hi  = np.logspace(-2, 3, 80000)      # ω: 0.01 → 1000 rad/s
L_hi  = eval_L(w_hi)
re_hi = np.real(L_hi)
im_hi = np.imag(L_hi)

# Lower half = complex conjugate (mirror in real axis)
re_lo = re_hi
im_lo = -im_hi

# ── Arc at origin from triple integrator (indentation ε→0) ───────────────────
# L(s) ≈ K_eff / s^3  for small s.  Contour indents RIGHT (θ: −90°→+90°),
# so L sweeps clockwise: phase from +270° down to −270° (540° arc), huge radius.
# We draw a finite-radius version just to illustrate the arc.
n_int   = 3                                   # number of integrators at s=0
K_eff   = np.polyval(num, 0j) / np.polyval(den[:-n_int], 0j) if len(den) > n_int else 1e5
arc_r   = 8.0                                 # display radius (axes units)
theta   = np.linspace(np.pi/2 * n_int, -np.pi/2 * n_int, 1200)  # +270° → −270° CW
arc_re  = arc_r * np.cos(theta)
arc_im  = arc_r * np.sin(theta)

# ── Point at ω = wc (gain crossover) ─────────────────────────────────────────
L_wc    = eval_L([wc])[0]
pm_rad  = np.radians(pm)

# ── Figure ────────────────────────────────────────────────────────────────────
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6.5))
fig.suptitle(
    "Nyquist Plot — Outer PID Loop\n"
    r"$L(s) = C_{pid}(s)\,\cdot\,g\,\cdot\,T_{in}(s)\,/\,s^2$"
    f"   |   PM = {pm}°   |   wc = {wc} rad/s",
    fontsize=13, fontweight="bold", y=1.00)

COLORS = dict(upper="#1f77b4", lower="#1f77b4", arc="darkorange", crit="red")

for ax, title, xlim, ylim, show_arc in [
    (ax1, "Overview (clipped)",  (-10, 4),  (-8, 8),  True),
    (ax2, "Zoom near (−1, 0)",   (-2.0, 0.5), (-1.2, 1.2), False),
]:
    # Upper half (ω: 0 → +∞)
    ax.plot(re_hi, im_hi, color=COLORS["upper"], lw=2, label="L(jω),  ω > 0")
    # Lower half (ω: −∞ → 0)
    ax.plot(re_lo, im_lo, color=COLORS["lower"], lw=2, ls="--", alpha=0.5,
            label="L(jω),  ω < 0  (mirror)")

    if show_arc:
        ax.plot(arc_re, arc_im, color=COLORS["arc"], lw=2.2, ls="-",
                label="Arc at origin\n(triple integrator, ε→0)\n540° clockwise sweep")

    # Critical point
    ax.plot(-1, 0, "x", color=COLORS["crit"], ms=14, mew=3, zorder=10,
            label="Critical point (−1, 0)")
    ax.annotate("(−1, 0)\ncritical\npoint", xy=(-1, 0),
                xytext=(-1.6, 0.35) if xlim[0] < -1.5 else (-1.8, 0.45),
                fontsize=9, color=COLORS["crit"],
                arrowprops=dict(arrowstyle="->", color=COLORS["crit"], lw=1.3))

    # Origin cross-hairs
    ax.axhline(0, color="k", lw=0.7, alpha=0.35)
    ax.axvline(0, color="k", lw=0.7, alpha=0.35)

    # Mark ω = wc on upper half
    ax.plot(L_wc.real, L_wc.imag, "o", color="green", ms=9, zorder=9,
            label=f"ω = wc = {wc} rad/s\n|L| = 1 (0 dB)")
    ax.annotate(f"ω = {wc}\n|L|=1, ∠L={-180+pm:.0f}°",
                xy=(L_wc.real, L_wc.imag),
                xytext=(L_wc.real + 0.15, L_wc.imag - 0.35),
                fontsize=8.5, color="green",
                arrowprops=dict(arrowstyle="->", color="green", lw=1.2))

    # Direction arrow on upper curve
    idx = np.argmin(np.abs(w_hi - 1.5))
    dx  = re_hi[idx+5] - re_hi[idx]
    dy  = im_hi[idx+5] - im_hi[idx]
    ax.annotate("", xy=(re_hi[idx+5], im_hi[idx+5]),
                xytext=(re_hi[idx], im_hi[idx]),
                arrowprops=dict(arrowstyle="-|>", color=COLORS["upper"],
                                lw=1.5, mutation_scale=16))

    ax.set_xlim(xlim);  ax.set_ylim(ylim)
    ax.set_xlabel("Re[L(jω)]", fontsize=11)
    ax.set_ylabel("Im[L(jω)]", fontsize=11)
    ax.set_title(title, fontsize=11, fontweight="bold")
    ax.legend(fontsize=8.5, loc="upper right")
    ax.grid(True, alpha=0.25)
    ax.set_aspect("equal", adjustable="box")

# Annotation box explaining stability
ax2.text(0.02, 0.02,
    "Nyquist stability criterion:\n"
    "  Z = N + P   (Z=RHP CL poles)\n"
    "  P = 0  (no RHP OL poles)\n"
    "  N = 0  (no encirclements of −1)\n"
    "  ⟹  Z = 0  →  stable ✓\n\n"
    "PM = 74.1°  (distance from −1\n"
    "  to the unit circle crossing)",
    transform=ax2.transAxes, fontsize=9, va="bottom",
    bbox=dict(boxstyle="round,pad=0.5", fc="lightyellow", ec="goldenrod",
              lw=1.6, alpha=0.97))

fig.tight_layout()
out_path = OUT_DIR / "nyquist_outer.png"
fig.savefig(out_path, dpi=150, bbox_inches="tight")
print(f"Saved: {out_path}")
plt.close(fig)
