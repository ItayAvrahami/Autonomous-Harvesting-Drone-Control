"""
plot_cl_root_locus.py
======================
Root Locus for inner and outer control loops.
Both subplots share the same axis scale for easy comparison.

Inner loop:
  OL = K * (s+4) / s^2
  OL poles: 0, 0  |  OL zero: -4

Outer loop (APPROACH_FAST PD -- actual model):
  Inner CL  = (25s+100) / [(s+5)*(s+20)]  (kp_in=12.5, kd_in=3.125, I=0.125)
              poles: -5, -20  |  zero: -4
  Outer PD  = kd_out*s + kp_out = 0.790s + 0.886  (APPROACH_FAST nominal)
              PD zero at -kp_out/kd_out = -1.12
  Outer OL  = C_pd * g * InnerCL / s^2
            = (0.790s+0.886) * 9.81 * (25s+100) / [s^2*(s+5)*(s+20)]
  OL poles: 0, 0, -5, -20  |  OL zeros: -1.12, -4
  Char eq:  D(s) + K * N(s) = 0,  K=1.0 (gains absorbed into N)
            D = s^4+25s^3+100s^2,  N ≈ 193.75s^2+992.28s+869.37

Conventions (standard control theory):
  OL poles  ->  X  (black X)
  OL zeros  ->  O  (purple circle)
  CL poles  ->  X  (red X, larger)

Output: outputs/plots/rl_cl_annotated.png
"""

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path

# ── Output path ───────────────────────────────────────────────────────
OUT  = Path(__file__).parent.parent / "outputs" / "plots" / "rl_cl_annotated.png"
OUT2 = Path(__file__).parent.parent / "outputs" / "04_root_locus" / "rl_cl_annotated.png"

# ── Physical / design constants ───────────────────────────────────────
G       = 9.81   # gravity [m/s^2]
K_INNER = 25.0   # total inner-loop gain (kd * 1/I = 3.125 * 8)
# Inner CL poles (at K_INNER=25): -5, -20  |  Inner CL zero: -4

# ── Loop definitions ──────────────────────────────────────────────────
# Characteristic equation:  D(s) + K * N(s) = 0
# K is the design controller gain (the parameter swept in the RL).
#
# Inner: D = s^2,  N = (s+4),  K = total loop gain (25)
# Outer: D = s^2*(s+5)*(s+20) = s^4+25s^3+100s^2,
#         N = G*K_INNER*(s+7.5)*(s+4)   [physical constants absorbed into N]
#         K = K_outer  (outer PD proportional gain)
loops = {
    "Inner": dict(
        K_design = 25.0,
        zeta_des = 1.25,   # from char poly: omega_n^2=100 -> wn=10, 2*zeta*wn=25 -> zeta=1.25
        wn_des   = 10.0,
        pm       = 81,
        color    = "#1f77b4",
        D_poly   = [1, 0, 0],
        N_poly   = [1, 4],
        ol_poles = [0, 0],
        ol_zeros = [-4.0],
    ),
    "Outer": dict(
        K_design = 1.0,
        zeta_des = 1.0,    # real dominant poles (overdamped), APPROACH_FAST PD
        wn_des   = 1.371,  # dominant CL pole at s = -1.371
        pm       = 64,
        color    = "#d62728",
        # D = s^2*(s+5)*(s+20) = s^4+25s^3+100s^2+0s+0
        # N = g*(kd_out*s+kp_out)*(25s+100), kp=0.886, kd=0.790
        #   = 9.81*(0.790s+0.886)*(25s+100) ≈ 193.75s^2+992.28s+869.37
        D_poly   = [1, 25, 100, 0, 0],
        N_poly   = [193.75, 992.28, 869.37],
        ol_poles = [0, 0, -5, -20],
        ol_zeros = [-1.12, -4.0],
    ),
}

# ── Shared axis limits ────────────────────────────────────────────────
XLIM = (-25, 3)
YLIM = (-15, 15)


# ── Helpers ───────────────────────────────────────────────────────────
def _pad_match(a, b):
    """Left-pad the shorter array with zeros to match length."""
    n = max(len(a), len(b))
    return (np.r_[np.zeros(n - len(a)), np.asarray(a, float)],
            np.r_[np.zeros(n - len(b)), np.asarray(b, float)])


def compute_locus(D_poly, N_poly, K_max, n_points=6000):
    """Roots of D(s) + K*N(s) = 0 swept over K in [0, K_max]."""
    D, N = _pad_match(D_poly, N_poly)
    reals, imags = [], []
    for K in np.linspace(0, K_max, n_points):
        for r in np.roots(D + K * N):
            reals.append(r.real)
            imags.append(r.imag)
    return np.array(reals), np.array(imags)


def cl_poles_at(D_poly, N_poly, K):
    """All closed-loop poles at a specific gain K."""
    D, N = _pad_match(D_poly, N_poly)
    return np.roots(D + K * N)


# ── Figure ────────────────────────────────────────────────────────────
fig, axes = plt.subplots(1, 2, figsize=(16, 8), sharey=True)
fig.suptitle("Root Locus -- Closed-Loop Poles at Design Point",
             fontsize=15, fontweight="bold", y=1.01)

for col, (name, p) in enumerate(loops.items()):
    K_design = p["K_design"]
    color    = p["color"]
    wn_ref   = p["wn_des"]
    ax       = axes[col]

    # ── Root locus trace ─────────────────────────────────────────────
    reals, imags = compute_locus(p["D_poly"], p["N_poly"], K_design * 3.5)
    ax.scatter(reals[imags >= 0], imags[imags >= 0],
               s=0.6, color=color, alpha=0.5, label="Root locus", zorder=2)
    ax.scatter(reals[imags <  0], imags[imags <  0],
               s=0.6, color=color, alpha=0.5, zorder=2)

    # ── Constant-zeta lines ───────────────────────────────────────────
    r_max = abs(XLIM[0])
    for zeta_line, ls, lw in [(0.5, ":", 0.9), (0.707, "--", 0.9), (1.0, "-.", 0.9)]:
        ang = np.arccos(zeta_line)
        for sign in [1, -1]:
            ax.plot([-r_max * np.cos(ang), 0], [sign * r_max * np.sin(ang), 0],
                    color="gray", ls=ls, lw=lw, alpha=0.5, zorder=1)
        lx = -r_max * 0.75 * np.cos(ang)
        ly =  r_max * 0.75 * np.sin(ang)
        ax.text(lx, ly + 0.4, f"z={zeta_line}", fontsize=7.5, color="gray",
                ha="center", bbox=dict(boxstyle="round,pad=0.2", fc="white", alpha=0.8))

    # ── Constant-wn circles ───────────────────────────────────────────
    theta = np.linspace(np.pi / 2, np.pi, 300)
    for wn_c, alpha in [(wn_ref * 0.5, 0.4), (wn_ref, 0.7), (wn_ref * 1.5, 0.4)]:
        ax.plot(wn_c * np.cos(theta),  wn_c * np.sin(theta),
                color="steelblue", lw=0.8, alpha=alpha, zorder=1)
        ax.plot(wn_c * np.cos(theta), -wn_c * np.sin(theta),
                color="steelblue", lw=0.8, alpha=alpha, zorder=1)
    ax.text(-wn_ref * 0.05, wn_ref + 0.5, f"wn={wn_ref}",
            fontsize=8, color="steelblue", ha="center")

    # ── OL poles (black X) ────────────────────────────────────────────
    pole_label = "OL poles:  s = " + ", ".join(str(v) for v in p["ol_poles"])
    for i, pole in enumerate(p["ol_poles"]):
        ax.plot(pole, 0, "x", color="black", ms=14, mew=2.8, zorder=10,
                label=pole_label if i == 0 else None)

    # ── OL zeros (purple circle) ──────────────────────────────────────
    zero_label = "OL zeros:  s = " + ", ".join(str(v) for v in p["ol_zeros"])
    for i, z in enumerate(p["ol_zeros"]):
        ax.plot(z, 0, "o", color="purple", ms=11, mew=2.2,
                markerfacecolor="white", zorder=10,
                label=zero_label if i == 0 else None)
        # Stagger y-offsets to avoid overlap between two zero annotations
        y_off = 6.0 - i * 3.5
        ax.annotate(f"OL zero\ns = {z:.1f}",
                    xy=(z, 0), xytext=(z - 3.0, y_off),
                    fontsize=8.5, color="purple",
                    arrowprops=dict(arrowstyle="->", color="purple", lw=1.2))

    # ── CL poles at design K (exact roots of char equation) ──────────
    cl_roots  = cl_poles_at(p["D_poly"], p["N_poly"], K_design)
    in_view   = [r for r in cl_roots if YLIM[0] <= r.imag <= YLIM[1]]
    out_view  = [r for r in cl_roots if r not in in_view]

    for r in in_view:
        ax.plot(r.real, r.imag, "x", color="red", ms=16, mew=3.0, zorder=11)

    # Legend entry
    ax.plot([], [], "x", color="red", ms=10, mew=2.5,
            label=f"CL poles  K={K_design:.2f}")

    # Sort in-view by |real| -> dominant first
    in_sorted = sorted(in_view, key=lambda r: abs(r.real))

    if in_sorted:
        dom = in_sorted[0]
        if abs(dom.imag) > 0.1:         # complex dominant pair
            z_cl = -dom.real / abs(dom)
            w_cl = abs(dom)
            ax.annotate(
                f"CL poles\ns = {dom.real:.2f} +/- j{abs(dom.imag):.2f}\n"
                f"z={z_cl:.2f}   wn={w_cl:.1f} rad/s",
                xy=(dom.real, abs(dom.imag)),
                xytext=(dom.real + 3.5, abs(dom.imag) + 2.5),
                fontsize=9, color="red",
                bbox=dict(boxstyle="round,pad=0.5", fc="#fff0f0", ec="red", alpha=0.93),
                arrowprops=dict(arrowstyle="->", color="red", lw=1.3),
            )
        else:                            # real dominant poles (+ possibly in-view complex)
            # Annotate real poles
            seen = set()
            y_base = -6.5
            ann_idx = 0
            for rp in in_sorted:
                if abs(rp.imag) > 0.1:
                    continue   # handle complex poles below
                rv = round(rp.real, 1)
                if rv in seen:
                    continue
                seen.add(rv)
                ax.annotate(f"s = {rv:.1f}",
                            xy=(rp.real, 0),
                            xytext=(rp.real - 0.8, y_base - ann_idx * 2.0),
                            fontsize=8.5, color="red",
                            arrowprops=dict(arrowstyle="->", color="red", lw=1.2))
                ann_idx += 1
            # Annotate complex pole pairs (upper half plane only)
            seen_cx = set()
            for rp in in_sorted:
                if abs(rp.imag) <= 0.1 or rp.imag < 0:
                    continue
                ck = round(rp.real, 1)
                if ck in seen_cx:
                    continue
                seen_cx.add(ck)
                z_cp = -rp.real / abs(rp)
                w_cp = abs(rp)
                ax.annotate(
                    f"CL poles\ns = {rp.real:.2f} +/- j{abs(rp.imag):.2f}\n"
                    f"z={z_cp:.2f}  wn={w_cp:.1f}",
                    xy=(rp.real, abs(rp.imag)),
                    xytext=(rp.real + 3.5, abs(rp.imag) + 2.0),
                    fontsize=9, color="red",
                    bbox=dict(boxstyle="round,pad=0.5", fc="#fff0f0", ec="red", alpha=0.93),
                    arrowprops=dict(arrowstyle="->", color="red", lw=1.3),
                )

    # Note any complex poles that are out of the plot view
    ov_complex = [r for r in out_view if abs(r.imag) > 0.1]
    if ov_complex:
        r0 = ov_complex[0]
        ax.text(0.97, 0.55,
                f"Fast CL poles (out of view)\ns = {r0.real:.1f} +/- j{abs(r0.imag):.0f}",
                transform=ax.transAxes, fontsize=7.5, color="red",
                va="top", ha="right",
                bbox=dict(boxstyle="round,pad=0.3", fc="#fff0f0", ec="red", alpha=0.85))

    # ── Info box ──────────────────────────────────────────────────────
    ax.text(0.03, 0.97,
            f"Design K = {K_design}\n"
            f"z = {p['zeta_des']:.2f}  |  wn = {p['wn_des']:.2f} rad/s\n"
            f"PM = {p['pm']} deg",
            transform=ax.transAxes, fontsize=9.0,
            bbox=dict(boxstyle="round,pad=0.5", fc="white", ec=color, lw=1.5, alpha=0.95),
            va="top", ha="left")

    # ── Axes decoration ───────────────────────────────────────────────
    ax.axhline(0, color="black", lw=0.8)
    ax.axvline(0, color="black", lw=0.8)
    ax.set_title(f"{name} Loop -- Root Locus", fontsize=12, fontweight="bold", pad=8)
    ax.set_xlabel("Real part [rad/s]", fontsize=10)
    if col == 0:
        ax.set_ylabel("Imaginary part [rad/s]", fontsize=10)
    ax.set_xlim(XLIM)
    ax.set_ylim(YLIM)
    ax.grid(True, alpha=0.25)

    handles, labels = ax.get_legend_handles_labels()
    ax.legend(handles, labels, fontsize=8.5, loc="lower right",
              framealpha=0.9, edgecolor=color)

fig.tight_layout(w_pad=3)
OUT.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT, dpi=150, bbox_inches="tight")
print(f"Saved: {OUT}")
OUT2.parent.mkdir(parents=True, exist_ok=True)
fig.savefig(OUT2, dpi=150, bbox_inches="tight")
print(f"Saved: {OUT2}")
