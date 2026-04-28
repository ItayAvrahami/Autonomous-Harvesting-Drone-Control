"""
Outer loop controller design story — 2 steps
  Left:  Plant only  g * T_in(s) / s²
  Right: Plant + PD (APPROACH_FAST)  with zeta lines + CL poles marked
"""
import os, warnings
import numpy as np
import matplotlib.pyplot as plt
import control

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR    = os.path.join(SCRIPT_DIR, "..", "outputs")
os.makedirs(OUT_DIR, exist_ok=True)

# ── Parameters ────────────────────────────────────────────────────────────────
I      = 0.125
g      = 9.81
kp_in  = 12.5;  kd_in  = 3.125
kp_out = 0.886; kd_out = 0.790; ki_out = 0.000   # APPROACH_FAST PD (nominal per docs)

# ── Inner CL (fixed "plant" seen by outer loop) ───────────────────────────────
G_in  = control.tf([kd_in, kp_in], [1]) * control.tf([1/I], [1, 0, 0])
T_in  = control.feedback(G_in, 1)
P_eff = control.tf([g], [1, 0, 0]) * T_in    # g * T_in / s²

# ── Open-loop systems ─────────────────────────────────────────────────────────
G1_plant = P_eff                                                    # plant only
G2_pd    = control.tf([kd_out, kp_out], [1]) * P_eff              # + PD (no integrator)

# ── Helpers ───────────────────────────────────────────────────────────────────
def draw_zeta_lines(ax, zeta_vals, xlim, ylim):
    """Draw dashed zeta (damping ratio) lines from origin into LHP."""
    for z in zeta_vals:
        if z >= 1.0:
            continue
        ratio = np.sqrt(1 - z**2) / z
        x_end = xlim[0]
        y_end = -x_end * ratio
        if y_end > ylim[1]:
            y_end = ylim[1]
            x_end = -y_end / ratio
        ax.plot([0, x_end], [0,  y_end], 'k--', lw=0.9, alpha=0.55)
        ax.plot([0, x_end], [0, -y_end], 'k--', lw=0.9, alpha=0.55)
        ax.text(x_end * 0.55, y_end * 0.55 + 0.25,
                f'ζ={z}', fontsize=8, alpha=0.7, ha='center')


def mark_cl_poles(ax, G, xlim, ylim):
    """Mark CL poles at K=1 (design gain embedded in G) with red x.
    Conjugate pairs get mirrored offsets; real poles offset right.
    """
    num = np.array(G.num[0][0])
    den = np.array(G.den[0][0])
    n   = max(len(num), len(den))
    num = np.pad(num, (n - len(num), 0))
    den = np.pad(den, (n - len(den), 0))
    cl_poles = np.roots(den + num)

    xspan = xlim[1] - xlim[0]
    yspan = ylim[1] - ylim[0]

    for p in cl_poles:
        pr, pi = p.real, p.imag
        if not (xlim[0] < pr < xlim[1] and ylim[0] < pi < ylim[1]):
            continue
        ax.plot(pr, pi, 'rx', markersize=13, markeredgewidth=2.5, zorder=6)
        wn   = abs(p)
        zeta = -pr / wn if wn > 1e-6 else 0
        lbl  = f"{pr:.2f}" + (f"+{abs(pi):.2f}j" if pi > 0.05
                               else (f"−{abs(pi):.2f}j" if pi < -0.05 else ""))
        lbl += f"\nζ={zeta:.2f}, ωn={wn:.2f}"
        # stagger: conjugate pair upper → offset up-right, lower → down-right
        ox = xspan * 0.10
        oy = yspan * 0.08 * (1 if pi >= 0 else -1)
        ax.annotate(lbl,
                    xy=(pr, pi), xytext=(pr + ox, pi + oy),
                    fontsize=7, color='red', fontweight='bold',
                    arrowprops=dict(arrowstyle='->', color='red', lw=1.2),
                    bbox=dict(boxstyle='round,pad=0.3', facecolor='#ffe6e6', alpha=0.9))

# ── Figure ────────────────────────────────────────────────────────────────────
fig, axes = plt.subplots(1, 2, figsize=(14, 6))
fig.suptitle("Outer Loop — PD Controller Design Story (Root Locus, APPROACH_FAST nominal)",
             fontsize=13, fontweight='bold')

ZETA_VALS = [0.5, 0.7, 0.8]

steps = [
    dict(G=G1_plant, ax=axes[0],
         title="Step 1 — Outer plant:  P_eff(s) = g · T_in(s) / s²\n"
               "OL poles: {0, 0, −5, −20}  |  OL zero: {−4}  →  inner CL adds {−5,−20,−4}",
         xlim=(-25, 5), ylim=(-15, 15),
         show_zeta=False, show_design=False,
         infobox=(
             "Plant = g · T_in(s) / s²\n"
             "T_in(s): inner CL closes attitude loop\n"
             "  → inherits poles {−5, −20} and zero {−4}\n"
             "  → outer sees 4-pole plant (not 2)\n\n"
             "cf. Inner loop OL: 2 poles {0,0}, 1 zero {−4}"
         )),
    dict(G=G2_pd, ax=axes[1],
         title="Step 2 — Plant + PD  (APPROACH_FAST: kp=0.886, kd=0.790)\n"
               "PD zero at s=−1.12 → 2 zeros total → dominant poles real (ζ=1, overdamped)",
         xlim=(-25, 5), ylim=(-15, 15),
         show_zeta=True, show_design=True,
         infobox=(
             "PD adds zero at s = −kp/kd = −1.12\n"
             "Now: 4 poles, 2 zeros → 2 asymptotes\n\n"
             "CL poles at K=1:\n"
             "  Dominant: −1.37, −3.25  (ζ=1.0)\n"
             "  Fast pair: −10.2 ± j9.6  (ζ=0.73)\n\n"
             "PM = 64°,  OS ≈ 0%,  Ts ≈ 3.5 s"
         )),
]

for s in steps:
    ax = s["ax"]
    G  = s["G"]

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        control.root_locus(G, plot=True, ax=ax)
    # suppress sys[n] labels so they don't appear in our legend
    for line in ax.get_lines():
        if line.get_label().startswith('sys'):
            line.set_label('_nolegend_')
    if ax.get_legend():
        ax.get_legend().remove()

    ax.set_title(s["title"], fontsize=10)
    ax.set_xlabel("Real axis")
    ax.set_ylabel("Imaginary axis")
    ax.set_xlim(s["xlim"])
    ax.set_ylim(s["ylim"])
    ax.axhline(0, color='k', lw=0.6)
    ax.axvline(0, color='k', lw=1.2, linestyle='--', alpha=0.5)
    ax.grid(True, alpha=0.3)
    ax.axvspan(0, s["xlim"][1], alpha=0.07, color='red')
    ax.text(s["xlim"][1] * 0.45, s["ylim"][1] * 0.88, "unstable",
            fontsize=8, color='red', alpha=0.6, ha='center')

    if s["show_zeta"]:
        draw_zeta_lines(ax, ZETA_VALS, s["xlim"], s["ylim"])

    if s["show_design"]:
        mark_cl_poles(ax, G, s["xlim"], s["ylim"])
        ax.plot([], [], 'rx', markersize=10, markeredgewidth=2, label='CL poles at design K')
        ax.plot([], [], 'bx', markersize=8, label='OL poles')
        ax.plot([], [], 'bo', markersize=8, fillstyle='none', label='OL zeros')
        ax.legend(fontsize=8, loc='upper right')

    # Info box (always shown)
    ax.text(0.03, 0.97, s["infobox"],
            transform=ax.transAxes, fontsize=8.0,
            va='top', ha='left',
            bbox=dict(boxstyle='round,pad=0.5', facecolor='lightyellow',
                      edgecolor='gray', alpha=0.92))

plt.tight_layout()
out = os.path.join(OUT_DIR, "rl_outer_story.png")
plt.savefig(out, dpi=150, bbox_inches='tight')
print(f"Saved: {out}")
plt.show()
