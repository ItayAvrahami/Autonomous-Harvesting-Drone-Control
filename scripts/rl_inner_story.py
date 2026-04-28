"""
Inner loop controller design story — 2 steps
  Left:  Plant only  8/s²
  Right: Plant + PD  25(s+4)/s²   with zeta lines + CL poles marked
"""
import os, warnings
import numpy as np
import matplotlib.pyplot as plt
import control

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR    = os.path.join(SCRIPT_DIR, "..", "outputs")
os.makedirs(OUT_DIR, exist_ok=True)

# ── Parameters ────────────────────────────────────────────────────────────────
I     = 0.125
kp_in = 12.5
kd_in = 3.125

# ── Open-loop systems ─────────────────────────────────────────────────────────
P_in = control.tf([1/I], [1, 0, 0])                        # plant only: 8/s²
G_pd = control.tf([kd_in, kp_in], [1]) * P_in              # + PD: 25(s+4)/s²

# ── Helpers ───────────────────────────────────────────────────────────────────
def draw_zeta_lines(ax, zeta_vals, xlim, ylim):
    """Draw dashed zeta (damping ratio) lines from origin into LHP."""
    for z in zeta_vals:
        if z >= 1.0:
            continue
        ratio = np.sqrt(1 - z**2) / z          # |imag| / |real|
        x_end = xlim[0]
        y_end = -x_end * ratio                  # x_end < 0, so y_end > 0
        if y_end > ylim[1]:
            y_end = ylim[1]
            x_end = -y_end / ratio
        ax.plot([0, x_end], [0,  y_end], 'k--', lw=0.9, alpha=0.55)
        ax.plot([0, x_end], [0, -y_end], 'k--', lw=0.9, alpha=0.55)
        ax.text(x_end * 0.55, y_end * 0.55 + 0.3,
                f'ζ={z}', fontsize=8, alpha=0.7, ha='center')


def mark_cl_poles(ax, G, xlim, ylim):
    """Mark CL poles at K=1 (design gain embedded in G) with red x."""
    num = np.array(G.num[0][0])
    den = np.array(G.den[0][0])
    n   = max(len(num), len(den))
    num = np.pad(num, (n - len(num), 0))
    den = np.pad(den, (n - len(den), 0))
    cl_poles = np.roots(den + num)

    for p in cl_poles:
        pr, pi = p.real, p.imag
        if not (xlim[0] < pr < xlim[1] and ylim[0] < pi < ylim[1]):
            continue
        ax.plot(pr, pi, 'rx', markersize=13, markeredgewidth=2.5, zorder=6)
        wn   = abs(p)
        zeta = -pr / wn if wn > 1e-6 else 0
        lbl  = f"{pr:.1f}" + (f"±{abs(pi):.1f}j" if abs(pi) > 0.05 else "")
        lbl += f"\nζ={zeta:.2f}, ωn={wn:.1f}"
        ax.annotate(lbl,
                    xy=(pr, pi), xytext=(pr + 2.5, pi + 1.0),
                    fontsize=7.5, color='red', fontweight='bold',
                    arrowprops=dict(arrowstyle='->', color='red', lw=1.2),
                    bbox=dict(boxstyle='round,pad=0.3', facecolor='#ffe6e6', alpha=0.9))

# ── Figure ────────────────────────────────────────────────────────────────────
fig, axes = plt.subplots(1, 2, figsize=(14, 6))
fig.suptitle("Inner Loop — PD Controller Design Story (Root Locus)",
             fontsize=13, fontweight='bold')

ZETA_VALS = [0.5, 0.7, 0.8]

steps = [
    dict(G=P_in, ax=axes[0],
         title="Step 1 — Plant only:  8 / s²\n"
               "Double integrator → locus goes ↑↓ (always unstable for any K)",
         xlim=(-30, 5), ylim=(-20, 20),
         show_zeta=False, show_design=False),
    dict(G=G_pd, ax=axes[1],
         title="Step 2 — Plant + PD:  25(s + 4) / s²\n"
               "PD zero at s = −4 bends locus into LHP → stable closed-loop",
         xlim=(-30, 5), ylim=(-20, 20),
         show_zeta=True, show_design=True),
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

plt.tight_layout()
out = os.path.join(OUT_DIR, "rl_inner_story.png")
plt.savefig(out, dpi=150, bbox_inches='tight')
print(f"Saved: {out}")
plt.show()
