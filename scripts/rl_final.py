"""
Root Locus — Inner (PD) and Outer (PID)
With damping ratio lines and natural frequency circles,
CL poles marked at design K.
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
kp_out = 0.266; kd_out = 0.596; ki_out = 0.163

# ── Transfer Functions ─────────────────────────────────────────────────────────
G_in  = control.tf([kd_in, kp_in], [1]) * control.tf([1/I], [1, 0, 0])
T_in  = control.feedback(G_in, 1)

G_out = control.tf([kd_out, kp_out, ki_out], [1, 0]) * \
        control.tf([g], [1, 0, 0]) * T_in

# ── Helpers ───────────────────────────────────────────────────────────────────
def cl_poles_at_K1(G):
    """CL poles when design gain K=1 is already embedded in G."""
    num = np.array(G.num[0][0])
    den = np.array(G.den[0][0])
    n   = max(len(num), len(den))
    num = np.pad(num, (n - len(num), 0))
    den = np.pad(den, (n - len(den), 0))
    return np.roots(den + num)

def draw_zeta_lines(ax, zetas, max_r, color='gray'):
    """Draw constant damping-ratio lines from origin into left half-plane."""
    for z in zetas:
        if z >= 1.0:
            # critically damped — just the negative real axis
            ax.axhline(0, color=color, lw=0.8, linestyle='--', alpha=0.4)
            continue
        angle = np.arccos(z)           # angle from negative real axis
        t = np.linspace(0, max_r, 300)
        x = -t * np.cos(angle)
        y =  t * np.sin(angle)
        ax.plot(x,  y, '--', color=color, lw=0.8, alpha=0.5)
        ax.plot(x, -y, '--', color=color, lw=0.8, alpha=0.5)
        # label at end of upper line
        if -x[-1] > 0.5:
            ax.text(x[-1]*0.85, y[-1]*0.85, f'ζ={z}',
                    fontsize=7, color=color, alpha=0.8, ha='center')

def draw_wn_circles(ax, wns, color='#90caf9'):
    """Draw constant natural-frequency arcs (left half-plane only)."""
    theta = np.linspace(np.pi / 2, 3 * np.pi / 2, 300)
    for wn in wns:
        x = wn * np.cos(theta)
        y = wn * np.sin(theta)
        ax.plot(x, y, ':', color=color, lw=0.9, alpha=0.6)
        ax.text(-wn * 0.05, wn * 0.97, f'ωn={wn}',
                fontsize=7, color=color, alpha=0.9, ha='left')

# ── Plot ──────────────────────────────────────────────────────────────────────
fig, axes = plt.subplots(1, 2, figsize=(16, 8))
fig.suptitle("Root Locus — Inner (PD) & Outer (PID)\n"
             "dashed lines = constant ζ    dotted arcs = constant ωn",
             fontsize=13, fontweight='bold')

configs = [
    dict(G=G_in,  ax=axes[0], title="Inner Loop — PD Controller",
         xlim=(-25, 3), ylim=(-15, 15),
         zetas=[0.5, 0.707, 1.0], wns=[5, 10, 15, 20]),
    dict(G=G_out, ax=axes[1], title="Outer Loop — PID Controller",
         xlim=(-25, 3), ylim=(-15, 15),
         zetas=[0.5, 0.707, 1.0], wns=[2, 5, 10, 15]),
]

for cfg in configs:
    ax    = cfg["ax"]
    G     = cfg["G"]
    xlim  = cfg["xlim"]
    ylim  = cfg["ylim"]
    max_r = max(abs(xlim[0]), abs(ylim[1])) * 1.2

    # ── root locus ────────────────────────────────────────────────────────
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        control.root_locus(G, plot=True, ax=ax)

    ax.set_title(cfg["title"], fontsize=11, fontweight='bold')
    ax.set_xlabel("Real part [rad/s]")
    ax.set_ylabel("Imaginary part [rad/s]")
    ax.set_xlim(xlim)
    ax.set_ylim(ylim)
    ax.axhline(0, color='k', lw=0.8)
    ax.axvline(0, color='k', lw=1.0, linestyle='--', alpha=0.4)
    ax.grid(True, alpha=0.25)

    # ── ζ lines and ωn circles ────────────────────────────────────────────
    draw_zeta_lines(ax, cfg["zetas"], max_r)
    draw_wn_circles(ax, cfg["wns"])

    # ── CL poles at design K ──────────────────────────────────────────────
    cl_poles = cl_poles_at_K1(G)
    for p in cl_poles:
        pr, pi = p.real, p.imag
        if not (xlim[0] < pr < xlim[1] and ylim[0] < pi < ylim[1]):
            ax.text(0.02, 0.04, f"CL pole out of view: {pr:.2f}±{abs(pi):.1f}j",
                    transform=ax.transAxes, fontsize=7, color='red',
                    bbox=dict(boxstyle='round', facecolor='#ffe6e6', alpha=0.8))
            continue
        ax.plot(pr, pi, 'rx', markersize=13, markeredgewidth=2.5, zorder=7)
        wn  = np.sqrt(pr**2 + pi**2)
        zeta = abs(pr) / wn if wn > 0.01 else 1.0
        lbl = f"s = {pr:.2f}" + (f" ± {abs(pi):.2f}j" if abs(pi) > 0.01 else "")
        ax.annotate(f"CL pole\n{lbl}\nζ={zeta:.2f}  ωn={wn:.2f}",
                    xy=(pr, pi), xytext=(pr - 1, pi + 3 if pi >= 0 else pi - 4),
                    fontsize=7, color='red', fontweight='bold',
                    arrowprops=dict(arrowstyle='->', color='red'),
                    bbox=dict(boxstyle='round', facecolor='#ffe6e6', alpha=0.9))

    # ── legend ────────────────────────────────────────────────────────────
    ax.plot([], [], 'rx', markersize=10, markeredgewidth=2, label='CL poles (design K)')
    ax.plot([], [], '--', color='gray', lw=1, label='constant ζ')
    ax.plot([], [], ':', color='#90caf9', lw=1, label='constant ωn')
    ax.legend(fontsize=8, loc='lower left')

plt.tight_layout()
out = os.path.join(OUT_DIR, "rl_inner_outer_final.png")
plt.savefig(out, dpi=150)
print(f"Saved: {out}")
plt.show()
