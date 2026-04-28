"""
Root Locus — Inner and Outer loops
x  = OL pole  (locus starts here, K=0)
o  = OL zero  (locus ends here,   K=inf)
green x = CL pole at design K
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
kp_in  = 12.5;  kd_in  = 3.125          # inner PD
kp_out = 0.266; kd_out = 0.596; ki_out = 0.163  # outer PID

# ── Build OL transfer functions ───────────────────────────────────────────────
C_in  = control.tf([kd_in, kp_in], [1])
P_in  = control.tf([1/I], [1, 0, 0])
G_in  = C_in * P_in                      # inner OL

T_in  = control.feedback(G_in, 1)        # inner CL (used as outer plant)

C_out = control.tf([kd_out, kp_out, ki_out], [1, 0])   # PID
P_out = control.tf([g], [1, 0, 0]) * T_in
G_out = C_out * P_out                    # outer OL

# ── Plot ──────────────────────────────────────────────────────────────────────
fig, axes = plt.subplots(1, 2, figsize=(14, 7))
fig.suptitle("Root Locus\n"
             "x = OL pole (K=0 start)    o = OL zero (K=∞ end)    ✦ = CL pole at design K",
             fontsize=12, fontweight='bold')

configs = [
    dict(G=G_in,  title="Inner Loop  (PD)",  xlim=(-30, 5), ylim=(-20, 20)),
    dict(G=G_out, title="Outer Loop  (PID)", xlim=(-30, 5), ylim=(-20, 20)),
]

for ax, cfg in zip(axes, configs):
    G = cfg["G"]

    # draw locus
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        control.root_locus(G, plot=True, ax=ax)

    ax.set_title(cfg["title"], fontsize=12)
    ax.set_xlabel("Real axis  →  (left = stable, right = unstable)")
    ax.set_ylabel("Imaginary axis  →  (away from 0 = more oscillation)")
    ax.set_xlim(cfg["xlim"])
    ax.set_ylim(cfg["ylim"])
    ax.axhline(0, color='k', lw=0.8)
    ax.axvline(0, color='k', lw=1.2, linestyle='--', alpha=0.6, label='stability boundary')
    ax.grid(True, alpha=0.3)

    # CL poles at design K=1 (gain already embedded in G)
    num = np.array(G.num[0][0])
    den = np.array(G.den[0][0])
    n   = max(len(num), len(den))
    num = np.pad(num, (n - len(num), 0))
    den = np.pad(den, (n - len(den), 0))
    cl_poles = np.roots(den + num)

    for p in cl_poles:
        pr, pi = p.real, p.imag
        if not (cfg["xlim"][0] < pr < cfg["xlim"][1] and
                cfg["ylim"][0] < pi < cfg["ylim"][1]):
            ax.text(0.02, 0.05, f"CL pole out of view: {pr:.2f}±{abs(pi):.1f}j",
                    transform=ax.transAxes, fontsize=7, color='green',
                    bbox=dict(boxstyle='round', facecolor='#e6ffe6'))
            continue
        ax.plot(pr, pi, 'g*', markersize=14, zorder=6)
        lbl = f"{pr:.2f}" + (f"\n±{abs(pi):.2f}j" if abs(pi) > 0.01 else "")
        ax.annotate(f"CL pole\n{lbl}",
                    xy=(pr, pi), xytext=(pr + 2, pi + 2),
                    fontsize=8, color='green', fontweight='bold',
                    arrowprops=dict(arrowstyle='->', color='green'),
                    bbox=dict(boxstyle='round', facecolor='#e6ffe6', alpha=0.9))

    ax.plot([], [], 'g*', markersize=10, label='CL pole at design K')
    ax.legend(fontsize=8, loc='upper right')

plt.tight_layout()
out = os.path.join(OUT_DIR, "rl_clean.png")
plt.savefig(out, dpi=150)
print(f"Saved: {out}")
plt.show()
