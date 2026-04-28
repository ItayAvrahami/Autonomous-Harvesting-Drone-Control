"""
Inner loop controller design story — 4 steps on root locus
  Plot 1: Plant only         (1/I) / s²
  Plot 2: Plant + P only     kp * (1/I) / s²
  Plot 3: Plant + full PD    (kd*s + kp) * (1/I) / s²
  Plot 4: Zoom on design point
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

# ── Plant ─────────────────────────────────────────────────────────────────────
P_in = control.tf([1/I], [1, 0, 0])    # (1/I) / s²

# ── 4 OL versions ─────────────────────────────────────────────────────────────
G1 = P_in                                             # plant only
G2 = control.tf([kp_in], [1]) * P_in                 # P only  (just scales)
G3 = control.tf([kd_in, kp_in], [1]) * P_in          # full PD (adds zero)
G4 = G3                                               # zoomed

# ── Plot ──────────────────────────────────────────────────────────────────────
fig, axes = plt.subplots(2, 2, figsize=(14, 11))
fig.suptitle("Inner Loop — Controller Design Story (Root Locus)",
             fontsize=13, fontweight='bold')

steps = [
    dict(G=G1, ax=axes[0,0],
         title="Step 1 — Plant only\n(1/I) / s²   →  2 poles at origin",
         xlim=(-30, 5), ylim=(-20, 20), show_design=False),
    dict(G=G2, ax=axes[0,1],
         title="Step 2 — Plant + P only\nkp * plant   →  same shape, just scaled K",
         xlim=(-30, 5), ylim=(-20, 20), show_design=False),
    dict(G=G3, ax=axes[1,0],
         title="Step 3 — Plant + PD\nadds zero at s = −kp/kd = −4  →  pulls locus left",
         xlim=(-30, 5), ylim=(-20, 20), show_design=True),
    dict(G=G4, ax=axes[1,1],
         title="Step 4 — Zoom: design point\nCL poles at chosen K",
         xlim=(-25, 2),  ylim=(-5, 5),  show_design=True),
]

for s in steps:
    ax = s["ax"]
    G  = s["G"]

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        control.root_locus(G, plot=True, ax=ax)

    ax.set_title(s["title"], fontsize=10)
    ax.set_xlabel("Real")
    ax.set_ylabel("Imaginary")
    ax.set_xlim(s["xlim"])
    ax.set_ylim(s["ylim"])
    ax.axhline(0, color='k', lw=0.6)
    ax.axvline(0, color='k', lw=1.2, linestyle='--', alpha=0.5)
    ax.grid(True, alpha=0.3)

    # shade unstable region
    ax.axvspan(0, s["xlim"][1], alpha=0.07, color='red')
    ax.text(s["xlim"][1] * 0.5, s["ylim"][1] * 0.85, "unstable",
            fontsize=8, color='red', alpha=0.6, ha='center')

    if s["show_design"]:
        # CL poles at K=1 (design gain embedded in G)
        num = np.array(G.num[0][0])
        den = np.array(G.den[0][0])
        n   = max(len(num), len(den))
        num = np.pad(num, (n - len(num), 0))
        den = np.pad(den, (n - len(den), 0))
        cl_poles = np.roots(den + num)

        for p in cl_poles:
            pr, pi = p.real, p.imag
            if not (s["xlim"][0] < pr < s["xlim"][1] and
                    s["ylim"][0] < pi < s["ylim"][1]):
                continue
            ax.plot(pr, pi, 'g*', markersize=13, zorder=6)
            offset_x = 0.5 if s["xlim"][1] < 3 else 2
            lbl = f"{pr:.2f}" + (f"±{abs(pi):.2f}j" if abs(pi) > 0.01 else "")
            ax.annotate(f"CL pole\n{lbl}",
                        xy=(pr, pi), xytext=(pr + offset_x, pi + 0.5),
                        fontsize=7, color='green', fontweight='bold',
                        arrowprops=dict(arrowstyle='->', color='green'),
                        bbox=dict(boxstyle='round', facecolor='#e6ffe6', alpha=0.9))

        ax.plot([], [], 'g*', markersize=10, label='CL poles (design K)')
        ax.legend(fontsize=7, loc='upper right')

plt.tight_layout()
out = os.path.join(OUT_DIR, "rl_inner_design.png")
plt.savefig(out, dpi=150)
print(f"Saved: {out}")
plt.show()
