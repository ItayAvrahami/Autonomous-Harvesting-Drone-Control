"""
Outer loop controller design story — 4 steps on root locus
  Plot 1: Plant only
  Plot 2: Plant + integrator
  Plot 3: Plant + full PID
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
I      = 0.125
g      = 9.81
kp_in  = 12.5;  kd_in  = 3.125
kp_out = 0.266; kd_out = 0.596; ki_out = 0.163

# ── Inner CL (fixed plant for outer loop) ─────────────────────────────────────
G_in = control.tf([kd_in, kp_in], [1]) * control.tf([1/I], [1, 0, 0])
T_in = control.feedback(G_in, 1)
P_eff = control.tf([g], [1, 0, 0]) * T_in    # g * T_in / s²

# ── 4 OL versions ─────────────────────────────────────────────────────────────
G1 = P_eff                                                    # plant only
G2 = control.tf([1], [1, 0]) * P_eff                         # + integrator
G3 = control.tf([kd_out, kp_out, ki_out], [1, 0]) * P_eff    # + full PID
G4 = G3                                                       # zoomed

# ── Plot ──────────────────────────────────────────────────────────────────────
fig, axes = plt.subplots(2, 2, figsize=(14, 11))
fig.suptitle("Outer Loop — Controller Design Story (Root Locus)",
             fontsize=13, fontweight='bold')

steps = [
    dict(G=G1, ax=axes[0,0],
         title="Step 1 — Plant only\ng * T_in(s) / s²",
         xlim=(-25, 5), ylim=(-20, 20), show_design=False),
    dict(G=G2, ax=axes[0,1],
         title="Step 2 — Plant + Integrator (I term)\nadds 1 pole at s=0",
         xlim=(-25, 5), ylim=(-20, 20), show_design=False),
    dict(G=G3, ax=axes[1,0],
         title="Step 3 — Plant + full PID\n2 zeros pull locus to the left",
         xlim=(-25, 5), ylim=(-20, 20), show_design=True),
    dict(G=G4, ax=axes[1,1],
         title="Step 4 — Zoom: design point\nCL poles at chosen K",
         xlim=(-5, 1),  ylim=(-3, 3),   show_design=True),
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
    ax.axvspan(0, s["xlim"][1], alpha=0.07, color='red')
    ax.text(s["xlim"][1]*0.5, s["ylim"][1]*0.85, "unstable",
            fontsize=8, color='red', alpha=0.6, ha='center')

    if s["show_design"]:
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
            offset_x = 0.4 if s["xlim"][1] < 2 else 2
            lbl = f"{pr:.2f}" + (f"±{abs(pi):.2f}j" if abs(pi) > 0.01 else "")
            ax.annotate(f"CL\n{lbl}",
                        xy=(pr, pi), xytext=(pr + offset_x, pi + 0.5),
                        fontsize=7, color='green', fontweight='bold',
                        arrowprops=dict(arrowstyle='->', color='green'),
                        bbox=dict(boxstyle='round', facecolor='#e6ffe6', alpha=0.9))

        ax.plot([], [], 'g*', markersize=10, label='CL poles (design K)')
        ax.legend(fontsize=7, loc='upper right')

plt.tight_layout()
out = os.path.join(OUT_DIR, "rl_outer_design.png")
plt.savefig(out, dpi=150)
print(f"Saved: {out}")
plt.show()
