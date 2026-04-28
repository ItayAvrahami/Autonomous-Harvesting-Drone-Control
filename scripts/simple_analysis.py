"""
Simple analysis: Transfer Functions, Root Locus, and Bode plots
for the TEVEL drone cascade control system.

Interesting points marked:
  Root Locus : ★ = CL poles at design K,  △ = breakaway points
  Bode       : gain crossover (phase margin), phase crossover (gain margin)
"""

import os
import warnings
import numpy as np
import matplotlib.pyplot as plt
import control

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT_DIR    = os.path.join(SCRIPT_DIR, "..", "outputs")
os.makedirs(OUT_DIR, exist_ok=True)

# ─── Parameters ───────────────────────────────────────────────────────────────
I      = 0.125   # moment of inertia [kg·m²]
g      = 9.81    # gravity [m/s²]

# Inner loop (PD)
kp_in  = 12.5
kd_in  = 3.125

# Outer loop (PID) — using HOLD_NEAR_FRUIT tuned state from tevel_full_analysis
kp_out = 0.266
kd_out = 0.596
ki_out = 0.163

# ─── Transfer Functions ───────────────────────────────────────────────────────
C_in  = control.tf([kd_in,  kp_in],  [1])      # kd*s + kp
P_in  = control.tf([1/I],            [1, 0, 0]) # (1/I)/s²
G_in  = C_in * P_in                             # inner OL
T_in  = control.feedback(G_in, 1)              # inner CL

C_out = control.tf([kd_out, kp_out, ki_out], [1, 0])  # PID: (kd*s²+kp*s+ki)/s
P_out = control.tf([g], [1, 0, 0]) * T_in      # g/s² × T_in
G_out = C_out * P_out                           # outer OL
T_out = control.feedback(G_out, 1)             # outer CL

print("=== INNER OL ==="); print(G_in)
print("=== INNER CL ==="); print(T_in)
print("=== OUTER OL ==="); print(G_out)
print("=== OUTER CL ==="); print(T_out)

# ─── Helper: CL poles at K=1 (design K already embedded in G) ────────────────
def cl_poles_design(G):
    num = np.array(G.num[0][0])
    den = np.array(G.den[0][0])
    # pad shorter poly with leading zeros so lengths match
    n = max(len(num), len(den))
    num = np.pad(num, (n - len(num), 0))
    den = np.pad(den, (n - len(den), 0))
    return np.roots(den + num)   # char eq: D(s) + K*N(s) = 0 at K=1

# ─── Helper: real-axis breakaway points ──────────────────────────────────────
def breakaway_points(G):
    num = np.array(G.num[0][0])
    den = np.array(G.den[0][0])
    # solve N'D - ND' = 0
    poly = np.polysub(np.polymul(np.polyder(num), den),
                      np.polymul(num, np.polyder(den)))
    if len(poly) == 0:
        return []
    roots = np.roots(poly)
    real_r = roots[np.abs(roots.imag) < 1e-4].real
    # keep only where K > 0
    valid = []
    for r in real_r:
        n_val = np.polyval(num, r)
        d_val = np.polyval(den, r)
        if abs(n_val) > 1e-10:
            K_val = -d_val / n_val
            if K_val > 1e-6:
                valid.append((r, K_val))
    return valid

# ─── ROOT LOCUS ───────────────────────────────────────────────────────────────
fig_rl, axes_rl = plt.subplots(1, 2, figsize=(14, 7))
fig_rl.suptitle("Root Locus — Open Loop TF, gain K varies 0→∞", fontsize=13, fontweight='bold')

configs = [
    dict(G=G_in,  label="Inner Loop",  xlim=(-30, 5),  ylim=(-20, 20)),
    dict(G=G_out, label="Outer Loop",  xlim=(-30, 5),  ylim=(-20, 20)),
]

for ax, cfg in zip(axes_rl, configs):
    G     = cfg["G"]
    label = cfg["label"]

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        control.root_locus(G, plot=True, ax=ax)

    ax.set_title(f"Root Locus — {label}", fontsize=11)
    ax.set_xlabel("Real axis")
    ax.set_ylabel("Imaginary axis")
    ax.set_xlim(cfg["xlim"])
    ax.set_ylim(cfg["ylim"])
    ax.axhline(0, color='k', lw=0.5)
    ax.axvline(0, color='k', lw=0.5)
    ax.grid(True, alpha=0.4)

    # ── o  breakaway points ───────────────────────────────────────────────
    for r, K_val in breakaway_points(G):
        if cfg["xlim"][0] < r < cfg["xlim"][1]:
            ax.plot(r, 0, 'ro', markersize=9, zorder=6)
            ax.annotate(f"breakaway\ns={r:.2f}  K={K_val:.2f}",
                        xy=(r, 0), xytext=(r + 1.5, -4),
                        fontsize=7, color='red',
                        arrowprops=dict(arrowstyle='->', color='red'))

    # ── legend ────────────────────────────────────────────────────────────
    ax.plot([], [], 'ro', markersize=8, label='Breakaway point')
    ax.legend(fontsize=7, loc='upper right')

plt.tight_layout()
plt.savefig(os.path.join(OUT_DIR, "rl_annotated.png"), dpi=150)
print("\nSaved: outputs/rl_annotated.png")
plt.show(block=False)

# ─── BODE ─────────────────────────────────────────────────────────────────────
fig_bode, axes_bode = plt.subplots(2, 2, figsize=(14, 10))
fig_bode.suptitle("Bode Plots (Open Loop) — stability margins marked", fontsize=13, fontweight='bold')

omega = np.logspace(-1, 3, 8000)

for col, (G, label) in enumerate(zip([G_in, G_out], ["Inner", "Outer"])):
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        mag, phase, w = control.bode(G, omega, plot=False)

    mag_db    = 20 * np.log10(np.maximum(mag, 1e-12))
    phase_deg = np.degrees(phase)

    ax_m = axes_bode[0, col]
    ax_p = axes_bode[1, col]

    ax_m.semilogx(w, mag_db, 'b', lw=1.5)
    ax_m.axhline(0, color='k', lw=0.8, linestyle='--', label='0 dB')
    ax_m.set_title(f"{label} — Magnitude", fontsize=11)
    ax_m.set_ylabel("Magnitude [dB]")
    ax_m.grid(True, which='both', alpha=0.4)

    ax_p.semilogx(w, phase_deg, 'b', lw=1.5)
    ax_p.axhline(-180, color='k', lw=0.8, linestyle='--', label='−180°')
    ax_p.set_title(f"{label} — Phase", fontsize=11)
    ax_p.set_ylabel("Phase [deg]")
    ax_p.set_xlabel("Frequency [rad/s]")
    ax_p.grid(True, which='both', alpha=0.4)

    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            gm, pm, wpc, wgc = control.margin(G)

        # ── gain crossover → phase margin ─────────────────────────────────
        if wgc is not None and np.isfinite(wgc) and wgc > 0:
            ax_m.axvline(wgc, color='red', lw=1.2, linestyle='--', alpha=0.8)
            ax_p.axvline(wgc, color='red', lw=1.2, linestyle='--', alpha=0.8)
            ph_at_gc = np.interp(wgc, w, phase_deg)
            ax_p.annotate(f"PM = {pm:.1f}°",
                          xy=(wgc, ph_at_gc), xytext=(wgc * 1.5, ph_at_gc + 20),
                          fontsize=8, color='red',
                          arrowprops=dict(arrowstyle='->', color='red'),
                          bbox=dict(boxstyle='round', facecolor='#ffe6e6', alpha=0.9))
            ax_m.annotate(f"ωgc = {wgc:.2f} rad/s",
                          xy=(wgc, 0), xytext=(wgc * 1.5, 10),
                          fontsize=8, color='red',
                          arrowprops=dict(arrowstyle='->', color='red'),
                          bbox=dict(boxstyle='round', facecolor='#ffe6e6', alpha=0.9))

        # ── phase crossover → gain margin ─────────────────────────────────
        if wpc is not None and np.isfinite(wpc) and wpc > 0:
            gm_db = 20 * np.log10(gm) if (gm is not None and np.isfinite(gm) and gm > 0) else None
            ax_m.axvline(wpc, color='orange', lw=1.2, linestyle=':', alpha=0.8)
            ax_p.axvline(wpc, color='orange', lw=1.2, linestyle=':', alpha=0.8)
            mag_at_pc = np.interp(wpc, w, mag_db)
            if gm_db is not None:
                ax_m.annotate(f"GM = {gm_db:.1f} dB\nωpc = {wpc:.2f} rad/s",
                              xy=(wpc, mag_at_pc), xytext=(wpc * 1.5, mag_at_pc - 15),
                              fontsize=8, color='darkorange',
                              arrowprops=dict(arrowstyle='->', color='darkorange'),
                              bbox=dict(boxstyle='round', facecolor='#fff3cd', alpha=0.9))
    except Exception as e:
        print(f"  Margin error ({label}): {e}")

plt.tight_layout()
plt.savefig(os.path.join(OUT_DIR, "bode_annotated.png"), dpi=150)
print("Saved: outputs/bode_annotated.png")
plt.show(block=False)

# ─── CL Pole-Zero Map ─────────────────────────────────────────────────────────
# ─── CL Root Locus ────────────────────────────────────────────────────────────
fig_pz, axes_pz = plt.subplots(1, 2, figsize=(14, 7))
fig_pz.suptitle("Closed-Loop Root Locus  (1 + K·T(s) = 0,  K varies 0→∞)",
                 fontsize=13, fontweight='bold')

cl_configs = [
    dict(T=T_in,  label="Inner CL", xlim=(-35, 5),  ylim=(-20, 20)),
    dict(T=T_out, label="Outer CL", xlim=(-35, 5),  ylim=(-20, 20)),
]

for ax, cfg in zip(axes_pz, cl_configs):
    T     = cfg["T"]
    label = cfg["label"]

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        control.root_locus(T, plot=True, ax=ax)

    # mark CL poles at K=1 (the actual operating point)
    num = np.pad(np.array(T.num[0][0]),
                 (max(len(T.den[0][0]), len(T.num[0][0])) - len(T.num[0][0]), 0))
    den = np.pad(np.array(T.den[0][0]),
                 (max(len(T.den[0][0]), len(T.num[0][0])) - len(T.den[0][0]), 0))
    design_poles = np.roots(den + num)
    for p in design_poles:
        pr, pi = p.real, p.imag
        if (cfg["xlim"][0] < pr < cfg["xlim"][1] and
                cfg["ylim"][0] < pi < cfg["ylim"][1]):
            ax.plot(pr, pi, 'gx', markersize=12, markeredgewidth=2.5, zorder=6)
            ax.annotate(f"{pr:.2f}" + (f"±{abs(pi):.2f}j" if abs(pi) > 0.01 else ""),
                        xy=(pr, pi), xytext=(pr + 1, pi + 1.5),
                        fontsize=7, color='green',
                        arrowprops=dict(arrowstyle='->', color='green'))

    ax.set_title(f"CL Root Locus — {label}", fontsize=11)
    ax.set_xlabel("Real axis")
    ax.set_ylabel("Imaginary axis")
    ax.set_xlim(cfg["xlim"])
    ax.set_ylim(cfg["ylim"])
    ax.axhline(0, color='k', lw=0.5)
    ax.axvline(0, color='k', lw=0.5, linestyle='--', alpha=0.5)
    ax.grid(True, alpha=0.4)
    ax.plot([], [], 'gx', markersize=10, markeredgewidth=2, label='poles at K=1')
    ax.legend(fontsize=7, loc='upper right')

plt.tight_layout()
plt.savefig(os.path.join(OUT_DIR, "cl_pzmap.png"), dpi=150)
print("Saved: outputs/cl_pzmap.png")

plt.show()  # keeps all windows open
