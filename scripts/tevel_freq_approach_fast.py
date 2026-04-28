"""
tevel_freq_approach_fast.py
============================
Same 3-figure frequency analysis as tevel_frequency_analysis.py
but using APPROACH_FAST outer-loop gains (kp_x=0.886, kd_x=0.790).

Compares APPROACH_FAST vs HOLD side-by-side so you can see the risk difference.
"""

import numpy as np
import matplotlib.pyplot as plt
import control

# ── Physical constants ──────────────────────────────────────────────────────
I = 0.125   # moment of inertia [kg.m^2]
m = 2.0     # mass [kg]
g = 9.81    # gravity [m/s^2]

# ── Inner loop (identical for ALL states) ───────────────────────────────────
kp_theta = 12.5
kd_theta = 3.125

# ── Outer loop gains per state ──────────────────────────────────────────────
GAINS = {
    "APPROACH_FAST": {"kp_x": 0.886, "kd_x": 0.790},
    "HOLD_NEAR_FRUIT": {"kp_x": 0.25,  "kd_x": 0.70},
}

omega = np.logspace(-2, 3, 5000)

# ── Transfer functions ──────────────────────────────────────────────────────
P_inner = control.tf([1], [I, 0, 0])
C_inner = control.tf([kd_theta, kp_theta], [1])
L_inner = C_inner * P_inner
T_inner = control.feedback(L_inner)

P_pos = control.tf([g], [1, 0, 0])
P_eff = P_pos * T_inner   # effective outer plant (same for all states)

# ── Helpers ─────────────────────────────────────────────────────────────────
def make_outer(kp_x, kd_x):
    C_outer = control.tf([kd_x, kp_x], [1])
    L_outer = C_outer * P_eff
    T_outer = control.feedback(L_outer)
    S_outer = control.feedback(control.tf([1], [1]), L_outer)
    return L_outer, T_outer, S_outer

def bode_arrays(sys):
    mag, phase, _ = control.bode(sys, omega, plot=False)
    return 20 * np.log10(np.maximum(mag, 1e-12)), np.degrees(phase)

def get_margins(sys):
    gm, pm, wpc, wgc = control.margin(sys)
    gm_dB = np.inf if (gm is None or not np.isfinite(gm) or gm <= 0) else 20 * np.log10(gm)
    return float(pm), float(wgc), gm_dB

# ── Build both outer loops ───────────────────────────────────────────────────
L_fast, T_fast, S_fast = make_outer(**GAINS["APPROACH_FAST"])
L_hold, T_hold, S_hold = make_outer(**GAINS["HOLD_NEAR_FRUIT"])

pm_fast, wc_fast, gm_fast = get_margins(L_fast)
pm_hold, wc_hold, gm_hold = get_margins(L_hold)

print("\n=== APPROACH_FAST  vs  HOLD_NEAR_FRUIT ===")
print(f"  APPROACH_FAST : PM={pm_fast:.1f}deg  wc={wc_fast:.2f} rad/s  GM={'inf' if not np.isfinite(gm_fast) else f'{gm_fast:.1f} dB'}")
print(f"  HOLD_NEAR_FRUIT: PM={pm_hold:.1f}deg  wc={wc_hold:.2f} rad/s  GM={'inf' if not np.isfinite(gm_hold) else f'{gm_hold:.1f} dB'}")

# ============================================================
# FIGURE 1 — Open-Loop Bode: APPROACH_FAST vs HOLD
# ============================================================
fig1, axes = plt.subplots(2, 1, figsize=(12, 8))
fig1.suptitle("Open-Loop Bode — APPROACH_FAST vs HOLD_NEAR_FRUIT\n(Outer Position Loop)", fontsize=13, fontweight='bold')

colors = {"APPROACH_FAST": "#E53935", "HOLD_NEAR_FRUIT": "#4CAF50"}

for name, L, pm, wc in [
    ("APPROACH_FAST",  L_fast, pm_fast, wc_fast),
    ("HOLD_NEAR_FRUIT", L_hold, pm_hold, wc_hold),
]:
    mag_dB, phase_deg = bode_arrays(L)
    c = colors[name]
    kp = GAINS[name]["kp_x"]
    kd = GAINS[name]["kd_x"]

    # Magnitude
    axes[0].semilogx(omega, mag_dB, color=c, linewidth=2.2,
                     label=f"{name}  (kp={kp}, kd={kd})")
    if np.isfinite(wc) and wc > 0:
        axes[0].plot(wc, 0, 'o', color=c, markersize=8)
        axes[0].axvline(wc, color=c, linewidth=0.8, linestyle=':', alpha=0.6)

    # Phase
    axes[1].semilogx(omega, phase_deg, color=c, linewidth=2.2,
                     label=f"{name}  PM={pm:.1f} deg  wc={wc:.2f} rad/s")
    if np.isfinite(wc) and wc > 0:
        idx = np.argmin(np.abs(omega - wc))
        ph_wc = phase_deg[idx]
        axes[1].plot(wc, ph_wc, 'o', color=c, markersize=8)
        axes[1].annotate(f"PM={pm:.1f}°",
                         xy=(wc, ph_wc), xytext=(wc * 2.5, ph_wc + 20),
                         fontsize=9, color=c,
                         arrowprops=dict(arrowstyle='->', color=c, lw=1.2))
        axes[1].annotate('', xy=(wc, -180), xytext=(wc, ph_wc),
                         arrowprops=dict(arrowstyle='<->', color=c, lw=1.5))

axes[0].axhline(0, color='gray', linewidth=0.8, linestyle='--')
axes[0].set_ylabel('Magnitude [dB]')
axes[0].set_title('Magnitude')
axes[0].legend(fontsize=9)
axes[0].grid(True, which='both', alpha=0.3)
axes[0].set_xlim([omega[0], omega[-1]])

axes[1].axhline(-180, color='gray', linewidth=0.8, linestyle='--', label='-180 deg')
axes[1].set_xlabel('Frequency [rad/s]')
axes[1].set_ylabel('Phase [deg]')
axes[1].set_title('Phase  (GM=inf for both — PD zero prevents -180 deg crossing)')
axes[1].legend(fontsize=9)
axes[1].grid(True, which='both', alpha=0.3)
axes[1].set_xlim([omega[0], omega[-1]])

plt.tight_layout()

# ============================================================
# FIGURE 2 — Sensitivity S(jw): APPROACH_FAST vs HOLD
# ============================================================
fig2, ax2 = plt.subplots(figsize=(12, 5))
fig2.suptitle("Sensitivity Function |S(jw)| — APPROACH_FAST vs HOLD_NEAR_FRUIT",
              fontsize=13, fontweight='bold')

for name, S in [("APPROACH_FAST", S_fast), ("HOLD_NEAR_FRUIT", S_hold)]:
    mag_dB, _ = bode_arrays(S)
    mag_lin = 10 ** (mag_dB / 20)
    idx_peak = np.argmax(mag_lin)
    Ms = mag_lin[idx_peak]
    w_Ms = omega[idx_peak]
    Ms_dB = 20 * np.log10(Ms)
    pm_lb = np.degrees(np.arcsin(min(1.0 / Ms, 1.0))) if Ms >= 1.0 else 90.0

    c = colors[name]
    ax2.semilogx(omega, mag_dB, color=c, linewidth=2.2,
                 label=f"{name}  Ms={Ms:.3f} ({Ms_dB:.1f} dB)  PM>={pm_lb:.1f} deg")
    ax2.plot(w_Ms, Ms_dB, '*', color=c, markersize=14)
    ax2.text(w_Ms * 1.3, Ms_dB + 0.3, f"Ms={Ms:.3f}", fontsize=9, color=c)

ax2.axhline(0, color='gray', linewidth=0.8, linestyle='--', label='0 dB')
ax2.axhline(6, color='red',  linewidth=1.0, linestyle=':', alpha=0.8, label='+6 dB danger limit (Ms=2)')
ax2.set_xlabel('Frequency [rad/s]')
ax2.set_ylabel('|S(jw)| [dB]')
ax2.legend(fontsize=9)
ax2.grid(True, which='both', alpha=0.3)
ax2.set_xlim([omega[0], omega[-1]])
plt.tight_layout()

# ============================================================
# FIGURE 3 — Step Response: APPROACH_FAST vs HOLD
# ============================================================
fig3, ax3 = plt.subplots(figsize=(12, 5))
fig3.suptitle("Closed-Loop Step Response — APPROACH_FAST vs HOLD_NEAR_FRUIT\n(Position Loop)",
              fontsize=13, fontweight='bold')

t_arr = np.linspace(0, 15, 5000)

for name, T in [("APPROACH_FAST", T_fast), ("HOLD_NEAR_FRUIT", T_hold)]:
    t, y = control.step_response(T, T=t_arr)
    final = y[-1]
    peak  = np.max(y)
    os_pct = 100 * (peak - final) / final if final > 0 else 0

    try:
        t90 = t[np.where(y >= 0.9 * final)[0][0]]
        t10 = t[np.where(y >= 0.1 * final)[0][0]]
        tr  = t90 - t10
    except IndexError:
        tr = None

    band = 0.02 * abs(final)
    settled = np.where(np.abs(y - final) > band)[0]
    ts = t[settled[-1]] if len(settled) > 0 else 0.0

    c = colors[name]
    lbl = f"{name}  OS={os_pct:.2f}%"
    if tr: lbl += f"  tr={tr:.2f}s  ts={ts:.2f}s"
    ax3.plot(t, y, color=c, linewidth=2.2, label=lbl)

    if os_pct > 0.01:
        t_peak_idx = np.argmax(y)
        ax3.plot(t[t_peak_idx], peak, '^', color=c, markersize=10)

ax3.axhline(1.0, color='gray', linewidth=0.8, linestyle='--', alpha=0.7, label='Setpoint')
ax3.axhline(1.02, color='gray', linewidth=0.5, linestyle=':', alpha=0.5)
ax3.axhline(0.98, color='gray', linewidth=0.5, linestyle=':', alpha=0.5)
ax3.fill_between(t_arr, 0.98, 1.02, alpha=0.07, color='gray', label='2% band')
ax3.set_xlabel('Time [s]')
ax3.set_ylabel('Position [m]')
ax3.legend(fontsize=9)
ax3.grid(True, alpha=0.3)
plt.tight_layout()

plt.show()
