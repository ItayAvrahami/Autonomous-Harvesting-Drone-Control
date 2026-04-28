"""
tevel_frequency_analysis.py
============================
Standalone frequency-domain analysis for TEVEL cascade controller.

Produces 3 figures:
  Fig 1 — Open-loop Bode (inner + outer), with PM / GM markers
  Fig 2 — Sensitivity function S(jw) = 1/(1+L), with Ms peak marked
  Fig 3 — Closed-loop step response (inner + outer), with KPI markers

No dependencies on the main sim — uses only scipy + matplotlib + control.
Run from the scripts/ folder or project root.

Physical parameters (from tevel_gain_designer.py):
  I   = 0.125 kg·m²   (pitch moment of inertia)
  m   = 2.0   kg
  g   = 9.81  m/s²
  Inner PD:  kp_theta=12.5,  kd_theta=3.125
  Outer PD (HOLD): kp_x=0.25, kd_x=0.70
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import control

# ── Physical constants ─────────────────────────────────────────────────────────
I   = 0.125   # moment of inertia [kg·m²]
m   = 2.0     # mass [kg]
g   = 9.81    # gravity [m/s²]

# ── Controller gains (HOLD phase — the critical state) ─────────────────────────
kp_theta = 12.5
kd_theta = 3.125
kp_x     = 0.25
kd_x     = 0.70

# ── Frequency axis ─────────────────────────────────────────────────────────────
omega = np.logspace(-2, 3, 5000)   # 0.01 → 1000 rad/s

# ══════════════════════════════════════════════════════════════════════════════
# Transfer functions
# ══════════════════════════════════════════════════════════════════════════════

# Inner open loop:  L_i(s) = C_i(s) · P_i(s)
#   P_i(s) = 1/(I·s²)      attitude plant (torque → angle)
#   C_i(s) = kd·s + kp     PD controller
P_inner = control.tf([1], [I, 0, 0])
C_inner = control.tf([kd_theta, kp_theta], [1])
L_inner = C_inner * P_inner                          # open loop
T_inner = control.feedback(L_inner)                  # closed loop (attitude)

# Outer open loop:  L_o(s) = C_o(s) · P_eff(s)
#   P_eff(s) = g · T_inner(s) / s²   (position plant via linearisation x_ddot ≈ g·theta)
#   C_o(s) = kd_x·s + kp_x           PD controller
P_pos   = control.tf([g], [1, 0, 0])                 # x_ddot = g·theta → x: g/s²
P_eff   = P_pos * T_inner                             # effective outer plant
C_outer = control.tf([kd_x, kp_x], [1])
L_outer = C_outer * P_eff                             # open loop
T_outer = control.feedback(L_outer)                   # closed loop (position)

# Sensitivity functions
S_inner = control.feedback(control.tf([1], [1]), L_inner)  # S = 1/(1+L)
S_outer = control.feedback(control.tf([1], [1]), L_outer)

# ══════════════════════════════════════════════════════════════════════════════
# Helper — compute Bode arrays manually (for full control of plotting)
# ══════════════════════════════════════════════════════════════════════════════
def bode_arrays(sys):
    """Return (mag_dB, phase_deg) arrays over omega."""
    mag, phase, _ = control.bode(sys, omega, plot=False)
    return 20 * np.log10(np.maximum(mag, 1e-12)), np.degrees(phase)

def find_pm_gm(sys):
    """Return (pm_deg, wc, gm_dB, wpc) using control.stability_margins."""
    gm, pm, wpc, wgc = control.margin(sys)
    gm_dB = 20 * np.log10(gm) if (gm is not None and np.isfinite(gm) and gm > 0) else np.inf
    return float(pm), float(wgc), gm_dB, wpc

# ══════════════════════════════════════════════════════════════════════════════
# Figure 1 — Open-loop Bode: Inner + Outer
# ══════════════════════════════════════════════════════════════════════════════
fig1, axes1 = plt.subplots(2, 2, figsize=(14, 8))
fig1.suptitle("Open-Loop Bode Analysis — TEVEL Cascade Controller", fontsize=14, fontweight='bold')

def plot_bode_loop(ax_mag, ax_phase, sys, label, color, pm_color='red'):
    mag_dB, phase_deg = bode_arrays(sys)
    pm, wc, gm_dB, wpc = find_pm_gm(sys)

    # Magnitude
    ax_mag.semilogx(omega, mag_dB, color=color, linewidth=2, label=label)
    ax_mag.axhline(0, color='gray', linewidth=0.8, linestyle='--')
    if np.isfinite(wc) and wc > 0:
        ax_mag.axvline(wc, color=pm_color, linewidth=1.2, linestyle=':', alpha=0.8)
        ax_mag.plot(wc, 0, 'o', color=pm_color, markersize=7,
                    label=f'ωc = {wc:.2f} rad/s')
    ax_mag.set_ylabel('Magnitude [dB]')
    ax_mag.set_title(f'{label} — Magnitude')
    ax_mag.legend(fontsize=9)
    ax_mag.grid(True, which='both', alpha=0.3)
    ax_mag.set_xlim([omega[0], omega[-1]])

    # Phase
    ax_phase.semilogx(omega, phase_deg, color=color, linewidth=2)
    ax_phase.axhline(-180, color='gray', linewidth=0.8, linestyle='--', label='−180°')
    if np.isfinite(wc) and wc > 0:
        # Find phase at wc
        idx = np.argmin(np.abs(omega - wc))
        phase_at_wc = phase_deg[idx]
        ax_phase.axvline(wc, color=pm_color, linewidth=1.2, linestyle=':', alpha=0.8)
        ax_phase.annotate(
            f'PM = {pm:.1f}°',
            xy=(wc, phase_at_wc), xytext=(wc * 2.5, phase_at_wc + 15),
            fontsize=9, color=pm_color,
            arrowprops=dict(arrowstyle='->', color=pm_color, lw=1.2)
        )
        # Draw PM arrow
        ax_phase.annotate('', xy=(wc, -180), xytext=(wc, phase_at_wc),
                          arrowprops=dict(arrowstyle='<->', color=pm_color, lw=1.5))
    gm_label = f'GM = ∞' if not np.isfinite(gm_dB) else f'GM = {gm_dB:.1f} dB'
    ax_phase.set_xlabel('Frequency [rad/s]')
    ax_phase.set_ylabel('Phase [deg]')
    ax_phase.set_title(f'{label} — Phase  ({gm_label})')
    ax_phase.legend(fontsize=9)
    ax_phase.grid(True, which='both', alpha=0.3)
    ax_phase.set_xlim([omega[0], omega[-1]])

plot_bode_loop(axes1[0, 0], axes1[1, 0], L_inner, 'Inner Loop (Attitude)', '#2196F3')
plot_bode_loop(axes1[0, 1], axes1[1, 1], L_outer, 'Outer Loop (Position)', '#4CAF50', pm_color='darkorange')

plt.tight_layout()

# ══════════════════════════════════════════════════════════════════════════════
# Figure 2 — Sensitivity S(jω): Inner + Outer
# ══════════════════════════════════════════════════════════════════════════════
fig2, axes2 = plt.subplots(2, 2, figsize=(14, 8))
fig2.suptitle("Sensitivity Function S(jω) = 1/(1+L)  — Process Noise & Disturbance Rejection",
              fontsize=14, fontweight='bold')

def plot_sensitivity(ax_mag, ax_phase, sys, label, color):
    mag_dB, phase_deg = bode_arrays(sys)
    mag_lin = 10 ** (mag_dB / 20)

    # Ms peak
    idx_peak = np.argmax(mag_lin)
    Ms       = mag_lin[idx_peak]
    w_Ms     = omega[idx_peak]
    Ms_dB    = 20 * np.log10(Ms)

    # PM implied by Ms: PM_approx = arcsin(1/Ms)
    pm_from_Ms = np.degrees(np.arcsin(min(1.0 / Ms, 1.0))) if Ms >= 1.0 else 90.0

    # Magnitude
    ax_mag.semilogx(omega, mag_dB, color=color, linewidth=2, label=label)
    ax_mag.axhline(0,  color='gray',  linewidth=0.8, linestyle='--', label='0 dB')
    ax_mag.axhline(6,  color='red',   linewidth=0.8, linestyle=':', alpha=0.7, label='+6 dB limit (Ms=2)')
    ax_mag.plot(w_Ms, Ms_dB, '*', color='red', markersize=12,
                label=f'Ms = {Ms:.3f}  ({Ms_dB:.1f} dB)\n@ ω={w_Ms:.2f} rad/s\n⇒ PM ≥ {pm_from_Ms:.1f}°')
    ax_mag.set_ylabel('|S(jω)| [dB]')
    ax_mag.set_title(f'{label} — Sensitivity Magnitude')
    ax_mag.legend(fontsize=8)
    ax_mag.grid(True, which='both', alpha=0.3)
    ax_mag.set_xlim([omega[0], omega[-1]])

    # Phase
    ax_phase.semilogx(omega, phase_deg, color=color, linewidth=2)
    ax_phase.set_xlabel('Frequency [rad/s]')
    ax_phase.set_ylabel('∠S(jω) [deg]')
    ax_phase.set_title(f'{label} — Sensitivity Phase')
    ax_phase.grid(True, which='both', alpha=0.3)
    ax_phase.set_xlim([omega[0], omega[-1]])

plot_sensitivity(axes2[0, 0], axes2[1, 0], S_inner, 'Inner Loop', '#2196F3')
plot_sensitivity(axes2[0, 1], axes2[1, 1], S_outer, 'Outer Loop', '#4CAF50')

plt.tight_layout()

# ══════════════════════════════════════════════════════════════════════════════
# Figure 3 — Closed-Loop Step Response
# ══════════════════════════════════════════════════════════════════════════════
fig3, axes3 = plt.subplots(1, 2, figsize=(14, 5))
fig3.suptitle("Closed-Loop Step Response — TEVEL Cascade Controller", fontsize=14, fontweight='bold')

def plot_step(ax, sys, label, color, unit='', scale=1.0):
    t_end = 10.0 if 'Inner' in label else 20.0
    t, y = control.step_response(sys, T=np.linspace(0, t_end, 5000))
    y = y * scale
    final = y[-1]

    ax.plot(t, y, color=color, linewidth=2, label=label)
    ax.axhline(final, color='gray', linewidth=0.8, linestyle='--', alpha=0.7)

    # Rise time (10% → 90% of final)
    try:
        t10 = t[np.where(y >= 0.1 * final)[0][0]]
        t90 = t[np.where(y >= 0.9 * final)[0][0]]
        tr  = t90 - t10
        ax.axvline(t90, color='purple', linewidth=1.0, linestyle=':', alpha=0.7)
        ax.text(t90 + 0.1, 0.15 * final, f'tr={tr:.2f}s', fontsize=8, color='purple')
    except IndexError:
        tr = None

    # Settling time (2% band)
    band = 0.02 * abs(final)
    settled = np.where(np.abs(y - final) > band)[0]
    ts = t[settled[-1]] if len(settled) > 0 else 0.0
    ax.axvline(ts, color='darkorange', linewidth=1.0, linestyle=':', alpha=0.7)
    ax.text(ts + 0.1, 0.35 * final, f'ts={ts:.2f}s', fontsize=8, color='darkorange')

    # Overshoot
    peak = np.max(y)
    os_pct = 100 * (peak - final) / final if final > 0 else 0
    if os_pct > 0.01:
        t_peak = t[np.argmax(y)]
        ax.plot(t_peak, peak, 'r^', markersize=8, label=f'OS={os_pct:.2f}%')

    ax.set_xlabel('Time [s]')
    ax.set_ylabel(f'Response {unit}')
    ax.set_title(label)
    info = f'Final={final:.4f}{unit}   OS={os_pct:.3f}%'
    if tr: info += f'   tr={tr:.2f}s   ts={ts:.2f}s'
    ax.legend(fontsize=8, title=info, title_fontsize=8)
    ax.grid(True, alpha=0.3)

plot_step(axes3[0], T_inner, 'Inner Loop — Attitude (θ) Step Response', '#2196F3', unit=' rad')
plot_step(axes3[1], T_outer, 'Outer Loop — Position (x) Step Response', '#4CAF50', unit=' m')

plt.tight_layout()
plt.show()

print("\n=== Summary ===")
pm_i, wc_i, gm_i, _  = find_pm_gm(L_inner)
pm_o, wc_o, gm_o, _  = find_pm_gm(L_outer)
print(f"Inner: PM={pm_i:.2f}°  ωc={wc_i:.3f} rad/s  GM={'∞' if not np.isfinite(gm_i) else f'{gm_i:.1f} dB'}")
print(f"Outer: PM={pm_o:.2f}°  ωc={wc_o:.3f} rad/s  GM={'∞' if not np.isfinite(gm_o) else f'{gm_o:.1f} dB'}")

# Ms values
s_i_mag, _ = bode_arrays(S_inner)
s_o_mag, _ = bode_arrays(S_outer)
Ms_i = 10 ** (np.max(s_i_mag) / 20)
Ms_o = 10 ** (np.max(s_o_mag) / 20)
print(f"Inner: Ms={Ms_i:.4f}  ⇒ PM_lower_bound={np.degrees(np.arcsin(min(1/Ms_i,1))):.1f}°")
print(f"Outer: Ms={Ms_o:.4f}  ⇒ PM_lower_bound={np.degrees(np.arcsin(min(1/Ms_o,1))):.1f}°")
