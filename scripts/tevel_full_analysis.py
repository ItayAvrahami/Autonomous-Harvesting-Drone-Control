"""
tevel_full_analysis.py
======================
Comprehensive frequency + root-locus + step-response analysis.
Compares INITIAL GUESS gains (gain_designer.py) vs TUNED gains (extended_sim.py).

Figures produced:
  Fig 1 — Inner loop:  Bode + Root Locus + Step  (initial vs tuned)
  Fig 2 — Outer loop:  Bode  (all 4 FSM states, initial vs tuned)
  Fig 3 — Outer loop:  Root Locus  (all 4 FSM states)
  Fig 4 — Outer loop:  Step Response  (all 4 FSM states, initial vs tuned, ts marked)

All plots annotated with PM, GM, wc, ts, OS, and closed-loop poles.
"""

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import control

# ── matplotlib style (light mode) ───────────────────────────────────────────
plt.style.use("seaborn-v0_8-whitegrid")
matplotlib.rcParams.update({
    "figure.facecolor": "white",
    "axes.facecolor":   "#F8F8F8",
    "axes.edgecolor":   "#AAAAAA",
    "axes.labelcolor":  "#111111",
    "xtick.color":      "#222222",
    "ytick.color":      "#222222",
    "text.color":       "#111111",
    "grid.color":       "#CCCCCC",
    "grid.alpha":       0.6,
    "legend.facecolor": "white",
    "legend.edgecolor": "#AAAAAA",
})

# ── Physical constants ───────────────────────────────────────────────────────
I = 0.125   # moment of inertia [kg.m2]
g = 9.81    # gravity [m/s2]

omega = np.logspace(-2, 3, 6000)

# ============================================================
# GAIN TABLES
# ============================================================

# Inner loop — analytically designed (ωn=10 rad/s, ζ=1.25)
# "initial" = naive ωn=5 rad/s, ζ=1.0 starting point
INNER = {
    "initial": {"kp": 3.125, "kd": 1.25},   # wn=5 rad/s, zeta=1.0
    "tuned":   {"kp": 12.5,  "kd": 3.125},  # wn=10 rad/s, zeta=1.25
}

# Outer loop — initial from gain_designer.py, tuned from extended_sim.py
# Format: (kp_x, kd_x, ki_x)
OUTER = {
    "APPROACH_FAST":   {"initial": (0.800, 0.900, 0.000),
                        "tuned":   (0.886, 0.790, 0.000)},
    "APPROACH_SLOW":   {"initial": (0.400, 0.600, 0.000),
                        "tuned":   (0.462, 0.530, 0.020)},
    "TRANSITION_HOLD": {"initial": (0.300, 0.800, 0.000),
                        "tuned":   (0.358, 0.735, 0.058)},
    "HOLD_NEAR_FRUIT": {"initial": (0.250, 0.700, 0.000),
                        "tuned":   (0.266, 0.596, 0.163)},
}

FSM_STATES  = list(OUTER.keys())
STATE_COLORS = {
    "APPROACH_FAST":   "#EF5350",   # red
    "APPROACH_SLOW":   "#FFA726",   # orange
    "TRANSITION_HOLD": "#AB47BC",   # purple
    "HOLD_NEAR_FRUIT": "#26A69A",   # teal
}

C_INIT  = "#1565C0"   # dark blue — initial guess lines
C_TUNED = "#B71C1C"   # dark red  — tuned lines

# ============================================================
# TRANSFER FUNCTION BUILDERS
# ============================================================

def make_inner(kp, kd):
    """Inner closed-loop: attitude PD on double integrator."""
    P = control.tf([1], [I, 0, 0])
    C = control.tf([kd, kp], [1])
    L = C * P
    T = control.feedback(L)
    return L, T

def make_outer(kp_x, kd_x, ki_x, T_inner):
    """Outer loop: PD or PID on position plant g*T_inner/s^2."""
    P_pos = control.tf([g], [1, 0, 0])
    P_eff = P_pos * T_inner
    if ki_x == 0.0:
        C = control.tf([kd_x, kp_x], [1])
    else:
        C = control.tf([kd_x, kp_x, ki_x], [1, 0])  # PID: (kd*s2+kp*s+ki)/s
    L = C * P_eff
    T = control.feedback(L)
    return L, T

# ── Build all TFs ────────────────────────────────────────────────────────────
L_in_init, T_in_init = make_inner(**INNER["initial"])
L_in_tune, T_in_tune = make_inner(**INNER["tuned"])

# Inner closed-loop used by outer (always use tuned inner)
_, T_inner_tuned = make_inner(**INNER["tuned"])

outer_L = {}   # {state: {version: L}}
outer_T = {}   # {state: {version: T}}
for state in FSM_STATES:
    outer_L[state] = {}
    outer_T[state] = {}
    for ver in ("initial", "tuned"):
        kp_x, kd_x, ki_x = OUTER[state][ver]
        L, T = make_outer(kp_x, kd_x, ki_x, T_inner_tuned)
        outer_L[state][ver] = L
        outer_T[state][ver] = T

# ============================================================
# HELPERS
# ============================================================

def bode_arrays(sys):
    mag, phase, _ = control.bode(sys, omega, plot=False)
    return 20 * np.log10(np.maximum(mag, 1e-12)), np.degrees(phase)

def get_margins(L):
    try:
        gm, pm, wpc, wgc = control.margin(L)
        gm_dB = np.inf if (gm is None or not np.isfinite(gm) or gm <= 0) else 20 * np.log10(gm)
        wpc = float(wpc) if (wpc is not None and np.isfinite(wpc)) else float("nan")
        return float(pm), float(wgc), gm_dB, wpc
    except Exception:
        return float("nan"), float("nan"), float("nan"), float("nan")

def settling_time(t, y, band=0.02):
    final = y[-1]
    if abs(final) < 1e-9:
        return 0.0
    settled = np.where(np.abs(y - final) > band * abs(final))[0]
    return t[settled[-1]] if len(settled) > 0 else 0.0

def step_kpis(sys, t_end=20.0):
    t = np.linspace(0, t_end, 6000)
    _, y = control.step_response(sys, T=t)
    final = y[-1]
    peak  = np.max(y)
    os_pct = 100 * (peak - final) / final if final > 1e-9 else 0.0
    ts = settling_time(t, y)
    try:
        t90 = t[np.where(y >= 0.9 * final)[0][0]]
        t10 = t[np.where(y >= 0.1 * final)[0][0]]
        tr  = t90 - t10
    except IndexError:
        tr = float("nan")
    return t, y, final, os_pct, ts, tr

def cl_poles(L):
    """Actual closed-loop poles."""
    T = control.feedback(L)
    p = control.poles(T)
    return p

def annotate_bode_mag(ax, pm, wc, gm_dB, wpc, mag_arr, color="#1f77b4", label_offset=0):
    # ── gain crossover marker ──────────────────────────────────────────────────
    if np.isfinite(wc) and wc > 0:
        ax.axvline(wc, color=color, linewidth=1.0, linestyle=":", alpha=0.75)
        ax.plot(wc, 0, "o", color=color, markersize=7, zorder=5,
                label=f"wc={wc:.2f} r/s  PM={pm:.1f} deg")

    # ── GM arrow on magnitude subplot (mirrors PM arrow on phase) ─────────────
    if not np.isfinite(gm_dB):
        # GM = ∞: no phase crossover → just label, no arrow
        y_pos = 0.97 + label_offset / 600.0
        ax.text(0.97, y_pos, "GM = \u221e", transform=ax.transAxes,
                fontsize=7.5, color="#2ca02c", ha="right", va="top", fontweight="bold",
                bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#2ca02c", alpha=0.88))
    else:
        # Find ω_pc in our omega grid
        if np.isfinite(wpc) and wpc > omega[0]:
            idx_pc = np.argmin(np.abs(omega - wpc))
        else:
            idx_pc = 0
        wpc_plot  = omega[idx_pc]
        mag_at_pc = mag_arr[idx_pc]          # dB value at phase crossover

        ax.axvline(wpc_plot, color=color, linewidth=0.9, linestyle="-.", alpha=0.65)
        ax.plot(wpc_plot, mag_at_pc, "D", color=color, markersize=5, zorder=5)
        ax.plot(wpc_plot, 0,         "D", color=color, markersize=5, zorder=5,
                fillstyle="none")

        # double-headed arrow from 0 dB → mag_at_pc
        ax.annotate("", xy=(wpc_plot, 0), xytext=(wpc_plot, mag_at_pc),
                    arrowprops=dict(arrowstyle="<->", color=color, lw=1.4))

        mid_y = (0 + mag_at_pc) / 2
        ax.annotate(f"GM={gm_dB:.1f} dB",
                    xy=(wpc_plot, mid_y),
                    xytext=(wpc_plot / 5, mid_y + 8 + label_offset),
                    fontsize=8, color=color, fontweight="bold",
                    arrowprops=dict(arrowstyle="->", color=color, lw=1.0),
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=color, alpha=0.88))

def annotate_bode_phase(ax, pm, wc, phase_arr, color="#1f77b4", label_offset=0):
    ax.axhline(-180, color="#888899", linewidth=0.8, linestyle="--", alpha=0.6)
    if np.isfinite(wc) and wc > 0:
        idx = np.argmin(np.abs(omega - wc))
        ph  = phase_arr[idx]
        ax.axvline(wc, color=color, linewidth=1.0, linestyle=":", alpha=0.75)
        # double-headed arrow: PM gap from phase to -180
        ax.annotate("", xy=(wc, -180), xytext=(wc, ph),
                    arrowprops=dict(arrowstyle="<->", color=color, lw=1.4))
        ax.annotate(f"PM={pm:.1f}\u00b0",
                    xy=(wc, (ph + (-180)) / 2),
                    xytext=(wc * 4, (ph + (-180)) / 2 + 10 + label_offset),
                    fontsize=8, color=color, fontweight="bold",
                    arrowprops=dict(arrowstyle="->", color=color, lw=1.0),
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=color, alpha=0.88))

# ============================================================
# FIGURE 1 — Inner Loop: Bode + Root Locus + Step
# ============================================================
fig1 = plt.figure(figsize=(16, 9), facecolor="white")
fig1.suptitle("Inner Loop (Attitude PD) - Initial vs Tuned Design", fontsize=13, fontweight="bold", color="#111111")
gs1 = gridspec.GridSpec(2, 3, figure=fig1, hspace=0.45, wspace=0.38)

ax_im = fig1.add_subplot(gs1[0, 0])  # Bode magnitude
ax_ip = fig1.add_subplot(gs1[1, 0])  # Bode phase
ax_rl = fig1.add_subplot(gs1[:, 1])  # Root locus
ax_st = fig1.add_subplot(gs1[:, 2])  # Step response

inner_configs = [
    ("initial", L_in_init, T_in_init, C_INIT,  "--", "Initial  (wn=5, kp=3.125, kd=1.25)"),
    ("tuned",   L_in_tune, T_in_tune, C_TUNED, "-",  "Tuned   (wn=10, kp=12.5, kd=3.125)"),
]

for ver, L, T, color, ls, label in inner_configs:
    mag_dB, phase_deg = bode_arrays(L)
    pm, wc, gm_dB, wpc = get_margins(L)
    gm_str = "\u221e" if not np.isfinite(gm_dB) else f"{gm_dB:.1f}dB*"
    label = label + f"\nGM={gm_str}  PM={pm:.1f} deg"

    ax_im.semilogx(omega, mag_dB, color=color, linewidth=2, linestyle=ls, label=label)
    annotate_bode_mag(ax_im, pm, wc, gm_dB, wpc, mag_dB, color=color,
                      label_offset=+22 if ver == "initial" else -22)

    ax_ip.semilogx(omega, phase_deg, color=color, linewidth=2, linestyle=ls)
    annotate_bode_phase(ax_ip, pm, wc, phase_deg, color=color,
                        label_offset=+22 if ver == "initial" else -22)

    # Root locus — draw locus lines + mark design point (K=1)
    try:
        rlist, klist = control.root_locus(L, plot=False)
        for i in range(rlist.shape[1]):
            ax_rl.plot(rlist[:, i].real, rlist[:, i].imag,
                       color=color, linewidth=1.8, linestyle=ls, alpha=0.85)
    except Exception:
        pass
    # OL poles (x), OL zeros (o), CL design poles (*)
    for p in control.poles(L):
        ax_rl.plot(p.real, p.imag, "x", color=color, markersize=11, markeredgewidth=2.5)
    for z in control.zeros(L):
        ax_rl.plot(z.real, z.imag, "o", color=color, markersize=9,
                   fillstyle="none", markeredgewidth=2.5)
    poles_cl = cl_poles(L)
    for p in poles_cl:
        ax_rl.plot(p.real, p.imag, "x", color=color, markersize=13, markeredgewidth=2.5,
                   label=f"{ver}: CL @ {[f'{p.real:.2f}' for p in poles_cl]}")

    # Step response
    t, y, final, os_pct, ts, tr = step_kpis(T, t_end=5.0)
    ax_st.plot(t, y, color=color, linewidth=2, linestyle=ls,
               label=f"{ver}  ts={ts:.2f}s  OS={os_pct:.1f}%")
    ax_st.axvline(ts, color=color, linewidth=0.8, linestyle=":", alpha=0.7)
    ax_st.text(ts + 0.05, 0.1, f"ts={ts:.2f}s", fontsize=7, color=color)
    if os_pct > 0.1:
        idx_pk = np.argmax(y)
        ax_st.plot(t[idx_pk], y[idx_pk], "^", color=color, markersize=8)

ax_im.axhline(0, color="#888899", linewidth=0.7, linestyle="--", alpha=0.6)
ax_im.set_ylabel("Magnitude [dB]", fontsize=9)
ax_im.set_title("Bode - Magnitude", fontsize=10)
ax_im.legend(fontsize=7)
ax_im.grid(True, which="both")
ax_im.set_xlim([omega[0], omega[-1]])

ax_ip.set_ylabel("Phase [deg]", fontsize=9)
ax_ip.set_xlabel("Frequency [rad/s]", fontsize=9)
ax_ip.set_title("Bode - Phase", fontsize=10)
ax_ip.grid(True, which="both")
ax_ip.set_xlim([omega[0], omega[-1]])

ax_rl.axhline(0, color="#888899", linewidth=0.7)
ax_rl.axvline(0, color="#888899", linewidth=0.7)
ax_rl.set_xlabel("Real", fontsize=9)
ax_rl.set_ylabel("Imaginary", fontsize=9)
ax_rl.set_title("Root Locus (x=OL poles, o=OL zeros, x=CL poles)", fontsize=9)
ax_rl.legend(fontsize=6)
ax_rl.grid(True)
ax_rl.set_xlim(-30, 5)
ax_rl.set_ylim(-8, 8)

ax_st.axhline(1.0, color="#888899", linewidth=0.7, linestyle="--", alpha=0.6)
ax_st.fill_between([0, 5], 0.98, 1.02, alpha=0.15, color="#90EE90")
ax_st.set_xlabel("Time [s]", fontsize=9)
ax_st.set_ylabel("Attitude [rad]", fontsize=9)
ax_st.set_title("Step Response (2% band shaded)", fontsize=10)
ax_st.legend(fontsize=8)
ax_st.grid(True)

# ============================================================
# FIGURE 2 — Outer Bode: All States, Initial vs Tuned
# ============================================================
fig2 = plt.figure(figsize=(18, 9), facecolor="white")
fig2.suptitle("Outer Loop (Position PD/PID) - Bode: Initial (dashed) vs Tuned (solid)", fontsize=13, fontweight="bold", color="#111111")
gs2 = gridspec.GridSpec(2, 4, figure=fig2, hspace=0.45, wspace=0.35)

for col, state in enumerate(FSM_STATES):
    ax_m = fig2.add_subplot(gs2[0, col])
    ax_p = fig2.add_subplot(gs2[1, col])
    sc   = STATE_COLORS[state]

    for ver, ls in [("initial", "--"), ("tuned", "-")]:
        L = outer_L[state][ver]
        mag_dB, phase_deg = bode_arrays(L)
        pm, wc, gm_dB, wpc = get_margins(L)
        kp_x, kd_x, ki_x = OUTER[state][ver]
        gm_str = "\u221e" if not np.isfinite(gm_dB) else f"{gm_dB:.1f}dB*"
        lbl = (f"{ver}  kp={kp_x}  kd={kd_x}  ki={ki_x}\n"
               f"PM={pm:.1f} deg  wc={wc:.2f}  GM={gm_str}")
        color = C_INIT if ver == "initial" else sc

        ax_m.semilogx(omega, mag_dB, color=color, linewidth=1.8, linestyle=ls, label=lbl)
        annotate_bode_mag(ax_m, pm, wc, gm_dB, wpc, mag_dB, color=color,
                          label_offset=+22 if ver == "initial" else -22)

        ax_p.semilogx(omega, phase_deg, color=color, linewidth=1.8, linestyle=ls)
        annotate_bode_phase(ax_p, pm, wc, phase_deg, color=color,
                            label_offset=+22 if ver == "initial" else -22)

    ax_m.axhline(0, color="#888899", linewidth=0.7, linestyle="--", alpha=0.6)
    ax_m.set_title(state.replace("_", "\n"), fontsize=9, color=sc, fontweight="bold")
    ax_m.set_ylabel("Magnitude [dB]" if col == 0 else "", fontsize=8)
    ax_m.legend(fontsize=6)
    ax_m.grid(True, which="both")
    ax_m.set_xlim([omega[0], omega[-1]])

    ax_p.axhline(-180, color="#888899", linewidth=0.7, linestyle="--", alpha=0.6)
    ax_p.set_ylabel("Phase [deg]" if col == 0 else "", fontsize=8)
    ax_p.set_xlabel("Frequency [rad/s]", fontsize=8)
    ax_p.grid(True, which="both")
    ax_p.set_xlim([omega[0], omega[-1]])

# ============================================================
# FIGURE 3 — Outer Root Locus: All States
# ============================================================
fig3 = plt.figure(figsize=(18, 5), facecolor="white")
fig3.suptitle("Outer Loop - Root Locus (x=OL poles, o=OL zeros, x=CL poles)",
              fontsize=13, fontweight="bold", color="#111111")
gs3 = gridspec.GridSpec(1, 4, figure=fig3, hspace=0.3, wspace=0.35)

for col, state in enumerate(FSM_STATES):
    ax = fig3.add_subplot(gs3[0, col])
    sc = STATE_COLORS[state]

    for ver, marker_size, color in [("initial", 8, C_INIT), ("tuned", 10, sc)]:
        L = outer_L[state][ver]

        # Draw root locus lines
        try:
            rlist, klist = control.root_locus(L, plot=False)
            ls = "--" if ver == "initial" else "-"
            for i in range(rlist.shape[1]):
                ax.plot(rlist[:, i].real, rlist[:, i].imag,
                        color=color, linewidth=1.6, linestyle=ls, alpha=0.8)
        except Exception:
            pass

        # OL poles (x), OL zeros (o), CL design poles (*)
        for p in control.poles(L):
            ax.plot(p.real, p.imag, "x", color=color, markersize=marker_size, markeredgewidth=2)
        for z in control.zeros(L):
            ax.plot(z.real, z.imag, "o", color=color, markersize=marker_size - 2,
                    fillstyle="none", markeredgewidth=2)
        for p in cl_poles(L):
            ax.plot(p.real, p.imag, "x", color=color, markersize=marker_size + 4,
                    markeredgewidth=2.5, zorder=6)

    ax.axhline(0, color="#888899", linewidth=0.7)
    ax.axvline(0, color="#888899", linewidth=0.7)
    ax.set_title(f"{state.replace('_', chr(10))}", fontsize=9, color=sc, fontweight="bold")
    ax.set_xlabel("Real", fontsize=8)
    if col == 0:
        ax.set_ylabel("Imaginary", fontsize=8)
    ax.grid(True)
    ax.set_xlim(-15, 2)
    ax.set_ylim(-12, 12)

    # Custom legend patches
    from matplotlib.lines import Line2D
    leg = [
        Line2D([0], [0], marker="x", color=C_INIT, linestyle="None", markersize=8, markeredgewidth=2, label="initial OL poles"),
        Line2D([0], [0], marker="o", color=C_INIT, linestyle="None", markersize=7, fillstyle="none", markeredgewidth=2, label="initial OL zeros"),
        Line2D([0], [0], marker="x", color=sc,     linestyle="None", markersize=10, markeredgewidth=2.5, label="tuned CL poles"),
        Line2D([0], [0], marker="o", color=sc,     linestyle="None", markersize=7, fillstyle="none", markeredgewidth=2, label="tuned OL zeros"),
    ]
    ax.legend(handles=leg, fontsize=7, loc="upper right")

# ============================================================
# FIGURE 4 — Outer Step Response: All States, Initial vs Tuned
# ============================================================
fig4 = plt.figure(figsize=(18, 6), facecolor="white")
fig4.suptitle("Outer Loop - Step Response: Initial (dashed, blue) vs Tuned (solid, color)\n"
              "Vertical lines = settling time (2% band)  |  Triangle = overshoot peak",
              fontsize=12, fontweight="bold", color="#111111")
gs4 = gridspec.GridSpec(1, 4, figure=fig4, hspace=0.3, wspace=0.35)

for col, state in enumerate(FSM_STATES):
    ax  = fig4.add_subplot(gs4[0, col])
    sc  = STATE_COLORS[state]
    t_end = 20.0

    for ver, ls, color in [("initial", "--", C_INIT), ("tuned", "-", sc)]:
        T = outer_T[state][ver]
        t, y, final, os_pct, ts, tr = step_kpis(T, t_end=t_end)
        kp_x, kd_x, ki_x = OUTER[state][ver]

        lbl = (f"{ver}  ki={ki_x}\n"
               f"ts={ts:.2f}s  OS={os_pct:.2f}%")
        if not np.isnan(tr):
            lbl += f"  tr={tr:.2f}s"

        ax.plot(t, y, color=color, linewidth=2.0, linestyle=ls, label=lbl)
        ax.axvline(ts, color=color, linewidth=1.0, linestyle=":", alpha=0.8)
        ax.text(ts + 0.2, 0.92, f"ts={ts:.1f}s", fontsize=7, color=color,
                va="top", bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=color, alpha=0.7))

        if os_pct > 0.1:
            idx_pk = np.argmax(y)
            ax.plot(t[idx_pk], y[idx_pk], "^", color=color, markersize=9)

    ax.axhline(1.0,  color="#888899", linewidth=0.7, linestyle="--", alpha=0.6)
    ax.axhline(1.02, color="#888899", linewidth=0.4, linestyle=":", alpha=0.4)
    ax.axhline(0.98, color="#888899", linewidth=0.4, linestyle=":", alpha=0.4)
    ax.fill_between(np.linspace(0, t_end, 100), 0.98, 1.02, alpha=0.15, color="#90EE90")
    ax.set_title(state.replace("_", "\n"), fontsize=9, color=sc, fontweight="bold")
    ax.set_xlabel("Time [s]", fontsize=8)
    if col == 0:
        ax.set_ylabel("Position [m]", fontsize=8)
    ax.legend(fontsize=7)
    ax.grid(True)

# ── Print text summary ───────────────────────────────────────────────────────
print("\n" + "=" * 60)
print("INNER LOOP SUMMARY")
print("=" * 60)
for ver, L, T in [("initial", L_in_init, T_in_init), ("tuned", L_in_tune, T_in_tune)]:
    pm, wc, gm_dB, wpc = get_margins(L)
    _, y, _, os, ts, tr = step_kpis(T, t_end=5.0)
    poles = cl_poles(L)
    gm_str = "inf" if not np.isfinite(gm_dB) else f"{gm_dB:.1f}dB"
    print(f"  {ver:10s}  PM={pm:.1f}d  wc={wc:.2f}r/s  GM={gm_str}  ts={ts:.2f}s  OS={os:.2f}%")
    print(f"             CL poles: {[f'{p.real:.3f}{p.imag:+.3f}j' for p in poles]}")

print("\n" + "=" * 60)
print("OUTER LOOP SUMMARY — ALL STATES")
print("=" * 60)
for state in FSM_STATES:
    print(f"\n  [{state}]")
    for ver in ("initial", "tuned"):
        L = outer_L[state][ver]
        T = outer_T[state][ver]
        pm, wc, gm_dB, wpc = get_margins(L)
        _, y, _, os, ts, tr = step_kpis(T, t_end=20.0)
        gm_str = "inf" if not np.isfinite(gm_dB) else f"{gm_dB:.1f}dB"
        ki_x = OUTER[state][ver][2]
        ctrl = "PID" if ki_x > 0 else "PD "
        print(f"    {ver:10s} [{ctrl}]  PM={pm:.1f}d  wc={wc:.2f}r/s  GM={gm_str}  ts={ts:.2f}s  OS={os:.2f}%")

# ── Save all figures ────────────────────────────────────────────────────────
import os
OUT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "outputs")
os.makedirs(OUT_DIR, exist_ok=True)

SAVE = [
    (fig1, "analysis_01_inner_bode_rl_step.png"),
    (fig2, "analysis_02_outer_bode_all_states.png"),
    (fig3, "analysis_03_outer_root_locus.png"),
    (fig4, "analysis_04_outer_step_response.png"),
]
for fig, fname in SAVE:
    path = os.path.join(OUT_DIR, fname)
    fig.savefig(path, dpi=150, bbox_inches="tight", facecolor=fig.get_facecolor())
    print(f"Saved: {path}")

plt.show()
print("\nDone.")
