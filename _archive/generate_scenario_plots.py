"""
generate_scenario_plots.py
Generates one richly-annotated PNG per scenario (all 4 designs overlaid).
Run from TEVEL_DRONE_TASK folder:
    python generate_scenario_plots.py
"""
import os, sys
os.environ.setdefault("PYTHONIOENCODING", "utf-8")

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import FancyArrowPatch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import tevel_extended_sim as sim
from tevel_extended_sim import (
    PhysParams, GainSet, ScenarioCfg, SimResult,
    build_scenarios, run_scenario,
    FSM_LABELS, FSM_COLORS,
)
from tevel_design_comparison import (
    DESIGNS, DESIGN_COLORS, DESIGN_LS,
    _GAINS_D_NOMINAL, _GAINS_D_MODB,
    run_design, run_design_with_scheduling,
)

OUT = Path("outputs/comparison/scenarios")
OUT.mkdir(parents=True, exist_ok=True)

C_BG    = "#f8f9fa"
C_PANEL = "#ffffff"
C_GRID  = "#dee2e6"

# ─── annotation style helpers ─────────────────────────────────────────────────
CALLOUT_PROPS  = dict(boxstyle="round,pad=0.35", fc="#fffde7", ec="#f9a825",
                      alpha=0.92, lw=0.9)
CALLOUT_RED    = dict(boxstyle="round,pad=0.35", fc="#fdecea", ec="#e53935",
                      alpha=0.92, lw=0.9)
CALLOUT_GREEN  = dict(boxstyle="round,pad=0.35", fc="#e8f5e9", ec="#43a047",
                      alpha=0.92, lw=0.9)
CALLOUT_BLUE   = dict(boxstyle="round,pad=0.35", fc="#e3f2fd", ec="#1e88e5",
                      alpha=0.92, lw=0.9)
CALLOUT_PURPLE = dict(boxstyle="round,pad=0.35", fc="#f3e5f5", ec="#8e24aa",
                      alpha=0.92, lw=0.9)
ARROW_KW = dict(arrowstyle="-|>", color="#333333", lw=0.9,
                mutation_scale=8, connectionstyle="arc3,rad=0.0")
ARROW_KW_CURVE = dict(arrowstyle="-|>", color="#333333", lw=0.9,
                      mutation_scale=8, connectionstyle="arc3,rad=0.25")


def ann(ax, x, y, text, bbox=None, fontsize=6.5, ha="left", va="bottom",
        xytext=None, textcoords="offset points", arrowprops=None):
    """Convenience wrapper: annotate with optional arrow."""
    kw = dict(fontsize=fontsize, ha=ha, va=va)
    if bbox:
        kw["bbox"] = bbox
    if xytext is not None:
        ax.annotate(text, xy=(x, y), xytext=xytext,
                    textcoords=textcoords, arrowprops=arrowprops or ARROW_KW,
                    **kw)
    else:
        ax.text(x, y, text, **kw)


def vline_label(ax, x, label, color="#555555", ypos=0.97):
    """Vertical event marker with label at top."""
    ax.axvline(x, color=color, lw=1.1, ls="--", alpha=0.7, zorder=3)
    ylim = ax.get_ylim()
    y = ylim[0] + (ylim[1] - ylim[0]) * ypos
    ax.text(x + 0.1, y, label, fontsize=6, color=color,
            va="top", ha="left", style="italic")


def mark_peak(ax, t, signal, t_start=0, t_end=None, label_prefix="peak",
              color="#333333", above=True, bbox=CALLOUT_PROPS):
    """Find and annotate the peak absolute value in a time window."""
    if t_end is None:
        t_end = t[-1]
    mask = (t >= t_start) & (t <= t_end)
    if not mask.any():
        return
    sub = signal[mask]
    sub_t = t[mask]
    idx = np.argmax(np.abs(sub))
    px, py = sub_t[idx], sub[idx]
    dy = 8 if above else -8
    ann(ax, px, py, f"{label_prefix}\n{py:.1f} cm",
        bbox=bbox, xytext=(6, dy), arrowprops=ARROW_KW)


def mark_final(ax, t, signal, t_window=2.0, label="final", color="#333333",
               bbox=CALLOUT_GREEN, xoffset=-30):
    """Annotate mean final value."""
    mask = t >= (t[-1] - t_window)
    if not mask.any():
        return
    val = np.mean(np.abs(signal[mask]))
    xpos = t[-1] - t_window / 2
    ypos = np.mean(signal[mask])
    ann(ax, xpos, ypos, f"{label}\n{val:.1f} cm",
        bbox=bbox, xytext=(xoffset, 6), arrowprops=ARROW_KW)


def mark_fsm_transitions(ax, t, fsm_state, ylevel=None, fontsize=5.5):
    """Drop vertical tick-marks at each FSM state change."""
    changes = np.where(np.diff(fsm_state) != 0)[0]
    ylim = ax.get_ylim()
    if ylevel is None:
        ylevel = ylim[0] + (ylim[1] - ylim[0]) * 0.05
    for ci in changes:
        t_change = t[ci]
        new_state = fsm_state[ci + 1]
        ax.axvline(t_change, color=FSM_COLORS[new_state], lw=0.8,
                   ls=":", alpha=0.6, zorder=2)
        ax.text(t_change + 0.07, ylevel,
                FSM_LABELS[new_state].replace("_", "\n"),
                fontsize=fontsize, color=FSM_COLORS[new_state],
                va="bottom", ha="left", style="italic")


# ─── style helpers ────────────────────────────────────────────────────────────
def _style(ax, title="", xlabel="", ylabel=""):
    ax.set_facecolor(C_PANEL)
    ax.grid(True, color=C_GRID, lw=0.7, alpha=0.8)
    ax.spines[["top", "right"]].set_visible(False)
    if title:  ax.set_title(title, fontsize=9, fontweight="bold", pad=4)
    if xlabel: ax.set_xlabel(xlabel, fontsize=8)
    if ylabel: ax.set_ylabel(ylabel, fontsize=8)
    ax.tick_params(labelsize=7)


def _shade_fsm(ax, result, t):
    if result.fsm_state.max() == 0:
        return
    changes = np.where(np.diff(result.fsm_state, prepend=-1, append=-1) != 0)[0]
    for j in range(len(changes) - 1):
        s = result.fsm_state[changes[j]]
        ax.axvspan(t[changes[j]],
                   t[min(changes[j + 1], len(t) - 1)],
                   color=FSM_COLORS[s], alpha=0.08, lw=0)


# ─── scenario-specific annotation functions ───────────────────────────────────

def annotate_sc1(axes, all_r, t, p):
    """Sc1 — Baseline No FSM: highlight convergence and no-state-change."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    # Position panel
    ax_pos.text(0.5, 0.10, "No FSM active\nAll gains fixed throughout",
                transform=ax_pos.transAxes, fontsize=7,
                ha="center", va="bottom", bbox=CALLOUT_PROPS)
    # Error panel — mark final error for D
    r_d = all_r["D: FSM + PID + Inner Sched."]
    e_d = (r_d.x_tip - p.x_fruit) * 100
    final_d = np.mean(np.abs(e_d[-100:]))
    r_a = all_r["A: Initial (RL/Bode)"]
    e_a = (r_a.x_tip - p.x_fruit) * 100
    final_a = np.mean(np.abs(e_a[-100:]))
    ann(ax_err, t[-50], np.mean(e_d[-50:]),
        f"Design D final\n{final_d:.1f} cm\n(integral clears bias)",
        bbox=CALLOUT_PURPLE, xytext=(-80, 15), arrowprops=ARROW_KW_CURVE)
    ann(ax_err, t[-50], np.mean(e_a[-50:]),
        f"Design A final\n{final_a:.1f} cm",
        bbox=CALLOUT_RED, xytext=(-80, -20), arrowprops=ARROW_KW_CURVE)
    # FSM panel
    ax_fsm.text(0.5, 0.5, "FSM DISABLED — no state transitions\nController runs fixed FAST gains throughout",
                transform=ax_fsm.transAxes, fontsize=8,
                ha="center", va="center", bbox=CALLOUT_PROPS, style="italic")


def annotate_sc2(axes, all_r, t, p):
    """Sc2 — FSM Nominal: annotate state transitions and approach time comparison."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    r_d = all_r["D: FSM + PID + Inner Sched."]
    r_a = all_r["A: Initial (RL/Bode)"]

    # Mark each FSM transition on error panel
    mark_fsm_transitions(ax_err, t, r_d.fsm_state, fontsize=5.5)

    # Annotate gain blend at first major transition (FAST→SLOW)
    changes = np.where(np.diff(r_d.fsm_state) != 0)[0]
    if len(changes) > 0:
        t_trans = t[changes[0]]
        y_range = ax_ang.get_ylim()
        ann(ax_ang, t_trans, (r_d.theta[changes[0]]) * 57.3,
            f"Gain blend\n(0.30 s ramp)\nkp_x: 0.80→0.55",
            bbox=CALLOUT_BLUE, xytext=(15, 15), arrowprops=ARROW_KW)

    # Approach time: when did each design first reach e_tip < 5 cm?
    for dname, color, label in [
        ("A: Initial (RL/Bode)", DESIGN_COLORS["A: Initial (RL/Bode)"], "A"),
        ("D: FSM + PID + Inner Sched.", DESIGN_COLORS["D: FSM + PID + Inner Sched."], "D"),
    ]:
        r = all_r[dname]
        e = np.abs((r.x_tip - p.x_fruit) * 100)
        reach = np.where(e < p.d_safe * 100)[0]
        if len(reach):
            t_reach = t[reach[0]]
            e_at = (r.x_tip[reach[0]] - p.x_fruit) * 100
            ax_err.axvline(t_reach, color=color, lw=0.9, ls=":", alpha=0.6)
            ax_err.text(t_reach + 0.1, 3 if label == "A" else -3,
                        f"Design {label}\nreaches safe\nt={t_reach:.1f}s",
                        fontsize=5.5, color=color,
                        bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=color, alpha=0.85))

    # HOLD zone annotation on position panel
    ax_pos.annotate("", xy=(t[-1] * 0.98, p.x_fruit),
                    xytext=(t[-1] * 0.98, p.x_fruit - p.d_safe),
                    arrowprops=dict(arrowstyle="<->", color="#c0392b", lw=1.2))
    ax_pos.text(t[-1] * 0.99, p.x_fruit - p.d_safe / 2,
                f"d_safe\n= {p.d_safe*100:.0f} cm",
                fontsize=6, ha="left", va="center", color="#c0392b")


def annotate_sc3(axes, all_r, t, p, wind_t=6.0, wind_dur=3.0):
    """Sc3/Sc4 — Wind X/Y: annotate spike, recovery, integral steady-state angle."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    r_d  = all_r["D: FSM + PID + Inner Sched."]
    r_a  = all_r["A: Initial (RL/Bode)"]

    # Wind onset marker on all panels
    for ax in [ax_pos, ax_err, ax_ang]:
        ax.axvline(wind_t, color="#e74c3c", lw=1.2, ls="--", alpha=0.8, zorder=4)
        ax.axvspan(wind_t, wind_t + wind_dur, color="#fdecea", alpha=0.18, zorder=0)
    ax_err.text(wind_t + 0.15, ax_err.get_ylim()[0] * 0.85,
                f"Wind ON\n(2 N, {wind_dur:.0f} s)",
                fontsize=6.5, color="#c0392b", va="bottom",
                bbox=CALLOUT_RED)

    wind_end = wind_t + wind_dur
    ax_err.axvline(wind_end, color="#e74c3c", lw=0.9, ls=":", alpha=0.6, zorder=4)
    ax_err.text(wind_end + 0.1, ax_err.get_ylim()[0] * 0.85,
                "Wind\nOFF", fontsize=6, color="#c0392b", va="bottom")

    # Peak error for Design D
    e_d = (r_d.x_tip - p.x_fruit) * 100
    mask_wind = (t >= wind_t) & (t <= wind_t + wind_dur + 4)
    if mask_wind.any():
        idx_pk = np.argmax(np.abs(e_d[mask_wind]))
        sub_t  = t[mask_wind]
        pk_val = e_d[mask_wind][idx_pk]
        ann(ax_err, sub_t[idx_pk], pk_val,
            f"Physics limit\npeak = {abs(pk_val):.1f} cm\n(irreducible: F/m·Δt²/2)",
            bbox=CALLOUT_RED, xytext=(-5, 18), arrowprops=ARROW_KW_CURVE)

    # Integral recovery annotation (D only)
    mask_after = t >= wind_end
    if mask_after.any():
        idx_rec = np.where(mask_after)[0][len(np.where(mask_after)[0]) // 3]
        ann(ax_err, t[idx_rec], e_d[idx_rec],
            f"Integral recovery\nτ_i = 1/ki = {1/0.15:.1f} s\n(Design D only)",
            bbox=CALLOUT_PURPLE, xytext=(5, -20), arrowprops=ARROW_KW_CURVE)

    # Residual for Design A (no integral)
    e_a = (r_a.x_tip - p.x_fruit) * 100
    final_a = np.mean(e_a[-100:])
    ann(ax_err, t[-80], np.mean(e_a[-80:]),
        f"Design A: permanent\n{abs(final_a):.1f} cm drift\n(no integral — can't\nreject DC wind)",
        bbox=CALLOUT_RED, xytext=(-90, 5), arrowprops=ARROW_KW_CURVE)

    # Steady-state pitch angle in HOLD (integral opposing wind)
    theta_d_ss = np.degrees(np.mean(r_d.theta[-100:]))
    ann(ax_ang, t[-80], np.degrees(np.mean(r_d.theta[-80:])),
        f"Steady-state θ ≈ {theta_d_ss:.1f}°\n= integral holding\nagainst 2 N wind\n(F=m·g·tan(θ))",
        bbox=CALLOUT_PURPLE, xytext=(-110, -25), arrowprops=ARROW_KW_CURVE)

    # Backward FSM transition annotation
    fsm = r_d.fsm_state
    backward = np.where(np.diff(fsm) < 0)[0]
    if len(backward):
        t_back = t[backward[0]]
        ann(ax_fsm, t_back, fsm[backward[0]],
            f"Backward FSM transition\n(error > threshold → retreat)",
            bbox=CALLOUT_RED, xytext=(5, 0.4), arrowprops=ARROW_KW)


def annotate_sc5(axes, all_r, t, p, wind_t=6.0):
    """Sc5 — Wind XY diagonal: mark decoupled axes."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    for ax in [ax_pos, ax_err, ax_ang]:
        ax.axvline(wind_t, color="#e74c3c", lw=1.2, ls="--", alpha=0.8, zorder=4)
    ax_err.text(wind_t + 0.2, ax_err.get_ylim()[1] * 0.85,
                "1.5N X + 1.5N Y\n= 2.12N diagonal wind",
                fontsize=6.5, bbox=CALLOUT_RED)
    r_d = all_r["D: FSM + PID + Inner Sched."]
    e_d = (r_d.x_tip - p.x_fruit) * 100
    mask_wind = t >= wind_t
    idx_pk = np.argmax(np.abs(e_d[mask_wind]))
    ann(ax_err, t[mask_wind][idx_pk], e_d[mask_wind][idx_pk],
        f"Peak = {abs(e_d[mask_wind][idx_pk]):.1f} cm\n(smaller than 2N solo\nbecause per-axis wind\nless severe)",
        bbox=CALLOUT_PROPS, xytext=(8, 15), arrowprops=ARROW_KW)
    ax_ang.text(0.02, 0.90, "X (pitch) and Y (roll) controllers\nact independently — no cross-coupling",
                transform=ax_ang.transAxes, fontsize=6.5, va="top", bbox=CALLOUT_BLUE)


def annotate_sc6(axes, all_r, t, p, torque_t=6.0, torque_dur=3.0):
    """Sc6 — Torque disturbance: inner loop rejection speed."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    for ax in [ax_pos, ax_err, ax_ang]:
        ax.axvline(torque_t, color="#7b1fa2", lw=1.2, ls="--", alpha=0.8)
    ax_ang.text(torque_t + 0.15, ax_ang.get_ylim()[1] * 0.80,
                "Torque pulse\n0.3 N·m for 3 s",
                fontsize=6.5, bbox=CALLOUT_PURPLE)

    r_d = all_r["D: FSM + PID + Inner Sched."]
    # Find peak angle spike
    mask = (t >= torque_t) & (t <= torque_t + 2)
    if mask.any():
        theta_deg = np.degrees(r_d.theta[mask])
        idx_pk = np.argmax(np.abs(theta_deg))
        sub_t = t[mask]
        ann(ax_ang, sub_t[idx_pk], theta_deg[idx_pk],
            f"Max angle spike\n{abs(theta_deg[idx_pk]):.1f}°\n(inner kd damps fast\nτ_reject ≈ 0.25 s)",
            bbox=CALLOUT_PURPLE, xytext=(8, -20), arrowprops=ARROW_KW)

    e_d = (r_d.x_tip - p.x_fruit) * 100
    mask_e = (t >= torque_t) & (t <= torque_t + 3)
    if mask_e.any():
        idx_pk2 = np.argmax(np.abs(e_d[mask_e]))
        sub_t2  = t[mask_e]
        ann(ax_err, sub_t2[idx_pk2], e_d[mask_e][idx_pk2],
            f"Outer sees only\n{abs(e_d[mask_e][idx_pk2]):.1f} cm bleed\n(inner shields outer)",
            bbox=CALLOUT_BLUE, xytext=(8, 8), arrowprops=ARROW_KW)


def annotate_sc7(axes, all_r, t, p):
    """Sc7 — Noise + Saturation."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    r_d = all_r["D: FSM + PID + Inner Sched."]
    # Show noise ripple band
    e_d = (r_d.x_tip - p.x_fruit) * 100
    mid = len(e_d) // 2
    ripple = np.std(e_d[mid:mid + 200])
    ann(ax_err, t[mid + 50], e_d[mid + 50],
        f"Noise ripple\nσ ≈ {ripple:.1f} cm\n(pos σ=3mm through\nkp=0.25 → ~0.7 cm)",
        bbox=CALLOUT_PROPS, xytext=(8, 12), arrowprops=ARROW_KW)

    # Saturation check
    theta_max = np.degrees(p.theta_ref_max)
    ax_ang.axhline(theta_max,  color="#e74c3c", lw=1.0, ls="-.", alpha=0.8)
    ax_ang.axhline(-theta_max, color="#e74c3c", lw=1.0, ls="-.", alpha=0.8)
    ax_ang.text(t[10], theta_max + 0.3,
                f"Saturation limit ±{theta_max:.0f}° — if clipped,\nactual torque < commanded",
                fontsize=6, color="#c0392b")

    # Note that no saturation occurs
    if np.max(np.abs(np.degrees(r_d.theta))) < theta_max * 0.9:
        ax_ang.text(0.50, 0.50, "NO SATURATION\n(controller stays within limits)",
                    transform=ax_ang.transAxes, fontsize=8, ha="center", va="center",
                    color="#43a047", fontweight="bold",
                    bbox=dict(boxstyle="round", fc="white", ec="#43a047", alpha=0.8))


def annotate_sc8(axes, all_r, t, p):
    """Sc8 — Arm misalignment: DC bias rejection."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    r_a = all_r["A: Initial (RL/Bode)"]
    r_d = all_r["D: FSM + PID + Inner Sched."]

    e_a = (r_a.x_tip - p.x_fruit) * 100
    e_d = (r_d.x_tip - p.x_fruit) * 100
    bias_a = np.mean(e_a[-100:])
    bias_d = np.mean(e_d[-100:])

    ann(ax_err, t[-100], np.mean(e_a[-100:]),
        f"Design A permanent\nbias = {bias_a:.1f} cm\n(PD gain = 0 at DC\n→ cannot reject offset)",
        bbox=CALLOUT_RED, xytext=(-100, 15), arrowprops=ARROW_KW_CURVE)

    ann(ax_err, t[-80], np.mean(e_d[-80:]),
        f"Design D bias\n≈ {abs(bias_d):.2f} cm\n(integral eliminates\nDC offset: ∫e·dt grows\nuntil offset cancelled)",
        bbox=CALLOUT_PURPLE, xytext=(-110, -25), arrowprops=ARROW_KW_CURVE)

    # show constant bias region
    ax_err.axhspan(bias_a - 0.5, bias_a + 0.5, xmin=0.6, xmax=1.0,
                   color=DESIGN_COLORS["A: Initial (RL/Bode)"], alpha=0.15)
    ax_err.text(t[int(len(t)*0.65)], bias_a + 0.8,
                "Constant mechanical\nbias floor (Design A/B/C)",
                fontsize=5.5, color=DESIGN_COLORS["A: Initial (RL/Bode)"])


def annotate_sc9(axes, all_r, t, p):
    """Sc9 — Arm Mass Mode B: inner scheduling effect."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    r_a = all_r["A: Initial (RL/Bode)"]
    r_d = all_r["D: FSM + PID + Inner Sched."]

    # Angle panel — Design A has sluggish / larger angle swings
    theta_a = np.degrees(r_a.theta)
    theta_d = np.degrees(r_d.theta)

    # Peak angle comparison early in approach
    early = t < 5
    pk_a = np.max(np.abs(theta_a[early]))
    pk_d = np.max(np.abs(theta_d[early]))
    idx_a = np.argmax(np.abs(theta_a[early]))
    idx_d = np.argmax(np.abs(theta_d[early]))

    ann(ax_ang, t[early][idx_a], theta_a[early][idx_a],
        f"Design A peak θ={pk_a:.1f}°\n(inner ωn dropped to\n{8.0/1.2:.1f} rad/s — sluggish\nattitude response)",
        bbox=CALLOUT_RED, xytext=(5, 8), arrowprops=ARROW_KW)
    ann(ax_ang, t[early][idx_d], theta_d[early][idx_d],
        f"Design D peak θ={pk_d:.1f}°\n(kp_θ×α=11.6, kd_θ×α=3.6\n→ ωn = 8 rad/s restored)",
        bbox=CALLOUT_PURPLE, xytext=(5, -22), arrowprops=ARROW_KW)

    # Error panel comparison
    e_a = (r_a.x_tip - p.x_fruit) * 100
    e_d = (r_d.x_tip - p.x_fruit) * 100
    final_a = np.mean(np.abs(e_a[-100:]))
    final_d = np.mean(np.abs(e_d[-100:]))

    ax_err.text(0.05, 0.90,
                f"Arm mass I_eff = 0.181 kg·m² (+45%)\n"
                f"Design A final error: {final_a:.1f} cm\n"
                f"Design D final error: {final_d:.1f} cm (inner scheduling wins)",
                transform=ax_err.transAxes, fontsize=6.5, va="top",
                bbox=CALLOUT_BLUE)


def annotate_sc10(axes, all_r, t, p):
    """Sc10 — Discrete-Time: show Ts effects are invisible."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    r_d = all_r["D: FSM + PID + Inner Sched."]
    e_d = (r_d.x_tip - p.x_fruit) * 100
    final_d = np.mean(np.abs(e_d[-100:]))

    ax_err.text(0.50, 0.85,
                "50 Hz digital control\nPhase lag at ωc: only 1.1°\nResult identical to continuous",
                transform=ax_err.transAxes, fontsize=7, ha="center",
                bbox=CALLOUT_GREEN)

    # Point to a spot showing ZOH staircase in angle
    mid = len(t) // 3
    ann(ax_ang, t[mid], np.degrees(r_d.theta[mid]),
        f"ZOH staircase visible\n(Ts=20ms steps)\nbut ΔPM = 0.36° only",
        bbox=CALLOUT_BLUE, xytext=(8, -18), arrowprops=ARROW_KW)

    ax_ang.text(0.02, 0.08,
                f"Nyquist = 157 rad/s\nωc_outer = 6.3 rad/s\nRatio: 24.9× >> 5× min",
                transform=ax_ang.transAxes, fontsize=6, va="bottom",
                bbox=CALLOUT_GREEN)


def annotate_sc11(axes, all_r, t, p, wind_t=6.0):
    """Sc11 — Worst case: discrete + wind."""
    ax_pos, ax_err, ax_ang, ax_fsm = axes
    for ax in [ax_pos, ax_err, ax_ang]:
        ax.axvline(wind_t, color="#e74c3c", lw=1.3, ls="--", alpha=0.8)
    ax_err.text(wind_t + 0.2, ax_err.get_ylim()[1] * 0.80,
                "WORST CASE\n50 Hz + 2N Wind XY\n(dual stressor)",
                fontsize=7, bbox=CALLOUT_RED, color="#c0392b")

    r_d = all_r["D: FSM + PID + Inner Sched."]
    r_a  = all_r["A: Initial (RL/Bode)"]
    e_d = (r_d.x_tip - p.x_fruit) * 100
    e_a = (r_a.x_tip - p.x_fruit) * 100

    mask = t >= wind_t
    pk_d = np.max(np.abs(e_d[mask]))
    ann(ax_err, t[mask][np.argmax(np.abs(e_d[mask]))], e_d[mask][np.argmax(np.abs(e_d[mask]))],
        f"D peak = {pk_d:.1f} cm\n(same as continuous:\ndigitisation adds nothing)",
        bbox=CALLOUT_PURPLE, xytext=(5, 20), arrowprops=ARROW_KW)

    final_a = np.mean(e_a[-100:])
    ann(ax_err, t[-80], np.mean(e_a[-80:]),
        f"A drifts {abs(final_a):.1f} cm\n(wind + no integral\n= permanent fail)",
        bbox=CALLOUT_RED, xytext=(-90, -5), arrowprops=ARROW_KW_CURVE)


# ─── per-scenario annotation dispatcher ──────────────────────────────────────
ANNOTATORS = {
    0:  annotate_sc1,
    1:  annotate_sc2,
    2:  lambda axes, r, t, p: annotate_sc3(axes, r, t, p, 6.0, 3.0),
    3:  lambda axes, r, t, p: annotate_sc3(axes, r, t, p, 6.0, 3.0),
    4:  annotate_sc5,
    5:  annotate_sc6,
    6:  annotate_sc7,
    7:  annotate_sc8,
    8:  annotate_sc9,
    9:  annotate_sc10,
    10: annotate_sc11,
}


# ─── main figure builder ──────────────────────────────────────────────────────
def build_figure(sc_idx, cfg, all_results, p):
    design_names = list(DESIGNS.keys())
    ref_result = all_results["D: FSM + PID + Inner Sched."][sc_idx]
    t = ref_result.t

    fig = plt.figure(figsize=(14, 11), facecolor=C_BG)
    fig.suptitle(f"Scenario {cfg.name}", fontsize=13, fontweight="bold", y=0.99)

    gs = fig.add_gridspec(4, 1, hspace=0.48, top=0.95, bottom=0.06,
                          left=0.09, right=0.97)
    ax_pos = fig.add_subplot(gs[0])
    ax_err = fig.add_subplot(gs[1], sharex=ax_pos)
    ax_ang = fig.add_subplot(gs[2], sharex=ax_pos)
    ax_fsm = fig.add_subplot(gs[3], sharex=ax_pos)

    axes_map = {d: all_results[d][sc_idx] for d in design_names}

    # ── FSM background tinting ────────────────────────────────────────────────
    for ax in [ax_pos, ax_err, ax_ang]:
        _shade_fsm(ax, ref_result, t)

    # ── Panel 1: Position ─────────────────────────────────────────────────────
    ax_pos.plot(t, ref_result.x_ref, "k--", lw=1.2, label="x_ref (command)", zorder=5)
    ax_pos.axhline(p.x_fruit, color="#e74c3c", lw=0.9, ls=":",
                   label=f"x_fruit = {p.x_fruit:.2f} m  ← target")
    ax_pos.axhspan(p.x_fruit - p.d_safe, p.x_fruit,
                   color="#fdecea", alpha=0.4,
                   label=f"Danger zone  (d_safe = {p.d_safe*100:.0f} cm)")
    for dname in design_names:
        r = axes_map[dname]
        ax_pos.plot(t, r.x, color=DESIGN_COLORS[dname],
                    ls=DESIGN_LS[dname], lw=1.5, label=dname, alpha=0.9)
    _style(ax_pos,
           title="Panel 1 — X Position: drone tracks x_ref → x_fruit",
           ylabel="x [m]")
    ax_pos.legend(fontsize=6.5, ncol=3, loc="lower right", framealpha=0.9)

    # ── Panel 2: Tip error ────────────────────────────────────────────────────
    ax_err.axhspan(-p.d_safe * 100, p.d_safe * 100,
                   color="#e8f4f8", alpha=0.65,
                   label=f"SAFE BAND  ±{p.d_safe*100:.0f} cm  (pass/fail line)")
    ax_err.axhline(0,             color="#c0392b", lw=0.8, ls="--", alpha=0.4)
    ax_err.axhline(-p.d_safe*100, color="#e74c3c", lw=0.9, ls="-.", alpha=0.7)
    ax_err.axhline( p.d_safe*100, color="#e74c3c", lw=0.9, ls="-.", alpha=0.7)
    for dname in design_names:
        r = axes_map[dname]
        e_cm = (r.x_tip - p.x_fruit) * 100
        peak  = np.max(np.abs(e_cm))
        final = np.mean(np.abs(e_cm[-100:]))
        ok    = "✓ PASS" if final < p.d_safe * 100 else "✗ FAIL"
        lbl = f"{dname.split(':')[0]}  peak={peak:.1f} cm  final={final:.1f} cm  {ok}"
        ax_err.plot(t, e_cm, color=DESIGN_COLORS[dname],
                    ls=DESIGN_LS[dname], lw=1.5, label=lbl, alpha=0.9)
    _style(ax_err,
           title="Panel 2 — Tip Error e_tip = x_tip − x_fruit  (0 = perfect alignment)",
           ylabel="e_tip [cm]")
    ax_err.legend(fontsize=6.5, ncol=2, loc="upper right", framealpha=0.9)

    # ── Panel 3: Pitch angle ──────────────────────────────────────────────────
    theta_ref_max_deg = np.degrees(p.theta_ref_max)
    for dname in ["A: Initial (RL/Bode)", "C: Tuned FSM Per-State",
                  "D: FSM + PID + Inner Sched."]:
        r = axes_map[dname]
        ax_ang.plot(t, np.degrees(r.theta),
                    color=DESIGN_COLORS[dname], ls=DESIGN_LS[dname],
                    lw=1.3, label=dname, alpha=0.88)
    ax_ang.axhline( theta_ref_max_deg, color="#7f8c8d", lw=0.9, ls=":",
                    label=f"Saturation ±{theta_ref_max_deg:.0f}°")
    ax_ang.axhline(-theta_ref_max_deg, color="#7f8c8d", lw=0.9, ls=":")
    _style(ax_ang,
           title="Panel 3 — Pitch Angle θ: +ve θ → +x force.  Saturation = actuator limit",
           ylabel="θ [deg]")
    ax_ang.legend(fontsize=6.5, ncol=2, loc="upper right", framealpha=0.9)

    # ── Panel 4: FSM state ────────────────────────────────────────────────────
    r_d = axes_map["D: FSM + PID + Inner Sched."]
    if r_d.fsm_state.max() > 0:
        ax_fsm.step(t, r_d.fsm_state, where="post",
                    color=DESIGN_COLORS["D: FSM + PID + Inner Sched."], lw=1.4)
        for si in range(len(FSM_LABELS)):
            ax_fsm.fill_between(t, r_d.fsm_state, where=r_d.fsm_state == si,
                                color=FSM_COLORS[si], alpha=0.35, step="post")
        patches = [mpatches.Patch(color=FSM_COLORS[i], alpha=0.55,
                                  label=FSM_LABELS[i])
                   for i in range(len(FSM_LABELS))]
        ax_fsm.legend(handles=patches, fontsize=6, ncol=5, loc="upper right",
                      framealpha=0.9)
        ax_fsm.set_yticks(range(len(FSM_LABELS)))
        ax_fsm.set_yticklabels([l.replace("_", "\n") for l in FSM_LABELS],
                                fontsize=5.5)
        ax_fsm.set_ylim(-0.3, len(FSM_LABELS) - 0.5)
    else:
        ax_fsm.text(0.5, 0.5, "FSM disabled — fixed FAST gains throughout",
                    ha="center", va="center", transform=ax_fsm.transAxes,
                    fontsize=10, color="gray", style="italic")

    _style(ax_fsm,
           title="Panel 4 — FSM State (Design D): forward = approaching, backward = retreating",
           xlabel="Time [s]", ylabel="State")

    # hide shared x tick labels
    for ax in [ax_pos, ax_err, ax_ang]:
        plt.setp(ax.get_xticklabels(), visible=False)

    # ── call per-scenario annotator ───────────────────────────────────────────
    # refresh ylims before annotating so vline_label positions work
    fig.canvas.draw()
    if sc_idx in ANNOTATORS:
        try:
            ANNOTATORS[sc_idx]([ax_pos, ax_err, ax_ang, ax_fsm],
                               axes_map, t, p)
        except Exception as ex:
            print(f"    [annotation warning sc{sc_idx+1}]: {ex}")

    return fig


# ─── entry point ──────────────────────────────────────────────────────────────
def main():
    p         = PhysParams()
    scenarios = build_scenarios()

    print("Running all 4 designs × 11 scenarios ...")
    all_results = {}
    for dname, gains in DESIGNS.items():
        if gains is None:
            print(f"  Design D (scheduled) ...")
            all_results[dname] = run_design_with_scheduling(
                _GAINS_D_NOMINAL, _GAINS_D_MODB, scenarios, p)
        else:
            print(f"  {dname} ...")
            all_results[dname] = run_design(gains, scenarios, p)

    print("\nGenerating annotated plots ...")
    for sc_idx, cfg in enumerate(scenarios):
        fig = build_figure(sc_idx, cfg, all_results, p)
        safe = cfg.name.replace(" ", "_").replace("/", "-").replace("+", "plus")
        out  = OUT / f"sc{sc_idx+1:02d}_{safe}.png"
        fig.savefig(out, dpi=130, bbox_inches="tight", facecolor=C_BG)
        plt.close(fig)
        print(f"  Saved: {out.name}")

    print(f"\nAll {len(scenarios)} annotated scenario plots saved to {OUT}/")


if __name__ == "__main__":
    main()
