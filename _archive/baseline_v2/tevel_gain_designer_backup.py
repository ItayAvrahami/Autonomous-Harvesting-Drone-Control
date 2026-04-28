"""tevel_gain_designer.py  (v4)
==============================
Interactive gain design tool — TEVEL drone cascade PD / PID controller.

NEW in v4
---------
* Inner loop tunable: kp_theta, kd_theta sliders + "View Loop: Outer / Inner" toggle
* Bode = magnitude + phase subplots with wc (red dot) and PM (red dot) markers
* Step response fully annotated: Tr(10-90%), Ts(2%), Tp, peak, 2% band lines
* Click Root Locus → nearest kp (outer or inner)
* Click Bode (magnitude panel) → kp for that (ω, dB) point
* White / light theme throughout
"""
from __future__ import annotations

import copy
import sys
import threading
import tkinter as tk
import warnings
from pathlib import Path
from tkinter import ttk
from typing import Optional

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

# Suppress deprecated control-library warnings cleanly
warnings.filterwarnings("ignore", category=FutureWarning, module="control")

try:
    import control
    _HAS_CONTROL = True
except ImportError:
    _HAS_CONTROL = False

sys.path.insert(0, str(Path(__file__).parent))
import tevel_extended_sim as sim
from tevel_extended_sim import GainSet, PhysParams, build_scenarios, run_scenario

# ─── Physical constants ───────────────────────────────────────────────────────
_I          = 0.125
_g          = 9.81
_m          = 2.0
_KP_THETA   = 8.0
_KD_THETA   = 2.5
_OMEGA_INNER_DEFAULT = float(np.sqrt(_KP_THETA / _I))   # 8 rad/s

INNER_FIXED = dict(kp_theta=_KP_THETA, kd_theta=_KD_THETA,
                   kp_phi=_KP_THETA,   kd_phi=_KD_THETA)

FSM_STATE_ORDER = [
    "APPROACH_FAST", "APPROACH_SLOW", "TRANSITION_HOLD",
    "HOLD_NEAR_FRUIT", "ABORT_RETREAT",
]

BASELINE_GAINS: dict[str, GainSet] = {
    "APPROACH_FAST":   GainSet(kp_x=0.80, kd_x=0.90, kp_theta=_KP_THETA, kd_theta=_KD_THETA, kp_y=0.80, kd_y=0.90, kp_phi=_KP_THETA, kd_phi=_KD_THETA),
    "APPROACH_SLOW":   GainSet(kp_x=0.40, kd_x=0.60, kp_theta=_KP_THETA, kd_theta=_KD_THETA, kp_y=0.40, kd_y=0.60, kp_phi=_KP_THETA, kd_phi=_KD_THETA),
    "TRANSITION_HOLD": GainSet(kp_x=0.30, kd_x=0.80, kp_theta=_KP_THETA, kd_theta=_KD_THETA, kp_y=0.30, kd_y=0.80, kp_phi=_KP_THETA, kd_phi=_KD_THETA),
    "HOLD_NEAR_FRUIT": GainSet(kp_x=0.25, kd_x=0.70, kp_theta=_KP_THETA, kd_theta=_KD_THETA, kp_y=0.25, kd_y=0.70, kp_phi=_KP_THETA, kd_phi=_KD_THETA),
    "ABORT_RETREAT":   GainSet(kp_x=0.60, kd_x=0.80, kp_theta=_KP_THETA, kd_theta=_KD_THETA, kp_y=0.60, kd_y=0.80, kp_phi=_KP_THETA, kd_phi=_KD_THETA),
}

STATE_RANGES = {
    "APPROACH_FAST":   {"kp_x": (0.20, 3.0), "kd_x": (0.20, 3.0), "ki_x": (0.0, 2.0)},
    "APPROACH_SLOW":   {"kp_x": (0.10, 1.5), "kd_x": (0.10, 1.5), "ki_x": (0.0, 2.0)},
    "TRANSITION_HOLD": {"kp_x": (0.10, 1.5), "kd_x": (0.10, 2.0), "ki_x": (0.0, 2.0)},
    "HOLD_NEAR_FRUIT": {"kp_x": (0.05, 1.0), "kd_x": (0.05, 1.5), "ki_x": (0.0, 2.0)},
    "ABORT_RETREAT":   {"kp_x": (0.10, 2.0), "kd_x": (0.10, 2.0), "ki_x": (0.0, 2.0)},
}

ALL_SCENARIOS = build_scenarios()

# ─── Colour palette (light / clean) ──────────────────────────────────────────
C = {
    "bg":        "#f5f5f5",
    "bg_panel":  "#ffffff",
    "border":    "#d0d0d0",
    "text":      "#1a1a1a",
    "text_dim":  "#666666",
    "accent":    "#2271b3",
    "green":     "#2d862d",
    "orange":    "#c87000",
    "red":       "#c0392b",
    "locus":     "#2271b3",
    "locus_un":  "#b0c8e0",
    "pole_sel":  "#c0392b",
    "zero_clr":  "#2d862d",
    "bode_mag":  "#2271b3",
    "bode_ph":   "#e87722",
    "step_line": "#2271b3",
    "tr_color":  "#2d862d",
    "ts_color":  "#7b2d8b",
    "tp_color":  "#c0392b",
}

# ─── Cascade / physics helpers ────────────────────────────────────────────────

def omega_inner_from_kp(kp_theta: float) -> float:
    return float(np.sqrt(abs(kp_theta) / _I))

def outer_bw(kp_x: float) -> float:
    return float(np.sqrt(abs(kp_x) * _g))

def sep_ratio(kp_x: float, kp_theta: float) -> float:
    oi = omega_inner_from_kp(kp_theta)
    oo = outer_bw(kp_x)
    return oi / oo if oo > 0 else float("inf")

def wind_ess(kp_x: float, f: float = 2.0) -> float:
    return f / (_m * _g * kp_x) if kp_x > 0 else float("inf")

# ─── Transfer-function builders ───────────────────────────────────────────────

def _outer_ol(kp: float, kd: float, ki: float = 0.0):
    G = control.tf([_g], [1, 0, 0])
    C = control.tf([kd, kp, ki], [1, 0]) if ki else control.tf([kd, kp], [1])
    return C * G

def _inner_ol(kp_th: float, kd_th: float):
    return control.tf([kd_th, kp_th], [1]) * control.tf([1], [_I, 0, 0])

# ─── Click helpers ────────────────────────────────────────────────────────────
# The RL is now plotted by sweeping scalar K on the FIXED OL structure.
# So clicking finds the K (scalar multiplier) whose CL pole is nearest,
# then maps K back to kp via:  kp_new = K * kp_current

def _rl_find_K_scalar(sigma: float, omega: float, ol_fixed) -> float:
    """Find scalar K so that CL poles of K*ol_fixed are nearest to click."""
    clicked = complex(sigma, omega)
    K_sweep = np.linspace(0.01, 8.0, 800)
    best_K, best_d = 1.0, float("inf")
    for K in K_sweep:
        try:
            for p in control.poles(control.feedback(K * ol_fixed)):
                d = abs(p - clicked)
                if d < best_d:
                    best_d, best_K = d, K
        except Exception:
            pass
    return float(best_K)

def _rl_find_kp(sigma: float, omega: float, kd: float, ki: float,
                lo: float, hi: float, builder, kp_cur: float) -> float:
    ol_fixed = builder(kp_cur, kd, ki)
    K = _rl_find_K_scalar(sigma, omega, ol_fixed)
    return float(np.clip(K * kp_cur, lo, hi))

def _rl_find_kp_inner(sigma: float, omega: float, kd_th: float,
                       lo: float, hi: float, kp_cur: float) -> float:
    ol_fixed = _inner_ol(kp_cur, kd_th)
    K = _rl_find_K_scalar(sigma, omega, ol_fixed)
    return float(np.clip(K * kp_cur, lo, hi))

def _bode_find_kp(omega_c: float, db_target: float,
                   kd: float, ki: float, lo: float, hi: float) -> Optional[float]:
    """Find kp so that |OL(j*omega_c)| = 10^(db_target/20).  PD closed form."""
    if omega_c <= 0:
        return None
    mt = 10 ** (db_target / 20.0)
    if ki == 0:
        disc = (mt * omega_c ** 2 / _g) ** 2 - (kd * omega_c) ** 2
        if disc < 0:
            return None
        return float(np.clip(np.sqrt(disc), lo, hi))
    # PID: numeric
    s = 1j * omega_c
    kp_sw = np.linspace(max(lo, 1e-3), hi, 800)
    mags = np.abs([(kd * s ** 2 + k * s + ki) * _g / s ** 3 for k in kp_sw])
    return float(np.clip(kp_sw[int(np.argmin(np.abs(mags - mt)))], lo, hi))

def _bode_find_kp_inner(omega_c: float, db_target: float,
                         kd_th: float, lo: float, hi: float) -> Optional[float]:
    if omega_c <= 0:
        return None
    mt = 10 ** (db_target / 20.0)
    disc = (mt * _I * omega_c ** 2) ** 2 - (kd_th * omega_c) ** 2
    if disc < 0:
        return None
    return float(np.clip(np.sqrt(disc), lo, hi))

# ─── Plot helpers (module-level, reusable) ────────────────────────────────────

def _apply_ax_style(ax):
    ax.set_facecolor("white")
    ax.grid(True, color="#e0e0e0", linewidth=0.6)
    ax.tick_params(colors="#444444", labelsize=8)
    for sp in ax.spines.values():
        sp.set_color("#aaaaaa")
        sp.set_linewidth(0.8)


def plot_root_locus(ax, kp: float, kd: float, ki: float,
                    lo: float, hi: float, builder, label_gain: str = "kp") -> None:
    """
    Draw root locus by sweeping a scalar K over the FIXED OL structure
    defined at (kp, kd, ki).  Operating point (K=1) is marked with × for
    CL poles and ○ for OL zeros — same style as the reference image.
    """
    try:
        # Fixed OL structure at current gains — K is the scalar multiplier
        ol_fixed = builder(kp, kd, ki)

        # ── Locus curves via control.root_locus ──────────────────────────────
        # kvect spans from near-zero to 4× (so we see where locus goes)
        kvect = np.linspace(0.001, 4.0, 1000)
        rlist, klist = control.root_locus(ol_fixed, gains=kvect, plot=False)
        # rlist shape: (n_K, n_poles) — each column is a branch
        n_branches = rlist.shape[1]
        for b in range(n_branches):
            branch = rlist[:, b]
            # split at RHP for colouring
            real_parts = branch.real
            for i in range(len(branch) - 1):
                seg_col = C["locus_un"] if real_parts[i] > 0 else C["locus"]
                ax.plot([branch[i].real, branch[i+1].real],
                        [branch[i].imag, branch[i+1].imag],
                        color=seg_col, linewidth=1.8, alpha=0.85, zorder=2)

        # ── Operating point: CL poles at K=1 (i.e. the actual gains) ─────────
        cl_poles = control.poles(control.feedback(ol_fixed))
        ol_zeros = control.zeros(ol_fixed)
        for p in cl_poles:
            col = C["red"] if p.real > 0 else C["pole_sel"]
            ax.plot(p.real, p.imag, "x", color=col,
                    markersize=12, mew=2.5, zorder=6,
                    label=f"{label_gain} = {kp:.3f}")
        for z in ol_zeros:
            ax.plot(z.real, z.imag, "o", color=C["locus"],
                    markersize=8, mfc="none", mew=2.0, zorder=5)

        # OL poles (open squares at origin / plant poles)
        ol_poles = control.poles(ol_fixed)
        for p in ol_poles:
            ax.plot(p.real, p.imag, "x", color="#888888",
                    markersize=9, mew=1.5, zorder=4, alpha=0.5)

    except Exception as e:
        ax.text(0.5, 0.5, f"RL error:\n{e}", ha="center", va="center",
                transform=ax.transAxes, color=C["red"], fontsize=8)

    ax.axvline(0, color="#bbbbbb", linewidth=0.8, linestyle="--", zorder=1)
    ax.axhline(0, color="#dddddd", linewidth=0.5, zorder=1)
    ax.set_xlim(-40, 3)
    ax.set_xlabel("Real", fontsize=9)
    ax.set_ylabel("Imag", fontsize=9)
    ax.legend(fontsize=7, loc="upper left", framealpha=0.85)
    _apply_ax_style(ax)


def plot_bode(ax_mag, ax_ph, kp: float, kd: float, ki: float,
              omega_i: float, builder, loop_label: str = "OL") -> None:
    """Two-panel Bode (magnitude + phase) with wc and PM markers."""
    omega = np.logspace(-2, 2, 600)
    s     = 1j * omega
    try:
        ol  = builder(kp, kd, ki)
        num = np.array(ol.num[0][0], dtype=float)
        den = np.array(ol.den[0][0], dtype=float)
        H   = np.polyval(num, s) / np.polyval(den, s)
    except Exception as e:
        for ax in (ax_mag, ax_ph):
            ax.text(0.5, 0.5, str(e), ha="center", va="center",
                    transform=ax.transAxes, color=C["red"], fontsize=8)
        return

    mag_db = 20 * np.log10(np.abs(H) + 1e-12)
    phase  = np.degrees(np.unwrap(np.angle(H)))

    # ── Magnitude ────────────────────────────────────────────────────────────
    ax_mag.semilogx(omega, mag_db, color=C["bode_mag"], linewidth=2.0,
                    label=f"|{loop_label}(jω)|")
    ax_mag.axhline(0, color="#999999", linewidth=0.8, linestyle="--")
    ax_mag.axvline(omega_i, color=C["red"], linewidth=1.0,
                   linestyle="-.", alpha=0.7, label=f"ω_inner={omega_i:.1f}")
    ax_mag.set_ylabel("Magnitude [dB]", fontsize=9)
    ax_mag.legend(fontsize=7, loc="upper right", framealpha=0.85)
    _apply_ax_style(ax_mag)

    # ── Phase ─────────────────────────────────────────────────────────────────
    ax_ph.semilogx(omega, phase, color=C["bode_ph"], linewidth=2.0,
                   label=f"∠{loop_label}(jω)")
    ax_ph.axhline(-180, color="#999999", linewidth=0.8, linestyle="--")
    ax_ph.set_xlabel("Frequency [rad/s]", fontsize=9)
    ax_ph.set_ylabel("Phase [deg]", fontsize=9)
    _apply_ax_style(ax_ph)

    # ── Gain-crossover + PM markers ───────────────────────────────────────────
    try:
        gm, pm, wpc, wgc = control.margin(ol)
        if wgc and np.isfinite(wgc) and wgc > 0:
            # Interpolate mag and phase at wgc
            mag_at_wgc = float(np.interp(wgc, omega, mag_db))
            ph_at_wgc  = float(np.interp(wgc, omega, phase))

            # Red dot on magnitude at 0 dB crossing
            ax_mag.plot(wgc, mag_at_wgc, "o", color=C["red"],
                        markersize=8, zorder=6)
            ax_mag.annotate(f"wc={wgc:.2f}",
                            xy=(wgc, mag_at_wgc),
                            xytext=(wgc * 1.3, mag_at_wgc + 6),
                            fontsize=8, color=C["text"],
                            arrowprops=dict(arrowstyle="-", color="#aaaaaa",
                                            lw=0.8))

            # Red dot on phase at same frequency
            ax_ph.plot(wgc, ph_at_wgc, "o", color=C["red"],
                       markersize=8, zorder=6)
            pm_display = pm if pm > 0 else pm + 360
            ax_ph.annotate(f"PM={pm_display:.1f}°",
                           xy=(wgc, ph_at_wgc),
                           xytext=(wgc * 1.3, ph_at_wgc + 15),
                           fontsize=8, color=C["text"],
                           arrowprops=dict(arrowstyle="-", color="#aaaaaa",
                                           lw=0.8))
        if wpc and np.isfinite(wpc) and wpc > 0 and np.isfinite(gm) and gm > 0:
            gm_db = 20 * np.log10(gm)
            mag_at_wpc = float(np.interp(wpc, omega, mag_db))
            ax_mag.axvline(wpc, color=C["orange"], linewidth=0.8,
                           linestyle=":", alpha=0.8,
                           label=f"GM={gm_db:.1f} dB")
    except Exception:
        pass

    ax_ph.legend(fontsize=7, loc="lower right", framealpha=0.85)


def plot_step(ax, kp: float, kd: float, ki: float,
              builder, t_end: float = 6.0, y_label: str = "x_tip / x_ref") -> None:
    """Step response with Tr, Ts, Tp, overshoot all marked."""
    try:
        cl = control.feedback(builder(kp, kd, ki))
        t  = np.linspace(0, t_end, 800)
        t_out, y = control.step_response(cl, T=t)
    except Exception as e:
        ax.text(0.5, 0.5, str(e), ha="center", va="center",
                transform=ax.transAxes, color=C["red"], fontsize=8)
        _apply_ax_style(ax)
        return

    ax.plot(t_out, y, color=C["step_line"], linewidth=2.0, label="response", zorder=4)
    ax.axhline(1.0, color="#333333", linewidth=1.0, linestyle="--",
               label="target", zorder=3)

    metrics = {}

    if len(y) > 20:
        # 2% settling band
        band = 0.02
        ax.axhline(1 + band, color=C["ts_color"], linewidth=0.8,
                   linestyle="--", alpha=0.7, label="2% band")
        ax.axhline(1 - band, color=C["ts_color"], linewidth=0.8,
                   linestyle="--", alpha=0.7)
        ax.axhline(0.10, color="#bbbbbb", linewidth=0.5, linestyle=":")
        ax.axhline(0.90, color="#bbbbbb", linewidth=0.5, linestyle=":")

        # Rise time Tr (10% → 90%)
        i10 = np.where(y >= 0.10)[0]
        i90 = np.where(y >= 0.90)[0]
        if len(i10) and len(i90):
            t10, t90 = t_out[i10[0]], t_out[i90[0]]
            tr = t90 - t10
            metrics["Tr"] = tr
            for ti, yi, lbl in [(t10, y[i10[0]], "10%"), (t90, y[i90[0]], "90%")]:
                ax.plot(ti, yi, "o", color=C["tr_color"], markersize=7, zorder=6)
                ax.annotate(lbl, xy=(ti, yi), xytext=(ti + 0.15, yi - 0.06),
                            fontsize=7, color=C["tr_color"])

        # Settling time Ts (last exit of 2% band)
        outside = np.where(np.abs(y - 1.0) > band)[0]
        if len(outside):
            ts = t_out[outside[-1]]
            metrics["Ts"] = ts
            ax.axvline(ts, color=C["ts_color"], linewidth=1.2,
                       linestyle="--", alpha=0.9, zorder=5)
            ax.text(ts + 0.05, 0.55, f"Settling Ts={ts:.3f}s",
                    color=C["ts_color"], fontsize=7, zorder=7)

        # Peak (overshoot)
        i_peak = int(np.argmax(y))
        tp      = t_out[i_peak]
        yp      = y[i_peak]
        os_pct  = max(0.0, (yp - 1.0) * 100)
        metrics["Tp"] = tp
        metrics["OS"] = os_pct
        ax.plot(tp, yp, "o", color=C["tp_color"], markersize=8, zorder=6)
        ax.annotate(f"Peak @ Tp={tp:.3f}s",
                    xy=(tp, yp), xytext=(tp + 0.2, yp + 0.03),
                    fontsize=7, color=C["tp_color"],
                    arrowprops=dict(arrowstyle="-", color="#aaaaaa", lw=0.7))

        # Metrics text box (top-left)
        tr_txt = f"Tr(10-90%) = {metrics.get('Tr', float('nan')):.3f}s\n"
        tp_txt = f"Tp = {metrics.get('Tp', float('nan')):.3f}s\n"
        ts_txt = f"Ts(2%) = {metrics.get('Ts', float('nan')):.3f}s\n"
        os_txt = f"Overshoot = {metrics.get('OS', 0.0):.3f}%"
        ax.text(0.02, 0.97, tr_txt + tp_txt + ts_txt + os_txt,
                transform=ax.transAxes, fontsize=7,
                va="top", ha="left", color=C["text"],
                bbox=dict(facecolor="white", edgecolor=C["border"],
                          alpha=0.9, pad=4, boxstyle="round,pad=0.3"))

    ax.set_xlabel("Time [s]", fontsize=9)
    ax.set_ylabel(y_label, fontsize=9)
    ax.legend(fontsize=7, loc="lower right", framealpha=0.85)
    _apply_ax_style(ax)


def _simulate_cascade_wind(kp_x: float, kd_x: float, ki_x: float,
                            kp_th: float, kd_th: float,
                            I: float = 0.125, F_wind: float = 1.5,
                            m: float = 2.0, t_end: float = 10.0,
                            N: int = 1200):
    """Euler integration of cascade PD/PID under a constant wind step at t=t_end/2.

    State vector: [x, xdot, theta, thetadot, integ_e_x]
    Returns (t_arr, x_arr) — position time-history.
    Wind (force F_wind in N) is applied at the midpoint and held until t_end.
    """
    g   = 9.81
    dt  = t_end / N
    t_w = t_end / 2.0   # wind onset time

    x = xdot = theta = thetadot = integ_e = 0.0
    x_ref = 1.0   # unit step reference (same as plot_step)

    t_arr = np.zeros(N + 1)
    x_arr = np.zeros(N + 1)

    for k in range(N):
        t_k = k * dt
        F_w = F_wind if t_k >= t_w else 0.0

        e_x       = x_ref - x
        integ_e  += e_x * dt
        theta_ref = kp_x * e_x - kd_x * xdot + ki_x * integ_e
        theta_ref = max(-0.35, min(0.35, theta_ref))   # mild saturation

        e_th      = theta_ref - theta
        tau       = kp_th * e_th - kd_th * thetadot

        theta_ddot = tau / I
        x_ddot     = g * theta + F_w / m

        x        += xdot     * dt
        xdot     += x_ddot   * dt
        theta    += thetadot * dt
        thetadot += theta_ddot * dt

        t_arr[k] = t_k
        x_arr[k] = x

    t_arr[N] = N * dt
    x_arr[N] = x
    return t_arr, x_arr

class GainDesigner(tk.Tk):

    def __init__(self) -> None:
        super().__init__()
        self.title("TEVEL Gain Designer  v4  —  Cascade PD / PID")
        self.geometry("1440x900")
        self.configure(bg=C["bg"])
        self.resizable(True, True)

        # state
        self._gains = {
            s: {"kp_x": BASELINE_GAINS[s].kp_x,
                "kd_x": BASELINE_GAINS[s].kd_x,
                "ki_x": 0.0}
            for s in FSM_STATE_ORDER
        }
        self._inner = {"kp_theta": _KP_THETA, "kd_theta": _KD_THETA}

        self._state_var  = tk.StringVar(value="HOLD_NEAR_FRUIT")
        self._ctrl_var   = tk.StringVar(value="PD")
        self._loop_var   = tk.StringVar(value="Outer")
        self._status_var = tk.StringVar(value="Ready — click Root Locus or Bode to tune")
        self._sim_running  = False
        self._updating_state = False   # guard: block _on_slider during state switch
        self._wind_var   = tk.BooleanVar(value=False)   # wind disturbance overlay toggle

        self._sv: dict[str, tk.StringVar] = {}   # entry string vars
        self._sl: dict[str, tk.Widget]    = {}   # entry widgets (alias for _sw)
        self._sw: dict[str, tk.Entry]     = {}   # entry widgets
        self._ranges: dict[str, tuple]    = {}   # (lo, hi) per param

        self._build_style()
        self._build_ui()
        self._refresh()

    # ── Style ──────────────────────────────────────────────────────────────────

    def _build_style(self) -> None:
        st = ttk.Style(self)
        st.theme_use("clam")
        bg, bg2 = C["bg"], C["bg_panel"]
        st.configure("TFrame",       background=bg)
        st.configure("TLabel",       background=bg,  foreground=C["text"])
        st.configure("TButton",      background=bg2, foreground=C["text"],
                     relief="flat",  borderwidth=1)
        st.map("TButton",            background=[("active", C["border"])])
        st.configure("TCombobox",    fieldbackground=bg2, foreground=C["text"])
        st.configure("TScale",       background=bg, troughcolor=C["border"])
        st.configure("TRadiobutton", background=bg, foreground=C["text"])
        st.configure("TSeparator",   background=C["border"])
        st.configure("H.TLabel", background=bg, foreground=C["accent"],
                     font=("Segoe UI", 10, "bold"))

    # ── UI layout ─────────────────────────────────────────────────────────────

    def _build_ui(self) -> None:
        # ── Top bar ───────────────────────────────────────────────────────────
        top = ttk.Frame(self)
        top.pack(side=tk.TOP, fill=tk.X, padx=10, pady=(8, 2))

        ttk.Label(top, text="FSM State:", style="H.TLabel").pack(side=tk.LEFT)
        cb = ttk.Combobox(top, textvariable=self._state_var,
                          values=FSM_STATE_ORDER, width=18, state="readonly")
        cb.pack(side=tk.LEFT, padx=(4, 16))
        cb.bind("<<ComboboxSelected>>", lambda _: self._on_state_change())

        ttk.Label(top, text="Controller:", style="H.TLabel").pack(side=tk.LEFT)
        for lbl, val in [("PD", "PD"), ("PID", "PID")]:
            ttk.Radiobutton(top, text=lbl, variable=self._ctrl_var, value=val,
                            command=self._on_ctrl_change).pack(side=tk.LEFT, padx=2)

        ttk.Separator(top, orient=tk.VERTICAL).pack(
            side=tk.LEFT, fill=tk.Y, padx=14, pady=3)

        ttk.Label(top, text="View Loop:", style="H.TLabel").pack(side=tk.LEFT)
        for lbl, val in [("Outer", "Outer"), ("Inner (attitude)", "Inner")]:
            ttk.Radiobutton(top, text=lbl, variable=self._loop_var, value=val,
                            command=self._refresh).pack(side=tk.LEFT, padx=2)

        self._bw_lbl = ttk.Label(top, text="", foreground=C["text_dim"],
                                  font=("Consolas", 9))
        self._bw_lbl.pack(side=tk.LEFT, padx=18)

        # ── Body ──────────────────────────────────────────────────────────────
        body = ttk.Frame(self)
        body.pack(side=tk.TOP, fill=tk.BOTH, expand=True, padx=10, pady=4)

        left = ttk.Frame(body, width=250)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        left.pack_propagate(False)
        self._build_left(left)

        right = ttk.Frame(body)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self._build_plots(right)

        # ── Action bar ────────────────────────────────────────────────────────
        act = ttk.Frame(self)
        act.pack(side=tk.TOP, fill=tk.X, padx=10, pady=4)

        for txt, cmd in [("▶  Run All Scenarios",        self._run_scenarios),
                          ("🎬  Visualize with Gains",    self._launch_visualizer),
                          ("⟳  Reset State",              self._reset_state),
                          ("⟳  Reset All",                self._reset_all)]:
            ttk.Button(act, text=txt, command=cmd).pack(side=tk.LEFT, padx=4)

        ttk.Separator(act, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6, pady=2)
        ttk.Checkbutton(act, text="🌬  Wind Disturbance Overlay",
                         variable=self._wind_var,
                         command=self._refresh).pack(side=tk.LEFT, padx=4)

        self._status_lbl = tk.Label(act, textvariable=self._status_var,
                                     bg=C["bg"], fg=C["text_dim"],
                                     font=("Segoe UI", 9), anchor=tk.W)
        self._status_lbl.pack(side=tk.LEFT, padx=12, fill=tk.X, expand=True)

        # ── Transfer-function display ─────────────────────────────────────────
        self._build_tf_panel()

        # ── Results table ─────────────────────────────────────────────────────
        self._build_table()

    def _build_left(self, parent: ttk.Frame) -> None:
        # ── Outer-loop gains ──────────────────────────────────────────────────
        ttk.Label(parent, text="Outer-Loop Gains", style="H.TLabel").pack(
            anchor=tk.W, pady=(6, 4))

        for param, label, fg in [
            ("kp_x", "kp  (position)", C["accent"]),
            ("kd_x", "kd  (velocity)", C["text_dim"]),
            ("ki_x", "ki  (integral) ", C["orange"]),
        ]:
            lo, hi = STATE_RANGES["HOLD_NEAR_FRUIT"][param]
            init   = (getattr(BASELINE_GAINS["HOLD_NEAR_FRUIT"], param, 0.0)
                      if param != "ki_x" else 0.0)
            self._make_slider(parent, param, label, fg, lo, hi, init,
                              lambda _, p=param: self._on_slider(p))

        # ki slider is active — integral gain is live in the sim

        ttk.Separator(parent, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=8)

        # ── Inner-loop gains ──────────────────────────────────────────────────
        ttk.Label(parent, text="Inner-Loop Gains (attitude)", style="H.TLabel").pack(
            anchor=tk.W, pady=(0, 4))

        for param, label, fg, lo, hi, init in [
            ("kp_theta", "kp_θ (stiffness)", C["accent"],   1.0, 30.0, _KP_THETA),
            ("kd_theta", "kd_θ  (damping) ", C["text_dim"], 0.1, 10.0, _KD_THETA),
        ]:
            self._make_slider(parent, param, label, fg, lo, hi, init,
                              lambda _, p=param: self._on_inner_slider(p))

        self._omega_lbl = tk.Label(
            parent,
            text=f"ω_inner = {omega_inner_from_kp(_KP_THETA):.1f} rad/s",
            bg=C["bg"], fg=C["accent"], font=("Consolas", 9, "bold"))
        self._omega_lbl.pack(anchor=tk.W, pady=(4, 0))

        ttk.Separator(parent, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=8)

        # ── Cascade analysis panel ────────────────────────────────────────────
        ttk.Label(parent, text="Cascade Analysis", style="H.TLabel").pack(
            anchor=tk.W, pady=(0, 4))

        self._cascade_rows: list[tuple[tk.Label, tk.Label]] = []
        for _ in range(8):
            row = ttk.Frame(parent)
            row.pack(fill=tk.X, pady=1)
            lk = tk.Label(row, width=14, anchor=tk.W, bg=C["bg"],
                          fg=C["text_dim"], font=("Consolas", 8))
            lv = tk.Label(row, width=14, anchor=tk.W, bg=C["bg"],
                          fg=C["text"],   font=("Consolas", 8, "bold"))
            lk.pack(side=tk.LEFT)
            lv.pack(side=tk.LEFT)
            self._cascade_rows.append((lk, lv))

        ttk.Separator(parent, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=6)

        ttk.Label(parent, text="All states  kp / kd", style="H.TLabel").pack(
            anchor=tk.W)
        self._states_txt = tk.Text(parent, height=6, width=28,
                                    bg=C["bg_panel"], fg=C["text"],
                                    font=("Consolas", 8), bd=1, relief="flat",
                                    state=tk.DISABLED,
                                    highlightthickness=1,
                                    highlightbackground=C["border"])
        self._states_txt.pack(fill=tk.X, padx=2)

    def _make_slider(self, parent, param, label_text, fg,
                     lo, hi, init, cmd) -> None:
        """Entry-based gain input: type a number, press Enter (or Tab/click away)."""
        outer = ttk.Frame(parent)
        outer.pack(fill=tk.X, pady=4)
        row = ttk.Frame(outer)
        row.pack(fill=tk.X)
        tk.Label(row, text=label_text, width=17, anchor=tk.W,
                 bg=C["bg"], fg=fg, font=("Consolas", 9, "bold")).pack(side=tk.LEFT)
        # Range hint on the right
        rng_lbl = tk.Label(row, text=f"[{lo:.2f} – {hi:.2f}]", width=14,
                           anchor=tk.E, bg=C["bg"], fg=C["text_dim"],
                           font=("Consolas", 8))
        rng_lbl.pack(side=tk.RIGHT)

        sv = tk.StringVar(value=f"{init:.3f}")

        def _apply(event=None, _p=param, _lo=lo, _hi=hi):
            # Use current-state range if this is an outer param
            state = self._state_var.get()
            if _p in STATE_RANGES.get(state, {}):
                cur_lo, cur_hi = STATE_RANGES[state][_p]
            else:
                cur_lo, cur_hi = _lo, _hi
            try:
                val = float(sv.get())
                val = float(np.clip(val, cur_lo, cur_hi))
            except (ValueError, tk.TclError):
                val = float(np.clip(_lo, cur_lo, cur_hi))
            sv.set(f"{val:.3f}")
            cmd(None)

        ent = tk.Entry(outer, textvariable=sv, width=10,
                       bg="white", fg="#222222", font=("Consolas", 10, "bold"),
                       relief="solid", bd=1, justify=tk.CENTER)
        ent.pack(fill=tk.X, padx=2, pady=1)
        ent.bind("<Return>",   _apply)
        ent.bind("<KP_Enter>", _apply)
        ent.bind("<FocusOut>", _apply)

        self._sv[param]     = sv
        self._sl[param]     = ent
        self._sw[param]     = ent
        self._ranges[param] = (lo, hi)

    def _build_plots(self, parent: ttk.Frame) -> None:
        plt.rcParams.update({
            "axes.facecolor":   "white",
            "figure.facecolor": C["bg"],
            "axes.grid":        True,
            "grid.color":       "#e0e0e0",
            "grid.linewidth":   0.6,
            "axes.titlesize":   9,
            "axes.labelsize":   9,
        })

        # Figure with custom GridSpec: left col = RL + step, right col = Bode (mag+ph)
        self._fig = plt.figure(figsize=(13, 5.0), facecolor=C["bg"])
        gs = gridspec.GridSpec(2, 3, figure=self._fig,
                               hspace=0.45, wspace=0.35,
                               left=0.06, right=0.98,
                               top=0.94, bottom=0.10)

        self._ax_rl   = self._fig.add_subplot(gs[:, 0])    # root locus (full height)
        self._ax_bmag = self._fig.add_subplot(gs[0, 1])    # Bode magnitude
        self._ax_bph  = self._fig.add_subplot(gs[1, 1],    # Bode phase (shared x)
                                               sharex=self._ax_bmag)
        self._ax_step = self._fig.add_subplot(gs[:, 2])    # step response (full height)

        canvas = FigureCanvasTkAgg(self._fig, master=parent)
        canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self._canvas = canvas
        self._fig.canvas.mpl_connect("button_press_event", self._on_click)

        tk.Label(parent,
                 text="💡 Click Root Locus → set kp    Click Bode magnitude → set kp at that (ω, dB) point",
                 bg=C["bg"], fg=C["text_dim"], font=("Segoe UI", 8)
                 ).pack(anchor=tk.W, padx=4, pady=(0, 2))

    def _build_tf_panel(self) -> None:
        """Compact strip showing OL and CL transfer functions as formatted text."""
        outer = tk.Frame(self, bg=C["bg_panel"],
                         highlightbackground=C["border"],
                         highlightthickness=1)
        outer.pack(side=tk.TOP, fill=tk.X, padx=10, pady=(0, 4))

        tk.Label(outer, text="Transfer Functions",
                 bg=C["bg_panel"], fg=C["accent"],
                 font=("Segoe UI", 8, "bold")).pack(side=tk.LEFT, padx=(8, 16))

        # OL column
        ol_frame = tk.Frame(outer, bg=C["bg_panel"])
        ol_frame.pack(side=tk.LEFT, padx=(0, 20))
        tk.Label(ol_frame, text="Open-Loop  C(s)·G(s)",
                 bg=C["bg_panel"], fg=C["text_dim"],
                 font=("Segoe UI", 7)).pack(anchor=tk.W)
        self._tf_ol_num = tk.Label(ol_frame, text="", bg=C["bg_panel"],
                                    fg=C["bode_mag"],
                                    font=("Consolas", 9, "bold"))
        self._tf_ol_num.pack(anchor=tk.W)
        tk.Frame(ol_frame, bg=C["accent"], height=1).pack(fill=tk.X, pady=1)
        self._tf_ol_den = tk.Label(ol_frame, text="", bg=C["bg_panel"],
                                    fg=C["bode_mag"],
                                    font=("Consolas", 9, "bold"))
        self._tf_ol_den.pack(anchor=tk.W)

        tk.Frame(outer, bg=C["border"], width=1).pack(
            side=tk.LEFT, fill=tk.Y, padx=10, pady=4)

        # CL column
        cl_frame = tk.Frame(outer, bg=C["bg_panel"])
        cl_frame.pack(side=tk.LEFT)
        tk.Label(cl_frame, text="Closed-Loop  T(s) = OL/(1+OL)",
                 bg=C["bg_panel"], fg=C["text_dim"],
                 font=("Segoe UI", 7)).pack(anchor=tk.W)
        self._tf_cl_num = tk.Label(cl_frame, text="", bg=C["bg_panel"],
                                    fg=C["step_line"],
                                    font=("Consolas", 9, "bold"))
        self._tf_cl_num.pack(anchor=tk.W)
        tk.Frame(cl_frame, bg=C["accent"], height=1).pack(fill=tk.X, pady=1)
        self._tf_cl_den = tk.Label(cl_frame, text="", bg=C["bg_panel"],
                                    fg=C["step_line"],
                                    font=("Consolas", 9, "bold"))
        self._tf_cl_den.pack(anchor=tk.W)

        # Poles / zeros info
        tk.Frame(outer, bg=C["border"], width=1).pack(
            side=tk.LEFT, fill=tk.Y, padx=10, pady=4)
        info_frame = tk.Frame(outer, bg=C["bg_panel"])
        info_frame.pack(side=tk.LEFT)
        tk.Label(info_frame, text="CL Poles",
                 bg=C["bg_panel"], fg=C["text_dim"],
                 font=("Segoe UI", 7)).pack(anchor=tk.W)
        self._tf_poles_lbl = tk.Label(info_frame, text="", bg=C["bg_panel"],
                                       fg=C["pole_sel"],
                                       font=("Consolas", 8))
        self._tf_poles_lbl.pack(anchor=tk.W)

    def _update_tf_display(self, kp: float, kd: float, ki: float,
                            show_inner: bool) -> None:
        """Recompute and display OL / CL TF strings for current gains."""
        g = _g   # gravity shorthand

        if show_inner:
            # ── Inner PD ──────────────────────────────────────────────────────
            # OL = (kd·s + kp) / (I·s²)
            ol_num = f"  {kd:.3f}s + {kp:.3f}"
            ol_den = f"  {_I:.3f}·s²"
            # CL = (kd·s + kp) / (I·s² + kd·s + kp)
            cl_num = f"  {kd:.3f}s + {kp:.3f}"
            cl_den = f"  {_I:.3f}·s² + {kd:.3f}s + {kp:.3f}"
        else:
            if ki == 0:
                # ── Outer PD ──────────────────────────────────────────────────
                # OL = g·(kd·s + kp) / s²
                ol_num = f"  {g:.2f}·({kd:.3f}s + {kp:.3f})"
                ol_den = f"  s²"
                # CL = g·(kd·s + kp) / (s² + g·kd·s + g·kp)
                cl_num = f"  {g:.2f}·({kd:.3f}s + {kp:.3f})"
                cl_den = (f"  s² + {g*kd:.4f}s + {g*kp:.4f}")
            else:
                # ── Outer PID ─────────────────────────────────────────────────
                # OL = g·(kd·s² + kp·s + ki) / s³
                ol_num = f"  {g:.2f}·({kd:.3f}s² + {kp:.3f}s + {ki:.3f})"
                ol_den = f"  s³"
                # CL = g·(kd·s² + kp·s + ki) / (s³ + g·kd·s² + g·kp·s + g·ki)
                cl_num = f"  {g:.2f}·({kd:.3f}s² + {kp:.3f}s + {ki:.3f})"
                cl_den = (f"  s³ + {g*kd:.4f}s² + {g*kp:.4f}s + {g*ki:.4f}")

        self._tf_ol_num.config(text=ol_num)
        self._tf_ol_den.config(text=ol_den)
        self._tf_cl_num.config(text=cl_num)
        self._tf_cl_den.config(text=cl_den)

        # CL poles
        if _HAS_CONTROL:
            try:
                if show_inner:
                    ol = _inner_ol(kp, kd)
                else:
                    ol = _outer_ol(kp, kd, ki)
                poles = control.poles(control.feedback(ol))
                pole_strs = []
                for p in poles:
                    if abs(p.imag) < 1e-6:
                        pole_strs.append(f"{p.real:.3f}")
                    else:
                        pole_strs.append(f"{p.real:.3f}±{abs(p.imag):.3f}j")
                self._tf_poles_lbl.config(
                    text="  " + "   ".join(pole_strs),
                    fg=C["red"] if any(p.real > 0 for p in poles) else C["pole_sel"])
            except Exception:
                self._tf_poles_lbl.config(text="  (error)")

    def _build_table(self) -> None:
        frame = ttk.Frame(self)
        frame.pack(side=tk.TOP, fill=tk.BOTH, padx=10, pady=(0, 8))

        cols    = ("scenario", "peak_e", "final_e", "peak_ey", "no_cross", "sat_pct")
        headers = ("Scenario", "Peak e [cm]", "Final e [cm]",
                   "Peak eY [cm]", "No-Cross", "Sat %")

        self._tree = ttk.Treeview(frame, columns=cols, show="headings", height=9)
        for col, hdr in zip(cols, headers):
            self._tree.heading(col, text=hdr)
            self._tree.column(col, width=(270 if col == "scenario" else 100),
                              anchor=tk.CENTER)

        sty = ttk.Style()
        sty.configure("Treeview",
                       background=C["bg_panel"], foreground=C["text"],
                       fieldbackground=C["bg_panel"], rowheight=21,
                       font=("Consolas", 8))
        sty.configure("Treeview.Heading",
                       background=C["border"], foreground=C["text"],
                       font=("Segoe UI", 8, "bold"))
        sty.map("Treeview", background=[("selected", "#cce0f5")])
        self._tree.tag_configure("pass",    foreground=C["green"])
        self._tree.tag_configure("fail",    foreground=C["red"])
        self._tree.tag_configure("pending", foreground=C["text_dim"])

        sb = ttk.Scrollbar(frame, orient=tk.VERTICAL, command=self._tree.yview)
        self._tree.configure(yscrollcommand=sb.set)
        self._tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        for s in ALL_SCENARIOS:
            self._tree.insert("", tk.END,
                              values=(s.name, "—", "—", "—", "—", "—"),
                              tags=("pending",))

    # ── Event handlers ─────────────────────────────────────────────────────────

    def _on_slider(self, param: str) -> None:
        if self._updating_state:          # skip while state-switch is loading values
            return
        state = self._state_var.get()
        try:
            val = float(self._sv[param].get())
        except (ValueError, tk.TclError):
            return
        self._gains[state][param] = val
        self._refresh()

    def _on_inner_slider(self, param: str) -> None:
        try:
            val = float(self._sv[param].get())
        except (ValueError, tk.TclError):
            return
        self._inner[param] = val
        oi = omega_inner_from_kp(self._inner["kp_theta"])
        self._omega_lbl.config(text=f"ω_inner = {oi:.1f} rad/s")
        self._refresh()

    def _on_state_change(self) -> None:
        self._updating_state = True
        try:
            state = self._state_var.get()
            g = self._gains[state]
            for p, v in [("kp_x", g["kp_x"]), ("kd_x", g["kd_x"]), ("ki_x", g["ki_x"])]:
                self._sv[p].set(f"{v:.3f}")
        finally:
            self._updating_state = False
        self._refresh()

    def _on_ctrl_change(self) -> None:
        is_pid = self._ctrl_var.get() == "PID"
        self._sw["ki_x"].configure(state=tk.NORMAL if is_pid else tk.DISABLED)
        # Auto-seed ki with a useful default when switching to PID (if still 0)
        if is_pid:
            state = self._state_var.get()
            if self._gains[state].get("ki_x", 0.0) < 1e-6:
                default_ki = 0.15
                self._gains[state]["ki_x"] = default_ki
                self._sv["ki_x"].set(f"{default_ki:.3f}")
        self._refresh()

    def _reset_state(self) -> None:
        s  = self._state_var.get()
        bl = BASELINE_GAINS[s]
        self._gains[s] = {"kp_x": bl.kp_x, "kd_x": bl.kd_x, "ki_x": 0.0}
        self._on_state_change()

    def _reset_all(self) -> None:
        for s in FSM_STATE_ORDER:
            bl = BASELINE_GAINS[s]
            self._gains[s] = {"kp_x": bl.kp_x, "kd_x": bl.kd_x, "ki_x": 0.0}
        self._inner = {"kp_theta": _KP_THETA, "kd_theta": _KD_THETA}
        for p in ("kp_theta", "kd_theta"):
            self._sv[p].set(f"{self._inner[p]:.3f}")
        self._on_state_change()

    # ── Click-to-tune ─────────────────────────────────────────────────────────

    def _on_click(self, event) -> None:
        if event.button != 1 or event.xdata is None or event.ydata is None:
            return
        show_inner = self._loop_var.get() == "Inner"
        state = self._state_var.get()

        if event.inaxes is self._ax_rl:
            if show_inner:
                self._status_var.set("Computing inner pole…")
                self.update_idletasks()
                kd  = self._inner["kd_theta"]
                kp_cur = self._inner["kp_theta"]
                new = _rl_find_kp_inner(event.xdata, event.ydata, kd, 1.0, 30.0, kp_cur)
                self._set_inner_kp(new)
                oi  = omega_inner_from_kp(new)
                self._status_var.set(
                    f"Inner RL click → kp_θ={new:.3f}  ω_inner={oi:.1f} rad/s")
            else:
                self._status_var.set("Computing outer pole…")
                self.update_idletasks()
                g  = self._gains[state]
                ki = g["ki_x"] if self._ctrl_var.get() == "PID" else 0.0
                lo, hi = STATE_RANGES[state]["kp_x"]
                new = _rl_find_kp(event.xdata, event.ydata, g["kd_x"], ki,
                                   lo, hi, _outer_ol, g["kp_x"])
                self._set_outer_kp(state, new)
                self._status_var.set(
                    f"Outer RL click → kp_x={new:.4f}")

        elif event.inaxes is self._ax_bmag:
            if show_inner:
                kd  = self._inner["kd_theta"]
                new = _bode_find_kp_inner(abs(event.xdata), event.ydata,
                                           kd, 1.0, 30.0)
                if new:
                    self._set_inner_kp(new)
                    oi = omega_inner_from_kp(new)
                    self._status_var.set(
                        f"Inner Bode click → kp_θ={new:.3f}  ω_inner={oi:.1f} rad/s")
            else:
                g  = self._gains[state]
                ki = g["ki_x"] if self._ctrl_var.get() == "PID" else 0.0
                lo, hi = STATE_RANGES[state]["kp_x"]
                new = _bode_find_kp(abs(event.xdata), event.ydata,
                                     g["kd_x"], ki, lo, hi)
                if new:
                    self._set_outer_kp(state, new)
                    self._status_var.set(
                        f"Outer Bode click → kp_x={new:.4f}  "
                        f"@ ω={event.xdata:.2f} rad/s, {event.ydata:.1f} dB")

    def _set_outer_kp(self, state: str, kp: float) -> None:
        self._gains[state]["kp_x"] = kp
        self._sv["kp_x"].set(f"{kp:.3f}")
        self._refresh()

    def _set_inner_kp(self, kp: float) -> None:
        self._inner["kp_theta"] = kp
        self._sv["kp_theta"].set(f"{kp:.3f}")
        oi = omega_inner_from_kp(kp)
        self._omega_lbl.config(text=f"ω_inner = {oi:.1f} rad/s")
        self._refresh()

    # ── Main plot refresh ─────────────────────────────────────────────────────

    def _refresh(self) -> None:
        state      = self._state_var.get()
        g          = self._gains[state]
        kp_x       = g["kp_x"]
        kd_x       = g["kd_x"]
        ki_x       = g["ki_x"] if self._ctrl_var.get() == "PID" else 0.0
        kp_th      = self._inner["kp_theta"]
        kd_th      = self._inner["kd_theta"]
        omega_i    = omega_inner_from_kp(kp_th)
        show_inner = self._loop_var.get() == "Inner"

        for ax in (self._ax_rl, self._ax_bmag, self._ax_bph, self._ax_step):
            ax.set_xscale("linear")  # reset before cla() to avoid log-scale xlim warning
            ax.cla()

        if _HAS_CONTROL:
            if show_inner:
                # ── Inner loop plots ──────────────────────────────────────────
                lo, hi = 1.0, 30.0
                self._ax_rl.set_title("Root Locus  (inner / attitude loop)\nclick to set kp_θ",
                                       fontsize=9)
                plot_root_locus(self._ax_rl, kp_th, kd_th, 0.0,
                                lo, hi,
                                lambda k, kd, _ki: _inner_ol(k, kd),
                                label_gain="kp_θ")

                self._ax_bmag.set_title("Bode — Inner Open-Loop\nclick to set kp_θ",
                                         fontsize=9)
                plot_bode(self._ax_bmag, self._ax_bph,
                          kp_th, kd_th, 0.0,
                          omega_i,
                          lambda k, kd, _ki: _inner_ol(k, kd),
                          loop_label="OL_inner")

                self._ax_step.set_title("Step Response  (inner closed-loop)", fontsize=9)
                plot_step(self._ax_step, kp_th, kd_th, 0.0,
                          lambda k, kd, _ki: _inner_ol(k, kd),
                          t_end=2.0, y_label="θ / θ_ref")
            else:
                # ── Outer loop plots ──────────────────────────────────────────
                lo, hi = STATE_RANGES[state]["kp_x"]
                self._ax_rl.set_title("Root Locus  (outer / position loop)\nclick to set kp_x",
                                       fontsize=9)
                plot_root_locus(self._ax_rl, kp_x, kd_x, ki_x,
                                lo, hi, _outer_ol, label_gain="kp_x")

                self._ax_bmag.set_title("Bode — Outer Open-Loop\nclick to set kp_x",
                                         fontsize=9)
                plot_bode(self._ax_bmag, self._ax_bph,
                          kp_x, kd_x, ki_x, omega_i,
                          _outer_ol, loop_label="OL_outer")

                self._ax_step.set_title("Step Response  (outer closed-loop)", fontsize=9)
                plot_step(self._ax_step, kp_x, kd_x, ki_x,
                          _outer_ol, t_end=6.0, y_label="x_tip / x_ref")

                # ── Wind disturbance overlay ──────────────────────────────────
                if self._wind_var.get():
                    t_w, x_pd  = _simulate_cascade_wind(kp_x, kd_x, 0.0,
                                                         kp_th, kd_th)
                    t_w, x_pid = _simulate_cascade_wind(kp_x, kd_x, ki_x,
                                                         kp_th, kd_th)
                    wind_t = t_w[len(t_w) // 2]
                    ax_s = self._ax_step
                    ax_s.axvline(wind_t, color=C["orange"], lw=1.0, ls=":",
                                 alpha=0.8, label=f"Wind on (t={wind_t:.1f}s, F=1.5N)")
                    ax_s.plot(t_w, x_pd, color=C["red"], lw=1.4, ls="--",
                              alpha=0.9, label="PD under wind (ki=0)")
                    if ki_x > 1e-6:
                        ax_s.plot(t_w, x_pid, color="#27ae60", lw=1.4, ls="-",
                                  alpha=0.9, label=f"PID under wind (ki={ki_x:.3f})")
                    e_ss_pd  = abs(x_pd[-1]  - 1.0)
                    e_ss_pid = abs(x_pid[-1] - 1.0)
                    ax_s.text(0.97, 0.06,
                              f"Wind e_ss:  PD = {e_ss_pd*100:.1f} cm"
                              + (f"   PID = {e_ss_pid*100:.1f} cm" if ki_x > 1e-6 else ""),
                              transform=ax_s.transAxes, fontsize=7.5,
                              va="bottom", ha="right", color=C["text"],
                              bbox=dict(boxstyle="round,pad=0.3",
                                        fc=C["bg_panel"], ec=C["border"], alpha=0.9))
                    ax_s.legend(fontsize=7, loc="upper right", framealpha=0.85)
        else:
            self._ax_rl.text(0.5, 0.5, "pip install control",
                             ha="center", va="center", color=C["red"],
                             transform=self._ax_rl.transAxes)

        self._canvas.draw_idle()

        # ── Transfer-function display ─────────────────────────────────────────
        if show_inner:
            self._update_tf_display(kp_th, kd_th, 0.0, show_inner=True)
        else:
            self._update_tf_display(kp_x, kd_x, ki_x, show_inner=False)

        # ── Cascade analysis panel ────────────────────────────────────────────
        oo   = outer_bw(kp_x)
        sr   = sep_ratio(kp_x, kp_th)
        ess  = wind_ess(kp_x)
        ok   = sr > 5;  warn = sr > 2

        rows = [
            ("ω_outer",  f"{oo:.2f} rad/s"),
            ("ω_inner",  f"{omega_i:.2f} rad/s"),
            ("Ratio",    f"{sr:.2f}×  {'✓ OK' if ok else '⚠ WARN' if warn else '✗ BAD'}"),
            ("",         ""),
            ("Wind e_ss",""),
            ("  PD",     f"{ess*100:.1f} cm"),
            ("  PID",    "0.0 cm  (∫)"),
            ("PD wind",  f"{'CANNOT' if ess>0.06 else 'CAN'} reject"),
        ]
        vcols = [C["text"], C["text"],
                 C["green"] if ok else (C["orange"] if warn else C["red"]),
                 "", "",
                 C["red"] if ess > 0.06 else C["green"],
                 C["green"],
                 C["red"] if ess > 0.06 else C["green"]]
        for i, ((k, v), vc) in enumerate(zip(rows, vcols)):
            lk, lv = self._cascade_rows[i]
            lk.config(text=k)
            lv.config(text=v, fg=vc or C["text"])

        self._bw_lbl.config(
            text=f"ω_outer={oo:.1f}  ω_inner={omega_i:.1f}  ratio={sr:.1f}×  {'✓' if ok else '⚠'}",
            foreground=C["green"] if ok else (C["orange"] if warn else C["red"]))
        self._omega_lbl.config(text=f"ω_inner = {omega_i:.1f} rad/s")

        lines = []
        for s in FSM_STATE_ORDER:
            g2 = self._gains[s]
            mk = "►" if s == state else " "
            lines.append(f"{mk} {s[:14]:<14}  {g2['kp_x']:.2f}/{g2['kd_x']:.2f}")
        self._states_txt.config(state=tk.NORMAL)
        self._states_txt.delete("1.0", tk.END)
        self._states_txt.insert(tk.END, "\n".join(lines))
        self._states_txt.config(state=tk.DISABLED)

    # ── Simulation ─────────────────────────────────────────────────────────────

    def _launch_visualizer(self) -> None:
        import json, subprocess
        gf = Path(__file__).parent / "extended_sim" / "designer_gains_preview.json"
        gf.parent.mkdir(exist_ok=True)
        data = {}
        for s in FSM_STATE_ORDER:
            g  = self._gains[s]
            ki = g["ki_x"] if self._ctrl_var.get() == "PID" else 0.0
            data[s] = {
                "kp_x": round(g["kp_x"], 5), "kd_x": round(g["kd_x"], 5),
                "kp_y": round(g["kp_x"], 5), "kd_y": round(g["kd_x"], 5),
                "kp_theta": round(self._inner["kp_theta"], 5),
                "kd_theta": round(self._inner["kd_theta"], 5),
                "kp_phi":   round(self._inner["kp_theta"], 5),
                "kd_phi":   round(self._inner["kd_theta"], 5),
                "ki_x": round(ki, 5),
            }
        gf.write_text(json.dumps(data, indent=2), encoding="utf-8")
        subprocess.Popen([sys.executable,
                          str(Path(__file__).parent / "tevel_visualizer.py"),
                          "--gains-file", str(gf)])
        self._status_var.set("Visualizer launched with current gains")

    def _run_scenarios(self) -> None:
        if self._sim_running:
            return
        self._sim_running = True
        self._status_var.set("Running 11 scenarios…")
        for item in self._tree.get_children():
            self._tree.delete(item)

        gs_snap: dict[str, GainSet] = {}
        for s in FSM_STATE_ORDER:
            g = self._gains[s]
            gs_snap[s] = GainSet(
                kp_x=g["kp_x"], kd_x=g["kd_x"],
                kp_y=g["kp_x"], kd_y=g["kd_x"],
                kp_theta=self._inner["kp_theta"],
                kd_theta=self._inner["kd_theta"],
                kp_phi=self._inner["kp_theta"],
                kd_phi=self._inner["kd_theta"])

        threading.Thread(target=self._sim_thread, args=(gs_snap,), daemon=True).start()

    def _sim_thread(self, gains: dict[str, GainSet]) -> None:
        try:
            for s, gs in gains.items():
                sim._GAINS[s] = gs
            p = PhysParams(dt=0.005, T_sim=12.0)
            results = []
            for scen in ALL_SCENARIOS:
                r = run_scenario(scen, p)
                results.append(r)
                self.after(0, self._append_row, r)
            for s, gs in BASELINE_GAINS.items():
                sim._GAINS[s] = copy.copy(gs)
            n = sum(1 for r in results if r.no_crossing_ok)
            self.after(0, self._status_var.set, f"Done: {n}/{len(results)} PASS")
        except Exception as e:
            self.after(0, self._status_var.set, f"Error: {e}")
        finally:
            self._sim_running = False

    def _append_row(self, r) -> None:
        tag = "pass" if r.no_crossing_ok else "fail"
        self._tree.insert("", tk.END, values=(
            r.name,
            f"{r.peak_e_tip*100:.1f}",
            f"{r.final_e_tip*100:.1f}",
            f"{r.peak_e_y_tip*100:.1f}",
            "PASS" if r.no_crossing_ok else "FAIL",
            f"{r.sat_ratio*100:.0f}",
        ), tags=(tag,))


# ─────────────────────────────────────────────────────────────────────────────

def main() -> None:
    print("TEVEL Gain Designer v4 starting…")
    if not _HAS_CONTROL:
        print("  Warning: python-control not installed — plots disabled")
    GainDesigner().mainloop()


if __name__ == "__main__":
    main()
