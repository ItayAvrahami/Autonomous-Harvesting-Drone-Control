"""plot_time_domain.py
====================
Improved time-domain plots for the TEVEL drone cascade PD controller.

Saves four PNG files to outputs/01_time_domain/:
  time_nominal_marked_metrics.png  — step response with Tr/Ts/OS annotations
  time_wind_disturbance.png        — 3-panel: position / theta / e_tip
  time_torque_disturbance.png      — 3-panel: same layout, torque pulse
  time_saturation_noise.png        — 3-panel: large step, noise + tau saturation

Simulation is the same cascade-PD Euler integrator used in _archive/analyze_tevel_control.py.
All numbers match analysis_results.json and FULL_DESIGN_REPORT.md.
"""

from __future__ import annotations
from pathlib import Path

import matplotlib
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np

# ── Output dir ────────────────────────────────────────────────────────────────
OUT_DIR = Path(__file__).resolve().parents[1] / "outputs" / "01_time_domain"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# ── Global style ──────────────────────────────────────────────────────────────
plt.style.use("seaborn-v0_8-whitegrid")
matplotlib.rcParams.update({
    "figure.facecolor": "white",
    "axes.facecolor":   "#F7F9FC",
    "axes.edgecolor":   "#AAAAAA",
    "axes.labelcolor":  "#111111",
    "xtick.color":      "#222222",
    "ytick.color":      "#222222",
    "text.color":       "#111111",
    "grid.color":       "#CCCCCC",
    "grid.alpha":       0.6,
    "legend.facecolor": "white",
    "legend.edgecolor": "#AAAAAA",
    "font.size":        10,
})

# ── Physical / controller parameters ─────────────────────────────────────────
M          = 2.0
G          = 9.81
I          = 0.125
L          = 0.5
FRUIT_R    = 0.04          # fruit radius [m] — PASS band half-width for e_tip
TAU_MAX    = 3.47          # nominal torque saturation [N·m]
THETA_MAX  = 0.25          # pitch reference clamp [rad]
KP_THETA   = 12.5
KD_THETA   = 3.125
# Outer: HOLD_NEAR_FRUIT tuned PID gains (corrected from old PD kp=0.8, kd=0.9)
# Outer: APPROACH_FAST tuned PD gains — the nominal outer-loop state per design docs
# (PM=64°, ζ_eff=0.64, dominant real poles → overdamped, OS≈0%, Ts≈3.5 s)
# HOLD_NEAR_FRUIT PID (kp=0.266, kd=0.596, ki=0.163) is the fine-positioning state
# used for small final corrections near the fruit, not for the 1 m nominal step.
KP_X       = 0.886
KD_X       = 0.790
KI_X       = 0.000

X_REF_NOM  = 1.0           # nominal target [m]  (drone body + arm → x_tip → 1.0)
X_REF_SAT  = 1.2           # saturation scenario step [m]

T_END = 12.0
DT    = 0.01

# ── Colour palette ────────────────────────────────────────────────────────────
C_XTIP   = "#1f77b4"       # steelblue   — x_tip trace
C_X      = "#4a90d9"       # mid-blue    — drone body x
C_REF    = "#111111"       # near-black  — reference dashed
C_THETA  = "#1f77b4"       # steelblue   — theta trace
C_ETIP   = "#1f77b4"       # steelblue   — e_tip trace
C_DIST   = "#FFA500"       # orange      — disturbance window shade
C_PASS   = "#2CA02C"       # green
C_FAIL   = "#D62728"       # red
C_SETTLE = "#9467BD"       # purple      — settling / 2% band


# ─────────────────────────────────────────────────────────────────────────────
# Simulation engine (matches _archive/analyze_tevel_control.py exactly)
# ─────────────────────────────────────────────────────────────────────────────

def _disturbance(name: str, t: float):
    """Returns (x_ref, Fx_disturbance, tau_disturbance)."""
    if name == "nominal":
        return X_REF_NOM, 0.0, 0.0
    if name == "wind":
        fx = 2.0 if 3.0 <= t <= 5.0 else 0.0
        return X_REF_NOM, fx, 0.0
    if name == "torque":
        tau_d = 0.22 if 3.0 <= t <= 4.5 else 0.0
        return X_REF_NOM, 0.0, tau_d
    if name == "saturation":
        fx = 0.8 if 2.5 <= t <= 5.5 else 0.0
        return X_REF_SAT, fx, 0.0
    return X_REF_NOM, 0.0, 0.0


def simulate(name: str, enable_noise: bool = False, seed: int = 7) -> dict:
    rng = np.random.default_rng(seed)
    n   = int(T_END / DT) + 1
    t   = np.linspace(0.0, T_END, n)

    x         = np.zeros(n)
    xd        = np.zeros(n)
    theta     = np.zeros(n)
    thetad    = np.zeros(n)
    x_ref_v   = np.zeros(n)
    e_int     = np.zeros(n)   # integral of position error for outer PID

    tau_lim = 0.6 if name == "saturation" else TAU_MAX

    for k in range(n - 1):
        x_ref, fx, tau_d = _disturbance(name, t[k])
        x_ref_v[k] = x_ref

        xm  = x[k]     + (rng.normal(0, 0.005) if enable_noise else 0.0)
        thm = theta[k] + (rng.normal(0, 0.002) if enable_noise else 0.0)

        e_x = x_ref - xm
        u_pid = KP_X * e_x + KI_X * e_int[k] + KD_X * (0.0 - xd[k])
        theta_ref = np.clip(u_pid, -THETA_MAX, THETA_MAX)
        # Anti-windup: freeze integral when saturated in the direction that deepens saturation
        if not ((u_pid > THETA_MAX and e_x > 0) or (u_pid < -THETA_MAX and e_x < 0)):
            e_int[k+1] = e_int[k] + e_x * DT
        else:
            e_int[k+1] = e_int[k]

        tau = np.clip(KP_THETA*(theta_ref - thm) + KD_THETA*(0.0 - thetad[k]),
                      -tau_lim, tau_lim)

        xdd      = G * theta[k] + fx / M
        thetadd  = (tau + tau_d) / I

        xd[k+1]     = xd[k]     + xdd     * DT
        x[k+1]      = x[k]      + xd[k+1] * DT
        thetad[k+1] = thetad[k] + thetadd * DT
        theta[k+1]  = theta[k]  + thetad[k+1] * DT

    x_ref_v[-1] = _disturbance(name, t[-1])[0]
    x_tip = x + L * theta
    e_tip = x_ref_v - x_tip

    return dict(t=t, x=x, theta=theta, x_ref=x_ref_v, x_tip=x_tip, e_tip=e_tip)


# ─────────────────────────────────────────────────────────────────────────────
# Time-domain metric helpers
# ─────────────────────────────────────────────────────────────────────────────

def _metrics(t, y, target):
    low, high = 0.1 * target, 0.9 * target
    idx_low  = np.where(y >= low)[0]
    idx_high = np.where(y >= high)[0]
    t10 = t[idx_low[0]]   if len(idx_low)  else np.nan
    t90 = t[idx_high[0]]  if len(idx_high) else np.nan
    tr  = t90 - t10

    band = 0.02 * abs(target)
    in_band = np.abs(y - target) <= band
    # Ts = last time the response LEAVES the 2% band (correct settling definition)
    out_of_band = np.where(~in_band)[0]
    if len(out_of_band) > 0 and out_of_band[-1] + 1 < len(t):
        ts = t[out_of_band[-1] + 1]
    elif len(out_of_band) == 0:
        ts = t[0]   # started in band
    else:
        ts = np.nan

    peak  = float(np.max(y))
    tp    = t[np.argmax(y)]
    os_pct = max(0.0, (peak - target) / target * 100)

    return dict(t10=t10, t90=t90, tr=tr, ts=ts, peak=peak, tp=tp, os=os_pct)


# ─────────────────────────────────────────────────────────────────────────────
# Plot 1 — Nominal step response with annotated metrics
# ─────────────────────────────────────────────────────────────────────────────

def plot_nominal():
    d = simulate("nominal")
    t, y, target = d["t"], d["x_tip"], d["x_ref"][-1]
    m = _metrics(t, y, target)

    fig, ax = plt.subplots(figsize=(10, 5.5))
    fig.suptitle("Nominal Tip Response — APPROACH_FAST PD (nominal per design docs)", fontsize=12, fontweight="bold")

    # ── 2 % settling band (shaded) ───────────────────────────────────────────
    band = 0.02 * target
    ax.axhspan(target - band, target + band, color=C_SETTLE, alpha=0.12, zorder=1, label="2% settling band")
    ax.axhline(target + band, color=C_SETTLE, ls="--", lw=1.1, alpha=0.8)
    ax.axhline(target - band, color=C_SETTLE, ls="--", lw=1.1, alpha=0.8)

    # ── Reference ────────────────────────────────────────────────────────────
    ax.axhline(target, color=C_REF, ls="--", lw=1.3, label=f"Target = {target:.2f} m", zorder=3)

    # ── 10 % / 90 % lines ────────────────────────────────────────────────────
    for frac, lbl in [(0.1, "10%"), (0.9, "90%")]:
        ax.axhline(frac * target, color="gray", ls=":", lw=0.9)

    # ── Main response curve ───────────────────────────────────────────────────
    ax.plot(t, y, color=C_XTIP, lw=2.2, label="x_tip", zorder=4)

    # ── 10% / 90% markers ────────────────────────────────────────────────────
    if not np.isnan(m["t10"]):
        ax.scatter([m["t10"], m["t90"]], [0.1*target, 0.9*target],
                   color=C_PASS, s=55, zorder=6)
        ax.annotate("10%", (m["t10"], 0.1*target),
                    xytext=(8, 8), textcoords="offset points",
                    fontsize=9, color=C_PASS)
        ax.annotate("90%", (m["t90"], 0.9*target),
                    xytext=(8, 8), textcoords="offset points",
                    fontsize=9, color=C_PASS)
        ax.annotate(f"Tr = {m['tr']:.3f} s",
                    xy=(m["t90"], 0.9*target),
                    xytext=(m["t90"]+0.4, 0.9*target - 0.07),
                    fontsize=9, color=C_PASS,
                    arrowprops=dict(arrowstyle="-", color=C_PASS, lw=0.8))

    # ── Settling time ─────────────────────────────────────────────────────────
    if not np.isnan(m["ts"]):
        ax.axvline(m["ts"], color=C_SETTLE, ls="--", lw=1.4, zorder=3)
        ax.annotate(f"Ts = {m['ts']:.3f} s",
                    xy=(m["ts"], target),
                    xytext=(max(m["ts"] - 3.5, 0.3), target - 0.12),
                    fontsize=9, color=C_SETTLE,
                    arrowprops=dict(arrowstyle="->", color=C_SETTLE, lw=1.0),
                    bbox=dict(boxstyle="round,pad=0.3", fc="#f5f0ff",
                              ec=C_SETTLE, alpha=0.9))

    # ── Peak marker (only if there is meaningful overshoot) ──────────────────
    if m["os"] > 0.5:
        ax.scatter([m["tp"]], [m["peak"]], color=C_FAIL, s=60, zorder=7)
        ax.annotate(f"Peak @ Tp = {m['tp']:.2f} s",
                    xy=(m["tp"], m["peak"]),
                    xytext=(m["tp"] - 3.5, m["peak"] + 0.04),
                    fontsize=9, color=C_FAIL,
                    arrowprops=dict(arrowstyle="->", color=C_FAIL, lw=1.0))

    # ── Metrics info box ──────────────────────────────────────────────────────
    info = (
        f"OS   = {m['os']:.2f}%   (spec < 4.5% ✓)\n"
        f"Tr   = {m['tr']:.3f} s  (10→90%)\n"
        f"Ts   = {m['ts']:.3f} s  (2% criterion)\n"
        f"Tp   = {m['tp']:.3f} s\n"
        f"State: APPROACH_FAST PD  (docs nominal)\n"
        f"kp={KP_X}, kd={KD_X}, ki={KI_X}\n"
        f"ζ_eff ≈ PM/100 = 0.646   PM = 64°"
    )
    ax.text(0.02, 0.97, info, transform=ax.transAxes, fontsize=9, va="top",
            family="monospace",
            bbox=dict(boxstyle="round,pad=0.5", fc="white", ec="#AAAAAA", alpha=0.92))

    # ── PASS / FAIL badge ─────────────────────────────────────────────────────
    if m["os"] < 4.5:
        ax.text(0.98, 0.06, "PASS  [OK]", transform=ax.transAxes,
                fontsize=13, fontweight="bold", color=C_PASS,
                ha="right", va="bottom",
                bbox=dict(boxstyle="round,pad=0.5", fc="#e8fce8", ec=C_PASS, alpha=0.95))
    else:
        ax.text(0.98, 0.06, f"FAIL  OS={m['os']:.1f}% > 4.5%", transform=ax.transAxes,
                fontsize=11, fontweight="bold", color=C_FAIL,
                ha="right", va="bottom",
                bbox=dict(boxstyle="round,pad=0.5", fc="#fce8e8", ec=C_FAIL, alpha=0.95))

    ax.set_xlabel("Time [s]", fontsize=11)
    ax.set_ylabel("x_tip [m]", fontsize=11)
    ax.legend(loc="center right", fontsize=9)
    ax.set_xlim(0, T_END + 0.2)
    fig.tight_layout()
    fig.savefig(OUT_DIR / "time_nominal_marked_metrics.png", dpi=170)
    plt.close(fig)
    print(f"Saved: {OUT_DIR / 'time_nominal_marked_metrics.png'}")


# ─────────────────────────────────────────────────────────────────────────────
# Shared helper — annotate disturbance window on an axes
# ─────────────────────────────────────────────────────────────────────────────

def _shade_disturbance(ax, t_on, t_off, label=None):
    ax.axvspan(t_on, t_off, color=C_DIST, alpha=0.14, zorder=0)
    ax.axvline(t_on,  color=C_DIST, ls=":", lw=1.0, alpha=0.7)
    ax.axvline(t_off, color=C_DIST, ls=":", lw=1.0, alpha=0.7)
    if label:
        mid = (t_on + t_off) / 2
        ylim = ax.get_ylim()
        ax.text(mid, ylim[1] * 0.97, label,
                ha="center", va="top", fontsize=8,
                color="#7a5200", fontweight="bold")


# ─────────────────────────────────────────────────────────────────────────────
# Shared 3-panel disturbance plot builder
# ─────────────────────────────────────────────────────────────────────────────

def plot_disturbance(name: str, title: str, out_name: str,
                     dist_window: tuple[float, float] | None,
                     dist_label: str = "",
                     enable_noise: bool = False,
                     tau_sat: float = TAU_MAX):
    d = simulate(name, enable_noise=enable_noise)
    t, x, theta, x_ref, x_tip, e_tip = (
        d["t"], d["x"], d["theta"], d["x_ref"], d["x_tip"], d["e_tip"]
    )
    target = x_ref[-1]

    fig, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True,
                              gridspec_kw={"hspace": 0.08})
    fig.suptitle(title, fontsize=13, fontweight="bold", y=0.995)

    # ── Panel 1: Position ────────────────────────────────────────────────────
    ax1 = axes[0]
    # target zone shading
    ax1.axhspan(target - FRUIT_R, target + FRUIT_R,
                color=C_PASS, alpha=0.10, label=f"PASS zone (±{FRUIT_R*100:.0f} cm)")
    ax1.axhline(target,          color=C_REF,  ls="--", lw=1.3, label=f"x_ref = {target:.2f} m")
    ax1.axhline(target + FRUIT_R, color=C_PASS, ls=":",  lw=0.9, alpha=0.7)
    ax1.axhline(target - FRUIT_R, color=C_PASS, ls=":",  lw=0.9, alpha=0.7)
    ax1.plot(t, x,     color=C_X,    lw=1.5, ls="--", alpha=0.7, label="x (drone body)")
    ax1.plot(t, x_tip, color=C_XTIP, lw=2.2,                      label="x_tip")
    ax1.set_ylabel("Position [m]", fontsize=11)
    ax1.legend(loc="lower right", fontsize=8.5, ncol=2)
    if dist_window:
        _shade_disturbance(ax1, *dist_window)

    # ── Panel 2: Pitch angle ─────────────────────────────────────────────────
    ax2 = axes[1]
    ax2.axhline( THETA_MAX, color=C_FAIL, ls="--", lw=1.0, alpha=0.7, label=f"θ_sat = ±{THETA_MAX} rad")
    ax2.axhline(-THETA_MAX, color=C_FAIL, ls="--", lw=1.0, alpha=0.7)
    ax2.axhline(0.0,        color="#999999", lw=0.8)
    ax2.plot(t, theta, color=C_THETA, lw=2.0, label="θ (pitch)")
    ax2.set_ylabel("θ  [rad]", fontsize=11)
    ax2.legend(loc="upper right", fontsize=8.5)
    if dist_window:
        _shade_disturbance(ax2, *dist_window, label=dist_label)

    # ── Panel 3: Tip error ───────────────────────────────────────────────────
    ax3 = axes[2]
    # PASS zone: |e_tip| ≤ FRUIT_R
    e_data_min = float(np.min(e_tip))
    fail_bottom = min(e_data_min - 0.02, -FRUIT_R - 0.04)
    ax3.axhspan(fail_bottom, -FRUIT_R,
                color=C_FAIL, alpha=0.07, zorder=0, label="FAIL zone")
    ax3.axhspan(-FRUIT_R, FRUIT_R,
                color=C_PASS, alpha=0.12, zorder=0, label=f"PASS: |e_tip| ≤ {FRUIT_R*100:.0f} cm")
    ax3.axhline( FRUIT_R, color=C_PASS, ls="--", lw=1.2, alpha=0.85)
    ax3.axhline(-FRUIT_R, color=C_FAIL, ls="--", lw=1.2, alpha=0.85)
    ax3.axhline(0.0,      color="#999999", lw=0.8)
    ax3.plot(t, e_tip, color=C_ETIP, lw=2.2, label="e_tip = x_ref − x_tip")

    # Set y-limits based on data, not shading extents
    e_data_max = float(np.max(e_tip))
    ax3.set_ylim(fail_bottom - 0.01, e_data_max * 1.05 + 0.02)

    # final e_tip annotation
    final_e = float(e_tip[-1])
    final_e_cm = 0.0 if abs(final_e) < 0.0005 else round(final_e * 100, 1)
    pass_ok  = abs(final_e) <= FRUIT_R
    badge_color = C_PASS if pass_ok else C_FAIL
    badge_text  = f"PASS  [OK]\ne_tip = {final_e_cm:.1f} cm" if pass_ok else f"FAIL  [!]\ne_tip = {final_e_cm:.1f} cm"
    ax3.annotate(f"e_tip(inf) = {final_e_cm:.1f} cm",
                 xy=(t[-1], final_e),
                 xytext=(t[-1] - 3.5, final_e + FRUIT_R * 1.5),
                 fontsize=9, color=badge_color,
                 arrowprops=dict(arrowstyle="->", color=badge_color, lw=1.0))
    ax3.text(0.98, 0.06, badge_text, transform=ax3.transAxes,
             fontsize=10, fontweight="bold", color=badge_color,
             ha="right", va="bottom",
             bbox=dict(boxstyle="round,pad=0.4",
                       fc="#e8fce8" if pass_ok else "#fce8e8",
                       ec=badge_color, alpha=0.95))
    ax3.set_ylabel("Tip Error [m]", fontsize=11)
    ax3.set_xlabel("Time [s]", fontsize=11)
    ax3.legend(loc="upper right", fontsize=8.5)
    if dist_window:
        _shade_disturbance(ax3, *dist_window)

    ax3.set_xlim(0, T_END + 0.2)
    fig.tight_layout(rect=[0, 0, 1, 0.972])
    fig.savefig(OUT_DIR / out_name, dpi=170)
    plt.close(fig)
    print(f"Saved: {OUT_DIR / out_name}")


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

if __name__ == "__main__":
    plot_nominal()

    plot_disturbance(
        name="wind", enable_noise=False,
        title="Wind Disturbance Scenario  (Fx = 2 N,  t = 3–5 s)",
        out_name="time_wind_disturbance.png",
        dist_window=(3.0, 5.0), dist_label="Wind ON",
    )

    plot_disturbance(
        name="torque", enable_noise=False,
        title="Torque Disturbance Scenario  (τ_d = 0.22 N·m,  t = 3–4.5 s)",
        out_name="time_torque_disturbance.png",
        dist_window=(3.0, 4.5), dist_label="τ_d ON",
    )

    plot_disturbance(
        name="saturation", enable_noise=True,
        title="Saturation + Noise Scenario  (τ_lim = 0.6 N·m,  Fx = 0.8 N,  t = 2.5–5.5 s)",
        out_name="time_saturation_noise.png",
        dist_window=(2.5, 5.5), dist_label="Dist ON",
        tau_sat=0.6,
    )
