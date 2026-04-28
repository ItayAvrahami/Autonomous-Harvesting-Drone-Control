"""simple_cascade_pd.py
======================
Standalone analysis of a basic cascade PD controller (no FSM, no integral).

  Inner loop (attitude):  kp_theta = 8,   kd_theta = 2.5
  Outer loop (position):  kp_x    = 0.8,  kd_x    = 0.9

Generates (all saved to outputs/simple/):
  ol_bode_inner.png   — Inner open-loop Bode: stability (PM, GM, crossover)
  ol_bode_outer.png   — Outer open-loop Bode: stability
  cl_bode.png         — Closed-loop Bode 2×2 grid: performance (BW, Mr, phase)
  time_nominal.png    — Step response, no disturbances
  time_wind.png       — 2 N horizontal wind (t=6→9 s)
  time_torque.png     — 0.15 N·m joint torque disturbance (t=6→9 s)
  time_noise_sat.png  — Sensor noise + actuator saturation

Usage:
    python scripts/simple_cascade_pd.py
"""

from __future__ import annotations

import warnings
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

try:
    import control
    HAS_CONTROL = True
except ImportError:
    HAS_CONTROL = False
    print("WARNING: 'control' library not found — Bode plots will be skipped.")

# ─────────────────────────────────────────────────────────────────────────────
# Parameters
# ─────────────────────────────────────────────────────────────────────────────

# Physical
m         = 2.0      # drone mass [kg]
g_grav    = 9.81     # gravity [m/s²]
I         = 0.125    # effective moment of inertia [kg·m²]
L         = 0.5      # arm length [m]
x_fruit   = 1.0      # fruit X position [m]
d_safe    = 0.024    # tip error requirement [m]
tau_max   = 3.47     # torque saturation [N·m]
theta_max = 0.25     # angle reference saturation [rad]

# Controller gains (the subject of this analysis)
kp_theta = 8.0
kd_theta = 2.5
kp_x     = 0.8
kd_x     = 0.9

# Simulation
dt     = 0.001   # RK4 step [s]
T_sim  = 18.0    # total simulation time [s]
x_ref  = x_fruit - L   # drone body X setpoint [m] (puts tip at x_fruit when θ=0)

OUT_DIR = Path(__file__).parent.parent / "outputs" / "simple"
OUT_DIR.mkdir(parents=True, exist_ok=True)


# ─────────────────────────────────────────────────────────────────────────────
# Cascade PD controller (pure, no integral, no FSM)
# ─────────────────────────────────────────────────────────────────────────────

def controller(x, xd, theta, thetad, noise_x=0.0, noise_theta=0.0):
    """Cascade PD: position error → theta_ref → torque.

    Returns (tau_clipped, theta_ref_clipped).
    noise_x, noise_theta: additive sensor noise on measurements.
    """
    x_meas     = x     + noise_x
    theta_meas = theta + noise_theta
    e_x        = x_ref - x_meas
    theta_ref  = np.clip(kp_x * e_x - kd_x * xd, -theta_max, theta_max)
    e_theta    = theta_ref - theta_meas
    tau        = np.clip(kp_theta * e_theta - kd_theta * thetad, -tau_max, tau_max)
    return tau, theta_ref


# ─────────────────────────────────────────────────────────────────────────────
# RK4 integration
# ─────────────────────────────────────────────────────────────────────────────

def deriv(state, tau, F_wind, tau_dist):
    x, xd, theta, thetad = state
    x_ddot     = g_grav * theta + F_wind / m
    theta_ddot = (tau + tau_dist) / I
    return np.array([xd, x_ddot, thetad, theta_ddot])


def rk4_step(state, tau, F_wind, tau_dist):
    k1 = deriv(state,               tau, F_wind, tau_dist)
    k2 = deriv(state + 0.5*dt*k1,  tau, F_wind, tau_dist)
    k3 = deriv(state + 0.5*dt*k2,  tau, F_wind, tau_dist)
    k4 = deriv(state +     dt*k3,  tau, F_wind, tau_dist)
    return state + (dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4)


# ─────────────────────────────────────────────────────────────────────────────
# Simulation runner
# ─────────────────────────────────────────────────────────────────────────────

def run_sim(F_wind_fn=None, tau_dist_fn=None,
            noise_std_x=0.0, noise_std_theta=0.0, seed=42):
    """Run simulation and return result arrays.

    F_wind_fn(t)   → float [N]  — time-varying wind force (default: 0)
    tau_dist_fn(t) → float [N·m] — time-varying torque disturbance (default: 0)
    """
    rng = np.random.default_rng(seed)
    N   = int(T_sim / dt)
    t_arr       = np.zeros(N)
    x_arr       = np.zeros(N)
    theta_arr   = np.zeros(N)
    x_tip_arr   = np.zeros(N)
    e_tip_arr   = np.zeros(N)
    tau_arr     = np.zeros(N)
    theta_ref_arr = np.zeros(N)

    state = np.zeros(4)   # [x, xd, theta, thetad]

    for i in range(N):
        t = i * dt
        x, xd, theta, thetad = state

        F_wind   = F_wind_fn(t)   if F_wind_fn   else 0.0
        tau_dist = tau_dist_fn(t) if tau_dist_fn else 0.0

        nx = rng.normal(0, noise_std_x)     if noise_std_x     > 0 else 0.0
        nt = rng.normal(0, noise_std_theta) if noise_std_theta > 0 else 0.0

        tau, theta_ref = controller(x, xd, theta, thetad, noise_x=nx, noise_theta=nt)

        x_tip = x + L * np.cos(theta)
        e_tip = x_tip - x_fruit

        t_arr[i]         = t
        x_arr[i]         = x
        theta_arr[i]     = theta
        x_tip_arr[i]     = x_tip
        e_tip_arr[i]     = e_tip
        tau_arr[i]       = tau
        theta_ref_arr[i] = theta_ref

        state = rk4_step(state, tau, F_wind, tau_dist)

    return dict(t=t_arr, x=x_arr, theta=theta_arr, x_tip=x_tip_arr,
                e_tip=e_tip_arr, tau=tau_arr, theta_ref=theta_ref_arr)


# ─────────────────────────────────────────────────────────────────────────────
# Time-domain plotting helper
# ─────────────────────────────────────────────────────────────────────────────

def _shade_region(axes, t_start, t_end, label, color="#ff7f0e"):
    """Shade a time interval on all axes in the list."""
    for ax in axes:
        ax.axvspan(t_start, t_end, alpha=0.12, color=color, zorder=0)
    axes[0].axvline(t_start, color=color, ls="--", lw=1.0, alpha=0.7, label=label)
    axes[0].axvline(t_end,   color=color, ls="--", lw=1.0, alpha=0.7)


def plot_time_domain(res, title, out_name,
                     shade_start=None, shade_end=None, shade_label=None,
                     annotation=None):
    """4-panel time-domain plot: x_tip, e_tip, theta, tau."""
    t       = res["t"]
    x_tip   = res["x_tip"]
    e_tip   = res["e_tip"]
    theta   = res["theta"]
    tau     = res["tau"]
    theta_ref = res["theta_ref"]

    final_e = res["e_tip"][-1]
    peak_e  = np.max(np.abs(res["e_tip"]))

    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    fig.suptitle(
        f"Simple Cascade PD  |  kp_θ={kp_theta}, kd_θ={kd_theta},"
        f"  kp_x={kp_x}, kd_x={kd_x}\n{title}",
        fontsize=12, fontweight="bold"
    )

    if shade_start is not None:
        _shade_region(axes, shade_start, shade_end, shade_label)

    # ── Panel 1: x_tip position ───────────────────────────────────────────────
    ax = axes[0]
    ax.plot(t, x_tip, lw=1.8, color="#1f77b4", label="x_tip")
    ax.axhline(x_fruit,           color="green",  ls="--", lw=1.2, label=f"x_fruit = {x_fruit} m")
    ax.axhline(x_fruit - d_safe,  color="red",    ls=":",  lw=1.0, label=f"x_fruit − d_safe")
    ax.set_ylabel("x_tip [m]")
    ax.legend(fontsize=8, loc="lower right")
    ax.grid(True, alpha=0.25)

    # ── Panel 2: tip error ────────────────────────────────────────────────────
    ax = axes[1]
    ax.plot(t, e_tip * 100, lw=1.8, color="#d62728", label="|e_tip|")
    ax.axhline( d_safe * 100, color="green", ls="--", lw=1.0, label=f"+{d_safe*100:.1f} cm")
    ax.axhline(-d_safe * 100, color="green", ls="--", lw=1.0)
    ax.axhline(0, color="black", ls="-", lw=0.5, alpha=0.4)
    # Annotate final and peak
    ax.text(0.02, 0.95,
            f"Final |e_tip| = {abs(final_e)*100:.2f} cm\n"
            f"Peak  |e_tip| = {peak_e*100:.2f} cm\n"
            f"{'PASS ✓' if abs(final_e) <= d_safe else 'FAIL ✗'}  (req ≤ {d_safe*100:.1f} cm)",
            transform=ax.transAxes, fontsize=9, va="top",
            bbox=dict(boxstyle="round,pad=0.4", fc="white",
                      ec="green" if abs(final_e) <= d_safe else "red", alpha=0.92))
    ax.set_ylabel("e_tip [cm]")
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(True, alpha=0.25)

    # ── Panel 3: theta (arm angle) ────────────────────────────────────────────
    ax = axes[2]
    ax.plot(t, np.degrees(theta),     lw=1.8, color="#2ca02c", label="θ (actual)")
    ax.plot(t, np.degrees(theta_ref), lw=1.0, color="#98df8a", ls="--", label="θ_ref")
    ax.axhline( np.degrees(theta_max), color="gray", ls=":", lw=0.8, label="±θ_max")
    ax.axhline(-np.degrees(theta_max), color="gray", ls=":", lw=0.8)
    ax.set_ylabel("θ [deg]")
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(True, alpha=0.25)

    # ── Panel 4: torque ───────────────────────────────────────────────────────
    ax = axes[3]
    ax.plot(t, tau, lw=1.8, color="#9467bd", label="τ (torque)")
    ax.axhline( tau_max, color="gray", ls=":", lw=0.8, label=f"±τ_max = {tau_max} N·m")
    ax.axhline(-tau_max, color="gray", ls=":", lw=0.8)
    sat_ratio = np.mean(np.abs(tau) >= tau_max * 0.98)
    ax.text(0.02, 0.05, f"Saturation ratio: {sat_ratio*100:.1f}%",
            transform=ax.transAxes, fontsize=9,
            bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#9467bd", alpha=0.88))
    ax.set_ylabel("τ [N·m]")
    ax.set_xlabel("Time [s]")
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(True, alpha=0.25)

    if annotation:
        fig.text(0.5, 0.01, annotation, ha="center", fontsize=8.5, color="gray",
                 style="italic")

    fig.tight_layout(rect=[0, 0.02, 1, 1])
    out = OUT_DIR / out_name
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved: {out}")


# ─────────────────────────────────────────────────────────────────────────────
# Bode helper (open-loop)
# ─────────────────────────────────────────────────────────────────────────────

def _compute_pm_wc(G_ol, w):
    """Return (pm_deg, wc_rad_s) using control.margin() if available."""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        try:
            _, pm, _, wgc = control.margin(G_ol)
            return float(pm), float(wgc)
        except Exception:
            num = G_ol.num[0][0]
            den = G_ol.den[0][0]
            jw  = 1j * w
            L   = np.polyval(num, jw) / np.polyval(den, jw)
            mag_db = 20 * np.log10(np.abs(L))
            phase  = np.degrees(np.unwrap(np.angle(L)))
            idx    = np.argmin(np.abs(mag_db))
            wc     = w[idx]
            pm     = 180 + float(np.interp(wc, w, phase))
            return pm, wc


def plot_ol_bode(G_ol, loop_name, controller_str, plant_str, zero_freq, out_name):
    """Open-loop Bode plot with PM, GM, crossover annotated."""
    w   = np.logspace(-2, 2.5, 10000)
    num = G_ol.num[0][0]
    den = G_ol.den[0][0]
    jw  = 1j * w
    L   = np.polyval(num, jw) / np.polyval(den, jw)
    mag_db = 20 * np.log10(np.maximum(np.abs(L), 1e-12))
    phase  = np.degrees(np.unwrap(np.angle(L)))
    if phase[0] > 0:
        phase -= 360

    pm, wc = _compute_pm_wc(G_ol, w)
    phase_at_wc = -180.0 + pm

    # Closed-loop dominant pole for info
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        T = control.feedback(G_ol, 1)
    poles = [p for p in T.poles() if p.real < -1e-6]
    dom   = min(poles, key=lambda p: abs(p.real))
    wn    = abs(dom)
    zeta  = -dom.real / wn

    fig, (ax_m, ax_p) = plt.subplots(2, 1, figsize=(11, 8.5), sharex=True,
                                      gridspec_kw={"height_ratios": [1, 1], "hspace": 0.06})
    fig.suptitle(f"{loop_name} — Open-Loop Bode (Stability Analysis)", fontsize=13,
                 fontweight="bold", y=0.99)
    fig.text(0.5, 0.955,
             f"C(s) = {controller_str}   |   G(s) = {plant_str}   |   L(s) = C·G",
             ha="center", fontsize=9, color="gray")

    color = "#1f77b4"

    # ── Magnitude ─────────────────────────────────────────────────────────────
    ax_m.semilogx(w, mag_db, color=color, lw=2.5, label="OL magnitude  |L(jω)|")
    ax_m.axhline(0, color="black", ls="--", lw=0.9, alpha=0.5)
    ax_m.axvline(wc, color="steelblue", ls="--", lw=1.5, alpha=0.85,
                 label=f"ωc = {wc:.2f} rad/s")
    ax_m.plot(wc, 0, "o", color="steelblue", ms=10, zorder=6)
    ax_m.annotate(f"ωc = {wc:.2f} rad/s\n(0 dB crossing)",
                  xy=(wc, 0), xytext=(wc * 3, 25), fontsize=9.5, color="steelblue",
                  arrowprops=dict(arrowstyle="->", color="steelblue", lw=1.4),
                  bbox=dict(boxstyle="round,pad=0.45", fc="#f0f4ff", ec="steelblue", alpha=0.95))
    if zero_freq is not None:
        ax_m.axvline(zero_freq, color="purple", ls=":", lw=1.3, alpha=0.7,
                     label=f"Controller zero  s = −{zero_freq:.2f}")
    ax_m.text(0.02, 0.97,
              f"ωc = {wc:.2f} rad/s\nPM = {pm:.1f}°\n"
              f"GM = ∞  (phase never reaches −180°)\n"
              f"ζ_eff ≈ PM/100 = {pm/100:.2f}\n"
              f"CL dominant pole ≈ {dom.real:.2f} ± {abs(dom.imag):.2f}j  (ωn={wn:.2f}, ζ={zeta:.2f})",
              transform=ax_m.transAxes, fontsize=9.5, va="top",
              bbox=dict(boxstyle="round,pad=0.5", fc="white", ec=color, lw=1.8, alpha=0.97))
    ax_m.set_ylabel("Magnitude [dB]", fontsize=11)
    ax_m.set_ylim(-55, max(float(mag_db.max()), 90))
    ax_m.legend(fontsize=9, loc="lower left")
    ax_m.grid(True, which="both", alpha=0.22)

    # ── Phase ─────────────────────────────────────────────────────────────────
    ax_p.semilogx(w, phase, color=color, lw=2.5, label="OL phase")
    ax_p.axhline(-180, color="black", ls="--", lw=1.0, alpha=0.5)
    ax_p.axvline(wc, color="steelblue", ls="--", lw=1.5, alpha=0.85)
    ax_p.plot(wc, phase_at_wc, "o", color="steelblue", ms=10, zorder=6)
    ax_p.annotate(f"Phase at ωc\n= {phase_at_wc:.1f}°",
                  xy=(wc, phase_at_wc), xytext=(wc * 3.5, phase_at_wc + 28),
                  fontsize=9, color="steelblue",
                  arrowprops=dict(arrowstyle="->", color="steelblue", lw=1.3),
                  bbox=dict(boxstyle="round,pad=0.4", fc="#f0f4ff", ec="steelblue", alpha=0.93))
    # PM arrow + label
    ax_p.annotate("", xy=(wc, -180), xytext=(wc, phase_at_wc),
                  arrowprops=dict(arrowstyle="<->", color="green", lw=2.2))
    mid_ph = (phase_at_wc + (-180)) / 2
    ax_p.text(wc * 1.3, mid_ph, f"PM = {pm:.1f}°", fontsize=11, color="green",
              fontweight="bold", va="center",
              bbox=dict(boxstyle="round,pad=0.45", fc="#f0fff0", ec="green", lw=1.5, alpha=0.95))
    ax_p.fill_betweenx([phase_at_wc, -180], wc * 0.6, wc * 1.6,
                       color="green", alpha=0.10)
    ax_p.set_xlabel("Frequency [rad/s]", fontsize=11)
    ax_p.set_ylabel("Phase [deg]", fontsize=11)
    ph_min = float(phase.min())
    ax_p.set_ylim(max(ph_min - 10, -380), 10)
    ax_p.set_yticks([-180, -135, -90, -45, 0])
    ax_p.set_xlim(1e-2, 1e2)
    ax_p.legend(fontsize=9, loc="lower right")
    ax_p.grid(True, which="both", alpha=0.22)

    fig.tight_layout(rect=[0, 0, 1, 0.955])
    out = OUT_DIR / out_name
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved: {out}")


# ─────────────────────────────────────────────────────────────────────────────
# Bode helper (closed-loop)
# ─────────────────────────────────────────────────────────────────────────────

def plot_cl_bode(T_in, T_out):
    """2×2 closed-loop Bode: inner and outer × magnitude and phase."""
    w = np.logspace(-1.5, 2.2, 5000)

    def cl_resp(TF):
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            resp = control.frequency_response(TF, w)
        h     = resp.fresp[0, 0, :]
        mag   = 20 * np.log10(np.maximum(np.abs(h), 1e-12))
        phase = np.degrees(np.unwrap(np.angle(h)))
        return mag, phase

    def dom_pole_info(TF):
        poles = [p for p in TF.poles() if p.real < -1e-6]
        dom   = min(poles, key=lambda p: abs(p.real))
        wn    = abs(dom)
        zeta  = -dom.real / wn
        return round(wn, 2), round(zeta, 2)

    inner_wn, inner_z = dom_pole_info(T_in)
    outer_wn, outer_z = dom_pole_info(T_out)

    loops = [
        dict(TF=T_in,  label="Inner Loop",
             wn=inner_wn, zeta=inner_z, color="#1f77b4",
             gains=f"kp_θ={kp_theta}, kd_θ={kd_theta}"),
        dict(TF=T_out, label="Outer Loop",
             wn=outer_wn, zeta=outer_z, color="#d62728",
             gains=f"kp_x={kp_x}, kd_x={kd_x}"),
    ]

    fig, axes = plt.subplots(2, 2, figsize=(14, 9))
    fig.suptitle(
        "Simple Cascade PD — Closed-Loop Bode (Performance Analysis)\n"
        f"Inner: kp_θ={kp_theta}, kd_θ={kd_theta}  |  "
        f"Outer: kp_x={kp_x}, kd_x={kd_x}",
        fontsize=12, fontweight="bold"
    )

    for col, lp in enumerate(loops):
        mag, phase = cl_resp(lp["TF"])
        wn, zeta, color = lp["wn"], lp["zeta"], lp["color"]

        title_str = (f"{lp['label']}  ({lp['gains']})\n"
                     f"ωn = {wn} rad/s,  ζ = {zeta}")

        # ── Magnitude ─────────────────────────────────────────────────────────
        ax = axes[0][col]
        ax.semilogx(w, mag, color=color, lw=2.5, label=f"CL mag  ζ={zeta}")
        ax.axhline(0,  color="gray", ls="--", lw=0.8, alpha=0.7)
        ax.axhline(-3, color="gray", ls=":",  lw=0.8, alpha=0.7, label="−3 dB")
        ax.axvline(wn, color="orange", ls="--", lw=1.2, alpha=0.8, label=f"ωn = {wn} rad/s")

        # −3 dB bandwidth
        idx_3dB = np.argmin(np.abs(mag + 3))
        w_3dB   = w[idx_3dB]
        ax.plot(w_3dB, -3, "o", color="orange", ms=8, zorder=5)

        # Resonance peak
        peak_idx = int(np.argmax(mag))
        wr, Mr_dB = float(w[peak_idx]), float(mag[peak_idx])
        if Mr_dB > 0.1:
            ax.axvline(wr, color="green", ls="--", lw=1.2, alpha=0.8,
                       label=f"ωr = {wr:.2f} rad/s")
            ax.plot(wr, Mr_dB, "D", color="green", ms=9, zorder=6)
            Mr_lin = 10 ** (Mr_dB / 20)
            ax.annotate(
                f"Resonance peak\nωr = {wr:.2f} rad/s\nMr = {Mr_lin:.4f}  ({Mr_dB:.2f} dB)",
                xy=(wr, Mr_dB), xytext=(0.55, 0.80), textcoords="axes fraction", fontsize=9,
                arrowprops=dict(arrowstyle="->", color="green", lw=1.2,
                                connectionstyle="arc3,rad=0.2"),
                bbox=dict(boxstyle="round,pad=0.4", fc="#f0fff0", ec="green", alpha=0.92))
            ax.text(0.02, 0.06,
                    f"−3 dB BW: {w_3dB:.2f} rad/s",
                    transform=ax.transAxes, fontsize=9,
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="orange", alpha=0.88),
                    va="bottom")
        else:
            ax.text(0.55, 0.70,
                    f"No resonance peak\n(ζ={zeta} ≥ 0.707)\nMr ≈ 1.00 (0 dB)\n"
                    f"−3 dB BW: {w_3dB:.1f} rad/s",
                    transform=ax.transAxes, fontsize=9,
                    bbox=dict(boxstyle="round,pad=0.4", fc="#f0fff0", ec="#82b366", alpha=0.92),
                    va="top")

        ax.set_title(title_str, fontsize=10)
        ax.set_ylabel("Magnitude [dB]", fontsize=10)
        ax.set_ylim(-50, 10)
        ax.set_xlim(w[0], w[-1])
        ax.legend(fontsize=8, loc="lower left")
        ax.grid(True, which="both", alpha=0.3)

        # ── Phase ─────────────────────────────────────────────────────────────
        ax = axes[1][col]
        ax.semilogx(w, phase, color=color, lw=2.5, label="CL phase")
        ax.axhline(-90,  color="gray", ls="--", lw=0.8, alpha=0.7, label="−90° (at ωn)")
        ax.axhline(-180, color="red",  ls="--", lw=0.8, alpha=0.7, label="−180° asymptote")
        ax.axvline(wn,   color="orange", ls="--", lw=1.2, alpha=0.8, label=f"ωn = {wn} rad/s")

        idx_90 = np.argmin(np.abs(phase + 90))
        ax.plot(w[idx_90], -90, "o", color="orange", ms=8, zorder=5)
        ax.annotate(
            f"Phase = −90°\nat ω = {w[idx_90]:.2f} rad/s\n(≈ ωn for 2nd order)",
            xy=(w[idx_90], -90), xytext=(0.30, 0.28), textcoords="axes fraction", fontsize=9,
            arrowprops=dict(arrowstyle="->", color="orange", lw=1.2),
            bbox=dict(boxstyle="round,pad=0.4", fc="#fff8e1", ec="orange", alpha=0.92))

        ax.set_xlabel("Frequency [rad/s]", fontsize=10)
        ax.set_ylabel("Phase [deg]", fontsize=10)
        ph_min = max(float(np.min(phase)) - 10, -380)
        ax.set_ylim(ph_min, 10)
        ax.set_xlim(w[0], w[-1])
        ax.legend(fontsize=8, loc="lower left")
        ax.grid(True, which="both", alpha=0.3)

    fig.tight_layout()
    out = OUT_DIR / "cl_bode.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved: {out}")


# ─────────────────────────────────────────────────────────────────────────────
# Root Locus
# ─────────────────────────────────────────────────────────────────────────────

def _smooth_locus(sys_tf, K_max, n_K=4000):
    """Sweep K and return smooth root locus curves.

    Uses nearest-neighbour matching at each step so poles stay on continuous
    trajectories instead of jumping.  Returns (K_arr, roots_matrix) where
    roots_matrix has shape (n_K, n_poles), dtype complex.
    """
    num = np.array(sys_tf.num[0][0], float)
    den = np.array(sys_tf.den[0][0], float)
    n   = max(len(num), len(den))
    num = np.r_[np.zeros(n - len(num)), num]
    den = np.r_[np.zeros(n - len(den)), den]
    n_poles = len(den) - 1

    K_arr   = np.linspace(0, K_max, n_K)
    all_r   = np.zeros((n_K, n_poles), dtype=complex)

    for i, K in enumerate(K_arr):
        roots = np.roots(den + K * num)
        if i == 0:
            all_r[0] = roots
        else:
            prev = all_r[i - 1]
            used = set()
            for j in range(n_poles):
                dists = [(abs(roots[k] - prev[j]), k)
                         for k in range(n_poles) if k not in used]
                best = min(dists, key=lambda x: x[0])
                all_r[i, j] = roots[best[1]]
                used.add(best[1])
    return K_arr, all_r


def plot_root_locus():
    """Standard KGH root locus: 1 + K·G(s)H(s) = 0

    Inner loop — C_θ·G_θ = (kd_θ·s+kp_θ)/(I·s²) = K·(s+z_in)/s²
      K = kd_θ/I = 20,  z_in = kp_θ/kd_θ = 3.2
      OL poles: {0, 0}  |  OL zero: {-3.2}
      Breakaway to complex for K < 12.8, real split at K = 12.8 (s = -6.4)
      Design K=20  →  CL poles: s = -4, -16  (overdamped, ζ=1.25, ωn=8)

    Outer loop — C_x·(g/s²)·T_in = K·(s+z_x)(s+z_in)/[s²(s+p1)(s+p2)]
      K = kd_x·(g/I)·kd_θ = 176.58,  z_x = kp_x/kd_x ≈ 0.889
      OL poles: {0, 0, -4, -16}  |  OL zeros: {-0.889, -3.2}
      Design K=176.58  →  4 CL poles
    """
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")

        g_over_I     = g_grav / I                   # 78.48
        inner_zero   = kp_theta / kd_theta          # 3.2  (controller zero)
        outer_zero_x = kp_x / kd_x                 # 0.889 (outer controller zero)
        K_inner      = kd_theta / I                 # 20.0
        K_outer      = kd_x * g_over_I * kd_theta  # 176.58

        # Inner: L(s) = (s + 3.2) / s²   [K factored out]
        sys_inner_rl = control.tf([1.0, inner_zero], [1.0, 0.0, 0.0])
        ol_poles_in  = [0.0, 0.0]
        ol_zeros_in  = [-inner_zero]

        # Outer: L(s) = (s+0.889)(s+3.2) / [s²(s+4)(s+16)]   [K factored out]
        num_out = list(np.polymul([1.0, outer_zero_x], [1.0, inner_zero]))   # (s+0.889)(s+3.2)
        den_out = list(np.polymul([1.0, 0.0, 0.0],    [1.0, 20.0, 64.0]))   # s²(s+4)(s+16)
        sys_outer_rl = control.tf(num_out, den_out)
        ol_poles_out = [0.0, 0.0, -4.0, -16.0]
        ol_zeros_out = [-outer_zero_x, -inner_zero]

        # CL poles at design K
        cl_inner = control.feedback(K_inner * sys_inner_rl, 1).poles()
        cl_outer = control.feedback(K_outer * sys_outer_rl, 1).poles()

    configs = [
        dict(
            sys      = sys_inner_rl,
            K_chosen = K_inner,
            K_max    = K_inner * 3.5,       # 70 — show well past design
            label    = "Inner Loop (Attitude)",
            subtitle = (f"L(s) = K·(s+{inner_zero:.1f})/s²"
                        f"   K_design = kd_θ/I = {K_inner:.0f}"),
            color    = "#1f77b4",
            ol_poles = ol_poles_in,
            ol_zeros = ol_zeros_in,
            cl_poles = cl_inner,
            xlim     = (-22, 3),
            ylim     = (-10, 10),
        ),
        dict(
            sys      = sys_outer_rl,
            K_chosen = K_outer,
            K_max    = K_outer * 3.0,       # ~530 — show well past design
            label    = "Outer Loop (Position)",
            subtitle = (f"L(s) = K·(s+{outer_zero_x:.3f})(s+{inner_zero:.1f})"
                        f" / [s²(s+4)(s+16)]   K_design={K_outer:.1f}"),
            color    = "#d62728",
            ol_poles = ol_poles_out,
            ol_zeros = ol_zeros_out,
            cl_poles = cl_outer,
            xlim     = (-22, 3),
            ylim     = (-15, 15),
        ),
    ]

    fig, axes = plt.subplots(1, 2, figsize=(17, 9))
    fig.suptitle(
        "Simple Cascade PD — Root Locus  (Standard KGH: 1 + K·G(s)H(s) = 0)\n"
        f"Inner: kp_θ={kp_theta}, kd_θ={kd_theta}  |  "
        f"Outer: kp_x={kp_x}, kd_x={kd_x}",
        fontsize=13, fontweight="bold"
    )

    for col, (ax, cfg) in enumerate(zip(axes, configs)):
        color = cfg["color"]
        XLIM  = cfg["xlim"]
        YLIM  = cfg["ylim"]
        cl_poles = cfg["cl_poles"]

        # ── Smooth locus curves ────────────────────────────────────────────────
        K_arr, roots_mat = _smooth_locus(cfg["sys"], cfg["K_max"])
        n_poles = roots_mat.shape[1]

        for j in range(n_poles):
            rj = roots_mat[:, j]
            for mask in [rj.imag >= -1e-6, rj.imag <= 1e-6]:
                seg_r = rj[mask].real
                seg_i = rj[mask].imag
                if len(seg_r) > 1:
                    ax.plot(seg_r, seg_i, "-", color=color, lw=1.8, alpha=0.82,
                            label="Root locus" if j == 0 and mask[0] else None,
                            zorder=2)

        # ── Constant-ζ lines ──────────────────────────────────────────────────
        r_max = abs(XLIM[0])
        for z_line, ls, lw in [(0.5, ":", 0.9), (0.707, "--", 0.9), (1.0, "-.", 0.9)]:
            ang = np.arccos(min(z_line, 0.9999))
            for sign in [1, -1]:
                ax.plot([-r_max * np.cos(ang), 0],
                        [sign * r_max * np.sin(ang), 0],
                        color="gray", ls=ls, lw=lw, alpha=0.40, zorder=1)
            lx = -r_max * 0.75 * np.cos(ang)
            ly =  r_max * 0.75 * np.sin(ang)
            ax.text(lx, ly + 0.3, f"ζ={z_line}", fontsize=7.5, color="gray",
                    ha="center",
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", alpha=0.75))

        # ── Dominant CL ωn arc ────────────────────────────────────────────────
        lhp    = [p for p in cl_poles if p.real < -1e-4]
        dom    = min(lhp, key=lambda p: abs(p.real))
        wn_dom = abs(dom)
        z_dom  = -dom.real / wn_dom if wn_dom > 1e-6 else 0.0
        theta_arc = np.linspace(np.pi / 2, np.pi, 300)
        for wn_c, alp in [(wn_dom * 0.5, 0.28), (wn_dom, 0.72), (wn_dom * 1.5, 0.28)]:
            ax.plot(wn_c * np.cos(theta_arc),  wn_c * np.sin(theta_arc),
                    color="steelblue", lw=0.9, alpha=alp, zorder=1)
            ax.plot(wn_c * np.cos(theta_arc), -wn_c * np.sin(theta_arc),
                    color="steelblue", lw=0.9, alpha=alp, zorder=1)
        ax.text(-wn_dom * 0.05, wn_dom + 0.5, f"ωn={wn_dom:.2f}",
                fontsize=8, color="steelblue", ha="center")

        # ── OL poles: black × (with ×2 label for doubles) ─────────────────────
        unique_poles = {}
        for p in cfg["ol_poles"]:
            key = round(p, 2)
            unique_poles[key] = unique_poles.get(key, 0) + 1

        pole_str = "s = " + ", ".join(
            (f"{int(v)}" if v == int(v) else f"{v:.3f}") +
            (f"(×{cnt})" if cnt > 1 else "")
            for v, cnt in unique_poles.items()
        )
        for i, (pval, cnt) in enumerate(unique_poles.items()):
            ax.plot(pval, 0, "x", color="black", ms=14, mew=2.8, zorder=10,
                    label=f"OL poles: {pole_str}" if i == 0 else None)
            if cnt > 1:
                ax.text(pval + 0.2, 0.8, f"×{cnt}", fontsize=9,
                        color="black", fontweight="bold")

        # ── OL zeros: purple ○ ────────────────────────────────────────────────
        zero_str = "s = " + ", ".join(f"{z:.3f}" for z in cfg["ol_zeros"])
        for i, z in enumerate(cfg["ol_zeros"]):
            ax.plot(z, 0, "o", color="purple", ms=11, mew=2.2,
                    markerfacecolor="white", zorder=10,
                    label=f"OL zeros: {zero_str}" if i == 0 else None)
            offset_y = 3.5 + i * 2.5
            ax.annotate(f"OL zero  s={z:.3f}",
                        xy=(z, 0), xytext=(z - 3.0, offset_y),
                        fontsize=8.5, color="purple",
                        arrowprops=dict(arrowstyle="->", color="purple", lw=1.2))

        # ── CL poles at design K: red × ───────────────────────────────────────
        ax.plot([], [], "x", color="red", ms=10, mew=2.5,
                label=f"CL poles  K={cfg['K_chosen']:.1f}")

        in_view  = [p for p in cl_poles
                    if XLIM[0] <= p.real <= XLIM[1] and YLIM[0] <= p.imag <= YLIM[1]]
        out_view = [p for p in cl_poles if p not in in_view]

        for p in in_view:
            ax.plot(p.real, p.imag, "x", color="red", ms=16, mew=3.0, zorder=11)

        # Annotate CL poles (deduplicate conjugates)
        seen = set()
        ann_y_real = -4.5
        for p in sorted(in_view, key=lambda x: x.real, reverse=True):
            key = (round(p.real, 2), round(abs(p.imag), 2))
            if key in seen:
                continue
            seen.add(key)
            if abs(p.imag) < 0.05:   # real pole
                ax.annotate(f"s = {p.real:.2f}",
                            xy=(p.real, 0), xytext=(p.real + 0.5, ann_y_real),
                            fontsize=8.5, color="red",
                            arrowprops=dict(arrowstyle="->", color="red", lw=1.1))
                ann_y_real -= 2.8
            elif p.imag > 0.05:      # complex pair
                wn_c = abs(p);  z_c = -p.real / wn_c
                ax.annotate(
                    f"s = {p.real:.2f} ± j{p.imag:.2f}\nζ={z_c:.2f}  ωn={wn_c:.2f}",
                    xy=(p.real, p.imag),
                    xytext=(p.real + 2.5, p.imag + 2.5),
                    fontsize=8.5, color="red",
                    bbox=dict(boxstyle="round,pad=0.4", fc="#fff0f0", ec="red", alpha=0.93),
                    arrowprops=dict(arrowstyle="->", color="red", lw=1.2))

        if out_view:
            lines = []
            for p in out_view:
                if p.imag > 0.05:
                    wn_c = abs(p); z_c = -p.real / wn_c
                    lines.append(f"{p.real:.1f}±j{p.imag:.1f}  ζ={z_c:.2f}")
                elif abs(p.imag) < 0.05:
                    lines.append(f"{p.real:.1f}")
            ax.text(0.97, 0.97, "Off-screen CL poles:\n" + "\n".join(lines),
                    transform=ax.transAxes, fontsize=7.5, color="red",
                    va="top", ha="right",
                    bbox=dict(boxstyle="round,pad=0.3", fc="#fff0f0", ec="red", alpha=0.88))

        # ── Info box ──────────────────────────────────────────────────────────
        real_cl = sorted([p for p in cl_poles if abs(p.imag) < 0.05], key=lambda x: x.real)
        cmpl_cl = [p for p in cl_poles if p.imag > 0.05]
        lines = [f"Design K = {cfg['K_chosen']:.1f}"]
        for p in real_cl:
            lines.append(f"Real pole: s = {p.real:.2f}")
        for p in cmpl_cl:
            wn_c = abs(p); z_c = -p.real / wn_c
            lines.append(f"Complex: {p.real:.2f}±j{p.imag:.2f}  ζ={z_c:.2f} ωn={wn_c:.2f}")
        ax.text(0.03, 0.97, "\n".join(lines),
                transform=ax.transAxes, fontsize=8.5, va="top",
                bbox=dict(boxstyle="round,pad=0.45", fc="white", ec=color, lw=1.5, alpha=0.97))

        # ── Axes ──────────────────────────────────────────────────────────────
        ax.axhline(0, color="black", lw=0.8)
        ax.axvline(0, color="black", lw=1.0, ls="--", alpha=0.5)
        ax.set_title(f"{cfg['label']} — Root Locus  (K·G·H)\n{cfg['subtitle']}",
                     fontsize=9.5, fontweight="bold", pad=6)
        ax.set_xlabel("Real part [rad/s]", fontsize=10)
        ax.set_ylabel("Imaginary part [rad/s]", fontsize=10)
        ax.set_xlim(XLIM)
        ax.set_ylim(YLIM)
        ax.grid(True, alpha=0.22)
        ax.legend(fontsize=8.5, loc="lower right", framealpha=0.9, edgecolor=color)

    fig.tight_layout(w_pad=2)
    out = OUT_DIR / "root_locus.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved: {out}")


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def main():
    print("=" * 60)
    print("Simple Cascade PD — Analysis")
    print(f"  Inner: kp_theta={kp_theta}, kd_theta={kd_theta}")
    print(f"  Outer: kp_x={kp_x},   kd_x={kd_x}")
    print(f"  Output: {OUT_DIR}")
    print("=" * 60)

    # ── Bode analysis (requires control library) ──────────────────────────────
    if HAS_CONTROL:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")

            # Build transfer functions
            # Inner: C_θ(s) = kd_theta·s + kp_theta, G_θ(s) = 1/(I·s²)
            G_in  = control.tf([kd_theta, kp_theta], [1]) * control.tf([1/I], [1, 0, 0])
            T_in  = control.feedback(G_in, 1)

            # Outer: effective plant = g/s² × T_in (inner CL is the inner plant for outer)
            # C_x(s) = kd_x·s + kp_x (pure PD)
            P_eff = control.tf([g_grav], [1, 0, 0]) * T_in
            C_out = control.tf([kd_x, kp_x], [1])
            G_out = C_out * P_eff
            T_out = control.feedback(G_out, 1)

        # Open-loop Bode — stability
        plot_ol_bode(
            G_in,
            loop_name="Inner Loop (Attitude)",
            controller_str=f"{kd_theta}s + {kp_theta}",
            plant_str=f"{1/I:.1f}/s²  (= 1/I·s²)",
            zero_freq=kp_theta / kd_theta,
            out_name="ol_bode_inner.png",
        )
        plot_ol_bode(
            G_out,
            loop_name="Outer Loop (Position)",
            controller_str=f"{kd_x}s + {kp_x}",
            plant_str=f"(g/s²)·T_in(s)  — inner CL as plant",
            zero_freq=kp_x / kd_x,
            out_name="ol_bode_outer.png",
        )

        # Closed-loop Bode — performance
        plot_cl_bode(T_in, T_out)

        # Root locus — inner and outer
        plot_root_locus()
    else:
        print("Skipping Bode plots (install 'control' library).")

    # ── Time-domain simulations ───────────────────────────────────────────────

    # 1. Nominal
    print("\nRunning: Nominal...")
    res_nom = run_sim()
    plot_time_domain(
        res_nom,
        title="Nominal — No disturbances",
        out_name="time_nominal.png",
        annotation="No wind, no torque disturbance, no noise."
    )

    # 2. Wind disturbance: 2 N horizontal, t=6→9 s
    print("Running: Wind disturbance...")
    def wind_fn(t):
        return 2.0 if 6.0 <= t <= 9.0 else 0.0

    res_wind = run_sim(F_wind_fn=wind_fn)
    plot_time_domain(
        res_wind,
        title="Wind Disturbance — 2 N horizontal force (t = 6→9 s)",
        out_name="time_wind.png",
        shade_start=6.0, shade_end=9.0,
        shade_label="Wind ON (2 N)",
        annotation="Pure PD cannot reject steady wind (no integral). Permanent tip offset expected."
    )

    # 3. Torque disturbance: 0.15 N·m joint torque, t=6→9 s
    print("Running: Torque disturbance...")
    def torque_fn(t):
        return 0.15 if 6.0 <= t <= 9.0 else 0.0

    res_torque = run_sim(tau_dist_fn=torque_fn)
    plot_time_domain(
        res_torque,
        title="Torque Disturbance — 0.15 N·m at joint (t = 6→9 s)",
        out_name="time_torque.png",
        shade_start=6.0, shade_end=9.0,
        shade_label="Torque ON (0.15 N·m)",
        annotation="Joint torque shifts arm equilibrium. PD cannot fully correct without integral."
    )

    # 4. Noise + saturation: 5 mm position noise, 5 mrad angle noise
    print("Running: Noise + saturation...")
    res_noise = run_sim(noise_std_x=0.005, noise_std_theta=0.005)
    plot_time_domain(
        res_noise,
        title="Sensor Noise + Actuator Saturation — σ_x=5 mm, σ_θ=5 mrad",
        out_name="time_noise_sat.png",
        annotation="Noise averaged by integral; saturation ratio shows actuator headroom usage."
    )

    print("\n" + "=" * 60)
    print(f"All plots saved to: {OUT_DIR}")
    print("=" * 60)


if __name__ == "__main__":
    main()
