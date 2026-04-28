"""TEVEL drone task analysis pipeline.

Workflow:
1. Build transfer functions in stages.
2. Run explicit stability checks before deeper analysis.
3. Extract second-order metrics in time and frequency domains.
4. Generate Root Locus and Bode with marked points of interest.
5. Run disturbance simulations and export results.
"""

import json
import logging
from dataclasses import dataclass
from pathlib import Path

import control as ctl
import matplotlib.pyplot as plt
import numpy as np


@dataclass
class Params:
    m: float = 2.0
    g: float = 9.81
    I: float = 0.125
    L: float = 0.5
    fruit_radius: float = 0.04

    kp_theta: float = 12.5
    kd_theta: float = 3.125
    kp_x: float = 0.8
    kd_x: float = 0.9

    tau_max: float = 3.47
    theta_ref_max: float = 0.25
    x_ref_nominal: float = 1.0
    x_ref_saturation: float = 1.2


def setup_logger() -> logging.Logger:
    logger = logging.getLogger("tevel_analysis")
    logger.setLevel(logging.DEBUG)
    logger.handlers.clear()
    handler = logging.StreamHandler()
    handler.setFormatter(logging.Formatter("[%(levelname)s] %(message)s"))
    logger.addHandler(handler)
    return logger


def ensure_dirs(base: Path, logger: logging.Logger) -> tuple[Path, Path]:
    logger.debug(f"ensure_dirs: BEFORE base={base}")
    out_dir = base / "outputs"
    plots_dir = out_dir / "plots"
    plots_dir.mkdir(parents=True, exist_ok=True)
    logger.debug(f"ensure_dirs: AFTER out_dir={out_dir}, plots_dir={plots_dir}")
    return out_dir, plots_dir


def build_transfer_functions(p: Params, logger: logging.Logger) -> dict:
    logger.debug(
        "build_transfer_functions: BEFORE "
        f"I={p.I}, g={p.g}, kp_theta={p.kp_theta}, kd_theta={p.kd_theta}, "
        f"kp_x={p.kp_x}, kd_x={p.kd_x}"
    )
    s = ctl.TransferFunction.s

    # Stage 1: physical plants
    g_theta = 1 / (p.I * s**2)
    g_x_from_theta = p.g / s**2

    # Stage 2: controller structures
    c_theta = p.kd_theta * s + p.kp_theta
    c_x = p.kd_x * s + p.kp_x

    # Stage 3: loop transfer functions
    l_inner = c_theta * g_theta
    t_theta = ctl.feedback(l_inner, 1)

    g_outer = ctl.minreal(g_x_from_theta * t_theta, verbose=False)
    l_outer = c_x * g_outer
    t_x = ctl.feedback(l_outer, 1)

    # Stage 4: tip transfer from x_ref
    sens_outer = ctl.feedback(1, l_outer)  # S = 1/(1+L)
    t_theta_from_ref = ctl.minreal(t_theta * c_x * sens_outer, verbose=False)
    t_tip = ctl.minreal(t_x + p.L * t_theta_from_ref, verbose=False)

    # Stage 5: normalized shapes for root-locus gain scans
    l_inner_shape = l_inner / p.kp_theta
    l_outer_shape = l_outer / p.kp_x

    logger.debug("build_transfer_functions: AFTER stage_build_complete=True")
    return {
        "s": s,
        "g_theta": g_theta,
        "g_x_from_theta": g_x_from_theta,
        "c_theta": c_theta,
        "c_x": c_x,
        "l_inner": l_inner,
        "t_theta": t_theta,
        "g_outer": g_outer,
        "l_outer": l_outer,
        "t_x": t_x,
        "t_theta_from_ref": t_theta_from_ref,
        "t_tip": t_tip,
        "l_inner_shape": l_inner_shape,
        "l_outer_shape": l_outer_shape,
    }


def closed_loop_stable(sys) -> bool:
    poles = ctl.poles(sys)
    return bool(np.all(np.real(poles) < 0.0))


def gain_stability_interval(loop_shape, k_values: np.ndarray) -> dict:
    stable_mask = []
    for k in k_values:
        cl = ctl.feedback(k * loop_shape, 1)
        stable_mask.append(closed_loop_stable(cl))
    stable_mask = np.array(stable_mask, dtype=bool)
    if not np.any(stable_mask):
        return {"stable_exists": False, "k_min": None, "k_max": None}
    return {
        "stable_exists": True,
        "k_min": float(k_values[np.argmax(stable_mask)]),
        "k_max": float(k_values[len(k_values) - 1 - np.argmax(stable_mask[::-1])]),
    }


def routh_first_column(coeffs: np.ndarray) -> list[float]:
    coeffs = np.array(coeffs, dtype=float)
    n = len(coeffs)
    cols = int(np.ceil(n / 2))
    table = np.zeros((n, cols), dtype=float)

    table[0, : len(coeffs[0::2])] = coeffs[0::2]
    table[1, : len(coeffs[1::2])] = coeffs[1::2]

    eps = 1e-9
    for i in range(2, n):
        if abs(table[i - 1, 0]) < eps:
            table[i - 1, 0] = eps
        for j in range(cols - 1):
            a = table[i - 1, 0]
            b = table[i - 2, 0]
            c = table[i - 2, j + 1]
            d = table[i - 1, j + 1]
            table[i, j] = (a * c - b * d) / a
    return table[:, 0].tolist()


def save_root_locus_with_markers(loop_shape, chosen_k: float, title: str, out_path: Path, logger: logging.Logger):
    logger.debug(f"save_root_locus_with_markers: BEFORE title={title}, out_path={out_path}, chosen_k={chosen_k}")
    fig, ax = plt.subplots(figsize=(7.4, 5.4))
    ctl.root_locus_plot(loop_shape, ax=ax, plot=True)
    cl = ctl.feedback(chosen_k * loop_shape, 1)
    poles = ctl.poles(cl)
    ax.scatter(np.real(poles), np.imag(poles), marker="x", s=70, color="red", label=f"Chosen K={chosen_k:.3f}")
    ax.axvline(0.0, color="black", linestyle="--", linewidth=1.0)
    ax.set_title(title)
    ax.set_xlabel("Real")
    ax.set_ylabel("Imag")
    ax.grid(True)
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out_path, dpi=170)
    plt.close(fig)
    logger.debug(f"save_root_locus_with_markers: AFTER saved={out_path}")


def bode_data(sys, omega: np.ndarray):
    mag, phase, _omega = ctl.frequency_response(sys, omega)
    mag_db = 20 * np.log10(np.maximum(np.abs(mag), 1e-16))
    phase_deg = np.degrees(np.unwrap(np.angle(phase)))
    return mag_db, phase_deg


def save_bode_with_markers(sys, title: str, out_path: Path, logger: logging.Logger):
    logger.debug(f"save_bode_with_markers: BEFORE title={title}, out_path={out_path}")
    omega = np.logspace(-2, 2, 1200)
    mag_db, phase_deg = bode_data(sys, omega)
    gm, pm, wg, wp = ctl.margin(sys)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.2, 6.8), sharex=True)
    ax1.semilogx(omega, mag_db, color="tab:blue", linewidth=1.7)
    ax1.axhline(0.0, color="gray", linestyle="--", linewidth=1.0)
    ax1.set_ylabel("Magnitude [dB]")
    ax1.grid(True, which="both")

    ax2.semilogx(omega, phase_deg, color="tab:orange", linewidth=1.7)
    ax2.axhline(-180.0, color="gray", linestyle="--", linewidth=1.0)
    ax2.set_ylabel("Phase [deg]")
    ax2.set_xlabel("Frequency [rad/s]")
    ax2.grid(True, which="both")

    if np.isfinite(wp) and wp > 0:
        mag_at_wp = np.interp(np.log10(wp), np.log10(omega), mag_db)
        phase_at_wp = np.interp(np.log10(wp), np.log10(omega), phase_deg)
        ax1.scatter([wp], [mag_at_wp], color="red", s=45, zorder=5)
        ax1.annotate(f"wc={wp:.2f}", (wp, mag_at_wp), textcoords="offset points", xytext=(8, 8), fontsize=9)
        ax2.scatter([wp], [phase_at_wp], color="red", s=45, zorder=5)
        ax2.annotate(f"PM={pm:.1f}°", (wp, phase_at_wp), textcoords="offset points", xytext=(8, 8), fontsize=9)

    if np.isfinite(wg) and wg > 0:
        mag_at_wg = np.interp(np.log10(wg), np.log10(omega), mag_db)
        phase_at_wg = np.interp(np.log10(wg), np.log10(omega), phase_deg)
        ax1.scatter([wg], [mag_at_wg], color="purple", s=45, zorder=5)
        ax2.scatter([wg], [phase_at_wg], color="purple", s=45, zorder=5)
        ax1.annotate(f"wg={wg:.2f}", (wg, mag_at_wg), textcoords="offset points", xytext=(8, -14), fontsize=9)

    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out_path, dpi=170)
    plt.close(fig)
    logger.debug(f"save_bode_with_markers: AFTER saved={out_path}")
    return gm, pm, wg, wp


def time_metrics(t: np.ndarray, y: np.ndarray, target: float) -> dict:
    final = float(y[-1])
    steady_state_error = float(target - final)
    peak = float(np.max(y))
    peak_index = int(np.argmax(y))
    peak_time = float(t[peak_index])
    overshoot = 0.0 if target == 0 else max(0.0, (peak - target) / abs(target) * 100.0)

    low = 0.1 * target
    high = 0.9 * target
    idx_low = np.where(y >= low)[0]
    idx_high = np.where(y >= high)[0]
    rise_time = float(t[idx_high[0]] - t[idx_low[0]]) if len(idx_low) > 0 and len(idx_high) > 0 else None

    band = 0.02 * max(abs(target), 1e-6)
    idx_out = np.where(np.abs(y - target) > band)[0]
    settling_time = float(t[idx_out[-1]]) if len(idx_out) > 0 and idx_out[-1] < len(t) - 1 else 0.0

    return {
        "final": final,
        "steady_state_error": steady_state_error,
        "peak": peak,
        "overshoot_percent": overshoot,
        "rise_time_10_90_s": rise_time,
        "peak_time_s": peak_time,
        "settling_time_2pct_s": settling_time,
    }


def dominant_second_order_params(sys) -> dict:
    poles = ctl.poles(sys)
    poles = sorted(poles, key=lambda x: np.real(x), reverse=True)
    dom = poles[:2] if len(poles) >= 2 else poles

    if len(dom) == 0:
        return {"zeta": None, "wn": None, "class": "unknown", "dominant_poles": []}

    if np.iscomplex(dom[0]) and len(dom) > 1:
        p = dom[0]
        sigma = -np.real(p)
        wd = abs(np.imag(p))
        wn = float(np.sqrt(sigma**2 + wd**2))
        zeta = float(sigma / wn) if wn > 0 else None
    else:
        # Real dominant poles => treat as over/critical region approximation
        p = dom[0]
        wn = float(abs(np.real(p)))
        zeta = 1.2

    if zeta is None:
        cls = "unknown"
    elif zeta < 1.0:
        cls = "underdamped"
    elif abs(zeta - 1.0) < 0.05:
        cls = "critically damped"
    else:
        cls = "overdamped"

    return {
        "zeta": zeta,
        "wn": wn,
        "class": cls,
        "dominant_poles": [complex(x) for x in dom],
    }


def closed_loop_bandwidth(sys) -> float | None:
    omega = np.logspace(-2, 2, 2000)
    mag, _, _ = ctl.frequency_response(sys, omega)
    mag_abs = np.abs(mag)
    mag0 = float(mag_abs[0])
    target = mag0 / np.sqrt(2.0)
    idx = np.where(mag_abs <= target)[0]
    if len(idx) == 0:
        return None
    return float(omega[idx[0]])


def disturbance_profile(name: str, t: float, p: Params) -> tuple[float, float, float]:
    if name == "nominal":
        return p.x_ref_nominal, 0.0, 0.0
    if name == "wind":
        fx = 2.0 if 3.0 <= t <= 5.0 else 0.0
        return p.x_ref_nominal, fx, 0.0
    if name == "torque":
        tau_d = 0.22 if 3.0 <= t <= 4.5 else 0.0
        return p.x_ref_nominal, 0.0, tau_d
    if name == "saturation":
        fx = 0.8 if 2.5 <= t <= 5.5 else 0.0
        return p.x_ref_saturation, fx, 0.0
    return p.x_ref_nominal, 0.0, 0.0


def simulate_case(
    p: Params,
    logger: logging.Logger,
    case_name: str,
    t_end: float = 12.0,
    dt: float = 0.01,
    enable_noise: bool = False,
):
    logger.debug(
        "simulate_case: BEFORE "
        f"case_name={case_name}, t_end={t_end}, dt={dt}, enable_noise={enable_noise}"
    )
    rng = np.random.default_rng(7)
    t_grid = np.arange(0.0, t_end + dt, dt)
    x = np.zeros_like(t_grid)
    x_dot = np.zeros_like(t_grid)
    theta = np.zeros_like(t_grid)
    theta_dot = np.zeros_like(t_grid)
    x_ref_vec = np.zeros_like(t_grid)

    for k in range(len(t_grid) - 1):
        t = t_grid[k]
        x_ref, fx_dist, tau_dist = disturbance_profile(case_name, t, p)
        x_ref_vec[k] = x_ref

        x_meas = x[k]
        theta_meas = theta[k]
        x_dot_meas = x_dot[k]
        theta_dot_meas = theta_dot[k]

        if enable_noise:
            x_meas += rng.normal(0.0, 0.005)
            theta_meas += rng.normal(0.0, 0.002)

        theta_ref_cmd = p.kp_x * (x_ref - x_meas) + p.kd_x * (0.0 - x_dot_meas)
        theta_ref = np.clip(theta_ref_cmd, -p.theta_ref_max, p.theta_ref_max)
        tau_cmd = p.kp_theta * (theta_ref - theta_meas) + p.kd_theta * (0.0 - theta_dot_meas)
        tau_limit = 0.6 if case_name == "saturation" else p.tau_max
        tau = np.clip(tau_cmd, -tau_limit, tau_limit)

        x_ddot = p.g * theta[k] + fx_dist / p.m
        theta_ddot = (tau + tau_dist) / p.I

        x_dot[k + 1] = x_dot[k] + x_ddot * dt
        x[k + 1] = x[k] + x_dot[k + 1] * dt
        theta_dot[k + 1] = theta_dot[k] + theta_ddot * dt
        theta[k + 1] = theta[k] + theta_dot[k + 1] * dt

    x_ref_vec[-1] = disturbance_profile(case_name, t_grid[-1], p)[0]
    x_tip = x + p.L * theta
    e_tip = x_ref_vec - x_tip

    result = {
        "t": t_grid,
        "x": x,
        "theta": theta,
        "x_ref": x_ref_vec,
        "x_tip": x_tip,
        "e_tip": e_tip,
        "case": case_name,
    }
    logger.debug(
        "simulate_case: AFTER "
        f"case_name={case_name}, final_x={x[-1]:.4f}, final_theta={theta[-1]:.4f}, final_e_tip={e_tip[-1]:.4f}"
    )
    return result


def save_time_plot(case_data: dict, out_path: Path, title: str, p: Params, logger: logging.Logger):
    logger.debug(f"save_time_plot: BEFORE title={title}, out_path={out_path}")
    t = case_data["t"]
    x = case_data["x"]
    x_ref = case_data["x_ref"]
    theta = case_data["theta"]
    x_tip = case_data["x_tip"]
    e_tip = case_data["e_tip"]

    fig, axs = plt.subplots(3, 1, figsize=(9.2, 9.2), sharex=True)
    axs[0].plot(t, x_ref, "k--", label="x_ref")
    axs[0].plot(t, x, label="x")
    axs[0].plot(t, x_tip, label="x_tip")
    axs[0].set_ylabel("Position [m]")
    axs[0].grid(True)
    axs[0].legend(loc="best")

    axs[1].plot(t, theta, color="tab:orange")
    axs[1].set_ylabel("theta [rad]")
    axs[1].grid(True)

    axs[2].plot(t, e_tip, color="tab:red", label="e_tip")
    axs[2].axhline(p.fruit_radius, color="gray", linestyle="--", label="+fruit radius")
    axs[2].axhline(-p.fruit_radius, color="gray", linestyle="--", label="-fruit radius")
    axs[2].set_ylabel("Tip Error [m]")
    axs[2].set_xlabel("Time [s]")
    axs[2].grid(True)
    axs[2].legend(loc="best")

    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out_path, dpi=170)
    plt.close(fig)
    logger.debug(f"save_time_plot: AFTER saved={out_path}")


def save_time_metrics_marked_plot(
    t: np.ndarray,
    y: np.ndarray,
    target: float,
    metrics: dict,
    out_path: Path,
    logger: logging.Logger,
):
    logger.debug(f"save_time_metrics_marked_plot: BEFORE out_path={out_path}")
    fig, ax = plt.subplots(figsize=(9.4, 5.2))
    ax.plot(t, y, label="x_tip", color="tab:blue", linewidth=1.8)
    ax.axhline(target, color="black", linestyle="--", linewidth=1.1, label="target")

    low = 0.1 * target
    high = 0.9 * target
    ax.axhline(low, color="gray", linestyle=":", linewidth=1.0)
    ax.axhline(high, color="gray", linestyle=":", linewidth=1.0)

    idx_low = np.where(y >= low)[0]
    idx_high = np.where(y >= high)[0]
    if len(idx_low) > 0 and len(idx_high) > 0:
        t10 = t[idx_low[0]]
        t90 = t[idx_high[0]]
        ax.scatter([t10, t90], [low, high], color="green", s=45, zorder=5)
        ax.annotate("10%", (t10, low), textcoords="offset points", xytext=(6, 6), fontsize=9)
        ax.annotate("90%", (t90, high), textcoords="offset points", xytext=(6, 6), fontsize=9)
        ax.annotate(
            f"Rise time Tr={metrics['rise_time_10_90_s']:.3f}s",
            (t90, high),
            textcoords="offset points",
            xytext=(30, -20),
            fontsize=9,
            color="green",
        )

    peak = metrics["peak"]
    tp = metrics["peak_time_s"]
    ax.scatter([tp], [peak], color="red", s=50, zorder=5)
    ax.annotate(f"Peak @ Tp={tp:.3f}s", (tp, peak), textcoords="offset points", xytext=(8, 8), fontsize=9, color="red")

    band = 0.02 * max(abs(target), 1e-6)
    ax.axhline(target + band, color="purple", linestyle="--", linewidth=1.0, label="2% band")
    ax.axhline(target - band, color="purple", linestyle="--", linewidth=1.0)
    ts = metrics["settling_time_2pct_s"]
    ax.axvline(ts, color="purple", linestyle="--", linewidth=1.2)
    ax.annotate(f"Settling Ts={ts:.3f}s", (ts, target), textcoords="offset points", xytext=(8, -18), fontsize=9, color="purple")

    info = (
        f"Overshoot = {metrics['overshoot_percent']:.3f}%\n"
        f"Tr(10-90%) = {metrics['rise_time_10_90_s']:.3f}s\n"
        f"Tp = {metrics['peak_time_s']:.3f}s\n"
        f"Ts(2%) = {metrics['settling_time_2pct_s']:.3f}s"
    )
    ax.text(0.02, 0.98, info, transform=ax.transAxes, fontsize=9, va="top", bbox=dict(facecolor="white", alpha=0.8))

    ax.set_title("Nominal Tip Response with Marked Time-Domain Metrics")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("x_tip [m]")
    ax.grid(True)
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out_path, dpi=170)
    plt.close(fig)
    logger.debug(f"save_time_metrics_marked_plot: AFTER saved={out_path}")


def save_damping_pole_map(tip_cl, second_order: dict, out_path: Path, logger: logging.Logger):
    logger.debug(f"save_damping_pole_map: BEFORE out_path={out_path}")
    poles = ctl.poles(tip_cl)
    fig, ax = plt.subplots(figsize=(7.0, 5.2))
    ax.scatter(np.real(poles), np.imag(poles), color="tab:blue", s=55, label="Closed-loop poles")
    ax.axvline(0.0, color="black", linestyle="--", linewidth=1.0)
    ax.axhline(0.0, color="black", linewidth=0.8)

    dom = second_order["dominant_poles"]
    if len(dom) > 0:
        dom_real = [np.real(x) for x in dom]
        dom_imag = [np.imag(x) for x in dom]
        ax.scatter(dom_real, dom_imag, color="red", marker="x", s=70, label="Dominant poles")

    zeta = second_order["zeta"]
    wn = second_order["wn"]
    dclass = second_order["class"]
    ax.set_title(f"Damping View: zeta={zeta}, wn={wn}, class={dclass}")
    ax.set_xlabel("Real")
    ax.set_ylabel("Imag")
    ax.grid(True)
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(out_path, dpi=170)
    plt.close(fig)
    logger.debug(f"save_damping_pole_map: AFTER saved={out_path}")


def peak_abs_after_time(t: np.ndarray, signal: np.ndarray, t_start: float) -> float:
    mask = t >= t_start
    if not np.any(mask):
        return float(np.max(np.abs(signal)))
    return float(np.max(np.abs(signal[mask])))


def json_safe_number(value):
    if value is None:
        return None
    if isinstance(value, str):
        return value
    if np.isfinite(value):
        return float(value)
    return "Infinity"


def main():
    logger = setup_logger()
    base = Path(__file__).resolve().parent
    logger.debug(f"main: BEFORE base={base}")
    p = Params()
    out_dir, plots_dir = ensure_dirs(base, logger)

    tfd = build_transfer_functions(p, logger)

    # Stability checks (must pass before deeper analysis)
    inner_cl = ctl.feedback(tfd["l_inner"], 1)
    outer_cl = ctl.feedback(tfd["l_outer"], 1)
    tip_cl = tfd["t_tip"]

    inner_poles = ctl.poles(inner_cl)
    outer_poles = ctl.poles(outer_cl)
    tip_poles = ctl.poles(tip_cl)

    k_grid = np.logspace(-2, 2, 800)
    inner_stability_range = gain_stability_interval(tfd["l_inner_shape"], k_grid)
    outer_stability_range = gain_stability_interval(tfd["l_outer_shape"], k_grid)

    inner_den = np.squeeze(inner_cl.den[0][0])
    outer_den = np.squeeze(outer_cl.den[0][0])
    inner_routh_col = routh_first_column(inner_den)
    outer_routh_col = routh_first_column(outer_den)

    # Root-locus with marked operating point
    save_root_locus_with_markers(
        tfd["l_inner_shape"],
        p.kp_theta,
        "Inner Loop Root Locus + Chosen Operating Pole Set",
        plots_dir / "root_locus_inner_marked.png",
        logger,
    )
    save_root_locus_with_markers(
        tfd["l_outer_shape"],
        p.kp_x,
        "Outer Loop Root Locus + Chosen Operating Pole Set",
        plots_dir / "root_locus_outer_marked.png",
        logger,
    )

    # Bode with markers
    gm_i, pm_i, wg_i, wc_i = save_bode_with_markers(
        tfd["l_inner"],
        "Inner Open-Loop Bode + Margin Markers",
        plots_dir / "bode_inner_marked.png",
        logger,
    )
    gm_o, pm_o, wg_o, wc_o = save_bode_with_markers(
        tfd["l_outer"],
        "Outer Open-Loop Bode + Margin Markers",
        plots_dir / "bode_outer_marked.png",
        logger,
    )

    # Time-domain scenarios
    nominal = simulate_case(p, logger, "nominal", enable_noise=False)
    wind = simulate_case(p, logger, "wind", enable_noise=False)
    torque = simulate_case(p, logger, "torque", enable_noise=False)
    saturation = simulate_case(p, logger, "saturation", enable_noise=True)

    save_time_plot(nominal, plots_dir / "time_nominal.png", "Nominal Tracking", p, logger)
    save_time_plot(wind, plots_dir / "time_wind_disturbance.png", "Wind Disturbance Scenario", p, logger)
    save_time_plot(torque, plots_dir / "time_torque_disturbance.png", "Torque Disturbance Scenario", p, logger)
    save_time_plot(saturation, plots_dir / "time_saturation_noise.png", "Saturation + Noise Scenario", p, logger)

    nominal_metrics = time_metrics(nominal["t"], nominal["x_tip"], nominal["x_ref"][-1])
    second_order = dominant_second_order_params(tip_cl)
    bw_tip = closed_loop_bandwidth(tip_cl)

    save_time_metrics_marked_plot(
        nominal["t"],
        nominal["x_tip"],
        nominal["x_ref"][-1],
        nominal_metrics,
        plots_dir / "time_nominal_marked_metrics.png",
        logger,
    )
    save_damping_pole_map(
        tip_cl,
        second_order,
        plots_dir / "damping_pole_map.png",
        logger,
    )

    wind_final_err = float(wind["e_tip"][-1])
    torque_final_err = float(torque["e_tip"][-1])
    sat_final_err = float(saturation["e_tip"][-1])
    wind_peak_abs = peak_abs_after_time(wind["t"], wind["e_tip"], 2.0)
    torque_peak_abs = peak_abs_after_time(torque["t"], torque["e_tip"], 2.0)
    sat_peak_abs = peak_abs_after_time(saturation["t"], saturation["e_tip"], 2.0)

    results = {
        "params": p.__dict__,
        "transfer_function_build": {
            "stages": [
                "physical plants: G_theta, G_x/theta",
                "controllers: C_theta, C_x",
                "loops: L_inner, T_theta, G_outer, L_outer",
                "mission transfer: T_tip",
            ]
        },
        "stability": {
            "inner_closed_loop_stable": closed_loop_stable(inner_cl),
            "outer_closed_loop_stable": closed_loop_stable(outer_cl),
            "tip_closed_loop_stable": closed_loop_stable(tip_cl),
            "inner_poles": [[float(np.real(x)), float(np.imag(x))] for x in inner_poles],
            "outer_poles": [[float(np.real(x)), float(np.imag(x))] for x in outer_poles],
            "tip_poles": [[float(np.real(x)), float(np.imag(x))] for x in tip_poles],
            "inner_gain_stability_interval": inner_stability_range,
            "outer_gain_stability_interval": outer_stability_range,
            "inner_routh_first_column": [float(v) for v in inner_routh_col],
            "outer_routh_first_column": [float(v) for v in outer_routh_col],
        },
        "time_domain_second_order_metrics": nominal_metrics,
        "second_order_model_view": {
            "damping_ratio_zeta": json_safe_number(second_order["zeta"]),
            "natural_frequency_wn_rad_s": json_safe_number(second_order["wn"]),
            "damping_class": second_order["class"],
            "dominant_poles": [[float(np.real(x)), float(np.imag(x))] for x in second_order["dominant_poles"]],
        },
        "frequency_domain": {
            "inner": {
                "gain_margin": json_safe_number(gm_i),
                "phase_margin_deg": json_safe_number(pm_i),
                "wc_phase": json_safe_number(wc_i),
                "wg_gain": json_safe_number(wg_i),
            },
            "outer": {
                "gain_margin": json_safe_number(gm_o),
                "phase_margin_deg": json_safe_number(pm_o),
                "wc_phase": json_safe_number(wc_o),
                "wg_gain": json_safe_number(wg_o),
            },
            "tip_closed_loop_bandwidth_rad_s": json_safe_number(bw_tip),
        },
        "disturbance": {
            "final_tip_errors": {
                "wind": wind_final_err,
                "torque": torque_final_err,
                "saturation_noise": sat_final_err,
            },
            "peak_abs_tip_errors_after_2s": {
                "wind": wind_peak_abs,
                "torque": torque_peak_abs,
                "saturation_noise": sat_peak_abs,
            },
        },
    }

    results_json = out_dir / "analysis_results.json"
    results_json.write_text(json.dumps(results, indent=2), encoding="utf-8")

    result_md = out_dir / "analysis_results.md"
    result_md.write_text(
        "\n".join(
            [
                "# Analysis Results (Structured Workflow)",
                "",
                "## 1) Transfer Function Build Stages",
                "- Stage A: physical plants were defined (angle and horizontal motion).",
                "- Stage B: PD controller structures were defined.",
                "- Stage C: inner and outer loop transfer functions were built.",
                "- Stage D: tip transfer function was built for mission-level analysis.",
                "",
                "## 2) Stability Checks (Before Performance Analysis)",
                f"- Inner loop stable: {closed_loop_stable(inner_cl)}",
                f"- Outer loop stable: {closed_loop_stable(outer_cl)}",
                f"- Tip transfer stable: {closed_loop_stable(tip_cl)}",
                f"- Inner gain stable interval (approx): {inner_stability_range}",
                f"- Outer gain stable interval (approx): {outer_stability_range}",
                f"- Inner Routh first column: {[round(v, 5) for v in inner_routh_col]}",
                f"- Outer Routh first column: {[round(v, 5) for v in outer_routh_col]}",
                "",
                "## 3) Second-Order Time-Domain Metrics (Nominal Tip Tracking)",
                f"- Rise time (10-90%): {nominal_metrics['rise_time_10_90_s']}",
                f"- Overshoot [%]: {nominal_metrics['overshoot_percent']:.3f}",
                f"- Peak time [s]: {nominal_metrics['peak_time_s']:.3f}",
                f"- Settling time 2% [s]: {nominal_metrics['settling_time_2pct_s']:.3f}",
                f"- Steady-state error [m]: {nominal_metrics['steady_state_error']:.6f}",
                "",
                "## 4) Damping Interpretation",
                f"- Damping ratio zeta (dominant): {second_order['zeta']}",
                f"- Natural frequency wn [rad/s] (dominant): {second_order['wn']}",
                f"- Damping class: {second_order['class']}",
                "",
                "## 5) Frequency-Domain Results",
                f"- Inner PM [deg]: {pm_i:.3f}, wc [rad/s]: {wc_i:.3f}",
                f"- Outer PM [deg]: {pm_o:.3f}, wc [rad/s]: {wc_o:.3f}",
                f"- Tip closed-loop bandwidth [rad/s]: {bw_tip}",
                "",
                "## 6) Disturbance Results",
                f"- Wind final e_tip [m]: {wind_final_err:.6f}, peak |e_tip| after 2s [m]: {wind_peak_abs:.6f}",
                f"- Torque final e_tip [m]: {torque_final_err:.6f}, peak |e_tip| after 2s [m]: {torque_peak_abs:.6f}",
                f"- Saturation+noise final e_tip [m]: {sat_final_err:.6f}, peak |e_tip| after 2s [m]: {sat_peak_abs:.6f}",
                "",
                "## 7) Marked Plots Produced",
                "- root_locus_inner_marked.png",
                "- root_locus_outer_marked.png",
                "- bode_inner_marked.png",
                "- bode_outer_marked.png",
                "- time_nominal.png",
                "- time_nominal_marked_metrics.png",
                "- time_wind_disturbance.png",
                "- time_torque_disturbance.png",
                "- time_saturation_noise.png",
                "- damping_pole_map.png",
            ]
        ),
        encoding="utf-8",
    )
    logger.debug(f"main: AFTER results_json={results_json}, result_md={result_md}")


if __name__ == "__main__":
    main()
