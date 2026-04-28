from __future__ import annotations

import argparse
import logging
from dataclasses import dataclass

import control as ct
import matplotlib.pyplot as plt
import numpy as np


logger = logging.getLogger(__name__)


@dataclass
class ControllerCase:
    name: str
    controller: ct.TransferFunction
    line_color: str


def build_pd(Kp: float, Kd: float, N: float) -> ct.TransferFunction:
    """Proper PD with first-order derivative filter: Kp + Kd * (N s)/(s + N)."""
    s = ct.TransferFunction([1, 0], [1])
    pd = Kp + Kd * (N * s) / (s + N)
    logger.debug("build_pd: BEFORE Kp=%s Kd=%s N=%s", Kp, Kd, N)
    logger.debug("build_pd: AFTER controller=%s", pd)
    return pd


def build_lead(K: float, z: float, p: float) -> ct.TransferFunction:
    """Lead network: K * (s + z) / (s + p), where p > z."""
    lead = ct.TransferFunction([K, K * z], [1, p])
    logger.debug("build_lead: BEFORE K=%s z=%s p=%s", K, z, p)
    logger.debug("build_lead: AFTER controller=%s", lead)
    return lead


def build_lag(K: float, z: float, p: float) -> ct.TransferFunction:
    """Lag network: K * (s + z) / (s + p), where z > p."""
    lag = ct.TransferFunction([K, K * z], [1, p])
    logger.debug("build_lag: BEFORE K=%s z=%s p=%s", K, z, p)
    logger.debug("build_lag: AFTER controller=%s", lag)
    return lag


def count_rhp_poles(sys: ct.TransferFunction, tol: float = 1e-9) -> int:
    poles = ct.poles(sys)
    count = int(np.sum(np.real(poles) > tol))
    logger.debug("count_rhp_poles: poles=%s count=%s", poles, count)
    return count


def format_margin_value(value: float, unit: str) -> str:
    if np.isinf(value):
        return f"inf {unit}"
    if np.isnan(value):
        return f"nan {unit}"
    return f"{value:.2f} {unit}"


def analyze_case(
    case: ControllerCase,
    plant: ct.TransferFunction,
    plant_for_nyquist: ct.TransferFunction,
    omega: np.ndarray,
) -> dict:
    logger.debug("analyze_case: BEFORE name=%s", case.name)

    open_loop = case.controller * plant
    open_loop_nyq = case.controller * plant_for_nyquist
    gm, pm, wcg, wcp = ct.margin(open_loop)

    gm_db = np.inf if np.isinf(gm) else 20 * np.log10(gm)
    nyq = ct.nyquist_response(
        open_loop_nyq,
        omega=omega,
        warn_encirclements=False,
        warn_nyquist=False,
        indent_radius=1e-4,
    )
    N = int(nyq.count)
    P = count_rhp_poles(open_loop_nyq)
    Z = N + P

    closed_loop = ct.feedback(open_loop, 1)
    cl_rhp = count_rhp_poles(closed_loop)

    logger.debug(
        "analyze_case: AFTER name=%s gm=%s pm=%s wcg=%s wcp=%s N=%s P=%s Z=%s cl_rhp=%s",
        case.name,
        gm,
        pm,
        wcg,
        wcp,
        N,
        P,
        Z,
        cl_rhp,
    )

    return {
        "case": case,
        "L": open_loop,
        "T": closed_loop,
        "gm": gm,
        "gm_db": gm_db,
        "pm": pm,
        "wcg": wcg,
        "wcp": wcp,
        "N": N,
        "P": P,
        "Z": Z,
        "cl_rhp": cl_rhp,
    }


def plot_nyquist(ax: plt.Axes, analyses: list[dict], omega: np.ndarray) -> None:
    for result in analyses:
        case = result["case"]
        resp = ct.frequency_response(result["L"], omega)[0]
        x = np.real(resp)
        y = np.imag(resp)

        ax.plot(x, y, color=case.line_color, lw=2, label=f"{case.name} (+jω)")
        ax.plot(x, -y, color=case.line_color, lw=1.2, ls="--", label=f"{case.name} (-jω)")

        idx_arrow = len(x) // 4
        ax.annotate(
            "",
            xy=(x[idx_arrow + 1], y[idx_arrow + 1]),
            xytext=(x[idx_arrow], y[idx_arrow]),
            arrowprops={"arrowstyle": "->", "color": case.line_color, "lw": 1.6},
        )

    ax.plot([-1], [0], "ro", ms=8, label="Critical point (-1, 0)")
    ax.axhline(0, color="0.5", lw=0.8)
    ax.axvline(0, color="0.5", lw=0.8)
    ax.grid(True, which="both", alpha=0.3)
    ax.set_title("Nyquist Plot (Open Loop)")
    ax.set_xlabel("Re")
    ax.set_ylabel("Im")
    ax.set_xlim([-3.0, 1.0])
    ax.set_ylim([-3.0, 3.0])
    ax.legend(loc="upper right", fontsize=8)


def plot_root_locus_like(ax: plt.Axes, result: dict, k_values: np.ndarray) -> None:
    L = result["L"]
    poles_real = []
    poles_imag = []

    for idx, k in enumerate(k_values):
        cl_poles = ct.poles(ct.feedback(k * L, 1))
        logger.debug("plot_root_locus_like: k_index=%s k_value=%s poles=%s", idx, k, cl_poles)
        poles_real.extend(np.real(cl_poles))
        poles_imag.extend(np.imag(cl_poles))

    case = result["case"]
    ax.scatter(poles_real, poles_imag, s=7, alpha=0.6, color=case.line_color, label=case.name)


def plot_step_responses(ax: plt.Axes, analyses: list[dict], t: np.ndarray) -> None:
    for result in analyses:
        case = result["case"]
        tout, yout = ct.step_response(result["T"], T=t)
        logger.debug("plot_step_responses: case=%s final_value=%s", case.name, yout[-1])
        ax.plot(tout, yout, lw=2, color=case.line_color, label=case.name)

    ax.grid(True, alpha=0.3)
    ax.set_title("Closed-Loop Step Response")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Output")
    ax.legend(loc="best")


def plot_bode_magnitude(ax: plt.Axes, analyses: list[dict], omega: np.ndarray) -> None:
    for result in analyses:
        case = result["case"]
        mag, _, _ = ct.frequency_response(result["L"], omega)
        mag_db = 20 * np.log10(np.maximum(mag, 1e-12))
        ax.semilogx(omega, mag_db, lw=2, color=case.line_color, label=case.name)

    ax.axhline(0, color="0.4", lw=0.8, ls="--")
    ax.grid(True, which="both", alpha=0.3)
    ax.set_title("Open-Loop Magnitude (for crossover)")
    ax.set_xlabel("Frequency [rad/s]")
    ax.set_ylabel("Magnitude [dB]")
    ax.legend(loc="best")


def print_summary_table(analyses: list[dict]) -> None:
    print("\n=== Stability Summary (Nyquist + Margins) ===")
    print("Name       | GM [dB]   | PM [deg] | w_g [rad/s] | w_p [rad/s] | N | P | Z | CL RHP poles")
    print("-----------+-----------+----------+-------------+-------------+---+---+---+-------------")

    for result in analyses:
        case = result["case"]
        gm_txt = format_margin_value(result["gm_db"], "dB")
        pm_txt = format_margin_value(result["pm"], "deg")
        wcg_txt = format_margin_value(result["wcg"], "rad/s")
        wcp_txt = format_margin_value(result["wcp"], "rad/s")
        print(
            f"{case.name:<10} | {gm_txt:<9} | {pm_txt:<8} | {wcg_txt:<11} | {wcp_txt:<11} | "
            f"{result['N']:<1} | {result['P']:<1} | {result['Z']:<1} | {result['cl_rhp']:<11}"
        )

    print("\nNyquist note: N/P/Z are computed on a slightly regularized model")
    print("to avoid imaginary-axis poles in the contour test.")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Drone attitude loop visualizer (double integrator plant).")
    parser.add_argument("--J", type=float, default=0.03, help="Moment of inertia [kg*m^2].")
    parser.add_argument(
        "--nyquist-eps",
        type=float,
        default=0.05,
        help="Small pole shift [rad/s] used only for Nyquist criterion counting.",
    )
    parser.add_argument("--debug", action="store_true", help="Enable debug logs.")
    parser.add_argument(
        "--save",
        type=str,
        default="",
        help="If provided, save the figure to this path instead of only showing it.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    logging.basicConfig(
        level=logging.DEBUG if args.debug else logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s",
    )

    logger.debug(
        "main: BEFORE args J=%s nyquist_eps=%s debug=%s save=%s",
        args.J,
        args.nyquist_eps,
        args.debug,
        args.save,
    )

    # Drone rotational plant: theta(s)/tau(s) = 1 / (J s^2)
    G = ct.TransferFunction([1], [args.J, 0, 0])
    # Regularized model for strict Nyquist counting.
    G_nyq = ct.TransferFunction([1], [args.J, 2 * args.J * args.nyquist_eps, args.J * args.nyquist_eps**2])

    # Tuned examples (starting point, not final hardware tuning).
    pd = build_pd(Kp=1.8, Kd=0.16, N=60)
    lead = build_lead(K=0.8, z=3.0, p=30.0)
    lag = build_lag(K=1.0, z=0.9, p=0.15)
    lead_lag = lead * lag

    cases = [
        ControllerCase("PD", pd, "tab:blue"),
        ControllerCase("Lead", lead, "tab:green"),
        ControllerCase("Lead-Lag", lead_lag, "tab:orange"),
    ]

    omega = np.logspace(-2, 3, 4000)
    analyses = [analyze_case(case, G, G_nyq, omega) for case in cases]

    print_summary_table(analyses)

    fig = plt.figure(figsize=(15, 10))

    ax1 = fig.add_subplot(2, 2, 1)
    plot_nyquist(ax1, analyses, omega)

    ax2 = fig.add_subplot(2, 2, 2)
    k_sweep = np.logspace(-2, 2, 250)
    for result in analyses:
        plot_root_locus_like(ax2, result, k_sweep)
    ax2.axvline(0, color="0.5", lw=0.8)
    ax2.axhline(0, color="0.5", lw=0.8)
    ax2.grid(True, alpha=0.3)
    ax2.set_title("Root Locus-Style Pole Sweep (k * L(s))")
    ax2.set_xlabel("Real")
    ax2.set_ylabel("Imag")
    ax2.legend(loc="best")

    ax3 = fig.add_subplot(2, 2, 3)
    plot_bode_magnitude(ax3, analyses, omega)

    ax4 = fig.add_subplot(2, 2, 4)
    t = np.linspace(0, 8, 1200)
    plot_step_responses(ax4, analyses, t)

    plt.tight_layout()

    if args.save:
        plt.savefig(args.save, dpi=170)
        print(f"Saved figure to: {args.save}")

    plt.show()
    logger.debug("main: AFTER completed")


if __name__ == "__main__":
    main()
