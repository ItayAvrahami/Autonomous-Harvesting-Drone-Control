"""
plot_ol_bode.py (updated)
=========================
Open-Loop Bode plots using actual TFs via control library.

Inner: L(s) = 25(s+4) / s^2  (PD controller, correct)
Outer: L(s) = C_pid(s)*g*T_in(s)/s^2  (PID controller, corrected)

Saves:
    outputs/02_ol_bode/bode_inner_marked.png
    outputs/02_ol_bode/bode_outer_marked.png
"""

import numpy as np
import warnings
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path
import control

OUT_DIR = Path(__file__).parent.parent / "outputs" / "02_ol_bode"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# ── System parameters ─────────────────────────────────────────────────────────
I      = 0.125
g      = 9.81
kp_in  = 12.5;  kd_in  = 3.125
# Outer: APPROACH_FAST tuned PD — the nominal outer-loop state per design docs (PM=64°, ζ_eff=0.64)
kp_out = 0.886; kd_out = 0.790; ki_out = 0.000

# ── Build TFs ─────────────────────────────────────────────────────────────────
with warnings.catch_warnings():
    warnings.simplefilter("ignore")
    G_in  = control.tf([kd_in, kp_in], [1]) * control.tf([1/I], [1, 0, 0])
    T_in  = control.feedback(G_in, 1)
    P_eff = control.tf([g], [1, 0, 0]) * T_in
    C_pid = control.tf([kd_out, kp_out], [1])   # PD (no integrator for APPROACH_FAST)
    G_out = C_pid * P_eff
    T_out = control.feedback(G_out, 1)


def eval_tf(num, den, w):
    jw = 1j * w
    return np.polyval(num, jw) / np.polyval(den, jw)


def compute_loop_params(G_ol, G_cl):
    w = np.logspace(-2, 2.5, 15000)
    num, den = G_ol.num[0][0], G_ol.den[0][0]
    L   = eval_tf(num, den, w)
    mag = 20 * np.log10(np.abs(L))
    ph  = np.degrees(np.unwrap(np.angle(L)))
    # Systems with >2 integrators unwrap to +90 instead of -270; fix offset
    if ph[0] > 0:
        ph -= 360

    # Use control.margin() for accurate wc and PM
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        try:
            _, pm_val, _, wgc = control.margin(G_ol)
            wc = float(wgc)
            pm = float(pm_val)
        except Exception:
            crosses = np.where(np.diff(np.sign(mag)))[0]
            wc = float(w[crosses[0]]) if len(crosses) else float(w[np.argmin(np.abs(mag))])
            pm = float(180 + np.interp(wc, w, ph))

    poles = [p for p in G_cl.poles() if p.real < -1e-6]
    dom   = min(poles, key=lambda p: abs(p.real))
    wn    = abs(dom)
    zeta  = -dom.real / wn
    ts    = round(4 / abs(dom.real), 2)
    dom_str = f"s = {dom.real:.3f}" + (f" +/- {abs(dom.imag):.3f}j" if abs(dom.imag) > 0.01 else "")

    zeta_eff = round(pm / 100, 3)   # PM-based effective damping (valid predictor)

    return dict(num=num, den=den, wc=round(wc,2), pm=round(pm,1),
                wn=round(wn,2), zeta=round(zeta,2),
                zeta_eff=zeta_eff, ts=ts, dom_str=dom_str)


p_in  = compute_loop_params(G_in,  control.feedback(G_in,  1))
p_out = compute_loop_params(G_out, T_out)

LOOPS = {
    "inner": dict(
        **p_in,
        title="Inner Open-Loop Bode   L(s) = 25(s+4) / s^2",
        subtitle=f"C(s) = {kd_in}s + {kp_in}   |   G(s) = {1/I:.1f}/s^2   |   L = C*G",
        color="#1f77b4",
        zero_freq=kp_in / kd_in,
        zero_label="Controller zero  s = -4",
        out="bode_inner_marked.png",
    ),
    "outer": dict(
        **p_out,
        title="Outer Open-Loop Bode   L(s) = C_pd(s) * g * T_in(s) / s^2",
        subtitle=(f"C(s) = {kd_out}s + {kp_out}   |   APPROACH_FAST PD (nominal, docs PM=64°)"
                  f"   |   kp={kp_out}, kd={kd_out}, ki={ki_out}"),
        color="#1f77b4",
        zero_freq=kp_out / kd_out,
        zero_label=f"Controller zero  s = -{kp_out/kd_out:.2f}",
        out="bode_outer_marked.png",
    ),
}

for key, p in LOOPS.items():
    w = np.logspace(-2, 2, 8000)
    L     = eval_tf(p["num"], p["den"], w)
    mag   = 20.0 * np.log10(np.abs(L))
    phase = np.degrees(np.unwrap(np.angle(L)))
    # Fix phase offset for systems with >2 integrators
    if phase[0] > 0:
        phase -= 360

    wc          = p["wc"]
    pm          = p["pm"]
    phase_at_wc = -180.0 + pm

    fig, (ax_mag, ax_ph) = plt.subplots(
        2, 1, figsize=(11, 8.5), sharex=True,
        gridspec_kw={"height_ratios": [1, 1], "hspace": 0.06},
    )
    fig.suptitle(p["title"], fontsize=13, fontweight="bold", y=0.99)
    fig.text(0.5, 0.955, p["subtitle"], ha="center", fontsize=9, color="gray")

    # ── MAGNITUDE ─────────────────────────────────────────────────────────────
    ax_mag.semilogx(w, mag, color=p["color"], lw=2.5, zorder=3, label="OL magnitude")
    ax_mag.axhline(0, color="black", ls="--", lw=0.9, alpha=0.55, zorder=2)
    ax_mag.axvline(wc, color="steelblue", ls="--", lw=1.5, alpha=0.85, zorder=2,
                   label=f"Crossover  wc = {wc} rad/s")

    ax_mag.plot(wc, 0, "o", color="steelblue", ms=10, zorder=6)
    ax_mag.annotate(
        f"wc = {wc} rad/s\n(0 dB crossing)",
        xy=(wc, 0), xytext=(wc * 2.5, 22), fontsize=9.5, color="steelblue",
        arrowprops=dict(arrowstyle="->", color="steelblue", lw=1.4),
        bbox=dict(boxstyle="round,pad=0.45", fc="#f0f4ff", ec="steelblue", alpha=0.95),
    )

    if p["zero_freq"] is not None:
        ax_mag.axvline(p["zero_freq"], color="purple", ls=":", lw=1.3, alpha=0.7,
                       label=p["zero_label"])

    mag_mid = np.interp(wc * 0.3, w, mag)
    if phase[0] < -180:
        # Outer (3 integrators): -40 dB/dec visible in mid-freq transition (0.1–1 rad/s)
        mag_40 = np.interp(0.35, w, mag)
        ax_mag.text(0.35, mag_40 - 8, "-40 dB/dec", fontsize=8.5, color="gray",
                    ha="center", style="italic")
        gm_text = "GM = inf  (phase asymptotes to -180 deg, no crossing)"
    else:
        mag_low = np.interp(0.08, w, mag)
        ax_mag.text(0.12, mag_low - 8, "-40 dB/dec", fontsize=8.5, color="gray",
                    ha="center", style="italic")
        gm_text = "GM = inf  (phase never reaches -180 deg)"
    ax_mag.text(wc * 0.25, mag_mid - 8, "-20 dB/dec", fontsize=8.5, color="gray",
                ha="center", style="italic")

    ax_mag.text(0.02, 0.97,
                f"wc = {wc} rad/s\nPM = {pm} deg\n"
                f"ζ_eff ≈ PM/100 = {p['zeta_eff']}\n"
                f"Ts ~= {p['ts']} s   (Ts = 4 / |pole|)\n"
                f"dominant CL pole: {p['dom_str']}",
                transform=ax_mag.transAxes, fontsize=9.5, va="top",
                bbox=dict(boxstyle="round,pad=0.5", fc="white", ec=p["color"], lw=1.8, alpha=0.97))

    ax_mag.set_ylabel("Magnitude [dB]", fontsize=11)
    ax_mag.set_ylim(-50, max(float(mag[w < 0.05].max()) * 1.1, 90))
    ax_mag.legend(fontsize=9, loc="lower left")
    ax_mag.grid(True, which="both", alpha=0.22)
    ax_mag.text(1.1e-2, 1.5, "0 dB", fontsize=8, color="black", alpha=0.6)

    # ── PHASE ─────────────────────────────────────────────────────────────────
    ax_ph.semilogx(w, phase, color=p["color"], lw=2.5, zorder=3, label="OL phase")
    ax_ph.axhline(-180, color="black", ls="--", lw=1.0, alpha=0.55, zorder=2)
    ax_ph.axvline(wc, color="steelblue", ls="--", lw=1.5, alpha=0.85, zorder=2)
    ax_ph.text(1.1e-2, -177, "-180 deg", fontsize=8, color="black", alpha=0.65)

    ax_ph.plot(wc, phase_at_wc, "o", color="steelblue", ms=10, zorder=6)
    ax_ph.annotate(
        f"Phase at wc\n= {phase_at_wc:.0f} deg",
        xy=(wc, phase_at_wc), xytext=(wc * 3.0, phase_at_wc + 25),
        fontsize=9, color="steelblue",
        arrowprops=dict(arrowstyle="->", color="steelblue", lw=1.3),
        bbox=dict(boxstyle="round,pad=0.4", fc="#f0f4ff", ec="steelblue", alpha=0.93),
    )

    ax_ph.annotate("",
        xy=(wc, -180), xytext=(wc, phase_at_wc),
        arrowprops=dict(arrowstyle="<->", color="green", lw=2.2))

    mid_ph = (phase_at_wc + (-180)) / 2
    ax_ph.text(wc * 1.25, mid_ph,
               f"PM = {pm} deg", fontsize=11, color="green", fontweight="bold", va="center",
               bbox=dict(boxstyle="round,pad=0.45", fc="#f0fff0", ec="green", lw=1.5, alpha=0.95))

    ax_ph.fill_betweenx([phase_at_wc, -180], wc * 0.65, wc * 1.55,
                        color="green", alpha=0.10)

    ax_ph.set_xlabel("Frequency [rad/s]", fontsize=11)
    ax_ph.set_ylabel("Phase [deg]", fontsize=11)
    ph_min = min(float(phase.min()), -185)
    ph_max = max(float(phase.max()), 5)
    ax_ph.set_ylim(ph_min - 8, ph_max + 8)
    ax_ph.set_yticks([-180, -135, -90, -45, 0])
    ax_ph.set_xlim(1e-2, 1e2)
    ax_ph.legend(fontsize=9, loc="lower right")
    ax_ph.grid(True, which="both", alpha=0.22)

    fig.tight_layout(rect=[0, 0, 1, 0.955])
    out_path = OUT_DIR / p["out"]
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved: {out_path}")
