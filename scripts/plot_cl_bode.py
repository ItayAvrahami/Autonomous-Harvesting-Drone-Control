"""
plot_cl_bode.py (updated)
==========================
Closed-Loop Bode plots using actual TFs via control library.
Replaces the 2nd-order approximation with real frequency responses.

Saves:
    outputs/03_cl_bode/bode_cl_mag_phase.png
"""

import numpy as np
import warnings
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path
import control

OUT = Path(__file__).parent.parent / "outputs" / "03_cl_bode" / "bode_cl_mag_phase.png"
OUT.parent.mkdir(parents=True, exist_ok=True)

# ── System parameters ─────────────────────────────────────────────────────────
I      = 0.125
g      = 9.81
kp_in  = 12.5;  kd_in  = 3.125
kp_out = 0.886; kd_out = 0.790; ki_out = 0.000   # APPROACH_FAST PD (nominal)

# ── Build TFs ─────────────────────────────────────────────────────────────────
with warnings.catch_warnings():
    warnings.simplefilter("ignore")
    G_in  = control.tf([kd_in, kp_in], [1]) * control.tf([1/I], [1, 0, 0])
    T_in  = control.feedback(G_in, 1)
    P_eff = control.tf([g], [1, 0, 0]) * T_in
    C_pd  = control.tf([kd_out, kp_out], [1])   # PD, no integrator
    G_out = C_pd * P_eff
    T_out = control.feedback(G_out, 1)

# ── Frequency axis ─────────────────────────────────────────────────────────────
w = np.logspace(-1.5, 2.2, 3000)


def cl_freq_response(TF, w):
    """Return (mag_dB, phase_deg) arrays from actual TF."""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        resp = control.frequency_response(TF, w)
    h     = resp.fresp[0, 0, :]
    mag   = 20 * np.log10(np.maximum(np.abs(h), 1e-12))
    phase = np.degrees(np.unwrap(np.angle(h)))
    return mag, phase


def dominant_pole_info(TF):
    """Return (wn, zeta) from dominant (smallest |real|) LHP pole."""
    poles = [p for p in TF.poles() if p.real < -1e-6]
    dom   = min(poles, key=lambda p: abs(p.real))
    wn    = abs(dom)
    zeta  = -dom.real / wn
    return round(wn, 2), round(zeta, 2)


def ol_phase_margin(G_ol):
    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            _, pm, _, _ = control.margin(G_ol)
        return round(float(pm), 0)
    except Exception:
        return float("nan")


# ── Loop configs ───────────────────────────────────────────────────────────────
inner_wn, inner_z = dominant_pole_info(T_in)
outer_wn, outer_z = dominant_pole_info(T_out)
inner_pm = ol_phase_margin(G_in)
outer_pm = ol_phase_margin(G_out)

loops = {
    "Inner": dict(TF=T_in,  wn=inner_wn, zeta=inner_z, pm=inner_pm, color="#1f77b4"),
    "Outer": dict(TF=T_out, wn=outer_wn, zeta=outer_z, pm=outer_pm, color="#d62728"),
}

# ── Figure ─────────────────────────────────────────────────────────────────────
fig, axes = plt.subplots(2, 2, figsize=(14, 9))
fig.suptitle("Closed-Loop Bode Plots -- Magnitude & Phase", fontsize=14, fontweight="bold")

for col, (name, p) in enumerate(loops.items()):
    TF, wn, zeta, pm, color = p["TF"], p["wn"], p["zeta"], p["pm"], p["color"]
    mag, phase = cl_freq_response(TF, w)
    # Clip phase to a sensible range based on system order
    phase_min = max(np.min(phase), -360)

    title_str = f"{name} Loop  (wn={wn} rad/s,  PM={pm:.0f} deg,  zeta={zeta})"

    # ── Magnitude ─────────────────────────────────────────────────────────────
    ax = axes[0][col]
    ax.semilogx(w, mag, color=color, lw=2.5, label=f"CL magnitude  zeta={zeta}")
    ax.axhline(0,  color="gray", ls="--", lw=0.8, alpha=0.7)
    ax.axhline(-3, color="gray", ls=":",  lw=0.8, alpha=0.7, label="-3 dB")
    ax.axvline(wn, color="orange", ls="--", lw=1.2, alpha=0.8, label=f"wn = {wn} rad/s")

    # -3 dB point
    idx_3dB = np.argmin(np.abs(mag + 3))
    w_3dB   = w[idx_3dB]
    ax.plot(w_3dB, -3, "o", color="orange", ms=7, zorder=5)

    # Resonance peak
    peak_idx = np.argmax(mag)
    wr, Mr_dB = w[peak_idx], mag[peak_idx]
    if Mr_dB > 0.1:
        ax.axvline(wr, color="green", ls="--", lw=1.2, alpha=0.8, label=f"wr = {wr:.2f} rad/s")
        ax.plot(wr, Mr_dB, "D", color="green", ms=8, zorder=6)
        ax.annotate(
            f"Resonance peak\nwr={wr:.2f} rad/s\nMr={10**(Mr_dB/20):.4f} ({Mr_dB:.2f} dB)",
            xy=(wr, Mr_dB), xytext=(0.62, 0.82), textcoords="axes fraction", fontsize=9,
            arrowprops=dict(arrowstyle="->", color="green", lw=1.2, connectionstyle="arc3,rad=0.2"),
            bbox=dict(boxstyle="round,pad=0.4", fc="#f0fff0", ec="green", alpha=0.92),
        )
        ax.text(0.02, 0.05, f"-3 dB bandwidth: {w_3dB:.2f} rad/s",
                transform=ax.transAxes, fontsize=9,
                bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="orange", alpha=0.88),
                va="bottom", ha="left")
    else:
        ax.text(0.62, 0.72,
                f"No resonance peak\n(zeta={zeta} > 0.707)\nMr ~= 1.00 (0 dB)\n-3dB BW: {w_3dB:.1f} rad/s",
                transform=ax.transAxes, fontsize=9,
                bbox=dict(boxstyle="round,pad=0.4", fc="#f0fff0", ec="#82b366", alpha=0.92),
                va="top", ha="left")

    ax.set_title(title_str, fontsize=11)
    ax.set_ylabel("Magnitude [dB]", fontsize=10)
    ax.set_ylim(-45, 8)
    ax.set_xlim(w[0], w[-1])
    ax.legend(fontsize=9, loc="lower left")
    ax.grid(True, which="both", alpha=0.3)

    # ── Phase ─────────────────────────────────────────────────────────────────
    ax = axes[1][col]
    ax.semilogx(w, phase, color=color, lw=2.5, label="CL phase")
    ax.axhline(-90,  color="gray", ls="--", lw=0.8, alpha=0.7, label="-90 deg (at wn)")
    ax.axhline(-180, color="red",  ls="--", lw=0.8, alpha=0.7, label="-180 deg (asymptote)")
    ax.axvline(wn,   color="orange", ls="--", lw=1.2, alpha=0.8, label=f"wn = {wn} rad/s")

    idx_90 = np.argmin(np.abs(phase + 90))
    ax.plot(w[idx_90], -90, "o", color="orange", ms=7, zorder=5)
    ax.annotate(
        f"Phase = -90 deg\nat w = {w[idx_90]:.2f} rad/s\n(= wn for 2nd order)",
        xy=(w[idx_90], -90), xytext=(0.35, 0.30), textcoords="axes fraction", fontsize=9,
        arrowprops=dict(arrowstyle="->", color="orange", lw=1.2),
        bbox=dict(boxstyle="round,pad=0.4", fc="#fff8e1", ec="orange", alpha=0.92),
    )

    ax.set_xlabel("Frequency [rad/s]", fontsize=10)
    ax.set_ylabel("Phase [deg]", fontsize=10)
    ax.set_ylim(max(np.min(phase) - 10, -380), 5)
    ax.set_xlim(w[0], w[-1])
    ax.legend(fontsize=9, loc="lower left")
    ax.grid(True, which="both", alpha=0.3)

fig.tight_layout()
fig.savefig(OUT, dpi=150, bbox_inches="tight")
print(f"Saved: {OUT}")
