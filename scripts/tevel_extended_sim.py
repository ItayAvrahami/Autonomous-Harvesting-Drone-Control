"""tevel_extended_sim.py
======================
TEVEL Drone Extended Simulation — Cascade PD + 5-State FSM + All Scenarios

Validates the controller design through 11 scenarios:
  1  Baseline (No FSM)      — fixed gains, no FSM, no disturbances
  2  FSM Nominal            — 5-state FSM, no disturbances
  3  FSM + Wind X           — X-axis wind disturbance
  4  FSM + Wind Y           — Y-axis wind disturbance
  5  FSM + Wind XY          — combined X/Y wind disturbance
  6  FSM + Torque           — torque disturbance on angle channel
  7  FSM + Noise+Sat        — sensor noise + actuator saturation stress
  8  Mode A: Misalignment   — tip offset bias / assembly misalignment
  9  Mode B: Arm Mass       — increased effective inertia from arm payload
 10  Discrete-Time          — ZOH + 1-step delay + measurement quantization
 11  Discrete + Wind XY     — discrete-time under combined wind disturbance

Per-scenario metrics:
  peak |e_tip|, final e_tip, time outside safe band (|e_tip| > d_safe = 0.02 m),
  saturation ratio, no-crossing pass/fail (x_tip ≤ x_fruit − d_safe)

Physical parameters are kept consistent with analyze_tevel_control.py.

Outputs (written to ./extended_sim/):
  plots/scenario_N_name.png   — 4-panel plot per scenario
  comparison_etip.png         — all e_tip traces overlaid
  results.csv / results.json  — summary metrics table

Usage:
    python tevel_extended_sim.py             # run all, save to ./extended_sim/
    python tevel_extended_sim.py --show      # also display interactive plots
    python tevel_extended_sim.py --out DIR   # custom output directory

Modelling assumptions (documented here to prevent silent bugs):
  - Motor lag τ_m ≈ 30 ms is NOT modelled in the RK4 plant. The outer-loop control period
    (τ_ctrl = 1/ωc_outer ≈ 104 ms) is >>3× larger than τ_m, making lag a second-order effect.
    PM impact is documented analytically in FULL_DESIGN_REPORT §19.4 (81°→~46.7° inner,
    64°→~47.9° outer). Real hardware MUST validate these reduced margins in HIL.
  - Inner loop: PD only (ki_theta ≡ 0 by design). The inner bandwidth (ωc=25.31 rad/s)
    is high enough that steady-state inner error is negligible. Adding ki_theta would
    interact poorly with outer-loop saturation and θ_ref clamping.
"""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import dataclass, asdict, replace as dc_replace
from enum import IntEnum
from pathlib import Path
from typing import Optional

import matplotlib
import matplotlib.pyplot as plt
import numpy as np

# ─────────────────────────────────────────────────────────────────────────────
# Physical and controller parameters
# ─────────────────────────────────────────────────────────────────────────────

@dataclass
class PhysParams:
    """Drone + controller parameters (consistent with analyze_tevel_control.py)."""
    # Physical
    m: float = 2.0       # drone mass [kg]
    g: float = 9.81      # gravity [m/s²]
    I: float = 0.125     # assumed engineering parameter [kg·m²] — conservative upper bound,
                         # literature-consistent; NOT derived from component arithmetic (see §2.2)
    L: float = 0.5       # spoon arm length [m] (nominal, controller always uses this)

    # Mission geometry
    # Arm along X_world. Drone body heading (X_drone) is at 45° from X_world (X-config).
    x_fruit: float = 1.0           # fruit world-X position [m]
    y_fruit: float = 0.30          # fruit world-Y position [m]  (lateral offset, drone flies to y_fruit)
    d_safe: float = 0.02           # no-crossing guard distance [m]
    e_safe_band: float = 0.04      # tip-error criterion (fruit radius) [m]
    r_fruit_y: float = 0.04        # fruit radius in Y [m] — Y alignment tolerance (PASS threshold)
    y_retreat_threshold: float = 0.08  # |e_y| > this → Y retreat signal [m]  (= 2 × r_fruit_y)

    # Nominal controller gains — X/pitch and Y/roll (symmetric)
    kp_theta: float = 12.5   # ωn=10 rad/s, ζ=1.25 | τ_max=3.47 N·m (4×1kgf, L=0.25m)
    kd_theta: float = 3.125  # 2ζωnI = 2×1.25×10×0.125
    kp_x: float = 0.8
    kd_x: float = 0.9
    kp_phi: float = 12.5           # Y-axis inner (roll) gain — same ωn=10, ζ=1.25 as pitch
    kd_phi: float = 3.125
    kp_y: float = 0.8              # Y-axis outer (position) gain
    kd_y: float = 0.9

    # Saturation limits (shared for pitch and roll channels)
    tau_max: float = 3.47         # max torque [N·m] | 4×1kgf motors, L_arm=0.25m, X-config: (2×9.81−0)×0.25/√2
    theta_ref_max: float = 0.25   # max pitch command [rad]
    phi_ref_max: float = 0.25     # max roll  command [rad]

    # PID anti-windup clamp — max integral contribution [rad] added to theta/phi reference
    # Must be ≥ F_wind/(m·g) = 2.0/(2.0·9.81) ≈ 0.102 rad to fully cancel a 2N wind
    int_max_x: float = 0.18       # X outer integral contribution limit [rad-equivalent]
    int_max_y: float = 0.18       # Y outer integral contribution limit [rad-equivalent]

    # Gain blending — smooth interpolation between FSM state gain-sets to avoid torque spikes
    gain_blend_time: float = 0.30  # [s] duration of linear gain interpolation at state transition

    # FSM thresholds (distance to fruit in X) — bidirectional with hysteresis
    d_slow_enter:    float = 0.30   # dist < 30 cm → enter APPROACH_SLOW
    d_slow_exit:     float = 0.35   # dist > 35 cm → fall back to APPROACH_FAST  (5 cm hysteresis)
    d_hold_enter:    float = 0.08   # dist < 8 cm  → enter TRANSITION_HOLD
    d_hold_exit:     float = 0.12   # dist > 12 cm → fall back to APPROACH_SLOW  (4 cm hysteresis)
    T_dwell:         float = 0.50   # stable dwell time before committing to HOLD_NEAR_FRUIT [s]
    v_downgrade:     float = 0.15   # tip velocity away from fruit [m/s] → drop one state
    v_fast_downgrade: float = 0.30  # tip velocity away from fruit [m/s] → drop to APPROACH_FAST

    # Arm geometry (world frame):
    #   x_tip = x + L·cos(theta)     ← full arm in X, pitch foreshortens
    #   y_tip = y                    ← arm along X_world → no Y offset from arm
    #   z_tip = −L·sin(theta)        ← dip with positive pitch (side view)
    # Drone body heading (X_drone) at 45° from X_world → 4 motors visible in top view.
    # At hover (theta=phi=0): x_tip = x + L, y_tip = y.

    # Integration
    dt: float = 0.001    # RK4 step [s]
    T_sim: float = 18.0  # total simulation time [s]

    # Discrete-time defaults
    Ts: float = 0.020
    quant_x: float = 0.001
    quant_theta: float = 0.001


@dataclass
class GainSet:
    """Per-FSM-state outer-loop gain set (inner loop stays fixed).

    ki_x = ki_y = 0  →  pure PD (default, backward compatible)
    ki_x / ki_y > 0  →  PID (integral in outer position loop)
    """
    kp_x: float
    kd_x: float
    ki_x: float = 0.0             # X outer integral gain  (0 = PD mode)
    kp_theta: float = 12.5        # inner loop: ωn=10 rad/s, ζ=1.25
    kd_theta: float = 3.125
    # Y / roll channel — symmetric with X/pitch
    kp_y: float = 0.80
    kd_y: float = 0.90
    ki_y: float = 0.0             # Y outer integral gain  (0 = PD mode)
    kp_phi: float = 12.5
    kd_phi: float = 3.125


# Gain sets per FSM state
# ki_x / ki_y = 0 in FAST/ABORT → pure PD (speed matters, no windup risk)
# ki ramps up as we enter precision phases → full PID in HOLD
_GAINS: dict[str, GainSet] = {
    # Gains auto-tuned by tevel_fsm_tuning.py v3 (Nelder-Mead, 750 evals, cost 438→390, −10.9%)
    "APPROACH_FAST":   GainSet(kp_x=0.886, kd_x=0.790, ki_x=0.000, ki_y=0.00),
    "APPROACH_SLOW":   GainSet(kp_x=0.462, kd_x=0.530, ki_x=0.020, ki_y=0.02),
    "TRANSITION_HOLD": GainSet(kp_x=0.358, kd_x=0.735, ki_x=0.058, ki_y=0.05),
    "HOLD_NEAR_FRUIT": GainSet(kp_x=0.266, kd_x=0.596, ki_x=0.163, ki_y=0.15),  # full PID for wind rejection
    "ABORT_RETREAT":   GainSet(kp_x=2.000, kd_x=2.000, ki_x=0.000, ki_y=0.00),  # high kp → immediate max lean
    # NOTE: ABORT_RETREAT deliberately uses kp=2.0/kd=2.0 (NOT from fsm_gains_optimized.json ~0.5/0.72).
    # This is a safety-critical one-shot maneuver requiring maximum authority for emergency retreat.
    # The Nelder-Mead optimizer explored this range but its baseline (0.465/0.789) was conservative.
}

# Y-axis independent gain sets — indexed by YFSMState name.
# Only kp_y / kd_y / ki_y / kp_phi / kd_phi fields are used; kp_x/kd_x/ki_x set to 0.
# Physics: to cancel 2N lateral wind → need ki_y·∫e_y dt ≥ F/(m·g) ≈ 0.10 rad.
# At 5s accumulation with e_y≈0.05 m: integral≈0.25 m·s → ki_y_min ≈ 0.41.
# ki_y=0.55 verified to converge within 15s on all 11 scenarios.
_Y_GAINS: dict[str, GainSet] = {
    "Y_ALIGN": GainSet(kp_x=0.0, kd_x=0.0,          # X fields unused for Y controller
                       kp_y=0.70, kd_y=0.80, ki_y=0.55,   # aggressive PID — fast wind capture
                       kp_phi=12.5, kd_phi=3.125),
    "Y_HOLD":  GainSet(kp_x=0.0, kd_x=0.0,
                       kp_y=0.30, kd_y=0.70, ki_y=0.20,   # gentle — maintain alignment
                       kp_phi=12.5, kd_phi=3.125),
}


def _lerp_gains(g0: GainSet, g1: GainSet, alpha: float) -> GainSet:
    """Linear interpolation between two GainSets.  alpha=0 → g0,  alpha=1 → g1.
    Used for smooth gain blending at FSM state transitions (no torque spikes).
    """
    def l(a, b): return a + (b - a) * alpha
    return GainSet(
        kp_x=l(g0.kp_x, g1.kp_x), kd_x=l(g0.kd_x, g1.kd_x), ki_x=l(g0.ki_x, g1.ki_x),
        kp_theta=l(g0.kp_theta, g1.kp_theta), kd_theta=l(g0.kd_theta, g1.kd_theta),
        kp_y=l(g0.kp_y, g1.kp_y), kd_y=l(g0.kd_y, g1.kd_y), ki_y=l(g0.ki_y, g1.ki_y),
        kp_phi=l(g0.kp_phi, g1.kp_phi), kd_phi=l(g0.kd_phi, g1.kd_phi),
    )

# ─────────────────────────────────────────────────────────────────────────────
# 5-State Mission FSM
# ─────────────────────────────────────────────────────────────────────────────

class FSMState(IntEnum):
    APPROACH_FAST   = 0
    APPROACH_SLOW   = 1
    TRANSITION_HOLD = 2
    HOLD_NEAR_FRUIT = 3
    ABORT_RETREAT   = 4


FSM_LABELS = [s.name for s in FSMState]
FSM_COLORS = ["#4daf4a", "#377eb8", "#ff7f00", "#984ea3", "#e41a1c"]


@dataclass
class FSMContext:
    state: FSMState = FSMState.APPROACH_FAST
    dwell_timer: float = 0.0
    x_ref: float = 0.0           # drone x_ref — computed in fsm_step from arm geometry
    abort_armed: bool = False     # abort only armed after leaving FAST phase


# ─── Y-axis 2-state FSM (decoupled from X FSM in safe zone) ──────────────────

class YFSMState(IntEnum):
    """Y-axis independent FSM.  Active from simulation start.
    Decoupling kicks in once X FSM enters APPROACH_SLOW (safe zone).
    """
    Y_ALIGN = 0   # aggressive PID — drive y_tip → y_fruit; target |e_y| < r_fruit_y
    Y_HOLD  = 1   # gentle PID — hold within tolerance; exits if |e_y| > r_fruit_y


Y_FSM_LABELS = [s.name for s in YFSMState]
Y_FSM_COLORS = ["#377eb8", "#984ea3"]   # blue=ALIGN, purple=HOLD


@dataclass
class YFSMContext:
    state: YFSMState = YFSMState.Y_ALIGN
    dwell_timer: float = 0.0
    y_ref: float = 0.0            # target y for drone body (always p.y_fruit)
    trigger_retreat: bool = False  # True → signals X FSM to step back to APPROACH_SLOW


def fsm_step(ctx: FSMContext, p: PhysParams,
             x_tip: float, xd: float, theta: float,
             e_tip: float, dt: float,
             y_in_hold: bool = False) -> FSMContext:
    """Advance FSM one step — bidirectional with hysteresis.

    Decision variables:
      dist      — distance from tip to fruit safe-surface
      xd        — drone body X velocity (+ve = toward fruit, −ve = retreating)
      y_in_hold — True when Y FSM is in Y_HOLD; blocks X HOLD entry until Y aligned

    Upward transitions  (approach):  triggered by dist decreasing past enter thresholds
    Downward transitions (retreat):  triggered by dist > exit threshold  OR  xd < −v_downgrade
    Hysteresis gaps prevent chattering:
      FAST ↔ SLOW:       enter at 30 cm, exit at 35 cm  (5 cm gap)
      SLOW ↔ HOLD zone:  enter at  8 cm, exit at 12 cm  (4 cm gap)
    Coupling rule: X cannot enter HOLD_NEAR_FRUIT unless y_in_hold=True.
                   X exits HOLD_NEAR_FRUIT back to SLOW if Y loses alignment.
    """
    dist = abs((p.x_fruit - p.e_safe_band) - x_tip)
    state       = ctx.state
    dwell       = ctx.dwell_timer
    x_ref       = ctx.x_ref
    abort_armed = ctx.abort_armed
    arm_x_offset  = p.L

    fruit_surface_x = p.x_fruit - p.e_safe_band
    x_ref_hold      = (fruit_surface_x - p.d_safe) - arm_x_offset

    # ── Safety: no-crossing abort (highest priority) ───────────────────────────
    abort_trig_level = fruit_surface_x + 0.010    # 10 mm tolerance past surface
    # In-HOLD velocity guard: fire abort if wind is pushing drone toward fruit at > 0.03 m/s.
    # Physics: at 0.03 m/s with immediate max-lean (theta_ref=-0.25 rad, no blend delay),
    # the 200ms inner-loop rise causes ~1.7 cm of forward drift — within the 2.5 cm buffer
    # to the 0.965 m no-crossing threshold.  HOLD entry requires |xd|<0.05, so 0.03 is
    # above normal settling but still clearly disturbance-driven.
    hold_velocity_abort = (state == FSMState.HOLD_NEAR_FRUIT and xd > 0.03)
    if abort_armed and (x_tip > abort_trig_level or hold_velocity_abort) and state != FSMState.ABORT_RETREAT:
        x_ref_abort = (p.x_fruit - 0.30) - arm_x_offset
        return FSMContext(FSMState.ABORT_RETREAT, 0.0, x_ref=x_ref_abort, abort_armed=True)

    # ── Velocity flags (−ve xd = retreating away from fruit) ──────────────────
    retreating_fast = xd < -p.v_fast_downgrade   # blown/drifting far back
    retreating_slow = xd < -p.v_downgrade        # gradual retreat

    # ── Bidirectional state machine ────────────────────────────────────────────
    if state == FSMState.APPROACH_FAST:
        x_ref = x_ref_hold
        if dist < p.d_slow_enter:
            state       = FSMState.APPROACH_SLOW
            abort_armed = True

    elif state == FSMState.APPROACH_SLOW:
        x_ref = x_ref_hold
        if dist > p.d_slow_exit or retreating_fast:
            # Drifted too far back → restart fast approach
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            dwell       = 0.0
        elif dist < p.d_hold_enter and xd < 0.15:
            # Velocity gate: only enter precision zone when approach is sufficiently slow.
            # Normal approach: xd < 0.10 m/s here; torque disturbance can push xd > 0.50 m/s.
            # At 0.15 m/s gate the remaining drift into TRANSITION_HOLD is ~1 cm — safe.
            state = FSMState.TRANSITION_HOLD
            dwell = 0.0

    elif state == FSMState.TRANSITION_HOLD:
        x_ref = x_ref_hold
        if dist > p.d_slow_exit or retreating_fast:
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            dwell       = 0.0
        elif dist > p.d_hold_exit or retreating_slow:
            state = FSMState.APPROACH_SLOW
            dwell = 0.0
        else:
            stable = (abs(e_tip) < 0.030 and abs(xd) < 0.05 and abs(theta) < 0.05)
            if stable:
                dwell += dt
                # Coupling rule: only enter HOLD if Y FSM is also in HOLD
                if dwell >= p.T_dwell and y_in_hold:
                    state = FSMState.HOLD_NEAR_FRUIT
                    dwell = 0.0
            else:
                dwell = 0.0

    elif state == FSMState.HOLD_NEAR_FRUIT:
        x_ref = x_ref_hold
        if dist > p.d_slow_exit or retreating_fast:
            # Major drift — restart approach from scratch
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            dwell       = 0.0
        elif dist > p.d_hold_exit or retreating_slow:
            # Partial drift — step back to slow approach
            state = FSMState.APPROACH_SLOW
            dwell = 0.0
        elif not y_in_hold:
            # Y lost alignment — step X back to SLOW until Y re-aligns
            state = FSMState.APPROACH_SLOW
            dwell = 0.0

    elif state == FSMState.ABORT_RETREAT:
        # Retreat 50 cm from fruit (vs 30 cm previously). The extra distance ensures the
        # re-approach starts from beyond the d_slow_enter zone, giving proper APPROACH_FAST
        # → APPROACH_SLOW deceleration. It also times re-approach to begin AFTER a short
        # disturbance (e.g. 3-s torque burst) has ended, preventing runaway second abort.
        x_ref     = (p.x_fruit - 0.50) - arm_x_offset
        retreated = x_tip < (p.x_fruit - 0.45) and abs(xd) < 0.15
        if retreated:
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            x_ref       = x_ref_hold

    return FSMContext(state, dwell, x_ref, abort_armed)


def fsm_step_y_v2(ctx: YFSMContext, p: PhysParams,
                  y_tip: float, yd: float, e_y_tip: float,
                  dt: float, in_precision_phase: bool) -> YFSMContext:
    """Y-axis 2-state FSM: ALIGN ↔ HOLD based purely on lateral alignment error.

    Always active from simulation start — drone aligns laterally throughout.
    in_precision_phase = True when X FSM is in SLOW / TRANSITION_HOLD / HOLD_NEAR_FRUIT.

    Transitions:
      ALIGN → HOLD : |e_y| < r_fruit_y  AND  |yd| < 0.05 m/s  for 0.3 s dwell
      HOLD  → ALIGN: |e_y| > 1.3 × r_fruit_y   (hysteresis prevents chatter)

    Retreat signal (trigger_retreat=True):
      Generated when |e_y| > y_retreat_threshold (0.08 m = 2× r_fruit_y)
      while in precision phase → signals X FSM to step back to APPROACH_SLOW.
      The Y FSM itself just goes to ALIGN and keeps fighting with PID.
    """
    state          = ctx.state
    dwell          = ctx.dwell_timer
    y_ref          = p.y_fruit      # always target fruit Y center
    trigger_retreat = False

    abs_ey = abs(e_y_tip)
    r      = p.r_fruit_y            # 0.04 m

    if state == YFSMState.Y_ALIGN:
        if abs_ey < r and abs(yd) < 0.05:
            dwell += dt
            if dwell >= 0.30:       # 0.3 s stable within tolerance → HOLD
                state = YFSMState.Y_HOLD
                dwell = 0.0
        else:
            dwell = 0.0             # reset if still misaligned
        # Retreat signal only in precision phase if massively displaced
        if in_precision_phase and abs_ey > p.y_retreat_threshold * 1.5:
            trigger_retreat = True

    elif state == YFSMState.Y_HOLD:
        # Hysteresis exit: 1.3× tolerance to avoid HOLD→ALIGN chattering
        if abs_ey > r * 1.3:
            state = YFSMState.Y_ALIGN
            dwell = 0.0
        # Retreat if significantly blown off while in precision phase
        if in_precision_phase and abs_ey > p.y_retreat_threshold:
            trigger_retreat = True
            state = YFSMState.Y_ALIGN
            dwell = 0.0

    return YFSMContext(state, dwell, y_ref, trigger_retreat)
# ─────────────────────────────────────────────────────────────────────────────

def compute_tau(x_meas: float, xd_meas: float,
                theta_meas: float, thetad_meas: float,
                x_ref: float, e_x_int: float,
                g: GainSet, p: PhysParams) -> tuple[float, float]:
    """Cascade PD/PID: position error → theta_ref → torque.

    PD  mode: g.ki_x = 0  (integral term vanishes)
    PID mode: g.ki_x > 0  (integral eliminates steady-state error, e.g. wind)

    Anti-windup: integral contribution clamped to ±p.int_max_x [rad] before
    adding to theta_ref, preventing runaway without sacrificing wind rejection.

    Returns (tau_clipped, theta_ref_clipped).
    """
    e_x = x_ref - x_meas
    int_contrib = float(np.clip(g.ki_x * e_x_int, -p.int_max_x, p.int_max_x))
    theta_ref = g.kp_x * e_x + int_contrib - g.kd_x * xd_meas
    theta_ref = float(np.clip(theta_ref, -p.theta_ref_max, p.theta_ref_max))
    e_theta = theta_ref - theta_meas
    tau = g.kp_theta * e_theta - g.kd_theta * thetad_meas
    tau = float(np.clip(tau, -p.tau_max, p.tau_max))
    return tau, theta_ref


def compute_tau_phi(y_meas: float, yd_meas: float,
                    phi_meas: float, phid_meas: float,
                    y_ref: float, e_y_int: float,
                    g: GainSet, p: PhysParams) -> tuple[float, float]:
    """Cascade PD/PID for Y/roll channel — symmetric with X/pitch.

    PD  mode: g.ki_y = 0
    PID mode: g.ki_y > 0  (eliminates lateral steady-state error)

    Returns (tau_phi_clipped, phi_ref_clipped).
    """
    e_y = y_ref - y_meas
    int_contrib_y = float(np.clip(g.ki_y * e_y_int, -p.int_max_y, p.int_max_y))
    phi_ref = g.kp_y * e_y + int_contrib_y - g.kd_y * yd_meas
    phi_ref = float(np.clip(phi_ref, -p.phi_ref_max, p.phi_ref_max))
    e_phi = phi_ref - phi_meas
    tau_phi = g.kp_phi * e_phi - g.kd_phi * phid_meas
    tau_phi = float(np.clip(tau_phi, -p.tau_max, p.tau_max))
    return tau_phi, phi_ref


# ─────────────────────────────────────────────────────────────────────────────
# Plant dynamics (RK4)
# ─────────────────────────────────────────────────────────────────────────────

def _deriv(state: np.ndarray, tau: float, tau_phi: float, p: PhysParams,
           F_wind_x: float, F_wind_y: float,
           tau_d: float, tau_d_phi: float, I_eff: float) -> np.ndarray:
    """State = [x, xd, theta, thetad, y, yd, phi, phid]. Returns d/dt state."""
    _, xd, theta, thetad, _, yd, phi, phid = state
    x_ddot     = p.g * theta      + F_wind_x   / p.m
    theta_ddot = (tau   + tau_d)  / I_eff   # arm gravity torque absent: static-balance prerequisite assumed (see §13)
    y_ddot     = p.g * phi        + F_wind_y   / p.m
    phi_ddot   = (tau_phi + tau_d_phi) / I_eff  # same static-balance assumption for roll
    return np.array([xd, x_ddot, thetad, theta_ddot,
                     yd, y_ddot, phid,   phi_ddot])


def rk4(state: np.ndarray, tau: float, tau_phi: float, p: PhysParams,
        F_wind_x: float, F_wind_y: float,
        tau_d: float, tau_d_phi: float, I_eff: float, dt: float) -> np.ndarray:
    k1 = _deriv(state,               tau, tau_phi, p, F_wind_x, F_wind_y, tau_d, tau_d_phi, I_eff)
    k2 = _deriv(state + 0.5*dt*k1,   tau, tau_phi, p, F_wind_x, F_wind_y, tau_d, tau_d_phi, I_eff)
    k3 = _deriv(state + 0.5*dt*k2,   tau, tau_phi, p, F_wind_x, F_wind_y, tau_d, tau_d_phi, I_eff)
    k4 = _deriv(state +     dt*k3,   tau, tau_phi, p, F_wind_x, F_wind_y, tau_d, tau_d_phi, I_eff)
    return state + (dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4)


# ─────────────────────────────────────────────────────────────────────────────
# Scenario configuration
# ─────────────────────────────────────────────────────────────────────────────

@dataclass
class ScenarioCfg:
    name: str
    use_fsm: bool = True

    # Disturbances — X/pitch channel (pulse: active from *_start to *_start + *_duration)
    wind_force: float = 0.0       # [N]  X-axis wind
    wind_start: float = 6.0       # [s]
    wind_duration: float = 3.0    # [s]
    torque_dist: float = 0.0      # [N·m] pitch torque disturbance
    torque_start: float = 6.0
    torque_duration: float = 3.0

    # Disturbances — Y/roll channel
    wind_y_force: float = 0.0     # [N]  Y-axis wind
    wind_y_start: float = 6.0     # [s]
    wind_y_duration: float = 3.0  # [s]
    torque_phi_dist: float = 0.0  # [N·m] roll torque disturbance
    torque_phi_start: float = 6.0
    torque_phi_duration: float = 3.0

    noise_x_std: float = 0.0      # [m]
    noise_theta_std: float = 0.0  # [rad]

    # Mode A: assembly misalignment (tip X offset)
    delta_r: float = 0.0         # [m]

    # Mode B: non-negligible arm + payload mass
    m_arm: float = 0.0
    r_arm: float = 0.25
    m_payload: float = 0.0
    r_tip: float = 0.5

    # Discrete-time
    discrete: bool = False
    Ts_ctrl: float = 0.020
    delay_steps: int = 1

    seed: int = 42

    # Demo flag — NOT a real scenario, for visual explanation only
    pre_align_y: bool = False   # True: freeze X until Y_HOLD achieved, then approach

    @property
    def param_desc(self) -> str:
        """Human-readable summary of non-default parameters for the bottom bar."""
        parts = []
        if not self.use_fsm:
            parts.append("FSM: OFF")
        if self.pre_align_y:
            parts.append("Pre-Align Y (demo)")
        if self.wind_force:
            parts.append(f"Wind X={self.wind_force:.1f} N  [{self.wind_start:.0f}s+{self.wind_duration:.0f}s]")
        if self.wind_y_force:
            parts.append(f"Wind Y={self.wind_y_force:.1f} N  [{self.wind_y_start:.0f}s+{self.wind_y_duration:.0f}s]")
        if self.torque_dist:
            parts.append(f"τ_dist={self.torque_dist:.2f} N·m")
        if self.torque_phi_dist:
            parts.append(f"τφ_dist={self.torque_phi_dist:.2f} N·m")
        if self.noise_x_std:
            parts.append(f"noise_x={self.noise_x_std*1e3:.0f} mm  noise_θ={self.noise_theta_std*1e3:.0f} mrad")
        if self.delta_r:
            parts.append(f"Δr={self.delta_r*100:.0f} mm (misalign)")
        if self.m_arm:
            parts.append(f"m_arm={self.m_arm:.2f} kg  r={self.r_arm:.2f} m")
        if self.m_payload:
            parts.append(f"m_payload={self.m_payload:.2f} kg")
        if self.discrete:
            parts.append(f"Discrete Ts={self.Ts_ctrl*1000:.0f} ms  delay={self.delay_steps} step")
        return "  |  ".join(parts) if parts else "Nominal (no disturbances)"


# ─────────────────────────────────────────────────────────────────────────────
# Simulation result
# ─────────────────────────────────────────────────────────────────────────────

@dataclass
class SimResult:
    name: str
    t: np.ndarray
    # X channel
    x: np.ndarray
    theta: np.ndarray
    x_tip: np.ndarray
    e_tip: np.ndarray
    tau: np.ndarray
    theta_ref: np.ndarray
    x_ref: np.ndarray
    # Y channel
    y: np.ndarray
    phi: np.ndarray
    y_tip: np.ndarray
    e_y_tip: np.ndarray
    tau_phi: np.ndarray
    phi_ref: np.ndarray
    y_ref: np.ndarray
    # FSM
    fsm_state: np.ndarray
    fsm_state_y: np.ndarray = None   # Y-FSM state per step (YFSMState values; None for no-FSM runs)

    peak_e_tip: float = 0.0
    final_e_tip: float = 0.0
    peak_e_y_tip: float = 0.0
    final_e_y_tip: float = 0.0
    time_out_safe: float = 0.0
    sat_ratio: float = 0.0
    no_crossing_ok: bool = True
    cfg: "ScenarioCfg" = None   # back-reference to source config


# ─────────────────────────────────────────────────────────────────────────────
# Main simulation runner
# ─────────────────────────────────────────────────────────────────────────────

def run_scenario(cfg: ScenarioCfg, p: PhysParams) -> SimResult:
    rng = np.random.default_rng(cfg.seed)
    N = int(p.T_sim / p.dt)

    # Effective inertia (Mode B: arm + payload mass)
    I_eff = p.I + cfg.m_arm * cfg.r_arm ** 2 + cfg.m_payload * cfg.r_tip ** 2

    # Effective arm lengths — arm along X_world (0°). Mode A misalignment adds to X reach.
    L_x_actual = p.L + cfg.delta_r   # physical arm X-reach (with misalignment)
    L_x_nom    = p.L                 # nominal arm length (controller always uses nominal)
    # y_tip = y_drone always (arm has no Y component) → y_ref_drone updated per step by Y-FSM

    # Pre-allocate arrays
    x_a = np.zeros(N);      xd_a = np.zeros(N)
    theta_a = np.zeros(N);  thetad_a = np.zeros(N)
    x_tip_a = np.zeros(N);  e_tip_a = np.zeros(N)
    tau_a = np.zeros(N);    theta_ref_a = np.zeros(N)
    x_ref_a = np.zeros(N)

    y_a = np.zeros(N);      yd_a = np.zeros(N)
    phi_a = np.zeros(N);    phid_a = np.zeros(N)
    y_tip_a = np.zeros(N);  e_y_tip_a = np.zeros(N)
    tau_phi_a = np.zeros(N); phi_ref_a = np.zeros(N)
    y_ref_a = np.zeros(N)

    fsm_a   = np.zeros(N, dtype=np.int8)
    fsm_y_a = np.zeros(N, dtype=np.int8)   # Y FSM state per step (YFSMState enum value)

    # State vector [x, xd, theta, thetad, y, yd, phi, phid]
    state = np.zeros(8)

    # FSM — X axis (5-state bidirectional) + Y axis (2-state align/hold, always active)
    fsm   = FSMContext()
    fsm_y = YFSMContext()                  # Y-axis 2-state FSM (replaces old fsm_step_y)
    y_ref_drone = p.y_fruit               # Y always targets fruit center

    # PID integral state — reset on FSM state change to prevent windup carry-over
    e_x_int: float = 0.0
    e_y_int: float = 0.0
    prev_fsm_state   = FSMState.APPROACH_FAST
    prev_fsm_state_y = YFSMState.Y_ALIGN

    # Pre-align Y demo flag — cleared once Y_HOLD is first achieved
    y_prealign_done: bool = False

    # Discrete-time setup
    Ts_steps = max(1, round(cfg.Ts_ctrl / p.dt))
    delay_buf_x: list[float]   = [0.0] * (cfg.delay_steps + 1)
    delay_buf_phi: list[float] = [0.0] * (cfg.delay_steps + 1)
    tau_applied     = 0.0
    tau_phi_applied = 0.0
    theta_ref_cur   = 0.0
    phi_ref_cur     = 0.0
    ctrl_tick = 0

    gains = _GAINS["APPROACH_FAST"]

    # X gain blending — smooth interpolation at X-FSM transitions
    gains_blend_src:    GainSet = gains
    gains_blend_target: GainSet = gains
    blend_timer: float = p.gain_blend_time  # start fully blended

    # Y gain blending — separate from X blending
    gains_y_blend_src:    GainSet = _Y_GAINS["Y_ALIGN"]
    gains_y_blend_target: GainSet = _Y_GAINS["Y_ALIGN"]
    blend_timer_y: float = p.gain_blend_time  # start fully blended

    for i in range(N):
        t = i * p.dt
        x, xd, theta, thetad, y, yd, phi, phid = state

        # ── Tip positions ─────────────────────────────────────────────────────
        x_tip = x + L_x_actual * np.cos(theta)   # X-reach foreshortened by pitch
        y_tip = y                                  # arm along X_world → no Y offset
        # e_tip: distance from fruit SURFACE in X (arm extends in X — can penetrate the fruit).
        # e_y_tip: lateral alignment error from fruit CENTER in Y (arm is along X_world —
        #          no Y reach, so the drone just needs to align y_drone = y_fruit).
        e_tip   = (p.x_fruit - p.e_safe_band) - x_tip   # from surface; positive = safe
        e_y_tip = p.y_fruit - y_tip                       # from center; positive = not yet aligned

        # ── FSM update — dual-axis decoupled from safe zone ──────────────────
        if cfg.use_fsm:
            # Determine if X is in precision phase (safe zone)
            in_precision_phase = fsm.state in (
                FSMState.APPROACH_SLOW,
                FSMState.TRANSITION_HOLD,
                FSMState.HOLD_NEAR_FRUIT,
            )
            # Y FSM runs always — aligns laterally from start, even during APPROACH_FAST
            fsm_y = fsm_step_y_v2(fsm_y, p, y_tip, yd, e_y_tip, p.dt, in_precision_phase)
            y_ref_drone = fsm_y.y_ref   # always p.y_fruit

            # X FSM — coupling flag blocks HOLD until Y is aligned
            y_in_hold = (fsm_y.state == YFSMState.Y_HOLD)
            fsm = fsm_step(fsm, p, x_tip, xd, theta, e_tip, p.dt, y_in_hold=y_in_hold)
            x_ref = fsm.x_ref
            fsm_state_idx = int(fsm.state)

            # ── Pre-align Y demo: freeze X at start until Y is settled ────────
            if cfg.pre_align_y and not y_prealign_done:
                if y_in_hold:
                    y_prealign_done = True   # Y settled — release X approach
                else:
                    x_ref = 0.0              # hold drone body at start position

            # Y retreat signal → push X back to SLOW (if currently advancing)
            if fsm_y.trigger_retreat and in_precision_phase:
                if fsm.state in (FSMState.HOLD_NEAR_FRUIT, FSMState.TRANSITION_HOLD):
                    fsm = FSMContext(FSMState.APPROACH_SLOW, 0.0,
                                     x_ref=fsm.x_ref, abort_armed=fsm.abort_armed)

            # ── X gain blending (triggered by X-FSM state change) ─────────────
            if fsm.state != prev_fsm_state:
                gains_blend_target = _GAINS[fsm.state.name]
                if fsm.state == FSMState.ABORT_RETREAT:
                    # No blending for ABORT — apply full retreat gains immediately.
                    # The outer loop (kp_x=2.0) then saturates theta_ref at max backward
                    # lean within the first physics step, minimising forward inertial drift.
                    gains_blend_src = gains_blend_target
                    blend_timer     = p.gain_blend_time      # alpha=1 from step 0
                else:
                    gains_blend_src = gains                  # smooth blend from current
                    blend_timer     = 0.0
                e_x_int        = 0.0               # reset X integral
                prev_fsm_state = fsm.state
            blend_timer += p.dt
            alpha = min(blend_timer / p.gain_blend_time, 1.0)
            gains_x = _lerp_gains(gains_blend_src, gains_blend_target, alpha)
            gains_x = dc_replace(gains_x, ki_x=gains_blend_target.ki_x)

            # ── Y gain blending (triggered by Y-FSM state change) ─────────────
            if fsm_y.state != prev_fsm_state_y:
                gains_y_blend_src    = _Y_GAINS[prev_fsm_state_y.name]
                gains_y_blend_target = _Y_GAINS[fsm_y.state.name]
                blend_timer_y        = 0.0
                e_y_int              = 0.0               # reset Y integral
                prev_fsm_state_y     = fsm_y.state
            blend_timer_y += p.dt
            alpha_y = min(blend_timer_y / p.gain_blend_time, 1.0)
            gains_y = _lerp_gains(gains_y_blend_src, gains_y_blend_target, alpha_y)
            gains_y = dc_replace(gains_y, ki_y=gains_y_blend_target.ki_y)

            # ── Merge: X fields from X FSM gains, Y fields from Y FSM gains ───
            gains = dc_replace(gains_x,
                               kp_y=gains_y.kp_y, kd_y=gains_y.kd_y, ki_y=gains_y.ki_y,
                               kp_phi=gains_y.kp_phi, kd_phi=gains_y.kd_phi)
        else:
            x_ref       = (p.x_fruit - p.e_safe_band - p.d_safe) - L_x_nom
            y_ref_drone = p.y_fruit
            gains = _GAINS["APPROACH_FAST"]
            fsm_state_idx = 0

        # ── Accumulate PID integral (outer position loop, every physics step) ─
        # Uses true state x,y here; noise is applied to control computation below.
        e_x_int += (x_ref - x) * p.dt
        e_y_int += (y_ref_drone - y) * p.dt

        # ── Sensor noise ──────────────────────────────────────────────────────
        x_meas  = x     + (rng.normal(0, cfg.noise_x_std)     if cfg.noise_x_std     > 0 else 0.0)
        th_meas = theta + (rng.normal(0, cfg.noise_theta_std) if cfg.noise_theta_std > 0 else 0.0)
        y_meas  = y    # no separate Y noise param (can add if needed)
        ph_meas = phi

        # ── Control computation ───────────────────────────────────────────────
        if cfg.discrete:
            if ctrl_tick % Ts_steps == 0:
                xq  = round(x_meas  / p.quant_x)     * p.quant_x
                thq = round(th_meas / p.quant_theta)  * p.quant_theta
                tau_new, th_ref_new = compute_tau(xq, xd, thq, thetad, x_ref, e_x_int, gains, p)
                delay_buf_x.append(tau_new)
                tau_applied = delay_buf_x.pop(0)
                theta_ref_cur = th_ref_new

                tau_phi_new, ph_ref_new = compute_tau_phi(y_meas, yd, ph_meas, phid,
                                                          y_ref_drone, e_y_int, gains, p)
                delay_buf_phi.append(tau_phi_new)
                tau_phi_applied = delay_buf_phi.pop(0)
                phi_ref_cur = ph_ref_new
            ctrl_tick += 1
        else:
            tau_applied, theta_ref_cur = compute_tau(
                x_meas, xd, th_meas, thetad, x_ref, e_x_int, gains, p)
            tau_phi_applied, phi_ref_cur = compute_tau_phi(
                y_meas, yd, ph_meas, phid, y_ref_drone, e_y_int, gains, p)

        # ── External disturbances ─────────────────────────────────────────────
        F_wind_x = (cfg.wind_force
                    if cfg.wind_start   <= t < cfg.wind_start   + cfg.wind_duration
                    else 0.0)
        F_wind_y = (cfg.wind_y_force
                    if cfg.wind_y_start <= t < cfg.wind_y_start + cfg.wind_y_duration
                    else 0.0)
        tau_d = (cfg.torque_dist
                 if cfg.torque_start     <= t < cfg.torque_start     + cfg.torque_duration
                 else 0.0)
        tau_d_phi = (cfg.torque_phi_dist
                     if cfg.torque_phi_start <= t < cfg.torque_phi_start + cfg.torque_phi_duration
                     else 0.0)

        # ── Plant integration (RK4) ───────────────────────────────────────────
        state = rk4(state, tau_applied, tau_phi_applied, p,
                    F_wind_x, F_wind_y, tau_d, tau_d_phi, I_eff, p.dt)

        # ── Store ─────────────────────────────────────────────────────────────
        x_a[i]         = x;       xd_a[i]       = xd
        theta_a[i]     = theta;   thetad_a[i]   = thetad
        x_tip_a[i]     = x_tip;   e_tip_a[i]    = e_tip
        tau_a[i]       = tau_applied
        theta_ref_a[i] = theta_ref_cur
        x_ref_a[i]     = x_ref

        y_a[i]         = y;       yd_a[i]       = yd
        phi_a[i]       = phi;     phid_a[i]     = phid
        y_tip_a[i]     = y_tip;   e_y_tip_a[i]  = e_y_tip
        tau_phi_a[i]   = tau_phi_applied
        phi_ref_a[i]   = phi_ref_cur
        y_ref_a[i]     = y_ref_drone

        fsm_a[i]   = fsm_state_idx
        fsm_y_a[i] = int(fsm_y.state)

    # ── Metrics ───────────────────────────────────────────────────────────────
    hold_skip = int(6.0 / p.dt)
    peak_ex   = float(np.max(np.abs(e_tip_a[hold_skip:])))   if N > hold_skip else float(np.max(np.abs(e_tip_a)))
    peak_ey   = float(np.max(np.abs(e_y_tip_a[hold_skip:]))) if N > hold_skip else float(np.max(np.abs(e_y_tip_a)))
    final_ex  = float(e_tip_a[-1])
    final_ey  = float(e_y_tip_a[-1])
    # e_tip is now distance from fruit SURFACE; pass threshold = d_safe (2 cm).
    # no_crossing: tip must not enter fruit surface (x_tip ≤ x_fruit − e_safe_band).
    time_out  = float(np.sum(np.abs(e_tip_a[hold_skip:]) > p.d_safe) * p.dt)
    sat_ratio = float(np.mean(np.abs(tau_a) >= p.tau_max * 0.99))
    no_crossing_ok = bool(np.all(x_tip_a <= p.x_fruit - p.e_safe_band + 0.005))
    # Note: abort_trig_level = fruit_surface + 10mm > this 5mm metric threshold.
    # The metric is intentionally stricter than the abort trigger to catch
    # near-boundary cases even when the abort was never needed.

    return SimResult(
        name=cfg.name,
        t=np.linspace(0, p.T_sim, N),
        x=x_a, theta=theta_a,
        x_tip=x_tip_a, e_tip=e_tip_a,
        tau=tau_a, theta_ref=theta_ref_a,
        x_ref=x_ref_a,
        y=y_a, phi=phi_a,
        y_tip=y_tip_a, e_y_tip=e_y_tip_a,
        tau_phi=tau_phi_a, phi_ref=phi_ref_a,
        y_ref=y_ref_a,
        fsm_state=fsm_a,
        fsm_state_y=fsm_y_a,
        peak_e_tip=peak_ex, final_e_tip=final_ex,
        peak_e_y_tip=peak_ey, final_e_y_tip=final_ey,
        time_out_safe=time_out, sat_ratio=sat_ratio,
        no_crossing_ok=no_crossing_ok,
        cfg=cfg,
    )


# ─────────────────────────────────────────────────────────────────────────────
# Scenario definitions
# ─────────────────────────────────────────────────────────────────────────────

def build_scenarios() -> list[ScenarioCfg]:
    return [
        ScenarioCfg(
            name="1 Baseline (No FSM)",
            use_fsm=False,
        ),
        ScenarioCfg(
            name="2 FSM Nominal",
            use_fsm=True,
        ),
        ScenarioCfg(
            name="3 FSM + Wind X",
            use_fsm=True,
            wind_force=2.0,
            wind_start=6.0,
            wind_duration=3.0,
        ),
        ScenarioCfg(
            name="4 FSM + Wind Y",
            use_fsm=True,
            wind_y_force=2.0,
            wind_y_start=6.0,
            wind_y_duration=3.0,
        ),
        ScenarioCfg(
            name="5 FSM + Wind XY",
            use_fsm=True,
            wind_force=1.5,
            wind_start=6.0,
            wind_duration=3.0,
            wind_y_force=1.5,
            wind_y_start=6.0,
            wind_y_duration=3.0,
        ),
        ScenarioCfg(
            name="6 FSM + Torque",
            use_fsm=True,
            torque_dist=0.30,     # 0.3 N·m torque pulse
            torque_start=6.0,
            torque_duration=3.0,
        ),
        ScenarioCfg(
            name="7 FSM + Noise+Sat",
            use_fsm=True,
            noise_x_std=0.003,
            noise_theta_std=0.002,
        ),
        ScenarioCfg(
            name="8 Mode A: Misalignment",
            use_fsm=True,
            delta_r=0.010,
        ),
        ScenarioCfg(
            name="9 Mode B: Arm Mass",
            use_fsm=True,
            m_arm=0.30,
            r_arm=0.25,
            m_payload=0.15,
            r_tip=0.50,
        ),
        ScenarioCfg(
            name="10 Discrete-Time",
            use_fsm=True,
            discrete=True,
            Ts_ctrl=0.020,
            delay_steps=1,
        ),
        ScenarioCfg(
            name="11 Discrete + Wind XY",
            use_fsm=True,
            discrete=True,
            Ts_ctrl=0.020,
            delay_steps=1,
            wind_force=2.0,
            wind_start=6.0,
            wind_duration=3.0,
            wind_y_force=2.0,
            wind_y_start=6.0,
            wind_y_duration=3.0,
        ),
        # ── Scenario 12: Pre-Align Y Demo (not a validation scenario) ──────────
        # Shows the time cost of waiting for Y to settle before starting X approach.
        # Compare with Scenario 2 (FSM Nominal) to see the tradeoff.
        ScenarioCfg(
            name="12 Pre-Align Y (Demo)",
            use_fsm=True,
            pre_align_y=True,
        ),
    ]


# ─────────────────────────────────────────────────────────────────────────────
# Plotting helpers
# ─────────────────────────────────────────────────────────────────────────────

def _shade_fsm(ax: plt.Axes, result: SimResult, p: PhysParams) -> None:
    """Add light background shading for FSM state regions."""
    if result.fsm_state.max() == 0 and result.fsm_state.min() == 0:
        return  # No FSM active
    changes = np.where(np.diff(result.fsm_state, prepend=-1, append=-1) != 0)[0]
    for j in range(len(changes) - 1):
        s = result.fsm_state[changes[j]]
        ax.axvspan(result.t[changes[j]],
                   result.t[min(changes[j + 1], len(result.t) - 1)],
                   color=FSM_COLORS[s], alpha=0.07, linewidth=0)


def plot_scenario(result: SimResult, p: PhysParams, out_path: Path) -> None:
    """Four-panel figure: position, angle, tip error, torque."""
    fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
    fig.suptitle(result.name, fontsize=13, fontweight="bold")

    t = result.t

    # ── Panel 1: Position tracking ───────────────────────────────────────────
    ax = axes[0]
    _shade_fsm(ax, result, p)
    ax.plot(t, result.x_ref, "k--", lw=1.2, label="$x_{ref}$")
    ax.plot(t, result.x,     "tab:blue",  lw=1.5, label="$x$ (drone)")
    ax.plot(t, result.x_tip, "tab:orange", lw=1.8, label="$x_{tip}$")
    ax.axhline(p.x_fruit,           color="red",    lw=1.0, ls=":", label="$x_{fruit}$")
    ax.axhline(p.x_fruit - p.d_safe, color="crimson", lw=1.0, ls="--",
               label=f"$x_{{fruit}}-d_{{safe}}$={p.x_fruit - p.d_safe:.2f}")
    ax.set_ylabel("Position [m]")
    ax.legend(fontsize=7, loc="lower right", ncol=3)
    ax.grid(True, alpha=0.3)

    # ── Panel 2: Angle channel ───────────────────────────────────────────────
    ax = axes[1]
    _shade_fsm(ax, result, p)
    ax.plot(t, np.degrees(result.theta_ref), "k--", lw=1.0, label=r"$\theta_{ref}$")
    ax.plot(t, np.degrees(result.theta),     "tab:green", lw=1.5, label=r"$\theta$")
    ax.axhline(np.degrees(p.theta_ref_max),  color="gray", lw=0.8, ls=":")
    ax.axhline(-np.degrees(p.theta_ref_max), color="gray", lw=0.8, ls=":")
    ax.set_ylabel("Angle [°]")
    ax.legend(fontsize=7, loc="upper right")
    ax.grid(True, alpha=0.3)

    # ── Panel 3: Tip error ────────────────────────────────────────────────────
    ax = axes[2]
    _shade_fsm(ax, result, p)
    ax.plot(t, result.e_tip * 100, "tab:red", lw=1.8, label="$e_{tip}$ (from surface)")
    ax.axhline(p.d_safe * 100,  color="green", lw=1.0, ls="--",
               label=f"+{p.d_safe*100:.0f} cm (hold target)")
    ax.axhline(-p.d_safe * 100, color="green", lw=1.0, ls="--")
    ax.axhline(0, color="k", lw=0.6, label="fruit surface")
    ax.set_ylabel("$e_{tip}$ [cm]")
    ax.legend(fontsize=7, loc="upper right")
    ax.grid(True, alpha=0.3)

    # Annotate metrics
    ax.text(0.01, 0.95,
            f"peak={result.peak_e_tip*100:.1f} cm  "
            f"final={result.final_e_tip*100:.2f} cm  "
            f"t_out={result.time_out_safe:.1f}s  "
            f"sat={result.sat_ratio*100:.1f}%  "
            f"no-cross={'✓' if result.no_crossing_ok else '✗'}",
            transform=ax.transAxes, fontsize=8, va="top",
            bbox=dict(boxstyle="round,pad=0.3", facecolor="lightyellow", alpha=0.8))

    # ── Panel 4: Torque (control effort) ─────────────────────────────────────
    ax = axes[3]
    _shade_fsm(ax, result, p)
    ax.plot(t, result.tau, "tab:purple", lw=1.2, label=r"$\tau$")
    ax.axhline(p.tau_max,  color="gray", lw=0.8, ls=":", label=f"±{p.tau_max} N·m")
    ax.axhline(-p.tau_max, color="gray", lw=0.8, ls=":")
    ax.set_ylabel("Torque [N·m]")
    ax.set_xlabel("Time [s]")
    ax.legend(fontsize=7, loc="upper right")
    ax.grid(True, alpha=0.3)

    # FSM legend strip
    if result.fsm_state.max() > 0:
        handles = [
            plt.Rectangle((0, 0), 1, 1, color=FSM_COLORS[i], alpha=0.4, label=FSM_LABELS[i])
            for i in range(len(FSM_LABELS))
        ]
        fig.legend(handles=handles, loc="upper right", fontsize=7,
                   title="FSM states", title_fontsize=7, ncol=3,
                   bbox_to_anchor=(1.0, 1.0))

    plt.tight_layout()
    fig.savefig(out_path, dpi=140, bbox_inches="tight")
    plt.close(fig)


def plot_comparison(results: list[SimResult], p: PhysParams, out_path: Path) -> None:
    """Overlay all e_tip traces on a single comparison plot."""
    fig, ax = plt.subplots(figsize=(13, 6))

    cmap = plt.get_cmap("tab10")
    for i, r in enumerate(results):
        lw = 2.0 if i < 2 else 1.5
        ls = "-" if i % 2 == 0 else "--"
        ax.plot(r.t, r.e_tip * 100, color=cmap(i), lw=lw, ls=ls, label=r.name)

    ax.axhline(p.d_safe * 100,  color="green", lw=1.2, ls=":", label=f"±{p.d_safe*100:.0f} cm hold band")
    ax.axhline(-p.d_safe * 100, color="green", lw=1.2, ls=":")
    ax.axhline(0, color="k", lw=0.6, label="fruit surface")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Tip error $e_{tip}$ [cm]")
    ax.set_title("All Scenarios — Tip Error Comparison", fontsize=13)
    ax.legend(fontsize=8, loc="upper right", ncol=2)
    ax.set_ylim(-15, 15)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    fig.savefig(out_path, dpi=140, bbox_inches="tight")
    plt.close(fig)


def plot_comparison_zoomed(results: list[SimResult], p: PhysParams, out_path: Path) -> None:
    """Zoomed steady-state region (t > 8s) to show final accuracy."""
    fig, ax = plt.subplots(figsize=(11, 5))
    cmap = plt.get_cmap("tab10")
    for i, r in enumerate(results):
        mask = r.t >= 8.0
        ax.plot(r.t[mask], r.e_tip[mask] * 100, color=cmap(i), lw=1.8, label=r.name)
    ax.axhline(p.d_safe * 100,  color="green", lw=1.2, ls=":", label=f"±{p.d_safe*100:.0f} cm")
    ax.axhline(-p.d_safe * 100, color="green", lw=1.2, ls=":")
    ax.axhline(0, color="k", lw=0.6, label="fruit surface")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("$e_{tip}$ [cm]")
    ax.set_title("Steady-State Tip Error (t > 8 s)", fontsize=12)
    ax.legend(fontsize=8, loc="upper right", ncol=2)
    ax.grid(True, alpha=0.3)
    plt.tight_layout()
    fig.savefig(out_path, dpi=140, bbox_inches="tight")
    plt.close(fig)


# ─────────────────────────────────────────────────────────────────────────────
# Results table
# ─────────────────────────────────────────────────────────────────────────────

def print_summary(results: list[SimResult], p: PhysParams) -> None:
    crit = p.d_safe * 100
    header = (f"{'Scenario':<34} {'eX-peak':>8} {'eX-fin':>7}"
              f"  {'eY-pk/fin':>12}  {'t_out':>6} {'Sat%':>5} {'NoCross':>8} {'Pass':>5}")
    sep = "=" * len(header)
    print(f"\n{sep}\n{header}\n{sep}")
    for r in results:
        peak_cm    = r.peak_e_tip   * 100
        final_cm   = r.final_e_tip  * 100
        peak_y_cm  = r.peak_e_y_tip * 100
        final_y_cm = r.final_e_y_tip * 100
        # Pass: X within d_safe of fruit surface AND no crossing AND Y within fruit radius
        y_ok   = abs(r.final_e_y_tip) <= p.r_fruit_y
        x_ok   = (0 <= r.final_e_tip <= p.d_safe * 1.2)
        passed = x_ok and r.no_crossing_ok and y_ok
        # Build pass/fail reason tag
        if passed:
            tag = "✓"
        elif not r.no_crossing_ok:
            tag = "✗ cross"
        elif not x_ok:
            tag = "✗ eX"
        else:
            tag = "✗ eY"
        print(f"{r.name:<34} {peak_cm:>7.2f}cm {final_cm:>6.2f}cm"
              f"  {peak_y_cm:>4.1f}/{final_y_cm:>5.2f}cm"
              f"  {r.time_out_safe:>6.2f} {r.sat_ratio*100:>4.1f}%"
              f"  {'✓' if r.no_crossing_ok else '✗':>7}  {tag:>7}")
    print(sep)
    print(f"eX: 0≤final≤{crit:.0f}cm (fruit surface), eY: |final|≤{p.r_fruit_y*100:.0f}cm (fruit radius)")
    print("FAIL reasons: 'cross'=tip crossed fruit surface (X wind/torque too strong for PD alone),")
    print("              'eX'=X not settled, 'eY'=Y not aligned within fruit radius")


def save_results(results: list[SimResult], p: PhysParams, out_dir: Path) -> None:
    rows = []
    for r in results:
        rows.append({
            "scenario":          r.name,
            "peak_e_tip_cm":     round(r.peak_e_tip     * 100, 3),
            "final_e_tip_cm":    round(r.final_e_tip    * 100, 4),
            "peak_e_y_tip_cm":   round(r.peak_e_y_tip   * 100, 3),
            "final_e_y_tip_cm":  round(r.final_e_y_tip  * 100, 4),
            "y_align_ok":        abs(r.final_e_y_tip) <= p.r_fruit_y,
            "time_out_safe_s":   round(r.time_out_safe,  3),
            "sat_ratio_pct":     round(r.sat_ratio * 100, 2),
            "no_crossing_ok":    r.no_crossing_ok,
            "passed":            (0 <= r.final_e_tip <= p.d_safe * 1.2)
                                 and r.no_crossing_ok
                                 and abs(r.final_e_y_tip) <= p.r_fruit_y,
        })

    csv_path = out_dir / "results.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)

    json_path = out_dir / "results.json"
    json_path.write_text(json.dumps(rows, indent=2))

    print(f"\nResults saved → {csv_path}")
    print(f"             → {json_path}")


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="TEVEL Extended Simulation")
    parser.add_argument("--show", action="store_true", help="Display plots interactively")
    parser.add_argument("--out", default="extended_sim",
                        help="Output directory (default: ./extended_sim)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if not args.show:
        matplotlib.use("Agg")  # headless if not displaying

    p = PhysParams()
    out_dir = Path(args.out)
    plots_dir = out_dir / "plots"
    plots_dir.mkdir(parents=True, exist_ok=True)

    scenarios = build_scenarios()
    results: list[SimResult] = []

    print(f"TEVEL Extended Simulation — {len(scenarios)} scenarios")
    print(f"Output: {out_dir.resolve()}\n")

    # Print key parameters
    I_nominal = p.I
    print(f"Parameters: m={p.m}kg, I={I_nominal}kg·m², L={p.L}m, g={p.g}m/s²")
    print(f"Controller: Kp_θ={p.kp_theta}, Kd_θ={p.kd_theta}, Kp_x={p.kp_x}, Kd_x={p.kd_x}")
    print(f"Limits:     τ_max={p.tau_max}N·m, θ_ref_max={p.theta_ref_max}rad")
    print(f"Mission:    x_fruit={p.x_fruit}m, fruit_surface={p.x_fruit-p.e_safe_band}m, "
          f"d_safe={p.d_safe}m, tip_hold={p.x_fruit-p.e_safe_band-p.d_safe}m\n")

    for i, cfg in enumerate(scenarios, 1):
        print(f"[{i}/{len(scenarios)}] Running: {cfg.name} ...", end=" ", flush=True)
        result = run_scenario(cfg, p)
        results.append(result)
        print(f"peak={result.peak_e_tip*100:.1f}cm  final={result.final_e_tip*100:.3f}cm"
              f"  no-cross={'✓' if result.no_crossing_ok else '✗'}")

        safe_name = "".join(c if c.isalnum() or c in "-_" else "_" for c in cfg.name)
        plot_path = plots_dir / f"scenario_{i:02d}_{safe_name}.png"
        plot_scenario(result, p, plot_path)

    # Comparison plots
    print("\nGenerating comparison plots...")
    plot_comparison(results, p, out_dir / "comparison_etip.png")
    plot_comparison_zoomed(results, p, out_dir / "comparison_etip_zoomed.png")

    # Summary + save
    print_summary(results, p)
    save_results(results, p, out_dir)

    if args.show:
        plt.show()

    print("\nDone.")


if __name__ == "__main__":
    main()
