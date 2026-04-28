"""tevel_extended_sim.py
======================
TEVEL Drone Extended Simulation — Cascade PD + 5-State FSM + All Scenarios

Validates the controller design through 9 scenarios:
  1  Baseline      — fixed gains, no FSM, no disturbances
  2  FSM Nominal   — 5-state FSM, no disturbances
  3  FSM + Wind    — side-wind force (step at t=3s)
  4  FSM + Torque  — torque disturbance on angle channel (step at t=3s)
  5  FSM + Noise+Sat — sensor noise + actuator saturation stress
  6  Mode A        — assembly misalignment (tip offset δr bias)
  7  Mode B        — non-negligible arm mass (increased I_eff)
  8  Discrete-Time — ZOH + 1-step delay + measurement quantization
  9  Discrete+Wind — discrete-time under wind disturbance (worst-case combo)

Per-scenario metrics:
  peak |e_tip|, final e_tip, time outside safe band (|e_tip|>0.04 m),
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
    I: float = 0.125     # nominal pitch inertia [kg·m²]
    L: float = 0.5       # spoon arm length [m] (nominal, controller always uses this)

    # Mission geometry
    # Arm along X_world. Drone body heading (X_drone) is at 45° from X_world (X-config).
    x_fruit: float = 1.0           # fruit world-X position [m]
    y_fruit: float = 0.30          # fruit world-Y position [m]  (lateral offset, drone flies to y_fruit)
    d_safe: float = 0.02           # no-crossing guard distance [m]
    e_safe_band: float = 0.04      # tip-error criterion (fruit radius) [m]

    # Nominal controller gains — X/pitch and Y/roll (symmetric)
    kp_theta: float = 8.0
    kd_theta: float = 2.5
    kp_x: float = 0.8
    kd_x: float = 0.9
    kp_phi: float = 8.0            # Y-axis inner (roll) gain
    kd_phi: float = 2.5
    kp_y: float = 0.8              # Y-axis outer (position) gain
    kd_y: float = 0.9

    # Saturation limits (shared for pitch and roll channels)
    tau_max: float = 1.4          # max torque [N·m]
    theta_ref_max: float = 0.25   # max pitch command [rad]
    phi_ref_max: float = 0.25     # max roll  command [rad]

    # PID anti-windup clamp — max integral contribution [rad] added to theta/phi reference
    # Must be ≥ F_wind/(m·g) = 2.0/(1.5·9.81) ≈ 0.136 rad to fully cancel a 2N wind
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
    kp_theta: float = 8.0
    kd_theta: float = 2.5
    # Y / roll channel — symmetric with X/pitch
    kp_y: float = 0.80
    kd_y: float = 0.90
    ki_y: float = 0.0             # Y outer integral gain  (0 = PD mode)
    kp_phi: float = 8.0
    kd_phi: float = 2.5


# Gain sets per FSM state
# ki_x / ki_y = 0 in FAST/ABORT → pure PD (speed matters, no windup risk)
# ki ramps up as we enter precision phases → full PID in HOLD
_GAINS: dict[str, GainSet] = {
    "APPROACH_FAST":   GainSet(kp_x=0.80, kd_x=0.90, ki_x=0.00, ki_y=0.00),
    "APPROACH_SLOW":   GainSet(kp_x=0.40, kd_x=0.60, ki_x=0.02, ki_y=0.02),
    "TRANSITION_HOLD": GainSet(kp_x=0.30, kd_x=0.80, ki_x=0.05, ki_y=0.05),
    "HOLD_NEAR_FRUIT": GainSet(kp_x=0.25, kd_x=0.70, ki_x=0.15, ki_y=0.15),  # full PID for wind rejection
    "ABORT_RETREAT":   GainSet(kp_x=0.60, kd_x=0.80, ki_x=0.00, ki_y=0.00),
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


def fsm_step(ctx: FSMContext, p: PhysParams,
             x_tip: float, xd: float, theta: float,
             e_tip: float, dt: float) -> FSMContext:
    """Advance FSM one step — bidirectional with hysteresis.

    Decision variables:
      dist      — distance from tip to fruit safe-surface
      xd        — drone body X velocity (+ve = toward fruit, −ve = retreating)

    Upward transitions  (approach):  triggered by dist decreasing past enter thresholds
    Downward transitions (retreat):  triggered by dist > exit threshold  OR  xd < −v_downgrade
    Hysteresis gaps prevent chattering:
      FAST ↔ SLOW:       enter at 30 cm, exit at 35 cm  (5 cm gap)
      SLOW ↔ HOLD zone:  enter at  8 cm, exit at 12 cm  (4 cm gap)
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
    if abort_armed and x_tip > abort_trig_level and state != FSMState.ABORT_RETREAT:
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
        elif dist < p.d_hold_enter:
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
                if dwell >= p.T_dwell:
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

    elif state == FSMState.ABORT_RETREAT:
        x_ref     = (p.x_fruit - 0.30) - arm_x_offset
        retreated = x_tip < (p.x_fruit - 0.25) and abs(xd) < 0.15
        if retreated:
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            x_ref       = x_ref_hold

    return FSMContext(state, dwell, x_ref, abort_armed)


def fsm_step_y(ctx: FSMContext, p: PhysParams,
               y_tip: float, yd: float, phi: float,
               e_y_tip: float, dt: float) -> FSMContext:
    """Advance Y-axis FSM — bidirectional lateral alignment controller.

    NOTE: The arm lies along X_world, so y_tip = y_drone (no Y arm offset).
    Y-axis goal is lateral alignment: drive y_drone → y_fruit.
    x_ref field reused to store y_ref_drone.
    Same bidirectional logic as fsm_step — dist_y and yd drive state up/down.
    """
    dist_y      = abs(p.y_fruit - y_tip)
    state       = ctx.state
    dwell       = ctx.dwell_timer
    y_ref       = ctx.x_ref        # reusing x_ref field for y_ref_drone
    abort_armed = ctx.abort_armed

    y_ref_hold = p.y_fruit          # align exactly with fruit center in Y
    abort_trig = p.y_fruit + 0.010

    # ── Safety: no-crossing abort ─────────────────────────────────────────────
    if abort_armed and y_tip > abort_trig and state != FSMState.ABORT_RETREAT:
        return FSMContext(FSMState.ABORT_RETREAT, 0.0,
                         x_ref=p.y_fruit - 0.30, abort_armed=True)

    # ── Velocity flags (−ve yd = retreating away from fruit in Y) ─────────────
    retreating_fast = yd < -p.v_fast_downgrade
    retreating_slow = yd < -p.v_downgrade

    # ── Bidirectional state machine ────────────────────────────────────────────
    if state == FSMState.APPROACH_FAST:
        y_ref = y_ref_hold
        if dist_y < p.d_slow_enter:
            state       = FSMState.APPROACH_SLOW
            abort_armed = True

    elif state == FSMState.APPROACH_SLOW:
        y_ref = y_ref_hold
        if dist_y > p.d_slow_exit or retreating_fast:
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            dwell       = 0.0
        elif dist_y < p.d_hold_enter:
            state = FSMState.TRANSITION_HOLD
            dwell = 0.0

    elif state == FSMState.TRANSITION_HOLD:
        y_ref  = y_ref_hold
        if dist_y > p.d_slow_exit or retreating_fast:
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            dwell       = 0.0
        elif dist_y > p.d_hold_exit or retreating_slow:
            state = FSMState.APPROACH_SLOW
            dwell = 0.0
        else:
            stable = (abs(e_y_tip) < 0.030 and abs(yd) < 0.05 and abs(phi) < 0.05)
            if stable:
                dwell += dt
                if dwell >= p.T_dwell:
                    state = FSMState.HOLD_NEAR_FRUIT
                    dwell = 0.0
            else:
                dwell = 0.0

    elif state == FSMState.HOLD_NEAR_FRUIT:
        y_ref = y_ref_hold
        if dist_y > p.d_slow_exit or retreating_fast:
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            dwell       = 0.0
        elif dist_y > p.d_hold_exit or retreating_slow:
            state = FSMState.APPROACH_SLOW
            dwell = 0.0

    elif state == FSMState.ABORT_RETREAT:
        y_ref     = p.y_fruit - 0.30
        retreated = y_tip < (p.y_fruit - 0.25) and abs(yd) < 0.15
        if retreated:
            state       = FSMState.APPROACH_FAST
            abort_armed = False
            y_ref       = y_ref_hold

    return FSMContext(state, dwell, y_ref, abort_armed)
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
    theta_ddot = (tau   + tau_d)  / I_eff
    y_ddot     = p.g * phi        + F_wind_y   / p.m
    phi_ddot   = (tau_phi + tau_d_phi) / I_eff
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

    @property
    def param_desc(self) -> str:
        """Human-readable summary of non-default parameters for the bottom bar."""
        parts = []
        if not self.use_fsm:
            parts.append("FSM: OFF")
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

    fsm_a = np.zeros(N, dtype=np.int8)

    # State vector [x, xd, theta, thetad, y, yd, phi, phid]
    state = np.zeros(8)

    # FSM
    fsm   = FSMContext()
    fsm_y = FSMContext()                   # Y-axis approach FSM
    y_ref_drone = p.y_fruit - p.d_safe    # initial Y reference (updated by Y-FSM each step)

    # PID integral state (outer position loop only)
    # Reset to 0 whenever FSM state changes → no windup carry-over between modes
    e_x_int: float = 0.0
    e_y_int: float = 0.0
    prev_fsm_state   = FSMState.APPROACH_FAST
    prev_fsm_state_y = FSMState.APPROACH_FAST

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

    # Gain blending state — smooth interpolation at FSM transitions
    gains_blend_src:    GainSet = gains
    gains_blend_target: GainSet = gains
    blend_timer: float = p.gain_blend_time  # start fully blended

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

        # ── FSM update (X-axis and Y-axis, mirrored logic) ────────────────────
        if cfg.use_fsm:
            fsm   = fsm_step(  fsm,   p, x_tip, xd, theta, e_tip,   p.dt)
            fsm_y = fsm_step_y(fsm_y, p, y_tip, yd, phi,   e_y_tip, p.dt)
            x_ref       = fsm.x_ref
            y_ref_drone = fsm_y.x_ref
            fsm_state_idx = int(fsm.state)
            # Detect state change → start gain blend + reset PID integral
            if fsm.state != prev_fsm_state:
                gains_blend_src    = gains              # snapshot current blended gains
                gains_blend_target = _GAINS[fsm.state.name]
                blend_timer        = 0.0
                e_x_int            = 0.0               # reset integral (no windup carry-over)
                prev_fsm_state     = fsm.state
            if fsm_y.state != prev_fsm_state_y:
                e_y_int          = 0.0
                prev_fsm_state_y = fsm_y.state
            # Smooth gain interpolation — kp/kd blend over gain_blend_time seconds;
            # ki jumps immediately (fastest possible integral buildup for wind rejection)
            blend_timer += p.dt
            alpha = min(blend_timer / p.gain_blend_time, 1.0)
            gains = _lerp_gains(gains_blend_src, gains_blend_target, alpha)
            gains = dc_replace(gains,
                               ki_x=gains_blend_target.ki_x,
                               ki_y=gains_blend_target.ki_y)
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

        fsm_a[i] = fsm_state_idx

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
    crit = p.d_safe * 100   # criterion: e_tip from surface ≤ d_safe = 2 cm
    header = (f"{'Scenario':<34} {'Hold-Peak':>9} {'Final':>8} "
              f"{'t_out [s]':>9} {'Sat%':>5} {'No-cross':>9} {'Pass?':>6}")
    sep = "=" * len(header)
    print(f"\n{sep}\n{header}\n{sep}")
    for r in results:
        peak_cm = r.peak_e_tip * 100
        final_cm = r.final_e_tip * 100
        # Pass: tip within 20% of d_safe tolerance of fruit surface AND no crossing
        passed = (0 <= r.final_e_tip <= p.d_safe * 1.2) and r.no_crossing_ok
        print(f"{r.name:<34} {peak_cm:>8.2f}cm {final_cm:>7.3f}cm "
              f"{r.time_out_safe:>9.2f} {r.sat_ratio*100:>4.1f}%"
              f"  {'✓' if r.no_crossing_ok else '✗':>8}   {'✓' if passed else '✗':>5}")
    print(sep)
    print(f"Hold-Peak = max|e_tip| for t>6s  |  e_tip = dist from fruit SURFACE  |  criterion: 0 ≤ final e_tip ≤ {crit:.0f}cm, no crossing")


def save_results(results: list[SimResult], out_dir: Path) -> None:
    rows = []
    for r in results:
        rows.append({
            "scenario": r.name,
            "peak_e_tip_cm": round(r.peak_e_tip * 100, 3),
            "final_e_tip_cm": round(r.final_e_tip * 100, 4),
            "time_out_safe_s": round(r.time_out_safe, 3),
            "sat_ratio_pct": round(r.sat_ratio * 100, 2),
            "no_crossing_ok": r.no_crossing_ok,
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
    save_results(results, out_dir)

    if args.show:
        plt.show()

    print("\nDone.")


if __name__ == "__main__":
    main()
