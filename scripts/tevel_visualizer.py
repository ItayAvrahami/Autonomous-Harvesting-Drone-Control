"""tevel_visualizer.py
====================
Animated Tkinter demo — DUAL VIEW split screen.

Physical setup
--------------
  Arm is RIGID, mounted along X_world (drone heading along X_world).
  Drone body X-axis (X_drone) is at 45° from X_world → 4 motors visible in top view.

  x_tip = x + L·cos(theta)   (pitch foreshortens X-reach)
  y_tip = y                   (arm along X_world → no Y offset)
  z_tip = −L·sin(theta)       (arm dips with positive pitch, side view)

LEFT CANVAS — SIDE VIEW (XZ plane)
  Shows: drone approach in X, pitch angle, arm stub, 2 motor pairs above body.

RIGHT CANVAS — TOP VIEW (XY plane)
  Shows: bird's eye; drone moves in X AND Y, horizontal arm toward fruit.

Controls
--------
  Scenario list — click to select
  Space          — Play / Pause
  R              — Restart
  ↑ / ↓          — Previous / Next scenario
  1× / 5× / 20× — Speed multiplier

Run:
    python tevel_visualizer.py
"""

import tkinter as tk
from tkinter import ttk, font as tkfont
import numpy as np
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from tevel_extended_sim import (
    PhysParams, build_scenarios, run_scenario,
    SimResult, FSM_LABELS, FSM_COLORS, _GAINS, FSMState,
    Y_FSM_LABELS, Y_FSM_COLORS,
)

# ─────────────────────────────────────────────────────────────────────────────
# Layout constants
# ─────────────────────────────────────────────────────────────────────────────
SV_W, SV_H = 800, 800       # Side View canvas  (XZ plane)
TV_W, TV_H = 800, 800       # Top  View canvas  (XY plane)
PANEL_W    = 260             # Right metrics panel
BOT_H      = 140             # Bottom controls strip

FPS     = 30
TICK_MS = 1000 // FPS

# ── Shared world-X range (both canvases use same X scale) ────────────────────
WX_MIN, WX_MAX = -0.20, 1.70
X_SCALE = SV_W / (WX_MAX - WX_MIN)          # px per metre in X

# ── Side-view vertical layout ─────────────────────────────────────────────────
SV_DRONE_Y = SV_H // 2      # canvas y of drone hover (Z world=0)
SV_Z_SCALE = X_SCALE        # same px/m in Z (isometric side view)

# ── Top-view lateral (Y) layout ───────────────────────────────────────────────
# Y world range: drone moves from y=0 to y_fruit=0.3 m with margins
TV_WY_MIN, TV_WY_MAX = -0.10, 0.55
TV_Y_SCALE = TV_H / (TV_WY_MAX - TV_WY_MIN)  # px per metre in Y


# ── Coordinate helpers ────────────────────────────────────────────────────────
def wx(x_world: float) -> float:
    """World X → canvas X (px). Shared between both views."""
    return (x_world - WX_MIN) * X_SCALE


def sv_wy(z_world: float) -> float:
    """Side view: world Z (positive = downward) → canvas Y (px)."""
    return SV_DRONE_Y + z_world * SV_Z_SCALE


def tv_wy(y_world: float) -> float:
    """Top view: world Y (lateral, positive = into frame) → canvas Y (px).
    y=TV_WY_MAX at canvas top, y=TV_WY_MIN at canvas bottom.
    """
    return TV_H - (y_world - TV_WY_MIN) * TV_Y_SCALE


def rotated_rect_pts(cx, cy, w, h, angle):
    """Return flat [x0,y0,x1,y1,...] for a rotated rectangle centred at (cx,cy)."""
    c, s = np.cos(angle), np.sin(angle)
    pts = []
    for bx, by in [(-w/2, -h/2), (w/2, -h/2), (w/2, h/2), (-w/2, h/2)]:
        pts += [cx + bx*c - by*s,
                cy + bx*s + by*c]
    return pts


# ─────────────────────────────────────────────────────────────────────────────
# Pre-load all scenarios
# ─────────────────────────────────────────────────────────────────────────────
def load_scenarios(p: PhysParams):
    cfgs = build_scenarios()
    results = []
    print("Loading scenarios (pre-computing all runs)…")
    for i, cfg in enumerate(cfgs, 1):
        print(f"  [{i}/{len(cfgs)}] {cfg.name} …", end=" ", flush=True)
        r = run_scenario(cfg, p)
        results.append(r)
        print("done")
    print("All scenarios ready.\n")
    return cfgs, results


# ─────────────────────────────────────────────────────────────────────────────
# Main application
# ─────────────────────────────────────────────────────────────────────────────
class DroneViz(tk.Tk):
    def __init__(self, p: PhysParams, cfgs, results):
        super().__init__()
        self.p       = p
        self.cfgs    = cfgs
        self.results = results

        self.title("TEVEL Drone — Cascade PD+FSM | Side View (XZ) + Top View (XY)")
        self.resizable(False, False)
        self.configure(bg="#1a1a2e")

        self._scenario_idx = 0
        self._frame_idx    = 0
        self._playing      = False
        self._speed        = 1
        self._after_id     = None
        self._sv_trail: list = []   # side-view tip trail
        self._tv_trail: list = []   # top-view  tip trail

        self._build_ui()
        self._bind_keys()
        self._select_scenario(0)

    # ─────────────────────────────────────────────────────────────────────────
    # UI construction
    # ─────────────────────────────────────────────────────────────────────────
    def _build_ui(self):
        mono  = tkfont.Font(family="Courier New", size=10)
        bold  = tkfont.Font(family="Helvetica",   size=10, weight="bold")
        small = tkfont.Font(family="Courier New", size=8)

        # ── Row 1: two canvases + metrics panel ──────────────────────────────
        top = tk.Frame(self, bg="#1a1a2e")
        top.pack(side="top", fill="x")

        # Side View
        sv_frame = tk.Frame(top, bg="#080d18")
        sv_frame.pack(side="left")
        tk.Label(sv_frame, text="◀ SIDE VIEW — XZ  (pitch plane)",
                 bg="#080d18", fg="#58a6ff", font=bold).pack(pady=(4, 0))
        self.sv = tk.Canvas(sv_frame, width=SV_W, height=SV_H,
                            bg="#080d18", highlightthickness=0)
        self.sv.pack()

        # Top View
        tv_frame = tk.Frame(top, bg="#080a10")
        tv_frame.pack(side="left")
        tk.Label(tv_frame, text="▲ TOP VIEW — XY  (arm in horizontal plane)",
                 bg="#080a10", fg="#58a6ff", font=bold).pack(pady=(4, 0))
        self.tv = tk.Canvas(tv_frame, width=TV_W, height=TV_H,
                            bg="#080a10", highlightthickness=0)
        self.tv.pack()

        # Metrics panel
        pf = tk.Frame(top, width=PANEL_W, bg="#0d1117")
        pf.pack(side="left", fill="y")
        pf.pack_propagate(False)

        tk.Label(pf, text="LIVE METRICS", bg="#0d1117", fg="#58a6ff",
                 font=bold).pack(pady=(10, 4))

        self._mv: dict[str, tk.StringVar] = {}
        for label, key in [
            ("Scenario",   "scenario"),
            ("Time",       "time"),
            ("X-FSM",      "fsm"),
            ("Y-FSM",      "fsm_y"),
            ("x drone",    "x"),
            ("x tip",      "x_tip"),
            ("θ pitch",    "theta"),
            ("e_x tip",    "e_tip"),
            ("τ pitch",    "tau"),
            ("─"*20,       None),
            ("y drone",    "y"),
            ("y tip",      "y_tip"),
            ("φ roll",     "phi"),
            ("e_y tip",    "e_y_tip"),
            ("τ roll",     "tau_phi"),
            ("─"*20,       None),
            ("Hold-Peak X","peak"),
            ("Hold-Peak Y","peak_y"),
            ("Final eX",   "final"),
            ("No-cross",   "nocross"),
            ("─"*20,       None),
            ("PASS?",      "pass"),
        ]:
            row = tk.Frame(pf, bg="#0d1117")
            row.pack(fill="x", padx=8, pady=1)
            if key is None:
                tk.Label(row, text=label, bg="#0d1117", fg="#30363d",
                         font=mono).pack(anchor="w")
                continue
            tk.Label(row, text=f"{label}:", bg="#0d1117", fg="#8b949e",
                     font=mono, width=11, anchor="w").pack(side="left")
            v = tk.StringVar()
            self._mv[key] = v
            tk.Label(row, textvariable=v, bg="#0d1117", fg="#e6edf3",
                     font=mono, anchor="w").pack(side="left")

        # FSM legend — X axis
        tk.Label(pf, text="X-FSM STATES", bg="#0d1117", fg="#58a6ff",
                 font=bold).pack(pady=(10, 2))
        for i, name in enumerate(FSM_LABELS):
            rf = tk.Frame(pf, bg="#0d1117")
            rf.pack(fill="x", padx=8, pady=1)
            tk.Canvas(rf, width=12, height=12, bg=FSM_COLORS[i],
                      highlightthickness=0).pack(side="left", padx=(0, 4))
            tk.Label(rf, text=name, bg="#0d1117", fg="#c9d1d9",
                     font=small, anchor="w").pack(side="left")

        # FSM legend — Y axis
        tk.Label(pf, text="Y-FSM STATES", bg="#0d1117", fg="#c792ea",
                 font=bold).pack(pady=(8, 2))
        for i, name in enumerate(Y_FSM_LABELS):
            rf = tk.Frame(pf, bg="#0d1117")
            rf.pack(fill="x", padx=8, pady=1)
            tk.Canvas(rf, width=12, height=12, bg=Y_FSM_COLORS[i],
                      highlightthickness=0).pack(side="left", padx=(0, 4))
            tk.Label(rf, text=name, bg="#0d1117", fg="#c9d1d9",
                     font=small, anchor="w").pack(side="left")

        # Arm geometry note
        tk.Label(pf, text=f"\nArm along X_world\nL={self.p.L:.3f} m\ny_fruit={self.p.y_fruit:.3f} m",
                 bg="#0d1117", fg="#484f58", font=small).pack(pady=(8, 0))

        # ── Row 2: scenario list + controls ──────────────────────────────────
        bot = tk.Frame(self, bg="#1a1a2e", pady=6)
        bot.pack(side="top", fill="x")

        sf = tk.LabelFrame(bot, text=" Scenarios ", bg="#1a1a2e", fg="#58a6ff",
                           font=bold, padx=4, pady=4)
        sf.pack(side="left", padx=8, fill="y")
        self._lb = tk.Listbox(sf, height=4, width=34,
                              bg="#161b22", fg="#c9d1d9",
                              selectbackground="#1f6feb",
                              font=tkfont.Font(family="Courier New", size=9),
                              activestyle="none", bd=0, highlightthickness=0)
        for r in self.results:
            self._lb.insert("end", r.name)
        self._lb.pack()
        self._lb.bind("<<ListboxSelect>>", self._on_list_select)

        cf = tk.Frame(bot, bg="#1a1a2e")
        cf.pack(side="left", padx=14, fill="y")
        btn = dict(bg="#21262d", fg="#c9d1d9", activebackground="#30363d",
                   activeforeground="white", relief="flat", padx=10, pady=5,
                   font=bold, cursor="hand2")
        tk.Label(cf, text="Controls", bg="#1a1a2e", fg="#58a6ff",
                 font=bold).grid(row=0, column=0, columnspan=3, pady=(0, 4))
        self._play_btn = tk.Button(cf, text="▶ Play",
                                   command=self._toggle_play, **btn)
        self._play_btn.grid(row=1, column=0, padx=3)
        tk.Button(cf, text="↺ Restart",
                  command=self._restart, **btn).grid(row=1, column=1, padx=3)
        tk.Label(cf, text="Speed:", bg="#1a1a2e", fg="#8b949e",
                 font=bold).grid(row=2, column=0, sticky="e", pady=(6, 0))
        spf = tk.Frame(cf, bg="#1a1a2e")
        spf.grid(row=2, column=1, columnspan=2, pady=(6, 0))
        for spd in (1, 5, 20):
            tk.Button(spf, text=f"{spd}×",
                      command=lambda s=spd: self._set_speed(s),
                      **btn).pack(side="left", padx=2)

        prf = tk.Frame(bot, bg="#1a1a2e")
        prf.pack(side="left", padx=12, fill="y")
        tk.Label(prf, text="Progress", bg="#1a1a2e", fg="#8b949e",
                 font=bold).pack()
        self._prog = ttk.Progressbar(prf, orient="horizontal",
                                     length=200, mode="determinate")
        self._prog.pack(pady=4)
        self._t_lbl = tk.Label(prf, text="0.00 s", bg="#1a1a2e",
                                fg="#c9d1d9", font=mono)
        self._t_lbl.pack()

        tk.Label(bot, text="Space=Play/Pause   R=Restart   ↑↓=Scenario",
                 bg="#1a1a2e", fg="#484f58",
                 font=tkfont.Font(family="Courier New", size=8)
                 ).pack(side="right", padx=12)

    # ─────────────────────────────────────────────────────────────────────────
    # Key bindings & scenario selection
    # ─────────────────────────────────────────────────────────────────────────
    def _bind_keys(self):
        self.bind("<space>", lambda _: self._toggle_play())
        self.bind("<r>",     lambda _: self._restart())
        self.bind("<R>",     lambda _: self._restart())
        self.bind("<Up>",    lambda _: self._change_scenario(-1))
        self.bind("<Down>",  lambda _: self._change_scenario(+1))

    def _on_list_select(self, event=None):
        sel = self._lb.curselection()
        if sel:
            self._select_scenario(sel[0])

    def _select_scenario(self, idx):
        self._scenario_idx = idx
        self._lb.selection_clear(0, "end")
        self._lb.selection_set(idx)
        self._lb.see(idx)
        self._restart()

    def _change_scenario(self, delta):
        self._select_scenario((self._scenario_idx + delta) % len(self.results))

    # ─────────────────────────────────────────────────────────────────────────
    # Playback
    # ─────────────────────────────────────────────────────────────────────────
    def _toggle_play(self):
        self._playing = not self._playing
        self._play_btn.config(text="⏸ Pause" if self._playing else "▶ Play")
        if self._playing:
            self._tick()

    def _restart(self):
        self._playing = False
        self._play_btn.config(text="▶ Play")
        if self._after_id:
            self.after_cancel(self._after_id)
        self._frame_idx = 0
        self._sv_trail.clear()
        self._tv_trail.clear()
        self._draw_frame()
        self._update_metrics()

    def _set_speed(self, spd):
        self._speed = spd

    def _tick(self):
        if not self._playing:
            return
        r = self.results[self._scenario_idx]
        N = len(r.t)
        steps = max(1, round(self._speed / (FPS * self.p.dt)))
        self._frame_idx = min(self._frame_idx + steps, N - 1)
        self._draw_frame()
        self._update_metrics()
        if self._frame_idx >= N - 1:
            self._playing = False
            self._play_btn.config(text="▶ Play")
            return
        self._after_id = self.after(TICK_MS, self._tick)

    # ─────────────────────────────────────────────────────────────────────────
    # Drawing — dispatcher
    # ─────────────────────────────────────────────────────────────────────────
    def _draw_frame(self):
        r   = self.results[self._scenario_idx]
        fi  = self._frame_idx
        p   = self.p

        x     = r.x[fi]
        theta = r.theta[fi]
        tau   = r.tau[fi]
        y     = r.y[fi]
        phi   = r.phi[fi]
        tau_ph = r.tau_phi[fi]
        fsm   = int(r.fsm_state[fi])
        fsm_y = int(r.fsm_state_y[fi]) if (r.fsm_state_y is not None and len(r.fsm_state_y) > fi) else 0
        e     = r.e_tip[fi]
        e_y   = r.e_y_tip[fi]
        fsm_color   = FSM_COLORS[fsm]   if 0 <= fsm   < len(FSM_COLORS)   else "#888"
        fsm_y_color = Y_FSM_COLORS[fsm_y] if 0 <= fsm_y < len(Y_FSM_COLORS) else "#888"

        # Arm along X_world: full L, no Y offset from arm
        tip_x = x + p.L * np.cos(theta)   # X-reach foreshortened by pitch
        tip_z = -p.L * np.sin(theta)       # dip with positive pitch (side view)
        tip_y = y                           # tip Y = drone Y (arm has no Y component)

        self._draw_side_view(r, fi, x, theta, tau, fsm, fsm_color, e,
                             tip_x, tip_z)
        self._draw_top_view(r, fi, x, y, phi, tau_ph, fsm, fsm_color, e_y,
                            tip_x, tip_y, fsm_y, fsm_y_color)

        N   = len(r.t)
        pct = (fi / max(N - 1, 1)) * 100
        self._prog["value"] = pct
        self._t_lbl.config(text=f"{r.t[fi]:.2f} s / {r.t[-1]:.1f} s")

    # ─────────────────────────────────────────────────────────────────────────
    # SIDE VIEW  (XZ plane)
    # ─────────────────────────────────────────────────────────────────────────
    def _draw_side_view(self, r, fi, x, theta, tau, fsm, fsm_color, e,
                        tip_x, tip_z):
        cv = self.sv
        p  = self.p
        cv.delete("all")

        # ── Grid ──────────────────────────────────────────────────────────────
        for gx in np.arange(0.0, WX_MAX, 0.2):
            cv.create_line(wx(gx), 0, wx(gx), SV_H, fill="#111825", width=1)
        for gz in np.linspace(-0.3, 0.3, 7):
            cv.create_line(0, sv_wy(gz), SV_W, sv_wy(gz), fill="#111825", width=1)

        # Hover reference line (Z = 0)
        cv.create_line(0, sv_wy(0), SV_W, sv_wy(0),
                       fill="#252d3a", width=1, dash=(8, 4))

        # ── Fruit zone ────────────────────────────────────────────────────────
        fcx      = wx(p.x_fruit)
        safe_cx  = wx(p.x_fruit - p.d_safe)
        band_top = sv_wy(-0.28)
        band_bot = sv_wy(0.28)
        cv.create_rectangle(safe_cx, band_top, fcx, band_bot,
                             fill="#0f2010", outline="")
        cv.create_line(safe_cx, band_top, safe_cx, band_bot,
                       fill="#c0392b", width=1, dash=(4, 3))
        cv.create_text(safe_cx, band_top - 8, text="d_safe",
                       fill="#c0392b", font=("Courier New", 7))

        # Fruit (side view: at same height as drone hover, Z=0)
        fr = int(p.e_safe_band * X_SCALE)
        fy = sv_wy(0.0)
        cv.create_oval(fcx - fr, fy - fr, fcx + fr, fy + fr,
                       fill="#922b21", outline="#e74c3c", width=2)
        cv.create_text(fcx, fy - fr - 10, text="🍎",
                       font=("Courier New", 11))

        # ── Tip trail ─────────────────────────────────────────────────────────
        tx_sv = wx(tip_x)
        tz_sv = sv_wy(tip_z)
        self._sv_trail.append((tx_sv, tz_sv))
        if len(self._sv_trail) > 160:
            self._sv_trail.pop(0)
        for i in range(len(self._sv_trail) - 1):
            a   = (i + 1) / len(self._sv_trail)
            c_v = int(a * 160)
            col = f"#{c_v:02x}{c_v:02x}ff"
            x0, y0 = self._sv_trail[i]
            x1, y1 = self._sv_trail[i + 1]
            cv.create_line(x0, y0, x1, y1, fill=col, width=1)

        # ── Drone body ────────────────────────────────────────────────────────
        dcx = wx(x)
        dcy = sv_wy(0)
        body_pts = rotated_rect_pts(dcx, dcy, 38, 24, -theta)   # same width as top view
        cv.create_polygon(body_pts, fill="#1a5276", outline=fsm_color, width=2)
        cv.create_text(dcx, dcy, text="Drone",
                       fill="white", font=("Courier New", 8, "bold"))
        # vertical reference line → ruler (makes X position easy to read)
        cv.create_line(dcx, dcy + 14, dcx, SV_H - 14,
                       fill="#2e4057", width=1, dash=(3, 4))

        # ── Rotors: X-config side view → 2 pairs visible ──────────────────────
        # Front pair (1,3) at +X, back pair (2,4) at -X.
        # Drawn ABOVE the drone body for visual clarity (not physical).
        arm_px = 26   # motor arm length in pixels (projected at 45°)
        proj   = arm_px * np.cos(np.pi / 4)   # ≈ 18 px
        above  = 20   # px above drone body center for visibility
        mr     = 9    # X-mark half-size in pixels
        for sign, lbl in ((+1, "1,3"), (-1, "2,4")):
            rx_c = dcx + sign * proj * np.cos(theta)
            ry_c = dcy - sign * proj * np.sin(theta) - above
            col_m = "#d45ef5"
            # thin dashed line connecting motor to body
            cv.create_line(rx_c, ry_c + mr, rx_c, dcy - 12,
                           fill="#2e86c1", width=1, dash=(2, 2))
            # X mark
            cv.create_line(rx_c - mr, ry_c - mr, rx_c + mr, ry_c + mr,
                           fill=col_m, width=3)
            cv.create_line(rx_c + mr, ry_c - mr, rx_c - mr, ry_c + mr,
                           fill=col_m, width=3)
            cv.create_text(rx_c, ry_c - mr - 3, text=lbl,
                           fill=col_m, font=("Courier New", 7, "bold"))

        # ── Arm in side view ──────────────────────────────────────────────────
        # In XZ plane: arm's X-projection = L·cos(phi)·cos(theta)
        #              arm's Z-projection = -L·cos(phi)·sin(theta)
        # → arm appears as a nearly-horizontal stub extending forward (+X)
        cv.create_line(dcx, dcy, tx_sv, tz_sv,
                       fill="#95a5a6", width=4, capstyle="round")

        # Tip circle
        tip_r = 8
        tip_col = "#27ae60" if abs(e) <= p.e_safe_band else "#e74c3c"
        cv.create_oval(tx_sv - tip_r, tz_sv - tip_r,
                       tx_sv + tip_r, tz_sv + tip_r,
                       fill=tip_col, outline="white", width=2)

        # Arm-length label on side view (shows L·cos45 in X)
        mid_x = (dcx + tx_sv) / 2
        mid_z = (dcy + tz_sv) / 2
        cv.create_text(mid_x, mid_z - 12,
                       text=f"L = {p.L:.2f} m",
                       fill="#5d6d7e", font=("Courier New", 7))

        # ── e_tip bar ─────────────────────────────────────────────────────────
        bx0, by0 = 10, SV_H - 42
        bw, bh   = 180, 14
        e_norm   = min(abs(e) / 0.15, 1.0)
        e_col    = "#27ae60" if abs(e) <= p.e_safe_band else "#e74c3c"
        cv.create_rectangle(bx0, by0, bx0 + bw, by0 + bh,
                             fill="#0d1117", outline="#30363d")
        cv.create_rectangle(bx0, by0, bx0 + bw * e_norm, by0 + bh,
                             fill=e_col, outline="")
        crit_px = bw * (p.e_safe_band / 0.15)
        cv.create_line(bx0 + crit_px, by0, bx0 + crit_px, by0 + bh,
                       fill="white", dash=(3, 2), width=2)
        cv.create_text(bx0, by0 - 4, anchor="w",
                       text=f"e_tip: {e * 100:+.1f} cm",
                       fill=e_col, font=("Courier New", 9, "bold"))

        # Torque bar
        by1      = SV_H - 22
        tau_norm = min(abs(tau) / p.tau_max, 1.0)
        tau_col  = "#e67e22" if tau_norm > 0.9 else "#3498db"
        cv.create_rectangle(bx0, by1, bx0 + bw, by1 + 12,
                             fill="#0d1117", outline="#30363d")
        cv.create_rectangle(bx0, by1, bx0 + int(bw * tau_norm), by1 + 12,
                             fill=tau_col, outline="")
        cv.create_text(bx0 + bw + 6, by1, anchor="w",
                       text=f"τ: {tau:+.2f} N·m",
                       fill=tau_col, font=("Courier New", 8))

        # ── Overlays ──────────────────────────────────────────────────────────
        # FSM badge
        fsm_name = FSM_LABELS[fsm] if 0 <= fsm < len(FSM_LABELS) else "—"
        cv.create_rectangle(SV_W - 172, 6, SV_W - 6, 24,
                             fill=fsm_color, outline="white", width=1)
        cv.create_text((SV_W - 172 + SV_W - 6) // 2, 15,
                       text=fsm_name, fill="white",
                       font=("Courier New", 8, "bold"))

        # ── PD Gains table (upper-right, below FSM badge) ─────────────────────
        _FSM_ORDER = ["APPROACH_FAST", "APPROACH_SLOW", "TRANSITION_HOLD",
                      "HOLD_NEAR_FRUIT", "ABORT_RETREAT"]
        cur_state_name = FSMState(fsm).name if (r.cfg and r.cfg.use_fsm and 0 <= fsm < 5) else None
        tx0, ty0 = SV_W - 215, 28
        row_h = 14
        # header
        cv.create_rectangle(tx0, ty0, SV_W - 4, ty0 + row_h,
                            fill="#161b22", outline="#30363d")
        cv.create_text(tx0 + 4, ty0 + row_h // 2, anchor="w",
                       text="FSM State        kp_x  kd_x  kp_θ  kd_θ",
                       fill="#8b949e", font=("Courier New", 7, "bold"))
        for i, sname in enumerate(_FSM_ORDER):
            g   = _GAINS[sname]
            ry2 = ty0 + row_h * (i + 1)
            active = (sname == cur_state_name)
            bg = "#0f2d17" if active else "#0d1117"
            fg = "#3ddc84" if active else "#484f58"
            bd = "#3ddc84" if active else "#21262d"
            cv.create_rectangle(tx0, ry2, SV_W - 4, ry2 + row_h,
                                fill=bg, outline=bd)
            label = ("▶ " if active else "  ") + f"{sname[:15]:15s}"
            row_txt = f"{label}  {g.kp_x:.2f}  {g.kd_x:.2f}  {g.kp_theta:.1f}   {g.kd_theta:.1f}"
            cv.create_text(tx0 + 4, ry2 + row_h // 2, anchor="w",
                           text=row_txt, fill=fg, font=("Courier New", 7))

        # θ label
        cv.create_text(10, 12, anchor="w",
                       text=f"θ = {np.degrees(theta):+.1f}°",
                       fill="#f0e68c", font=("Courier New", 9, "bold"))

        # Scenario title
        cv.create_text(SV_W // 2, 12, text=r.name,
                       fill="#c9d1d9", font=("Helvetica", 9, "bold"))

        # X-axis ruler
        ry = SV_H - 8
        for xm in np.arange(0.0, WX_MAX, 0.2):
            rx = wx(xm)
            cv.create_line(rx, ry - 4, rx, ry, fill="#484f58")
            cv.create_text(rx, ry - 12, text=f"{xm:.1f}",
                           fill="#484f58", font=("Courier New", 7))
        cv.create_text(SV_W - 4, ry - 12, anchor="e",
                       text="x [m]", fill="#484f58",
                       font=("Courier New", 7))

        # Scenario param description banner (above the bottom HUD bars)
        desc = r.cfg.param_desc if r.cfg else ""
        cv.create_rectangle(0, SV_H - 78, SV_W, SV_H - 64,
                            fill="#0d1a0d", outline="")
        cv.create_text(SV_W // 2, SV_H - 71, text=desc,
                       fill="#7ec8a0", font=("Courier New", 8),
                       anchor="center")

    # ─────────────────────────────────────────────────────────────────────────
    # TOP VIEW  (XY plane)
    # ─────────────────────────────────────────────────────────────────────────
    def _draw_top_view(self, r, fi, x, y, phi, tau_ph, fsm, fsm_color, e_y,
                       tip_x, tip_y, fsm_y=0, fsm_y_color="#377eb8"):
        cv = self.tv
        p  = self.p
        cv.delete("all")

        # ── Grid ──────────────────────────────────────────────────────────────
        for gx in np.arange(0.0, WX_MAX, 0.2):
            cv.create_line(wx(gx), 0, wx(gx), TV_H, fill="#09100f", width=1)
        for gy_w in np.arange(TV_WY_MIN, TV_WY_MAX, 0.1):
            cv.create_line(0, tv_wy(gy_w), TV_W, tv_wy(gy_w),
                           fill="#09100f", width=1)

        # Nominal paths
        path_cy    = tv_wy(0.0)
        tip_nom_cy = tv_wy(p.y_fruit)
        cv.create_line(0, path_cy, TV_W, path_cy, fill="#252d3a", width=1, dash=(8, 4))
        cv.create_text(8, path_cy + 8, anchor="w", text="\u2190 drone path (y=0)",
                       fill="#484f58", font=("Courier New", 7))
        cv.create_line(0, tip_nom_cy, TV_W, tip_nom_cy, fill="#1a3a1a", width=1, dash=(4, 3))
        cv.create_text(8, tip_nom_cy - 9, anchor="w",
                       text=f"\u2190 tip nominal (y={p.y_fruit:.3f}m)",
                       fill="#2d5a2d", font=("Courier New", 7))

        # ── Fruit zone
        fcx     = wx(p.x_fruit)
        safe_cx = wx(p.x_fruit - p.d_safe)
        cv.create_rectangle(safe_cx, 0, fcx, TV_H, fill="#0a180a", outline="")
        cv.create_line(safe_cx, 0, safe_cx, TV_H, fill="#c0392b", width=1, dash=(4, 3))
        fr     = int(p.e_safe_band * X_SCALE)
        fcy_tv = tv_wy(p.y_fruit)
        cv.create_oval(fcx - fr, fcy_tv - fr, fcx + fr, fcy_tv + fr,
                       fill="#922b21", outline="#e74c3c", width=2)
        cv.create_text(fcx + fr + 4, fcy_tv, anchor="w",
                       text="\U0001f34e fruit", fill="#e74c3c", font=("Courier New", 8))

        # ── Tip trail
        tx_tv = wx(tip_x)
        ty_tv = tv_wy(tip_y)
        self._tv_trail.append((tx_tv, ty_tv))
        if len(self._tv_trail) > 200:
            self._tv_trail.pop(0)
        for i in range(len(self._tv_trail) - 1):
            a   = (i + 1) / len(self._tv_trail)
            c_v = int(a * 180)
            col = f"#{c_v:02x}{min(c_v+40,255):02x}{c_v:02x}"
            x0, y0 = self._tv_trail[i]
            x1, y1 = self._tv_trail[i + 1]
            cv.create_line(x0, y0, x1, y1, fill=col, width=1)

        # ── Drone body (X-config, top view)
        dcx = wx(x)
        dcy = tv_wy(y)
        arm_len = 20
        col_m   = "#d45ef5"   # magenta for motors
        mr_tv   = 8
        for ang in (np.pi/4, 3*np.pi/4, -np.pi/4, -3*np.pi/4):
            ax_px = arm_len * np.cos(ang)
            ay_px = arm_len * np.sin(ang)
            mx_px = dcx + ax_px
            my_px = dcy - ay_px
            cv.create_line(dcx, dcy, mx_px, my_px, fill="#154360", width=3)
            cv.create_line(mx_px - mr_tv, my_px - mr_tv,
                           mx_px + mr_tv, my_px + mr_tv, fill=col_m, width=3)
            cv.create_line(mx_px + mr_tv, my_px - mr_tv,
                           mx_px - mr_tv, my_px + mr_tv, fill=col_m, width=3)
        body_pts = rotated_rect_pts(dcx, dcy, 38, 16, 0)
        cv.create_polygon(body_pts, fill="#1a5276", outline=fsm_color, width=2)
        cv.create_text(dcx, dcy, text="Drone",
                       fill="white", font=("Courier New", 7, "bold"))
        # vertical reference line → ruler (same as side view)
        cv.create_line(dcx, dcy + 10, dcx, TV_H - 14,
                       fill="#2e4057", width=1, dash=(3, 4))

        # ── Arm along X_world (horizontal in top view) ───────────────────────
        cv.create_line(dcx, dcy, tx_tv, ty_tv, fill="#f1c40f", width=5, capstyle="round")
        mx = (dcx + tx_tv) / 2
        my = (dcy + ty_tv) / 2
        cv.create_text(mx, my - 12, text=f"ARM  L = {p.L:.2f} m",
                       fill="#f1c40f", font=("Courier New", 7, "bold"))

        # ── Y-error bar
        bx0, by0 = 10, TV_H - 42
        bw, bh   = 180, 14
        ey_norm  = min(abs(e_y) / 0.15, 1.0)
        ey_col   = "#27ae60" if abs(e_y) <= p.e_safe_band else "#e74c3c"
        cv.create_rectangle(bx0, by0, bx0 + bw, by0 + bh, fill="#0d1117", outline="#30363d")
        cv.create_rectangle(bx0, by0, bx0 + bw * ey_norm, by0 + bh, fill=ey_col, outline="")
        crit_px = bw * (p.e_safe_band / 0.15)
        cv.create_line(bx0 + crit_px, by0, bx0 + crit_px, by0 + bh,
                       fill="white", dash=(3, 2), width=2)
        cv.create_text(bx0, by0 - 4, anchor="w", text=f"e_y: {e_y*100:+.1f} cm",
                       fill=ey_col, font=("Courier New", 9, "bold"))
        by1     = TV_H - 22
        tph_n   = min(abs(tau_ph) / p.tau_max, 1.0)
        tph_col = "#e67e22" if tph_n > 0.9 else "#27ae60"
        cv.create_rectangle(bx0, by1, bx0 + bw, by1 + 12, fill="#0d1117", outline="#30363d")
        cv.create_rectangle(bx0, by1, bx0 + int(bw * tph_n), by1 + 12, fill=tph_col, outline="")
        cv.create_text(bx0 + bw + 6, by1, anchor="w",
                       text=f"\u03c4\u03c6: {tau_ph:+.2f} N\u00b7m",
                       fill=tph_col, font=("Courier New", 8))

        # ── Tip circle
        tip_r   = 8
        tip_col = "#27ae60" if abs(e_y) <= p.e_safe_band else "#e74c3c"
        cv.create_oval(tx_tv - tip_r, ty_tv - tip_r, tx_tv + tip_r, ty_tv + tip_r,
                       fill=tip_col, outline="white", width=2)
        cv.create_text(10, 12, anchor="w",
                       text=f"\u03c6={np.degrees(phi):+.1f}\u00b0  y={y:+.3f}m",
                       fill="#90ee90", font=("Courier New", 9, "bold"))
        cv.create_text(TV_W // 2, 12, text=r.name, fill="#c9d1d9", font=("Helvetica", 9, "bold"))

        # Y-FSM badge (top-right of top view)
        fsm_y_name = Y_FSM_LABELS[fsm_y] if 0 <= fsm_y < len(Y_FSM_LABELS) else "—"
        cv.create_rectangle(TV_W - 130, 6, TV_W - 6, 24,
                            fill=fsm_y_color, outline="white", width=1)
        cv.create_text((TV_W - 130 + TV_W - 6) // 2, 15,
                       text=f"Y: {fsm_y_name}", fill="white",
                       font=("Courier New", 8, "bold"))
        cv.create_text(TV_W - 6, path_cy - 8, anchor="e", text="\u2192 X [m]",
                       fill="#484f58", font=("Courier New", 7))
        cv.create_text(6, 24, anchor="w", text="\u2191 Y [m]",
                       fill="#484f58", font=("Courier New", 7))
        ry = TV_H - 8
        for xm in np.arange(0.0, WX_MAX, 0.2):
            rx = wx(xm)
            cv.create_line(rx, ry - 4, rx, ry, fill="#484f58")
            cv.create_text(rx, ry - 12, text=f"{xm:.1f}",
                           fill="#484f58", font=("Courier New", 7))

        # Scenario param description banner (above the bottom HUD bars)
        desc = r.cfg.param_desc if r.cfg else ""
        cv.create_rectangle(0, TV_H - 78, TV_W, TV_H - 64,
                            fill="#0d1a0d", outline="")
        cv.create_text(TV_W // 2, TV_H - 71, text=desc,
                       fill="#7ec8a0", font=("Courier New", 8),
                       anchor="center")

    # ─────────────────────────────────────────────────────────────────────────
    # Metrics panel update
    # ─────────────────────────────────────────────────────────────────────────
    def _update_metrics(self):
        r   = self.results[self._scenario_idx]
        fi  = self._frame_idx
        p   = self.p
        fsm = r.fsm_state[fi]
        fsm_y = int(r.fsm_state_y[fi]) if (r.fsm_state_y is not None and len(r.fsm_state_y) > fi) else 0

        fsm_name   = FSM_LABELS[int(fsm)]   if 0 <= int(fsm)   < len(FSM_LABELS)   else "—"
        fsm_y_name = Y_FSM_LABELS[fsm_y]    if 0 <= fsm_y      < len(Y_FSM_LABELS) else "—"
        passed = abs(r.final_e_tip) <= p.e_safe_band and r.no_crossing_ok

        self._mv["scenario"].set(f"#{self._scenario_idx + 1}")
        self._mv["time"].set(f"{r.t[fi]:.2f} s")
        self._mv["fsm"].set(f"X:{fsm_name[:10]}")
        self._mv["fsm_y"].set(f"Y:{fsm_y_name[:10]}")
        self._mv["x"].set(f"{r.x[fi]:.3f} m")
        self._mv["x_tip"].set(f"{r.x_tip[fi]:.3f} m")
        self._mv["theta"].set(f"{np.degrees(r.theta[fi]):+.2f}°")
        self._mv["e_tip"].set(f"{r.e_tip[fi]*100:+.2f} cm")
        self._mv["tau"].set(f"{r.tau[fi]:+.3f} N·m")
        self._mv["y"].set(f"{r.y[fi]:+.3f} m")
        self._mv["y_tip"].set(f"{r.y_tip[fi]:.3f} m")
        self._mv["phi"].set(f"{np.degrees(r.phi[fi]):+.2f}°")
        self._mv["e_y_tip"].set(f"{r.e_y_tip[fi]*100:+.2f} cm")
        self._mv["tau_phi"].set(f"{r.tau_phi[fi]:+.3f} N·m")
        self._mv["peak"].set(f"{r.peak_e_tip*100:.2f} cm")
        self._mv["peak_y"].set(f"{r.peak_e_y_tip*100:.2f} cm")
        self._mv["final"].set(f"{r.final_e_tip*100:.3f} cm")
        self._mv["nocross"].set("✓ OK" if r.no_crossing_ok else "✗ FAIL")
        self._mv["pass"].set("✓ PASS" if passed else "✗ FAIL")


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────
def _load_gains_from_file(path: str) -> None:
    """Patch sim._GAINS and sim._Y_GAINS from a JSON file (gain designer preview)."""
    import json
    from tevel_extended_sim import GainSet, _Y_GAINS
    data = json.loads(Path(path).read_text(encoding="utf-8"))

    # Backward-compatible format:
    # - old: {STATE: {...}}
    # - new: {"x_gains": {STATE: {...}}, "y_gains": {...}}
    x_gains = data.get("x_gains", data)
    for state, g in x_gains.items():
        if state in _GAINS:
            _GAINS[state] = GainSet(
                kp_x=g["kp_x"],     kd_x=g["kd_x"],
                kp_y=g.get("kp_y", g["kp_x"]),
                kd_y=g.get("kd_y", g["kd_x"]),
                kp_theta=g.get("kp_theta", 12.5),
                kd_theta=g.get("kd_theta", 3.125),
                kp_phi=g.get("kp_phi",   12.5),
                kd_phi=g.get("kd_phi",   3.125),
            )

    y_gains = data.get("y_gains")
    if isinstance(y_gains, dict):
        for state, g in y_gains.items():
            if state in _Y_GAINS:
                _Y_GAINS[state] = GainSet(
                    kp_x=0.0, kd_x=0.0,
                    kp_y=g.get("kp_y", _Y_GAINS[state].kp_y),
                    kd_y=g.get("kd_y", _Y_GAINS[state].kd_y),
                    ki_y=g.get("ki_y", _Y_GAINS[state].ki_y),
                    kp_theta=_Y_GAINS[state].kp_theta,
                    kd_theta=_Y_GAINS[state].kd_theta,
                    kp_phi=_Y_GAINS[state].kp_phi,
                    kd_phi=_Y_GAINS[state].kd_phi,
                )


def main():
    import argparse
    parser = argparse.ArgumentParser(description="TEVEL drone visualizer")
    parser.add_argument("--gains-file", default=None, metavar="PATH",
                        help="JSON gains file written by tevel_gain_designer.py")
    args, _ = parser.parse_known_args()

    if args.gains_file:
        _load_gains_from_file(args.gains_file)
        print(f"[visualizer] Loaded gains from {args.gains_file}")

    p = PhysParams()
    cfgs, results = load_scenarios(p)
    app = DroneViz(p, cfgs, results)
    app.mainloop()


if __name__ == "__main__":
    main()
