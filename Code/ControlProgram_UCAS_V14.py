"""
UCAS Control Program V14
========================
Changes from V13:
  - Auto-return to zero position (all axes to tracked step 0)
    after any non-manual task finishes successfully, and when
    the app is closed. Keeps the machine at a known reference
    position across sessions.

Changes from V12 (kept):
  - CO2 loading reported as mol CO2 / mol solvent (alpha):
      alpha = (Delta_mass / 44.01) / sum(mass_i / MW_i)
    summed over NON-WATER slots only.
  - Per-solvent molecular weight added to Settings ->
    Solvent mixing (next to the solvent name).

Changes from V11 (kept):
  - Bayesian optimization (BO) for solvent-mixing experiments.
    Opens as a separate window from the Solvent-mixing tab.
    Uses scikit-optimize (install: pip install scikit-optimize).
    - Per-solvent maximum concentration constraints
    - Water slot (filler) is configurable
    - Mass-in/mass-out entry table built into the GUI
    - Persistent history in ucas_bo_history.json

Changes from V10 (kept):
  - CSV-driven batch solvent mixing: load a recipe sheet and
    the app runs each recipe sequentially, pausing between
    recipes for the vial-swap / weighing step.

Changes from V9 (kept):
  - Sync with Arduino firmware UCAS_TMC2209_v1_4:
      * <S X<speed> A<accel>> runtime speed-set command
      * <VALVE 0|1> solenoid valve control via relay on D4
  - Solvent-mixing tab now has Open/Close buttons for the
    solenoid valve, with live state indicator.

Changes from V7 (unchanged, kept for reference):
  1. Camera integration via `vision_module`. Supports up to two cameras
     (overhead and head-mounted); the overhead camera drives calibration
     and the virtual boundary.
  2. Pixel<->step calibration from two manually-jogged reference points.
     No printed markers required.
  3. Virtual boundary polygon for X/Y motion, drawn by clicking points on
     the camera feed. Enforced the same way as Z/P limits:
       - Manual jog: clamp target to nearest polygon edge
       - Auto mode: refuse move that would exit polygon
  4. "Go home" jogs to a user-selected point inside the polygon.
  5. New "Camera" tab in the main window shows live feed with overlays
     (boundary, head position, calibration points).

Depends on: pyserial, mixer.py, webcolors (optional), opencv-python (optional),
            Pillow (optional).
If OpenCV or Pillow is missing, the app still runs in V7-style mode without
camera features.
"""

from __future__ import annotations

import csv
import json
import os
import re
import time
from pathlib import Path
import tkinter as tk
from collections import defaultdict
from tkinter import ttk, messagebox, filedialog

import serial
from datetime import datetime

# ---- Optional Bayesian-optimization backend ----
try:
    from skopt import Optimizer as _SkOptimizer
    from skopt.space import Real as _SkReal
    SKOPT_AVAILABLE = True
    SKOPT_IMPORT_ERROR = None
except Exception as _exc:
    _SkOptimizer = None
    _SkReal = None
    SKOPT_AVAILABLE = False
    SKOPT_IMPORT_ERROR = str(_exc)

# ------------------------------------------------------------
# Vision module (guarded)
# ------------------------------------------------------------
try:
    from vision_module import (
        VISION_AVAILABLE, VISION_IMPORT_ERROR,
        CameraThread, Calibration, Boundary,
        draw_overlays_on_frame, frame_to_tk_image,
    )
except Exception as _vision_exc:
    VISION_AVAILABLE = False
    VISION_IMPORT_ERROR = str(_vision_exc)
    CameraThread = None
    Calibration = None
    Boundary = None
    draw_overlays_on_frame = None
    frame_to_tk_image = None

# ------------------------------------------------------------
# Optional webcolors import
# ------------------------------------------------------------
try:
    import webcolors
    WEBCOLORS_AVAILABLE = True
except Exception as exc:
    webcolors = None
    WEBCOLORS_AVAILABLE = False
    WEBCOLORS_IMPORT_ERROR = str(exc)


# ============================================================
# UCAS CONNECTION SETTINGS
# ============================================================

PORT = "COM3"
BAUD = 115200
DELAY = 0.3
COMMAND_TIMEOUT = 120

CONFIG_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "ucas_config.json",
)

# ------------------------------------------------------------
# Mixer import (guarded)
# ------------------------------------------------------------
try:
    from mixer import BASE_COLORS, suggest_recipes
    MIXER_AVAILABLE = True
    MIXER_IMPORT_ERROR = None
except Exception as exc:
    BASE_COLORS = {}
    suggest_recipes = None
    MIXER_AVAILABLE = False
    MIXER_IMPORT_ERROR = str(exc)


# ============================================================
# HELPERS
# ============================================================

HEX_RE = re.compile(r"^#?[0-9a-fA-F]{6}$")


def is_valid_hex(s: str) -> bool:
    return bool(HEX_RE.match(s.strip()))


def normalize_hex(s: str) -> str:
    return f"#{s.strip().lstrip('#').lower()}"


def resolve_color_input(text: str) -> tuple[str | None, str | None]:
    """Accept hex ("#ff8b38") OR a CSS3 color name ("orange", "papayawhip").
    Returns (normalized_hex, None) on success, (None, error_message) on failure."""
    text = text.strip()
    if not text:
        return None, "Please enter a color."

    # Try hex first
    if is_valid_hex(text):
        return normalize_hex(text), None

    # Try color name via webcolors
    if WEBCOLORS_AVAILABLE:
        try:
            hex_str = webcolors.name_to_hex(text.lower(), spec="css3")
            return hex_str.lower(), None
        except ValueError:
            return None, (
                f"'{text}' is not a valid hex code or CSS color name.\n"
                f"Examples of valid names: red, orange, cornflowerblue,\n"
                f"papayawhip, mediumseagreen, tomato, dodgerblue."
            )
    else:
        return None, (
            f"'{text}' isn't a valid hex code, and color names require the\n"
            f"`webcolors` library which is not installed.\n\n"
            f"Install with:  pip install webcolors\n"
            f"Or enter a hex code like #FF8B38 instead."
        )


def default_config() -> dict:

    """Fresh config. USER MUST CALIBRATE before use."""
    color_names = list(BASE_COLORS.keys()) if BASE_COLORS else [
        "yellow", "orange", "pink", "red", "green", "blue", "violet", "black"
    ]
    coords = {name: {"X": 0, "Y": 0} for name in color_names + ["target"]}
    return {
        "coordinates": coords,
        "steps_per_coord_X": 1000,
        "steps_per_coord_Y": 1000,
        "z_up": 0,
        "z_down": 0,
        "pipette_up": 0,
        "pipette_down": 0,
        # Per-axis speed (steps/s) and acceleration (steps/s^2).
        # Speed only affects timing; step-to-distance ratio is unchanged.
        "speed_X": 4000,
        "speed_Y": 4000,
        "speed_Z": 2000,
        "speed_P": 4000,
        "accel_X": 2000,
        "accel_Y": 2000,
        "accel_Z": 1000,
        "accel_P": 2000,
        # ---- Vision / camera ----
        # Device indices for overhead and head-mounted cameras. On Windows,
        # 0 is usually the first USB webcam; try 1, 2 to find each camera.
        # Set head index to -1 if you only have the overhead camera.
        "camera_overhead_index": 0,
        "camera_head_index": -1,
        # Calibration matrix + anchor points (empty until user calibrates).
        "calibration": None,
        # Virtual boundary polygon (empty until user draws one).
        "boundary": None,
        # ---- Auto-calibration parameters ----
        # Direction probe: small test move used to determine pixel<->step
        # sign convention automatically. Keep small enough to be safe.
        "autocal_probe_steps": 500,
        # When jogging toward a corner marker, stop once the head marker is
        # within this many pixels of the target corner marker.
        "autocal_convergence_px": 5,
        # Initial steps-per-pixel guess, used only for the first corner.
        # Later corners use refined estimates from previous iterations.
        "autocal_initial_steps_per_pixel": 700,
        # Maximum iterations when converging on one corner (safety bound).
        "autocal_max_iterations": 8,
        # Maximum step delta per single jog (safety cap, prevents runaway).
        "autocal_max_step_per_jog": 5000,
        # ---- Solvent mixing (CO2 capture pipeline, V9) ----
        "n_solvents": 4,
        "solvent_names": ["MEA", "DEA", "Water", "Solvent 4",
                          "Solvent 5", "Solvent 6", "Solvent 7", "Solvent 8"],
        "solvent_target_volume_ml": 5.0,
        "solvent_volume_per_cycle_ml": 0.1,
        # Per-slot molecular weight (g/mol). Used for mol/mol CO2
        # loading. Defaults are common amines + water.
        "solvent_molecular_weight": {
            "1": 61.08,    # MEA
            "2": 105.14,   # DEA
            "3": 18.015,   # Water
            "4": 119.16,   # MDEA
            "5": 86.13,    # PZ (piperazine)
            "6": 100.0,
            "7": 100.0,
            "8": 100.0,
        },
        # ---- Bayesian optimization (V12) ----
        "bo_water_slot": 3,
        "bo_n_initial_samples": 5,
        "bo_acquisition": "EI",         # EI | LCB | PI | gp_hedge
        "bo_random_state": 42,
        "bo_max_concentration": {str(i): 50.0 for i in range(1, 9)},
        "bo_history_file": "ucas_bo_history.json",
    }


def load_config() -> dict:
    if not os.path.exists(CONFIG_PATH):
        return default_config()
    try:
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            cfg = json.load(f)
        base = default_config()
        for k, v in base.items():
            cfg.setdefault(k, v)
        for name in list(BASE_COLORS.keys()) + ["target"]:
            cfg["coordinates"].setdefault(name, {"X": 0, "Y": 0})
            entry = cfg["coordinates"][name]
            entry.setdefault("X", 0)
            entry.setdefault("Y", 0)
            entry.pop("Z_bottom", None)
            entry.pop("Z", None)
        # Ensure a coordinate row exists for each solvent slot (V9)
        for i in range(1, 9):
            cfg["coordinates"].setdefault(f"solvent_{i}", {"X": 0, "Y": 0})
        return cfg
    except Exception as e:
        print(f"Config load failed ({e}); using defaults")
        return default_config()


def save_config(cfg: dict) -> None:
    try:
        with open(CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2)
    except Exception as e:
        messagebox.showerror("Save failed", f"Could not write config:\n{e}")


def find_best_recipe(target_hex: str, total_drops_max: int = 10,
                     max_colors: int = 9, delta_e_ok: float = 1.5):
    if not MIXER_AVAILABLE:
        return None
    best = None
    n = 2
    while n <= max_colors:
        result = suggest_recipes(target_hex, n_max=n,
                                 total_drops_max=total_drops_max, top_k=1)
        if not result:
            n += 1; continue
        r = result[0]
        best = r
        if r.delta_e < delta_e_ok:
            break
        n += 1
    return best


def recipe_to_fractions(recipe) -> "defaultdict[str, list]":
    out = defaultdict(dict)
    total = sum(recipe.drops)
    for i, (c, d) in enumerate(zip(recipe.colors, recipe.drops)):
        out[f"color {i+1}"] = [c, d / total]
    return out


# ============================================================
# AXIS LIMITS
# ============================================================

def axis_limits(cfg: dict, axis: str) -> tuple[int, int] | None:
    """Return (lo, hi) tracked-step window for a limited axis, or None if
    the axis is unlimited (no calibration yet, or axis is X/Y)."""
    if axis == "Z":
        lo_key, hi_key = "z_down", "z_up"
    elif axis == "P":
        lo_key, hi_key = "pipette_up", "pipette_down"
    else:
        return None
    lo, hi = cfg.get(lo_key, 0), cfg.get(hi_key, 0)
    if lo == 0 and hi == 0:
        return None                          # uncalibrated — no limit yet
    # Ensure ordered
    return (min(lo, hi), max(lo, hi))

# ============================================================
# SCROLLABLE FRAME HELPER
# ============================================================

class ScrollableFrame(ttk.Frame):
    """A ttk.Frame with horizontal and vertical scrollbars.

    Usage:
        outer = ScrollableFrame(parent)
        outer.pack(fill="both", expand=True)
        # Put your widgets in outer.inner, NOT in outer itself.
        ttk.Button(outer.inner, text="hi").pack()

    The inner frame automatically expands and the canvas's scrollregion
    is kept in sync with the inner frame's real size.
    """

    def __init__(self, parent, **kwargs):
        super().__init__(parent, **kwargs)

        # A tk.Canvas is the only Tk widget that natively scrolls.
        self._canvas = tk.Canvas(self, borderwidth=0, highlightthickness=0)
        vbar = ttk.Scrollbar(self, orient="vertical",
                             command=self._canvas.yview)
        hbar = ttk.Scrollbar(self, orient="horizontal",
                             command=self._canvas.xview)
        self._canvas.configure(yscrollcommand=vbar.set,
                               xscrollcommand=hbar.set)

        # Layout: canvas center, scrollbars right and bottom.
        self._canvas.grid(row=0, column=0, sticky="nsew")
        vbar.grid(row=0, column=1, sticky="ns")
        hbar.grid(row=1, column=0, sticky="ew")
        self.grid_rowconfigure(0, weight=1)
        self.grid_columnconfigure(0, weight=1)

        # The frame that holds the actual content. This is what callers
        # should populate.
        self.inner = ttk.Frame(self._canvas)
        self._window_id = self._canvas.create_window(
            (0, 0), window=self.inner, anchor="nw")

        # Keep scrollregion synced with inner frame size, so scrollbars
        # correctly reflect what's scrollable.
        self.inner.bind("<Configure>", self._on_inner_configure)
        # When the canvas is resized (e.g. window maximized), don't force
        # the inner frame to match — that would defeat scrolling. We only
        # sync the scroll region, not the inner size.

        # Enable mouse-wheel scrolling anywhere over the frame.
        # Windows/macOS use <MouseWheel>; Linux uses Button-4/Button-5.
        self._canvas.bind_all("<MouseWheel>", self._on_mousewheel)
        self._canvas.bind_all("<Button-4>", self._on_mousewheel_linux_up)
        self._canvas.bind_all("<Button-5>", self._on_mousewheel_linux_down)

    def _on_inner_configure(self, event):
        # bbox("all") returns the bounding box of every item on the canvas,
        # which is the size of the inner frame. That becomes the scrollable area.
        self._canvas.configure(scrollregion=self._canvas.bbox("all"))

    def _on_mousewheel(self, event):
        # event.delta is 120 per notch on Windows, but a small number on macOS.
        # Dividing by 120 gives us a canonical "notches" value.
        self._canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")

    def _on_mousewheel_linux_up(self, event):
        self._canvas.yview_scroll(-1, "units")

    def _on_mousewheel_linux_down(self, event):
        self._canvas.yview_scroll(1, "units")


# ============================================================
# SETTINGS DIALOG
# ============================================================

class SettingsDialog(tk.Toplevel):
    """Coordinates + calibration + speed editor."""

    def __init__(self, parent, cfg: dict, on_save,
                 current_position: dict[str, int],
                 push_speeds_callback):
        super().__init__(parent)
        self.title("Settings — Coordinates, calibration & speed")
        self.transient(parent)
        self.grab_set()
        self.cfg = cfg
        self.on_save = on_save
        self.current_position = current_position
        self.push_speeds_callback = push_speeds_callback

        self.entries: dict[str, dict[str, ttk.Entry]] = {}
        pad = {"padx": 6, "pady": 3}

        # Build with a Notebook so it doesn't get too tall
        nb = ttk.Notebook(self)
        nb.pack(fill="both", expand=True, padx=8, pady=8)

        # ---- Tab 1: Coordinates + XY calibration ----
        tab_coord = ttk.Frame(nb)
        nb.add(tab_coord, text="Vial coordinates")

        coord_frame = ttk.LabelFrame(tab_coord, text="Vial coordinates (in coordinate units)")
        coord_frame.pack(fill="both", expand=True, padx=8, pady=8)

        for c, h in enumerate(["Vial", "X (coord)", "Y (coord)"]):
            ttk.Label(coord_frame, text=h, anchor="center", width=14
                      ).grid(row=0, column=c, **pad)
        for row_i, name in enumerate(cfg["coordinates"].keys(), start=1):
            ttk.Label(coord_frame, text=name).grid(row=row_i, column=0, sticky="w", **pad)
            self.entries[name] = {}
            for col_i, key in enumerate(("X", "Y"), start=1):
                e = ttk.Entry(coord_frame, width=12, justify="right")
                e.insert(0, str(cfg["coordinates"][name].get(key, 0)))
                e.grid(row=row_i, column=col_i, **pad)
                self.entries[name][key] = e

        cal_frame = ttk.LabelFrame(tab_coord, text="Axis scale (motor steps per 1 coordinate unit)")
        cal_frame.pack(fill="x", padx=8, pady=8)
        self.spc_x = ttk.Entry(cal_frame, width=12, justify="right")
        self.spc_x.insert(0, str(cfg.get("steps_per_coord_X", 1000)))
        self.spc_y = ttk.Entry(cal_frame, width=12, justify="right")
        self.spc_y.insert(0, str(cfg.get("steps_per_coord_Y", 1000)))
        ttk.Label(cal_frame, text="Steps per 1 X coord:").grid(row=0, column=0, sticky="w", **pad)
        self.spc_x.grid(row=0, column=1, sticky="w", **pad)
        ttk.Label(cal_frame, text="Steps per 1 Y coord:").grid(row=1, column=0, sticky="w", **pad)
        self.spc_y.grid(row=1, column=1, sticky="w", **pad)

        # ---- Tab 2: Z & Pipette calibration ----
        tab_zp = ttk.Frame(nb)
        nb.add(tab_zp, text="Z & Pipette limits")

        zp_frame = ttk.LabelFrame(tab_zp, text="Z axis & Pipette positions (raw motor steps)")
        zp_frame.pack(fill="both", expand=True, padx=8, pady=8)

        self.z_up = ttk.Entry(zp_frame, width=12, justify="right")
        self.z_up.insert(0, str(cfg.get("z_up", 0)))
        self.z_down = ttk.Entry(zp_frame, width=12, justify="right")
        self.z_down.insert(0, str(cfg.get("z_down", 0)))
        self.p_up = ttk.Entry(zp_frame, width=12, justify="right")
        self.p_up.insert(0, str(cfg.get("pipette_up", 0)))
        self.p_down = ttk.Entry(zp_frame, width=12, justify="right")
        self.p_down.insert(0, str(cfg.get("pipette_down", 0)))

        rows = [
            ("Z up   (safe travel, head raised):",       self.z_up,   "Z"),
            ("Z down (pipetting depth, head lowered):",  self.z_down, "Z"),
            ("Pipette up   (plunger relaxed, holds liquid):", self.p_up,   "P"),
            ("Pipette down (plunger pushed, expels liquid):", self.p_down, "P"),
        ]
        for r, (label, entry, axis) in enumerate(rows):
            ttk.Label(zp_frame, text=label).grid(row=r, column=0, sticky="w", **pad)
            entry.grid(row=r, column=1, sticky="w", **pad)
            ttk.Button(
                zp_frame, text=f"Capture from {axis}",
                command=lambda e=entry, a=axis: self._capture(e, a),
            ).grid(row=r, column=2, sticky="w", **pad)

        note = (
            "TERMINOLOGY  —  \"up\" always means the disengaged / at-rest state:\n"
            "   Z up          →  head is raised, tip clear of vials\n"
            "   Z down        →  head is lowered into a vial\n"
            "   Pipette up    →  plunger relaxed, tip holds liquid\n"
            "   Pipette down  →  plunger pushed all the way, liquid expelled\n\n"
            "SAFETY LIMITS  —  once BOTH up and down are set (non-zero),\n"
            "the Z and pipette axes cannot move outside this window.\n"
            "   • Manual jog: move is CLAMPED to the window; warning shown\n"
            "   • Auto mode:  out-of-window move is REFUSED; sequence stops\n"
            "Fresh configs (both = 0) are unlimited until calibrated.\n\n"
            "CAPTURE = read the machine's currently tracked position for that axis."
        )
        ttk.Label(zp_frame, text=note, foreground="gray", justify="left"
                  ).grid(row=len(rows), column=0, columnspan=3, sticky="w", **pad)

        # ---- Tab 3: Speed / acceleration ----
        tab_speed = ttk.Frame(nb)
        nb.add(tab_speed, text="Speed")

        sp_frame = ttk.LabelFrame(
            tab_speed,
            text="Per-axis max speed (steps/s) and acceleration (steps/s²)"
        )
        sp_frame.pack(fill="both", expand=True, padx=8, pady=8)

        ttk.Label(sp_frame, text="Axis").grid(row=0, column=0, **pad)
        ttk.Label(sp_frame, text="Max speed").grid(row=0, column=1, **pad)
        ttk.Label(sp_frame, text="Acceleration").grid(row=0, column=2, **pad)

        self.speed_entries: dict[str, ttk.Entry] = {}
        self.accel_entries: dict[str, ttk.Entry] = {}
        for r, axis in enumerate(("X", "Y", "Z", "P"), start=1):
            ttk.Label(sp_frame, text=axis, width=6).grid(row=r, column=0, **pad)
            e_sp = ttk.Entry(sp_frame, width=12, justify="right")
            e_sp.insert(0, str(cfg.get(f"speed_{axis}", 4000)))
            e_sp.grid(row=r, column=1, **pad)
            self.speed_entries[axis] = e_sp
            e_ac = ttk.Entry(sp_frame, width=12, justify="right")
            e_ac.insert(0, str(cfg.get(f"accel_{axis}", 2000)))
            e_ac.grid(row=r, column=2, **pad)
            self.accel_entries[axis] = e_ac

        speed_note = (
            "1 step travels the SAME physical distance at any speed.\n"
            "Only the time-between-steps changes. Coordinate calibration is\n"
            "unaffected by speed changes.\n\n"
            "Typical ranges (safe starting values):\n"
            "   X, Y : 2000 – 8000 steps/s  (light head, can go faster)\n"
            "   Z    : 1000 – 4000 steps/s  (mind gravity + heavy pipette)\n"
            "   P    : 2000 – 6000 steps/s  (aspiration should not be too fast)\n\n"
            "If a motor stalls or skips steps, LOWER the speed.\n"
            "Speeds are pushed to the Arduino on Save. Requires firmware V2\n"
            "(OTTO_TMC2209_minimal_v2). Old firmware ignores the <S> command."
        )
        ttk.Label(sp_frame, text=speed_note, foreground="gray", justify="left"
                  ).grid(row=6, column=0, columnspan=3, sticky="w", **pad)

        # ---- Tab 4: Camera & vision (V8) ----
        if VISION_AVAILABLE:
            tab_cam = ttk.Frame(nb)
            nb.add(tab_cam, text="Camera")

            cam_frame = ttk.LabelFrame(tab_cam, text="Camera device indices")
            cam_frame.pack(fill="x", padx=8, pady=8)

            ttk.Label(cam_frame, text="Overhead camera index:").grid(
                row=0, column=0, sticky="w", **pad)
            self.cam_ov = ttk.Entry(cam_frame, width=6, justify="right")
            self.cam_ov.insert(0, str(cfg.get("camera_overhead_index", 0)))
            self.cam_ov.grid(row=0, column=1, sticky="w", **pad)

            ttk.Label(cam_frame, text="Head-mounted camera index:").grid(
                row=1, column=0, sticky="w", **pad)
            self.cam_hd = ttk.Entry(cam_frame, width=6, justify="right")
            self.cam_hd.insert(0, str(cfg.get("camera_head_index", 1)))
            self.cam_hd.grid(row=1, column=1, sticky="w", **pad)

            ttk.Label(cam_frame, text=(
                "Try 0, 1, 2 to find each camera. Use -1 for the head-mounted\n"
                "camera if you only have the overhead one connected.\n"
                "Changes take effect after you stop and restart cameras\n"
                "on the Camera tab."
            ), foreground="gray", justify="left"
                     ).grid(row=2, column=0, columnspan=2, sticky="w", **pad)

            # Show current calibration & boundary status (read-only info)
            info_frame = ttk.LabelFrame(tab_cam, text="Current vision state")
            info_frame.pack(fill="x", padx=8, pady=8)

            cal_status = "not calibrated" if not (cfg.get("calibration")) else "calibrated"
            bnd_dict = cfg.get("boundary")
            n_verts = len(bnd_dict.get("vertices_step", [])) if bnd_dict else 0
            bnd_status = "not set" if n_verts < 3 else f"{n_verts} vertices"
            home_status = "not set" if not (bnd_dict and bnd_dict.get("home_step")) else "set"

            ttk.Label(info_frame, text=f"Pixel↔step calibration: {cal_status}"
                      ).pack(anchor="w", padx=8, pady=2)
            ttk.Label(info_frame, text=f"Boundary polygon:       {bnd_status}"
                      ).pack(anchor="w", padx=8, pady=2)
            ttk.Label(info_frame, text=f"Home point:             {home_status}"
                      ).pack(anchor="w", padx=8, pady=2)

            ttk.Label(info_frame, text=(
                "Set up calibration, boundary, and home on the Camera tab in\n"
                "the main window. This settings tab only holds device indices.\n\n"
                "SAFETY NOTE: the virtual boundary is a SOFTWARE guard based on\n"
                "the camera view. If the camera is bumped or calibration is off,\n"
                "the boundary may not match reality. Software boundaries are NOT\n"
                "a substitute for physical limit switches on a real machine."
            ), foreground="gray", justify="left"
                     ).pack(anchor="w", padx=8, pady=6)


        # ---- Tab 5: Solvent mixing (V9) ----
        tab_solv = ttk.Frame(nb)
        nb.add(tab_solv, text="Solvent mixing")

        sv_top = ttk.LabelFrame(tab_solv, text="Solvent setup")
        sv_top.pack(fill="x", padx=8, pady=8)

        ttk.Label(sv_top, text="Number of solvents (2-8):"
                  ).grid(row=0, column=0, sticky="w", **pad)
        self.sv_n = ttk.Entry(sv_top, width=6, justify="right")
        self.sv_n.insert(0, str(cfg.get("n_solvents", 4)))
        self.sv_n.grid(row=0, column=1, sticky="w", **pad)

        ttk.Label(sv_top, text="Target volume per mix (mL):"
                  ).grid(row=1, column=0, sticky="w", **pad)
        self.sv_tgt = ttk.Entry(sv_top, width=10, justify="right")
        self.sv_tgt.insert(0, str(cfg.get("solvent_target_volume_ml", 5.0)))
        self.sv_tgt.grid(row=1, column=1, sticky="w", **pad)

        ttk.Label(sv_top, text="Volume per 1 pipette cycle (mL):"
                  ).grid(row=2, column=0, sticky="w", **pad)
        self.sv_vpc = ttk.Entry(sv_top, width=10, justify="right")
        self.sv_vpc.insert(0, str(cfg.get("solvent_volume_per_cycle_ml", 0.1)))
        self.sv_vpc.grid(row=2, column=1, sticky="w", **pad)

        sv_names = ttk.LabelFrame(tab_solv,
            text="Solvent names and molecular weights (g/mol)")
        sv_names.pack(fill="x", padx=8, pady=8)

        ttk.Label(sv_names, text="Slot").grid(row=0, column=0, **pad)
        ttk.Label(sv_names, text="Chemical name").grid(row=0, column=1, **pad)
        ttk.Label(sv_names, text="MW (g/mol)").grid(row=0, column=2, **pad)

        self.sv_name_entries = []
        self.sv_mw_entries = []
        names = cfg.get("solvent_names", [])
        mws = cfg.get("solvent_molecular_weight", {}) or {}
        for i in range(8):
            ttk.Label(sv_names, text=f"solvent_{i+1}:"
                      ).grid(row=i + 1, column=0, sticky="w", **pad)
            e = ttk.Entry(sv_names, width=22)
            e.insert(0, names[i] if i < len(names) else f"Solvent {i+1}")
            e.grid(row=i + 1, column=1, sticky="w", **pad)
            self.sv_name_entries.append(e)

            mw_e = ttk.Entry(sv_names, width=10, justify="right")
            mw_e.insert(0, str(mws.get(str(i + 1), 100.0)))
            mw_e.grid(row=i + 1, column=2, sticky="w", **pad)
            self.sv_mw_entries.append(mw_e)

        ttk.Label(tab_solv, text=(
            "Set coordinates for each solvent_i in the 'Vial coordinates' tab.\n"
            "Cycles per solvent = round(percent/100 * target_vol / vol_per_cycle).\n"
            "The target vial reuses the 'target' entry shared with color mixing."
        ), foreground="gray", justify="left"
                  ).pack(anchor="w", padx=12, pady=6)

        # ---- Tab 6: Bayesian optimization (V12) ----
        tab_bo = ttk.Frame(nb)
        nb.add(tab_bo, text="Bayesian opt.")

        bo_top = ttk.LabelFrame(tab_bo, text="BO parameters")
        bo_top.pack(fill="x", padx=8, pady=8)

        ttk.Label(bo_top, text="Water slot (filler, 1-8):"
                  ).grid(row=0, column=0, sticky="w", **pad)
        self.bo_water = ttk.Spinbox(bo_top, from_=1, to=8, width=6)
        self.bo_water.set(str(cfg.get("bo_water_slot", 3)))
        self.bo_water.grid(row=0, column=1, sticky="w", **pad)

        ttk.Label(bo_top, text="Initial random samples:"
                  ).grid(row=1, column=0, sticky="w", **pad)
        self.bo_ninit = ttk.Entry(bo_top, width=6, justify="right")
        self.bo_ninit.insert(0, str(cfg.get("bo_n_initial_samples", 5)))
        self.bo_ninit.grid(row=1, column=1, sticky="w", **pad)

        ttk.Label(bo_top, text="Acquisition function:"
                  ).grid(row=2, column=0, sticky="w", **pad)
        self.bo_acq = ttk.Combobox(bo_top, values=["EI", "LCB", "PI", "gp_hedge"],
                                   state="readonly", width=10)
        self.bo_acq.set(cfg.get("bo_acquisition", "EI"))
        self.bo_acq.grid(row=2, column=1, sticky="w", **pad)

        ttk.Label(bo_top, text="Random seed:"
                  ).grid(row=3, column=0, sticky="w", **pad)
        self.bo_seed = ttk.Entry(bo_top, width=10, justify="right")
        self.bo_seed.insert(0, str(cfg.get("bo_random_state", 42)))
        self.bo_seed.grid(row=3, column=1, sticky="w", **pad)

        bo_max = ttk.LabelFrame(tab_bo,
            text="Max concentration per solvent (%) — ignored for water slot")
        bo_max.pack(fill="x", padx=8, pady=8)

        ttk.Label(bo_max, text="Slot").grid(row=0, column=0, **pad)
        ttk.Label(bo_max, text="Name").grid(row=0, column=1, **pad)
        ttk.Label(bo_max, text="Max %").grid(row=0, column=2, **pad)

        self.bo_max_entries = {}
        cur_max = cfg.get("bo_max_concentration", {})
        names = cfg.get("solvent_names", [])
        for i in range(8):
            slot = i + 1
            ttk.Label(bo_max, text=f"solvent_{slot}"
                      ).grid(row=slot, column=0, sticky="w", **pad)
            ttk.Label(bo_max,
                text=names[i] if i < len(names) else f"Solvent {slot}"
                ).grid(row=slot, column=1, sticky="w", **pad)
            e = ttk.Entry(bo_max, width=8, justify="right")
            e.insert(0, str(cur_max.get(str(slot), 50.0)))
            e.grid(row=slot, column=2, sticky="w", **pad)
            self.bo_max_entries[str(slot)] = e

        ttk.Label(tab_bo, text=(
            "The BO searches over all non-water slots, each bounded by its\n"
            "'Max %'. Water slot (filler) is always 100 - sum(others).\n"
            "Requires scikit-optimize:  pip install scikit-optimize"
        ), foreground="gray", justify="left"
                  ).pack(anchor="w", padx=12, pady=6)

        # ---- Save / Cancel ----
        btn_frame = ttk.Frame(self)
        btn_frame.pack(fill="x", padx=10, pady=8)
        ttk.Button(btn_frame, text="Save", command=self._save).pack(side="right", padx=4)
        ttk.Button(btn_frame, text="Cancel", command=self.destroy).pack(side="right", padx=4)

    def _capture(self, entry_widget: ttk.Entry, axis: str) -> None:
        entry_widget.delete(0, tk.END)
        entry_widget.insert(0, str(self.current_position.get(axis, 0)))

    def _save(self) -> None:
        try:
            for name, ax_entries in self.entries.items():
                for key, e in ax_entries.items():
                    self.cfg["coordinates"][name][key] = int(e.get())
            self.cfg["steps_per_coord_X"] = int(self.spc_x.get())
            self.cfg["steps_per_coord_Y"] = int(self.spc_y.get())
            self.cfg["z_up"] = int(self.z_up.get())
            self.cfg["z_down"] = int(self.z_down.get())
            self.cfg["pipette_up"] = int(self.p_up.get())
            self.cfg["pipette_down"] = int(self.p_down.get())
            for axis in ("X", "Y", "Z", "P"):
                self.cfg[f"speed_{axis}"] = max(1, int(self.speed_entries[axis].get()))
                self.cfg[f"accel_{axis}"] = max(1, int(self.accel_entries[axis].get()))
            if VISION_AVAILABLE:
                self.cfg["camera_overhead_index"] = int(self.cam_ov.get())
                self.cfg["camera_head_index"] = int(self.cam_hd.get())
            # ---- Solvent mixing (V9) ----
            n_solv = int(self.sv_n.get())
            if not (2 <= n_solv <= 8):
                raise ValueError("Number of solvents must be between 2 and 8.")
            self.cfg["n_solvents"] = n_solv
            self.cfg["solvent_target_volume_ml"] = float(self.sv_tgt.get())
            self.cfg["solvent_volume_per_cycle_ml"] = float(self.sv_vpc.get())
            self.cfg["solvent_names"] = [e.get().strip() or f"Solvent {i+1}"
                                         for i, e in enumerate(self.sv_name_entries)]
            mw_out = {}
            for i, e in enumerate(self.sv_mw_entries):
                try:
                    v = float(e.get())
                except ValueError:
                    raise ValueError(f"MW for solvent_{i+1} must be numeric.")
                if v <= 0:
                    raise ValueError(f"MW for solvent_{i+1} must be > 0.")
                mw_out[str(i + 1)] = v
            self.cfg["solvent_molecular_weight"] = mw_out
            # ---- BO (V12) ----
            w_slot = int(self.bo_water.get())
            if not (1 <= w_slot <= 8):
                raise ValueError("Water slot must be between 1 and 8.")
            self.cfg["bo_water_slot"] = w_slot
            self.cfg["bo_n_initial_samples"] = max(1, int(self.bo_ninit.get()))
            self.cfg["bo_acquisition"] = self.bo_acq.get()
            self.cfg["bo_random_state"] = int(self.bo_seed.get())
            bo_max = {}
            for slot_str, e in self.bo_max_entries.items():
                v = float(e.get())
                if v < 0 or v > 100:
                    raise ValueError(f"Max % for slot {slot_str} must be 0-100.")
                bo_max[slot_str] = v
            self.cfg["bo_max_concentration"] = bo_max
        except ValueError:
            messagebox.showerror("Invalid input", "All values must be integers.")
            return
        save_config(self.cfg)
        self.on_save()
        # Push new speeds to Arduino if connected
        try:
            self.push_speeds_callback()
        except Exception as e:
            print(f"Could not push speeds to Arduino: {e}")
        self.destroy()


# ============================================================
# MAIN APPLICATION
# ============================================================

class UCASApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("UCAS Control Program V7")
        self.root.geometry("1180x830")

        self.ser: serial.Serial | None = None
        self.current_position = {"X": 0, "Y": 0, "Z": 0, "P": 0}
        self.stop_requested = False
        # Mirror of Arduino solenoid valve state (D4 relay).
        # True = valve open (relay energized), False = closed.
        self.valve_is_open = False
        self.cfg = load_config()

        # ---- Vision state (only used if VISION_AVAILABLE) ----
        self.camera_overhead: CameraThread | None = None
        self.camera_head: CameraThread | None = None

        # Load calibration and boundary from config (empty if not set)
        self.calibration = Calibration() if VISION_AVAILABLE else None
        self.boundary = Boundary() if VISION_AVAILABLE else None
        if VISION_AVAILABLE:
            cal_dict = self.cfg.get("calibration")
            if cal_dict:
                self.calibration = Calibration.from_dict(cal_dict)
            bnd_dict = self.cfg.get("boundary")
            if bnd_dict:
                self.boundary = Boundary.from_dict(bnd_dict)

        self.big_font = ("Arial", 15, "bold")
        self.normal_font = ("Arial", 12)
        self.status_font = ("Arial", 13)
        style = ttk.Style()
        style.configure("Big.TButton", font=self.big_font, padding=8)
        style.configure("Big.TLabel", font=self.big_font)
        style.configure("Normal.TLabel", font=self.normal_font)
        style.configure("Status.TLabel", font=self.status_font)

        self._build_menu()

        # Everything below the menu bar goes inside a scrollable container so
        # the user can scroll horizontally and vertically at any window size.
        self._scroll = ScrollableFrame(self.root)
        self._scroll.pack(fill="both", expand=True)
        self._scroll_root = self._scroll.inner   # <- everything else parents here

        self._build_top_bar()
        self._build_mode_switch()
        self._build_mode_container()

        self.mode_var.set("manual")
        self._show_mode("manual")

    # --------------------------------------------------------
    def _build_menu(self):
        menubar = tk.Menu(self.root)
        settings_menu = tk.Menu(menubar, tearoff=0)
        settings_menu.add_command(label="Coordinates, calibration & speed...",
                                  command=self._open_settings)
        settings_menu.add_separator()
        settings_menu.add_command(label="Export config...", command=self._export_config)
        settings_menu.add_command(label="Import config...", command=self._import_config)
        menubar.add_cascade(label="Settings", menu=settings_menu)
        self.root.config(menu=menubar)

    def _open_settings(self):
        SettingsDialog(self.root, self.cfg,
                       on_save=self._on_settings_saved,
                       current_position=self.current_position,
                       push_speeds_callback=self.push_speeds_to_arduino)

    def _on_settings_saved(self):
        if hasattr(self, "auto_frame") and self.auto_frame is not None:
            self.auto_frame.refresh_from_config()
        if hasattr(self, "manual_frame") and self.manual_frame is not None:
            self.manual_frame.refresh_position_display()

    def _export_config(self):
        path = filedialog.asksaveasfilename(defaultextension=".json",
                                            filetypes=[("JSON", "*.json")])
        if path:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(self.cfg, f, indent=2)

    def _import_config(self):
        path = filedialog.askopenfilename(filetypes=[("JSON", "*.json")])
        if not path:
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                self.cfg = json.load(f)
            save_config(self.cfg)
            self._on_settings_saved()
            messagebox.showinfo("Imported", "Config imported.")
        except Exception as e:
            messagebox.showerror("Import failed", str(e))

    # --------------------------------------------------------
    def _build_top_bar(self):
        bar = ttk.Frame(self._scroll_root)
        bar.pack(fill="x", padx=10, pady=8)
        ttk.Button(bar, text="Connect", command=self.connect,
                   style="Big.TButton", width=11).pack(side="left", padx=4)
        ttk.Button(bar, text="Disconnect", command=self.disconnect,
                   style="Big.TButton", width=11).pack(side="left", padx=4)
        ttk.Button(bar, text="Ping", command=self.ping,
                   style="Big.TButton", width=7).pack(side="left", padx=4)

        # ---- Home button (V8) ----
        ttk.Button(bar, text="⌂ Home", command=self.go_home,
                   style="Big.TButton", width=8
                   ).pack(side="left", padx=4)

        self.stop_btn = tk.Button(
            bar, text="■ FORCE STOP", command=self.request_stop,
            font=self.big_font, bg="#c62828", fg="white",
            activebackground="#8b0000", activeforeground="white",
            padx=14, pady=6, relief="raised", bd=3,
        )
        self.stop_btn.pack(side="right", padx=4)

        self.status = ttk.Label(bar, text="Disconnected", style="Status.TLabel",
                                foreground="gray")
        self.status.pack(side="left", padx=15)

    def request_stop(self):
        self.stop_requested = True
        self.status.config(text="STOP REQUESTED — halting after current command",
                           foreground="red")

    def clear_stop(self):
        self.stop_requested = False

    def _build_mode_switch(self):
        frame = ttk.Frame(self._scroll_root)
        frame.pack(fill="x", padx=10, pady=(0, 6))
        ttk.Label(frame, text="Mode:", style="Big.TLabel"
                  ).pack(side="left", padx=(0, 10))
        self.mode_var = tk.StringVar(value="manual")
        ttk.Radiobutton(frame, text="Manual", variable=self.mode_var,
                        value="manual", command=lambda: self._show_mode("manual")
                        ).pack(side="left", padx=4)
        ttk.Radiobutton(frame, text="Color mixing", variable=self.mode_var,
                        value="auto", command=lambda: self._show_mode("auto")
                        ).pack(side="left", padx=4)
        ttk.Radiobutton(frame, text="Solvent mixing", variable=self.mode_var,
                        value="solvent", command=lambda: self._show_mode("solvent")
                        ).pack(side="left", padx=4)
        if VISION_AVAILABLE:
            ttk.Radiobutton(frame, text="Camera", variable=self.mode_var,
                            value="camera", command=lambda: self._show_mode("camera")
                            ).pack(side="left", padx=4)

    def _build_mode_container(self):
        self.mode_container = ttk.Frame(self._scroll_root)
        self.mode_container.pack(fill="both", expand=True, padx=10, pady=6)
        self.manual_frame = ManualModeFrame(self.mode_container, self)
        self.auto_frame = AutoModeFrame(self.mode_container, self)
        self.solvent_frame = SolventMixingFrame(self.mode_container, self)
        if VISION_AVAILABLE:
            self.camera_frame = CameraFrame(self.mode_container, self)
        else:
            self.camera_frame = None

    def _show_mode(self, mode: str):
        for f in (self.manual_frame, self.auto_frame,
                  self.solvent_frame, self.camera_frame):
            if f is not None:
                f.pack_forget()
        if mode == "manual":
            self.manual_frame.pack(fill="both", expand=True)
            self.manual_frame.refresh_position_display()
        elif mode == "auto":
            self.auto_frame.pack(fill="both", expand=True)
            self.auto_frame.refresh_from_config()
        elif mode == "solvent":
            self.solvent_frame.pack(fill="both", expand=True)
            self.solvent_frame.refresh_from_config()
        elif mode == "camera" and self.camera_frame is not None:
            self.camera_frame.pack(fill="both", expand=True)
            self.camera_frame.on_show()

    # ========================================================
    # SERIAL
    # ========================================================
    def connect(self):
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
            self.ser = serial.Serial(PORT, BAUD, timeout=5)
            time.sleep(2)
            self.ser.reset_input_buffer()
            self.status.config(text=f"Connected to {PORT}", foreground="green")
            # Push speeds on connect so Arduino gets our stored config
            self.push_speeds_to_arduino()
        except Exception as e:
            self.ser = None
            self.status.config(text="Connection failed", foreground="red")
            messagebox.showerror("Connection error", str(e))

    def disconnect(self):
        if self.ser:
            try:
                if self.ser.is_open:
                    self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.status.config(text="Disconnected", foreground="gray")

    def ping(self):
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return
        try:
            self.ser.reset_input_buffer()
            self.ser.write(b"<?>")
            self.ser.flush()
            start = time.time()
            while time.time() - start < 5:
                if self.ser.in_waiting:
                    line = self.ser.readline().decode(errors="ignore").strip()
                    print("Arduino:", line)
                    if line == "<ready>":
                        self.status.config(text="Arduino READY", foreground="green")
                        return
                time.sleep(0.01)
            self.status.config(text="Ping timeout", foreground="red")
        except Exception as e:
            messagebox.showerror("Serial error", str(e))

    def push_speeds_to_arduino(self) -> None:
        """Send an <S ...> command to the Arduino with per-axis max speed and
        acceleration. Silent no-op if not connected."""
        if not self.ser or not self.ser.is_open:
            return
        # Send four separate commands, one per axis, so each axis can carry
        # its own acceleration value on the same line.
        for axis in ("X", "Y", "Z", "P"):
            speed = int(self.cfg.get(f"speed_{axis}", 4000))
            accel = int(self.cfg.get(f"accel_{axis}", 2000))
            cmd = f"S {axis}{speed} A{accel}"
            self._send_raw_and_wait_ok(cmd)

    def _send_raw_and_wait_ok(self, cmd: str) -> bool:
        """Send a command that is NOT a motion command (does not update
        position tracker). Used for speed configuration."""
        if not self.ser or not self.ser.is_open:
            return False
        try:
            self.ser.reset_input_buffer()
            self.ser.write(f"<{cmd}>".encode("utf-8"))
            self.ser.flush()
            return self._wait_for_ok()
        except Exception as e:
            print(f"Send failed for '{cmd}': {e}")
            return False


    # ========================================================
    # SOLENOID VALVE (via relay on Arduino D4)
    # ========================================================
    def valve_open(self) -> bool:
        """Open the solenoid valve (energize relay). Returns True on <ok>."""
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return False
        ok = self._send_raw_and_wait_ok("VALVE 1")
        if ok:
            self.valve_is_open = True
            self.status.config(text="Valve OPEN", foreground="blue")
            if hasattr(self, "solvent_frame") and self.solvent_frame is not None:
                self.solvent_frame.refresh_valve_indicator()
        else:
            self.status.config(text="Valve open command failed", foreground="red")
        return ok

    def valve_close(self) -> bool:
        """Close the solenoid valve (de-energize relay). Returns True on <ok>."""
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return False
        ok = self._send_raw_and_wait_ok("VALVE 0")
        if ok:
            self.valve_is_open = False
            self.status.config(text="Valve CLOSED", foreground="gray")
            if hasattr(self, "solvent_frame") and self.solvent_frame is not None:
                self.solvent_frame.refresh_valve_indicator()
        else:
            self.status.config(text="Valve close command failed", foreground="red")
        return ok

    # ========================================================
    # MOTION with axis limits
    # ========================================================
    def send_motion(self, cmd: str, enforce_limits: bool = True,
                    clamp_z_p: bool = False) -> bool:
        """Send one motion command; check axis limits before sending.

        enforce_limits: if True, refuse (or clamp) moves that would exit the
                        z/p limit window.
        clamp_z_p: if True, silently clamp Z/P deltas so the final position
                   stays inside the window. If False, refuse the move entirely
                   when it would exit the window.
        """
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return False

        # Parse command deltas and apply limits
        if enforce_limits:
            cmd = self._apply_limits_to_cmd(cmd, clamp=clamp_z_p)
            if cmd is None:
                return False   # refused

        full_cmd = f"<{cmd}>"
        print("Sending:", full_cmd)
        try:
            self.ser.reset_input_buffer()
            self.ser.write(full_cmd.encode("utf-8"))
            self.ser.flush()
            ok = self._wait_for_ok()
            if ok:
                self._apply_move_to_position(cmd)
                if hasattr(self, "manual_frame") and self.manual_frame is not None:
                    self.manual_frame.refresh_position_display()
            return ok
        except Exception as e:
            print("Serial error:", e)
            self.status.config(text="Serial communication error", foreground="red")
            messagebox.showerror("Serial error", str(e))
            return False

    def _apply_limits_to_cmd(self, cmd: str, clamp: bool) -> str | None:
        """Check the requested move against Z/P limits AND the XY boundary
        polygon (if calibration and boundary are set).

        - clamp=True: for Z/P adjust delta; for XY clamp target to boundary edge
        - clamp=False: refuse any move outside limits/boundary
        """
        parts = cmd.strip().split()
        if not parts or parts[0] != "M":
            return cmd
        head = parts[0]
        tokens = parts[1:]

        # ---- First pass: Z and P per-axis limits (unchanged from V7) ----
        out_tokens = []
        # Also remember requested X, Y deltas so we can do a 2D boundary check
        req_dx = 0
        req_dy = 0
        has_xy = False
        for token in tokens:
            if len(token) < 2:
                out_tokens.append(token); continue
            axis = token[0]
            try:
                delta = int(token[1:])
            except ValueError:
                out_tokens.append(token); continue

            if axis == "X":
                req_dx = delta
                has_xy = True
                out_tokens.append(token)   # will re-check below
                continue
            if axis == "Y":
                req_dy = delta
                has_xy = True
                out_tokens.append(token)   # will re-check below
                continue

            # Z or P per-axis limit check
            limits = axis_limits(self.cfg, axis) if axis in ("Z", "P") else None
            if limits is None:
                out_tokens.append(token)
                continue

            lo, hi = limits
            current = self.current_position[axis]
            target = current + delta
            if lo <= target <= hi:
                out_tokens.append(token)
                continue

            if clamp:
                new_target = max(lo, min(hi, target))
                new_delta = new_target - current
                if new_delta == 0:
                    self.status.config(
                        text=f"{axis}-axis at limit ({current}); move ignored",
                        foreground="orange")
                    continue
                out_tokens.append(f"{axis}{new_delta}")
                self.status.config(
                    text=f"{axis} move clamped: {delta:+d} -> {new_delta:+d}",
                    foreground="orange")
            else:
                messagebox.showerror(
                    "Move refused — out of range",
                    f"{axis}-axis move would exit the calibrated window.\n\n"
                    f"Current  {axis} = {current}\n"
                    f"Delta    = {delta:+d}  (target {target})\n"
                    f"Window   [{lo} … {hi}]"
                )
                return None

        # ---- Second pass: XY boundary polygon (V8) ----
        if has_xy and VISION_AVAILABLE and self.boundary is not None and self.boundary.is_valid:
            target_X = self.current_position["X"] + req_dx
            target_Y = self.current_position["Y"] + req_dy
            ok, new_X, new_Y, note = self.boundary.check_or_clamp_move(
                target_X, target_Y, clamp=clamp
            )
            if not ok:
                messagebox.showerror(
                    "Move refused — outside virtual boundary",
                    f"Target ({target_X}, {target_Y}) is outside the boundary polygon.\n\n"
                    f"{note}"
                )
                return None
            if note:
                # Boundary clamped the target: rewrite the X and Y tokens
                new_dx = new_X - self.current_position["X"]
                new_dy = new_Y - self.current_position["Y"]
                filtered = []
                for t in out_tokens:
                    if t.startswith("X") or t.startswith("Y"):
                        continue
                    filtered.append(t)
                if new_dx != 0:
                    filtered.append(f"X{new_dx}")
                if new_dy != 0:
                    filtered.append(f"Y{new_dy}")
                out_tokens = filtered
                self.status.config(
                    text=f"XY move clamped to boundary: ({req_dx:+d}, {req_dy:+d}) -> "
                         f"({new_dx:+d}, {new_dy:+d})",
                    foreground="orange")

        if not out_tokens:
            return None
        return head + " " + " ".join(out_tokens)

    def _apply_move_to_position(self, cmd: str):
        parts = cmd.strip().split()
        if not parts or parts[0] != "M":
            return
        for token in parts[1:]:
            if len(token) < 2:
                continue
            axis = token[0]
            if axis not in self.current_position:
                continue
            try:
                delta = int(token[1:])
            except ValueError:
                continue
            self.current_position[axis] += delta

    def _wait_for_ok(self) -> bool:
        start = time.time()
        while time.time() - start < COMMAND_TIMEOUT:
            try:
                if self.ser.in_waiting:
                    line = self.ser.readline().decode(errors="ignore").strip()
                    if line:
                        print("Arduino:", line)
                    if line == "<ok>":
                        return True
                    if line.startswith("<err"):
                        return False
                time.sleep(0.01)
                self.root.update()
            except Exception as e:
                print("Serial read error:", e)
                return False
        print(f"Timeout: no <ok> in {COMMAND_TIMEOUT}s.")
        return False

    # --------------------------------------------------------
    def move_axis_absolute(self, axis: str, target_step: int) -> bool:
        delta = target_step - self.current_position[axis]
        if delta == 0:
            return True
        # Auto-mode absolute moves refuse out-of-window moves.
        return self.send_motion(f"M {axis}{delta}", enforce_limits=True, clamp_z_p=False)

    def move_xy_synchronized(self, target_x_step: int, target_y_step: int) -> bool:
        dx = target_x_step - self.current_position["X"]
        dy = target_y_step - self.current_position["Y"]
        if dx == 0 and dy == 0:
            return True
        parts = []
        if dx != 0: parts.append(f"X{dx}")
        if dy != 0: parts.append(f"Y{dy}")
        # X/Y are unlimited, but we still parse through limit-checker (it will
        # pass through X and Y unchanged).
        return self.send_motion("M " + " ".join(parts),
                                enforce_limits=True, clamp_z_p=False)

    # ========================================================
    # VISION HELPERS (V8)
    # ========================================================
    def start_cameras(self) -> None:
        """Start whichever cameras aren't already running. Silent if OpenCV
        is missing. Head camera is skipped if its index is -1 or equals the
        overhead index (single-camera setup)."""
        if not VISION_AVAILABLE:
            return
        ov_idx = int(self.cfg.get("camera_overhead_index", 0))
        hd_idx = int(self.cfg.get("camera_head_index", -1))

        if self.camera_overhead is None:
            self.camera_overhead = CameraThread(ov_idx)
            if not self.camera_overhead.start():
                err = self.camera_overhead.last_error
                print(f"Overhead camera failed to start: {err}")
                self.camera_overhead = None

        # Only try the head camera if it has a distinct, non-negative index
        skip_head = (hd_idx < 0) or (hd_idx == ov_idx)
        if self.camera_head is None and not skip_head:
            self.camera_head = CameraThread(hd_idx)
            if not self.camera_head.start():
                err = self.camera_head.last_error
                print(f"Head camera failed to start: {err}")
                self.camera_head = None

    def stop_cameras(self) -> None:
        if self.camera_overhead is not None:
            self.camera_overhead.stop()
            self.camera_overhead = None
        if self.camera_head is not None:
            self.camera_head.stop()
            self.camera_head = None

    def save_vision_to_config(self) -> None:
        """Serialise current calibration and boundary into the persistent config."""
        if not VISION_AVAILABLE:
            return
        self.cfg["calibration"] = self.calibration.to_dict() if self.calibration.is_valid else None
        self.cfg["boundary"] = self.boundary.to_dict() if (self.boundary and self.boundary.is_valid) else None
        save_config(self.cfg)

    def go_home(self) -> None:
        """Jog X and Y to the boundary's home point. Z is raised to z_up first
        for safety (in case the user forgot to lift the head)."""
        if not VISION_AVAILABLE:
            messagebox.showinfo("Vision not available",
                                "Camera / vision features require OpenCV.")
            return
        if self.boundary is None or self.boundary.home_step is None:
            messagebox.showwarning(
                "No home point",
                "Set a home point first: on the Camera tab, click 'Set home' "
                "and then click a point inside the boundary polygon on the "
                "camera feed."
            )
            return
        if not self.ser or not self.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return

        # Safety: raise Z to z_up before moving in XY
        z_up = int(self.cfg.get("z_up", 0))
        if self.cfg.get("z_up", 0) != 0 or self.cfg.get("z_down", 0) != 0:
            self.move_axis_absolute("Z", z_up)

        hx, hy = self.boundary.home_step
        ok = self.move_xy_synchronized(hx, hy)
        if ok:
            self.status.config(text=f"Home reached ({hx}, {hy})", foreground="green")
        else:
            self.status.config(text="Go home failed", foreground="red")

    # --------------------------------------------------------
    def go_home_zero(self, silent: bool = False) -> bool:
        """Return all axes to tracked step position 0,0,0,0.

        This is the "consistent reference point" used after any
        non-manual task finishes successfully, and on app close.
        Order: P -> Z -> XY, so the plunger and head are at rest
        before the gantry travels.

        `silent=True` suppresses GUI popups and status updates;
        used during app shutdown so closing the window does not
        wait on a dialog.
        """
        if not self.ser or not self.ser.is_open:
            return False
        try:
            ok_p  = self.move_axis_absolute("P", 0)
            ok_z  = self.move_axis_absolute("Z", 0)
            ok_xy = self.move_xy_synchronized(0, 0)
            all_ok = bool(ok_p and ok_z and ok_xy)
            if not silent:
                if all_ok:
                    self.status.config(
                        text="Returned to home (0,0,0,0)",
                        foreground="green")
                else:
                    self.status.config(
                        text="Home-zero: some axes refused (check limits)",
                        foreground="orange")
            return all_ok
        except Exception as e:
            if not silent:
                print(f"go_home_zero error: {e}")
            return False


# ============================================================
# MANUAL MODE
# ============================================================

class ManualModeFrame(ttk.Frame):
    def __init__(self, parent, app: UCASApp):
        super().__init__(parent)
        self.app = app
        self.sequence: list[str] = []
        self.step_size = tk.IntVar(value=1000)

        pad = {"padx": 8, "pady": 6}

        row = 0
        ttk.Label(self, text="Step size:", style="Big.TLabel"
                  ).grid(row=row, column=0, **pad)
        ttk.Entry(self, textvariable=self.step_size, font=app.big_font, width=10
                  ).grid(row=row, column=1, **pad)
        ttk.Label(self, text="1 – 10000 steps", style="Normal.TLabel"
                  ).grid(row=row, column=2, columnspan=2, sticky="w")

        row = 1
        for axis in ["X", "Y", "Z", "P"]:
            ttk.Label(self, text=f"{axis} axis", style="Big.TLabel"
                      ).grid(row=row, column=0, **pad)
            ttk.Button(self, text="←  −",
                       command=lambda a=axis: self.add_move(a, -1),
                       style="Big.TButton", width=8).grid(row=row, column=1, **pad)
            ttk.Button(self, text="+  →",
                       command=lambda a=axis: self.add_move(a, 1),
                       style="Big.TButton", width=8).grid(row=row, column=2, **pad)

            if axis == "Z":
                cap = ttk.Frame(self)
                cap.grid(row=row, column=3, sticky="w", **pad)
                ttk.Button(cap, text="Capture as Z up",
                           command=lambda: self._capture_axis("z_up", "Z"), width=18
                           ).pack(side="left", padx=(0, 4))
                ttk.Button(cap, text="Capture as Z down",
                           command=lambda: self._capture_axis("z_down", "Z"), width=18
                           ).pack(side="left")
            elif axis == "P":
                cap = ttk.Frame(self)
                cap.grid(row=row, column=3, sticky="w", **pad)
                ttk.Button(cap, text="Capture as Pipette up",
                           command=lambda: self._capture_axis("pipette_up", "P"), width=22
                           ).pack(side="left", padx=(0, 4))
                ttk.Button(cap, text="Capture as Pipette down",
                           command=lambda: self._capture_axis("pipette_down", "P"), width=22
                           ).pack(side="left")
            row += 1

        # Position readout
        pos_frame = ttk.LabelFrame(self, text="Tracked position (raw motor steps)")
        pos_frame.grid(row=row, column=0, columnspan=4, sticky="ew", padx=8, pady=6)
        row += 1
        self.pos_labels: dict[str, ttk.Label] = {}
        for i, axis in enumerate(("X", "Y", "Z", "P")):
            ttk.Label(pos_frame, text=f"{axis}:", style="Big.TLabel"
                      ).grid(row=0, column=i * 2, padx=6, pady=4)
            lbl = ttk.Label(pos_frame, text="0", style="Big.TLabel",
                            foreground="blue", width=8)
            lbl.grid(row=0, column=i * 2 + 1, padx=6, pady=4, sticky="w")
            self.pos_labels[axis] = lbl
        ttk.Button(pos_frame, text="Zero all (set current as origin)",
                   command=self._zero_all_axes, style="Big.TButton"
                   ).grid(row=0, column=8, padx=10)

        # Sequence
        ttk.Label(self, text="Stored sequence:", style="Big.TLabel"
                  ).grid(row=row, column=0, sticky="nw", **pad)
        self.sequence_box = tk.Text(self, height=10, width=60, font=("Consolas", 13))
        self.sequence_box.grid(row=row, column=1, columnspan=4, **pad)
        self.sequence_box.tag_configure("running", background="yellow")
        self.sequence_box.tag_configure("done", foreground="gray")
        self.sequence_box.tag_configure("aborted", foreground="red")
        row += 1

        ttk.Button(self, text="START", command=self.run_sequence,
                   style="Big.TButton", width=12
                   ).grid(row=row, column=1, **pad)
        ttk.Button(self, text="Run Last", command=self.run_last,
                   style="Big.TButton", width=10
                   ).grid(row=row, column=2, **pad)
        ttk.Button(self, text="Clear", command=self.clear_sequence,
                   style="Big.TButton", width=10
                   ).grid(row=row, column=3, **pad)

    def refresh_position_display(self):
        for axis, lbl in self.pos_labels.items():
            lbl.config(text=str(self.app.current_position[axis]))

    def _zero_all_axes(self):
        for axis in ("X", "Y", "Z", "P"):
            self.app.current_position[axis] = 0
        self.refresh_position_display()
        self.app.status.config(text="Origin set at current position", foreground="green")

    def _capture_axis(self, cfg_key: str, axis: str):
        self.app.cfg[cfg_key] = self.app.current_position[axis]
        save_config(self.app.cfg)
        messagebox.showinfo("Captured", f"{cfg_key} = {self.app.cfg[cfg_key]} (steps)")

    def get_step_size(self):
        try:
            v = int(self.step_size.get())
            if v < 1 or v > 10000:
                raise ValueError
            return v
        except Exception:
            messagebox.showerror("Invalid step size", "Step size must be 1–10000.")
            return None

    def add_move(self, axis, direction):
        step = self.get_step_size()
        if step is None:
            return
        self.sequence.append(f"M {axis}{step * direction}")
        self.update_sequence_box()

    def update_sequence_box(self):
        self.sequence_box.delete("1.0", tk.END)
        for i, cmd in enumerate(self.sequence, start=1):
            self.sequence_box.insert(tk.END, f"{i:02d}: <{cmd}>\n")

    def clear_sequence(self):
        self.sequence.clear()
        self.update_sequence_box()
        self.app.status.config(text="Sequence cleared", foreground="gray")

    def run_sequence(self):
        if not self.sequence:
            messagebox.showinfo("No sequence", "No stored commands to run.")
            return
        if not self.app.ser or not self.app.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return

        self.app.clear_stop()
        self.app.status.config(text="Running sequence...", foreground="blue")
        self.app.root.update()

        for i, cmd in enumerate(self.sequence):
            if self.app.stop_requested:
                self._mark_aborted_from(i)
                self.app.status.config(text=f"STOPPED before command {i+1}. "
                                            f"{len(self.sequence) - i} discarded.",
                                       foreground="red")
                messagebox.showwarning("Force stopped",
                                       f"Sequence aborted.\n"
                                       f"{len(self.sequence) - i} command(s) discarded.")
                return

            self.sequence_box.tag_remove("running", "1.0", tk.END)
            ln = i + 1
            self.sequence_box.tag_add("running", f"{ln}.0", f"{ln}.end")
            self.sequence_box.see(f"{ln}.0")
            self.app.status.config(text=f"Running {i+1}/{len(self.sequence)}: <{cmd}>",
                                   foreground="blue")
            self.app.root.update()

            # Manual mode CLAMPS Z/P moves (silent) rather than refusing
            if not self.app.send_motion(cmd, enforce_limits=True, clamp_z_p=True):
                self.app.status.config(text=f"STOPPED at {i+1}: <{cmd}>", foreground="red")
                messagebox.showerror("Sequence stopped",
                                     f"Command {i+1} failed:\n\n<{cmd}>")
                return

            self.sequence_box.tag_remove("running", f"{ln}.0", f"{ln}.end")
            self.sequence_box.tag_add("done", f"{ln}.0", f"{ln}.end")

            if self.app.stop_requested and i + 1 < len(self.sequence):
                self._mark_aborted_from(i + 1)
                self.app.status.config(text=f"STOPPED after command {i+1}. "
                                            f"{len(self.sequence) - (i + 1)} discarded.",
                                       foreground="red")
                messagebox.showwarning("Force stopped",
                                       f"Sequence aborted after command {i+1}.\n"
                                       f"{len(self.sequence) - (i + 1)} command(s) discarded.")
                return

            time.sleep(DELAY)

        self.sequence_box.tag_remove("running", "1.0", tk.END)
        self.app.status.config(text="Sequence complete", foreground="green")

    def _mark_aborted_from(self, start_index: int):
        self.sequence_box.tag_remove("running", "1.0", tk.END)
        for j in range(start_index, len(self.sequence)):
            ln = j + 1
            self.sequence_box.tag_add("aborted", f"{ln}.0", f"{ln}.end")

    def run_last(self):
        if not self.sequence:
            messagebox.showinfo("No command", "No command stored yet.")
            return
        cmd = self.sequence[-1]
        self.app.clear_stop()
        self.app.status.config(text=f"Running: <{cmd}>", foreground="blue")
        self.app.root.update()
        ok = self.app.send_motion(cmd, enforce_limits=True, clamp_z_p=True)
        self.app.status.config(text="Last command complete" if ok else "Last command failed",
                               foreground="green" if ok else "red")


# ============================================================
# AUTOMATIC MODE
# ============================================================

class AutoModeFrame(ttk.Frame):
    def __init__(self, parent, app: UCASApp):
        super().__init__(parent)
        self.app = app

        self.target_input_var = tk.StringVar()
        self.resolved_hex_var = tk.StringVar(value="—")
        self.multiplier_var = tk.StringVar(value="1")
        self.current_recipe = None
        self.current_action_list: list[dict] = []

        pad = {"padx": 8, "pady": 6}

        left = ttk.Frame(self)
        left.grid(row=0, column=0, sticky="nw", padx=8, pady=8)

        ttk.Label(left, text="Target color:", style="Big.TLabel"
                  ).grid(row=0, column=0, sticky="w", **pad)
        self.hex_entry = ttk.Entry(left, textvariable=self.target_input_var,
                                   font=app.big_font, width=18)
        self.hex_entry.grid(row=0, column=1, sticky="w", **pad)
        self.hex_entry.bind("<KeyRelease>", lambda e: self._refresh_swatch())

        hint = ("Enter a hex code (#FF8B38) or a CSS color name."
                if WEBCOLORS_AVAILABLE else
                "Enter a hex code (#FF8B38). Install `webcolors` for name support.")
        ttk.Label(left, text=hint, style="Normal.TLabel", foreground="gray"
                  ).grid(row=1, column=0, columnspan=2, sticky="w", **pad)

        ttk.Label(left, text="Resolved:", style="Normal.TLabel"
                  ).grid(row=2, column=0, sticky="w", **pad)
        ttk.Label(left, textvariable=self.resolved_hex_var, style="Big.TLabel"
                  ).grid(row=2, column=1, sticky="w", **pad)

        ttk.Label(left, text="Recipe multiplier ×:", style="Big.TLabel"
                  ).grid(row=3, column=0, sticky="w", **pad)
        ttk.Entry(left, textvariable=self.multiplier_var, font=app.big_font, width=12
                  ).grid(row=3, column=1, sticky="w", **pad)

        ttk.Label(left, text="Target preview:", style="Normal.TLabel"
                  ).grid(row=4, column=0, sticky="w", **pad)
        self.swatch = tk.Canvas(left, width=140, height=60, bg="#ffffff",
                                highlightthickness=1, highlightbackground="black")
        self.swatch.grid(row=4, column=1, sticky="w", **pad)

        ttk.Button(left, text="Confirm target", command=self._on_confirm,
                   style="Big.TButton", width=16
                   ).grid(row=5, column=0, columnspan=2, sticky="w", **pad)
        self.start_btn = ttk.Button(left, text="START mixing", command=self._on_start,
                                    style="Big.TButton", width=16, state="disabled")
        self.start_btn.grid(row=6, column=0, columnspan=2, sticky="w", **pad)

        right = ttk.Frame(self)
        right.grid(row=0, column=1, sticky="nsew", padx=8, pady=8)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        ttk.Label(right, text="Computed recipe:", style="Big.TLabel").pack(anchor="w")
        self.recipe_box = tk.Text(right, height=7, width=64, font=("Consolas", 12))
        self.recipe_box.pack(fill="x", pady=4)

        ttk.Label(right, text="Planned actions:", style="Big.TLabel"
                  ).pack(anchor="w", pady=(8, 0))
        self.action_box = tk.Text(right, height=15, width=64, font=("Consolas", 12))
        self.action_box.pack(fill="both", expand=True, pady=4)
        self.action_box.tag_configure("running", background="yellow")
        self.action_box.tag_configure("done", foreground="gray")
        self.action_box.tag_configure("aborted", foreground="red")

        if not MIXER_AVAILABLE:
            self.recipe_box.insert(tk.END,
                f"⚠  mixer.py could not be imported.\n"
                f"Automatic mode is unavailable:\n\n  {MIXER_IMPORT_ERROR}\n\n"
                f"Manual mode still works.")
            self.hex_entry.configure(state="disabled")
            self.start_btn.configure(state="disabled")

    def refresh_from_config(self):
        pass

    def _refresh_swatch(self):
        hexcolor, err = resolve_color_input(self.target_input_var.get())
        if hexcolor:
            self.swatch.config(bg=hexcolor)
            self.resolved_hex_var.set(hexcolor)
        else:
            self.swatch.config(bg="#ffffff")
            self.resolved_hex_var.set("—")

    def _on_confirm(self):
        if not MIXER_AVAILABLE:
            messagebox.showerror("Mixer unavailable",
                                 f"mixer.py could not be imported:\n\n{MIXER_IMPORT_ERROR}")
            return

        # Resolve input to hex
        target, err = resolve_color_input(self.target_input_var.get())
        if err:
            messagebox.showwarning("Invalid color", err)
            self.start_btn.configure(state="disabled")
            return

        try:
            multiplier = int(self.multiplier_var.get())
            if multiplier < 1:
                raise ValueError
        except ValueError:
            messagebox.showwarning("Invalid multiplier",
                                   "Recipe multiplier must be a positive integer.")
            self.start_btn.configure(state="disabled")
            return

        self.resolved_hex_var.set(target)
        self._refresh_swatch()

        recipe = find_best_recipe(target)
        if recipe is None:
            messagebox.showerror("Recipe error", "Could not compute a recipe.")
            return
        self.current_recipe = recipe

        missing = []
        for color_name in recipe.colors:
            c = self.app.cfg["coordinates"].get(color_name, {})
            if c.get("X", 0) == 0 and c.get("Y", 0) == 0:
                missing.append(color_name)
        tgt = self.app.cfg["coordinates"].get("target", {})
        if tgt.get("X", 0) == 0 and tgt.get("Y", 0) == 0:
            missing.append("target")
        if missing:
            if not messagebox.askyesno(
                "Coordinates look unset",
                "These vials appear to have no coordinates:\n\n"
                + ", ".join(missing) + "\n\nContinue anyway?"):
                return

        # Warn if Z or pipette limits aren't set (auto mode uses their values
        # directly, and unlimited windows disable the safety check).
        z_lim = axis_limits(self.app.cfg, "Z")
        p_lim = axis_limits(self.app.cfg, "P")
        if z_lim is None or p_lim is None:
            missing_lims = []
            if z_lim is None: missing_lims.append("Z (z_up / z_down)")
            if p_lim is None: missing_lims.append("Pipette (pipette_up / pipette_down)")
            if not messagebox.askyesno(
                "Safety limits not set",
                "The following axes are not calibrated with min/max positions:\n\n"
                + "\n".join(missing_lims)
                + "\n\nWithout limits, out-of-range moves will NOT be caught.\n\n"
                  "Continue anyway?"):
                return

        fractions = recipe_to_fractions(recipe)
        total_cycles = sum(recipe.drops) * multiplier
        self.recipe_box.delete("1.0", tk.END)
        self.recipe_box.insert(tk.END, f"Target        : {target}\n")
        self.recipe_box.insert(tk.END, f"Predicted     : {recipe.predicted_hex}   (ΔE = {recipe.delta_e:.2f})\n")
        self.recipe_box.insert(tk.END, f"Multiplier    : ×{multiplier}\n")
        self.recipe_box.insert(tk.END, f"Total cycles  : {total_cycles} pipette actions\n\n")
        for key, (color, frac) in fractions.items():
            i = int(key.split()[1]) - 1
            cycles = recipe.drops[i] * multiplier
            self.recipe_box.insert(tk.END,
                f"{key}: {color:<10s} fraction={frac:.3f}  cycles={cycles}\n")

        self.current_action_list = self._build_action_plan(recipe, multiplier)
        self._refresh_action_box()
        self.start_btn.configure(state="normal")

    def _build_action_plan(self, recipe, multiplier: int) -> list[dict]:
        actions: list[dict] = []
        tgt = self.app.cfg["coordinates"]["target"]
        for color_idx, (color, base_drops) in enumerate(zip(recipe.colors, recipe.drops)):
            cycles = base_drops * multiplier
            src = self.app.cfg["coordinates"].get(color, {"X": 0, "Y": 0})
            for c in range(cycles):
                cycle_label = f"[color {color_idx+1}: {color}, cycle {c+1}/{cycles}]"
                actions.append({"kind": "aspirate",
                                "text": f"{cycle_label} Aspirate from {color}",
                                "src": src})
                actions.append({"kind": "dispense",
                                "text": f"{cycle_label} Dispense into target",
                                "tgt": tgt})
        return actions

    def _refresh_action_box(self):
        self.action_box.delete("1.0", tk.END)
        for i, act in enumerate(self.current_action_list, start=1):
            self.action_box.insert(tk.END, f"{i:03d}: {act['text']}\n")

    def _on_start(self):
        if not self.current_action_list:
            messagebox.showinfo("No plan", "Confirm a target first.")
            return
        if not self.app.ser or not self.app.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return

        self.app.clear_stop()
        self.start_btn.configure(state="disabled")
        self.app.status.config(text="AUTO: running mix", foreground="blue")
        self.app.root.update()

        try:
            for i, act in enumerate(self.current_action_list):
                if self.app.stop_requested:
                    self._mark_aborted_from(i)
                    self.app.status.config(
                        text=f"AUTO STOPPED before action {i+1}. "
                             f"{len(self.current_action_list) - i} discarded.",
                        foreground="red")
                    messagebox.showwarning("Force stopped",
                        f"Mixing aborted.\n"
                        f"{len(self.current_action_list) - i} action(s) discarded.")
                    self.start_btn.configure(state="normal")
                    return

                self.action_box.tag_remove("running", "1.0", tk.END)
                ln = i + 1
                self.action_box.tag_add("running", f"{ln}.0", f"{ln}.end")
                self.action_box.see(f"{ln}.0")
                self.app.status.config(
                    text=f"AUTO {i+1}/{len(self.current_action_list)}: {act['text']}",
                    foreground="blue")
                self.app.root.update()

                if act["kind"] == "aspirate":
                    ok = self._do_aspirate(act["src"])
                else:
                    ok = self._do_dispense(act["tgt"])

                if not ok:
                    if self.app.stop_requested:
                        self._mark_aborted_from(i)
                        self.app.status.config(
                            text=f"AUTO STOPPED during action {i+1}. "
                                 f"{len(self.current_action_list) - i} discarded.",
                            foreground="red")
                        messagebox.showwarning("Force stopped",
                            f"Mixing aborted during action {i+1}.")
                    else:
                        messagebox.showerror(
                            "Auto mix stopped",
                            f"Action {i+1} failed:\n\n{act['text']}")
                        self.app.status.config(text=f"AUTO STOPPED at {i+1}", foreground="red")
                    self.start_btn.configure(state="normal")
                    return

                self.action_box.tag_remove("running", f"{ln}.0", f"{ln}.end")
                self.action_box.tag_add("done", f"{ln}.0", f"{ln}.end")
        except Exception as e:
            messagebox.showerror("Auto mix error", str(e))
            self.app.status.config(text="AUTO error", foreground="red")
            self.start_btn.configure(state="normal")
            return

        self.app.status.config(text="AUTO complete", foreground="green")
        messagebox.showinfo("Mixing complete",
                            f"Mixing finished.\n\nTarget: {self.resolved_hex_var.get()}")
        self.app.go_home_zero()   # V14: return to reference position
        self.start_btn.configure(state="normal")

    def _mark_aborted_from(self, start_index: int):
        self.action_box.tag_remove("running", "1.0", tk.END)
        for j in range(start_index, len(self.current_action_list)):
            ln = j + 1
            self.action_box.tag_add("aborted", f"{ln}.0", f"{ln}.end")

    # --------------------------------------------------------
    def _coord_to_step_x(self, coord: int) -> int:
        return int(coord) * int(self.app.cfg["steps_per_coord_X"])
    def _coord_to_step_y(self, coord: int) -> int:
        return int(coord) * int(self.app.cfg["steps_per_coord_Y"])
    def _stop_check(self) -> bool:
        return self.app.stop_requested

    def _do_aspirate(self, src: dict) -> bool:
        x_step = self._coord_to_step_x(src["X"])
        y_step = self._coord_to_step_y(src["Y"])
        z_up = int(self.app.cfg["z_up"])
        z_down = int(self.app.cfg["z_down"])
        p_up = int(self.app.cfg["pipette_up"])
        p_down = int(self.app.cfg["pipette_down"])

        if not self.app.move_xy_synchronized(x_step, y_step): return False
        if self._stop_check(): return False
        time.sleep(DELAY)

        if not self.app.move_axis_absolute("Z", z_down): return False
        if self._stop_check(): return False
        time.sleep(DELAY)

        if not self.app.move_axis_absolute("P", p_down): return False
        if self._stop_check(): return False
        time.sleep(DELAY)
        if not self.app.move_axis_absolute("P", p_up): return False
        if self._stop_check(): return False
        time.sleep(DELAY)

        if not self.app.move_axis_absolute("Z", z_up): return False
        time.sleep(DELAY)
        return True

    def _do_dispense(self, tgt: dict) -> bool:
        x_step = self._coord_to_step_x(tgt["X"])
        y_step = self._coord_to_step_y(tgt["Y"])
        z_up = int(self.app.cfg["z_up"])
        z_down = int(self.app.cfg["z_down"])
        p_up = int(self.app.cfg["pipette_up"])
        p_down = int(self.app.cfg["pipette_down"])

        if not self.app.move_xy_synchronized(x_step, y_step): return False
        if self._stop_check(): return False
        time.sleep(DELAY)

        if not self.app.move_axis_absolute("Z", z_down): return False
        if self._stop_check(): return False
        time.sleep(DELAY)

        if not self.app.move_axis_absolute("P", p_down): return False
        if self._stop_check(): return False
        time.sleep(DELAY)

        if not self.app.move_axis_absolute("Z", z_up): return False
        if self._stop_check(): return False
        time.sleep(DELAY)

        if not self.app.move_axis_absolute("P", p_up): return False
        time.sleep(DELAY)
        return True


# ============================================================
# SOLVENT MIXING MODE (CO2 capture pipeline, V9)
# ============================================================

class SolventMixingFrame(ttk.Frame):
    """Mix N solvents at user-specified percentages into the target vial.
    Reuses the aspirate/dispense primitives from AutoModeFrame via the app."""

    def __init__(self, parent, app):
        super().__init__(parent)
        self.app = app
        self.percent_vars = []
        self.name_labels = []
        self.planned_cycles = []
        self.current_action_list = []
        # Batch state (V11)
        self.batch_recipes = []     # list of {"name","percents","notes"}
        self.batch_last_path = ""

        pad = {"padx": 8, "pady": 6}

        # ---- Left column: percentage table + summary ----
        left = ttk.LabelFrame(self, text="Mix recipe")
        left.grid(row=0, column=0, sticky="nw", padx=8, pady=8)

        ttk.Label(left, text="Slot", style="Big.TLabel"
                  ).grid(row=0, column=0, **pad)
        ttk.Label(left, text="Solvent", style="Big.TLabel"
                  ).grid(row=0, column=1, **pad)
        ttk.Label(left, text="Percent (%)", style="Big.TLabel"
                  ).grid(row=0, column=2, **pad)

        self._rows = []
        for i in range(8):
            slot_lbl = ttk.Label(left, text=f"solvent_{i+1}")
            slot_lbl.grid(row=i + 1, column=0, sticky="w", **pad)
            name_lbl = ttk.Label(left, text="", width=20)
            name_lbl.grid(row=i + 1, column=1, sticky="w", **pad)
            var = tk.StringVar(value="0")
            entry = ttk.Entry(left, textvariable=var, width=8, justify="right")
            entry.grid(row=i + 1, column=2, sticky="w", **pad)
            var.trace_add("write", lambda *a: self._refresh_total())
            self.percent_vars.append(var)
            self.name_labels.append(name_lbl)
            self._rows.append((slot_lbl, name_lbl, entry))

        self.total_lbl = ttk.Label(left, text="Total: 0.0 %",
                                   style="Big.TLabel", foreground="red")
        self.total_lbl.grid(row=10, column=0, columnspan=3, sticky="w", **pad)

        self.summary_lbl = ttk.Label(left, text="", style="Normal.TLabel",
                                     foreground="gray", justify="left")
        self.summary_lbl.grid(row=11, column=0, columnspan=3, sticky="w", **pad)

        ttk.Button(left, text="Compute plan", command=self._compute_plan,
                   style="Big.TButton", width=16
                   ).grid(row=12, column=0, columnspan=2, sticky="w", **pad)
        self.start_btn = ttk.Button(left, text="START mixing",
                                    command=self._on_start,
                                    style="Big.TButton", width=16,
                                    state="disabled")
        self.start_btn.grid(row=12, column=2, sticky="w", **pad)


        # ---- Solenoid valve controls (V10) ----
        ttk.Separator(left, orient="horizontal"
                      ).grid(row=13, column=0, columnspan=3,
                             sticky="ew", pady=(10, 4))
        ttk.Label(left, text="Solenoid valve (D4 relay)",
                  style="Big.TLabel"
                  ).grid(row=14, column=0, columnspan=3, sticky="w", **pad)

        valve_btns = ttk.Frame(left)
        valve_btns.grid(row=15, column=0, columnspan=3, sticky="w", **pad)

        ttk.Button(valve_btns, text="Open valve",
                   command=self._valve_open_clicked,
                   style="Big.TButton", width=12
                   ).pack(side="left", padx=(0, 6))
        ttk.Button(valve_btns, text="Close valve",
                   command=self._valve_close_clicked,
                   style="Big.TButton", width=12
                   ).pack(side="left")

        self.valve_state_lbl = ttk.Label(left, text="Valve: CLOSED",
                                         style="Big.TLabel",
                                         foreground="gray")
        self.valve_state_lbl.grid(row=16, column=0, columnspan=3,
                                  sticky="w", **pad)

        # ---- Batch processing (V11) ----
        ttk.Separator(left, orient="horizontal"
                      ).grid(row=17, column=0, columnspan=3,
                             sticky="ew", pady=(10, 4))
        ttk.Label(left, text="Batch (CSV)", style="Big.TLabel"
                  ).grid(row=18, column=0, columnspan=3, sticky="w", **pad)

        batch_btns = ttk.Frame(left)
        batch_btns.grid(row=19, column=0, columnspan=3, sticky="w", **pad)
        ttk.Button(batch_btns, text="Load batch CSV...",
                   command=self._load_batch_csv,
                   style="Big.TButton", width=16
                   ).pack(side="left", padx=(0, 6))
        self.batch_start_btn = ttk.Button(batch_btns, text="START batch",
                                          command=self._start_batch_mixing,
                                          style="Big.TButton", width=14,
                                          state="disabled")
        self.batch_start_btn.pack(side="left")

        self.batch_status_lbl = ttk.Label(left,
            text="Batch: no file loaded",
            style="Normal.TLabel", foreground="gray")
        self.batch_status_lbl.grid(row=20, column=0, columnspan=3,
                                   sticky="w", **pad)

        # ---- Bayesian optimization launcher (V12) ----
        ttk.Separator(left, orient="horizontal"
                      ).grid(row=21, column=0, columnspan=3,
                             sticky="ew", pady=(10, 4))
        ttk.Label(left, text="Bayesian optimization", style="Big.TLabel"
                  ).grid(row=22, column=0, columnspan=3, sticky="w", **pad)
        ttk.Button(left, text="Open BO window...",
                   command=self._open_bo_window,
                   style="Big.TButton", width=20
                   ).grid(row=23, column=0, columnspan=3, sticky="w", **pad)



        # ---- Right column: action plan ----
        right = ttk.Frame(self)
        right.grid(row=0, column=1, sticky="nsew", padx=8, pady=8)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        ttk.Label(right, text="Loaded batch recipes:", style="Big.TLabel"
                  ).pack(anchor="w")
        self.batch_box = tk.Text(right, height=8, width=70,
                                 font=("Consolas", 11))
        self.batch_box.pack(fill="x", pady=4)
        self.batch_box.tag_configure("current",
                                     background="#fff4a3")    # pale yellow
        self.batch_box.tag_configure("done", foreground="gray")

        ttk.Label(right, text="Planned actions:", style="Big.TLabel"
                  ).pack(anchor="w")
        self.action_box = tk.Text(right, height=18, width=70,
                                  font=("Consolas", 12))
        self.action_box.pack(fill="both", expand=True, pady=4)
        self.action_box.tag_configure("running", background="yellow")
        self.action_box.tag_configure("done", foreground="gray")
        self.action_box.tag_configure("aborted", foreground="red")

    # ---- Public ----
    def refresh_from_config(self):
        """Pull solvent count + names from config and show/hide rows."""
        n = int(self.app.cfg.get("n_solvents", 4))
        names = self.app.cfg.get("solvent_names", [])
        for i, (slot_lbl, name_lbl, entry) in enumerate(self._rows):
            if i < n:
                slot_lbl.grid()
                name_lbl.grid()
                entry.grid()
                name_lbl.config(
                    text=names[i] if i < len(names) else f"Solvent {i+1}")
            else:
                slot_lbl.grid_remove()
                name_lbl.grid_remove()
                entry.grid_remove()
        self._refresh_total()

    # ---- Validation & planning ----
    def _parse_percents(self):
        n = int(self.app.cfg.get("n_solvents", 4))
        out = []
        for i in range(n):
            try:
                v = float(self.percent_vars[i].get() or "0")
            except ValueError:
                return None
            if v < 0:
                return None
            out.append(v)
        return out

    def _refresh_total(self):
        pcts = self._parse_percents()
        if pcts is None:
            self.total_lbl.config(text="Total: - (invalid entry)",
                                  foreground="red")
            return
        total = sum(pcts)
        ok = abs(total - 100.0) < 0.01
        self.total_lbl.config(text=f"Total: {total:.2f} %",
                              foreground="green" if ok else "red")

    def _compute_plan(self):
        pcts = self._parse_percents()
        if pcts is None:
            messagebox.showwarning("Invalid percentages",
                "Each percentage must be a non-negative number.")
            return
        total = sum(pcts)
        if abs(total - 100.0) > 0.01:
            messagebox.showwarning("Total must be 100%",
                f"Current total is {total:.2f}%. Adjust percentages to sum to 100.")
            return

        target_vol = float(self.app.cfg["solvent_target_volume_ml"])
        vol_per_cycle = float(self.app.cfg["solvent_volume_per_cycle_ml"])
        if vol_per_cycle <= 0:
            messagebox.showerror("Bad calibration",
                "Volume per pipette cycle must be > 0 (Settings -> Solvent mixing).")
            return

        names = self.app.cfg.get("solvent_names", [])
        n = int(self.app.cfg["n_solvents"])

        cycles = []
        for i in range(n):
            vol_i = pcts[i] / 100.0 * target_vol
            c_i = int(round(vol_i / vol_per_cycle))
            cycles.append(c_i)
        self.planned_cycles = cycles
        actual_vol = sum(cycles) * vol_per_cycle

        warn = []
        for i, c in enumerate(cycles):
            if pcts[i] > 0 and c == 0:
                nm = names[i] if i < len(names) else f"Solvent {i+1}"
                warn.append(
                    f"solvent_{i+1} ({nm}): {pcts[i]}% rounds to 0 cycles - "
                    f"increase target volume or decrease vol/cycle")
        self.summary_lbl.config(
            text=(f"Nominal: {target_vol:.3f} mL | "
                  f"Actual (rounded): {actual_vol:.3f} mL\n"
                  + ("\n".join(warn) if warn else "")),
            foreground="orange" if warn else "gray")

        tgt = self.app.cfg["coordinates"].get("target", {"X": 0, "Y": 0})
        actions = []
        for i in range(n):
            if cycles[i] == 0:
                continue
            slot = f"solvent_{i+1}"
            src = self.app.cfg["coordinates"].get(slot, {"X": 0, "Y": 0})
            label_name = names[i] if i < len(names) else slot
            for c in range(cycles[i]):
                tag = f"[{slot} ({label_name}) cyc {c+1}/{cycles[i]}]"
                actions.append({"kind": "aspirate",
                                "text": f"{tag} Aspirate from {slot}",
                                "src": src})
                actions.append({"kind": "dispense",
                                "text": f"{tag} Dispense into target",
                                "tgt": tgt})
        self.current_action_list = actions

        self.action_box.delete("1.0", tk.END)
        self.action_box.insert(tk.END,
            f"Target vol  : {target_vol:.3f} mL (nominal)\n"
            f"Per cycle   : {vol_per_cycle:.3f} mL\n"
            f"Actual vol  : {actual_vol:.3f} mL  "
            f"({sum(cycles)} cycles)\n\n")
        for i in range(n):
            nm = names[i] if i < len(names) else f"Solvent {i+1}"
            self.action_box.insert(tk.END,
                f"  solvent_{i+1} ({nm:<16s}) "
                f"{pcts[i]:>5.1f}%  -> {cycles[i]} cycles\n")
        self._header_lines = 3 + 1 + n + 1 + 1   # for highlight offset
        self.action_box.insert(tk.END, "\n--- Planned actions ---\n")
        for i, a in enumerate(actions, 1):
            self.action_box.insert(tk.END, f"{i:03d}: {a['text']}\n")

        self.start_btn.configure(state="normal" if actions else "disabled")

    # ---- Execution ----
    def _on_start(self):
        """Single-recipe run (from manually entered percentages)."""
        if not self.current_action_list:
            messagebox.showinfo("No plan", "Compute a plan first.")
            return
        if not self.app.ser or not self.app.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return

        self.app.clear_stop()
        self.start_btn.configure(state="disabled")

        result = self._execute_actions(status_prefix="SOLVENT")

        self.start_btn.configure(state="normal")
        if result == "ok":
            self.app.status.config(text="SOLVENT complete", foreground="green")
            messagebox.showinfo("Mixing complete", "Solvent mixing finished.")
            self.app.go_home_zero()   # V14

    def _execute_actions(self, status_prefix="SOLVENT"):
        """Execute self.current_action_list. Returns one of:
          - "ok"       : all actions completed successfully
          - "stopped"  : FORCE STOP was requested
          - "failed"   : an action returned not-ok (hardware/limit error)
        Does NOT clear stop_requested — caller manages batch-level stop state.
        """
        aspirate = self.app.auto_frame._do_aspirate
        dispense = self.app.auto_frame._do_dispense
        offset = getattr(self, "_header_lines", 0)

        self.app.status.config(text=f"{status_prefix}: running mix",
                               foreground="blue")
        self.app.root.update()

        try:
            for i, act in enumerate(self.current_action_list):
                if self.app.stop_requested:
                    self._mark_aborted_from(i, offset)
                    self.app.status.config(
                        text=f"{status_prefix} STOPPED before action {i+1}",
                        foreground="red")
                    messagebox.showwarning("Force stopped",
                        f"Aborted. {len(self.current_action_list) - i} "
                        f"action(s) discarded.")
                    return "stopped"

                ln = offset + i + 1
                self.action_box.tag_remove("running", "1.0", tk.END)
                self.action_box.tag_add("running", f"{ln}.0", f"{ln}.end")
                self.action_box.see(f"{ln}.0")
                self.app.status.config(
                    text=f"{status_prefix} {i+1}/{len(self.current_action_list)}: "
                         f"{act['text']}",
                    foreground="blue")
                self.app.root.update()

                ok = (aspirate(act["src"]) if act["kind"] == "aspirate"
                      else dispense(act["tgt"]))

                if not ok:
                    if self.app.stop_requested:
                        self._mark_aborted_from(i, offset)
                        self.app.status.config(
                            text=f"{status_prefix} STOPPED during action {i+1}",
                            foreground="red")
                        return "stopped"
                    messagebox.showerror("Solvent mix stopped",
                        f"Action {i+1} failed:\n\n{act['text']}")
                    self.app.status.config(
                        text=f"{status_prefix} STOPPED at {i+1}",
                        foreground="red")
                    return "failed"

                self.action_box.tag_remove("running", f"{ln}.0", f"{ln}.end")
                self.action_box.tag_add("done", f"{ln}.0", f"{ln}.end")
        except Exception as e:
            messagebox.showerror("Solvent mix error", str(e))
            self.app.status.config(text=f"{status_prefix} error", foreground="red")
            return "failed"
        return "ok"

    def _mark_aborted_from(self, action_index, offset):
        self.action_box.tag_remove("running", "1.0", tk.END)
        for j in range(action_index, len(self.current_action_list)):
            ln = offset + j + 1
            self.action_box.tag_add("aborted", f"{ln}.0", f"{ln}.end")

    # ---- Solenoid valve (V10) ----
    def _valve_open_clicked(self):
        self.app.valve_open()

    def _valve_close_clicked(self):
        self.app.valve_close()


    # ---- Batch processing (V11) ----
    def _load_batch_csv(self):
        """Open file dialog, parse CSV, display recipes."""
        path = filedialog.askopenfilename(
            title="Load solvent batch CSV",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialfile=self.batch_last_path or "",
        )
        if not path:
            return
        recipes, errors = self._parse_batch_csv(path)
        if errors:
            messagebox.showwarning("Some rows skipped",
                f"Skipped {len(errors)} row(s):\n\n"
                + "\n".join(errors[:12]))
        if not recipes:
            messagebox.showinfo("No recipes", "No valid recipes in this CSV.")
            self.batch_recipes = []
            self.batch_start_btn.configure(state="disabled")
            self.batch_status_lbl.config(
                text="Batch: 0 recipes loaded", foreground="red")
            self._refresh_batch_display()
            return
        self.batch_recipes = recipes
        self.batch_last_path = path
        self.batch_status_lbl.config(
            text=f"Batch: {len(recipes)} recipes loaded ({Path(path).name})",
            foreground="green")
        self.batch_start_btn.configure(state="normal")
        self._refresh_batch_display()

    def _parse_batch_csv(self, path):
        """Parse CSV, return (valid_recipes, error_messages).

        Expected columns (case-insensitive, extras ignored):
          recipe_name (or "name")
          solvent_1 .. solvent_8  (missing columns treated as 0)
          notes  (optional)

        Each row's solvent percentages must sum to 100 +/- 0.01.
        """
        recipes = []
        errors = []
        try:
            with open(path, "r", encoding="utf-8-sig", newline="") as f:
                reader = csv.DictReader(f)
                # Normalize field names to lowercase for lookup
                fieldmap = {k.lower().strip(): k for k in (reader.fieldnames or [])}
                name_key = fieldmap.get("recipe_name") or fieldmap.get("name")
                notes_key = fieldmap.get("notes")
                for row_num, row in enumerate(reader, start=2):
                    name = ""
                    if name_key:
                        name = (row.get(name_key) or "").strip()
                    if not name:
                        name = f"R{row_num-1:03d}"
                    percents = [0.0] * 8
                    for i in range(8):
                        key = fieldmap.get(f"solvent_{i+1}")
                        if key is None:
                            continue
                        raw = (row.get(key) or "").strip()
                        if not raw:
                            continue
                        try:
                            percents[i] = float(raw)
                        except ValueError:
                            errors.append(f"Row {row_num} ({name}): "
                                          f"bad number in solvent_{i+1}={raw!r}")
                            break
                    else:
                        if any(p < 0 for p in percents):
                            errors.append(f"Row {row_num} ({name}): negative percentage")
                            continue
                        total = sum(percents)
                        if abs(total - 100.0) > 0.01:
                            errors.append(f"Row {row_num} ({name}): "
                                          f"total={total:.2f}% (must be 100)")
                            continue
                        notes = ""
                        if notes_key:
                            notes = (row.get(notes_key) or "").strip()
                        recipes.append({"name": name,
                                        "percents": percents,
                                        "notes": notes})
        except Exception as e:
            errors.append(f"CSV read error: {e}")
        return recipes, errors

    def _refresh_batch_display(self):
        self.batch_box.delete("1.0", tk.END)
        if not self.batch_recipes:
            self.batch_box.insert(tk.END, "(no recipes loaded)\n")
            return
        self.batch_box.insert(tk.END,
            f"{len(self.batch_recipes)} recipes:\n\n")
        for i, r in enumerate(self.batch_recipes, 1):
            pct_bits = [f"s{j+1}:{p:.1f}%"
                        for j, p in enumerate(r["percents"]) if p > 0]
            line = f"{i:03d}  {r['name']:<15s}  " + " | ".join(pct_bits)
            if r.get("notes"):
                line += f"   [{r['notes']}]"
            self.batch_box.insert(tk.END, line + "\n")

    def _highlight_batch_recipe(self, idx):
        """Highlight the recipe currently being run (idx = 0-based)."""
        self.batch_box.tag_remove("current", "1.0", tk.END)
        # +3 to skip the "N recipes:" + blank header lines we wrote above
        header_lines = 3
        ln = header_lines + idx
        self.batch_box.tag_add("current", f"{ln}.0", f"{ln}.end")
        self.batch_box.see(f"{ln}.0")

    def _mark_batch_done(self, idx):
        self.batch_box.tag_remove("current",
                                  f"{3 + idx}.0", f"{3 + idx}.end")
        self.batch_box.tag_add("done",
                               f"{3 + idx}.0", f"{3 + idx}.end")

    def _start_batch_mixing(self):
        """Run every loaded recipe sequentially, pausing between for vial swap."""
        if not self.batch_recipes:
            return
        if not self.app.ser or not self.app.ser.is_open:
            messagebox.showwarning("Not connected",
                                   "Connect to Arduino first.")
            return
        if not messagebox.askyesno("Start batch",
            f"Run {len(self.batch_recipes)} recipes in sequence?\n\n"
            f"The app will PAUSE between recipes so you can swap the\n"
            f"target vial (manually or via the robotic arm).\n\n"
            f"Use FORCE STOP to abort between actions."):
            return

        self.app.clear_stop()
        self.batch_start_btn.configure(state="disabled")
        self.start_btn.configure(state="disabled")

        total = len(self.batch_recipes)
        try:
            for i, recipe in enumerate(self.batch_recipes):
                if self.app.stop_requested:
                    messagebox.showwarning("Batch stopped",
                        f"Batch aborted before recipe {i+1}/{total}.")
                    return

                self._highlight_batch_recipe(i)
                self.app.status.config(
                    text=f"BATCH {i+1}/{total}: '{recipe['name']}'",
                    foreground="blue")
                self.app.root.update()

                # Fill entries so the user sees the current recipe
                for j in range(8):
                    self.percent_vars[j].set(f"{recipe['percents'][j]:g}")

                # Compute the plan (populates self.current_action_list)
                self._compute_plan()
                if not self.current_action_list:
                    messagebox.showwarning("Empty plan",
                        f"Recipe '{recipe['name']}' produced no actions. "
                        f"Skipping.")
                    continue

                # Execute
                result = self._execute_actions(
                    status_prefix=f"BATCH {i+1}/{total}")
                if result != "ok":
                    # Stopped or failed — _execute_actions already notified
                    return

                self._mark_batch_done(i)

                # Pause for user to swap target vial (except after last)
                if i < total - 1:
                    nxt = self.batch_recipes[i + 1]["name"]
                    if not messagebox.askokcancel(
                        f"Recipe {i+1}/{total} done",
                        f"'{recipe['name']}' finished.\n\n"
                        f"Prepare the target vial for the next recipe:\n"
                        f"    '{nxt}'\n\n"
                        f"Click OK to proceed, Cancel to stop the batch."):
                        messagebox.showinfo("Batch paused",
                            f"Batch stopped by user after {i+1}/{total}.")
                        return

            self.app.status.config(text=f"BATCH complete ({total} recipes)",
                                   foreground="green")
            messagebox.showinfo("Batch complete",
                                f"All {total} recipes finished.")
            self.app.go_home_zero()   # V14
        finally:
            self.batch_start_btn.configure(state="normal")
            self.start_btn.configure(state="normal")


    # ---- Bayesian optimization window (V12) ----
    def _open_bo_window(self):
        """Open (or focus) the Bayesian optimization window."""
        existing = getattr(self, "_bo_window", None)
        if existing is not None and tk.Toplevel.winfo_exists(existing):
            existing.lift()
            existing.focus_set()
            return
        self._bo_window = BayesianOptimizationWindow(self.app.root, self.app, self)

    def mix_composition(self, composition):
        """Fill percent entries from a {slot_str: percent} dict, compute the
        plan, and execute it. Returns the result string from _execute_actions:
        'ok', 'stopped', or 'failed'. Used by BO to run a single sample.
        """
        # Fill percent entries
        for i in range(8):
            key = str(i + 1)
            self.percent_vars[i].set(f"{composition.get(key, 0.0):g}")
        self._refresh_total()
        self._compute_plan()
        if not self.current_action_list:
            messagebox.showwarning("Empty plan",
                "Composition produced no actions (all 0 or all-rounds-to-0).")
            return "failed"
        return self._execute_actions(status_prefix="BO")

    def refresh_valve_indicator(self):
        """Called by UCASApp after a successful valve command."""
        if self.app.valve_is_open:
            self.valve_state_lbl.config(text="Valve: OPEN",
                                        foreground="blue")
        else:
            self.valve_state_lbl.config(text="Valve: CLOSED",
                                        foreground="gray")


# ============================================================
# BAYESIAN OPTIMIZATION (V12)
# ============================================================

class SolventBOController:
    """Wraps skopt.Optimizer, keeps sample history, persists to JSON.

    State model
    -----------
    Each sample is a dict:
      {
        "id": int,
        "composition": {slot_str: percent},   # includes water slot
        "source": "random" | "bo",
        "status": "pending" | "mixed" | "recorded",
        "initial_mass": float | None,
        "final_mass":   float | None,
        "co2_loading":  float | None,   # (final-initial)/initial
        "timestamp_suggested": iso str,
        "timestamp_recorded":  iso str | None,
        "_x": [float, ...],             # original skopt-x for tell()
      }
    """

    def __init__(self, app):
        self.app = app
        self.samples = []
        self.optimizer = None
        self.non_water_slots = []
        self._refresh_params_from_cfg()

    # ---- parameters ----
    def _refresh_params_from_cfg(self):
        cfg = self.app.cfg
        self.water_slot = int(cfg.get("bo_water_slot", 3))
        self.n_initial  = int(cfg.get("bo_n_initial_samples", 5))
        self.acq_func   = cfg.get("bo_acquisition", "EI")
        self.seed       = int(cfg.get("bo_random_state", 42))
        self.max_conc   = dict(cfg.get("bo_max_concentration", {}))
        self.n_solvents = int(cfg.get("n_solvents", 4))

    def _history_path(self):
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.join(here, self.app.cfg.get(
            "bo_history_file", "ucas_bo_history.json"))

    # ---- optimizer ----
    def _init_optimizer(self):
        if not SKOPT_AVAILABLE:
            return False
        self.non_water_slots = [
            s for s in range(1, self.n_solvents + 1)
            if s != self.water_slot
               and float(self.max_conc.get(str(s), 0.0)) > 0.0
        ]
        if not self.non_water_slots:
            return False
        dims = [_SkReal(0.0, float(self.max_conc[str(s)]), name=f"s{s}")
                for s in self.non_water_slots]
        self.optimizer = _SkOptimizer(
            dims,
            acq_func=self.acq_func,
            random_state=self.seed,
            n_initial_points=self.n_initial,
        )
        return True

    def _x_to_composition(self, x):
        """Scale x so sum <= 100, water fills remainder."""
        comp = {str(s): 0.0 for s in range(1, 9)}
        total = float(sum(x))
        if total > 100.0:
            scale = 100.0 / total
            scaled = [v * scale for v in x]
            total = 100.0
        else:
            scaled = list(x)
        for slot, v in zip(self.non_water_slots, scaled):
            comp[str(slot)] = v
        comp[str(self.water_slot)] = 100.0 - total
        return comp, scaled

    # ---- lifecycle ----
    def new_run(self):
        """Discard history and (re)initialize optimizer."""
        self.samples = []
        self._refresh_params_from_cfg()
        if not self._init_optimizer():
            return False
        return True

    def suggest(self):
        """Ask the optimizer for the next composition and append to history."""
        if self.optimizer is None:
            if not self._init_optimizer():
                return None
        x = self.optimizer.ask()
        comp, _scaled = self._x_to_composition(x)
        src = "random" if len(self.samples) < self.n_initial else "bo"
        sample = {
            "id": len(self.samples) + 1,
            "composition": comp,
            "source": src,
            "status": "pending",
            "initial_mass": None,
            "final_mass": None,
            "co2_loading": None,
            "timestamp_suggested": datetime.now().isoformat(timespec="seconds"),
            "timestamp_recorded": None,
            "_x": list(x),
        }
        self.samples.append(sample)
        return sample

    def mark_mixed(self, sample_id):
        s = self._find(sample_id)
        if s is not None and s["status"] == "pending":
            s["status"] = "mixed"

    # Molecular weight of CO2 (g/mol) — fixed physical constant.
    MW_CO2 = 44.01

    def record_mass(self, sample_id, initial_mass, final_mass):
        """Store masses and compute alpha = mol CO2 / mol solvent (water
        excluded). Raises ValueError if masses are invalid or the sample's
        non-water solvent content resolves to zero moles.
        """
        s = self._find(sample_id)
        if s is None:
            return None
        if initial_mass <= 0:
            raise ValueError("initial_mass must be > 0")
        # Negative delta allowed (evaporation, measurement noise); the GP
        # will see it as a bad outcome.
        delta_mass = float(final_mass) - float(initial_mass)
        mol_co2 = delta_mass / self.MW_CO2

        # Moles of non-water solvent present in the initial sample.
        mw_cfg = self.app.cfg.get("solvent_molecular_weight", {}) or {}
        water_slot_str = str(self.water_slot)
        composition = s["composition"]
        mol_solvent = 0.0
        for slot_str, pct in composition.items():
            if slot_str == water_slot_str:
                continue
            if pct is None or pct <= 0:
                continue
            try:
                mw = float(mw_cfg.get(slot_str, 0))
            except (ValueError, TypeError):
                mw = 0.0
            if mw <= 0:
                continue
            # Assume well-mixed solution: mass of component i in the
            # weighed sample = initial_mass * (mass_fraction_i).
            # With composition in wt% this is initial_mass * pct / 100.
            mass_i = float(initial_mass) * float(pct) / 100.0
            mol_solvent += mass_i / mw

        if mol_solvent <= 0:
            raise ValueError(
                "Non-water solvent moles in this sample are 0.\n"
                "Check that at least one non-water slot has a non-zero "
                "composition and MW > 0.")

        alpha = mol_co2 / mol_solvent
        s["initial_mass"] = float(initial_mass)
        s["final_mass"] = float(final_mass)
        s["co2_mass_gain_g"] = delta_mass       # kept for reference
        s["mol_solvent"] = mol_solvent          # kept for reference
        s["co2_loading"] = alpha                # the BO objective
        s["status"] = "recorded"
        s["timestamp_recorded"] = datetime.now().isoformat(timespec="seconds")
        if self.optimizer is not None and "_x" in s:
            self.optimizer.tell(s["_x"], -float(alpha))
        return s

    def _find(self, sample_id):
        for s in self.samples:
            if s["id"] == sample_id:
                return s
        return None

    # ---- persistence ----
    def save(self):
        path = self._history_path()
        payload = {
            "run_id": self.samples[0]["timestamp_suggested"] if self.samples else "",
            "water_slot": self.water_slot,
            "n_initial": self.n_initial,
            "acquisition": self.acq_func,
            "random_state": self.seed,
            "max_concentration": self.max_conc,
            "non_water_slots": self.non_water_slots,
            "samples": self.samples,
        }
        with open(path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2)

    def load(self):
        """Load history from disk. Returns True if a valid file was loaded.
        Replays all recorded samples into a fresh optimizer so the GP state
        matches what's on disk."""
        path = self._history_path()
        if not os.path.exists(path):
            return False
        try:
            with open(path, "r", encoding="utf-8") as f:
                payload = json.load(f)
        except Exception as e:
            print(f"BO history load failed: {e}")
            return False
        self.samples = payload.get("samples", [])
        self.non_water_slots = payload.get("non_water_slots", []) or []
        self._refresh_params_from_cfg()
        if SKOPT_AVAILABLE and self.non_water_slots:
            dims = [_SkReal(0.0, float(self.max_conc[str(s)]), name=f"s{s}")
                    for s in self.non_water_slots]
            self.optimizer = _SkOptimizer(
                dims, acq_func=self.acq_func,
                random_state=self.seed, n_initial_points=self.n_initial)
            # Replay recorded samples
            for s in self.samples:
                if s.get("status") == "recorded" and "_x" in s \
                        and s.get("co2_loading") is not None:
                    try:
                        self.optimizer.tell(s["_x"], -float(s["co2_loading"]))
                    except Exception as e:
                        print(f"Replay tell() failed for sample {s.get('id')}: {e}")
        return True


# ============================================================

class BayesianOptimizationWindow(tk.Toplevel):
    """Dedicated window for the BO workflow. Non-modal; one instance per app."""

    COLS = ("id", "src", "composition", "init", "final", "loading", "status")

    def __init__(self, parent, app, solvent_frame):
        super().__init__(parent)
        self.title("Bayesian optimization — CO2 solvent screening")
        self.app = app
        self.solvent_frame = solvent_frame
        self.bo = SolventBOController(app)
        # Try to resume previous run
        loaded = self.bo.load()

        self.geometry("1050x700")

        pad = {"padx": 6, "pady": 4}

        # ---- Toolbar ----
        bar = ttk.Frame(self)
        bar.pack(fill="x", padx=8, pady=6)
        ttk.Button(bar, text="New run", command=self._new_run, width=12
                   ).pack(side="left", padx=4)
        ttk.Button(bar, text="Suggest next", command=self._suggest_next, width=14
                   ).pack(side="left", padx=4)
        ttk.Button(bar, text="Mix selected", command=self._mix_selected, width=14
                   ).pack(side="left", padx=4)
        ttk.Button(bar, text="Save history", command=self._save_history, width=14
                   ).pack(side="left", padx=4)
        ttk.Button(bar, text="Reload settings", command=self._reload_settings,
                   width=16).pack(side="left", padx=4)

        self.status_lbl = ttk.Label(bar, text="", foreground="blue")
        self.status_lbl.pack(side="left", padx=12)

        if not SKOPT_AVAILABLE:
            ttk.Label(self,
                text=("scikit-optimize is NOT installed — BO is disabled.\n"
                      "Install with: pip install scikit-optimize\n"
                      f"Error: {SKOPT_IMPORT_ERROR}"),
                foreground="red", justify="left"
                ).pack(fill="x", padx=8, pady=8)

        # ---- Sample table ----
        table_frame = ttk.Frame(self)
        table_frame.pack(fill="both", expand=True, padx=8, pady=6)

        self.tree = ttk.Treeview(table_frame, columns=self.COLS,
                                 show="headings", height=14)
        vsb = ttk.Scrollbar(table_frame, orient="vertical",
                            command=self.tree.yview)
        self.tree.configure(yscrollcommand=vsb.set)

        self.tree.heading("id", text="#")
        self.tree.heading("src", text="Source")
        self.tree.heading("composition", text="Composition (slot:%)")
        self.tree.heading("init", text="Initial (g)")
        self.tree.heading("final", text="Final (g)")
        self.tree.heading("loading", text="alpha (mol/mol)")
        self.tree.heading("status", text="Status")

        self.tree.column("id", width=40, anchor="center")
        self.tree.column("src", width=70, anchor="center")
        self.tree.column("composition", width=380, anchor="w")
        self.tree.column("init", width=80, anchor="e")
        self.tree.column("final", width=80, anchor="e")
        self.tree.column("loading", width=90, anchor="e")
        self.tree.column("status", width=80, anchor="center")

        self.tree.pack(side="left", fill="both", expand=True)
        vsb.pack(side="right", fill="y")
        self.tree.bind("<<TreeviewSelect>>", self._on_select)

        # ---- Mass entry form ----
        form = ttk.LabelFrame(self, text="Selected sample")
        form.pack(fill="x", padx=8, pady=6)

        self.sel_id_lbl = ttk.Label(form, text="(no selection)",
                                    font=("Arial", 12, "bold"))
        self.sel_id_lbl.grid(row=0, column=0, columnspan=6, sticky="w", **pad)

        self.sel_comp_lbl = ttk.Label(form, text="", foreground="gray")
        self.sel_comp_lbl.grid(row=1, column=0, columnspan=6, sticky="w", **pad)

        ttk.Label(form, text="Initial mass (g):"
                  ).grid(row=2, column=0, sticky="e", **pad)
        self.init_entry = ttk.Entry(form, width=12, justify="right")
        self.init_entry.grid(row=2, column=1, sticky="w", **pad)

        ttk.Label(form, text="Final mass (g):"
                  ).grid(row=2, column=2, sticky="e", **pad)
        self.final_entry = ttk.Entry(form, width=12, justify="right")
        self.final_entry.grid(row=2, column=3, sticky="w", **pad)

        ttk.Button(form, text="Record masses",
                   command=self._record_masses, width=16
                   ).grid(row=2, column=4, **pad)
        ttk.Button(form, text="Delete selected",
                   command=self._delete_selected, width=16
                   ).grid(row=2, column=5, **pad)

        # ---- Bottom status ----
        self.summary_lbl = ttk.Label(self, text="", foreground="gray")
        self.summary_lbl.pack(fill="x", padx=12, pady=(0, 6))

        self._refresh_table()
        self._refresh_summary()
        if loaded:
            self._set_status(
                f"Loaded existing history: {len(self.bo.samples)} samples",
                "green")

    # ---- UI helpers ----
    def _set_status(self, msg, color="blue"):
        self.status_lbl.config(text=msg, foreground=color)

    def _compose_text(self, comp):
        names = self.app.cfg.get("solvent_names", [])
        parts = []
        for i in range(8):
            p = comp.get(str(i + 1), 0.0)
            if p > 0.001:
                nm = names[i] if i < len(names) else f"s{i+1}"
                parts.append(f"{nm}:{p:.1f}%")
        return "  ".join(parts)

    def _refresh_table(self):
        for item in self.tree.get_children():
            self.tree.delete(item)
        for s in self.bo.samples:
            self.tree.insert("", "end", iid=str(s["id"]), values=(
                s["id"],
                s.get("source", "?"),
                self._compose_text(s["composition"]),
                f"{s['initial_mass']:.4f}" if s.get("initial_mass") is not None else "--",
                f"{s['final_mass']:.4f}"   if s.get("final_mass")   is not None else "--",
                f"{s['co2_loading']:.5f}"  if s.get("co2_loading")  is not None else "--",
                s.get("status", "?"),
            ))

    def _refresh_summary(self):
        n = len(self.bo.samples)
        rec = sum(1 for s in self.bo.samples if s.get("status") == "recorded")
        pend = n - rec
        if n > 0:
            best = max((s for s in self.bo.samples
                        if s.get("co2_loading") is not None),
                       key=lambda s: s["co2_loading"], default=None)
        else:
            best = None
        txt = (f"Total {n}  |  recorded {rec}  |  pending {pend}"
               f"  |  water slot = {self.bo.water_slot}  "
               f"({self.app.cfg.get('solvent_names', [''])[self.bo.water_slot-1] if self.bo.water_slot <= len(self.app.cfg.get('solvent_names', [])) else '?'})"
               f"  |  initial pool size = {self.bo.n_initial}"
               f"  |  acq = {self.bo.acq_func}")
        if best is not None:
            txt += (f"\nBest so far: sample #{best['id']}  "
                    f"alpha = {best['co2_loading']:.4f} mol/mol  "
                    f"[{self._compose_text(best['composition'])}]")
        self.summary_lbl.config(text=txt)

    # ---- Row selection ----
    def _get_selected_sample(self):
        sel = self.tree.selection()
        if not sel:
            return None
        sid = int(sel[0])
        return self.bo._find(sid)

    def _on_select(self, event=None):
        s = self._get_selected_sample()
        if s is None:
            self.sel_id_lbl.config(text="(no selection)")
            self.sel_comp_lbl.config(text="")
            self.init_entry.delete(0, tk.END)
            self.final_entry.delete(0, tk.END)
            return
        self.sel_id_lbl.config(
            text=f"Sample #{s['id']}  [{s.get('source', '?')}]  "
                 f"status: {s.get('status', '?')}")
        self.sel_comp_lbl.config(text=self._compose_text(s["composition"]))
        self.init_entry.delete(0, tk.END)
        self.final_entry.delete(0, tk.END)
        if s.get("initial_mass") is not None:
            self.init_entry.insert(0, str(s["initial_mass"]))
        if s.get("final_mass") is not None:
            self.final_entry.insert(0, str(s["final_mass"]))

    # ---- Toolbar actions ----
    def _new_run(self):
        if self.bo.samples:
            if not messagebox.askyesno("Start new BO run?",
                f"This DISCARDS the current history ({len(self.bo.samples)} samples).\n"
                f"Make sure you've saved or backed up the JSON file first.\n\n"
                f"Proceed?"):
                return
        if not SKOPT_AVAILABLE:
            messagebox.showerror("scikit-optimize missing",
                f"Install with: pip install scikit-optimize\n\n{SKOPT_IMPORT_ERROR}")
            return
        if not self.bo.new_run():
            messagebox.showerror("BO init failed",
                "Could not initialize optimizer. Check that at least one\n"
                "non-water solvent has a non-zero max concentration.")
            return
        # Immediately generate the initial pool of random samples
        for _ in range(self.bo.n_initial):
            self.bo.suggest()
        self.bo.save()
        self._refresh_table()
        self._refresh_summary()
        self._set_status(f"New run started with {self.bo.n_initial} initial samples",
                         "green")

    def _suggest_next(self):
        if not SKOPT_AVAILABLE:
            messagebox.showerror("scikit-optimize missing",
                "Install with: pip install scikit-optimize")
            return
        if not self.bo.samples:
            if not messagebox.askyesno("No run yet",
                "No samples exist. Start a new run (generates initial pool)?"):
                return
            self._new_run()
            return
        # Require all pending to be recorded before suggesting?
        # Allow it, but warn.
        pending = [s for s in self.bo.samples if s.get("status") != "recorded"]
        if pending:
            if not messagebox.askyesno("Pending samples exist",
                f"{len(pending)} sample(s) still pending or not recorded.\n\n"
                "Suggest a new sample anyway? (The optimizer only learns from\n"
                "recorded samples.)"):
                return
        s = self.bo.suggest()
        if s is None:
            messagebox.showerror("Suggest failed",
                "Optimizer not initialized. Click 'New run' first.")
            return
        self.bo.save()
        self._refresh_table()
        self._refresh_summary()
        self.tree.selection_set(str(s["id"]))
        self.tree.see(str(s["id"]))
        self._set_status(f"Suggested sample #{s['id']}  [{s['source']}]", "green")

    def _mix_selected(self):
        s = self._get_selected_sample()
        if s is None:
            messagebox.showinfo("No selection", "Select a sample row first.")
            return
        if s.get("status") == "recorded":
            if not messagebox.askyesno("Already recorded",
                f"Sample #{s['id']} is already recorded. Re-mix anyway?"):
                return
        if not self.app.ser or not self.app.ser.is_open:
            messagebox.showwarning("Not connected", "Connect to Arduino first.")
            return
        if not messagebox.askyesno("Mix this sample?",
            f"Mix sample #{s['id']}?\n\n"
            f"Composition: {self._compose_text(s['composition'])}\n\n"
            "Make sure the target vial is in place."):
            return
        self._set_status(f"Mixing sample #{s['id']}...", "blue")
        self.update()
        result = self.solvent_frame.mix_composition(s["composition"])
        if result == "ok":
            self.bo.mark_mixed(s["id"])
            self.bo.save()
            self._refresh_table()
            self._refresh_summary()
            self.tree.selection_set(str(s["id"]))
            self._set_status(
                f"Sample #{s['id']} mixed. Now weigh, saturate, weigh again, "
                "then enter masses and click 'Record masses'.",
                "green")
            self.app.go_home_zero()   # V14: park before vial removal
        elif result == "stopped":
            self._set_status(f"Sample #{s['id']} mixing STOPPED", "red")
        else:
            self._set_status(f"Sample #{s['id']} mixing FAILED", "red")

    def _record_masses(self):
        s = self._get_selected_sample()
        if s is None:
            messagebox.showinfo("No selection", "Select a sample row first.")
            return
        try:
            init_m = float(self.init_entry.get())
            final_m = float(self.final_entry.get())
        except ValueError:
            messagebox.showerror("Invalid mass",
                "Enter numeric values for initial and final mass (in grams).")
            return
        try:
            self.bo.record_mass(s["id"], init_m, final_m)
        except ValueError as e:
            messagebox.showerror("Bad mass", str(e))
            return
        self.bo.save()
        self._refresh_table()
        self._refresh_summary()
        self.tree.selection_set(str(s["id"]))
        self._set_status(
            f"Sample #{s['id']} recorded. Click 'Suggest next' when ready.",
            "green")

    def _delete_selected(self):
        s = self._get_selected_sample()
        if s is None:
            return
        if not messagebox.askyesno("Delete sample?",
            f"Delete sample #{s['id']} from history?\n\n"
            "Note: this does NOT un-tell the optimizer. Consider starting a\n"
            "new run instead for a clean GP state."):
            return
        self.bo.samples = [x for x in self.bo.samples if x["id"] != s["id"]]
        self.bo.save()
        self._refresh_table()
        self._refresh_summary()

    def _save_history(self):
        self.bo.save()
        self._set_status(
            f"History saved ({len(self.bo.samples)} samples)",
            "green")

    def _reload_settings(self):
        """Pull latest BO params from app.cfg (user may have edited them
        in Settings while this window was open)."""
        self.bo._refresh_params_from_cfg()
        self._refresh_summary()
        self._set_status("Settings reloaded", "blue")


# ============================================================
# CAMERA MODE (V8)
# ============================================================

class CameraFrame(ttk.Frame):
    """Live camera view with:
       - Overlay of boundary polygon, home point, current head position,
         and calibration anchor points
       - Buttons for calibration, boundary editing, and home setting
       - Interactive click modes on the canvas

    Click modes (mutually exclusive):
       - IDLE       : clicks do nothing
       - CAL_POINT_1: next click captures pixel for calibration anchor 1
       - CAL_POINT_2: next click captures pixel for calibration anchor 2
       - DRAW_POLY  : each click adds a polygon vertex; double-click closes
       - SET_HOME   : next click marks a point as home
    """

    # Poll the camera every this many ms
    FRAME_POLL_MS = 66     # ~15 fps display

    def __init__(self, parent, app: UCASApp):
        super().__init__(parent)
        self.app = app
        self._click_mode = "IDLE"
        self._pending_polygon: list[tuple[float, float]] = []
        self._last_photo = None    # keep a reference so tk doesn't GC it
        self._last_pil = None      # keep the underlying PIL image alive too
        self._latest_frame_size = (1, 1)   # actual frame w,h (before display resize)
        self._display_size = (1, 1)        # displayed w,h
        self._cameras_started = False

        pad = {"padx": 6, "pady": 6}

        # ---- Left: controls ----
        left = ttk.Frame(self)
        left.grid(row=0, column=0, sticky="nw", padx=8, pady=8)

        ttk.Label(left, text="Cameras", style="Big.TLabel").pack(anchor="w", **pad)
        ttk.Button(left, text="Start cameras", command=self._start_cameras,
                   style="Big.TButton", width=18).pack(anchor="w", **pad)
        ttk.Button(left, text="Stop cameras", command=self._stop_cameras,
                   style="Big.TButton", width=18).pack(anchor="w", **pad)
        ttk.Button(left, text="Save current frame → PNG",
                   command=self._save_current_frame,
                   style="Big.TButton", width=24).pack(anchor="w", **pad)
        self.cam_status = ttk.Label(left, text="Cameras: not started",
                                    style="Normal.TLabel", foreground="gray")
        self.cam_status.pack(anchor="w", **pad)

        # Diagnostic status showing what the polling loop is doing
        self.poll_status = ttk.Label(left, text="Poll: not started",
                                    style="Normal.TLabel", foreground="gray")
        self.poll_status.pack(anchor="w", **pad)

        ttk.Separator(left, orient="horizontal").pack(fill="x", pady=6)

        ttk.Separator(left, orient="horizontal").pack(fill="x", pady=6)

        ttk.Label(left, text="Auto-calibration", style="Big.TLabel").pack(anchor="w", **pad)
        ttk.Label(left,
                  text=("Uses ArUco markers 1-4 on the UCAS corners and\n"
                        "marker 0 on the head. The routine will:\n"
                        "  1. Probe +X and +Y to learn sign conventions\n"
                        "  2. Jog head to corner 1, 2, 3, 4 in sequence\n"
                        "  3. Fit homography and save calibration\n"
                        "Jog to a central safe starting point first."),
                  style="Normal.TLabel", foreground="gray", justify="left"
                  ).pack(anchor="w", **pad)
        ttk.Button(left, text="Start auto-calibration",
                   command=self._start_auto_calibration,
                   style="Big.TButton", width=24).pack(anchor="w", **pad)
        self.cal_status = ttk.Label(left, text="Calibration: —",
                                    style="Normal.TLabel", foreground="gray")
        self.cal_status.pack(anchor="w", **pad)
        self.autocal_log = ttk.Label(left, text="",
                                     style="Normal.TLabel", foreground="blue",
                                     wraplength=240, justify="left")
        self.autocal_log.pack(anchor="w", **pad)

        ttk.Separator(left, orient="horizontal").pack(fill="x", pady=6)

        ttk.Label(left, text="Boundary & home", style="Big.TLabel").pack(anchor="w", **pad)
        ttk.Button(left, text="Draw boundary polygon",
                   command=self._enter_draw_polygon_mode,
                   style="Big.TButton", width=24).pack(anchor="w", **pad)
        ttk.Button(left, text="Set home (click in image)",
                   command=lambda: self._enter_click_mode("SET_HOME"),
                   style="Big.TButton", width=24).pack(anchor="w", **pad)
        ttk.Button(left, text="Clear boundary",
                   command=self._clear_boundary,
                   style="Big.TButton", width=24).pack(anchor="w", **pad)
        self.mode_status = ttk.Label(left, text="Click mode: IDLE",
                                     style="Normal.TLabel", foreground="blue")
        self.mode_status.pack(anchor="w", **pad)

        # ---- Right: two camera views side by side ----
        right = ttk.Frame(self)
        right.grid(row=0, column=1, sticky="nsew", padx=8, pady=8)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        # Overhead camera panel
        ov_panel = ttk.Frame(right)
        ov_panel.grid(row=0, column=0, sticky="nw", padx=(0, 8))
        ttk.Label(ov_panel, text="Overhead camera (click to interact)",
                  style="Big.TLabel").pack(anchor="w")
        # Start small; canvas will resize to actual frame size on first paint
        self.canvas = tk.Canvas(ov_panel, width=1, height=1, bg="black",
                                highlightthickness=1, highlightbackground="gray")
        self.canvas.pack()
        self.canvas.bind("<Button-1>", self._on_canvas_click)
        self.canvas.bind("<Double-Button-1>", self._on_canvas_double_click)

        # Head-mounted camera panel
        hd_panel = ttk.Frame(right)
        hd_panel.grid(row=0, column=1, sticky="nw")
        ttk.Label(hd_panel, text="Head-mounted camera",
                  style="Big.TLabel").pack(anchor="w")
        self.head_canvas = tk.Canvas(hd_panel, width=1, height=1, bg="black",
                                     highlightthickness=1, highlightbackground="gray")
        self.head_canvas.pack()
        self.head_status = ttk.Label(hd_panel,
                                     text="Head camera not connected",
                                     style="Normal.TLabel", foreground="gray")
        self.head_status.pack(anchor="w", pady=(4, 0))

        # Keep references to head-cam images so Tk doesn't GC them
        self._head_last_photo = None
        self._head_last_pil = None

    # --------------------------------------------------------
    def on_show(self):
        """Called when the user switches to this tab."""
        self._refresh_status_labels()
        # Do NOT auto-start cameras — user starts them explicitly

    def _start_cameras(self):
        self.app.start_cameras()
        self._cameras_started = True
        self.cam_status.config(text="Cameras: started (polling)", foreground="green")
        # Kick off the frame polling loop
        self._poll_frame()

    def _stop_cameras(self):
        self.app.stop_cameras()
        self._cameras_started = False
        self.cam_status.config(text="Cameras: stopped", foreground="gray")

    def _save_current_frame(self):
        """Grab the latest overhead frame and write it to disk. Useful for
        diagnosing 'display is black' vs 'camera itself returns black'."""
        cam = self.app.camera_overhead
        if cam is None:
            messagebox.showwarning("No camera",
                "Overhead camera is not started.")
            return
        frame = cam.get_latest_frame()
        if frame is None:
            messagebox.showwarning("No frame",
                f"No frame available yet. Camera frame_count = {cam.frame_count}. "
                "Wait a moment and try again.")
            return
        try:
            import cv2
            path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "camera_snapshot.png")
            cv2.imwrite(path, frame)
            h, w = frame.shape[:2]
            mean = float(frame.mean())
            std = float(frame.std())
            verdict = ("Frame looks BLACK (mean<5, std<5) — camera issue"
                       if mean < 5 and std < 5 else
                       "Frame has content — display issue if it looked black in the app"
                       if std > 10 else
                       "Frame is very dim — check lighting")
            messagebox.showinfo("Frame saved",
                f"Saved to: {path}\n\n"
                f"Size:  {w}x{h}\n"
                f"Mean:  {mean:.1f} (0=black, 255=white)\n"
                f"Std:   {std:.1f} (variance across pixels)\n\n"
                f"{verdict}")
        except Exception as e:
            messagebox.showerror("Save failed", str(e))

    # --------------------------------------------------------
    def _poll_frame(self):
        """Read the latest frame from the overhead camera, overlay,
        and paint onto the canvas. Reschedules itself.

        Heavily instrumented to help diagnose why nothing shows on the canvas.
        """
        if not self._cameras_started:
            self.poll_status.config(text="Poll: stopped (cameras not started)")
            return

        cam = self.app.camera_overhead
        if cam is None:
            self.poll_status.config(
                text="Poll: no overhead camera object", foreground="red")
            self.after(self.FRAME_POLL_MS, self._poll_frame)
            return

        frame = cam.get_latest_frame()
        if frame is None:
            # Camera exists but no frame yet — normal during first ~1s
            self.poll_status.config(
                text=f"Poll: waiting for first frame (count={cam.frame_count})",
                foreground="orange")
            self.after(self.FRAME_POLL_MS, self._poll_frame)
            return

        self._latest_frame_size = (frame.shape[1], frame.shape[0])

        # Apply overlays
        head_step = (self.app.current_position["X"],
                    self.app.current_position["Y"])
        try:
            annotated = draw_overlays_on_frame(
                frame, self.app.boundary, self.app.calibration,
                head_step=head_step,
            )
        except Exception as e:
            annotated = frame
            print(f"Overlay error (using raw frame): {e}")

        # Overlay pending polygon during drawing
        if self._click_mode == "DRAW_POLY" and self._pending_polygon:
            try:
                import cv2, numpy as np
                for (u, v) in self._pending_polygon:
                    cv2.circle(annotated, (int(u), int(v)), 4, (0, 255, 255), -1)
                if len(self._pending_polygon) >= 2:
                    pts = np.array(
                        [[int(u), int(v)] for u, v in self._pending_polygon],
                        dtype=np.int32)
                    cv2.polylines(annotated, [pts], isClosed=False,
                                color=(0, 255, 255), thickness=2)
            except Exception as e:
                print(f"Pending polygon draw error: {e}")

        # Convert to PhotoImage
        try:
            photo, pil_img = frame_to_tk_image(annotated, max_width=800)
        except Exception as e:
            self.poll_status.config(
                text=f"Poll: frame_to_tk_image raised: {e}", foreground="red")
            print(f"frame_to_tk_image raised: {e}")
            self.after(self.FRAME_POLL_MS, self._poll_frame)
            return

        if photo is None:
            # This is Possibility 2 from my analysis: PIL/ImageTk missing.
            self.poll_status.config(
                text="Poll: frame_to_tk_image returned None — PIL/ImageTk missing?",
                foreground="red")
            self.after(self.FRAME_POLL_MS, self._poll_frame)
            return

        # Keep both alive to defeat Tk's PhotoImage GC gotcha
        self._last_photo = photo
        self._last_pil = pil_img

        # Force canvas to size to the image; without this, an unrealized canvas
        # can end up 1x1 pixel and hide the image behind its own black border.
        try:
            self.canvas.config(width=photo.width(), height=photo.height())
            self.canvas.delete("frame")
            self.canvas.create_image(0, 0, image=photo, anchor="nw", tags="frame")
            # Some Tk versions need an explicit update to actually render
            self.canvas.update_idletasks()
            self._display_size = (photo.width(), photo.height())
            self.poll_status.config(
                text=f"Poll: frame #{cam.frame_count}  "
                    f"({self._latest_frame_size[0]}x{self._latest_frame_size[1]} -> "
                    f"{photo.width()}x{photo.height()})",
                foreground="green")
        except Exception as e:
            self.poll_status.config(
                text=f"Poll: canvas render failed: {e}", foreground="red")
            print(f"Canvas render failed: {e}")

        # ---- Head-mounted camera (independent, half size for space) ----
        head_cam = self.app.camera_head
        if head_cam is not None:
            head_frame = head_cam.get_latest_frame()
            if head_frame is not None:
                try:
                    photo_h, pil_h = frame_to_tk_image(head_frame, max_width=400)
                    if photo_h is not None:
                        self._head_last_photo = photo_h
                        self._head_last_pil = pil_h
                        self.head_canvas.config(width=photo_h.width(),
                                                height=photo_h.height())
                        self.head_canvas.delete("frame")
                        self.head_canvas.create_image(0, 0, image=photo_h,
                                                      anchor="nw", tags="frame")
                        self.head_status.config(
                            text=f"Head cam frame #{head_cam.frame_count}",
                            foreground="green")
                except Exception as e:
                    self.head_status.config(
                        text=f"Head cam render error: {e}", foreground="red")
            else:
                self.head_status.config(
                    text=f"Head cam: waiting for frame (count={head_cam.frame_count})",
                    foreground="orange")
        else:
            self.head_status.config(text="Head camera not connected",
                                    foreground="gray")

        self.after(self.FRAME_POLL_MS, self._poll_frame)

    # --------------------------------------------------------
    def _canvas_to_frame_coords(self, cx: int, cy: int) -> tuple[float, float]:
        """Convert a canvas click position to original frame coordinates.
        We display a resized frame, so we need to undo the resize."""
        disp_w, disp_h = self._display_size
        frame_w, frame_h = self._latest_frame_size
        if disp_w == 0 or disp_h == 0:
            return cx, cy
        u = cx * (frame_w / disp_w)
        v = cy * (frame_h / disp_h)
        return u, v

    def _on_canvas_click(self, event):
        if self._click_mode == "IDLE":
            return
        u, v = self._canvas_to_frame_coords(event.x, event.y)

        if self._click_mode == "DRAW_POLY":
            self._pending_polygon.append((u, v))
            self.mode_status.config(
                text=f"Drawing polygon: {len(self._pending_polygon)} points (double-click to finish)",
                foreground="blue")

        elif self._click_mode == "SET_HOME":
            self._set_home_from_pixel(u, v)
            self._exit_click_mode()

    def _on_canvas_double_click(self, event):
        if self._click_mode == "DRAW_POLY":
            self._finalize_polygon()

    # --------------------------------------------------------
    # CALIBRATION
    # --------------------------------------------------------
    """
    Removing manual calibration
    """
    # def _set_calibration_step_anchor(self, which: int):
    #     """Record the machine's current XY as one of the two calibration anchors."""
    #     x = self.app.current_position["X"]
    #     y = self.app.current_position["Y"]
    #     self._cal_anchor_steps[which] = (x, y)
    #     letter = "A" if which == 0 else "B"
    #     self.cal_status.config(text=f"Step position {letter} set: ({x}, {y})",
    #                            foreground="blue")

    # def _save_calibration(self):
    #     for i, letter in enumerate(("A", "B")):
    #         if self._cal_anchor_steps[i] is None:
    #             messagebox.showwarning("Incomplete calibration",
    #                                    f"Step position for point {letter} is not set.")
    #             return
    #         if self._cal_anchor_pixels[i] is None:
    #             messagebox.showwarning("Incomplete calibration",
    #                                    f"Pixel position for point {letter} is not set.")
    #             return
    #     try:
    #         cal = Calibration.from_two_points(
    #             self._cal_anchor_pixels[0], self._cal_anchor_steps[0],
    #             self._cal_anchor_pixels[1], self._cal_anchor_steps[1],
    #         )
    #     except ValueError as e:
    #         messagebox.showerror("Calibration failed", str(e))
    #         return
    #     self.app.calibration = cal
    #     self.app.save_vision_to_config()
    #     messagebox.showinfo("Calibration saved",
    #         f"Calibration ready.\n\n"
    #         f"Pixel A ({self._cal_anchor_pixels[0][0]:.0f}, {self._cal_anchor_pixels[0][1]:.0f}) "
    #         f"↔ step {self._cal_anchor_steps[0]}\n"
    #         f"Pixel B ({self._cal_anchor_pixels[1][0]:.0f}, {self._cal_anchor_pixels[1][1]:.0f}) "
    #         f"↔ step {self._cal_anchor_steps[1]}")
    #     self._refresh_status_labels()

        # --------------------------------------------------------
    # AUTO-CALIBRATION (V8)
    # --------------------------------------------------------
    def _start_auto_calibration(self):
        """Entry point. Validates preconditions and runs the full routine."""
        if not VISION_AVAILABLE:
            messagebox.showerror("Vision unavailable", "OpenCV not loaded.")
            return
        if not self._cameras_started or self.app.camera_overhead is None:
            messagebox.showwarning("Camera not running",
                                   "Start the overhead camera first.")
            return
        if not self.app.ser or not self.app.ser.is_open:
            messagebox.showwarning("Not connected",
                                   "Connect to Arduino first.")
            return
        # Need all 5 markers in the current frame
        if not self._last_aruco or not {0, 1, 2, 3, 4}.issubset(self._last_aruco.keys()):
            seen = sorted(self._last_aruco.keys()) if self._last_aruco else []
            messagebox.showwarning("Markers not visible",
                f"All of IDs 0-4 must be visible. Currently seen: {seen}.\n"
                f"Fix lighting / occlusion, then try again.")
            return

        if not messagebox.askyesno("Confirm auto-calibration",
            "The head will jog toward each corner marker in sequence.\n\n"
            "Make sure:\n"
            "  • The head is in a central position with free travel\n"
            "  • Z is raised to a safe travel height\n"
            "  • Nothing is obstructing the workspace\n\n"
            "Proceed?"):
            return

        self.app.clear_stop()
        try:
            self._run_auto_calibration()
        except Exception as e:
            messagebox.showerror("Auto-calibration failed", str(e))
            self.autocal_log.config(text=f"FAILED: {e}", foreground="red")

    def _run_auto_calibration(self):
        """Full routine. Returns None; raises on failure. Updates status label
        as it progresses so the user sees what's happening."""
        import numpy as np

        probe = int(self.app.cfg["autocal_probe_steps"])
        convergence_px = float(self.app.cfg["autocal_convergence_px"])
        initial_spp = float(self.app.cfg["autocal_initial_steps_per_pixel"])
        max_iter = int(self.app.cfg["autocal_max_iterations"])
        max_jog = int(self.app.cfg["autocal_max_step_per_jog"])

        # ---- Step 1: direction probe ----
        self._log_autocal("Probing +X direction...")
        head_before = self._get_fresh_marker_pixel(0)
        if not self.app.send_motion(f"M X{probe}", enforce_limits=True, clamp_z_p=False):
            raise RuntimeError("X probe move failed")
        time.sleep(0.3)
        head_after = self._get_fresh_marker_pixel(0)
        dx_px_from_X = head_after[0] - head_before[0]
        dy_px_from_X = head_after[1] - head_before[1]
        # Undo the probe
        self.app.send_motion(f"M X{-probe}", enforce_limits=True, clamp_z_p=False)
        time.sleep(0.3)

        if self.app.stop_requested:
            raise RuntimeError("Stopped by user")

        self._log_autocal(f"X probe: pixel Δ=({dx_px_from_X:+.1f},{dy_px_from_X:+.1f})")

        self._log_autocal("Probing +Y direction...")
        head_before = self._get_fresh_marker_pixel(0)
        if not self.app.send_motion(f"M Y{probe}", enforce_limits=True, clamp_z_p=False):
            raise RuntimeError("Y probe move failed")
        time.sleep(0.3)
        head_after = self._get_fresh_marker_pixel(0)
        dx_px_from_Y = head_after[0] - head_before[0]
        dy_px_from_Y = head_after[1] - head_before[1]
        self.app.send_motion(f"M Y{-probe}", enforce_limits=True, clamp_z_p=False)
        time.sleep(0.3)

        if self.app.stop_requested:
            raise RuntimeError("Stopped by user")

        self._log_autocal(f"Y probe: pixel Δ=({dx_px_from_Y:+.1f},{dy_px_from_Y:+.1f})")

        # ---- Step 2: build Jacobian (pixel_delta = J @ step_delta) ----
        # J is 2x2:  [dx_px/dx_step  dx_px/dy_step]
        #           [dy_px/dx_step  dy_px/dy_step]
        J = np.array([
            [dx_px_from_X / probe, dx_px_from_Y / probe],
            [dy_px_from_X / probe, dy_px_from_Y / probe],
        ])
        try:
            J_inv = np.linalg.inv(J)
        except np.linalg.LinAlgError:
            raise RuntimeError("Probe moves produced degenerate Jacobian "
                               "(camera may not see head motion clearly)")
        self._log_autocal(f"Jacobian OK, condition {np.linalg.cond(J):.1f}")

        # ---- Step 3: visit each corner ----
        step_points: list[tuple[int, int]] = []
        pixel_points: list[tuple[float, float]] = []

        for corner_id in (1, 2, 3, 4):
            if self.app.stop_requested:
                raise RuntimeError("Stopped by user")

            self._log_autocal(f"Approaching corner marker {corner_id}...")
            corner_px = self._get_fresh_marker_pixel(corner_id)

            for iteration in range(max_iter):
                if self.app.stop_requested:
                    raise RuntimeError("Stopped by user")

                head_px = self._get_fresh_marker_pixel(0)
                pixel_err = np.array([corner_px[0] - head_px[0],
                                      corner_px[1] - head_px[1]])
                err_mag = np.linalg.norm(pixel_err)

                if err_mag < convergence_px:
                    self._log_autocal(
                        f"  Corner {corner_id} converged at iter {iteration} "
                        f"(err={err_mag:.1f}px)")
                    break

                # Convert pixel error to step delta via inverse Jacobian
                step_delta = J_inv @ pixel_err
                dx_step = int(round(step_delta[0]))
                dy_step = int(round(step_delta[1]))

                # Safety cap
                if abs(dx_step) > max_jog or abs(dy_step) > max_jog:
                    scale = max_jog / max(abs(dx_step), abs(dy_step))
                    dx_step = int(dx_step * scale)
                    dy_step = int(dy_step * scale)
                    self._log_autocal(f"  (jog capped to ±{max_jog})")

                self._log_autocal(
                    f"  iter {iteration}: err {err_mag:.1f}px → jog "
                    f"X{dx_step:+d} Y{dy_step:+d}")

                cmd_parts = []
                if dx_step != 0:
                    cmd_parts.append(f"X{dx_step}")
                if dy_step != 0:
                    cmd_parts.append(f"Y{dy_step}")
                if cmd_parts:
                    if not self.app.send_motion("M " + " ".join(cmd_parts),
                                                 enforce_limits=True, clamp_z_p=False):
                        raise RuntimeError(f"Jog failed at corner {corner_id}")
                    time.sleep(0.3)
            else:
                raise RuntimeError(
                    f"Corner {corner_id} did not converge within {max_iter} iterations"
                )

            # Record the paired observation
            final_head_px = self._get_fresh_marker_pixel(0)
            step_points.append((self.app.current_position["X"],
                                self.app.current_position["Y"]))
            pixel_points.append(final_head_px)
            self._log_autocal(
                f"  Logged corner {corner_id}: step={step_points[-1]} px={final_head_px}")

        # ---- Step 4: fit the homography ----
        self._log_autocal("Fitting homography...")
        cal = Calibration.from_four_points(pixel_points, step_points)
        self.app.calibration = cal
        self.app.save_vision_to_config()
        self._log_autocal(f"Done. {len(step_points)} points saved.")
        self._refresh_status_labels()
        messagebox.showinfo("Auto-calibration complete",
            f"Calibration saved from {len(step_points)} corners.\n\n"
            f"You can now draw a boundary and set a home point.")

    def _get_fresh_marker_pixel(self, marker_id: int) -> tuple[float, float]:
        """Grab the latest frame, run detection, return the center pixel of
        the requested marker. Raises if not detected after a few retries."""
        cam = self.app.camera_overhead
        for _ in range(10):
            frame = cam.get_latest_frame()
            if frame is not None:
                from vision_module import detect_aruco_markers
                dets = detect_aruco_markers(frame)
                if marker_id in dets:
                    cx, cy, _ = dets[marker_id]
                    return (cx, cy)
            time.sleep(0.1)
        raise RuntimeError(f"Marker {marker_id} not detected after retries")

    def _log_autocal(self, msg: str):
        """Append-ish log — we only show the latest line in the sidebar
        (space is tight), but print the full history to console."""
        print(f"[autocal] {msg}")
        self.autocal_log.config(text=msg, foreground="blue")
        self.app.root.update()

    # --------------------------------------------------------
    # BOUNDARY POLYGON
    # --------------------------------------------------------
    def _enter_draw_polygon_mode(self):
        if not self.app.calibration.is_valid:
            messagebox.showwarning("Calibrate first",
                "Set up pixel↔step calibration before drawing a boundary.")
            return
        self._pending_polygon = []
        self._enter_click_mode("DRAW_POLY")
        self.mode_status.config(
            text="Drawing polygon: click to add points, double-click to finish",
            foreground="blue")

    def _finalize_polygon(self):
        if len(self._pending_polygon) < 3:
            messagebox.showwarning("Polygon too small",
                "Need at least 3 points for a polygon.")
            self._pending_polygon = []
            self._exit_click_mode()
            return

        # Convert to step space
        step_vertices = []
        for (u, v) in self._pending_polygon:
            try:
                sx, sy = self.app.calibration.pixel_to_step(u, v)
                step_vertices.append((sx, sy))
            except Exception as e:
                messagebox.showerror("Boundary error", f"Could not convert pixel to step: {e}")
                self._pending_polygon = []
                self._exit_click_mode()
                return

        self.app.boundary.vertices_step = step_vertices
        self.app.boundary.vertices_pixel = list(self._pending_polygon)
        self.app.save_vision_to_config()
        n = len(step_vertices)
        self._pending_polygon = []
        self._exit_click_mode()
        messagebox.showinfo("Boundary saved",
                            f"{n}-vertex boundary polygon saved.")
        self._refresh_status_labels()

    def _clear_boundary(self):
        if not messagebox.askyesno("Clear boundary",
                                   "Delete the boundary polygon and home point?"):
            return
        self.app.boundary.vertices_step = []
        self.app.boundary.vertices_pixel = []
        self.app.boundary.home_step = None
        self.app.save_vision_to_config()
        self._refresh_status_labels()

    # --------------------------------------------------------
    # HOME
    # --------------------------------------------------------
    def _set_home_from_pixel(self, u: float, v: float):
        if not self.app.calibration.is_valid:
            messagebox.showwarning("Calibrate first", "Set calibration first.")
            return
        sx, sy = self.app.calibration.pixel_to_step(u, v)
        if self.app.boundary.is_valid and not self.app.boundary.contains_step_point(sx, sy):
            if not messagebox.askyesno(
                "Home outside boundary",
                f"The point ({sx}, {sy}) is OUTSIDE the boundary polygon.\n\n"
                "That means 'Go home' would refuse to move there.\n\n"
                "Save anyway?"
            ):
                return
        self.app.boundary.home_step = (sx, sy)
        self.app.save_vision_to_config()
        messagebox.showinfo("Home set", f"Home point set at step ({sx}, {sy}).")
        self._refresh_status_labels()

    # --------------------------------------------------------
    def _enter_click_mode(self, mode: str):
        self._click_mode = mode
        self.mode_status.config(text=f"Click mode: {mode}", foreground="blue")
        self.canvas.config(cursor="crosshair")

    def _exit_click_mode(self):
        self._click_mode = "IDLE"
        self.mode_status.config(text="Click mode: IDLE", foreground="blue")
        self.canvas.config(cursor="")

    def _refresh_status_labels(self):
        # Calibration
        if self.app.calibration is not None and self.app.calibration.is_valid:
            self.cal_status.config(text="Calibration: ready", foreground="green")
        else:
            self.cal_status.config(text="Calibration: not set", foreground="orange")


# ============================================================
if __name__ == "__main__":
    root = tk.Tk()
    app = UCASApp(root)
    # Clean up cameras and serial when window closes
    def _on_close():
        # V14: return to the reference zero position before closing
        # so the next session starts from a known machine state.
        try:
            app.go_home_zero(silent=True)
        except Exception:
            pass
        try:
            app.stop_cameras()
        except Exception:
            pass
        try:
            app.disconnect()
        except Exception:
            pass
        root.destroy()
    root.protocol("WM_DELETE_WINDOW", _on_close)
    root.mainloop()