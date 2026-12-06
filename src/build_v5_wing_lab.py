"""
Parametric Generator for Version v5_wing_lab:
Exploratory Hollow Technic Rib-and-Spar Semi-Wing with Dual Flight Controls
(Inspired by LEGO Technic 42025 Cargo Plane & Macchi M.33 Sheet 2 aeromodelling plans)

Scale: v4 Giant Collector Scale (1:13.5, identical wing dimensions to v4):
  - Semi-Wing Span : 45 studs (36.0 cm) [+ 8-stud root console = 38.4 cm total rig]
  - Root Chord     : 16 studs (12.8 cm) tapering cleanly to rounded Tricolore tip
  - Architecture   :
      * HOLLOW 2-Spar (studless Liftarms: 32278 / 32525 / 41239 / 40490) + 8-Rib (32523 / 6541 / 3700)
        interior truss with recessed bellcrank pass-through slot in the Rear Spar.
      * THIN CLOSED REMOVABLE SYSTEM SKIN (1-plate lower skin + 3 pop-off 2-plate upper inspection
        panels: Panel Inboard, Panel Transfer hatch, Panel Outboard) — zero exposed Cargo-style holes
        when closed, instant structural inspection when opened!
      * DUAL INDEPENDENT FLIGHT CONTROLS inside the same semi-wing:
          1) INBOARD FLAP (0 deg -> +40 deg DOWN): Yellow-knob Flap Lever (left root console) ->
             horizontal cross-shaft (Z=240, Y=-118) -> 3x 32064a clamps -> hollow-leading-edge Flap.
          2) OUTBOARD DIFFERENTIAL AILERON (-28 deg <-> +28 deg): Center Cloche (X=0, Z-shaft) ->
             90 deg 12T Double Bevel Gears (32270) -> upper inboard drive shaft (Z=160, Y=-158) ->
             Z-Crank Parallelogram Transfer Linkage at sx=20..21 (upper/lower pairs of thin
             3x0.5 6632 cranks + 32316 horizontal pushrod + 3673 frictionless pins) ->
             outboard hinge shaft (Z=240, Y=-118) -> 3x 32064a clamps -> Outboard Aileron!
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections import defaultdict
from typing import Dict, List, Set, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ldraw_engine import (
    BLACK,
    BROWN,
    DARK_TAN,
    DBG,
    GOLD,
    GREEN,
    LBG,
    PARTS,
    RED,
    TAN,
    WHITE,
    YELLOW,
    LDrawModel,
    PlacedPart,
    mat_mul3,
    mat_vec3,
    rot_x_mat,
    rot_y_mat,
    rot_z_mat,
    transformed_bbox,
)
from render_4view import render_4view


# ============================================================================
# Exact Orthogonal Rotations for Technic Studless Elements
# ============================================================================

# Thick straight liftarms (local Z = length, local Y = pin-hole axis, local X = 18 LDU thickness):
# R_SPAR: local X -> +Y, local Y -> +Z, local Z -> +X  (det = +1)
R_SPAR: Tuple[float, ...] = (0.0, 0.0, 1.0,  1.0, 0.0, 0.0,  0.0, 1.0, 0.0)
# R_VERT: local X -> +X, local Y -> +Z, local Z -> -Y  (det = +1)
R_VERT: Tuple[float, ...] = (1.0, 0.0, 0.0,  0.0, 0.0, -1.0, 0.0, 1.0, 0.0)
# R_PUSH: local X -> +Y, local Y -> -X, local Z -> +Z  (det = +1)
R_PUSH: Tuple[float, ...] = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0,  0.0, 0.0, 1.0)
# R_CRANK (for 6632): local X -> +Z, local Y -> +X, local Z -> +Y  (det = +1)
#   hole 0 (axle, Z_loc=0)  maps to Y_pivot = -20 relative to center
#   hole 1 (pin,  Z_loc=20) maps to Y_center = 0
#   hole 2 (axle, Z_loc=40) maps to Y_pivot = +20 relative to center
R_CRANK: Tuple[float, ...] = (0.0, 1.0, 0.0,  0.0, 0.0, 1.0,  1.0, 0.0, 0.0)


# Exact Key Planes in Designer & LDraw Coordinates
Y_LOW = 14.75     # -118.0 LDU (pin-hole line of sy=13..16 brick layer)
Y_MID = 17.25     # -138.0 LDU (pushrod & mid 32523 hole plane)
Y_HIGH = 19.75    # -158.0 LDU (pin-hole line of sy=18..21 brick layer)
Z_DRIVE = 8.0     # +160.0 LDU (sz = 7..9 bearing center)
Z_HINGE = 12.0    # +240.0 LDU (sz = 11..13 Flap & Aileron hinge shaft center)


def wing_le_sz(ax: int) -> int:
    """
    Macchi M.33 Sheet 2 Planform Leading-Edge Start (trailing edge held straight at sz=16).
    Root chord = 16 studs (sz=0..16), exact v4 1:13.5 planform!
    """
    if ax < 0:
        return 0
    if ax <= 15:
        return 0   # 16-stud root chord
    if ax <= 26:
        return 1   # 15-stud mid-inner chord
    if ax <= 35:
        return 2   # 14-stud mid-outer chord
    if ax <= 39:
        return 3   # 13-stud outer chord
    if ax <= 41:
        return 5
    if ax <= 43:
        return 7
    return 9


def wing_te_sz(ax: int) -> int:
    """Straight trailing edge at sz=16 across flap/aileron, smoothly rounded only on Tricolore tip."""
    if ax <= 39:
        return 16
    if ax <= 41:
        return 15
    if ax <= 43:
        return 14
    return 13


def wing_col(sx: int) -> int:
    """Porco Rosso Red with Italian Tricolore outer wingtip (sx = 39..44)."""
    if sx in (39, 40):
        return GREEN
    if sx in (41, 42):
        return WHITE
    return RED


def upper_skin_sy(sx: int) -> int:
    """Tapered wing thickness: sy=21 (11p total thickness) inboard -> sy=19 (9p) outboard."""
    if sx < 30:
        return 21
    return 19


def _verify_local_kinematic_geometry():
    """Sanity assertions on 41677 2-hole crank hole placements to 0.001 LDU."""
    # Upper 41677 crank centered at cy=18.5 (-148 LDU), cz=Z_DRIVE (160)
    ux0, ux1, uy0, uy1, uz0, uz1 = transformed_bbox(PARTS["41677"].bbox, R_CRANK)
    ty_hi = (-18.5 * 8.0) - 0.5 * (uy0 + uy1)
    assert abs((ty_hi + 0.0) - (-Y_HIGH * 8.0)) < 1e-6, "Upper 41677 axle hole 0 mismatch"
    assert abs((ty_hi + 20.0) - (-Y_MID * 8.0)) < 1e-6, "Upper 41677 pushrod hole 1 mismatch"
    # Lower 41677 crank centered at cy=16.0 (-128 LDU), cz=Z_HINGE (240)
    ty_lo = (-16.0 * 8.0) - 0.5 * (uy0 + uy1)
    assert abs((ty_lo + 0.0) - (-Y_MID * 8.0)) < 1e-6, "Lower 41677 pushrod hole 0 mismatch"
    assert abs((ty_lo + 20.0) - (-Y_LOW * 8.0)) < 1e-6, "Lower 41677 hinge hole 1 mismatch"


def build_v5_wing_lab() -> LDrawModel:
    _verify_local_kinematic_geometry()

    m = LDrawModel(
        title="Macchi M.33 v5 Wing Lab - Semiala Technic Cava (Longheroni, Centine, Flap + Alettone)",
        author="Antigravity LEGO CAD",
    )

    def place_liftarm_x(pkey: str, col: int, sx0: int, n_holes: int, cy_p: float, cz_s: float, shape_tag: str) -> PlacedPart:
        """Place an odd-length thick Liftarm along X spanning [sx0, sx0 + n_holes) with holes along Z."""
        return m.place_free(pkey, col, cx_stud=sx0 + n_holes * 0.5, cy_plate=cy_p, cz_stud=cz_s, rot=R_SPAR, custom_shape=shape_tag)

    # ========================================================================
    # STEP 1: Desktop Test Cradle & 8-Stud Root Control Box (sx = -4..+4, sz = 0..22)
    # ========================================================================
    m.next_step("Culla da banco e console centrale di radice (8 stud, simmetria pari su X = 0)", "Root Cradle & Console")

    # Twin desk rails (sy = 0..2) aligned squarely beneath front (sz=1..4) & rear (sz=17..20) cradle pillars!
    for cz in (1, 17):
        m.fill_layer({(sx, sz): BLACK for sx in range(-4, 4) for sz in range(cz, cz + 3)}, sy0=0, kind="plate", grain="x")
        m.fill_layer({(sx, sz): DBG   for sx in range(-4, 4) for sz in range(cz, cz + 3)}, sy0=1, kind="plate", grain="x")

    # Open cradle pillars supporting root console deck sy = 12 at front (sz=1..4) & rear (sz=17..20)
    for cz in (1, 17):
        for sy in range(2, 12, 3):
            hp = min(3, 12 - sy)
            if hp == 3:
                m.fill_layer({(sx, sz): DBG for sx in (-4, 3) for sz in range(cz, cz + 3)}, sy0=sy, kind="brick", grain="z")
            else:
                m.fill_layer({(sx, sz): DBG for sx in (-4, 3) for sz in range(cz, cz + 3)}, sy0=sy, kind="plate", grain="z")
    # Cross-beams tying front & rear pillars under sy = 12 (sz = 2..3 and 18..19 at sy = 10..12)
    for sy in (10, 11):
        m.fill_layer({(sx, sz): LBG for sx in range(-3, 3) for sz in (2, 3, 18, 19)}, sy0=sy, kind="plate", grain="x")

    # Root console deck floor (sy = 12): continuous around root box, keeping open sump under Z=160..240 gears/shafts!
    root_floor = {}
    for sx in range(-4, 4):
        for sz in range(0, 22):
            if -2 <= sx < 2 and 7 <= sz <= 10:
                continue  # Gearbox sump beneath bevel gears!
            if -4 <= sx < -1 and 10 <= sz <= 17:
                continue  # Swing clearance (incl. sz=10 cove!) under Flap lever 32064a!
            root_floor[(sx, sz)] = DBG if abs(sx + 0.5) > 2 else LBG
    m.fill_layer(root_floor, sy0=12, kind="plate", grain="x")

    # Root Console Bearing Walls & Bulkheads:
    # 1) Left outer bearing wall at sx = -4 (sy=13..16) holds Flap Cross-Shaft (Z=240, Y_LOW=-118)
    m.place_grid("3701", DBG, -4, 13, 10, high_dir="px")  # Holes at Z=220, 240, 260!
    m.place_grid("3009", RED, -4, 13,  0, high_dir="px")  # sz=0..6
    m.place_grid("3010", RED, -4, 13,  6, high_dir="px")  # sz=6..10
    m.place_grid("3008", RED, -4, 13, 14, high_dir="px")  # sz=14..22
    # Upper Left root wall (sy=18..21) — stepped around Cloche & Aileron drive Z=160
    m.place_grid("3701", DBG, -4, 18,  6, high_dir="px")  # Holes at Z=140, 160, 180 (symmetry for future L wing!)
    m.place_grid("3010", RED, -4, 18,  0, high_dir="px")  # sz=0..4
    m.place_grid("3009", RED, -4, 18, 10, high_dir="px")  # sz=10..16
    m.place_grid("3009", RED, -4, 18, 16, high_dir="px")  # sz=16..22

    # 2) Right inner bearing wall at sx = +3 (sy=13..16) & (sy=18..21)
    m.place_grid("3701", DBG,  3, 13, 10, high_dir="px")  # Flap Shaft bearing (Z=240, Y_LOW=-118)
    m.place_grid("3010", RED,  3, 13,  0, high_dir="px")  # sz=0..4
    m.place_grid("3004", RED,  3, 13,  6, high_dir="px")  # sz=6..8
    m.place_grid("3008", RED,  3, 13, 14, high_dir="px")  # sz=14..22
    m.place_grid("3701", DBG,  3, 18,  6, high_dir="px")  # Aileron Drive bearing (Z=160, Y_HIGH=-158)
    m.place_grid("3010", RED,  3, 18,  0, high_dir="px")  # sz=0..4
    m.place_grid("3009", RED,  3, 18, 10, high_dir="px")  # sz=10..16
    m.place_grid("3009", RED,  3, 18, 16, high_dir="px")  # sz=16..22

    # Spacer plates filling sy=16..18 on root walls & bearing brackets
    m.fill_layer({(sx, sz): DBG for sx in (-4, 3) for sz in range(0, 22) if sz not in (5, 9) and m.is_free(sx, sx + 1, 16, 17, sz, sz + 1)}, sy0=16, kind="plate", grain="z")
    m.fill_layer({(sx, sz): DBG for sx in (-4, 3) for sz in range(0, 22) if sz not in (5, 9) and m.is_free(sx, sx + 1, 17, 18, sz, sz + 1)}, sy0=17, kind="plate", grain="z")

    # Cloche Z-shaft transverse bearing bulkheads (1x4 Technic bricks 3701 along X -> middle hole on X=0.0!)
    m.place_grid("3701", DBG, -2, 18, 10, high_dir="pz")  # sz=10 (Z=200..220), Y_HIGH=-158!
    m.place_grid("3701", DBG, -2, 18, 20, high_dir="pz")  # sz=20 (Z=400..420), rear bearing!
    # Support pillars cleanly under Cloche bulkheads at sx = -2, +1
    for cz in (10, 20):
        for sx_p in (-2, 1):
            for sy in (16, 17):
                m.place_grid("3024", DBG, sx_p, sy, cz, high_dir="pz")
            if cz == 20:
                m.place_grid("6541", DBG, sx_p, 13, cz, high_dir="pz")
    # Front fairing nose of root console (sz=0..4, sx=-3..+3)
    m.fill_layer({(sx, sz): LBG for sx in range(-3, 3) for sz in range(0, 4)}, sy0=13, kind="plate", grain="x")
    m.fill_layer({(sx, sz): RED for sx in range(-3, 3) for sz in (0, 1)}, sy0=21, kind="tile", grain="x")

    # ========================================================================
    # STEP 2: Hollow 2-Spar + 8-Rib Technic Wing Skeleton (42025 + Sheet 2)
    # ========================================================================
    m.next_step("Ossatura alare cava a 2 longheroni Technic (Liftarm) e 8 centine (32523 + 6541)", "Wing Spar & Rib Skeleton")

    # --- A) FRONT MAIN SPAR (sz = 5, cz = 5.5, staggered splice overlaps on sz = 6!) ---
    # Lower Chord (Y_LOW = -118): continuous across root box sx=-3..40!
    place_liftarm_x("32278", BLACK, -3, 15, Y_LOW, 5.5, "spar_front_lo")   # -3..12
    place_liftarm_x("32278", BLACK, 12, 15, Y_LOW, 5.5, "spar_front_lo")   # 12..27
    place_liftarm_x("41239", BLACK, 27, 13, Y_LOW, 5.5, "spar_front_lo")   # 27..40 (stops at Rib #8 sx=39!)
    # Lower Front Spar Staggered Splices at sz = 6 (between ribs: 11|12 -> 11..14, 26|27 -> 25..28)
    place_liftarm_x("32523", DBG,   11, 3, Y_LOW, 6.5, "spar_splice")
    place_liftarm_x("32523", DBG,   25, 3, Y_LOW, 6.5, "spar_splice")

    # Upper Chord (Y_HIGH = -158): staggered joints! Stops at sx=29 (< 30) BEFORE outer wing step-down!
    place_liftarm_x("40490", BLACK, -3,  9, Y_HIGH, 5.5, "spar_front_hi")  # -3..6
    place_liftarm_x("32525", BLACK,  6, 11, Y_HIGH, 5.5, "spar_front_hi")  #  6..17
    place_liftarm_x("41239", BLACK, 17, 13, Y_HIGH, 5.5, "spar_front_hi")  # 17..30 (stops cleanly at sx=29!)
    # Upper Front Spar Splices at sz = 6 (5|6 -> 5..8, 16|17 -> 16..19 -> strictly clear of ribs!)
    place_liftarm_x("32523", DBG,    5, 3, Y_HIGH, 6.5, "spar_splice")
    place_liftarm_x("32523", DBG,   16, 3, Y_HIGH, 6.5, "spar_splice")

    # --- B) REAR STRUCTURAL SPAR (sz = 9, cz = 9.5, recessed slot in middle at sx=20..21 for pushrod!) ---
    # Lower Chord (Y_LOW = -118): continuous across root box sx=-3..40!
    place_liftarm_x("32278", DBG, -3, 15, Y_LOW, 9.5, "spar_rear_lo")      # -3..12
    place_liftarm_x("32278", DBG, 12, 15, Y_LOW, 9.5, "spar_rear_lo")      # 12..27
    place_liftarm_x("41239", DBG, 27, 13, Y_LOW, 9.5, "spar_rear_lo")      # 27..40
    # Staggered Rear Lower Splices placed at sz = 8 (completely clear of Ribs & Flap/Aileron cove!)
    place_liftarm_x("32523", LBG, 11, 3, Y_LOW, 8.5, "spar_splice")        # 11..14
    place_liftarm_x("32523", LBG, 25, 3, Y_LOW, 8.5, "spar_splice")        # 25..28

    # Upper Chord (Y_HIGH = -158): anchored at sx=3..30, stopping cleanly at sx=29 BEFORE outer wing step-down!
    place_liftarm_x("32316", DBG,  3,  5, Y_HIGH, 9.5, "spar_rear_hi")     #  3..8  (anchors into root sx=3!)
    place_liftarm_x("40490", DBG,  8,  9, Y_HIGH, 9.5, "spar_rear_hi")     #  8..17
    place_liftarm_x("41239", DBG, 17, 13, Y_HIGH, 9.5, "spar_rear_hi")     # 17..30 (solid over Transfer Bay!)
    # Upper Rear Splices at sz = 10 (above flap/aileron cove: 7|8 -> 6..9, 16|17 -> 16..19 -> clear of ribs!)
    place_liftarm_x("32523", LBG,  6, 3, Y_HIGH, 10.5, "spar_splice")
    place_liftarm_x("32523", LBG, 16, 3, Y_HIGH, 10.5, "spar_splice")

    # Root-box pins locking spars through sx = -4 and sx = +3 root walls
    for sy_pin in (Y_LOW, Y_HIGH):
        m.place_free("2780", BLACK, cx_stud=-3.0, cy_plate=sy_pin, cz_stud=5.5, rot=rot_y_mat(90), custom_shape="pin_z")
        m.place_free("2780", BLACK, cx_stud= 3.5, cy_plate=sy_pin, cz_stud=5.5, rot=rot_y_mat(90), custom_shape="pin_z")
    m.place_free("2780", BLACK, cx_stud=-3.0, cy_plate=Y_LOW,  cz_stud=9.5, rot=rot_y_mat(90), custom_shape="pin_z")
    m.place_free("2780", BLACK, cx_stud= 3.5, cy_plate=Y_LOW,  cz_stud=9.5, rot=rot_y_mat(90), custom_shape="pin_z")
    m.place_free("2780", BLACK, cx_stud= 3.5, cy_plate=Y_HIGH, cz_stud=9.5, rot=rot_y_mat(90), custom_shape="pin_z")

    # --- C) 8 TECHNIC RIBS (Rib #1..#8 at sx = 4, 10, 15, 19, 22, 28, 34, 39) ---
    RIB_STATIONS = (4, 10, 15, 19, 22, 28, 34, 39)
    HINGE_BEARING_RIBS = {4, 19, 22, 39}
    DRIVE_BEARING_RIBS = {4, 10, 15, 19}

    for rx in RIB_STATIONS:
        cx_r = rx + 0.5
        is_full_height = rx < 30

        # 1) Front Rib Post & Sandwich around Front Spar (sz = 5):
        if rx < 39:
            m.place_grid("6541", DBG, rx, 13, 4, high_dir="pz")
            if is_full_height:
                m.place_grid("6541", DBG, rx, 18, 4, high_dir="pz")
                for sy_sp in (16, 17):
                    m.place_grid("3024", DBG, rx, sy_sp, 4, high_dir="pz")

        if is_full_height:
            m.place_free("32523", LBG, cx_stud=cx_r, cy_plate=Y_MID, cz_stud=6.5, rot=R_VERT, custom_shape="rib_post")
            for yp in (Y_LOW, Y_HIGH):
                if rx < 39:
                    m.place_free("6558", BLACK, cx_stud=cx_r, cy_plate=yp, cz_stud=5.5, rot=rot_y_mat(90), custom_shape="pin_z")
                else:
                    m.place_free("2780", BLACK, cx_stud=cx_r, cy_plate=yp, cz_stud=6.0, rot=rot_y_mat(90), custom_shape="pin_z")
        else:
            # Tapered outer ribs (sx = 34, 39): low-profile 6541 behind Front Spar + top plate spacer
            m.place_grid("6541", DBG, rx, 13, 6, high_dir="pz")
            for sy_sp in (16, 17, 18):
                m.place_grid("3024", DBG, rx, sy_sp, 6, high_dir="pz")
            m.place_free("6558" if rx < 39 else "2780", BLACK, cx_stud=cx_r, cy_plate=Y_LOW, cz_stud=(5.5 if rx < 39 else 6.0), rot=rot_y_mat(90), custom_shape="pin_z")

        # 2) Mid Aileron Drive Bearing Column (sz = 7..9) for inboard drive shaft (sx = 4..19)
        if rx in DRIVE_BEARING_RIBS:
            m.place_grid("3700", DBG, rx, 13, 7, high_dir="px")  # lower rib support
            m.place_grid("3023", DBG, rx, 16, 7, high_dir="px")
            m.place_grid("3023", DBG, rx, 17, 7, high_dir="px")
            m.place_grid("3700", DBG, rx, 18, 7, high_dir="px")  # EXACT bearing hole at Z=160, Y_HIGH=-158!

        # 3) Rear Rib Post & Flap/Aileron Hinge Bearing (sz = 9, 10, 11..13)
        if is_full_height:
            m.place_free("32523", LBG, cx_stud=cx_r, cy_plate=Y_MID, cz_stud=10.5, rot=R_VERT, custom_shape="rib_post")
            m.place_free("2780", BLACK, cx_stud=cx_r, cy_plate=Y_LOW,  cz_stud=10.0, rot=rot_y_mat(90), custom_shape="pin_z")
            m.place_free("2780", BLACK, cx_stud=cx_r, cy_plate=Y_HIGH, cz_stud=10.0, rot=rot_y_mat(90), custom_shape="pin_z")
        else:
            # Tapered outer ribs (sx = 34, 39): low rear 6541 at sz = 10 pinned into Lower Rear Spar
            m.place_grid("6541", DBG, rx, 13, 10, high_dir="pz")
            for sy_sp in (16, 17, 18):
                m.place_grid("3024", DBG, rx, sy_sp, 10, high_dir="pz")
            m.place_free("2780", BLACK, cx_stud=cx_r, cy_plate=Y_LOW, cz_stud=10.0, rot=rot_y_mat(90), custom_shape="pin_z")

        # Exact 3700 hinge-shaft bearing on Rib #1 (4), #4 (19), #5 (22), #8 (39)
        if rx in HINGE_BEARING_RIBS:
            m.place_grid("3700", DBG, rx, 13, 11, high_dir="px")  # Z ∈ [220,260], hole DEAD ON Z=240, Y_LOW=-118!

    # Lightweight upper skin support caps STRICTLY at open sz slots (skipping Liftarm & 32523 slots sz=5,6,9,10!)
    for rx in (4, 10, 15, 19):
        m.fill_layer({(rx, sz): LBG for sz in (2, 3) if sz >= wing_le_sz(rx) + 2 and m.is_free(rx, rx + 1, 20, 21, sz, sz + 1)}, sy0=20, kind="plate", grain="z")
    for rx in (22, 28):
        m.fill_layer({(rx, sz): LBG for sz in (2, 3, 7, 8) if sz >= wing_le_sz(rx) + 2 and m.is_free(rx, rx + 1, 20, 21, sz, sz + 1)}, sy0=20, kind="plate", grain="z")
    for rx in (34, 39):
        m.fill_layer({(rx, sz): LBG for sz in (7, 8) if m.is_free(rx, rx + 1, 18, 19, sz, sz + 1)}, sy0=18, kind="plate", grain="z")

    # ========================================================================
    # STEP 3: Mechanism #1 — Inboard Flap (0° -> +40° DOWN) + Root Yellow Lever
    # ========================================================================
    m.next_step("Meccanismo 1: Leva Flap + Albero (Z=240) + Flap Interno (sx=5..18)", "Flap Control System")

    # 1) Flap Horizontal Cross-Shaft along (Z = 240, Y_LOW = -118), X = [-79.6 .. 399.0]
    m.place_free("3708",  BLACK,  cx_stud=2.0,  cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(0),  custom_shape="flap_axle")   # [-79.6, 159.6]
    m.place_free("59443", YELLOW, cx_stud=8.0,  cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(90), custom_shape="flap_joiner") # [140, 180]
    m.place_free("3707",  BLACK,  cx_stud=12.0, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(0),  custom_shape="flap_axle")   # [160.4, 319.6]
    m.place_free("59443", YELLOW, cx_stud=16.0, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(90), custom_shape="flap_joiner") # [300, 340]
    m.place_free("3705",  BLACK,  cx_stud=18.0, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(0),  custom_shape="flap_axle")   # [320.4, 399.0] (stops cleanly inside Rib #4!)

    # Retaining bushes keeping Flap cross-shaft centered axially
    m.place_free("3713", YELLOW, cx_stud=-1.5, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(90), custom_shape="flap_bush")   # [-40, -20]
    m.place_free("3713", YELLOW, cx_stud= 2.5, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(90), custom_shape="flap_bush")   # [+40, +60]

    # 2) Cockpit Flap Lever (left console sx = -3, X = [-60, -40], keyed to Z=240 shaft via 32064a!)
    m.place_grid("32064a", YELLOW, -3, 13, 11, high_dir="px")  # sy=13..16, sz=11..13
    for sy_l in (16, 19, 22):
        m.place_free("3062b", BLACK, cx_stud=-2.5, cy_plate=sy_l + 1.5, cz_stud=12.5, rot=rot_y_mat(0), custom_shape="flap_lever")
    m.place_free("3062b", YELLOW, cx_stud=-2.5, cy_plate=26.5, cz_stud=12.5, rot=rot_y_mat(0), custom_shape="flap_knob")

    # 3) Moving Inboard Flap Surface (sx = 5..18, 14 studs long; clamped via 3 x 32064a!)
    #    Plates at sz = 12..16 (starting on hinge centerline Z=240!) clip directly onto rear stud (sz=12)
    #    of each 32064a clamp -> ZERO collision with Rib posts at sz=10 through full 0 -> +40 deg sweep!
    for sxc in (6, 12, 17):
        m.place_grid("32064a", YELLOW, sxc, 13, 11, high_dir="px")

    flap_bot = {}
    flap_core = {}
    flap_top = {}
    flap_tile = {}
    for sx in range(5, 19):
        for sz in range(12, 16):
            flap_bot[(sx, sz)] = RED
            flap_top[(sx, sz)] = RED
            flap_tile[(sx, sz)] = YELLOW if sz == 15 else RED
        for sz in range(13, 16):
            flap_core[(sx, sz)] = RED
    m.fill_layer(flap_bot,  sy0=12, kind="plate", grain="x")
    for sy_c in (13, 14, 15):
        m.fill_layer(flap_core, sy0=sy_c, kind="plate", grain=("x" if sy_c % 2 else "z"), stagger=sy_c % 2)
    m.fill_layer(flap_top,  sy0=16, kind="plate", grain="x")
    m.fill_layer(flap_tile, sy0=17, kind="tile",  grain="x")

    # ========================================================================
    # STEP 4: Mechanism #2 — Cloche -> 90° Bevel Gears -> Z-Crank Transfer -> Outboard Aileron
    # ========================================================================
    m.next_step("Meccanismo 2: Cloche -> Ingranaggi Conici 90° -> Rinvio Z-Crank (6632+32316) -> Alettone", "Aileron Control System")

    # 1) Cloche Z-shaft on exact centerline X = 0.0, Y_HIGH = -158.0 (Z = 170.4 .. 409.6)
    m.place_free("3708", BLACK, cx_stud=0.0, cy_plate=Y_HIGH, cz_stud=14.5, rot=rot_y_mat(90), custom_shape="cloche_axle")
    # Central 12T Double Bevel Gear (Black) + 1/2 Bush shimming cleanly ahead of sz=10 bulkhead!
    m.place_free("32270",  BLACK,  cx_stud=0.0, cy_plate=Y_HIGH, cz_stud=9.0,  rot=rot_y_mat(0), custom_shape="cloche_gear")
    m.place_free("32123b", YELLOW, cx_stud=0.0, cy_plate=Y_HIGH, cz_stud=9.75, rot=rot_y_mat(0), custom_shape="cloche_bush")
    # Cloche Stick Clamp (32064a Yellow at sy=18..21, sz=16) + flanking 3713 bushes + 15573 Jumper + 3062b column!
    m.place_grid("32064a", YELLOW, -1, 18, 16, high_dir="pz")
    m.place_free("3713", YELLOW, cx_stud=0.0, cy_plate=Y_HIGH, cz_stud=15.5, rot=rot_y_mat(0), custom_shape="cloche_bush")
    m.place_free("3713", YELLOW, cx_stud=0.0, cy_plate=Y_HIGH, cz_stud=17.5, rot=rot_y_mat(0), custom_shape="cloche_bush")
    m.place_grid("15573", BLACK, -1, 21, 16, high_dir="pz")
    for sy_s in (22, 25, 28):
        m.place_free("3062b", BLACK, cx_stud=0.0, cy_plate=sy_s + 1.5, cz_stud=16.5, rot=rot_y_mat(0), custom_shape="cloche_stick")
    m.place_free("3062b", RED, cx_stud=0.0, cy_plate=32.5, cz_stud=16.5, rot=rot_y_mat(0), custom_shape="cloche_grip")

    # 2) Inboard Aileron Drive Shaft along (Z = 160, Y_HIGH = -158), X = [18.4 .. 417.6]
    m.place_free("32270", LBG,    cx_stud=1.0,  cy_plate=Y_HIGH, cz_stud=Z_DRIVE, rot=rot_y_mat(90), custom_shape="ail_gear_in")
    m.place_free("3713",  YELLOW, cx_stud=2.0,  cy_plate=Y_HIGH, cz_stud=Z_DRIVE, rot=rot_y_mat(90), custom_shape="ail_bush_in")
    # 3-piece coupled axle spanning X=18.4 -> 417.6 (clear of every rib, ending flush with outer 6632 crank!)
    m.place_free("3707",  BLACK,  cx_stud=4.9,  cy_plate=Y_HIGH, cz_stud=Z_DRIVE, rot=rot_y_mat(0),  custom_shape="ail_axle_in")   # [18.4, 177.6]
    m.place_free("59443", YELLOW, cx_stud=8.9,  cy_plate=Y_HIGH, cz_stud=Z_DRIVE, rot=rot_y_mat(90), custom_shape="ail_joiner_in") # [158, 198]
    m.place_free("3705",  BLACK,  cx_stud=10.9, cy_plate=Y_HIGH, cz_stud=Z_DRIVE, rot=rot_y_mat(0),  custom_shape="ail_axle_in")   # [178.4, 257.6]
    m.place_free("59443", YELLOW, cx_stud=12.9, cy_plate=Y_HIGH, cz_stud=Z_DRIVE, rot=rot_y_mat(90), custom_shape="ail_joiner_in") # [238, 278]
    m.place_free("3707",  BLACK,  cx_stud=16.9, cy_plate=Y_HIGH, cz_stud=Z_DRIVE, rot=rot_y_mat(0),  custom_shape="ail_axle_in")   # [258.4, 417.6]
    m.place_free("3713",  YELLOW, cx_stud=18.5, cy_plate=Y_HIGH, cz_stud=Z_DRIVE, rot=rot_y_mat(90), custom_shape="ail_bush_in")   # [360, 380]

    # 3) 42025-Style Z-CRANK TRANSFER LINKAGE (Transfer Bay sx = 20..21, X = [400, 440])
    #    - Upper Twin Thin 2-Hole Cranks (2 x 41677 Yellow): keyed onto Z_DRIVE (Z=160, Y_HIGH=-158) at X=405 & 415
    #      No unused dangling 3rd hole -> guaranteed clearance ahead of Rear Spar at full +/-28 deg!
    m.place_free("41677", YELLOW, cx_stud=20.25, cy_plate=18.5, cz_stud=Z_DRIVE, rot=R_CRANK, custom_shape="crank_hi")
    m.place_free("41677", YELLOW, cx_stud=20.75, cy_plate=18.5, cz_stud=Z_DRIVE, rot=R_CRANK, custom_shape="crank_hi")
    #    - Horizontal Pushrod (32316 Yellow 1x5): passes cleanly through Rear Spar window at Y_MID=-138!
    m.place_free("32316", YELLOW, cx_stud=21.50, cy_plate=Y_MID, cz_stud=10.0, rot=R_PUSH, custom_shape="pushrod")
    #    - Lower Twin Thin 2-Hole Cranks (2 x 41677 Yellow): keyed onto Z_HINGE (Z=240, Y_LOW=-118) at X=405 & 415
    m.place_free("41677", YELLOW, cx_stud=20.25, cy_plate=16.0, cz_stud=Z_HINGE, rot=R_CRANK, custom_shape="crank_lo")
    m.place_free("41677", YELLOW, cx_stud=20.75, cy_plate=16.0, cz_stud=Z_HINGE, rot=R_CRANK, custom_shape="crank_lo")
    #    - 2 x 32062 Notched 2L Axles linking Cranks <-> Pushrod across X=[400, 440] at Y_MID=-138
    m.place_free("32062", BLACK, cx_stud=21.0, cy_plate=Y_MID, cz_stud=Z_DRIVE, rot=rot_y_mat(0), custom_shape="pin_crank_hi")
    m.place_free("32062", BLACK, cx_stud=21.0, cy_plate=Y_MID, cz_stud=Z_HINGE, rot=rot_y_mat(0), custom_shape="pin_crank_lo")

    # 4) Outboard Aileron Hinge Shaft along (Z = 240, Y_LOW = -118), X = [400.4 .. 799.6]
    m.place_free("3708",  BLACK,  cx_stud=26.0, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(0),  custom_shape="ail_axle_out")
    m.place_free("59443", YELLOW, cx_stud=32.0, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(90), custom_shape="ail_joiner_out") # [620, 660]
    m.place_free("3707",  BLACK,  cx_stud=36.0, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(0),  custom_shape="ail_axle_out")
    m.place_free("3713",  YELLOW, cx_stud=23.5, cy_plate=Y_LOW, cz_stud=Z_HINGE, rot=rot_y_mat(90), custom_shape="ail_bush_out")   # [460, 480]

    # 5) Moving Outboard Aileron Surface (sx = 23..38, 16 studs long; clamped via 3 x 32064a!)
    for sxc in (24, 29, 36):
        m.place_grid("32064a", YELLOW, sxc, 13, 11, high_dir="px")

    ail_bot = {}
    ail_core = {}
    ail_top = {}
    ail_tile = {}
    for sx in range(23, 39):
        c = wing_col(sx)
        for sz in range(12, 16):
            ail_bot[(sx, sz)] = c
            ail_top[(sx, sz)] = c
            ail_tile[(sx, sz)] = c
        for sz in range(13, 16):
            ail_core[(sx, sz)] = c
    m.fill_layer(ail_bot,  sy0=12, kind="plate", grain="x")
    for sy_c in (13, 14, 15):
        m.fill_layer(ail_core, sy0=sy_c, kind="plate", grain=("x" if sy_c % 2 else "z"), stagger=sy_c % 2)
    m.fill_layer(ail_top,  sy0=16, kind="plate", grain="x")
    m.fill_layer(ail_tile, sy0=17, kind="tile",  grain="x")

    # ========================================================================
    # STEP 5: Thin Closed Wing Shell (Lower 1-Plate Skin, Seamless Leading Edge & Tricolore Tip)
    # ========================================================================
    m.next_step("Rivestimento sottile chiuso: pelle inferiore (1 plate), bordo d'attacco curvo e tip Tricolore", "Lower Skin & Leading Edge")

    # 1) Thin 1-Plate Lower Wing Skin (sy = 12): stops cleanly at Rear Spar sz = 9 (Z=200) ahead of Flap/Aileron
    bot_skin = {}
    for sx in range(4, 45):
        z0 = wing_le_sz(sx)
        c = wing_col(sx)
        z_end = 10 if sx <= 39 else wing_te_sz(sx)
        for sz in range(z0, z_end):
            if m.is_free(sx, sx + 1, 12, 13, sz, sz + 1):
                bot_skin[(sx, sz)] = c
        if sx in HINGE_BEARING_RIBS:
            for sz in range(10, 13):
                if m.is_free(sx, sx + 1, 12, 13, sz, sz + 1):
                    bot_skin[(sx, sz)] = c
    m.fill_layer(bot_skin, sy0=12, kind="plate", grain="x")

    # 2) Seamless Sculpted Airfoil Leading Edge (zero front-view gaps; stops before Front Spar sz=5)
    for sx in range(4, 40):
        z0 = wing_le_sz(sx)
        c = wing_col(sx)
        top_y = upper_skin_sy(sx)
        # Underside curved airfoil flare (sy = 13..15)
        if m.is_free(sx, sx + 1, 13, 15, z0, z0 + 2):
            m.place_grid("24201", c, sx, 13, z0, high_dir="pz")
        # Upper curved leading edge (2-stage rounded camber meeting top_y skin cleanly)
        if m.is_free(sx, sx + 1, top_y - 2, top_y, z0, z0 + 2):
            m.place_grid("11477", c, sx, top_y - 2, z0, high_dir="pz")
        if m.is_free(sx, sx + 1, top_y, top_y + 2, z0 + 1, z0 + 3):
            m.place_grid("11477", c, sx, top_y, z0 + 1, high_dir="pz")

    # Fill continuous interlocking Red/Green nose plates behind 24201 & below 11477 (zero vertical gaps!)
    for sy_n in range(15, 19):
        ncells = {}
        for sx in range(4, 40):
            z0 = wing_le_sz(sx)
            top_y = upper_skin_sy(sx)
            if sy_n >= top_y - 2:
                continue
            for sz in (z0, z0 + 1):
                if m.is_free(sx, sx + 1, sy_n, sy_n + 1, sz, sz + 1):
                    ncells[(sx, sz)] = wing_col(sx)
        if ncells:
            m.fill_layer(ncells, sy0=sy_n, kind="plate", grain="x")

    # Continuous top bridge from upper leading edge curve (z0+3) to removable panel boundary
    for sx in range(4, 40):
        z0 = wing_le_sz(sx)
        c = wing_col(sx)
        top_y = upper_skin_sy(sx)
        z_panel = max(3, z0 + 3)
        for sz in range(z0 + 3, z_panel):
            if m.is_free(sx, sx + 1, top_y, top_y + 1, sz, sz + 1):
                m.place_grid("3024", c, sx, top_y, sz, high_dir="pz")
            if m.is_free(sx, sx + 1, top_y + 1, top_y + 2, sz, sz + 1):
                m.place_grid("3070b", c, sx, top_y + 1, sz, high_dir="pz")

    # 3) Wingtip Bearing Shroud & Smooth Rounded Tricolore Tip Cap (sx = 40..44, Green -> White -> Red!)
    for sx in range(40, 44):
        z0 = wing_le_sz(sx)
        c = wing_col(sx)
        if m.is_free(sx, sx + 1, 13, 15, z0, z0 + 2):
            m.place_grid("24201", c, sx, 13, z0, high_dir="pz")
        if m.is_free(sx, sx + 1, 17, 19, z0, z0 + 2):
            m.place_grid("11477", c, sx, 17, z0, high_dir="pz")
    for sy in range(13, 19):
        tcells = {}
        for sx in range(40, 45):
            z0, z1 = wing_le_sz(sx), wing_te_sz(sx)
            c = wing_col(sx)
            for sz in range(z0, z1):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    if (sy in (14, 15, 16, 17)) and sx <= 42 and (z0 + 1 <= sz <= z1 - 2):
                        continue
                    tcells[(sx, sz)] = c
        if tcells:
            m.fill_layer(tcells, sy0=sy, kind="plate", grain="x")
    # Smooth wingtip rounded top slopes & tiles (sy = 19, 20)
    tip_plate = {}
    tip_tile = {}
    for sx in range(40, 45):
        z0, z1 = wing_le_sz(sx), wing_te_sz(sx)
        c = wing_col(sx)
        for sz in range(z0 + 1, z1 - 1):
            if m.is_free(sx, sx + 1, 19, 20, sz, sz + 1):
                tip_plate[(sx, sz)] = c
            if m.is_free(sx, sx + 1, 20, 21, sz, sz + 1):
                tip_tile[(sx, sz)] = c
    m.fill_layer(tip_plate, sy0=19, kind="plate", grain="x")
    m.fill_layer(tip_tile,  sy0=20, kind="tile",  grain="x")
    # Curved shroud behind tip cap over hinge bearing sx=39..40
    for sx in (39, 40):
        c = wing_col(sx)
        if m.is_free(sx, sx + 1, 19, 21, 9, 11):
            m.place_grid("11477", c, sx, 19, 9, high_dir="nz")

    # ========================================================================
    # STEP 6, 7, 8: Three Pop-Off Thin Upper Skin Panels (1-Click Removable!)
    # Placed strictly at sy=21..23 (inboard sx<=29) and sy=19..21 (outboard sx=30..39)
    # with curved aft shrouds at sz = 9..11 clearing Flap/Aileron!
    # ========================================================================
    def build_upper_panel(step_title: str, section_tag: str, sx_start: int, sx_end: int):
        m.next_step(step_title, section_tag)
        p_cells = {}
        t_cells = {}
        shroud_done_cols = []
        for sx in range(sx_start, sx_end):
            top_y = upper_skin_sy(sx)
            z_start = max(3, wing_le_sz(sx) + 3)
            c = wing_col(sx)
            # Flat upper skin deck up to sz = 9 (2 plates thick: structural plate + smooth tile!)
            for sz in range(z_start, 9):
                p_cells[(sx, sz, top_y)] = c
                t_cells[(sx, sz, top_y + 1)] = c
            # Curved aft flap/aileron cove shroud (sz = 9..11) curving smoothly down toward hinge slot
            # NOTE: 11477 with high_dir="nz" slopes DOWN toward +Z (trailing edge)!
            if m.is_free(sx, sx + 1, top_y, top_y + 2, 9, 11):
                m.place_grid("11477", c, sx, top_y, 9, high_dir="nz")
                shroud_done_cols.append((sx, top_y))

        # Group by vertical level so fill_layer creates crisp interlocking plates/tiles
        for y_lvl in sorted({y for (_, _, y) in p_cells}):
            sub = {(sx, sz): c for (sx, sz, y), c in p_cells.items() if y == y_lvl and m.is_free(sx, sx + 1, y_lvl, y_lvl + 1, sz, sz + 1)}
            if sub:
                m.fill_layer(sub, sy0=y_lvl, kind="plate", grain="x")
        for y_lvl in sorted({y for (_, _, y) in t_cells}):
            sub = {(sx, sz): c for (sx, sz, y), c in t_cells.items() if y == y_lvl and m.is_free(sx, sx + 1, y_lvl, y_lvl + 1, sz, sz + 1)}
            if sub:
                m.fill_layer(sub, sy0=y_lvl, kind="tile", grain="x")

    build_upper_panel("Pannello superiore interno apribile (sopra Flap & albero alettone, sx=4..18)", "Panel Inboard", 4, 19)
    build_upper_panel("Sportello di ispezione rinvio Z-Crank (41677 + 32316, sx=19..22)", "Panel Transfer", 19, 23)
    build_upper_panel("Pannello superiore esterno apribile (rastremato fino a tip Tricolore, sx=23..39)", "Panel Outboard", 23, 39)

    return m


# ============================================================================
# Strict Static 3D Studio Audit + Dynamic Kinematic Sweep Audit
# ============================================================================

AXLE_KEYS = {"3705", "3706", "3707", "3708", "4519", "32073", "32062"}
PIN_KEYS = {"2780", "3673", "6558"}
GEAR_KEYS = {"32270"}
BUSH_JOINER_KEYS = {"3713", "32123b", "59443"}
LIFTARM_KEYS = {"32523", "32316", "32524", "40490", "32525", "41239", "32278", "6632", "41677"}
HOLE_BRICK_KEYS = {"6541", "3700", "3701", "3894", "3702", "2730", "3895", "3703", "32064a"}


def audit_technic_collisions(model: LDrawModel) -> List[str]:
    """
    Studio-grade 3D AABB collision check across ALL Technic elements (Liftarms, Pins, Axles,
    Gears, Bushes, Joiners) allowing only legal pin-through-hole, axle-through-hole,
    and bevel gear teeth meshing.
    """
    issues: List[str] = []
    eps = 0.6  # LDU tolerance for flush touching
    n = len(model.parts)

    def aabb_hit(a, b) -> bool:
        return (a[0] + eps < b[1] and a[1] - eps > b[0] and
                a[2] + eps < b[3] and a[3] - eps > b[2] and
                a[4] + eps < b[5] and a[5] - eps > b[4])

    for i in range(n):
        pi = model.parts[i]
        if PARTS[pi.part_key].solid_voxels:
            continue
        for j in range(i + 1, n):
            pj = model.parts[j]
            ki, kj = pi.part_key, pj.part_key
            if not aabb_hit(pi.wbbox, pj.wbbox):
                continue

            # Rule 1: Axles can legally pierce holes in Technic bricks, liftarms, gears, bushes, joiners
            hole_carriers = HOLE_BRICK_KEYS | LIFTARM_KEYS | GEAR_KEYS | BUSH_JOINER_KEYS
            if (ki in AXLE_KEYS and kj in hole_carriers) or (kj in AXLE_KEYS and ki in hole_carriers):
                continue
            # Rule 2: Pins can legally pierce holes in Technic bricks & liftarms
            pin_carriers = HOLE_BRICK_KEYS | LIFTARM_KEYS
            if (ki in PIN_KEYS and kj in pin_carriers) or (kj in PIN_KEYS and ki in pin_carriers):
                continue
            # Rule 3: 32270 double-bevel gears legally mesh at 90 degrees
            if ki in GEAR_KEYS and kj in GEAR_KEYS:
                continue

            bx0, bx1, by0, by1, bz0, bz1 = pi.wbbox
            cx0, cx1, cy0, cy1, cz0, cz1 = pj.wbbox
            issues.append(
                f"3D overlap: {ki}({pi.custom_shape}) vs {kj}({pj.section}/{pj.custom_shape}) "
                f"X[{max(bx0,cx0):.1f},{min(bx1,cx1):.1f}] Y[{max(by0,cy0):.1f},{min(by1,cy1):.1f}] Z[{max(bz0,cz0):.1f},{min(bz1,cz1):.1f}]"
            )
    return issues


def classify_part_group(pp: PlacedPart) -> str:
    """Assign each part to one of the 9 MPD/WebGL submodels for 1-click Hinge rotation & inspection."""
    if pp.section == "Panel Inboard":
        return "sub_pannello_interno.ldr"
    if pp.section == "Panel Transfer":
        return "sub_pannello_rinvio.ldr"
    if pp.section == "Panel Outboard":
        return "sub_pannello_esterno.ldr"

    cs = pp.custom_shape or ""
    if cs in ("flap_axle", "flap_joiner", "flap_bush", "flap_lever", "flap_knob"):
        return "sub_flap.ldr"
    if pp.section == "Flap Control System":
        return "sub_flap.ldr"

    if cs in ("cloche_axle", "cloche_gear", "cloche_bush", "cloche_stick", "cloche_grip"):
        return "sub_cloche.ldr"
    if pp.section == "Aileron Control System" and pp.part_key in ("32064a", "15573") and abs(pp.tx) < 5.0 and pp.tz > 300:
        return "sub_cloche.ldr"

    if cs in ("ail_gear_in", "ail_bush_in", "ail_axle_in", "ail_joiner_in", "crank_hi"):
        return "sub_albero_alettone_int.ldr"

    if cs in ("pushrod", "pin_crank_hi", "pin_crank_lo"):
        return "sub_biella_rinvio.ldr"

    if cs in ("crank_lo", "ail_axle_out", "ail_joiner_out", "ail_bush_out"):
        return "sub_alettone_est.ldr"
    if pp.section == "Aileron Control System":
        return "sub_alettone_est.ldr"

    return "struttura_ala_cava.ldr"


def _rot_part_pts(pp: PlacedPart, pivot: Tuple[float, float, float], rot3: Tuple[float, ...]) -> Tuple[float, float, float, float, float, float]:
    """Rotate all 8 local bbox corners of PlacedPart around world `pivot` and return world AABB."""
    spec = PARTS[pp.part_key]
    lx0, lx1, ly0, ly1, lz0, lz1 = spec.bbox
    px, py, pz = pivot
    xs, ys, zs = [], [], []
    for lx in (lx0, lx1):
        for ly in (ly0, ly1):
            for lz in (lz0, lz1):
                wx, wy, wz = mat_vec3(pp.rot, (lx, ly, lz))
                wx += pp.tx - px
                wy += pp.ty - py
                wz += pp.tz - pz
                rx, ry, rz = mat_vec3(rot3, (wx, wy, wz))
                xs.append(rx + px)
                ys.append(ry + py)
                zs.append(rz + pz)
    return (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))


def _crank_capsule_bbox(pp: PlacedPart, pivot: Tuple[float, float, float], rot3: Tuple[float, ...], end_z_offsets: Tuple[float, ...]) -> Tuple[float, float, float, float, float, float]:
    """
    Exact rounded-capsule envelope (radius 9.0 LDU at each hole end) of thin Liftarm 41677/6632
    rotated around `pivot`, avoiding artificial square AABB corner inflation (12.7 LDU vs 9.0 LDU).
    """
    px, py, pz = pivot
    ys, zs = [], []
    for z_off in end_z_offsets:
        wx, wy, wz = mat_vec3(pp.rot, (0.0, 0.0, z_off))
        wx += pp.tx - px
        wy += pp.ty - py
        wz += pp.tz - pz
        _, ry, rz = mat_vec3(rot3, (wx, wy, wz))
        ys.append(ry + py)
        zs.append(rz + pz)
    r = 9.0
    return (pp.wbbox[0], pp.wbbox[1], min(ys) - r, max(ys) + r, min(zs) - r, max(zs) + r)


def audit_kinematic_sweep(model: LDrawModel) -> List[str]:
    """
    Sweep BOTH moving assemblies across their full real-world deflection angles:
      - Inboard Flap   : 0 deg -> +40 deg DOWN (around X-axis through Y=-118, Z=240)
      - Outboard Aileron: -28 deg -> +28 deg (around X-axis through Y=-118, Z=240)
      - Upper Crank     : +28 deg -> -28 deg (around X-axis through Y=-158, Z=160)
      - Transfer Pushrod: follows exact 2D crank displacement (dZ = 20*sin(th), dY = -20*(1-cos(th)))
    Checks every swept envelope against stationary wing structure + upper skin panels!
    """
    issues: List[str] = []
    eps = 0.8
    static_groups = {"struttura_ala_cava.ldr", "sub_pannello_interno.ldr", "sub_pannello_rinvio.ldr", "sub_pannello_esterno.ldr"}
    statics = [p for p in model.parts if classify_part_group(p) in static_groups]
    flaps = [p for p in model.parts if classify_part_group(p) == "sub_flap.ldr"]
    ailerons = [p for p in model.parts if classify_part_group(p) == "sub_alettone_est.ldr"]
    in_shaft = [p for p in model.parts if classify_part_group(p) == "sub_albero_alettone_int.ldr"]
    pushrods = [p for p in model.parts if classify_part_group(p) == "sub_biella_rinvio.ldr"]

    def hit(a, b):
        return (a[0] + eps < b[1] and a[1] - eps > b[0] and
                a[2] + eps < b[3] and a[3] - eps > b[2] and
                a[4] + eps < b[5] and a[5] - eps > b[4])

    # 1) Flap sweep: 0 -> +40 deg DOWN (negative LDraw rot_x moves +Z TE to +Y DOWN)
    piv_hinge = (0.0, -Y_LOW * 8.0, Z_HINGE * 20.0)
    for deg in (5, 10, 15, 20, 25, 30, 35, 40):
        R = rot_x_mat(-deg)
        for fp in flaps:
            if fp.part_key in AXLE_KEYS or fp.part_key in BUSH_JOINER_KEYS:
                continue
            fb = _rot_part_pts(fp, piv_hinge, R)
            for sp in statics:
                if hit(fb, sp.wbbox):
                    issues.append(f"Flap {deg}deg hit: {fp.part_key}({fp.custom_shape}) vs {sp.part_key}({sp.section}) X[{sp.wbbox[0]:.0f},{sp.wbbox[1]:.0f}] Y[{sp.wbbox[2]:.0f},{sp.wbbox[3]:.0f}] Z[{sp.wbbox[4]:.0f},{sp.wbbox[5]:.0f}]")

    # 2) Aileron + Transfer Z-Crank sweep: -28 .. +28 deg
    piv_drive = (0.0, -Y_HIGH * 8.0, Z_DRIVE * 20.0)
    for deg in (-28, -21, -14, -7, 7, 14, 21, 28):
        R_ail = rot_x_mat(-deg)       # -deg -> TE down
        R_hi = rot_x_mat(deg)         # +deg -> upper crank opposes lower crank
        # Aileron + lower cranks vs statics
        for ap in ailerons:
            if ap.part_key in AXLE_KEYS or ap.part_key in BUSH_JOINER_KEYS:
                continue
            if ap.part_key == "41677":
                ab = _crank_capsule_bbox(ap, piv_hinge, R_ail, (0.0, 20.0))
            else:
                ab = _rot_part_pts(ap, piv_hinge, R_ail)
            for sp in statics:
                if hit(ab, sp.wbbox):
                    issues.append(f"Aileron {deg}deg hit: {ap.part_key}({ap.custom_shape}) vs {sp.part_key}({sp.section}) X[{sp.wbbox[0]:.0f},{sp.wbbox[1]:.0f}] Y[{sp.wbbox[2]:.0f},{sp.wbbox[3]:.0f}] Z[{sp.wbbox[4]:.0f},{sp.wbbox[5]:.0f}]")

        # Upper 41677 cranks vs statics (using exact rounded capsule ends)
        for ip in in_shaft:
            if ip.part_key != "41677":
                continue
            ib = _crank_capsule_bbox(ip, piv_drive, R_hi, (0.0, 20.0))
            for sp in statics:
                if hit(ib, sp.wbbox):
                    issues.append(f"UpperCrank {deg}deg hit: {ip.part_key} vs {sp.part_key}({sp.section}) Z[{sp.wbbox[4]:.0f},{sp.wbbox[5]:.0f}]")

        # Pushrod (32316 + 32062 axles) translated by exact crank arc against statics
        dz = -20.0 * math.sin(math.radians(deg))
        dy = -20.0 * (1.0 - math.cos(math.radians(deg)))
        for pr in pushrods:
            pb = pr.wbbox
            p_swept = (pb[0], pb[1], pb[2] + dy, pb[3] - dy, pb[4] + dz, pb[5] + dz)
            for sp in statics:
                if hit(p_swept, sp.wbbox):
                    issues.append(f"Pushrod {deg}deg hit: {pr.part_key} vs {sp.part_key}({sp.section}) X[{sp.wbbox[0]:.0f},{sp.wbbox[1]:.0f}] Y[{sp.wbbox[2]:.0f},{sp.wbbox[3]:.0f}] Z[{sp.wbbox[4]:.0f},{sp.wbbox[5]:.0f}]")

    return issues


# ============================================================================
# 9-Submodel MPD Exporter & Custom Wing Viewer JSON Exporter
# ============================================================================

MPD_SUBMODELS = [
    ("struttura_ala_cava.ldr",      (0.0,   0.0,   0.0), "Struttura ala cava (culla, 2 longheroni, 8 centine, pelle inferiore e tip Tricolore)"),
    ("sub_pannello_interno.ldr",    (0.0,   0.0,   0.0), "Pannello superiore interno rimovibile (sopra Flap & albero alettone)"),
    ("sub_pannello_rinvio.ldr",     (0.0,   0.0,   0.0), "Sportello di ispezione rinvio Z-Crank (sopra 41677 + 32316)"),
    ("sub_pannello_esterno.ldr",    (0.0,   0.0,   0.0), "Pannello superiore esterno rimovibile (rastremato verso tip Tricolore)"),
    ("sub_flap.ldr",                (0.0, -Y_LOW * 8.0, Z_HINGE * 20.0), "Gruppo Flap mobile (leva gialla + albero Z=240 + 3x 32064a + Flap)"),
    ("sub_cloche.ldr",              (0.0, -Y_HIGH * 8.0, Z_DRIVE * 20.0), "Gruppo Cloche mobile (cloche + jumper 15573 + 32064a + asse Z + conico centrale)"),
    ("sub_albero_alettone_int.ldr", (0.0, -Y_HIGH * 8.0, Z_DRIVE * 20.0), "Albero comando alettone interno (conico DX + albero Z=160 + manovelle superiori 41677)"),
    ("sub_biella_rinvio.ldr",       (430.0, -Y_MID * 8.0, 200.0), "Biella di rinvio parallela (32316 + 2x asse con tacca 32062)"),
    ("sub_alettone_est.ldr",        (0.0, -Y_LOW * 8.0, Z_HINGE * 20.0), "Gruppo Alettone esterno mobile (manovelle inferiori 41677 + albero Z=240 + 3x 32064a + Alettone)"),
]


def export_v5_wing_mpd(model: LDrawModel, filepath: str) -> Dict[str, int]:
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    fmt = lambda v: "0" if abs(v) < 1e-6 else f"{v:.4f}".rstrip("0").rstrip(".")

    groups: Dict[str, List[PlacedPart]] = {name: [] for name, _, _ in MPD_SUBMODELS}
    for pp in model.parts:
        groups[classify_part_group(pp)].append(pp)
    assert sum(len(v) for v in groups.values()) == len(model.parts), "MPD submodel count mismatch!"

    main_name = os.path.basename(filepath)
    lines = [
        f"0 FILE {main_name}",
        f"0 {model.title} (MPD 9 Submodels)",
        f"0 Name: {main_name}",
        f"0 Author: {model.author}",
        "0 !LDRAW_ORG Model",
        "0 !LICENSE Redistributable under CCAL version 2.0",
        "",
    ]
    for name, (ox, oy, oz), _ in MPD_SUBMODELS:
        lines.append(f"1 16 {fmt(ox)} {fmt(oy)} {fmt(oz)} 1 0 0 0 1 0 0 0 1 {name}")
    lines.extend(["0 NOFILE", ""])

    for name, (ox, oy, oz), desc in MPD_SUBMODELS:
        lines.extend([
            f"0 FILE {name}",
            f"0 {desc}",
            f"0 Name: {name}",
            f"0 Author: {model.author}",
            "0 !LDRAW_ORG Model",
            "",
        ])
        for pp in groups[name]:
            spec = PARTS[pp.part_key]
            rstr = " ".join(fmt(v) for v in pp.rot)
            lines.append(
                f"1 {pp.color} {fmt(pp.tx - ox)} {fmt(pp.ty - oy)} {fmt(pp.tz - oz)} {rstr} {spec.ldraw}"
            )
        lines.extend(["0 NOFILE", ""])

    with open(filepath, "w") as f:
        f.write("\n".join(lines))
    return {name: len(groups[name]) for name, _, _ in MPD_SUBMODELS}


def export_wing_viewer_json(model: LDrawModel, include_panels: bool = True) -> dict:
    """Export viewer JSON (with optional removal of the 3 top inspection panels for cutaway renders!)."""
    vdata = model.export_viewer_data()
    if include_panels:
        return vdata
    hidden = {"Panel Inboard", "Panel Transfer", "Panel Outboard"}
    keep_idx = {i for i, pp in enumerate(model.parts) if pp.section not in hidden}
    # Use world Y-flipped boxes directly
    filtered_parts = [vdata["parts"][i] for i in range(len(model.parts)) if i in keep_idx]
    vdata["parts"] = filtered_parts
    return vdata


def export_interactive_html_data(model: LDrawModel) -> dict:
    """Compact JSON payload grouped into the 9 interactive mechanisms & removable panels for WebGL."""
    vdata = model.export_viewer_data()
    groups: Dict[str, list] = defaultdict(list)
    for i, pp in enumerate(model.parts):
        gname = classify_part_group(pp).replace(".ldr", "")
        groups[gname].append(vdata["parts"][i])
    return {
        "title": model.title,
        "colors": vdata["colors"],
        "groups": dict(groups),
        "pivots": {
            "y_low_ldu": Y_LOW * 8.0,
            "y_mid_ldu": Y_MID * 8.0,
            "y_high_ldu": Y_HIGH * 8.0,
            "z_drive_ldu": Z_DRIVE * 20.0,
            "z_hinge_ldu": Z_HINGE * 20.0,
        },
        "bom": vdata["bom"],
        "total_parts": len(model.parts),
    }


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description="Build Macchi M.33 v5_wing_lab Hollow Technic Semi-Wing Prototype.")
    parser.add_argument("--out-dir", default=os.path.join(root, "versions", "v5_wing_lab"))
    args = parser.parse_args()
    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)

    model = build_v5_wing_lab()

    print(f"=== {model.title} ===")
    print(f"Total parts placed    : {len(model.parts)}")
    print(f"Voxel collisions      : {len(model.collisions)}")
    for c in model.collisions[:15]:
        print("  VOXEL:", c)

    tech_issues = audit_technic_collisions(model)
    print(f"Technic 3D collisions : {len(tech_issues)}")
    for t in tech_issues[:15]:
        print("  STUDIO:", t)

    kin_issues = audit_kinematic_sweep(model)
    print(f"Kinematic collisions  : {len(kin_issues)}")
    for k in kin_issues[:15]:
        print("  KIN:", k)

    rb_gz = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch/catalog/elements.csv.gz"
    missing = model.verify_catalog(rb_gz)
    print(f"Catalog mismatches    : {len(missing)}")
    for msg in missing:
        print("  CATALOG:", msg)

    xs = [v for p in model.parts for v in (p.wbbox[0], p.wbbox[1])]
    ys = [v for p in model.parts for v in (p.wbbox[2], p.wbbox[3])]
    zs = [v for p in model.parts for v in (p.wbbox[4], p.wbbox[5])]
    wing_only = [p for p in model.parts if p.wbbox[0] >= 79.0]
    skin_only = [p for p in wing_only if p.section in ("Lower Skin & Leading Edge", "Panel Inboard", "Panel Transfer", "Panel Outboard")]
    print(f"Physical dimensions   : {(max(xs)-min(xs))*0.04:.1f} cm total width x {(max(zs)-min(zs))*0.04:.1f} cm len x {(max(ys)-min(ys))*0.04:.1f} cm H")
    print(f"Semi-wing span (sx>=4): {(max(xs)-80.0)*0.04:.1f} cm (matches v4 36.0 cm!)")
    print(f"Semi-wing parts (sx>=4): {len(wing_only)} parts ({len(wing_only)-len(skin_only)} skeleton+mech / {len(skin_only)} thin skin)")

    ldr_path  = os.path.join(out_dir, "macchi_m33_v5_wing_lab.ldr")
    mpd_path  = os.path.join(out_dir, "macchi_m33_v5_wing_lab.mpd")
    xml_path  = os.path.join(out_dir, "macchi_m33_v5_wing_lab_bricklink.xml")
    csv_path  = os.path.join(out_dir, "macchi_m33_v5_wing_lab_bom.csv")
    json_path = os.path.join(out_dir, "macchi_m33_v5_wing_lab_viewer_data.json")
    open_json = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch/v5_open_viewer.json"
    png_closed = os.path.join(out_dir, "macchi_m33_v5_wing_closed_4view.png")
    png_open   = os.path.join(out_dir, "macchi_m33_v5_wing_open_4view.png")

    model.export_ldraw(ldr_path)
    sub_counts = export_v5_wing_mpd(model, mpd_path)
    print("MPD submodels         :", sub_counts)
    model.export_bricklink_xml(xml_path)
    model.export_bom_csv(csv_path)

    with open(json_path, "w") as f:
        json.dump(export_wing_viewer_json(model, include_panels=True), f)
    with open(open_json, "w") as f:
        json.dump(export_wing_viewer_json(model, include_panels=False), f)

    render_4view(json_path, png_closed)
    render_4view(open_json, png_open)

    # Interactive WebGL data file in scratch for HTML embedding
    html_json = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch/v5_interactive_data.json"
    with open(html_json, "w") as f:
        json.dump(export_interactive_html_data(model), f)
    print(f"Exported v5_wing_lab ({len(model.export_viewer_data()['bom'])} unique lots): {out_dir}")


if __name__ == "__main__":
    main()
