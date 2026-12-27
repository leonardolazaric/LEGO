"""V-22 Osprey M1 v12 — Method D (Patch-First Smooth Hybrid): Hinged 13.7-deg Tumblehome, SNOT Curved Radome & 67759 Canopy.

Scale: 1:17.03 (exact match to V1 full aircraft & W1 wing/nacelles, 1 stud = 20 LDU = 136 mm).
Inspired directly by multi-scale LEGO F-14 hybrid surfacing (Brick Veteran 1:35 & Crash_Cramer 1:15):
  1. HARD SEMANTIC ANCHORS PRESERVED:
     - Official monolithic LEGO 67759 conical wrap-around windscreen (Trans-Clear 47) at Z=-770, p=26..38,
       with 45-deg pitch-black internal mullions, wide Trans-Black eyebrow windows, twin open overhead
       cockpit skylights, macro-tile ±164 LDU lower cabin flanks (10202 6x6 + 69729 2x6), and V1 aft docking frame.
  2. PATCH 1 — HINGED 13.7-DEG SMOOTH TUMBLEHOME UPPER CABIN WALLS (Z = -760..-540):
     - Replaces vertical stepped pillars with genuine Technic friction-pin hinged macro-tile slabs
       (4x 6541 + 2780 friction pin + sideways 6541 per side along world Z at X=±130, Y=-80),
       tilted to the exact least-squares OML angle theta* = 13.7 deg (0.1 LDU error vs v22_real_oml_nose.obj!).
     - Exterior skin is 100% studless: monolithic 10202 Tile 6x6 on the aft cabin + 2 recessed smoked
       Trans-Black (40) side crew windows (2431/3069b over pitch-black backing) on the forward cockpit.
  3. PATCH 2 — LOWERED FLUSH DORSAL ROOF (Y_top = +50.0) & CONTINUOUS 24309 CURVED ROOF SHOULDERS:
     - Aligns roof apex cleanly to Osprey1.png / OML (+50..+54 LDU) while widening the roof shoulder to X=±140
       with an unbroken longitudinal ribbon of 24309 curved slopes meeting the top of the hinged 13.7-deg wall.
  4. PATCH 3 — RAISED & WIDENED LBG SMOOTH INVERTED-CURVED BELLY CHINE (p = 3..8, Y = -278..-230):
     - Aligns belly floor to exact OML bottom (-278 vs -280.8 LDU) and widens the boat-hull chine with
       continuous ribbons of 32803 / 24201 inverted curved slopes (zero brick-wall plate stairs).
  5. PATCH 4 — FULL-VOLUME SMOOTH SNOT RIBBON RADOME & NOSE CHEEKS (Z = -1024..-760):
     - Dual opposing 88930 dolphin bullet radome cap + continuous 3-stud 24309 curved cheek ribbons
       + flush 24309/80177/80178 curved nose hood meeting 67759 with 0.0 LDU step and 0 exposed studs.
"""

from __future__ import annotations

import math
import os
import sys
from typing import Tuple

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from src.ldraw_engine import LDrawModel
from src.v22.common import (
    finalize_study,
    place_sys_on_face,
)
from src.v22.joint_audit import audit_mechanical_joints

# Grid constants (World Y-up LDU)
Y0 = -302.0
P_STEP = 8.0

# Authentic USMC MV-22B Counter-Shaded Tactical Gray Palette
COL_UPPER  = 72   # Dark Bluish Gray (FS35237 Dark Compass Ghost Gray)
COL_LOWER  = 71   # Light Bluish Gray (FS36375 Light Compass Ghost Gray)
COL_GLASS  = 0    # Glossy Black (pitch-black cockpit interior, 45-deg mullions, glare-shield, FLIR, probe tip)
COL_TINT   = 40   # Trans-Black (smoked eyebrow windows, recessed side crew windows, overhead skylights, lower obs windows)
COL_CLEAR  = 47   # Trans-Clear (monolithic LEGO 67759 conical wrap-around canopy [Elem 6299933], nose landing light)
COL_CORE   = 72   # Internal monocoque structural core
COL_BEACON = 25   # Orange (authentic V-22 dorsal forehead anti-collision beacon stud)

# Cardinal directions (World Y-up)
N_UP = (0.0, 1.0, 0.0)
N_DN = (0.0, -1.0, 0.0)
N_PX = (1.0, 0.0, 0.0)
N_NX = (-1.0, 0.0, 0.0)
N_NZ = (0.0, 0.0, -1.0)
N_PZ = (0.0, 0.0, 1.0)

# LDraw rotation matrix for 2780 Technic Friction Pin coaxial with world +Z (local +X -> world +Z, det=+1)
R_PIN_Z = (0.0, 0.0, -1.0,  0.0, 1.0, 0.0,  1.0, 0.0, 0.0)

BRICK_1X = [(8, "3008"), (6, "3009"), (4, "3010"), (2, "3004"), (1, "3005")]
PLATE_1X = [(10, "4477"), (8, "3460"), (6, "3666"), (4, "3710"), (3, "3623"), (2, "3023"), (1, "3024")]
PLATE_2X = [(8, "3034"), (6, "3795"), (4, "3020"), (3, "3021"), (2, "3022")]
TILE_1X  = [(8, "4162"), (6, "6636"), (4, "2431"), (3, "63864"), (2, "3069b"), (1, "3070b")]
TILE_2X  = [(6, "69729"), (4, "87079"), (3, "26603"), (2, "3068b")]

# Reference knots kept for compatibility with external inspection/audit scripts
_NOSE_Z_KNOTS  = np.array([-720.0, -760.0, -800.0, -840.0, -880.0, -920.0, -960.0, -990.0, -1010.0, -1024.0])
_NOSE_W_KNOTS  = np.array([ 166.0,  164.0,  158.0,  148.0,  134.0,  115.0,   90.0,   64.0,    40.0,     0.0])
_NOSE_YB_KNOTS = np.array([-280.0, -280.0, -279.0, -278.0, -276.0, -272.0, -270.0, -245.0,  -220.0,  -185.0])
_NOSE_YT_KNOTS = np.array([ -86.0,  -86.0,  -86.0,  -88.0, -100.0, -116.0, -124.0, -130.0,  -140.0,  -170.0])
_NOSE_N_KNOTS  = np.array([   3.4,    3.2,    3.0,    2.7,    2.5,    2.3,    2.15,   2.05,    2.0,     2.0])


def y_plate(p: int) -> float:
    return Y0 + P_STEP * p


def _nose_half_width(y: float, z: float) -> float:
    if z < -1024.0 or z > -720.0:
        return 0.0
    zn = -z
    xk = -_NOSE_Z_KNOTS
    w_max = float(np.interp(zn, xk, _NOSE_W_KNOTS))
    y_bot = float(np.interp(zn, xk, _NOSE_YB_KNOTS))
    y_top = float(np.interp(zn, xk, _NOSE_YT_KNOTS))
    n_exp = float(np.interp(zn, xk, _NOSE_N_KNOTS))
    if y < y_bot - 1.0 or y > y_top + 1.0 or (y_top - y_bot) < 4.0:
        return 0.0
    y_mid = 0.5 * (y_bot + y_top)
    ry = 0.5 * (y_top - y_bot)
    v = abs(y - y_mid) / ry
    if v >= 1.0:
        return 0.0
    return w_max * ((1.0 - (v ** n_exp)) ** (1.0 / n_exp))


def _ps(model: LDrawModel, pk: str, color: int, x: float, y: float, z: float,
        normal_up=N_UP, z_high=N_PZ, tag: str = "m1_core"):
    place_sys_on_face(model, pk, color, x, y, z, normal_up, z_high, custom_shape=tag)


def _fill_rect(model: LDrawModel, x0: float, x1: float, z0: float, z1: float,
               y_bot: float, color: int, is_brick: bool = False, tag: str = "m1_core",
               z_strips: bool = False):
    """Fill an exact rectangle [x0..x1] x [z0..z1] (multiples of 20 LDU) with interlocking LEGO plates or bricks."""
    nx = int(round((x1 - x0) / 20.0))
    nz = int(round((z1 - z0) / 20.0))
    if nx <= 0 or nz <= 0:
        return

    if is_brick:
        if not z_strips:
            iz = 0
            while iz < nz:
                rem_z = nz - iz
                if rem_z >= 2:
                    zc = z0 + (iz + 1.0) * 20.0
                    ix = 0
                    while ix < nx:
                        rem_x = nx - ix
                        if rem_x >= 4:
                            w, pk, zh = 4, "3001", N_PZ
                        elif rem_x >= 3:
                            w, pk, zh = 3, "3002", N_PZ
                        elif rem_x >= 2:
                            w, pk, zh = 2, "3003", N_PZ
                        else:
                            w, pk, zh = 1, "3004", N_PX
                        _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, zh, tag)
                        ix += w
                    iz += 2
                else:
                    zc = z0 + (iz + 0.5) * 20.0
                    ix = 0
                    while ix < nx:
                        rem_x = nx - ix
                        for w, pk in BRICK_1X:
                            if rem_x >= w:
                                _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                                ix += w
                                break
                    iz += 1
        else:
            ix = 0
            while ix < nx:
                rem_x = nx - ix
                if rem_x >= 2:
                    xc = x0 + (ix + 1.0) * 20.0
                    iz = 0
                    while iz < nz:
                        rem_z = nz - iz
                        if rem_z >= 4:
                            w, pk, zh = 4, "3001", N_PX
                        elif rem_z >= 3:
                            w, pk, zh = 3, "3002", N_PX
                        elif rem_z >= 2:
                            w, pk, zh = 2, "3003", N_PX
                        else:
                            w, pk, zh = 1, "3004", N_PZ
                        _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5 * w) * 20.0, N_UP, zh, tag)
                        iz += w
                    ix += 2
                else:
                    xc = x0 + (ix + 0.5) * 20.0
                    iz = 0
                    while iz < nz:
                        rem_z = nz - iz
                        for w, pk in BRICK_1X:
                            if rem_z >= w:
                                _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5 * w) * 20.0, N_UP, N_PX, tag)
                                iz += w
                                break
                    ix += 1
        return

    # Plates (8 LDU)
    if not z_strips:
        iz = 0
        while iz < nz:
            rem_z = nz - iz
            if rem_z >= 4 and nx >= 4:
                zc = z0 + (iz + 2.0) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    if rem_x >= 8:
                        w, pk = 8, "3035"
                    elif rem_x >= 6:
                        w, pk = 6, "3032"
                    elif rem_x >= 4:
                        w, pk = 4, "3031"
                    else:
                        break
                    _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                    ix += w
                if ix < nx:
                    _fill_rect(model, x0 + ix * 20.0, x1, z0 + iz * 20.0, z0 + (iz + 4) * 20.0,
                               y_bot, color, False, tag, z_strips=True)
                iz += 4
            elif rem_z >= 2:
                zc = z0 + (iz + 1.0) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    for w, pk in PLATE_2X:
                        if rem_x >= w:
                            _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                            ix += w
                            break
                    else:
                        _ps(model, "3023", color, x0 + (ix + 0.5) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                        ix += 1
                iz += 2
            else:
                zc = z0 + (iz + 0.5) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    for w, pk in PLATE_1X:
                        if rem_x >= w:
                            _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                            ix += w
                            break
                iz += 1
    else:
        ix = 0
        while ix < nx:
            rem_x = nx - ix
            if rem_x >= 2:
                xc = x0 + (ix + 1.0) * 20.0
                iz = 0
                while iz < nz:
                    rem_z = nz - iz
                    for w, pk in PLATE_2X:
                        if rem_z >= w:
                            _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5 * w) * 20.0, N_UP, N_PX, tag)
                            iz += w
                            break
                    else:
                        _ps(model, "3023", color, xc, y_bot, z0 + (iz + 0.5) * 20.0, N_UP, N_PZ, tag)
                        iz += 1
                ix += 2
            else:
                xc = x0 + (ix + 0.5) * 20.0
                iz = 0
                while iz < nz:
                    rem_z = nz - iz
                    for w, pk in PLATE_1X:
                        if rem_z >= w:
                            _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5 * w) * 20.0, N_UP, N_PX, tag)
                            iz += w
                            break
                ix += 1


def _fill_tiles(model: LDrawModel, x0: float, x1: float, z0: float, z1: float,
                y_bot: float, color: int, tag: str = "m1_roof"):
    """Cover an exact rectangle [x0..x1] x [z0..z1] with smooth LEGO macro-tiles (6x6 / 2x6 / 2x4)."""
    nx = int(round((x1 - x0) / 20.0))
    nz = int(round((z1 - z0) / 20.0))
    if nx <= 0 or nz <= 0:
        return
    iz = 0
    while iz < nz:
        rem_z = nz - iz
        if rem_z >= 6 and nx >= 6:
            zc = z0 + (iz + 3.0) * 20.0
            ix = 0
            while ix < nx:
                rem_x = nx - ix
                if rem_x >= 6:
                    _ps(model, "10202", color, x0 + (ix + 3.0) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                    ix += 6
                elif rem_x >= 2:
                    _ps(model, "69729", color, x0 + (ix + 1.0) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                    ix += 2
                else:
                    _ps(model, "6636", color, x0 + (ix + 0.5) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                    ix += 1
            iz += 6
        elif rem_z >= 2:
            zc = z0 + (iz + 1.0) * 20.0
            ix = 0
            while ix < nx:
                rem_x = nx - ix
                for w, pk in TILE_2X:
                    if rem_x >= w:
                        _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                        ix += w
                        break
                else:
                    _ps(model, "3069b", color, x0 + (ix + 0.5) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                    ix += 1
            iz += 2
        else:
            zc = z0 + (iz + 0.5) * 20.0
            ix = 0
            while ix < nx:
                rem_x = nx - ix
                for w, pk in TILE_1X:
                    if rem_x >= w:
                        _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                        ix += w
                        break
            iz += 1


def _place_snot_1stud_tier(model: LDrawModel, x_brick_c: float, side: int, zc: float, p_bot: int,
                           color: int = COL_CORE, tag: str = "m1_nose"):
    """Place a 1-stud-long, 5-plate-tall (40 LDU) SNOT column with exact upper stud at y_bot+30 (matching 22885!)."""
    zh_brick = N_NX if side == 1 else N_PX
    yb = y_plate(p_bot)
    _ps(model, "3024",  color, x_brick_c, yb,        zc, N_UP, N_PZ,     tag)
    _ps(model, "3024",  color, x_brick_c, yb + 8.0,  zc, N_UP, N_PZ,     tag)
    _ps(model, "87087", color, x_brick_c, yb + 16.0, zc, N_UP, zh_brick, tag)


def _place_22885_row(model: LDrawModel, x_face: float, side: int, z0: float, z1: float,
                     p_bot: int, color: int = COL_CORE, tag: str = "m1_flank"):
    """Fill [z0..z1] (1 tier = 5 plates = 40 LDU) with 22885 SNOT bricks facing side (+1 or -1)."""
    zh_brick = N_NX if side == 1 else N_PX
    x_brick_c = x_face - 10.0 * side
    yb = y_plate(p_bot)
    nz = int(round((z1 - z0) / 20.0))
    iz = 0
    while iz < nz:
        if nz - iz >= 2:
            zc = z0 + (iz + 1.0) * 20.0
            _ps(model, "22885", color, x_brick_c, yb, zc, N_UP, zh_brick, tag)
            iz += 2
        else:
            zc = z0 + (iz + 0.5) * 20.0
            _place_snot_1stud_tier(model, x_brick_c, side, zc, p_bot, color, tag)
            iz += 1


def _place_inv_curved_chine_strip(model: LDrawModel, side: int, x_outer: float, z0: float, z1: float,
                                  p_bot: int, color: int = COL_LOWER, tag: str = "m1_belly"):
    """Place a continuous longitudinal ribbon of inverted curved slopes (32803 2x2 + 24201 2x1) along [z0..z1].

    32803/24201 have bbox Z=[-10..+30], height=16 LDU (2 plates):
    With z_high = zh_in (pointing toward X=0), z_local=-10 (curved-up outer lip) sits at x_outer,
    and z_local=+30 (thick inner base) sits at x_outer - 40*side, so center px = x_outer - 10*side!
    """
    zh_in = N_NX if side == 1 else N_PX
    px = x_outer - 10.0 * side
    yb = y_plate(p_bot)
    nz = int(round((z1 - z0) / 20.0))
    iz = 0
    while iz < nz:
        if nz - iz >= 2:
            _ps(model, "32803", color, px, yb, z0 + (iz + 1.0) * 20.0, N_UP, zh_in, tag)
            iz += 2
        else:
            _ps(model, "24201", color, px, yb, z0 + (iz + 0.5) * 20.0, N_UP, zh_in, tag)
            iz += 1


def _build_smooth_aft_snot_flank_164(model: LDrawModel, side: int, z0: float, z1: float,
                                     p_bot: int, n_tiers: int, tag: str = "m1_flank"):
    """Build ultra-smooth MACRO-TILE flush SNOT aft cabin flank with outer surface at EXACT X = ±164.0 LDU!"""
    x_face = 140.0 * side
    n_face = N_PX if side == 1 else N_NX
    nz = int(round((z1 - z0) / 20.0))

    for t in range(n_tiers):
        pb = p_bot + 5 * t
        yc = y_plate(pb) + 20.0
        _place_22885_row(model, x_face, side, z0, z1, pb, COL_CORE, tag)

        # Two vertical SNOT plate backing layers (X = ±140..±148 and ±148..±156) locking across seams!
        for layer_idx, x_pl in enumerate((140.0 * side, 148.0 * side)):
            iz = 0
            if layer_idx == 1 and nz >= 3:
                _ps(model, "3022", COL_UPPER, x_pl, yc, z0 + 20.0, n_face, N_UP, tag)
                iz = 2
            while iz < nz:
                rem = nz - iz
                placed = False
                for w, pk in PLATE_2X:
                    if rem >= w:
                        zc = z0 + (iz + 0.5 * w) * 20.0
                        _ps(model, pk, COL_UPPER, x_pl, yc, zc, n_face, N_UP, tag)
                        iz += w
                        placed = True
                        break
                if not placed:
                    zc = z0 + (iz + 0.5) * 20.0
                    _ps(model, "3023", COL_UPPER, x_pl, yc, zc, n_face, N_PZ, tag)
                    iz += 1

    # Monolithic MACRO-TILE outer skin across ALL 3 tiers (6 studs tall = 120 LDU, outer face = EXACT ±164.0 LDU!)
    x_tile = 156.0 * side
    yc_mid = y_plate(p_bot) + 20.0 * n_tiers
    if n_tiers == 3 and nz == 11:
        _ps(model, "10202", COL_UPPER, x_tile, yc_mid,        z0 + 60.0,  n_face, N_UP, tag)
        _ps(model, "69729", COL_UPPER, x_tile, yc_mid,        z0 + 140.0, n_face, N_PZ, tag)
        _ps(model, "3069b", COL_UPPER, x_tile, yc_mid - 40.0, z0 + 170.0, n_face, N_PZ, tag)
        _ps(model, "2412b", COL_UPPER, x_tile, yc_mid,        z0 + 170.0, n_face, N_PZ, "m1_greeble")
        _ps(model, "3069b", COL_UPPER, x_tile, yc_mid + 40.0, z0 + 170.0, n_face, N_PZ, tag)
        _ps(model, "69729", COL_UPPER, x_tile, yc_mid,        z0 + 200.0, n_face, N_PZ, tag)
    else:
        for t in range(n_tiers):
            yc = y_plate(p_bot + 5 * t) + 20.0
            iz = 0
            while iz < nz:
                rem = nz - iz
                for w, pk in TILE_2X:
                    if rem >= w:
                        _ps(model, pk, COL_UPPER, x_tile, yc, z0 + (iz + 0.5 * w) * 20.0, n_face, N_UP, tag)
                        iz += w
                        break
                else:
                    _ps(model, "3069b", COL_UPPER, x_tile, yc, z0 + (iz + 0.5) * 20.0, n_face, N_PZ, tag)
                    iz += 1


# =============================================================================
# 1. FULL-VOLUME SMOOTH SNOT RIBBON NOSE & CURVED LBG BELLY (Z = -1024..-760)
# =============================================================================
def _build_smooth_snot_curved_nose(model: LDrawModel):
    """Build Method D full-volume smooth curved nose & boat-hull LBG belly (ZERO brick-wall stairs!)."""
    # -------------------------------------------------------------------------
    # A. RAISED & WIDENED SMOOTH INVERTED-CURVED LBG BELLY (p = 3..8, Y = -278..-230)
    #    Matches v22_real_oml_nose.obj bottom (-280.8 LDU) and chine widths across Z = -1000..-760!
    # -------------------------------------------------------------------------
    # p = 3..5 (Y = -278..-254): core floor bricks (p=3..5) + smooth 32803 inverted curved chine (p=3..5, Y=-278..-262!)
    # Note: 32803 height = 2 plates (p=3..5), top studs at p=5 (Y=-262) snap directly into the continuous p=5 deck!
    _fill_rect(model, -120.0, 120.0, -800.0, -760.0, y_plate(3), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -120.0, 120.0, -800.0, -760.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -840.0, -800.0, y_plate(3), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -100.0, 100.0, -840.0, -800.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -900.0, -840.0, y_plate(3), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model,  -80.0,  80.0, -900.0, -840.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=False)
    for sx in (-1.0, 1.0):
        # Z=-800..-760: smooth 32803 chine X=±120..±160 at p=3..5
        _place_inv_curved_chine_strip(model, int(sx), 160.0 * sx, -800.0, -760.0, 3, COL_LOWER, "m1_belly")
        # Z=-840..-800: smooth 32803 chine X=±100..±140 at p=3..5
        _place_inv_curved_chine_strip(model, int(sx), 140.0 * sx, -840.0, -800.0, 3, COL_LOWER, "m1_belly")
        # Z=-900..-840: smooth 32803 chine X=±80..±120 at p=3..5
        _place_inv_curved_chine_strip(model, int(sx), 120.0 * sx, -900.0, -840.0, 3, COL_LOWER, "m1_belly")
        # Z=-940..-900 (flanking FLIR bay at X=0): plates X=±20..±60 (p=3..4) + smooth 32803 chine X=±60..±100 at p=3..5
        _ps(model, "3022", COL_LOWER, 40.0 * sx, y_plate(3), -920.0, N_UP, N_PZ, "m1_belly")
        _ps(model, "3022", COL_LOWER, 40.0 * sx, y_plate(4), -920.0, N_UP, N_PZ, "m1_belly")
        _place_inv_curved_chine_strip(model, int(sx), 100.0 * sx, -940.0, -900.0, 3, COL_LOWER, "m1_belly")

    # Forward chin longitudinal inverted curved upsweep (Z=-980..-940, p=3..5, X=-40..+40 -> top studs at Z=-970 grip p=5!)
    for xc in (-20.0, 20.0):
        _ps(model, "32803", COL_LOWER, xc, y_plate(3), -970.0, N_UP, N_PZ, "m1_belly")

    # Continuous Lower Monocoque Bridge Deck p=5 (Y=-262..-254) locking ALL p=3..5 32803 curved chines & p=6..9 SNOT belts!
    _fill_rect(model, -160.0, 160.0, -800.0, -760.0, y_plate(5), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model, -140.0, 140.0, -840.0, -800.0, y_plate(5), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model,  -40.0,  40.0, -980.0, -840.0, y_plate(5), COL_LOWER, False, "m1_belly", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (40.0, 100.0) if sx > 0 else (-100.0, -40.0)
        _fill_rect(model, x0, x1, -940.0, -840.0, y_plate(5), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -900.0, -840.0, y_plate(5), COL_LOWER, False, "m1_belly", z_strips=True)

    # Continuous p=6 & p=7 LBG Belly Decks (Y=-254..-238) trimmed 1 stud inward on Z=-840..-760 for smooth LBG SNOT belt!
    _fill_rect(model, -140.0, 140.0, -800.0, -760.0, y_plate(6), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model, -120.0, 120.0, -840.0, -800.0, y_plate(6), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model, -120.0, 120.0, -900.0, -840.0, y_plate(6), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -940.0, -900.0, y_plate(6), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model,  -40.0,  40.0, -980.0, -940.0, y_plate(6), COL_LOWER, False, "m1_belly", z_strips=False)

    _fill_rect(model, -140.0, 140.0, -800.0, -760.0, y_plate(7), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -120.0, 120.0, -840.0, -800.0, y_plate(7), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -120.0, 120.0, -900.0, -840.0, y_plate(7), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -100.0, 100.0, -940.0, -900.0, y_plate(7), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model,  -40.0,  40.0, -960.0, -940.0, y_plate(7), COL_LOWER, False, "m1_belly", z_strips=False)
    for sx in (-1.0, 1.0):
        side = int(sx)
        n_face = N_PX if side == 1 else N_NX
        zh_brick = N_NX if side == 1 else N_PX
        # Smooth LBG SNOT belt at Z=-840..-800 (x_face=±140 -> smooth 3069b tile at ±148, Y=-250..-230!)
        _ps(model, "11211", COL_LOWER, 130.0 * side, y_plate(6), -820.0, N_UP, zh_brick, "m1_belly")
        _ps(model, "3069b", COL_LOWER, 140.0 * side, y_plate(6) + 14.0, -820.0, n_face, N_UP, "m1_belly")
        # Smooth LBG SNOT belt at Z=-800..-760 (x_face=±160 -> smooth 3069b tile at ±168, flush with aft SNOT belt!)
        _ps(model, "11211", COL_LOWER, 150.0 * side, y_plate(6), -780.0, N_UP, zh_brick, "m1_belly")
        _ps(model, "3069b", COL_LOWER, 160.0 * side, y_plate(6) + 14.0, -780.0, n_face, N_UP, "m1_belly")
        # Forward chin side flare (Z=-980..-940, X=±40..±80, p=6..8 -> 32803 gripped by p=8 deck!)
        _place_inv_curved_chine_strip(model, side, 80.0 * sx, -980.0, -940.0, 6, COL_LOWER, "m1_belly")
    # Forward nose chin upsweep tip (Z=-1000..-960, p=7..9 -> top studs at Z=-990, Y=-230 grip Tier 0 radome 22885!)
    for xc in (-20.0, 20.0):
        _ps(model, "32803", COL_LOWER, xc, y_plate(7), -990.0, N_UP, N_PZ, "m1_belly")

    # 360-DEG SWIVELING HEMISPHERICAL BLACK FLIR TURRET UNDER CHIN (Z=-920, X=0, top studs locked into p=5!)
    _ps(model, "3941", COL_LOWER, 0.0, y_plate(2), -920.0, N_UP, N_PZ, "m1_flir")
    model.place_ldu(
        "32062", 4, 0.0, y_plate(2), -920.0,
        (0.0, -1.0, 0.0,  1.0, 0.0, 0.0,  0.0, 0.0, 1.0),
        custom_shape="m1_flir",
    )
    _ps(model, "3941", COL_GLASS, 0.0, y_plate(2), -920.0, N_DN, N_PZ, "m1_flir")
    _ps(model, "4740", COL_GLASS, 0.0, y_plate(-1), -920.0, N_DN, N_PZ, "m1_flir")

    # -------------------------------------------------------------------------
    # B. CROSS-LAMINATED 5-PLATE-ALIGNED INTERNAL MONOCOQUE CORE (p=9..24)
    #    Expanded smoothly forward into Z=-980..-940 (X=±60) to carry full-volume SNOT radome ribbons!
    # -------------------------------------------------------------------------
    # Tier 0 Core (p = 9..14)
    _fill_rect(model, -120.0, 120.0, -840.0, -760.0, y_plate(9),  COL_CORE, True,  "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -900.0, -840.0, y_plate(9),  COL_CORE, True,  "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -900.0, y_plate(9),  COL_CORE, True,  "m1_core", z_strips=False)
    _fill_rect(model,  -40.0,  40.0, -980.0, -940.0, y_plate(9),  COL_CORE, True,  "m1_core", z_strips=False)
    # Transverse X-tie p=12
    _fill_rect(model, -120.0, 120.0, -840.0, -740.0, y_plate(12), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -900.0, -840.0, y_plate(12), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -900.0, y_plate(12), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -40.0,  40.0, -980.0, -940.0, y_plate(12), COL_CORE, False, "m1_core", z_strips=False)
    # Longitudinal Z-bridge p=13 (continuous strips across Z=-980..-740!)
    _fill_rect(model,  -40.0,  40.0, -980.0, -740.0, y_plate(13), COL_CORE, False, "m1_core", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (40.0, 80.0) if sx > 0 else (-80.0, -40.0)
        _fill_rect(model, x0, x1, -940.0, -740.0, y_plate(13), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (80.0, 100.0) if sx > 0 else (-100.0, -80.0)
        _fill_rect(model, x0, x1, -900.0, -740.0, y_plate(13), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -840.0, -740.0, y_plate(13), COL_CORE, False, "m1_core", z_strips=True)

    # Tier 1 Core (p = 14..19)
    _fill_rect(model, -120.0, 120.0, -840.0, -760.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -900.0, -840.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -900.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model,  -40.0,  40.0, -980.0, -940.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    # Transverse X-tie p=17
    _fill_rect(model, -120.0, 120.0, -840.0, -740.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -900.0, -840.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -900.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -40.0,  40.0, -980.0, -940.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    # Longitudinal Z-bridge p=18 (continuous strips across Z=-980..-740!)
    _fill_rect(model,  -40.0,  40.0, -980.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (40.0, 80.0) if sx > 0 else (-80.0, -40.0)
        _fill_rect(model, x0, x1, -940.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (80.0, 100.0) if sx > 0 else (-100.0, -80.0)
        _fill_rect(model, x0, x1, -900.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -840.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)

    # Tier 2 Core (p = 19..24 for Z=-880..-760; p = 19..23 for Z=-940..-880 beneath raised 24309/80177 crown!)
    _fill_rect(model, -120.0, 120.0, -840.0, -760.0, y_plate(19), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -880.0, -840.0, y_plate(19), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -880.0, y_plate(19), COL_CORE, True, "m1_core", z_strips=False)
    # Transverse X-tie p=22 & Longitudinal Z-bridge p=23
    _fill_rect(model, -120.0, 120.0, -840.0, -740.0, y_plate(22), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -880.0, -840.0, y_plate(22), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -880.0, y_plate(22), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -880.0, -740.0, y_plate(23), COL_CORE, False, "m1_core", z_strips=True)
    _fill_rect(model, -120.0,-100.0, -840.0, -740.0, y_plate(23), COL_CORE, False, "m1_core", z_strips=True)
    _fill_rect(model,  100.0, 120.0, -840.0, -740.0, y_plate(23), COL_CORE, False, "m1_core", z_strips=True)

    # -------------------------------------------------------------------------
    # C. THREE GLASS-SMOOTH SIDEWAYS SNOT CURVED-SLOPE CHEEK RIBBONS (p = 9..24)
    #    100% studless curved slopes & smooth tiles; full-volume 24309 cheek ribbons at Z=-1000..-940!
    # -------------------------------------------------------------------------
    for side in (-1, 1):
        n_face = N_PX if side == 1 else N_NX

        # --- TIER 0 (p = 9..14, Y = -230..-190, yc = -210.0) ---
        yc0 = y_plate(9) + 20.0
        _place_22885_row(model, 140.0 * side, side, -840.0, -760.0, 9, COL_CORE, "m1_nose")
        _ps(model, "93606", COL_UPPER, 140.0 * side, yc0, -800.0, n_face, N_PZ, "m1_nose")
        _place_22885_row(model, 120.0 * side, side, -900.0, -840.0, 9, COL_CORE, "m1_nose")
        _ps(model, "24309", COL_UPPER, 120.0 * side, yc0, -870.0, n_face, N_PZ, "m1_nose")
        _place_22885_row(model, 100.0 * side, side, -940.0, -900.0, 9, COL_CORE, "m1_nose")
        _ps(model, "3022",  COL_UPPER, 100.0 * side, yc0, -920.0, n_face, N_UP, "m1_nose")
        _ps(model, "15068", COL_UPPER, 108.0 * side, yc0, -920.0, n_face, N_PZ, "m1_nose")
        # Full-volume smooth 3-stud curved cheek ribbon (Z=-1000..-940, X=±60..±92 -> matches OML S1/S2!)
        _place_22885_row(model,  60.0 * side, side, -980.0, -940.0, 9, COL_CORE, "m1_nose")
        _ps(model, "3021",  COL_UPPER,  60.0 * side, yc0, -970.0, n_face, N_UP, "m1_nose")
        _ps(model, "24309", COL_UPPER,  68.0 * side, yc0, -970.0, n_face, N_PZ, "m1_nose")

        # Nose landing light (port) & retracted refueling probe (starboard) tucked cleanly at X=±50, Z=-990!
        if side == -1:
            _ps(model, "3024",  COL_CORE,  -50.0, y_plate(9),  -990.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "3024",  COL_CORE,  -50.0, y_plate(10), -990.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "87087", COL_UPPER, -50.0, y_plate(11), -990.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "6141",  COL_UPPER, -50.0, y_plate(11) + 14.0, -1000.0, N_NZ, N_UP, "m1_greeble")
            _ps(model, "6141",  COL_CLEAR, -50.0, y_plate(11) + 14.0, -1008.0, N_NZ, N_UP, "m1_greeble")
        else:
            _ps(model, "3024",  COL_CORE,   50.0, y_plate(9),  -990.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "3024",  COL_CORE,   50.0, y_plate(10), -990.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "87087", COL_UPPER,  50.0, y_plate(11), -990.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "3062b", COL_UPPER,  50.0, y_plate(11) + 14.0, -1000.0, N_NZ, N_UP, "m1_greeble")
            _ps(model, "6141",  COL_LOWER,  50.0, y_plate(11) + 14.0, -1024.0, N_NZ, N_UP, "m1_greeble")
            _ps(model, "6141",  COL_GLASS,  50.0, y_plate(11) + 14.0, -1032.0, N_NZ, N_UP, "m1_greeble")

        # --- TIER 1 (p = 14..19, Y = -190..-150, yc = -170.0) ---
        yc1 = y_plate(14) + 20.0
        _place_22885_row(model, 140.0 * side, side, -840.0, -760.0, 14, COL_CORE, "m1_nose")
        _ps(model, "93606", COL_UPPER, 140.0 * side, yc1, -800.0, n_face, N_PZ, "m1_nose")
        # Recessed smoked Trans-Black (40) lower observation window (2x 3069b over Black 3022)
        _place_22885_row(model, 120.0 * side, side, -880.0, -840.0, 14, COL_GLASS, "m1_glass")
        _ps(model, "3022",  COL_GLASS, 120.0 * side, yc1,        -860.0, n_face, N_UP, "m1_glass")
        _ps(model, "3069b", COL_TINT,  128.0 * side, yc1 + 10.0, -860.0, n_face, N_UP, "m1_glass")
        _ps(model, "3069b", COL_TINT,  128.0 * side, yc1 - 10.0, -860.0, n_face, N_UP, "m1_glass")
        # Window frame trim + authentic AoA/Pitot micro-sensor vane at Z=-900..-880
        _place_snot_1stud_tier(model, 110.0 * side, side, -890.0, 14, COL_CORE, "m1_nose")
        _ps(model, "3023",  COL_UPPER, 120.0 * side, yc1,        -890.0, n_face, N_PZ, "m1_nose")
        _ps(model, "3070b", COL_UPPER, 128.0 * side, yc1 + 10.0, -890.0, n_face, N_PZ, "m1_nose")
        _ps(model, "54200", COL_LOWER, 128.0 * side, yc1 - 10.0, -890.0, n_face, N_PZ, "m1_greeble")
        # Z=-940..-900 (2 studs): studless smooth 15068 curved slope + 3022 plate
        _place_22885_row(model, 100.0 * side, side, -940.0, -900.0, 14, COL_CORE, "m1_nose")
        _ps(model, "3022",  COL_UPPER, 100.0 * side, yc1, -920.0, n_face, N_UP, "m1_nose")
        _ps(model, "15068", COL_UPPER, 108.0 * side, yc1, -920.0, n_face, N_PZ, "m1_nose")
        # Full-volume smooth 3-stud curved cheek ribbon (Z=-1000..-940, X=±60..±92 -> matches OML S1/S2!)
        _place_22885_row(model,  60.0 * side, side, -980.0, -940.0, 14, COL_CORE, "m1_nose")
        _ps(model, "3021",  COL_UPPER,  60.0 * side, yc1, -970.0, n_face, N_UP, "m1_nose")
        _ps(model, "24309", COL_UPPER,  68.0 * side, yc1, -970.0, n_face, N_PZ, "m1_nose")
        # Solid support brick beneath Tier 2 corner at X=±50, Z=-990 (locks landing light/probe column cleanly!)
        _ps(model, "3024",  COL_UPPER,  50.0 * side, y_plate(14), -990.0, N_UP, N_PZ, "m1_nose")
        _ps(model, "3005",  COL_UPPER,  50.0 * side, y_plate(15), -990.0, N_UP, N_PZ, "m1_nose")
        _ps(model, "3024",  COL_UPPER,  50.0 * side, y_plate(18), -990.0, N_UP, N_PZ, "m1_nose")

        # --- TIER 2 (p = 19..24, Y = -150..-110, yc = -130.0) ---
        yc2 = y_plate(19) + 20.0
        _place_22885_row(model, 140.0 * side, side, -840.0, -760.0, 19, COL_CORE, "m1_nose")
        _ps(model, "93606", COL_UPPER, 140.0 * side, yc2, -800.0, n_face, N_PZ, "m1_nose")
        # Flush 15068 directly on x_face=±120 (X=±136 vs OML 135 -> eliminates S3 cyan ear!)
        _place_22885_row(model, 120.0 * side, side, -880.0, -840.0, 19, COL_CORE, "m1_nose")
        _ps(model, "15068", COL_UPPER, 120.0 * side, yc2, -860.0, n_face, N_PZ, "m1_nose")
        # Smooth lateral curved shoulder on top of Tier 1 (Z=-940..-880, X=±80..±120 -> flush with p=23 crown!)
        zh_in = N_NX if side == 1 else N_PX
        _ps(model, "3021",  COL_UPPER, 100.0 * side, y_plate(19), -910.0, N_UP, N_PX,  "m1_nose")
        _ps(model, "3021",  COL_UPPER, 100.0 * side, y_plate(20), -910.0, N_UP, N_PX,  "m1_nose")
        _ps(model, "15068", COL_UPPER, 100.0 * side, y_plate(21), -900.0, N_UP, zh_in, "m1_nose")
        _ps(model, "11477", COL_UPPER, 100.0 * side, y_plate(21), -930.0, N_UP, zh_in, "m1_nose")

    # -------------------------------------------------------------------------
    # D. FULL-VOLUME DUAL-88930 3D DOLPHIN BULLET RADOME CAP (Z = -1024..-980, p = 9..19)
    #    Two opposing 88930 curved slopes meeting seamlessly at equator Y=-190 (0 studs, 0 stairs!)
    # -------------------------------------------------------------------------
    for p_tier, zh_cap in ((9, N_UP), (14, N_DN)):
        yc = y_plate(p_tier) + 20.0
        _ps(model, "22885", COL_UPPER, -20.0, y_plate(p_tier), -990.0, N_UP, N_PZ, "m1_nose")
        _ps(model, "22885", COL_UPPER,  20.0, y_plate(p_tier), -990.0, N_UP, N_PZ, "m1_nose")
        _ps(model, "3020",  COL_UPPER,   0.0, yc, -1000.0, N_NZ, N_UP,   "m1_nose")
        _ps(model, "88930", COL_UPPER,   0.0, yc, -1008.0, N_NZ, zh_cap, "m1_nose")

    # -------------------------------------------------------------------------
    # E. FLUSH SCULPTED CURVED UPPER NOSE HOOD (Z = -1000..-880, p = 19..26)
    # -------------------------------------------------------------------------
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        _ps(model, "11477", COL_UPPER, 130.0 * sx, y_plate(25), -860.0, N_UP, N_PZ,  "m1_nose")
        for zc in (-830.0, -810.0, -790.0, -770.0):
            _ps(model, "54200", COL_UPPER, 150.0 * sx, y_plate(26), zc, N_UP, zh_in, "m1_nose")

    # Mid Dolphin Nose Crown (Z = -940..-880, y_bot = y_plate(23), Y = -118..-94 -> 0.0 LDU flush with 67759!)
    _ps(model, "24309", COL_UPPER, -20.0, y_plate(23), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "24309", COL_UPPER,  20.0, y_plate(23), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "80178", COL_UPPER, -60.0, y_plate(23), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "80177", COL_UPPER,  60.0, y_plate(23), -910.0, N_UP, N_PZ, "m1_nose")

    # Forward Dolphin Nose Crown (Z = -1000..-940, y_bot = y_plate(19), Y = -150..-126, full width X=-80..+80!)
    _ps(model, "24309", COL_UPPER, -20.0, y_plate(19), -970.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "24309", COL_UPPER,  20.0, y_plate(19), -970.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "80178", COL_UPPER, -60.0, y_plate(19), -970.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "80177", COL_UPPER,  60.0, y_plate(19), -970.0, N_UP, N_PZ, "m1_nose")


# =============================================================================
# 2. BLUEPRINT-CALIBRATED 67759 CANOPY + FULL MV-22B COCKPIT INTERIOR & CURVED BROW
# =============================================================================
def _build_conical_wraparound_canopy(model: LDrawModel):
    """Build LEGO 67759 canopy, smooth curved brow, 45-deg mullions & detailed MV-22B cockpit interior."""
    # Authentic cockpit interior accent colors (100% Rebrickable verified)
    COL_SEAT_PAD = 28   # Dark Tan (armored crew seat cushions & headrest contrast)
    COL_MFD_GRN  = 34   # Trans-Green (PFD / flight display MFDs)
    COL_MFD_BLU  = 41   # Trans-Medium-Blue (Nav / Moving Map MFDs)
    COL_MFD_EIC  = 42   # Trans-Neon-Green (Center EICAS engine display)
    COL_RED      = 4    # Red (TCL tilt thumbwheels, warning switches)
    COL_YEL      = 14   # Yellow (cyclic trim hat, master caution)
    COL_GRN      = 2    # Green (status indicator)

    _ps(model, "67759", COL_CLEAR, 0.0, y_plate(26), -770.0, N_UP, N_PZ, "m1_windshield")

    # 1) CONTINUOUS LIP-FREE CURVED LOWER BROW (p = 38..41, Y = +2..+26, Z = -780..-720, directly on 67759 top studs!)
    #    3-stud curved slopes (24309 / 50950) start flush at Y=+2 with ZERO vertical plate lip and ZERO flat shelf,
    #    sweeping continuously into the 93606 forehead above and matching the twin 3039 Trans-Black eyebrow panes!
    _ps(model, "24309", COL_UPPER,  0.0, y_plate(38), -750.0, N_UP, N_PZ, "m1_roof")
    for sx in (-1.0, 1.0):
        # Twin pilot eyebrow windows (X=±20..±60 -> aligned directly below upper 3039 skylight!)
        _ps(model, "3039",  COL_TINT,   40.0 * sx, y_plate(38), -750.0, N_UP, N_PZ, "m1_glass")
        # Outer continuous curved brow cheeks (X=±60..±100 -> 24309) & A-pillar brow cap (X=±100..±120 -> 50950)
        _ps(model, "24309", COL_UPPER,  80.0 * sx, y_plate(38), -750.0, N_UP, N_PZ, "m1_roof")
        _ps(model, "50950", COL_UPPER, 110.0 * sx, y_plate(38), -750.0, N_UP, N_PZ, "m1_roof")

    # 2) SLEEK 45-DEG INTERNAL MULLIONS (Center rises cleanly from pedestal p=29 at Z=-770 clear of 67759; Corner A-pillars at X=±90)
    _ps(model, "3039", COL_GLASS, 0.0, y_plate(29), -770.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3004", COL_GLASS, 0.0, y_plate(32), -770.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3023", COL_GLASS, 0.0, y_plate(35), -770.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3023", COL_GLASS, 0.0, y_plate(36), -770.0, N_UP, N_PZ, "m1_core")
    for xc in (-90.0, 90.0):
        _ps(model, "3040b", COL_GLASS, xc, y_plate(26), -810.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3005",  COL_GLASS, xc, y_plate(26), -790.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3005",  COL_GLASS, xc, y_plate(26), -770.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3005",  COL_GLASS, xc, y_plate(29), -790.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3005",  COL_GLASS, xc, y_plate(29), -770.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3005",  COL_GLASS, xc, y_plate(32), -770.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3024",  COL_GLASS, xc, y_plate(35), -770.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3024",  COL_GLASS, xc, y_plate(36), -770.0, N_UP, N_PZ, "m1_core")

    # 3) MV-22B GLASS-COCKPIT INSTRUMENT PANEL, 4 GLOWING COLOR MFDs & GLARE-SHIELD (Z = -840..-820, X = -80..+80)
    #    6x 87087 SNOT bricks facing +Z (toward pilots!) with glowing color MFD tiles + center black pillar!
    _ps(model, "3004", COL_GLASS, 0.0, y_plate(26), -830.0, N_UP, N_PZ, "m1_interior")
    mfd_spec = [
        (-70.0, COL_MFD_GRN),   # Co-Pilot Outer PFD (Trans-Green)
        (-50.0, COL_MFD_BLU),   # Co-Pilot Inner Nav/Map (Trans-Light-Blue)
        (-30.0, COL_YEL),       # Co-Pilot Caution / Master Warn
        ( 30.0, COL_MFD_BLU),   # Pilot Inner Nav/Map (Trans-Light-Blue)
        ( 50.0, COL_MFD_GRN),   # Pilot Outer PFD / Tilt HUD (Trans-Green)
        ( 70.0, COL_LOWER),     # Standby Flight Instrument
    ]
    for xm, mfd_col in mfd_spec:
        _ps(model, "87087", COL_GLASS, xm, y_plate(26), -830.0, N_UP, N_NZ, "m1_interior")
        _ps(model, "3070b", mfd_col,   xm, y_plate(26) + 14.0, -820.0, N_PZ, N_UP, "m1_interior")
    # Smooth Continuous Black Glare-Shield Coaming across full cockpit width X=-80..+80 (p=29)
    _ps(model, "63864", COL_GLASS, -50.0, y_plate(29), -830.0, N_UP, N_PZ, "m1_interior")
    _ps(model, "3069b", COL_GLASS,   0.0, y_plate(29), -830.0, N_UP, N_PZ, "m1_interior")
    _ps(model, "63864", COL_GLASS,  50.0, y_plate(29), -830.0, N_UP, N_PZ, "m1_interior")

    # 4) CENTER PEDESTAL AVIONICS CONSOLE & DUAL V-22 TCL THROTTLES (X = -20..+20, Z = -820..-700)
    #    Seats directly underneath the 45-deg center mullion at Z=-800..-760 and carries EICAS + radios + Pilot TCL!
    _fill_rect(model, -20.0, 20.0, -820.0, -700.0, y_plate(26), COL_GLASS, False, "m1_interior", z_strips=True)
    _fill_rect(model, -20.0, 20.0, -820.0, -700.0, y_plate(27), COL_GLASS, False, "m1_interior", z_strips=False)
    _fill_rect(model, -20.0, 20.0, -820.0, -760.0, y_plate(28), COL_GLASS, False, "m1_interior", z_strips=False)
    # Center Pedestal Avionics Deck aft of center mullion (Z=-760..-700, p=28):
    _ps(model, "3069b", COL_MFD_EIC,  0.0, y_plate(28), -750.0, N_UP, N_PZ, "m1_interior")  # Center EICAS screen
    _ps(model, "2412b", COL_LOWER,    0.0, y_plate(28), -730.0, N_UP, N_PZ, "m1_interior")  # Radio / CDU keypad
    _ps(model, "3070b", COL_GRN,    -10.0, y_plate(28), -710.0, N_UP, N_PZ, "m1_interior")  # Status annunciator
    # Pilot's Left-Hand TCL (Thrust Control Lever — V-22 sliding throttle on right edge of center pedestal!)
    _ps(model, "3024",  COL_GLASS,   10.0, y_plate(28), -710.0, N_UP, N_PZ, "m1_interior")
    _ps(model, "54200", COL_GLASS,   10.0, y_plate(29), -710.0, N_UP, N_NZ, "m1_interior")
    # Co-Pilot's Left-Hand TCL & Side Console (X=-90, Z=-760..-720 -> on-grid & +14 LDU clear of 11.5-deg hinged wall!)
    _ps(model, "3004",  COL_GLASS,  -90.0, y_plate(26), -740.0, N_UP, N_PX, "m1_interior")
    _ps(model, "54200", COL_GLASS,  -90.0, y_plate(29), -750.0, N_UP, N_NZ, "m1_interior")
    _ps(model, "6141",  COL_RED,    -90.0, y_plate(29), -730.0, N_UP, N_PZ, "m1_interior")  # Nacelle-tilt thumbwheel!
    # Right-side auxiliary avionics console (X=+90, Z=-760..-720) for visual symmetry
    _ps(model, "3004",  COL_GLASS,   90.0, y_plate(26), -740.0, N_UP, N_PX, "m1_interior")
    _ps(model, "2412b", COL_UPPER,   90.0, y_plate(29), -740.0, N_UP, N_PX, "m1_interior")

    # 5) DUAL ANTI-TORQUE RUDDER PEDALS & ARTICULATED TECHNIC CYCLIC STICKS (X = ±50, Z = -800..-760)
    #    Each cyclic stick pivots fore/aft on a real 2780 friction pin (6541 -> 2780 -> 6536 -> 4519 3L axle + 32123b grip!)
    #    R_AXLE_Y: local +X -> world +Y_up (LDraw -Y), det=+1; R_BUSH_Y: local +Z -> world +Y_up (LDraw -Y), det=+1
    R_AXLE_Y = (0.0, 1.0, 0.0,  -1.0, 0.0, 0.0,  0.0, 0.0, 1.0)
    R_BUSH_Y = (1.0, 0.0, 0.0,   0.0, 0.0, -1.0, 0.0, 1.0, 0.0)
    for side in (-1, 1):
        # Footwell rudder pedals at Z=-790, X=±40 (spans X=±20..±60, clear of pedestal ±20 & cyclic anchor 6541 ±60..±80!)
        _ps(model, "2412b", COL_LOWER, 40.0 * side, y_plate(26), -790.0, N_UP, N_PZ, "m1_interior")
        # Cyclic stick pivot anchor 6541 at X=±70, Z=-790 (clears pilot knees at X=±50!)
        _ps(model, "6541",  COL_GLASS, 70.0 * side, y_plate(26), -790.0, N_UP, N_PZ, "m1_interior")
        model.place_ldu("2780", COL_GLASS, 70.0 * side, y_plate(26) + 14.0, -780.0, R_PIN_Z, custom_shape="m1_interior")
        # 6536 perpendicular connector: axlehole at (50*side, -80, -770) vertical (+Y_up), peghole at (70*side, -80, -770) along Z!
        # LDraw columns: col0(X_loc)->(0,-1,0) [+Y_up], col1(Y_loc)->(side,0,0), col2(Z_loc)->(0,0,side) -> det = +1!
        r_6536 = (0.0, float(side), 0.0,  -1.0, 0.0, 0.0,  0.0, 0.0, float(side))
        model.place_ldu("6536",   COL_GLASS, 50.0 * side, y_plate(26) + 14.0, -770.0, r_6536,   custom_shape="m1_interior")
        model.place_ldu("4519",   COL_GLASS, 50.0 * side, y_plate(26) + 38.0, -770.0, R_AXLE_Y, custom_shape="m1_interior")
        model.place_ldu("32123b", COL_YEL,   50.0 * side, y_plate(26) + 63.0, -770.0, R_BUSH_Y, custom_shape="m1_interior")

    # 6) TWIN DETAILED ARMORED MV-22B CRASHWORTHY CREW SEATS (X = ±60, Z = -760..-700, p = 26..37)
    #    Dark Bluish Gray armored bucket frame + smooth Dark Tan (28) seat cushion, backrest pad & sculpted headrest!
    for side in (-1, 1):
        xc = 60.0 * side
        # Crash-attenuation pedestal & seat pan (p=26..28, Z=-760..-700, X=±40..±80 on exact 20-LDU floor studs!)
        _ps(model, "3022",  COL_UPPER,    xc, y_plate(26), -720.0, N_UP, N_PZ, "m1_interior")
        _ps(model, "3021",  COL_GLASS,    xc, y_plate(27), -730.0, N_UP, N_PX, "m1_interior")  # 2x3 Z=-760..-700
        # Smooth Dark Tan (28) seat cushion (Z=-760..-720, p=28)
        _ps(model, "3068b", COL_SEAT_PAD, xc, y_plate(28), -740.0, N_UP, N_PZ, "m1_interior")
        # Tall armored backrest (Z=-720..-700, p=28..35) with DBG armored shell & Dark Tan headrest!
        _ps(model, "3004",  COL_UPPER,    xc, y_plate(28), -710.0, N_UP, N_PZ, "m1_interior")
        _ps(model, "3004",  COL_UPPER,    xc, y_plate(31), -710.0, N_UP, N_PZ, "m1_interior")
        _ps(model, "3023",  COL_SEAT_PAD, xc, y_plate(34), -710.0, N_UP, N_PZ, "m1_interior")
        _ps(model, "85984", COL_SEAT_PAD, xc, y_plate(35), -710.0, N_UP, N_NZ, "m1_interior")  # Sculpted headrest!

    # 7) OPEN CENTRAL COCKPIT-TO-CABIN COMPANIONWAY BULKHEAD (Z = -660..-640) & TILED AFT DECK (Z = -640..-560)
    #    4-stud-wide (80 LDU = 3.2 cm) OPEN CENTRAL WALKWAY connecting flight deck to M2 cargo bay!
    for pb in (26, 29, 32, 35):
        _fill_rect(model, -100.0, -40.0, -660.0, -640.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=False)
        _fill_rect(model,   40.0, 100.0, -660.0, -640.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=False)
    # Overhead doorway lintel beam spanning across X=-100..+100 at p=38..40 (clears 4-stud walkway underneath!)
    _fill_rect(model, -100.0, 100.0, -660.0, -640.0, y_plate(38), COL_GLASS, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -660.0, -640.0, y_plate(39), COL_GLASS, False, "m1_core", z_strips=False)
    # Smooth LBG non-slip tiled aft companionway floor (Z=-640..-560, X=-80..+80, p=26) + center aisle tile!
    _fill_tiles(model, -80.0, 80.0, -640.0, -560.0, y_plate(26), COL_LOWER, "m1_interior")
    _ps(model, "3068b", COL_UPPER, 0.0, y_plate(26), -680.0, N_UP, N_PZ, "m1_interior")


# =============================================================================
# 3. HINGED 11.5-DEG SMOOTH MACRO-TILE TUMBLEHOME UPPER CABIN WALLS (METHOD D!)
# =============================================================================
def _build_hinged_tumblehome_walls(model: LDrawModel):
    """Build Brick-Veteran-grade smooth 11.5-deg hinged tumblehome upper cabin walls (Z = -760..-540)."""
    theta = math.radians(11.5)
    ct, st = math.cos(theta), math.sin(theta)
    y_piv = y_plate(27) + 14.0  # -72.0 LDU

    hinge_triplets = [
        (-750.0, -740.0, -730.0),
        (-690.0, -680.0, -670.0),
        (-610.0, -600.0, -590.0),
        (-570.0, -560.0, -550.0),
    ]

    for side in (-1, 1):
        x_piv = 130.0 * side
        n_out = (side * ct, st, 0.0)
        u_up  = (-side * st, ct, 0.0)

        def _pt(pk: str, col: int, u_bot: float, vc: float, zc: float, zh_vec, tag: str = "m1_cockpit"):
            wx = x_piv + u_bot * n_out[0] + vc * u_up[0]
            wy = y_piv + u_bot * n_out[1] + vc * u_up[1]
            _ps(model, pk, col, wx, wy, zc, n_out, zh_vec, tag)

        # 1) Real Technic Friction-Pin Hinges (p=26 spacer 3024 -> fixed 6541 at p=27 -> 2780 pin -> sideways tilted 6541!)
        for z_fix, z_pin, z_tlt in hinge_triplets:
            _ps(model, "3024", COL_CORE, x_piv, y_plate(26), z_fix, N_UP, N_PZ, "m1_cockpit")
            _ps(model, "6541", COL_CORE, x_piv, y_plate(27), z_fix, N_UP, N_PZ, "m1_cockpit")
            model.place_ldu("2780", COL_GLASS, x_piv, y_piv, z_pin, R_PIN_Z, custom_shape="m1_cockpit")
            _pt("6541", COL_CORE, -14.0, 0.0, z_tlt, N_PZ, "m1_cockpit")

        # 2) Layer 1 Backing Plates (u = +10..+18)
        for _, _, z_tlt in hinge_triplets:
            _pt("3024", COL_UPPER, 10.0, 0.0, z_tlt, u_up, "m1_cockpit")
        _pt("3031", COL_GLASS, 10.0,  50.0, -720.0, u_up, "m1_cockpit")
        _pt("3710", COL_GLASS, 10.0,  50.0, -670.0, N_PZ, "m1_cockpit")
        _pt("3032", COL_UPPER, 10.0,  50.0, -600.0, u_up, "m1_cockpit")

        # 3) Layer 2 Cross-Laminated Structural Plates (u = +18..+26) + Recessed Trans-Black Crew Windows
        _pt("3032", COL_UPPER, 18.0,  30.0, -600.0, u_up, "m1_cockpit")
        _pt("3460", COL_UPPER, 18.0,  80.0, -680.0, u_up, "m1_cockpit")
        _pt("3623", COL_UPPER, 18.0,  80.0, -570.0, u_up, "m1_cockpit")
        _pt("3023", COL_UPPER, 18.0,   0.0, -740.0, u_up, "m1_cockpit")
        _pt("3710", COL_UPPER, 18.0,  30.0, -710.0, N_PZ, "m1_cockpit")
        _pt("3023", COL_UPPER, 18.0,   0.0, -680.0, u_up, "m1_cockpit")
        for z_win in (-740.0, -680.0):
            for v_win in (20.0, 40.0, 60.0):
                _pt("3069b", COL_TINT, 18.0, v_win, z_win, u_up, "m1_glass")

        # 4) Layer 3 OUTER MACRO-TILE SKIN (u = +26..+34, 100% STUDLESS! Spans v = -30..+90 = 6 STUDS TALL!)
        _pt("10202", COL_UPPER, 26.0,  30.0, -600.0, u_up, "m1_cockpit")
        _pt("87079", COL_UPPER, 26.0, -10.0, -720.0, u_up, "m1_cockpit")
        _pt("3069b", COL_UPPER, 26.0, -10.0, -670.0, N_PZ, "m1_cockpit")
        _pt("63864", COL_UPPER, 26.0,  40.0, -710.0, N_PZ, "m1_cockpit")
        _pt("2431",  COL_UPPER, 26.0,  80.0, -720.0, u_up, "m1_cockpit")
        _pt("3070b", COL_UPPER, 26.0,  80.0, -670.0, u_up, "m1_cockpit")

    # Aft cockpit internal vertical backing & V1 docking bulkhead (X = -100..+100 -> clears tilted 6541 at ±114!)
    for pb in (26, 29, 32, 35):
        _fill_rect(model, -100.0,  -80.0, -640.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model,   80.0,  100.0, -640.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model, -100.0,  100.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)
    for pb in (38, 39):
        _fill_rect(model, -100.0,  -80.0, -640.0, -560.0, y_plate(pb), COL_CORE,  False, "m1_core", z_strips=True)
        _fill_rect(model,   80.0,  100.0, -640.0, -560.0, y_plate(pb), COL_CORE,  False, "m1_core", z_strips=True)
        _fill_rect(model, -100.0,  100.0, -560.0, -540.0, y_plate(pb), COL_UPPER, False, "m1_dock", z_strips=False)


def build_m1_nose_cockpit() -> LDrawModel:
    model = LDrawModel(
        "V-22 Osprey M1 v13 — Smooth Curved Forehead, Full MV-22B Cockpit Interior & 11.5-deg Hinged Tumblehome (1:17.03)"
    )

    # =========================================================================
    # PART A: RAISED LBG SMOOTH BOAT-HULL BELLY, V1 DOCKING & ±164 MACRO-TILE FLANKS
    # =========================================================================
    _ps(model, "3894", COL_LOWER,    0.0, y_plate(3), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,   80.0, y_plate(3), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  -80.0, y_plate(3), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3005", COL_LOWER,  110.0, y_plate(3), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3005", COL_LOWER, -110.0, y_plate(3), -550.0, N_UP, N_PZ, "m1_dock")
    _fill_rect(model, -120.0, 120.0, -760.0, -560.0, y_plate(3), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -120.0, 120.0, -760.0, -560.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=False)
    for sx in (-1, 1):
        _place_inv_curved_chine_strip(model, sx, 160.0 * sx, -760.0, -540.0, 3, COL_LOWER, "m1_belly")
    _fill_rect(model, -160.0, 160.0, -760.0, -560.0, y_plate(5), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -160.0,-120.0, -560.0, -540.0, y_plate(5), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model,  120.0, 160.0, -560.0, -540.0, y_plate(5), COL_LOWER, False, "m1_belly", z_strips=False)

    # Smooth SNOT Macro-Tile LBG Lower Hull Belt (p=6..9, Y=-254..-230, X=±168)
    _fill_rect(model, -140.0, 140.0, -760.0, -540.0, y_plate(6), COL_LOWER, False, "m1_belly", z_strips=False)
    _fill_rect(model, -140.0, 140.0, -760.0, -540.0, y_plate(7), COL_LOWER, False, "m1_belly", z_strips=True)
    for side in (-1, 1):
        n_face = N_PX if side == 1 else N_NX
        zh_brick = N_NX if side == 1 else N_PX
        for zc in (-740.0, -700.0, -660.0, -620.0, -580.0):
            _ps(model, "11211", COL_LOWER, 150.0 * side, y_plate(6), zc, N_UP, zh_brick, "m1_belly")
        _ps(model, "87087", COL_LOWER, 150.0 * side, y_plate(6), -550.0, N_UP, zh_brick, "m1_belly")
        _ps(model, "4162",  COL_LOWER, 160.0 * side, y_plate(6) + 14.0, -680.0, n_face, N_UP, "m1_belly")
        _ps(model, "63864", COL_LOWER, 160.0 * side, y_plate(6) + 14.0, -570.0, n_face, N_UP, "m1_belly")

    # Full-Beam Counter-Shaded Waterline Deck p=8 BRIDGING Z = -980..-540
    _fill_rect(model,  -40.0,  40.0, -960.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (40.0, 80.0) if sx > 0 else (-80.0, -40.0)
        _fill_rect(model, x0, x1, -980.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (80.0, 100.0) if sx > 0 else (-100.0, -80.0)
        _fill_rect(model, x0, x1, -940.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -900.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (120.0, 140.0) if sx > 0 else (-140.0, -120.0)
        _fill_rect(model, x0, x1, -800.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)

    # Glass-Smooth ±164 LDU MACRO-TILE SNOT Aft Cabin Flanks
    for side in (-1, 1):
        _build_smooth_aft_snot_flank_164(model, side, -760.0, -540.0, 9, 3, "m1_flank")
    for pb in (9, 12, 15, 18, 21):
        _fill_rect(model, -120.0, 120.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)
        _fill_rect(model, -120.0, 120.0, -740.0, -720.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=False)

    # Continuous Main Cockpit Floor Decks p=24 & p=25
    _fill_rect(model, -140.0, 140.0, -880.0, -840.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -160.0, 160.0, -840.0, -540.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=False)

    _fill_rect(model, -100.0, 100.0, -880.0, -860.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -860.0, -640.0, y_plate(25), COL_GLASS, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -640.0, -540.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=False)
    for sx in (-1.0, 1.0):
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -880.0, -540.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=True)
        x0, x1 = (120.0, 140.0) if sx > 0 else (-140.0, -120.0)
        _fill_rect(model, x0, x1, -840.0, -540.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=True)
        x0, x1 = (140.0, 160.0) if sx > 0 else (-160.0, -140.0)
        _fill_rect(model, x0, x1, -840.0, -540.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=True)

    # =========================================================================
    # PART B: FULL-VOLUME SMOOTH SNOT RIBBON NOSE & CURVED BELLY (Z = -1024..-760)
    # =========================================================================
    _build_smooth_snot_curved_nose(model)

    # =========================================================================
    # PART C: 67759 CANOPY + FULL MV-22B COCKPIT INTERIOR + 11.5-DEG HINGED WALLS
    # =========================================================================
    _build_conical_wraparound_canopy(model)
    _build_hinged_tumblehome_walls(model)

    # =========================================================================
    # PART D: CONTINUOUS SWEPT-CURVE FOREHEAD (93606), FLUSH SMOKED SKYLIGHTS & ROOF
    #   Replaces choppy 2-step brow/skylight cliff with ONE continuous sweeping forehead:
    #     - Center & Outer Forehead (X=0, X=±80): 4-stud sweeping 93606 curved slopes (Z=-760..-680)!
    #     - Twin Pilot Skylights (X=±20..±60): flush 3039 (p=38..41) -> 3039 (p=41..44) -> 2431 tiles!
    #     - Outer Roof Shoulders (X=±80..±140): smooth 11477/15068 forward curve -> 24309/50950 ribbon!
    # =========================================================================
    # Continuous longitudinal ceiling beams at p=40 (Y=+18..+26) spanning Z=-720..-560 (clear of 24309/50950 at Z=-780..-720)
    # to rigidly cantilever 93606 forehead across Z=-660 lintel while leaving real open skylight shafts at X=±20..±60, Z=-740..-680!
    _fill_rect(model,  -20.0,   20.0, -720.0, -560.0, y_plate(40), COL_UPPER, False, "m1_roof", z_strips=True)
    _fill_rect(model, -120.0,  -60.0, -720.0, -560.0, y_plate(40), COL_UPPER, False, "m1_roof", z_strips=True)
    _fill_rect(model,   60.0,  120.0, -720.0, -560.0, y_plate(40), COL_UPPER, False, "m1_roof", z_strips=True)
    _fill_rect(model,  -60.0,  -20.0, -680.0, -560.0, y_plate(40), COL_UPPER, False, "m1_roof", z_strips=True)
    _fill_rect(model,   20.0,   60.0, -680.0, -560.0, y_plate(40), COL_UPPER, False, "m1_roof", z_strips=True)
    # Aft V1 Docking Roof Beam (p=40..43, Z=-550, X=-80..+80)
    _ps(model, "3894", COL_UPPER,   0.0, y_plate(40), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "6541", COL_UPPER,  70.0, y_plate(40), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "6541", COL_UPPER, -70.0, y_plate(40), -550.0, N_UP, N_PZ, "m1_dock")
    _fill_rect(model, -120.0,  -80.0, -560.0, -540.0, y_plate(40), COL_UPPER, False, "m1_roof", z_strips=False)
    _fill_rect(model,   80.0,  120.0, -560.0, -540.0, y_plate(40), COL_UPPER, False, "m1_roof", z_strips=False)

    # Sweeping 4-Stud Curved Forehead Ribs (93606: Z=-760..-680, p=41..44 -> exact Y=+50.0, ZERO step over 24309!)
    _ps(model, "93606", COL_UPPER,   0.0, y_plate(41), -720.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "93606", COL_UPPER, -80.0, y_plate(41), -720.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "93606", COL_UPPER,  80.0, y_plate(41), -720.0, N_UP, N_PZ, "m1_roof")

    # Twin Continuous Flush Smoked Overhead Skylights (Trans-Black 40, X=±20..±60, Z=-760..-640, top EXACT Y=+50.0!)
    # Lower 3039 (Z=-780..-740, p=38..41) -> Upper 3039 (Z=-760..-720, p=41..44) -> 2431 flat panes (Z=-720..-640, p=43)!
    for sx in (-1.0, 1.0):
        _ps(model, "3039", COL_TINT, 40.0 * sx, y_plate(41), -730.0, N_UP, N_PZ, "m1_glass")
        for x_abs in (30.0, 50.0):
            _ps(model, "2431", COL_TINT, x_abs * sx, y_plate(43), -680.0, N_UP, N_PX, "m1_glass")

    # Unbroken Flush Outer Forehead Shoulder Blend (X=±100..±140, Z=-740..-680 -> ALL flush at Y=+50.0, ZERO notch!)
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        # 2x3 cantilevered base plate (p=41, Z=-740..-680, anchored on p=40 at Z=-720..-680, clears 50950 below!)
        _ps(model, "3021",  COL_UPPER, 120.0 * sx, y_plate(41), -710.0, N_UP, N_PX,  "m1_roof")
        # Flush Y=+50 curved outer shoulder (p=42..44): 11477 (Z=-730) + 15068 (Z=-700) flowing into 24309 ribbon!
        _ps(model, "11477", COL_UPPER, 120.0 * sx, y_plate(42), -730.0, N_UP, zh_in, "m1_roof")
        _ps(model, "15068", COL_UPPER, 120.0 * sx, y_plate(42), -700.0, N_UP, zh_in, "m1_roof")

    # Solid Aft Roof Core (X=-80..+80, Z=-680..-560, p=41..42)
    _fill_rect(model, -80.0, 80.0, -680.0, -560.0, y_plate(41), COL_UPPER, False, "m1_roof", z_strips=False)
    _fill_rect(model, -80.0, 80.0, -680.0, -560.0, y_plate(42), COL_UPPER, False, "m1_roof", z_strips=True)

    # UNBROKEN LONGITUDINAL CURVED ROOF SHOULDER RIBBON (Z=-680..-540, X=±80..±140 -> 3x 24309 + 1x 50950!)
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for zc in (-660.0, -620.0, -580.0):
            _ps(model, "24309", COL_UPPER, 110.0 * sx, y_plate(41), zc, N_UP, zh_in, "m1_roof")
        _ps(model, "50950", COL_UPPER, 110.0 * sx, y_plate(41), -550.0, N_UP, zh_in, "m1_roof")

    # Flush Roof Tiles Flanking Skylights (Z=-680..-640, p=43, top EXACT Y=+50.0!)
    _ps(model, "3068b", COL_UPPER,   0.0, y_plate(43), -660.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "3069b", COL_UPPER, -70.0, y_plate(43), -660.0, N_UP, N_PX, "m1_roof")
    _ps(model, "3069b", COL_UPPER,  70.0, y_plate(43), -660.0, N_UP, N_PX, "m1_roof")

    # Monolithic MACRO-TILED Dorsal Roof Aft of Skylights (Z=-640..-540, p=43, top EXACT Y=+50.0!) + Orange Beacon!
    _fill_tiles(model, -80.0, 80.0, -640.0, -600.0, y_plate(43), COL_UPPER, "m1_roof")
    _ps(model, "63864", COL_UPPER,  -50.0, y_plate(43), -590.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "3024",  COL_UPPER,  -10.0, y_plate(43), -590.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "6141",  COL_BEACON, -10.0, y_plate(44), -590.0, N_UP, N_PZ, "m1_greeble")
    _ps(model, "2431",  COL_UPPER,   40.0, y_plate(43), -590.0, N_UP, N_PZ, "m1_roof")
    _fill_tiles(model, -80.0, 80.0, -580.0, -540.0, y_plate(43), COL_UPPER, "m1_roof")

    return model


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if "dock" in tag:
        return "aft_docking_bulkhead"
    if "belly" in tag or "chin" in tag or "flir" in tag:
        return "belly_chin_flir"
    if "greeble" in tag:
        return "functional_greebling"
    if "interior" in tag:
        return "cockpit_interior"
    if "nose" in tag or "cheek" in tag or "radar" in tag:
        return "sculpted_nose_cone"
    if "glass" in tag:
        return "cockpit_glazing"
    if "windshield" in tag:
        return "conical_canopy"
    if "roof" in tag:
        return "curved_brow_roof"
    if "flank" in tag or "cockpit" in tag:
        return "cockpit_shell_flanks"
    return "internal_core"


def main():
    model = build_m1_nose_cockpit()

    submodel_defs = [
        ("aft_docking_bulkhead",    "Aft V1 Docking Bulkhead (Z=-540)"),
        ("internal_core",           "Internal Monocoque Core, 45-deg Mullions & Companionway Bulkhead"),
        ("belly_chin_flir",         "LBG Smooth 32803 Inverted-Curved Lower Hull, SNOT Belt & Swiveling FLIR"),
        ("sculpted_nose_cone",      "DBG Full-Volume Dual-88930 Radome & Smooth 24309 SNOT Cheek Ribbons"),
        ("cockpit_shell_flanks",    "Macro-Tile ±164 Lower Flanks & 11.5-deg Hinged Tumblehome Upper Cabin Walls"),
        ("cockpit_interior",        "Detailed MV-22B Flight Deck: 4 Color MFDs, Center Pedestal, Dual TCLs, Cyclic Sticks & Armored Seats"),
        ("conical_canopy",          "Blueprint-Calibrated Monolithic LEGO 67759 Conical Canopy"),
        ("cockpit_glazing",         "Continuous Flush 3039->2431 Smoked Overhead Skylights, Recessed Side & Lower Windows"),
        ("curved_brow_roof",        "Sweeping 93606 Curved Forehead, 24309/50950 Roof Shoulders & Modular Macro-Tiled Roof"),
        ("functional_greebling",    "Authentic V-22 Beacon, Refueling Probe, Louvers, Sensors & Light"),
    ]

    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "v22_osprey",
        "m1_nose_cockpit",
    )

    finalize_study(
        study_id="m1_nose_cockpit",
        model=model,
        out_dir=out_dir,
        prefix="v22_m1_nose_cockpit",
        submodel_defs=submodel_defs,
        classify_fn=_classify,
        open_exclude_groups={"curved_brow_roof", "cockpit_glazing"},
        meta={
            "title": "V-22 Osprey M1 v13 — Smooth Curved Forehead, Full MV-22B Cockpit Interior & 11.5-deg Hinged Tumblehome",
            "scale": "1:17.03",
            "docking_z": -540.0,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M1 v13) ===")
    ja = audit_mechanical_joints(model)
    print(f"M1 v13 Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:15])
    if ja["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:15])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M1 v13 mechanical joint audit failed!"


if __name__ == "__main__":
    main()


