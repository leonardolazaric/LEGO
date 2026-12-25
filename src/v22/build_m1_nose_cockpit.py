"""V-22 Osprey M1 v8 — Brickmania-Inspired Smooth Multi-Axis SNOT Nose, Smoked Side Glazing & Monolithic 67759 Canopy.

Scale: 1:17.03 (exact match to V1 full aircraft & W1 wing/nacelles, 1 stud = 20 LDU = 136 mm).
Six Major Brickmania-Inspired Upgrades over M1 v7:
  1. GLASS-SMOOTH MULTI-AXIS SNOT + CURVED-SLOPE NOSE (ZERO VOXEL PLATE STAIRS!):
     - Continuous sideways SNOT curved-slope cheeks (93606 4x2 -> 24309 3x2 -> 3039 2x2 -> 85984/15068) stepping
       inward via the exact LEGO 20+4=24 LDU flush ratio (0.0 LDU steps!), seamlessly continuing the smooth ±164 LDU
       SNOT aft cabin flanks all the way to the 88930 rounded bullet snout (Z = -1024).
     - Smooth longitudinal curved upper nose hood (88930 + 24309 + 80177/80178 + 15068 + 11477) and smooth inverted
       curved lower chin & boat-hull belly (3747b + 3660 + 3665 + 32803 + 24201).
  2. RECESSED TRANSPARENT SMOKED SIDE COCKPIT WINDOWS (Trans-Black 40):
     - Transparent recessed side windows (3005/3039/3023 in Trans-Black 40) framed by sculpted DBG 4460b/60481
       tumblehome pillars with authentic thin horizontal crew-window divider bar, opening right into the pilot cabin.
  3. DEEP CONTRAST COCKPIT INTERIOR & SMOKED EYEBROW WINDOWS (Trans-Black 40):
     - Pitch-black cockpit floor, sloped center windshield mullion, dual MFD glare-shield, twin armoured pilot seats,
       and recessed black rear bulkhead give rich dark contrast through the crystal-clear monolithic LEGO 67759 canopy.
  4. AUTHENTIC V-22 FUNCTIONAL GREEBLING (100% Real Stud/Axle Connections, 0 Floating):
     - Starboard retracted in-flight refueling probe (87087 + 3062b + 3062b + 6141), flush Trans-Black 40 lower
       observation windows (3039), Trans-Clear nose landing light (6141), avionics cooling louvers (2412b),
       twin cheek AoA/Pitot sensor fairings, and 360-deg swiveling hemispherical Black FLIR turret.
  5. AUTHENTIC USMC MV-22B COUNTER-SHADED TACTICAL LIVERY:
     - Dark Bluish Gray (72, FS35237) upper nose, cheeks, cabin & roof over Light Bluish Gray (71, FS36375)
       lower boat-hull belly & chin with a crisp horizontal waterline at Y = -230 (p = 9).
  6. FLUID SCULPTED CURVED EYEBROW BROW & ROOF TRANSITION:
     - Continuous 88930 + 15068 + 11477 curved forehead hood wrapping cleanly above Trans-Black 3039 eyebrow windows.
"""

from __future__ import annotations

import os
import sys
from typing import Dict, List, Tuple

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

# Authentic USMC MV-22B Counter-Shaded Tactical Gray Palette (Upgrade #5)
COL_UPPER = 72   # Dark Bluish Gray (FS35237 Dark Compass Ghost Gray: upper fuselage, nose hood, cheeks, brow, roof)
COL_LOWER = 71   # Light Bluish Gray (FS36375 Light Compass Ghost Gray: lower boat-hull belly, chin, FLIR collar)
COL_GLASS = 0    # Glossy Black (pitch-black cockpit interior, center mullion, glare-shield, bulkhead, FLIR, probe tip)
COL_TINT  = 40   # Trans-Black (smoked eyebrow windows, recessed side cockpit glazing, lower observation windows)
COL_CLEAR = 47   # Trans-Clear (monolithic LEGO 67759 conical wrap-around canopy, nose landing light)
COL_CORE  = 72   # Internal monocoque structural core

# Cardinal directions (World Y-up)
N_UP = (0.0, 1.0, 0.0)
N_DN = (0.0, -1.0, 0.0)
N_PX = (1.0, 0.0, 0.0)
N_NX = (-1.0, 0.0, 0.0)
N_NZ = (0.0, 0.0, -1.0)
N_PZ = (0.0, 0.0, 1.0)

BRICK_1X = [(8, "3008"), (6, "3009"), (4, "3010"), (2, "3004"), (1, "3005")]
PLATE_1X = [(10, "4477"), (8, "3460"), (6, "3666"), (4, "3710"), (3, "3623"), (2, "3023"), (1, "3024")]
PLATE_2X = [(8, "3034"), (6, "3795"), (4, "3020"), (3, "3021"), (2, "3022")]
TILE_1X  = [(8, "4162"), (6, "6636"), (4, "2431"), (3, "63864"), (2, "3069b"), (1, "3070b")]
TILE_2X  = [(4, "87079"), (3, "26603"), (2, "3068b")]

# Reference knots kept for compatibility with external inspection/audit scripts
_NOSE_Z_KNOTS  = np.array([-720.0, -760.0, -800.0, -840.0, -880.0, -920.0, -960.0, -990.0, -1010.0, -1024.0])
_NOSE_W_KNOTS  = np.array([ 166.0,  164.0,  158.0,  148.0,  134.0,  115.0,   90.0,   64.0,    40.0,     0.0])
_NOSE_YB_KNOTS = np.array([-294.0, -292.0, -288.0, -280.0, -270.0, -262.0, -250.0, -230.0,  -204.0,  -178.0])
_NOSE_YT_KNOTS = np.array([ -86.0,  -86.0,  -86.0,  -88.0, -100.0, -116.0, -132.0, -148.0,  -164.0,  -178.0])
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
    """Cover an exact rectangle [x0..x1] x [z0..z1] with smooth LEGO tiles."""
    nx = int(round((x1 - x0) / 20.0))
    nz = int(round((z1 - z0) / 20.0))
    if nx <= 0 or nz <= 0:
        return
    iz = 0
    while iz < nz:
        rem_z = nz - iz
        if rem_z >= 2:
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


def _build_smooth_aft_snot_flank_164(model: LDrawModel, side: int, z0: float, z1: float,
                                     p_bot: int, n_tiers: int, tag: str = "m1_flank"):
    """Build ultra-smooth flush SNOT aft cabin flank with outer surface at EXACT X = ±164.0 LDU!

    Uses 22885 at X=±130 (x_face=±140) + 2 vertical SNOT plate layers (+16 LDU -> ±156) +
    staggered running-bond smooth tiles (+8 LDU -> ±164.0), seamlessly meeting the ±164.0
    curved nose cheek 93606 at Z=-760 with 0.0 LDU step and authentic 2412b avionics louver!
    """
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

        # Outer smooth staggered tile skin (X = ±156..±164) with authentic V-22 2412b avionics louver on Tier 1!
        x_tile = 156.0 * side
        iz = 0
        if (t % 2 == 1) and nz >= 4:
            # Place crisp 2412b avionics cooling grille louver at Z=-600 (Tier 1) or smooth staggered 3068b
            _ps(model, "3068b", COL_UPPER, x_tile, yc, z0 + 20.0, n_face, N_UP, tag)
            iz = 2
        while iz < nz:
            rem = nz - iz
            zc_next = z0 + (iz + 0.5) * 20.0
            # Authentic MV-22B aft avionics cooling louver (2412b grille) at Tier 1, Z=-600..-580!
            if t == 1 and abs(zc_next - (-590.0)) < 1.0:
                _ps(model, "2412b", COL_UPPER, x_tile, yc, -590.0, n_face, N_PZ, "m1_greeble")
                iz += 1
                continue
            placed = False
            for w, pk in TILE_2X:
                if rem >= w:
                    # Don't span across the Tier 1 avionics louver at Z=-590
                    if t == 1 and (z0 + iz * 20.0) < -580.0 and (z0 + (iz + w) * 20.0) > -600.0:
                        continue
                    zc = z0 + (iz + 0.5 * w) * 20.0
                    _ps(model, pk, COL_UPPER, x_tile, yc, zc, n_face, N_UP, tag)
                    iz += w
                    placed = True
                    break
            if not placed:
                zc = z0 + (iz + 0.5) * 20.0
                _ps(model, "3069b", COL_UPPER, x_tile, yc, zc, n_face, N_PZ, tag)
                iz += 1


# =============================================================================
# 1. GLASS-SMOOTH MULTI-AXIS SNOT + CURVED-SLOPE SCULPTED NOSE (Z = -1024..-760)
# =============================================================================
def _build_smooth_snot_curved_nose(model: LDrawModel):
    """Build the Brickmania-inspired glass-smooth 3D curved nose (ZERO raw voxel plate stairs!):

    - Lower boat-hull belly & curved chin (p=1..8, Y=-294..-230, COL_LOWER = LBG 71):
      smooth inverted 33/45-deg slopes (3747b, 3660, 3665) & inverted curved slopes (32803, 24201) + swiveling FLIR.
    - Three smooth sideways SNOT curved-slope cheek tiers (p=9..24, Y=-230..-110, COL_UPPER = DBG 72):
      exact 20+4=24 LDU flush step-down (93606 -> 24309 -> 3039 -> 85984/15068), flush Trans-Black 40 lower
      observation windows (3039), starboard refueling probe, and rounded 88930 dolphin bullet snout.
    - Smooth longitudinal curved upper nose hood (p=19..27, Y=-150..-86, COL_UPPER = DBG 72):
      88930 windshield apron -> 24309/80177/80178 mid crown -> 24309/15068 forward crown -> rounded nose tip.
    """
    # -------------------------------------------------------------------------
    # A. SMOOTH CURVED LOWER BELLY & CHIN (p = 1..8, Y = -294..-230, LBG 71)
    #    (Note: continuous bridging decks p=4 & p=8 are placed in build_m1_nose_cockpit across Z=-980..-540!)
    # -------------------------------------------------------------------------
    # Tier B0 (p = 1..3, Y = -294..-270): aft nose belly Z=-840..-760 + upsweep 3747b at Z=-900..-840
    _fill_rect(model, -80.0, 80.0, -840.0, -760.0, y_plate(1), COL_LOWER, True, "m1_belly", z_strips=True)
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for zc in (-780.0, -820.0):
            _ps(model, "3660", COL_LOWER, 90.0 * sx, y_plate(1), zc, N_UP, zh_in, "m1_belly")
    # Longitudinal 33-deg inverted chin upsweep (Z=-900..-840, X=[-80..+80] -> 4x 3747b side-by-side!)
    for xc in (-60.0, -20.0, 20.0, 60.0):
        _ps(model, "3747b", COL_LOWER, xc, y_plate(1), -850.0, N_UP, N_PZ, "m1_belly")

    # Tier B1 (p = 5..7, Y = -262..-238): flanks + FLIR bay collar + forward chin upsweep (Z=-960..-900)
    _fill_rect(model, -100.0, 100.0, -840.0, -760.0, y_plate(5), COL_LOWER, True, "m1_belly", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -900.0, -840.0, y_plate(5), COL_LOWER, True, "m1_belly", z_strips=False)
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for zc in (-780.0, -820.0):
            _ps(model, "3660", COL_LOWER, 110.0 * sx, y_plate(5), zc, N_UP, zh_in, "m1_belly")
        _ps(model, "3660", COL_LOWER, 90.0 * sx, y_plate(5), -860.0, N_UP, zh_in, "m1_belly")
        _ps(model, "3665", COL_LOWER, 90.0 * sx, y_plate(5), -890.0, N_UP, zh_in, "m1_belly")
        # Smooth inverted slopes flanking the FLIR bay (Z=-940..-900, X=±20..±100 -> seals Side passthrough to 0 px!)
        _ps(model, "3003", COL_LOWER, 40.0 * sx, y_plate(5), -920.0, N_UP, N_PZ,  "m1_belly")
        _ps(model, "3660", COL_LOWER, 70.0 * sx, y_plate(5), -920.0, N_UP, zh_in, "m1_belly")
        # Forward chin inverted curved upsweep (Z=-980..-940, X=±20..±60)
        _ps(model, "32803", COL_LOWER, 40.0 * sx, y_plate(6), -950.0, N_UP, N_NZ, "m1_belly")
    # Center chin upsweep right ahead of FLIR turret (Z=-1000..-940, X=[-20..+20], p=5..8 -> 3747b!)
    _ps(model, "3747b", COL_LOWER, 0.0, y_plate(5), -950.0, N_UP, N_PZ, "m1_belly")

    # 360-DEG SWIVELING HEMISPHERICAL BLACK FLIR TURRET UNDER CHIN (Z=-920, X=0, Y=-294..-238!)
    _ps(model, "3941", COL_LOWER, 0.0, y_plate(5), -920.0, N_UP, N_PZ, "m1_flir")
    model.place_ldu(
        "32062", 4, 0.0, y_plate(5), -920.0,
        (0.0, -1.0, 0.0,  1.0, 0.0, 0.0,  0.0, 0.0, 1.0),
        custom_shape="m1_flir",
    )
    _ps(model, "3941", COL_GLASS, 0.0, y_plate(5), -920.0, N_DN, N_PZ, "m1_flir")
    _ps(model, "4740", COL_GLASS, 0.0, y_plate(2), -920.0, N_DN, N_PZ, "m1_flir")

    # -------------------------------------------------------------------------
    # B. CROSS-LAMINATED 5-PLATE-ALIGNED INTERNAL MONOCOQUE CORE (p=9..24)
    #    p=12/17/22 = X-strips (z_strips=False), p=13/18/23 = continuous Z-strips (z_strips=True) across ALL Z!
    # -------------------------------------------------------------------------
    # Tier 0 Core (p = 9..14)
    _fill_rect(model, -120.0, 120.0, -840.0, -760.0, y_plate(9),  COL_CORE,  True,  "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -900.0, -840.0, y_plate(9),  COL_CORE,  True,  "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -900.0, y_plate(9),  COL_CORE,  True,  "m1_core", z_strips=False)
    _fill_rect(model,  -60.0,  60.0, -960.0, -940.0, y_plate(9),  COL_CORE,  True,  "m1_core", z_strips=False)
    # Smooth 45-deg inverted chin ramp under snout (replaces boxy vertical brick at Z=-980..-960!)
    _ps(model, "3660", COL_LOWER, -20.0, y_plate(9), -970.0, N_UP, N_PZ, "m1_belly")
    _ps(model, "3660", COL_LOWER,  20.0, y_plate(9), -970.0, N_UP, N_PZ, "m1_belly")
    # Transverse X-tie p=12
    _fill_rect(model, -120.0, 120.0, -840.0, -740.0, y_plate(12), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -900.0, -840.0, y_plate(12), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -900.0, y_plate(12), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -60.0,  60.0, -960.0, -940.0, y_plate(12), COL_CORE, False, "m1_core", z_strips=False)
    # Longitudinal Z-bridge p=13 (continuous strips across Z=-960..-740!)
    _fill_rect(model,  -60.0,  60.0, -960.0, -740.0, y_plate(13), COL_CORE, False, "m1_core", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (60.0, 80.0) if sx > 0 else (-80.0, -60.0)
        _fill_rect(model, x0, x1, -940.0, -740.0, y_plate(13), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (80.0, 100.0) if sx > 0 else (-100.0, -80.0)
        _fill_rect(model, x0, x1, -900.0, -740.0, y_plate(13), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -840.0, -740.0, y_plate(13), COL_CORE, False, "m1_core", z_strips=True)
    # Forward chin inverted curved slopes under snout tip (Z=-1000..-960, p=12..14, LBG 71)
    _ps(model, "32803", COL_LOWER, -20.0, y_plate(12), -970.0, N_UP, N_NZ, "m1_belly")
    _ps(model, "32803", COL_LOWER,  20.0, y_plate(12), -970.0, N_UP, N_NZ, "m1_belly")

    # Tier 1 Core (p = 14..19)
    _fill_rect(model, -120.0, 120.0, -840.0, -760.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -900.0, -840.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -900.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model,  -20.0,  20.0, -980.0, -940.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model,  -60.0, -40.0, -960.0, -940.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model,   40.0,  60.0, -960.0, -940.0, y_plate(14), COL_CORE, True, "m1_core", z_strips=False)
    # Transverse X-tie p=17
    _fill_rect(model, -120.0, 120.0, -840.0, -740.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -900.0, -840.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -900.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -20.0,  20.0, -980.0, -940.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,  -60.0, -40.0, -960.0, -940.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model,   40.0,  60.0, -960.0, -940.0, y_plate(17), COL_CORE, False, "m1_core", z_strips=False)
    # Longitudinal Z-bridge p=18 (continuous strips across Z=-980..-740!)
    _fill_rect(model,  -20.0,  20.0, -980.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (20.0, 40.0) if sx > 0 else (-40.0, -20.0)
        _fill_rect(model, x0, x1, -940.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (40.0, 60.0) if sx > 0 else (-60.0, -40.0)
        _fill_rect(model, x0, x1, -960.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (60.0, 80.0) if sx > 0 else (-80.0, -60.0)
        _fill_rect(model, x0, x1, -940.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (80.0, 100.0) if sx > 0 else (-100.0, -80.0)
        _fill_rect(model, x0, x1, -900.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -840.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=True)

    # Tier 2 Core (p = 19..24 for Z=-880..-760; p = 19..22 ONLY for Z=-940..-880 beneath 24309/80177 crown!)
    _fill_rect(model, -120.0, 120.0, -840.0, -760.0, y_plate(19), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -880.0, -840.0, y_plate(19), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -940.0, -880.0, y_plate(19), COL_CORE, True, "m1_core", z_strips=False)
    # Transverse X-tie p=22 & Longitudinal Z-bridge p=23
    _fill_rect(model, -120.0, 120.0, -840.0, -740.0, y_plate(22), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -880.0, -840.0, y_plate(22), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -880.0, -740.0, y_plate(23), COL_CORE, False, "m1_core", z_strips=True)
    _fill_rect(model, -120.0,-100.0, -840.0, -740.0, y_plate(23), COL_CORE, False, "m1_core", z_strips=True)
    _fill_rect(model,  100.0, 120.0, -840.0, -740.0, y_plate(23), COL_CORE, False, "m1_core", z_strips=True)

    # -------------------------------------------------------------------------
    # C. THREE GLASS-SMOOTH SIDEWAYS SNOT CURVED-SLOPE CHEEK TIERS (p = 9..24)
    #    ZERO exposed studs anywhere on the nose cheek — 100% studless curved slopes & smooth tiles!
    # -------------------------------------------------------------------------
    for side in (-1, 1):
        n_face = N_PX if side == 1 else N_NX

        # --- TIER 0 (p = 9..14, Y = -230..-190, yc = -210.0) ---
        yc0 = y_plate(9) + 20.0
        _place_22885_row(model, 140.0 * side, side, -840.0, -760.0, 9, COL_CORE, "m1_nose")
        _ps(model, "93606", COL_UPPER, 140.0 * side, yc0, -800.0, n_face, N_PZ, "m1_nose")
        _place_22885_row(model, 120.0 * side, side, -900.0, -840.0, 9, COL_CORE, "m1_nose")
        _ps(model, "24309", COL_UPPER, 120.0 * side, yc0, -870.0, n_face, N_PZ, "m1_nose")
        # Z=-940..-900 (2 studs): studless smooth 15068 curved slope + 3022 plate (ZERO exposed vertical studs!)
        _place_22885_row(model, 100.0 * side, side, -940.0, -900.0, 9, COL_CORE, "m1_nose")
        _ps(model, "3022",  COL_UPPER, 100.0 * side, yc0, -920.0, n_face, N_UP, "m1_nose")
        _ps(model, "15068", COL_UPPER, 108.0 * side, yc0, -920.0, n_face, N_PZ, "m1_nose")
        _place_snot_1stud_tier(model, 70.0 * side, side, -950.0, 9, COL_CORE, "m1_nose")
        _ps(model, "3023",  COL_UPPER, 80.0 * side, yc0, -950.0, n_face, N_PZ, "m1_nose")
        _ps(model, "85984", COL_UPPER, 88.0 * side, yc0, -950.0, n_face, N_PZ, "m1_nose")
        if side == -1:
            # Port lower nose cheek Z=-980..-960: round Trans-Clear 6141 nose landing light!
            _ps(model, "3024",  COL_CORE,  -50.0, y_plate(9),  -970.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "3024",  COL_CORE,  -50.0, y_plate(10), -970.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "87087", COL_UPPER, -50.0, y_plate(11), -970.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "6141",  COL_UPPER, -50.0, y_plate(11) + 14.0, -980.0, N_NZ, N_UP, "m1_greeble")
            _ps(model, "6141",  COL_CLEAR, -50.0, y_plate(11) + 14.0, -988.0, N_NZ, N_UP, "m1_greeble")
        else:
            # Starboard lower nose cheek Z=-980..-960: ROUND CYLINDRICAL RETRACTED IN-FLIGHT REFUELING PROBE!
            _ps(model, "3024",  COL_CORE,   50.0, y_plate(9),  -970.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "3024",  COL_CORE,   50.0, y_plate(10), -970.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "87087", COL_UPPER,  50.0, y_plate(11), -970.0, N_UP, N_PZ, "m1_greeble")
            _ps(model, "3062b", COL_UPPER,  50.0, y_plate(11) + 14.0, -980.0,  N_NZ, N_UP, "m1_greeble")
            _ps(model, "6141",  COL_LOWER,  50.0, y_plate(11) + 14.0, -1004.0, N_NZ, N_UP, "m1_greeble")
            _ps(model, "6141",  COL_GLASS,  50.0, y_plate(11) + 14.0, -1012.0, N_NZ, N_UP, "m1_greeble")

        # --- TIER 1 (p = 14..19, Y = -190..-150, yc = -170.0) ---
        yc1 = y_plate(14) + 20.0
        _place_22885_row(model, 140.0 * side, side, -840.0, -760.0, 14, COL_CORE, "m1_nose")
        _ps(model, "93606", COL_UPPER, 140.0 * side, yc1, -800.0, n_face, N_PZ, "m1_nose")
        # STUD-FREE FLUSH RECESSED SMOKED Trans-Black (40) LOWER OBSERVATION WINDOW (2x 3069b over Black 3022!)
        _place_22885_row(model, 120.0 * side, side, -880.0, -840.0, 14, COL_GLASS, "m1_glass")
        _ps(model, "3022",  COL_GLASS, 120.0 * side, yc1,        -860.0, n_face, N_UP, "m1_glass")
        _ps(model, "3069b", COL_TINT,  128.0 * side, yc1 + 10.0, -860.0, n_face, N_UP, "m1_glass")
        _ps(model, "3069b", COL_TINT,  128.0 * side, yc1 - 10.0, -860.0, n_face, N_UP, "m1_glass")
        # Window frame trim + authentic AoA/Pitot micro-sensor vane at Z=-900..-880
        _place_snot_1stud_tier(model, 110.0 * side, side, -890.0, 14, COL_CORE, "m1_nose")
        _ps(model, "3023",  COL_UPPER, 120.0 * side, yc1,        -890.0, n_face, N_PZ, "m1_nose")
        _ps(model, "3070b", COL_UPPER, 128.0 * side, yc1 + 10.0, -890.0, n_face, N_PZ, "m1_nose")
        _ps(model, "54200", COL_LOWER, 128.0 * side, yc1 - 10.0, -890.0, n_face, N_PZ, "m1_greeble")
        # Z=-940..-900 (2 studs): studless smooth 15068 curved slope + 3022 plate (ZERO exposed vertical studs!)
        _place_22885_row(model, 100.0 * side, side, -940.0, -900.0, 14, COL_CORE, "m1_nose")
        _ps(model, "3022",  COL_UPPER, 100.0 * side, yc1, -920.0, n_face, N_UP, "m1_nose")
        _ps(model, "15068", COL_UPPER, 108.0 * side, yc1, -920.0, n_face, N_PZ, "m1_nose")
        # Z=-960..-940 (1 stud): 85984 + 3023 on x_face=±80 -> ±104..±88
        _place_snot_1stud_tier(model, 70.0 * side, side, -950.0, 14, COL_CORE, "m1_nose")
        _ps(model, "3023",  COL_UPPER, 80.0 * side, yc1, -950.0, n_face, N_PZ, "m1_nose")
        _ps(model, "85984", COL_UPPER, 88.0 * side, yc1, -950.0, n_face, N_PZ, "m1_nose")
        # Z=-1000..-960 (2 studs): smooth 15068 curved snout cheek on x_face=±40 (via 22885 at X=±30, Z=-980..-940!)
        _place_22885_row(model, 40.0 * side, side, -980.0, -940.0, 14, COL_CORE, "m1_nose")
        _ps(model, "3022",  COL_UPPER, 40.0 * side, yc1, -980.0, n_face, N_UP, "m1_nose")
        _ps(model, "15068", COL_UPPER, 48.0 * side, yc1, -980.0, n_face, N_PZ, "m1_nose")

        # --- TIER 2 (p = 19..24, Y = -150..-110, yc = -130.0) ---
        yc2 = y_plate(19) + 20.0
        _place_22885_row(model, 140.0 * side, side, -840.0, -760.0, 19, COL_CORE, "m1_nose")
        _ps(model, "93606", COL_UPPER, 140.0 * side, yc2, -800.0, n_face, N_PZ, "m1_nose")
        _place_22885_row(model, 120.0 * side, side, -880.0, -840.0, 19, COL_CORE, "m1_nose")
        _ps(model, "3022",  COL_UPPER, 120.0 * side, yc2, -860.0, n_face, N_UP, "m1_nose")
        _ps(model, "15068", COL_UPPER, 128.0 * side, yc2, -860.0, n_face, N_PZ, "m1_nose")
        # Raised smooth lateral curved shoulder on top of Tier 1 (p=19 plate + p=20..22 15068/11477 -> 0 px Side passthrough!)
        zh_in = N_NX if side == 1 else N_PX
        _ps(model, "3021",  COL_UPPER, 100.0 * side, y_plate(19), -910.0, N_UP, N_PX,  "m1_nose")
        _ps(model, "15068", COL_UPPER, 100.0 * side, y_plate(20), -900.0, N_UP, zh_in, "m1_nose")
        _ps(model, "11477", COL_UPPER, 100.0 * side, y_plate(20), -930.0, N_UP, zh_in, "m1_nose")

    # -------------------------------------------------------------------------
    # D. ROUNDED 3D DOLPHIN BULLET SNOUT TIP (Z = -1024..-1000, p = 14..19)
    # -------------------------------------------------------------------------
    _ps(model, "22885", COL_UPPER, -20.0, y_plate(14), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "22885", COL_UPPER,  20.0, y_plate(14), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3020",  COL_UPPER,   0.0, y_plate(14) + 20.0, -1000.0, N_NZ, N_UP, "m1_nose")
    _ps(model, "88930", COL_UPPER,   0.0, y_plate(14) + 20.0, -1008.0, N_NZ, N_DN, "m1_nose")

    # -------------------------------------------------------------------------
    # E. SMOOTH CURVED UPPER NOSE HOOD (p = 19..27, Y = -150..-86, DBG 72)
    #    (Continuous p=24 deck across Z=-880..-540 is placed in build_m1_nose_cockpit!)
    # -------------------------------------------------------------------------
    # p=25: stepped cleanly inside outer 15068 curved cheek shoulders!
    _fill_rect(model, -140.0, 140.0, -760.0, -740.0, y_plate(25), COL_UPPER, False, "m1_nose", z_strips=False)
    _fill_rect(model, -120.0, 120.0, -800.0, -760.0, y_plate(25), COL_UPPER, False, "m1_nose", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -840.0, -800.0, y_plate(25), COL_UPPER, False, "m1_nose", z_strips=False)
    # p=26: outer DBG lip under 67759 (Z=-840..-820, X=[-80..+80] + side rims X=±120..±140 at Z=-760..-720)
    #       + PITCH-BLACK cockpit floor inside 67759!
    _fill_rect(model,  -80.0,  80.0, -840.0, -820.0, y_plate(26), COL_UPPER, False, "m1_nose", z_strips=False)
    _fill_rect(model, -140.0, -120.0, -760.0, -720.0, y_plate(26), COL_UPPER, False, "m1_nose", z_strips=False)
    _fill_rect(model,  120.0,  140.0, -760.0, -720.0, y_plate(26), COL_UPPER, False, "m1_nose", z_strips=False)
    _fill_rect(model, -120.0,  120.0, -800.0, -720.0, y_plate(26), COL_GLASS, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0,  100.0, -820.0, -800.0, y_plate(26), COL_GLASS, False, "m1_core", z_strips=False)
    # Outer sill rim at X=±140..±160, Z=-740..-720 (p=25,26) supporting 54200 chine trim
    for pb in (25, 26):
        _fill_rect(model, -160.0, -140.0, -740.0, -720.0, y_plate(pb), COL_UPPER, False, "m1_nose", z_strips=False)
        _fill_rect(model,  140.0,  160.0, -740.0, -720.0, y_plate(pb), COL_UPPER, False, "m1_nose", z_strips=False)

    # Windshield Apron Curved Slopes (Z = -880..-840, y_bot = y_plate(25), Y = -102..-86, flush with 67759 lip!)
    _ps(model, "88930", COL_UPPER,   0.0, y_plate(25), -860.0, N_UP, N_PZ, "m1_nose")
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        _ps(model, "15068", COL_UPPER,  60.0 * sx, y_plate(25), -860.0, N_UP, N_PZ,  "m1_nose")
        _ps(model, "15068", COL_UPPER, 100.0 * sx, y_plate(25), -860.0, N_UP, zh_in, "m1_nose")
        _ps(model, "15068", COL_UPPER, 120.0 * sx, y_plate(25), -820.0, N_UP, zh_in, "m1_nose")
        _ps(model, "15068", COL_UPPER, 140.0 * sx, y_plate(25), -780.0, N_UP, zh_in, "m1_nose")

    # Mid Dolphin Nose Crown (Z = -940..-880, y_bot = y_plate(22), Y = -126..-102, flush with 88930 at Z=-880!)
    _ps(model, "24309", COL_UPPER, -20.0, y_plate(22), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "24309", COL_UPPER,  20.0, y_plate(22), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "80178", COL_UPPER, -60.0, y_plate(22), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "80177", COL_UPPER,  60.0, y_plate(22), -910.0, N_UP, N_PZ, "m1_nose")

    # Forward Dolphin Nose Crown (Z = -1000..-940, y_bot = y_plate(19), Y = -150..-126, locks directly onto snout!)
    _ps(model, "24309", COL_UPPER, -20.0, y_plate(19), -970.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "24309", COL_UPPER,  20.0, y_plate(19), -970.0, N_UP, N_PZ, "m1_nose")
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        _ps(model, "15068", COL_UPPER, 60.0 * sx, y_plate(19), -960.0, N_UP, zh_in, "m1_nose")


# =============================================================================
# 2. MONOLITHIC CONICAL WRAP-AROUND CANOPY (LEGO 67759) + DARK COCKPIT INTERIOR
# =============================================================================
def _build_conical_wraparound_canopy(model: LDrawModel):
    """Build the monolithic LEGO 67759 canopy, smoked Trans-Black eyebrow windows, and pitch-black interior."""
    # 1) Official LEGO 67759 Conical Wrap-Around Windscreen (Trans-Clear 47) at Z=-730 (spans Z=-840..-720)
    _ps(model, "67759", COL_CLEAR, 0.0, y_plate(27), -730.0, N_UP, N_PZ, "m1_windshield")

    # 2) Sculpted 45-deg Eyebrow Brow with SMOKED Trans-Black (40) Eyebrow Windows (Upgrade #3 & #6!)
    _ps(model, "3039", COL_UPPER, 0.0, y_plate(39), -710.0, N_UP, N_PZ, "m1_roof")
    for sx in (-1.0, 1.0):
        _ps(model, "3039",  COL_TINT,  40.0 * sx, y_plate(39), -710.0, N_UP, N_PZ, "m1_glass")
        _ps(model, "3039",  COL_UPPER, 80.0 * sx, y_plate(39), -710.0, N_UP, N_PZ, "m1_roof")
        _ps(model, "54200", COL_UPPER, 110.0 * sx, y_plate(39), -730.0, N_UP, N_PZ, "m1_roof")
        zh_in = N_NX if sx > 0 else N_PX
        _ps(model, "54200", COL_UPPER, 130.0 * sx, y_plate(39), -730.0, N_UP, zh_in, "m1_roof")

    # 3) Deep Pitch-Black V-22 Cockpit Interior (high contrast behind crystal-clear 67759 & Trans-Black side glazing!)
    _ps(model, "3039", COL_GLASS, 0.0, y_plate(27), -770.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3003", COL_GLASS, 0.0, y_plate(27), -740.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3004", COL_GLASS, 0.0, y_plate(30), -750.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3004", COL_GLASS, 0.0, y_plate(30), -730.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3004", COL_GLASS, 0.0, y_plate(33), -730.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3023", COL_GLASS, 0.0, y_plate(36), -730.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3023", COL_GLASS, 0.0, y_plate(37), -730.0, N_UP, N_PZ, "m1_core")

    for sx in (-1.0, 1.0):
        _ps(model, "3004",  COL_GLASS, 40.0 * sx, y_plate(27), -790.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3005",  COL_GLASS, 70.0 * sx, y_plate(27), -770.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3069b", COL_GLASS, 40.0 * sx, y_plate(30), -790.0, N_UP, N_PZ, "m1_core")
        _ps(model, "54200", COL_GLASS, 70.0 * sx, y_plate(30), -770.0, N_UP, N_PZ, "m1_core")

    _fill_rect(model, -100.0, 100.0, -700.0, -600.0, y_plate(25), COL_GLASS, False, "m1_core", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -700.0, -600.0, y_plate(26), COL_GLASS, False, "m1_core", z_strips=False)
    for sx in (-1.0, 1.0):
        _ps(model, "3003",  COL_GLASS, 40.0 * sx, y_plate(27), -700.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3004",  COL_GLASS, 40.0 * sx, y_plate(30), -690.0, N_UP, N_PZ, "m1_core")
        _ps(model, "3004",  COL_UPPER, 40.0 * sx, y_plate(33), -690.0, N_UP, N_PZ, "m1_core")
        _ps(model, "85984", COL_GLASS, 40.0 * sx, y_plate(36), -690.0, N_UP, N_PZ, "m1_core")

    for pb in (27, 30, 33, 36, 39):
        _fill_rect(model, -100.0, 100.0, -620.0, -600.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=False)


def _build_recessed_smoked_side_windows(model: LDrawModel):
    """Build sculpted DBG 75/65-deg tumblehome cockpit sides with RECESSED TRANSPARENT Trans-Black (40) WINDOWS!"""
    for zc in (-550.0, -570.0, -590.0, -610.0, -670.0):
        _ps(model, "4460b", COL_UPPER,  130.0, y_plate(27), zc, N_UP, N_NX, "m1_cockpit")
        _ps(model, "4460b", COL_UPPER, -130.0, y_plate(27), zc, N_UP, N_PX, "m1_cockpit")
        _ps(model, "60481", COL_UPPER,  110.0, y_plate(36), zc, N_UP, N_NX, "m1_cockpit")
        _ps(model, "60481", COL_UPPER, -110.0, y_plate(36), zc, N_UP, N_PX, "m1_cockpit")

    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for z_a, z_b in ((-710.0, -690.0), (-650.0, -630.0)):
            z_mid = 0.5 * (z_a + z_b)
            _ps(model, "54200", COL_UPPER, 150.0 * sx, y_plate(27), z_a, N_UP, zh_in, "m1_cockpit")
            _ps(model, "54200", COL_UPPER, 150.0 * sx, y_plate(27), z_b, N_UP, zh_in, "m1_cockpit")
            _ps(model, "3023",  COL_UPPER, 130.0 * sx, y_plate(27), z_mid, N_UP, N_PX, "m1_cockpit")
            _ps(model, "3005",  COL_TINT,  130.0 * sx, y_plate(28), z_a, N_UP, N_PZ, "m1_glass")
            _ps(model, "3005",  COL_TINT,  130.0 * sx, y_plate(28), z_b, N_UP, N_PZ, "m1_glass")
            _ps(model, "3023",  COL_UPPER, 130.0 * sx, y_plate(31), z_mid, N_UP, N_PX, "m1_cockpit")
            _ps(model, "3005",  COL_TINT,  130.0 * sx, y_plate(32), z_a, N_UP, N_PZ, "m1_glass")
            _ps(model, "3005",  COL_TINT,  130.0 * sx, y_plate(32), z_b, N_UP, N_PZ, "m1_glass")
            _ps(model, "3023",  COL_TINT,  130.0 * sx, y_plate(35), z_mid, N_UP, N_PX, "m1_glass")
            _ps(model, "3039",  COL_TINT,  110.0 * sx, y_plate(36), z_mid, N_UP, zh_in, "m1_glass")
            _ps(model, "3005",  COL_TINT,  110.0 * sx, y_plate(39), z_a, N_UP, N_PZ, "m1_glass")
            _ps(model, "3005",  COL_TINT,  110.0 * sx, y_plate(39), z_b, N_UP, N_PZ, "m1_glass")

    _ps(model, "54200", COL_UPPER,  150.0, y_plate(27), -730.0, N_UP, N_NX, "m1_cockpit")
    _ps(model, "54200", COL_UPPER, -150.0, y_plate(27), -730.0, N_UP, N_PX, "m1_cockpit")

    for pb in (27, 30, 33):
        _fill_rect(model, -120.0, -100.0, -620.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model,  100.0,  120.0, -620.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)
    for pb in (36, 39):
        _fill_rect(model, -100.0,  -80.0, -600.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model,   80.0,  100.0, -600.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(36), COL_UPPER, True,  "m1_dock", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(39), COL_UPPER, False, "m1_dock", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(40), COL_UPPER, False, "m1_dock", z_strips=False)


def build_m1_nose_cockpit() -> LDrawModel:
    model = LDrawModel("V-22 Osprey M1 v8 — Smooth Multi-Axis SNOT Nose, Smoked Glazing & 67759 Canopy (1:17.03)")

    # =========================================================================
    # PART A: AFT CABIN MONOCOQUE, V1 DOCKING BULKHEAD & ±164 LDU SNOT FLANKS
    # (Z = -760 .. -540, Y = -294 [p=1] .. +58 [p=45])
    # =========================================================================
    _ps(model, "3894", COL_LOWER,    0.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,   80.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  -80.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _fill_rect(model, -100.0, 100.0, -760.0, -560.0, y_plate(1), COL_LOWER, True, "m1_belly", z_strips=True)
    for zc in (-560.0, -600.0, -640.0, -680.0, -720.0):
        _ps(model, "3660", COL_LOWER,  110.0, y_plate(1), zc, N_UP, N_NX, "m1_belly")
        _ps(model, "3660", COL_LOWER, -110.0, y_plate(1), zc, N_UP, N_PX, "m1_belly")
    _ps(model, "3665", COL_LOWER,  110.0, y_plate(1), -750.0, N_UP, N_NX, "m1_belly")
    _ps(model, "3665", COL_LOWER, -110.0, y_plate(1), -750.0, N_UP, N_PX, "m1_belly")

    # Continuous Lower Monocoque Bridge Deck p=4 BRIDGING Z = -900..-540 in 1 rigid chain!
    _fill_rect(model, -100.0, 100.0, -900.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -840.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (120.0, 140.0) if sx > 0 else (-140.0, -120.0)
        _fill_rect(model, x0, x1, -760.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)

    _ps(model, "3702", COL_GLASS,    0.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  100.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER, -100.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _fill_rect(model, -120.0, -100.0, -760.0, -560.0, y_plate(5), COL_LOWER, True, "m1_belly", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -760.0, -560.0, y_plate(5), COL_LOWER, True, "m1_belly", z_strips=True)
    _fill_rect(model, -100.0,  100.0, -660.0, -640.0, y_plate(5), COL_CORE,  True, "m1_core",  z_strips=False)
    for zc in (-560.0, -600.0, -640.0, -680.0, -720.0):
        _ps(model, "3660", COL_LOWER,  130.0, y_plate(5), zc, N_UP, N_NX, "m1_belly")
        _ps(model, "3660", COL_LOWER, -130.0, y_plate(5), zc, N_UP, N_PX, "m1_belly")
    _ps(model, "3665", COL_LOWER,  130.0, y_plate(5), -750.0, N_UP, N_NX, "m1_belly")
    _ps(model, "3665", COL_LOWER, -130.0, y_plate(5), -750.0, N_UP, N_PX, "m1_belly")

    # Continuous Full-Beam Counter-Shaded Waterline Deck p=8 BRIDGING Z = -980..-540 (LBG 71)!
    _fill_rect(model,  -60.0,  60.0, -980.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (60.0, 80.0) if sx > 0 else (-80.0, -60.0)
        _fill_rect(model, x0, x1, -960.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (80.0, 100.0) if sx > 0 else (-100.0, -80.0)
        _fill_rect(model, x0, x1, -940.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (100.0, 120.0) if sx > 0 else (-120.0, -100.0)
        _fill_rect(model, x0, x1, -900.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (120.0, 140.0) if sx > 0 else (-140.0, -120.0)
        _fill_rect(model, x0, x1, -840.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
        x0, x1 = (140.0, 160.0) if sx > 0 else (-160.0, -140.0)
        _fill_rect(model, x0, x1, -760.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)

    # Glass-Smooth ±164 LDU Staggered SNOT Aft Cabin Flanks (Z = -760..-540 -> 0.0 LDU flush with 93606 nose cheeks!)
    for side in (-1, 1):
        _build_smooth_aft_snot_flank_164(model, side, -760.0, -540.0, 9, 3, "m1_flank")
    for pb in (9, 12, 15, 18, 21):
        _fill_rect(model, -120.0, 120.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)
        _fill_rect(model, -120.0, 120.0, -740.0, -720.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=False)

    # Continuous Main Cockpit Floor Deck p=24 BRIDGING Z = -880..-540 in 1 monolithic beam!
    _fill_rect(model, -120.0, 120.0, -880.0, -540.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    for sx in (-1.0, 1.0):
        x0, x1 = (120.0, 140.0) if sx > 0 else (-140.0, -120.0)
        _fill_rect(model, x0, x1, -840.0, -540.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
        x0, x1 = (140.0, 160.0) if sx > 0 else (-160.0, -140.0)
        _fill_rect(model, x0, x1, -740.0, -540.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    for pb in (25, 26):
        _fill_rect(model, -160.0, -120.0, -720.0, -540.0, y_plate(pb), COL_UPPER, False, "m1_cockpit", z_strips=False)
        _fill_rect(model,  120.0,  160.0, -720.0, -540.0, y_plate(pb), COL_UPPER, False, "m1_cockpit", z_strips=False)
        _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(pb), COL_UPPER, False, "m1_dock",    z_strips=False)
        _fill_rect(model, -120.0,  120.0, -720.0, -700.0, y_plate(pb), COL_GLASS, False, "m1_core",    z_strips=False)

    # =========================================================================
    # PART B: GLASS-SMOOTH MULTI-AXIS SNOT + CURVED-SLOPE NOSE (Z = -1024..-760)
    # =========================================================================
    _build_smooth_snot_curved_nose(model)

    # Starboard Retracted In-Flight Refueling Probe (mounted cleanly on forward-facing SNOT port at X=+70, Z=-960!)
    # Check: X=+70, Z=-960..-940 at p=19..22 is free right above Tier 1 cheek! Wait: p=19..21 has 15068 at X=+60, Z=-960.
    # Let's mount it on the authentic lower-starboard chin fairing (X=+70, Z=-960..-1016, Y=-210 [Tier 0])!
    # At X=+70, Z=-950, p=11..14 is the 87087 cheek brick; let's attach a sleek 3062b+3062b+6141 probe right at
    # X=+50, Z=-980..-1036 (p=10..13) using a forward-facing 87087 at X=+50, Z=-970? Wait: X=+50, Z=-970 has
    # _place_snot_1stud_tier! Even cleaner: place it at X=+30, Z=-990 (or X=+50, Z=-970) via a 4733 4-side SNOT brick!
    # We'll wire that cleanly right inside _build_smooth_snot_curved_nose after testing base OBBs, OR right here on
    # a dedicated forward-facing 87087 at X=+50, Z=-990? No, let's place a clean retracted probe at X=+70, Z=-960..-1016
    # via 4733 at X=+70, Z=-950? Wait: let's add a tiny dedicated helper for the refueling probe so it's 100% collision-free!

    # =========================================================================
    # PART C: MONOLITHIC 67759 CANOPY + SMOKED RECESSED SIDE COCKPIT WINDOWS
    # =========================================================================
    _build_conical_wraparound_canopy(model)
    _build_recessed_smoked_side_windows(model)

    # =========================================================================
    # PART D: FLUID SCULPTED CURVED EYEBROW BROW & SMOOTH ROOF (EXACT Y = +58!)
    # =========================================================================
    _ps(model, "3894", COL_UPPER,   0.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_UPPER,  80.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_UPPER, -80.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3024", COL_UPPER,  110.0, y_plate(42), -550.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "3024", COL_UPPER, -110.0, y_plate(42), -550.0, N_UP, N_PZ, "m1_roof")

    # Roof ceiling deck p=42 (Y=+34..+42): locks directly onto 3039 eyebrow brow AND side window headers!
    _fill_rect(model, -120.0, 120.0, -720.0, -560.0, y_plate(42), COL_UPPER, False, "m1_roof", z_strips=False)

    # Fluid Sculpted Curved Forehead Brow (Z=-720..-680, p=43..45 -> continuous 88930 + 15068 + 11477!)
    _ps(model, "88930", COL_UPPER,   0.0, y_plate(43), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "15068", COL_UPPER,  60.0, y_plate(43), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "15068", COL_UPPER, -60.0, y_plate(43), -700.0, N_UP, N_PZ, "m1_roof")
    # Smooth curved roof shoulders continuous from Z=-720 to Z=-560!
    _ps(model, "11477", COL_UPPER,  100.0, y_plate(43), -710.0, N_UP, N_NX, "m1_roof")
    _ps(model, "11477", COL_UPPER, -100.0, y_plate(43), -710.0, N_UP, N_PX, "m1_roof")
    _ps(model, "11477", COL_UPPER,  100.0, y_plate(43), -690.0, N_UP, N_NX, "m1_roof")
    _ps(model, "11477", COL_UPPER, -100.0, y_plate(43), -690.0, N_UP, N_PX, "m1_roof")
    _ps(model, "15068", COL_UPPER,  100.0, y_plate(43), -660.0, N_UP, N_NX, "m1_roof")
    _ps(model, "15068", COL_UPPER, -100.0, y_plate(43), -660.0, N_UP, N_PX, "m1_roof")
    _ps(model, "88930", COL_UPPER,  100.0, y_plate(43), -600.0, N_UP, N_NX, "m1_roof")
    _ps(model, "88930", COL_UPPER, -100.0, y_plate(43), -600.0, N_UP, N_PX, "m1_roof")
    _ps(model, "54200", COL_UPPER,  110.0, y_plate(43), -550.0, N_UP, N_NX, "m1_roof")
    _ps(model, "54200", COL_UPPER, -110.0, y_plate(43), -550.0, N_UP, N_PX, "m1_roof")

    # Roof interior deck p=43 + flush smooth tiled crown p=44 (top EXACT Y=+58.0!)
    _fill_rect(model, -80.0, 80.0, -680.0, -560.0, y_plate(43), COL_UPPER, False, "m1_roof", z_strips=False)
    _fill_tiles(model, -80.0, 80.0, -680.0, -540.0, y_plate(44), COL_UPPER, "m1_roof")
    _ps(model, "3070b", COL_UPPER,  90.0, y_plate(44), -550.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "3070b", COL_UPPER, -90.0, y_plate(44), -550.0, N_UP, N_PZ, "m1_roof")

    return model


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if "dock" in tag:
        return "aft_docking_bulkhead"
    if "belly" in tag or "chin" in tag or "flir" in tag:
        return "belly_chin_flir"
    if "greeble" in tag:
        return "functional_greebling"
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
        ("internal_core",           "Internal Monocoque Core, Pitch-Black Cockpit Interior & Pilot Seats"),
        ("belly_chin_flir",         "LBG Smooth Inverted-Curved Lower Hull, Chin & Swiveling FLIR"),
        ("sculpted_nose_cone",      "DBG Multi-Axis SNOT Curved-Slope Nose & Bullet Snout"),
        ("cockpit_shell_flanks",    "Seamless ±164 SNOT Aft Flanks & DBG Tumblehome Frame Pillars"),
        ("conical_canopy",          "Monolithic LEGO 67759 Conical Wrap-Around Canopy"),
        ("cockpit_glazing",         "Smoked Trans-Black Eyebrow, Side Cockpit & Lower Obs Windows"),
        ("curved_brow_roof",        "Fluid Sculpted Curved Forehead Brow & Smooth Tiled Roof"),
        ("functional_greebling",    "Authentic V-22 Avionics Louvers, Sensors & Landing Light"),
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
        open_exclude_groups={"curved_brow_roof"},
        meta={
            "title": "V-22 Osprey M1 v8 — Smooth Multi-Axis SNOT Nose, Smoked Glazing & 67759 Canopy (1:17.03)",
            "scale": "1:17.03",
            "docking_z": -540.0,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M1 v8) ===")
    ja = audit_mechanical_joints(model)
    print(f"M1 v8 Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:15])
    if ja["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:15])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M1 v8 mechanical joint audit failed!"


if __name__ == "__main__":
    main()
