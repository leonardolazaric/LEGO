"""V-22 Osprey M1 v7 — Double-Curvature Pixel-Art Nose + Monolithic Conical Wrap-Around Canopy (67759).

Scale: 1:17.03 (exact match to V1 full aircraft & W1 wing/nacelles, 1 stud = 20 LDU = 136 mm).
Major Architectural Breakthroughs:
  1. TRUE 3D DOUBLE-CURVATURE PIXEL-ART NOSE (Z = -720..-1024, p = 1..26):
     - Continuous 25-layer (1-plate = 8 LDU) parametric 3D super-ellipsoid surface X_surf(y, z) calibrated to Osprey1.png.
     - Diagonal LEGO Wedge Plates (24299/24307, 43722/43723, 41769/41770), gradient-aligned 54200 micro-slopes & 3070b tiles,
       88930 rounded snout, embedded 2-stud-deep observation windows, and 360-deg swiveling hemispherical Black FLIR turret.
  2. MONOLITHIC CONTINUOUS WRAP-AROUND CONICAL WINDSHIELD (LEGO 67759 — ZERO GAP, ZERO CORNER SLAT!):
     - Uses official LEGO 67759 (Windscreen 6 x 14 x 4 with Conical Sides, Trans-Clear 47), matching our 14-stud cockpit
       width (X = -140..+140), 6-stud depth (Z = -840..-720), and 43.8 deg aerospace rake on flat studs!
     - Topped by a flush 45-deg Trans-Clear eyebrow window brow (3040b/3039) locking straight into the Y=+58 curved roof,
       with a full detailed V-22 cockpit interior (sloped center mullion, dual MFD glare-shield, twin pilot seats) visible inside!
"""

from __future__ import annotations

import math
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

# Authentic USMC MV-22B Tactical Gray Palette
COL_UPPER = 71   # Light Bluish Gray (upper double-curvature nose, cheeks, brow, roof)
COL_LOWER = 72   # Dark Bluish Gray (lower boat-hull belly, chin, FLIR mount, seat shells)
COL_GLASS = 0    # Glossy Black (side cockpit glazing, internal center mullion, glare-shield, obs windows)
COL_CLEAR = 47   # Trans-Clear (official LEGO 67759 conical wrap-around canopy & 3040b eyebrow windows)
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


def y_plate(p: int) -> float:
    return Y0 + P_STEP * p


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


def _place_22885_snot_wall(model: LDrawModel, x_face: float, side: int,
                           z0: float, z1: float, p_bot: int, n_tiers: int,
                           tag: str = "m1_flank"):
    zh_brick = N_NX if side == 1 else N_PX
    x_brick_c = x_face - 10.0 * side
    nz = int(round((z1 - z0) / 20.0))
    for t in range(n_tiers):
        yb = y_plate(p_bot + 5 * t)
        iz = 0
        while iz < nz:
            if nz - iz >= 2:
                zc = z0 + (iz + 1.0) * 20.0
                _ps(model, "22885", COL_CORE, x_brick_c, yb, zc, N_UP, zh_brick, tag)
                iz += 2
            else:
                zc = z0 + (iz + 0.5) * 20.0
                _ps(model, "87087", COL_CORE, x_brick_c, yb, zc, N_UP, zh_brick, tag)
                _ps(model, "3024",  COL_CORE, x_brick_c, yb + 24.0, zc, N_UP, N_PZ, tag)
                _ps(model, "3024",  COL_CORE, x_brick_c, yb + 32.0, zc, N_UP, N_PZ, tag)
                iz += 1


def _build_snot_flat_flank(model: LDrawModel, x_face: float, side: int,
                           z0: float, z1: float, p_bot: int, n_tiers: int,
                           color_fn, tag: str = "m1_flank"):
    """Smooth flush SNOT-tiled flat vertical aft cabin flank (staggered running-bond seams)."""
    _place_22885_snot_wall(model, x_face, side, z0, z1, p_bot, n_tiers, tag)
    n_face = N_PX if side == 1 else N_NX
    nz = int(round((z1 - z0) / 20.0))
    for t in range(n_tiers):
        yc = y_plate(p_bot + 5 * t) + 20.0
        iz = 0
        while iz < nz:
            col = color_fn(t, z0 + (iz + 0.5) * 20.0)
            run = 1
            while iz + run < nz and color_fn(t, z0 + (iz + run + 0.5) * 20.0) == col:
                run += 1
            off = 0
            if (t % 2 == 1) and run >= 4:
                zc = z0 + (iz + 1.0) * 20.0
                _ps(model, "3068b", col, x_face, yc, zc, n_face, N_UP, tag)
                off = 2
            while off < run:
                rem = run - off
                for w, pk in TILE_2X:
                    if rem >= w:
                        zc = z0 + (iz + off + 0.5 * w) * 20.0
                        _ps(model, pk, col, x_face, yc, zc, n_face, N_UP, tag)
                        off += w
                        break
                else:
                    zc = z0 + (iz + off + 0.5) * 20.0
                    _ps(model, "3069b", col, x_face, yc, zc, n_face, N_PZ, tag)
                    off += 1
            iz += run


# =============================================================================
# 1. PARAMETRIC 3D DOUBLE-CURVATURE SUPER-ELLIPSOID PIXEL-ART NOSE SCULPTOR
# =============================================================================
# Calibrated directly to Osprey1.png (Side Y_bot/Y_top, Top W_sym, Front oval)
# Stations Z = -720..-1020 (centers Z_c = -730, -750, ..., -1010 -> 15 stud columns!)
_NOSE_Z_KNOTS = np.array([-720.0, -760.0, -800.0, -840.0, -880.0, -920.0, -960.0, -990.0, -1010.0, -1024.0])
_NOSE_W_KNOTS = np.array([ 166.0,  164.0,  158.0,  148.0,  134.0,  115.0,   90.0,   64.0,    40.0,     0.0])
_NOSE_YB_KNOTS = np.array([-294.0, -292.0, -288.0, -280.0, -270.0, -262.0, -250.0, -230.0,  -204.0,  -178.0])
_NOSE_YT_KNOTS = np.array([ -86.0,  -86.0,  -86.0,  -88.0, -100.0, -116.0, -132.0, -148.0,  -164.0,  -178.0])
_NOSE_N_KNOTS  = np.array([   3.4,    3.2,    3.0,    2.7,    2.5,    2.3,    2.15,   2.05,    2.0,     2.0])


def _nose_half_width(y: float, z: float) -> float:
    """Evaluate exact 3D double-curvature super-ellipsoid half-width X_surf(y, z) >= 0."""
    if z < -1024.0 or z > -720.0:
        return 0.0
    # np.interp expects ascending x, so negate z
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


def _place_plate_run_row(model: LDrawModel, ix_list: List[int], iz: int, p: int,
                         col_map: Dict[Tuple[int, int], int], tag: str):
    """Fill a single Z-row (iz) of plate layer p along X with merged 1xN plates respecting color splits."""
    if not ix_list:
        return
    yc = y_plate(p)
    zc = -730.0 - 20.0 * iz
    i = 0
    n = len(ix_list)
    while i < n:
        ix0 = ix_list[i]
        c0 = col_map[(ix0, iz)]
        j = i + 1
        while j < n and ix_list[j] == ix_list[j - 1] + 1 and col_map[(ix_list[j], iz)] == c0:
            j += 1
        run_len = j - i
        off = 0
        while off < run_len:
            rem = run_len - off
            for w, pk in PLATE_1X:
                if rem >= w:
                    xc = (-150.0 + 20.0 * (ix0 + off)) + 10.0 * (w - 1)
                    _ps(model, pk, c0, xc, yc, zc, N_UP, N_PZ, tag)
                    off += w
                    break
        i = j


def _place_plate_run_col(model: LDrawModel, ix: int, iz_list: List[int], p: int,
                         col_map: Dict[Tuple[int, int], int], tag: str):
    """Fill a single X-column (ix) of plate layer p along Z with merged 1xN plates respecting color splits."""
    if not iz_list:
        return
    yc = y_plate(p)
    xc = -150.0 + 20.0 * ix
    i = 0
    n = len(iz_list)
    while i < n:
        iz0 = iz_list[i]
        c0 = col_map[(ix, iz0)]
        j = i + 1
        while j < n and iz_list[j] == iz_list[j - 1] + 1 and col_map[(ix, iz_list[j])] == c0:
            j += 1
        run_len = j - i
        off = 0
        while off < run_len:
            rem = run_len - off
            for w, pk in PLATE_1X:
                if rem >= w:
                    # iz increases toward -Z, so center shifts by -10*(w-1)!
                    zc = (-730.0 - 20.0 * (iz0 + off)) - 10.0 * (w - 1)
                    _ps(model, pk, c0, xc, yc, zc, N_UP, N_PX, tag)
                    off += w
                    break
        i = j


def _build_double_curvature_pixel_nose(model: LDrawModel):
    """Build the 25-layer (1-plate = 8 LDU) double-curvature pixel-art nose (Z = -720..-1024, p = 1..26).

    - Diagonal LEGO Wedge Plates (41769/41770, 43722/43723, 24299/24307) follow the curved planform on EVERY plate!
    - Alternating Z-strips (even p) & X-strips (odd p) lock all 25 layers into 1 watertight monocoque!
    - Gradient-aligned 54200 micro-slopes & 3070b smooth tiles dress EVERY exposed upper double-curvature terrace!
    - Inverted slopes (3660/3665/3747b) & swiveling hemispherical Black FLIR turret finish the lower boat-hull chin!
    """
    # Grid indices:
    #   ix in 0..15 -> xc = -150 + 20*ix  (Port: 0..7 -> -150..-10; Stbd: 8..15 -> +10..+150)
    #   iz in 0..13 -> zc = -730 - 20*iz  (Z = -720..-1000; nose bullet dome extends -1000..-1024!)
    NX, NZ = 16, 14
    P_MIN, P_MAX = 1, 26

    # 1) Evaluate exact 3D double-curvature occupancy occ[p][ix][iz]
    occ: Dict[int, np.ndarray] = {}
    for p in range(P_MIN, P_MAX + 2):
        occ[p] = np.zeros((NX, NZ), dtype=bool)

    for p in range(P_MIN, P_MAX + 1):
        yc = y_plate(p) + 4.0  # mid-height of plate p
        for iz in range(NZ):
            zc = -730.0 - 20.0 * iz
            w_half = _nose_half_width(yc, zc)
            # Quantize to stud half-width (0..8 studs)
            n_st = int(round(w_half / 20.0))
            n_st = max(0, min(8, n_st))
            if n_st == 0:
                continue
            for k in range(n_st):
                ix_p = 7 - k   # Port (-10, -30, ..., -150)
                ix_s = 8 + k   # Stbd (+10, +30, ..., +150)
                occ[p][ix_p, iz] = True
                occ[p][ix_s, iz] = True

    # 2) Structural & mechanical cutouts/reinforcements on occ[p]:
    #   a) Keep p=1..4 aft nose belly cleanly connected to Z=-720 cabin belly (X=[-120..+120] -> k=0..5 at iz=0..2)
    for p in range(1, 5):
        for iz in range(0, 3):
            for k in range(6):
                occ[p][7 - k, iz] = True
                occ[p][8 + k, iz] = True
    #   b) Reserve FLIR turret space (X=[-20..+20] -> ix=7,8; Z=[-940..-900] -> iz=9,10) at p=1..7!
    for p in range(1, 8):
        for iz in (9, 10):
            occ[p][7, iz] = False
            occ[p][8, iz] = False
    #      Keep FLIR aft collar flanked at p=5..7 (Z=-920..-900, X=±30) -> seals final 62 px Side passthrough to 0 px!
    for p in (5, 6, 7):
        occ[p][6, 9] = True
        occ[p][9, 9] = True
    #      Keep p=8 solid directly over FLIR so upper 3941 snaps cleanly into p=8 deck!
    for iz in (9, 10):
        occ[8][7, iz] = True
        occ[8][8, iz] = True
    #   c) Reserve Nose Bullet Tip SNOT core (X=[-40..+40] -> ix=6..9; Z=[-1000..-980] -> iz=13; p=13..18)!
    for p in range(13, 18):
        for ix in (6, 7, 8, 9):
            occ[p][ix, 13] = False
    for ix in (6, 7, 8, 9):
        occ[12][ix, 13] = True
        occ[18][ix, 13] = True
    #   d) Solid p=24..26 cockpit floor & curved 67759 conical canopy seating deck (Z = -840..-720, top Y = -86!):
    #      - Front curved lip of 67759 grips 6 studs at Z=-830 (iz=5, X=-50..+50 -> ix=5..10)
    #      - Rear side rims of 67759 grip 4 studs at X=±130 (ix=1,14) at Z=-750 (iz=1) & Z=-730 (iz=0)
    #      - Cockpit interior floor (iz=0..4, ix=2..13) supports center mullion, glare-shield & twin pilot seats!
    for p in range(24, P_MAX + 1):
        for iz in (0, 1):
            for ix in range(1, 15):   # X = [-140..+140] at Z = -760..-720
                occ[p][ix, iz] = True
        for iz in (2, 3):
            for ix in range(2, 14):   # X = [-120..+120] at Z = -800..-760
                occ[p][ix, iz] = True
        for ix in range(3, 13):       # X = [-100..+100] at Z = -820..-800 (iz=4)
            occ[p][ix, 4] = True
        for ix in range(4, 12):       # X = [-80..+80] at Z = -840..-820 (iz=5 -> 67759 front curved lip!)
            occ[p][ix, 5] = True
    for p in (24, 25, 26):
        for ix in range(0, NX):       # Full beam X = [-160..+160] at Z = -740..-720 (iz=0)
            occ[p][ix, 0] = True
    #      Ensure solid underlying support at p=20..23 beneath the p=24..26 cockpit floor!
    for p in range(20, 24):
        for iz in range(0, 6):
            for ix in range(4, 12):
                occ[p][ix, iz] = True
    #   e) Prevent isolated overhanging single-plate 1x1 corners at p=1..3 & wedge-overhang 1x1 at p=22
    for p in range(1, 4):
        occ[p] = occ[p] & occ[p + 1]
    occ[22][3, 8] = False
    occ[22][12, 8] = False
    #   f) Reserve iz=0 on bridging layers p=4, p=8, p=24 so continuous aft-to-nose bridging plates lock Z=-740..-540 in 1 chain!
    for ix in range(1, 15):   # X = [-140..+140] at p=4
        occ[4][ix, 0] = False
    for ix in range(0, NX):   # X = [-160..+160] at p=8 and p=24
        occ[8][ix, 0] = False
        occ[24][ix, 0] = False

    # 3) Build each plate layer p = 1 .. 26 with DIAGONAL WEDGE PLATES on curved outer cheeks + interlocking plates!
    wedge_cut_cells: Dict[int, set] = {p: set() for p in range(P_MIN, P_MAX + 1)}
    wedge_nostud_cells: Dict[int, set] = {p: set() for p in range(P_MIN, P_MAX + 1)}

    for p in range(P_MIN, P_MAX + 1):
        grid = occ[p].copy()
        yc = y_plate(p)

        col_map: Dict[Tuple[int, int], int] = {}
        for ix in range(NX):
            for iz in range(NZ):
                col_map[(ix, iz)] = COL_LOWER if p <= 8 else COL_UPPER

        # Authentic Glossy Black lower observation window (2 studs deep so every Black plate interlocks into LBG shell!)
        if 14 <= p <= 16:
            for iz in (5, 6, 7):
                row_ix = [ix for ix in range(NX) if grid[ix, iz]]
                if len(row_ix) >= 4:
                    col_map[(row_ix[0], iz)] = COL_GLASS
                    col_map[(row_ix[1], iz)] = COL_GLASS
                    col_map[(row_ix[-1], iz)] = COL_GLASS
                    col_map[(row_ix[-2], iz)] = COL_GLASS

        placed_mask = np.zeros((NX, NZ), dtype=bool)
        for side in (-1, 1):
            iz = 1
            while iz < NZ - 1:
                if side == 1:
                    occ_cols = [ix for ix in range(8, NX) if grid[ix, iz] and not placed_mask[ix, iz]]
                    if not occ_cols:
                        iz += 1; continue
                    ix_out = max(occ_cols)
                    ix_in = ix_out - 1
                    if ix_in < 8 or not grid[ix_in, iz] or placed_mask[ix_in, iz]:
                        iz += 1; continue
                else:
                    occ_cols = [ix for ix in range(0, 8) if grid[ix, iz] and not placed_mask[ix, iz]]
                    if not occ_cols:
                        iz += 1; continue
                    ix_out = min(occ_cols)
                    ix_in = ix_out + 1
                    if ix_in > 7 or not grid[ix_in, iz] or placed_mask[ix_in, iz]:
                        iz += 1; continue

                matched = False
                for L, pk_port, pk_stbd in ((4, "41769", "41770"), (3, "43722", "43723"), (2, "24307", "24299")):
                    if iz + L - 1 >= NZ:
                        continue
                    c_ref = col_map[(ix_in, iz)]
                    if not all(grid[ix_in, iz + d] and not placed_mask[ix_in, iz + d] and col_map[(ix_in, iz + d)] == c_ref for d in range(L)):
                        continue
                    if not grid[ix_out, iz] or placed_mask[ix_out, iz] or col_map[(ix_out, iz)] != c_ref:
                        continue
                    if grid[ix_out, iz + L - 1]:
                        continue
                    out_clear = True
                    for d in range(L):
                        if side == 1 and ix_out + 1 < NX and grid[ix_out + 1, iz + d]:
                            out_clear = False
                        if side == -1 and ix_out - 1 >= 0 and grid[ix_out - 1, iz + d]:
                            out_clear = False
                        if placed_mask[ix_out, iz + d]:
                            out_clear = False
                    if not out_clear:
                        continue
                    if L == 4 and not (grid[ix_out, iz + 1] and not grid[ix_out, iz + 2]):
                        continue
                    pk = pk_stbd if side == 1 else pk_port
                    xc = 0.5 * ((-150.0 + 20.0 * ix_in) + (-150.0 + 20.0 * ix_out))
                    zc = -730.0 - 20.0 * (iz + 0.5 * (L - 1))
                    tag_w = "m1_belly" if p <= 8 else "m1_nose"
                    _ps(model, pk, c_ref, xc, yc, zc, N_UP, N_PZ, tag_w)
                    for d in range(L):
                        placed_mask[ix_in, iz + d] = True
                        placed_mask[ix_out, iz + d] = True
                        if not grid[ix_out, iz + d]:
                            wedge_cut_cells[p].add((ix_out, iz + d))
                        # All outer-column cells of 2x2/2x3/2x4 wedge plates (24299/43722/41769) have studs ONLY on ix_in!
                        wedge_nostud_cells[p].add((ix_out, iz + d))
                    iz += L
                    matched = True
                    break
                if not matched:
                    iz += 1

        tag_p = "m1_belly" if p <= 8 else "m1_nose"
        if p % 2 == 0:
            for ix in range(NX):
                iz_list = [iz for iz in range(NZ) if grid[ix, iz] and not placed_mask[ix, iz]]
                _place_plate_run_col(model, ix, iz_list, p, col_map, tag_p)
        else:
            for iz in range(NZ):
                ix_list = [ix for ix in range(NX) if grid[ix, iz] and not placed_mask[ix, iz]]
                _place_plate_run_row(model, ix_list, iz, p, col_map, tag_p)

    # 4) UPPER DOUBLE-CURVATURE GRADIENT MICRO-SLOPE & SMOOTH TILE DRESSING!
    for p in range(12, P_MAX):
        for ix in range(NX):
            for iz in range(NZ):
                if not occ[p][ix, iz]:
                    continue
                if occ[p + 1][ix, iz]:
                    continue
                # Skip wedge-cutout / studless tapered cells on layer p OR wedge OBBs on layer p+1!
                if (ix, iz) in wedge_cut_cells.get(p, set()) or (ix, iz) in wedge_nostud_cells.get(p, set()) or (ix, iz) in wedge_cut_cells.get(p + 1, set()):
                    continue
                xc = -150.0 + 20.0 * ix
                zc = -730.0 - 20.0 * iz
                # Keep 67759 curved canopy footprint (Z=-840..-720) & p=24 bridge deck clear of top micro-slopes/tiles!
                if iz == 0 and p >= 19:
                    continue
                if iz in (1, 2) and abs(xc) <= 135.0 and p >= 23:
                    continue
                if iz in (3, 4) and abs(xc) <= 115.0 and p >= 23:
                    continue
                if iz == 5 and abs(xc) <= 75.0 and p >= 23:
                    continue
                if iz == 13 and ix in (6, 7, 8, 9) and p >= 12:
                    continue

                in_ix = ix + 1 if ix < 8 else ix - 1
                hi_in  = (0 <= in_ix < NX) and occ[p + 1][in_ix, iz]
                hi_aft = (iz > 0) and occ[p + 1][ix, iz - 1]
                free2 = (p + 2 > P_MAX) or (
                    (not occ[p + 2][ix, iz]) and ((ix, iz) not in wedge_cut_cells.get(p + 2, set()))
                )

                col_cap = COL_UPPER if p >= 9 else COL_LOWER
                if free2 and (hi_in or hi_aft):
                    if hi_aft and not hi_in:
                        zh = N_PZ
                    elif hi_in and not hi_aft:
                        zh = N_NX if ix >= 8 else N_PX
                    else:
                        if abs(xc) > (-720.0 - zc) * 0.52:
                            zh = N_NX if ix >= 8 else N_PX
                        else:
                            zh = N_PZ
                    _ps(model, "54200", col_cap, xc, y_plate(p + 1), zc, N_UP, zh, "m1_nose")
                else:
                    _ps(model, "3070b", col_cap, xc, y_plate(p + 1), zc, N_UP, N_PZ, "m1_nose")

    # 5) ROUNDED 3D DOLPHIN BULLET NOSE TIP (Z = -1000..-1024, X = [-40..+40], p = 13..18)
    _ps(model, "22885", COL_UPPER, -20.0, y_plate(13), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "22885", COL_UPPER,  20.0, y_plate(13), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3020",  COL_UPPER,   0.0, y_plate(13) + 20.0, -1000.0, N_NZ, N_UP, "m1_nose")
    _ps(model, "88930", COL_UPPER,   0.0, y_plate(13) + 20.0, -1008.0, N_NZ, N_DN, "m1_nose")
    _ps(model, "85984", COL_UPPER, -20.0, y_plate(19), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "85984", COL_UPPER,  20.0, y_plate(19), -990.0, N_UP, N_PZ, "m1_nose")

    # 6) 360-DEG SWIVELING HEMISPHERICAL BLACK FLIR TURRET UNDER CHIN (Z = -920, X = 0, Y = -294..-238!)
    _ps(model, "3941", COL_LOWER, 0.0, y_plate(5), -920.0, N_UP, N_PZ, "m1_flir")
    model.place_ldu(
        "32062", 4, 0.0, y_plate(5), -920.0,
        (0.0, -1.0, 0.0,  1.0, 0.0, 0.0,  0.0, 0.0, 1.0),
        custom_shape="m1_flir",
    )
    _ps(model, "3941", COL_GLASS, 0.0, y_plate(5), -920.0, N_DN, N_PZ, "m1_flir")
    _ps(model, "4740", COL_GLASS, 0.0, y_plate(2), -920.0, N_DN, N_PZ, "m1_flir")


# =============================================================================
# 2. MONOLITHIC CONICAL WRAP-AROUND CANOPY (LEGO 67759) + COCKPIT INTERIOR
# =============================================================================
def _build_conical_wraparound_canopy(model: LDrawModel):
    """Build the continuous, zero-gap V-22 Osprey wrap-around canopy using official LEGO 67759:
      - LEGO 67759 (Windscreen 6 x 14 x 4 with Conical Sides, Trans-Clear 47) seated flush on p=26 sill (Y=-86..+10),
        spanning X = [-140..+140], Z = [-840..-720], 43.8 deg rake matching the real V-22 Osprey!
      - Flush 45-deg upper eyebrow brow (3039 center LBG + 3040b Trans-Clear eyebrow windows + LBG outer brow)
        snapped dead-flush onto 67759's top studs (Z=-730, Y=+10..+34, zero overhanging lip!) into the curved roof deck,
        plus chamfered LBG 54200 caps covering the outer clear studs at X=±110, ±130!
      - Detailed V-22 cockpit interior visible right through the crystal-clear 67759 canopy:
        sloped Glossy Black center windshield mullion, dual MFD glare-shield dashboard, twin armoured pilot seats,
        and recessed dark rear cockpit bulkhead (zero passthrough!).
    """
    # 1) Official LEGO 67759 Conical Wrap-Around Windscreen (Trans-Clear 47)
    #    Bottom rim grips 6 front studs (Z=-830, X=-50..+50) + 4 side studs (X=±130, Z=-750/-730) on p=26 deck!
    #    Top rail spans Z=-740..-720 (studs at Z=-730), meeting 4460b/60481 flush at Z=-720 and 3040b flush at Z=-740!
    _ps(model, "67759", COL_CLEAR, 0.0, y_plate(27), -730.0, N_UP, N_PZ, "m1_windshield")

    # 2) Flush 45-deg Upper Eyebrow Brow (p=39..42, Y=+10..+34, front foot at Z=-740, high stud at Z=-710!)
    #    Front anti-stud (Z=-730) locks dead-flush onto 67759 top rail (Z=-730) with ZERO overhanging lip!
    _ps(model, "3039",  COL_UPPER,   0.0, y_plate(39), -710.0, N_UP, N_PZ, "m1_roof")
    for sx in (-1.0, 1.0):
        # Twin authentic Trans-Clear V-22 eyebrow windows (X=±30, ±50)
        _ps(model, "3040b", COL_CLEAR,  30.0 * sx, y_plate(39), -710.0, N_UP, N_PZ, "m1_glass")
        _ps(model, "3040b", COL_CLEAR,  50.0 * sx, y_plate(39), -710.0, N_UP, N_PZ, "m1_glass")
        # Outer LBG eyebrow frame shoulders (X=±70, ±90) locking cleanly into p=42 roof deck!
        _ps(model, "3040b", COL_UPPER,  70.0 * sx, y_plate(39), -710.0, N_UP, N_PZ, "m1_roof")
        _ps(model, "3040b", COL_UPPER,  90.0 * sx, y_plate(39), -710.0, N_UP, N_PZ, "m1_roof")
        # Chamfered LBG caps covering the outer clear studs of 67759 (X=±110, ±130, Z=-730 -> zero exposed clear studs!)
        _ps(model, "54200", COL_UPPER, 110.0 * sx, y_plate(39), -730.0, N_UP, N_PZ, "m1_roof")
        zh_in = N_NX if sx > 0 else N_PX
        _ps(model, "54200", COL_UPPER, 130.0 * sx, y_plate(39), -730.0, N_UP, zh_in, "m1_roof")

    # 3) Detailed V-22 Cockpit Interior (all cleanly inside hollow 67759 interior, 100% locked to p=26 floor!)
    #    a) Sloped Glossy Black Center Windshield Mullion & Pedestal (X=[-20..+20], splits canopy into twin panes!)
    _ps(model, "3039", COL_GLASS, 0.0, y_plate(27), -770.0, N_UP, N_PZ, "m1_core")  # Z=-800..-760, cleanly behind 67759 glass!
    _ps(model, "3003", COL_GLASS, 0.0, y_plate(27), -740.0, N_UP, N_PZ, "m1_core")  # Z=-760..-720, pedestal base
    _ps(model, "3004", COL_GLASS, 0.0, y_plate(30), -750.0, N_UP, N_PZ, "m1_core")  # Z=-760..-740 (+10 LDU clear of 67759 glass!)
    _ps(model, "3004", COL_GLASS, 0.0, y_plate(30), -730.0, N_UP, N_PZ, "m1_core")  # Z=-740..-720
    _ps(model, "3004", COL_GLASS, 0.0, y_plate(33), -730.0, N_UP, N_PZ, "m1_core")  # Z=-740..-720 (+4 LDU clear of 67759 glass!)
    #       Top mullion cap (2 plates p=36..37 at Z=-730, Y=-14..+2 -> clears 67759 upper glass & top rail cleanly!)
    _ps(model, "3023", COL_GLASS, 0.0, y_plate(36), -730.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3023", COL_GLASS, 0.0, y_plate(37), -730.0, N_UP, N_PZ, "m1_core")

    #    b) Dual Pilot & Co-Pilot Instrument Glare-Shield & Angled MFD Console (X=±40 -> studs on ODD-10 ±30, ±50!)
    for sx in (-1.0, 1.0):
        _ps(model, "3004",  COL_GLASS, 40.0 * sx, y_plate(27), -790.0, N_UP, N_PZ, "m1_core")  # Base console X=±20..±60
        _ps(model, "3005",  COL_GLASS, 70.0 * sx, y_plate(27), -770.0, N_UP, N_PZ, "m1_core")  # Outer side console X=±60..±80
        _ps(model, "3069b", COL_LOWER, 40.0 * sx, y_plate(30), -790.0, N_UP, N_PZ, "m1_core")  # Smooth MFD glare-shield top
        _ps(model, "54200", COL_LOWER, 70.0 * sx, y_plate(30), -770.0, N_UP, N_PZ, "m1_core")  # Side avionics slope

    #    c) Twin Armoured Pilot & Co-Pilot Seats (X=±40 -> studs on ODD-10 ±30, ±50; Z=-710, -690 -> 100% locked!)
    _fill_rect(model, -80.0, 80.0, -700.0, -640.0, y_plate(25), COL_LOWER, False, "m1_core", z_strips=False)
    _fill_rect(model, -80.0, 80.0, -700.0, -640.0, y_plate(26), COL_LOWER, False, "m1_core", z_strips=False)
    for sx in (-1.0, 1.0):
        _ps(model, "3003",  COL_LOWER, 40.0 * sx, y_plate(27), -700.0, N_UP, N_PZ, "m1_core")  # Seat pan X=±20..±60, Z=-720..-680
        _ps(model, "3004",  COL_GLASS, 40.0 * sx, y_plate(30), -690.0, N_UP, N_PZ, "m1_core")  # Lower backrest Z=-700..-680
        _ps(model, "3004",  COL_LOWER, 40.0 * sx, y_plate(33), -690.0, N_UP, N_PZ, "m1_core")  # Upper backrest Z=-700..-680
        _ps(model, "85984", COL_GLASS, 40.0 * sx, y_plate(36), -690.0, N_UP, N_PZ, "m1_core")  # Armoured headrest!

    #    d) Recessed Dark Rear Cockpit Bulkhead (Z=-660..-640, X=[-80..+80], p=27..41 -> deep contrast & 0 px passthrough!)
    for pb in (27, 30, 33, 36, 39):
        _fill_rect(model, -80.0, 80.0, -660.0, -640.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=False)


def build_m1_nose_cockpit() -> LDrawModel:
    model = LDrawModel("V-22 Osprey M1 v7 — Double-Curvature Pixel-Art Nose & Monolithic 67759 Conical Canopy (1:17.03)")

    # =========================================================================
    # PART A: AFT CABIN MONOCOQUE, V1 DOCKING BULKHEAD & STAGGERED SNOT FLANKS
    # (Z = -720 .. -540, Y = -294 [p=1] .. +58 [p=45])
    # =========================================================================
    _ps(model, "3894", COL_LOWER,    0.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,   80.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  -80.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _fill_rect(model, -100.0, 100.0, -720.0, -560.0, y_plate(1), COL_LOWER, True, "m1_belly", z_strips=True)
    for zc in (-560.0, -600.0, -640.0, -680.0):
        _ps(model, "3660", COL_LOWER,  110.0, y_plate(1), zc, N_UP, N_NX, "m1_belly")
        _ps(model, "3660", COL_LOWER, -110.0, y_plate(1), zc, N_UP, N_PX, "m1_belly")
    _ps(model, "3665", COL_LOWER,  110.0, y_plate(1), -710.0, N_UP, N_NX, "m1_belly")
    _ps(model, "3665", COL_LOWER, -110.0, y_plate(1), -710.0, N_UP, N_PX, "m1_belly")

    # Continuous Lower Monocoque Deck p=4 BRIDGING Z = -740..-540 (locks Aft Cabin <-> Nose into 1 rigid chain!)
    _fill_rect(model, -140.0, 140.0, -740.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)

    _ps(model, "3702", COL_GLASS,    0.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  100.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER, -100.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _fill_rect(model, -120.0, -100.0, -720.0, -560.0, y_plate(5), COL_CORE, True, "m1_core", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -720.0, -560.0, y_plate(5), COL_CORE, True, "m1_core", z_strips=True)
    _fill_rect(model, -100.0,  100.0, -660.0, -640.0, y_plate(5), COL_CORE, True, "m1_core", z_strips=False)
    for zc in (-560.0, -600.0, -640.0, -680.0):
        _ps(model, "3660", COL_LOWER,  130.0, y_plate(5), zc, N_UP, N_NX, "m1_belly")
        _ps(model, "3660", COL_LOWER, -130.0, y_plate(5), zc, N_UP, N_PX, "m1_belly")
    _ps(model, "3665", COL_LOWER,  130.0, y_plate(5), -710.0, N_UP, N_NX, "m1_belly")
    _ps(model, "3665", COL_LOWER, -130.0, y_plate(5), -710.0, N_UP, N_PX, "m1_belly")

    # Continuous Full-Beam Floor Deck p=8 BRIDGING Z = -740..-540!
    _fill_rect(model, -160.0, 160.0, -740.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)

    # Staggered Running-Bond SNOT Aft Cabin Flanks (Z = -700..-540 = 8 studs EVEN = 4x 22885, ZERO 87087!)
    for side in (-1, 1):
        _build_snot_flat_flank(model, 160.0 * side, side, -700.0, -540.0, 9, 3, lambda t, z: COL_UPPER, "m1_flank")
        # Transition 1-stud brick column at Z = -720..-700 (X = ±140..±160, p=9..24) joining SNOT flank to pixel nose!
        for pb in (9, 12, 15, 18, 21):
            _ps(model, "3005", COL_UPPER, 150.0 * side, y_plate(pb), -710.0, N_UP, N_PZ, "m1_flank")
    for pb in (9, 12, 15, 18, 21):
        _fill_rect(model, -140.0, 140.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)
        _fill_rect(model, -140.0, 140.0, -720.0, -700.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=False)

    # Continuous Main Cockpit Floor Deck p=24 BRIDGING Z = -740..-540!
    _fill_rect(model, -160.0, 160.0, -740.0, -540.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    for pb in (25, 26):
        _fill_rect(model, -160.0, -120.0, -720.0, -540.0, y_plate(pb), COL_UPPER, False, "m1_cockpit", z_strips=False)
        _fill_rect(model,  120.0,  160.0, -720.0, -540.0, y_plate(pb), COL_UPPER, False, "m1_cockpit", z_strips=False)
        _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(pb), COL_UPPER, False, "m1_dock",    z_strips=False)
        _fill_rect(model, -120.0,  120.0, -720.0, -700.0, y_plate(pb), COL_UPPER, False, "m1_core",    z_strips=False)

    # =========================================================================
    # PART B: TRUE 3D DOUBLE-CURVATURE PIXEL-ART NOSE (Z = -720 .. -1024, p = 1..26)
    # =========================================================================
    _build_double_curvature_pixel_nose(model)

    # =========================================================================
    # PART C: MONOLITHIC CONICAL WRAP-AROUND CANOPY (LEGO 67759) + SIDE TUMBLEHOME
    # =========================================================================
    _build_conical_wraparound_canopy(model)

    # --- Lower Side Tumblehome Walls (p=27..36, 4460b 75 deg, Z = -720..-540 -> meets 67759 back edge flush at Z=-720!) ---
    for iz_idx in range(9):  # -550..-710 (front face at Z = -720!)
        zc = -550.0 - 20.0 * iz_idx
        if zc in (-610.0, -630.0, -650.0, -690.0, -710.0):
            col_w, tag_w = COL_GLASS, "m1_glass"
        elif zc == -670.0:
            col_w, tag_w = COL_LOWER, "m1_cockpit"
        else:
            col_w, tag_w = COL_UPPER, "m1_cockpit"
        _ps(model, "4460b", col_w,  130.0, y_plate(27), zc, N_UP, N_NX, tag_w)
        _ps(model, "4460b", col_w, -130.0, y_plate(27), zc, N_UP, N_PX, tag_w)
    # Smooth LBG aerodynamic chine trim at X=±150, Z=-730 (leaves X=±130 open for 67759 side-rim clutch!)
    _ps(model, "54200", COL_UPPER,  150.0, y_plate(27), -730.0, N_UP, N_NX, "m1_cockpit")
    _ps(model, "54200", COL_UPPER, -150.0, y_plate(27), -730.0, N_UP, N_PX, "m1_cockpit")

    for pb in (27, 30, 33):
        # Front-most 1x2 backing brick (Z=-720..-680) in Glossy Black (COL_GLASS) -> deep dark cockpit walls!
        _ps(model, "3004", COL_GLASS, -110.0, y_plate(pb), -700.0, N_UP, N_PX, "m1_core")
        _ps(model, "3004", COL_GLASS,  110.0, y_plate(pb), -700.0, N_UP, N_PX, "m1_core")
        _fill_rect(model, -120.0, -100.0, -680.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model,  100.0,  120.0, -680.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)

    # --- Upper Side Tumblehome Walls (p=36..42, 60481 65 deg, Z = -720..-540 -> meets 67759 flush at Z=-720!) ---
    for iz_idx in range(9):  # -550..-710
        zc = -550.0 - 20.0 * iz_idx
        if zc in (-630.0, -650.0, -690.0, -710.0):
            col_w, tag_w = COL_GLASS, "m1_glass"
        elif zc == -670.0:
            col_w, tag_w = COL_LOWER, "m1_cockpit"
        else:
            col_w, tag_w = COL_UPPER, "m1_cockpit"
        _ps(model, "60481", col_w,  110.0, y_plate(36), zc, N_UP, N_NX, tag_w)
        _ps(model, "60481", col_w, -110.0, y_plate(36), zc, N_UP, N_PX, tag_w)
    for pb in (36, 39):
        _fill_rect(model, -100.0,  -80.0, -700.0, -560.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=True)
        _fill_rect(model,   80.0,  100.0, -700.0, -560.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=True)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(36), COL_UPPER, True,  "m1_dock", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(39), COL_UPPER, False, "m1_dock", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(40), COL_UPPER, False, "m1_dock", z_strips=False)

    # =========================================================================
    # PART D: CALIBRATED LOW-PROFILE CURVED BROW & SMOOTH ROOF (EXACT Y = +58 [p=45]!)
    # =========================================================================
    _ps(model, "3894", COL_LOWER,   0.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  80.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER, -80.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3024", COL_UPPER,  110.0, y_plate(42), -550.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "3024", COL_UPPER, -110.0, y_plate(42), -550.0, N_UP, N_PZ, "m1_roof")

    # Roof ceiling deck p=42 (Y=+34..+42): locks directly onto 3039/3040b brow AND 60481(zc=-710) full width!
    _fill_rect(model, -120.0, 120.0, -720.0, -560.0, y_plate(42), COL_UPPER, False, "m1_roof", z_strips=False)

    # Smooth Curved Roof Brow (Z=-720..-680, p=43..45, top = EXACT Y=+58 -> continuous curve from 45-deg eyebrow!)
    _ps(model, "15068", COL_UPPER,   0.0, y_plate(43), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "15068", COL_UPPER,  40.0, y_plate(43), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "15068", COL_UPPER, -40.0, y_plate(43), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "11477", COL_UPPER,  70.0, y_plate(43), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "11477", COL_UPPER, -70.0, y_plate(43), -700.0, N_UP, N_PZ, "m1_roof")
    # Smooth curved roof shoulder extending flush to Z=-720 over 60481(zc=-710)!
    _ps(model, "11477", COL_UPPER,  100.0, y_plate(43), -710.0, N_UP, N_NX, "m1_roof")
    _ps(model, "11477", COL_UPPER, -100.0, y_plate(43), -710.0, N_UP, N_PX, "m1_roof")

    # Smooth Rounded Roof Shoulders (p=43..45, Y=+42..+58, Z=-700..-560, X=±80..±120)
    _ps(model, "88930", COL_UPPER,  100.0, y_plate(43), -600.0, N_UP, N_NX, "m1_roof")
    _ps(model, "88930", COL_UPPER, -100.0, y_plate(43), -600.0, N_UP, N_PX, "m1_roof")
    _ps(model, "15068", COL_UPPER,  100.0, y_plate(43), -660.0, N_UP, N_NX, "m1_roof")
    _ps(model, "15068", COL_UPPER, -100.0, y_plate(43), -660.0, N_UP, N_PX, "m1_roof")
    _ps(model, "11477", COL_UPPER,  100.0, y_plate(43), -690.0, N_UP, N_NX, "m1_roof")
    _ps(model, "11477", COL_UPPER, -100.0, y_plate(43), -690.0, N_UP, N_PX, "m1_roof")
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
        ("internal_core",           "Internal Monocoque Core, Cockpit Interior & Pilot Seats"),
        ("belly_chin_flir",         "Double-Curvature Lower Hull, Chin & Swiveling FLIR"),
        ("sculpted_nose_cone",      "25-Layer Double-Curvature Pixel-Art Nose Cone"),
        ("cockpit_shell_flanks",    "Staggered SNOT Aft Flanks & Tumblehome Side Windows"),
        ("conical_canopy",          "Monolithic LEGO 67759 Conical Wrap-Around Canopy"),
        ("cockpit_glazing",         "Trans-Clear Eyebrow Windows & Side Glazing"),
        ("curved_brow_roof",        "Calibrated Y=+58 Curved Brow & Smooth Tiled Roof"),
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
            "title": "V-22 Osprey M1 v7 — Double-Curvature Pixel-Art Nose & Monolithic 67759 Conical Canopy (1:17.03)",
            "scale": "1:17.03",
            "docking_z": -540.0,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M1 v7) ===")
    ja = audit_mechanical_joints(model)
    print(f"M1 v7 Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:15])
    if ja["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:15])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M1 v7 mechanical joint audit failed!"


if __name__ == "__main__":
    main()
