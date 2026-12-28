"""V-22 Osprey M3 v1 — Method D Smooth Hybrid Motorized Nacelle, PRGB/OEI Drivetrain,
67.2 cm 3-Blade Proprotor & 160-LDU Sculpted Parabolic Ogive Spinner (1:17.03).

Calibrated directly against v22.ac real 3D OML (S = 151.00 LDU/m, dy = 94.81, dz = 186.67):
  - Exact M1/M2 grid (Y0 = -302.0, P_STEP = 8.0; Technic holes at Y = +40, +80, ..., +360).
  - Local coordinates (Port Nacelle; mirror X for Starboard):
      * Center X = 0.0 (ships at X = ±1070.0 in full V-22 assembly, docking onto M4 Wing tip).
      * Nacelle Envelope: X = [-86..+86] (172 LDU vs v22.ac 174.1), Z = [-236..+16] (252 LDU vs v22.ac 247.2),
        Y = [-118..+378] (496 LDU vs v22.ac 496.5 — 0.5 LDU match!).
      * Rotor Mast & Spinner Axis: X = 0.0, Z = -60.0 (vs v22.ac bolG Z = -51.3).
      * Wingtip Tilt Turntable Axis (60T 18938): X = -90.0 (inboard), Y = +160.0, Z = -100.0.
      * Sculpted Parabolic Ogive Spinner: Y = [+476..+600], D = 160 LDU (vs v22.ac bolG Y = [+440..+597], D = 163!).
"""

from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from src.ldraw_engine import LDrawModel
from src.v22.common import (
    BLACK,
    BLUE,
    DBG,
    LBG,
    ORANGE,
    YELLOW,
    R_BEAM_Z_HY,
    R_GEAR_X,
    R_GEAR_Y,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    finalize_study,
    pin4274_orient,
    place_sys_on_face,
)
from src.v22.joint_audit import audit_mechanical_joints

Y0 = -302.0
P_STEP = 8.0

COL_UPPER = DBG    # 72 Dark Bluish Gray
COL_LOWER = LBG    # 71 Light Bluish Gray
COL_DARK  = BLACK  # 0 Black
COL_CORE  = DBG

N_UP = (0.0,  1.0,  0.0)
N_PX = (1.0,  0.0,  0.0)
N_NX = (-1.0, 0.0,  0.0)
N_PZ = (0.0,  0.0,  1.0)
N_NZ = (0.0,  0.0, -1.0)

R_ID     = (1.0, 0.0, 0.0,  0.0, 1.0, 0.0,  0.0,  0.0, 1.0)
R_MOT_UP = (1.0, 0.0, 0.0,  0.0, 0.0, 1.0,  0.0, -1.0, 0.0)

# Exact 40-40-60 OEI & 8T/24T PRGB 3:1 Geometry aligned 100% ON-GRID with Z=[-220..+20] System studs (-210,-190,...,+10):
Z_MOT  = -150.0
Z_LAY  =  -90.0
Z_MAST =  -50.0
Z_REAR =  -30.0
Y_TILT =  160.0
Y_MOT  =  180.0
Y_YOKE =  470.0

PLATE_1X = [(10, "4477"), (8, "3460"), (6, "3666"), (4, "3710"), (3, "3623"), (2, "3023"), (1, "3024")]
PLATE_2X = [(12, "2445"), (10, "3832"), (8, "3034"), (6, "3795"), (4, "3020"), (3, "3021"), (2, "3022")]
PLATE_4X = [(12, "3029"), (10, "3030"), (8, "3035"), (6, "3032"), (4, "3031")]
TILE_1X  = [(8, "4162"), (6, "6636"), (4, "2431"), (3, "63864"), (2, "3069b"), (1, "3070b")]
TILE_2X  = [(6, "69729"), (4, "87079"), (3, "26603"), (2, "3068b")]
BRICK_1X = [(8, "3008"), (6, "3009"), (4, "3010"), (2, "3004"), (1, "3005")]


def y_plate(p: int) -> float:
    return Y0 + P_STEP * p


def orient_axes(ex, ey, ez):
    return (ex[0], ey[0], ez[0], ex[1], ey[1], ez[1], ex[2], ey[2], ez[2])


def rot_y(deg: float):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (c, 0.0, s,  0.0, 1.0, 0.0,  -s, 0.0, c)


def _ps(model: LDrawModel, pk: str, color: int, x: float, y: float, z: float,
        normal_up=N_UP, z_high=N_PZ, tag: str = "m3_chassis"):
    place_sys_on_face(model, pk, color, x, y, z, normal_up, z_high, custom_shape=tag)


def _fill_rect(model: LDrawModel, x0: float, x1: float, z0: float, z1: float,
               y_bot: float, color: int, is_brick: bool = False, tag: str = "m3_chassis",
               z_strips: bool = False):
    nx = int(round((x1 - x0) / 20.0))
    nz = int(round((z1 - z0) / 20.0))
    if nx <= 0 or nz <= 0:
        return
    if is_brick:
        iz = 0
        while iz < nz:
            rem_z = nz - iz
            if rem_z >= 2 and not z_strips:
                zc = z0 + (iz + 1.0) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    if rem_x >= 4:
                        w, pk, zh = 4, "3001", N_PZ
                    elif rem_x == 3:
                        w, pk, zh = 3, "3002", N_PZ
                    elif rem_x == 2:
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
        return

    if not z_strips:
        iz = 0
        while iz < nz:
            rem_z = nz - iz
            if rem_z >= 4 and nx >= 4:
                zc = z0 + (iz + 2.0) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    placed = False
                    for w, pk in PLATE_4X:
                        if rem_x >= w:
                            _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                            ix += w
                            placed = True
                            break
                    if not placed:
                        if rem_x >= 2:
                            _ps(model, "3020", color, x0 + (ix + 1.0) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                            ix += 2
                        else:
                            _ps(model, "3710", color, x0 + (ix + 0.5) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                            ix += 1
                iz += 4
            elif rem_z >= 2:
                zc = z0 + (iz + 1.0) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    placed = False
                    for w, pk in PLATE_2X:
                        if rem_x >= w:
                            _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                            ix += w
                            placed = True
                            break
                    if not placed:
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
            if rem_x >= 4 and nz >= 4:
                xc = x0 + (ix + 2.0) * 20.0
                iz = 0
                while iz < nz:
                    rem_z = nz - iz
                    placed = False
                    for w, pk in PLATE_4X:
                        if rem_z >= w:
                            _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5 * w) * 20.0, N_UP, N_PX, tag)
                            iz += w
                            placed = True
                            break
                    if not placed:
                        if rem_z >= 2:
                            _ps(model, "3020", color, xc, y_bot, z0 + (iz + 1.0) * 20.0, N_UP, N_PZ, tag)
                            iz += 2
                        else:
                            _ps(model, "3710", color, xc, y_bot, z0 + (iz + 0.5) * 20.0, N_UP, N_PZ, tag)
                            iz += 1
                ix += 4
            elif rem_x >= 2:
                xc = x0 + (ix + 1.0) * 20.0
                iz = 0
                while iz < nz:
                    rem_z = nz - iz
                    placed = False
                    for w, pk in PLATE_2X:
                        if rem_z >= w:
                            _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5 * w) * 20.0, N_UP, N_PX, tag)
                            iz += w
                            placed = True
                            break
                    if not placed:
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
                y_bot: float, color: int, tag: str = "m3_intake"):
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
                placed = False
                for w, pk in TILE_2X:
                    if rem_x >= w:
                        _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                        ix += w
                        placed = True
                        break
                if not placed:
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


def _place_22885_row(model: LDrawModel, x_face: float, side: int, z0: float, z1: float,
                     p_bot: int, color: int = COL_CORE, tag: str = "m3_shell_inboard"):
    zh_brick = N_NX if side == 1 else N_PX
    x_brick_c = x_face - 10.0 * side
    yb = y_plate(p_bot)
    nz = int(round((z1 - z0) / 20.0))
    iz = 0
    while iz < nz:
        if nz - iz >= 2:
            _ps(model, "22885", color, x_brick_c, yb, z0 + (iz + 1.0) * 20.0, N_UP, zh_brick, tag)
            iz += 2
        else:
            zc = z0 + (iz + 0.5) * 20.0
            _ps(model, "3024",  color, x_brick_c, yb,        zc, N_UP, N_PZ,     tag)
            _ps(model, "3024",  color, x_brick_c, yb + 8.0,  zc, N_UP, N_PZ,     tag)
            _ps(model, "87087", color, x_brick_c, yb + 16.0, zc, N_UP, zh_brick, tag)
            iz += 1


def _build_side_snot_strip(model: LDrawModel, side: int, x_outer: float, z0: float, z1: float,
                           p_bot: int, color: int, tag: str, backing_layers: int = 1,
                           louver_z: float | None = None):
    """Build 1 vertical tier (5 plates = 40 LDU) of studless macro-tile SNOT flank at x_outer!
    With x_outer = ±86 and backing_layers=1 -> thickness = 16 LDU -> x_face = ±70 -> 22885 at X=±50..±70 (100% ON-GRID
    on the X=-70..+70 stud grid? Wait: X=-70..+70 is 7 studs -> use X=-70..+70 odd grid? NO! Keep 20-LDU EVEN grid:
    x_face = ±60 (22885 at X=±40..±60) OR x_face = ±80?
    WAIT: X=-70..+70 IS 7 studs (140 LDU) — totally legal on a 20-LDU grid as long as floor & roof span -70..+70 (7 studs)!
    And 7 studs (-70..+70) gives X=-50..+50 (100 LDU = 5 full studs) hollow bay inside AND exact ±86.0 = 172.0 LDU outer width!!
    """
    n_face = N_PX if side == 1 else N_NX
    thickness = 8.0 * (backing_layers + 1)
    x_face = x_outer - thickness * side
    yc = y_plate(p_bot) + 20.0
    nz = int(round((z1 - z0) / 20.0))
    if nz <= 0:
        return
    _place_22885_row(model, x_face, side, z0, z1, p_bot, COL_CORE, tag)
    for li in range(backing_layers):
        x_pl = x_face + (8.0 * li) * side
        iz = 0
        while iz < nz:
            rem = nz - iz
            placed = False
            for w, pk in PLATE_2X:
                if rem >= w:
                    _ps(model, pk, color, x_pl, yc, z0 + (iz + 0.5 * w) * 20.0, n_face, N_UP, tag)
                    iz += w
                    placed = True
                    break
            if not placed:
                _ps(model, "3023", color, x_pl, yc, z0 + (iz + 0.5) * 20.0, n_face, N_PZ, tag)
                iz += 1

    x_tile = x_outer - 8.0 * side
    iz = 0
    while iz < nz:
        zc_2 = z0 + (iz + 1.0) * 20.0
        if louver_z is not None and abs(zc_2 - louver_z) < 1.0 and nz - iz >= 2:
            _ps(model, "2412b", COL_DARK, x_tile, yc + 10.0, zc_2, n_face, N_UP, tag)
            _ps(model, "2412b", COL_DARK, x_tile, yc - 10.0, zc_2, n_face, N_UP, tag)
            iz += 2
            continue
        rem = nz - iz
        if louver_z is not None:
            for j in range(iz, nz):
                if abs(z0 + (j + 1.0) * 20.0 - louver_z) < 1.0 and j > iz:
                    rem = j - iz
                    break
        placed = False
        for w, pk in TILE_2X:
            if rem >= w:
                _ps(model, pk, color, x_tile, yc, z0 + (iz + 0.5 * w) * 20.0, n_face, N_UP, tag)
                iz += w
                placed = True
                break
        if not placed:
            _ps(model, "3069b", color, x_tile, yc, z0 + (iz + 0.5) * 20.0, n_face, N_PZ, tag)
            iz += 1


def build_m3_nacelle() -> LDrawModel:
    """Build complete M3 v1 Method D Smooth Hybrid Motorized Nacelle (1:17.03)."""
    model = LDrawModel(
        "V-22 Osprey M3 v1 — Method D Smooth Hybrid Motorized Nacelle, PRGB/OEI, 67cm Rotor & Ogive Spinner (1:17.03)"
    )

    # Exact LDraw Technic liftarm & frame rotations (verified from W1!)
    R_BEAM_X_HY = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # length X, holes Y!
    R_TT_IN     = orient_axes((0.0, 0.0,  1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # 60T turntable facing -X inboard!
    R_FRAME_X   = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))    # 64179 vertical in YZ plane (normal X)!
    R_4274_UP   = pin4274_orient((0.0, 1.0, 0.0))

    # =========================================================================
    # 1. TAPERED COUNTER-SHADED LBG EXHAUST TAILCONE & IR NOZZLE (Y = -118..+10)
    # =========================================================================
    _fill_rect(model, -30.0, 30.0, -200.0, -40.0, y_plate(23), COL_LOWER, False, "m3_exhaust", z_strips=False)
    _fill_rect(model, -30.0, 30.0, -200.0, -40.0, y_plate(24), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model, -30.0, 30.0, -200.0, -40.0, y_plate(25), COL_LOWER, True,  "m3_exhaust", z_strips=False)
    _fill_rect(model, -30.0, 30.0,  -40.0, -20.0, y_plate(24), COL_DARK,  False, "m3_exhaust", z_strips=False)
    _fill_rect(model, -30.0, 30.0,  -40.0, -20.0, y_plate(25), COL_DARK,  True,  "m3_exhaust", z_strips=False)

    _fill_rect(model, -30.0, 30.0, -180.0, -20.0, y_plate(28), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model, -30.0, 30.0, -180.0, -20.0, y_plate(29), COL_LOWER, False, "m3_exhaust", z_strips=False)
    for sx in (-1, 1):
        zh_in = N_NX if sx == 1 else N_PX
        for zc in (-180.0, -140.0, -100.0, -60.0, -20.0):
            _ps(model, "32803", COL_LOWER, 60.0 * sx, y_plate(28), zc, N_UP, zh_in, "m3_exhaust")  # spans ±30..±70!
    for xc in (-20.0, 0.0, 20.0):
        _ps(model, "24201", COL_LOWER, xc, y_plate(28), -210.0, N_UP, N_PZ, "m3_exhaust")  # Z=-220..-180!
        _ps(model, "24201", COL_LOWER, xc, y_plate(28),   10.0, N_UP, N_NZ, "m3_exhaust")  # Z=-20..+20!

    # Lower Sump Bridge (p=30..35, full ±70, Z=-220..+20 cross-lapped locking all 32803!)
    _fill_rect(model, -70.0, -30.0, -220.0, 20.0, y_plate(30), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model, -30.0,  30.0, -220.0, 20.0, y_plate(30), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model,  30.0,  70.0, -220.0, 20.0, y_plate(30), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model, -70.0,  70.0, -220.0, 20.0, y_plate(31), COL_LOWER, True,  "m3_exhaust", z_strips=False)
    _fill_rect(model, -70.0,  70.0, -220.0, 20.0, y_plate(34), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model, -70.0, -30.0, -220.0, 20.0, y_plate(35), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model, -30.0,  30.0, -220.0, 20.0, y_plate(35), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model,  30.0,  70.0, -220.0, 20.0, y_plate(35), COL_LOWER, False, "m3_exhaust", z_strips=True)

    # Main Lower Chassis Floor Deck (p=36..38 -> Y=-14..+10, cross-lapped across X=±50!)
    _fill_rect(model, -70.0,  70.0, -220.0, 20.0, y_plate(36), COL_LOWER, False, "m3_chassis", z_strips=False)
    _fill_rect(model, -70.0, -30.0, -220.0, 20.0, y_plate(37), COL_LOWER, False, "m3_chassis", z_strips=True)
    _fill_rect(model, -30.0,  30.0, -220.0, 20.0, y_plate(37), COL_LOWER, False, "m3_chassis", z_strips=True)
    _fill_rect(model,  30.0,  70.0, -220.0, 20.0, y_plate(37), COL_LOWER, False, "m3_chassis", z_strips=True)
    _fill_rect(model, -70.0,  70.0, -220.0, 20.0, y_plate(38), COL_LOWER, False, "m3_chassis", z_strips=False)

    # =========================================================================
    # 2. INTERNAL MOTORIZED DRIVETRAIN: 22169 + OEI + ICDS BEVEL + PRGB 3:1
    # =========================================================================
    model.place_ldu("22169", DBG, 0.0, Y_MOT, Z_MOT, R_MOT_UP, custom_shape="m3_drivetrain")

    # Bottom cross-bars (Y=+20) & motor bottom pins (Y=+30)
    model.place_ldu("32316", DBG, 0.0, 20.0, Z_MOT,  R_BEAM_X_HY, custom_shape="m3_drivetrain")
    model.place_ldu("32316", DBG, 0.0, 20.0, Z_REAR, R_BEAM_X_HY, custom_shape="m3_drivetrain")
    for sx in (-1, 1):
        model.place_ldu("2780", BLACK, sx * 20.0,  30.0, Z_MOT, R_PIN_Y, custom_shape="m3_drivetrain")
        model.place_ldu("2780", BLACK, sx * 20.0, 190.0, Z_MOT, R_PIN_Y, custom_shape="m3_drivetrain")

    # Motor top cross-bars (Y=+200) & PRGB lower central bearing beam (Y=+220)
    model.place_ldu("32316", DBG,   0.0, 200.0, Z_MOT,  R_BEAM_X_HY, custom_shape="m3_drivetrain")
    model.place_ldu("32316", DBG,   0.0, 200.0, Z_REAR, R_BEAM_X_HY, custom_shape="m3_drivetrain")
    model.place_ldu("32524", DBG,   0.0, 220.0, Z_LAY,  R_BEAM_Z_HY, custom_shape="m3_drivetrain")
    model.place_ldu("2780",  BLACK, 0.0, 210.0, Z_REAR, R_PIN_Y,     custom_shape="m3_drivetrain")

    # PRGB upper central bearing beam (Y=+300) & cross-bars (Y=+320)
    model.place_ldu("32524", DBG,   0.0, 300.0, Z_LAY, R_BEAM_Z_HY, custom_shape="m3_drivetrain")
    for z_b in (Z_MOT, Z_REAR):
        model.place_ldu("32316", LBG,   0.0, 320.0, z_b, R_BEAM_X_HY, custom_shape="m3_drivetrain")
        model.place_ldu("2780",  BLACK, 0.0, 310.0, z_b, R_PIN_Y,     custom_shape="m3_drivetrain")

    # Roof central bearing beam (Y=+360) & cross-bars (Y=+340) + 4x 4274 stud-pins (origin Y=+370 -> stud @ +370, pin @ +360!)
    model.place_ldu("32524", DBG,   0.0, 360.0, Z_LAY, R_BEAM_Z_HY, custom_shape="m3_drivetrain")
    for z_b in (Z_MOT, Z_REAR):
        model.place_ldu("32316", LBG,   0.0, 340.0, z_b, R_BEAM_X_HY, custom_shape="m3_drivetrain")
        model.place_ldu("2780",  BLACK, 0.0, 350.0, z_b, R_PIN_Y,     custom_shape="m3_drivetrain")
    for z_4274 in (-130.0, -110.0, -90.0, -70.0):
        model.place_ldu("4274", LBG, 0.0, 370.0, z_4274, R_4274_UP, custom_shape="m3_drivetrain")

    # 4 Corner Vertical Tie-Rods @ (X=±40, Z=-150 & Z=-30), spanning Y=+20..+340 (6538b at Y=+100, below all gears!)
    for sx in (-1, 1):
        for z_tr in (Z_MOT, Z_REAR):
            model.place_ldu("3705",  BLACK, sx * 40.0,  60.0, z_tr, R_PIN_Y,  custom_shape="m3_drivetrain")  # 4L:  +20..+100
            model.place_ldu("6538b", BLACK, sx * 40.0, 100.0, z_tr, R_GEAR_Y, custom_shape="m3_drivetrain")  # joiner +80..+120
            model.place_ldu("3708",  BLACK, sx * 40.0, 220.0, z_tr, R_PIN_Y,  custom_shape="m3_drivetrain")  # 12L: +100..+340

    # C) Automatic One-Way Overrunning OEI Freewheel Clutch @ Y = +240 (40-40-60 exact triangle!)
    model.place_ldu("3705",  BLACK, 0.0, 220.0, Z_MOT, R_PIN_Y,  custom_shape="m3_drivetrain")  # 4L: +180..+260
    model.place_ldu("94925", BLACK, 0.0, 240.0, Z_MOT, R_GEAR_Y, custom_shape="m3_drivetrain")
    owc_theta_rad = math.acos(30.0 / 40.0)
    owc_theta_deg = math.degrees(owc_theta_rad)
    x_idl = 40.0 * math.sin(owc_theta_rad)
    z_idl = Z_MOT + 30.0
    model.place_ldu("32523", ORANGE, 0.5 * x_idl, 260.0, 0.5 * (Z_MOT + z_idl), rot_y(owc_theta_deg), custom_shape="m3_drivetrain")
    model.place_ldu("6558",  BLUE,   x_idl,       240.0, z_idl, R_PIN_Y,  custom_shape="m3_drivetrain")
    model.place_ldu("6542b", DBG,    x_idl,       240.0, z_idl, R_GEAR_Y, custom_shape="m3_drivetrain")

    # D) TAGB Layshaft @ (0, Z_LAY=-90) + ICDS Bevel Pair @ Y_TILT=+160 + PRGB 8T Pinion @ Y=+280
    model.place_ldu("3706",  BLACK,  0.0, 240.0, Z_LAY, R_PIN_Y,  custom_shape="m3_drivetrain")  # 6L: +180..+300!
    model.place_ldu("94925", LBG,    0.0, 240.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")  # 16T OEI driven
    model.place_ldu("10928", DBG,    0.0, 280.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")  # 8T PRGB pinion!
    model.place_ldu("32270", YELLOW,   0.0, 180.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")  # 12T vertical bevel
    model.place_ldu("32270", YELLOW, -20.0, 160.0, Z_LAY, R_GEAR_X, custom_shape="m3_drivetrain")  # 12T horizontal ICDS bevel!
    model.place_ldu("3706",  BLACK,  -70.0, 160.0, Z_LAY, R_PIN_X,  custom_shape="m3_drivetrain")  # 6L ICDS shaft (-130..-10)!

    # E) Inboard 60T Tilt Turntable (18938) @ (X=-80, Y_TILT=+160, Z_LAY=-90) + 64179 Collar @ X=-60!
    #    6x pure-shear 2780 pins along Z lock 18938 <-> 64179; twin 32523 cantilevers + 32524 tie-beam lock 64179 <-> X=-40 tie-rods!
    model.place_ldu("18938", BLACK, -80.0, Y_TILT, Z_LAY, R_TT_IN,   custom_shape="m3_drivetrain")
    model.place_ldu("64179", BLACK, -60.0, Y_TILT, Z_LAY, R_FRAME_X, custom_shape="m3_drivetrain")
    for dy_p in (-20.0, 0.0, 20.0):
        for dz_p in (-50.0, 50.0):
            model.place_ldu("2780", BLACK, -60.0, Y_TILT + dy_p, Z_LAY + dz_p, R_PIN_Z, custom_shape="m3_drivetrain")
    model.place_ldu("32524", DBG, -40.0, 240.0, Z_LAY, R_BEAM_Z_HY, custom_shape="m3_drivetrain")
    for dz_c in (-40.0, 40.0):
        model.place_ldu("32523", DBG,   -40.0, 220.0, Z_LAY + dz_c, R_BEAM_X_HY, custom_shape="m3_drivetrain")
        model.place_ldu("2780",  BLACK, -60.0, 210.0, Z_LAY + dz_c, R_PIN_Y,     custom_shape="m3_drivetrain")
        model.place_ldu("2780",  BLACK, -40.0, 230.0, Z_LAY + dz_c, R_PIN_Y,     custom_shape="m3_drivetrain")

    # =========================================================================
    # 3. MAIN ROTOR MAST, SWASHPLATE, 120-DEG YOKE, 67.2 CM BLADES & OGIVE SPINNER
    # =========================================================================
    model.place_ldu("3706",  BLACK, 0.0, 280.0, Z_MAST, R_PIN_Y,  custom_shape="m3_rotor")  # 6L:  +220..+340
    model.place_ldu("6538b", BLACK, 0.0, 330.0, Z_MAST, R_GEAR_Y, custom_shape="m3_rotor")  # joiner +310..+350
    model.place_ldu("3708",  BLACK, 0.0, 460.0, Z_MAST, R_PIN_Y,  custom_shape="m3_rotor")  # 12L: +340..+580!
    model.place_ldu("3648b", LBG,   0.0, 280.0, Z_MAST, R_GEAR_Y, custom_shape="m3_rotor")  # 24T PRGB bull gear!
    model.place_ldu("99009", LBG,   0.0, 418.0, Z_MAST, R_ID,     custom_shape="m3_rotor")
    model.place_ldu("99010", BLACK, 0.0, 418.0, Z_MAST, R_ID,     custom_shape="m3_rotor")

    y_yk = Y_YOKE + 6.0
    yoke_phase = 30.0
    model.place_ldu("44374", LBG,   0.0, y_yk, Z_MAST, rot_y(yoke_phase), custom_shape="m3_rotor")
    for k_b in range(3):
        ang_deg = k_b * 120.0 + yoke_phase
        ang_rad = math.radians(ang_deg)
        ca, sa = math.cos(ang_rad), math.sin(ang_rad)
        R_RAD_BM   = orient_axes((-ca, 0.0, sa), (0.0, 1.0, 0.0), (sa, 0.0, ca))
        R_RAD_TANG = orient_axes(( sa, 0.0, ca), (0.0, 1.0, 0.0), (-ca, 0.0, sa))
        R_BL       = orient_axes((-ca, 0.0, sa), (-sa, 0.0, -ca), (0.0, 1.0, 0.0))
        model.place_ldu("32525", BLACK, 140.0 * sa, y_yk - 20.0, Z_MAST + 140.0 * ca, R_RAD_BM,   custom_shape="m3_rotor")
        model.place_ldu("43093", BLACK,  40.0 * sa, y_yk - 10.0, Z_MAST +  40.0 * ca, R_PIN_Y,    custom_shape="m3_rotor")
        model.place_ldu("32278", BLACK, 300.0 * sa, y_yk,        Z_MAST + 300.0 * ca, R_RAD_BM,   custom_shape="m3_rotor")
        model.place_ldu("2780",  BLACK, 160.0 * sa, y_yk - 10.0, Z_MAST + 160.0 * ca, R_PIN_Y,    custom_shape="m3_rotor")
        model.place_ldu("2780",  BLACK, 220.0 * sa, y_yk - 10.0, Z_MAST + 220.0 * ca, R_PIN_Y,    custom_shape="m3_rotor")
        model.place_ldu("32524", DBG,   220.0 * sa - 20.0 * ca, y_yk, Z_MAST + 220.0 * ca + 20.0 * sa, R_RAD_BM, custom_shape="m3_rotor")
        model.place_ldu("32316", DBG,   220.0 * sa + 20.0 * ca, y_yk, Z_MAST + 220.0 * ca - 20.0 * sa, R_RAD_BM, custom_shape="m3_rotor")
        model.place_ldu("32523", BLACK, 260.0 * sa, y_yk - 20.0, Z_MAST + 260.0 * ca, R_RAD_TANG, custom_shape="m3_rotor")
        for dt_c in (-20.0, 0.0, 20.0):
            model.place_ldu("2780", BLACK, 260.0 * sa + dt_c * ca, y_yk - 10.0, Z_MAST + 260.0 * ca - dt_c * sa, R_PIN_Y, custom_shape="m3_rotor")
        model.place_ldu("32523", BLACK, 460.0 * sa, y_yk - 20.0, Z_MAST + 460.0 * ca, R_RAD_BM,   custom_shape="m3_rotor")
        model.place_ldu("2780",  BLACK, 440.0 * sa, y_yk - 10.0, Z_MAST + 440.0 * ca, R_PIN_Y,    custom_shape="m3_rotor")
        model.place_ldu("2780",  BLACK, 480.0 * sa, y_yk - 10.0, Z_MAST + 480.0 * ca, R_PIN_Y,    custom_shape="m3_rotor")
        model.place_ldu("65422", BLACK, 500.0 * sa, y_yk,        Z_MAST + 500.0 * ca, R_BL,       custom_shape="m3_rotor")

    # 160-LDU Sculpted 5-Piece Parabolic Ogive Spinner (+486..+606 vs v22.ac bolG +596.9!)
    model.place_ldu("3961",   DBG,   0.0, 510.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +486..+510 (D=160 wide skirt)
    model.place_ldu("44375b", DBG,   0.0, 526.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +510..+526 (D=120 lower mid-cone)
    model.place_ldu("44375b", DBG,   0.0, 542.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +526..+542 (D=120 upper mid-cone!)
    model.place_ldu("6222",   DBG,   0.0, 566.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +542..+566 (D=80 drum w/ axle hole!)
    model.place_ldu("86500",  BLACK, 0.0, 566.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +566..+606 (D=80->0 ogive tip!)

    # =========================================================================
    # 4. METHOD D GLASS-SMOOTH EXTERIOR SHELL (X=±86, Z=-236..+28 stepping cleanly to 0 aft @ pb>=74!)
    # =========================================================================
    for pb in range(39, 84, 5):
        col_fl = COL_LOWER if pb == 39 else COL_UPPER
        z_hi = 0.0 if pb >= 74 else 20.0
        louv = -120.0 if pb in (59, 69) else None
        _build_side_snot_strip(model, 1, 86.0, -220.0, z_hi, pb, col_fl, "m3_shell_outboard", backing_layers=1, louver_z=louv)

    for pb in range(39, 84, 5):
        col_fl = COL_LOWER if pb == 39 else COL_UPPER
        z_hi = 0.0 if pb >= 74 else 20.0
        if pb in (44, 49, 54, 59, 64):
            _build_side_snot_strip(model, -1, -86.0, -220.0, -180.0, pb, col_fl, "m3_shell_inboard", backing_layers=1)
            _build_side_snot_strip(model, -1, -86.0,    0.0,   20.0, pb, col_fl, "m3_shell_inboard", backing_layers=1)
        else:
            louv = -120.0 if pb == 69 else None
            _build_side_snot_strip(model, -1, -86.0, -220.0, z_hi, pb, col_fl, "m3_shell_inboard", backing_layers=1, louver_z=louv)

    for pb in range(39, 84, 5):
        yc = y_plate(pb) + 20.0
        col_f = COL_LOWER if pb == 39 else COL_UPPER
        _ps(model, "22885", COL_CORE, -30.0, y_plate(pb), -210.0, N_UP, N_PZ, "m3_intake")
        _ps(model, "22885", COL_CORE,  30.0, y_plate(pb), -210.0, N_UP, N_PZ, "m3_intake")
        _ps(model, "3024",  COL_CORE,   0.0, y_plate(pb),       -210.0, N_UP, N_PZ, "m3_intake")
        _ps(model, "3024",  COL_CORE,   0.0, y_plate(pb) + 8.0, -210.0, N_UP, N_PZ, "m3_intake")
        _ps(model, "87087", COL_CORE,   0.0, y_plate(pb) + 16.0,-210.0, N_UP, N_PZ, "m3_intake")
        _ps(model, "3020",  col_f, -10.0, yc, -220.0, N_NZ, N_UP, "m3_intake")
        _ps(model, "3023",  col_f,  40.0, yc, -220.0, N_NZ, N_PX, "m3_intake")
        _ps(model, "26603", col_f,   0.0, yc, -228.0, N_NZ, N_UP, "m3_intake")
        _ps(model, "15068", col_f, -50.0, yc, -228.0, N_NZ, N_PX, "m3_intake")
        _ps(model, "15068", col_f,  50.0, yc, -228.0, N_NZ, N_NX, "m3_intake")

        # Aft fairing wall steps cleanly inward from Z=+10 -> Z=-10 at pb>=74 (above 3648b bull gear!)
        z_bw = -10.0 if pb >= 74 else 10.0
        z_sf =   0.0 if pb >= 74 else 20.0
        _ps(model, "22885", COL_CORE, -30.0, y_plate(pb), z_bw, N_UP, N_NZ, "m3_shell_inboard")
        _ps(model, "22885", COL_CORE,  30.0, y_plate(pb), z_bw, N_UP, N_NZ, "m3_shell_inboard")
        _ps(model, "3024",  COL_CORE,   0.0, y_plate(pb),       z_bw, N_UP, N_PZ, "m3_shell_inboard")
        _ps(model, "3024",  COL_CORE,   0.0, y_plate(pb) + 8.0, z_bw, N_UP, N_PZ, "m3_shell_inboard")
        _ps(model, "87087", COL_CORE,   0.0, y_plate(pb) + 16.0,z_bw, N_UP, N_NZ, "m3_shell_inboard")
        _ps(model, "26603", col_f,   0.0, yc, z_sf, N_PZ, N_UP, "m3_shell_inboard")
        _ps(model, "15068", col_f, -50.0, yc, z_sf, N_PZ, N_PX, "m3_shell_inboard")
        _ps(model, "15068", col_f,  50.0, yc, z_sf, N_PZ, N_NX, "m3_shell_inboard")

    # D) Top Nacelle Roof (p=84, Z=-220..0, cross-lapped across X=±50!) & Sculpted Curved Crown + Recessed EAPS Intake!
    _fill_rect(model, -70.0, -30.0, -220.0, -60.0, y_plate(84), COL_UPPER, False, "m3_chassis", z_strips=True)
    _fill_rect(model, -30.0,  30.0, -220.0, -60.0, y_plate(84), COL_UPPER, False, "m3_chassis", z_strips=True)
    _fill_rect(model,  30.0,  70.0, -220.0, -60.0, y_plate(84), COL_UPPER, False, "m3_chassis", z_strips=True)
    _fill_rect(model, -70.0, -30.0,  -40.0,   0.0, y_plate(84), COL_UPPER, False, "m3_chassis", z_strips=True)
    _fill_rect(model, -30.0,  30.0,  -40.0,   0.0, y_plate(84), COL_UPPER, False, "m3_chassis", z_strips=True)
    _fill_rect(model,  30.0,  70.0,  -40.0,   0.0, y_plate(84), COL_UPPER, False, "m3_chassis", z_strips=True)
    _fill_rect(model, -70.0, -10.0,  -60.0, -40.0, y_plate(84), COL_UPPER, False, "m3_chassis", z_strips=False)
    _fill_rect(model,  10.0,  70.0,  -60.0, -40.0, y_plate(84), COL_UPPER, False, "m3_chassis", z_strips=False)

    # Flush Round Rotor Mast Seal Ring (4032a DBG, Y=+378..+386, clears 99009 swashplate Y>=+389!)
    model.place_ldu("4032a", DBG, 0.0, 386.0, Z_MAST, R_ID, custom_shape="m3_intake")

    for zc_in in (-170.0, -150.0, -130.0, -110.0):
        _ps(model, "2412b", COL_DARK, -30.0, y_plate(85), zc_in, N_UP, N_PZ, "m3_intake")
        _ps(model, "2412b", COL_DARK,  30.0, y_plate(85), zc_in, N_UP, N_PZ, "m3_intake")
        _ps(model, "3070b", COL_DARK,   0.0, y_plate(85), zc_in, N_UP, N_PZ, "m3_intake")
    # Smooth Curved Aerodynamic Front D-Lip (exact X=-50..+50)
    _ps(model, "15068", COL_UPPER, -30.0, y_plate(85), -200.0, N_UP, N_PZ, "m3_intake")
    _ps(model, "11477", COL_UPPER,   0.0, y_plate(85), -200.0, N_UP, N_PZ, "m3_intake")
    _ps(model, "15068", COL_UPPER,  30.0, y_plate(85), -200.0, N_UP, N_PZ, "m3_intake")
    # Rounded Curved Crown Side Shoulders (15068 2x2x2/3 along X=±50..±70? No, X=±50..±70 is 1 stud wide -> 85984 + 54200!)
    # Use smooth 15068 aft cowling slopes (Z=-40..0, X=-50..-10 & +10..+50) + 11477 center aft slope for sculpted crown!
    for sx in (-1, 1):
        zh_in = N_NX if sx == 1 else N_PX
        for zc_c in (-200.0, -160.0, -120.0, -80.0, -40.0):
            _ps(model, "85984", COL_UPPER, 60.0 * sx, y_plate(85), zc_c, N_UP, zh_in, "m3_intake")
        _ps(model, "54200", COL_UPPER, 60.0 * sx, y_plate(85), -10.0, N_UP, zh_in, "m3_intake")
    # Flanking tiles around 4032a mast ring (4032a occupies X=[-20..+20], Z=[-70..-30])
    _fill_tiles(model, -50.0,  50.0, -100.0, -80.0, y_plate(85), COL_UPPER, "m3_intake")
    _fill_tiles(model, -50.0, -30.0,  -80.0, -20.0, y_plate(85), COL_UPPER, "m3_intake")
    _fill_tiles(model,  30.0,  50.0,  -80.0, -20.0, y_plate(85), COL_UPPER, "m3_intake")
    # Sculpted curved aft crown slopes (15068 + 11477 at Z=-30..0? Wait: 4032a ends at Z=-30, so Z=-20..0 is 1 stud -> 85984 + 54200!)
    for xc_r in (-30.0, 10.0):
        _ps(model, "85984", COL_UPPER, xc_r, y_plate(85), -10.0, N_UP, N_NZ, "m3_intake")
    _ps(model, "54200", COL_UPPER, 40.0, y_plate(85), -10.0, N_UP, N_NZ, "m3_intake")

    return model


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if "drivetrain" in tag:
        return "m3_drivetrain_prgb_oei"
    if "rotor" in tag:
        return "m3_rotor_head_blades"
    if "spinner" in tag:
        return "m3_ogive_spinner"
    if "exhaust" in tag:
        return "m3_exhaust_tailcone"
    if "intake" in tag:
        return "m3_eaps_intake_cowling"
    if "outboard" in tag:
        return "m3_shell_outboard"
    if "inboard" in tag:
        return "m3_shell_inboard_aft"
    return "m3_structural_chassis"


def main():
    model = build_m3_nacelle()

    submodel_defs = [
        ("m3_structural_chassis",  "Internal Monocoque Floor & Roof Decks"),
        ("m3_exhaust_tailcone",    "Counter-Shaded LBG 32803 Tapered Exhaust Tailcone & IR Nozzle"),
        ("m3_drivetrain_prgb_oei", "Control+ Large 22169 + Automatic OEI Freewheel + ICDS Bevel + PRGB 3:1 + 60T Turntable"),
        ("m3_rotor_head_blades",   "Rotor Mast, 99009/99010 Swashplate, 44374 120-deg Yoke & 3x 65422 Blades (67.2 cm)"),
        ("m3_ogive_spinner",       "160-LDU Sculpted Parabolic Ogive Spinner (3961/44375b/6222/86500)"),
        ("m3_eaps_intake_cowling", "Method D Curved Forward EAPS Chin Air Intake & Recessed Diffuser Louvers"),
        ("m3_shell_inboard_aft",   "Glass-Smooth Macro-Tile Inboard Flank (with 60T Turntable Cutout) & Curved Aft Fairing"),
        ("m3_shell_outboard",      "Removable Cutaway Glass-Smooth Macro-Tile Outboard Flank"),
    ]

    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "v22_osprey",
        "m3_nacelle",
    )
    os.makedirs(out_dir, exist_ok=True)

    finalize_study(
        study_id="m3_nacelle",
        model=model,
        out_dir=out_dir,
        prefix="v22_m3_nacelle",
        submodel_defs=submodel_defs,
        classify_fn=_classify,
        open_exclude_groups={"m3_shell_outboard"},
        meta={
            "title": "V-22 Osprey M3 v1 — Method D Smooth Hybrid Motorized Nacelle, PRGB/OEI, 67cm Rotor & Ogive Spinner",
            "scale": "1:17.03",
            "tilt_axis_y": Y_TILT,
            "tilt_axis_z": Z_LAY,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M3 v1) ===")
    ja = audit_mechanical_joints(model)
    print(f"M3 v1 Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:20])
    if ja["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:20])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M3 v1 mechanical joint audit failed!"


if __name__ == "__main__":
    main()
