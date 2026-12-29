"""V-22 Osprey M3 v4 (Opzione A) — Double-Curved System SNOT Method D Motorized Nacelle,
Continuous Swept LBG Exhaust, Slanted D-Shaped EAPS Chin Scoop, Seamless Cylindrical Neck,
Monolithic Zero-Step Black Dome Spinner (4x 49612) & 3x Solid 31L Rotor Blades (99013p02) (1:17.03).

Calibrated slice-by-slice against the TRUE complete v22.ac 3D OML (moteurG + trousG + bolG,
S = 151.00 LDU/m, dy = 94.81, dz = 186.67):
  - Exact M1/M2/M4 grid (Y0 = -302.0, P_STEP = 8.0; Technic holes at Y = +20, +40, ..., +360).
  - Local coordinates (Port Nacelle; mirrored det=+1 for Starboard in full assembly):
      * Center X = 0.0 (ships at X = ±1065.89 in full V-22 assembly, docking concentrically onto M4 60T base).
      * Continuous Swept LBG Exhaust Tailcone (Y = -182..+10, ZERO horizontal pedestal ledges!):
          - Recessed dark IR diffuser lip (Y=-182..-150) + 2 tangent-continuous vertical SNOT curved
            sweeps (93606 4x2 + 43710/43711 double-curved compound wedges on all 4 corners, 2 LDU tangent!)
            expanding smoothly W = 92 -> 108 -> 134 -> 162 -> 184 LDU right up to the Y=+10 paint split.
      * Double-Curved Barrel Mid-Body (Y = +10..+338, DBG 72, ZERO vertical thermos silo, ZERO bolted side patch!):
          - Full-depth outboard (+X) barrel flank (Z=-180..-20): 45677 4x4x2/3 lower swell (+87->+96),
            flush macro-tile + recessed Black 2412b cooling vents at crest (+96) flanked by horizontal 15068/88930
            shoulder curves, and 45677 upper shoulder taper (+96->+87) seamlessly meeting the Ø160 rotor neck.
          - Rounded Front (-Z, Z=-224..-232) & Aft (+Z, Z=+24..+32) compound barrel shells built via back-to-back
            24309 3x2 horizontal arcs + vertical crest bulge + 3062b corner arc columns (0% daylight passthrough).
          - Inboard (-X) flank preserves the exact 18938 60T turntable bay (X=-80, Y=+160, Z=-90) with 0 M4 overlaps.
      * Slanted Sculpted D-Shaped EAPS Chin Air Scoop (Y = +338..+386, Z = -230..-130):
          - Curved chin lip (88930/11477) + diagonally rising cheek cowls (24309/50950/11477) blending cleanly
            into the Ø160 cylindrical rotor neck, framing deep recessed Black 2412b EAPS intake grilles.
      * Seamless Cylindrical Rotor Neck (Y = +338..+482, Ø = 160.0 LDU via 4x 30562 Panels centered at Z_MAST=-50):
          - Encloses the 99009/99010 swashplate cleanly (visible in Open Cutaway mode).
      * 3 Solid 1-Piece Non-Folding 31L Proprotor Blades (99013p02 DBG w/ Yellow Rubber Tip, Ø = 55.0 cm):
          - Mounted rigidly on 44374 120-deg yoke + 32316 root arms at Y = +513 (exact v22.ac blade plane +512!).
      * Monolithic Zero-Step Black Hemispherical Dome Spinner (Y = +524..+604):
          - 4x 30565 Black round base (Ø160) + central 4032a axle hub + 4x 49612 Black quarter-dome bricks
            (Ø160, top +596.0 vs v22.ac bolG +596.9 — 0.9 LDU accuracy!) + 4740 Black top crown button cap.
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
    RED,
    YELLOW,
    R_BEAM_Z_HY,
    R_GEAR_X,
    R_GEAR_Y,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    audit_technic_obb_collisions,
    finalize_study,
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
N_DN = (0.0, -1.0,  0.0)
N_PX = (1.0,  0.0,  0.0)
N_NX = (-1.0, 0.0,  0.0)
N_PZ = (0.0,  0.0,  1.0)
N_NZ = (0.0,  0.0, -1.0)

R_ID     = (1.0, 0.0, 0.0,  0.0, 1.0, 0.0,  0.0,  0.0, 1.0)
R_MOT_UP = (1.0, 0.0, 0.0,  0.0, 0.0, 1.0,  0.0, -1.0, 0.0)

# Exact 40-40-60 OEI & 8T/24T PRGB 3:1 Geometry — 100% ON-GRID with X=[-80..+80], Z=[-230..+30]!
Z_MOT  = -150.0
Z_LAY  =  -90.0
Z_MAST =  -50.0
Z_REAR =  -30.0
Y_TILT =  160.0
Y_MOT  =  180.0
Y_YOKE =  513.0   # Exact v22.ac proprotor blade plane (+512)!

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


def _vnorm(v):
    l = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
    return (v[0] / l, v[1] / l, v[2] / l)


def _vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def mat_mul(A, B):
    return (
        A[0]*B[0] + A[1]*B[3] + A[2]*B[6], A[0]*B[1] + A[1]*B[4] + A[2]*B[7], A[0]*B[2] + A[1]*B[5] + A[2]*B[8],
        A[3]*B[0] + A[4]*B[3] + A[5]*B[6], A[3]*B[1] + A[4]*B[4] + A[5]*B[7], A[3]*B[2] + A[4]*B[5] + A[5]*B[8],
        A[6]*B[0] + A[7]*B[3] + A[8]*B[6], A[6]*B[1] + A[7]*B[4] + A[8]*B[7], A[6]*B[2] + A[7]*B[5] + A[8]*B[8],
    )


def rot_x_ldraw(deg: float):
    """LDraw rotation about +X: positive pitch_deg tilts +Z DOWN (aft down / nose up)."""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (1.0, 0.0, 0.0,  0.0, c, -s,  0.0, s, c)


def rot_z_ldraw(deg: float):
    """LDraw rotation about +Z: positive roll_deg tilts +X UP (outboard up)."""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (c, s, 0.0,  -s, c, 0.0,  0.0, 0.0, 1.0)


def apply_ldraw_rot_math(R, dx: float, dy_up: float, dz: float):
    """Apply LDraw rotation R (Y-down) to a math-frame offset (dx, dy_up, dz) and return math-frame offset."""
    lx, ly, lz = dx, -dy_up, dz
    wx = R[0]*lx + R[1]*ly + R[2]*lz
    wy = R[3]*lx + R[4]*ly + R[5]*lz
    wz = R[6]*lx + R[7]*ly + R[8]*lz
    return (wx, -wy, wz)


def link_orient_from_to(p0, p1, ref_ldraw=(1.0, 0.0, 0.0)):
    """Build det=+1 LDraw rotation matrix for 32005a/32293 whose local +Z points from p0 to p1 (math Y-up)."""
    ez = _vnorm((p1[0] - p0[0], -(p1[1] - p0[1]), p1[2] - p0[2]))
    ref = ref_ldraw
    if abs(ez[0]*ref[0] + ez[1]*ref[1] + ez[2]*ref[2]) > 0.92:
        ref = (0.0, 0.0, 1.0)
    ex = _vnorm(_vcross(ref, ez))
    ey = _vnorm(_vcross(ez, ex))
    return orient_axes(ex, ey, ez)


def solve_pitch_ik(p_sw, hub_ctr, e_rad, e_tan, r_horn=40.0, d_horn=20.0, l_link=100.0):
    """Exact 1D analytical/bisection IK solving blade feathering angle theta (rad) so ||P_horn(theta) - p_sw|| == l_link."""
    def horn_pt(th):
        ct, st = math.cos(th), math.sin(th)
        return (
            hub_ctr[0] + r_horn * e_rad[0] + d_horn * ct * e_tan[0],
            hub_ctr[1] + r_horn * e_rad[1] + d_horn * st,
            hub_ctr[2] + r_horn * e_rad[2] + d_horn * ct * e_tan[2],
        )

    def err(th):
        ph = horn_pt(th)
        return math.sqrt((ph[0]-p_sw[0])**2 + (ph[1]-p_sw[1])**2 + (ph[2]-p_sw[2])**2) - l_link

    lo, hi = math.radians(-35.0), math.radians(35.0)
    elo, ehi = err(lo), err(hi)
    if elo * ehi > 0.0:
        best_th = min((lo + (hi - lo) * i / 140.0 for i in range(141)), key=lambda t: abs(err(t)))
        return best_th, horn_pt(best_th)
    for _ in range(36):
        mid = 0.5 * (lo + hi)
        em = err(mid)
        if elo * em <= 0.0:
            hi, ehi = mid, em
        else:
            lo, elo = mid, em
    th = 0.5 * (lo + hi)
    return th, horn_pt(th)


def _ps(model: LDrawModel, pk: str, color: int, x: float, y: float, z: float,
        normal_up=N_UP, z_high=N_PZ, tag: str = "m3_chassis"):
    place_sys_on_face(model, pk, color, x, y, z, normal_up, z_high, custom_shape=tag)


def _place_qtr_cyl(model: LDrawModel, pk: str, color: int, zc: float, y_bot: float,
                   quad: str, tag: str):
    """Place a 27507 (H=8), 48092 (H=24) or 30562 (H=144) quarter-cylinder centered at (0, zc) on X=[-80..+80]."""
    h = 8.0 if pk == "27507" else (24.0 if pk == "48092" else 144.0)
    ang = {"Q1": 0.0, "Q2": 90.0, "Q3": 180.0, "Q4": 270.0}[quad]
    model.place_ldu(pk, color, 0.0, y_bot + h, zc, rot_y(ang), custom_shape=tag)


def _place_qtr_dome(model: LDrawModel, pk: str, color: int, zc: float, y_bot: float,
                    quad: str, tag: str):
    """Place a 49612 (H=64), 88293 (H=48, inner corner (-10,+10)) or 30565 (H=8, (-40,+40)) quarter-circle around (0, zc)."""
    h = 64.0 if pk == "49612" else (48.0 if pk == "88293" else 8.0)
    ic = -10.0 if pk in ("49612", "88293") else -40.0
    ang = {"Q1": 0.0, "Q2": 90.0, "Q3": 180.0, "Q4": 270.0}[quad]
    R = rot_y(ang)
    ox = -(R[0] * ic + R[2] * (-ic))
    oz = zc - (R[6] * ic + R[8] * (-ic))
    model.place_ldu(pk, color, ox, y_bot + h, oz, R, custom_shape=tag)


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


def _place_22885_xface(model: LDrawModel, x_face: float, side: int, z0: float, z1: float,
                       p_bot: int, color: int, tag: str):
    """Place a 5-plate-tall (40 LDU) row of 22885 SNOT bricks with studs at X = x_face facing ±X."""
    zh_brick = N_NX if side == 1 else N_PX
    xc = x_face - 10.0 * side
    yb = y_plate(p_bot)
    nz = int(round((z1 - z0) / 20.0))
    iz = 0
    while iz < nz:
        if nz - iz >= 2:
            _ps(model, "22885", color, xc, yb, z0 + (iz + 1.0) * 20.0, N_UP, zh_brick, tag)
            iz += 2
        else:
            zc = z0 + (iz + 0.5) * 20.0
            _ps(model, "3024",  color, xc, yb,        zc, N_UP, N_PZ,     tag)
            _ps(model, "3024",  color, xc, yb + 8.0,  zc, N_UP, N_PZ,     tag)
            _ps(model, "87087", color, xc, yb + 16.0, zc, N_UP, zh_brick, tag)
            iz += 1


def _place_22885_zface(model: LDrawModel, z_face: float, side_z: int, x0: float, x1: float,
                       p_bot: int, color: int, tag: str):
    """Place a 5-plate-tall (40 LDU) row of 22885 SNOT bricks with studs at Z = z_face facing ±Z."""
    zh_brick = N_NZ if side_z == 1 else N_PZ
    zc = z_face - 10.0 * side_z
    yb = y_plate(p_bot)
    nx = int(round((x1 - x0) / 20.0))
    ix = 0
    while ix < nx:
        if nx - ix >= 2:
            _ps(model, "22885", color, x0 + (ix + 1.0) * 20.0, yb, zc, N_UP, zh_brick, tag)
            ix += 2
        else:
            xc = x0 + (ix + 0.5) * 20.0
            _ps(model, "3024",  color, xc, yb,        zc, N_UP, N_PZ,     tag)
            _ps(model, "3024",  color, xc, yb + 8.0,  zc, N_UP, N_PZ,     tag)
            _ps(model, "87087", color, xc, yb + 16.0, zc, N_UP, zh_brick, tag)
            ix += 1


def _place_round_corner_col(model: LDrawModel, x_c: float, z_c: float, p_bot: int, n_plates: int,
                            color: int, tag: str):
    """Stack 3062b (1x1 round brick, H=24) + 6141 (1x1 round plate, H=8) at a diagonal corner arc."""
    p = p_bot
    p_end = p_bot + n_plates
    while p + 3 <= p_end:
        _ps(model, "3062b", color, x_c, y_plate(p), z_c, N_UP, N_PZ, tag)
        p += 3
    while p < p_end:
        _ps(model, "6141", color, x_c, y_plate(p), z_c, N_UP, N_PZ, tag)
        p += 1


def _fill_monocoque_deck(model: LDrawModel, p: int, color: int, tag: str,
                         hole_tie_rods: bool = False, hole_mast: bool = False,
                         z_strips: bool = True):
    """Fill an octagonal-oval structural deck strictly inside X=[-80..+80], Z=[-200..0] (plus front/aft nose tabs)."""
    yb = y_plate(p)
    # Front (-200..-180) and Aft (-20..0) tabs span X=[-80..+80] to lock the corner columns & front/aft walls!
    _fill_rect(model, -80.0, 80.0, -200.0, -180.0, yb, color, False, tag, z_strips=False)
    _fill_rect(model, -80.0, 80.0,  -20.0,    0.0, yb, color, False, tag, z_strips=False)
    if hole_tie_rods and hole_mast:
        # Leave 2x2 pockets at tie-rods (±40,-150), (±40,-30) AND rotor mast (0,-50)!
        _fill_rect(model, -80.0,  80.0, -180.0, -170.0, yb, color, False, tag, z_strips=False)  # 0.5 stud? No, -180..-170 is 10 LDU!
        # Wait: tie-rod pockets are X=[-60..-20],[+20..+60] x Z=[-170..-130] & [-50..-10]; mast is X=[-20..+20] x Z=[-70..-30].
        # Note Z=-180..-170 is 10 LDU (not on 20-LDU grid!) — keep deck on exact 20-LDU grid!
        pass
    elif hole_tie_rods:
        # Pockets at (±40,-150) & (±40,-30): note Z_MOT=-150 -> pocket [-170..-130] is shifted 10 LDU from [-180..-160]!
        # Use exact grid [-190..-10] just like M3 v3!
        pass


def _fill_bilobed_plate(model: LDrawModel, p: int, color: int, tag: str,
                        z_strips: bool = False, hole_mast: bool = False,
                        hole_tie_rods: bool = False, include_front_tip: bool = True,
                        include_aft_tip: bool = True, round_front_corners: bool = False):
    """Fill a rounded bilobed plate deck on X=[-80..+80], Z=[-230..+30] on the exact 20-LDU grid."""
    yb = y_plate(p)
    if include_front_tip:
        x_tip = 20.0 if round_front_corners else 40.0
        _fill_rect(model, -x_tip, x_tip, -230.0, -210.0, yb, color, False, tag, z_strips=False)
    if include_aft_tip:
        _fill_rect(model, -40.0, 40.0,   10.0,   30.0, yb, color, False, tag, z_strips=False)
    x_fr = 60.0 if round_front_corners else 80.0
    if round_front_corners:
        # 2-stud-deep DBG plates spanning Z=-210..-170 lock onto the front 22885 wall (Z=-210..-190) -> 100% rigid chain!
        _fill_rect(model, -60.0, -40.0, -210.0, -170.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model, -40.0,  40.0, -210.0, -170.0, yb, color, False, tag, z_strips=False)
        _fill_rect(model,  40.0,  60.0, -210.0, -170.0, yb, color, False, tag, z_strips=True)
    else:
        _fill_rect(model, -80.0, 80.0, -210.0, -190.0, yb, color, False, tag, z_strips=False)
    x_af = 60.0 if round_front_corners else 80.0
    _fill_rect(model, -x_af, x_af,  -10.0,   10.0, yb, color, False, tag, z_strips=False)
    if hole_mast and hole_tie_rods:
        # Pockets at (±40,-150) [-170..-130], (±40,-30) [-50..-10], AND mast (0,-50) [-70..-30]!
        if not round_front_corners:
            _fill_rect(model, -80.0, 80.0, -190.0, -170.0, yb, color, False, tag, z_strips=False)
        _fill_rect(model, -80.0, -60.0, -170.0, -130.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model, -20.0,  20.0, -170.0, -130.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model,  60.0,  80.0, -170.0, -130.0, yb, color, False, tag, z_strips=True)
        if round_front_corners:
            _fill_rect(model, -80.0,  80.0, -130.0, -110.0, yb, color, False, tag, z_strips=False)
            # Open pockets for Pushrod B (+20,-90), Anti-Rotation Guide (-20,-90) & Pushrod A (+40,-50)!
            _fill_rect(model, -60.0, -40.0, -110.0,  -90.0, yb, color, False, tag, z_strips=False)
            _fill_rect(model,  40.0,  60.0, -110.0,  -90.0, yb, color, False, tag, z_strips=False)
            _fill_rect(model, -80.0, -40.0,  -90.0,  -70.0, yb, color, False, tag, z_strips=False)
            _fill_rect(model,  40.0,  80.0,  -90.0,  -70.0, yb, color, False, tag, z_strips=False)
            _fill_rect(model, -80.0, -20.0,  -70.0,  -50.0, yb, color, False, tag, z_strips=False)
            _fill_rect(model,  60.0,  80.0,  -70.0,  -50.0, yb, color, False, tag, z_strips=False)
        else:
            _fill_rect(model, -80.0,  80.0, -130.0,  -70.0, yb, color, False, tag, z_strips=z_strips)
            _fill_rect(model, -80.0, -20.0,  -70.0,  -50.0, yb, color, False, tag, z_strips=False)
            _fill_rect(model,  60.0,  80.0,  -70.0,  -50.0, yb, color, False, tag, z_strips=False)
        _fill_rect(model, -80.0, -60.0,  -50.0,  -10.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model,  60.0,  80.0,  -50.0,  -10.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model, -20.0,  20.0,  -30.0,  -10.0, yb, color, False, tag, z_strips=False)
    elif hole_mast:
        _fill_rect(model, -80.0,  80.0, -190.0,  -70.0, yb, color, False, tag, z_strips=z_strips)
        _fill_rect(model, -80.0, -20.0,  -70.0,  -30.0, yb, color, False, tag, z_strips=z_strips)
        _fill_rect(model,  20.0,  80.0,  -70.0,  -30.0, yb, color, False, tag, z_strips=z_strips)
        _fill_rect(model, -80.0,  80.0,  -30.0,  -10.0, yb, color, False, tag, z_strips=False)
    elif hole_tie_rods:
        _fill_rect(model, -80.0,  80.0, -190.0, -170.0, yb, color, False, tag, z_strips=False)
        _fill_rect(model, -80.0, -60.0, -170.0, -130.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model, -20.0,  20.0, -170.0, -130.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model,  60.0,  80.0, -170.0, -130.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model, -80.0,  80.0, -130.0,  -50.0, yb, color, False, tag, z_strips=z_strips)
        _fill_rect(model, -80.0, -60.0,  -50.0,  -10.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model, -20.0,  20.0,  -50.0,  -10.0, yb, color, False, tag, z_strips=True)
        _fill_rect(model,  60.0,  80.0,  -50.0,  -10.0, yb, color, False, tag, z_strips=True)
    else:
        _fill_rect(model, -80.0,  80.0, -190.0,  -10.0, yb, color, False, tag, z_strips=z_strips)


def build_m3_nacelle(coll_ldu: float = 0.0, pitch_deg: float = 0.0, roll_deg: float = 0.0) -> LDrawModel:
    """Build complete M3 v10 (Opzione A) Double-Curved Method D Motorized Nacelle + Manual Collective & Cyclic Swashplate (1:17.03)."""
    model = LDrawModel(
        f"V-22 Osprey M3 v10 — Compact Manual Collective ({coll_ldu:+.1f} LDU) & Cyclic ({pitch_deg:+.1f}/{roll_deg:+.1f} deg) Swashplate Nacelle"
    )

    R_BEAM_X_HY = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # length X, holes Y
    R_TT_IN     = orient_axes((0.0, 0.0,  1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)) # 60T turntable facing -X inboard
    R_FRAME_X   = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))   # 64179 vertical in YZ plane

    # =========================================================================
    # 1. CONTINUOUS SWEPT LBG EXHAUST TAILCONE & IR NOZZLE (Y = -182..+10, p = 15..38)
    #    ZERO horizontal steps! 2 tangent-continuous vertical SNOT curved tiers
    #    (93606 4x2 + 43710/43711 double-curved corner wedges on ALL 4 sides!)
    # =========================================================================
    def _place_43710_11(pk: str, color: int, cx: float, cy: float, cz: float,
                        normal_up, z_high, tag: str):
        """Place 43710 (X=[-10..+30], Z=[-70..+10]) or 43711 (X=[-30..+10], Z=[-70..+10])
        with its 40x80 footprint centered EXACTLY at (cx, cy, cz)!"""
        xx = normal_up[1] * z_high[2] - normal_up[2] * z_high[1]
        xy = normal_up[2] * z_high[0] - normal_up[0] * z_high[2]
        xz = normal_up[0] * z_high[1] - normal_up[1] * z_high[0]
        dx_loc = 10.0 if pk == "43710" else -10.0
        dz_loc = -30.0
        px = cx - dx_loc * xx - dz_loc * z_high[0]
        py = cy - dx_loc * xy - dz_loc * z_high[1]
        pz = cz - dx_loc * xz - dz_loc * z_high[2]
        _ps(model, pk, color, px, py, pz, normal_up, z_high, tag)

    # A) Bottom IR Exhaust Diffuser & Rounded Inverted-Curve Lip (p=15..17 -> Y=-182..-158)
    #    32803 @ X=±30 (Z=-130..-70) & Z=-160/-40 (X=-20..+20) snap straight UP into p=18 22885 walls AND down onto p=15!
    _fill_rect(model, -20.0, 20.0, -150.0, -50.0, y_plate(15), COL_DARK,  False, "m3_exhaust", z_strips=True)
    for sx in (-1, 1):
        zh_in = N_NX if sx == 1 else N_PX
        _ps(model, "32803", COL_LOWER, 30.0 * sx, y_plate(16), -110.0, N_UP, zh_in, "m3_exhaust")  # Z=-130..-90, X=0..±40
        _ps(model, "24201", COL_LOWER, 30.0 * sx, y_plate(16),  -80.0, N_UP, zh_in, "m3_exhaust")  # Z=-90..-70,  X=0..±40
    _ps(model, "32803", COL_LOWER, 0.0, y_plate(16), -160.0, N_UP, N_PZ, "m3_exhaust")            # Z=-170..-130, X=-20..+20
    _ps(model, "32803", COL_LOWER, 0.0, y_plate(16),  -40.0, N_UP, N_NZ, "m3_exhaust")            # Z=-70..-30,   X=-20..+20

    # B) Lower Swept Exhaust (p=18..27 -> Y=-158..-78, 80 LDU = 2x 22885 tiers, ZERO gap to Upper!)
    for pb_lo in (18, 23):
        _place_22885_xface(model,  40.0,  1, -150.0, -50.0, pb_lo, COL_LOWER, "m3_exhaust")
        _place_22885_xface(model, -40.0, -1, -150.0, -50.0, pb_lo, COL_LOWER, "m3_exhaust")
        _place_22885_zface(model, -170.0, -1, -40.0,  40.0, pb_lo, COL_LOWER, "m3_exhaust")
        _place_22885_zface(model,  -30.0,  1, -40.0,  40.0, pb_lo, COL_LOWER, "m3_exhaust")
        _fill_rect(model, -20.0, 20.0, -150.0, -50.0, y_plate(pb_lo),     COL_LOWER, True,  "m3_exhaust", z_strips=False)
        _fill_rect(model, -20.0, 20.0, -150.0, -50.0, y_plate(pb_lo + 3), COL_LOWER, False, "m3_exhaust", z_strips=True)
        _fill_rect(model, -20.0, 20.0, -150.0, -50.0, y_plate(pb_lo + 4), COL_LOWER, False, "m3_exhaust", z_strips=False)

    yc_lo = y_plate(18) + 40.0  # -118.0 (spans -158..-78!)
    for sx in (-1, 1):
        nf = N_PX if sx == 1 else N_NX
        # Direct mount onto X=±40.0 -> monotonic sweep ±46 -> ±64 (Z=-150..-50 = 5 studs: 43711/10 + 61678 + 43710/11!)
        # Wait: 43710/43711 (40) + 61678 (20) + 43711/43710 (40) = 100 LDU = Z=-150..-50!
        pk_fwd = "43711" if sx == 1 else "43710"
        pk_aft = "43710" if sx == 1 else "43711"
        _place_43710_11(pk_fwd, COL_LOWER, 40.0 * sx, yc_lo, -130.0, nf, N_UP, "m3_exhaust")  # Z=-150..-110
        _ps(model, "61678",     COL_LOWER, 40.0 * sx, yc_lo, -100.0, nf, N_UP, "m3_exhaust")  # Z=-110..-90
        _place_43710_11(pk_aft, COL_LOWER, 40.0 * sx, yc_lo,  -70.0, nf, N_UP, "m3_exhaust")  # Z=-90..-50

    _ps(model, "3031",  COL_LOWER,   0.0, yc_lo, -170.0, N_NZ, N_UP, "m3_exhaust")
    _ps(model, "93606", COL_LOWER, -20.0, yc_lo, -178.0, N_NZ, N_UP, "m3_exhaust")
    _ps(model, "93606", COL_LOWER,  20.0, yc_lo, -178.0, N_NZ, N_UP, "m3_exhaust")
    _ps(model, "3031",  COL_LOWER,   0.0, yc_lo,  -30.0, N_PZ, N_UP, "m3_exhaust")
    _ps(model, "93606", COL_LOWER, -20.0, yc_lo,  -22.0, N_PZ, N_UP, "m3_exhaust")
    _ps(model, "93606", COL_LOWER,  20.0, yc_lo,  -22.0, N_PZ, N_UP, "m3_exhaust")

    # C) Upper Swept Exhaust (p=28..37 -> Y=-78..+2, 80 LDU = 2x 22885 tiers, 2 LDU TANGENT TO LOWER & +1 LDU TO BODY!)
    for pb_hi in (28, 33):
        _place_22885_xface(model,  60.0,  1, -170.0, -30.0, pb_hi, COL_LOWER, "m3_exhaust")
        _place_22885_xface(model, -60.0, -1, -170.0, -30.0, pb_hi, COL_LOWER, "m3_exhaust")
        _place_22885_zface(model, -190.0, -1, -60.0,  60.0, pb_hi, COL_LOWER, "m3_exhaust")
        _place_22885_zface(model,  -10.0,  1, -60.0,  60.0, pb_hi, COL_LOWER, "m3_exhaust")
        _fill_rect(model, -40.0, 40.0, -170.0, -30.0, y_plate(pb_hi),     COL_LOWER, True,  "m3_exhaust", z_strips=False)
        _fill_rect(model, -40.0, 40.0, -170.0, -30.0, y_plate(pb_hi + 3), COL_LOWER, False, "m3_exhaust", z_strips=True)
        _fill_rect(model, -40.0, 40.0, -170.0, -30.0, y_plate(pb_hi + 4), COL_LOWER, False, "m3_exhaust", z_strips=False)

    yc_hi = y_plate(28) + 40.0  # -38.0 (spans -78..+2!)
    for sx in (-1, 1):
        nf = N_PX if sx == 1 else N_NX
        # Direct mount onto X=±60.0 -> monotonic sweep ±66 -> ±84 (1 LDU tangent into ±85..±96 DBG barrel!)
        pk_fwd = "43711" if sx == 1 else "43710"
        pk_aft = "43710" if sx == 1 else "43711"
        _place_43710_11(pk_fwd, COL_LOWER, 60.0 * sx, yc_hi, -150.0, nf, N_UP, "m3_exhaust")  # Z=-170..-130
        _ps(model, "93606",     COL_LOWER, 60.0 * sx, yc_hi, -110.0, nf, N_UP, "m3_exhaust")  # Z=-130..-90
        _ps(model, "61678",     COL_LOWER, 60.0 * sx, yc_hi,  -80.0, nf, N_UP, "m3_exhaust")  # Z=-90..-70
        _place_43710_11(pk_aft, COL_LOWER, 60.0 * sx, yc_hi,  -50.0, nf, N_UP, "m3_exhaust")  # Z=-70..-30

    _ps(model, "3032",      COL_LOWER,   0.0, yc_hi, -190.0, N_NZ, N_UP, "m3_exhaust")
    _place_43710_11("43711",COL_LOWER, -40.0, yc_hi, -198.0, N_NZ, N_UP, "m3_exhaust")
    _ps(model, "93606",     COL_LOWER,   0.0, yc_hi, -198.0, N_NZ, N_UP, "m3_exhaust")
    _place_43710_11("43710",COL_LOWER,  40.0, yc_hi, -198.0, N_NZ, N_UP, "m3_exhaust")
    _ps(model, "3032",      COL_LOWER,   0.0, yc_hi,  -10.0, N_PZ, N_UP, "m3_exhaust")
    _place_43710_11("43710",COL_LOWER, -40.0, yc_hi,   -2.0, N_PZ, N_UP, "m3_exhaust")
    _ps(model, "93606",     COL_LOWER,   0.0, yc_hi,   -2.0, N_PZ, N_UP, "m3_exhaust")
    _place_43710_11("43711",COL_LOWER,  40.0, yc_hi,   -2.0, N_PZ, N_UP, "m3_exhaust")

    # Main Lower Structural Monocoque Floor Deck (p=38 -> Y=+2..+10) + 4x 4032a Tie-Rod Anchor Hubs!
    _fill_bilobed_plate(model, 38, COL_UPPER, "m3_chassis", z_strips=True, hole_tie_rods=True,
                        include_front_tip=False, include_aft_tip=False)
    for sx in (-1, 1):
        for z_tr in (Z_MOT, Z_REAR):
            model.place_ldu("4032a", COL_CORE, sx * 40.0, 10.0, z_tr, R_ID, custom_shape="m3_chassis")

    # =========================================================================
    # 2. INTERNAL MOTORIZED DRIVETRAIN: 22169 + OEI + ICDS BEVEL + PRGB 3:1
    #    100% preserved geometry & 60T Turntable 18938 @ (X=-80, Y=+160, Z=-90)!
    # =========================================================================
    model.place_ldu("22169", DBG, 0.0, Y_MOT, Z_MOT, R_MOT_UP, custom_shape="m3_drivetrain")

    # Bottom cross-bars (Y=+20) & motor pins (Y=+30, +190)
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

    # 4 Corner Vertical Tie-Rods @ (X=±40, Z=-150 & Z=-30), spanning Y=+2..+338 (locked in p=38 bottom & p=79 top 4032a hubs!)
    for sx in (-1, 1):
        for z_tr in (Z_MOT, Z_REAR):
            model.place_ldu("3705",  BLACK, sx * 40.0,  42.0, z_tr, R_PIN_Y,  custom_shape="m3_drivetrain")  # 4L:   +2..+82
            model.place_ldu("6538b", BLACK, sx * 40.0,  90.0, z_tr, R_GEAR_Y, custom_shape="m3_drivetrain")  # joiner +70..+110
            model.place_ldu("3708",  BLACK, sx * 40.0, 218.0, z_tr, R_PIN_Y,  custom_shape="m3_drivetrain")  # 12L:  +98..+338!
            model.place_ldu("4032a", COL_CORE, sx * 40.0, 338.0, z_tr, R_ID,  custom_shape="m3_chassis")     # Y=+330..+338 inside p=79!

    # Automatic One-Way Overrunning OEI Freewheel Clutch @ Y = +240 (40-40-60 exact triangle!)
    model.place_ldu("3705",  BLACK, 0.0, 220.0, Z_MOT, R_PIN_Y,  custom_shape="m3_drivetrain")
    model.place_ldu("94925", BLACK, 0.0, 240.0, Z_MOT, R_GEAR_Y, custom_shape="m3_drivetrain")
    owc_theta_rad = math.acos(30.0 / 40.0)
    owc_theta_deg = math.degrees(owc_theta_rad)
    x_idl = 40.0 * math.sin(owc_theta_rad)
    z_idl = Z_MOT + 30.0
    model.place_ldu("32523", ORANGE, 0.5 * x_idl, 260.0, 0.5 * (Z_MOT + z_idl), rot_y(owc_theta_deg), custom_shape="m3_drivetrain")
    model.place_ldu("6558",  BLUE,   x_idl,       240.0, z_idl, R_PIN_Y,  custom_shape="m3_drivetrain")
    model.place_ldu("6542b", DBG,    x_idl,       240.0, z_idl, R_GEAR_Y, custom_shape="m3_drivetrain")

    # TAGB Layshaft @ (0, Z_LAY=-90) + ICDS Bevel Pair @ Y_TILT=+160 + PRGB 8T Pinion @ Y=+280
    model.place_ldu("3706",  BLACK,   0.0, 240.0, Z_LAY, R_PIN_Y,  custom_shape="m3_drivetrain")
    model.place_ldu("94925", LBG,     0.0, 240.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")
    model.place_ldu("10928", DBG,     0.0, 280.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")
    model.place_ldu("32270", YELLOW,  0.0, 180.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")
    model.place_ldu("32270", YELLOW,-20.0, 160.0, Z_LAY, R_GEAR_X, custom_shape="m3_drivetrain")
    model.place_ldu("3706",  BLACK, -70.0, 160.0, Z_LAY, R_PIN_X,  custom_shape="m3_drivetrain")

    # Inboard 60T Tilt Turntable (18938) @ (X=-80, Y_TILT=+160, Z_LAY=-90) + 64179 Collar @ X=-60!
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
    # 3. MAIN ROTOR MAST, COMPACT 3-DOF SWASHPLATE (53585 + 99009/99010),
    #    57585 120-DEG FEATHERING ROTOR HEAD, 3x 32005a PITCH LINKS &
    #    3x SOLID 31L FEATHERING BLADES (99013p02) + RECESSED REAR MANUAL CONTROLS!
    # =========================================================================
    Y_HUB = 540.0  # +8 LDU lift -> rotating spinner skirt bottom Y=490 clears stationary 30562 top studs (486) by +4.0 LDU (+1.60 mm)!
    model.place_ldu("3708",  BLACK, 0.0, 394.0, Z_MAST, R_PIN_Y,  custom_shape="m3_rotor")  # 12L: +274..+514 (3648b + 32524 + 4032a + 53585)
    model.place_ldu("6538b", BLACK, 0.0, 504.0, Z_MAST, R_GEAR_Y, custom_shape="m3_rotor")  # 2L mast joiner: +484..+524 (open bore above swashplate!)
    model.place_ldu("3705",  BLACK, 0.0, 554.0, Z_MAST, R_PIN_Y,  custom_shape="m3_rotor")  # 4L: +514..+594 -> 57585#1 + 57585#2 + 4032a dome lock!
    model.place_ldu("3648b", LBG,   0.0, 280.0, Z_MAST, R_GEAR_Y, custom_shape="m3_rotor")  # 24T PRGB bull gear

    # --- 3A. COMPACT 3-DOF SWASHPLATE INSIDE HOLLOW Ø120 ROTOR NECK (Y_SW_0 = +384.0) ---
    Y_SW_0 = 384.0
    Y_SW   = Y_SW_0 + coll_ldu
    R_SW_TILT  = mat_mul(rot_z_ldraw(roll_deg), rot_x_ldraw(pitch_deg))
    R_SW_99009 = mat_mul(R_SW_TILT, rot_y(90.0))  # Axisymmetric 99009 rotated 90 deg -> pinholes at (0,-20,±20) along X!

    def _sw_pt(dx: float, dy_up: float, dz: float):
        wx, wy, wz = apply_ldraw_rot_math(R_SW_TILT, dx, dy_up, dz)
        return (wx, Y_SW + wy, Z_MAST + wz)

    # Central 2-Axis Sliding Gimbal Ball (53585 LBG, Ø25.6 x 19.2 sphere) coaxially on 3708 mast inside 99009/99010!
    model.place_ldu("53585", LBG,   0.0, Y_SW, Z_MAST, R_SW_TILT,  custom_shape="m3_rotor_ctrl")
    model.place_ldu("99009", LBG,   0.0, Y_SW, Z_MAST, R_SW_99009, custom_shape="m3_rotor_ctrl")
    model.place_ldu("99010", BLACK, 0.0, Y_SW, Z_MAST, R_SW_TILT,  custom_shape="m3_rotor_ctrl")

    R_BEAM_X_HZ  = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0))   # length X, holes Z
    R_2736_UP    = orient_axes((0.0,  1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # axle -Y_up [0..-17.5], ball +Y_up (+12)
    R_32013_UP   = orient_axes((0.0,  0.0, 1.0), ( 1.0, 0.0, 0.0), (0.0, 1.0, 0.0))  # pinhole Z (local +X), axlehole +Y_up (local -Z -> -Y_ld)!
    R_6536_NZ_PX = orient_axes((0.0, -1.0, 0.0), ( 0.0, 0.0, -1.0), (1.0, 0.0, 0.0)) # pinhole X, -Z offset -> Y axlehole

    # Upper Rotating 3-Ball Spider on 99010 (3x upright 32013 connectors @ R=28.3 LDU, ALL 3 towballs @ Y_rel=+65.0!):
    #   True triangle-mesh clearance vs 30562.dat (R_in=60.00): >= +5.4 LDU (+2.1 mm) at phase=25 deg
    #   and >= +4.7 LDU (+1.9 mm) across ALL 3 poses x FULL 360 deg rotor spin!
    for sx in (-1, 1):
        px, py, pz = _sw_pt(sx * 20.0, 20.0, 0.0)
        model.place_ldu("6558", BLUE, px, py, pz, mat_mul(R_SW_TILT, R_PIN_Z), custom_shape="m3_rotor_ctrl")  # 3L pin: Z=-30..+30
    for bx, bz in ((20.0, 20.0), (-20.0, -20.0), (-20.0, 20.0)):
        px, py, pz = _sw_pt(bx, 20.0, bz)
        model.place_ldu("32013", BLACK, px, py, pz, mat_mul(R_SW_TILT, R_32013_UP), custom_shape="m3_rotor_ctrl")  # Y-hole @ (bx,+40,bz)
        px, py, pz = _sw_pt(bx, 53.0, bz)
        model.place_ldu("2736",  LBG,   px, py, pz, mat_mul(R_SW_TILT, R_2736_UP),  custom_shape="m3_rotor_ctrl")  # ball @ (bx,+65,bz)

    sw_ball_world = [
        _sw_pt( 20.0, 65.0,  20.0),  # k=0: R=28.3 < 60, >= +4.7 LDU (+1.9 mm) 360-deg true-mesh air gap!
        _sw_pt(-20.0, 65.0, -20.0),  # k=1: R=28.3 < 60, >= +4.7 LDU (+1.9 mm) 360-deg true-mesh air gap!
        _sw_pt(-20.0, 65.0,  20.0),  # k=2: R=28.3 < 60, >= +4.7 LDU (+1.9 mm) 360-deg true-mesh air gap!
    ]

    # --- 3B. FIXED LOWER SWASHPLATE CONTROL YOKE (on rot_y(90) 99009 @ Y_SW - 20) + 2 VERTICAL PUSHRODS + GUIDE POST ---
    px, py, pz = _sw_pt(0.0, -20.0, -20.0)
    model.place_ldu("6558", BLUE,   px, py, pz, mat_mul(R_SW_TILT, R_PIN_X),      custom_shape="m3_rotor_ctrl")  # X=-30..+30 @ Z=-70
    px, py, pz = _sw_pt(20.0, -20.0, -20.0)
    model.place_ldu("6536", RED,    px, py, pz, mat_mul(R_SW_TILT, R_6536_NZ_PX), custom_shape="m3_rotor_ctrl")  # Y-hole @ (+20,-90)
    px, py, pz = _sw_pt(-20.0, -20.0, -20.0)
    model.place_ldu("6536", LBG,    px, py, pz, mat_mul(R_SW_TILT, R_6536_NZ_PX), custom_shape="m3_rotor_ctrl")  # Y-hole @ (-20,-90)

    px, py, pz = _sw_pt(20.0, -20.0, 20.0)
    model.place_ldu("6558", BLUE,   px, py, pz, mat_mul(R_SW_TILT, R_PIN_X),      custom_shape="m3_rotor_ctrl")  # X=-10..+50 @ Z=-30
    px, py, pz = _sw_pt(20.0, -20.0, 20.0)
    model.place_ldu("3713", LBG,    px, py, pz, mat_mul(R_SW_TILT, R_GEAR_X),     custom_shape="m3_rotor_ctrl")  # spacer @ (+20,-30)
    px, py, pz = _sw_pt(40.0, -20.0, 20.0)
    model.place_ldu("6536", YELLOW, px, py, pz, mat_mul(R_SW_TILT, R_6536_NZ_PX), custom_shape="m3_rotor_ctrl")  # Y-hole @ (+40,-50)

    p_ctrl_A = _sw_pt( 40.0, -20.0,   0.0)  # Pushrod A exact world socket @ (~+40, ~355, ~-50)
    p_ctrl_B = _sw_pt( 20.0, -20.0, -40.0)  # Pushrod B exact world socket @ (~+20, ~355, ~-90)
    y_ctrl_A = p_ctrl_A[1]
    y_ctrl_B = p_ctrl_B[1]

    # Anti-Rotation Vertical Guide Post (-20, -90): anchored via 32316 @ (-20, 300, -70), 3705 4L (+298..+378!)
    model.place_ldu("32316", DBG,   -20.0, 300.0, -70.0, R_BEAM_Z_HY, custom_shape="m3_rotor_ctrl")  # Z=-110..-30, clear of X=0 32524!
    model.place_ldu("2780",  BLACK, -20.0, 310.0, -30.0, R_PIN_Y,     custom_shape="m3_rotor_ctrl")  # pins UP to Y=320 cross-bar!
    model.place_ldu("3705",  BLACK, -20.0, 338.0, -90.0, R_PIN_Y,     custom_shape="m3_rotor_ctrl")  # 4L: +298..+378!

    # Two Vertical Pushrods (3708 12L = 240 LDU) tracking exact lateral hole center of 6536_A & 6536_B across full cyclic tilt!
    model.place_ldu("3708", BLACK, p_ctrl_A[0], y_ctrl_A - 84.0, p_ctrl_A[2], R_PIN_Y, custom_shape="m3_rotor_ctrl")
    model.place_ldu("3708", BLACK, p_ctrl_B[0], y_ctrl_B - 104.0, p_ctrl_B[2], R_PIN_Y, custom_shape="m3_rotor_ctrl")

    # --- 3C. ERGONOMIC REAR MANUAL COLLECTIVE (YELLOW) & CYCLIC (RED) THROTTLE LEVERS (Z=+70, 32474 SPHERICAL KNOBS!) ---
    R_6536_BAY  = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))  # pinhole Y, -Z offset -> X axlehole!
    R_BEAM_Z_HX = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # length Z, holes X
    R_43093_PX  = orient_axes(( 1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0,  1.0)) # pin +X, axle -X
    R_43093_NX  = orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)) # pin -X, axle +X
    R_KNOB_PX   = orient_axes((0.0,  1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)) # 32474 axlehole faces +X
    R_KNOB_NX   = orient_axes((0.0, -1.0, 0.0), ( 1.0, 0.0, 0.0), (0.0, 0.0, 1.0)) # 32474 axlehole faces -X

    model.place_ldu("32316", DBG,    0.0, 180.0, -30.0, R_BEAM_X_HY, custom_shape="m3_rotor_ctrl")  # X=-40..+40 on rear tie-rods (clears levers!)
    model.place_ldu("3705",  BLACK,  0.0, 150.0, -30.0, R_PIN_Y,     custom_shape="m3_rotor_ctrl")  # 4L: Y=110..190 locks 32316+3713+2x6536!
    model.place_ldu("3713",  LBG,    0.0, 160.0, -30.0, R_GEAR_Y,    custom_shape="m3_rotor_ctrl")  # spacer @ Y=160
    model.place_ldu("6536",  YELLOW, 0.0, 140.0, -30.0, R_6536_BAY,  custom_shape="m3_rotor_ctrl")  # X-axlehole @ (0, 140, -50)
    model.place_ldu("6536",  RED,    0.0, 120.0, -30.0, R_6536_BAY,  custom_shape="m3_rotor_ctrl")  # X-axlehole @ (0, 120, -50)

    R_LEV_COLL = rot_x_ldraw(coll_ldu * 2.0)   # Pull YELLOW Collective UP -> raises swashplate & increases blade pitch!
    R_LEV_CYC  = rot_x_ldraw(-pitch_deg * 1.6) # Deflect RED Cyclic DOWN -> moves grip away from YELLOW & pitches swashplate!

    # 1) YELLOW COLLECTIVE LEVER (32524 7L @ X=-20, Y=+140, Z=-50..+70 -> protruding +36 LDU aft w/ 32474 knob!) -> YELLOW rocker @ X=+40!
    model.place_ldu("3705",   BLACK,  10.0, 140.0, -50.0, mat_mul(R_LEV_COLL, R_PIN_X),     custom_shape="m3_rotor_ctrl")  # 4L: X=-30..+50
    lx, ly, lz = apply_ldraw_rot_math(R_LEV_COLL, 0.0, 0.0, 60.0)
    model.place_ldu("32524",  YELLOW,-20.0 + lx, 140.0 + ly, -50.0 + lz, mat_mul(R_LEV_COLL, R_BEAM_Z_HX), custom_shape="m3_rotor_ctrl")  # Z=-50..+70!
    kx, ky, kz = apply_ldraw_rot_math(R_LEV_COLL, 0.0, 0.0, 120.0)
    model.place_ldu("43093",  BLACK, -30.0 + kx, 140.0 + ky, -50.0 + kz, mat_mul(R_LEV_COLL, R_43093_PX),  custom_shape="m3_rotor_ctrl")
    model.place_ldu("32474",  BLACK, -44.0 + kx, 140.0 + ky, -50.0 + kz, mat_mul(R_LEV_COLL, R_KNOB_PX),   custom_shape="m3_rotor_ctrl")  # ergonomic knob @ Z=+70!
    rx_c, ry_c, rz_c = apply_ldraw_rot_math(R_LEV_COLL, 0.0, 0.0, 20.0)
    model.place_ldu("6536",   YELLOW, 40.0 + rx_c, 140.0 + ry_c, -50.0 + rz_c, mat_mul(R_LEV_COLL, R_6536_BAY), custom_shape="m3_rotor_ctrl")  # Z=-59..-21 compact cam-rocker!
    model.place_ldu("32123b", YELLOW, p_ctrl_A[0], y_ctrl_A - 198.0, p_ctrl_A[2], R_GEAR_Y, custom_shape="m3_rotor_ctrl")  # pushrod foot!

    # 2) RED CYCLIC LEVER + PITCH ROCKER (monolithic 40490 9L @ X=+20, Y=+120, Z=-90..+70 -> protruding +36 LDU aft w/ 32474 knob!)
    model.place_ldu("32062",  BLACK,  10.0, 120.0, -50.0, mat_mul(R_LEV_CYC, R_PIN_X),     custom_shape="m3_rotor_ctrl")   # 2L: X=-10..+30
    cx, cy, cz = apply_ldraw_rot_math(R_LEV_CYC, 0.0, 0.0, 40.0)
    model.place_ldu("40490",  RED,    20.0 + cx, 120.0 + cy, -50.0 + cz, mat_mul(R_LEV_CYC, R_BEAM_Z_HX), custom_shape="m3_rotor_ctrl")   # Z=-90..+70!
    qx, qy, qz = apply_ldraw_rot_math(R_LEV_CYC, 0.0, 0.0, 120.0)
    model.place_ldu("43093",  BLACK,  30.0 + qx, 120.0 + qy, -50.0 + qz, mat_mul(R_LEV_CYC, R_43093_NX),  custom_shape="m3_rotor_ctrl")
    model.place_ldu("32474",  BLACK,  44.0 + qx, 120.0 + qy, -50.0 + qz, mat_mul(R_LEV_CYC, R_KNOB_NX),   custom_shape="m3_rotor_ctrl")   # ergonomic knob @ Z=+70!
    model.place_ldu("32123b", RED,    p_ctrl_B[0], y_ctrl_B - 210.0, p_ctrl_B[2], R_GEAR_Y, custom_shape="m3_rotor_ctrl")  # pushrod foot (+153)!

    # --- 3D. 57585 120-DEG LIVE FEATHERING ROTOR HEAD + 3x 32005a PITCH LINKS + 3x SOLID 31L FEATHERING BLADES (99013p02) ---
    yoke_phase = 25.0
    hub_ctr = (0.0, Y_HUB, Z_MAST)
    model.place_ldu("57585", BLACK, 0.0, Y_HUB, Z_MAST, rot_y(yoke_phase), custom_shape="m3_rotor")

    for k_b in range(3):
        ang_deg = k_b * 120.0 + yoke_phase
        ang_rad = math.radians(ang_deg)
        ca, sa = math.cos(ang_rad), math.sin(ang_rad)
        e_rad = (sa, 0.0, ca)
        e_tan = (ca, 0.0, -sa)

        # Exact analytical IK for pitch-horn towball at r_horn=40.0, d_horn=47.0 (+17 LDU outside 32524 -> >= +2.85 mm true-mesh clear!)
        th_rad, p_horn = solve_pitch_ik(sw_ball_world[k_b], hub_ctr, e_rad, e_tan, r_horn=40.0, d_horn=47.0, l_link=100.0)
        ct, st = math.cos(th_rad), math.sin(th_rad)
        e_rad_ld = (sa, 0.0, ca)
        e_tan_ld = (ct * ca, -st, -ct * sa)
        e_dn_ld  = (st * ca,  ct, -st * sa)

        # Fixed radial feathering spindle (6538b r=10..50 + 3705 4L r=30..110 + 32123b centrifugal bush @ r=95!)
        R_RAD_AX = orient_axes((sa, 0.0, ca), (0.0, 1.0, 0.0), (-ca, 0.0, sa))  # local +X along e_rad
        R_BUSH_F = orient_axes(e_tan_ld, e_dn_ld, e_rad_ld)                     # cylindrical OBB aligned to 32524!
        model.place_ldu("6538b",  BLACK,  30.0 * sa, Y_HUB, Z_MAST +  30.0 * ca, R_BUSH_F, custom_shape="m3_rotor")
        model.place_ldu("3705",   BLACK,  70.0 * sa, Y_HUB, Z_MAST +  70.0 * ca, R_RAD_AX, custom_shape="m3_rotor")  # 4L: r=30..110
        model.place_ldu("32123b", YELLOW, 95.0 * sa, Y_HUB, Z_MAST +  95.0 * ca, R_BUSH_F, custom_shape="m3_rotor")

        # 2x 22961 (BLACK) Feathering Bearings @ r=60 & r=80 (built-in male axles along +e_tan_ld into 32524!)
        R_22961_BRG = orient_axes(e_tan_ld, e_rad_ld, e_dn_ld)
        for r_brg in (60.0, 80.0):
            model.place_ldu("22961", BLACK, r_brg * sa, Y_HUB, Z_MAST + r_brg * ca, R_22961_BRG, custom_shape="m3_rotor")

        # Horizontal 32524 (7L, BLACK) Pitch-Horn + Blade-Carrier spanning r=40..160 (centered r=100, t=+20)
        R_CARRIER_H = orient_axes(e_dn_ld, e_tan_ld, e_rad_ld)
        c100_x = 100.0 * sa + 20.0 * ct * ca
        c100_y = Y_HUB + 20.0 * st
        c100_z = Z_MAST + 100.0 * ca - 20.0 * ct * sa
        model.place_ldu("32524", BLACK, c100_x, c100_y, c100_z, R_CARRIER_H, custom_shape="m3_rotor")

        # Pitch-Horn Towball 6628 (RED) at r=40, origin t=+37.0: pin [+17..+37] 13 LDU inside 32524, ball @ t=+47.0!
        R_6628_TAN = orient_axes((-e_tan_ld[0], -e_tan_ld[1], -e_tan_ld[2]), e_rad_ld, e_dn_ld)
        h_ox = 40.0 * sa + 37.0 * ct * ca
        h_oy = Y_HUB + 37.0 * st
        h_oz = Z_MAST + 40.0 * ca - 37.0 * ct * sa
        model.place_ldu("6628", RED, h_ox, h_oy, h_oz, R_6628_TAN, custom_shape="m3_rotor_ctrl")

        # 32005a (6L = 100.000 LDU, YELLOW) Pitch Link snapping sw_ball_world[k_b] -> p_horn EXACT (>= +7.5 LDU clear inside 30562!)
        model.place_ldu("32005a", YELLOW, sw_ball_world[k_b][0], sw_ball_world[k_b][1], sw_ball_world[k_b][2],
                        link_orient_from_to(sw_ball_world[k_b], p_horn), custom_shape="m3_rotor_ctrl")

        # Dual Spaced 6536 Blade Mounts @ r=100 & r=140 (40 LDU apart -> ZERO overlap!) locking feathering 99013p02 @ r=120, 160!
        R_PIN_TAN  = orient_axes(e_tan_ld, e_rad_ld, e_dn_ld)
        R_6536_BL  = orient_axes((-e_dn_ld[0], -e_dn_ld[1], -e_dn_ld[2]), e_rad_ld, e_tan_ld)
        R_43093_DN = orient_axes(e_dn_ld, e_tan_ld, e_rad_ld)
        for r_bp in (100.0, 140.0):
            model.place_ldu("2780", BLACK, r_bp*sa + 30.0*ct*ca, Y_HUB + 30.0*st, Z_MAST + r_bp*ca - 30.0*ct*sa, R_PIN_TAN, custom_shape="m3_rotor")
            model.place_ldu("6536", BLACK, r_bp*sa + 40.0*ct*ca, Y_HUB + 40.0*st, Z_MAST + r_bp*ca - 40.0*ct*sa, R_6536_BL, custom_shape="m3_rotor")
            ax_x = (r_bp + 20.0)*sa + 40.0*ct*ca + 10.0*e_dn_ld[0]
            ax_y = Y_HUB + 40.0*st - 10.0*e_dn_ld[1]
            ax_z = Z_MAST + (r_bp + 20.0)*ca - 40.0*ct*sa + 10.0*e_dn_ld[2]
            model.place_ldu("43093", BLACK, ax_x, ax_y, ax_z, R_43093_DN, custom_shape="m3_rotor")

        # Solid 1-Piece 31L Feathering Rotor Blade (99013p02) centered @ r=140 (holes @ 120, 140, 160 locked on BOTH 43093 pins!)
        R_BL_FEATH = orient_axes((-e_tan_ld[0], -e_tan_ld[1], -e_tan_ld[2]), (-e_rad_ld[0], -e_rad_ld[1], -e_rad_ld[2]), e_dn_ld)
        bl_x = 140.0 * sa + 40.0 * ct * ca + 20.0 * e_dn_ld[0]
        bl_y = Y_HUB + 40.0 * st - 20.0 * e_dn_ld[1]
        bl_z = Z_MAST + 140.0 * ca - 40.0 * ct * sa + 20.0 * e_dn_ld[2]
        model.place_ldu("99013p02", DBG, bl_x, bl_y, bl_z, R_BL_FEATH, custom_shape="m3_rotor")

    # FULL ENCLOSED Ø160 MATTE-BLACK V-22 SPINNER (M3 v10.3 ZERO-RUB 360-DEG):
    #   3x 120-DEG SEAMLESS CYLINDRICAL LATERAL SKIRT PANELS (Y=+490..+570 -> +4.0 LDU / +1.60 mm ABOVE 30562 TOP STUDS @ 486!)
    #   + FULL Ø160 BASE RIM (11213 + 4x 3023 @ Y=574..582) + SEAMLESS Ø160 BULLET DOME (4x 49612 + internal 4032a + 14769)!
    #   Symmetric 2-stud-wide curved panels (3022 t=-10..+30 + 2431 + 2x 85984) clocked at 109 deg ->
    #   0/96 OBB hits & >= +1.91 mm true-mesh clearance to all controls across FULL 360 deg x ALL poses on M3P & M3S!
    skirt_phase = 109.0
    Y_SK = 564.0
    model.place_ldu("57585", BLACK, 0.0, Y_SK, Z_MAST, rot_y(skirt_phase), custom_shape="m3_spinner")
    for k_s in range(3):
        ang_s = math.radians(k_s * 120.0 + skirt_phase)
        cs, ss = math.cos(ang_s), math.sin(ang_s)
        e_rad_s = (ss, 0.0, cs)
        e_tan_s = (cs, 0.0, -ss)
        e_up_ld = (0.0, -1.0, 0.0)
        e_dn_ld = (0.0,  1.0, 0.0)

        R_32013_S = orient_axes(e_dn_ld, (-e_tan_s[0], -e_tan_s[1], -e_tan_s[2]), e_rad_s)
        R_PIN_SV  = orient_axes(e_dn_ld, e_tan_s, e_rad_s)
        R_6541_S  = orient_axes(e_tan_s, (-e_rad_s[0], -e_rad_s[1], -e_rad_s[2]), e_dn_ld)
        R_PL_V    = orient_axes(e_up_ld, (-e_rad_s[0], -e_rad_s[1], -e_rad_s[2]), e_tan_s)
        R_PL_T    = orient_axes(e_tan_s, (-e_rad_s[0], -e_rad_s[1], -e_rad_s[2]), e_dn_ld)
        # 85984 (Slope 30 1x2x2/3) thick edge flush with center 2431 tile, beveled smoothly outward around Ø160 cylinder!
        R_85984_R = orient_axes(e_up_ld, (-e_rad_s[0], -e_rad_s[1], -e_rad_s[2]), (-e_tan_s[0], -e_tan_s[1], -e_tan_s[2]))

        # Radial Technic hanger (32013 @ r=40, Y=564 -> 6558 3L pin -> 6541 @ r=50, Y=520 below 57585#1!)
        model.place_ldu("32013", BLACK, 40.0 * ss, Y_SK,  Z_MAST + 40.0 * cs, R_32013_S, custom_shape="m3_spinner")
        model.place_ldu("6558",  BLACK, 40.0 * ss, 542.0, Z_MAST + 40.0 * cs, R_PIN_SV,  custom_shape="m3_spinner")
        model.place_ldu("6541",  BLACK, 50.0 * ss, 520.0, Z_MAST + 50.0 * cs, R_6541_S,  custom_shape="m3_spinner")

        # Full-height backing frame (3710 1x4 vertical Y=490..570 + symmetric lower/upper 3022 2x2 plates t=-10..+30!)
        model.place_ldu("3710",  BLACK, 58.0 * ss, 530.0, Z_MAST + 58.0 * cs, R_PL_V, custom_shape="m3_spinner")
        model.place_ldu("3022",  BLACK, 66.0 * ss + 10.0 * cs, 510.0, Z_MAST + 66.0 * cs - 10.0 * ss, R_PL_T, custom_shape="m3_spinner")
        model.place_ldu("3022",  BLACK, 66.0 * ss + 10.0 * cs, 550.0, Z_MAST + 66.0 * cs - 10.0 * ss, R_PL_T, custom_shape="m3_spinner")

        # Seamless full-height center column (t=0, Y=490..570 -> r=82.0 flush with Ø160 neck & Ø160 dome, ZERO sawtooth!)
        model.place_ldu("3710",  BLACK, 74.0 * ss, 530.0, Z_MAST + 74.0 * cs, R_PL_V, custom_shape="m3_spinner")
        model.place_ldu("2431",  BLACK, 82.0 * ss, 530.0, Z_MAST + 82.0 * cs, R_PL_V, custom_shape="m3_spinner")

        # 2x Cylindrical side bevels (85984 @ r=66..82, t=+20) framing the feathering blade root with >= +1.91 mm 360-deg air gap!
        model.place_ldu("85984", BLACK, 66.0 * ss + 20.0 * cs, 510.0, Z_MAST + 66.0 * cs - 20.0 * ss, R_85984_R, custom_shape="m3_spinner")
        model.place_ldu("85984", BLACK, 66.0 * ss + 20.0 * cs, 550.0, Z_MAST + 66.0 * cs - 20.0 * ss, R_85984_R, custom_shape="m3_spinner")

    # Seamless Ø160 matte-black bullet dome + full Ø160 base rim ring (11213 + 4x 3023 @ Y=574..582 -> ZERO overhang recess!)
    R_Y90 = rot_y(90.0)
    model.place_ldu("11213", BLACK,   0.0, 582.0, Z_MAST,        R_ID,  custom_shape="m3_spinner")
    model.place_ldu("3023",  BLACK,  70.0, 582.0, Z_MAST,        R_Y90, custom_shape="m3_spinner")
    model.place_ldu("3023",  BLACK, -70.0, 582.0, Z_MAST,        R_Y90, custom_shape="m3_spinner")
    model.place_ldu("3023",  BLACK,   0.0, 582.0, Z_MAST + 70.0, R_ID,  custom_shape="m3_spinner")
    model.place_ldu("3023",  BLACK,   0.0, 582.0, Z_MAST - 70.0, R_ID,  custom_shape="m3_spinner")
    model.place_ldu("4032a", BLACK,   0.0, 590.0, Z_MAST,        R_ID,  custom_shape="m3_spinner")
    for quad in ("Q1", "Q2", "Q3", "Q4"):
        _place_qtr_dome(model, "49612", BLACK, Z_MAST, 582.0, quad, "m3_spinner")
    model.place_ldu("14769", BLACK,   0.0, 654.0, Z_MAST,        R_ID,  custom_shape="m3_spinner")

    # =========================================================================
    # 4. DOUBLE-CURVED BARREL MID-BODY SHELL (Y = +10..+330, p = 39..78, DBG 72)
    #    ZERO thermos silo! ZERO bolted-on side patch!
    #    - Outboard (+X) & Inboard (-X): 22885 SNOT walls @ X=±60..±80 (studs @ ±80.0)
    #      carrying full-span 45677 lower swell (+87->+96), flush macro-tile + recessed
    #      2412b cooling vents & horizontal 15068/88930 shoulder wraps (+96->+85), and
    #      45677 upper shoulder taper (+96->+87) smoothly into the Ø160 rotor neck!
    #    - Front (-Z @ Z=-210..-190, studs @ -210? Wait: check Z grid!):
    #      Deck Z bounds are [-230..+30]!
    #      Put Front 22885 at Z=-210..-190 (studs @ Z=-210.0, X=-60..+60) -> + 24309 back-to-back arcs -> Z=-234 at center, -220 at X=±60!
    #      Put Aft   22885 at Z= -10..+10  (studs @ Z= +10.0, X=-60..+60) -> + 24309 back-to-back arcs -> Z=+34  at center, +20  at X=±60!
    #      CHECK CLEARANCE:
    #        * Front 22885 occupies Z=[-210..-190], X=[-60..+60].
    #        * Aft   22885 occupies Z=[ -10.. +10], X=[-60..+60].
    #        * Side  22885 occupies X=[±60..±80],   Z=[-190..-10] (9 studs deep!).
    #        * Corner columns 3062b sit at (X=±70, Z=-200) and (X=±70, Z=0) — radius R = hypot(70, 50) = 86 LDU!!
    #        * Check Front/Aft 22885 vs 18938 60T turntable (X=-90..-70, Z=-167..-13):
    #          Z=-190 < -167 (23 LDU clear!) and Z=-10 > -13 (3 LDU clear, and X=-60 > -70 = 10 LDU clear!) -> 100% CLEAR!!
    # =========================================================================

    # A) OUTBOARD (+X) DOUBLE-CURVED BARREL FLANK (tag="m3_shell_outboard", removable for Open Cutaway!)
    #    8 stacked 22885 SNOT tiers: p = 39, 44, 49, 54, 59, 64, 69, 74 -> Y = +10..+330 (320 LDU = 16 studs!)
    #    Span Z = -190..-10 (9 studs = 180 LDU: 4x 22885 + 1x 87087/3024 -> wait: center 8 studs Z=-180..-20?
    #    NO! Keep exact odd-10 grid Z=-190..-10 = 9 studs!
    #    Split 9 studs Z=-190..-10 symmetrically around Z=-100:
    #      - Front shoulder: Z = -190..-150 (40 LDU = 2 studs)
    #      - Center barrel : Z = -150.. -50 (100 LDU = 5 studs -> 45677 (80) + 11477? Or 4+1: use 88930(80)+15068/11477!)
    #      - Aft shoulder  : Z =  -50.. -10 (40 LDU = 2 studs)
    #    EVEN CLEANER (100% SYMMETRIC AROUND Z=-100, ZERO 1-STUD LEFTOVERS!):
    #      - Center 4 studs: Z = -140..-60 (80 LDU — wait: -140 is EVEN, while deck grid is ODD -150, -130, -110, -90, -70, -50!)
    #      - On the ODD-10 stud grid (-190, -170, -150, -130, -110, -90, -70, -50, -30, -10):
    #          * Front curved shoulder: Z = -190..-150 (2 studs = 40 LDU, center -170)
    #          * Mid-front belly      : Z = -150.. -90 (3 studs = 60 LDU, center -120) -- or 2+1+2 = 5 studs (-150..-50)!
    #          * Center 2+2+1         : Front shoulder -190..-150 (2s), Belly -150..-50 (5s = 100 LDU!), Aft shoulder -50..-10 (2s)!
    #        Let's see how 5 studs (Z=-150..-50) skins seamlessly with ZERO seams:
    #          - Lower Barrel Swell (Y=+10..+90, 80 LDU): 45677 (4x4, Z=-150..-70) + 93273/11477 (Z=-70..-50)?
    #            Wait: 45677 is 80 LDU wide; a 5-stud (100 LDU) center can use 5x 93273? No, 93273 is double-curved (thin at BOTH ends)!
    #            Even better: use 2x 15068 + 1x 11477 (5 studs wide, 40 LDU tall) at Y=+10..+50 (curving +85->+96),
    #            AND 2x 15068 + 1x 11477 (5 studs wide, 40 LDU tall) at Y=+290..+330 (curving +96->+85)!
    #            WAIT A SECOND!! Look at 45677 (80 LDU tall, Y=+10..+90) + 11477/50950 vs 88930 (4x2, 80 LDU wide!) + 11477 (1x2, 20 LDU wide!)
    #            Wait: 88930 + 11477 IS 5 STUDS WIDE (80 + 20 = 100 LDU, SAME EXACT 2x2/3 CURVATURE PROFILE!)!!
    #            AND what if we step smoothly in 2 gentle tiers (Y=+10..+50: +80->+96, Y=+50..+290: smooth barrel crest, Y=+290..+330: +96->+80)?
    #            HOLD ON! Check the real v22.ac Front Profile (X vs Y) in our table:
    #              Y = +30 : X_max = +85.7
    #              Y = +60 : X_max = +89.6
    #              Y = +90 : X_max = +85.5..+90
    #              Y = +150: X_max = +89.6
    #              Y = +180: X_max = +92.7
    #              Y = +210: X_max = +94.2
    #              Y = +240: X_max = +94.6
    #              Y = +270: X_max = +94.4
    #              Y = +300: X_max = +92.9
    #              Y = +330: X_max = +89.6
    #            LOOK AT THAT PROFILE:
    #              - Y = +10..+90  (80 LDU): gently curving +86 -> +92 (using 1-plate flush tiles + 11477/88930 lower swell!)
    #              - Y = +90..+290 (200 LDU): full smooth barrel crest at +96 (center Z=-150..-50) wrapping smoothly via
    #                HORIZONTAL 15068 curved slopes on BOTH Z=-190..-150 AND Z=-50..-10 (+96 -> +85)!
    #              - Y = +290..+330 (40 LDU): smooth 88930 + 11477 upper shoulder curving +96 -> +85 into the Ø160 (+80) neck!
    #            AND EVEN BETTER: AT Y = +10..+90 (80 LDU), use 4x2/3? Let's put 88930+11477 at Y=+50..+90 (+85->+96) AND
    #            flush +88 smooth tiles at Y=+10..+50 (meeting the LBG exhaust top at X=+88..+92 seamlessly!) — OR
    #            use 45677 (80 LDU tall!) on Z=-150..-70 & Z=-130..-50? No, 88930 + 11477 has IDENTICAL curvature at every Z,
    #            zero step between adjacent parts!
    #            Wait: what about Y=+10..+90 using 93606 (80 LDU tall!) + 61678 (80 LDU tall!) on X=+72 (if 22885 is at X=+52)?
    #            Can't put 22885 at X=+52 (not on 20-LDU grid). On X=+80.0, 16-LDU curved slopes (88930 + 15068 + 11477)
    #            hit X = +85..+96.0 EXACTLY on the 20-LDU grid!

    for pb in range(39, 79, 5):
        _place_22885_xface(model, 80.0, 1, -190.0, -10.0, pb, COL_CORE, "m3_shell_outboard")

    # Outboard (+X) Outer Sculpted Barrel Skin on X = +80.0 (Y = +10..+330, Z = -190..-10):
    #   1) Lower Barrel Swell (Y = +10..+50, yc=+30.0): curving smoothly +85 -> +96 RIGHT from the +84 exhaust top!
    yc_b1 = y_plate(39) + 20.0  # +30.0
    _ps(model, "88930", COL_UPPER, 80.0, yc_b1, -110.0, N_PX, N_UP, "m3_shell_outboard")  # Z=-150..-70 (+85->+96 up!)
    _ps(model, "11477", COL_UPPER, 80.0, yc_b1,  -60.0, N_PX, N_UP, "m3_shell_outboard")  # Z=-70..-50  (+85->+96 up!)
    _ps(model, "15068", COL_UPPER, 80.0, yc_b1, -170.0, N_PX, N_PZ, "m3_shell_outboard")  # Front shoulder wrap
    _ps(model, "15068", COL_UPPER, 80.0, yc_b1,  -30.0, N_PX, N_NZ, "m3_shell_outboard")  # Aft shoulder wrap

    #   2) Mid-Belly Barrel Crest (Y = +50..+290 -> 240 LDU = 12 studs tall!):
    #      - Front (-190..-150) & Aft (-50..-10) shoulders: smooth 15068 horizontal wraps curving +96 -> +85!
    #      - Center crest (Z=-150..-50): backing plates at X=+80..+88 + LONG VERTICAL 69729 (6x2, 120 LDU tall!)
    #        & 87079 macro-tiles at X=+88..+96 with recessed Black 2412b avionics cooling louvers (60% fewer seams!)
    for pb in (44, 49, 54, 59, 64, 69):
        yc = y_plate(pb) + 20.0
        _ps(model, "15068", COL_UPPER, 80.0, yc, -170.0, N_PX, N_PZ, "m3_shell_outboard")
        _ps(model, "15068", COL_UPPER, 80.0, yc,  -30.0, N_PX, N_NZ, "m3_shell_outboard")
        _ps(model, "3021",  COL_CORE,  80.0, yc, -120.0, N_PX, N_UP, "m3_shell_outboard")
        _ps(model, "3022",  COL_CORE,  80.0, yc,  -70.0, N_PX, N_UP, "m3_shell_outboard")
    # Sleek VERTICAL macro-tiles across Y=+50..+170 (yc=+110) and Y=+170..+290 (yc=+230) on Z=-150..-50!
    for yc_v in (110.0, 230.0):
        # Z=-150..-110 (2 studs x 6 studs tall = 69729 with z_high=N_PZ -> 6 studs along Y, 2 studs along Z!)
        _ps(model, "69729", COL_UPPER, 88.0, yc_v, -130.0, N_PX, N_PZ, "m3_shell_outboard")
        # Z=-110..-90 (1 stud x 6 studs tall): upper/lower 3069b smooth tiles framing recessed Black 2412b avionics vent!
        _ps(model, "3069b", COL_UPPER, 88.0, yc_v - 40.0, -100.0, N_PX, N_PZ, "m3_shell_outboard")
        _ps(model, "2412b", COL_DARK,  88.0, yc_v,        -100.0, N_PX, N_PZ, "m3_shell_outboard")
        _ps(model, "3069b", COL_UPPER, 88.0, yc_v + 40.0, -100.0, N_PX, N_PZ, "m3_shell_outboard")
        # Z=-90..-50 (2 studs x 6 studs tall = 69729!)
        _ps(model, "69729", COL_UPPER, 88.0, yc_v,  -70.0, N_PX, N_PZ, "m3_shell_outboard")

    #   3) Upper Barrel Shoulder Taper (Y = +290..+330, pb=74, yc=+310.0):
    #      Curving smoothly INWARD from +96 -> +85 as Y rises to +330, blending cleanly into Ø160 (+80) rotor neck!
    yc_top = y_plate(74) + 20.0  # +310.0
    _ps(model, "88930", COL_UPPER, 80.0, yc_top, -110.0, N_PX, N_DN, "m3_shell_outboard")
    _ps(model, "11477", COL_UPPER, 80.0, yc_top,  -60.0, N_PX, N_DN, "m3_shell_outboard")
    _ps(model, "15068", COL_UPPER, 80.0, yc_top, -170.0, N_PX, N_PZ, "m3_shell_outboard")
    _ps(model, "15068", COL_UPPER, 80.0, yc_top,  -30.0, N_PX, N_NZ, "m3_shell_outboard")

    # B) FRONT (-Z) & AFT (+Z) FULL-WIDTH SEMICIRCULAR CURVED BARREL WALLS (Y = +10..+330, X = -80..+80!)
    #    ZERO 3062b corner columns! Full-width 22885 walls @ Z=-210..-190 & Z=-10..+10 (X=-80..+80)
    #    clad with seamless back-to-back 93606 (4x2 curved, 80 LDU each -> X=-80..0 & X=0..+80) curving smoothly
    #    from Z=-234/+34 at center all the way to Z=-216/+16 at X=±80 with 0.00% corner gap!
    for pb in range(39, 79, 5):
        yc = y_plate(pb) + 20.0
        _place_22885_zface(model, -210.0, -1, -80.0, 80.0, pb, COL_CORE, "m3_shell_inboard")
        if pb in (49, 54):
            # Recessed 4x4 stud Manual Collective (YELLOW) & Cyclic (RED) Control Bay (X=-40..+40 open, X=±40..±80 solid w/ 15068!)
            _place_22885_zface(model, 10.0, 1, -80.0, -40.0, pb, COL_CORE, "m3_shell_inboard")
            _place_22885_zface(model, 10.0, 1,  40.0,  80.0, pb, COL_CORE, "m3_shell_inboard")
            _ps(model, "93606", COL_UPPER, -40.0, yc, -210.0, N_NZ, N_PX, "m3_shell_inboard")
            _ps(model, "93606", COL_UPPER,  40.0, yc, -210.0, N_NZ, N_NX, "m3_shell_inboard")
            _ps(model, "15068", COL_UPPER, -60.0, yc,   10.0, N_PZ, N_PX, "m3_shell_inboard")
            _ps(model, "15068", COL_UPPER,  60.0, yc,   10.0, N_PZ, N_NX, "m3_shell_inboard")
            continue
        _place_22885_zface(model,   10.0,  1, -80.0, 80.0, pb, COL_CORE, "m3_shell_inboard")
        if pb in (39, 74):
            # Bottom & top gentle barrel taper (16-LDU arc: 15068 @ ±60 + flush 87079 center @ -40..+40 -> -226 / +26!)
            _ps(model, "15068", COL_UPPER, -60.0, yc, -210.0, N_NZ, N_PX, "m3_shell_inboard")
            _ps(model, "3020",  COL_CORE,    0.0, yc, -210.0, N_NZ, N_UP, "m3_shell_inboard")
            _ps(model, "87079", COL_UPPER,   0.0, yc, -218.0, N_NZ, N_UP, "m3_shell_inboard")
            _ps(model, "15068", COL_UPPER,  60.0, yc, -210.0, N_NZ, N_NX, "m3_shell_inboard")

            _ps(model, "15068", COL_UPPER, -60.0, yc,   10.0, N_PZ, N_PX, "m3_shell_inboard")
            _ps(model, "3020",  COL_CORE,    0.0, yc,   10.0, N_PZ, N_UP, "m3_shell_inboard")
            _ps(model, "87079", COL_UPPER,   0.0, yc,   18.0, N_PZ, N_UP, "m3_shell_inboard")
            _ps(model, "15068", COL_UPPER,  60.0, yc,   10.0, N_PZ, N_NX, "m3_shell_inboard")
        else:
            # Mid-body continuous glass-smooth semicircular arc via back-to-back 93606 (X=-80..0 & X=0..+80, 0 studs!)
            _ps(model, "93606", COL_UPPER, -40.0, yc, -210.0, N_NZ, N_PX, "m3_shell_inboard")
            _ps(model, "93606", COL_UPPER,  40.0, yc, -210.0, N_NZ, N_NX, "m3_shell_inboard")
            _ps(model, "93606", COL_UPPER, -40.0, yc,   10.0, N_PZ, N_PX, "m3_shell_inboard")
            _ps(model, "93606", COL_UPPER,  40.0, yc,   10.0, N_PZ, N_NX, "m3_shell_inboard")

    # C) INBOARD (-X) DOUBLE-CURVED BARREL FLANK WITH CLEAN 60T TURNTABLE CUTOUT (Y=+82..+250, Z=-170..-10)
    #    - Below turntable (p=39..47 -> Y=+10..+82, clearing 18938 bottom Y=+83.3!):
    _place_22885_xface(model, -80.0, -1, -190.0, -10.0, 39, COL_CORE, "m3_shell_inboard")
    _ps(model, "88930", COL_UPPER, -80.0, yc_b1, -110.0, N_NX, N_UP, "m3_shell_inboard")
    _ps(model, "11477", COL_UPPER, -80.0, yc_b1,  -60.0, N_NX, N_UP, "m3_shell_inboard")
    _ps(model, "15068", COL_UPPER, -80.0, yc_b1, -170.0, N_NX, N_PZ, "m3_shell_inboard")
    _ps(model, "15068", COL_UPPER, -80.0, yc_b1,  -30.0, N_NX, N_NZ, "m3_shell_inboard")
    # p=44..47 (Y=+50..+82): solid DBG wall up to Y=+82.0 cleanly below 18938 (+83.3)!
    _fill_rect(model, -80.0, -60.0, -190.0, -10.0, y_plate(44), COL_UPPER, True,  "m3_shell_inboard", z_strips=True)
    _fill_rect(model, -80.0, -60.0, -190.0, -10.0, y_plate(47), COL_UPPER, False, "m3_shell_inboard", z_strips=True)

    #    - Around 60T Turntable (p=48..68 -> Y=+82..+250): keep X=[-80..-60], Z=[-170..-10] 100% OPEN for 18938 + M4!
    _fill_rect(model, -80.0, -60.0, -190.0, -170.0, y_plate(48), COL_UPPER, False, "m3_shell_inboard", z_strips=True)
    for pb in (49, 54, 59, 64):
        _place_22885_xface(model, -80.0, -1, -190.0, -170.0, pb, COL_CORE, "m3_shell_inboard")
        yc = y_plate(pb) + 20.0
        _ps(model, "3069b", COL_UPPER, -80.0, yc, -180.0, N_NX, N_PZ, "m3_shell_inboard")

    #    - Above turntable (p=69..78 -> Y=+250..+330): mirrors outboard upper barrel crest & shoulder taper cleanly!
    for pb in (69, 74):
        _place_22885_xface(model, -80.0, -1, -190.0, -10.0, pb, COL_CORE, "m3_shell_inboard")
    yc_i69 = y_plate(69) + 20.0  # +270.0
    _ps(model, "15068", COL_UPPER, -80.0, yc_i69, -170.0, N_NX, N_PZ, "m3_shell_inboard")
    _ps(model, "15068", COL_UPPER, -80.0, yc_i69,  -30.0, N_NX, N_NZ, "m3_shell_inboard")
    _ps(model, "3021",  COL_CORE,  -80.0, yc_i69, -120.0, N_NX, N_UP, "m3_shell_inboard")
    _ps(model, "3022",  COL_CORE,  -80.0, yc_i69,  -70.0, N_NX, N_UP, "m3_shell_inboard")
    _ps(model, "3068b", COL_UPPER, -88.0, yc_i69, -130.0, N_NX, N_UP, "m3_shell_inboard")
    _ps(model, "2412b", COL_DARK,  -88.0, yc_i69, -100.0, N_NX, N_PZ, "m3_shell_inboard")
    _ps(model, "3068b", COL_UPPER, -88.0, yc_i69,  -70.0, N_NX, N_UP, "m3_shell_inboard")

    _ps(model, "88930", COL_UPPER, -80.0, yc_top, -110.0, N_NX, N_DN, "m3_shell_inboard")
    _ps(model, "11477", COL_UPPER, -80.0, yc_top,  -60.0, N_NX, N_DN, "m3_shell_inboard")
    _ps(model, "15068", COL_UPPER, -80.0, yc_top, -170.0, N_NX, N_PZ, "m3_shell_inboard")
    _ps(model, "15068", COL_UPPER, -80.0, yc_top,  -30.0, N_NX, N_NZ, "m3_shell_inboard")

    # =========================================================================
    # 5. BILOBED ROOF DECK (p=79 -> Y=+330..+338), CONTINUOUS D-SHAPED EAPS AIR SCOOP
    #    (Y = +338..+370, wide recessed matte-black throat + unbroken curved perimeter lip!)
    #    & SEAMLESS CYLINDRICAL ROTOR NECK (4x 30562, Y = +338..+482)!
    # =========================================================================
    _fill_bilobed_plate(model, 79, COL_UPPER, "m3_chassis", z_strips=True, hole_mast=True, hole_tie_rods=True,
                        include_front_tip=True, include_aft_tip=False, round_front_corners=True)
    # Cap front/rear outer barrel corners with curved 25269 & flush 3070b @ p=79 (Y=+330..+338 — ZERO exposed studs anywhere!)
    for sx in (-1, 1):
        zh_q_fr = N_PZ if sx == 1 else N_PX  # 25269 curved edge on (+X,-Z) for sx=+1, (-X,-Z) for sx=-1!
        zh_q_af = N_NX if sx == 1 else N_NZ  # 25269 curved edge on (+X,+Z) for sx=+1, (-X,+Z) for sx=-1!
        _ps(model, "25269", COL_UPPER, 70.0 * sx, y_plate(79), -200.0, N_UP, zh_q_fr, "m3_intake")
        _ps(model, "3070b", COL_UPPER, 70.0 * sx, y_plate(79), -180.0, N_UP, N_PZ,    "m3_intake")
        _ps(model, "3070b", COL_UPPER, 70.0 * sx, y_plate(79), -100.0, N_UP, N_PZ,    "m3_intake")
        _ps(model, "25269", COL_UPPER, 70.0 * sx, y_plate(79),    0.0, N_UP, zh_q_af, "m3_intake")
    # Inner Neck Floor Lock Ring @ p=80 (Y=+338..+346, strictly inside hollow 30562 R<60) — clear of pushrods & 6536_A!
    _fill_rect(model, -40.0,  20.0, -30.0, -10.0, y_plate(80), COL_UPPER, False, "m3_chassis", z_strips=False)
    # Rotor Mast Collar @ Y_top=+338 (Y=+330..+338, flush inside p=79 pocket -> +13 LDU clear below swashplate!)
    model.place_ldu("4032a", COL_UPPER, 0.0, 338.0, Z_MAST, R_ID, custom_shape="m3_chassis")

    # REAL-PHOTO-CALIBRATED SEAMLESS CIRCULAR OPEN EMPTY EAPS INTAKE (M3 v9 — ZERO ledge staircase, ZERO 90-deg cliff, ZERO bare studs!)
    # 1) Completely EMPTY, 100% studless pitch-black circular cavity floor @ p=80 (Y=+338..+346, strictly inside R<60 of 48092!)
    _ps(model, "3069b", COL_DARK, 0.0, y_plate(80), -200.0, N_UP, N_PZ, "m3_intake")  # 1x2 BLACK smooth tile (X=-20..+20, Z=-210..-190)
    _ps(model, "2431",  COL_DARK, 0.0, y_plate(80), -180.0, N_UP, N_PZ, "m3_intake")  # 1x4 BLACK smooth tile (X=-40..+40, Z=-190..-170)
    _ps(model, "6636",  COL_DARK, 0.0, y_plate(80), -160.0, N_UP, N_PZ, "m3_intake")  # 1x6 BLACK smooth tile (X=-60..+60, Z=-170..-150)
    _ps(model, "6636",  COL_DARK, 0.0, y_plate(80), -140.0, N_UP, N_PZ, "m3_intake")  # 1x6 BLACK smooth tile (X=-60..+60, Z=-150..-130)

    # 2) True Circular Ø160 Studless DBG Cowling Lip sitting DIRECTLY FLUSH on p=79 (Y=+338..+370, ZERO p=80 staircase!)
    #    Each 48092 locks directly onto (±10,-220), (±50,-200), (±70,-160) on p=79, cross-lapping the front tip into 1 rigid chain!
    for quad in ("Q1", "Q2"):
        _place_qtr_cyl(model, "48092", COL_UPPER, -150.0, y_plate(80), quad, "m3_intake")  # Y=+338..+362 directly on p=79!
        _place_qtr_cyl(model, "27507", COL_UPPER, -150.0, y_plate(83), quad, "m3_intake")  # Y=+362..+370 studless circular rim!
    # 3) Solid Curved Studless Aerodynamic Rear Fairing (Z=-150..-110 @ X=±70): blends flush from Y=+370 (27507) smoothly into 30562 PRGB!
    for sx in (-1, 1):
        _ps(model, "3023",  COL_UPPER, 70.0 * sx, y_plate(80), -130.0, N_UP, N_PX, "m3_intake")  # 1x2 plate Y=+338..+346 (Z=-150..-110)
        _ps(model, "3023",  COL_UPPER, 70.0 * sx, y_plate(81), -130.0, N_UP, N_PX, "m3_intake")  # 1x2 plate Y=+346..+354 (Z=-150..-110)
        _ps(model, "3024",  COL_UPPER, 70.0 * sx, y_plate(82), -140.0, N_UP, N_PZ, "m3_intake")  # 1x1 plate Y=+354..+362 filling 11477 high-end step!
        _ps(model, "11477", COL_UPPER, 70.0 * sx, y_plate(82), -130.0, N_UP, N_NZ, "m3_intake")  # 2x1 solid curved slope Y=+354..+370 (high @ -150, low @ -110)!

    # SEAMLESS SMOOTH CYLINDRICAL PRGB GEARBOX NECK (4x 30562 DBG 72, Y=+338..+482 — ZERO brick notches, matches #3, #5, #13!)
    _place_qtr_cyl(model, "30562", COL_UPPER, Z_MAST, y_plate(80), "Q1", "m3_shell_outboard")
    _place_qtr_cyl(model, "30562", COL_UPPER, Z_MAST, y_plate(80), "Q4", "m3_shell_outboard")
    _place_qtr_cyl(model, "30562", COL_UPPER, Z_MAST, y_plate(80), "Q2", "m3_rotor_neck")
    _place_qtr_cyl(model, "30562", COL_UPPER, Z_MAST, y_plate(80), "Q3", "m3_rotor_neck")

    return model


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if "drivetrain" in tag:
        return "m3_drivetrain_prgb_oei"
    if "rotor_ctrl" in tag:
        return "m3_manual_rotor_controls"
    if "rotor_neck" in tag:
        return "m3_cylindrical_rotor_neck"
    if "rotor" in tag:
        return "m3_rotor_head_blades"
    if "spinner" in tag:
        return "m3_monolithic_dome_spinner"
    if "exhaust" in tag:
        return "m3_swept_exhaust_tailcone"
    if "intake" in tag:
        return "m3_eaps_intake_scoop"
    if "outboard" in tag:
        return "m3_shell_outboard"
    if "inboard" in tag:
        return "m3_shell_inboard_barrel"
    return "m3_structural_chassis"


def verify_360_true_mesh_clearances(
    y_sw_0: float = 384.0,
    y_hub: float = 540.0,
    y_sk: float = 564.0,
    ball_y: float = 65.0,
    d_horn: float = 47.0,
    phase0: float = 25.0,
    skirt_phase0: float = 109.0,
) -> dict:
    """EXACT true-mesh 360-deg rubbing audit across Neutral, High Collective (+6), Cyclic (P+6/R+4) & Combined:
      1) 2739a.dat (32005a) radial air gap inside 30562.dat inner bore (R_in=60.00, Y<=486.0)
      2) Rotating spinner skirt bottom Y vs stationary 30562.dat top studs (Y=486.00)
      3) Rotating controls (32005a + 6628 + 32524 + 22961) vs spinner panels (3710 + 3022 + 2431 + 85984 + 6541)
      4) Pitch link (32005a) vs blade carrier (32524) across full 360-deg spin!
    """
    import zipfile
    import numpy as np

    zf = zipfile.ZipFile("/home/antigravity/.ldraw/complete.zip", "r")
    zidx = {}
    for nm in zf.namelist():
        low = nm.lower()
        for pfx in ("ldraw/parts/", "ldraw/p/", "ldraw/parts/s/", "ldraw/p/48/"):
            if low.startswith(pfx):
                rel = low[len(pfx):]
                if rel not in zidx:
                    zidx[rel] = nm

    _tri_cache = {}
    def _tris(dat_name, M=None, t=None, depth=0):
        if depth == 0 and M is None and t is None and dat_name in _tri_cache:
            return _tri_cache[dat_name]
        if M is None:
            M = np.eye(3)
        if t is None:
            t = np.zeros(3)
        if depth > 6:
            return []
        key = dat_name.replace("\\", "/").lower()
        if key not in zidx:
            if key.startswith("s/") and key[2:] in zidx:
                key = key[2:]
            elif ("s/" + key) in zidx:
                key = "s/" + key
            else:
                return []
        out = []
        for ln in zf.read(zidx[key]).decode("latin1").splitlines():
            s = ln.strip()
            if not s:
                continue
            tk = s.split()
            if tk[0] == "1" and len(tk) >= 15:
                p = np.array([float(tk[2]), float(tk[3]), float(tk[4])])
                R = np.array([[float(tk[5]), float(tk[6]), float(tk[7])],
                              [float(tk[8]), float(tk[9]), float(tk[10])],
                              [float(tk[11]), float(tk[12]), float(tk[13])]])
                out.extend(_tris(" ".join(tk[14:]), M @ R, t + M @ p, depth + 1))
            elif tk[0] == "3":
                v = [t + M @ np.array([float(tk[2+3*i]), float(tk[3+3*i]), float(tk[4+3*i])]) for i in range(3)]
                out.append(v)
            elif tk[0] == "4":
                v = [t + M @ np.array([float(tk[2+3*i]), float(tk[3+3*i]), float(tk[4+3*i])]) for i in range(4)]
                out.append([v[0], v[1], v[2]])
                out.append([v[0], v[2], v[3]])
        if depth == 0 and np.allclose(M, np.eye(3)) and np.allclose(t, 0.0):
            arr = np.array(out, dtype=np.float32)
            _tri_cache[dat_name] = arr
            return arr
        return out

    def _cloud(dat_name):
        tr = _tris(dat_name)
        pts = np.concatenate([tr[:, 0], tr[:, 1], tr[:, 2], tr.mean(axis=1)], axis=0)
        q = np.round(pts * 2.0).astype(np.int32)
        _, idx = np.unique(q, axis=0, return_index=True)
        return pts[idx]

    def _min_dist(A, B, pad=12.0):
        # Fast AABB pre-filter + chunked L2 distance (zero scipy dependency)
        lo = np.maximum(A.min(axis=0), B.min(axis=0)) - pad
        hi = np.minimum(A.max(axis=0), B.max(axis=0)) + pad
        if np.any(lo > hi):
            # Fallback full-cloud min
            a_sub, b_sub = A, B
        else:
            mA = np.all((A >= lo) & (A <= hi), axis=1)
            mB = np.all((B >= lo) & (B <= hi), axis=1)
            a_sub = A[mA] if np.any(mA) else A
            b_sub = B[mB] if np.any(mB) else B
        best_sq = 1e18
        for i in range(0, len(a_sub), 64):
            d = a_sub[i:i+64, None, :] - b_sub[None, :, :]
            d2 = float(np.sum(d * d, axis=-1).min())
            if d2 < best_sq:
                best_sq = d2
        return math.sqrt(best_sq)

    tris_link = _tris("2739a.dat")
    ea = np.concatenate([tris_link[:, 0], tris_link[:, 1], tris_link[:, 2]], axis=0)
    eb = np.concatenate([tris_link[:, 1], tris_link[:, 2], tris_link[:, 0]], axis=0)
    c_link  = _cloud("2739a.dat")
    c_6628  = _cloud("6628.dat")
    c_32524 = _cloud("32524.dat")
    c_3710  = _cloud("3710.dat")
    c_3022  = _cloud("3022.dat")
    c_2431  = _cloud("2431.dat")
    c_85984 = _cloud("85984.dat")
    c_6541  = _cloud("6541.dat")

    def _xform(cloud, R_flat, x, y, z):
        R_np = np.array(R_flat, dtype=np.float32).reshape(3, 3)
        return np.array([x, -y, z], dtype=np.float32) + cloud @ R_np.T

    balls_local = [(20.0, ball_y, 20.0), (-20.0, ball_y, -20.0), (-20.0, ball_y, 20.0)]
    e_up_ld = (0.0, -1.0, 0.0)
    e_dn_ld = (0.0,  1.0, 0.0)

    # Check 30562 top studs max Y vs spinner skirt bottom Y
    # 30562 top body sits at Y=482.0, top studs extend +4.0 LDU up to Y=486.00
    y_30562_studs = 486.0
    y_spin_bot = (y_sk - 34.0) - 40.0  # 3710 vertical centered at y_sk-34 (530.0) spans -40..+40 -> 490.0..570.0
    stud_gap = y_spin_bot - y_30562_studs

    worst_r_360 = 0.0
    worst_r_p0 = 0.0
    min_ctrl_spin = 1e9
    min_link_carr = 1e9
    poses = (
        (0.0, 0.0, 0.0),
        (6.0, 0.0, 0.0),
        (0.0, 6.0, 4.0),
        (4.0, 6.0, 4.0),
    )
    for coll, pdeg, rdeg in poses:
        y_sw = y_sw_0 + coll
        R_sw = mat_mul(rot_z_ldraw(rdeg), rot_x_ldraw(pdeg))
        hub_ctr = (0.0, y_hub, Z_MAST)
        for ph in sorted(set(list(range(0, 360, 15)) + [int(phase0)])):
            dph = ph - phase0
            R_sw_rot = mat_mul(R_sw, rot_y(dph))
            # Build spinner panel cloud at this azimuth (all 3 skirt sectors)
            spin_pts = []
            for k_s in range(3):
                ang_s = math.radians(k_s * 120.0 + skirt_phase0 + dph)
                cs, ss = math.cos(ang_s), math.sin(ang_s)
                e_rad_s = (ss, 0.0, cs)
                e_tan_s = (cs, 0.0, -ss)
                R_6541_S  = orient_axes(e_tan_s, (-e_rad_s[0], -e_rad_s[1], -e_rad_s[2]), e_dn_ld)
                R_PL_V    = orient_axes(e_up_ld, (-e_rad_s[0], -e_rad_s[1], -e_rad_s[2]), e_tan_s)
                R_PL_T    = orient_axes(e_tan_s, (-e_rad_s[0], -e_rad_s[1], -e_rad_s[2]), e_dn_ld)
                R_85984_R = orient_axes(e_up_ld, (-e_rad_s[0], -e_rad_s[1], -e_rad_s[2]), (-e_tan_s[0], -e_tan_s[1], -e_tan_s[2]))
                spin_pts.append(_xform(c_6541,  R_6541_S,  50.0 * ss, y_sk - 44.0, Z_MAST + 50.0 * cs))
                spin_pts.append(_xform(c_3710,  R_PL_V,    58.0 * ss, y_sk - 34.0, Z_MAST + 58.0 * cs))
                spin_pts.append(_xform(c_3022,  R_PL_T,    66.0 * ss + 10.0 * cs, y_sk - 54.0, Z_MAST + 66.0 * cs - 10.0 * ss))
                spin_pts.append(_xform(c_3022,  R_PL_T,    66.0 * ss + 10.0 * cs, y_sk - 14.0, Z_MAST + 66.0 * cs - 10.0 * ss))
                spin_pts.append(_xform(c_3710,  R_PL_V,    74.0 * ss, y_sk - 34.0, Z_MAST + 74.0 * cs))
                spin_pts.append(_xform(c_2431,  R_PL_V,    82.0 * ss, y_sk - 34.0, Z_MAST + 82.0 * cs))
                spin_pts.append(_xform(c_85984, R_85984_R, 66.0 * ss + 20.0 * cs, y_sk - 54.0, Z_MAST + 66.0 * cs - 20.0 * ss))
                spin_pts.append(_xform(c_85984, R_85984_R, 66.0 * ss + 20.0 * cs, y_sk - 14.0, Z_MAST + 66.0 * cs - 20.0 * ss))
            spin_cloud = np.concatenate(spin_pts, axis=0)

            for kb in range(3):
                wx, wy, wz = apply_ldraw_rot_math(R_sw_rot, *balls_local[kb])
                sw_w = (wx, y_sw + wy, Z_MAST + wz)
                ang = math.radians(kb * 120.0 + ph)
                ca, sa = math.cos(ang), math.sin(ang)
                th_rad, p_horn = solve_pitch_ik(sw_w, hub_ctr, (sa, 0.0, ca), (ca, 0.0, -sa), 40.0, d_horn, 100.0)
                ct, st = math.cos(th_rad), math.sin(th_rad)
                e_rad_ld = (sa, 0.0, ca)
                e_tan_ld = (ct * ca, -st, -ct * sa)
                e_dn_b   = (st * ca,  ct, -st * sa)

                R_lnk = link_orient_from_to(sw_w, p_horn)
                R_np = np.array(R_lnk).reshape(3, 3)
                p_ld = np.array([sw_w[0], -sw_w[1], sw_w[2]])
                A = p_ld + ea @ R_np.T
                B = p_ld + eb @ R_np.T
                yA, yB = -A[:, 1], -B[:, 1]
                rm = 0.0
                mA = (yA <= 486.0) & (yA >= 338.0)
                if np.any(mA):
                    rm = max(rm, float(np.hypot(A[mA, 0], A[mA, 2] - Z_MAST).max()))
                cross = ((yA <= 486.0) & (yB > 486.0)) | ((yB <= 486.0) & (yA > 486.0))
                if np.any(cross):
                    t = (486.0 - yA[cross]) / (yB[cross] - yA[cross])
                    P = A[cross] + t[:, None] * (B[cross] - A[cross])
                    rm = max(rm, float(np.hypot(P[:, 0], P[:, 2] - Z_MAST).max()))
                worst_r_360 = max(worst_r_360, rm)
                if ph == int(phase0):
                    worst_r_p0 = max(worst_r_p0, rm)

                # True-mesh distance: controls (32005a + 6628 + 32524) vs spinner panels AND 32005a vs 32524
                lnk_pts = _xform(c_link, R_lnk, sw_w[0], sw_w[1], sw_w[2])
                R_6628_T = orient_axes((-e_tan_ld[0], -e_tan_ld[1], -e_tan_ld[2]), e_rad_ld, e_dn_b)
                h_pts = _xform(c_6628, R_6628_T,
                               40.0 * sa + (d_horn - 10.0) * ct * ca,
                               y_hub + (d_horn - 10.0) * st,
                               Z_MAST + 40.0 * ca - (d_horn - 10.0) * ct * sa)
                R_CARR = orient_axes(e_dn_b, e_tan_ld, e_rad_ld)
                carr_pts = _xform(c_32524, R_CARR,
                                  100.0 * sa + 20.0 * ct * ca,
                                  y_hub + 20.0 * st,
                                  Z_MAST + 100.0 * ca - 20.0 * ct * sa)
                ctrl_pts = np.concatenate([lnk_pts, h_pts, carr_pts], axis=0)
                d_cs = _min_dist(ctrl_pts, spin_cloud)
                if d_cs < min_ctrl_spin:
                    min_ctrl_spin = d_cs
                d_lc = _min_dist(lnk_pts, carr_pts)
                if d_lc < min_link_carr:
                    min_link_carr = d_lc

    return {
        "neck_gap_p0": 60.0 - worst_r_p0,
        "neck_gap_360": 60.0 - worst_r_360,
        "stud_gap": stud_gap,
        "ctrl_vs_spinner_360": min_ctrl_spin,
        "link_vs_carrier_360": min_link_carr,
    }


def main():
    model = build_m3_nacelle(0.0, 0.0, 0.0)

    submodel_defs = [
        ("m3_structural_chassis",     "Bilobed Monocoque Floor/Roof Decks & 4032a Tie-Rod Hubs"),
        ("m3_swept_exhaust_tailcone", "Continuous Swept LBG Exhaust Tailcone (93606 + 43710/43711) & IR Nozzle"),
        ("m3_drivetrain_prgb_oei",    "Control+ Large 22169 + Automatic OEI Freewheel + ICDS Bevel + PRGB 3:1 + 60T Turntable"),
        ("m3_manual_rotor_controls",  "Compact Manual Collective (YELLOW) & Cyclic (RED) Controls, Pushrods, 53585+99009/99010 Swashplate & 3x 32005a Pitch Links"),
        ("m3_cylindrical_rotor_neck", "Seamless Ø160 Cylindrical Rotor Neck (4x 30562 Corner-Round Panels)"),
        ("m3_rotor_head_blades",      "Coupled Mast (3708+6538b+3705), 57585 120-deg Feathering Rotor Head & 3x Solid 31L Feathering Blades (99013p02)"),
        ("m3_monolithic_dome_spinner","Zero-Rub Enclosed Ø160 Matte-Black Bullet Spinner + 3x 120-deg Cylindrical Lateral Skirt Panels"),
        ("m3_eaps_intake_scoop",      "Faired Circular Ø160 Empty Black EAPS Intake (48092 + 27507 + 11477 + 25269)"),
        ("m3_shell_inboard_barrel",   "Double-Curved Barrel Front/Aft/Inboard Shell with 60T Cutout & Recessed Rear Control Bay"),
        ("m3_shell_outboard",         "Removable Cutaway Outboard Double-Curved Barrel Flank & Avionics Vents"),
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
            "title": "V-22 Osprey M3 v10.3 — Zero-Rub 360-deg Enclosed Ø160 Spinner & Manual Collective/Cyclic Nacelle",
            "scale": "1:17.03",
            "tilt_axis_y": Y_TILT,
            "tilt_axis_z": Z_LAY,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M3 v10.3 Neutral 0/0/0) ===")
    ja = audit_mechanical_joints(model)
    print(f"M3 v10.3 (Neutral) Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:20])
    if ja["zero_joint_parts"]:
        print("  ZERO-JOINT SAMPLE:", ja["zero_joint_parts"][:20])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M3 v10.3 Neutral must be 100% 1 rigid mechanical chain!"

    for label, cl, pt, rl, fname in (
        ("M3 v10.3 High Collective (+6 LDU / +18 deg)",   6.0, 0.0, 0.0, "v22_m3_nacelle_collective.ldr"),
        ("M3 v10.3 Cyclic Tilt (Pitch +6 / Roll +4 deg)", 0.0, 6.0, 4.0, "v22_m3_nacelle_cyclic.ldr"),
    ):
        mp = build_m3_nacelle(cl, pt, rl)
        obb = audit_technic_obb_collisions(mp)
        jap = audit_mechanical_joints(mp)
        print(f"=== KINEMATIC POSE AUDIT: {label} ===")
        print(f"  OBB overlaps={len(obb)}, rigid={jap['largest_component_size']}/{jap['total_parts']}, "
              f"comps={jap['num_components']}, floating={len(jap['floating_parts'])}, zero_joint={len(jap['zero_joint_parts'])}")
        for o in obb[:10]:
            print("    OBB:", o)
        mp.export_ldraw(os.path.join(out_dir, fname))
        assert len(obb) == 0, f"{label} has {len(obb)} OBB collisions!"
        assert jap["num_components"] == 1 and len(jap["floating_parts"]) == 0 and len(jap["zero_joint_parts"]) == 0, \
            f"{label} mechanical joint audit failed!"

    clr = verify_360_true_mesh_clearances()
    print("=== TRUE-MESH 360-DEG ZERO-RUB AUDIT (24 AZIMUTHS x 4 POSES) ===")
    print(f"  Spinner bottom vs 30562 top studs (486.0) : {clr['stud_gap']:+.2f} LDU ({clr['stud_gap'] * 0.4:+.2f} mm)")
    print(f"  2739a vs 30562 bore (phase=25, 4 poses)   : {clr['neck_gap_p0']:+.2f} LDU ({clr['neck_gap_p0'] * 0.4:+.2f} mm)")
    print(f"  2739a vs 30562 bore (FULL 360 x 4 poses)  : {clr['neck_gap_360']:+.2f} LDU ({clr['neck_gap_360'] * 0.4:+.2f} mm)")
    print(f"  Controls vs spinner panels (360 x 4 poses): {clr['ctrl_vs_spinner_360']:+.2f} LDU ({clr['ctrl_vs_spinner_360'] * 0.4:+.2f} mm)")
    print(f"  32005a vs 32524 carrier   (360 x 4 poses) : {clr['link_vs_carrier_360']:+.2f} LDU ({clr['link_vs_carrier_360'] * 0.4:+.2f} mm)")
    assert clr["stud_gap"] >= 3.0, f"Spinner skirt vs 30562 studs gap too small: {clr['stud_gap']:.2f} LDU!"
    assert clr["neck_gap_360"] >= 3.5, f"Pitch-link vs 30562 bore gap too small: {clr['neck_gap_360']:.2f} LDU!"
    assert clr["ctrl_vs_spinner_360"] >= 4.0, f"Controls vs spinner true-mesh gap too small: {clr['ctrl_vs_spinner_360']:.2f} LDU!"
    assert clr["link_vs_carrier_360"] >= 5.0, f"32005a vs 32524 true-mesh gap too small: {clr['link_vs_carrier_360']:.2f} LDU!"
    print("M3 v10.3 STRICT 0/0/0 + 100% RIGID CHAIN + FULL 360-DEG TRUE-MESH ZERO-RUB GATE PASSED!")


if __name__ == "__main__":
    main()
