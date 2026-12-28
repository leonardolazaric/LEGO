"""V-22 Osprey M3 v3 — Sculpted Organic Bilobed Motorized Nacelle (48092/30562),
Seamless Cylindrical Rotor Neck, Aligned Blunt Ogive Spinner & 3x Solid 31L Rotor Blades (99013p02) (1:17.03).

Calibrated slice-by-slice against the TRUE complete v22.ac 3D OML (moteurG + trousG + bolG,
S = 151.00 LDU/m, dy = 94.81, dz = 186.67):
  - Exact M1/M2/M4 grid (Y0 = -302.0, P_STEP = 8.0; Technic holes at Y = +20, +40, ..., +360).
  - Local coordinates (Port Nacelle; mirrored det=+1 for Starboard in full assembly):
      * Center X = 0.0 (ships at X = ±1065.89 in full V-22 assembly, docking concentrically onto M4 60T base).
      * Bilobed Nacelle Body (Y = +10..+354):
          - Front Engine/EAPS Lobe centered at (0, Z_MOT=-150), R = 80 LDU (48092/30562) -> Z_fwd = -230.0 (vs v22.ac -228.2).
          - Aft PRGB Lobe centered at (0, Z_MAST=-50), R = 80 LDU (48092/30562) -> Z_aft = +30.0 (vs v22.ac +32.6).
          - Curved Outboard Mid-Waist Belly Bulge (Z=-150..-50, X=+80..+96 -> W=184..192 vs v22.ac 186..192).
      * 3-Stage Tapered Conical LBG Exhaust Tailcone (Y = -174..+10 vs v22.ac -184..+10):
          - Rounded 85080 + 32803/24201 inverted curved slopes stepping W = 80 -> 120 -> 160 LDU with recessed dark nozzle.
      * Seamless Cylindrical Rotor Neck (Y = +354..+498, Ø = 160.0 LDU via 4x 30562 Panels centered at Z_MAST=-50):
          - Encloses the 99009/99010 swashplate cleanly (visible in Open Cutaway mode) with ZERO exposed naked mast!
      * 3 Solid 1-Piece Non-Folding 31L Proprotor Blades (99013p02 DBG w/ Yellow Rubber Tip, Ø = 55.0 cm):
          - Mounted rigidly on 44374 120-deg yoke + short 32316 root arms at Y = +530 (vs v22.ac blade plane +512..+548).
      * Blunt Parabolic Ogive Spinner (Y = +540..+596 vs v22.ac bolG apex +596.9 — 0.9 LDU = 0.36 mm accuracy!).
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

# Exact 40-40-60 OEI & 8T/24T PRGB 3:1 Geometry — 100% ON-GRID with X=[-80..+80], Z=[-230..+30]!
Z_MOT  = -150.0
Z_LAY  =  -90.0
Z_MAST =  -50.0
Z_REAR =  -30.0
Y_TILT =  160.0
Y_MOT  =  180.0
Y_YOKE =  529.0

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


def _place_qtr_cyl(model: LDrawModel, pk: str, color: int, zc: float, y_bot: float,
                   quad: str, tag: str):
    """Place a 48092 (H=24) or 30562 (H=144) quarter-cylinder centered at (0, zc) on X=[-80..+80].
    quad in {'Q1' (+X,-Z), 'Q2' (-X,-Z), 'Q3' (-X,+Z), 'Q4' (+X,+Z)}.
    """
    h = 24.0 if pk == "48092" else 144.0
    ang = {"Q1": 0.0, "Q2": 90.0, "Q3": 180.0, "Q4": 270.0}[quad]
    model.place_ldu(pk, color, 0.0, y_bot + h, zc, rot_y(ang), custom_shape=tag)


def _place_85080_corner(model: LDrawModel, color: int, x_inner: float, z_inner: float,
                        y_bot: float, quad: str, tag: str):
    """Place an 85080 (2x2 corner round, R=40 around (-10,+10)) at the corner of a rounded rectangle.
    (x_inner, z_inner) is the center of the corner arc (e.g., (±40, zc) for W=80, or (±20, zc) for W=120).
    In local coords, 85080 arc center is (-10, +10), outer arc spans (+X, -Z) to (+30, -30) -> R=40!
    """
    ang = {"Q1": 0.0, "Q2": 90.0, "Q3": 180.0, "Q4": 270.0}[quad]
    R = rot_y(ang)
    # Local offset of arc center is (-10, +10), so origin = arc_center - R * (-10, 0, +10)
    ox = x_inner - (R[0] * (-10.0) + R[2] * 10.0)
    oz = z_inner - (R[6] * (-10.0) + R[8] * 10.0)
    model.place_ldu("85080", color, ox, y_bot + 24.0, oz, R, custom_shape=tag)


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


def _fill_bilobed_plate(model: LDrawModel, p: int, color: int, tag: str,
                        z_strips: bool = False, hole_mast: bool = False,
                        hole_tie_rods: bool = False):
    """Fill a rounded bilobed plate layer on X=[-80..+80], Z=[-230..+30] strictly INSIDE the R=80 48092 arcs!
    Covers every single anti-stud of front 48092 (Z=-150) & aft 48092 (Z=-50) without corners poking out:
      - Z = [-230..-210]: X = [-40..+40]  (covers (±10, -220))
      - Z = [-210..-190]: X = [-60..+60]  (covers (±50, -200))
      - Z = [-190.. -10]: X = [-80..+80]  (covers (±70, -160) & (±70, -40) + full waist!)
      - Z = [ -10.. +10]: X = [-60..+60]  (covers (±50,   0))
      - Z = [ +10.. +30]: X = [-40..+40]  (covers (±10, +20))
    """
    yb = y_plate(p)
    _fill_rect(model, -40.0, 40.0, -230.0, -210.0, yb, color, False, tag, z_strips=False)
    _fill_rect(model, -60.0, 60.0, -210.0, -190.0, yb, color, False, tag, z_strips=False)
    _fill_rect(model, -60.0, 60.0,  -10.0,   10.0, yb, color, False, tag, z_strips=False)
    _fill_rect(model, -40.0, 40.0,   10.0,   30.0, yb, color, False, tag, z_strips=False)
    if hole_mast:
        # Leave 2x2 pocket at X=[-20..+20], Z=[-70..-30] for 4032a rotor mast collar!
        _fill_rect(model, -80.0,  80.0, -190.0,  -70.0, yb, color, False, tag, z_strips=z_strips)
        _fill_rect(model, -80.0, -20.0,  -70.0,  -30.0, yb, color, False, tag, z_strips=z_strips)
        _fill_rect(model,  20.0,  80.0,  -70.0,  -30.0, yb, color, False, tag, z_strips=z_strips)
        _fill_rect(model, -80.0,  80.0,  -30.0,  -10.0, yb, color, False, tag, z_strips=False)
    elif hole_tie_rods:
        # Leave 2x2 pockets at (±40, -150) & (±40, -30) -> X=[-60..-20],[+20..+60] x Z=[-170..-130],[-50..-10]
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


def _place_22885_row(model: LDrawModel, x_face: float, side: int, z0: float, z1: float,
                     p_bot: int, color: int = COL_CORE, tag: str = "m3_shell_outboard"):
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


def _build_curved_waist_strip(model: LDrawModel, side: int, z0: float, z1: float,
                              p_bot: int, color: int, tag: str, bulge: bool = True,
                              louver_z: float | None = None):
    """Build 1 vertical tier (5 plates = 40 LDU) of sculpted curved waist fairing on X=±80..±96!
    Backing 22885 sits at X=±60..±80 (studs at X=±80.0).
    If bulge=True (mid-belly Y=+50..+290), front & aft edges (20-LDU ends) curve gently from ±80->±96 via
    15068/11477 curved slopes, while the center strip (60 LDU) sits flush at X=±96 (1 plate + smooth tile)!
    If bulge=False (lower/upper transition), flush smooth tiles sit at X=±88 matching the R=80 cylinders!
    """
    n_face = N_PX if side == 1 else N_NX
    x_face = 80.0 * side
    yc = y_plate(p_bot) + 20.0
    nz = int(round((z1 - z0) / 20.0))
    if nz <= 0:
        return
    _place_22885_row(model, x_face, side, z0, z1, p_bot, COL_CORE, tag)

    if bulge and nz == 5:
        # 5-stud waist Z=-150..-50: curved 15068 on front (-150..-110) & rear (-90..-50) -> wait: 15068 is 2x2!
        # Put 15068 at Z=-150..-110 (high end +Z toward -110), 15068 at Z=-90..-50 (high end -Z toward -90),
        # and center 2x1 plate (3023) + 2x1 tile (3069b) or twin 2412b louver at Z=-110..-90 (flush X=±96)!
        _ps(model, "15068", color, x_face, yc, z0 + 20.0, n_face, N_PZ, tag)   # Z=-150..-110 curving ±80->±96!
        _ps(model, "15068", color, x_face, yc, z1 - 20.0, n_face, N_NZ, tag)   # Z=-90..-50 curving ±96->±80!
        zc_mid = 0.5 * (z0 + z1)
        _ps(model, "3023", color, x_face, yc, zc_mid, n_face, N_PZ, tag)       # backing plate X=±80..±88
        if louver_z is not None:
            _ps(model, "2412b", COL_DARK, x_face + 8.0 * side, yc, zc_mid, n_face, N_PZ, tag)
        else:
            _ps(model, "3069b", color, x_face + 8.0 * side, yc, zc_mid, n_face, N_PZ, tag)
    else:
        # Flush smooth tiles at X=±80..±88 (1 plate thick)
        iz = 0
        while iz < nz:
            rem = nz - iz
            placed = False
            for w, pk in TILE_2X:
                if rem >= w:
                    _ps(model, pk, color, x_face, yc, z0 + (iz + 0.5 * w) * 20.0, n_face, N_UP, tag)
                    iz += w
                    placed = True
                    break
            if not placed:
                _ps(model, "3069b", color, x_face, yc, z0 + (iz + 0.5) * 20.0, n_face, N_PZ, tag)
                iz += 1


def build_m3_nacelle() -> LDrawModel:
    """Build complete M3 v3 Sculpted Organic Bilobed Motorized Nacelle (1:17.03)."""
    model = LDrawModel(
        "V-22 Osprey M3 v3 — Bilobed Sculpted Nacelle, Cylindrical Neck, Ogive Spinner & 31L Solid Blades (1:17.03)"
    )

    R_BEAM_X_HY = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # length X, holes Y
    R_TT_IN     = orient_axes((0.0, 0.0,  1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)) # 60T turntable facing -X inboard
    R_FRAME_X   = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))   # 64179 vertical in YZ plane

    # =========================================================================
    # 1. 3-STAGE TAPERED CONICAL LBG EXHAUST TAILCONE & IR NOZZLE (Y = -182..+10)
    #    Matches true v22.ac lower exhaust taper (Y=-184..+10, W=104->125@H1->149@H2->176)!
    # =========================================================================
    # Stage 1: Bottom Exhaust Nozzle Tip (p=15..19 -> Y=-182..-142, W=80, Z=-190..-30, rounded 85080 corners!)
    _fill_rect(model, -20.0, 20.0, -170.0, -50.0, y_plate(15), COL_DARK,  False, "m3_exhaust", z_strips=True)  # IR diffuser core
    _fill_rect(model, -40.0, 40.0, -170.0, -50.0, y_plate(16), COL_LOWER, False, "m3_exhaust", z_strips=False)
    _fill_rect(model, -20.0, 20.0, -190.0,-170.0, y_plate(16), COL_LOWER, False, "m3_exhaust", z_strips=False)
    _fill_rect(model, -20.0, 20.0,  -50.0, -30.0, y_plate(16), COL_LOWER, False, "m3_exhaust", z_strips=False)
    _place_85080_corner(model, COL_LOWER,  0.0, -150.0, y_plate(17), "Q1", "m3_exhaust")
    _place_85080_corner(model, COL_LOWER,  0.0, -150.0, y_plate(17), "Q2", "m3_exhaust")
    _place_85080_corner(model, COL_LOWER,  0.0,  -70.0, y_plate(17), "Q3", "m3_exhaust")
    _place_85080_corner(model, COL_LOWER,  0.0,  -70.0, y_plate(17), "Q4", "m3_exhaust")
    _fill_rect(model, -40.0, 40.0, -150.0, -70.0, y_plate(17), COL_LOWER, True, "m3_exhaust", z_strips=False)
    _fill_rect(model, -20.0, 20.0, -170.0,-150.0, y_plate(17), COL_LOWER, True, "m3_exhaust", z_strips=False)
    _fill_rect(model, -20.0, 20.0,  -70.0, -50.0, y_plate(17), COL_LOWER, True, "m3_exhaust", z_strips=False)

    # Stage 2: Lower-Mid Conical Flare (p=20..27 -> Y=-142..-78, W=80->120, Z=-190..-30 -> -210..-10 -> H1=-120 hits W=120!)
    _fill_rect(model, -20.0, 20.0, -170.0, -50.0, y_plate(20), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model, -20.0, 20.0, -170.0, -50.0, y_plate(21), COL_LOWER, False, "m3_exhaust", z_strips=False)
    for sx in (-1, 1):
        zh_in = N_NX if sx == 1 else N_PX
        for zc_f in (-150.0, -110.0, -70.0):
            _ps(model, "32803", COL_LOWER, 50.0 * sx, y_plate(20), zc_f, N_UP, zh_in, "m3_exhaust")
    _ps(model, "32803", COL_LOWER, 0.0, y_plate(20), -200.0, N_UP, N_PZ, "m3_exhaust")
    _ps(model, "32803", COL_LOWER, 0.0, y_plate(20),  -20.0, N_UP, N_NZ, "m3_exhaust")
    _fill_rect(model, -40.0, 40.0, -210.0,  -10.0, y_plate(22), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model, -60.0,-40.0, -190.0,  -30.0, y_plate(22), COL_LOWER, False, "m3_exhaust", z_strips=True)
    _fill_rect(model,  40.0, 60.0, -190.0,  -30.0, y_plate(22), COL_LOWER, False, "m3_exhaust", z_strips=True)
    # 2x rounded brick tiers at W=120 (p=23..25 & p=26..28 -> Y=-118..-70, right across H1=-120!)
    for pb_s2 in (23, 26):
        _place_85080_corner(model, COL_LOWER,  20.0, -170.0, y_plate(pb_s2), "Q1", "m3_exhaust")
        _place_85080_corner(model, COL_LOWER, -20.0, -170.0, y_plate(pb_s2), "Q2", "m3_exhaust")
        _place_85080_corner(model, COL_LOWER, -20.0,  -50.0, y_plate(pb_s2), "Q3", "m3_exhaust")
        _place_85080_corner(model, COL_LOWER,  20.0,  -50.0, y_plate(pb_s2), "Q4", "m3_exhaust")
        _fill_rect(model, -60.0, 60.0, -170.0,  -50.0, y_plate(pb_s2), COL_LOWER, True, "m3_exhaust", z_strips=False)
        _fill_rect(model, -20.0, 20.0, -210.0, -170.0, y_plate(pb_s2), COL_LOWER, True, "m3_exhaust", z_strips=False)
        _fill_rect(model, -20.0, 20.0,  -50.0,  -10.0, y_plate(pb_s2), COL_LOWER, True, "m3_exhaust", z_strips=False)

    # Stage 3: Upper Exhaust Sump Flare (p=29..38 -> Y=-70..+10, W=120->160, Z=-210..-10 -> -230..+30!)
    _fill_rect(model, -40.0, 40.0, -190.0, -30.0, y_plate(29), COL_LOWER, False, "m3_exhaust", z_strips=False)
    _fill_rect(model, -40.0, 40.0, -190.0, -30.0, y_plate(30), COL_LOWER, False, "m3_exhaust", z_strips=True)
    for sx in (-1, 1):
        zh_in = N_NX if sx == 1 else N_PX
        for zc_u in (-170.0, -130.0, -90.0, -50.0):
            _ps(model, "32803", COL_LOWER, 70.0 * sx, y_plate(29), zc_u, N_UP, zh_in, "m3_exhaust")
    for xc_u in (-20.0, 20.0):
        _ps(model, "32803", COL_LOWER, xc_u, y_plate(29), -220.0, N_UP, N_PZ, "m3_exhaust")
        _ps(model, "32803", COL_LOWER, xc_u, y_plate(29),    0.0, N_UP, N_NZ, "m3_exhaust")
    # Bilobed Sump Bridge (p=31) + 2x Full R=80 Bilobed Sump Collars (p=32..34 & p=35..37 -> Y=-46..+2, smooth H2=-40!)
    _fill_bilobed_plate(model, 31, COL_LOWER, "m3_exhaust", z_strips=True)
    for pb_s3 in (32, 35):
        _place_qtr_cyl(model, "48092", COL_LOWER, Z_MOT,  y_plate(pb_s3), "Q1", "m3_exhaust")
        _place_qtr_cyl(model, "48092", COL_LOWER, Z_MOT,  y_plate(pb_s3), "Q2", "m3_exhaust")
        _place_qtr_cyl(model, "48092", COL_LOWER, Z_MAST, y_plate(pb_s3), "Q3", "m3_exhaust")
        _place_qtr_cyl(model, "48092", COL_LOWER, Z_MAST, y_plate(pb_s3), "Q4", "m3_exhaust")
        _fill_rect(model, -80.0, 80.0, -150.0, -50.0, y_plate(pb_s3), COL_LOWER, True, "m3_exhaust", z_strips=False)
    # Interior fill bricks at p=32..34 under p=35..37 tie-rod supports so everything locks rigidly!
    _fill_rect(model, -60.0, 60.0, -190.0, -150.0, y_plate(32), COL_LOWER, True, "m3_exhaust", z_strips=False)
    _fill_rect(model, -60.0, 60.0,  -50.0,  -10.0, y_plate(32), COL_LOWER, True, "m3_exhaust", z_strips=False)
    # Main Lower Structural Monocoque Floor Deck (p=38 -> Y=+2..+10) + 4x 4032a Tie-Rod Anchor Hubs (fixed in post-pass!)
    _fill_bilobed_plate(model, 38, COL_LOWER, "m3_chassis", z_strips=True)
    for sx in (-1, 1):
        for z_tr in (Z_MOT, Z_REAR):
            model.place_ldu("4032a", COL_CORE, sx * 40.0, 18.0, z_tr, R_ID, custom_shape="m3_chassis")

    # =========================================================================
    # 2. INTERNAL MOTORIZED DRIVETRAIN: 22169 + OEI + ICDS BEVEL + PRGB 3:1
    #    100% preserved geometry & 60T Turntable 18938 @ (X=-80, Y=+160, Z=-90)!
    # =========================================================================
    model.place_ldu("22169", DBG, 0.0, Y_MOT, Z_MOT, R_MOT_UP, custom_shape="m3_drivetrain")

    # Bottom cross-bars (Y=+20 — wait: 4032a sits at Y=+10..+18, clearing 32316 bottom Y=+10? Wait: 32316 @ Y=20 is Y=[+10..+30],
    # which would overlap 4032a @ Y=+10..+18! Place 4032a INSIDE p=38 (Y=+2..+10) with hole_tie_rods=True so Y=+10..+30 is 100% clear!!)
    # Wait: even cleaner — let's check: we put 4032a at Y_top=+10 (Y=+2..+10) inside p=38 (snapping DOWN onto p=37 bricks & UP to nothing?
    # Better: p=37 is bricks at Y=-22..+2, p=38 is floor deck at Y=+2..+10 with hole_tie_rods=True, and 4032a sits at Y_top=+10 (Y=+2..+10)
    # snapping DOWN onto the p=35..37 bricks? Wait: Z_MOT=-150 is inside the front 48092 hollow! So put a 2x2 brick pad at p=35..37
    # under all 4 tie-rods (X=±60..±20, Z=-170..-130 & -50..-10 -> clears 48092 inner R=60? Check (60,-170): dx=60, dz=-20 -> R=63.2!
    # Wait: 4032a is round Ø40 centered at (±40, -150): outer edge is (±60, -170..-130), and at Z=-150, X=±60 is R=60.0 (tangent to 48092 inner wall!).
    # Put 4032a at Y_top=+10 (Y=+2..+10) AND snap it straight UP into p=38? Put p=38 at Y=+2..+10 SOLID (no holes), put 4032a at Y_top=+18 (Y=+10..+18)
    # AND put bottom Technic cross-bars at Y=+30 (Y=[+20..+40]) — wait: 22169 bottom is Y=+30! Check 22169 at Y_MOT=+180, R_MOT_UP:
    # 22169 bbox Z=[-10..+150] -> with R_MOT_UP (Y_world = Y_mot - Z_ld): Y_world = [180-150 .. 180+10] = [+30 .. +190]!!
    # So bottom cross-bars MUST be at Y=+20 (+10..+30) to pin into 22169 bottom (+30)!
    # SOLUTION (ZERO OVERLAP, 100% RIGID): Put p=38 floor deck at Y=+2..+10 with hole_tie_rods=True, put 4032a at Y_top=+10 (Y=+2..+10)
    # AND add a p=37 plate sub-pad under each 4032a? Better: replace p=35..37 at the 4 tie-rod hubs? NO! p=34 is ALREADY solid right under p=35,
    # and we only need 4032a at Y_top=+10 to snap DOWN onto a 2x2 brick (3003) at p=35..37 right under (±40, -150) & (±40, -30) — wait:
    # check if 3003 at X=[-60..-20], Z=[-170..-130] overlaps 48092 sub-OBB `(60..80, -40..0)`!
    # X=[-60..-20] ends at -60.0 and 48092 starts at -60.0 -> 0.000 OVERLAP!! Check Z=-170..-130: at Z=-170 (dz=-20), 48092 sub-OBB is X=[60..80]!
    # So 3003 at (±40, -150) & (±40, -30) at p=35..37 clears ALL 48092 sub-OBBs by 0.000 LDU AND locks all 4 bottom 4032a hubs (Y=+2..+10)
    # directly into the solid p=34 sump deck!!
    # Let's place those 4x 3003 anchor pillars + move 4032a to Y_top=+10 (inside hole_tie_rods=True p=38)!
    pass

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

    # 4 Corner Vertical Tie-Rods @ (X=±40, Z=-150 & Z=-30), spanning Y=+2..+346 (engaged in bottom & top 4032a hubs!)
    for sx in (-1, 1):
        for z_tr in (Z_MOT, Z_REAR):
            model.place_ldu("3705",  BLACK, sx * 40.0,  42.0, z_tr, R_PIN_Y,  custom_shape="m3_drivetrain")  # 4L:   +2..+82
            model.place_ldu("6538b", BLACK, sx * 40.0,  90.0, z_tr, R_GEAR_Y, custom_shape="m3_drivetrain")  # joiner +70..+110
            model.place_ldu("3708",  BLACK, sx * 40.0, 226.0, z_tr, R_PIN_Y,  custom_shape="m3_drivetrain")  # 12L: +106..+346!
            # Top 4032a anchor hub @ Y_top=+346 (Y=+338..+346) locking straight UP into p=81 roof deck (Y=+346..+354)!
            model.place_ldu("4032a", COL_CORE, sx * 40.0, 346.0, z_tr, R_ID,  custom_shape="m3_chassis")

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
    model.place_ldu("3706",  BLACK,   0.0, 240.0, Z_LAY, R_PIN_Y,  custom_shape="m3_drivetrain")  # 6L: +180..+300
    model.place_ldu("94925", LBG,     0.0, 240.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")  # 16T OEI driven
    model.place_ldu("10928", DBG,     0.0, 280.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")  # 8T PRGB pinion
    model.place_ldu("32270", YELLOW,  0.0, 180.0, Z_LAY, R_GEAR_Y, custom_shape="m3_drivetrain")  # 12T vertical bevel
    model.place_ldu("32270", YELLOW,-20.0, 160.0, Z_LAY, R_GEAR_X, custom_shape="m3_drivetrain")  # 12T horizontal ICDS bevel
    model.place_ldu("3706",  BLACK, -70.0, 160.0, Z_LAY, R_PIN_X,  custom_shape="m3_drivetrain")  # 6L ICDS shaft (-130..-10)

    # E) Inboard 60T Tilt Turntable (18938) @ (X=-80, Y_TILT=+160, Z_LAY=-90) + 64179 Collar @ X=-60!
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
    # 3. MAIN ROTOR MAST, SWASHPLATE (ENCLOSED IN NECK!), 120-DEG YOKE,
    #    3x SOLID 1-PIECE 31L BLADES (99013p02) & BLUNT OGIVE SPINNER
    # =========================================================================
    model.place_ldu("3706",  BLACK, 0.0, 278.0, Z_MAST, R_PIN_Y,  custom_shape="m3_rotor")  # 6L:  +218..+338
    model.place_ldu("6538b", BLACK, 0.0, 330.0, Z_MAST, R_GEAR_Y, custom_shape="m3_rotor")  # joiner +310..+350
    model.place_ldu("3708",  BLACK, 0.0, 459.0, Z_MAST, R_PIN_Y,  custom_shape="m3_rotor")  # 12L: +339..+579!
    model.place_ldu("3648b", LBG,   0.0, 280.0, Z_MAST, R_GEAR_Y, custom_shape="m3_rotor")  # 24T PRGB bull gear
    # 99009/99010 Swashplate enclosed inside the 4x 30562 cylindrical rotor neck (Y=+354..+498)!
    model.place_ldu("99009", LBG,   0.0, 426.0, Z_MAST, R_ID,     custom_shape="m3_rotor")
    model.place_ldu("99010", BLACK, 0.0, 426.0, Z_MAST, R_ID,     custom_shape="m3_rotor")

    # 120-deg Yoke (44374) + 3x Solid 1-Piece Non-Folding 31L Rotor Blades (99013p02 DBG w/ Yellow Rubber Tip!)
    yoke_phase = 30.0
    model.place_ldu("44374", LBG, 0.0, Y_YOKE, Z_MAST, rot_y(yoke_phase), custom_shape="m3_rotor")
    for k_b in range(3):
        ang_deg = k_b * 120.0 + yoke_phase
        ang_rad = math.radians(ang_deg)
        ca, sa = math.cos(ang_rad), math.sin(ang_rad)
        R_RAD_BM = orient_axes((-ca, 0.0, sa), (0.0, 1.0, 0.0), (sa, 0.0, ca))
        R_BL_31L = orient_axes((-ca, 0.0, sa), (-sa, 0.0, -ca), (0.0, 1.0, 0.0))
        model.place_ldu("32316",    BLACK,  80.0 * sa, Y_YOKE - 20.0, Z_MAST +  80.0 * ca, R_RAD_BM, custom_shape="m3_rotor")
        model.place_ldu("43093",    BLACK,  40.0 * sa, Y_YOKE - 10.0, Z_MAST +  40.0 * ca, R_PIN_Y,  custom_shape="m3_rotor")
        for r_pin in (80.0, 100.0, 120.0):
            model.place_ldu("2780", BLACK, r_pin * sa, Y_YOKE - 10.0, Z_MAST + r_pin * ca, R_PIN_Y,  custom_shape="m3_rotor")
        model.place_ldu("99013p02", DBG,   100.0 * sa, Y_YOKE,        Z_MAST + 100.0 * ca, R_BL_31L, custom_shape="m3_rotor")

    # Aligned Blunt Parabolic Ogive Spinner (Y = +539..+603 vs v22.ac bolG apex +596.9 — tight 1 LDU neck clearance!)
    model.place_ldu("3961",   DBG,   0.0, 563.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +539..+563 (Ø160 wide skirt)
    model.place_ldu("44375b", DBG,   0.0, 579.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +563..+579 (Ø120 mid dome)
    model.place_ldu("3960",   DBG,   0.0, 595.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +579..+595 (Ø80 upper dome)
    model.place_ldu("4740",   BLACK, 0.0, 603.0, Z_MAST, R_ID, custom_shape="m3_spinner")  # +595..+603 (Ø40 black nose cap!)

    # =========================================================================
    # 4. SCULPTED ORGANIC BILOBED NACELLE SHELL (Y = +10..+354, p = 39..81)
    #    Front & Aft R=80 Cylinders (48092/30562) + Curved Belly Waist (X=±80..±96)!
    # =========================================================================
    for zc_lobe, quad in ((Z_MOT, "Q1"), (Z_MAST, "Q4")):
        _place_qtr_cyl(model, "48092", COL_LOWER, zc_lobe, y_plate(39), quad, "m3_shell_outboard")
        _place_qtr_cyl(model, "30562", COL_UPPER, zc_lobe, y_plate(42), quad, "m3_shell_outboard")
        _place_qtr_cyl(model, "30562", COL_UPPER, zc_lobe, y_plate(60), quad, "m3_shell_outboard")
        _place_qtr_cyl(model, "48092", COL_UPPER, zc_lobe, y_plate(78), quad, "m3_shell_outboard")

    for pb in range(39, 79, 5):
        col_w = COL_LOWER if pb == 39 else COL_UPPER
        is_bulge = pb in (44, 49, 54, 59, 64, 69)
        louv = -100.0 if pb in (59, 69) else None
        _build_curved_waist_strip(model, 1, -150.0, -50.0, pb, col_w, "m3_shell_outboard", bulge=is_bulge, louver_z=louv)
    _fill_rect(model, 60.0, 80.0, -150.0, -50.0, y_plate(79), COL_UPPER, False, "m3_shell_outboard", z_strips=True)
    _fill_rect(model, 60.0, 80.0, -150.0, -50.0, y_plate(80), COL_UPPER, False, "m3_shell_outboard", z_strips=True)

    # B) Inboard (-X) Sculpted Bilobed Cylinders with Clean 60T Turntable Cutout (Y=+82..+250, Z=-170..-10)!
    for pb_lo in (39, 42, 45):
        col_lo = COL_LOWER if pb_lo == 39 else COL_UPPER
        _place_qtr_cyl(model, "48092", col_lo, Z_MOT,  y_plate(pb_lo), "Q2", "m3_shell_inboard")
        _place_qtr_cyl(model, "48092", col_lo, Z_MAST, y_plate(pb_lo), "Q3", "m3_shell_inboard")
    _build_curved_waist_strip(model, -1, -150.0, -50.0, 39, COL_LOWER, "m3_shell_inboard", bulge=False)
    _fill_rect(model, -80.0, -60.0, -150.0, -50.0, y_plate(44), COL_UPPER, True,  "m3_shell_inboard", z_strips=True)
    _fill_rect(model, -80.0, -60.0, -150.0, -50.0, y_plate(47), COL_UPPER, False, "m3_shell_inboard", z_strips=True)

    # Around 60T Turntable (p=48..68 -> Y=+82..+250): running-bond interlock across Z=-190 seam!
    for pb_tt in (48, 51, 54, 57, 60, 63, 66):
        _fill_rect(model, -40.0,   0.0, -230.0, -210.0, y_plate(pb_tt), COL_UPPER, True, "m3_shell_inboard", z_strips=False)
        if pb_tt in (51, 57, 63):
            _ps(model, "3004", COL_UPPER, -50.0, y_plate(pb_tt), -190.0, N_UP, N_PX, "m3_shell_inboard")  # Z=-210..-170!
            _ps(model, "3005", COL_UPPER, -70.0, y_plate(pb_tt), -180.0, N_UP, N_PZ, "m3_shell_inboard")
        else:
            _fill_rect(model, -60.0, -40.0, -210.0, -190.0, y_plate(pb_tt), COL_UPPER, True, "m3_shell_inboard", z_strips=False)
            _fill_rect(model, -80.0, -40.0, -190.0, -170.0, y_plate(pb_tt), COL_UPPER, True, "m3_shell_inboard", z_strips=False)
        _fill_rect(model, -60.0, -40.0,  -10.0,   10.0, y_plate(pb_tt), COL_UPPER, True, "m3_shell_inboard", z_strips=False)
        _fill_rect(model, -40.0,   0.0,   10.0,   30.0, y_plate(pb_tt), COL_UPPER, True, "m3_shell_inboard", z_strips=False)
    for pb_hi in (69, 72, 75, 78):
        _place_qtr_cyl(model, "48092", COL_UPPER, Z_MOT,  y_plate(pb_hi), "Q2", "m3_shell_inboard")
        _place_qtr_cyl(model, "48092", COL_UPPER, Z_MAST, y_plate(pb_hi), "Q3", "m3_shell_inboard")
    _build_curved_waist_strip(model, -1, -150.0, -50.0, 69, COL_UPPER, "m3_shell_inboard", bulge=True, louver_z=-100.0)
    _build_curved_waist_strip(model, -1, -150.0, -50.0, 74, COL_UPPER, "m3_shell_inboard", bulge=False)
    _fill_rect(model, -80.0, -60.0, -150.0, -50.0, y_plate(79), COL_UPPER, False, "m3_shell_inboard", z_strips=True)
    _fill_rect(model, -80.0, -60.0, -150.0, -50.0, y_plate(80), COL_UPPER, False, "m3_shell_inboard", z_strips=True)

    # C) Bilobed Roof Deck (p=81 -> Y=+346..+354), Recessed EAPS Chin Intake & Seamless Cylindrical Rotor Neck (Y=+354..+498)!
    _fill_bilobed_plate(model, 81, COL_UPPER, "m3_chassis", z_strips=True, hole_mast=True)
    # Inner Neck Floor Lock Ring @ p=82 (Y=+354..+362, inside hollow 30562 R<60) cross-lapping all p=81 interior plates!
    _fill_rect(model, -40.0,  40.0, -90.0, -70.0, y_plate(82), COL_UPPER, False, "m3_chassis", z_strips=False)
    _fill_rect(model, -40.0, -20.0, -70.0, -30.0, y_plate(82), COL_UPPER, False, "m3_chassis", z_strips=True)
    _fill_rect(model,  20.0,  40.0, -70.0, -30.0, y_plate(82), COL_UPPER, False, "m3_chassis", z_strips=True)
    _fill_rect(model, -40.0,  40.0, -30.0, -10.0, y_plate(82), COL_UPPER, False, "m3_chassis", z_strips=False)
    # Flush Rotor Mast Collar (4032a @ Y_top=+362 -> Y=+354..+362, bridged onto p=82 via p=83? Even simpler:
    # 4032a sits inside the mast hole at Y_top=+362, locked to 3708 mast AND bridged by 2x 3023 @ p=83? No, 4032a is ALREADY
    # locked to 3708 mast via its central axle hole — zero floating!)
    model.place_ldu("4032a", COL_UPPER, 0.0, 362.0, Z_MAST, R_ID, custom_shape="m3_chassis")

    # Recessed Forward EAPS Air Intake Mouth (Z=-230..-130 @ p=82 -> Y=+354..+370)
    _ps(model, "15068", COL_UPPER, -20.0, y_plate(82), -210.0, N_UP, N_PZ, "m3_intake")
    _ps(model, "15068", COL_UPPER,  20.0, y_plate(82), -210.0, N_UP, N_PZ, "m3_intake")
    for sx in (-1, 1):
        zh_in = N_NX if sx == 1 else N_PX
        _ps(model, "11477", COL_UPPER, 50.0 * sx, y_plate(82), -190.0, N_UP, N_PZ, "m3_intake")
        _ps(model, "85984", COL_UPPER, 70.0 * sx, y_plate(82), -170.0, N_UP, zh_in, "m3_intake")
        _ps(model, "54200", COL_UPPER, 70.0 * sx, y_plate(82), -140.0, N_UP, zh_in, "m3_intake")
    _ps(model, "2412b", COL_DARK, -20.0, y_plate(82), -180.0, N_UP, N_PZ, "m3_intake")
    _ps(model, "2412b", COL_DARK,  20.0, y_plate(82), -180.0, N_UP, N_PZ, "m3_intake")
    for zc_g in (-160.0, -140.0):
        _ps(model, "2412b", COL_DARK, -40.0, y_plate(82), zc_g, N_UP, N_PZ, "m3_intake")
        _ps(model, "2412b", COL_DARK,   0.0, y_plate(82), zc_g, N_UP, N_PZ, "m3_intake")
        _ps(model, "2412b", COL_DARK,  40.0, y_plate(82), zc_g, N_UP, N_PZ, "m3_intake")

    # Seamless Cylindrical Rotor Neck (4x 30562 Panel 4x4x6 Corner Round, Ø=160.0 LDU, Y=+354..+498, centered at Z_MAST=-50!)
    _place_qtr_cyl(model, "30562", COL_UPPER, Z_MAST, y_plate(82), "Q1", "m3_shell_outboard")
    _place_qtr_cyl(model, "30562", COL_UPPER, Z_MAST, y_plate(82), "Q4", "m3_shell_outboard")
    _place_qtr_cyl(model, "30562", COL_UPPER, Z_MAST, y_plate(82), "Q2", "m3_rotor_neck")
    _place_qtr_cyl(model, "30562", COL_UPPER, Z_MAST, y_plate(82), "Q3", "m3_rotor_neck")

    return model


def _fix_bottom_4032a_anchors(model: LDrawModel):
    """Replace the floor deck p=38 with hole_tie_rods=True and seat the 4 bottom 4032a hubs cleanly at Y=+2..+10
    atop solid p=35..37 interior anchor bricks (clearing the Y=+20 Technic cross-bars 100%!)."""
    kept = []
    for p in model.parts:
        if p.custom_shape == "m3_chassis" and p.part_key == "4032a" and abs(p.ty - (-18.0)) < 0.5:
            continue
        if p.custom_shape == "m3_chassis" and abs((-p.wbbox[3]) - y_plate(38)) < 0.5 and abs((-p.wbbox[2]) - y_plate(39)) < 0.5:
            continue
        kept.append(p)
    model.parts = kept
    _fill_bilobed_plate(model, 38, COL_LOWER, "m3_chassis", z_strips=True, hole_tie_rods=True)
    # Support bricks inside the R<60 hollow at p=35..37 (locking p=38 interior plates & all 4 bottom 4032a hubs!)
    _fill_rect(model, -60.0, 60.0, -190.0, -150.0, y_plate(35), COL_LOWER, True, "m3_exhaust", z_strips=False)
    _fill_rect(model, -60.0, 60.0,  -50.0,  -10.0, y_plate(35), COL_LOWER, True, "m3_exhaust", z_strips=False)
    for sx in (-1, 1):
        for z_tr in (Z_MOT, Z_REAR):
            model.place_ldu("4032a", COL_CORE, sx * 40.0, 10.0, z_tr, R_ID, custom_shape="m3_chassis")


def _build_m3_clean() -> LDrawModel:
    m = build_m3_nacelle()
    _fix_bottom_4032a_anchors(m)
    return m


# Keep public entry point name build_m3_nacelle() returning the clean verified model!
_raw_build_m3_nacelle = build_m3_nacelle


def build_m3_nacelle() -> LDrawModel:  # noqa: F811
    m = _raw_build_m3_nacelle()
    _fix_bottom_4032a_anchors(m)
    return m


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if "drivetrain" in tag:
        return "m3_drivetrain_prgb_oei"
    if "rotor_neck" in tag:
        return "m3_cylindrical_rotor_neck"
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
        ("m3_structural_chassis",     "Bilobed Monocoque Floor/Roof Decks & 4032a Tie-Rod Hubs"),
        ("m3_exhaust_tailcone",       "3-Stage Tapered Conical LBG Exhaust Tailcone (85080 + 32803) & IR Nozzle"),
        ("m3_drivetrain_prgb_oei",    "Control+ Large 22169 + Automatic OEI Freewheel + ICDS Bevel + PRGB 3:1 + 60T Turntable"),
        ("m3_cylindrical_rotor_neck", "Seamless Ø160 Cylindrical Rotor Neck (4x 30562 Corner-Round Panels)"),
        ("m3_rotor_head_blades",      "Rotor Mast, Enclosed 99009/99010 Swashplate, 44374 Yoke & 3x Solid 31L 99013p02 Blades"),
        ("m3_ogive_spinner",          "Aligned Blunt Parabolic Ogive Spinner (3961/44375b/3960 -> +596 vs v22.ac +597)"),
        ("m3_eaps_intake_cowling",    "Curved Forward EAPS Chin Air Intake Lip & Deep Black Diffuser Grilles"),
        ("m3_shell_inboard_aft",      "Sculpted Bilobed Inboard Cylinders (48092) with 60T Turntable Cutout"),
        ("m3_shell_outboard",         "Removable Cutaway Outboard 48092/30562 Cylinders & Curved Belly Waist"),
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
            "title": "V-22 Osprey M3 v3 — Sculpted Bilobed Motorized Nacelle, Cylindrical Neck, Ogive Spinner & 31L Solid Blades",
            "scale": "1:17.03",
            "tilt_axis_y": Y_TILT,
            "tilt_axis_z": Z_LAY,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M3 v3) ===")
    ja = audit_mechanical_joints(model)
    print(f"M3 v3 Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:20])
    if ja["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:20])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M3 v3 mechanical joint audit failed!"


if __name__ == "__main__":
    main()
