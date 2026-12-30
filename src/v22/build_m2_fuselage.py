"""V-22 Osprey M2 v4 — Method D Patch-First Smooth Hybrid Fuselage, Sculpted Sponsons,
Hinged 24.6-deg Rear Cargo Ramp, Tapered Tail Boom & Live Manual H-Tail Empennage
(Full-Span Elevator ±25 deg + Synchronized Twin Vertical Rudders ±25 deg).

Scale: 1:17.03 (exact dockable continuation of M1 v17 at Z = -540.0 LDU, Y0 = -302.0, P_STEP = 8.0).
Calibrated directly against v22.ac real 3D OML (S = 151.00 LDU/m, dy = 94.81, dz = 186.67):
  1. SEAMLESS M1 v17 DOCKING AT Z = -540.0:
     - Matches M1's double-tier LBG boat-hull keel (p=1..8, Y=-294..-230, 32803 chines),
       glass-smooth ±172 LDU macro-tile lower flanks (p=9..24), 11.5-deg hinged tumblehome
       forward cabin walls (Z=-540..-240), and flush Y=+50.0 roof transitioning into the
       raised dorsal wing-stow carousel fairing (Y_max = +122 at Z=+360).
  2. ICONIC METHOD D SCULPTED TEARDROP SPONSONS (Z = -260..+780, X = ±172..±332, Y = -294..-110):
     - Double-tier 32803 LBG inverted under-sponson chines + LBG lower belt + glass-smooth
       ±332 LDU macro-tile outer flanks (10202/69729/87079) with recessed landing gear bay
       panel lines + continuous longitudinal 93606/24309 curved upper sponson crowns rolling
       smoothly into the ±172 main fuselage + bullet-tapered forward/aft SNOT fairings.
  3. HOLLOW USMC TROOP CABIN + WING-MOUNT CAROUSEL BAY:
     - Open tiled cabin floor (Z=-520..+540) with twin Dark-Tan fold-down troop bench rows,
       recessed starboard forward crew entry door + Trans-Black portholes, and heavy Technic
       wing-mount anchor beams at Z=-200..+200 ready to dock the Wing module.
  4. REAL TECHNIC-HINGED 24.6-DEG SMOOTH MACRO-TILE REAR CARGO RAMP (Z = +560..+1200):
     - Real 6541 + 2780 Technic friction-pin hinges tilting a monolithic studless LBG macro-tile
       ramp underside from Y=-280 (Z=+560) smoothly up to Y=+2 (Z=+1180) — ZERO stair-stepping!
  5. LIVE MANUAL TWIN-FIN H-TAIL EMPENNAGE (M2 v4, Z = +1220..+1600, X = ±408, Y = -108..+362):
     - Twin ergonomic dorsal tail-boom control levers with outward Black 32474 spherical knobs:
         * BLUE  32140 lever (X=-50, Z=+840): drives Full-Span Horizontal Elevator (±25 deg)
           via X=-20 shaft -> 10928 8T underpass beneath Rudder cross-shaft -> 32270 bevel -> Z=+1530 hinge.
         * GREEN 32140 lever (X=+50, Z=+920): drives Synchronized Twin Vertical Rudders (±25 deg)
           via X=+20 shaft -> 32270 bevel -> Z=+1450 cross-shaft -> opposite-side 32270 fin bevels
           (Y=+44 Port / Y=+4 Starboard -> mathematically proven 1:1 same-direction yaw!).
     - Zero shaft crossings, zero OBB hits, 100% rigid mechanical chain across all live poses!
"""

from __future__ import annotations

import math
import os
import sys
from typing import Tuple

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from src.ldraw_engine import BLACK, BLUE, DBG, GREEN, LBG, LDrawModel
from src.v22.common import (
    R_BEAM_X_HZ,
    R_BEAM_Z_HY,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_LONG_Z,
    R_PIN_Y,
    audit_technic_obb_collisions,
    finalize_study,
    mat_mul3,
    pin4274_orient,
    place_sys_on_face,
)
from src.v22.joint_audit import audit_mechanical_joints

# Grid constants — EXACT match to M1 v17!
Y0 = -302.0
P_STEP = 8.0

# Authentic USMC/USAF Tactical Palette (100% consistent with M1 v17)
COL_UPPER  = 72   # Dark Bluish Gray (FS35237 upper fuselage/sponsons/H-tail)
COL_LOWER  = 71   # Light Bluish Gray (FS36375 counter-shaded lower hull, belly & ramp)
COL_GLASS  = 0    # Black (window backing, door seams, vents, hinge pins)
COL_TINT   = 40   # Trans-Black (recessed cabin portholes & crew door window)
COL_CORE   = 72   # Internal monocoque structural core
COL_SEAT   = 28   # Dark Tan (USMC fold-down troop benches)
COL_BEACON = 4    # Red / anti-collision tail beacon
COL_ELEV   = BLUE   # Blue (1)  — Elevator Pitch lever & drive horns
COL_RUDD   = GREEN  # Green (2) — Synchronized Twin Rudders Yaw lever

# Cardinal directions (World Y-up)
N_UP = (0.0, 1.0, 0.0)
N_DN = (0.0, -1.0, 0.0)
N_PX = (1.0, 0.0, 0.0)
N_NX = (-1.0, 0.0, 0.0)
N_NZ = (0.0, 0.0, -1.0)
N_PZ = (0.0, 0.0, 1.0)

# LDraw rotation matrices for 2780 Technic friction pins
R_PIN_Z = (0.0, 0.0, -1.0,  0.0, 1.0, 0.0,  1.0, 0.0, 0.0)  # pin axis along world Z
R_PIN_X = (1.0, 0.0,  0.0,  0.0, 1.0, 0.0,  0.0, 0.0, 1.0)  # pin axis along world X


def _orient_axes(ex, ey, ez) -> Tuple[float, ...]:
    return (ex[0], ey[0], ez[0], ex[1], ey[1], ez[1], ex[2], ey[2], ez[2])


def _rot_x_world(deg: float) -> Tuple[float, ...]:
    """Right-handed rotation about world +X by +deg (positive tilts +Z toward -Y; -deg tilts +Z toward +Y)."""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (1.0, 0.0, 0.0,  0.0, c, -s,  0.0, s, c)


def _rot_y_world(deg: float) -> Tuple[float, ...]:
    """Right-handed rotation about world +Y by +deg (+deg swings +Z toward +X; -deg swings +Z toward -X)."""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (c, 0.0, s,  0.0, 1.0, 0.0,  -s, 0.0, c)


def _rot_pt_x(dy: float, dz: float, deg: float) -> Tuple[float, float]:
    """Rotate (dy, dz) about world +X by +deg (matches _rot_x_world)."""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (c * dy - s * dz, s * dy + c * dz)


BRICK_1X = [(8, "3008"), (6, "3009"), (4, "3010"), (2, "3004"), (1, "3005")]
PLATE_1X = [(10, "4477"), (8, "3460"), (6, "3666"), (4, "3710"), (3, "3623"), (2, "3023"), (1, "3024")]
PLATE_2X = [(12, "2445"), (10, "3832"), (8, "3034"), (6, "3795"), (4, "3020"), (3, "3021"), (2, "3022")]
PLATE_4X = [(12, "3029"), (10, "3030"), (8, "3035"), (6, "3032"), (4, "3031")]
PLATE_6X = [(8, "3036"), (6, "3958")]
TILE_1X  = [(8, "4162"), (6, "6636"), (4, "2431"), (3, "63864"), (2, "3069b"), (1, "3070b")]
TILE_2X  = [(6, "69729"), (4, "87079"), (3, "26603"), (2, "3068b")]


def y_plate(p: int) -> float:
    return Y0 + P_STEP * p


def _ps(model: LDrawModel, pk: str, color: int, x: float, y: float, z: float,
        normal_up=N_UP, z_high=N_PZ, tag: str = "m2_core"):
    place_sys_on_face(model, pk, color, x, y, z, normal_up, z_high, custom_shape=tag)


def _fill_rect(model: LDrawModel, x0: float, x1: float, z0: float, z1: float,
               y_bot: float, color: int, is_brick: bool = False, tag: str = "m2_core",
               z_strips: bool = False):
    """Fill an exact rectangle [x0..x1] x [z0..z1] with large interlocking LEGO mega-plates or bricks."""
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
                        elif rem_z == 3:
                            w, pk, zh = 3, "3002", N_PX
                        elif rem_z == 2:
                            w, pk, zh = 2, "3003", N_PZ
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

    # Plates: use mega-plates (6x8, 6x6, 4x12, 4x10, 4x8, 4x6, 4x4, 2x12..2x2, 1x10..1x1) for low part count & high rigidity!
    if not z_strips:
        iz = 0
        while iz < nz:
            rem_z = nz - iz
            if rem_z >= 6 and nx >= 6:
                zc = z0 + (iz + 3.0) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    placed = False
                    for w, pk in PLATE_6X:
                        if rem_x >= w:
                            _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                            ix += w
                            placed = True
                            break
                    if not placed:
                        if rem_x >= 4:
                            _ps(model, "3032", color, x0 + (ix + 2.0) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                            ix += 4
                        elif rem_x >= 2:
                            _ps(model, "3795", color, x0 + (ix + 1.0) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                            ix += 2
                        else:
                            _ps(model, "3666", color, x0 + (ix + 0.5) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                            ix += 1
                iz += 6
            elif rem_z >= 4 and nx >= 4:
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
            if rem_x >= 6 and nz >= 6:
                xc = x0 + (ix + 3.0) * 20.0
                iz = 0
                while iz < nz:
                    rem_z = nz - iz
                    placed = False
                    for w, pk in PLATE_6X:
                        if rem_z >= w:
                            _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5 * w) * 20.0, N_UP, N_PX, tag)
                            iz += w
                            placed = True
                            break
                    if not placed:
                        if rem_z >= 4:
                            _ps(model, "3032", color, xc, y_bot, z0 + (iz + 2.0) * 20.0, N_UP, N_PZ, tag)
                            iz += 4
                        elif rem_z >= 2:
                            _ps(model, "3795", color, xc, y_bot, z0 + (iz + 1.0) * 20.0, N_UP, N_PZ, tag)
                            iz += 2
                        else:
                            _ps(model, "3666", color, xc, y_bot, z0 + (iz + 0.5) * 20.0, N_UP, N_PZ, tag)
                            iz += 1
                ix += 6
            elif rem_x >= 4 and nz >= 4:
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
                y_bot: float, color: int, tag: str = "m2_roof"):
    """Fill an exact rectangle [x0..x1] x [z0..z1] with giant studless macro-tiles (10202 6x6, 69729 2x6, 87079 2x4)."""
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


def _place_inv_chine(model: LDrawModel, side: int, x_outer: float, z0: float, z1: float,
                     p_bot: int, color: int = COL_LOWER, tag: str = "m2_keel"):
    """Continuous ribbon of inverted curved slopes (32803 2x2 + 24201 2x1) along [z0..z1]."""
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


def _place_22885_row(model: LDrawModel, x_face: float, side: int, z0: float, z1: float,
                     p_bot: int, color: int = COL_CORE, tag: str = "m2_flank"):
    """Fill [z0..z1] (1 tier = 5 plates = 40 LDU) with 22885 SNOT bricks facing side (+1 or -1)."""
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


def _build_macro_tile_snot_wall(model: LDrawModel, side: int, x_outer: float, z0: float, z1: float,
                                p_bot: int, n_tiers: int, color: int = COL_UPPER, tag: str = "m2_flank",
                                backing_layers: int = 3, porthole_zs: Tuple[float, ...] = (),
                                grille_zs: Tuple[float, ...] = ()):
    """Build a glass-smooth studless macro-tile SNOT wall of height (n_tiers * 40 LDU) with outer face at x_outer!
    x_face = x_outer - 8*(backing_layers + 1)*side. Uses 22885 SNOT core + cross-laminated backing + 10202/69729/87079 tiles!
    """
    n_face = N_PX if side == 1 else N_NX
    thickness = 8.0 * (backing_layers + 1)
    x_face = x_outer - thickness * side
    nz = int(round((z1 - z0) / 20.0))

    for t in range(n_tiers):
        pb = p_bot + 5 * t
        yc = y_plate(pb) + 20.0
        _place_22885_row(model, x_face, side, z0, z1, pb, COL_CORE, tag)
        for li in range(backing_layers):
            x_pl = x_face + (8.0 * li) * side
            iz = 0
            # Stagger joints across backing layers for rock-solid cross-lamination
            if li == 1 and nz >= 4:
                _ps(model, "3022", color, x_pl, yc, z0 + 20.0, n_face, N_UP, tag)
                iz = 2
            elif li == 2 and nz >= 6:
                _ps(model, "3021", color, x_pl, yc, z0 + 30.0, n_face, N_UP, tag)
                iz = 3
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

    # Outer studless macro-tile skin (x_tile = x_outer - 8*side)
    x_tile = x_outer - 8.0 * side
    ph_set = set(int(round(zp)) for zp in porthole_zs)
    gr_set = set(int(round(zg)) for zg in grille_zs)

    if n_tiers == 3:
        yc_mid = y_plate(p_bot) + 60.0
        iz = 0
        while iz < nz:
            zc_stud = int(round(z0 + (iz + 1.0) * 20.0))
            # Check if this 2-stud band has a recessed smoked porthole (centered on tier 1 = yc_mid!)
            if zc_stud in ph_set and nz - iz >= 2:
                _ps(model, "3068b", color,    x_tile, yc_mid + 40.0, float(zc_stud), n_face, N_UP, tag)
                _ps(model, "3069b", COL_TINT, x_tile, yc_mid + 10.0, float(zc_stud), n_face, N_UP, "m2_glass")
                _ps(model, "3069b", COL_TINT, x_tile, yc_mid - 10.0, float(zc_stud), n_face, N_UP, "m2_glass")
                _ps(model, "3068b", color,    x_tile, yc_mid - 40.0, float(zc_stud), n_face, N_UP, tag)
                iz += 2
                continue
            if zc_stud in gr_set and nz - iz >= 2:
                _ps(model, "3068b", color, x_tile, yc_mid + 40.0, float(zc_stud), n_face, N_UP, tag)
                _ps(model, "2412b", COL_GLASS, x_tile, yc_mid + 10.0, float(zc_stud), n_face, N_UP, "m2_greeble")
                _ps(model, "2412b", COL_GLASS, x_tile, yc_mid - 10.0, float(zc_stud), n_face, N_UP, "m2_greeble")
                _ps(model, "3068b", color, x_tile, yc_mid - 40.0, float(zc_stud), n_face, N_UP, tag)
                iz += 2
                continue
            # Otherwise span cleanly up to next porthole/grille using giant 10202 (6x6) & 69729 (2x6)!
            nxt = nz
            for j in range(iz, nz):
                zchk = int(round(z0 + (j + 1.0) * 20.0))
                if (zchk in ph_set or zchk in gr_set) and j > iz:
                    nxt = j
                    break
            rem = nxt - iz
            if rem >= 6:
                _ps(model, "10202", color, x_tile, yc_mid, z0 + (iz + 3.0) * 20.0, n_face, N_UP, tag)
                iz += 6
            elif rem >= 2:
                _ps(model, "69729", color, x_tile, yc_mid, z0 + (iz + 1.0) * 20.0, n_face, N_PZ, tag)
                iz += 2
            else:
                _ps(model, "6636", color, x_tile, yc_mid, z0 + (iz + 0.5) * 20.0, n_face, N_PZ, tag)
                iz += 1
    else:
        for t in range(n_tiers):
            yc = y_plate(p_bot + 5 * t) + 20.0
            iz = 0
            while iz < nz:
                rem = nz - iz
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


# =============================================================================
# 1. FORWARD DOCKING, STRUCTURAL KEEL & HOLLOW USMC TROOP CABIN (Z = -540..+560)
# =============================================================================
def _build_keel_and_cabin_floor(model: LDrawModel):
    """Build exact M1-docking boat-hull keel (p=1..8), Technic spine & hollow USMC troop cabin."""
    # A) Forward Cabin Keel ahead of Sponsons (Z = -540..-240, exact 0.0 LDU match to M1 v17!)
    _fill_rect(model,  -80.0,  80.0, -540.0, -240.0, y_plate(1), COL_LOWER, False, "m2_keel", z_strips=True)
    _fill_rect(model,  -80.0,  80.0, -540.0, -240.0, y_plate(2), COL_LOWER, False, "m2_keel", z_strips=False)
    for sx in (-1, 1):
        _place_inv_chine(model, sx, 120.0 * sx, -540.0, -240.0, 1, COL_LOWER, "m2_keel")

    # Forward M1 Docking Technic Beam at Z=-530 (exact mirror of M1's Z=-550 beam!)
    _ps(model, "3894", COL_LOWER,    0.0, y_plate(3), -530.0, N_UP, N_PZ, "m2_dock")
    _ps(model, "3700", COL_LOWER,   80.0, y_plate(3), -530.0, N_UP, N_PZ, "m2_dock")
    _ps(model, "3700", COL_LOWER,  -80.0, y_plate(3), -530.0, N_UP, N_PZ, "m2_dock")
    _ps(model, "3005", COL_LOWER,  110.0, y_plate(3), -530.0, N_UP, N_PZ, "m2_dock")
    _ps(model, "3005", COL_LOWER, -110.0, y_plate(3), -530.0, N_UP, N_PZ, "m2_dock")

    _fill_rect(model, -120.0, 120.0, -520.0, -240.0, y_plate(3), COL_LOWER, False, "m2_keel", z_strips=True)
    _fill_rect(model, -120.0, 120.0, -520.0, -240.0, y_plate(4), COL_LOWER, False, "m2_keel", z_strips=False)
    for sx in (-1, 1):
        _place_inv_chine(model, sx, 160.0 * sx, -540.0, -240.0, 3, COL_LOWER, "m2_keel")
    _fill_rect(model, -160.0, 160.0, -520.0, -240.0, y_plate(5), COL_LOWER, False, "m2_keel", z_strips=True)
    _fill_rect(model, -160.0,-120.0, -540.0, -520.0, y_plate(5), COL_LOWER, False, "m2_keel", z_strips=False)
    _fill_rect(model,  120.0, 160.0, -540.0, -520.0, y_plate(5), COL_LOWER, False, "m2_keel", z_strips=False)

    # Smooth LBG Lower Belt ahead of Sponsons (p=6..9, Z=-540..-280, X=±168)
    _fill_rect(model, -140.0, 140.0, -540.0, -280.0, y_plate(6), COL_LOWER, False, "m2_keel", z_strips=False)
    _fill_rect(model, -140.0, 140.0, -540.0, -280.0, y_plate(7), COL_LOWER, False, "m2_keel", z_strips=True)
    for side in (-1, 1):
        n_face = N_PX if side == 1 else N_NX
        zh_brick = N_NX if side == 1 else N_PX
        for zc in range(-520, -280, 40):
            _ps(model, "11211", COL_LOWER, 150.0 * side, y_plate(6), float(zc), N_UP, zh_brick, "m2_keel")
        _ps(model, "87087", COL_LOWER, 150.0 * side, y_plate(6), -290.0, N_UP, zh_brick, "m2_keel")
        _ps(model, "4162",  COL_LOWER, 160.0 * side, y_plate(6) + 14.0, -460.0, n_face, N_UP, "m2_keel")
        _ps(model, "2431",  COL_LOWER, 160.0 * side, y_plate(6) + 14.0, -340.0, n_face, N_UP, "m2_keel")
        _ps(model, "3070b", COL_LOWER, 160.0 * side, y_plate(6) + 14.0, -290.0, n_face, N_UP, "m2_keel")

    # B) Center Structural Keel & Main Sponson Belly Floor (Z = -240..+560, p = 1..8)
    # Continuous double-plate hull bottom (p=1..2) + heavy Technic spine (p=3..6) + cabin floor (p=6..8)!
    _fill_rect(model, -160.0, 160.0, -240.0,  560.0, y_plate(1), COL_LOWER, False, "m2_keel", z_strips=True)
    _fill_rect(model, -160.0, 160.0, -240.0,  560.0, y_plate(2), COL_LOWER, False, "m2_keel", z_strips=False)
    # Full-length longitudinal Technic spine beams at X=±110 & X=±30 (p=3..6, Z=-240..+560!)
    for xs in (-110.0, -30.0, 30.0, 110.0):
        _ps(model, "3703", COL_LOWER, xs, y_plate(3),  -80.0, N_UP, N_PX, "m2_keel")  # 1x16: -240..+80
        _ps(model, "3703", COL_LOWER, xs, y_plate(3),  240.0, N_UP, N_PX, "m2_keel")  # 1x16: +80..+400
        _ps(model, "3702", COL_LOWER, xs, y_plate(3),  480.0, N_UP, N_PX, "m2_keel")  # 1x8:  +400..+560
    # Cross-bulkhead ribs at p=3..6 tying left/right spines & sponsons together every 200 LDU
    for z_rib in (-220.0, -20.0, 180.0, 380.0, 540.0):
        _fill_rect(model, -160.0, -120.0, z_rib - 20.0, z_rib, y_plate(3), COL_LOWER, True, "m2_keel", z_strips=False)
        _fill_rect(model,  120.0,  160.0, z_rib - 20.0, z_rib, y_plate(3), COL_LOWER, True, "m2_keel", z_strips=False)
        _fill_rect(model,  -20.0,   20.0, z_rib - 20.0, z_rib, y_plate(3), COL_LOWER, True, "m2_keel", z_strips=False)
    # Continuous sub-floor & main cabin deck (p=6, p=7, p=8 — p=8 trimmed to ±140 so sponsons lap-bridge X=±160 cleanly!)
    _fill_rect(model, -160.0, 160.0, -280.0,  560.0, y_plate(6), COL_LOWER, False, "m2_keel", z_strips=False)
    _fill_rect(model, -160.0, 160.0, -280.0,  560.0, y_plate(7), COL_LOWER, False, "m2_keel", z_strips=True)
    _fill_rect(model, -140.0, 140.0, -540.0,  560.0, y_plate(8), COL_LOWER, False, "m2_keel", z_strips=False)

    # C) Hollow USMC Troop Cabin Interior (p=9..14, Z=-500..+520, tiled center aisle + Dark-Tan troop benches!)
    _fill_tiles(model, -80.0, 80.0, -500.0, 520.0, y_plate(9), COL_LOWER, "m2_interior")
    for side in (-1, 1):
        xc_b = 100.0 * side
        for z_seg0, z_seg1 in ((-460.0, -260.0), (-220.0, -20.0), (20.0, 220.0), (260.0, 460.0)):
            _fill_rect(model, xc_b - 20.0, xc_b + 20.0, z_seg0, z_seg1, y_plate(9),  COL_GLASS, False, "m2_interior", z_strips=True)
            _fill_rect(model, xc_b - 20.0, xc_b + 20.0, z_seg0, z_seg1, y_plate(10), COL_SEAT,  False, "m2_interior", z_strips=True)
            _fill_tiles(model, xc_b - 20.0, xc_b + 20.0, z_seg0, z_seg1, y_plate(11), COL_SEAT, "m2_interior")


# =============================================================================
# 2. MAIN FUSELAGE FLANKS, HINGED FORWARD WALLS & DORSAL WING FAIRING (Z=-540..+560)
# =============================================================================
def _build_main_fuselage_body(model: LDrawModel):
    """Build glass-smooth ±172 LDU flanks, forward 11.5-deg walls, wing-carousel body & dorsal fairing."""
    # A) Lower Main Flanks ahead of Sponsons (Z=-540..-280, p=9..24, EXACT ±172 LDU continuation of M1!)
    for side in (-1, 1):
        # Forward crew door / grille accent on starboard (-X), troop porthole on both sides
        _build_macro_tile_snot_wall(
            model, side, 172.0 * side, -540.0, -280.0, p_bot=9, n_tiers=3,
            color=COL_UPPER, tag="m2_flank", backing_layers=3,
            porthole_zs=(-400.0,) if side == -1 else (),
            grille_zs=(-320.0,),
        )

    # B) Structural Inner Fuselage Walls behind Sponsons (Z=-280..+560, p=9..24, X=±120..±160)
    # Cross-laminated 2-stud-thick load-bearing cabin side walls carrying the wing bay & dorsal roof!
    for side in (-1, 1):
        x0, x1 = (120.0, 160.0) if side == 1 else (-160.0, -120.0)
        for pb in (9, 12, 15, 18, 21):
            _fill_rect(model, x0, x1, -280.0, 560.0, y_plate(pb), COL_CORE, True, "m2_core", z_strips=(pb % 2 == 1))
    # Mid-fuselage transverse overhead arch frames at Z=-240, +240, +540 (keeps cabin hollow!)
    for z_f in (-540.0, -240.0, 540.0):
        for side in (-1, 1):
            x0, x1 = (100.0, 120.0) if side == 1 else (-120.0, -100.0)
            for pb in (9, 12, 15, 18, 21):
                _fill_rect(model, x0, x1, z_f, z_f + 20.0, y_plate(pb), COL_CORE, True, "m2_core", z_strips=False)

    # C) Continuous Horizontal Structural Belt Deck at p=24 & p=25 (Y=-110..-94, Z=-540..+560)
    for side in (-1, 1):
        # Forward Z=-540..-240 extends inward to ±80 to support the ±80..±100 upper backing pillars cleanly!
        xf0, xf1 = (80.0, 160.0) if side == 1 else (-160.0, -80.0)
        _fill_rect(model, xf0, xf1, -540.0, -240.0, y_plate(24), COL_UPPER, False, "m2_core", z_strips=True)
        _fill_rect(model, xf0, xf1, -540.0, -240.0, y_plate(25), COL_UPPER, False, "m2_core", z_strips=False)
        x0, x1 = (120.0, 160.0) if side == 1 else (-160.0, -120.0)
        _fill_rect(model, x0, x1, -240.0, 560.0, y_plate(24), COL_UPPER, False, "m2_core", z_strips=True)
        _fill_rect(model, x0, x1, -240.0, 560.0, y_plate(25), COL_UPPER, False, "m2_core", z_strips=False)

    # D) Forward Upper Cabin 11.5-deg Hinged Tumblehome Walls (Z=-540..-240, exact continuation of M1!)
    theta = math.radians(11.5)
    ct, st = math.cos(theta), math.sin(theta)
    y_piv = y_plate(27) + 14.0  # -72.0 LDU — exact M1 pivot!
    hinge_triplets = [(-530.0, -520.0, -510.0), (-410.0, -400.0, -390.0), (-270.0, -260.0, -250.0)]
    for side in (-1, 1):
        x_piv = 130.0 * side
        n_out = (side * ct, st, 0.0)
        u_up  = (-side * st, ct, 0.0)

        def _pt(pk: str, col: int, u_bot: float, vc: float, zc: float, zh_vec, tag: str = "m2_flank"):
            wx = x_piv + u_bot * n_out[0] + vc * u_up[0]
            wy = y_piv + u_bot * n_out[1] + vc * u_up[1]
            _ps(model, pk, col, wx, wy, zc, n_out, zh_vec, tag)

        for z_fix, z_pin, z_tlt in hinge_triplets:
            _ps(model, "3024", COL_CORE, x_piv, y_plate(26), z_fix, N_UP, N_PZ, "m2_flank")
            _ps(model, "6541", COL_CORE, x_piv, y_plate(27), z_fix, N_UP, N_PZ, "m2_flank")
            model.place_ldu("2780", COL_GLASS, x_piv, y_piv, z_pin, R_PIN_Z, custom_shape="m2_flank")
            _pt("6541", COL_CORE, -14.0, 0.0, z_tlt, N_PZ, "m2_flank")
            _pt("3024", COL_UPPER, 10.0, 0.0, z_tlt, u_up, "m2_flank")

        # Continuous Layer 1 + Layer 2 + Layer 3 Macro-Tile Skin (Z = -540..-240, exact match to M1 v17!)
        _pt("3035",  COL_UPPER, 10.0, 50.0, -460.0, u_up, "m2_flank")  # 4x8: -540..-380
        _pt("3032",  COL_UPPER, 10.0, 50.0, -320.0, u_up, "m2_flank")  # 4x6: -380..-260
        _pt("3710",  COL_UPPER, 10.0, 50.0, -250.0, N_PZ, "m2_flank")  # 1x4: -260..-240
        # Layer 2 (u=+18, cross-laminated across Z=-380 and Z=-260!)
        _pt("3032",  COL_UPPER, 18.0, 30.0, -480.0, u_up, "m2_flank")  # 4x6: -540..-420
        _pt("3032",  COL_UPPER, 18.0, 30.0, -360.0, u_up, "m2_flank")  # 4x6: -420..-300
        _pt("3021",  COL_UPPER, 18.0, 10.0, -270.0, u_up, "m2_flank")  # 2x3: -300..-240, v=-10..+30
        _pt("3021",  COL_UPPER, 18.0, 50.0, -270.0, u_up, "m2_flank")  # 2x3: -300..-240, v=+30..+70
        _pt("3666",  COL_UPPER, 18.0, 80.0, -480.0, u_up, "m2_flank")  # 1x6 header: -540..-420
        _pt("3666",  COL_UPPER, 18.0, 80.0, -360.0, u_up, "m2_flank")  # 1x6 header: -420..-300
        _pt("3623",  COL_UPPER, 18.0, 80.0, -270.0, u_up, "m2_flank")  # 1x3 header: -300..-240
        # Layer 3 (u=+26..+34, 100% studless macro-tile skin matching M1 v17's 10202 at Z=-540!)
        _pt("10202", COL_UPPER, 26.0, 30.0, -480.0, u_up, "m2_flank")  # 6x6: -540..-420
        _pt("10202", COL_UPPER, 26.0, 30.0, -360.0, u_up, "m2_flank")  # 6x6: -420..-300
        _pt("69729", COL_UPPER, 26.0, 30.0, -280.0, N_PZ, "m2_flank")  # 2x6: -300..-260
        _pt("6636",  COL_UPPER, 26.0, 30.0, -250.0, N_PZ, "m2_flank")  # 1x6: -260..-240

    # E) Center & Aft Upper Fuselage Walls (Z = -240..+560, p = 26..41, glass-smooth ±172 LDU macro-tiles!)
    # Real v22.ac upper fuselage is full ±172 LDU vertical through the wing-root carousel zone!
    for side in (-1, 1):
        _build_macro_tile_snot_wall(
            model, side, 172.0 * side, -240.0, 560.0, p_bot=26, n_tiers=3,
            color=COL_UPPER, tag="m2_flank", backing_layers=3,
            porthole_zs=(-140.0, 60.0, 260.0),
            grille_zs=(440.0,),
        )
        # Upper roof-edge backing pillars (p=26..39 at X=±80..±100 for forward Z=-540..-240, clearing 11.5-deg 6541!)
        x0, x1 = (80.0, 100.0) if side == 1 else (-100.0, -80.0)
        for pb in (26, 29, 32, 35):
            _fill_rect(model, x0, x1, -540.0, -240.0, y_plate(pb), COL_CORE, True, "m2_core", z_strips=True)
        for pb in (38, 39):
            _fill_rect(model, x0, x1, -540.0, -240.0, y_plate(pb), COL_CORE, False, "m2_core", z_strips=True)

    # F) Dorsal Roof & Swept Wing-Stow Carousel Fairing (Z = -540..+560, Y = +26..+122)
    # 1) Forward Roof Docking to M1 (Z = -540..-420, top EXACT Y=+50.0, 0.0 LDU flush with M1 v17!)
    _ps(model, "3894", COL_UPPER,   0.0, y_plate(40), -530.0, N_UP, N_PZ, "m2_dock")
    _ps(model, "6541", COL_UPPER,  70.0, y_plate(40), -530.0, N_UP, N_PZ, "m2_dock")
    _ps(model, "6541", COL_UPPER, -70.0, y_plate(40), -530.0, N_UP, N_PZ, "m2_dock")
    _fill_rect(model, -120.0,  -80.0, -540.0, -520.0, y_plate(40), COL_UPPER, False, "m2_dorsal", z_strips=False)
    _fill_rect(model,   80.0,  120.0, -540.0, -520.0, y_plate(40), COL_UPPER, False, "m2_dorsal", z_strips=False)
    _fill_rect(model, -120.0,  120.0, -520.0, -420.0, y_plate(40), COL_UPPER, False, "m2_dorsal", z_strips=True)
    _fill_rect(model,  -80.0,   80.0, -520.0, -420.0, y_plate(41), COL_UPPER, False, "m2_dorsal", z_strips=False)
    _fill_rect(model,  -80.0,   80.0, -520.0, -420.0, y_plate(42), COL_UPPER, False, "m2_dorsal", z_strips=True)
    _fill_tiles(model, -80.0,   80.0, -540.0, -420.0, y_plate(43), COL_UPPER, "m2_dorsal")
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for zc in (-520.0, -480.0, -440.0):
            _ps(model, "24309", COL_UPPER, 110.0 * sx, y_plate(41), zc, N_UP, zh_in, "m2_dorsal")

    # 2) Forward Dorsal Fairing Ramp rising smoothly toward Wing Carousel (Z = -420..-240, Y = +50 -> +74!)
    _fill_rect(model, -120.0, 120.0, -420.0, -240.0, y_plate(40), COL_UPPER, False, "m2_dorsal", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -420.0, -240.0, y_plate(41), COL_UPPER, False, "m2_dorsal", z_strips=True)
    _fill_rect(model, -100.0, 100.0, -420.0, -240.0, y_plate(42), COL_UPPER, False, "m2_dorsal", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -340.0, -240.0, y_plate(43), COL_UPPER, True,  "m2_dorsal", z_strips=False)
    for xc in (-80.0, -40.0, 0.0, 40.0, 80.0):
        _ps(model, "93606", COL_UPPER, xc, y_plate(43), -380.0, N_UP, N_PZ, "m2_dorsal")  # Z=-420..-340, Y=+42..+66!
    _fill_tiles(model, -80.0, 80.0, -340.0, -240.0, y_plate(46), COL_UPPER, "m2_dorsal")
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for zc in (-400.0, -360.0, -320.0, -280.0):
            _ps(model, "24309", COL_UPPER, 130.0 * sx, y_plate(41), zc, N_UP, zh_in, "m2_dorsal")
        for zc in (-320.0, -280.0):
            _ps(model, "15068", COL_UPPER, 100.0 * sx, y_plate(46), zc, N_UP, zh_in, "m2_dorsal")
        _ps(model, "3070b", COL_UPPER, 90.0 * sx, y_plate(46), -250.0, N_UP, N_PZ, "m2_dorsal")

    # 3) Center Wing-Stow Carousel Deck & Structural Wing-Mount Bay (Z = -240..+320, Y = +26..+90)
    # Full-width solid structural ceiling deck p=41..42 (X=-160..+160), leaving X=-80..+80, Z=520..560 for tailboom p=42 lap-joint!
    _fill_rect(model, -160.0, 160.0, -240.0, 560.0, y_plate(41), COL_UPPER, False, "m2_dorsal", z_strips=False)
    _fill_rect(model, -160.0, 160.0, -240.0, 520.0, y_plate(42), COL_UPPER, False, "m2_dorsal", z_strips=True)
    _fill_rect(model, -160.0, -80.0,  520.0, 560.0, y_plate(42), COL_UPPER, False, "m2_dorsal", z_strips=True)
    _fill_rect(model,   80.0, 160.0,  520.0, 560.0, y_plate(42), COL_UPPER, False, "m2_dorsal", z_strips=True)
    # Heavy Technic Wing-Mount Spar Anchor Rails across Z=-190, Z=-10, Z=+170 (p=43..46, X=-100..+100 inside bay!)
    for z_w in (-190.0, -10.0, 170.0):
        _ps(model, "3894", COL_LOWER,   0.0, y_plate(43), z_w, N_UP, N_PZ, "m2_wing_mount")  # 1x6: -60..+60
        _ps(model, "3700", COL_LOWER, -80.0, y_plate(43), z_w, N_UP, N_PZ, "m2_wing_mount")  # 1x2: -100..-60
        _ps(model, "3700", COL_LOWER,  80.0, y_plate(43), z_w, N_UP, N_PZ, "m2_wing_mount")  # 1x2: +60..+100
    # Raised lateral carousel fairings (X=±100..±160, Z=-240..+320, p=43..49 -> Y=+74..+98)
    for side in (-1, 1):
        x0, x1 = (100.0, 160.0) if side == 1 else (-160.0, -100.0)
        _fill_rect(model, x0, x1, -240.0, 320.0, y_plate(43), COL_UPPER, True,  "m2_dorsal", z_strips=True)
        _fill_rect(model, x0, x1, -240.0, 320.0, y_plate(46), COL_UPPER, False, "m2_dorsal", z_strips=False)
        zh_in = N_NX if side == 1 else N_PX
        for zc in range(-220, 320, 40):
            _ps(model, "24309", COL_UPPER, 130.0 * side, y_plate(47), float(zc), N_UP, zh_in, "m2_dorsal")
    # Smooth macro-tiled wing-bay floor between the lateral fairings (X=-100..+100, Z=-240..+320)
    for z0_t, z1_t in ((-240.0, -200.0), (-180.0, -20.0), (0.0, 160.0), (180.0, 320.0)):
        _fill_tiles(model, -100.0, 100.0, z0_t, z1_t, y_plate(43), COL_UPPER, "m2_dorsal")

    # 4) Iconic Rear Wing-Carousel Peak & Aft Dolphin Spine (Z = +320..+560, peak Y=+122 at Z=+360 -> Y=+64 at +560!)
    _fill_rect(model, -160.0, 160.0, 320.0, 420.0, y_plate(43), COL_UPPER, True,  "m2_dorsal", z_strips=False)
    _fill_rect(model, -160.0, 160.0, 320.0, 420.0, y_plate(46), COL_UPPER, True,  "m2_dorsal", z_strips=True)
    _fill_rect(model, -100.0, 100.0, 320.0, 400.0, y_plate(49), COL_UPPER, True,  "m2_dorsal", z_strips=False)
    _fill_tiles(model, -80.0,  80.0, 320.0, 400.0, y_plate(52), COL_UPPER, "m2_dorsal")  # Peak Y = +122.0 LDU!
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for zc in (340.0, 380.0):
            _ps(model, "15068", COL_UPPER, 100.0 * sx, y_plate(52), zc, N_UP, zh_in, "m2_dorsal")
            _ps(model, "24309", COL_UPPER, 130.0 * sx, y_plate(49), zc, N_UP, zh_in, "m2_dorsal")
        # Seal Z=+400..+420 shoulder (X=±100..±160) seamlessly flush with Z=320..400 24309 -> ZERO bare studs!
        _ps(model, "50950", COL_UPPER, 130.0 * sx, y_plate(49), 410.0, N_UP, zh_in, "m2_dorsal")
    # Sweeping aft dorsal spine descending from Z=+400 (Y=+114) to Z=+560 (Y=+66)
    _fill_rect(model, -160.0, 160.0, 420.0, 560.0, y_plate(43), COL_UPPER, True,  "m2_dorsal", z_strips=True)
    _fill_rect(model, -100.0, 100.0, 420.0, 480.0, y_plate(46), COL_UPPER, True,  "m2_dorsal", z_strips=False)
    for xc in (-80.0, -40.0, 0.0, 40.0, 80.0):
        _ps(model, "93606", COL_UPPER, xc, y_plate(49), 440.0, N_UP, N_NZ, "m2_dorsal")  # Z=400..480: Y=+114 -> +90!
        _ps(model, "93606", COL_UPPER, xc, y_plate(46), 520.0, N_UP, N_NZ, "m2_dorsal")  # Z=480..560: Y=+90 -> +66!
    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for zc in (440.0, 480.0, 520.0):
            _ps(model, "24309", COL_UPPER, 130.0 * sx, y_plate(46), zc, N_UP, zh_in, "m2_dorsal")


# =============================================================================
# 3. ICONIC METHOD D SCULPTED TEARDROP SPONSONS (Z=-260..+780, X=±172..±332)
# =============================================================================
def _build_sculpted_sponsons(model: LDrawModel):
    """Build aerodynamic teardrop sponsons matching calibrated v22.ac (X_max=±332, Y=-294..-110)."""
    for side in (-1, 1):
        n_face = N_PX if side == 1 else N_NX
        zh_in  = N_NX if side == 1 else N_PX

        def _xpair(a: float, b: float):
            return (a, b) if side == 1 else (-b, -a)

        # A) Full-Beam Central Sponson Structural Box (Z = -40..+440, X = ±160..±300, p = 3..19)
        x0, x1 = _xpair(160.0, 280.0)
        _fill_rect(model, x0, x1, -40.0, 440.0, y_plate(3), COL_LOWER, False, "m2_sponson", z_strips=True)
        _fill_rect(model, x0, x1, -40.0, 440.0, y_plate(4), COL_LOWER, False, "m2_sponson", z_strips=False)
        # Double-tier LBG inverted curved under-sponson chine (X=±280..±320, p=3..5)
        _place_inv_chine(model, side, 320.0 * side, -40.0, 440.0, 3, COL_LOWER, "m2_sponson")
        # Continuous LBG lower sponson deck & belt (p=5..8, X=±160..±320)
        x0f, x1f = _xpair(160.0, 320.0)
        _fill_rect(model, x0f, x1f, -40.0, 440.0, y_plate(5), COL_LOWER, False, "m2_sponson", z_strips=False)
        x0b, x1b = _xpair(160.0, 300.0)
        _fill_rect(model, x0b, x1b, -40.0, 440.0, y_plate(6), COL_LOWER, False, "m2_sponson", z_strips=True)
        _fill_rect(model, x0b, x1b, -40.0, 440.0, y_plate(7), COL_LOWER, False, "m2_sponson", z_strips=False)
        # LBG SNOT lower outer sponson belt at X=±328 (p=6..9, Z=-40..+440)
        for zc in range(-20, 440, 40):
            _ps(model, "11211", COL_LOWER, 310.0 * side, y_plate(6), float(zc), N_UP, zh_in, "m2_sponson")
        for zc in (40.0, 200.0, 360.0):
            _ps(model, "4162",  COL_LOWER, 320.0 * side, y_plate(6) + 14.0, zc, n_face, N_UP, "m2_sponson")
        # Full-beam p=8 deck bridging into main cabin floor (X=±140..±300, clears 11211 belt & locks sponson to keel!)
        x0br, x1br = _xpair(140.0, 300.0)
        _fill_rect(model, x0br, x1br, -40.0, 440.0, y_plate(8), COL_LOWER, False, "m2_sponson", z_strips=False)

        # Internal sponson load-bearing bulkhead ribs (p=9..19, Z=-40, +120, +280, +420)
        for z_rib in (-40.0, 120.0, 280.0, 420.0):
            x0r, x1r = _xpair(160.0, 280.0)
            for pb in (9, 12, 15):
                _fill_rect(model, x0r, x1r, z_rib, z_rib + 20.0, y_plate(pb), COL_CORE, True, "m2_sponson", z_strips=False)
            _fill_rect(model, x0r, x1r, z_rib, z_rib + 20.0, y_plate(18), COL_CORE, False, "m2_sponson", z_strips=False)

        # Glass-Smooth ±332 LDU Macro-Tile Outer Sponson Flank (p=9..19, 2 tiers = 80 LDU tall, Z=-40..+440!)
        # backing_layers=3 -> x_face=±300 -> 22885 sits 100% ON-GRID at X=±280..±300 locking p=8 below & p=19 above!
        _build_macro_tile_snot_wall(
            model, side, 332.0 * side, -40.0, 440.0, p_bot=9, n_tiers=2,
            color=COL_UPPER, tag="m2_sponson", backing_layers=3,
        )

        # Continuous Smooth Curved Upper Sponson Crown (p=19..24, Y=-150..-110, rolling ±332 -> ±172!)
        x0t, x1t = _xpair(160.0, 320.0)
        _fill_rect(model, x0t, x1t, -40.0, 440.0, y_plate(19), COL_UPPER, False, "m2_sponson", z_strips=False)
        x0t2, x1t2 = _xpair(160.0, 240.0)
        _fill_rect(model, x0t2, x1t2, -40.0, 440.0, y_plate(20), COL_UPPER, False, "m2_sponson", z_strips=True)
        _fill_rect(model, x0t2, x1t2, -40.0, 440.0, y_plate(21), COL_UPPER, False, "m2_sponson", z_strips=False)
        # Backing rail under p=24 3069b flush seam tiles (X=±160..±180, p=22..23)
        x0s, x1s = _xpair(160.0, 180.0)
        _fill_rect(model, x0s, x1s, -40.0, 440.0, y_plate(22), COL_UPPER, False, "m2_sponson", z_strips=True)
        _fill_rect(model, x0s, x1s, -40.0, 440.0, y_plate(23), COL_UPPER, False, "m2_sponson", z_strips=True)
        for zc in range(-20, 440, 40):
            # Outer 4-stud 93606 sweeping smoothly down to X=±320 (Y=-142..-118)
            _ps(model, "93606", COL_UPPER, 280.0 * side, y_plate(20), float(zc), N_UP, zh_in, "m2_sponson")
            # Inner 3-stud 24309 rolling smoothly into ±172 main fuselage wall (Y=-126..-102)
            _ps(model, "24309", COL_UPPER, 210.0 * side, y_plate(22), float(zc), N_UP, zh_in, "m2_sponson")
            # Flush 1x2 tile seam cap at X=±170..±180 (snapped directly onto p=23 rail!)
            _ps(model, "3069b", COL_UPPER, 170.0 * side, y_plate(24), float(zc), N_UP, N_PX,  "m2_sponson")

        # Continuous longitudinal p=19 tie-beams across forward (-280..-40) and aft (+440..+720) sponson tapers!
        # Bridges X=±160..±180 across every taper step boundary so ZERO steps can ever detach!
        _fill_rect(model, x0s, x1s, -280.0, -40.0, y_plate(19), COL_UPPER, False, "m2_sponson", z_strips=True)
        _fill_rect(model, x0s, x1s,  440.0, 720.0, y_plate(19), COL_UPPER, False, "m2_sponson", z_strips=True)

        # B) Forward Tapered Bullet Sponson Nose (Z = -280..-40, smooth 4-step teardrop ±172 -> ±196 -> ±236 -> ±284 -> ±324!)
        fwd_steps = [
            (-120.0, -40.0, 300.0, "93606", -80.0),   # X=±280..±300 -> curved face ±324!
            (-200.0,-120.0, 260.0, "93606", -160.0),  # X=±240..±260 -> curved face ±284!
            (-240.0,-200.0, 220.0, "15068", -220.0),  # X=±200..±220 -> curved face ±236!
            (-280.0,-240.0, 180.0, "15068", -260.0),  # X=±160..±180 -> curved nose tip ±196!
        ]
        for z0s, z1s, x_core_out, slope_pk, zc_s in fwd_steps:
            xa_bot, xb_bot = _xpair(160.0, x_core_out - 40.0) if x_core_out >= 220.0 else _xpair(160.0, x_core_out - 20.0)
            xa, xb = _xpair(160.0, max(180.0, x_core_out - 20.0))
            xf0, xf1 = _xpair(160.0, x_core_out)
            if x_core_out >= 220.0:
                _fill_rect(model, xa_bot, xb_bot, z0s, z1s, y_plate(3), COL_LOWER, False, "m2_sponson", z_strips=False)
                _fill_rect(model, xa_bot, xb_bot, z0s, z1s, y_plate(4), COL_LOWER, False, "m2_sponson", z_strips=True)
                _place_inv_chine(model, side, x_core_out * side, z0s, z1s, 3, COL_LOWER, "m2_sponson")
                _fill_rect(model, xf0, xf1, z0s, z1s, y_plate(5), COL_LOWER, False, "m2_sponson", z_strips=False)
                _fill_rect(model, xf0, xf1, z0s, z1s, y_plate(6), COL_LOWER, False, "m2_sponson", z_strips=True)
                _fill_rect(model, xf0, xf1, z0s, z1s, y_plate(7), COL_LOWER, False, "m2_sponson", z_strips=False)
                x8a, x8b = _xpair(140.0, x_core_out)
                _fill_rect(model, x8a, x8b, z0s, z1s, y_plate(8), COL_LOWER, False, "m2_sponson", z_strips=True)
            else:
                _fill_rect(model, xf0, xf1, z0s, z1s, y_plate(7), COL_LOWER, False, "m2_sponson", z_strips=False)
                x8a, x8b = _xpair(140.0, x_core_out)
                _fill_rect(model, x8a, x8b, z0s, z1s, y_plate(8), COL_LOWER, False, "m2_sponson", z_strips=True)
            for pb_t in (9, 14):
                yc_t = y_plate(pb_t) + 20.0
                if x_core_out > 180.0:
                    _fill_rect(model, xa, xb, z0s, z1s, y_plate(pb_t),     COL_CORE, True,  "m2_sponson", z_strips=False)
                    _fill_rect(model, xa, xb, z0s, z1s, y_plate(pb_t + 3), COL_CORE, False, "m2_sponson", z_strips=False)
                    _fill_rect(model, xa, xb, z0s, z1s, y_plate(pb_t + 4), COL_CORE, False, "m2_sponson", z_strips=True)
                _place_22885_row(model, x_core_out * side, side, z0s, z1s, pb_t, COL_CORE, "m2_sponson")
                _ps(model, slope_pk, COL_UPPER, x_core_out * side, yc_t, zc_s, n_face, N_PZ, "m2_sponson")
            if x_core_out > 180.0:
                xp0, xp1 = _xpair(180.0, x_core_out)
                _fill_rect(model, xp0, xp1, z0s, z1s, y_plate(19), COL_UPPER, False, "m2_sponson", z_strips=False)
            nz_s = int(round((z1s - z0s) / 20.0))
            for iz in range(0, nz_s, 2):
                zc_top = z0s + (iz + 1.0) * 20.0
                w_span = x_core_out - 160.0
                if w_span >= 120.0:
                    _ps(model, "93606", COL_UPPER, (x_core_out - 40.0) * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")
                    _ps(model, "24309", COL_UPPER, 190.0 * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")
                elif w_span >= 80.0:
                    _ps(model, "93606", COL_UPPER, 220.0 * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")
                    _ps(model, "3069b", COL_UPPER, 170.0 * side, y_plate(20), zc_top, N_UP, N_PX,  "m2_sponson")
                elif w_span >= 40.0:
                    _ps(model, "24309", COL_UPPER, 190.0 * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")
                else:
                    _ps(model, "85984", COL_UPPER, 170.0 * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")

        # C) Aft Tapered Teardrop Sponson Fairing (Z = +440..+720, smooth curve ±332 -> ±292 -> ±252 -> ±212 -> ±172!)
        aft_steps = [
            (440.0, 520.0, 300.0, "93606", 480.0),
            (520.0, 600.0, 260.0, "93606", 560.0),
            (600.0, 680.0, 220.0, "93606", 640.0),
            (680.0, 720.0, 180.0, "15068", 700.0),
        ]
        # Continuous longitudinal p=8 tie-beam from Z=+400..+680 on X=±160..±180 locking aft steps directly into main sponson!
        # And lap-bridge across Z=+440 at p=19 on X=±160..±180 via a single continuous Z=400..720? Wait: main p=19 ends at 440;
        # bridge across Z=440 at p=20 on X=±160..±180? No, main p=20 has 160..240, step 0 has 24309 at 190 (160..220).
        # Instead, bridge at p=19 by extending step 0..3's continuous X=±160..±180 strip? Wait: main sponson p=19 is -40..440,
        # step 0 has p=8 spanning 140..300 (which locks directly onto m2_keel p=7!) and step 1 has p=8 on 520..560 (locks onto m2_keel p=7!).
        # To tie step 2 (600..680) and step 3 (680..720) into step 1 (520..600): the continuous p=19 strip on Z=440..720
        # ALREADY spans 440..720 continuously across 520, 600, and 680, AND we tie step 1's p=19 into step 0's p=19!
        for idx_a, (z0s, z1s, x_core_out, slope_pk, zc_s) in enumerate(aft_steps):
            p_base = 3 if idx_a == 0 else (5 if idx_a == 1 else (7 if idx_a == 2 else 9))
            xa_bot, xb_bot = _xpair(160.0, x_core_out - 40.0) if x_core_out >= 220.0 else _xpair(160.0, x_core_out - 20.0)
            xa, xb = _xpair(160.0, max(180.0, x_core_out - 20.0))
            xf0, xf1 = _xpair(160.0, x_core_out)
            if p_base <= 7:
                if x_core_out >= 220.0:
                    _fill_rect(model, xa_bot, xb_bot, z0s, z1s, y_plate(p_base),     COL_LOWER, False, "m2_sponson", z_strips=False)
                    _fill_rect(model, xa_bot, xb_bot, z0s, z1s, y_plate(p_base + 1), COL_LOWER, False, "m2_sponson", z_strips=True)
                    _place_inv_chine(model, side, x_core_out * side, z0s, z1s, p_base, COL_LOWER, "m2_sponson")
                else:
                    _fill_rect(model, xf0, xf1, z0s, z1s, y_plate(p_base),     COL_LOWER, False, "m2_sponson", z_strips=False)
                    _fill_rect(model, xf0, xf1, z0s, z1s, y_plate(p_base + 1), COL_LOWER, False, "m2_sponson", z_strips=True)
                for pp in range(p_base + 2, 9):
                    if pp == 8 and z0s < 560.0:
                        x8a, x8b = _xpair(140.0, x_core_out)
                        _fill_rect(model, x8a, x8b, z0s, min(z1s, 560.0), y_plate(8), COL_LOWER, False, "m2_sponson", z_strips=False)
                        if z1s > 560.0:
                            _fill_rect(model, xf0, xf1, 560.0, z1s, y_plate(8), COL_LOWER, False, "m2_sponson", z_strips=False)
                    else:
                        _fill_rect(model, xf0, xf1, z0s, z1s, y_plate(pp), COL_LOWER, False, "m2_sponson", z_strips=(pp % 2 == 0))
            for pb_t in (9, 14):
                yc_t = y_plate(pb_t) + 20.0
                if x_core_out > 180.0:
                    _fill_rect(model, xa, xb, z0s, z1s, y_plate(pb_t),     COL_CORE, True,  "m2_sponson", z_strips=False)
                    _fill_rect(model, xa, xb, z0s, z1s, y_plate(pb_t + 3), COL_CORE, False, "m2_sponson", z_strips=False)
                    _fill_rect(model, xa, xb, z0s, z1s, y_plate(pb_t + 4), COL_CORE, False, "m2_sponson", z_strips=True)
                _place_22885_row(model, x_core_out * side, side, z0s, z1s, pb_t, COL_CORE, "m2_sponson")
                _ps(model, slope_pk, COL_UPPER, x_core_out * side, yc_t, zc_s, n_face, N_NZ, "m2_sponson")
            if x_core_out > 180.0:
                xp0, xp1 = _xpair(180.0, x_core_out)
                _fill_rect(model, xp0, xp1, z0s, z1s, y_plate(19), COL_UPPER, False, "m2_sponson", z_strips=False)
            nz_s = int(round((z1s - z0s) / 20.0))
            for iz in range(0, nz_s, 2):
                zc_top = z0s + (iz + 1.0) * 20.0
                w_span = x_core_out - 160.0
                if w_span >= 120.0:
                    _ps(model, "93606", COL_UPPER, (x_core_out - 40.0) * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")
                    _ps(model, "24309", COL_UPPER, 190.0 * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")
                elif w_span >= 80.0:
                    _ps(model, "93606", COL_UPPER, 220.0 * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")
                    _ps(model, "3069b", COL_UPPER, 170.0 * side, y_plate(20), zc_top, N_UP, N_PX,  "m2_sponson")
                elif w_span >= 40.0:
                    _ps(model, "24309", COL_UPPER, 190.0 * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")
                else:
                    _ps(model, "85984", COL_UPPER, 170.0 * side, y_plate(20), zc_top, N_UP, zh_in, "m2_sponson")


# =============================================================================
# 4. UPSWEPT 24.6-DEG HINGED CARGO RAMP, TAIL BOOM & TWIN H-TAIL LEVERS (Z = +560..+1260)
# =============================================================================
def _build_tail_boom_and_hinged_ramp(model: LDrawModel, elev_deg: float = 0.0, rud_deg: float = 0.0):
    """Build smooth tapered tail boom (Z=+560..+1260), hinged cargo ramp, and M2 v4 twin dorsal tail levers!"""
    Y_HI = y_plate(39) + 14.0  # +24.0 LDU exact Technic brick pinhole centerline

    # A) Continuous Rigid Upper Tail Boom Spine (Z = +560..+1260, p = 38..44, Y = +2..+50)
    # Bottom deck p=38 inside X=-120..+120: notched at X=-60..+60, Z=780..960 for 32140 lever sweep & 32270 bevels!
    _fill_rect(model, -120.0, 120.0, 560.0,  780.0, y_plate(38), COL_CORE, False, "m2_tailboom", z_strips=True)
    _fill_rect(model, -120.0, -60.0, 780.0,  960.0, y_plate(38), COL_CORE, False, "m2_tailboom", z_strips=True)
    _fill_rect(model,   60.0, 120.0, 780.0,  960.0, y_plate(38), COL_CORE, False, "m2_tailboom", z_strips=True)
    _fill_rect(model, -120.0, 120.0, 960.0, 1260.0, y_plate(38), COL_CORE, False, "m2_tailboom", z_strips=True)

    # Full-length outer Technic brick rails at X = ±70 (exact pinholes at Z=840 & Z=920 for BLUE & GREEN levers!)
    for xs in (-70.0, 70.0):
        _ps(model, "3703", COL_UPPER, xs, y_plate(39),  720.0, N_UP, N_PX, "m2_tailboom")  # 1x16: 560..880
        _ps(model, "3703", COL_UPPER, xs, y_plate(39), 1040.0, N_UP, N_PX, "m2_tailboom")  # 1x16: 880..1200
        _ps(model, "3700", COL_UPPER, xs, y_plate(39), 1220.0, N_UP, N_PX, "m2_tailboom")  # 1x2:  1200..1240
        _ps(model, "6541", COL_UPPER, xs, y_plate(39), 1250.0, N_UP, N_PX, "m2_tailboom")  # 1x1:  1240..1260
    # Forward inner spars X = ±30 stop at Z=760; aft of Z=760, 4 transverse 3894 (1x6) bearing bulkheads carry
    # BOTH longitudinal shafts (X=-20 BLUE Elevator, X=+20 GREEN Rudder) cleanly through exact 3894 pinholes!
    for xs in (-30.0, 30.0):
        _ps(model, "3702", COL_LOWER, xs, y_plate(39), 640.0, N_UP, N_PX, "m2_tailboom")  # 1x8 LBG: 560..720
        _ps(model, "3700", COL_UPPER, xs, y_plate(39), 740.0, N_UP, N_PX, "m2_tailboom")  # 1x2 DBG: 720..760
    for z_bh in (770.0, 970.0, 1130.0, 1230.0):
        _ps(model, "3894", COL_LOWER, 0.0, y_plate(39), z_bh, N_UP, N_PZ, "m2_tailboom")

    # Outer spine shoulder shelves (p=39..40 at X=±80..±120 -> top at y_plate(41), flush with pb=36 SNOT top!)
    for side in (-1, 1):
        xs0, xs1 = (80.0, 120.0) if side == 1 else (-120.0, -80.0)
        _fill_rect(model, xs0, xs1, 560.0, 1260.0, y_plate(39), COL_CORE, False, "m2_tailboom", z_strips=False)
        _fill_rect(model, xs0, xs1, 560.0, 1260.0, y_plate(40), COL_CORE, False, "m2_tailboom", z_strips=True)

    # Continuous p=42 lap-joint roof deck (X=-80..+80, Z=520..1300) notched ONLY for:
    #   - BLUE  lever slot (X=-60..-40, Z=780..880) + BLUE  32270 bevels (X=-40..+20, Z=820..880)
    #   - GREEN lever slot (X=+40..+60, Z=860..960) + GREEN 32270 bevels (X=-20..+40, Z=900..960)
    _fill_rect(model, -80.0,  80.0, 520.0,  780.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)
    _fill_rect(model, -80.0, -60.0, 780.0,  820.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)
    _fill_rect(model, -40.0,  80.0, 780.0,  820.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)
    _fill_rect(model, -80.0, -60.0, 820.0,  860.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)
    _fill_rect(model,  40.0,  80.0, 820.0,  860.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)
    # Continuous X=+20..+40 bridge (Z=820..900) locking Z=860..880 (2431 tile) rigidly into Z=820..860 & Z=880..900!
    _fill_rect(model,  20.0,  40.0, 820.0,  900.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)
    _fill_rect(model, -80.0, -60.0, 860.0,  880.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=False)
    _fill_rect(model,  60.0,  80.0, 860.0,  880.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=False)
    _fill_rect(model, -80.0,  20.0, 880.0,  900.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=False)
    _fill_rect(model,  60.0,  80.0, 880.0,  900.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=False)
    _fill_rect(model, -80.0, -20.0, 900.0,  960.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)
    _fill_rect(model,  60.0,  80.0, 900.0,  960.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)
    _fill_rect(model, -80.0,  80.0, 960.0, 1300.0, y_plate(42), COL_UPPER, False, "m2_tailboom", z_strips=True)

    # Flush Y=+50.0 studless macro-tile dorsal deck (p=43) with clean 1x5 slots for BLUE (-60..-40, 780..880) & GREEN (+40..+60, 860..960)!
    _fill_tiles(model, -80.0,  80.0, 560.0,  780.0, y_plate(43), COL_UPPER, "m2_tailboom")
    _fill_tiles(model, -80.0, -60.0, 780.0,  880.0, y_plate(43), COL_UPPER, "m2_tailboom")
    _fill_tiles(model, -40.0,  80.0, 780.0,  820.0, y_plate(43), COL_UPPER, "m2_tailboom")
    _ps(model, "69729", COL_UPPER,  20.0, y_plate(43), 840.0, N_UP, N_PZ, "m2_tailboom")  # 2x6: X=-40..+80, Z=820..860
    _ps(model, "2431",  COL_UPPER,   0.0, y_plate(43), 870.0, N_UP, N_PZ, "m2_tailboom")  # 1x4: X=-40..+40, Z=860..880 (grips +20..+40!)
    _fill_tiles(model,  60.0,  80.0, 860.0,  960.0, y_plate(43), COL_UPPER, "m2_tailboom")
    _ps(model, "6636",  COL_UPPER, -20.0, y_plate(43), 890.0, N_UP, N_PZ, "m2_tailboom")  # 1x6: X=-80..+40, Z=880..900
    _ps(model, "69729", COL_UPPER, -20.0, y_plate(43), 920.0, N_UP, N_PZ, "m2_tailboom")  # 2x6: X=-80..+40, Z=900..940
    _ps(model, "6636",  COL_UPPER, -20.0, y_plate(43), 950.0, N_UP, N_PZ, "m2_tailboom")  # 1x6: X=-80..+40, Z=940..960
    _fill_tiles(model, -80.0,  80.0, 960.0, 1260.0, y_plate(43), COL_UPPER, "m2_tailboom")

    for sx in (-1.0, 1.0):
        zh_in = N_NX if sx > 0 else N_PX
        for zc in range(580, 1260, 40):
            _ps(model, "24309", COL_UPPER, 110.0 * sx, y_plate(41), float(zc), N_UP, zh_in, "m2_tailboom")

    # A2) M2 v4 TWIN DORSAL H-TAIL CONTROL LEVERS & PARALLEL LONGITUDINAL DRIVESHAFTS (Y = +24.0)
    # Note: LDraw Y = -World Y, so local +Z (60-LDU 4L arm) -> LDraw -Y = World +Y UP!
    R_32140_LEVER_0 = _orient_axes((0.0, 0.0, -1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # axlehole X, 4L UP (+Y_world), foot FWD (-Z)
    R_43093_TO_PX   = _orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0))  # pin -X (into lever), axle +X (into knob)
    R_43093_TO_NX   = _orient_axes((1.0,  0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0,  1.0))  # pin +X (into lever), axle -X (into knob)
    R_KNOB_PX       = _orient_axes((0.0,  1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # 32474 hole faces +X (for -X lever)
    R_KNOB_NX       = _orient_axes((0.0, -1.0, 0.0), (1.0,  0.0, 0.0), (0.0, 0.0, 1.0))  # 32474 hole faces -X (for +X lever)

    # 1) BLUE ELEVATOR LEVER (X=-50, Y=+24, Z=+840) -> 32270 (0,24,840) -> 32270 (-20,24,860) -> X=-20 shaft to Z=+1420!
    R_EL_LEV = _rot_x_world(-elev_deg)
    model.place_ldu("3707",  BLACK,    0.0, Y_HI, 840.0, mat_mul3(R_EL_LEV, R_PIN_X),         custom_shape="m2_htail_ctrl")  # 8L: X=-80..+80
    model.place_ldu("32270", BLACK,    0.0, Y_HI, 840.0, R_GEAR_X,                            custom_shape="m2_htail_ctrl")  # circular bevel
    model.place_ldu("32140", COL_ELEV,-50.0, Y_HI, 840.0, mat_mul3(R_EL_LEV, R_32140_LEVER_0), custom_shape="m2_htail_ctrl")
    dy_e, dz_e = _rot_pt_x(60.0, 0.0, elev_deg)
    model.place_ldu("43093", BLACK,  -60.0, Y_HI + dy_e, 840.0 + dz_e, mat_mul3(R_EL_LEV, R_43093_TO_NX), custom_shape="m2_htail_ctrl")
    model.place_ldu("32474", BLACK,  -74.0, Y_HI + dy_e, 840.0 + dz_e, mat_mul3(R_EL_LEV, R_KNOB_PX),     custom_shape="m2_htail_ctrl")
    # BLUE longitudinal Elevator shaft along X = -20.0, Y = +24.0 (Z = +850..+1420):
    model.place_ldu("32270", BLACK,  -20.0, Y_HI,  860.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("3708",  BLACK,  -20.0, Y_HI,  970.0, R_PIN_Z,  custom_shape="m2_htail_ctrl")
    model.place_ldu("6538b", BLACK,  -20.0, Y_HI, 1090.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("3708",  BLACK,  -20.0, Y_HI, 1210.0, R_PIN_Z,  custom_shape="m2_htail_ctrl")
    model.place_ldu("6538b", BLACK,  -20.0, Y_HI, 1340.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("3705",  BLACK,  -20.0, Y_HI, 1380.0, R_PIN_Z,  custom_shape="m2_htail_ctrl")

    # 2) GREEN RUDDER LEVER (X=+50, Y=+24, Z=+920) -> 32270 (0,24,920) -> 32270 (+20,24,940) -> X=+20 shaft to Z=+1440!
    R_RD_LEV = _rot_x_world(-rud_deg)
    model.place_ldu("3705",  BLACK,   35.0, Y_HI, 920.0, mat_mul3(R_RD_LEV, R_PIN_X),         custom_shape="m2_htail_ctrl")  # 4L: X=-5..+75 (clears X=-20!)
    model.place_ldu("32270", BLACK,    0.0, Y_HI, 920.0, R_GEAR_X,                            custom_shape="m2_htail_ctrl")  # circular bevel
    model.place_ldu("32140", COL_RUDD, 50.0, Y_HI, 920.0, mat_mul3(R_RD_LEV, R_32140_LEVER_0), custom_shape="m2_htail_ctrl")
    dy_r, dz_r = _rot_pt_x(60.0, 0.0, rud_deg)
    model.place_ldu("43093", BLACK,   60.0, Y_HI + dy_r, 920.0 + dz_r, mat_mul3(R_RD_LEV, R_43093_TO_PX), custom_shape="m2_htail_ctrl")
    model.place_ldu("32474", BLACK,   74.0, Y_HI + dy_r, 920.0 + dz_r, mat_mul3(R_RD_LEV, R_KNOB_NX),     custom_shape="m2_htail_ctrl")
    # GREEN longitudinal Rudder shaft along X = +20.0, Y = +24.0 (Z = +930..+1440):
    model.place_ldu("32270", BLACK,   20.0, Y_HI,  940.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("3708",  BLACK,   20.0, Y_HI, 1050.0, R_PIN_Z,  custom_shape="m2_htail_ctrl")
    model.place_ldu("6538b", BLACK,   20.0, Y_HI, 1170.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("3707",  BLACK,   20.0, Y_HI, 1250.0, R_PIN_Z,  custom_shape="m2_htail_ctrl")
    model.place_ldu("6538b", BLACK,   20.0, Y_HI, 1340.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("32073", LBG,     20.0, Y_HI, 1390.0, R_PIN_Z,  custom_shape="m2_htail_ctrl")

    # B) Tapered Macro-Tile SNOT Tail-Boom Side Walls (backing_layers=3 -> 22885 on X=±120..±140, skin X=±172!)
    for side in (-1, 1):
        x_w0, x_w1 = (120.0, 160.0) if side == 1 else (-160.0, -120.0)
        for pb_w in (9, 12, 15, 18, 21):
            _fill_rect(model, x_w0, x_w1, 560.0, 720.0, y_plate(pb_w), COL_CORE, True, "m2_tailboom", z_strips=(pb_w % 2 == 1))
        _fill_rect(model, x_w0, x_w1, 560.0, 720.0, y_plate(24), COL_UPPER, False, "m2_tailboom", z_strips=True)
        _fill_rect(model, x_w0, x_w1, 560.0, 720.0, y_plate(25), COL_UPPER, False, "m2_tailboom", z_strips=False)

    tier_extents = [
        (36, 560.0, 1260.0),  # Upper boom wall: Y=-14..+26 (all the way to H-tail!)
        (31, 560.0, 1140.0),  # Mid-upper boom:  Y=-54..-14
        (26, 560.0, 1040.0),  # Mid boom:        Y=-94..-54
        (21, 720.0,  940.0),  # Mid-lower boom:  Y=-134..-94 (aft of sponson!)
        (16, 720.0,  840.0),  # Lower boom:      Y=-174..-134 (aft of sponson!)
    ]
    for side in (-1, 1):
        for pb_t, z0_t, z1_t in tier_extents:
            _build_macro_tile_snot_wall(
                model, side, 172.0 * side, z0_t, z1_t, p_bot=pb_t, n_tiers=1,
                color=COL_UPPER, tag="m2_tailboom", backing_layers=3,
            )
        # Smooth LBG inverted bevel fairings (3665 45-deg + 24201 curved) beneath all 4 tail-boom steps (X=±130)!
        for pb_above, z_step in ((21, 840.0), (26, 940.0), (31, 1040.0), (36, 1140.0)):
            _ps(model, "3665",  COL_LOWER, 130.0 * side, y_plate(pb_above - 3), z_step + 10.0, N_UP, N_NZ, "m2_tailboom")
            _ps(model, "24201", COL_LOWER, 130.0 * side, y_plate(pb_above - 2), z_step + 70.0, N_UP, N_NZ, "m2_tailboom")

    # Smooth horizontal belly closure beneath tail boom behind the cargo ramp (Z = +1160..+1260, p = 36..37)
    _fill_rect(model, -120.0, 120.0, 1160.0, 1260.0, y_plate(36), COL_LOWER, False, "m2_tailboom", z_strips=False)
    _fill_rect(model, -120.0, 120.0, 1160.0, 1260.0, y_plate(37), COL_LOWER, False, "m2_tailboom", z_strips=True)

    # C) REAL TECHNIC-HINGED 24.6-DEG SMOOTH MACRO-TILE REAR CARGO RAMP (Z = +590..+1150, Y = -280..-14!)
    _fill_rect(model, -120.0, 120.0, 560.0, 580.0, y_plate(1), COL_LOWER, False, "m2_ramp", z_strips=False)
    for x_b0, x_b1 in ((-80.0, -60.0), (60.0, 80.0)):
        _fill_rect(model, x_b0, x_b1, 560.0, 580.0, y_plate(2), COL_LOWER, False, "m2_ramp", z_strips=True)
        _fill_rect(model, x_b0, x_b1, 540.0, 580.0, y_plate(3), COL_LOWER, False, "m2_ramp", z_strips=True)
        _fill_rect(model, x_b0, x_b1, 540.0, 580.0, y_plate(4), COL_LOWER, False, "m2_ramp", z_strips=True)

    phi = math.radians(24.6)
    cp, sp = math.cos(phi), math.sin(phi)
    n_out = (0.0, -cp, sp)
    u_aft = (0.0,  sp, cp)
    y_piv = y_plate(3) + 14.0   # -264.0 LDU
    z_piv = 590.0               # On-grid Z=580..600, clears m2_keel Z<=560 and sill Z<=580 completely!

    def _pr(pk: str, col: int, xc: float, u_norm: float, v_along: float, zh_vec, tag: str = "m2_ramp"):
        wy = y_piv + u_norm * n_out[1] + v_along * u_aft[1]
        wz = z_piv + u_norm * n_out[2] + v_along * u_aft[2]
        _ps(model, pk, col, xc, wy, wz, n_out, zh_vec, tag)

    # 4 Technic Friction-Pin Hinges across X = -100, -40, +40, +100!
    for x_fix, x_pin, x_tlt in ((-110.0, -100.0, -90.0), (-50.0, -40.0, -30.0), (50.0, 40.0, 30.0), (110.0, 100.0, 90.0)):
        _ps(model, "3023", COL_LOWER, x_fix, y_plate(2), 580.0, N_UP, N_PX, "m2_ramp")
        _ps(model, "6541", COL_LOWER, x_fix, y_plate(3), z_piv, N_UP, N_PX, "m2_ramp")
        model.place_ldu("2780", COL_GLASS, x_pin, y_piv, z_piv, R_PIN_X, custom_shape="m2_ramp")
        _pr("6541", COL_LOWER, x_tlt, -14.0,  0.0, N_PX,  "m2_ramp")
        _pr("3024", COL_LOWER, x_tlt,  10.0,  0.0, u_aft, "m2_ramp")
        _pr("3023", COL_LOWER, x_tlt,  18.0, 10.0, N_PX,  "m2_ramp")

    for x_c in (-80.0, 0.0, 80.0):
        _pr("3029", COL_LOWER, x_c, 10.0, 130.0, N_PX, "m2_ramp")
        _pr("3029", COL_LOWER, x_c, 10.0, 370.0, N_PX, "m2_ramp")
        _pr("3032", COL_LOWER, x_c, 10.0, 550.0, N_PX, "m2_ramp")
    for v_c in (70.0, 150.0, 230.0, 310.0, 390.0, 470.0, 550.0):
        _pr("3029", COL_LOWER, 0.0, 18.0, v_c, u_aft, "m2_ramp")
    _pr("3460", COL_LOWER, -40.0, 18.0, 600.0, u_aft, "m2_ramp")
    _pr("3710", COL_LOWER,  80.0, 18.0, 600.0, u_aft, "m2_ramp")
    for v_c in (70.0, 190.0, 310.0, 430.0, 550.0):
        _pr("10202", COL_LOWER, -60.0, 26.0, v_c, u_aft, "m2_ramp")
        _pr("10202", COL_LOWER,  60.0, 26.0, v_c, u_aft, "m2_ramp")


# =============================================================================
# 5. LIVE MANUAL TWIN-FIN H-TAIL EMPENNAGE (M2 v4: ELEVATOR ±25° + TWIN RUDDERS ±25°)
# =============================================================================
def _build_htail_empennage(model: LDrawModel, elev_deg: float = 0.0, rud_deg: float = 0.0):
    """Build fixed horizontal stabilizer (Z=+1220..+1500), zero-crossing Elevator/Rudder gearboxes,
    full-span Live Elevator (Z=+1530 hinge, ±25 deg) & Synchronized Twin Live Vertical Rudders (Z=+1450 hinge, ±25 deg)!"""
    Y_HI = y_plate(39) + 14.0  # +24.0 LDU (Rudder cross-shaft + Elevator hinge shaft)
    Y_LO = Y_HI - 20.0         # +4.0 LDU  (BLUE Elevator 10928 underpass strictly below Z=+1450 Rudder cross-shaft!)
    Z_RUD_PIV  = 1450.0
    Z_ELEV_PIV = 1530.0
    R_4274_UP  = pin4274_orient(N_UP)

    # -------------------------------------------------------------------------
    # A) FIXED HORIZONTAL STABILIZER (X = -380..+380, Z = +1220..+1500, p = 38..43)
    # -------------------------------------------------------------------------
    # Bottom skin deck (p=38, LBG 71): notched at center gearbox (X=-80..+60, Z=1400..1500)
    # and outboard fin bevel pockets (X=±360..±380, Z=1420..1480), with X-spanning plates at Z=1400..1420 & 1480..1500!
    _fill_rect(model, -380.0, -180.0, 1220.0, 1400.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=True)
    _fill_rect(model,  180.0,  380.0, 1220.0, 1400.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=True)
    _fill_rect(model, -180.0,  180.0, 1260.0, 1400.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=True)
    # Aft band Z=1400..1500 on p=38: continuous Z-spanning plates lock Z=1400..1420 rib directly to Z=1480..1500 rear spar!
    _fill_rect(model, -360.0,  -80.0, 1400.0, 1500.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=True)
    _fill_rect(model,   60.0,  340.0, 1400.0, 1500.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=True)
    _fill_rect(model,  340.0,  360.0, 1400.0, 1480.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=True)
    _ps(model, "3023", COL_LOWER, 360.0, y_plate(38), 1490.0, N_UP, N_PZ, "m2_htail_stab")  # 1x2: X=+340..+380 grips 6541 @ +370!
    _fill_rect(model,  360.0,  380.0, 1400.0, 1420.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=False)
    _fill_rect(model, -380.0, -360.0, 1400.0, 1420.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=False)
    _fill_rect(model, -380.0, -360.0, 1480.0, 1500.0, y_plate(38), COL_LOWER, False, "m2_htail_stab", z_strips=False)

    # Sleek LBG under-stabilizer tailcone fairing (p=35..37, Y=-22..+2, X=-100..+80) enclosing the BLUE 10928 underpass!
    # Monolithic 2x8 (3034: -100..+60) + 1x2 (3023: +60..+80) clutch solidly into BOTH X=-100..-80 & X=+60..+80 walls!
    for zt_c in (1400.0, 1440.0, 1480.0):
        _ps(model, "3034", COL_LOWER, -20.0, y_plate(35), zt_c, N_UP, N_PZ, "m2_htail_stab")  # 2x8: -100..+60
        _ps(model, "3023", COL_LOWER,  70.0, y_plate(35), zt_c, N_UP, N_PX, "m2_htail_stab")  # 1x2 along Z: +60..+80!
    for x_s0, x_s1 in ((-100.0, -80.0), (60.0, 80.0)):
        _fill_rect(model, x_s0, x_s1, 1380.0, 1500.0, y_plate(36), COL_LOWER, False, "m2_htail_stab", z_strips=True)
        _fill_rect(model, x_s0, x_s1, 1380.0, 1500.0, y_plate(37), COL_LOWER, False, "m2_htail_stab", z_strips=True)
    # Front wall of tailcone pocket (Z=1380..1400, locks p=35 bottom <-> p=38 stab deck across X=-80..+60!)
    _fill_rect(model, -80.0,  60.0, 1380.0, 1400.0, y_plate(36), COL_LOWER, False, "m2_htail_stab", z_strips=False)
    _fill_rect(model, -80.0,  60.0, 1380.0, 1400.0, y_plate(37), COL_LOWER, False, "m2_htail_stab", z_strips=False)

    # Full-span Structural Technic Spars at Z=1310 & Z=1390 (3702 exact pinholes carry X=-20 BLUE & X=+20 GREEN shafts!)
    for z_sp in (1310.0, 1390.0):
        _ps(model, "3703", COL_UPPER, -240.0, y_plate(39), z_sp, N_UP, N_PZ, "m2_htail_stab")  # 1x16: -400..-80
        _ps(model, "3702", COL_LOWER,    0.0, y_plate(39), z_sp, N_UP, N_PZ, "m2_htail_stab")  # 1x8:   -80..+80
        _ps(model, "3703", COL_UPPER,  240.0, y_plate(39), z_sp, N_UP, N_PZ, "m2_htail_stab")  # 1x16:  +80..+400
    # Front closing rib (Z=1260..1280): center 3702 (X=-80..+80) passes BOTH X=-20 & X=+20 shafts cleanly!
    _fill_rect(model, -380.0, -80.0, 1260.0, 1280.0, y_plate(39), COL_UPPER, True, "m2_htail_stab", z_strips=False)
    _ps(model, "3702", COL_LOWER, 0.0, y_plate(39), 1270.0, N_UP, N_PZ, "m2_htail_stab")
    _fill_rect(model,   80.0, 380.0, 1260.0, 1280.0, y_plate(39), COL_UPPER, True, "m2_htail_stab", z_strips=False)

    # Mid-aft structural box-rib wall at Z=1400..1420 (outboard of center gearbox: X=-380..-80 & X=+60..+380!)
    # Locks ALL aft p=38 bottom plates, p=42 top plates & both raised fin-root fillet strakes rigidly into 1 chain!
    _fill_rect(model, -380.0, -80.0, 1400.0, 1420.0, y_plate(39), COL_UPPER, True, "m2_htail_stab", z_strips=False)
    _fill_rect(model,   60.0, 380.0, 1400.0, 1420.0, y_plate(39), COL_UPPER, True, "m2_htail_stab", z_strips=False)
    # Bridge p=38 bottom plates Z=1420..1480 directly into Z=1400..1420 rib AND Z=1480..1500 rear spar (all 2x4 3020 longitudinal!)
    # Note: p=38 at Z=1420..1480 sits under Z=1460..1480 open bay -> add 1x1 vertical spacer bricks at Z=1460..1480 clear of ribs/shaft!
    for x_sp in (-310.0, -270.0, -230.0, -190.0, -110.0, 110.0, 210.0, 250.0, 290.0, 350.0):
        # Z=1460..1480 is 10 LDU aft of Z=1450 Rudder cross-shaft (Z=[1444,1456]) -> +4.0 LDU clear!
        if abs(x_sp) == 350.0:
            continue  # 32316 bearing rib occupies X=±350!
        _ps(model, "3005", COL_UPPER, x_sp, y_plate(39), 1470.0, N_UP, N_PZ, "m2_htail_stab")

    # Rear closing spar at Z = +1490 (segmented cleanly around the 4 stationary 32316 bearing ribs at X = ±170, ±350!)
    _ps(model, "3702", COL_LOWER, 0.0, y_plate(39), 1490.0, N_UP, N_PZ, "m2_htail_stab")  # -80..+80 (hole @ -20 = BLUE upper bearing!)
    for sx in (-1, 1):
        _fill_rect(model, 80.0 if sx > 0 else -140.0, 140.0 if sx > 0 else -80.0, 1480.0, 1500.0, y_plate(39), COL_UPPER, True, "m2_htail_stab")
        _fill_rect(model, 180.0 if sx > 0 else -320.0, 320.0 if sx > 0 else -180.0, 1480.0, 1500.0, y_plate(39), COL_UPPER, True, "m2_htail_stab")
        _ps(model, "6541", COL_UPPER, 370.0 * sx, y_plate(39), 1490.0, N_UP, N_PZ, "m2_htail_stab")  # X=±360..±380

    # 4 Stationary 32316 (5L, R_LONG_Z) Bearing Ribs at X = ±170, ±350 (carry BOTH Z=1450 Rudder Cross-Shaft & Z=1530 Elevator Shaft!)
    for sx in (-1, 1):
        for x_rib, x_anc in ((170.0 * sx, 150.0 * sx), (350.0 * sx, 330.0 * sx)):
            x_pin = 0.5 * (x_rib + x_anc)
            model.place_ldu("32316", DBG, x_rib, Y_HI, 1490.0, R_LONG_Z, custom_shape="m2_htail_ctrl")
            for z_anc in (1470.0, 1490.0):
                _ps(model, "6541", COL_UPPER, x_anc, y_plate(39), z_anc, N_UP, N_PX, "m2_htail_stab")
                model.place_ldu("2780", BLACK, x_pin, Y_HI, z_anc, R_PIN_X, custom_shape="m2_htail_ctrl")

    # Top fixed stabilizer deck (p=42, Z=1260..1500): notched ONLY at center gearbox (X=-40..+60, Z=1400..1480)
    # and outboard fin bevel pockets (X=±360..±380, Z=1420..1480), completely bridged over by p=43 studless macro-tiles!
    _fill_rect(model, -380.0,  -80.0, 1260.0, 1400.0, y_plate(42), COL_UPPER, False, "m2_htail_stab", z_strips=True)
    _fill_rect(model,   80.0,  380.0, 1260.0, 1400.0, y_plate(42), COL_UPPER, False, "m2_htail_stab", z_strips=True)
    _fill_rect(model,  -80.0,   80.0, 1300.0, 1400.0, y_plate(42), COL_UPPER, False, "m2_htail_stab", z_strips=True)
    _fill_rect(model, -360.0,  -40.0, 1400.0, 1480.0, y_plate(42), COL_UPPER, False, "m2_htail_stab", z_strips=True)
    _fill_rect(model,   60.0,  360.0, 1400.0, 1480.0, y_plate(42), COL_UPPER, False, "m2_htail_stab", z_strips=True)
    for sx in (-1, 1):
        xo0, xo1 = (360.0, 380.0) if sx > 0 else (-380.0, -360.0)
        _fill_rect(model, xo0, xo1, 1400.0, 1420.0, y_plate(42), COL_UPPER, False, "m2_htail_stab", z_strips=False)
    _fill_rect(model, -380.0,  380.0, 1480.0, 1500.0, y_plate(42), COL_UPPER, False, "m2_htail_stab", z_strips=False)

    # 100% studless macro-tile upper skin on fixed stabilizer (p=43, Z=1260..1500 -> flush Y=+50.0!)
    _fill_tiles(model, -380.0, 380.0, 1260.0, 1400.0, y_plate(43), COL_UPPER, "m2_htail_stab")
    for zt in (1420.0, 1460.0):
        _ps(model, "69729", COL_UPPER,  -40.0, y_plate(43), zt, N_UP, N_PZ, "m2_htail_stab")
        _ps(model, "69729", COL_UPPER,   80.0, y_plate(43), zt, N_UP, N_PZ, "m2_htail_stab")
        _ps(model, "69729", COL_UPPER, -160.0, y_plate(43), zt, N_UP, N_PZ, "m2_htail_stab")
        _ps(model, "69729", COL_UPPER,  200.0, y_plate(43), zt, N_UP, N_PZ, "m2_htail_stab")
        _ps(model, "87079", COL_UPPER, -260.0, y_plate(43), zt, N_UP, N_PZ, "m2_htail_stab")
        _ps(model, "26603", COL_UPPER, -330.0, y_plate(43), zt, N_UP, N_PZ, "m2_htail_stab")
        _ps(model, "26603", COL_UPPER,  290.0, y_plate(43), zt, N_UP, N_PZ, "m2_htail_stab")
        _ps(model, "3068b", COL_UPPER,  340.0, y_plate(43), zt, N_UP, N_PZ, "m2_htail_stab")
    _fill_tiles(model, -360.0, 360.0, 1480.0, 1500.0, y_plate(43), COL_GLASS, "m2_htail_stab")
    # Symmetrical inner fin-root aerodynamic fillet strakes (X=±360..±380, Z=1400..1500, p=45 Y=+58..+66 -> +4 LDU over Port bevel!)
    for sx in (-1, 1):
        xf_s = 370.0 * sx
        for zr_s in (1410.0, 1490.0):
            _ps(model, "3024", COL_UPPER, xf_s, y_plate(43), zr_s, N_UP, N_PZ, "m2_htail_stab")
            _ps(model, "3024", COL_UPPER, xf_s, y_plate(44), zr_s, N_UP, N_PZ, "m2_htail_stab")
        _ps(model, "2431",  COL_UPPER, xf_s, y_plate(45), 1440.0, N_UP, N_PX, "m2_htail_stab")
        _ps(model, "3070b", COL_UPPER, xf_s, y_plate(45), 1490.0, N_UP, N_PZ, "m2_htail_stab")

    # Smooth curved leading edge outboard of tail boom (Z=1220..1260, X=±180..±380)
    for xc in (-360.0, -320.0, -280.0, -240.0, -200.0, 200.0, 240.0, 280.0, 320.0, 360.0):
        _ps(model, "15068", COL_UPPER, xc, y_plate(39), 1240.0, N_UP, N_PZ, "m2_htail_stab")

    # -------------------------------------------------------------------------
    # B) ZERO-CROSSING REAR GEARBOX: BLUE 10928 UNDERPASS + GREEN RUDDER CROSS-SHAFT
    # -------------------------------------------------------------------------
    model.place_ldu("10928", DBG,   -20.0, Y_HI, 1410.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("10928", DBG,   -20.0, Y_LO, 1410.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("3705",  BLACK, -20.0, Y_LO, 1440.0, R_PIN_Z,  custom_shape="m2_htail_ctrl")
    model.place_ldu("10928", DBG,   -20.0, Y_LO, 1470.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("10928", DBG,   -20.0, Y_HI, 1470.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    R_6536_VERT = _orient_axes((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0))
    model.place_ldu("6536",  LBG,   -60.0, Y_LO, 1470.0, R_6536_VERT, custom_shape="m2_htail_ctrl")
    model.place_ldu("2780",  BLACK, -60.0, Y_HI, 1480.0, R_PIN_Z,     custom_shape="m2_htail_ctrl")
    model.place_ldu("2780",  BLACK, -60.0, Y_LO, 1460.0, R_PIN_Z,     custom_shape="m2_htail_ctrl")
    model.place_ldu("32523", DBG,   -40.0, Y_LO, 1450.0, R_BEAM_X_HZ, custom_shape="m2_htail_ctrl")
    model.place_ldu("4519",  LBG,   -20.0, Y_HI, 1490.0, R_PIN_Z,  custom_shape="m2_htail_ctrl")
    model.place_ldu("32270", BLACK, -20.0, Y_HI, 1510.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")

    model.place_ldu("32270", BLACK,  20.0, Y_HI, 1430.0, R_GEAR_Z, custom_shape="m2_htail_ctrl")
    model.place_ldu("32270", BLACK,  40.0, Y_HI, Z_RUD_PIV, R_GEAR_X, custom_shape="m2_htail_ctrl")
    model.place_ldu("3707",  BLACK,   0.0, Y_HI, Z_RUD_PIV, R_PIN_X,  custom_shape="m2_htail_ctrl")
    for sx in (-1, 1):
        model.place_ldu("6538b", BLACK,  80.0 * sx, Y_HI, Z_RUD_PIV, R_GEAR_X, custom_shape="m2_htail_ctrl")
        model.place_ldu("3708",  BLACK, 200.0 * sx, Y_HI, Z_RUD_PIV, R_PIN_X,  custom_shape="m2_htail_ctrl")
        model.place_ldu("6538b", BLACK, 320.0 * sx, Y_HI, Z_RUD_PIV, R_GEAR_X, custom_shape="m2_htail_ctrl")
        model.place_ldu("4519",  LBG,   350.0 * sx, Y_HI, Z_RUD_PIV, R_PIN_X,  custom_shape="m2_htail_ctrl")
        model.place_ldu("32270", BLACK, 370.0 * sx, Y_HI, Z_RUD_PIV, R_GEAR_X, custom_shape="m2_htail_ctrl")

    # -------------------------------------------------------------------------
    # C) LIVE FULL-SPAN HORIZONTAL ELEVATOR (X = -340..+340, Pivot Z=+1530, Y=+24, ±25 deg!)
    # -------------------------------------------------------------------------
    R_EL = _rot_x_world(+elev_deg)
    el_ey = (0.0, math.cos(math.radians(-elev_deg)), math.sin(math.radians(-elev_deg)))
    el_ez = (0.0, -math.sin(math.radians(-elev_deg)), math.cos(math.radians(-elev_deg)))
    R_32140_ELEV = _orient_axes((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    R_48989_ELEV = _orient_axes((1.0, 0.0, 0.0), ( 0.0, 0.0, 1.0), (0.0,-1.0, 0.0))
    R_4274_EL    = pin4274_orient(el_ey)

    def _el_pt(x: float, vy: float, vw: float):
        dy, dz = _rot_pt_x(vy, vw, -elev_deg)
        return (x, Y_HI + dy, Z_ELEV_PIV + dz)

    def _el_sys(pk: str, col: int, x: float, vy: float, vw: float, zh_vec=None):
        wx, wy, wz = _el_pt(x, vy, vw)
        _ps(model, pk, col, wx, wy, wz, el_ey, el_ez if zh_vec is None else zh_vec, "m2_htail_elev")

    model.place_ldu("32270", BLACK, 0.0, Y_HI, Z_ELEV_PIV, R_GEAR_X, custom_shape="m2_htail_elev")  # circular bevel
    model.place_ldu("3707",  BLACK, 0.0, Y_HI, Z_ELEV_PIV, mat_mul3(R_EL, R_PIN_X),  custom_shape="m2_htail_elev")
    for sx in (-1, 1):
        model.place_ldu("6538b", BLACK,  80.0 * sx, Y_HI, Z_ELEV_PIV, R_GEAR_X, custom_shape="m2_htail_elev")
        model.place_ldu("3708",  BLACK, 200.0 * sx, Y_HI, Z_ELEV_PIV, mat_mul3(R_EL, R_PIN_X),  custom_shape="m2_htail_elev")
        model.place_ldu("6538b", BLACK, 320.0 * sx, Y_HI, Z_ELEV_PIV, R_GEAR_X, custom_shape="m2_htail_elev")
        model.place_ldu("32062", BLACK, 340.0 * sx, Y_HI, Z_ELEV_PIV, mat_mul3(R_EL, R_PIN_X),  custom_shape="m2_htail_elev")

    for sx in (-1, 1):
        for x_horn, x_48 in ((110.0 * sx, 130.0 * sx), (250.0 * sx, 270.0 * sx)):
            x_p = 0.5 * (x_horn + x_48)
            model.place_ldu("32140", COL_ELEV, x_horn, Y_HI, Z_ELEV_PIV, mat_mul3(R_EL, R_32140_ELEV), custom_shape="m2_htail_elev")
            w48 = _el_pt(x_48, 0.0, 40.0)
            model.place_ldu("48989", LBG, w48[0], w48[1], w48[2], mat_mul3(R_EL, R_48989_ELEV), custom_shape="m2_htail_elev")
            for vw_p in (20.0, 60.0):
                wp = _el_pt(x_p, 0.0, vw_p)
                model.place_ldu("2780", BLACK, wp[0], wp[1], wp[2], mat_mul3(R_EL, R_PIN_X), custom_shape="m2_htail_elev")
            w42 = _el_pt(x_48, 10.0, 40.0)
            model.place_ldu("4274", LBG, w42[0], w42[1], w42[2], R_4274_EL, custom_shape="m2_htail_elev")

    def _el_strip_1x(x0: float, x1: float, vy: float, vw_c: float, is_tile: bool):
        table = TILE_1X if is_tile else PLATE_1X
        nx = int(round((x1 - x0) / 20.0))
        ix = 0
        while ix < nx:
            rem = nx - ix
            for w, pk in table:
                if rem >= w:
                    _el_sys(pk, COL_UPPER, x0 + (ix + 0.5 * w) * 20.0, vy, vw_c)
                    ix += w
                    break

    def _el_strip_2x(x0: float, x1: float, vy: float, vw_c: float, is_tile: bool):
        table = TILE_2X if is_tile else PLATE_2X
        nx = int(round((x1 - x0) / 20.0))
        ix = 0
        while ix < nx:
            rem = nx - ix
            for w, pk in table:
                if rem >= w and (rem - w == 0 or rem - w >= 2):
                    _el_sys(pk, COL_UPPER, x0 + (ix + 0.5 * w) * 20.0, vy, vw_c)
                    ix += w
                    break
            else:
                _el_sys("3069b" if is_tile else "3023", COL_UPPER, x0 + (ix + 0.5) * 20.0, vy, vw_c, N_PX)
                ix += 1

    _el_strip_1x(-340.0, -20.0, 10.0, 20.0, is_tile=False)
    _el_strip_1x(  20.0, 340.0, 10.0, 20.0, is_tile=False)
    _el_strip_2x(-340.0, 340.0, 10.0, 50.0, is_tile=False)
    _el_strip_2x(-340.0, 340.0, 18.0, 30.0, is_tile=True)
    _el_strip_1x(-340.0, 340.0, 18.0, 60.0, is_tile=True)

    # -------------------------------------------------------------------------
    # D) TWIN SWEPT VERTICAL STABILIZERS + SYNCHRONIZED LIVE VERTICAL RUDDERS (±25 deg!)
    # -------------------------------------------------------------------------
    fixed_fin_tiers = [
        (27, 1300.0, 1600.0, COL_LOWER),
        (32, 1280.0, 1600.0, COL_LOWER),
        (37, 1260.0, 1600.0, COL_UPPER),
        (42, 1280.0, 1600.0, COL_UPPER),
        (47, 1300.0, 1440.0, COL_UPPER),
        (52, 1320.0, 1440.0, COL_UPPER),
        (57, 1340.0, 1440.0, COL_UPPER),
        (62, 1360.0, 1440.0, COL_UPPER),
        (67, 1380.0, 1440.0, COL_UPPER),
        (72, 1400.0, 1440.0, COL_UPPER),
    ]

    R_RUD = _rot_y_world(-rud_deg)
    a_r = math.radians(-rud_deg)
    cr, sr = math.cos(a_r), math.sin(a_r)
    rud_ex = (cr, 0.0, -sr)
    rud_ez = (sr, 0.0,  cr)
    R_6536_RUD = _orient_axes((0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0))

    def _skin_strip(x_f: float, nf, yc: float, z_a: float, z_b: float, col_t: int, upper_only: bool, tag: str = "m2_htail_fin"):
        nz_s = int(round((z_b - z_a) / 20.0))
        if nz_s <= 0:
            return
        iz = 0
        if upper_only:
            while iz < nz_s:
                rem = nz_s - iz
                for w, pk in TILE_1X:
                    if rem >= w:
                        _ps(model, pk, col_t, x_f, yc + 10.0, z_a + (iz + 0.5 * w) * 20.0, nf, N_UP, tag)
                        iz += w
                        break
        else:
            while iz < nz_s:
                rem = nz_s - iz
                placed = False
                for w, pk in TILE_2X:
                    if rem >= w and (rem - w == 0 or rem - w >= 2):
                        _ps(model, pk, col_t, x_f, yc, z_a + (iz + 0.5 * w) * 20.0, nf, N_UP, tag)
                        iz += w
                        placed = True
                        break
                if not placed:
                    _ps(model, "3069b", col_t, x_f, yc, z_a + (iz + 0.5) * 20.0, nf, N_PZ, tag)
                    iz += 1

    for side in (-1, 1):
        xf = 390.0 * side
        x_in  = xf - 10.0 * side
        x_out = xf + 10.0 * side
        n_in  = N_NX if side == 1 else N_PX
        n_out = N_PX if side == 1 else N_NX

        _fill_rect(model, xf - 10.0, xf + 10.0, 1320.0, 1600.0, y_plate(25), COL_LOWER, False, "m2_htail_fin", z_strips=True)
        _fill_rect(model, xf - 10.0, xf + 10.0, 1320.0, 1600.0, y_plate(26), COL_LOWER, False, "m2_htail_fin", z_strips=True)
        _ps(model, "3665", COL_LOWER, xf, y_plate(29), 1290.0, N_UP, N_PZ, "m2_htail_fin")
        _ps(model, "3665", COL_LOWER, xf, y_plate(34), 1270.0, N_UP, N_PZ, "m2_htail_fin")

        for pb, z_le, z_te, col_t in fixed_fin_tiers:
            yc = y_plate(pb) + 20.0
            if pb == 37:
                zn0, zn1 = (1420.0, 1480.0) if side < 0 else (1440.0, 1460.0)
                _fill_rect(model, xf - 10.0, xf + 10.0, z_le, zn0, y_plate(pb),     col_t, False, "m2_htail_fin", z_strips=True)
                _fill_rect(model, xf - 10.0, xf + 10.0, z_le, zn0, y_plate(pb + 1), col_t, False, "m2_htail_fin", z_strips=True)
                _fill_rect(model, xf - 10.0, xf + 10.0, zn1, z_te, y_plate(pb),     col_t, False, "m2_htail_fin", z_strips=True)
                _fill_rect(model, xf - 10.0, xf + 10.0, zn1, z_te, y_plate(pb + 1), col_t, False, "m2_htail_fin", z_strips=True)
                skip_zs = ({1310, 1390, 1430, 1450, 1470} if side < 0 else {1310, 1390, 1450})
                z_core_te = z_te
            elif pb == 42:
                zn0, zn1 = (1420.0, 1480.0) if side > 0 else (1440.0, 1460.0)
                _fill_rect(model, xf - 10.0, xf + 10.0, z_le, zn0, y_plate(pb),     col_t, False, "m2_htail_fin", z_strips=True)
                _fill_rect(model, xf - 10.0, xf + 10.0, z_le, zn0, y_plate(pb + 1), col_t, False, "m2_htail_fin", z_strips=True)
                _fill_rect(model, xf - 10.0, xf + 10.0, zn1, z_te, y_plate(pb),     col_t, False, "m2_htail_fin", z_strips=True)
                _fill_rect(model, xf - 10.0, xf + 10.0, zn1, z_te, y_plate(pb + 1), col_t, False, "m2_htail_fin", z_strips=True)
                skip_zs = ({1410, 1430, 1450, 1470} if side > 0 else {1410, 1430, 1450})
                z_core_te = z_te
            elif pb in (47, 52, 57, 62, 67, 72):
                # Continuous authentic V-22 recessed rudder hinge cove across the full upper fixed fin:
                # core stops at Z=1420 (+17.6 LDU clear at ±25 deg!) while outer macro-tiles extend flush to Z=1440!
                z_core_te = 1420.0
                _fill_rect(model, xf - 10.0, xf + 10.0, z_le, z_core_te, y_plate(pb),     col_t, False, "m2_htail_fin", z_strips=True)
                _fill_rect(model, xf - 10.0, xf + 10.0, z_le, z_core_te, y_plate(pb + 1), col_t, False, "m2_htail_fin", z_strips=True)
                skip_zs = set()
            else:
                z_core_te = z_te
                _fill_rect(model, xf - 10.0, xf + 10.0, z_le, z_te, y_plate(pb),     col_t, False, "m2_htail_fin", z_strips=True)
                _fill_rect(model, xf - 10.0, xf + 10.0, z_le, z_te, y_plate(pb + 1), col_t, False, "m2_htail_fin", z_strips=True)
                skip_zs = set()

            nz_f = int(round((z_core_te - z_le) / 20.0))
            for iz in range(nz_f):
                zc = int(round(z_le + (iz + 0.5) * 20.0))
                if zc in skip_zs:
                    continue
                _ps(model, "47905", col_t, xf, y_plate(pb + 2), float(zc), N_UP, N_PX, "m2_htail_fin")

            if pb == 37:
                _skin_strip(x_out, n_out, yc, z_le,   1400.0, col_t, False)
                _skin_strip(x_out, n_out, yc, 1520.0, z_te,   col_t, False)
            elif pb == 42:
                _skin_strip(x_in,  n_in,  yc, z_le,   1400.0, col_t, True)
                _skin_strip(x_in,  n_in,  yc, 1500.0, z_te,   col_t, True)
                _skin_strip(x_out, n_out, yc, z_le,   1400.0, col_t, False)
                _skin_strip(x_out, n_out, yc, 1520.0, z_te,   col_t, False)
            else:
                _skin_strip(x_in,  n_in,  yc, z_le, z_te, col_t, False)
                _skin_strip(x_out, n_out, yc, z_le, z_te, col_t, False)

            if pb in (37, 42):
                _ps(model, "3023",  col_t, x_out,              yc, 1410.0, n_out, N_PZ, "m2_htail_fin")
                _ps(model, "3023",  col_t, x_out,              yc, 1510.0, n_out, N_PZ, "m2_htail_fin")
                _ps(model, "69729", col_t, x_out + 8.0 * side, yc, 1460.0, n_out, N_UP, "m2_htail_fin")

        # Opposite-side Vertical 32270 Rudder Bevel (circular bevel unrotated around bore -> exact R=15 envelope!)
        y_bev_fin = (Y_HI + 20.0) if side > 0 else (Y_HI - 20.0)
        model.place_ldu("32270", BLACK, xf, y_bev_fin, Z_RUD_PIV, R_GEAR_Y, custom_shape="m2_htail_ctrl")

        # Lower (Y=+64) & Upper (Y=+336) Stationary 32523 Vertical Rudder Shaft Bearings (anchored via 2x 4274 UP studs!)
        model.place_ldu("32523", DBG, xf,  64.0, 1430.0, R_BEAM_Z_HY, custom_shape="m2_htail_ctrl")
        model.place_ldu("4274",  LBG, xf,  74.0, 1410.0, R_4274_UP,   custom_shape="m2_htail_ctrl")
        model.place_ldu("4274",  LBG, xf,  74.0, 1430.0, R_4274_UP,   custom_shape="m2_htail_ctrl")

        model.place_ldu("32523", DBG, xf, 336.0, 1430.0, R_BEAM_Z_HY, custom_shape="m2_htail_ctrl")
        model.place_ldu("4274",  LBG, xf, 346.0, 1410.0, R_4274_UP,   custom_shape="m2_htail_ctrl")
        model.place_ldu("4274",  LBG, xf, 346.0, 1430.0, R_4274_UP,   custom_shape="m2_htail_ctrl")

        # Vertical Rudder Hinge Shaft (X=±390, Z=+1450, Y=-4..+340: 3708 + cylindrical 6538b + 32073!)
        model.place_ldu("3708",  BLACK, xf, 116.0, Z_RUD_PIV, mat_mul3(R_RUD, R_PIN_Y), custom_shape="m2_htail_rudd")
        model.place_ldu("6538b", BLACK, xf, 236.0, Z_RUD_PIV, R_GEAR_Y,                 custom_shape="m2_htail_rudd")
        model.place_ldu("32073", LBG,   xf, 290.0, Z_RUD_PIV, mat_mul3(R_RUD, R_PIN_Y), custom_shape="m2_htail_rudd")

        # Continuous Razor-Sharp 65-deg Aerodynamic Vertical Fin Leading Edge (60481 x6 + 3040b + 54200, Z=1260..1400)
        for k in range(6):
            p_s = 42 + 6 * k
            z_hc = 1270.0 + 20.0 * k
            _ps(model, "60481", COL_UPPER, xf, y_plate(p_s), z_hc, N_UP, N_PZ, "m2_htail_fin")
            p_gap_lo = 47 + 5 * k
            p_gap_hi = p_s + 6
            for pg in range(p_gap_lo, p_gap_hi):
                _ps(model, "3024", COL_UPPER, xf, y_plate(pg), z_hc + 20.0, N_UP, N_PZ, "m2_htail_fin")
        _ps(model, "3040b", COL_UPPER, xf, y_plate(78), 1390.0, N_UP, N_PZ, "m2_htail_fin")  # p=78..81, Z=1360..1400
        # Bridge fixed fin-tip cap (p=81, Y=+346..+354: 3710 1x4 spanning Z=1380..1460 locks 3040b <-> upper 32523 bearing!)
        _ps(model, "3710",  COL_UPPER,  xf, y_plate(81), 1420.0, N_UP, N_PX, "m2_htail_fin")  # 1x4: Z=1380..1460!
        _ps(model, "54200", COL_UPPER,  xf, y_plate(82), 1390.0, N_UP, N_PZ, "m2_htail_fin")  # sleek tip slope Z=1380..1400
        _ps(model, "3069b", COL_UPPER,  xf, y_plate(82), 1420.0, N_UP, N_PX, "m2_htail_fin")  # 1x2 tile Z=1400..1440
        _ps(model, "3024",  COL_UPPER,  xf, y_plate(82), 1450.0, N_UP, N_PZ, "m2_htail_fin")  # beacon mount Z=1440..1460
        _ps(model, "6141",  COL_BEACON, xf, y_plate(83), 1450.0, N_UP, N_PZ, "m2_greeble")    # Red anti-collision beacon!
        # Bridge p=77..78 beneath 3040b at Z=1380..1400? Wait: k=5 puts 60481 at p=72..78, Z=1360..1380 & 3024 at p=72..78, Z=1380..1400!
        # So p=78 3040b (Z=1360..1400) already sits directly on 60481 (Z=1360..1380) + 3024 (Z=1380..1400) — 100% locked!

        # LIVE SYNCHRONIZED VERTICAL RUDDER BLADE (pb=48..73, Y=+82..+322 = 240 LDU tall, rz=+10..+150 = 7 studs = 140 LDU!)
        def _rud_pt(rx: float, ry: float, rz: float):
            return (xf + rx * rud_ex[0] + rz * rud_ez[0], ry, Z_RUD_PIV + rx * rud_ex[2] + rz * rud_ez[2])

        def _rud_sys(pk: str, col: int, rx: float, ry: float, rz: float, n_up, z_hi):
            wx, wy, wz = _rud_pt(rx, ry, rz)
            _ps(model, pk, col, wx, wy, wz, n_up, z_hi, "m2_htail_rudd")

        n_r_px = rud_ex
        n_r_nx = (-rud_ex[0], -rud_ex[1], -rud_ex[2])
        R_4274_RPX = pin4274_orient(n_r_px)
        R_4274_RNX = pin4274_orient(n_r_nx)

        # 4 Axle-Locked 6536 Drive Hubs + 4274 Stud Couplers at exact upper anti-stud row (ry = y_plate(pb)+30 = +112, +152, +272, +312!)
        for pb_h, dir_s in ((48, +1), (53, -1), (68, +1), (73, -1)):
            ry_h = y_plate(pb_h) + 30.0
            model.place_ldu("6536", LBG, xf, ry_h, Z_RUD_PIV, mat_mul3(R_RUD, R_6536_RUD), custom_shape="m2_htail_rudd")
            w42 = _rud_pt(10.0 * dir_s, ry_h, 20.0)
            model.place_ldu("4274", LBG, w42[0], w42[1], w42[2], R_4274_RPX if dir_s > 0 else R_4274_RNX, custom_shape="m2_htail_rudd")

        # 6x 5-plate SNOT Rudder Tiers (pb=48..73, Y=+82..+322): 1-stud core (rz=+30..+150) + dual studless macro-tile skins (rz=+10..+150)!
        for pb_r in (48, 53, 58, 63, 68, 73):
            yc_r = y_plate(pb_r) + 20.0
            _rud_sys("3666", COL_UPPER, 0.0, y_plate(pb_r),     90.0, N_UP, n_r_px)
            _rud_sys("3666", COL_UPPER, 0.0, y_plate(pb_r + 1), 90.0, N_UP, n_r_px)
            for rz_b in (40.0, 60.0, 80.0, 100.0, 120.0, 140.0):
                _rud_sys("47905", COL_UPPER, 0.0, y_plate(pb_r + 2), rz_b, N_UP, n_r_px)
            for rx_f, nf_r in ((-10.0, n_r_nx), (+10.0, n_r_px)):
                _rud_sys("26603", COL_UPPER, rx_f, yc_r,  40.0, nf_r, N_UP)
                _rud_sys("87079", COL_UPPER, rx_f, yc_r, 110.0, nf_r, N_UP)


def build_m2_fuselage(elev_deg: float = 0.0, rud_deg: float = 0.0) -> LDrawModel:
    model = LDrawModel(
        f"V-22 Osprey M2 v4 — Smooth Hybrid Fuselage, Sponsons, Hinged Ramp & Live H-Tail "
        f"(Elev={elev_deg:+.0f} deg, Rud={rud_deg:+.0f} deg, 1:17.03)"
    )

    _build_keel_and_cabin_floor(model)
    _build_main_fuselage_body(model)
    _build_sculpted_sponsons(model)
    _build_tail_boom_and_hinged_ramp(model, elev_deg=elev_deg, rud_deg=rud_deg)
    _build_htail_empennage(model, elev_deg=elev_deg, rud_deg=rud_deg)

    return model


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if "dock" in tag:
        return "m2_forward_docking"
    if "keel" in tag:
        return "m2_keel_cabin_floor"
    if "interior" in tag:
        return "m2_cabin_interior"
    if "sponson" in tag:
        return "m2_sculpted_sponsons"
    if "wing_mount" in tag or "dorsal" in tag:
        return "m2_dorsal_wing_fairing"
    if "ramp" in tag:
        return "m2_hinged_cargo_ramp"
    if "tailboom" in tag:
        return "m2_tail_boom"
    if "htail_ctrl" in tag:
        return "m2_htail_controls"
    if "htail_elev" in tag:
        return "m2_htail_elevator"
    if "htail_rudd" in tag:
        return "m2_htail_rudders"
    if "htail_stab" in tag:
        return "m2_htail_stabilizer"
    if "htail_fin" in tag:
        return "m2_htail_twin_fins"
    if "glass" in tag or "greeble" in tag:
        return "m2_glazing_greebling"
    if "flank" in tag:
        return "m2_main_flanks"
    return "m2_internal_core"


def main():
    model = build_m2_fuselage(0.0, 0.0)

    submodel_defs = [
        ("m2_forward_docking",     "Forward M1 Docking Bulkhead (Z=-540)"),
        ("m2_keel_cabin_floor",    "Double-Tier LBG Boat-Hull Keel, Technic Spine & Cabin Floor"),
        ("m2_internal_core",       "Internal Load-Bearing Cabin Bulkheads & Side Structural Walls"),
        ("m2_cabin_interior",      "Hollow USMC Troop Cabin: Tiled Aisle & Dual Dark-Tan Fold-Down Benches"),
        ("m2_main_flanks",         "Glass-Smooth ±172 LDU Macro-Tile Flanks & 11.5-deg Hinged Forward Walls"),
        ("m2_sculpted_sponsons",   "Method D Aerodynamic Teardrop Sponsons (X=±332) with 93606/24309 Crowns"),
        ("m2_dorsal_wing_fairing", "Dorsal Wing-Stow Carousel Bay, Technic Wing Mounts & Aft Dolphin Spine"),
        ("m2_tail_boom",           "Tapered Macro-Tile Tail Boom & Continuous Technic Structural Spine"),
        ("m2_hinged_cargo_ramp",   "Real Technic-Hinged 24.6-deg Studless LBG Rear Cargo Ramp"),
        ("m2_htail_stabilizer",    "Full-Span Technic-Sparred Horizontal Stabilizer & Tailcone Underpass Fairing"),
        ("m2_htail_controls",      "Live H-Tail Twin Dorsal Levers (BLUE/GREEN), Bevels & 10928 Underpass"),
        ("m2_htail_elevator",      "Live Full-Span Horizontal Elevator (Z=+1530 Hinge, ±25 deg)"),
        ("m2_htail_twin_fins",     "Twin 36-LDU Symmetric Macro-Tile Swept Vertical Stabilizers & Actuator Pods"),
        ("m2_htail_rudders",       "Live Synchronized Twin Vertical Rudders (Z=+1450 Hinge, ±25 deg)"),
        ("m2_glazing_greebling",   "Recessed Trans-Black Troop Portholes, Louvers & Tail Beacons"),
    ]

    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "v22_osprey",
        "m2_fuselage",
    )
    os.makedirs(out_dir, exist_ok=True)

    finalize_study(
        study_id="m2_fuselage",
        model=model,
        out_dir=out_dir,
        prefix="v22_m2_fuselage",
        submodel_defs=submodel_defs,
        classify_fn=_classify,
        open_exclude_groups={"m2_dorsal_wing_fairing"},
        meta={
            "title": "V-22 Osprey M2 v4 — Smooth Hybrid Fuselage, Sponsons, Hinged Ramp & Live Manual H-Tail",
            "scale": "1:17.03",
            "docking_z": -540.0,
        },
    )

    print("=== STRICT 3-POSE LIVE KINEMATIC & REAL-JOINT MECHANICAL AUDIT (M2 v4) ===")
    poses = [
        ("NEUTRAL (0/+0)",               0.0,   0.0, None),
        ("PITCH_UP_YAW_RIGHT (+25/+25)", +25.0, +25.0, os.path.join(out_dir, "v22_m2_fuselage_pitchup_yawright.ldr")),
        ("PITCH_DN_YAW_LEFT  (-25/-25)", -25.0, -25.0, os.path.join(out_dir, "v22_m2_fuselage_pitchdn_yawleft.ldr")),
    ]
    for label, ed, rd, ldr_path in poses:
        mp = model if (ed == 0.0 and rd == 0.0) else build_m2_fuselage(ed, rd)
        if ldr_path:
            mp.export_ldraw(ldr_path)
        obb = audit_technic_obb_collisions(mp)
        ja = audit_mechanical_joints(mp)
        print(f"  [{label}] parts={len(mp.parts)}, OBB={len(obb)}, "
              f"rigid={ja['largest_component_size']}/{ja['total_parts']}, "
              f"comp={ja['num_components']}, float={len(ja['floating_parts'])}, "
              f"zero={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
        if obb:
            for item in obb[:15]:
                print("    OBB:", item)
        if ja["floating_parts"]:
            print("    FLOATING SAMPLE:", ja["floating_parts"][:15])
        if ja["zero_joint_parts"]:
            print("    ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:15])
        assert len(obb) == 0, f"M2 v4 OBB collision in {label}!"
        assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
            f"M2 v4 mechanical joint audit failed in {label}!"


if __name__ == "__main__":
    main()