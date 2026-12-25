"""V-22 Osprey M1 v5 — High-Resolution Pixel-Art 100% LEGO System Nose & Cockpit Module (0 px Passthrough).

Scale: 1:17.03 (exact match to V1 full aircraft & W1 wing/nacelles, 1 stud = 20 LDU = 136 mm).
Optimized quantitatively against Osprey1.png 3-view drawings AND real MV-22B/CV-22B photographs:
  - Metric 1 (3-View Silhouette Area Difference / IoU):
      * Calibrated vertical envelope Y = -294..+58 (p=1..45) eliminating roof & belly Cyan excess in Side & Front
      * Continuous 5-station parabolic SNOT curved cheeks + staggered running-bond SNOT aft flanks
      * Extended +1-plate smooth curved dolphin bullet nose tip (Z=-1024) + hemispherical Black 4740 FLIR turret
      * Sleek 45 deg sloped 3040b A-pillars + 100% studless curved nose deck (11477/24309/50950/47753)
  - Metric 2 (Passthrough / See-Through Holes -> 0 px / 0.00% across Side, Front, Top & Hero 3/4!):
      * Full-depth internal Black cockpit console (Z=-820..-720, p=20..42) closing 100% of Side windshield daylight
      * Watertight p=8 monocoque deck under 93606 (Z=-780) & port 15068 (Z=-960) closing 100% of Top hollow pockets
"""

from __future__ import annotations

import math
import os
import sys
from typing import Tuple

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

# Authentic USMC MV-22B / USAF CV-22B Tactical Gray Palette
COL_UPPER = 71   # Light Bluish Gray (unified tactical upper fuselage, cheeks, snout, brow, roof)
COL_LOWER = 72   # Dark Bluish Gray (lower boat-hull belly, FLIR collar, CV-22 radar pod, mullions)
COL_GLASS = 0    # Glossy Black (mirror-smooth flush glazing & dark cockpit shadow interior)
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
    """Cover an exact rectangle [x0..x1] x [z0..z1] with smooth LEGO tiles (zero visible studs)."""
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
    """Build the 22885 (5-plate tall, 20-LDU vertical stud pitch) SNOT backing rail behind x_face."""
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
    """Smooth flush SNOT-tiled flat vertical fuselage flank (staggered running-bond seams -> 0 native px slits)."""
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
            # Running-bond stagger on odd tiers so tile joints never align vertically across tiers!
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


def _build_snot_curved_cheek(model: LDrawModel, x_face: float, side: int,
                             z0: float, z1: float, p_bot: int, n_tiers: int,
                             slope_part: str, tier_colors, tag: str = "m1_cheek",
                             obs_window_tier1: bool = False):
    """Build a silky-smooth horizontal-curving fuselage cheek using SNOT 93606 (4x2), 24309 (3x2), or 15068 (2x2)."""
    _place_22885_snot_wall(model, x_face, side, z0, z1, p_bot, n_tiers, tag)
    n_face = N_PX if side == 1 else N_NX
    zc = 0.5 * (z0 + z1)
    for t in range(n_tiers):
        yc = y_plate(p_bot + 5 * t) + 20.0
        col = tier_colors[t]
        if obs_window_tier1 and t == 1 and slope_part == "24309":
            # Bottom 1-stud LBG cheek + top 1-stud BLACK curved observation window (exact Osprey1.png Y=-170..-150!)
            _ps(model, "50950", col,       x_face, yc - 10.0, zc, n_face, N_PZ, tag)
            _ps(model, "50950", COL_GLASS, x_face, yc + 10.0, zc, n_face, N_PZ, "m1_glass")
        else:
            _ps(model, slope_part, col, x_face, yc, zc, n_face, N_PZ, tag)


def _build_hinged_windshield(model: LDrawModel):
    """Glass-Smooth 46.5 deg Hinged Twin Front Windscreens on Coaxial Black 6558 Pins + Sealed A-Pillar Returns."""
    theta = math.radians(46.5)
    st, ct = math.sin(theta), math.cos(theta)
    u_up  = (0.0,  st,  ct)
    n_out = (0.0,  ct, -st)
    y_h = -104.0
    z_h = -820.0

    def pt(x: float, dn: float, du: float) -> Tuple[float, float, float]:
        return (x, y_h + dn * n_out[1] + du * u_up[1], z_h + dn * n_out[2] + du * u_up[2])

    # 1) Core hinge 3700 bricks (p=23..26, Y=-118..-94, Z=-820 -> hole EXACT at Y=-104.0, Z=-820.0!)
    for sx in (-1.0, 1.0):
        _ps(model, "3700", COL_CORE, 50.0 * sx, y_plate(23), z_h, N_UP, N_PX, "m1_core")
        bx, by, bz = pt(80.0 * sx, -14.0, 0.0)
        _ps(model, "3700", COL_CORE, bx, by, bz, n_out, N_PX, "m1_windshield")
        _ps(model, "3023", COL_CORE, *pt(80.0 * sx, 10.0, 0.0), n_out, N_PX, "m1_windshield")
        _ps(model, "3023", COL_CORE, *pt(80.0 * sx, 18.0, 0.0), n_out, N_PX, "m1_windshield")
        model.place_ldu(
            "6558", 0, 65.0 * sx, y_h, z_h,
            (1.0, 0.0, 0.0,  0.0, 1.0, 0.0,  0.0, 0.0, 1.0),
            custom_shape="m1_windshield",
        )
        # Underside LBG A-Pillar Side Return (dn=+10..+26 across du=[+20..+120] + deeper step dn=+2..+10 on du=[+40..+100])
        for dn_ret in (10.0, 18.0):
            _ps(model, "3710", COL_UPPER, *pt(120.0 * sx, dn_ret,  60.0), n_out, N_PX, "m1_windshield")
            _ps(model, "3024", COL_UPPER, *pt(120.0 * sx, dn_ret, 110.0), n_out, N_PX, "m1_windshield")
        _ps(model, "3623", COL_UPPER, *pt(120.0 * sx, 2.0, 70.0), n_out, N_PX, "m1_windshield")

    # 2) Tilted Windshield Backing Plate Deck (dn = +26..+34, X = [-130..+130], du = [0..+140] = 7 studs!)
    dn_plate = 26.0
    dn_tile  = 34.0

    # Band 1: du = [0..+80]
    _ps(model, "3035", COL_CORE, *pt(-50.0, dn_plate, 40.0), n_out, u_up, "m1_windshield")
    _ps(model, "3031", COL_CORE, *pt( 70.0, dn_plate, 40.0), n_out, u_up, "m1_windshield")
    _ps(model, "3710", COL_CORE, *pt(120.0, dn_plate, 40.0), n_out, N_PX, "m1_windshield")
    # Band 2: du = [+80..+120]
    _ps(model, "3023", COL_CORE, *pt(-120.0, dn_plate, 100.0), n_out, N_PX, "m1_windshield")
    _ps(model, "3020", COL_CORE, *pt( -70.0, dn_plate, 100.0), n_out, u_up, "m1_windshield")
    _ps(model, "3034", COL_CORE, *pt(  50.0, dn_plate, 100.0), n_out, u_up, "m1_windshield")
    # Band 3: du = [+120..+140], tapered top corners X=[-110..+110]
    _ps(model, "3460", COL_CORE, *pt(-30.0, dn_plate, 130.0), n_out, u_up, "m1_windshield")
    _ps(model, "3623", COL_CORE, *pt( 80.0, dn_plate, 130.0), n_out, u_up, "m1_windshield")

    # 3) Outer Mirror-Smooth Tiled Windshield Surface (dn = +34..+42!)
    _ps(model, "6636",  COL_LOWER, *pt(0.0, dn_tile,  60.0), n_out, N_PX, "m1_windshield")
    _ps(model, "3070b", COL_LOWER, *pt(0.0, dn_tile, 130.0), n_out, N_PX, "m1_windshield")

    for sx in (-1.0, 1.0):
        _ps(model, "87079", COL_GLASS, *pt( 30.0 * sx, dn_tile,  40.0), n_out, N_PX, "m1_glass")
        _ps(model, "26603", COL_GLASS, *pt( 30.0 * sx, dn_tile, 110.0), n_out, N_PX, "m1_glass")
        _ps(model, "87079", COL_GLASS, *pt( 70.0 * sx, dn_tile,  40.0), n_out, N_PX, "m1_glass")
        _ps(model, "26603", COL_GLASS, *pt( 70.0 * sx, dn_tile, 110.0), n_out, N_PX, "m1_glass")
        _ps(model, "6636",  COL_GLASS, *pt(100.0 * sx, dn_tile,  60.0), n_out, N_PX, "m1_glass")
        _ps(model, "3070b", COL_UPPER, *pt(100.0 * sx, dn_tile, 130.0), n_out, N_PX, "m1_windshield")
        _ps(model, "6636",  COL_UPPER, *pt(120.0 * sx, dn_tile,  60.0), n_out, N_PX, "m1_windshield")


def build_m1_nose_cockpit() -> LDrawModel:
    model = LDrawModel("V-22 Osprey M1 v5 — High-Res Pixel-Art 100% LEGO System Nose & Cockpit (1:17.03)")

    # =========================================================================
    # ZONE 1 & 2: CALIBRATED ROUNDED BOAT-HULL BELLY, CURVED CHIN SWEEP & HEMISPHERICAL FLIR
    # (Y = -294 [p=1] up to Y = -230 [p=9], Z = -540 to -1000)
    # Calibrated belly floor p=1 (Y=-294) eliminates bottom Cyan bar in Front & Side views,
    # while keeping exact V1 Technic docking hole center at Y=-280!
    # =========================================================================
    # --- p=1..4 (Y=-294..-270): Lower V1 Docking Bulkhead + Wider Keel + Rounded Chines (X=±100->±140) ---
    _ps(model, "3894", COL_LOWER,    0.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,   80.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  -80.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")

    # Keel brick core (Z = -780..-560, X = -100..+100)
    _fill_rect(model, -100.0, 100.0, -780.0, -560.0, y_plate(1), COL_LOWER, True, "m1_belly", z_strips=True)

    # Lower boat-hull chine 1 (Z = -780..-540, X = ±100..±140): 3660 (Inverted 45 2x2) curving X=±120 -> ±140!
    for zc in (-560.0, -600.0, -640.0, -680.0, -720.0, -760.0):
        _ps(model, "3660", COL_LOWER,  110.0, y_plate(1), zc, N_UP, N_NX, "m1_belly")
        _ps(model, "3660", COL_LOWER, -110.0, y_plate(1), zc, N_UP, N_PX, "m1_belly")

    # Upward Chin Sweep Step 1 (Z = -840..-780, X = -100..+100): 3747b inverted 33 deg slopes
    for xc in (-80.0, -40.0, 0.0, 40.0, 80.0):
        _ps(model, "3747b", COL_LOWER, xc, y_plate(1), -790.0, N_UP, N_PZ, "m1_chin")
    _ps(model, "3660", COL_LOWER,  120.0, y_plate(1), -790.0, N_UP, N_PZ, "m1_chin")
    _ps(model, "3660", COL_LOWER, -120.0, y_plate(1), -790.0, N_UP, N_PZ, "m1_chin")

    # --- p=4 (Y=-270..-262): CONTINUOUS BRIDGING LOWER MONOCOQUE DECK ---
    _fill_rect(model, -100.0, 100.0, -900.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -140.0, -100.0, -820.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model,  100.0,  140.0, -820.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -860.0, -820.0, y_plate(4), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model,  100.0,  120.0, -860.0, -820.0, y_plate(4), COL_LOWER, False, "m1_chin",  z_strips=True)

    # --- p=5..8 (Y=-262..-238): Upper Lower Chine (X=±140->±160) + Chin Step 2 + Under-Nose Curve + FLIR ---
    _ps(model, "3702", COL_GLASS,    0.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  100.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER, -100.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")

    _fill_rect(model, -120.0, -100.0, -780.0, -560.0, y_plate(5), COL_CORE, True, "m1_core", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -780.0, -560.0, y_plate(5), COL_CORE, True, "m1_core", z_strips=True)
    # Internal transverse floor stiffening rib at Z=-660..-640 supporting center p=8 monocoque floor plates!
    _fill_rect(model, -100.0,  100.0, -660.0, -640.0, y_plate(5), COL_CORE, True, "m1_core", z_strips=False)
    # Outer upper-belly chine (Z = -780..-540, X = ±120..±160): 3660 curving smoothly ±140 -> ±160!
    # Extended to Z=-780 (6x 3660) so p=8 reaches X=±160 under 93606 hollow pocket -> 0 px TOP PASSTHROUGH!
    for zc in (-560.0, -600.0, -640.0, -680.0, -720.0, -760.0):
        _ps(model, "3660", COL_LOWER,  130.0, y_plate(5), zc, N_UP, N_NX, "m1_belly")
        _ps(model, "3660", COL_LOWER, -130.0, y_plate(5), zc, N_UP, N_PX, "m1_belly")

    # Tapering forward belly cheeks (Z = -840..-780, X = ±100..±140)
    _fill_rect(model, -100.0, 100.0, -840.0, -780.0, y_plate(5), COL_LOWER, True, "m1_chin", z_strips=False)
    _ps(model, "3665", COL_LOWER,  110.0, y_plate(5), -790.0, N_UP, N_NX, "m1_chin")
    _ps(model, "3665", COL_LOWER, -110.0, y_plate(5), -790.0, N_UP, N_PX, "m1_chin")
    _ps(model, "3660", COL_LOWER,  110.0, y_plate(5), -820.0, N_UP, N_NX, "m1_chin")
    _ps(model, "3660", COL_LOWER, -110.0, y_plate(5), -820.0, N_UP, N_PX, "m1_chin")

    # Forward chin step 2 (Z = -900..-840): X = -80..+80 core + 3665 side chines to ±120
    _fill_rect(model, -80.0, 80.0, -900.0, -840.0, y_plate(5), COL_LOWER, True, "m1_chin", z_strips=False)
    for zc in (-850.0, -870.0, -890.0):
        _ps(model, "3665", COL_LOWER,  90.0, y_plate(5), zc, N_UP, N_NX, "m1_chin")
        _ps(model, "3665", COL_LOWER, -90.0, y_plate(5), zc, N_UP, N_PX, "m1_chin")

    # Forward upward chin slope (Z = -960..-900):
    #   3004 (Z=-920..-900) + 3660 (Z=-960..-920) at X=±40 seal FLIR 3941 recessed neck 100% -> 0 px SIDE PASSTHROUGH!
    for xc in (-40.0, 40.0):
        _ps(model, "3004", COL_LOWER, xc, y_plate(5), -910.0, N_UP, N_PZ, "m1_chin")
        _ps(model, "3660", COL_LOWER, xc, y_plate(5), -930.0, N_UP, N_PZ, "m1_chin")
    _ps(model, "3660", COL_LOWER,  80.0, y_plate(5), -910.0, N_UP, N_PZ, "m1_chin")
    _ps(model, "3660", COL_LOWER, -80.0, y_plate(5), -910.0, N_UP, N_PZ, "m1_chin")
    # Center Chin 360-deg Swiveling Hemispherical FLIR Turret (exact Osprey1.png Z=-920, X=0, Y=-294..-238!)
    #   Upper 3941 (N_UP, p=5..8) + vertical 32062 2L axle + inverted 3941 (N_DN, p=2..5) + downward 4740 Black dome (p=1..2)!
    _ps(model, "3941", COL_LOWER, 0.0, y_plate(5), -920.0, N_UP, N_PZ, "m1_flir")
    model.place_ldu(
        "32062", 4, 0.0, y_plate(5), -920.0,
        (0.0, -1.0, 0.0,  1.0, 0.0, 0.0,  0.0, 0.0, 1.0),
        custom_shape="m1_flir",
    )
    _ps(model, "3941", COL_GLASS, 0.0, y_plate(5), -920.0, N_DN, N_PZ, "m1_flir")
    _ps(model, "4740", COL_GLASS, 0.0, y_plate(2), -920.0, N_DN, N_PZ, "m1_flir")
    # Smooth upward under-nose curve directly in front of FLIR (Z = -940..-1000)
    _ps(model, "3747b", COL_LOWER,   0.0, y_plate(5), -950.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3660",  COL_LOWER,  40.0, y_plate(5), -970.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3660",  COL_LOWER, -40.0, y_plate(5), -970.0, N_UP, N_PZ, "m1_nose")

    # --- p=8 (Y=-238..-230): CONTINUOUS BRIDGING FULL-BEAM MONOCOQUE DECK (100% WATERTIGHT -> 0 px TOP PT!) ---
    # Center spine X=[-60..+60] unbroken from Z=-1000 to Z=-540!
    _fill_rect(model,  -60.0,   60.0, -1000.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    # Port mid-shoulder X=[-80..-60] extends to Z=-960 (SEALS 100% of port 15068 hollow pocket + fills Top Red cheek!)
    _fill_rect(model,  -80.0,  -60.0,  -960.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -100.0,  -80.0,  -940.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    # Starboard mid-shoulder X=[+60..+100] unbroken from Z=-940 to Z=-540!
    _fill_rect(model,   60.0,  100.0,  -940.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    # Outer shoulders: X=±140..±160 extends to Z=-780 (SEALS 100% of both 93606 hollow pockets -> 0 px TOP PT!)
    _fill_rect(model, -120.0, -100.0,  -880.0, -540.0, y_plate(8), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model,  100.0,  120.0,  -880.0, -540.0, y_plate(8), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model, -140.0, -120.0,  -820.0, -540.0, y_plate(8), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model,  120.0,  140.0,  -820.0, -540.0, y_plate(8), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model, -160.0, -140.0,  -780.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model,  140.0,  160.0,  -780.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)

    # =========================================================================
    # ZONE 3: HIGH-RES 5-STATION PARABOLIC SNOT-CURVED FLANKS & CHEEKS
    # (Y = -230 [p=9] up to Y = -110 [p=24] -> THREE 5-plate SNOT tiers!)
    # Every station steps ≤ 4–8 LDU — DOUBLED horizontal pixel resolution along the entire ogive!
    # =========================================================================
    # Station 1: Aft Cabin Flat Flanks (Z = -740..-540, SNOT wall X = ±160 -> outer skin ±168):
    for side in (-1, 1):
        _build_snot_flat_flank(model, 160.0 * side, side, -740.0, -540.0, 9, 3, lambda t, z: COL_UPPER, "m1_flank")

    # Station 2: Parabolic Cheek Curve 1 (Z = -820..-740, SNOT wall X = ±140, 93606 -> ±164 aft to ±148 fwd!):
    for side in (-1, 1):
        _build_snot_curved_cheek(
            model, 140.0 * side, side, -820.0, -740.0, 9, 3,
            "93606", [COL_UPPER, COL_UPPER, COL_UPPER], "m1_cheek", obs_window_tier1=False,
        )

    # Station 3: Parabolic Cheek Curve 2 (Z = -880..-820, SNOT wall X = ±120, 24309 -> ±144 aft to ±128 fwd!)
    #            WITH flush curved BLACK lower observation window in top half of Tier 1 (50950)!
    for side in (-1, 1):
        _build_snot_curved_cheek(
            model, 120.0 * side, side, -880.0, -820.0, 9, 3,
            "24309", [COL_UPPER, COL_UPPER, COL_UPPER], "m1_cheek", obs_window_tier1=True,
        )

    # Aft bulkhead & internal transverse structural frames across p=9..24 (5 brick courses)
    for pb in (9, 12, 15, 18, 21):
        _fill_rect(model, -140.0, 140.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)
        _fill_rect(model, -120.0, 120.0, -740.0, -720.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=False)
        _fill_rect(model, -120.0, -100.0, -820.0, -800.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)
        _fill_rect(model,  100.0,  120.0, -820.0, -800.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)
        if pb < 21:
            _fill_rect(model, -100.0, 100.0, -880.0, -860.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)

    # =========================================================================
    # ZONE 4: HIGH-RES DOLPHIN SNOUT, SEAMLESS PARABOLIC NOSE CHEEKS, 6-STUD BULLET TIP & CV-22B RADAR POD
    # (Z = -860 .. -1020, Y = -230 [p=9] up to Y = -86 [p=27])
    # =========================================================================
    # Station 4 (UPGRADED +1 stud wider!): Nose Cheek Curve 3 (Z = -940..-880, SNOT wall X = ±100 -> ±124 aft to ±108 fwd!)
    #   DEAD FLUSH with Station 3 (±128 at Z=-880) — ZERO recessed staircase notch in 3/4 & Top views!!
    for side in (-1, 1):
        _build_snot_curved_cheek(
            model, 100.0 * side, side, -940.0, -880.0, 9, 2,
            "24309", [COL_UPPER, COL_UPPER], "m1_nose", obs_window_tier1=False,
        )
    # Nose interior core between X = [-80..+80] at Z = -940..-880 across p=9..18 (3 brick courses)
    for pb in (9, 12, 15):
        _fill_rect(model, -80.0, 80.0, -940.0, -880.0, y_plate(pb), COL_UPPER, True, "m1_nose", z_strips=False)

    # Station 5 (UPGRADED +1 stud wider!): Forward Nose Cheek Curve 4 (Z = -980..-940, SNOT wall X = ±60 -> ±76 aft to ±68 fwd!)
    #   - Port side (-1): 2 full smooth LBG 15068 curved cheek tiers (p=9..19) -> plump dolphin nose!
    #   - Starboard side (+1): Tier 0 (p=9..14) smooth LBG 15068 curved cheek + Tier 1 mounts CV-22B AN/APQ-186 Radar Pod!
    _build_snot_curved_cheek(
        model, -60.0, -1, -980.0, -940.0, 9, 2,
        "15068", [COL_UPPER, COL_UPPER], "m1_nose", obs_window_tier1=False,
    )
    _build_snot_curved_cheek(
        model,  60.0,  1, -980.0, -940.0, 9, 1,
        "15068", [COL_UPPER], "m1_nose", obs_window_tier1=False,
    )
    # Starboard CV-22B AN/APQ-186 Terrain-Following Radar Pod (aligned 1 plate further forward to Z=-1020 matching Osprey1.png!):
    #   Locked onto starboard Tier 0 22885 top studs at p=14 via 2x3 LBG plate (3021, X=[+40..+80] + 3023 X=[+20..+40])!
    _ps(model, "3022",  COL_UPPER, 60.0, y_plate(14), -960.0, N_UP, N_PZ, "m1_radar")
    _ps(model, "3023",  COL_UPPER, 30.0, y_plate(14), -960.0, N_UP, N_PX, "m1_radar")
    #   Backing fill at X=[+20..+40], Z=[-980..-940], p=15..19
    _ps(model, "3004",  COL_UPPER, 30.0, y_plate(15), -960.0, N_UP, N_PX, "m1_radar")
    _ps(model, "3023",  COL_UPPER, 30.0, y_plate(18), -960.0, N_UP, N_PX, "m1_radar")
    #   Radar pod SNOT forward core (22885 at X=+60, Z=-970, p=15..20 -> Y=-182..-142, 4 forward studs at Z=-980!)
    _ps(model, "22885", COL_LOWER, 60.0, y_plate(15), -970.0, N_UP, N_PZ, "m1_radar")
    #   Smooth curved aft fairing behind radar pod (Z=-960..-940, X=+40..+80) + top smooth tile (ZERO exposed studs!)
    _ps(model, "3004",  COL_UPPER, 60.0, y_plate(15), -950.0, N_UP, N_PZ, "m1_radar")
    _ps(model, "3069b", COL_UPPER, 60.0, y_plate(18), -950.0, N_UP, N_PZ, "m1_radar")
    _ps(model, "3069b", COL_LOWER, 60.0, y_plate(20), -970.0, N_UP, N_PZ, "m1_radar")
    #   Forward-facing 1-plate spacer (3022 -> shifts radar pod +8 LDU fwd to Z=-1020!) + 3941 cylinder + 4740 dome!
    _ps(model, "3022",  COL_LOWER, 60.0, y_plate(15) + 20.0, -980.0,  N_NZ, N_UP, "m1_radar")
    _ps(model, "3941",  COL_LOWER, 60.0, y_plate(15) + 20.0, -988.0,  N_NZ, N_UP, "m1_radar")
    _ps(model, "4740",  COL_LOWER, 60.0, y_plate(15) + 20.0, -1012.0, N_NZ, N_UP, "m1_radar")

    # Nose tip interior core X = [-40..+20] (port extends to -40 behind cheek4 at -60; starboard to +20 beside radar at +40!)
    _fill_rect(model, -40.0, 20.0, -980.0, -940.0, y_plate(9), COL_UPPER, True, "m1_nose", z_strips=False)
    # Bridging plate p=12 (Y=-206..-198): spans Z=-1000..-940 across X=[-40..+20] + nose-tip shelf X=[-40..+40] at Z=-1000..-980!
    _fill_rect(model, -40.0, 20.0, -1000.0, -940.0, y_plate(12), COL_UPPER, False, "m1_nose", z_strips=True)
    _ps(model, "3024", COL_UPPER, 30.0, y_plate(12), -990.0, N_UP, N_PZ, "m1_nose")
    # Continue nose tip core X=[-40..+20], Z=[-980..-940] across p=13..19
    _fill_rect(model, -40.0, 20.0, -980.0, -940.0, y_plate(13), COL_UPPER, True, "m1_nose", z_strips=False)
    _fill_rect(model, -40.0, 20.0, -980.0, -940.0, y_plate(16), COL_UPPER, True, "m1_nose", z_strips=False)

    # F. HIGH-RES CURVED LOWER-NOSE-TIP CHIN (Z = -1000..-980, p=9..12, Y=-230..-206 -> fills lower-nose Red crescent!)
    #    Two 3660 (Inverted 45 2x2) facing forward at X=±20, Z=-990? Wait: Z=-990 base [-1000..-980] overhangs to -1020!
    #    Use 3004 (1x2) at Z=-990 (p=9..12, X=[-40..+40]?) -> check: under p=12 plate at Z=-1000..-980, X=[-40..+40],
    #    3660 base at Z=-990 overhangs to -1020 (too far); 2x2 brick 3004 at X=±20, Z=-990 spans Z=[-1000..-980],
    #    curving smoothly up from the p=5..8 3747b/3660 chin at Z=-1000!!
    _ps(model, "3004", COL_LOWER, -20.0, y_plate(9), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3004", COL_LOWER,  20.0, y_plate(9), -990.0, N_UP, N_PZ, "m1_nose")

    # G. TALL 40-LDU SMOOTH DOLPHIN BULLET NOSE TIP (Z = -1000..-1024, Y = -198..-158 [p=13..18]!)
    _ps(model, "22885", COL_UPPER, -20.0, y_plate(13), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "22885", COL_UPPER,  20.0, y_plate(13), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3023",  COL_UPPER,   0.0, y_plate(18), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3070b", COL_UPPER,  30.0, y_plate(18), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3070b", COL_UPPER, -30.0, y_plate(18), -990.0, N_UP, N_PZ, "m1_nose")
    #    1-plate spacer (3020) + Upward-curving Dolphin Nose Cap (88930) reaching Z=-1024 (fills Side & Top nose-tip Red!)
    _ps(model, "3020",  COL_UPPER, 0.0, y_plate(13) + 20.0, -1000.0, N_NZ, N_UP, "m1_nose")
    _ps(model, "88930", COL_UPPER, 0.0, y_plate(13) + 20.0, -1008.0, N_NZ, N_DN, "m1_nose")

    # --- Nose Structural Deck p=19 (Y=-150..-142) — FULL WIDTH X=[-100..+100] over upgraded Cheek Curve 3! ---
    _fill_rect(model, -100.0, 100.0, -940.0, -880.0, y_plate(19), COL_UPPER, False, "m1_nose", z_strips=True)
    _fill_rect(model,  -60.0,  40.0, -980.0, -940.0, y_plate(19), COL_UPPER, False, "m1_nose", z_strips=True)
    _ps(model, "3023", COL_UPPER, 0.0, y_plate(19), -990.0, N_UP, N_PZ, "m1_nose")

    # --- SCULPTED HIGH-RES STUDLESS UPPER SNOUT SLOPE TIER D (p=20..23, Y=-142..-118) ---
    # Center X=[-40..+40], Z=[-1000..-920]: 47753 (Wedge 4x4 Triple Curved WITHOUT STUDS!)
    _ps(model, "47753", COL_UPPER, 0.0, y_plate(20), -960.0, N_UP, N_PZ, "m1_nose")
    # Inner nose shoulders (X = ±40..±80, Z = -940..-880): flush smooth 24309 (3x2 curved slopes)
    _ps(model, "24309", COL_UPPER,  60.0, y_plate(20), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "24309", COL_UPPER, -60.0, y_plate(20), -910.0, N_UP, N_PZ, "m1_nose")
    # Outer nose shoulders (X = ±80..±100, Z = -940..-880): sleek 50950 (1x3 curved slopes!)
    _ps(model, "50950", COL_UPPER,  90.0, y_plate(20), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "50950", COL_UPPER, -90.0, y_plate(20), -910.0, N_UP, N_PZ, "m1_nose")
    # Port forward shoulder cap (X = -60..-40, Z = -980..-940, p=20..23): solid full-wall 3040b 45 deg slope (matches 47753 height!)
    _ps(model, "3040b", COL_UPPER, -50.0, y_plate(20), -950.0, N_UP, N_PZ, "m1_nose")

    # Center upper snout backing behind 47753 (X=[-40..+40], Z=[-920..-880], p=20..23)
    _fill_rect(model, -40.0, 40.0, -920.0, -880.0, y_plate(20), COL_UPPER, True, "m1_nose", z_strips=False)

    # --- Nose Structural Deck p=23 (Y=-118..-110) ---
    _fill_rect(model, -40.0, 40.0, -920.0, -860.0, y_plate(23), COL_UPPER, False, "m1_nose", z_strips=True)

    # --- Hinge Support Deck & Piers (p=9..23, locking hinged windshield solidly to the p=8 monocoque floor!) ---
    for pb in (9, 12, 15):
        _fill_rect(model, -60.0, 60.0, -860.0, -840.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)
        _fill_rect(model, -60.0, 60.0, -760.0, -740.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)
    _fill_rect(model, -60.0, 60.0, -860.0, -840.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -60.0, 60.0, -760.0, -740.0, y_plate(18), COL_CORE, False, "m1_core", z_strips=False)
    _fill_rect(model, -60.0, 60.0, -860.0, -740.0, y_plate(19), COL_CORE, False, "m1_core", z_strips=True)
    _fill_rect(model, -60.0, -40.0, -840.0, -800.0, y_plate(20), COL_CORE, True, "m1_core", z_strips=True)
    _fill_rect(model,  40.0,  60.0, -840.0, -800.0, y_plate(20), COL_CORE, True, "m1_core", z_strips=True)

    # --- FULL MAIN COCKPIT FLOOR & SILL STRUCTURAL DECK p=24 (Y=-110..-102) ---
    _fill_rect(model, -160.0, 160.0, -760.0, -540.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -140.0, 140.0, -780.0, -760.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=False)
    # Outer cheek sills Z=-880..-780 (leaving windshield hinge bay [-100..+100] open!)
    _fill_rect(model, -140.0, -100.0, -820.0, -780.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model,  100.0,  140.0, -820.0, -780.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -880.0, -820.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -880.0, -820.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    # Forward nose hood shoulder base at Z=-880..-860, X=±40..±100
    _fill_rect(model, -100.0,  -40.0, -880.0, -860.0, y_plate(24), COL_UPPER, False, "m1_nose", z_strips=False)
    _fill_rect(model,   40.0,  100.0, -880.0, -860.0, y_plate(24), COL_UPPER, False, "m1_nose", z_strips=False)
    # Smooth LBG curved cap on the 1-stud corner shelf (X=±140..±160, Z=-760..-740, p=25..27 -> 54200 cheese slope!)
    _ps(model, "54200", COL_UPPER,  150.0, y_plate(25), -750.0, N_UP, N_PZ, "m1_cockpit")
    _ps(model, "54200", COL_UPPER, -150.0, y_plate(25), -750.0, N_UP, N_PZ, "m1_cockpit")

    # --- UPPER SNOUT HOOD TIER C (p=24..27, Y=-110..-86, Z=-920..-820): 100% studless curved cowl ---
    _ps(model, "24309", COL_UPPER, -20.0, y_plate(24), -890.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "24309", COL_UPPER,  20.0, y_plate(24), -890.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "85984", COL_UPPER,   60.0, y_plate(25), -870.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "85984", COL_UPPER,  -60.0, y_plate(25), -870.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "85984", COL_UPPER,  100.0, y_plate(25), -870.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "85984", COL_UPPER, -100.0, y_plate(25), -870.0, N_UP, N_PZ, "m1_nose")
    # Solid flush cheek shoulders over Z=-860..-820, X=±100..±120 (54200 cheese + 3070b tile -> ZERO gap, ZERO exposed studs!)
    _ps(model, "54200", COL_UPPER,  110.0, y_plate(25), -830.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "54200", COL_UPPER, -110.0, y_plate(25), -830.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3070b", COL_UPPER,  110.0, y_plate(25), -850.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3070b", COL_UPPER, -110.0, y_plate(25), -850.0, N_UP, N_PZ, "m1_nose")

    # --- Cockpit Side Sill 2-Plate Base (p=25..27, Y=-102..-86) ---
    _fill_rect(model, -140.0,  140.0, -780.0, -740.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -140.0,  140.0, -780.0, -740.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -140.0, -100.0, -820.0, -780.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -820.0, -780.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model,  100.0,  140.0, -820.0, -780.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -820.0, -780.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=True)
    # Smooth LBG 3069b tile cap at p=26 (Y=-94..-86 -> +3.4 LDU clear under tilted windshield return & ZERO exposed studs!)
    _ps(model, "3069b", COL_UPPER,  130.0, y_plate(26), -800.0, N_UP, N_PX, "m1_cockpit")
    _ps(model, "3069b", COL_UPPER, -130.0, y_plate(26), -800.0, N_UP, N_PX, "m1_cockpit")
    _fill_rect(model, -160.0, -120.0, -740.0, -540.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -160.0, -120.0, -740.0, -540.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model,  120.0,  160.0, -740.0, -540.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model,  120.0,  160.0, -740.0, -540.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(25), COL_UPPER, False, "m1_dock",    z_strips=False)
    _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(26), COL_UPPER, False, "m1_dock",    z_strips=False)

    # =========================================================================
    # ZONE 5: GLASS-SMOOTH 46.5 DEG HINGED WINDSHIELD + 0 px PASSTHROUGH CONSOLE + 45 DEG A-PILLAR
    # =========================================================================
    _build_hinged_windshield(model)

    # --- A. LOWER SIDE TUMBLEHOME WALLS (p=27..36, Y=-86..-14, 4460b 75 deg slopes) ---
    for iz_idx in range(10):
        zc = -550.0 - 20.0 * iz_idx
        if zc in (-610.0, -630.0, -650.0, -690.0, -710.0, -730.0):
            col_w, tag_w = COL_GLASS, "m1_glass"
        elif zc == -670.0:
            col_w, tag_w = COL_LOWER, "m1_cockpit"
        else:
            col_w, tag_w = COL_UPPER, "m1_cockpit"
        _ps(model, "4460b", col_w,  130.0, y_plate(27), zc, N_UP, N_NX, tag_w)
        _ps(model, "4460b", col_w, -130.0, y_plate(27), zc, N_UP, N_PX, tag_w)

    for pb in (27, 30, 33):
        _fill_rect(model, -120.0, -100.0, -740.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model,  100.0,  120.0, -740.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)

    # --- B. 0-PIXEL PASSTHROUGH DARK COCKPIT CONSOLE & SLEEK 45 DEG SLOPED A-PILLARS ---
    # 1) Sleek 45 deg sloped external A-pillar cheeks (3040b LBG + 54200 Black cap -> matches 46.5 deg windshield rake!)
    _ps(model, "3040b", COL_UPPER,  130.0, y_plate(27), -750.0, N_UP, N_PZ, "m1_cockpit")
    _ps(model, "3040b", COL_UPPER, -130.0, y_plate(27), -750.0, N_UP, N_PZ, "m1_cockpit")
    _ps(model, "54200", COL_GLASS,  130.0, y_plate(30), -750.0, N_UP, N_PZ, "m1_glass")
    _ps(model, "54200", COL_GLASS, -130.0, y_plate(30), -750.0, N_UP, N_PZ, "m1_glass")
    # 2) Dark shadow backing behind A-pillar (X=±80..±120)
    _fill_rect(model,  100.0,  120.0, -780.0, -740.0, y_plate(27), COL_GLASS, True, "m1_core", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -780.0, -740.0, y_plate(27), COL_GLASS, True, "m1_core", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -760.0, -740.0, y_plate(30), COL_GLASS, True, "m1_core", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -760.0, -740.0, y_plate(30), COL_GLASS, True, "m1_core", z_strips=True)
    for pb in (27, 30, 33):
        _fill_rect(model,   80.0,  100.0, -760.0, -740.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=True)
        _fill_rect(model, -100.0,  -80.0, -760.0, -740.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=True)
    # 3) Forward internal Black cockpit instrument console (X=[-20..+20], Z=[-820..-780], p=20..31!)
    #    15 LDU clear of X=±35..±95 hinge pins & strictly below tilted windshield dn=+26 -> CLOSES 100% OF SIDE PT (0 px)!
    for pb in (20, 23, 26):
        _ps(model, "3003", COL_GLASS, 0.0, y_plate(pb), -800.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3023", COL_GLASS, 0.0, y_plate(29), -790.0, N_UP, N_PZ, "m1_core")
    _ps(model, "3023", COL_GLASS, 0.0, y_plate(30), -790.0, N_UP, N_PZ, "m1_core")
    # 4) Full-height center dark cockpit shadow curtain (X=[-60..+60], Z=[-780..-720], p=27..42)
    _fill_rect(model, -60.0, 60.0, -780.0, -740.0, y_plate(27), COL_GLASS, True,  "m1_core", z_strips=False)
    _fill_rect(model, -60.0, 60.0, -780.0, -740.0, y_plate(30), COL_GLASS, True,  "m1_core", z_strips=False)
    _fill_rect(model, -60.0, 60.0, -760.0, -740.0, y_plate(33), COL_GLASS, True,  "m1_core", z_strips=False)
    _fill_rect(model, -60.0, 60.0, -760.0, -740.0, y_plate(36), COL_GLASS, False, "m1_core", z_strips=False)
    for pb in (27, 30, 33, 36, 39):
        _fill_rect(model, -60.0, 60.0, -740.0, -720.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=False)

    # --- C. UPPER SIDE TUMBLEHOME WALLS (p=36..42, Y=-14..+34, 60481 65 deg slopes) ---
    for iz_idx in range(10):
        zc = -550.0 - 20.0 * iz_idx
        if zc in (-630.0, -650.0, -690.0, -710.0, -730.0):
            col_w, tag_w = COL_GLASS, "m1_glass"
        elif zc == -670.0:
            col_w, tag_w = COL_LOWER, "m1_cockpit"
        else:
            col_w, tag_w = COL_UPPER, "m1_cockpit"
        _ps(model, "60481", col_w,  110.0, y_plate(36), zc, N_UP, N_NX, tag_w)
        _ps(model, "60481", col_w, -110.0, y_plate(36), zc, N_UP, N_PX, tag_w)

    for pb in (36, 39):
        _fill_rect(model, -100.0,  -80.0, -740.0, -560.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=True)
        _fill_rect(model,   80.0,  100.0, -740.0, -560.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=True)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(36), COL_UPPER, True,  "m1_dock", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(39), COL_UPPER, False, "m1_dock", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(40), COL_UPPER, False, "m1_dock", z_strips=False)

    # =========================================================================
    # ZONE 6: CALIBRATED LOW-PROFILE CURVED BROW & SMOOTH ROOF (EXACT Y = +58 [p=45]!)
    # Dropped 1 plate (-8 LDU -> Y=+58.0) eliminating Cyan roof bar in BOTH Side & Front views!
    # =========================================================================
    # Tucked Upper V1 Technic Docking Bar at p=41..44 (Y=+26..+50 -> HOLE CENTER Y = +40.0 EXACT!)
    _ps(model, "3894", COL_LOWER,   0.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  80.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER, -80.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3024", COL_UPPER,  110.0, y_plate(42), -550.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "3024", COL_UPPER, -110.0, y_plate(42), -550.0, N_UP, N_PZ, "m1_roof")

    # Roof Ceiling Deck p=42 (Y=+34..+42, extending smoothly to Z=-760 right over windshield top!)
    _fill_rect(model, -120.0, 120.0, -740.0, -560.0, y_plate(42), COL_UPPER, False, "m1_roof", z_strips=False)
    _fill_rect(model,  -80.0,  80.0, -760.0, -740.0, y_plate(42), COL_UPPER, False, "m1_roof", z_strips=False)

    # Eyebrow windows & curved brow meeting windshield top DEAD FLUSH at Z = -760..-720 (p=43..45, top = EXACT Y=+58!)
    _ps(model, "15068", COL_UPPER,   0.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "15068", COL_GLASS,  40.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_glass")
    _ps(model, "15068", COL_GLASS, -40.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_glass")
    _ps(model, "11477", COL_UPPER,  70.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "11477", COL_UPPER, -70.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_roof")

    # Smooth Rounded Roof Shoulders (p=43..45, Y=+42..+58 = EXACT crown height!, Z=-740..-560, X=±80..±120)
    for zc in (-600.0, -680.0):
        _ps(model, "88930", COL_UPPER,  100.0, y_plate(43), zc, N_UP, N_NX, "m1_roof")
        _ps(model, "88930", COL_UPPER, -100.0, y_plate(43), zc, N_UP, N_PX, "m1_roof")
    _ps(model, "11477", COL_UPPER,  100.0, y_plate(43), -730.0, N_UP, N_NX, "m1_roof")
    _ps(model, "11477", COL_UPPER, -100.0, y_plate(43), -730.0, N_UP, N_PX, "m1_roof")
    _ps(model, "54200", COL_UPPER,  110.0, y_plate(43), -550.0, N_UP, N_NX, "m1_roof")
    _ps(model, "54200", COL_UPPER, -110.0, y_plate(43), -550.0, N_UP, N_PX, "m1_roof")

    # Roof interior deck p=43 (Y=+42..+50) + flush smooth tiled crown p=44 (Y=+50..+58 = EXACT Osprey1.png roof!)
    _fill_rect(model, -80.0, 80.0, -720.0, -560.0, y_plate(43), COL_UPPER, False, "m1_roof", z_strips=False)
    _fill_tiles(model, -80.0, 80.0, -720.0, -540.0, y_plate(44), COL_UPPER, "m1_roof")
    # Cap outer 3700 docking bricks at Z=-550, X=±90 with smooth LBG 3070b tiles (flush at Y=+58.0!)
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
        return "hinged_windshield_frame"
    if "roof" in tag:
        return "curved_brow_roof"
    if "flank" in tag or "cockpit" in tag:
        return "cockpit_shell_flanks"
    return "internal_core"


def main():
    model = build_m1_nose_cockpit()

    submodel_defs = [
        ("aft_docking_bulkhead",    "Aft V1 Docking Bulkhead (Z=-540)"),
        ("internal_core",           "Internal Monocoque Core & 0-px Passthrough Cockpit Console"),
        ("belly_chin_flir",         "Calibrated Boat-Hull Belly, Swept Chin & Hemispherical FLIR"),
        ("sculpted_nose_cone",      "5-Station Parabolic Cheeks, Dolphin Snout & CV-22 Radar"),
        ("cockpit_shell_flanks",    "Staggered SNOT Flanks, 45 deg A-Pillars & Tumblehome Walls"),
        ("hinged_windshield_frame", "Hinged 46.5 deg Windshield Frame & Mullions"),
        ("cockpit_glazing",         "Mirror-Smooth Glossy Black Glazing"),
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
            "title": "V-22 Osprey M1 v5 — High-Res Pixel-Art 100% LEGO System Nose & Cockpit (1:17.03)",
            "scale": "1:17.03",
            "docking_z": -540.0,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M1 v5) ===")
    ja = audit_mechanical_joints(model)
    print(f"M1 v5 Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:10])
    if ja["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:10])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M1 v5 mechanical joint audit failed!"


if __name__ == "__main__":
    main()
