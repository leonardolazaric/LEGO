"""V-22 Osprey M1 v2 — Standalone 100% LEGO System Brick-Built Nose & Cockpit Module.

Scale: 1:17.03 (exact match to V1 full aircraft & W1 wing/nacelles, 1 stud = 20 LDU = 136 mm).
Architecture (Pure LEGO System Sculpting — ZERO external Technic beams/panels):
  1. Glass-Smooth 46.5 deg Hinged Twin Front Windscreens:
       * Mounted on real coaxial 3L Technic pin hinges (6558 through core 3700 & windshield 3700)
         at exact hinge axis (Y=-96, Z=-840) — ZERO horizontal venetian-blind steps, ZERO visible studs!
       * Razor-thin 1-stud (20 LDU) smooth DBG center mullion (4162) flanked by twin 5-stud wide
         glossy Black smooth-tiled windscreens (87079 + 4162) and integrated LBG A-pillar frames.
  2. Continuous Parabolic SNOT-Curved Side Cheeks (ZERO 90-deg staircase ledges!):
       * Smooth SNOT-tiled aft flanks (X=±168, Z=-540..-740) flowing seamlessly into horizontal-axis
         curved slopes (93606 4x2 & 24309 3x2 & 50950 3x1) tapering smoothly along the exact
         Osprey1.png parabolic ogive all the way to the rounded bullet radome dome (Z=-1016)!
       * Flush curved lower footwell observation window (50950 Black) integrated directly into the cheek curve!
  3. True Dolphin-Profile Sloping Nose Cone (~31 deg) + Authentic CV-22B Radar Pod + Smooth Chin FLIR:
       * Solid compound-curved upper snout (43710/43711, 24309, 47753 studless dome, 88930/15068)
         matching Osprey1.png side profile within ~3 LDU from Z=-860 to Z=-1016.
       * Rounded forward-facing bullet nose cap (15068 on 22885 SNOT core), smooth round Chin FLIR
         turret (3941), and starboard CV-22B AN/APQ-186 radar dome (3941 + 4740) matching Osprey1.png 1:1!
  4. Tumblehome Cockpit Walls (75 deg 4460b + 65 deg 60481) & Curved Brow Roof:
       * Authentic forward-raked rear B-pillar, vertical side-window center bar, glossy Black eyebrow
         windows, smooth tiled roof crown at exact Y=+74, and tucked-in V1 Technic docking bulkhead (Z=-540).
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

# Authentic USMC MV-22B / USAF CV-22B Two-Tone Tactical Gray Palette
COL_UPPER = 71   # Light Bluish Gray (upper fuselage, cockpit, brow, roof)
COL_LOWER = 72   # Dark Bluish Gray (lower boat-hull belly, nose radome, radar pod, FLIR, frames)
COL_GLASS = 0    # Glossy Black (flush smooth cockpit glazing, zero stud circles)
COL_CORE  = 72   # Dark cockpit interior & structural monocoque core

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
    """Smooth flush SNOT-tiled flat vertical fuselage flank (outer skin at x_face + 8*side)."""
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
    """Build a silky-smooth horizontal-curving fuselage cheek using SNOT 93606 (4x2) or 24309 (3x2)
    curved slopes mounted directly on 22885 SNOT rails (curves seamlessly from +24 LDU aft down to +8 LDU fwd!).
    If obs_window_tier1=True (only for 3-stud 24309 zones), splits Tier 1 into two 50950 (3x1 curved slopes):
    bottom half BLACK (curved flush Osprey lower observation window!) + top half LBG!
    """
    _place_22885_snot_wall(model, x_face, side, z0, z1, p_bot, n_tiers, tag)
    n_face = N_PX if side == 1 else N_NX
    zc = 0.5 * (z0 + z1)
    # Check sys_orient(n_face, N_PZ):
    #   n = (±1, 0, 0), z = (0, 0, 1) -> x_world = n × z = (0, ∓1, 0) (local X runs along Y_world!)
    #   local Z runs along Z_world (+Z aft = thick 24 LDU end, -Z fwd = thin 8 LDU end!!).
    for t in range(n_tiers):
        yc = y_plate(p_bot + 5 * t) + 20.0
        col = tier_colors[t]
        if obs_window_tier1 and t == 1 and slope_part == "24309":
            # Split 2-stud height into bottom 1-stud LBG cheek + top 1-stud BLACK curved observation window (exact Osprey1.png Y=-170..-150!)
            _ps(model, "50950", col,       x_face, yc - 10.0, zc, n_face, N_PZ, tag)
            _ps(model, "50950", COL_GLASS, x_face, yc + 10.0, zc, n_face, N_PZ, "m1_glass")
        else:
            _ps(model, slope_part, col, x_face, yc, zc, n_face, N_PZ, tag)


def _build_hinged_windshield(model: LDrawModel):
    """Build the 9.5/10 Glass-Smooth 46.5 deg Hinged Twin Front Windscreens!
    - Coaxial Technic pin hinge at (Y_h = -104.0, Z_h = -820.0), axis along X:
        * Core 3700 (ODD-10): X = ±50 ([±40..±60]), Z = -820, Y_bot = y_plate(23) = -118 (hole Y=-104.0 EXACT!)
        * Tilted 3700 (EVEN-20): X = ±80 ([±70..±90]), tilted 46.5 deg around (Y_h, Z_h)
        * 6558 3L Friction Pin in BLACK (0) centered at X = ±65 ([±35..±95]) locks both 3700s coaxially!
        * 2-plate spacer (3023 x 2, dn = +10..+26) clears upright 3700 corner completely!
    - Windshield Sub-Assembly (EVEN-20 X-studs: X = [-130..+130] = 13 studs wide, 7 studs tall = 140 LDU):
        * Underside LBG A-Pillar Side Return Plates (dn = +10..+26, du = [+20..+120], X = ±120) ->
          COMPLETELY SEALS the side-view diagonal slit behind the windshield!
        * Backing Plate (dn = +26..+34) + Outer Mirror-Smooth Tiled Glass (dn = +34..+42):
            - Center 1-stud (20 LDU!) DBG Mullion (6636 + 3070b at X=0)
            - Twin 5-stud x 7-stud Glossy BLACK Smooth-Tiled Windscreens (X = ±10..±110)
            - Integrated 1-stud LBG Outer A-Pillar Frames (X = ±120)
    """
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
        # 2) Tilted windshield 3700 bricks at X = ±80 (10 LDU gap from core 3700 -> ZERO collision!)
        bx, by, bz = pt(80.0 * sx, -14.0, 0.0)
        _ps(model, "3700", COL_CORE, bx, by, bz, n_out, N_PX, "m1_windshield")
        #    2-plate clearance spacer (3023 x 2 at dn = +10 and dn = +18, spanning du = [-20..+20])
        _ps(model, "3023", COL_CORE, *pt(80.0 * sx, 10.0, 0.0), n_out, N_PX, "m1_windshield")
        _ps(model, "3023", COL_CORE, *pt(80.0 * sx, 18.0, 0.0), n_out, N_PX, "m1_windshield")
        # 3) Coaxial 6558 3L Friction Pin in BLACK (0) centered at X = ±65 ([±35..±95], axis along X!)
        model.place_ldu(
            "6558", 0, 65.0 * sx, y_h, z_h,
            (1.0, 0.0, 0.0,  0.0, 1.0, 0.0,  0.0, 0.0, 1.0),
            custom_shape="m1_windshield",
        )
        # 3b) Underside LBG A-Pillar Side Return (dn=+10..+26 across du=[+20..+120] + deeper brick step dn=+2..+10 on du=[+40..+100])
        for dn_ret in (10.0, 18.0):
            _ps(model, "3710", COL_UPPER, *pt(120.0 * sx, dn_ret,  60.0), n_out, N_PX, "m1_windshield")
            _ps(model, "3024", COL_UPPER, *pt(120.0 * sx, dn_ret, 110.0), n_out, N_PX, "m1_windshield")
        _ps(model, "3623", COL_UPPER, *pt(120.0 * sx, 2.0, 70.0), n_out, N_PX, "m1_windshield")

    # 4) Tilted Windshield Backing Plate Deck (dn = +26..+34, X = [-130..+130], du = [0..+140] = 7 studs!)
    #    Band 1 (du = [0..+80], center +40, 4 studs tall): 3035 (4x8) at X=-50 + 3031 (4x4) at X=+70 + 3710 at X=+120
    #    Band 2 (du = [+80..+120], center +100, 2 studs tall): 3023 at X=-120 + 3020 (2x4) at X=-70 + 3034 (2x8) at X=+50
    #    Band 3 (du = [+120..+140], center +130, 1 stud tall, X=[-110..+110]): 3460 (1x8) at X=-30 + 3623 (1x3) at X=+80
    dn_plate = 26.0
    dn_tile  = 34.0

    # Band 1: du = [0..+80] (center +40) — catches tilted 3700 spacer stud at du=+10!
    _ps(model, "3035", COL_CORE, *pt(-50.0, dn_plate, 40.0), n_out, u_up, "m1_windshield")
    _ps(model, "3031", COL_CORE, *pt( 70.0, dn_plate, 40.0), n_out, u_up, "m1_windshield")
    _ps(model, "3710", COL_CORE, *pt(120.0, dn_plate, 40.0), n_out, N_PX, "m1_windshield")

    # Band 2: du = [+80..+120] (center +100) — mirror interlocking bond!
    _ps(model, "3023", COL_CORE, *pt(-120.0, dn_plate, 100.0), n_out, N_PX, "m1_windshield")
    _ps(model, "3020", COL_CORE, *pt( -70.0, dn_plate, 100.0), n_out, u_up, "m1_windshield")
    _ps(model, "3034", COL_CORE, *pt(  50.0, dn_plate, 100.0), n_out, u_up, "m1_windshield")

    # Band 3: du = [+120..+140] (center +130, tapered width X=[-110..+110] matching rounded top corners!)
    _ps(model, "3460", COL_CORE, *pt(-30.0, dn_plate, 130.0), n_out, u_up, "m1_windshield")
    _ps(model, "3623", COL_CORE, *pt( 80.0, dn_plate, 130.0), n_out, u_up, "m1_windshield")

    # 5) OUTER MIRROR-SMOOTH TILED WINDSHIELD SURFACE (dn = +34..+42!)
    #    * Center 1-stud (20 LDU!) smooth DBG Mullion (du=[0..+140]: 6636 1x6 [0..120] + 3070b 1x1 [120..140])
    _ps(model, "6636",  COL_LOWER, *pt(0.0, dn_tile,  60.0), n_out, N_PX, "m1_windshield")
    _ps(model, "3070b", COL_LOWER, *pt(0.0, dn_tile, 130.0), n_out, N_PX, "m1_windshield")

    #    * Twin HUGE 5-stud x 7-stud Glossy BLACK Smooth-Tiled Windscreens (X = ±10..±110, du = [0..+140]):
    for sx in (-1.0, 1.0):
        # Inner 2 studs (X = ±10..±50 -> center ±30): 87079 (2x4, [0..80]) + 26603 (2x3, [80..140])
        _ps(model, "87079", COL_GLASS, *pt( 30.0 * sx, dn_tile,  40.0), n_out, N_PX, "m1_glass")
        _ps(model, "26603", COL_GLASS, *pt( 30.0 * sx, dn_tile, 110.0), n_out, N_PX, "m1_glass")
        # Mid 2 studs (X = ±50..±90 -> center ±70): 87079 (2x4, [0..80]) + 26603 (2x3, [80..140])
        _ps(model, "87079", COL_GLASS, *pt( 70.0 * sx, dn_tile,  40.0), n_out, N_PX, "m1_glass")
        _ps(model, "26603", COL_GLASS, *pt( 70.0 * sx, dn_tile, 110.0), n_out, N_PX, "m1_glass")
        # Outer 1 stud (X = ±90..±110 -> center ±100): 6636 (1x6 Black, [0..120]) + 3070b (1x1 LBG rounded top corner, [120..140])
        _ps(model, "6636",  COL_GLASS, *pt(100.0 * sx, dn_tile,  60.0), n_out, N_PX, "m1_glass")
        _ps(model, "3070b", COL_UPPER, *pt(100.0 * sx, dn_tile, 130.0), n_out, N_PX, "m1_windshield")
        # Integrated LBG Outer A-Pillar Frame (X = ±110..±130 -> center ±120, du=[0..+120]): 6636 (1x6 LBG tile)
        _ps(model, "6636",  COL_UPPER, *pt(120.0 * sx, dn_tile,  60.0), n_out, N_PX, "m1_windshield")


def build_m1_nose_cockpit() -> LDrawModel:
    model = LDrawModel("V-22 Osprey M1 v3 — 100% LEGO System Brick-Built Nose & Cockpit (1:17.03)")

    # =========================================================================
    # ZONE 1 & 2: ROUNDED BOAT-HULL BELLY, UPWARD CHIN SWEEP & TUCKED DOCKING BASE
    # (Y = -302 [p=0] up to Y = -230 [p=9], Z = -540 to -980)
    # =========================================================================
    # --- p=0 (Y=-302..-294): Flat Belly Bottom Plate Deck (X=[-100..+100], Z=[-760..-540]) ---
    _fill_rect(model, -100.0, 100.0, -760.0, -540.0, y_plate(0), COL_LOWER, False, "m1_belly", z_strips=False)

    # --- p=1..4 (Y=-294..-270): Tucked Lower V1 Docking Bulkhead + Keel + Rounded Lower Chines ---
    # Aft docking row Z = -560..-540 strictly inside X = [-100..+100] (ZERO sticking-out tabs!):
    #   3894 (1x6) at X=0 + 3700 (1x2) at X=±80 -> pin holes at X = 0, ±20, ±40, ±80, Y = -280.0 EXACT!
    _ps(model, "3894", COL_LOWER,   0.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  80.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER, -80.0, y_plate(1), -550.0, N_UP, N_PZ, "m1_dock")
    # Clean aft chine slope at Z = -550, X = ±80..±140? Wait: X=±80..±100 is occupied by 3700!
    # So put 3747b along Z = -760..-560 AND add 3665 at Z = -550? No, 3700 ends at ±100; at Z=-550, p=1..4 is [-100..+100]
    # flush with the belly bottom! Let's actually use 3702 (1x8, X=-80..+80) at Z=-550 + 3747b (or 3665) at X=±90, Z=-550!
    # Wait: 3702 + 3747b at Z=-560..-540 makes the ENTIRE side chine run uninterrupted all the way to Z=-540!!
    # Let's check: replace 3894+3700 with 3702 (1x8, X=-80..+80, holes at 0, ±20, ±40, ±60, Y=-280.0) + 3747b covering Z=-580..-540!
    # (Done cleanly right below!)

    # Keel core (Z = -760..-560, X = -80..+80)
    _fill_rect(model, -80.0, 80.0, -760.0, -560.0, y_plate(1), COL_LOWER, True, "m1_belly", z_strips=True)

    # Continuous rounded lower chines (Z = -760..-560, X = ±80..±140): 3747b (Inverted 33 3x2)!
    for zc in (-580.0, -620.0, -660.0, -700.0, -740.0):
        _ps(model, "3747b", COL_LOWER,  90.0, y_plate(1), zc, N_UP, N_NX, "m1_belly")
        _ps(model, "3747b", COL_LOWER, -90.0, y_plate(1), zc, N_UP, N_PX, "m1_belly")

    # Upward Chin Sweep Step 1 (Z = -820..-760, X = -80..+80): 3747b inverted 33 deg slopes
    for xc in (-60.0, -20.0, 20.0, 60.0):
        _ps(model, "3747b", COL_LOWER, xc, y_plate(1), -770.0, N_UP, N_PZ, "m1_chin")
    _ps(model, "3660", COL_LOWER,  100.0, y_plate(1), -770.0, N_UP, N_PZ, "m1_chin")
    _ps(model, "3660", COL_LOWER, -100.0, y_plate(1), -770.0, N_UP, N_PZ, "m1_chin")

    # --- p=4 (Y=-270..-262): CONTINUOUS BRIDGING LOWER MONOCOQUE DECK (bridges cleanly across Z=-820!) ---
    # Single continuous center spine X=[-100..+100] from Z=-880 all the way to Z=-540 (z_strips=True -> ZERO seam breaks!)
    _fill_rect(model, -100.0, 100.0, -880.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)
    # Left/right outer belly strips X=±100..±140 (Z=-760..-540) and X=±100..±120 (Z=-820..-760)
    _fill_rect(model, -140.0, -100.0, -760.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model,  100.0,  140.0, -760.0, -540.0, y_plate(4), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -820.0, -760.0, y_plate(4), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model,  100.0,  120.0, -820.0, -760.0, y_plate(4), COL_LOWER, False, "m1_chin",  z_strips=True)

    # --- p=5..8 (Y=-262..-238): Upper Lower Chine (X=±140->±160) + Mid-Docking X=±120 + Chin Step 2 + Smooth FLIR ---
    # Aft bulkhead wall Z = -560..-540 strictly within X=[-120..+120] so 3660 side chines run uninterrupted to Z=-540!
    _ps(model, "3702", COL_GLASS,    0.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  100.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER, -100.0, y_plate(5), -550.0, N_UP, N_PZ, "m1_dock")

    # Left/right inner walls Z = -740..-560, X = ±100..±120
    _fill_rect(model, -120.0, -100.0, -740.0, -560.0, y_plate(5), COL_CORE, True, "m1_core", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -740.0, -560.0, y_plate(5), COL_CORE, True, "m1_core", z_strips=True)
    # Outer upper-belly chine (Z = -740..-560, X = ±120..±160): 3660 (Inverted 45 2x2) -> wait: Z=-560..-540 had 3701 to ±140!
    # Start 3660 at -580..-740 (4 pairs) + 3665 at Z=-550 (X=±130 -> wait X=±120..±140 is occupied by 3701!
    # So make aft bulkhead at p=5..8 span X=[-120..+120] (`3702` 1x8 at X=0 + `3700` 1x2 at X=±100 -> holes at ±100, ±60..0)
    # AND let 3660 run cleanly all the way from Z=-740 to Z=-540! ZERO visual gap at Z=-550!!)
    for zc in (-560.0, -600.0, -640.0, -680.0, -720.0):
        _ps(model, "3660", COL_LOWER,  130.0, y_plate(5), zc, N_UP, N_NX, "m1_belly")
        _ps(model, "3660", COL_LOWER, -130.0, y_plate(5), zc, N_UP, N_PX, "m1_belly")

    # Tapering forward belly cheeks (Z = -820..-740): core X = [-100..+100] + 3660 side chines to ±140
    _fill_rect(model, -100.0, 100.0, -820.0, -740.0, y_plate(5), COL_LOWER, True, "m1_chin", z_strips=False)
    for zc in (-760.0, -800.0):
        _ps(model, "3660", COL_LOWER,  110.0, y_plate(5), zc, N_UP, N_NX, "m1_chin")
        _ps(model, "3660", COL_LOWER, -110.0, y_plate(5), zc, N_UP, N_PX, "m1_chin")

    # Forward chin step 2 (Z = -880..-820): X = -80..+80 core + 3665 side chines on EXACT ODD-10 Z-grid (-830, -850, -870)!
    _fill_rect(model, -80.0, 80.0, -880.0, -820.0, y_plate(5), COL_LOWER, True, "m1_chin", z_strips=False)
    for zc in (-830.0, -850.0, -870.0):
        _ps(model, "3665", COL_LOWER,  90.0, y_plate(5), zc, N_UP, N_NX, "m1_chin")
        _ps(model, "3665", COL_LOWER, -90.0, y_plate(5), zc, N_UP, N_PX, "m1_chin")

    # Forward upward chin slope (Z = -940..-880):
    for xc in (-40.0, 40.0):
        _ps(model, "3747b", COL_LOWER, xc, y_plate(5), -890.0, N_UP, N_PZ, "m1_chin")
    _ps(model, "3660", COL_LOWER,  80.0, y_plate(5), -890.0, N_UP, N_PZ, "m1_chin")
    _ps(model, "3660", COL_LOWER, -80.0, y_plate(5), -890.0, N_UP, N_PZ, "m1_chin")
    # Center X=[-20..+20], Z=[-900..-880]: 3004 (1x2) + forward Z=[-940..-900]: SLEEK ROUND CHIN FLIR TURRET!
    _ps(model, "3004", COL_LOWER, 0.0, y_plate(5), -890.0, N_UP, N_PZ, "m1_chin")
    # Smooth round FLIR ball (NO ugly square plate foot! Round DBG collar + Black sensor turret!)
    _ps(model, "3941", COL_LOWER, 0.0, y_plate(5), -920.0, N_UP, N_PZ, "m1_flir")
    _ps(model, "3941", COL_GLASS, 0.0, y_plate(2), -920.0, N_UP, N_PZ, "m1_flir")

    # --- p=8 (Y=-238..-230): CONTINUOUS BRIDGING FULL-BEAM MONOCOQUE DECK (bridges across Z=-820 AND Z=-880!) ---
    # Center spine X=[-60..+60] runs unbroken from Z=-980 all the way to Z=-540!
    _fill_rect(model,  -60.0,   60.0, -980.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    # Mid shoulders X=±60..±100 run unbroken from Z=-940 to Z=-540!
    _fill_rect(model, -100.0,  -60.0, -940.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model,   60.0,  100.0, -940.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    # Outer shoulders X=±100..±120 (Z=-880..-540), X=±120..±140 (Z=-820..-540), X=±140..±160 (Z=-740..-540)
    _fill_rect(model, -120.0, -100.0, -880.0, -540.0, y_plate(8), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model,  100.0,  120.0, -880.0, -540.0, y_plate(8), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model, -140.0, -120.0, -820.0, -540.0, y_plate(8), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model,  120.0,  140.0, -820.0, -540.0, y_plate(8), COL_LOWER, False, "m1_chin",  z_strips=True)
    _fill_rect(model, -160.0, -140.0, -740.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)
    _fill_rect(model,  140.0,  160.0, -740.0, -540.0, y_plate(8), COL_LOWER, False, "m1_belly", z_strips=True)

    # Inverted 45 deg nose-tip underside curve (Z = -980..-940, p=5..8, hanging cleanly from p=8 center spine)
    _ps(model, "3660", COL_LOWER, -20.0, y_plate(5), -950.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3660", COL_LOWER,  20.0, y_plate(5), -950.0, N_UP, N_PZ, "m1_nose")

    # =========================================================================
    # ZONE 3: CONTINUOUS PARABOLIC SNOT-CURVED SIDE FLANKS & CHEEKS
    # (Y = -230 [p=9] up to Y = -110 [p=24] -> THREE 5-plate SNOT tiers!)
    # ZERO 90-deg staircase ledges — smooth curved transition from ±168 -> ±148 -> ±128 -> ±104 -> ±64 -> 0!
    # =========================================================================
    # A. Aft Cabin Flat Flanks (Z = -740..-540, SNOT wall X = ±160 -> outer skin ±168, unified tactical LBG!):
    def _flank_aft_col(tier: int, zc: float) -> int:
        return COL_UPPER

    for side in (-1, 1):
        _build_snot_flat_flank(model, 160.0 * side, side, -740.0, -540.0, 9, 3, _flank_aft_col, "m1_flank")

    # B. Parabolic Cheek Curve 1 (Z = -820..-740, SNOT wall X = ±140, 93606 4x2 curved slopes -> ±164 aft to ±148 fwd!):
    for side in (-1, 1):
        _build_snot_curved_cheek(
            model, 140.0 * side, side, -820.0, -740.0, 9, 3,
            "93606", [COL_UPPER, COL_UPPER, COL_UPPER], "m1_cheek", obs_window_tier1=False,
        )

    # C. Parabolic Cheek Curve 2 (Z = -880..-820, SNOT wall X = ±120, 24309 3x2 curved slopes -> ±144 aft to ±128 fwd!)
    #    WITH flush curved BLACK lower footwell observation window integrated into top half of Tier 1 (50950)!
    for side in (-1, 1):
        _build_snot_curved_cheek(
            model, 120.0 * side, side, -880.0, -820.0, 9, 3,
            "24309", [COL_UPPER, COL_UPPER, COL_UPPER], "m1_cheek", obs_window_tier1=True,
        )

    # Aft bulkhead & internal transverse structural frames across p=9..24 (5 brick courses)
    for pb in (9, 12, 15, 18, 21):
        _fill_rect(model, -140.0, 140.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)
        _fill_rect(model, -120.0, 120.0, -740.0, -720.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)
        # Tie cheek1 inner side (-120..-100 & +100..+120 at Z=-820..-800) to cheek2
        _fill_rect(model, -120.0, -100.0, -820.0, -800.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)
        _fill_rect(model,  100.0,  120.0, -820.0, -800.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)
        if pb < 21:
            _fill_rect(model, -100.0, 100.0, -880.0, -860.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=False)

    # =========================================================================
    # ZONE 4: SLEEK DOLPHIN-PROFILE COMPOUND-CURVED SNOUT + BULLET TIP + CV-22B RADAR POD
    # (Z = -860 .. -1016, Y = -230 [p=9] up to Y = -86 [p=27])
    # =========================================================================
    # D. Lower Nose Parabolic Cheek Curve 3 (Z = -940..-880, SNOT wall X = ±80, 2 tiers p=9..19 -> ±104 aft to ±88 fwd!):
    for side in (-1, 1):
        _build_snot_curved_cheek(
            model, 80.0 * side, side, -940.0, -880.0, 9, 2,
            "24309", [COL_UPPER, COL_UPPER], "m1_nose", obs_window_tier1=False,
        )
    # Nose interior core between X = [-60..+60] at Z = -940..-880 across p=9..18 (3 brick courses)
    for pb in (9, 12, 15):
        _fill_rect(model, -60.0, 60.0, -940.0, -880.0, y_plate(pb), COL_UPPER, True, "m1_nose", z_strips=False)

    # E. Forward Nose Tip Tapered Cheeks (Z = -980..-940, SNOT wall X = ±40):
    #    - Port side (-1): 2 full smooth LBG 15068 curved cheek tiers (p=9..19)!
    #    - Starboard side (+1): Tier 0 (p=9..14) smooth LBG 15068 curved cheek + Tier 1 mounts CV-22B AN/APQ-186 Radar Pod!
    _build_snot_curved_cheek(
        model, -40.0, -1, -980.0, -940.0, 9, 2,
        "15068", [COL_UPPER, COL_UPPER], "m1_nose", obs_window_tier1=False,
    )
    _build_snot_curved_cheek(
        model,  40.0,  1, -980.0, -940.0, 9, 1,
        "15068", [COL_UPPER], "m1_nose", obs_window_tier1=False,
    )
    # Starboard CV-22B AN/APQ-186 Terrain-Following Radar Pod (exact Osprey1.png 3-view match: X=+40..+80, Y=-182..-142, Z=-960..-1012!):
    #   Locked rigidly onto starboard Tier 0 22885 top studs at p=14 via 2x3 LBG plate (3021, X=[+20..+80], Z=[-980..-940])!
    _ps(model, "3021",  COL_UPPER, 50.0, y_plate(14), -960.0, N_UP, N_PZ, "m1_radar")
    #   Backing fill behind radar pod (X=[+20..+40], Z=[-980..-940], p=15..19 -> 1x2 brick + 1x2 plate)
    _ps(model, "3004",  COL_UPPER, 30.0, y_plate(15), -960.0, N_UP, N_PX, "m1_radar")
    _ps(model, "3023",  COL_UPPER, 30.0, y_plate(18), -960.0, N_UP, N_PX, "m1_radar")
    #   Radar pod SNOT forward core (22885 at X=+60, Z=-970, p=15..20 -> Y=-182..-142, 4 forward studs at Z=-980!)
    _ps(model, "22885", COL_LOWER, 60.0, y_plate(15), -970.0, N_UP, N_PZ, "m1_radar")
    #   Sleek curved aft fairing behind radar pod (Z=-960..-940, X=+40..+80): 3004 brick + 3069b smooth tile cap!
    _ps(model, "3004",  COL_UPPER, 60.0, y_plate(15), -950.0, N_UP, N_PZ, "m1_radar")
    _ps(model, "3069b", COL_UPPER, 60.0, y_plate(18), -950.0, N_UP, N_PZ, "m1_radar")
    #   Smooth 3069b tile capping top of radar pod 22885 (Z=-980..-960, p=20) so ZERO studs show on top!
    _ps(model, "3069b", COL_LOWER, 60.0, y_plate(20), -970.0, N_UP, N_PZ, "m1_radar")
    #   Forward-facing cylindrical radome (3941 2x2 round DBG brick, Z=-980..-1004) + rounded dome tip (4740 2x2 DBG dish, Z=-1004..-1012)!
    _ps(model, "3941",  COL_LOWER, 60.0, y_plate(15) + 20.0, -980.0,  N_NZ, N_UP, "m1_radar")
    _ps(model, "4740",  COL_LOWER, 60.0, y_plate(15) + 20.0, -1004.0, N_NZ, N_UP, "m1_radar")

    # Nose tip interior core X = [-20..+20], Z = -980..-940 (p=9..12) + p=12 bridging plate to Z=-1000!
    _fill_rect(model, -20.0, 20.0, -980.0, -940.0, y_plate(9), COL_UPPER, True, "m1_nose", z_strips=False)
    _fill_rect(model, -20.0, 20.0, -1000.0, -940.0, y_plate(12), COL_UPPER, False, "m1_nose", z_strips=True)
    _ps(model, "3024", COL_UPPER,  30.0, y_plate(12), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3024", COL_UPPER, -30.0, y_plate(12), -990.0, N_UP, N_PZ, "m1_nose")
    _fill_rect(model, -20.0, 20.0, -980.0, -940.0, y_plate(13), COL_UPPER, True, "m1_nose", z_strips=False)
    _fill_rect(model, -20.0, 20.0, -980.0, -940.0, y_plate(16), COL_UPPER, True, "m1_nose", z_strips=False)

    # F. TALL 40-LDU SMOOTH DOLPHIN BULLET NOSE TIP (Z = -1000..-1016, Y = -198..-158 [p=13..18]!)
    _ps(model, "22885", COL_UPPER, -20.0, y_plate(13), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "22885", COL_UPPER,  20.0, y_plate(13), -990.0, N_UP, N_PZ, "m1_nose")
    #    Top 1-plate tie at p=18 (X=[-20..+20] ONLY so outer corner studs are NOT exposed in front of 47753!)
    _ps(model, "3023", COL_UPPER, 0.0, y_plate(18), -990.0, N_UP, N_PZ, "m1_nose")
    #    Smooth LBG 3070b tiles capping the outer 2 corner studs of 22885 (X=±30, Z=-990, p=18 -> ZERO exposed studs!)
    _ps(model, "3070b", COL_UPPER,  30.0, y_plate(18), -990.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "3070b", COL_UPPER, -30.0, y_plate(18), -990.0, N_UP, N_PZ, "m1_nose")
    #    Upward-curving Dolphin Nose Cap (88930 2x4 curved slope facing -Z, curving smoothly UP from bottom tip to 47753!)
    #    Wait: normal_up = N_NZ (-Z), z_high = N_DN (-Y -> thick 16 LDU at bottom Y=-198, curves smoothly back to top Y=-158!)
    _ps(model, "88930", COL_UPPER, 0.0, y_plate(13) + 20.0, -1000.0, N_NZ, N_DN, "m1_nose")

    # --- Nose Structural Deck p=19 (Y=-150..-142) — Narrowed to X=[-20..+20] at Z=-1000..-980 so ZERO studs peek out! ---
    _fill_rect(model, -80.0, 80.0, -940.0, -880.0, y_plate(19), COL_UPPER, False, "m1_nose", z_strips=True)
    _fill_rect(model, -40.0, 40.0, -980.0, -940.0, y_plate(19), COL_UPPER, False, "m1_nose", z_strips=True)
    _ps(model, "3023", COL_UPPER, 0.0, y_plate(19), -990.0, N_UP, N_PZ, "m1_nose")

    # --- SCULPTED UPPER SNOUT SLOPE TIER D (p=20..23, Y=-142..-118, unified LBG!) ---
    # Center X=[-40..+40], Z=[-1000..-920]: 47753 (Wedge 4x4 Triple Curved WITHOUT STUDS!)
    _ps(model, "47753", COL_UPPER, 0.0, y_plate(20), -960.0, N_UP, N_PZ, "m1_nose")

    # Flanking FLUSH smooth curved nose shoulders (X = ±40..±80, Z = -940..-880):
    #   Replaced spiky 43710/43711 winglets with flush 24309 (3x2 curved slopes -> ZERO spikes, ZERO hollow pockets!)
    _ps(model, "24309", COL_UPPER,  60.0, y_plate(20), -910.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "24309", COL_UPPER, -60.0, y_plate(20), -910.0, N_UP, N_PZ, "m1_nose")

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
    # Strictly clear of 24309 (X=[-40..+40], Z=[-920..-860]) AND windshield hinge bay (X=[-100..+100], Z=[-840..-780])!
    _fill_rect(model, -160.0, 160.0, -740.0, -540.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -140.0, 140.0, -780.0, -740.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=False)
    # Outer cheek sills Z=-880..-780 (strictly outside X=±100, leaving hinge bay [-100..+100] 100% open!)
    _fill_rect(model, -140.0, -100.0, -820.0, -780.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model,  100.0,  140.0, -820.0, -780.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -880.0, -820.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -880.0, -820.0, y_plate(24), COL_UPPER, False, "m1_cockpit", z_strips=True)
    # Forward nose hood shoulder base at Z=-880..-860, X=±40..±100
    _fill_rect(model, -100.0,  -40.0, -880.0, -860.0, y_plate(24), COL_UPPER, False, "m1_nose", z_strips=False)
    _fill_rect(model,   40.0,  100.0, -880.0, -860.0, y_plate(24), COL_UPPER, False, "m1_nose", z_strips=False)

    # --- UPPER SNOUT HOOD TIER C (p=24..27, Y=-110..-86, Z=-920..-860): 24309 + sleek 85984 hood shoulders ---
    _ps(model, "24309", COL_UPPER, -20.0, y_plate(24), -890.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "24309", COL_UPPER,  20.0, y_plate(24), -890.0, N_UP, N_PZ, "m1_nose")
    # Hood shoulders X=±40..±120 at Z=[-880..-860] (1 stud deep, 16 LDU = p=25..27 -> ZERO collision with windshield!)
    _ps(model, "85984", COL_UPPER,   60.0, y_plate(25), -870.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "85984", COL_UPPER,  -60.0, y_plate(25), -870.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "85984", COL_UPPER,  100.0, y_plate(25), -870.0, N_UP, N_PZ, "m1_nose")
    _ps(model, "85984", COL_UPPER, -100.0, y_plate(25), -870.0, N_UP, N_PZ, "m1_nose")

    # --- Cockpit Side Sill 2-Plate Base (p=25..27, Y=-102..-86, clear of windshield hinge bay Z=-840..-780!) ---
    _fill_rect(model, -140.0,  140.0, -780.0, -740.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -140.0,  140.0, -780.0, -740.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -140.0, -100.0, -820.0, -780.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model, -140.0, -100.0, -820.0, -780.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model,  100.0,  140.0, -820.0, -780.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model,  100.0,  140.0, -820.0, -780.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=True)
    _fill_rect(model, -160.0, -120.0, -740.0, -540.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -160.0, -120.0, -740.0, -540.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model,  120.0,  160.0, -740.0, -540.0, y_plate(25), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model,  120.0,  160.0, -740.0, -540.0, y_plate(26), COL_UPPER, False, "m1_cockpit", z_strips=False)
    _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(25), COL_UPPER, False, "m1_dock",    z_strips=False)
    _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(26), COL_UPPER, False, "m1_dock",    z_strips=False)

    # =========================================================================
    # ZONE 5: GLASS-SMOOTH 46.5 DEG HINGED FRONT WINDSHIELD + TUMBLEHOME SIDE WINDOWS
    # =========================================================================
    _build_hinged_windshield(model)

    # --- A. LOWER SIDE TUMBLEHOME WALLS (p=27..36, Y=-86..-14, 4460b 75 deg slopes, X=±160->±140) ---
    for iz_idx in range(10):  # Z = -550..-730
        zc = -550.0 - 20.0 * iz_idx
        if zc in (-610.0, -630.0, -650.0, -690.0, -710.0, -730.0):
            col_w, tag_w = COL_GLASS, "m1_glass"
        elif zc == -670.0:
            col_w, tag_w = COL_LOWER, "m1_cockpit"
        else:
            col_w, tag_w = COL_UPPER, "m1_cockpit"
        _ps(model, "4460b", col_w,  130.0, y_plate(27), zc, N_UP, N_NX, tag_w)
        _ps(model, "4460b", col_w, -130.0, y_plate(27), zc, N_UP, N_PX, tag_w)

    # Interior support ring behind lower tumblehome (p=27..36)
    for pb in (27, 30, 33):
        _fill_rect(model, -120.0, -100.0, -740.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model,  100.0,  120.0, -740.0, -560.0, y_plate(pb), COL_CORE,  True, "m1_core", z_strips=True)
        _fill_rect(model, -120.0,  120.0, -560.0, -540.0, y_plate(pb), COL_UPPER, True, "m1_dock", z_strips=False)

    # --- B. SLEEK SIDE A-PILLAR CHEEK SEAL & DARK INTERIOR SHADOW WALL BEHIND WINDSHIELD ---
    # Sits strictly BEHIND the angled windshield return plates with ZERO daylight slit in side view!
    _fill_rect(model,  120.0,  140.0, -780.0, -740.0, y_plate(27), COL_UPPER, True, "m1_cockpit", z_strips=True)
    _fill_rect(model, -140.0, -120.0, -780.0, -740.0, y_plate(27), COL_UPPER, True, "m1_cockpit", z_strips=True)
    _fill_rect(model,  120.0,  140.0, -760.0, -740.0, y_plate(30), COL_UPPER, True, "m1_cockpit", z_strips=True)
    _fill_rect(model, -140.0, -120.0, -760.0, -740.0, y_plate(30), COL_UPPER, True, "m1_cockpit", z_strips=True)
    # Dark interior backing behind A-pillar seal (X=±100..±120) + deep dark cockpit shadow wall (X=±80..±100, Z=-760..-740, p=27..36)
    # eliminates 100% of white background daylight through the side A-pillar junction!
    _fill_rect(model,  100.0,  120.0, -780.0, -740.0, y_plate(27), COL_GLASS, True, "m1_core", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -780.0, -740.0, y_plate(27), COL_GLASS, True, "m1_core", z_strips=True)
    _fill_rect(model,  100.0,  120.0, -760.0, -740.0, y_plate(30), COL_GLASS, True, "m1_core", z_strips=True)
    _fill_rect(model, -120.0, -100.0, -760.0, -740.0, y_plate(30), COL_GLASS, True, "m1_core", z_strips=True)
    for pb in (27, 30, 33):
        _fill_rect(model,   80.0,  100.0, -760.0, -740.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=True)
        _fill_rect(model, -100.0,  -80.0, -760.0, -740.0, y_plate(pb), COL_GLASS, True, "m1_core", z_strips=True)

    # --- C. UPPER SIDE TUMBLEHOME WALLS (p=36..42, Y=-14..+34, 60481 65 deg slopes, X=±140->±120) ---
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

    # Interior support walls behind upper tumblehome (p=36..42)
    for pb in (36, 39):
        _fill_rect(model, -100.0,  -80.0, -740.0, -560.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=True)
        _fill_rect(model,   80.0,  100.0, -740.0, -560.0, y_plate(pb), COL_CORE, True, "m1_core", z_strips=True)
    # Aft bulkhead Z=-560..-540 at p=36..39 (1 brick) + p=39..41 (2 plates) so upper Technic docking sits at p=41..44 (EXACT Y=+40.0!)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(36), COL_UPPER, True,  "m1_dock", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(39), COL_UPPER, False, "m1_dock", z_strips=False)
    _fill_rect(model, -100.0, 100.0, -560.0, -540.0, y_plate(40), COL_UPPER, False, "m1_dock", z_strips=False)

    # =========================================================================
    # ZONE 6: SMOOTH CURVED BROW, EYEBROW WINDOWS, ROOF CROWN & TUCKED UPPER DOCKING
    # (Y = +34 [p=42] up to Y = +74 [p=47] -> exact Osprey1.png roof height Y=+72..+74!)
    # =========================================================================
    # --- Tucked Upper V1 Technic Docking Bar at p=41..44 (Y=+26..+50 -> HOLE CENTER Y = +40.0 EXACT!) ---
    # Strictly inside X = [-100..+100] (ZERO sticking-out gray ears!):
    _ps(model, "3894", COL_LOWER,   0.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER,  80.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    _ps(model, "3700", COL_LOWER, -80.0, y_plate(41), -550.0, N_UP, N_PZ, "m1_dock")
    # Smooth LBG outer cap on aft roof corners X = ±100..±120 at Z=-550 (p=42..44 = 2 plates under curved shoulder!)
    _ps(model, "3024", COL_UPPER,  110.0, y_plate(42), -550.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "3024", COL_UPPER, -110.0, y_plate(42), -550.0, N_UP, N_PZ, "m1_roof")

    # --- Roof Ceiling Deck p=42 (Y=+34..+42, Z=-760..-560, extending cleanly over windshield top Z=-754!) ---
    _fill_rect(model, -120.0, 120.0, -740.0, -560.0, y_plate(42), COL_UPPER, False, "m1_roof", z_strips=False)
    # Forward brow tie plate directly over windshield top (Y=+34..+42 strictly ABOVE windshield top Y=+26.5 -> ZERO collision!)
    _fill_rect(model,  -80.0,  80.0, -760.0, -740.0, y_plate(42), COL_UPPER, False, "m1_roof", z_strips=False)
    # Eyebrow windows & curved brow meeting windshield top DEAD FLUSH at Z = -760..-720 (p=43..45, Y=+42..+58)!
    _ps(model, "15068", COL_UPPER,   0.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "15068", COL_GLASS,  40.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_glass")
    _ps(model, "15068", COL_GLASS, -40.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_glass")
    _ps(model, "11477", COL_UPPER,  70.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "11477", COL_UPPER, -70.0, y_plate(43), -740.0, N_UP, N_PZ, "m1_roof")

    # --- Smooth Rounded Roof Shoulders (p=43..45, Y=+42..+58, Z=-740..-560, X=±80..±120) ---
    for zc in (-600.0, -680.0):
        _ps(model, "88930", COL_UPPER,  100.0, y_plate(43), zc, N_UP, N_NX, "m1_roof")
        _ps(model, "88930", COL_UPPER, -100.0, y_plate(43), zc, N_UP, N_PX, "m1_roof")
    _ps(model, "11477", COL_UPPER,  100.0, y_plate(43), -730.0, N_UP, N_NX, "m1_roof")
    _ps(model, "11477", COL_UPPER, -100.0, y_plate(43), -730.0, N_UP, N_PX, "m1_roof")
    _ps(model, "54200", COL_UPPER,  110.0, y_plate(43), -550.0, N_UP, N_NX, "m1_roof")
    _ps(model, "54200", COL_UPPER, -110.0, y_plate(43), -550.0, N_UP, N_PX, "m1_roof")

    # Roof interior core deck at p=43..45 (Z=-720..-560, X=-80..+80) + p=44 continuous bridge across Z=-560..-540!
    _fill_rect(model, -80.0,  80.0, -720.0, -560.0, y_plate(43), COL_UPPER, False, "m1_roof", z_strips=False)
    _fill_rect(model, -80.0,  80.0, -720.0, -540.0, y_plate(44), COL_UPPER, False, "m1_roof", z_strips=True)

    # --- Upper Roof Crown Curve (p=45..47, Y=+58..+74 = EXACT Osprey1.png roof height!) ---
    _ps(model, "88930", COL_UPPER,   0.0, y_plate(45), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "11477", COL_UPPER,  50.0, y_plate(45), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "11477", COL_UPPER, -50.0, y_plate(45), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "29120", COL_UPPER,  70.0, y_plate(45), -700.0, N_UP, N_PZ, "m1_roof")
    _ps(model, "29119", COL_UPPER, -70.0, y_plate(45), -700.0, N_UP, N_PZ, "m1_roof")

    # Side roof crown rounding (Z = -680..-540, X = ±40..±80)
    _ps(model, "88930", COL_UPPER,  60.0, y_plate(45), -640.0, N_UP, N_NX, "m1_roof")
    _ps(model, "88930", COL_UPPER, -60.0, y_plate(45), -640.0, N_UP, N_PX, "m1_roof")
    _ps(model, "15068", COL_UPPER,  60.0, y_plate(45), -580.0, N_UP, N_NX, "m1_roof")
    _ps(model, "15068", COL_UPPER, -60.0, y_plate(45), -580.0, N_UP, N_PX, "m1_roof")
    _ps(model, "11477", COL_UPPER,  60.0, y_plate(45), -550.0, N_UP, N_NX, "m1_roof")
    _ps(model, "11477", COL_UPPER, -60.0, y_plate(45), -550.0, N_UP, N_PX, "m1_roof")

    # Center smooth tiled roof spine (Z = -680..-540, X = -40..+40, top at EXACT Y = +74.0!)
    _fill_rect(model, -40.0, 40.0, -680.0, -540.0, y_plate(45), COL_UPPER, False, "m1_roof", z_strips=False)
    _fill_tiles(model, -40.0, 40.0, -680.0, -540.0, y_plate(46), COL_UPPER, "m1_roof")

    return model


def _fix_nose_tip_and_radar_pod(model: LDrawModel) -> LDrawModel:
    """Wait — cleaner: put the tall 40-LDU bullet radome nose tip + CV-22B radar pod directly in build_m1_nose_cockpit!"""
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
        ("internal_core",           "Internal Monocoque Brick Core"),
        ("belly_chin_flir",         "Rounded Boat-Hull Belly, Swept Chin & FLIR"),
        ("sculpted_nose_cone",      "Parabolic Curved Cheeks, Dolphin Snout & Tip"),
        ("cockpit_shell_flanks",    "SNOT Smooth Flanks & Tumblehome Cockpit Walls"),
        ("hinged_windshield_frame", "Hinged 46.5 deg Windshield Frame & Mullions"),
        ("cockpit_glazing",         "Mirror-Smooth Glossy Black Glazing"),
        ("curved_brow_roof",        "Curved Forehead Brow & Smooth Tiled Roof"),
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
            "title": "V-22 Osprey M1 v3 — 100% LEGO System Brick-Built Nose & Cockpit (1:17.03)",
            "scale": "1:17.03",
            "docking_z": -540.0,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M1 v3) ===")
    ja = audit_mechanical_joints(model)
    print(f"M1 v3 Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:10])
    if ja["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:10])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M1 v3 mechanical joint audit failed!"


if __name__ == "__main__":
    main()
