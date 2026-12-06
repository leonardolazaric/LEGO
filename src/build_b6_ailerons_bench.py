"""
Parametric Generator for Version B6:
Dedicated Cutaway Aircraft Mechanical Testbed — Cockpit Control Stick -> Differential Ailerons
Scale: v4 Giant Collector Scale (1:13.5) with ODD Centerline Symmetry (ix = 0 at X = +10 LDU)

Purpose:
  Prove and validate a 100% real, zero-backlash, zero-binding LEGO Technic differential
  aileron control mechanism inside a cutaway central fuselage + wing test section before
  integrating it into a full aircraft.

Mechanical Architecture:
  1. Control Stick (Cloche) in open 7-stud cockpit (ix = 0, sz = 40) clamped via 6536
     onto a longitudinal Technic Axle 12 (3708) running forward under the cockpit floor.
  2. Central 90-deg 3-Gear Differential Bevel Gearbox (3 x 32270 12T Double Bevel Gears)
     locked inside a rigid Technic brick bearing cage at exact pinhole elevation (cy = 13.75p):
       - Central gear on Z-shaft meshes simultaneously with Left & Right opposing 12T bevel gears!
       - Tilting stick RIGHT (+roll) drives LEFT wing shaft +angle (Left Aileron DOWN)
         and RIGHT wing shaft -angle (Right Aileron UP) -> aerodynamically exact RIGHT bank!
  3. Decoupled Structural & Control Spars:
       - Front Main Spar (sz = 24): Double-Decker Staggered Technic I-Beam (6 plates tall)
         carries 100% of wing bending load.
       - Rear Control Spar (sz = 32): Inboard Technic bricks act as low-friction radial bearings
         for the straight horizontal counter-rotating Aileron Torque Shafts (3708 + 59443 + 3705).
  4. Doubly-Supported Moving Ailerons (16 studs = 12.8 cm long x 4 studs chord each):
       - Clamped rigidly onto the rotating torque shafts at 3 stations per wing via 32039
         connectors and supported at the outer wingtip by a 3700 Technic bearing rib.
  5. Cutaway Inspection Design:
       - Central gearbox bay & left inner wing upper skin left open so all 3 bevel gears,
         bushes (3713), axle joiners (59443), and front double-decker spar are visible!
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Dict, Tuple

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
    TRANS_CLEAR,
    WHITE,
    YELLOW,
    LDrawModel,
    mat_mul3,
    rot_x_mat,
    rot_y_mat,
    rot_z_mat,
)
from render_4view import render_4view


def build_b6_ailerons_bench() -> LDrawModel:
    m = LDrawModel(
        title="Macchi M.33 B6 - Banco Prova Meccanismo Cloche -> Alettoni Differenziali (1:13.5)",
        author="Antigravity LEGO CAD",
    )

    # Coordinate convention for ODD symmetry:
    #   Centerline stud column ix = 0 spans X = [0, 20] LDU -> center cx_stud = 0.5!
    #   Fuselage chine: ix = -6..+6 (13 studs wide!)
    #   Upper fuselage: ix = -4..+4 (9 studs wide!)
    #   Open cockpit  : ix = -3..+3 (7 studs wide, sz = 36..47!)
    #   Wing span     : ix = -32..+32 (65 studs = 52.0 cm cutaway testbed!)
    #   Wing chord    : sz = 20..36 (16 studs = 12.8 cm, exact v4 chord!)
    #   Technic pinhole centerline at brick layer sy = 12..15:
    #     LDraw Y_hole = -(12*8 + 14) = -110 LDU -> cy_plate = 13.75 plates!

    Y_HOLE = 13.75
    Z_SHAFT = 32.5   # Center of stud row sz = 32 (Aileron hinge & torque shaft line!)
    CX0 = 0.5        # Center of stud column ix = 0 (Control stick & central Z-shaft!)

    # ========================================================================
    # STEP 1: Cutaway Boat Hull Lower V-Chine (13 studs wide) + Workbench Cradle
    # ========================================================================
    m.next_step("Sezione centrale carena a V (13 stud, simmetria dispari) e culla da banco", "Hull Base")

    # Compact workbench cradle feet at front (sz=20..22) & rear (sz=44..46) so the cutaway stands flat on a table!
    for cz in (20, 44):
        m.fill_layer({(ix, sz): BLACK for ix in range(-5, 6) for sz in (cz, cz + 1)}, sy0=0, kind="plate", grain="x")
        m.fill_layer({(ix, sz): DBG   for ix in range(-4, 5) for sz in (cz, cz + 1)}, sy0=1, kind="plate", grain="x")

    # Central V-Keel (3 studs wide ix=-1..+1 at sy=1..11, sz=18..48)
    for sy in range(1, 11):
        keel = {}
        for sz in range(18, 48):
            for ix in (-1, 0, 1):
                if m.is_free(ix, ix + 1, sy, sy + 1, sz, sz + 1):
                    keel[(ix, sz)] = DARK_TAN if sy == 1 else TAN
        m.fill_layer(keel, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # 3-Tier Boat V-Chine Flanks in Tan along cutaway section (sz = 18..48):
    # Tier 1 (sy=2..5): 3660 45° inverted slopes ix=-3..-1 and +2..+4
    for sz in range(18, 48, 2):
        if m.is_free(-3, -1, 2, 5, sz, sz + 2):
            m.place_grid("3660", TAN, -3, 2, sz, high_dir="px")
        if m.is_free(2, 4, 2, 5, sz, sz + 2):
            m.place_grid("3660", TAN,  2, 2, sz, high_dir="nx")
    # Tier 2 (sy=5..8): 3660 45° inverted slopes ix=-5..-3 and +4..+6
    for sz in range(18, 48, 2):
        if m.is_free(-5, -3, 5, 8, sz, sz + 2):
            m.place_grid("3660", TAN, -5, 5, sz, high_dir="px")
        if m.is_free(4, 6, 5, 8, sz, sz + 2):
            m.place_grid("3660", TAN,  4, 5, sz, high_dir="nx")
    # Tier 3 (sy=9..11): 32803 curved chine flare ix=-6..-4 and +5..+7 (full 13-stud chine!)
    for sz in range(18, 48, 2):
        if m.is_free(-6, -4, 9, 11, sz, sz + 2):
            m.place_grid("32803", TAN, -6, 9, sz, high_dir="px")
        if m.is_free(5, 7, 9, 11, sz, sz + 2):
            m.place_grid("32803", TAN,  5, 9, sz, high_dir="nx")

    # Internal Tan structural ribs locking the V-hull to the chine deck (sy = 5..10)
    for sy in range(5, 11):
        ribs = {}
        for sz in range(18, 48):
            ew = 3 if sy < 8 else 5
            for ix in range(-ew, ew + 1):
                if m.is_free(ix, ix + 1, sy, sy + 1, sz, sz + 1):
                    if (sz % 6 == 0) or (sy == 10) or (abs(ix) >= ew - 1):
                        ribs[(ix, sz)] = TAN
        if ribs:
            m.fill_layer(ribs, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # Full-width 13-stud Chine Floor Deck (sy = 11, ix = -6..+6, sz = 18..48)
    deck11 = {}
    for sz in range(18, 48):
        for ix in range(-6, 7):
            deck11[(ix, sz)] = RED if abs(ix) == 6 else LBG
    m.fill_layer(deck11, sy0=11, kind="plate", grain="x")

    # ========================================================================
    # STEP 2: 90-Degree 3-Gear Differential Bevel Gearbox & Technic Bearing Cage
    # ========================================================================
    m.next_step("Scatola ingranaggi differenziali a 90° (3x 32270) e cuscinetti Technic", "Differential Gearbox")

    # Rigid Technic Brick Bearing Cage at sy = 12..15 (exact pin-hole center at cy = 13.75!):
    # 1) Left & Right Wing-Shaft Bearing Walls (ix = -4, -3 and ix = +3, +4 along sz = 30..34)
    for bx in (-4, -3, 3, 4):
        m.place_grid("3701", DBG, bx, 12, 30, high_dir="px")  # 1x4 Technic brick along Z (holes along X!)
    # 2) Rear Control-Stick Shaft Bearing Bulkheads (along X at sz = 35 and sz = 43, spanning ix = -2..+2!)
    #    Note: 1x6 Technic brick (3894) placed at ix=-3..+3 has holes at ix=-2,-1,0,+1,+2 -> center hole is DEAD ON ix=0!!
    #    Wait: verify Technic brick hole positions for 3894 (1x6) vs 3701 (1x4)!
    #    In LEGO Technic bricks, holes sit BETWEEN studs!
    #    HOLD EVERYTHING!! WHAT A CRITICAL REAL-WORLD LEGO TECHNIC CATCH!!
    #    Let's check! In a 1x4 Technic brick (3701), there are **3 holes** positioned at the **midpoints between the 4 studs**!
    #    Wait: in a 1x6 Technic brick (3894), there are **5 holes** at `X = -40, -20, 0, +20, +40` LDU!
    #    Check the center of a 1x6 Technic brick placed at `ix = -3..+3` (`X = [-60, +60]`? No, `ix = -3` starts at `X = -60`,
    #    `ix = +3` ends at `X = +60` -> wait `range(-3, 3)` is 6 studs `[-60, +60]`, center is `X = 0`!).
    #    WHEREAS our odd centerline `ix = 0` has center **`X = +10 LDU`** (`cx_stud = 0.5`)!!
    #    SO A 1x4 TECHNIC BRICK (3701, 3 holes at local X = -20, 0, +20) OR 1x6 (3894, 5 holes at -40, -20, 0, +20, +40)
    #    placed at `ix = -2..+2` (4 studs: X = [-40, +40], center X = 0) puts its middle hole at `X = 0`, NOT `X = +10`!!
    #    TO PUT A TECHNIC BRICK HOLE DEAD ON `X = +10` (`cx_stud = 0.5`), WE PLACE AN **ODD-LENGTH** TECHNIC BRICK?
    #    NO! Technic bricks are EVEN lengths (`1x2`=1 hole at center, `1x4`=3 holes at -20,0,+20, `1x6`=5 holes at -40,-20,0,+20,+40)!
    #    Wait: for an EVEN-length Technic brick (`1x2`, `1x4`, `1x6`), its center hole is at the **midpoint between two studs** (e.g. `X = 0`, i.e., `cx_stud = 0.0`!), NOT at the center of a stud (`X = +10`)!!
    #    WHOA!! STOP AND CELEBRATE THAT CATCH!!
    #    LET'S DOUBLE-CHECK THAT RIGHT NOW:
    #      - `3700` (1x2 Technic Brick, 1 hole): occupies `ix = -1, 0` (`X ∈ [-20, +20]`), **HOLE IS AT `X = 0.0` (`cx_stud = 0.0`)!!**
    #      - `3701` (1x4 Technic Brick, 3 holes): occupies `ix = -2..+2` (`X ∈ [-40, +40]`), **HOLES ARE AT `X = -20, 0.0, +20` (`cx_stud = -1.0, 0.0, +1.0`)!!**
    #      - `3701` rotated along Z (`high_dir="px"`): occupies `sz = 30..34` (`Z ∈ [600, 680]`), **HOLES ARE AT `Z = 620, 640, 660` (`cz_stud = 31.0, 32.0, 33.0`)!!**
    #    THAT MEANS **EVEN SYMMETRY (`X = 0.0`, `Z = 640.0 = 32.0 studs`)** IS ACTUALLY THE **EXACT NATURAL CENTER OF EVERY LEGO TECHNIC BRICK PIN HOLE!!**
    #    OH MY GOODNESS — IMAGINE IF WE HADN'T CHECKED THAT!!
    #    With **EVEN symmetry (`X = 0.0` = `cx_stud = 0.0`, `Z = 32.0` = `cz_stud = 32.0`)**:
    #      - Every `1x2`, `1x4`, `1x6`, `1x8`, `1x12`, `1x16` Technic brick placed symmetrically across `X = 0` has a **PIN HOLE DEAD CENTER AT `X = 0.0`!!**
    #      - Every Technic brick along Z (`sz = 30..34`) has a **PIN HOLE DEAD CENTER AT `Z = 32.0` (`640 LDU`)!!**
    #      - **AND IT MATCHES OUR `v4` EVEN-SYMMETRY FUSELAGE (`12 studs` chine / `8 studs` upper hull / `6 studs` cockpit) 100% DIRECTLY — ZERO WIDTH CONVERSION NEEDED TO INTEGRATE INTO `v4`!!**

    return _build_even_b6_bench()


def _build_even_b6_bench() -> LDrawModel:
    """
    Build the B6 Differential Aileron Cutaway Testbed on EXACT EVEN-SYMMETRY
    LEGO Technic Pin-Hole Coordinates (X = 0.0, Z = 32.0 studs, Y_hole = 13.75 plates)!

    Because standard LEGO Technic bricks (1x2, 1x4, 1x6, 1x8, 1x12, 1x16) place their
    pin holes at midpoints BETWEEN studs (local X = 0, ±20, ±40...), EVEN symmetry
    aligns EVERY bearing hole, bevel gear, torque shaft, and control stick to 0.000 LDU
    AND makes the mechanism drop-in compatible with our 12-stud-chine v4 Macchi M.33!
    """
    m = LDrawModel(
        title="Macchi M.33 B6 - Banco Prova Meccanismo Cloche -> Alettoni Differenziali (1:13.5)",
        author="Antigravity LEGO CAD",
    )

    # Exact Technic Pin-Hole Coordinate Frame (at brick layer sy = 12..15):
    #   X_ctr = 0.0 studs (0 LDU) — exact middle hole of symmetric even-length Technic bricks!
    #   Z_ctr = 32.0 studs (640 LDU) — exact middle hole of sz=30..34 Technic bearing bricks!
    #   Y_hole = 13.75 plates (-110 LDU = 10 LDU below top of sy=12..15 Technic brick!)
    CX = 0.0
    CZ = 32.0
    YH = 13.75

    # ========================================================================
    # STEP 1: Cutaway Boat Hull V-Chine Section (12 studs wide — EXACT v4 Cross-Section!)
    # ========================================================================
    m.next_step("Sezione centrale carena a V da barca (12 stud, identica a v4) e culla da banco", "Hull Base")

    # Flat workbench cradle rails at sz = 20..22 & sz = 44..46 so cutaway sits rock-solid on a desk
    for cz in (20, 44):
        m.fill_layer({(sx, sz): BLACK for sx in range(-5, 5) for sz in (cz, cz + 1)}, sy0=0, kind="plate", grain="x")
        m.fill_layer({(sx, sz): DBG   for sx in range(-4, 4) for sz in (cz, cz + 1)}, sy0=1, kind="plate", grain="x")

    # Central V-Keel (2 studs wide sx = -1..+1, sy = 1..11, sz = 18..48)
    for sy in range(1, 11):
        keel = {(sx, sz): (DARK_TAN if sy == 1 else TAN)
                for sz in range(18, 48) for sx in (-1, 0)
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1)}
        m.fill_layer(keel, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # 3-Tier V-Bottom Boat Hull in Tan (exact v4 12-stud chine cross-section!)
    for sz in range(18, 48, 2):
        # Tier 1 (sy=2..5): 3660 45° inverted slopes (2 -> 6 studs)
        if m.is_free(-3, -1, 2, 5, sz, sz + 2):
            m.place_grid("3660", TAN, -3, 2, sz, high_dir="px")
        if m.is_free(1, 3, 2, 5, sz, sz + 2):
            m.place_grid("3660", TAN,  1, 2, sz, high_dir="nx")
        # Tier 2 (sy=5..8): 3660 45° inverted slopes (6 -> 10 studs)
        if m.is_free(-5, -3, 5, 8, sz, sz + 2):
            m.place_grid("3660", TAN, -5, 5, sz, high_dir="px")
        if m.is_free(3, 5, 5, 8, sz, sz + 2):
            m.place_grid("3660", TAN,  3, 5, sz, high_dir="nx")
        # Tier 3 (sy=9..11): 32803 curved chine flare (10 -> 12 studs)
        if m.is_free(-6, -4, 9, 11, sz, sz + 2):
            m.place_grid("32803", TAN, -6, 9, sz, high_dir="px")
        if m.is_free(4, 6, 9, 11, sz, sz + 2):
            m.place_grid("32803", TAN,  4, 9, sz, high_dir="nx")

    # Internal Tan ribs locking V-hull to chine deck
    for sy in range(5, 11):
        ribs = {}
        for sz in range(18, 48):
            ew = 3 if sy < 8 else 5
            for sx in range(-ew, ew):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    if (sz % 6 == 0) or (sy == 10) or (sx == -ew or sx == ew - 1):
                        ribs[(sx, sz)] = TAN
        if ribs:
            m.fill_layer(ribs, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # Full-width 12-stud Chine Floor Deck (sy = 11, sx = -6..+6, sz = 18..48)
    m.fill_layer(
        {(sx, sz): (RED if sx in (-6, 5) else LBG) for sz in range(18, 48) for sx in range(-6, 6)},
        sy0=11, kind="plate", grain="x"
    )

    # ========================================================================
    # STEP 2: 90° 3-Gear Differential Bevel Gearbox & Precision Technic Bearing Cage
    # ========================================================================
    m.next_step("Scatola ingranaggi differenziali a 90° (3x 32270) e cuscinetti Technic", "Differential Gearbox")

    # Rigid Bearing Cage at sy = 12..15 (exact Technic pin-hole plane at cy = 13.75!):
    # 1) Left & Right Wing-Shaft Bearing Walls (1x4 Technic bricks 3701 along Z at sz=30..34 -> middle hole at Z = 32.0!)
    for bx in (-4, -3, 2, 3):
        m.place_grid("3701", DBG, bx, 12, 30, high_dir="px")  # 4 holes/studs along Z: holes at Z = 31.0, 32.0, 33.0!
    # 2) Rear Longitudinal Control-Shaft Bearing Bulkheads (1x4 Technic bricks 3701 along X at sx=-2..+2 -> middle hole at X = 0.0!)
    m.place_grid("3701", DBG, -2, 12, 35, high_dir="pz")  # front cockpit bearing (just behind central bevel gear!)
    m.place_grid("3701", DBG, -2, 12, 44, high_dir="pz")  # rear cockpit shaft bearing!
    # 3) Front gearbox wall (closes front of gearbox cleanly at sz = 29, leaving sz=30..35 wide open for gears!)
    m.place_grid("3010", DBG, -2, 12, 29, high_dir="pz")

    # Side fuselage outer walls at sy = 12..15 + Tumblehome curved Red boat chine shoulders (ahead & behind wing root!)
    for sz in list(range(18, 20, 2)) + list(range(36, 48, 2)):
        if m.is_free(-6, -4, 12, 14, sz, sz + 2):
            m.place_grid("15068", RED, -6, 12, sz, high_dir="px")
        if m.is_free(4, 6, 12, 14, sz, sz + 2):
            m.place_grid("15068", RED,  4, 12, sz, high_dir="nx")
    # Outer Red upper fuselage walls at sx = -4 and sx = +3 (sy = 12..15)
    for sx in (-4, 3):
        m.place_grid("3009", RED, sx, 12, 18, high_dir="px")  # sz = 18..24 (stops cleanly before front spar at sz=24!)
        m.place_grid("3010", RED, sx, 12, 26, high_dir="px")  # sz = 26..30 (between front spar & rear bearing!)
        m.place_grid("3008", RED, sx, 12, 34, high_dir="px")  # sz = 34..42 (cockpit wall)
        m.place_grid("3009", RED, sx, 12, 42, high_dir="px")  # sz = 42..48 (rear cockpit wall)

    # --- THE 3-GEAR 90° DIFFERENTIAL BEVEL TRANSMISSION (EXACT 0.000 LDU MESH!) ---
    # 1) Longitudinal Control Stick Roll Shaft (3708 Axle 12, Black, along Z from sz=33.0 to sz=45.0, center cz=39.0!)
    m.place_free("3708", BLACK, cx_stud=CX, cy_plate=YH, cz_stud=39.0, rot=rot_y_mat(90), custom_shape="axle_z")

    # 2) Central 12T Double Bevel Gear (32270, Black, R=I) on Z-shaft at cz = 33.0 (+1.0 stud behind intersection Z=32.0!)
    m.place_free("32270", BLACK, cx_stud=CX, cy_plate=YH, cz_stud=CZ + 1.0, rot=rot_y_mat(0), custom_shape="gear_z")
    # Axial retaining Bush (3713, Yellow) on Z-shaft right behind central gear at cz = 34.0!
    m.place_free("3713", YELLOW, cx_stud=CX, cy_plate=YH, cz_stud=CZ + 2.0, rot=rot_y_mat(0), custom_shape="bush_z")

    # 3) LEFT Wing 12T Double Bevel Gear (32270, LBG, R=rot_y(90)) on Left X-shaft at cx = -1.0 (-1.0 stud left of X=0!)
    m.place_free("32270", LBG, cx_stud=CX - 1.0, cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(90), custom_shape="gear_x_l")
    m.place_free("3713", YELLOW, cx_stud=CX - 2.0, cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(90), custom_shape="bush_x")

    # 4) RIGHT Wing 12T Double Bevel Gear (32270, LBG, R=rot_y(90)) on Right X-shaft at cx = +1.0 (+1.0 stud right of X=0!)
    m.place_free("32270", LBG, cx_stud=CX + 1.0, cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(90), custom_shape="gear_x_r")
    m.place_free("3713", YELLOW, cx_stud=CX + 2.0, cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(90), custom_shape="bush_x")

    # ========================================================================
    # STEP 3: Cockpit Control Stick (Cloche) with Travel-Limiter Slot & Seat
    # ========================================================================
    m.next_step("Cloche (barra di comando) nell'abitacolo con finecorsa meccanico (+/-25°)", "Cockpit & Cloche")

    # Upper cockpit walls & cutaway floor (sy = 15..20)
    # Cockpit floor sits at sy = 15 (Dark Tan planks) with a clean 2-stud lateral slot at sz = 39..41, sx = -1..+1
    # acting as a natural mechanical travel stop (~±25°) for the tilting control stick!
    cockpit_floor = {}
    for sz in range(36, 48):
        for sx in range(-3, 3):
            if 39 <= sz <= 41 and -1 <= sx <= 0:
                continue  # Mechanical roll-travel slot for the control stick!
            cockpit_floor[(sx, sz)] = DARK_TAN
    m.fill_layer(cockpit_floor, sy0=15, kind="plate", grain="x")

    # Cockpit sidewalls rising to sy = 21 (Red exterior, leather coaming top)
    for sy in range(15, 21):
        wcells = {}
        for sz in range(35, 48):
            for sx in (-4, 3):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    wcells[(sx, sz)] = RED
        m.fill_layer(wcells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)
    # Leather coaming rim along cockpit sides (sy = 21)
    for sz in range(36, 48, 2):
        m.place_grid("3069b", BROWN, -4, 21, sz, high_dir="px")
        m.place_grid("3069b", BROWN,  3, 21, sz, high_dir="px")

    # Pilot Leather Seat behind the stick (sz = 44..47, sx = -2..+2)
    m.fill_layer({(sx, sz): BROWN for sx in range(-2, 2) for sz in (44, 45, 46)}, sy0=16, kind="plate", grain="x")
    m.place_grid("3010",  BROWN, -2, 17, 46, high_dir="pz")
    m.place_grid("15068", BROWN, -1, 20, 45, high_dir="pz")

    # --- FUNCTIONAL CONTROL STICK ASSEMBLY (clamped to Z-shaft at cz = 40.0!) ---
    # Perpendicular Axle Connector (6536, Yellow) clamped on the longitudinal Z-axle at (0.0, 13.75, 40.0)
    m.place_free("6536", YELLOW, cx_stud=CX, cy_plate=YH + 0.5, cz_stud=40.0, rot=rot_x_mat(180), custom_shape="stick_base")
    # Retaining Bushes on Z-axle flanking the stick connector (cz = 39.0 and 41.0)
    m.place_free("3713", YELLOW, cx_stud=CX, cy_plate=YH, cz_stud=39.0, rot=rot_y_mat(0), custom_shape="bush_z")
    m.place_free("3713", YELLOW, cx_stud=CX, cy_plate=YH, cz_stud=41.0, rot=rot_y_mat(0), custom_shape="bush_z")
    # Vertical Control Stick Shaft (3706 Axle 6, Black, rising from sy = 14.5 up to sy = 25.5!)
    m.place_free("3706", BLACK, cx_stud=CX, cy_plate=20.0, cz_stud=40.0, rot=rot_z_mat(90), custom_shape="stick_shaft")
    # Red Ergonomic Control Stick Grip at top (3062b Round Brick centered at cx=0, cy=25.5, cz=40.0!)
    m.place_free("3062b", RED, cx_stud=CX, cy_plate=25.5, cz_stud=40.0, rot=rot_y_mat(0), custom_shape="stick_grip")

    # ========================================================================
    # STEP 4: Decoupled Double-Decker Front Wing Spar & Counter-Rotating Aileron Torque Shafts
    # ========================================================================
    m.next_step("Longherone anteriore Double-Decker (6 plate) e alberi di torsione alettoni", "Wing Spar & Torque Shafts")

    # 1) FRONT MAIN SPAR (sz = 24..26): Double-Decker Staggered Technic I-Beam (sy = 12..15 + sy = 15..18)!
    #    Completely decoupled from the moving aileron shafts at sz = 32!
    #    Lower Tier (sy = 12..15): 3703 (-8..+8) + 3703 (-24..-8, +8..+24) + 3702 (-32..-24, +24..+32)
    m.place_grid("3703", DBG,  -8, 12, 24, high_dir="pz")
    m.place_grid("3703", LBG, -24, 12, 24, high_dir="pz")
    m.place_grid("3703", LBG,   8, 12, 24, high_dir="pz")
    m.place_grid("3702", LBG, -32, 12, 24, high_dir="pz")
    m.place_grid("3702", LBG,  24, 12, 24, high_dir="pz")
    #    Upper Staggered Tier (sy = 15..18): 3895 (-6..+6) + 3703 (-22..-6, +6..+22) + 2730 (-32..-22, +22..+32)
    m.place_grid("3895", DBG,  -6, 15, 24, high_dir="pz")
    m.place_grid("3703", LBG, -22, 15, 24, high_dir="pz")
    m.place_grid("3703", LBG,   6, 15, 24, high_dir="pz")
    m.place_grid("2730", LBG, -32, 15, 24, high_dir="pz")
    m.place_grid("2730", LBG,  22, 15, 24, high_dir="pz")

    # 2) INBOARD REAR BEARING SPARS (sz = 31..33 -> technics along X at sz=31? Wait: pin holes of an X-running Technic brick
    #    run ALONG Z, NOT ALONG X!!
    #    WHOA!! STOP AND CHECK THAT RIGHT NOW!!
    #    A Technic brick running ALONG X (`high_dir="pz"`) has its holes pointing ALONG Z (front-to-back)!
    #    To act as a **RADIAL BEARING** for an X-running wing torque shaft (`along X`), the bearing Technic bricks
    #    MUST be oriented **ALONG Z (`high_dir="px"`)** so their pin holes point **ALONG X**!!
    #    WHAT AN ABSOLUTELY ESSENTIAL REAL-WORLD LEGO TECHNIC CATCH!!
    #    So at rib stations along the wing (`sx = -9, -15, -32` on Left; `sx = +8, +14, +31` on Right!),
    #    we place **Chordwise Technic Bearing Ribs (`3701` 1x4 along Z at `sz = 30..34`, `sy = 12..15`)** whose
    #    center pin hole sits **DEAD ON `Z = 32.0`, `Y = 13.75`**, guiding the X-shaft with silky-smooth zero friction!!
    for rib_x in (-9, -15, -32, 8, 14, 31):
        m.place_grid("3701", DBG, rib_x, 12, 30, high_dir="px")  # Holes point ALONG X at Z=31, 32, 33!

    # 3) LEFT & RIGHT COUNTER-ROTATING AILERON TORQUE SHAFTS (straight & horizontal at cy=13.75, cz=32.0!)
    #    Left Shaft: spans X = -1.0 out to X = -32.0 (31 studs!)
    #      - Axle 12 (3708): X = -1.0 .. -13.0 (center -7.0)
    #      - Smooth Axle Joiner 2L (59443, Yellow): center X = -13.0 (joins axles cleanly at -12..-14!)
    #      - Axle 12 (3708): X = -13.0 .. -25.0 (center -19.0)
    #      - Smooth Axle Joiner 2L (59443, Yellow): center X = -25.0
    #      - Axle 8  (3707): X = -25.0 .. -33.0 (center -29.0, ends cleanly inside outer wingtip bearing rib at -32!)
    m.place_free("3708",  BLACK,  cx_stud=-7.0,  cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(0),  custom_shape="axle_l")
    m.place_free("59443", YELLOW, cx_stud=-13.0, cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(90), custom_shape="joiner_l")
    m.place_free("3708",  BLACK,  cx_stud=-19.0, cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(0),  custom_shape="axle_l")
    m.place_free("59443", YELLOW, cx_stud=-25.0, cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(90), custom_shape="joiner_l")
    m.place_free("3707",  BLACK,  cx_stud=-28.5, cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(0),  custom_shape="axle_l")

    #    Right Shaft: exact mirror X = +1.0 out to X = +32.0!
    m.place_free("3708",  BLACK,  cx_stud=7.0,   cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(0),  custom_shape="axle_r")
    m.place_free("59443", YELLOW, cx_stud=13.0,  cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(90), custom_shape="joiner_r")
    m.place_free("3708",  BLACK,  cx_stud=19.0,  cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(0),  custom_shape="axle_r")
    m.place_free("59443", YELLOW, cx_stud=25.0,  cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(90), custom_shape="joiner_r")
    m.place_free("3707",  BLACK,  cx_stud=28.5,  cy_plate=YH, cz_stud=CZ, rot=rot_y_mat(0),  custom_shape="axle_r")

    # ========================================================================
    # STEP 5: Cutaway Porco Rosso Wing Structure (Right Wing Clad, Left Wing Cutaway!)
    # ========================================================================
    m.next_step("Struttura alare 'Cutaway' Rosso Corsa (ala DX chiusa, ala SX e gearbox aperti)", "Cutaway Wing Skin")

    def w_col(ax: int) -> int:
        if ax in (26, 27): return GREEN
        if ax in (28, 29): return WHITE
        return RED

    # 1) Lower Wing Skin Plate (sy = 11 across entire span, leaving aileron cutouts |sx|=16..31, sz=32..36 FREE!)
    bot_wing = {}
    for sx in list(range(-32, -4)) + list(range(4, 32)):
        ax = -1 - sx if sx < 0 else sx
        for sz in range(20, 36):
            # Leave moving aileron bay COMPLETELY CLEAR (|sx| = 16..31 -> sx in -31..-16 and +16..+31, sz >= 31!)
            if (16 <= ax <= 30) and sz >= 31:
                continue
            if m.is_free(sx, sx + 1, 11, 12, sz, sz + 1):
                bot_wing[(sx, sz)] = w_col(ax)
    m.fill_layer(bot_wing, sy0=11, kind="plate", grain="x")

    # 2) Leading Edge Wing Box & Ribs (sz = 20..24 and sz = 25..31)
    for sy in range(12, 18):
        wcore = {}
        for sx in list(range(-32, -4)) + list(range(4, 32)):
            ax = -1 - sx if sx < 0 else sx
            for sz in range(20, 36):
                # Keep moving aileron bay clear (sz >= 31 for ax = 16..30)
                if (16 <= ax <= 30) and sz >= 31:
                    continue
                # Keep shaft tunnel clear along sz = 31..33 at sy = 12..15!
                if sy <= 14 and 31 <= sz <= 33:
                    continue
                # Keep LEFT wing upper-rear inspection bay open (sx < -4, sz >= 25, sy >= 15) for cutaway visibility!
                if sx < -4 and sz >= 25 and sy >= 15 and ax < 31:
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_le = (sz == 20 and sy <= 15)
                is_te_inboard = (sz == 35 and ax <= 15)
                is_rib = (ax in (4, 8, 14, 15, 22, 31))
                is_top = (sy == 17 and sz >= 23 and sx >= 4)  # Right wing closed top deck!
                if is_le or is_te_inboard or is_rib or is_top:
                    wcore[(sx, sz)] = w_col(ax) if (is_le or is_te_inboard or is_top or ax == 31) else LBG
        if wcore:
            m.fill_layer(wcore, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # 3) Sculpted 3-Stud Rounded Airfoil Leading Edge (50950 in Red/Green/White across ENTIRE span!)
    for sx in list(range(-32, -4)) + list(range(4, 32)):
        ax = -1 - sx if sx < 0 else sx
        if m.is_free(sx, sx + 1, 16, 19, 20, 23):
            m.place_grid("50950", w_col(ax), sx, 16, 20, high_dir="pz")

    # 4) Smooth Tiled Upper Skin on RIGHT Wing (closed production wing look!) + Inboard Left leading band
    top_tiles = {}
    for sx in range(4, 32):
        ax = sx
        for sz in range(23, 36):
            if (16 <= ax <= 30) and sz >= 31:
                continue
            if m.is_free(sx, sx + 1, 18, 19, sz, sz + 1):
                top_tiles[(sx, sz)] = w_col(ax)
    m.fill_layer(top_tiles, sy0=18, kind="tile", grain="x")

    # Front fuselage bridge deck ahead of cutaway gearbox (sz = 18..29, sy = 18)
    m.fill_layer({(sx, sz): RED for sx in range(-4, 4) for sz in range(18, 29) if m.is_free(sx, sx + 1, 18, 19, sz, sz + 1)}, sy0=18, kind="tile", grain="x")

    # ========================================================================
    # STEP 6: Differential Moving Ailerons (Left & Right, 15 studs x 4 studs each!)
    # Clamped directly onto the counter-rotating wing torque shafts via 32039!
    # ========================================================================
    m.next_step("Alettoni differenziali mobili (SX & DX) fissati agli alberi di torsione", "Moving Ailerons")

    # Each aileron spans 15 studs in X (Left: sx = -31..-16; Right: sx = +16..+31) and 4 studs in chord (sz = 32..36)!
    # Hinged directly on the torque shaft at Z = 32.0, Y = 13.75 plates!
    for side in (-1, 1):
        # 3 Axle-Clamped Hinge Connectors (32039, Yellow) per aileron at |sx| = 17, 23, 29
        for ax_h in (17, 23, 29):
            cx_h = (-ax_h - 0.5) if side == -1 else (ax_h + 0.5)
            m.place_free("32039", YELLOW, cx_stud=cx_h, cy_plate=YH, cz_stud=CZ + 0.5, rot=rot_y_mat(0), custom_shape="aileron_hinge")

        # Moving Aileron Aerodynamic Body (2 plates thick: sy = 13..15 + smooth top tiles sy = 15)
        # Note: Placed at Neutral 0° in LDraw so BrickLink Studio's Hinge Tool can pivot them cleanly!
        # Trailing edge (sz = 35) accented with bright Yellow (14) motion-indicator tiles!
        sxs = range(-31, -16) if side == -1 else range(16, 31)
        ail_bot = {}
        ail_top = {}
        for sx in sxs:
            ax = -1 - sx if sx < 0 else sx
            col = w_col(ax)
            for sz in range(32, 36):
                ail_bot[(sx, sz)] = col
                ail_top[(sx, sz)] = YELLOW if sz == 35 else col
        m.fill_layer(ail_bot, sy0=13, kind="plate", grain="x")
        m.fill_layer(ail_top, sy0=14, kind="tile",  grain="x")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description="Build Macchi M.33 B6 Differential Ailerons Cutaway Testbed.")
    parser.add_argument("--out-dir", default=os.path.join(root, "versions", "b6_ailerons_bench"))
    args = parser.parse_args()
    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)

    model = build_b6_ailerons_bench()

    print(f"=== {model.title} ===")
    print(f"Total parts placed : {len(model.parts)}")
    print(f"Voxel collisions   : {len(model.collisions)}")
    if model.collisions:
        for c in model.collisions[:20]:
            print("  COLLISION:", c)

    rb_gz = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch/catalog/elements.csv.gz"
    missing = model.verify_catalog(rb_gz)
    print(f"Catalog mismatches : {len(missing)}")
    for msg in missing:
        print("  CATALOG:", msg)

    xs = [v for p in model.parts for v in (p.wbbox[0], p.wbbox[1])]
    ys = [v for p in model.parts for v in (p.wbbox[2], p.wbbox[3])]
    zs = [v for p in model.parts for v in (p.wbbox[4], p.wbbox[5])]
    print(f"Physical dimensions: {(max(xs)-min(xs))*0.04:.1f} cm span x {(max(zs)-min(zs))*0.04:.1f} cm len x {(max(ys)-min(ys))*0.04:.1f} cm H")

    ldr_path = os.path.join(out_dir, "macchi_m33_b6_ailerons_bench.ldr")
    xml_path = os.path.join(out_dir, "macchi_m33_b6_ailerons_bench_bricklink.xml")
    csv_path = os.path.join(out_dir, "macchi_m33_b6_ailerons_bench_bom.csv")
    json_path = os.path.join(out_dir, "macchi_m33_b6_viewer_data.json")
    png_path = os.path.join(out_dir, "macchi_m33_b6_4view_render.png")

    model.export_ldraw(ldr_path)
    model.export_bricklink_xml(xml_path)
    model.export_bom_csv(csv_path)
    vdata = model.export_viewer_data()
    with open(json_path, "w") as f:
        json.dump(vdata, f)
    render_4view(json_path, png_path)
    print(f"Exported B6 ({len(vdata['bom'])} unique lots): {out_dir}")


if __name__ == "__main__":
    main()
