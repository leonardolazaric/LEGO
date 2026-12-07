"""
V-22 Osprey Study 1B (v22_s1b):
Classic LEGO Technic ("Studful") Edition — Twin Tilting Nacelles + Internal AE1107C Engines +
Cross-Wing Interconnect Drivetrain with Classic LEGO Gears, Worm Tilt Drive & Universal Joints
(ZERO studless liftarms, NO wing structure, NO rotor blades/hub/spinner).

Scale: ~1:18 Classic Technic Drivetrain Bench Scale (54 studs = 43.2 cm centerline span, 6-stud wide studful nacelles).
Classic LEGO Components featured (100% verified in Rebrickable elements.csv.gz & official LDraw .dat):
  - Studful Technic Bricks with Holes: 3703 (1x16), 3895 (1x12), 3702 (1x8), 3894 (1x6), 3701 (1x4), 3700 (1x2), 6541 (1x1)
  - Classic Technic Plates with Holes: 3738 (2x8), 3709 (2x4)
  - 2-Stage Classic PRGB Spur Reduction (9:1): 8T (3647) -> 24T (3648b) -> 8T (3647) -> 24T (3648b) at exact 5-plate (40 LDU) pitch
  - Heavy-Duty TAGB 90-deg Bevels (1:1): 20T Double Bevel (32269) perp 20T Double Bevel (32269)
  - Cross-Wing Interconnect Shaft: Classic Universal Joints 3L (61903), Ribbed Joiners (6538b), Bushes (3713)
  - Central Midwing Gearbox (MWGB): 20T (32269) perp 12T (32270) -> 16T (4019) -> 16T (4019) + 40T (3649) Rotor Brake Wheel
  - Self-Locking Synchronized Tilt Drive (24:1): Twin Worm Gears (4716) -> Twin 24T Blue Gears (3648b) + 12T Bevels + Manual Crank
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import (
    BLACK,
    BLUE,
    DBG,
    LBG,
    ORANGE,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    RED,
    WHITE,
    YELLOW,
    finalize_study,
    rot_x_mat,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_banco_classico.ldr",        "Banco studful (3738/3709/3700), MWGB centrale (20T/12T/16T + freno 40T) e conversione a vite senza fine 4716"),
    ("sub_albero_cardanico.ldr",      "Albero passante coassiale con 2 giunti cardanici 61903, giunti 6538b, boccole 3713 e coppie coniche 20T"),
    ("sub_nacella_sx_classica.ldr",   "Nacella Sinistra studful (3703/3701), AE1107C Red, PRGB 2 stadi 8T->24T (9:1), TAGB 20T e ruota tilt 24T Blue"),
    ("sub_nacella_dx_classica.ldr",   "Nacella Destra studful (3703/3701), AE1107C Red, PRGB 2 stadi 8T->24T (9:1), TAGB 20T e ruota tilt 24T Blue"),
    ("sub_carenatura_sx_classica.ldr","Carenatura esterna classica Sinistra in mattoncini/slope White (rimovibile 1 clic)"),
    ("sub_carenatura_dx_classica.ldr","Carenatura esterna classica Destra in mattoncini/slope White (rimovibile 1 clic)"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Interconnect Shaft":
        return "sub_albero_cardanico.ldr"
    if sec == "Nacelle Port":
        return "sub_nacella_sx_classica.ldr"
    if sec == "Nacelle Starboard":
        return "sub_nacella_dx_classica.ldr"
    if sec == "Cowling Port":
        return "sub_carenatura_sx_classica.ldr"
    if sec == "Cowling Starboard":
        return "sub_carenatura_dx_classica.ldr"
    return "sub_banco_classico.ldr"


def build_s1b_classic_drivetrain() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Study 1B - Trasmissione con Componenti Classici LEGO Technic (Studful + Ingranaggi 8T/12T/16T/20T/24T/40T + Vite 4716 + Cardano 61903)",
        author="Antigravity LEGO CAD",
    )

    # Exact classic 5-plate (= 40.0 LDU = 2.0 stud) vertical Technic brick hole datums!
    Y_ENG   = 11.75   # -94.0 LDU  (sy0 = 10..13)
    Y_MID   = 16.75   # -134.0 LDU (sy0 = 15..18) — PRGB intermediate shaft & Worm Tilt Drive
    Y_PIVOT = 21.75   # -174.0 LDU (sy0 = 20..23) — Interconnect shaft & nacelle tilt pivot

    # ========================================================================
    # 1. Classic Studful Bench, MWGB (20T/12T/16T/40T) & Synchronized Worm Tilt Drive
    # ========================================================================
    m.next_step("Banco studful classico, MWGB (20T->12T->16T + freno 40T) e attuazione Tilt a vite senza fine 4716", "Classic Bench & MWGB")

    # Classic base platform spanning sx = -24..+24, sz = -2..+7 using classic Technic plates 3738 & System plates
    m.fill_layer({(sx, sz): LBG for sx in range(-24, 24) for sz in (-2, -1, 0, 1, 2, 3, 4, 5, 6)}, sy0=0, kind="plate", grain="x")
    for sx_tp in (-24, -16, -8, 0, 8, 16):
        m.place_grid("3738", DBG, sx_tp, 1, 0, high_dir="pz")
        m.place_grid("3738", DBG, sx_tp, 1, 5, high_dir="pz")

    # Classic Studful Interconnect Bearing Towers at exact mirror positions
    # Orange conversion spindle towers at sx=-21 (X=[-420,-400]) & +20 (X=[+400,+420]) -> 3-stud (60 LDU) open bay for Worm+24T!
    for sx_p, col_top, col_col in (
        (-21, ORANGE, LBG),   # Port conversion spindle tower (X=[-420,-400])
        (-15, DBG,    LBG),   # Port outer bearing
        (-8,  DBG,    LBG),   # Port inner bearing
        (-3,  DBG,    DBG),   # MWGB left casing wall (X=[-60,-40])
        ( 2,  DBG,    DBG),   # MWGB right casing wall (X=[+40,+60])
        ( 7,  DBG,    LBG),   # Starboard inner bearing
        (14,  DBG,    LBG),   # Starboard outer bearing
        (20,  ORANGE, LBG),   # Starboard conversion spindle tower (X=[+400,+420])
    ):
        for sy_c in range(2, 20, 3):
            m.fill_layer({(sx_p, 0): col_col, (sx_p, 1): col_col}, sy0=sy_c, kind="brick", grain="z")
        m.place_grid("3700", col_top, sx_p, 20, 0, high_dir="px")

    # Central Midwing Gearbox (MWGB) open studful housing (sx = -2..+2, sz = 3)
    # 3701 (1x4) at sx=-2, sz=3 has pinholes at X = -20, 0, +20 -> exact holes for BOTH 16T gears!!
    for sy_m in range(2, 20, 3):
        m.fill_layer({(sx, 3): DBG for sx in (-2, -1, 0, 1)}, sy0=sy_m, kind="brick", grain="x")
    m.place_grid("3701", DBG, -2, 20, 3, high_dir="pz")  # Exact Z-bores at X = -20, 0, +20 at Y_PIVOT = 21.75!

    # MWGB Secondary Accessory & Rotor Brake Stage (12T bevel -> 16T Yellow -> 16T LBG -> 40T Orange Rotor Brake Wheel!)
    m.place_free("32270", YELLOW, cx_stud=1.0,  cy_plate=Y_PIVOT, cz_stud=2.0, rot=R_GEAR_Z, custom_shape="mwgb_12t_z")
    m.place_free("3706",  BLACK,  cx_stud=1.0,  cy_plate=Y_PIVOT, cz_stud=4.5, rot=R_PIN_Z,  custom_shape="mwgb_acc_axle")  # Z=[30,150] (4 LDU clear of Z=26!)
    m.place_free("4019",  YELLOW, cx_stud=1.0,  cy_plate=Y_PIVOT, cz_stud=6.0, rot=R_GEAR_Z, custom_shape="mwgb_16t_drv")
    m.place_free("4019",  LBG,    cx_stud=-1.0, cy_plate=Y_PIVOT, cz_stud=6.0, rot=R_GEAR_Z, custom_shape="mwgb_16t_brk")
    m.place_free("3705",  BLACK,  cx_stud=-1.0, cy_plate=Y_PIVOT, cz_stud=5.5, rot=R_PIN_Z,  custom_shape="mwgb_brk_axle")
    m.place_free("3649",  ORANGE, cx_stud=-1.0, cy_plate=Y_PIVOT, cz_stud=7.2, rot=R_GEAR_Z, custom_shape="mwgb_40t_brake")
    m.place_free("3713",  YELLOW, cx_stud=-1.0, cy_plate=Y_PIVOT, cz_stud=4.5, rot=R_GEAR_Z, custom_shape="mwgb_brk_bush")

    # Synchronized Irreversible Tilt Conversion Drive (Y_TILT = Y_MID = 16.75 = -134 LDU, Z = +120 -> cz = 6.0!)
    for sx_t in (-15, -8, 7, 14):
        for sy_t in range(2, 14, 3):
            m.fill_layer({(sx_t, 5): LBG, (sx_t, 6): LBG}, sy0=sy_t, kind="brick", grain="z")
        m.fill_layer({(sx_t, 5): LBG, (sx_t, 6): LBG}, sy0=14, kind="plate", grain="z")
        m.place_grid("3700", BLUE, sx_t, 15, 5, high_dir="px")

    # Cross-bench tilt sync axles (Z = +120, Y = 16.75) spanning X = [-430, +430] via 4 segments + Blue 6538b joiners
    for cx_ts, ak_ts in ((-16.5, "3708"), (-5.5, "3707"), (5.5, "3707"), (16.5, "3708")):
        m.place_free(ak_ts, BLACK, cx_stud=cx_ts, cy_plate=Y_MID, cz_stud=6.0, rot=R_PIN_X, custom_shape="tilt_sync_axle")
    for cx_tj in (-11.0, 0.0, 11.0):
        m.place_free("6538b", BLUE, cx_stud=cx_tj, cy_plate=Y_MID, cz_stud=6.0, rot=R_GEAR_X, custom_shape="tilt_sync_join")

    # Manual Conversion Handwheel (Blue 24T 3648b at cx=+4.5, cz=9.5) driven at 90 deg from tilt sync shaft!
    m.place_free("32270", YELLOW, cx_stud=3.5, cy_plate=Y_MID, cz_stud=6.0, rot=R_GEAR_X, custom_shape="tilt_crank_12t_x")
    m.place_free("32270", YELLOW, cx_stud=4.5, cy_plate=Y_MID, cz_stud=7.0, rot=R_GEAR_Z, custom_shape="tilt_crank_12t_z")
    m.place_free("3705",  BLACK,  cx_stud=4.5, cy_plate=Y_MID, cz_stud=8.5, rot=R_PIN_Z,  custom_shape="tilt_crank_axle")  # Z=[130,210] (4 LDU clear of Z=126!)
    m.place_free("3648b", BLUE,   cx_stud=4.5, cy_plate=Y_MID, cz_stud=9.5, rot=R_GEAR_Z, custom_shape="tilt_crank_24t")

    # Twin Self-Locking Worm Gear Cradles centered in wide 3-stud bay (X=±450, between Orange tower ±420 and Nacelle ±480!)
    for sx_w in (-23, 22):
        cx_w = sx_w + 0.5  # -22.5 (X=-450) Port, +22.5 (X=+450) Starboard!
        cx_bv = cx_w + 1.0 if sx_w < 0 else cx_w - 1.0  # -21.5 / +21.5 (X=±430)
        # Front & Rear 6541 DBG bearings at sz=-2 (Z=[-40,-20]) and sz=+3 (Z=[60,80]) -> 7.6 LDU clear of 24T tilt gear Z=[-12.4,+52.4]!
        for sz_wb in (-2, 3):
            for sy_wb in range(2, 14, 3):
                m.fill_layer({(sx_w, sz_wb): DBG}, sy0=sy_wb, kind="brick", grain="x")
            m.fill_layer({(sx_w, sz_wb): DBG}, sy0=14, kind="plate", grain="x")
            m.place_grid("6541", DBG, sx_w, 15, sz_wb, high_dir="pz")
        # Blue Worm Gear 4716 (Z=[0, 40], exact 40.0 LDU below Blue 24T tilt gear at Y_PIVOT=21.75!)
        m.place_free("4716",  BLUE,   cx_stud=cx_w,  cy_plate=Y_MID, cz_stud=1.0, rot=R_GEAR_Z, custom_shape="tilt_worm_gear")
        m.place_free("3707",  BLACK,  cx_stud=cx_w,  cy_plate=Y_MID, cz_stud=1.5, rot=R_PIN_Z,  custom_shape="tilt_worm_axle")  # Z=[-50,+110] (4 LDU clear of Z=114!)
        # 90-deg bevel coupling worm shaft (Z=+100, cz=5.0 -> 10 LDU clear behind sz=3!) to cross-bench sync shaft (Z=+120, cz=6.0)
        m.place_free("32270", YELLOW, cx_stud=cx_w,  cy_plate=Y_MID, cz_stud=5.0, rot=R_GEAR_Z, custom_shape="tilt_worm_12t_z")
        m.place_free("32270", YELLOW, cx_stud=cx_bv, cy_plate=Y_MID, cz_stud=6.0, rot=R_GEAR_X, custom_shape="tilt_sync_12t_x")

    # ========================================================================
    # 2. Cross-Wing Interconnect Driveshaft with Classic Universal Joints 61903
    # ========================================================================
    m.next_step("Albero di interconnessione con 2 giunti cardanici 61903, giunti 6538b e coppie coniche 20T", "Interconnect Shaft")

    # Center axle 3708 (X=[-120,+120]) carrying MWGB 20T bevel (32269 LBG at cx=-0.5 -> meshes 12T at cx=+1.0, cz=2.0!)
    m.place_free("3708",  BLACK,  cx_stud=0.0,   cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_PIN_X,  custom_shape="interconnect_axle")
    m.place_free("32269", LBG,    cx_stud=-0.5,  cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="mwgb_20t_x")
    m.place_free("3713",  YELLOW, cx_stud=-3.5,  cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="bush")
    m.place_free("3713",  YELLOW, cx_stud=3.5,   cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="bush")

    for sign in (-1, 1):
        # Classic Ribbed Axle Joiner 6538b (Yellow) at cx = ±5.5 (X=±[90,130])
        m.place_free("6538b", YELLOW, cx_stud=sign * 5.5,  cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="ribbed_joiner")
        # Inner span axle 3705 (4L = ±40) at cx = ±8.2 (X=±[124,204])
        m.place_free("3705",  BLACK,  cx_stud=sign * 8.2,  cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_PIN_X,  custom_shape="interconnect_axle")
        # Classic 3L Universal Joint 61903 (LBG, ±30 LDU) at cx = ±11.5 (X=±[200,260])!
        m.place_free("61903", LBG,    cx_stud=sign * 11.5, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="ujoint_3l")
        # Mid-outer axle 3706 (6L = ±60) at cx = ±15.2 (X=±[244,364])
        m.place_free("3706",  BLACK,  cx_stud=sign * 15.2, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_PIN_X,  custom_shape="interconnect_axle")
        m.place_free("6538b", YELLOW, cx_stud=sign * 18.2, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="ribbed_joiner")
        # Outer conversion-spindle axle 3707 (8L = ±80) at cx = ±22.4 (X=±[368,528], threading Orange spindle ±[400,420], Blue 24T ±450, Nacelle inner wall ±[480,500] & TAGB 20T ±510!)
        m.place_free("3707",  BLACK,  cx_stud=sign * 22.4, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_PIN_X,  custom_shape="interconnect_axle")
        # Heavy-Duty TAGB Input 20T Double Bevel (32269 LBG) inside nacelle inner wall at cx = ±25.5 (X=±510, spans ±[500,520]!)
        m.place_free("32269", LBG,    cx_stud=sign * 25.5, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape=f"tagb_in_20t_{'L' if sign < 0 else 'R'}")

    # ========================================================================
    # 3 & 4. Left & Right 100% Studful Classic Technic Nacelles (ZERO Liftarms!)
    # ========================================================================
    R_DRUM_Z = rot_x_mat(90.0)

    def build_classic_nacelle(side: int):
        is_port = (side == -1)
        sec_str  = "Nacelle Port" if is_port else "Nacelle Starboard"
        sec_cowl = "Cowling Port" if is_port else "Cowling Starboard"

        # Mirror-symmetric 6-stud classic nacelle with 4-stud (80 LDU) open interior cavity!
        # Port:      sx_out=-30, interior=[-29..-26], sx_in=-25 (X=[-500,-480]), cx_mid=-27.0 (X=-540 LDU)
        # Starboard: sx_in=+24 (X=[+480,+500]), interior=[+25..+28], sx_out=+29, cx_mid=+27.0 (X=+540 LDU)
        sx_out  = -30 if is_port else 29
        sx_in   = -25 if is_port else 24
        sx_cav0 = -29 if is_port else 25   # 4-stud cavity spans sx_cav0 .. sx_cav0+3!
        cx_mid  = -27.0 if is_port else 27.0
        cx_tilt = -22.5 if is_port else 22.5  # Blue 24T Tilt Gear centered cleanly in 3-stud bay (X=±450)!

        m.next_step(
            f"Nacella {'Sinistra' if is_port else 'Destra'} Studful: PRGB 2 stadi (8T->24T x2 = 9:1), TAGB 20T & AE1107C",
            sec_str,
        )

        # A) Classic Studful Side Walls (3703 1x16 + 3701 1x4 Technic Bricks at sy0=10, 15, 20 with 2-plate spacers!)
        for sy_rail in (10, 15, 20):
            m.place_grid("3703", LBG, sx_out, sy_rail, -10, high_dir="px")
            m.place_grid("3701", LBG, sx_out, sy_rail,   6, high_dir="px")
            if sy_rail == 20:
                m.place_grid("2730", LBG,    sx_in, sy_rail, -10, high_dir="px")
                m.place_grid("3700", ORANGE, sx_in, sy_rail,   0, high_dir="px")  # Orange pivot bearing at sz=0..2 (Z=+20)!
                m.place_grid("3702", LBG,    sx_in, sy_rail,   2, high_dir="px")
            else:
                m.place_grid("3703", LBG, sx_in, sy_rail, -10, high_dir="px")
                m.place_grid("3701", LBG, sx_in, sy_rail,   6, high_dir="px")

        # Classic 2-plate vertical spacers (sy=13,14 and sy=18,19 -> EXACT 5-plate = 40 LDU gear pitch!)
        for sx_w in (sx_out, sx_in):
            for sy_sp in (13, 14, 18, 19):
                m.fill_layer({(sx_w, sz): DBG if sy_sp in (13, 18) else LBG for sz in range(-10, 10)}, sy0=sy_sp, kind="plate", grain="z")

        # Bottom Nacelle Cradle Ties at sy=8 (Y=[-72,-64], cleanly 2 LDU below every 3941 engine drum at Y=-74!)
        for sx_w in (sx_out, sx_in):
            m.fill_layer({(sx_w, sz): LBG for sz in (-10, -5, 3, 7, 9)}, sy0=9, kind="plate", grain="z")
        m.fill_layer({(sx, sz): DBG for sx in range(min(sx_out, sx_in), max(sx_out, sx_in) + 1) for sz in (-10, -5, 3, 7, 9)}, sy0=8, kind="plate", grain="x")
        # Classic Technic Plate 3709 (2x4) top structural bridge at aft end (sz=7..9, sy=23) & nose collar (sz=-10, sy=23)
        m.place_grid("3709", DBG, sx_cav0, 23, 7, high_dir="pz")
        m.fill_layer({(sx, -10): DBG for sx in range(sx_cav0, sx_cav0 + 4)}, sy0=23, kind="plate", grain="x")

        # Blue 24T Tilt Conversion Gear (3648b) mounted coaxially at X=±450, Y=21.75, Z=+20 (coupled to nacelle by sleeve!)
        # Meshes directly with Blue Worm Gear (4716) 40.0 LDU below (24:1 irreversible self-locking tilt)!
        m.place_free("3648b", BLUE, cx_stud=cx_tilt, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="tilt_wheel_24t")

        # B) Classic Studful Bearing Bulkheads (3701 1x4 Technic Brick across 4-stud interior -> exact center hole at cx_mid!)
        for sz_b in (-10, -5, 3):
            m.place_grid("3701", DBG, sx_cav0, 20, sz_b, high_dir="pz")
        for sz_b in (-10, -5):
            m.place_grid("3701", DBG, sx_cav0, 15, sz_b, high_dir="pz")
        for sz_b in (-8, -5, 7):
            m.place_grid("3701", DBG, sx_cav0, 10, sz_b, high_dir="pz")

        # C) Upper Pylon Shaft + TAGB 20T Bevel + Stage-2 PRGB 24T Output Gear + Bare Rotor Output Stub (NO rotor/spinner!)
        m.place_free("3708",  BLACK,  cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=-5.8,  rot=R_PIN_Z,  custom_shape="pylon_axle")       # Z=[-236,+4]
        m.place_free("3713",  YELLOW, cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=-11.0, rot=R_GEAR_Z, custom_shape="prgb_stub_bush")
        m.place_free("3705",  BLACK,  cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=2.5,   rot=R_PIN_Z,  custom_shape="pylon_axle_rear")  # Z=[+10,+90] (6 LDU clear of +4!)
        m.place_free("32269", LBG,    cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=-0.5,  rot=R_GEAR_Z, custom_shape="tagb_pyl_20t")     # exact 42.43 LDU mesh with TAGB input at ±510!
        m.place_free("3648b", YELLOW, cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=-8.5,  rot=R_GEAR_Z, custom_shape="prgb_hi_24t")

        # D) Intermediate PRGB Reduction Shaft (Y_MID = 16.75 -> exact 40.0 LDU below Y_PIVOT & 40.0 LDU above Y_ENG!)
        m.place_free("3706",  BLACK,  cx_stud=cx_mid, cy_plate=Y_MID, cz_stud=-7.5, rot=R_PIN_Z,  custom_shape="prgb_mid_axle")
        m.place_free("3647",  YELLOW, cx_stud=cx_mid, cy_plate=Y_MID, cz_stud=-8.5, rot=R_GEAR_Z, custom_shape="prgb_mid_8t")   # 8T -> Upper 24T (3:1)
        m.place_free("3648b", YELLOW, cx_stud=cx_mid, cy_plate=Y_MID, cz_stud=-6.5, rot=R_GEAR_Z, custom_shape="prgb_mid_24t")  # 24T <- Engine 8T (3:1 -> 9:1 total!)

        # E) Lower AE1107C Turboshaft Engine (Classic Red/Orange/DBG Bricks & 3941 Drums) + Stage-1 8T Pinion
        m.place_free("3647",  RED,    cx_stud=cx_mid, cy_plate=Y_ENG, cz_stud=-6.5, rot=R_GEAR_Z, custom_shape="eng_out_8t")
        m.place_free("3708",  BLACK,  cx_stud=cx_mid, cy_plate=Y_ENG, cz_stud=-1.6, rot=R_PIN_Z,  custom_shape="eng_main_axle")  # Z=[-152,+88]
        m.place_free("4519",  BLACK,  cx_stud=cx_mid, cy_plate=Y_ENG, cz_stud=6.2,  rot=R_PIN_Z,  custom_shape="eng_main_axle")  # Z=[+94,+154] (6 LDU clear of +88 & +160!)
        m.place_free("6538b", RED,    cx_stud=cx_mid, cy_plate=Y_ENG, cz_stud=4.5,  rot=R_GEAR_Z, custom_shape="eng_joiner")     # Z=[+70,+110]
        for cz_d, col_d in ((-3.2, DBG), (-1.9, RED), (-0.6, ORANGE), (0.7, RED), (2.0, RED)):
            # Spans Z=[-76,+52]: 4 LDU clear of sz=-5 firewall [-100,-80] & 18 LDU clear of 6538b [+70,+110]!
            m.place_free("3941", col_d, cx_stud=cx_mid, cy_plate=Y_ENG, cz_stud=cz_d, rot=R_DRUM_Z, custom_shape="ae1107c_core")
        # Rear IR Exhaust Suppressor Duct (Classic Bricks/Plates, sz=8..10 -> Z=[160,200])
        m.fill_layer({(sx, sz): DBG   for sx in range(sx_cav0 + 1, sx_cav0 + 3) for sz in (8, 9)}, sy0=10, kind="brick", grain="z")
        m.fill_layer({(sx, sz): BLACK for sx in range(sx_cav0 + 1, sx_cav0 + 3) for sz in (8, 9)}, sy0=13, kind="plate", grain="z")

        # F) Classic Removable White Cutaway Nacelle Cowling (`sub_carenatura_*_classica.ldr`)
        m.next_step(f"Carenatura classica {'Sinistra' if is_port else 'Destra'} rimovibile con 1 clic", sec_cowl)
        sx_ext = (sx_out - 1) if is_port else (sx_out + 1)
        for sy_cw in range(10, 25, 3):
            m.fill_layer({(sx_ext, sz): WHITE for sz in range(-9, 9)}, sy0=sy_cw, kind="brick", grain="z")
        m.fill_layer({(sx_ext, sz): WHITE for sz in range(-9, 9)}, sy0=25, kind="plate", grain="z")
        m.fill_layer({(sx, sz): WHITE for sx in (sx_ext, sx_out) for sz in range(-9, 9)}, sy0=26, kind="plate", grain="z")
        h_in = "px" if is_port else "nx"
        sx_s = sx_ext if is_port else (sx_ext - 1)
        for sz_c in range(-8, 8, 2):
            m.place_grid("15068", WHITE, sx_s, 27, sz_c, high_dir=h_in)

    build_classic_nacelle(-1)  # Port (SX)
    build_classic_nacelle(+1)  # Starboard (DX)
    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Study 1B: Classic LEGO Technic Drivetrain.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "s1b_classic_drivetrain"))
    args = parser.parse_args()

    model = build_s1b_classic_drivetrain()
    meta = {
        "id": "s1b",
        "title": "Studio 1B: Trasmissione V-22 con Componenti Classici LEGO Technic (Studful)",
        "subtitle": "Scala ~1:18 · ZERO liftarm · PRGB 9:1 (8T→24T×2) · TAGB 20T · Cardano 61903 · Tilt Vite Senza Fine 4716→24T · Freno 40T",
        "scale": "~1:18",
        "exclusions": [
            "100% mattoncini forati & ingranaggi classici LEGO (ZERO liftarm studless)",
            "Nessuna ala · Nessun rotore/mozzo/spinner",
        ],
        "pivotY": 174.0,
        "pivotZ": 20.0,
        "midY": 134.0,
        "engY": 94.0,
        "nacX": 540.0,
    }
    finalize_study(
        study_id="v22_s1b",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_s1b_classic_drivetrain",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_carenatura_sx_classica.ldr", "sub_carenatura_dx_classica.ldr"},
        meta=meta,
    )


if __name__ == "__main__":
    main()
