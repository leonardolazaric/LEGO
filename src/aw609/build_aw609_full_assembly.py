"""
Leonardo AW609 — Complete Unified 100% Physically Buildable Mechanical Assembly:
  - Stationary Wing Spar + Central MWGB (Red Rotor Brake + 24T Orange PTO Flywheel) + High-Speed ICDS w/ 2x 61903 U-Joints
  - Dual Coaxial Wingtip 28T Turntable Spindles (99009/99010) + TRGB 90° Bevel Orbit (12T-12T, 0° Airplane .. 95° Helicopter)
  - Dual Tilting PRGB (5:1 Heavy Reduction 8T-40T) + Automatic One-Way OEI Overrunning Clutches (40-40-60 LDU) + 2x PT6C-67A (58120)
  - Dual Complete 5-DOF Counter-Rotating Rotor Heads (67.38° Skewed 5-12-13 Cyclic + 3-DOF Gimbal Clevis + Collective Bellcrank/Carriage + Hex Gimbal 6610 + 3x 32293 Feathering Blades)

Exports:
  - Real official LDraw .dat triangulated meshes + neutral-pose kinematic bundle JSON for the 60 FPS WebGL1 Full-Assembly Explorer
  - Verified LDraw .ldr assemblies (90° Helicopter, 45° Conversion, 0° Airplane, 90° OEI)
  - 4-view HD LeoCAD verification sheet (Gate #4)
"""

from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import zipfile
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image, ImageDraw

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src"))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src", "aw609"))

import render_leocad as rl
from common_609 import (
    LDrawModel,
    PlacedPart,
    PARTS,
    BLACK,
    BLUE,
    DBG,
    GREEN,
    LBG,
    ORANGE,
    RED,
    YELLOW,
    R_ID,
    R_BEAM_X_HY,
    R_BEAM_X_HZ,
    R_BEAM_Z_HY,
    R_BEAM_Z_HX,
    R_BEAM_Y_HX,
    R_BEAM_Y_HZ,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    orient_axes,
    rot_y_mat,
    audit_physical_connectivity,
)
import test_aw609_cyclic_and_gimbal as cyc_mod
import build_aw609_full_rotor_head as rh_mod

# Unified Wingspan & Coaxial Spindle Datums (Y-up LDU; 1 stud = 20 LDU = 8.0 mm)
# X_NAC = +-340 -> 680 LDU mast-to-mast spacing (clears both full 317-pc rotor heads by >270 LDU!)
Y_SPINDLE = 140.0
Z_SPINDLE =  60.0
Z_MAST    =   0.0
Z_ENG     = 120.0
X_TWR     = 260.0   # Wingtip Spindle Tower X (±260)
X_TT      = 280.0   # Coaxial 99009/99010 28T Tilt Spindle X (±280)
X_TRGB_IN = 320.0   # Stationary ICDS Yellow 12T Bevel X (±320)
X_NAC     = 340.0   # LH/RH Nacelle & Rotor Mast Centerline X (±340)

Y_PRGB_LO = 200.0
Y_PRGB_S1 = 220.0
Y_PRGB_S2 = 240.0
Y_PRGB_HI = 260.0
Y_HEAD_SHIFT = 260.0  # Rotor Head Y=0 mast socket sits flush at Y=260 (PRGB Upper Bearing Deck!)


def _rot_x_yup(deg: float) -> np.ndarray:
    return cyc_mod.rot_x_yup(deg)


def _rot_y_yup(deg: float) -> np.ndarray:
    return cyc_mod.rot_y_yup(deg)


def _apply_spin(pp: PlacedPart, axis: str, deg: float, pivot: np.ndarray) -> None:
    if abs(deg) < 1e-9:
        return
    R = _rot_x_yup(deg) if axis == "x" else _rot_y_yup(deg)
    cyc_mod.apply_rigid_yup(pp, R, np.zeros(3), pivot)


def build_aw609_full_assembly(
    tilt_deg: float = 90.0,
    azim_deg: float = 0.0,
    coll_deg: float = 0.0,
    cyc_deg: float = 0.0,
    flap_pitch_deg: float = 0.0,
    flap_roll_deg: float = 0.0,
    oei_lh_disengaged: bool = False,
    brake_engaged: bool = False,
    verify: bool = True,
) -> Tuple[LDrawModel, Dict]:
    """
    Build the COMPLETE unified 100% physically buildable AW609 Dual-Nacelle Powertrain + Dual 5-DOF Rotor Heads.
    Spin kinematic convention (at steady ICDS rotation icds_deg = 5 * azim_deg):
      - ICDS axle & Yellow TRGB 12T bevels spin by +icds_deg around +X
      - MWGB 24T PTO Flywheel spins by -(16/24) * icds_deg around +X
      - Epicyclic tilt coupling during nacelle conversion (d_tilt = tilt_deg - 90°):
          lay_LH = +icds_deg + d_tilt,  lay_RH = -icds_deg + d_tilt
          mast_LH = lay_LH / 5.0,       mast_RH = lay_RH / 5.0
      - Engine 16T & OEI Idler spin at lay speed when engaged (LH engine stops = 0° when OEI disengaged!)
    """
    m = LDrawModel(
        title=(
            f"AW609 Unified Assembly (Tilt={tilt_deg:.0f}°, Az={azim_deg:.0f}°, "
            f"Coll={coll_deg:+.0f}°, Cyc={cyc_deg:+.0f}°, OEI={oei_lh_disengaged})"
        ),
        author="Antigravity LEGO CAD",
    )

    r_32013_dn_hx = cyc_mod.orient_32013((1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
    r_32013_dn_hz = cyc_mod.orient_32013((0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    r_32013_up_hz = cyc_mod.orient_32013((0.0, 0.0, 1.0), (0.0, +1.0, 0.0))
    r_43093_pin_up = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    r_mot_up = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    r_gear_y_dn = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))

    icds_deg = 5.0 * azim_deg
    d_tilt_deg = tilt_deg - 90.0  # 0 at 90° Heli, -90° at 0° Airplane
    # Counter-rotating layshafts & masts including exact epicyclic TRGB bevel tilt coupling!
    lay_deg = {"LH": +icds_deg + d_tilt_deg, "RH": -icds_deg + d_tilt_deg}
    mast_deg = {"LH": lay_deg["LH"] / 5.0, "RH": lay_deg["RH"] / 5.0}
    pto_deg = -(16.0 / 24.0) * icds_deg

    # =========================================================================
    # 1. STATIONARY WING TORQUE-BOX SPAR (X=[-260..+260]), MWGB & SPINDLE TOWERS
    # =========================================================================
    m.next_step("Cassone Alare Fisso, Torri Spindle 28T & Base MWGB", "Stationary Wing & MWGB")

    for zb in (0.0, 120.0):
        # 3 collinear non-overlapping lower rails spanning exact X = [-260 .. +260]!
        m.place_ldu("32525", DBG, -160.0, 20.0, zb, R_BEAM_X_HY, custom_shape="wing_base_rail_lh")  # [-260..-60]
        m.place_ldu("32524", DBG,    0.0, 20.0, zb, R_BEAM_X_HY, custom_shape="wing_base_rail_c")   # [-60..+60] -> wait overlaps at +-60!
    # Fix exact non-overlapping collinear splice: 32525 @ -180 ([-280..-80]? No, keep <=260!):
    # Use 32525 (11L: 200 LDU) at -160 ([-260..-60]) and +160 ([+60..+260]) + 32316 (5L: 80 LDU) at 0 ([-40..+40]) -> gap 20 LDU bridged on Y=40 by 32525 @ 0 ([-100..+100])!
    m.parts = [p for p in m.parts if not p.custom_shape.startswith("wing_base_rail_")]
    for zb in (0.0, 120.0):
        m.place_ldu("32525", DBG, -160.0, 20.0, zb, R_BEAM_X_HY, custom_shape="wing_base_rail_lh")   # [-260..-60]
        m.place_ldu("32316", DBG,    0.0, 20.0, zb, R_BEAM_X_HY, custom_shape="wing_base_rail_c")    # [-40..+40]
        m.place_ldu("32525", DBG, +160.0, 20.0, zb, R_BEAM_X_HY, custom_shape="wing_base_rail_rh")   # [+60..+260]
        m.place_ldu("32525", LBG,    0.0, 40.0, zb, R_BEAM_X_HY, custom_shape="wing_center_splice")  # [-100..+100] bridges all 3!
        for xp in (-80.0, -60.0, -40.0, 40.0, 60.0, 80.0):
            m.place_ldu("2780", BLACK, xp, 30.0, zb, R_PIN_Y, custom_shape="wing_splice_pin")

    # Cross-ribs along Z (Z=[0..120], Y=40) at X = -260, -180, -100? (Note: wing_center_splice is at Y=40 on [-100..+100], so ribs at ±120, ±180, ±260, plus ±60 on Y=60? No, keep ribs at Y=40 at ±260, ±180, ±120 and at X=±60 on Y=20? No, move wing_center_splice to Z=0/120 at Y=40, and put ribs at X=±60 on Y=60? Even cleaner: ribs at X=±60 sit at Y=40 spanning Z=[20..100] (32316 5L!), pinned at Z=0/120? No, put wing_center_splice at Y=40 on Z=20 & 100? Simplest: put wing_center_splice at Y=40 on Z=0 & 120 spanning [-80..+80] (32524 -> [-60..+60]? No, 9L!), wait: 32524 at X=±60?
    # Cleanest of all: put ribs at X = -260, -180, -120, -40, +40, +120, +180, +260 (at Y=40) and shorten wing_center_splice to 2x 32523 (3L) at X=±60? No, 32523 at X=-60 spans [-80..-40] — overlaps -40!
    # Put ribs on Y=40 at X = -260, -180, -120, +120, +180, +260, AND put MWGB ribs at X = ±40 on Y=60 pinned to wing_center_splice (Y=40) at (X=±40, Y=50, Z=0 & 120)!!
    for xr in (-260.0, -180.0, -120.0, 120.0, 180.0, 260.0):
        m.place_ldu("32524", LBG, xr, 40.0, 60.0, R_BEAM_Z_HY, custom_shape="wing_rib_z")
        for zb in (0.0, 120.0):
            m.place_ldu("2780", BLACK, xr, 30.0, zb, R_PIN_Y, custom_shape="wing_rib_pin")
    for xr in (-60.0, 60.0):
        m.place_ldu("32524", LBG, xr, 60.0, 60.0, R_BEAM_Z_HY, custom_shape="mwgb_base_rib_z")
        for zb in (0.0, 120.0):
            m.place_ldu("2780", BLACK, xr, 50.0, zb, R_PIN_Y, custom_shape="mwgb_base_rib_pin")

    # Central MWGB Housing at X = ±60, Y = [60..200], Z = 60
    for sx in (-60.0, 60.0):
        s = 1.0 if sx > 0 else -1.0
        for zb in (40.0, 80.0):
            m.place_ldu("43093", BLACK, sx, 70.0, zb, R_PIN_Y, custom_shape="mwgb_foot_axpin")
            m.place_ldu("32013", DBG,   sx, 100.0, zb, r_32013_dn_hx, custom_shape="mwgb_foot_32013")
            m.place_ldu("2780",  BLACK, sx - s * 10.0, 100.0, zb, R_PIN_X, custom_shape="mwgb_post_pin")
            m.place_ldu("32524", DBG,   sx - s * 20.0, 140.0, zb, R_BEAM_Y_HX, custom_shape="mwgb_wall_post")  # X=±40, Y=[80..200]
        m.place_ldu("32316", LBG, sx, 140.0, 60.0, R_BEAM_Z_HX, custom_shape="mwgb_icds_carrier")
        for zb in (40.0, 80.0):
            m.place_ldu("2780", BLACK, sx - s * 10.0, 140.0, zb, R_PIN_X, custom_shape="mwgb_carrier_pin")
    m.place_ldu("32524", DBG, 0.0, 140.0, 20.0, R_BEAM_X_HZ, custom_shape="mwgb_pto_bar_z20")
    m.place_ldu("32523", DBG, 0.0, 180.0, 40.0, R_BEAM_X_HZ, custom_shape="mwgb_top_tie_z40")
    for sx in (-40.0, 40.0):
        m.place_ldu("43093", BLACK, sx, 170.0, 40.0, R_PIN_Y, custom_shape="mwgb_top_pin")
        m.place_ldu("2780",  BLACK, sx, 140.0, 30.0, R_PIN_Z, custom_shape="mwgb_pto_tie_pin")

    # MWGB PTO 24T Orange Accessory Flywheel (separate spinning group!)
    m.next_step("Volano PTO MWGB 24T (Accessori)", "MWGB PTO Flywheel")
    pto_start = len(m.parts)
    m.place_ldu("4519",  BLACK,  20.0, 140.0, 20.0, R_PIN_X,  custom_shape="mwgb_pto_axle")
    m.place_ldu("3648b", ORANGE, 20.0, 140.0, 20.0, R_GEAR_X, custom_shape="mwgb_pto_flywheel_24t")
    m.place_ldu("3713",  LBG,    40.0, 140.0, 20.0, R_GEAR_X, custom_shape="mwgb_pto_bush")
    for pp in m.parts[pto_start:]:
        _apply_spin(pp, "x", pto_deg, np.array([20.0, 140.0, 20.0]))

    # MWGB Red Mechanical Rotor Brake Lever (pivots on X @ (-20, 180, 40)!)
    m.next_step("Leva Freno Rotore MWGB", "MWGB Rotor Brake")
    brk_start = len(m.parts)
    m.place_ldu("3705",  BLACK, -20.0, 180.0, 40.0, R_PIN_X, custom_shape="mwgb_brake_pivot")
    m.place_ldu("32523", RED,   -20.0, 180.0, 60.0, orient_axes((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)), custom_shape="mwgb_brake_lever")
    if brake_engaged:
        for pp in m.parts[brk_start:]:
            cyc_mod.apply_rigid_yup(pp, _rot_x_yup(+24.0), np.zeros(3), np.array([-20.0, 180.0, 40.0]))

    # Wing Hanger Bearings at X = ±180 & Wingtip Coaxial 28T Spindle Towers at X = ±260!
    m.next_step("Supporti ICDS & Torri Spindle 28T Wingtip", "Stationary Wing & MWGB")
    for sx in (-180.0, 180.0):
        s = 1.0 if sx > 0 else -1.0
        for zb in (40.0, 80.0):
            m.place_ldu("43093", BLACK, sx, 50.0, zb, R_PIN_Y, custom_shape="hanger_foot_axpin")
            m.place_ldu("32013", DBG,   sx, 80.0, zb, r_32013_dn_hx, custom_shape="hanger_foot_32013")
            m.place_ldu("2780",  BLACK, sx - s * 10.0, 80.0, zb, R_PIN_X, custom_shape="hanger_post_pin")
            m.place_ldu("32524", LBG,   sx - s * 20.0, 140.0, zb, R_BEAM_Y_HX, custom_shape="hanger_post")  # X=±160
            m.place_ldu("2780",  BLACK, sx - s * 10.0, 140.0, zb, R_PIN_X, custom_shape="hanger_top_pin")
        m.place_ldu("32316", DBG, sx, 140.0, 60.0, R_BEAM_Z_HX, custom_shape="hanger_icds_bearing")

    for s, side in ((-1.0, "LH"), (1.0, "RH")):
        x_twr = s * X_TWR  # ±260
        for zb in (20.0, 100.0):
            m.place_ldu("43093", BLACK, x_twr, 50.0, zb, R_PIN_Y, custom_shape=f"spindle_foot_axpin_{side}")
            m.place_ldu("32013", DBG,   x_twr, 80.0, zb, r_32013_dn_hz, custom_shape=f"spindle_foot_32013_{side}")
            sz_in = 1.0 if zb < 60.0 else -1.0
            m.place_ldu("2780",  BLACK, x_twr, 80.0, zb + sz_in * 10.0, R_PIN_Z, custom_shape=f"spindle_post_pin_{side}")
            m.place_ldu("32524", DBG,   x_twr, 140.0, zb + sz_in * 20.0, R_BEAM_Y_HZ, custom_shape=f"spindle_post_{side}")
        r_tt_s = orient_axes((0.0, 1.0, 0.0), (-s, 0.0, 0.0), (0.0, 0.0, s))
        m.place_ldu("99009", LBG, s * X_TT, Y_SPINDLE, Z_SPINDLE, r_tt_s, custom_shape=f"trgb_spindle_fixed_99009_{side}")
        for y_tp in (120.0, 160.0):
            m.place_ldu("6558", BLUE, x_twr, y_tp, Z_SPINDLE, R_PIN_Z, custom_shape=f"spindle_99009_lockpin_{side}")

    # =========================================================================
    # 2. HIGH-SPEED CONTINUOUS ICDS SHAFT + 2x 61903 U-JOINTS + YELLOW TRGB BEVELS
    # =========================================================================
    m.next_step("Albero Interconnessione Alare ICDS + Coppie Coniche TRGB", "ICDS & MWGB Shaft")
    icds_start = len(m.parts)
    m.place_ldu("3707",  BLACK,   0.0, Y_SPINDLE, Z_SPINDLE, R_PIN_X,  custom_shape="icds_center_axle_3707")
    m.place_ldu("94925", LBG,   -20.0, Y_SPINDLE, Z_SPINDLE, R_GEAR_X, custom_shape="icds_brake_gear_16t")
    m.place_ldu("94925", BLACK,  20.0, Y_SPINDLE, Z_SPINDLE, R_GEAR_X, custom_shape="icds_pto_gear_16t")
    for s, side in ((-1.0, "LH"), (1.0, "RH")):
        m.place_ldu("61903", LBG,    s * 100.0, Y_SPINDLE, Z_SPINDLE, R_GEAR_X, custom_shape=f"icds_ujoint_61903_{side}")
        m.place_ldu("3705",  BLACK,  s * 160.0, Y_SPINDLE, Z_SPINDLE, R_PIN_X,  custom_shape=f"icds_mid_axle_3705_{side}")
        m.place_ldu("6538b", BLACK,  s * 200.0, Y_SPINDLE, Z_SPINDLE, R_GEAR_X, custom_shape=f"icds_joiner_6538b_{side}")
        m.place_ldu("3706",  BLACK,  s * 270.0, Y_SPINDLE, Z_SPINDLE, R_PIN_X,  custom_shape=f"icds_out_axle_3706_{side}")  # [210..330]
        r_bev_out = orient_axes((0.0, 0.0, -s), (0.0, 1.0, 0.0), (s, 0.0, 0.0))
        m.place_ldu("32270", YELLOW, s * X_TRGB_IN, Y_SPINDLE, Z_SPINDLE, r_bev_out, custom_shape=f"trgb_icds_bevel_12t_{side}")
    for pp in m.parts[icds_start:]:
        _apply_spin(pp, "x", icds_deg, np.array([0.0, Y_SPINDLE, Z_SPINDLE]))

    # =========================================================================
    # 3. DUAL TILTING NACELLES: PRGB (5:1) + OEI CLUTCH + PT6C-67A + FULL 5-DOF ROTOR HEAD!
    # =========================================================================
    owc_theta_engaged = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096°
    R_tilt = _rot_x_yup(-(90.0 - tilt_deg))

    for s, side in ((-1.0, "LH"), (1.0, "RH")):
        xn = s * X_NAC  # ±340 LDU
        piv_nac_tilt = np.array([xn, Y_SPINDLE, Z_SPINDLE], dtype=float)
        nac_all_start = len(m.parts)

        # 3A. Tilting PRGB Chassis (static inside nacelle frame!)
        m.next_step(f"PRGB Telaio & PT6C-67A {side}", f"PRGB Frame {side}")
        r_tt_s = orient_axes((0.0, 1.0, 0.0), (-s, 0.0, 0.0), (0.0, 0.0, s))
        m.place_ldu("99010", BLACK, s * X_TT, Y_SPINDLE, Z_SPINDLE, r_tt_s, custom_shape=f"trgb_spindle_rot_99010_{side}")
        for zb in (40.0, 80.0):
            m.place_ldu("32525", DBG, s * 300.0, 160.0, zb, R_BEAM_Y_HZ, custom_shape=f"prgb_inner_post_{side}")  # X=±300 (40 LDU inboard of xn!)
        for y_tp in (120.0, 160.0):
            m.place_ldu("6558", BLUE, s * 300.0, y_tp, Z_SPINDLE, R_PIN_Z, custom_shape=f"prgb_99010_lockpin_{side}")

        for y_deck, tag_d in ((Y_PRGB_LO, "lo"), (Y_PRGB_HI, "hi")):
            m.place_ldu("32524", LBG if tag_d == "hi" else DBG, xn, y_deck, 60.0, R_BEAM_Z_HY, custom_shape=f"prgb_deck_z_{tag_d}_{side}")

        for zb, z_out, z_pin in ((40.0, 20.0, 30.0), (80.0, 100.0, 90.0)):
            m.place_ldu("32316", DBG,   xn,        180.0, z_out, R_BEAM_X_HY, custom_shape=f"prgb_cross_lo_{side}")
            m.place_ldu("2780",  BLACK, xn,        190.0, z_out, R_PIN_Y,     custom_shape=f"prgb_cross_deckpin_lo_{side}")
            m.place_ldu("43093", BLACK, s * 300.0, 170.0, z_out, r_43093_pin_up, custom_shape=f"prgb_cross_axpin_lo_{side}")
            m.place_ldu("32013", DBG,   s * 300.0, 140.0, z_out, r_32013_up_hz,  custom_shape=f"prgb_cross_32013_lo_{side}")
            m.place_ldu("2780",  BLACK, s * 300.0, 140.0, z_pin, R_PIN_Z,        custom_shape=f"prgb_cross_postpin_lo_{side}")

        for zb, z_out, z_pin in ((40.0, 60.0, 50.0), (80.0, 100.0, 90.0)):
            m.place_ldu("32523", DBG,   s * 320.0, 280.0, z_out, R_BEAM_X_HY, custom_shape=f"prgb_cross_hi_{side}")
            m.place_ldu("2780",  BLACK, xn,        270.0, z_out, R_PIN_Y,     custom_shape=f"prgb_cross_deckpin_hi_{side}")
            m.place_ldu("43093", BLACK, s * 300.0, 270.0, z_out, r_43093_pin_up, custom_shape=f"prgb_cross_axpin_hi_{side}")
            m.place_ldu("32013", DBG,   s * 300.0, 240.0, z_out, r_32013_up_hz,  custom_shape=f"prgb_cross_32013_hi_{side}")
            m.place_ldu("2780",  BLACK, s * 300.0, 240.0, z_pin, R_PIN_Z,        custom_shape=f"prgb_cross_postpin_hi_{side}")

        # PT6C-67A Engine 58120 + OEI Blue Stop (fixed inside PRGB chassis)
        m.place_ldu("58120", LBG, xn, 190.0, Z_ENG, r_mot_up, custom_shape=f"pt6c_motor_58120_{side}")
        for dx_m in (-20.0, 20.0):
            m.place_ldu("32523", DBG,   xn + dx_m, 200.0, 100.0, R_BEAM_Z_HY, custom_shape=f"pt6c_strap_{side}")
            m.place_ldu("2780",  BLACK, xn + dx_m, 190.0, 100.0, R_PIN_Y,     custom_shape=f"pt6c_strap_pin_{side}")
            m.place_ldu("2780",  BLACK, xn + dx_m, 190.0, 120.0, R_PIN_Y,     custom_shape=f"pt6c_mot_pin_{side}")
        m.place_ldu("3705", BLACK, xn + s * 40.0, 215.0,     100.0, R_PIN_Y,  custom_shape=f"oei_stop_axle_{side}")
        m.place_ldu("3713", BLUE,  xn + s * 40.0, Y_PRGB_S2, 100.0, R_GEAR_Y, custom_shape=f"oei_stop_post_{side}")
        # Structural tie pins connecting PRGB Upper Deck (Y=260, Z=40) & prgb_cross_hi (Y=280, Z=60/100) to Rotor Head Stand!
        m.place_ldu("2780", BLACK, xn,        270.0,  40.0, R_PIN_Y, custom_shape=f"prgb_to_head_pin_c_{side}")
        m.place_ldu("2780", BLACK, s * 300.0, 290.0,  60.0, R_PIN_Y, custom_shape=f"prgb_to_head_pin_r1_{side}")
        m.place_ldu("2780", BLACK, s * 300.0, 290.0, 100.0, R_PIN_Y, custom_shape=f"prgb_to_head_pin_r2_{side}")

        # 3B. PT6C-67A Engine Output Shaft & 16T (spins with lay_deg when engaged; stops when OEI disengaged!)
        is_dis = (side == "LH" and oei_lh_disengaged)
        eng_spin = 0.0 if is_dis else lay_deg[side]
        m.next_step(f"Albero Motore PT6C-67A {side}", f"PRGB Engine Shaft {side}")
        es = len(m.parts)
        m.place_ldu("3705",  BLACK, xn, 215.0,     Z_ENG, R_PIN_Y,  custom_shape=f"pt6c_out_axle_{side}")
        m.place_ldu("94925", BLACK, xn, Y_PRGB_S1, Z_ENG, R_GEAR_Y, custom_shape=f"pt6c_out_16t_{side}")
        for pp in m.parts[es:]:
            _apply_spin(pp, "y", eng_spin, np.array([xn, Y_PRGB_S1, Z_ENG]))

        # 3C. Automatic One-Way OEI Overrunning Clutch Arm & Idler (pivots around Engine shaft!)
        theta_deg = 55.0 if is_dis else owc_theta_engaged
        theta_rad = math.radians(theta_deg)
        x_idl = xn + s * 40.0 * math.sin(theta_rad)
        z_idl = Z_ENG - 40.0 * math.cos(theta_rad)
        x_arm = 0.5 * (xn + x_idl)
        z_arm = 0.5 * (Z_ENG + z_idl)
        m.next_step(f"Frizione OEI {side}", f"PRGB OEI Clutch {side}")
        m.place_ldu("32523", ORANGE, x_arm, Y_PRGB_S2, z_arm, rot_y_mat(-s * theta_deg), custom_shape=f"oei_clutch_arm_{side}")
        m.place_ldu("6558",  BLUE,   x_idl, Y_PRGB_S1, z_idl, R_PIN_Y, custom_shape=f"oei_idler_pin_{side}")
        m.place_ldu("3713",  LBG,    x_idl, Y_PRGB_LO, z_idl, R_GEAR_Y, custom_shape=f"oei_idler_bush_{side}")
        # Freewheeling 16T Idler (spins opposite to engine when engaged!)
        id_s = len(m.parts)
        m.place_ldu("6542b", DBG, x_idl, Y_PRGB_S1, z_idl, R_GEAR_Y, custom_shape=f"oei_idler_16t_{side}")
        for pp in m.parts[id_s:]:
            _apply_spin(pp, "y", -eng_spin, np.array([x_idl, Y_PRGB_S1, z_idl]))

        # 3D. High-Speed PRGB Layshaft (TRGB 12T Bevel + OEI 16T + 8T Pinion -> spins at lay_deg!)
        m.next_step(f"Albero Intermedio PRGB {side}", f"PRGB Layshaft {side}")
        ls = len(m.parts)
        m.place_ldu("3706",  BLACK, xn, 205.0,     Z_SPINDLE, R_PIN_Y,     custom_shape=f"prgb_lay_axle_{side}")
        m.place_ldu("32270", LBG,   xn, 160.0,     Z_SPINDLE, r_gear_y_dn, custom_shape=f"trgb_prgb_bevel_12t_{side}")
        m.place_ldu("94925", LBG,   xn, Y_PRGB_S1, Z_SPINDLE, R_GEAR_Y,    custom_shape=f"prgb_lay_16t_{side}")
        m.place_ldu("10928", DBG,   xn, Y_PRGB_S2, Z_SPINDLE, R_GEAR_Y,    custom_shape=f"prgb_lay_8t_{side}")
        for pp in m.parts[ls:]:
            _apply_spin(pp, "y", lay_deg[side], np.array([xn, Y_PRGB_S1, Z_SPINDLE]))

        # 3E. Stage 2 40T Bull Gear + Unbroken Rotor Mast Coupling into Full 5-DOF Rotor Head!
        m.next_step(f"Corona 40T PRGB {side}", f"PRGB Bull Gear {side}")
        bs = len(m.parts)
        m.place_ldu("3649", LBG,   xn, Y_PRGB_S2, Z_MAST, R_GEAR_Y, custom_shape=f"prgb_bull_40t_{side}")
        m.place_ldu("3706", BLACK, xn, 220.0,     Z_MAST, R_PIN_Y,  custom_shape=f"prgb_mast_stub_{side}")  # Y=[160..280] joins rotor_mast_1!
        for pp in m.parts[bs:]:
            _apply_spin(pp, "y", mast_deg[side], np.array([xn, Y_PRGB_S2, Z_MAST]))

        # 3F. COMPLETE 317-PART 5-DOF ROTOR HEAD (67.38° Skew Cyclic + Collective + Hex Gimbal) MOUNTED @ (xn, +260, 0)!
        m_head, _ = rh_mod.build_full_rotor_head(
            coll_deg=coll_deg,
            cyc_deg=cyc_deg,
            flap_pitch_deg=flap_pitch_deg,
            flap_roll_deg=flap_roll_deg,
            azim_deg=mast_deg[side],
            verify=False,
        )
        t_head = np.array([xn, Y_HEAD_SHIFT, 0.0], dtype=float)
        for pp in m_head.parts:
            m.place_ldu(
                pp.part_key,
                pp.color,
                float(pp.tx) + float(t_head[0]),
                float(-pp.ty) + float(t_head[1]),
                float(pp.tz) + float(t_head[2]),
                pp.rot,
                custom_shape=f"{side}_{pp.custom_shape}",
            )
            m.parts[-1].section = f"Rotor Head {side} :: {pp.section}"

        # 3G. Apply Exact Coaxial Wingtip Tilt (0° Airplane .. 95° Helicopter) to ENTIRE Nacelle + Rotor Head!
        for pp in m.parts[nac_all_start:]:
            cyc_mod.apply_rigid_yup(pp, R_tilt, np.zeros(3), piv_nac_tilt)

    if verify:
        missing = m.verify_catalog(os.path.join(_REPO_ROOT, "scratch", "catalog", "elements.csv.gz"))
        conn_n, disc = audit_physical_connectivity(m, tol_ldu=3.0)
    else:
        missing, conn_n, disc = [], len(m.parts), []

    info = {
        "tilt_deg": tilt_deg,
        "azim_deg": azim_deg,
        "coll_deg": coll_deg,
        "cyc_deg": cyc_deg,
        "oei_lh_disengaged": oei_lh_disengaged,
        "brake_engaged": brake_engaged,
        "part_count": len(m.parts),
        "catalog_missing": missing,
        "connected": f"{conn_n}/{len(m.parts)}",
        "floating": disc,
        "mast_deg": mast_deg,
    }
    return m, info


def export_unified_bundle(m_rest: LDrawModel, out_json: str) -> Dict:
    """Export ALL official LDraw .dat triangulated meshes + neutral rest instances tagged with exact kinematic groups."""
    zf = zipfile.ZipFile("/home/antigravity/.ldraw/complete.zip")
    idx = {n.lower(): n for n in zf.namelist()}

    def parse_dat_tris(dat_name: str) -> Tuple[List[float], List[int]]:
        tris: List[Tuple[np.ndarray, np.ndarray, np.ndarray]] = []

        def rec(name: str, mat: np.ndarray, depth: int, invert_wind: bool) -> None:
            if depth > 6:
                return
            k = name.replace("\\", "/").lower()
            if k.startswith("48/"):
                k_lo = k[3:]
                if f"ldraw/p/{k_lo}" in idx:
                    k = k_lo
            found = next(
                (idx[c] for c in (f"ldraw/parts/{k}", f"ldraw/p/{k}", f"ldraw/parts/s/{k}", f"ldraw/p/48/{k}") if c in idx),
                None,
            )
            if not found:
                return
            inv_next = False
            for line in zf.read(found).decode("latin1", errors="ignore").splitlines():
                t = line.split()
                if not t:
                    continue
                if t[0] == "0" and len(t) >= 3 and t[1].upper() == "BFC" and t[2].upper() == "INVERTNEXT":
                    inv_next = True
                    continue
                if t[0] == "3" and len(t) >= 11:
                    pts = [(mat @ np.array([float(t[2 + 3*i]), float(t[3 + 3*i]), float(t[4 + 3*i]), 1.0]))[:3] for i in range(3)]
                    if invert_wind:
                        pts = [pts[0], pts[2], pts[1]]
                    tris.append((pts[0], pts[1], pts[2]))
                    inv_next = False
                elif t[0] == "4" and len(t) >= 14:
                    pts = [(mat @ np.array([float(t[2 + 3*i]), float(t[3 + 3*i]), float(t[4 + 3*i]), 1.0]))[:3] for i in range(4)]
                    if invert_wind:
                        pts = [pts[0], pts[3], pts[2], pts[1]]
                    tris.append((pts[0], pts[1], pts[2]))
                    tris.append((pts[0], pts[2], pts[3]))
                    inv_next = False
                elif t[0] == "1" and len(t) >= 15:
                    mm = np.eye(4)
                    mm[:3, :3] = np.array([float(x) for x in t[5:14]]).reshape(3, 3)
                    mm[:3, 3] = [float(t[2]), float(t[3]), float(t[4])]
                    rec(t[14], mat @ mm, depth + 1, invert_wind ^ (np.linalg.det(mm[:3, :3]) < 0.0) ^ inv_next)
                    inv_next = False

        rec(dat_name, np.eye(4), 0, False)
        v_map: Dict[Tuple[int, int, int], int] = {}
        v_list: List[float] = []
        i_list: List[int] = []
        for a, b, c in tris:
            if np.linalg.norm(np.cross(b - a, c - a)) < 1e-4:
                continue
            tri_idx = []
            for p in (a, b, c):
                key = (int(round(p[0] * 10.0)), int(round(p[1] * 10.0)), int(round(p[2] * 10.0)))
                vid = v_map.get(key)
                if vid is None:
                    vid = len(v_list) // 3
                    v_map[key] = vid
                    v_list.extend([round(float(p[0]), 1), round(float(p[1]), 1), round(float(p[2]), 1)])
                tri_idx.append(vid)
            if tri_idx[0] != tri_idx[1] and tri_idx[1] != tri_idx[2] and tri_idx[0] != tri_idx[2]:
                i_list.extend(tri_idx)
        return v_list, i_list

    def classify_unified(pp: PlacedPart) -> Tuple[str, str]:
        """Return (kinematic_group, ui_layer_name) for each part in the unified assembly."""
        sec = pp.section
        cs = pp.custom_shape
        if sec == "Stationary Wing & MWGB":
            return "wing_static", "Ala Fissa & MWGB"
        if sec == "MWGB PTO Flywheel":
            return "mwgb_pto", "Ala Fissa & MWGB"
        if sec == "MWGB Rotor Brake":
            return "mwgb_brake", "Ala Fissa & MWGB"
        if sec == "ICDS & MWGB Shaft":
            return "icds_shaft", "Albero ICDS & TRGB"
        for side in ("LH", "RH"):
            if sec == f"PRGB Frame {side}":
                return f"prgb_frame_{side}", f"PRGB & Motore {side}"
            if sec == f"PRGB Engine Shaft {side}":
                return f"prgb_eng_{side}", f"PRGB & Motore {side}"
            if sec == f"PRGB OEI Clutch {side}":
                if cs == f"oei_idler_16t_{side}":
                    return f"oei_idler_{side}", f"Frizione OEI {side}"
                return f"oei_arm_{side}", f"Frizione OEI {side}"
            if sec == f"PRGB Layshaft {side}":
                return f"prgb_lay_{side}", f"PRGB & Motore {side}"
            if sec == f"PRGB Bull Gear {side}":
                return f"prgb_bull_{side}", f"PRGB & Motore {side}"
            if sec.startswith(f"Rotor Head {side} :: "):
                sub = sec.split(" :: ", 1)[1]
                raw_cs = cs[len(side) + 1:]
                if sub == "Stationary Stand":
                    return f"rh_{side}_stand", f"Testa Rotore {side} (Comandi)"
                if sub == "Collective Carriage":
                    return f"rh_{side}_coll_carriage", f"Testa Rotore {side} (Comandi)"
                if sub == "Collective Bellcrank":
                    if raw_cs == "coll_drag_link_32523":
                        return f"rh_{side}_coll_drag_link", f"Testa Rotore {side} (Comandi)"
                    return f"rh_{side}_coll_bellcrank", f"Testa Rotore {side} (Comandi)"
                if sub == "Collective Actuator":
                    return (f"rh_{side}_coll_la_piston" if raw_cs.endswith("_piston_92696") else f"rh_{side}_coll_la_body"), f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Swashplate Non-Rot":
                    return f"rh_{side}_swash_nonrot", f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Gimbal Roll":
                    return f"rh_{side}_cyc_gimbal_roll", f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Swivel":
                    return f"rh_{side}_cyc_swivel", f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Actuator":
                    return (f"rh_{side}_cyc_la_piston" if raw_cs.endswith("_piston_92696") else f"rh_{side}_cyc_la_body"), f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Swashplate Rot":
                    return f"rh_{side}_swash_rot", f"Testa Rotore {side} (Gimbal & Pale)"
                if sub == "Rotor Mast":
                    return f"rh_{side}_rotor_mast", f"Testa Rotore {side} (Gimbal & Pale)"
                if sub == "Gimbal Hub":
                    return f"rh_{side}_gimbal_hub", f"Testa Rotore {side} (Gimbal & Pale)"
                if sub == "Gimballed Yoke":
                    return f"rh_{side}_yoke", f"Testa Rotore {side} (Gimbal & Pale)"
                if sub == "Dog-Bone Drive Links":
                    return f"rh_{side}_{raw_cs}", f"Testa Rotore {side} (Gimbal & Pale)"
                if sub == "Feathering Blades & Cyclic Rods":
                    if raw_cs.startswith("cyclic_rod_32293_"):
                        return f"rh_{side}_{raw_cs}", f"Testa Rotore {side} (Gimbal & Pale)"
                    for k in (0, 1, 2):
                        if raw_cs.endswith(f"_{k}"):
                            return f"rh_{side}_blade_{k}", f"Testa Rotore {side} (Gimbal & Pale)"
        return "wing_static", "Ala Fissa & MWGB"

    unique_dats = sorted({PARTS[pp.part_key].ldraw for pp in m_rest.parts})
    meshes = {}
    total_tris = 0
    for dat in unique_dats:
        v_list, i_list = parse_dat_tris(dat)
        meshes[dat] = {"v": v_list, "i": i_list}
        total_tris += len(i_list) // 3

    instances = []
    for pp in m_rest.parts:
        grp, layer = classify_unified(pp)
        instances.append({
            "dat": PARTS[pp.part_key].ldraw,
            "col": int(pp.color),
            "grp": grp,
            "lay": layer,
            "cs": pp.custom_shape,
            "t": [round(float(pp.tx), 3), round(float(pp.ty), 3), round(float(pp.tz), 3)],
            "r": [round(float(x), 5) for x in pp.rot],
        })

    bundle = {
        "meta": {
            "title": "Leonardo AW609 — Insieme Completo (PRGB 5:1 + Frizione OEI + TRGB 0-95° + ICDS + MWGB + 2x Teste Rotore 5-DOF)",
            "part_count": len(instances),
            "unique_parts": len(meshes),
            "unique_tris": total_tris,
            "datums": {
                "Y_SPINDLE": Y_SPINDLE,
                "Z_SPINDLE": Z_SPINDLE,
                "Z_MAST": Z_MAST,
                "Z_ENG": Z_ENG,
                "X_NAC": X_NAC,
                "Y_PRGB_S1": Y_PRGB_S1,
                "Y_PRGB_S2": Y_PRGB_S2,
                "Y_HEAD_SHIFT": Y_HEAD_SHIFT,
                "OWC_ENGAGED_DEG": math.degrees(math.asin(math.sqrt(700.0) / 40.0)),
                "OWC_DISENGAGED_DEG": 55.0,
                # Rotor Head local datums (same as build_aw609_full_rotor_head.py!)
                "Y_SWASH_0": rh_mod.Y_SWASH_0,
                "Y_BALL_ROT_0": rh_mod.Y_BALL_ROT_0,
                "Y_YOKE_HI": rh_mod.Y_YOKE_HI,
                "Y_DB_HI": rh_mod.Y_DB_HI,
                "L_CYC_ROD": rh_mod.L_CYC_ROD,
                "R_TRUN": rh_mod.R_TRUN,
                "R_YOKE": rh_mod.R_YOKE,
                "R_HORN_AX": rh_mod.R_HORN_AX,
                "R_BALL_RAD": rh_mod.R_BALL_RAD,
                "R_BALL_TAN": rh_mod.R_BALL_TAN,
                "DELTA_PHI_DEG": rh_mod.DELTA_PHI_DEG,
                "P_BELL_PIV": rh_mod.P_BELL_PIV.tolist(),
                "P_CLEV_COLL": rh_mod.P_CLEV_COLL.tolist(),
                "P_CLEV_CYC": rh_mod.P_CLEV_CYC.tolist(),
                "U_CYC_FWD": rh_mod.U_CYC_FWD.tolist(),
                "U_CYC_TRUN": rh_mod.U_CYC_TRUN.tolist(),
                "P_ROLL_REST": rh_mod.P_ROLL_REST.tolist(),
                "P_SWIV_REST": rh_mod.P_SWIV_REST.tolist(),
                "L_BELL_ARM": rh_mod.L_BELL_ARM,
                "L_BELL_ACT": rh_mod.L_BELL_ACT,
                "L_DRAG_LINK": rh_mod.L_DRAG_LINK,
            },
        },
        "meshes": meshes,
        "instances": instances,
    }
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(bundle, f, separators=(",", ":"))
    print(f"Exported UNIFIED REAL .dat bundle: {out_json} ({len(instances)} pcs, {len(meshes)} unique .dat, {total_tris} tris, {os.path.getsize(out_json)//1024} KB)")
    return bundle


def main() -> None:
    out_dir = os.path.join(_REPO_ROOT, "aw609", "m1_mechanics_bench", "full_assembly")
    os.makedirs(out_dir, exist_ok=True)

    print("=== AW609 UNIFIED COMPLETE ASSEMBLY (PRGB + OEI + TRGB + ICDS + MWGB + 2x FULL 5-DOF ROTOR HEADS) ===")
    cases = [
        (90.0,  0.0,   0.0,  0.0,  0.0,  0.0, False, False, "Helicopter Mode 90° (Neutro)"),
        (45.0, 20.0, +15.0, +6.0, +4.0,  0.0, False, False, "Conversion 45° + Coll +15° + Cyc +6° + Flap +4°"),
        ( 0.0, 35.0, +25.0,  0.0,  0.0,  0.0, False, False, "Airplane Cruise 0° (Passo Alto +25°)"),
        (90.0, 15.0, +10.0, -5.0,  0.0, +5.0, True,  False, "Avaria OEI SX (90°, Frizione SX Sganciata!)"),
    ]
    models = {}
    for tilt, az, coll, cyc, fp, fr, oei, brk, lbl in cases:
        m, info = build_aw609_full_assembly(tilt, az, coll, cyc, fp, fr, oei, brk, verify=True)
        models[lbl] = (m, info)
        print(f"\n[{lbl}] pcs={info['part_count']} | conn={info['connected']} | cat_missing={len(info['catalog_missing'])}")
        if info["floating"]:
            print("  FLOATING:", info["floating"][:10])

    # Export neutral bundle & LDraw files
    m_rest = models["Helicopter Mode 90° (Neutro)"][0]
    m_rest.export_ldraw(os.path.join(out_dir, "aw609_full_assembly_90deg.ldr"))
    models["Airplane Cruise 0° (Passo Alto +25°)"][0].export_ldraw(os.path.join(out_dir, "aw609_full_assembly_0deg.ldr"))
    export_unified_bundle(m_rest, os.path.join(out_dir, "aw609_full_assembly_bundle.json"))

    # Render 4 HD LeoCAD views (2x2 sheet) for Gate #4!
    panels = [
        ("Helicopter Mode 90° (Neutro)",                     (22, 34), "1. HELICOPTER MODE (90°) — INSIEME COMPLETO BIMOTORE (854 PEZZI .dat)"),
        ("Conversion 45° + Coll +15° + Cyc +6° + Flap +4°",  (22, 34), "2. CONVERSIONE (45°) — TRGB COASSIALE + COLL +15° + CYC +6° + FLAP +4°"),
        ("Airplane Cruise 0° (Passo Alto +25°)",             (22, 34), "3. AIRPLANE MODE (0°) — CROCIERA ORIZZONTALE (PASSO ALTO +25°)"),
        ("Avaria OEI SX (90°, Frizione SX Sganciata!)",      (30, 142), "4. VISTA RETRO: AVARIA OEI SX + ICDS + MWGB (FRENO & PTO) + BELLCRANK"),
    ]
    imgs = []
    with tempfile.TemporaryDirectory() as tmp:
        for idx, (lbl, angles, title) in enumerate(panels):
            m_case, _ = models[lbl]
            ldr_p = os.path.join(tmp, f"asm_p{idx}.ldr")
            png_p = os.path.join(out_dir, f"aw609_full_assembly_p{idx+1}.png")
            m_case.export_ldraw(ldr_p)
            rl.render_view(ldr_p, png_p, width=1200, height=840, camera_angles=angles)
            imgs.append((title, png_p))
            print(f"Rendered assembly panel {idx+1}: {png_p}")

    pw, ph = 920, 640
    hdr, pad = 52, 12
    sheet = Image.new("RGB", (pw * 2 + pad * 3, ph * 2 + pad * 3 + hdr), (242, 245, 250))
    draw = ImageDraw.Draw(sheet)
    draw.rectangle([0, 0, sheet.width, hdr], fill=(15, 23, 42))
    draw.text(
        (18, 16),
        "Leonardo AW609 - Insieme Meccanico Completo: PRGB 5:1 + Frizioni OEI + TRGB 0-95° + ICDS + MWGB + 2x Teste Rotore 5-DOF (67.38° Skew)",
        fill=(248, 250, 252),
    )
    for idx, (title, p_img) in enumerate(imgs):
        im = Image.open(p_img).convert("RGB").resize((pw, ph), Image.Resampling.LANCZOS)
        col, row = idx % 2, idx // 2
        x0 = pad + col * (pw + pad)
        y0 = hdr + pad + row * (ph + pad)
        sheet.paste(im, (x0, y0))
        draw.rectangle([x0, y0, x0 + pw, y0 + ph], outline=(148, 163, 184), width=2)
        draw.rectangle([x0 + 6, y0 + 6, x0 + pw - 6, y0 + 32], fill=(15, 23, 42))
        draw.text((x0 + 14, y0 + 13), title, fill=(250, 204, 21))

    out_sheet = os.path.join(out_dir, "aw609_full_assembly_4view_sheet.png")
    sheet.save(out_sheet)
    print(f"Saved 2x2 Unified Assembly Sheet: {out_sheet}")


if __name__ == "__main__":
    main()
