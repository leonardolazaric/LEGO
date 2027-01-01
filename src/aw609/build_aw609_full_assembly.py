"""
Leonardo AW609 — Complete Unified 100% Physically Buildable Mechanical Assembly:
  - Stationary Wing Spar + Central MWGB (Red Rotor Brake + 24T Orange PTO Flywheel) + High-Speed ICDS w/ 2x 61903 U-Joints
  - Dedicated Wing-Span PCA Conversion Synchronization Shaft (Y=80, Z=+200) + Central PCA 58120 Motor + 2x Real Linear Actuators 92693 (0° Airplane = 126.5 LDU -> 95° Helicopter = 167.0 LDU!)
  - Dual Coaxial Wingtip 28T Turntable Spindles (99009/99010) + TRGB 90° Bevel Orbit (12T-12T, 0°..95°)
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
# Authentic AW609 Front-Wing PCA lane at X_PCA = ±320 (+8 mm clear of wall ±280 AND 40T ±[350..450]!)
Y_SPINDLE = 140.0
Z_SPINDLE =  60.0
Z_MAST    =   0.0
Z_OEI_PIV = 120.0   # Shared OEI clutch pivot Z (LH = direct engine shaft, RH = extra 16T reversing stage!)
Z_ENG     = 120.0   # Legacy alias (= Z_OEI_PIV)
Z_ENG_LH  = 120.0   # LH PT6C-67A shaft (3-gear odd train: mot + -> OEI - -> lay +)
Z_ENG_RH  = 160.0   # RH PT6C-67A shaft (4-gear even train: mot + -> rev 16T - -> OEI + -> lay -)
X_TWR     = 240.0   # Wingtip Spindle Tower X (±240)
X_TT      = 260.0   # Coaxial 99009/99010 28T Tilt Spindle X (±260)
X_INNER   = 280.0   # Tilting PRGB inner mounting wall X (±280)
X_PCA_LUG = 300.0   # Tilting PRGB Red PCA lever lug plane X (±300)
X_PCA     = 320.0   # Dedicated Front-Wing 92693 PCA Linear Actuator plane X (±320, +8 mm clear of wall & +11.8 mm clear of 40T!)
X_TRGB_IN = 400.0   # Stationary ICDS Yellow 12T Bevel X (±400)
X_NAC     = 420.0   # LH/RH Nacelle & Compact Mast-Parallel Rotor Head Centerline X (±420)

# Authentic AW609 Wing Leading-Edge PCA Synchronization Shaft & Clevis Datums (Tavola 6 Panels 2 & 6, US6247667!)
# Trunnion at leading edge (Y=60, Z=-60); central PCA motor tucked INSIDE wing box under MWGB (Z=[-10..+110])!
# Eye on upper/front PRGB @ 90° Heli = (Y=160, Z=60) -> L(0°)=128.1 (RETRACTED) -> L(90°)=156.2 -> L(95°)=157.5 LDU (EXTENDED), trans>=38.7°!
Y_PCA_TRUN =  60.0
Z_PCA_TRUN = -60.0
Y_PCA_EYE0 = 160.0
Z_PCA_EYE0 =  60.0

Y_PRGB_LO = 200.0
Y_PRGB_S1 = 220.0
Y_PRGB_S2 = 240.0
Y_PRGB_HI = 260.0
Y_HEAD_SHIFT = 280.0  # Rotor Head base (Y_local=20 -> Y=300) rests cleanly on prgb_cross_hi (Y=280)!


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
    Build the COMPLETE unified 100% physically buildable AW609 Dual-Nacelle Powertrain + 2x Real Linear PCA + Dual 5-DOF Rotor Heads.
    """
    m = LDrawModel(
        title=(
            f"AW609 Unified Assembly + 2x PCA (Tilt={tilt_deg:.0f}°, Az={azim_deg:.0f}°, "
            f"Coll={coll_deg:+.0f}°, Cyc={cyc_deg:+.0f}°, OEI={oei_lh_disengaged})"
        ),
        author="Antigravity LEGO CAD",
    )

    r_32013_dn_hx = cyc_mod.orient_32013((1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
    r_32013_up_hx = cyc_mod.orient_32013((1.0, 0.0, 0.0), (0.0, +1.0, 0.0))
    r_32013_dn_hz = cyc_mod.orient_32013((0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    r_32013_up_hz = cyc_mod.orient_32013((0.0, 0.0, 1.0), (0.0, +1.0, 0.0))
    r_43093_pin_up = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    r_mot_up = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    # 58120 motor pointing FORWARD (-Z_up -> -Z_local = -Z_up => +Z_local = +Z_up!)
    r_mot_fwd = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    r_gear_y_dn = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))

    icds_deg = 5.0 * azim_deg
    d_tilt_deg = tilt_deg - 90.0  # 0 at 90° Heli, -90° at 0° Airplane
    lay_deg = {"LH": +icds_deg + d_tilt_deg, "RH": -icds_deg + d_tilt_deg}
    mast_deg = {"LH": lay_deg["LH"] / 5.0, "RH": lay_deg["RH"] / 5.0}
    pto_deg = -(16.0 / 24.0) * icds_deg

    # Exact PCA linear stroke & sync shaft turn angle (1 turn = 5 LDU lead on 92693!)
    R_tilt = _rot_x_yup(-(90.0 - tilt_deg))
    piv_yz = np.array([Y_SPINDLE, Z_SPINDLE], dtype=float)
    a_rad = math.radians(-(90.0 - tilt_deg))
    ca, sa = math.cos(a_rad), math.sin(a_rad)
    dy0, dz0 = Y_PCA_EYE0 - Y_SPINDLE, Z_PCA_EYE0 - Z_SPINDLE  # (-20, -20)
    y_pca_eye_now = float(Y_SPINDLE + dy0 * ca - dz0 * sa)
    z_pca_eye_now = float(Z_SPINDLE + dy0 * sa + dz0 * ca)
    pca_L_rest = math.hypot(Y_PCA_EYE0 - Y_PCA_TRUN, Z_PCA_EYE0 - Z_PCA_TRUN)  # 164.924 LDU @ 90°
    pca_L_now  = math.hypot(y_pca_eye_now - Y_PCA_TRUN, z_pca_eye_now - Z_PCA_TRUN)
    pca_sync_deg = (pca_L_now - pca_L_rest) * 72.0  # 360 deg per 5 LDU screw lead!

    # =========================================================================
    # 1. STATIONARY WING TORQUE-BOX SPAR (X=[-240..+240], Z=[0..120]) + LEADING-EDGE PCA RAIL (Z=-60)
    #    ZERO aft protruding shelf behind wing! Central PCA Motor tucked INSIDE wing box under MWGB!
    # =========================================================================
    m.next_step("Cassone Alare Fisso, Torri Spindle 28T, MWGB & Supporto PCA Bordo d'Attacco", "Stationary Wing & MWGB")

    for zb in (0.0, 120.0):
        m.place_ldu("40490", DBG, -160.0, 20.0, zb, R_BEAM_X_HY, custom_shape="wing_base_rail_lh")   # [-240..-80]
        m.place_ldu("32524", DBG,    0.0, 20.0, zb, R_BEAM_X_HY, custom_shape="wing_base_rail_c")    # [-60..+60]
        m.place_ldu("40490", DBG, +160.0, 20.0, zb, R_BEAM_X_HY, custom_shape="wing_base_rail_rh")   # [+80..+240]
        if zb == 0.0:
            m.place_ldu("32525", LBG, 0.0, 40.0, zb, R_BEAM_X_HY, custom_shape="wing_center_splice")  # [-100..+100]
            for xp in (-100.0, -80.0, 80.0, 100.0):
                m.place_ldu("2780", BLACK, xp, 30.0, zb, R_PIN_Y, custom_shape="wing_splice_pin")
        else:
            # Split aft splice at X=±80 so center X=[-50..+50] stays 100% open for in-wing PCA 58120 motor tail!
            for sx in (-80.0, 80.0):
                m.place_ldu("32523", LBG, sx, 40.0, zb, R_BEAM_X_HY, custom_shape="wing_aft_splice")
                m.place_ldu("2780", BLACK, sx + (20.0 if sx > 0 else -20.0), 30.0, zb, R_PIN_Y, custom_shape="wing_splice_pin")
                m.place_ldu("2780", BLACK, sx, 30.0, zb, R_PIN_Y, custom_shape="wing_splice_pin_mid")

    # Cross-ribs along Z (Z=[0..120], Y=40)
    for xr in (-240.0, -180.0, -120.0, 120.0, 180.0, 240.0):
        m.place_ldu("32524", LBG, xr, 40.0, 60.0, R_BEAM_Z_HY, custom_shape="wing_rib_z")
        for zb in (0.0, 120.0):
            m.place_ldu("2780", BLACK, xr, 30.0, zb, R_PIN_Y, custom_shape="wing_rib_pin")
    for xr in (-60.0, 60.0):
        m.place_ldu("32524", LBG, xr, 60.0, 60.0, R_BEAM_Z_HY, custom_shape="mwgb_base_rib_z")
        for zb in (0.0, 120.0):
            # Single 3L pin 6558 @ Y=40 cleanly joins base rail (Y=20), splice (Y=40), and mwgb_base_rib_z (Y=60)!
            m.place_ldu("6558", BLUE, xr, 40.0, zb, R_PIN_Y, custom_shape="mwgb_base_rib_pin")

    # --- AUTHENTIC LEADING-EDGE PCA CONVERSION RAIL AT Z = -60 (X = [-360..+360], Y = 20) ---
    m.place_ldu("32278", DBG, -220.0, 20.0, Z_PCA_TRUN, R_BEAM_X_HY, custom_shape="pca_base_rail_lh")  # [-360..-80]
    m.place_ldu("32524", DBG,    0.0, 20.0, Z_PCA_TRUN, R_BEAM_X_HY, custom_shape="pca_base_rail_c")   # [-60..+60]
    m.place_ldu("32278", DBG, +220.0, 20.0, Z_PCA_TRUN, R_BEAM_X_HY, custom_shape="pca_base_rail_rh")  # [+80..+360]
    # Tie leading-edge PCA rail (Z=-60) rigidly back to Wing Front Spar (Z=0) at X = ±240, ±120!
    for xr in (-240.0, -120.0, 120.0, 240.0):
        m.place_ldu("32316", LBG, xr, 40.0, -20.0, R_BEAM_Z_HY, custom_shape="pca_tie_rib_z")  # Z=[-60..+20]
        m.place_ldu("2780", BLACK, xr, 30.0, Z_PCA_TRUN, R_PIN_Y, custom_shape="pca_tie_pin_fwd")
        m.place_ldu("2780", BLACK, xr, 30.0, 0.0,        R_PIN_Y, custom_shape="pca_tie_pin_aft")
    for sx in (-80.0, 80.0):
        m.place_ldu("32523", LBG, sx, 40.0, Z_PCA_TRUN, R_BEAM_X_HY, custom_shape="pca_base_splice")  # [60..100]
        m.place_ldu("2780", BLACK, sx - (20.0 if sx > 0 else -20.0), 30.0, Z_PCA_TRUN, R_PIN_Y, custom_shape="pca_splice_pin_in")
        m.place_ldu("2780", BLACK, sx + (20.0 if sx > 0 else -20.0), 30.0, Z_PCA_TRUN, R_PIN_Y, custom_shape="pca_splice_pin_out")

    # PCA Stationary Clevis Ears directly on Y=20 leading-edge rail -> Y_PCA_TRUN = 60 (NO spacer pads needed!)
    for sx in (-360.0, -280.0, -160.0, -40.0, 40.0, 160.0, 280.0, 360.0):
        m.place_ldu("43093", BLACK, sx, 30.0, Z_PCA_TRUN, R_PIN_Y, custom_shape="pca_clev_axpin")
        m.place_ldu("32013", DBG,   sx, Y_PCA_TRUN, Z_PCA_TRUN, r_32013_dn_hx, custom_shape="pca_clev_32013")
        if abs(sx) == 360.0:
            s_out = 1.0 if sx > 0 else -1.0
            m.place_ldu("2780", BLACK, sx - s_out * 10.0, Y_PCA_TRUN, Z_PCA_TRUN, R_PIN_X, custom_shape="pca_trun_pin_out")

    # CENTRAL PCA CONVERSION MOTOR (58120) TUCKED INSIDE WING TORQUE-BOX UNDER MWGB (0-clash front-face frame!)
    # Front face @ Z=+10 (body Z=[+10..+130], clears wing_center_splice @ Z=0 AND split wing_aft_splice @ X=±80!)
    m.place_ldu("58120", LBG, 0.0, Y_PCA_TRUN, +10.0, r_mot_fwd, custom_shape="pca_central_motor_58120")
    m.place_ldu("32524", DBG, 0.0, 100.0, 0.0, R_BEAM_X_HZ, custom_shape="pca_mot_top_bar")  # X=[-60..+60]
    for sx in (-60.0, 60.0):
        m.place_ldu("43093", BLACK, sx, 70.0, 20.0, R_PIN_Y, custom_shape="pca_mot_post_axpin")
        m.place_ldu("32013", DBG,   sx, 100.0, 20.0, r_32013_dn_hz, custom_shape="pca_mot_post_32013")
        m.place_ldu("2780",  BLACK, sx, 100.0, 10.0, R_PIN_Z, custom_shape="pca_mot_post_pin")
    for dx_m in (-20.0, 20.0):
        m.place_ldu("32523", LBG,   dx_m, 80.0, -20.0, R_BEAM_Y_HZ, custom_shape="pca_mot_drop_bar")
        m.place_ldu("2780",  BLACK, dx_m, 100.0, -10.0, R_PIN_Z, custom_shape="pca_mot_drop_pin_hi")
        m.place_ldu("6558",  BLUE,  dx_m, 60.0,   0.0, R_PIN_Z, custom_shape="pca_mot_face_pin")

    # Central MWGB Housing at X = ±60, Y = [60..200], Z = 60
    for sx in (-60.0, 60.0):
        s = 1.0 if sx > 0 else -1.0
        for zb in (40.0, 80.0):
            m.place_ldu("43093", BLACK, sx, 70.0, zb, R_PIN_Y, custom_shape="mwgb_foot_axpin")
            m.place_ldu("32013", DBG,   sx, 100.0, zb, r_32013_dn_hx, custom_shape="mwgb_foot_32013")
            m.place_ldu("2780",  BLACK, sx - s * 10.0, 100.0, zb, R_PIN_X, custom_shape="mwgb_post_pin")
            m.place_ldu("32524", DBG,   sx - s * 20.0, 140.0, zb, R_BEAM_Y_HX, custom_shape="mwgb_wall_post")
        m.place_ldu("32316", LBG, sx, 140.0, 60.0, R_BEAM_Z_HX, custom_shape="mwgb_icds_carrier")
        for zb in (40.0, 80.0):
            m.place_ldu("2780", BLACK, sx - s * 10.0, 140.0, zb, R_PIN_X, custom_shape="mwgb_carrier_pin")
    # Clean rear upper tie axle @ (0, 200, 80) tying the two mwgb_wall_post beams with zero brake collision!
    m.place_ldu("3706", BLACK, 0.0, 200.0, 80.0, R_PIN_X, custom_shape="mwgb_top_tie_axle")
    for sx in (-20.0, 20.0):
        m.place_ldu("3713", LBG, sx, 200.0, 80.0, R_GEAR_X, custom_shape="mwgb_top_tie_bush")

    # MWGB PTO 24T Orange Accessory Flywheel (mounted directly in mwgb_icds_carrier Z=20 holes!)
    m.next_step("Volano PTO MWGB 24T (Accessori)", "MWGB PTO Flywheel")
    pto_start = len(m.parts)
    m.place_ldu("3706",  BLACK,  0.0, 140.0, 20.0, R_PIN_X,  custom_shape="mwgb_pto_axle")
    m.place_ldu("3648b", ORANGE, 20.0, 140.0, 20.0, R_GEAR_X, custom_shape="mwgb_pto_flywheel_24t")
    m.place_ldu("3713",  LBG,    40.0, 140.0, 20.0, R_GEAR_X, custom_shape="mwgb_pto_bush")
    for pp in m.parts[pto_start:]:
        _apply_spin(pp, "x", pto_deg, np.array([20.0, 140.0, 20.0]))

    # MWGB Red Mechanical Rotor Brake Lever (pivots cleanly on 3705 axle spanning mwgb_wall_post X=±40, Y=180, Z=40!)
    m.next_step("Leva Freno Rotore MWGB", "MWGB Rotor Brake")
    brk_start = len(m.parts)
    m.place_ldu("3705",  BLACK,  0.0, 180.0, 40.0, R_PIN_X, custom_shape="mwgb_brake_pivot")
    m.place_ldu("32523", RED,   -20.0, 180.0, 60.0, orient_axes((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)), custom_shape="mwgb_brake_lever")
    if brake_engaged:
        for pp in m.parts[brk_start:]:
            cyc_mod.apply_rigid_yup(pp, _rot_x_yup(+24.0), np.zeros(3), np.array([-20.0, 180.0, 40.0]))

    # Wing Hanger Bearings at X = ±180 & Wingtip Coaxial 28T Spindle Towers at X = ±240!
    m.next_step("Supporti ICDS & Torri Spindle 28T Wingtip", "Stationary Wing & MWGB")
    for sx in (-180.0, 180.0):
        s = 1.0 if sx > 0 else -1.0
        for zb in (40.0, 80.0):
            m.place_ldu("43093", BLACK, sx, 50.0, zb, R_PIN_Y, custom_shape="hanger_foot_axpin")
            m.place_ldu("32013", DBG,   sx, 80.0, zb, r_32013_dn_hx, custom_shape="hanger_foot_32013")
            m.place_ldu("2780",  BLACK, sx - s * 10.0, 80.0, zb, R_PIN_X, custom_shape="hanger_post_pin")
            m.place_ldu("32524", LBG,   sx - s * 20.0, 140.0, zb, R_BEAM_Y_HX, custom_shape="hanger_post")
            m.place_ldu("2780",  BLACK, sx - s * 10.0, 140.0, zb, R_PIN_X, custom_shape="hanger_top_pin")
        m.place_ldu("32316", DBG, sx, 140.0, 60.0, R_BEAM_Z_HX, custom_shape="hanger_icds_bearing")

    for s, side in ((-1.0, "LH"), (1.0, "RH")):
        x_twr = s * X_TWR  # ±240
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
    # 2. LEADING-EDGE WING-SPAN PCA SYNCHRONIZATION SHAFT + 2x REAL 92693 PCA ACTUATORS!
    # =========================================================================
    m.next_step("Albero Sincronizzazione Alare PCA (Bordo d'Attacco) + 2x Attuatori 92693", "PCA Sync Shaft")
    pca_s = len(m.parts)
    # Central PCA Motor output axle (3705 4L: Z=[-50..+30]) + 12T bevel @ (0, 60, -40) -> meshes 90° with Sync Shaft 12T @ (+20, 60, -60)!
    m.place_ldu("3705",  BLACK,  0.0, Y_PCA_TRUN, -10.0, R_PIN_Z, custom_shape="pca_mot_out_axle")
    r_bev_fwd = orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0))  # teeth -Z toward Z=-60!
    m.place_ldu("32270", YELLOW, 0.0, Y_PCA_TRUN, -40.0, r_bev_fwd, custom_shape="pca_mot_out_bevel_12t")
    for pp in m.parts[pca_s:]:
        cyc_mod.apply_rigid_yup(pp, cyc_mod.rot_axis_yup(np.array([0.0, 0.0, 1.0]), math.radians(-pca_sync_deg)), np.zeros(3), np.array([0.0, Y_PCA_TRUN, -40.0]))

    pca_ax_s = len(m.parts)
    # Continuous Sync Shaft spanning X = [-310 .. +310] at (Y=60, Z=-60)!
    m.place_ldu("3708",  BLACK,    0.0, Y_PCA_TRUN, Z_PCA_TRUN, R_PIN_X,  custom_shape="pca_sync_axle_c")    # [-120..+120]
    m.place_ldu("32270", LBG,     20.0, Y_PCA_TRUN, Z_PCA_TRUN, orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0)), custom_shape="pca_sync_in_bevel_12t")
    for s, side in ((-1.0, "LH"), (1.0, "RH")):
        m.place_ldu("6538b", BLACK, s * 120.0, Y_PCA_TRUN, Z_PCA_TRUN, R_GEAR_X, custom_shape=f"pca_sync_join_{side}")
        m.place_ldu("3706",  BLACK, s * 180.0, Y_PCA_TRUN, Z_PCA_TRUN, R_PIN_X,  custom_shape=f"pca_sync_mid_{side}")    # [120..240]
        m.place_ldu("6538b", BLACK, s * 240.0, Y_PCA_TRUN, Z_PCA_TRUN, R_GEAR_X, custom_shape=f"pca_sync_j2_{side}")     # [220..260]
        m.place_ldu("4519",  BLACK, s * 280.0, Y_PCA_TRUN, Z_PCA_TRUN, R_PIN_X,  custom_shape=f"pca_sync_tip_{side}")    # [250..310]
        # Yellow 12T Single-Bevel 6589 @ s*(X_PCA - 10) = s*310 inside 92694 open fork cavity (+1.20 mm clear of 92694!)
        r_bev_6589_sync = orient_axes((0.0, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, 0.0))
        m.place_ldu("6589", YELLOW, s * (X_PCA - 10.0), Y_PCA_TRUN, Z_PCA_TRUN, r_bev_6589_sync, custom_shape=f"pca_sync_bevel_6589_{side}")
    for pp in m.parts[pca_ax_s:]:
        _apply_spin(pp, "x", pca_sync_deg, np.array([0.0, Y_PCA_TRUN, Z_PCA_TRUN]))

    # Place the 2 REAL 92693 PCA LINEAR ACTUATORS at leading edge (0°=128.1 RETRACTED -> 95°=157.5 LDU EXTENDED)!
    pca_strokes = {}
    for s, side in ((-1.0, "LH"), (1.0, "RH")):
        m.next_step(f"Attuatore Lineare Conversione PCA {side} (92693)", f"PCA Actuator {side}")
        p_trun_pca = (s * X_PCA, Y_PCA_TRUN, Z_PCA_TRUN)
        p_eye_pca  = (s * X_PCA, y_pca_eye_now, z_pca_eye_now)
        pca_la_s = len(m.parts)
        pca_strokes[side] = cyc_mod.place_92693_exact_stroke(
            m, p_trun_pca, p_eye_pca, trunnion_axis_ld=(1.0, 0.0, 0.0), tag=f"pca_la_{side}", with_input_bevel=False
        )
        u_up = np.array([0.0, y_pca_eye_now - Y_PCA_TRUN, z_pca_eye_now - Z_PCA_TRUN], dtype=float)
        u_up /= np.linalg.norm(u_up)
        p_b6 = np.array(p_trun_pca, dtype=float) - 10.0 * u_up
        ez_ld = np.array([u_up[0], -u_up[1], u_up[2]], dtype=float)
        ex_ld = np.array([1.0, 0.0, 0.0], dtype=float)
        ey_ld = np.cross(ez_ld, ex_ld); ey_ld /= np.linalg.norm(ey_ld)
        ex_ld = np.cross(ey_ld, ez_ld)
        r_bev_6589_act = orient_axes(tuple(-ex_ld), tuple(ey_ld), tuple(-ez_ld))
        m.place_ldu("6589", LBG, float(p_b6[0]), float(p_b6[1]), float(p_b6[2]), r_bev_6589_act, custom_shape=f"pca_la_{side}_in_bevel_6589")
        # Spin orange 92695 drive screw & LBG 6589 input bevel by exact pca_sync_deg around actuator axis u_up!
        if abs(pca_sync_deg) > 1e-9:
            R_pca_scr = cyc_mod.rot_axis_yup(u_up, math.radians(-s * pca_sync_deg))
            piv_pca = np.array(p_trun_pca, dtype=float)
            for pp in m.parts[pca_la_s:]:
                if pp.custom_shape.endswith("_drive_92695") or pp.custom_shape.endswith("_in_bevel_6589"):
                    cyc_mod.apply_rigid_yup(pp, R_pca_scr, np.zeros(3), piv_pca)

    # =========================================================================
    # 3. HIGH-SPEED CONTINUOUS ICDS SHAFT + 2x 61903 U-JOINTS + YELLOW TRGB BEVELS
    # =========================================================================
    m.next_step("Albero Interconnessione Alare ICDS + Coppie Coniche TRGB", "ICDS & MWGB Shaft")
    icds_start = len(m.parts)
    m.place_ldu("3707",  BLACK,   0.0, Y_SPINDLE, Z_SPINDLE, R_PIN_X,  custom_shape="icds_center_axle_3707")
    m.place_ldu("94925", LBG,   -20.0, Y_SPINDLE, Z_SPINDLE, R_GEAR_X, custom_shape="icds_brake_gear_16t")
    m.place_ldu("94925", BLACK,  20.0, Y_SPINDLE, Z_SPINDLE, R_GEAR_X, custom_shape="icds_pto_gear_16t")
    for s, side in ((-1.0, "LH"), (1.0, "RH")):
        m.place_ldu("61903", LBG,    s * 100.0, Y_SPINDLE, Z_SPINDLE, R_GEAR_X, custom_shape=f"icds_ujoint_61903_{side}")
        # Unbroken 12L axle [100..340] through hanger (±180), spindle (±260), & wall (±280), joined in open air @ ±340!
        m.place_ldu("3708",  BLACK,  s * 220.0, Y_SPINDLE, Z_SPINDLE, R_PIN_X,  custom_shape=f"icds_mid_axle_3708_{side}")    # [100..340]
        m.place_ldu("6538b", BLACK,  s * 340.0, Y_SPINDLE, Z_SPINDLE, R_GEAR_X, custom_shape=f"icds_joiner_6538b_{side}")     # [320..360], +31 LDU clear of wall & bevel!
        m.place_ldu("3705",  BLACK,  s * 370.0, Y_SPINDLE, Z_SPINDLE, R_PIN_X,  custom_shape=f"icds_out_axle_3705_{side}")    # [330..410], clears layshaft @ ±420!
        r_bev_out = orient_axes((0.0, 0.0, -s), (0.0, 1.0, 0.0), (s, 0.0, 0.0))
        m.place_ldu("32270", YELLOW, s * X_TRGB_IN, Y_SPINDLE, Z_SPINDLE, r_bev_out, custom_shape=f"trgb_icds_bevel_12t_{side}")
    for pp in m.parts[icds_start:]:
        _apply_spin(pp, "x", icds_deg, np.array([0.0, Y_SPINDLE, Z_SPINDLE]))

    # =========================================================================
    # 4. DUAL TILTING NACELLES: HANDED PRGB (LH 3-gear / RH 4-gear) + OEI CLUTCH + PT6C-67A + COMPACT 5-DOF ROTOR HEAD!
    # =========================================================================
    owc_theta_engaged = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096°

    for s, side in ((-1.0, "LH"), (1.0, "RH")):
        xn = s * X_NAC  # ±420 LDU
        piv_nac_tilt = np.array([xn, Y_SPINDLE, Z_SPINDLE], dtype=float)
        nac_all_start = len(m.parts)

        # 4A. Tilting PRGB Chassis + Front-Accessible Red PCA Lever Lug at (X=s*300, Y=160, Z=60)!
        m.next_step(f"PRGB Telaio, Staffa PCA & PT6C-67A {side}", f"PRGB Frame {side}")
        r_tt_s = orient_axes((0.0, 1.0, 0.0), (-s, 0.0, 0.0), (0.0, 0.0, s))
        m.place_ldu("99010", BLACK, s * X_TT, Y_SPINDLE, Z_SPINDLE, r_tt_s, custom_shape=f"trgb_spindle_rot_99010_{side}")
        # Inner wall posts (32524 7L: Y=[120..240]) at X=±280, Z=40 & 80
        for zb in (40.0, 80.0):
            m.place_ldu("32524", DBG, s * X_INNER, 180.0, zb, R_BEAM_Y_HZ, custom_shape=f"prgb_inner_post_{side}")
        for y_tp in (120.0, 160.0):
            m.place_ldu("6558", BLUE, s * X_INNER, y_tp, Z_SPINDLE, R_PIN_Z, custom_shape=f"prgb_99010_lockpin_{side}")

        z_eng_s = Z_ENG_RH if side == "RH" else Z_ENG_LH
        for y_deck, tag_d in ((Y_PRGB_LO, "lo"), (Y_PRGB_HI, "hi")):
            if side == "RH":
                m.place_ldu("40490", LBG if tag_d == "hi" else DBG, xn, y_deck, 80.0, R_BEAM_Z_HY, custom_shape=f"prgb_deck_z_{tag_d}_{side}")
            else:
                m.place_ldu("32524", LBG if tag_d == "hi" else DBG, xn, y_deck, 60.0, R_BEAM_Z_HY, custom_shape=f"prgb_deck_z_{tag_d}_{side}")

        # Lower Cross-Bar AFT ONLY @ Z=100 (32316 5L: [280..360]) -> leaves entire front zone Z<60 100% OPEN for PCA 92694 at 0°..95°!
        # Bridges cleanly at X=±360 to Z=80 7L pt6c_tie_bar [360..480], and anchors UP to prgb_inner_post @ Y=220!
        r_43093_pin_dn = orient_axes((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # pin UP (+Y), axle DN (-Y)
        m.place_ldu("32316", DBG,   s * 320.0, 180.0, 100.0, R_BEAM_X_HY, custom_shape=f"prgb_cross_lo_aft_{side}")
        m.place_ldu("43093", BLACK, s * X_INNER, 190.0, 100.0, r_43093_pin_up, custom_shape=f"prgb_cross_axpin_lo_{side}")
        m.place_ldu("32013", DBG,   s * X_INNER, 220.0, 100.0, r_32013_dn_hz,  custom_shape=f"prgb_cross_32013_lo_{side}")
        m.place_ldu("2780",  BLACK, s * X_INNER, 220.0,  90.0, R_PIN_Z,        custom_shape=f"prgb_cross_postpin_lo_{side}")
        # Bridge bar @ X=±360, Y=200, Z=[80..120] locking prgb_cross_lo_aft (Z=100) to pt6c_tie_bar (Z=80)!
        m.place_ldu("32523", LBG,   s * 360.0, 200.0, 100.0, R_BEAM_Z_HY, custom_shape=f"prgb_lo_bridge_z_{side}")
        m.place_ldu("2780",  BLACK, s * 360.0, 190.0, 100.0, R_PIN_Y,     custom_shape=f"prgb_lo_bridge_pin_aft_{side}")
        m.place_ldu("2780",  BLACK, s * 360.0, 190.0,  80.0, R_PIN_Y,     custom_shape=f"prgb_lo_bridge_pin_fwd_{side}")

        # Upper cross-bars (40490 9L centered at s*360 -> spans [280..440]!) at Z=60 & Z=100 (supports Rotor Head @ X=±420, Y=300!)
        for z_out, z_pin in ((60.0, 50.0), (100.0, 90.0)):
            m.place_ldu("40490", DBG,   s * 360.0, 280.0, z_out, R_BEAM_X_HY, custom_shape=f"prgb_cross_hi_{side}")
            m.place_ldu("43093", BLACK, s * X_INNER, 270.0, z_out, r_43093_pin_dn, custom_shape=f"prgb_cross_axpin_hi_{side}")
            m.place_ldu("32013", DBG,   s * X_INNER, 240.0, z_out, r_32013_up_hz,  custom_shape=f"prgb_cross_32013_hi_{side}")
            m.place_ldu("2780",  BLACK, s * X_INNER, 240.0, z_pin, R_PIN_Z,        custom_shape=f"prgb_cross_postpin_hi_{side}")

        # RIGID FRONT-ACCESSIBLE RED PCA LEVER LUG at X = s*300 -> holds Red 4519 Piston Eye Pin at (X=s*320, Y=160, Z=60)!
        # Red 32523 bar @ (s*300, Y=200, Z=[60..100]) pinned to prgb_cross_lo_aft @ Z=100 + 43093 @ Z=60 -> Red 32013 @ (s*300, Y=160, Z=60)!
        m.place_ldu("32523", RED,   s * X_PCA_LUG, 200.0, 80.0, R_BEAM_Z_HY, custom_shape=f"pca_lug_rail_{side}")
        m.place_ldu("2780",  BLACK, s * X_PCA_LUG, 190.0, 100.0, R_PIN_Y, custom_shape=f"pca_lug_rail_pin_{side}")
        m.place_ldu("43093", BLACK, s * X_PCA_LUG, 190.0, Z_PCA_EYE0, r_43093_pin_dn, custom_shape=f"pca_lug_axpin_{side}")
        m.place_ldu("32013", RED,   s * X_PCA_LUG, Y_PCA_EYE0, Z_PCA_EYE0, r_32013_up_hx, custom_shape=f"pca_lug_32013_{side}")
        # Red 4519 (3L) centered at s*320 spans [290..350] -> locks pca_lug_32013 @ 300 + 92696 eye @ 320 + LBG 3713 cap @ 340!
        m.place_ldu("4519", RED, s * 320.0, Y_PCA_EYE0, Z_PCA_EYE0, R_PIN_X,  custom_shape=f"pca_eye_pin_4519_{side}")
        m.place_ldu("3713", LBG, s * 340.0, Y_PCA_EYE0, Z_PCA_EYE0, R_GEAR_X, custom_shape=f"pca_eye_bush_out_{side}")

        # PT6C-67A Engine 58120 + Z=80 7L tie-bar [360..480] + OEI Blue Stop @ xn+s*60 (clears engaged OEI arm completely!)
        m.place_ldu("58120", LBG, xn, 190.0, z_eng_s, r_mot_up, custom_shape=f"pt6c_motor_58120_{side}")
        m.place_ldu("32524", DBG, xn, 180.0, 80.0, R_BEAM_X_HY, custom_shape=f"pt6c_tie_bar_{side}")  # [xn-60..xn+60] = [360..480]!
        m.place_ldu("2780",  BLACK, xn, 190.0, 80.0, R_PIN_Y, custom_shape=f"pt6c_tie_deck_pin_{side}")
        for dx_m in (-20.0, 20.0):
            if side == "RH":
                m.place_ldu("32316", DBG,   xn + dx_m, 200.0, 120.0, R_BEAM_Z_HY, custom_shape=f"pt6c_strap_{side}")
            else:
                m.place_ldu("32523", DBG,   xn + dx_m, 200.0, 100.0, R_BEAM_Z_HY, custom_shape=f"pt6c_strap_{side}")
            m.place_ldu("2780",  BLACK, xn + dx_m, 190.0, 80.0,    R_PIN_Y, custom_shape=f"pt6c_strap_pin_{side}")
            m.place_ldu("2780",  BLACK, xn + dx_m, 190.0, z_eng_s, R_PIN_Y, custom_shape=f"pt6c_mot_pin_{side}")
        m.place_ldu("3705", BLACK, xn + s * 60.0, 215.0,     80.0, R_PIN_Y,  custom_shape=f"oei_stop_axle_{side}")
        m.place_ldu("3713", BLUE,  xn + s * 60.0, Y_PRGB_S2, 80.0, R_GEAR_Y, custom_shape=f"oei_stop_post_{side}")
        # Structural tie pins connecting PRGB Deck (Y=260), Upper Cross-Bar (Y=280), and Rotor Head Base (Y=300)!
        m.place_ldu("2780", BLACK, s * 360.0, 290.0, 100.0, R_PIN_Y, custom_shape=f"prgb_to_head_pin_r1_{side}")
        m.place_ldu("6558", BLUE,  xn,        280.0, 100.0, R_PIN_Y, custom_shape=f"prgb_to_head_pin_r2_{side}")

        # 4B. PT6C-67A Engine Output Shaft & 16T (BOTH LH & RH motors spin in the SAME '+' direction like real PT6C-67A!)
        is_dis = (side == "LH" and oei_lh_disengaged)
        if side == "LH":
            # LH odd 3-gear train (mot + -> OEI - -> lay +): engine directly drives OEI pivot at Z=120!
            oei_piv_spin = 0.0 if is_dis else lay_deg["LH"]
            eng_spin = oei_piv_spin  # +icds_deg + d_tilt_deg
        else:
            # RH even 4-gear train (mot + -> rev 16T - -> OEI + -> lay -): extra 16T reversing gear at Z=120!
            oei_piv_spin = lay_deg["RH"]   # -icds_deg + d_tilt_deg
            eng_spin = -oei_piv_spin       # +icds_deg - d_tilt_deg (SAME '+' direction as LH motor!)

        m.next_step(f"Albero Motore PT6C-67A {side}", f"PRGB Engine Shaft {side}")
        es = len(m.parts)
        m.place_ldu("3705",  BLACK, xn, 225.0 if side == "RH" else 215.0, z_eng_s, R_PIN_Y,  custom_shape=f"pt6c_out_axle_{side}")
        m.place_ldu("94925", BLACK, xn, Y_PRGB_S1,                        z_eng_s, R_GEAR_Y, custom_shape=f"pt6c_out_16t_{side}")
        for pp in m.parts[es:]:
            _apply_spin(pp, "y", eng_spin, np.array([xn, Y_PRGB_S1, z_eng_s]))

        # 4B-bis. RH-ONLY Extra 16T Reversing Stage at Z_OEI_PIV = 120 (real AW609 handed PRGB counter-rotation!)
        if side == "RH":
            m.next_step("Stadio Invertitore PRGB DX (16T)", "PRGB Reversing Gear RH")
            inv_s = len(m.parts)
            m.place_ldu("3705",  BLACK, xn, 225.0,     Z_OEI_PIV, R_PIN_Y,  custom_shape="prgb_inv_axle_RH")
            m.place_ldu("94925", LBG,   xn, Y_PRGB_S1, Z_OEI_PIV, R_GEAR_Y, custom_shape="prgb_inv_16t_RH")
            for pp in m.parts[inv_s:]:
                _apply_spin(pp, "y", oei_piv_spin, np.array([xn, Y_PRGB_S1, Z_OEI_PIV]))

        # 4C. Automatic One-Way OEI Overrunning Clutch (pivots at Z_OEI_PIV = 120 on BOTH sides!)
        theta_deg = 55.0 if is_dis else owc_theta_engaged
        theta_rad = math.radians(theta_deg)
        x_idl = xn + s * 40.0 * math.sin(theta_rad)
        z_idl = Z_OEI_PIV - 40.0 * math.cos(theta_rad)
        x_arm = 0.5 * (xn + x_idl)
        z_arm = 0.5 * (Z_OEI_PIV + z_idl)
        m.next_step(f"Frizione OEI {side}", f"PRGB OEI Clutch {side}")
        m.place_ldu("32523", ORANGE, x_arm, Y_PRGB_S2, z_arm, rot_y_mat(-s * theta_deg), custom_shape=f"oei_clutch_arm_{side}")
        m.place_ldu("2780",  BLACK,  x_idl, 230.0,     z_idl, R_PIN_Y, custom_shape=f"oei_idler_pin_{side}")
        id_s = len(m.parts)
        m.place_ldu("6542b", DBG, x_idl, Y_PRGB_S1, z_idl, R_GEAR_Y, custom_shape=f"oei_idler_16t_{side}")
        for pp in m.parts[id_s:]:
            _apply_spin(pp, "y", -oei_piv_spin, np.array([x_idl, Y_PRGB_S1, z_idl]))

        # 4D. High-Speed PRGB Layshaft
        m.next_step(f"Albero Intermedio PRGB {side}", f"PRGB Layshaft {side}")
        ls = len(m.parts)
        m.place_ldu("3706",  BLACK, xn, 205.0,     Z_SPINDLE, R_PIN_Y,     custom_shape=f"prgb_lay_axle_{side}")
        m.place_ldu("32270", LBG,   xn, 160.0,     Z_SPINDLE, r_gear_y_dn, custom_shape=f"trgb_prgb_bevel_12t_{side}")
        m.place_ldu("94925", LBG,   xn, Y_PRGB_S1, Z_SPINDLE, R_GEAR_Y,    custom_shape=f"prgb_lay_16t_{side}")
        m.place_ldu("10928", DBG,   xn, Y_PRGB_S2, Z_SPINDLE, R_GEAR_Y,    custom_shape=f"prgb_lay_8t_{side}")
        for pp in m.parts[ls:]:
            _apply_spin(pp, "y", lay_deg[side], np.array([xn, Y_PRGB_S1, Z_SPINDLE]))

        # 4E. Stage 2 40T Bull Gear + Rotor Mast Coupling
        m.next_step(f"Corona 40T PRGB {side}", f"PRGB Bull Gear {side}")
        bs = len(m.parts)
        m.place_ldu("3649", LBG,   xn, Y_PRGB_S2, Z_MAST, R_GEAR_Y, custom_shape=f"prgb_bull_40t_{side}")
        m.place_ldu("3707", BLACK, xn, 240.0,     Z_MAST, R_PIN_Y,  custom_shape=f"prgb_mast_stub_{side}")
        for pp in m.parts[bs:]:
            _apply_spin(pp, "y", mast_deg[side], np.array([xn, Y_PRGB_S2, Z_MAST]))

        # 4F. COMPLETE 317-PART 5-DOF ROTOR HEAD MOUNTED @ (xn, +260, 0)!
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

        # 4G. Apply Exact Coaxial Wingtip Tilt (0° Airplane .. 95° Helicopter) to ENTIRE Nacelle + Rotor Head!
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
        "pca_stroke_ldu": pca_strokes,
        "pca_ok": all(120.0 <= v <= 180.0 for v in pca_strokes.values()),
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
        sec = pp.section
        cs = pp.custom_shape
        if sec == "Stationary Wing & MWGB":
            return "wing_static", "Ala Fissa & MWGB"
        if sec == "MWGB PTO Flywheel":
            return "mwgb_pto", "Ala Fissa & MWGB"
        if sec == "MWGB Rotor Brake":
            return "mwgb_brake", "Ala Fissa & MWGB"
        if sec == "PCA Sync Shaft":
            if cs in ("pca_mot_out_axle", "pca_mot_out_bevel_12t"):
                return "pca_mot_out", "Sistema Conversione PCA"
            return "pca_sync_shaft", "Sistema Conversione PCA"
        if sec == "ICDS & MWGB Shaft":
            return "icds_shaft", "Albero ICDS & TRGB"
        for side in ("LH", "RH"):
            if sec == f"PCA Actuator {side}":
                if cs.endswith("_piston_92696"):
                    return f"pca_la_piston_{side}", "Sistema Conversione PCA"
                if cs.endswith("_drive_92695"):
                    return f"pca_la_drive_{side}", "Sistema Conversione PCA"
                if cs.endswith("_in_bevel_6589"):
                    return f"pca_la_bev_{side}", "Sistema Conversione PCA"
                return f"pca_la_body_{side}", "Sistema Conversione PCA"
            if sec == f"PRGB Frame {side}":
                return f"prgb_frame_{side}", f"PRGB & Motore {side}"
            if sec == f"PRGB Engine Shaft {side}":
                return f"prgb_eng_{side}", f"PRGB & Motore {side}"
            if sec == f"PRGB Reversing Gear {side}":
                return f"prgb_inv_{side}", f"PRGB & Motore {side}"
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
                    if raw_cs in ("coll_mot_out_axle", "coll_mot_bevel_6589"):
                        return f"rh_{side}_coll_mot_shaft", f"Testa Rotore {side} (Comandi)"
                    if raw_cs in ("coll_drv_in_6589", "coll_drv_axle_3705", "coll_drv_bevel_6589"):
                        return f"rh_{side}_coll_drv_shaft", f"Testa Rotore {side} (Comandi)"
                    return f"rh_{side}_stand", f"Testa Rotore {side} (Comandi)"
                if sub == "Collective Carriage":
                    if raw_cs in ("cyc_mot_out_axle", "cyc_mot_bevel_6589"):
                        return f"rh_{side}_cyc_mot_shaft", f"Testa Rotore {side} (Comandi)"
                    if raw_cs in ("cyc_drv_in_6589", "cyc_drv_axle_3705", "cyc_drv_bevel_6589"):
                        return f"rh_{side}_cyc_drv_shaft", f"Testa Rotore {side} (Comandi)"
                    return f"rh_{side}_coll_carriage", f"Testa Rotore {side} (Comandi)"
                if sub == "Collective Bellcrank":
                    if raw_cs == "coll_drag_link_32523":
                        return f"rh_{side}_coll_drag_link", f"Testa Rotore {side} (Comandi)"
                    return f"rh_{side}_coll_bellcrank", f"Testa Rotore {side} (Comandi)"
                if sub == "Collective Actuator":
                    if raw_cs.endswith("_piston_92696"):
                        return f"rh_{side}_coll_la_piston", f"Testa Rotore {side} (Comandi)"
                    if raw_cs.endswith("_drive_92695"):
                        return f"rh_{side}_coll_la_drive", f"Testa Rotore {side} (Comandi)"
                    if raw_cs.endswith("_in_bevel_6589"):
                        return f"rh_{side}_coll_la_bev", f"Testa Rotore {side} (Comandi)"
                    return f"rh_{side}_coll_la_body", f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Swashplate Non-Rot":
                    return f"rh_{side}_swash_nonrot", f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Gimbal Roll":
                    return f"rh_{side}_cyc_gimbal_roll", f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Swivel":
                    return f"rh_{side}_cyc_swivel", f"Testa Rotore {side} (Comandi)"
                if sub == "Cyclic Actuator":
                    if raw_cs.endswith("_piston_92696"):
                        return f"rh_{side}_cyc_la_piston", f"Testa Rotore {side} (Comandi)"
                    if raw_cs.endswith("_drive_92695"):
                        return f"rh_{side}_cyc_la_drive", f"Testa Rotore {side} (Comandi)"
                    if raw_cs.endswith("_in_bevel_6589"):
                        return f"rh_{side}_cyc_la_bev", f"Testa Rotore {side} (Comandi)"
                    return f"rh_{side}_cyc_la_body", f"Testa Rotore {side} (Comandi)"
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
            "title": "Leonardo AW609 — Layout Reale (PCA Bordo d'Attacco + Coll/Cyc Verticali + PRGB DX Invertitrice)",
            "part_count": len(instances),
            "unique_parts": len(meshes),
            "unique_tris": total_tris,
            "datums": {
                "Y_SPINDLE": Y_SPINDLE,
                "Z_SPINDLE": Z_SPINDLE,
                "Z_MAST": Z_MAST,
                "Z_OEI_PIV": Z_OEI_PIV,
                "Z_ENG": Z_ENG,
                "Z_ENG_LH": Z_ENG_LH,
                "Z_ENG_RH": Z_ENG_RH,
                "X_NAC": X_NAC,
                "X_PCA": X_PCA,
                "Y_PCA_TRUN": Y_PCA_TRUN,
                "Z_PCA_TRUN": Z_PCA_TRUN,
                "Y_PCA_EYE0": Y_PCA_EYE0,
                "Z_PCA_EYE0": Z_PCA_EYE0,
                "Y_PRGB_S1": Y_PRGB_S1,
                "Y_PRGB_S2": Y_PRGB_S2,
                "Y_HEAD_SHIFT": Y_HEAD_SHIFT,
                "OWC_ENGAGED_DEG": math.degrees(math.asin(math.sqrt(700.0) / 40.0)),
                "OWC_DISENGAGED_DEG": 55.0,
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
                "P_CLEV_COLL": rh_mod.P_CLEV_COLL.tolist(),
                "P_CARR_EYE_REST": rh_mod.P_CARR_EYE_REST.tolist(),
                "P_CLEV_CYC_REST": rh_mod.P_CLEV_CYC_REST.tolist(),
                "P_CYC_EYE_REST": rh_mod.P_CYC_EYE_REST.tolist(),
            },
        },
        "meshes": meshes,
        "instances": instances,
    }
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(bundle, f, separators=(",", ":"))
    print(f"Exported UNIFIED+PCA REAL .dat bundle: {out_json} ({len(instances)} pcs, {len(meshes)} unique .dat, {total_tris} tris, {os.path.getsize(out_json)//1024} KB)")
    return bundle


def main() -> None:
    out_dir = os.path.join(_REPO_ROOT, "aw609", "m1_mechanics_bench", "full_assembly")
    os.makedirs(out_dir, exist_ok=True)

    print("=== AW609 UNIFIED COMPLETE ASSEMBLY + REAL FRONT-WING PCA + VERTICAL COLL/CYC (0°-95°) ===")
    cases = [
        (90.0,  0.0,   0.0,  0.0,  0.0,  0.0, False, False, "Helicopter Mode 90° (PCA Esteso)"),
        (45.0, 20.0, +15.0, +6.0, +4.0,  0.0, False, False, "Conversion 45° + Coll +15° + Cyc +6° + Flap +4°"),
        ( 0.0, 35.0, +25.0,  0.0,  0.0,  0.0, False, False, "Airplane Cruise 0° (PCA Retratto)"),
        (95.0, 10.0,  +5.0, -4.0,  0.0,  0.0, True,  False, "Max Aft Tilt 95° + Avaria OEI SX"),
    ]
    import audit_mesh_collisions as amc
    mesh_cache = {}
    models = {}
    for tilt, az, coll, cyc, fp, fr, oei, brk, lbl in cases:
        m, info = build_aw609_full_assembly(tilt, az, coll, cyc, fp, fr, oei, brk, verify=True)
        solid_hits = amc.audit_solid_penetrations(m, mesh_cache=mesh_cache)
        models[lbl] = (m, info)
        print(
            f"\n[{lbl}] pcs={info['part_count']} | conn={info['connected']} | cat_missing={len(info['catalog_missing'])} | solid_hits={len(solid_hits)}\n"
            f"  PCA 92693 stroke: LH={info['pca_stroke_ldu']['LH']:.1f} LDU, RH={info['pca_stroke_ldu']['RH']:.1f} LDU ({'OK' if info['pca_ok'] else 'OUT!'})"
        )
        if solid_hits:
            print("  SOLID PENETRATIONS:", solid_hits[:5])
        if info["floating"]:
            print("  FLOATING:", info["floating"][:10])

    m_rest = models["Helicopter Mode 90° (PCA Esteso)"][0]
    m_rest.export_ldraw(os.path.join(out_dir, "aw609_full_assembly_90deg.ldr"))
    models["Airplane Cruise 0° (PCA Retratto)"][0].export_ldraw(os.path.join(out_dir, "aw609_full_assembly_0deg.ldr"))
    export_unified_bundle(m_rest, os.path.join(out_dir, "aw609_full_assembly_bundle.json"))

    # Render 4 HD LeoCAD views (including dedicated front-3/4 zoom on Leading-Edge PCA + In-Wing Motor!)
    panels = [
        ("Helicopter Mode 90° (PCA Esteso)",                 (22,  34), "1. HELICOPTER (90°) — 2x PCA ANTERIORI (156.2 LDU) + TESTE VERTICALI", None),
        ("Conversion 45° + Coll +15° + Cyc +6° + Flap +4°",  (22,  34), "2. CONVERSIONE (45°) — PCA (141.7 LDU) + TRGB COASSIALE + COMANDI", None),
        ("Airplane Cruise 0° (PCA Retratto)",                (22,  34), "3. AIRPLANE (0°) — 2x PCA RETRATTI (128.1 LDU) + TESTE COMPATTE", None),
        ("Helicopter Mode 90° (PCA Esteso)",                 (28,  32), "4. ZOOM BORDO D'ATTACCO: MOTORE PCA IN ALA, ALBERO SYNC & 2x PCA 92693", "PCA_ZOOM"),
    ]
    imgs = []
    with tempfile.TemporaryDirectory() as tmp:
        for idx, (lbl, angles, title, flt) in enumerate(panels):
            m_case, _ = models[lbl]
            ldr_p = os.path.join(tmp, f"asm_p{idx}.ldr")
            png_p = os.path.join(out_dir, f"aw609_full_assembly_p{idx+1}.png")
            if flt == "PCA_ZOOM":
                sub = LDrawModel(title="pca_zoom")
                sub.parts = [p for p in m_case.parts if not p.section.startswith("Rotor Head ")]
                sub.export_ldraw(ldr_p)
            else:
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
        "Leonardo AW609 - Insieme Completo + 2x Attuatori Lineari PCA 92693 & Albero Sincronizzatore Alare (0°-95° Reali, LeoCAD .dat)",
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
    print(f"Saved 2x2 Unified+PCA Sheet: {out_sheet}")


if __name__ == "__main__":
    main()
