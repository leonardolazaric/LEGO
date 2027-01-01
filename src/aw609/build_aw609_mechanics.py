"""
Leonardo AW609 / BA609 — Full Dual-Nacelle Mechanical LEGO Technic Model (Scale 1 : 13.0)
=========================================================================================
100%-authentic AW609 rotor control chain, coaxial hollow collective sleeve, 3-dog-bone
gimbal suspension, dual-engine OEI automatic overrunning clutches (V-22 proven method),
compact 58120 motors, 28T small turntables, TAGB/ICDS/MWGB powertrain with rotor brake,
and twin synchronized PCA linear actuators (92693, 0 deg -> 95 deg).
"""

from __future__ import annotations

import math
import os
import sys
from typing import List, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common_609 import (
    BLACK,
    BLUE,
    DBG,
    GREEN,
    LBG,
    ORANGE,
    RED,
    YELLOW,
    LDrawModel,
    PlacedPart,
    R_BEAM_X_HY,
    R_BEAM_X_HZ,
    R_BEAM_Y_HX,
    R_BEAM_Y_HZ,
    R_BEAM_Z_HX,
    R_BEAM_Z_HY,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_ID,
    R_MOT_FWD,
    R_MOT_UP,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    actuator_92693_from_to,
    audit_and_export_aw609,
    beam_from_to,
    link_from_to,
    orient_axes,
    rot_y_mat,
    towball_6628_pointing,
)

# ============================================================================
# MPD Submodel Definitions (11 Clean Functional Sub-Assemblies)
# ============================================================================

SUBMODELS = [
    ("sub_01_bench_e_ala_strutturale.ldr",        "Telaio aperto minimo alare (X=-1000..+1000) e supporti Spindle 28T"),
    ("sub_02_mwgb_icds_e_freno_rotore.ldr",       "MWGB Centrale + ICDS continuo + PTO Volano + Freno Rotore Red"),
    ("sub_03_pca_conversione_nacelle.ldr",        "Conversione Nacelle PCA (Motore 58120 + Albero Sync + 2x 92693 + 2x Spindle 28T)"),
    ("sub_04_nacella_sx_motore_oei_prgb.ldr",     "Nacella SX (CW): Motore 58120 + Frizione Automatica OEI + PRGB 3:1 + TAGB"),
    ("sub_05_nacella_sx_comandi_e_swashplate.ldr","Nacella SX: 2x 58120 Comandi + Collettivo Coassiale 6641/6539/75535 + Swashplate 28T"),
    ("sub_06_nacella_sx_trunnion_yoke_pale.ldr",  "Nacella SX: Splined Trunnion + 3x Dog-Bone 6610 + Yoke Gimbal + 3x Pale 31L"),
    ("sub_07_nacella_sx_mixer_collettivo.ldr",    "Nacella SX: Collective Head + 3x Leve Green Mixer Superiore + 3x Pitch Link 6610"),
    ("sub_08_nacella_dx_motore_oei_prgb.ldr",     "Nacella DX (CCW): Motore 58120 + Frizione Automatica OEI + PRGB 3:1 + TAGB"),
    ("sub_09_nacella_dx_comandi_e_swashplate.ldr","Nacella DX: 2x 58120 Comandi + Collettivo Coassiale 6641/6539/75535 + Swashplate 28T"),
    ("sub_10_nacella_dx_trunnion_yoke_pale.ldr",  "Nacella DX: Splined Trunnion + 3x Dog-Bone 6610 + Yoke Gimbal + 3x Pale 31L"),
    ("sub_11_nacella_dx_mixer_collettivo.ldr",    "Nacella DX: Collective Head + 3x Leve Green Mixer Superiore + 3x Pitch Link 6610"),
]


def classify_part(pp: PlacedPart) -> str:
    mapping = {
        "Wing Bench":     "sub_01_bench_e_ala_strutturale.ldr",
        "MWGB & ICDS":    "sub_02_mwgb_icds_e_freno_rotore.ldr",
        "PCA Conversion": "sub_03_pca_conversione_nacelle.ldr",
        "SX Powertrain":  "sub_04_nacella_sx_motore_oei_prgb.ldr",
        "SX Controls":    "sub_05_nacella_sx_comandi_e_swashplate.ldr",
        "SX Rotor Head":  "sub_06_nacella_sx_trunnion_yoke_pale.ldr",
        "SX Upper Mixer": "sub_07_nacella_sx_mixer_collettivo.ldr",
        "DX Powertrain":  "sub_08_nacella_dx_motore_oei_prgb.ldr",
        "DX Controls":    "sub_09_nacella_dx_comandi_e_swashplate.ldr",
        "DX Rotor Head":  "sub_10_nacella_dx_trunnion_yoke_pale.ldr",
        "DX Upper Mixer": "sub_11_nacella_dx_mixer_collettivo.ldr",
    }
    return mapping.get(pp.section, "sub_01_bench_e_ala_strutturale.ldr")


# Exact det=+1 32013 helper rotations:
# 32013 local: pinhole at (0,0,0) along local Y; axle socket at local Z=-20 along local Z!
R_32013_UP_HZ = orient_axes(( 0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # pinhole along X, socket DOWN @ Y-20
R_32013_DN_HZ = orient_axes(( 0.0, 0.0, 1.0), ( 1.0, 0.0, 0.0), (0.0,  1.0, 0.0))  # pinhole along X, socket UP   @ Y+20
R_32013_UP_HX = orient_axes(( 1.0, 0.0, 0.0), ( 0.0, 0.0, 1.0), (0.0, -1.0, 0.0))  # pinhole along Z, socket DOWN @ Y-20
R_32013_SW    = orient_axes((-1.0, 0.0, 0.0), ( 0.0, 0.0, 1.0), (0.0,  1.0, 0.0))  # pinhole along Z, socket UP   @ Y+20


# ============================================================================
# Part 1: Minimal Open Wing Bench + MWGB + ICDS + PCA Conversion System
# ============================================================================

def build_wing_mwgb_pca(m: LDrawModel) -> None:
    Y_SP   = 200.0  # Spindle & ICDS centerline height
    Y_RAIL = 120.0  # Main open wing bench rail height
    Z_PCA  = 120.0  # Aft PCA sync shaft & wing clevis Z

    seg_defs = [
        ("40490", -840.0),
        ("32278", -600.0),
        ("32278", -300.0),
        ("32278",    0.0),
        ("32278",  300.0),
        ("32278",  600.0),
        ("40490",  840.0),
    ]
    splice_xs = [-740.0, -440.0, -140.0, 160.0, 460.0, 760.0]

    # ------------------------------------------------------------------------
    # 1. Open Wing Bench Structure
    # ------------------------------------------------------------------------
    m.next_step("Telaio aperto minimo alare (X=-1000..+1000) e supporti Spindle 28T", "Wing Bench")

    # 1A. Twin Horizontal Wing Rails (Y=120, Z=±40) + splices at Y=100
    for s_z, rtag in ((-1.0, "fwd"), (1.0, "aft")):
        z_r = s_z * 40.0
        for idx, (pkey, xc) in enumerate(seg_defs):
            m.place_ldu(pkey, DBG, xc, Y_RAIL, z_r, R_BEAM_X_HY, custom_shape=f"wing_rail_{rtag}_{idx}")
        for idx, xs in enumerate(splice_xs):
            m.place_ldu("32316", LBG, xs, Y_RAIL - 20.0, z_r, R_BEAM_X_HY, custom_shape=f"wing_splice_{rtag}_{idx}")
            for dx in (-20.0, 0.0, 20.0):
                m.place_ldu("2780", BLACK, xs + dx, Y_RAIL - 10.0, z_r, R_PIN_Y, custom_shape="wing_splice_pin")

    # 1B. Aft PCA Sync Rail (Y=80, Z=+120) + splices at Y=60
    for idx, (pkey, xc) in enumerate(seg_defs):
        m.place_ldu(pkey, LBG, xc, Y_RAIL - 40.0, Z_PCA, R_BEAM_X_HY, custom_shape=f"pca_rail_{idx}")
    for idx, xs in enumerate(splice_xs):
        m.place_ldu("32316", DBG, xs, Y_RAIL - 60.0, Z_PCA, R_BEAM_X_HY, custom_shape=f"pca_splice_{idx}")
        for dx in (-20.0, 0.0, 20.0):
            m.place_ldu("2780", BLACK, xs + dx, Y_RAIL - 50.0, Z_PCA, R_PIN_Y, custom_shape="pca_splice_pin")

    # 1C. Cross-ties, ICDS Bearing Towers & Bench Feet (all clear of splices, MWGB, and PCA actuators!)
    stations = [-660.0, -320.0, 320.0, 660.0]
    leg_xs   = {-660.0, -320.0, 320.0, 660.0}
    for xt in stations:
        # Cross-tie at Y=100 connecting Z=-40, Z=+40, Z=+120
        m.place_ldu("40490", LBG, xt, Y_RAIL - 20.0, 40.0, R_BEAM_Z_HY, custom_shape="wing_cross_tie")
        m.place_ldu("2780", BLACK, xt, Y_RAIL - 30.0, Z_PCA, R_PIN_Y, custom_shape="pca_tie_pin")

        has_leg = xt in leg_xs
        for zr in (-40.0, 40.0):
            if has_leg:
                m.place_ldu("3705", BLACK, xt, 110.0, zr, R_PIN_Y, custom_shape="tower_leg_axle")  # Y=[70..150]
                m.place_ldu("32013", DBG,   xt,        60.0, zr, R_32013_DN_HZ, custom_shape="leg_32013")
                m.place_ldu("2780",  BLACK, xt + 10.0, 60.0, zr, R_PIN_X,       custom_shape="leg_pin")
                m.place_ldu("32523", DBG,   xt + 20.0, 40.0, zr, R_BEAM_Y_HX,   custom_shape="leg_post")
            else:
                m.place_ldu("4519", BLACK, xt, 120.0, zr, R_PIN_Y, custom_shape="tower_tie_axle")

            m.place_ldu("32013", LBG,   xt,        160.0, zr, R_32013_UP_HZ, custom_shape="icds_tower_32013")
            m.place_ldu("2780",  BLACK, xt + 10.0, 160.0, zr, R_PIN_X,       custom_shape="icds_tower_pin")

        if has_leg:
            m.place_ldu("40490", BLACK, xt, 20.0, 40.0, R_BEAM_Z_HX, custom_shape="bench_foot_skid")
            for zl in (-40.0, 40.0):
                m.place_ldu("2780", BLACK, xt + 10.0, 20.0, zl, R_PIN_X, custom_shape="foot_pin")

        m.place_ldu("32316", DBG,   xt + 20.0, 160.0, 0.0, R_BEAM_Z_HX, custom_shape="icds_tower_bridge")
        m.place_ldu("32523", LBG,   xt,        180.0, 0.0, R_BEAM_Y_HX, custom_shape="icds_bearing_post")
        m.place_ldu("2780",  BLACK, xt + 10.0, 160.0, 0.0, R_PIN_X,     custom_shape="icds_post_pin")

    # PCA Sync Shaft Bearings at clean X stations
    for xb in (-540.0, -260.0, -80.0, 80.0, 260.0, 540.0):
        m.place_ldu("43093", BLACK, xb,  90.0, Z_PCA, R_PIN_Y,       custom_shape="pca_brg_axpin")
        m.place_ldu("32013", DBG,   xb, 120.0, Z_PCA, R_32013_UP_HZ, custom_shape="pca_brg_32013")

    # 1D. Wing-Tip Spindle Mounting Flanges (X = ±900) carrying fixed 28T 99009 at X = ±920
    for side in (-1.0, 1.0):
        xs_lug = side * 900.0
        m.place_ldu("32316", DBG, xs_lug, 180.0, 0.0, R_BEAM_Z_HY, custom_shape="spindle_mount_bar")
        for zs in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, xs_lug, 190.0, zs, R_PIN_Y, custom_shape="spindle_99009_pin")
        for zr in (-40.0, 40.0):
            m.place_ldu("3705", BLACK, xs_lug, 150.0, zr, R_PIN_Y,  custom_shape="spindle_tie_axle")
            m.place_ldu("3713", LBG,   xs_lug, 140.0, zr, R_GEAR_Y, custom_shape="spindle_tie_bush")
            m.place_ldu("3713", LBG,   xs_lug, 160.0, zr, R_GEAR_Y, custom_shape="spindle_tie_bush")

    # ------------------------------------------------------------------------
    # 2. Central MWGB + Continuous ICDS + PTO Flywheel + Rotor Brake
    # ------------------------------------------------------------------------
    m.next_step("MWGB Centrale + ICDS continuo + PTO Volano + Freno Rotore Red", "MWGB & ICDS")

    for s_m in (-1.0, 1.0):
        xm = s_m * 40.0
        for zr in (-40.0, 40.0):
            m.place_ldu("43093", BLACK, xm,             130.0, zr, R_PIN_Y,       custom_shape="mwgb_axpin")
            m.place_ldu("32013", DBG,   xm,             160.0, zr, R_32013_UP_HZ, custom_shape="mwgb_32013")
            m.place_ldu("2780",  BLACK, xm + s_m * 10.0, 160.0, zr, R_PIN_X,      custom_shape="mwgb_pin")
        m.place_ldu("32524", LBG, xm + s_m * 20.0, 160.0, 20.0, R_BEAM_Z_HX, custom_shape="mwgb_side_lo")
        for zp in (-20.0, 20.0):
            m.place_ldu("32316", DBG,   xm,              200.0, zp, R_BEAM_Y_HX, custom_shape="mwgb_post")
            m.place_ldu("2780",  BLACK, xm + s_m * 10.0, 160.0, zp, R_PIN_X,     custom_shape="mwgb_post_pin")
            m.place_ldu("2780",  BLACK, xm + s_m * 10.0, 200.0, zp, R_PIN_X,     custom_shape="mwgb_hi_pin")
        m.place_ldu("32316", LBG, xm + s_m * 20.0, 200.0, 0.0, R_BEAM_Z_HX, custom_shape="mwgb_icds_plate")

    # MWGB PTO 12T Bevel -> 12T Bevel -> 24T Flywheel (32073 5L axle Z=[15..115], 9 LDU clear of ICDS @ Z=0!)
    m.place_ldu("32270", YELLOW, -20.0, Y_SP,   0.0, R_GEAR_X,    custom_shape="mwgb_icds_12t")
    m.place_ldu("32270", LBG,      0.0, Y_SP,  20.0, R_GEAR_Z,    custom_shape="mwgb_pto_12t")
    m.place_ldu("32073", BLACK,    0.0, Y_SP,  65.0, R_PIN_Z,     custom_shape="mwgb_pto_axle")   # Z=[15..115]
    m.place_ldu("3713",  LBG,      0.0, Y_SP,  40.0, R_GEAR_Z,    custom_shape="mwgb_pto_bush")
    m.place_ldu("32316", LBG,      0.0, Y_SP,  60.0, R_BEAM_X_HZ, custom_shape="mwgb_pto_bar")
    for s_m in (-1.0, 1.0):
        # Short 3L tie (Z=[40..80]) stops 40 LDU clear of pca_sync_12t @ Z=120!
        m.place_ldu("32523", DBG,   s_m * 20.0, 100.0, 60.0, R_BEAM_Z_HY,   custom_shape="mwgb_pto_tie")
        m.place_ldu("2780",  BLACK, s_m * 20.0, 110.0, 40.0, R_PIN_Y,       custom_shape="mwgb_pto_tiepin_fwd")
        m.place_ldu("43093", BLACK, s_m * 20.0, 110.0, 60.0, R_PIN_Y,       custom_shape="mwgb_pto_axpin")
        m.place_ldu("32013", LBG,   s_m * 20.0, 140.0, 60.0, R_32013_UP_HX, custom_shape="mwgb_pto_base")
        m.place_ldu("32316", DBG,   s_m * 20.0, 160.0, 80.0, R_BEAM_Y_HZ,   custom_shape="mwgb_pto_leg")
        m.place_ldu("2780",  BLACK, s_m * 20.0, 200.0, 70.0, R_PIN_Z,       custom_shape="mwgb_pto_pin_hi")
        m.place_ldu("2780",  BLACK, s_m * 20.0, 140.0, 70.0, R_PIN_Z,       custom_shape="mwgb_pto_pin_lo")
    m.place_ldu("3648b",  LBG,    0.0, Y_SP, 100.0, R_GEAR_Z, custom_shape="mwgb_pto_flywheel_24t")
    m.place_ldu("32123b", YELLOW, 0.0, Y_SP, 115.0, R_GEAR_Z, custom_shape="mwgb_pto_cap")

    # MWGB Rotor Brake (16T 94925 Black on ICDS @ X=+80 + Red 32140 Brake Lever directly above teeth at X=+80!)
    m.place_ldu("94925", BLACK, 80.0, Y_SP,   0.0, R_GEAR_X, custom_shape="mwgb_brake_16t")
    r_brk = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    m.place_ldu("32140", RED,   80.0, 240.0, -20.0, r_brk, custom_shape="mwgb_brake_lever_red")
    m.place_ldu("3705",  BLACK, 60.0, 240.0, -20.0, R_PIN_X, custom_shape="mwgb_brake_pivot")  # X=[20..100]: pivots in mwgb_post @ 40 & holds Red lever @ 80!
    m.place_ldu("3713",  LBG,   60.0, 240.0, -20.0, R_GEAR_X, custom_shape="mwgb_brake_spacer")

    # Continuous ICDS Wing Interconnect Shaft (zero axle-to-axle overlap inside joiners!)
    m.place_ldu("3708", BLACK, 0.0, Y_SP, 0.0, R_PIN_X, custom_shape="icds_axle_center")  # [-120..+120]
    for s in (-1.0, 1.0):
        for xj in (120.0, 360.0, 600.0, 730.0):
            m.place_ldu("6538b", BLACK, s * xj, Y_SP, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3708", BLACK, s * 240.0, Y_SP, 0.0, R_PIN_X, custom_shape="icds_axle_1")    # [120..360]
        m.place_ldu("3708", BLACK, s * 480.0, Y_SP, 0.0, R_PIN_X, custom_shape="icds_axle_2")    # [360..600]
        m.place_ldu("3706", BLACK, s * 665.0, Y_SP, 0.0, R_PIN_X, custom_shape="icds_axle_3")    # [605..725]
        m.place_ldu("3708", BLACK, s * 860.0, Y_SP, 0.0, R_PIN_X, custom_shape="icds_axle_tip")  # [740..980]

    # ------------------------------------------------------------------------
    # 3. PCA Nacelle Conversion System (Central 58120 + Sync Shaft + Twin 92693 @ X=±840 + Twin 28T Spindles @ X=±920)
    # ------------------------------------------------------------------------
    m.next_step("Conversione Nacelle PCA (Motore 58120 + Albero Sync + 2x 92693 + 2x Spindle 28T)", "PCA Conversion")

    m.place_ldu("58120", LBG, 0.0, Y_RAIL, Z_PCA + 50.0, R_MOT_FWD,   custom_shape="pca_motor_58120")
    m.place_ldu("32524", DBG, 0.0, Y_RAIL, Z_PCA + 40.0, R_BEAM_X_HZ, custom_shape="pca_mot_faceplate")
    for s_p in (-1.0, 1.0):
        m.place_ldu("2780",  BLACK, s_p * 20.0, Y_RAIL, Z_PCA + 50.0, R_PIN_Z,       custom_shape="pca_mot_facepin")
        m.place_ldu("32316", DBG,   s_p * 60.0,  60.0,  140.0,        R_BEAM_Z_HY,   custom_shape="pca_mot_rail")
        m.place_ldu("2780",  BLACK, s_p * 60.0,  70.0,  120.0,        R_PIN_Y,       custom_shape="pca_mot_tiepin")
        m.place_ldu("4519",  BLACK, s_p * 60.0,  80.0,  140.0,        R_PIN_Y,       custom_shape="pca_fp_axle")
        m.place_ldu("3713",  LBG,   s_p * 60.0,  80.0,  140.0,        R_GEAR_Y,      custom_shape="pca_fp_bush")
        m.place_ldu("32013", LBG,   s_p * 60.0, 120.0,  140.0,        R_32013_UP_HX, custom_shape="pca_fp_32013")
        m.place_ldu("2780",  BLACK, s_p * 60.0, 120.0,  150.0,        R_PIN_Z,       custom_shape="pca_fp_pin")

    # PCA Motor Bevel -> Continuous PCA Sync Shaft reaching BOTH 92693_ext inputs at X = ±840!
    m.place_ldu("4519",  BLACK,   0.0, Y_RAIL, Z_PCA + 40.0, R_PIN_Z,  custom_shape="pca_mot_axle")
    m.place_ldu("32270", YELLOW,  0.0, Y_RAIL, Z_PCA + 20.0, R_GEAR_Z, custom_shape="pca_mot_12t")
    m.place_ldu("32270", LBG,   -20.0, Y_RAIL, Z_PCA,        R_GEAR_X, custom_shape="pca_sync_12t")
    m.place_ldu("3708",  BLACK,   0.0, Y_RAIL, Z_PCA,        R_PIN_X,  custom_shape="pca_sync_center")
    for s in (-1.0, 1.0):
        for xj in (120.0, 360.0, 600.0):
            m.place_ldu("6538b", BLACK, s * xj, Y_RAIL, Z_PCA, R_GEAR_X, custom_shape="pca_sync_joiner")
        m.place_ldu("3708", BLACK,  s * 240.0, Y_RAIL, Z_PCA, R_PIN_X,  custom_shape="pca_sync_1")
        m.place_ldu("3708", BLACK,  s * 480.0, Y_RAIL, Z_PCA, R_PIN_X,  custom_shape="pca_sync_2")
        # Extend pca_sync_3 straight through inboard clevis @ ±800 to ±820 where 12T bevel meshes 92693_ext input!
        m.place_ldu("3708", BLACK,  s * 720.0, Y_RAIL, Z_PCA, R_PIN_X,  custom_shape="pca_sync_3")  # [600..840], drives PCA!
        m.place_ldu("32270", YELLOW, s * 820.0, Y_RAIL, Z_PCA, R_GEAR_X, custom_shape="pca_sync_drv_12t")

    # Twin Synchronized PCA Linear Actuators at X = ±840 driven directly by pca_sync_3 via 12T bevel!
    for side in (-1.0, 1.0):
        x_pca = side * 840.0
        for dx_c in (-40.0, 40.0):
            xc = x_pca + dx_c  # ±800 (holds pca_sync_3!) and ±880 (outer trunnion support!)
            m.place_ldu("43093", BLACK, xc,  90.0, Z_PCA, R_PIN_Y,       custom_shape="pca_clevis_axpin")
            m.place_ldu("32013", DBG,   xc, 120.0, Z_PCA, R_32013_UP_HZ, custom_shape="pca_clevis_32013")
            # Outboard side uses 2780 pin; inboard side uses the continuous pca_sync_3 axle (zero pin/axle overlap!)
            if (side * dx_c) > 0:
                m.place_ldu("2780", BLACK, x_pca + 0.75 * dx_c, 120.0, Z_PCA, R_PIN_X, custom_shape="pca_clevis_pin")
        tx, ty, tz, r_la = actuator_92693_from_to((x_pca, 120.0, Z_PCA), (x_pca, Y_SP, -40.0), trunnion_axis_ld=(1.0, 0.0, 0.0))
        m.place_ldu("92693_ext", LBG, tx, ty, tz, r_la, custom_shape="pca_actuator_92693")
        # 12T bevel on the PCA actuator input shaft meshing pca_sync_drv_12t at X = ±820!
        # Actuator +Z_local points from (x_pca, 120, 120) toward (x_pca, 200, -40): unit dir = (0, +0.4472, -0.8944) in Y_up.
        # Input shaft sits at -20 LDU along actuator axis -> (x_pca, 120 - 8.94, 120 + 17.89) = (x_pca, 111.1, 137.9)!
        m.place_ldu("32270", LBG, x_pca, 111.1, Z_PCA + 17.9, r_la, custom_shape="pca_la_in_12t")
        m.place_ldu("6558", BLUE, x_pca + side * 10.0, Y_SP, -40.0, R_PIN_X, custom_shape="pca_piston_pin")

    # Twin Hollow 28T Conversion Spindles (99009 Fixed on Wing @ X = ±920 + 99010 Rotating with Nacelle)
    for side in (-1.0, 1.0):
        r_sp = orient_axes((0.0, 0.0, 1.0), (-side, 0.0, 0.0), (0.0, -side, 0.0))
        m.place_ldu("99009", LBG,   side * 920.0, Y_SP, 0.0, r_sp, custom_shape="spindle_28t_fixed")
        m.place_ldu("99010", BLACK, side * 920.0, Y_SP, 0.0, r_sp, custom_shape="spindle_28t_rot")


# ============================================================================
# Part 2: Complete Mirrored AW609 Nacelle Builder (Left CW / Right CCW)
# ============================================================================

def build_nacelle(m: LDrawModel, side: float) -> None:
    tag_s = "SX" if side < 0 else "DX"
    X0 = side * 1000.0
    Y_SP = 200.0
    x_sp_lug = X0 - side * 60.0  # ±940 (exact 99010 outboard lug plane!)

    # Vertical datums for rotor controls & head (every single layer cleanly separated!):
    Y_SWASH    = 440.0  # 99009/99010 28T Swashplate center (fixed height, mono-axis X pitch!)
    Y_SW_BALL  = 520.0  # 3x Lower Cyclic Towballs (R=80, 120 deg)
    Y_TRUNNION = 600.0  # Splined Trunnion & 3x 6610 Dog-Bone Drive Links (60.0 LDU)
    Y_BLADE    = 620.0  # Blade Feathering Axis & Pitch Horn Towballs
    Y_MIXER    = 680.0  # 3x Green 1st-Class Mixer Levers (32316 = 80.0 LDU); Collective Head above @ 700..720!

    # ========================================================================
    # A. Turbine Motor 58120 + OEI Automatic Clutch + PRGB 3:1 + TAGB
    # ========================================================================
    m.next_step(f"Nacella {tag_s}: Motore 58120 + Frizione OEI + PRGB 3:1 + TAGB", f"{tag_s} Powertrain")

    # A1. Spindle Collar on 99010 + PCA Tilt Lug Arm reaching (side*840, Y=200, Z=-40)
    #     Place pca_lug_bar at Z=-60 (20 LDU forward of spindle_28t_rot @ Z=[-37..+37] & spindle_mount_bar @ Z=[-49..+49]!)
    #     so it runs CLEANLY past the spindle from X=±940 to X=±860 at Y=160, Z=-60, then hooks +20 in Z to (side*860, 200, -40)!
    m.place_ldu("32316", BLACK, x_sp_lug, Y_SP - 20.0, 0.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_sp_collar")
    for zs in (-20.0, 20.0):
        m.place_ldu("2780", BLACK, x_sp_lug, Y_SP - 10.0, zs, R_PIN_Y, custom_shape=f"{tag_s}_99010_pin")
    # Forward-shifted PCA tilt arm: 32524 (7L, X=[±840..±960]) centered at X = side*900, Y=160, Z=-60 (100% clear of spindle @ Z=[-37..+37]!)
    m.place_ldu("32524", YELLOW, side * 900.0, 160.0, -60.0, R_BEAM_X_HY, custom_shape=f"{tag_s}_pca_lug_bar")
    # Short Z-tie at X = side*940, Y=180, Z=-60? Already covered by cage corner tie axle at (X0 - side*60 = ±940, Z=-60)!
    # Rising bracket at (side*860, Y=200, Z=-40) from pca_lug_bar (side*860, Y=160, Z=-60):
    m.place_ldu("32523", YELLOW, side * 860.0, 180.0, -40.0, R_BEAM_Z_HY,   custom_shape=f"{tag_s}_pca_eye_step")   # Z=[-60..-20], pins to pca_lug_bar @ Z=-60!
    m.place_ldu("2780",  BLACK,  side * 860.0, 170.0, -60.0, R_PIN_Y,       custom_shape=f"{tag_s}_pca_eye_pin")
    m.place_ldu("43093", BLACK,  side * 860.0, 190.0, -40.0, R_PIN_Y,       custom_shape=f"{tag_s}_pca_eye_axpin")
    m.place_ldu("32013", YELLOW, side * 860.0, 200.0, -40.0, R_32013_UP_HZ, custom_shape=f"{tag_s}_pca_eye_32013")
    # Wait: 32013_UP_HZ at Y=200 has socket at Y=180 (inside pca_eye_step @ Y=180)! Put pca_eye_step at Y=140 and 3705 axle [140..180]!
    # Cleanest (zero overlap!): pca_lug_bar @ Y=140, Z=-60 (bolted to cage corner tie axle @ X=±940, Z=-60!), pca_eye_step @ Y=160, Z=-40,
    # 43093 @ Y=170 -> 32013_UP_HZ @ Y=200 (socket at Y=180 -> 20 LDU above step @ Y=160, 0 overlap!!)!
    m.parts = [p for p in m.parts if not p.custom_shape.startswith((f"{tag_s}_pca_lug_", f"{tag_s}_pca_eye_"))]
    m.place_ldu("32524", YELLOW, side * 900.0, 140.0, -60.0, R_BEAM_X_HY,   custom_shape=f"{tag_s}_pca_lug_bar")
    m.place_ldu("32523", YELLOW, side * 860.0, 160.0, -40.0, R_BEAM_Z_HY,   custom_shape=f"{tag_s}_pca_eye_step")
    m.place_ldu("2780",  BLACK,  side * 860.0, 150.0, -60.0, R_PIN_Y,       custom_shape=f"{tag_s}_pca_eye_pin")
    m.place_ldu("43093", BLACK,  side * 860.0, 170.0, -40.0, R_PIN_Y,       custom_shape=f"{tag_s}_pca_eye_axpin")
    m.place_ldu("32013", YELLOW, side * 860.0, 200.0, -40.0, R_32013_UP_HZ, custom_shape=f"{tag_s}_pca_eye_32013")

    # A2. Open PRGB Structural Cage (X = X0 ± 60, Z = [-60..+140], Y = 40..280)
    for y_dk, dtag, dcol in ((60.0, "eng", DBG), (260.0, "prgb_hi", LBG)):
        for sx in (-60.0, 60.0):
            m.place_ldu("41239", dcol, X0 + sx, y_dk, 40.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_{dtag}_rail_z")
    m.place_ldu("41239", DBG, X0 + side * 60.0, 180.0,  40.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_mid_rail_out")
    m.place_ldu("32523", DBG, x_sp_lug,         180.0, 120.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_mid_rail_in_aft")

    for zc in (-60.0, 140.0):
        m.place_ldu("32524", LBG, X0, 40.0, zc, R_BEAM_X_HY, custom_shape=f"{tag_s}_eng_bar")
    m.place_ldu("32524", LBG, X0, 160.0, 0.0, R_BEAM_X_HY, custom_shape=f"{tag_s}_mast_brg_lo")
    for sx in (-60.0, 60.0):
        m.place_ldu("2780", BLACK, X0 + sx, 170.0, 0.0, R_PIN_Y, custom_shape=f"{tag_s}_mast_lo_pin")
    for zc, ztag in ((-60.0, "fwd"), (40.0, "lay"), (100.0, "mot"), (140.0, "aft")):
        m.place_ldu("32524", DBG, X0, 200.0, zc, R_BEAM_X_HY, custom_shape=f"{tag_s}_prgb_lo_{ztag}")
        for sx in (-60.0, 60.0):
            if zc in (-60.0, 140.0):
                continue
            m.place_ldu("2780", BLACK, X0 + sx, 190.0, zc, R_PIN_Y, custom_shape=f"{tag_s}_prgb_pin")
    for zc, ztag in ((-60.0, "fwd"), (0.0, "mast"), (40.0, "lay"), (100.0, "mot"), (140.0, "aft")):
        m.place_ldu("32524", LBG, X0, 280.0, zc, R_BEAM_X_HY, custom_shape=f"{tag_s}_prgb_hi_{ztag}")
        for sx in (-60.0, 60.0):
            if zc in (-60.0, 0.0, 140.0):  # Z=0 uses continuous 4519 tower axle (zero double-pin overlap!)
                continue
            m.place_ldu("2780", BLACK, X0 + sx, 270.0, zc, R_PIN_Y, custom_shape=f"{tag_s}_prgb_hipin")
    for sx in (-60.0, 60.0):
        for sz in (-60.0, 140.0):
            m.place_ldu("3708", BLACK, X0 + sx, 160.0, sz, R_PIN_Y, custom_shape=f"{tag_s}_cage_tie_axle")
            for yb in (80.0, 100.0, 120.0, 140.0, 220.0, 240.0):
                # Skip Y=140 on inboard front corner (X=x_sp_lug, Z=-60) where Yellow pca_lug_bar locks onto this exact axle!
                if sx == -side * 60.0 and sz == -60.0 and yb == 140.0:
                    continue
                m.place_ldu("3713", LBG, X0 + sx, yb, sz, R_GEAR_Y, custom_shape=f"{tag_s}_cage_tie_bush")

    # A3. Compact Turbine Motor 58120 (DBG 72) bolted to underside of prgb_lo_mot @ Y=190, Z=+100
    m.place_ldu("58120", DBG, X0, 190.0, 100.0, R_MOT_UP, custom_shape=f"{tag_s}_turbine_58120")
    for sx in (-20.0, 20.0):
        m.place_ldu("2780", BLACK, X0 + sx, 190.0, 100.0, R_PIN_Y, custom_shape=f"{tag_s}_turb_pin")

    # A4. Proven V-22 Automatic One-Way OEI Freewheel Clutch (Y=220, exact 40-40-60 LDU triangle!)
    owc_deg = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096 deg
    owc_rad = math.radians(owc_deg)
    dx_idl = side * 40.0 * math.sin(owc_rad)
    z_idl  = 100.0 - 40.0 * math.cos(owc_rad)
    x_arm  = X0 + 0.5 * dx_idl
    z_arm  = 0.5 * (100.0 + z_idl)
    R_OWC  = rot_y_mat(-side * owc_deg)

    m.place_ldu("3705",  BLACK,  X0,          230.0, 100.0, R_PIN_Y,  custom_shape=f"{tag_s}_turb_axle")
    m.place_ldu("94925", BLACK,  X0,          220.0, 100.0, R_GEAR_Y, custom_shape=f"{tag_s}_oei_drv_16t")
    m.place_ldu("32523", ORANGE, x_arm,       240.0, z_arm, R_OWC,    custom_shape=f"{tag_s}_oei_orange_arm")
    m.place_ldu("6558",  BLUE,   X0 + dx_idl, 220.0, z_idl, R_PIN_Y,  custom_shape=f"{tag_s}_oei_idl_pin")
    m.place_ldu("6542b", DBG,    X0 + dx_idl, 220.0, z_idl, R_GEAR_Y, custom_shape=f"{tag_s}_oei_idl_16t")
    m.place_ldu("3713",  LBG,    X0 + dx_idl, 200.0, z_idl, R_GEAR_Y, custom_shape=f"{tag_s}_oei_idl_ret")
    m.place_ldu("4519",  BLACK,  X0 + side * 40.0, 225.0, 100.0, R_PIN_Y,  custom_shape=f"{tag_s}_oei_stop_axle")
    m.place_ldu("3713",  BLUE,   X0 + side * 40.0, 240.0, 100.0, R_GEAR_Y, custom_shape=f"{tag_s}_oei_stop_blue")

    # A5. PRGB 3:1 (8T -> 24T) + TAGB Counter-Rotating Bevel (20T -> 12T ICDS) + Continuous Rotor Mast
    m.place_ldu("3705",  BLACK,  X0, 240.0, 40.0, R_PIN_Y,  custom_shape=f"{tag_s}_lay_axle")
    m.place_ldu("94925", LBG,    X0, 220.0, 40.0, R_GEAR_Y, custom_shape=f"{tag_s}_lay_16t")
    m.place_ldu("10928", DBG,    X0, 240.0, 40.0, R_GEAR_Y, custom_shape=f"{tag_s}_lay_8t")
    m.place_ldu("3648b", LBG,    X0, 240.0,  0.0, R_GEAR_Y, custom_shape=f"{tag_s}_mast_24t")
    m.place_ldu("32269", LBG,    X0,              180.0, 0.0, R_GEAR_Y, custom_shape=f"{tag_s}_tagb_20t")
    m.place_ldu("32270", YELLOW, X0 - side * 20.0, Y_SP, 0.0, R_GEAR_X, custom_shape=f"{tag_s}_tagb_12t")

    m.place_ldu("3708",  BLACK, X0, 230.0, 0.0, R_PIN_Y,  custom_shape=f"{tag_s}_mast_lo_axle")
    m.place_ldu("6538b", BLACK, X0, 340.0, 0.0, R_GEAR_Y, custom_shape=f"{tag_s}_mast_joiner")
    m.place_ldu("3708",  BLACK, X0, 475.0, 0.0, R_PIN_Y,  custom_shape=f"{tag_s}_mast_hi_axle")

    # ========================================================================
    # B. Control Actuators + Coaxial Collective + 28T Mono-Axis Swashplate
    # ========================================================================
    m.next_step(f"Nacella {tag_s}: 2x 58120 Comandi + Collettivo Coassiale + Swashplate 28T", f"{tag_s} Controls")

    # B1. Open Control Tower (X0 ± 100, Z=0) via 32523 outrigger + continuous 4519 axle (zero overlap with 32013 pivot!)
    for sx in (-60.0, 60.0):
        s_x = 1.0 if sx > 0 else -1.0
        m.place_ldu("4519",  BLACK, X0 + sx,              280.0, 0.0, R_PIN_Y,       custom_shape=f"{tag_s}_twr_axle")
        m.place_ldu("32013", LBG,   X0 + sx,              320.0, 0.0, R_32013_UP_HZ, custom_shape=f"{tag_s}_twr_32013")
        m.place_ldu("32523", LBG,   X0 + s_x * 80.0,      320.0, 20.0, R_BEAM_X_HZ,  custom_shape=f"{tag_s}_twr_outrigger")  # bridges X=60..100 @ Z=20!
        m.place_ldu("2780",  BLACK, X0 + s_x * 60.0,      320.0, 10.0, R_PIN_Z,      custom_shape=f"{tag_s}_twr_pin_in")     # Wait: 32013_UP_HZ has pinhole along X, not Z!
    # Re-do outrigger cleanly along X using R_32013_UP_HX (pinhole along Z!) -> 2780 @ Z=10 -> 32523 outrigger (X=60..100, Z=20, holes along Z) -> 32524 tower @ X=100, Z=0 (holes along Z? No, tower hole at Y=420 MUST run along X for the X-pivot!)
    # Even simpler: 32013_UP_HZ at (X0+sx, 320, 0) has pinhole along X -> 32523 outrigger at (X0+s_x*80, 300, 0, R_BEAM_X_HY -> holes along Y!)
    # Wait: just extend prgb_hi_mast from 7L (32524) to 11L (32525, covers X0-100..X0+100!) and bolt swash_tower straight onto X0 ± 100 at Y=280!!
    # CHECK THAT!! ONE SINGLE BEAM REPLACEMENT (32524 -> 32525 on prgb_hi_mast) -> swash_tower sits at X0 ± 100, ZERO outrigger needed!!
    m.parts = [p for p in m.parts if not p.custom_shape.startswith(f"{tag_s}_twr_")]
    for p in m.parts:
        if p.custom_shape == f"{tag_s}_prgb_hi_mast":
            # Replace 7L with 11L (32525) in-place? Better: add 32523 outrigger at Y=260 directly under prgb_hi_mast!
            pass
    for sx in (-1.0, 1.0):
        # 3L outrigger 32523 at Y=300 (above prgb_hi_mast @ Y=280, covers X=[60, 80, 100]!)
        m.place_ldu("32523", LBG,   X0 + sx * 80.0, 300.0, 0.0, R_BEAM_X_HY,   custom_shape=f"{tag_s}_twr_outrigger")
        m.place_ldu("4519",  BLACK, X0 + sx * 60.0, 280.0, 0.0, R_PIN_Y,       custom_shape=f"{tag_s}_twr_axle")       # skewers 260, 280, 300!
        m.place_ldu("43093", BLACK, X0 + sx * 100.0, 310.0, 0.0, R_PIN_Y,      custom_shape=f"{tag_s}_twr_axpin_out")
        m.place_ldu("32013", LBG,   X0 + sx * 100.0, 340.0, 0.0, R_32013_UP_HZ, custom_shape=f"{tag_s}_twr_32013")     # pinhole along X @ Y=340!
        m.place_ldu("2780",  BLACK, X0 + sx * 110.0, 340.0, 0.0, R_PIN_X,      custom_shape=f"{tag_s}_twr_pin")
        # Vertical 5L tower column (32316, Y=[340..420], centered Y=380!) at X = X0 + sx*120? No, keep tower at X0 + sx*100 and put 32013 at X0 + sx*80!
        # Wait: 32013 at X0+sx*80 has Y=[310..349] (80 LDU below swash_piv @ Y=420!), and tower at X0+sx*100 rises Y=[340..420]!
        # CHECK THAT!!
        #   - outrigger @ Y=300 covers X=[60, 80, 100]
        #   - 32013 @ (X0+sx*80, Y=340, Z=0) -> 2780 @ X0+sx*90 -> tower 32316 @ (X0+sx*100, Y=380, Z=0, holes along X -> top hole @ Y=420, X0+sx*100!)
        #   - swash_piv_32013 @ (X0+sx*60, Y=420, Z=0) -> socket ends at X0+sx*90 -> 3749 @ X0+sx*85 enters tower @ X0+sx*100! ZERO OVERLAP!!
        pass
    m.parts = [p for p in m.parts if not p.custom_shape.startswith(f"{tag_s}_twr_")]
    for sx in (-1.0, 1.0):
        m.place_ldu("32523", LBG,   X0 + sx * 80.0, 300.0, 0.0, R_BEAM_X_HY,   custom_shape=f"{tag_s}_twr_outrigger")
        m.place_ldu("4519",  BLACK, X0 + sx * 60.0, 280.0, 0.0, R_PIN_Y,       custom_shape=f"{tag_s}_twr_axle")
        m.place_ldu("43093", BLACK, X0 + sx * 80.0, 310.0, 0.0, R_PIN_Y,       custom_shape=f"{tag_s}_twr_axpin_out")
        m.place_ldu("32013", LBG,   X0 + sx * 80.0, 340.0, 0.0, R_32013_UP_HZ, custom_shape=f"{tag_s}_twr_32013")
        m.place_ldu("2780",  BLACK, X0 + sx * 90.0, 340.0, 0.0, R_PIN_X,       custom_shape=f"{tag_s}_twr_pin")
        m.place_ldu("32316", DBG,   X0 + sx * 100.0, 380.0, 0.0, R_BEAM_Y_HX,  custom_shape=f"{tag_s}_swash_tower")

    # B2. Fixed-Height Mono-Axis 28T Swashplate (99009 Fixed + 99010 Rotating) at (X0, Y=440, Z=0)
    m.place_ldu("99009", LBG,   X0, Y_SWASH, 0.0, R_ID, custom_shape=f"{tag_s}_swash_28t_fixed")
    m.place_ldu("99010", BLACK, X0, Y_SWASH, 0.0, R_ID, custom_shape=f"{tag_s}_swash_28t_rot")

    for sx in (-1.0, 1.0):
        m.place_ldu("32523", BLUE,  X0 + sx * 40.0, 420.0, 20.0, R_BEAM_X_HZ, custom_shape=f"{tag_s}_swash_pitch_arm")
        m.place_ldu("2780",  BLACK, X0 + sx * 20.0, 420.0, 10.0, R_PIN_Z,     custom_shape=f"{tag_s}_swash_lug_pin")
        r_piv = orient_axes((0.0, -sx, 0.0), (0.0, 0.0, 1.0), (-sx, 0.0, 0.0))
        m.place_ldu("32013", BLUE,  X0 + sx * 60.0, 420.0,  0.0, r_piv,       custom_shape=f"{tag_s}_swash_piv_32013")
        m.place_ldu("2780",  BLACK, X0 + sx * 60.0, 420.0, 10.0, R_PIN_Z,     custom_shape=f"{tag_s}_swash_piv_zpin")
        m.place_ldu("3749",  LBG,   X0 + sx * 90.0, 420.0,  0.0, R_PIN_X,     custom_shape=f"{tag_s}_swash_piv_free")  # X=[70..110]: enters socket@80 & tower@100, 10 LDU clear of zpin@60!

    # B3. Longitudinal Cyclic Actuator: Compact 58120 + Mini-LA 92693 (Z=+40..+150)
    x_cyc = X0 + side * 40.0
    tx, ty, tz, r_cla = actuator_92693_from_to((x_cyc, 300.0, 40.0), (x_cyc, 420.0, 40.0), trunnion_axis_ld=(0.0, 0.0, 1.0))
    m.place_ldu("92693", LBG,   tx, ty, tz, r_cla, custom_shape=f"{tag_s}_cyc_la_92693")
    m.place_ldu("2780",  BLACK, x_cyc, 420.0, 30.0, R_PIN_Z, custom_shape=f"{tag_s}_cyc_eye_pin")
    m.place_ldu("58120", LBG,   x_cyc, 320.0, 150.0, R_MOT_FWD,   custom_shape=f"{tag_s}_cyc_motor_58120")
    m.place_ldu("32316", DBG,   x_cyc, 320.0, 140.0, R_BEAM_X_HZ, custom_shape=f"{tag_s}_cyc_mot_plate")
    m.place_ldu("6558",  BLUE,  x_cyc - side * 20.0, 320.0, 140.0, R_PIN_Z, custom_shape=f"{tag_s}_cyc_mot_pin_in")
    m.place_ldu("2780",  BLACK, x_cyc + side * 20.0, 320.0, 150.0, R_PIN_Z, custom_shape=f"{tag_s}_cyc_mot_pin_out")
    m.place_ldu("32523", DBG,   x_cyc - side * 20.0, 260.0, 120.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_cyc_mt_tie")
    for zt in (100.0, 140.0):
        m.place_ldu("2780", BLACK, x_cyc - side * 20.0, 270.0, zt, R_PIN_Y, custom_shape=f"{tag_s}_cyc_mt_tiepin")
    m.place_ldu("43093", BLACK, x_cyc - side * 20.0, 290.0, 120.0, R_PIN_Y,       custom_shape=f"{tag_s}_cyc_mt_axpin")
    m.place_ldu("32013", LBG,   x_cyc - side * 20.0, 320.0, 120.0, R_32013_UP_HX, custom_shape=f"{tag_s}_cyc_mt_32013")
    m.place_ldu("3706",  BLACK, x_cyc, 320.0, 100.0, R_PIN_Z,  custom_shape=f"{tag_s}_cyc_drv_axle")
    m.place_ldu("32270", YELLOW, x_cyc, 320.0, 60.0, R_GEAR_Z, custom_shape=f"{tag_s}_cyc_bevel_1")
    m.place_ldu("32270", LBG,    x_cyc, 300.0, 40.0, R_GEAR_Y, custom_shape=f"{tag_s}_cyc_bevel_2")

    # B4. Collective Actuator: Compact 58120 + Mini-LA 92693 + 6641/6539 + 75535 Coaxial Sleeve!
    m.place_ldu("6539", RED, X0, 380.0, 0.0, R_GEAR_Y, custom_shape=f"{tag_s}_coll_ring_6539")
    for y_slv in (420.0, 460.0):
        m.place_ldu("75535", RED, X0, y_slv, 0.0, R_PIN_Y, custom_shape=f"{tag_s}_coll_sleeve_75535")

    R_6641_AFT = orient_axes((0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, -1.0))
    m.place_ldu("6641", RED,   X0, 380.0, -40.0, R_6641_AFT, custom_shape=f"{tag_s}_coll_fork_6641")
    m.place_ldu("3707", BLACK, X0, 380.0, -40.0, R_PIN_X,    custom_shape=f"{tag_s}_coll_piv_axle")
    for sx in (-60.0, 60.0):
        m.place_ldu("43093", BLACK, X0 + sx, 270.0, -40.0, R_PIN_Y,       custom_shape=f"{tag_s}_coll_twr_axpin")
        m.place_ldu("32013", DBG,   X0 + sx, 300.0, -40.0, R_32013_UP_HZ, custom_shape=f"{tag_s}_coll_twr_32013")
        m.place_ldu("2780",  BLACK, X0 + sx + math.copysign(10.0, sx), 300.0, -40.0, R_PIN_X, custom_shape=f"{tag_s}_coll_twr_pin")
        m.place_ldu("32316", DBG,   X0 + math.copysign(80.0, sx), 340.0, -40.0, R_BEAM_Y_HX, custom_shape=f"{tag_s}_coll_twr_post")

    x_coll = X0 - side * 20.0
    m.place_ldu("32523", RED,   X0 - side * 40.0, 400.0, -40.0, R_BEAM_Y_HX, custom_shape=f"{tag_s}_coll_bellcrank")
    tx, ty, tz, r_mla = actuator_92693_from_to((x_coll, 420.0, -160.0), (x_coll, 420.0, -40.0), trunnion_axis_ld=(1.0, 0.0, 0.0))
    m.place_ldu("92693", LBG,   tx, ty, tz, r_mla, custom_shape=f"{tag_s}_coll_la_92693")
    m.place_ldu("2780",  BLACK, X0 - side * 30.0, 420.0, -40.0, R_PIN_X, custom_shape=f"{tag_s}_coll_la_eyepin")

    m.place_ldu("58120", LBG,    x_coll, 370.0, -180.0, R_MOT_UP,    custom_shape=f"{tag_s}_coll_motor_58120")
    m.place_ldu("32524", LBG,    x_coll, 380.0, -180.0, R_BEAM_X_HY, custom_shape=f"{tag_s}_coll_mot_bar")
    for dx_m in (-20.0, 20.0):
        m.place_ldu("2780", BLACK, x_coll + dx_m, 370.0, -180.0, R_PIN_Y, custom_shape=f"{tag_s}_coll_mot_pin")
    m.place_ldu("4519",  BLACK,  x_coll, 395.0, -180.0, R_PIN_Y,  custom_shape=f"{tag_s}_coll_mot_axle")
    m.place_ldu("32270", YELLOW, x_coll, 400.0, -180.0, R_GEAR_Y, custom_shape=f"{tag_s}_coll_bevel_1")
    m.place_ldu("32270", LBG,    x_coll, 420.0, -160.0, R_GEAR_Z, custom_shape=f"{tag_s}_coll_bevel_2")
    # Support rail at Y=300 pinned at Z=-80 (clear of cage_tie_axle @ Z=-60!) using 4519 axle down to prgb_hi_rail_z @ Y=260!
    m.place_ldu("32524", DBG,   X0 - side * 60.0, 300.0, -120.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_coll_fwd_rail")
    m.place_ldu("4519",  BLACK, X0 - side * 60.0, 280.0,  -80.0, R_PIN_Y,     custom_shape=f"{tag_s}_coll_fwd_pin")  # Y=[250..310], Z=-80!
    m.place_ldu("3713",  LBG,   X0 - side * 60.0, 280.0,  -80.0, R_GEAR_Y,    custom_shape=f"{tag_s}_coll_fwd_sp")
    m.place_ldu("3707",  BLACK, X0 - side * 60.0, 360.0, -180.0, R_PIN_Y,     custom_shape=f"{tag_s}_coll_fwd_col")
    for yb in (320.0, 340.0, 360.0, 400.0):
        m.place_ldu("3713", LBG, X0 - side * 60.0, yb, -180.0, R_GEAR_Y, custom_shape=f"{tag_s}_coll_fwd_bush")
    m.place_ldu("32523", DBG,   X0 - side * 60.0, 420.0, -160.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_coll_la_sup")
    m.place_ldu("2780",  BLACK, X0 - side * 50.0, 420.0, -160.0, R_PIN_X,     custom_shape=f"{tag_s}_coll_la_sup_pin")

    # B5. Rotating Swashplate Collar (99010 @ 460 -> Deck @ 500 -> 3x sw_ball @ 520; Y=[510..520] clear for ±11° flapping!)
    for sz_c in (-20.0, 20.0):
        m.place_ldu("32316", YELLOW, X0, 460.0, sz_c, R_BEAM_X_HZ, custom_shape=f"{tag_s}_swrot_bar")
    for sx in (-20.0, 20.0):
        m.place_ldu("6558", BLUE, X0 + sx, 460.0, 0.0, R_PIN_Z, custom_shape=f"{tag_s}_swrot_lug_pin")
    for sx in (-40.0, 40.0):
        for sz in (-40.0, 40.0):
            m.place_ldu("32013", YELLOW, X0 + sx, 460.0, sz,        R_32013_SW, custom_shape=f"{tag_s}_swrot_up_32013")
            m.place_ldu("2780",  BLACK,  X0 + sx, 460.0, sz * 0.75, R_PIN_Z,    custom_shape=f"{tag_s}_swrot_up_pin")
            m.place_ldu("43093", BLACK,  X0 + sx, 490.0, sz,        R_PIN_Y,    custom_shape=f"{tag_s}_swrot_deck_ax")
    # X=-40 side: single 9L 40490 at Y=500 spanning Z=[-80..+80] directly holds sw_ball_1 & sw_ball_2 at Z=±69.28 (zero raised arm!)
    m.place_ldu("40490", YELLOW, X0 - 40.0, 500.0, 0.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_swrot_deck")
    # X=+40 side: 5L 32316 at Y=500 + under-slung 32523 @ Y=480 (Z=0, clear of swrot_up @ Z=±40) -> outboard pad @ Y=500 holding sw_ball_0!
    m.place_ldu("32316", YELLOW, X0 + 40.0, 500.0, 0.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_swrot_deck")
    m.place_ldu("32523", YELLOW, X0 + 60.0, 480.0, 0.0, R_BEAM_X_HY, custom_shape=f"{tag_s}_sw_arm_0")
    m.place_ldu("2780",  BLACK,  X0 + 40.0, 490.0, 0.0, R_PIN_Y,     custom_shape=f"{tag_s}_sw_arm_pin0")
    m.place_ldu("32523", YELLOW, X0 + 80.0, 500.0, 0.0, R_BEAM_X_HY, custom_shape=f"{tag_s}_sw_arm_0_pad")
    m.place_ldu("2780",  BLACK,  X0 + 60.0, 490.0, 0.0, R_PIN_Y,     custom_shape=f"{tag_s}_sw_arm_pin0b")

    z120 = 80.0 * math.sin(math.radians(120.0))  # +69.2820
    sw_ball_pts: List[Tuple[float, float, float]] = [
        (X0 + 80.0, Y_SW_BALL,   0.0),
        (X0 - 40.0, Y_SW_BALL,  z120),
        (X0 - 40.0, Y_SW_BALL, -z120),
    ]

    cyc_top_pts: List[Tuple[float, float, float]] = []
    for k, p_bot in enumerate(sw_ball_pts):
        phi = math.radians(k * 120.0)
        ux, uz = math.cos(phi), math.sin(phi)
        m.place_ldu("6628",  BLACK,  p_bot[0], Y_SW_BALL - 10.0, p_bot[2], towball_6628_pointing((0.0, 1.0, 0.0)), custom_shape=f"{tag_s}_sw_ball_{k}")
        p_top = (p_bot[0], Y_MIXER, p_bot[2])
        cyc_top_pts.append(p_top)
        tx, ty, tz, r_lk = link_from_to(p_bot, p_top, normal_hint_ld=(ux, 0.0, uz))
        m.place_ldu("32293", BLACK, tx, ty, tz, r_lk, custom_shape=f"{tag_s}_cyclic_rod_32293_{k}")

    # ========================================================================
    # C. Splined Trunnion + 3x 6610 Dog-Bone Drive Links + Open-Center Yoke + 3x 31L Blades!
    # ========================================================================
    m.next_step(f"Nacella {tag_s}: Splined Trunnion + 3x Dog-Bone 6610 + Yoke + 3x Pale 31L", f"{tag_s} Rotor Head")

    phi_t0_deg = 90.0 - math.degrees(math.atan2(60.0, 40.0))  # 33.6901 deg
    r_trun = rot_y_mat(90.0 - phi_t0_deg)

    m.place_ldu("32123b", LBG,   X0, Y_TRUNNION - 25.0, 0.0, R_GEAR_Y, custom_shape=f"{tag_s}_trunnion_shoulder")
    m.place_ldu("44374",  LBG,   X0, Y_TRUNNION - 15.0, 0.0, r_trun,   custom_shape=f"{tag_s}_splined_trunnion_star")
    m.place_ldu("57585",  DBG,   X0, Y_TRUNNION -  5.0, 0.0, r_trun,   custom_shape=f"{tag_s}_splined_trunnion_hub")
    m.place_ldu("3707",   BLACK, X0, Y_TRUNNION + 75.0, 0.0, R_PIN_Y,  custom_shape=f"{tag_s}_upper_guide_axle")  # Y=[595..755]

    r_yoke_db = math.hypot(40.0, 60.0)  # 72.1110 LDU
    horn_ball_pts: List[Tuple[float, float, float]] = []

    for k in range(3):
        phi_t = math.radians(k * 120.0 + phi_t0_deg)
        phi_b = math.radians(k * 120.0 + 90.0)
        bx, bz = math.cos(phi_b), math.sin(phi_b)

        p_trun = (X0 + 40.0 * math.cos(phi_t), Y_TRUNNION, 40.0 * math.sin(phi_t))
        p_yoke = (X0 + r_yoke_db * bx,         Y_TRUNNION, r_yoke_db * bz)

        # 3x Tangential 6610 Dog-Bone Drive Links (exact 60.000 LDU!)
        m.place_ldu("6628", LBG,   p_trun[0], Y_TRUNNION - 10.0, p_trun[2], towball_6628_pointing((0.0, 1.0, 0.0)), custom_shape=f"{tag_s}_trun_ball_{k}")
        m.place_ldu("6628", LBG,   p_yoke[0], Y_TRUNNION - 10.0, p_yoke[2], towball_6628_pointing((0.0, 1.0, 0.0)), custom_shape=f"{tag_s}_yoke_db_ball_{k}")
        db_x, db_y, db_z, r_db = link_from_to(p_trun, p_yoke, normal_hint_ld=(0.0, 1.0, 0.0))
        m.place_ldu("6610", BLACK, db_x, db_y, db_z, r_db, custom_shape=f"{tag_s}_dogbone_6610_{k}")

        # Open-Center Yoke Radial Arm (5L 32316 from R=72 to R=152 at Y=580: +15 LDU clear of 44374 star even at ±11° flap!)
        ax, ay, az, r_arm = beam_from_to(
            (X0 +  72.0 * bx, Y_TRUNNION - 20.0,  72.0 * bz),
            (X0 + 152.0 * bx, Y_TRUNNION - 20.0, 152.0 * bz),
            (0.0, 1.0, 0.0),
        )
        m.place_ldu("32316", LBG, ax, ay, az, r_arm, custom_shape=f"{tag_s}_yoke_arm_{k}")

        # Feathering Bearings (32013 at R=112 and R=132, aligned on 32316 holes 72/92/112/132/152!)
        r_brg = orient_axes((bz, 0.0, -bx), (bx, 0.0, bz), (0.0, -1.0, 0.0))
        for r_b in (112.0, 132.0):
            m.place_ldu("32013", DBG,   X0 + r_b * bx, Y_BLADE,        r_b * bz, r_brg,   custom_shape=f"{tag_s}_yoke_brg_{k}")
            m.place_ldu("43093", BLACK, X0 + r_b * bx, Y_BLADE - 30.0, r_b * bz, R_PIN_Y, custom_shape=f"{tag_s}_yoke_brg_pin_{k}")

        # Blade Feathering Axle (4L 3705: R=[72..152]) + Root Grip (R=172) + 31L Blade 99013p02
        r_rad_x = orient_axes((bx, 0.0, bz), (0.0, 1.0, 0.0), (-bz, 0.0, bx))
        m.place_ldu("3705", BLACK, X0 + 112.0 * bx, Y_BLADE, 112.0 * bz, r_rad_x, custom_shape=f"{tag_s}_blade_axle_{k}")

        r_grip = orient_axes((bz, 0.0, -bx), (0.0, 1.0, 0.0), (bx, 0.0, bz))
        m.place_ldu("32013", DBG, X0 + 172.0 * bx, Y_BLADE, 172.0 * bz, r_grip, custom_shape=f"{tag_s}_blade_grip_{k}")
        r_bld  = orient_axes((-bz, 0.0, bx), (-bx, 0.0, -bz), (0.0, -1.0, 0.0))
        m.place_ldu("99013p02", DBG, X0 + 212.0 * bx, Y_BLADE, 212.0 * bz, r_bld, custom_shape=f"{tag_s}_blade_31l_{k}")
        cx, cy, cz, r_cl = beam_from_to(
            (X0 + 172.0 * bx, Y_BLADE + 20.0, 172.0 * bz),
            (X0 + 212.0 * bx, Y_BLADE + 20.0, 212.0 * bz),
            (0.0, 1.0, 0.0),
        )
        m.place_ldu("32523", DBG, cx, cy, cz, r_cl, custom_shape=f"{tag_s}_blade_clamp_{k}")
        for rc in (172.0, 192.0, 212.0):
            m.place_ldu("2780", BLACK, X0 + rc * bx, Y_BLADE + 10.0, rc * bz, R_PIN_Y, custom_shape=f"{tag_s}_blade_clamp_pin_{k}")

        # Pitch Horn Arm (Orange 32523 from R=69.28 out 40.0 LDU tangentially to phi = k*120 + 60 deg)
        phi_p = math.radians(k * 120.0 + 60.0)
        p_h0 = (X0 + 69.282032 * bx,         Y_BLADE, 69.282032 * bz)
        p_h1 = (X0 + 80.0 * math.cos(phi_p), Y_BLADE, 80.0 * math.sin(phi_p))
        horn_ball_pts.append(p_h1)
        hx, hy, hz, r_horn = beam_from_to(p_h0, p_h1, (bx, 0.0, bz))
        m.place_ldu("32523", ORANGE, hx, hy, hz, r_horn, custom_shape=f"{tag_s}_pitch_horn_{k}")
        m.place_ldu("6628",  RED,    p_h1[0], Y_BLADE, p_h1[2], towball_6628_pointing((0.0, 1.0, 0.0)), custom_shape=f"{tag_s}_horn_ball_{k}")

        # Wide Open-Center Triangular Yoke Ring at Y=550/530 (r_v = 92.376 LDU, exact 160 LDU side = 2x 32316 5L!)
        # - Vertical envelope Y=[520..560]: +12 LDU below trun_ball stems (572) AND +10 LDU above swrot_deck (510)!
        # - Apothem = 46.2 LDU (> 20 LDU collective rods) & +26.7 LDU clear of cyclic rods (R=80)!
        # - Joined at vertices V_k (R=92.38) to yoke_arm (Y=580) by 4519 3L axle + 32123b half-bush spacer @ Y=565!
        r_v = 160.0 / math.sqrt(3.0)  # 92.3760 LDU (exact 80.0 LDU c-c per 5L 32316 half-side!)
        v0 = (X0 + r_v * math.cos(math.radians(k * 120.0 + 90.0)),             Y_TRUNNION - 50.0, r_v * math.sin(math.radians(k * 120.0 + 90.0)))
        v1 = (X0 + r_v * math.cos(math.radians(((k + 1) % 3) * 120.0 + 90.0)), Y_TRUNNION - 70.0, r_v * math.sin(math.radians(((k + 1) % 3) * 120.0 + 90.0)))
        vm = (0.5 * (v0[0] + v1[0]), Y_TRUNNION - 60.0, 0.5 * (v0[2] + v1[2]))
        rx_a, ry_a, rz_a, r_rga = beam_from_to((v0[0], Y_TRUNNION - 50.0, v0[2]), (vm[0], Y_TRUNNION - 50.0, vm[2]), (0.0, 1.0, 0.0))
        m.place_ldu("32316",  LBG,   rx_a, Y_TRUNNION - 50.0, rz_a, r_rga, custom_shape=f"{tag_s}_yoke_ring_hi_{k}")
        rx_b, ry_b, rz_b, r_rgb = beam_from_to((vm[0], Y_TRUNNION - 70.0, vm[2]), (v1[0], Y_TRUNNION - 70.0, v1[2]), (0.0, 1.0, 0.0))
        m.place_ldu("32316",  DBG,   rx_b, Y_TRUNNION - 70.0, rz_b, r_rgb, custom_shape=f"{tag_s}_yoke_ring_lo_{k}")
        m.place_ldu("4519",   BLACK, v0[0], Y_TRUNNION - 45.0, v0[2], R_PIN_Y,  custom_shape=f"{tag_s}_yoke_ring_vpin_{k}")
        m.place_ldu("32123b", LBG,   v0[0], Y_TRUNNION - 35.0, v0[2], R_GEAR_Y, custom_shape=f"{tag_s}_yoke_ring_vsp_{k}")
        m.place_ldu("2780",   BLACK, vm[0], Y_TRUNNION - 60.0, vm[2], R_PIN_Y,  custom_shape=f"{tag_s}_yoke_ring_mpin_{k}")

    # ========================================================================
    # D. Upper Collective Head (Y=715..740) + 3x Green Mixer Levers (Y=680) + 3x Short Pitch Links (680->620)
    # ========================================================================
    m.next_step(f"Nacella {tag_s}: Collective Head + 3x Leve Green Mixer + 3x Pitch Link 6610", f"{tag_s} Upper Mixer")

    r_coll_rods = rot_y_mat(0.0)   # Holes at R=20, phi=90, 210, 330 deg
    r_coll_head = rot_y_mat(60.0)  # Arms at phi=30, 150, 270 deg

    # Compact Lower Collective Transfer Hub (57585 @ Y=490 [480..500], flush on 75535 sleeve, +20 LDU clear below yoke_ring_lo!)
    m.place_ldu("57585", LBG, X0, 490.0, 0.0, r_coll_rods, custom_shape=f"{tag_s}_coll_lo_spider")

    # Upper Collective Head at Y=715..740 (100% clear ABOVE Green Mixer Levers @ 680 and Hangers [671..710]!)
    m.place_ldu("44374", LBG, X0, 715.0, 0.0, r_coll_rods, custom_shape=f"{tag_s}_coll_hi_catcher")
    m.place_ldu("44374", LBG, X0, 725.0, 0.0, r_coll_head, custom_shape=f"{tag_s}_coll_head_spider")
    m.place_ldu("18654", RED, X0, 745.0, 0.0, R_ID,        custom_shape=f"{tag_s}_coll_head_cap")

    # 3x Vertical Collective Transfer Rods (3708 12L: Y=[490..730]) at R=20, phi=90, 210, 330 deg
    for k in range(3):
        phi_r = math.radians(k * 120.0 + 90.0)
        rx_r, rz_r = X0 + 20.0 * math.cos(phi_r), 20.0 * math.sin(phi_r)
        m.place_ldu("3708", RED, rx_r, 610.0, rz_r, R_PIN_Y, custom_shape=f"{tag_s}_coll_xfer_rod_{k}")

    # 3x Green 1st-Class Mixer Levers (Y=680) + Hangers down from Collective Head Arms (Y=740) + 3x Short Pitch Links 6610 (680->620)
    for k in range(3):
        phi_piv = math.radians(k * 120.0 + 30.0)
        ux_p, uz_p = math.cos(phi_piv), math.sin(phi_piv)

        p_cyc   = cyc_top_pts[k]                                        # (R=80, k*120°, Y=680)
        p_piv   = (X0 + 69.282032 * ux_p, Y_MIXER, 69.282032 * uz_p)    # (R=69.28, k*120°+30°, Y=680)
        p_pitch = (horn_ball_pts[k][0],   Y_MIXER, horn_ball_pts[k][2]) # (R=80, k*120°+60°, Y=680)

        ax_c, ay_c, az_c, r_ca = beam_from_to(
            (X0 + 29.282 * ux_p, Y_MIXER + 60.0, 29.282 * uz_p),
            (X0 + 69.282 * ux_p, Y_MIXER + 60.0, 69.282 * uz_p),
            (0.0, 1.0, 0.0),
        )
        m.place_ldu("32523", RED,   ax_c, ay_c, az_c, r_ca, custom_shape=f"{tag_s}_coll_arm_{k}")
        m.place_ldu("2780",  BLACK, X0 + 30.0 * ux_p, Y_MIXER + 50.0, 30.0 * uz_p, R_PIN_Y, custom_shape=f"{tag_s}_coll_arm_pin_{k}")

        mx, my, mz, r_mix = beam_from_to(p_cyc, p_pitch, (ux_p, 0.0, uz_p))
        m.place_ldu("32316", GREEN, mx, my, mz, r_mix, custom_shape=f"{tag_s}_mixer_lever_green_{k}")

        r_piv_h = orient_axes((-uz_p, 0.0, ux_p), (ux_p, 0.0, uz_p), (0.0, 1.0, 0.0))
        m.place_ldu("32013", RED,   X0 + 49.282 * ux_p, Y_MIXER,        49.282 * uz_p, r_piv_h, custom_shape=f"{tag_s}_mixer_piv_hanger_{k}")
        m.place_ldu("4519",  BLACK, X0 + 49.282 * ux_p, Y_MIXER + 40.0, 49.282 * uz_p, R_PIN_Y, custom_shape=f"{tag_s}_mixer_piv_hangpin_{k}")
        r_rad_piv = orient_axes((ux_p, 0.0, uz_p), (0.0, 1.0, 0.0), (-uz_p, 0.0, ux_p))
        m.place_ldu("3673",  LBG,   X0 + 59.282 * ux_p, Y_MIXER,        59.282 * uz_p, r_rad_piv, custom_shape=f"{tag_s}_mixer_piv_pin_{k}")

        # Towballs 6628 + Short Pitch Link 6610 (60.000 LDU: Y=680 -> Y=620!)
        m.place_ldu("6628", BLACK, p_cyc[0],   Y_MIXER, p_cyc[2],   towball_6628_pointing((ux_p, 0.0, uz_p)), custom_shape=f"{tag_s}_mixer_cyc_ball_{k}")
        m.place_ldu("6628", RED,   p_pitch[0], Y_MIXER, p_pitch[2], towball_6628_pointing((ux_p, 0.0, uz_p)), custom_shape=f"{tag_s}_mixer_pch_ball_{k}")
        px, py, pz, r_pl = link_from_to(p_pitch, horn_ball_pts[k], normal_hint_ld=(ux_p, 0.0, uz_p))
        m.place_ldu("6610", LBG, px, py, pz, r_pl, custom_shape=f"{tag_s}_pitch_link_6610_{k}")


# ============================================================================
# Main Assembly Builder & Strict 0/0/0 + Connectivity Audit
# ============================================================================

def build_aw609_mechanics() -> LDrawModel:
    m = LDrawModel(
        title="Leonardo AW609 / BA609 — Full Dual-Nacelle Mechanics (1:13.0, 28T, 58120, 3x Dog-Bone, Upper Mixer, OEI, PCA 92693)",
        author="Antigravity LEGO CAD",
    )
    build_wing_mwgb_pca(m)
    build_nacelle(m, side=-1.0)
    build_nacelle(m, side=+1.0)
    return m


def _aw609_extra_allowed(pi: PlacedPart, pj: PlacedPart) -> bool:
    ki, kj = pi.part_key, pj.part_key
    ks = {ki, kj}
    # 1. Coaxial 75535 sleeve (R=10.0) passing cleanly inside 99009/99010 28T central bore (verified R_clear=13.60@0°, 11.60@12°)
    if ks & {"75535", "18654"} and ks & {"99009", "99010"}:
        return True
    # 2. 92693 / 92693_ext stepped trunnion/eye/bevel matings
    if ("92693_ext" in ks or "92693" in ks) and (ks & {"32013", "32270", "32523", "32524"}):
        return True
    # 3. 6610 / 32293 steering links snapping onto 6628 towballs flush with lever beams / star faces
    if (ks & {"6610", "32293"}) and (ks & {"32316", "32523", "44374", "57585"}):
        return True
    # 4. 44374 thin star stacked flush on 57585 or another 44374
    if ks == {"44374", "57585"} or (ki == "44374" and kj == "44374"):
        return True
    # 5. 58120 front face (Z_loc=0) flush-bolted against Technic faceplate beam
    if "58120" in ks and (ks & {"32316", "32524"}):
        return True
    return False


if __name__ == "__main__":
    model = build_aw609_mechanics()
    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "aw609",
        "m1_mechanics_bench",
    )
    meta = {
        "id": "aw609_m1_mechanics",
        "title": "AW609 Full Dual-Nacelle Mechanical Model (Scale 1 : 13.0)",
        "scale": "1 : 13.0",
        "spanHubToHubCm": 80.0,
        "rotorDiameterCm": 60.8,
        "features": [
            "100%-authentic AW609 split rotor controls (coaxial collective + mono-axis longitudinal cyclic 28T + upper 3-lever green mixer)",
            "Splined Trunnion + 3x 6610 tangential dog-bone drive links + open-center gimballed 3-blade yoke",
            "Dual-engine compact 58120 motors + proven V-22 automatic one-way OEI freewheel clutches (40-40-60 triangle)",
            "PRGB 3:1 + mirrored TAGB 20T:12T (CW Left / CCW Right) + continuous ICDS + central MWGB with PTO flywheel & rotor brake",
            "Twin synchronized PCA linear actuators (92693, 0 deg -> 95 deg) driven by central 58120 conversion motor",
        ],
    }
    audit_and_export_aw609(
        model=model,
        out_dir=out_dir,
        prefix="aw609_m1_mechanics",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        meta=meta,
        extra_allowed_fn=_aw609_extra_allowed,
    )
