"""V-22 Osprey Complete Aircraft Study V1 (Scale-True 1:17.03 — Full External Aerodynamic Shell Integrated on W1 v5):
  - Inherits 100% of W1 v5 (821 pcs, 0/0/0 CLEAN, 332/332 static load-bearing truss):
      * Angled Covered Wing (+4.76° Dihedral, -6.34° Sweep, 8x 61903 Double-Cardan U-Joints)
      * Dual Option A-Slim Teardrop Nacelles (178->78 LDU, Control+ Large 22169, OEI 40-40-60, PRGB 3:1, 3D EAPS Chin Intake)
      * 67.2 cm Proprotors + 8x8 Blunt Dome Spinners + Fuselage XL Tilt Motor 22172 + MWGB
  - Adds the COMPLETE 1:17.03 External Airframe & Aerodynamic Shell calibrated 1:1 to Osprey1.png:
      1. Wing Trailing-Edge Flaperons (`sub_v1_flaperons.ldr`) — angled +4.76°/-6.34° filling exact open trailing-edge bay
      2. Hollow Cabin Fuselage + Sculpted Side Sponsons + Closed Non-Opening Rear Cargo Ramp (`sub_v1_fusoliera_sponson.ldr`)
      3. Faceted V-22 Cockpit + Sloped Greenhouse Windshield + Rounded Radome & Chin FLIR (`sub_v1_muso_cabina.ldr`)
      4. Tapered Tailboom + Full-Span Horizontal Stabilizer + Twin Swept H-Tail Vertical Fins (`sub_v1_coda_h_tail.ldr`)
      5. Lightweight Tricycle Landing Gear (`sub_v1_carrello.ldr`) standing level on Y = -390 LDU ground line!

Verified 0/0/0 CLEAN (0 voxel collisions, 0 Technic 3D OBB overlaps, 0 Rebrickable catalog issues)
and 100% single-component physical connectivity (0 floating parts).
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from v22.common import (  # noqa: E402
    BLACK,
    DBG,
    LBG,
    TRANS_CLEAR,
    LDrawModel,
    R_BEAM_Z_HY,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    finalize_study,
)
from v22.build_w1_wing_dual_nacelles import (  # noqa: E402
    SUBMODELS as W1_SUBMODELS,
    _conj_ldraw,
    _mat_mul,
    _rot_x_ld,
    _vcross,
    _vnorm,
    audit_physical_connectivity,
    build_w1_wing_dual_nacelles,
    classify_part as w1_classify_part,
    orient_axes,
)


SUBMODELS = list(W1_SUBMODELS) + [
    ("sub_v1_flaperons.ldr",         "Flaperon Alari Posteriori SX/DX (+4,8° Diedro, -6,3° Freccia, cerniere sul bordo d'uscita)"),
    ("sub_v1_fusoliera_sponson.ldr", "Fusoliera Centrale Cava + Sponson Laterali Carenati + Portellone Posteriore Chiuso (non apribile)"),
    ("sub_v1_muso_cabina.ldr",       "Cabina Piloti & Muso Aerodinamico (vetratura inclinata, radome anteriore & torretta FLIR)"),
    ("sub_v1_coda_h_tail.ldr",       "Trave di Coda & Impennaggio a H (stabilizzatore orizzontale + doppia deriva verticale a freccia)"),
    ("sub_v1_carrello.ldr",          "Carrello Triciclo Leggero (anteriore + principale sotto sponson, linea suolo Y=-390)"),
]


def classify_part(p) -> str:
    sec = p.section
    if sec == "Wing Flaperons":
        return "sub_v1_flaperons.ldr"
    if sec == "Fuselage & Sponsons":
        return "sub_v1_fusoliera_sponson.ldr"
    if sec == "Cockpit & Nose":
        return "sub_v1_muso_cabina.ldr"
    if sec == "Tailboom & H-Tail":
        return "sub_v1_coda_h_tail.ldr"
    if sec == "Landing Gear":
        return "sub_v1_carrello.ldr"
    return w1_classify_part(p)


def build_v1_full_osprey() -> LDrawModel:
    # 1. Start from the 100% verified 0/0/0 W1 v5 mechanical + wing + dual-nacelle core!
    m = build_w1_wing_dual_nacelles()
    m.title = "V-22 Osprey Completo V1 (Scala Reale 1:17,03) — Copertura Esterna Integrale su W1 v5"

    # Common orientation matrices (LDraw Y-down, det=+1, verified visually in LeoCAD):
    R_ID          = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))
    R_BEAM_X_HY   = orient_axes(( 0.0,  0.0, -1.0), ( 0.0,  1.0,  0.0), ( 1.0,  0.0,  0.0))
    R_BEAM_Z_HX   = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))
    R_BEAM_Y_HX   = orient_axes(( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0))
    R_BEAM_Y_HZ   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))

    # Flat panel 64782/71709 smooth-side-out matrices (smooth face = -Y_local):
    R_PAN_TOP_X   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))   # smooth UP
    R_PAN_BOT_X   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0))   # smooth DOWN
    R_PAN_TOP_Z   = orient_axes(( 0.0,  0.0,  1.0), ( 0.0,  1.0,  0.0), (-1.0,  0.0,  0.0))   # smooth UP
    R_PAN_BOT_Z   = orient_axes(( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0))   # smooth DOWN
    R_PAN_SIDE_R  = orient_axes(( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0))   # smooth +X Right
    R_PAN_SIDE_L  = orient_axes(( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0))   # smooth -X Left
    R_PAN_VERT_R  = orient_axes(( 0.0, -1.0,  0.0), (-1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0))   # smooth +X Right
    R_PAN_VERT_L  = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))   # smooth -X Left

    # Curved 18944 (arch faces -Y_local):
    R_18944_SIDE_R = orient_axes(( 0.0,  1.0,  0.0), (-1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))  # Z-long, curve +X
    R_18944_SIDE_L = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))  # Z-long, curve -X
    R_18944_LE_X   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))  # X-long, curve -Z
    R_18944_LE_Y   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))  # Y-long, curve -Z

    # Curved 62531 upper fuselage shoulder chines (curve faces UP & OUTWARD):
    R_CHINE_TOP_R  = orient_axes(( 0.0,  1.0,  0.0), (-1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))
    R_CHINE_TOP_L  = orient_axes(( 0.0,  1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0))

    # Tapering fairings 64393/64391 & 64681/64683 forward-tapering (tail -Z_w, curve UP & OUTWARD):
    R_TAPER_FWD    = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0, -1.0))

    # Exact semi-wing frames matching W1 v5 (for Flaperons!):
    X_ROOT_U, Y_ROOT, Z_ROOT = 120.0, 140.0, 0.0
    X_TIP_U,  Y_TIP,  Z_TIP  = 840.0, 200.0, -80.0
    wing_frames = {}
    for s in (-1, 1):
        p0 = (s * X_ROOT_U, Y_ROOT, Z_ROOT)
        p1 = (s * X_TIP_U,  Y_TIP,  Z_TIP)
        v_out = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2])
        e_out = _vnorm(v_out)
        dot_z = e_out[2]
        e_aft = _vnorm((-dot_z * e_out[0], -dot_z * e_out[1], 1.0 - dot_z * e_out[2]))
        e_x = (s * e_out[0], s * e_out[1], s * e_out[2])
        e_y = _vnorm(_vcross(e_aft, e_x))
        e_aft = _vnorm(_vcross(e_x, e_y))
        R_W_ld = _conj_ldraw(orient_axes(e_x, e_y, e_aft))
        wing_frames[s] = (p0, e_out, e_y, e_aft, R_W_ld)

    def place_wing(s: int, part_key: str, color: int, x_out: float, y_loc: float, z_loc: float, R_local, tag: str):
        p0, e_out, e_y, e_aft, R_W_ld = wing_frames[s]
        wx = p0[0] + x_out * e_out[0] + y_loc * e_y[0] + z_loc * e_aft[0]
        wy = p0[1] + x_out * e_out[1] + y_loc * e_y[1] + z_loc * e_aft[1]
        wz = p0[2] + x_out * e_out[2] + y_loc * e_y[2] + z_loc * e_aft[2]
        m.place_ldu(part_key, color, wx, wy, wz, _mat_mul(R_W_ld, R_local), custom_shape=tag)

    # ========================================================================
    # MODULE 1: WING TRAILING-EDGE FLAPERONS (`sub_v1_flaperons.ldr`)
    #   Cleanly behind W1 v5 wing_te_closeout (z_loc=132) & wing_tilt_bearing (x=120, 580)!
    # ========================================================================
    m.next_step("Flaperon Alari Posteriori SX/DX (+4,8° Diedro, -6,3° Freccia)", "Wing Flaperons")
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        # 2 flush 5x11 LBG flaperon segments per wing (x_out=[140..580], z_loc=[152..252], y_loc=+20 -> total wing chord 367 LDU = -1.6%!)
        for x_fl, tag_fl in ((245.0, "inb"), (469.0, "outb")):
            place_wing(s, "64782", LBG, x_fl, 20.0, 202.0, R_PAN_TOP_X, f"v1_flaperon_{tag_fl}_{side}")
        # Hinges @ y_loc=40 (100% clear above wing_tilt_bearing @ y=0 & flaperon @ y=20, x clear of ribs/cover pins!)
        for x_hg in (180.0, 310.0, 420.0, 520.0):
            place_wing(s, "32523", DBG,   x_hg, 40.0, 152.0, R_BEAM_Z_HY, f"v1_flap_hinge_{side}")
            place_wing(s, "2780",  BLACK, x_hg, 30.0, 132.0, R_PIN_Y,     f"v1_flap_pin_{side}")
            place_wing(s, "2780",  BLACK, x_hg, 30.0, 172.0, R_PIN_Y,     f"v1_flap_pin_{side}")

    # ========================================================================
    # MODULE 2: HOLLOW CABIN FUSELAGE + SCULPTED SPONSONS + CLOSED REAR RAMP (`sub_v1_fusoliera_sponson.ldr`)
    # ========================================================================
    m.next_step("Fusoliera Centrale Cava + Sponson Laterali + Portellone Chiuso (non apribile)", "Fuselage & Sponsons")

    # 2A. Hollow Cabin Longerons locked directly to W1 v5 fuse_cross_bar (@ Y=60, Z=-60,+60,+200,+320)!
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        for z_l in (-450.0, -150.0, 150.0, 450.0):
            m.place_ldu("32278", DBG, s * 120.0,   40.0, z_l, R_BEAM_Z_HY, custom_shape=f"v1_fuse_long_up_{side}")
            m.place_ldu("32278", DBG, s * 120.0, -280.0, z_l, R_BEAM_Z_HY, custom_shape=f"v1_fuse_long_lo_{side}")
        for z_sp in (-300.0, 0.0, 360.0):  # pins @ -320/-280, -20/+20, 340/380 (100% clear of 260 & W1 320!)
            m.place_ldu("32316", LBG,   s * 120.0,   20.0, z_sp,        R_BEAM_Z_HY, custom_shape=f"v1_fuse_splice_up_{side}")
            m.place_ldu("32316", LBG,   s * 120.0, -260.0, z_sp,        R_BEAM_Z_HY, custom_shape=f"v1_fuse_splice_lo_{side}")
            for dz_s in (-20.0, 20.0):
                m.place_ldu("2780", BLACK, s * 120.0,   30.0, z_sp + dz_s, R_PIN_Y, custom_shape=f"v1_fuse_pin_{side}")
                m.place_ldu("2780", BLACK, s * 120.0, -270.0, z_sp + dz_s, R_PIN_Y, custom_shape=f"v1_fuse_pin_{side}")
        for z_w1 in (-60.0, 60.0, 200.0, 320.0):
            m.place_ldu("2780", BLACK, s * 120.0, 50.0, z_w1, R_PIN_Y, custom_shape=f"v1_w1_saddle_pin_{side}")

    # 5 Hollow Cabin Ring Bulkheads @ Z = -580, -340, -40, +260, +580!
    for z_bh in (-580.0, -340.0, -40.0, 260.0, 580.0):
        m.place_ldu("32278", DBG, 0.0, -300.0, z_bh, R_BEAM_X_HY, custom_shape="v1_fuse_floor_rib")
        if z_bh < -100.0 or z_bh > 360.0:
            m.place_ldu("32278", LBG, 0.0, 60.0, z_bh, R_BEAM_X_HY, custom_shape="v1_fuse_roof_rib")
        for s in (-1, 1):
            m.place_ldu("32278", LBG,   s * 140.0, -120.0, z_bh, R_BEAM_Y_HX, custom_shape="v1_fuse_side_pillar")
            m.place_ldu("2780",  BLACK, s * 120.0, -290.0, z_bh, R_PIN_Y,     custom_shape="v1_fuse_rib_pin")
            m.place_ldu("2780",  BLACK, s * 130.0, -260.0, z_bh, R_PIN_X,     custom_shape="v1_fuse_rib_pin")
            m.place_ldu("2780",  BLACK, s * 130.0,   20.0, z_bh, R_PIN_X,     custom_shape="v1_fuse_rib_pin")
            if z_bh < -100.0 or z_bh > 360.0:
                m.place_ldu("2780", BLACK, s * 120.0, 50.0, z_bh, R_PIN_Y, custom_shape="v1_fuse_rib_pin")
            m.place_ldu("2780", BLACK, s * 150.0, -40.0, z_bh, R_PIN_X, custom_shape="v1_fuse_skin_pin")
            if z_bh < -100.0:
                m.place_ldu("2780", BLACK, s * 150.0, -200.0, z_bh, R_PIN_X, custom_shape="v1_fuse_skin_pin")

    # 2B. Smooth Glossy Cabin Outer Skin (Upper sides X=±160, Forward lower sides, Belly floor, Dorsal Wing-Root Fairings!)
    for s, r_side, r_chine in ((-1, R_PAN_SIDE_L, R_CHINE_TOP_L), (1, R_PAN_SIDE_R, R_CHINE_TOP_R)):
        side = "L" if s < 0 else "R"
        for z_p in (-460.0, -238.0, -16.0, 206.0, 428.0):
            m.place_ldu("64782", LBG, s * 160.0, -40.0, z_p, r_side, custom_shape=f"v1_fuse_side_hi_{side}")
        # Lower cabin side ONLY forward of sponsons (Z=-460, -238) -> sponsons cleanly enclose Z=[-40..+560]!
        for z_p in (-460.0, -238.0):
            m.place_ldu("64782", DBG, s * 160.0, -190.0, z_p, r_side, custom_shape=f"v1_fuse_side_lo_{side}")
        for z_ch in (-460.0, 420.0):  # 420 clear of dorsal riser pin @ 455!
            m.place_ldu("62531", LBG, s * 150.0, 40.0, z_ch, r_chine, custom_shape=f"v1_fuse_chine_top_{side}")
            m.place_ldu("2780",  BLACK, s * 130.0, 40.0, z_ch, R_PIN_X, custom_shape=f"v1_fuse_skin_pin_{side}")

    # Smooth Cabin Belly Floor (Y=-320, 2x5 rows of 64782 DBG)
    for z_fl in (-460.0, -238.0, -16.0, 206.0, 428.0):
        for sx_b in (-52.0, 52.0):
            m.place_ldu("64782", DBG, sx_b, -320.0, z_fl, R_PAN_BOT_Z, custom_shape="v1_fuse_belly_skin")
    for z_bp in (-580.0, -340.0, -40.0, 260.0, 580.0):
        for sx_p in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, sx_p, -310.0, z_bp, R_PIN_Y, custom_shape="v1_fuse_belly_pin")

    # Cabin Dorsal Roof & Physically-Anchored Forward/Aft Wing-Root Dorsal Ramps!
    for sx_r in (-52.0, 52.0):
        m.place_ldu("64782", LBG, sx_r, 80.0, -470.0, R_PAN_TOP_Z, custom_shape="v1_fuse_roof_fwd")
    for sx_p in (-60.0, 60.0):
        m.place_ldu("2780", BLACK, sx_p, 70.0, -580.0, R_PIN_Y, custom_shape="v1_fuse_roof_pin")
        m.place_ldu("2780", BLACK, sx_p, 70.0, -340.0, R_PIN_Y, custom_shape="v1_fuse_roof_pin")
    Rx_dors_f = _rot_x_ld(20.0)
    Rx_dors_r = _rot_x_ld(-22.0)
    for sx_r in (-52.0, 52.0):
        m.place_ldu("64782", LBG, sx_r, 151.0, -245.0, _mat_mul(Rx_dors_f, R_PAN_TOP_Z), custom_shape="v1_fuse_dorsal_ramp_f")
        m.place_ldu("64782", LBG, sx_r, 151.0,  455.0, _mat_mul(Rx_dors_r, R_PAN_TOP_Z), custom_shape="v1_fuse_dorsal_ramp_r")
    for z_dr in (-245.0, 455.0):
        m.place_ldu("41239", DBG, 0.0, 120.0, z_dr, R_BEAM_X_HY, custom_shape="v1_fuse_dorsal_crossbar")
    for s, r_side in ((-1, R_PAN_SIDE_L), (1, R_PAN_SIDE_R)):
        for z_dr in (-245.0, 455.0):
            m.place_ldu("71709", DBG,   s * 140.0, 115.0, z_dr, r_side,      custom_shape="v1_fuse_dorsal_cheek")
            m.place_ldu("32523", DBG,   s * 120.0,  80.0, z_dr, R_BEAM_Y_HX, custom_shape="v1_fuse_dorsal_riser")
            m.place_ldu("2780",  BLACK, s * 120.0,  50.0, z_dr, R_PIN_Y,     custom_shape="v1_fuse_roof_pin")

    # 2C. SCULPTED SIDE SPONSONS (Zero internal overlaps, 100% pinned!)
    for s, r_18944, f_fwd, f_aft in (
        (-1, R_18944_SIDE_L, "64393", "64681"),
        ( 1, R_18944_SIDE_R, "64681", "64393"),
    ):
        side = "L" if s < 0 else "R"
        for z_sr in (-40.0, 250.0, 540.0):
            m.place_ldu("32524", DBG,   s * 200.0, -280.0, z_sr, R_BEAM_X_HY, custom_shape=f"v1_spon_rib_lo_{side}")
            m.place_ldu("32316", LBG,   s * 210.0, -160.0, z_sr, R_BEAM_X_HY, custom_shape=f"v1_spon_rib_hi_{side}")
            # 5L post @ X=±240 (Y=[-269..-171]) cleanly between lower rib [-289..-271] & upper rib [-169..-151]!
            m.place_ldu("32316", DBG,   s * 240.0, -220.0, z_sr, R_BEAM_Y_HX, custom_shape=f"v1_spon_post_{side}")
            m.place_ldu("2780",  BLACK, s * 140.0, -290.0, z_sr, R_PIN_Y,     custom_shape=f"v1_spon_pin_{side}")
            m.place_ldu("2780",  BLACK, s * 150.0, -160.0, z_sr, R_PIN_X,     custom_shape=f"v1_spon_pin_{side}")
            m.place_ldu("2780",  BLACK, s * 240.0, -270.0, z_sr, R_PIN_Y,     custom_shape=f"v1_spon_pin_{side}")
            m.place_ldu("2780",  BLACK, s * 240.0, -170.0, z_sr, R_PIN_Y,     custom_shape=f"v1_spon_pin_{side}")
        # Longitudinal lower rail @ X=±180, Y=-300 (clear of main gear brace @ ±210!) & mid rail @ X=±260, Y=-220!
        for z_sl in (100.0, 400.0):
            m.place_ldu("32278", DBG, s * 180.0, -300.0, z_sl, R_BEAM_Z_HY, custom_shape=f"v1_spon_rail_{side}")
            m.place_ldu("32278", DBG, s * 260.0, -220.0, z_sl, R_BEAM_Z_HY, custom_shape=f"v1_spon_mid_rail_{side}")
        for z_sr in (-40.0, 250.0, 540.0):
            m.place_ldu("2780", BLACK, s * 180.0, -290.0, z_sr, R_PIN_Y, custom_shape=f"v1_spon_pin_{side}")
            m.place_ldu("2780", BLACK, s * 250.0, -220.0, z_sr, R_PIN_X, custom_shape=f"v1_spon_pin_{side}")
        # Sculpted curved outer sponson walls (2x 18944 DBG @ X=±280, Y=-220) pinned directly into mid rail!
        for z_sw in (110.0, 372.0):
            m.place_ldu("18944", DBG,   s * 280.0, -220.0, z_sw, r_18944, custom_shape=f"v1_spon_outer_curve_{side}")
            m.place_ldu("2780",  BLACK, s * 270.0, -220.0, z_sw, R_PIN_X, custom_shape=f"v1_spon_wall_pin_{side}")
        # Full-length Sponson Top Deck (2x 64782 LBG + 1x 71709 DBG @ X=±212, Y=-140, pinned at X=±180!)
        for z_dk, pk_dk in ((70.0, "64782"), (292.0, "64782"), (474.0, "71709")):
            m.place_ldu(pk_dk, LBG if pk_dk == "64782" else DBG, s * 212.0, -140.0, z_dk, R_PAN_TOP_Z, custom_shape=f"v1_spon_deck_top_{side}")
        for z_sr in (-40.0, 250.0, 540.0):
            m.place_ldu("2780", BLACK, s * 180.0, -150.0, z_sr, R_PIN_Y, custom_shape=f"v1_spon_deck_pin_{side}")
        # Aerodynamic Tapering Front Cone (Z=-62) & Aft Cone (Z=+562) anchored at X=±255 directly into rib_hi & cone!
        m.place_ldu(f_fwd, LBG, s * 252.0, -185.0, -62.0, R_TAPER_FWD, custom_shape=f"v1_spon_cone_fwd_{side}")
        m.place_ldu(f_aft, LBG, s * 252.0, -185.0, 562.0, R_ID,        custom_shape=f"v1_spon_cone_aft_{side}")
        m.place_ldu("2780", BLACK, s * 255.0, -160.0, -46.0, R_PIN_Z, custom_shape=f"v1_spon_cone_pin_{side}")
        m.place_ldu("2780", BLACK, s * 255.0, -160.0, 546.0, R_PIN_Z, custom_shape=f"v1_spon_cone_pin_{side}")

    # 2D. CLOSED NON-OPENING REAR CARGO RAMP & TAPERED AFT FUSELAGE (Z = +600 -> +1180!)
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        for z_tl in (750.0, 1050.0):
            m.place_ldu("32278", DBG, s * 120.0, 40.0, z_tl, R_BEAM_Z_HY, custom_shape=f"v1_tailboom_long_up_{side}")
        for z_sp in (620.0, 920.0):  # pins @ 600/640 & 900/940 -> clear of Z=580 & Z=880 bulkheads!
            m.place_ldu("32316", LBG,   s * 120.0, 20.0, z_sp,        R_BEAM_Z_HY, custom_shape=f"v1_tailboom_splice_{side}")
            for dz_s in (-20.0, 20.0):
                m.place_ldu("2780", BLACK, s * 120.0, 30.0, z_sp + dz_s, R_PIN_Y, custom_shape=f"v1_tailboom_pin_{side}")

    # Aft Tailboom Bulkheads @ Z = +880 & +1160 (exact 2 LDU clearances between belly_rib, post, and roof_rib!)
    for z_tb, y_bot_tb, part_p, y_mid_p in ((880.0, -140.0, "40490", -40.0), (1160.0, -20.0, "32523", 20.0)):
        m.place_ldu("32278", LBG, 0.0, 60.0,     z_tb, R_BEAM_X_HY, custom_shape="v1_tailboom_roof_rib")
        m.place_ldu("41239", DBG, 0.0, y_bot_tb, z_tb, R_BEAM_X_HY, custom_shape="v1_tailboom_belly_rib")
        for s in (-1, 1):
            m.place_ldu(part_p, LBG,   s * 100.0, y_mid_p,          z_tb, R_BEAM_Y_HX, custom_shape="v1_tailboom_post")
            m.place_ldu("2780", BLACK, s * 120.0, 50.0,             z_tb, R_PIN_Y,     custom_shape="v1_tailboom_pin")
            m.place_ldu("2780", BLACK, s * 100.0, 50.0,             z_tb, R_PIN_Y,     custom_shape="v1_tailboom_pin")
            m.place_ldu("2780", BLACK, s * 100.0, y_bot_tb + 10.0,  z_tb, R_PIN_Y,     custom_shape="v1_tailboom_pin")

    # Closed Non-Opening Sloped Cargo Ramp Belly Skin (+24.5° upsweep, clear of Z=580 floor rib!)
    Rx_ramp = _rot_x_ld(24.5)
    for z_r, y_r in ((700.0, -265.0), (908.0, -170.0), (1116.0, -75.0)):
        for sx_r in (-52.0, 52.0):
            m.place_ldu("64782", DBG, sx_r, y_r, z_r, _mat_mul(Rx_ramp, R_PAN_BOT_Z), custom_shape="v1_closed_rear_ramp")
    # Smooth Tailboom Dorsal Roof (64782 @ 690, 912 + 71709 @ 1094)
    for z_tr, pk_tr in ((690.0, "64782"), (912.0, "64782"), (1094.0, "71709")):
        for sx_r in (-52.0, 52.0):
            m.place_ldu(pk_tr, LBG if pk_tr == "64782" else DBG, sx_r, 80.0, z_tr, R_PAN_TOP_Z, custom_shape="v1_tailboom_roof_skin")
    # Smooth Tailboom Side Walls & Angled Ramp Side Skirts (all clear of Z=580 pillar & pinned to pillars/ribs!)
    for s, r_side in ((-1, R_PAN_SIDE_L), (1, R_PAN_SIDE_R)):
        side = "L" if s < 0 else "R"
        for z_ts, pk_ts in ((700.0, "64782"), (922.0, "64782"), (1104.0, "71709")):
            m.place_ldu(pk_ts, LBG if pk_ts == "64782" else DBG, s * 145.0, -10.0, z_ts, r_side, custom_shape=f"v1_tailboom_side_hi_{side}")
        m.place_ldu("64782", DBG, s * 145.0, -165.0, 725.0, _mat_mul(Rx_ramp, r_side), custom_shape=f"v1_tailboom_side_ramp_{side}")
        m.place_ldu("71709", DBG, s * 145.0, -118.0, 925.0, _mat_mul(Rx_ramp, r_side), custom_shape=f"v1_tailboom_side_ramp_{side}")
        m.place_ldu("2780", BLACK, s * 140.0, -165.0, 595.0, R_PIN_Z, custom_shape=f"v1_tailboom_ramp_pin_{side}")
        m.place_ldu("2780", BLACK, s * 130.0, -140.0, 880.0, R_PIN_X, custom_shape=f"v1_tailboom_ramp_pin_{side}")
        for z_p in (880.0, 1160.0):
            m.place_ldu("2780", BLACK, s * 135.0,  0.0, z_p, R_PIN_X, custom_shape=f"v1_tailboom_pin_{side}")
            m.place_ldu("2780", BLACK, s *  60.0, 70.0, z_p, R_PIN_Y, custom_shape=f"v1_tailboom_pin_{side}")

    # ========================================================================
    # MODULE 3: FACETED V-22 COCKPIT & AERODYNAMIC NOSE CONE (`sub_v1_muso_cabina.ldr`)
    # ========================================================================
    m.next_step("Cabina Piloti & Muso Aerodinamico (vetratura inclinata 38°, radome & FLIR)", "Cockpit & Nose")

    # Forward Cockpit Keel Frame (Z=-580 -> -980)
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        m.place_ldu("32278", DBG,   s * 80.0, -280.0, -730.0, R_BEAM_Z_HY, custom_shape=f"v1_nose_keel_{side}")
        m.place_ldu("32524", DBG,   s * 40.0, -260.0, -900.0, R_BEAM_Z_HY, custom_shape=f"v1_nose_keel_tip_{side}")
        m.place_ldu("2780",  BLACK, s * 80.0, -290.0, -580.0, R_PIN_Y,     custom_shape=f"v1_nose_pin_{side}")
        m.place_ldu("2780",  BLACK, s * 60.0, -270.0, -860.0, R_PIN_X,     custom_shape=f"v1_nose_pin_{side}")
    # Cockpit Bulkhead @ Z=-760 & Nose Radome Bulkhead @ Z=-960
    m.place_ldu("41239", DBG,   0.0, -260.0, -760.0, R_BEAM_X_HY, custom_shape="v1_cockpit_bulkhead_lo")
    m.place_ldu("32525", BLACK, 0.0, -100.0, -860.0, R_BEAM_X_HY, custom_shape="v1_cockpit_glareshield")
    m.place_ldu("32316", DBG,   0.0, -180.0, -960.0, R_BEAM_X_HY, custom_shape="v1_nose_radome_ring")
    for s in (-1, 1):
        m.place_ldu("32524", BLACK, s * 100.0, -180.0, -740.0, R_BEAM_Y_HX, custom_shape="v1_cockpit_post")
        m.place_ldu("32523", DBG,   s *  40.0, -220.0, -940.0, R_BEAM_Y_HX, custom_shape="v1_nose_post")
        m.place_ldu("2780",  BLACK, s *  80.0, -270.0, -760.0, R_PIN_Y,     custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 100.0, -250.0, -750.0, R_PIN_Z,     custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s *  40.0, -250.0, -940.0, R_PIN_Y,     custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s *  40.0, -190.0, -950.0, R_PIN_Z,     custom_shape="v1_nose_pin")

    # Signature 38° Sloped V-22 Greenhouse Windshield Frame (BLACK pillars + Trans-Clear 3823 glazing smooth face forward!)
    Rx_ws = _rot_x_ld(-38.0)
    for x_mull in (-100.0, 0.0, 100.0):
        m.place_ldu("32525", BLACK, x_mull, -20.0, -775.0, _mat_mul(Rx_ws, R_BEAM_Y_HZ), custom_shape="v1_windshield_pillar")
    for x_gl in (-50.0, 50.0):
        m.place_ldu("3823", TRANS_CLEAR, x_gl,  10.0, -750.0, R_ID, custom_shape="v1_windshield_glass_hi")
        m.place_ldu("3823", TRANS_CLEAR, x_gl, -55.0, -810.0, R_ID, custom_shape="v1_windshield_glass_lo")
    # Cockpit Roof Brow Bar & Rails
    m.place_ldu("32525", BLACK, 0.0, 60.0, -690.0, R_BEAM_X_HY, custom_shape="v1_windshield_brow")
    for s in (-1, 1):
        m.place_ldu("32524", LBG,   s * 80.0, 40.0, -640.0, R_BEAM_Z_HY, custom_shape="v1_cockpit_roof_rail")
        m.place_ldu("2780",  BLACK, s * 80.0, 50.0, -580.0, R_PIN_Y,     custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 80.0, 50.0, -690.0, R_PIN_Y,     custom_shape="v1_nose_pin")
    m.place_ldu("64782", LBG, 0.0, 80.0, -635.0, R_PAN_TOP_X, custom_shape="v1_cockpit_roof_cap")

    # Tapered Nose Glare Hood + Enclosed Cockpit Side Cheeks + Smooth Forward-Tapering Nose Fairings + Radome + FLIR!
    Rx_hood = _rot_x_ld(-18.0)
    m.place_ldu("71709", DBG,   0.0, -114.0, -892.0, _mat_mul(Rx_hood, R_PAN_TOP_X), custom_shape="v1_nose_hood")
    m.place_ldu("2780",  BLACK, 0.0, -108.0, -865.0, R_PIN_Y,                        custom_shape="v1_nose_pin")
    # Enclosed Cockpit Side Walls (Z=-590..-730, pinned cleanly to Z=-580 bulkhead & cockpit posts!)
    for s, r_side in ((-1, R_PAN_SIDE_L), (1, R_PAN_SIDE_R)):
        side = "L" if s < 0 else "R"
        m.place_ldu("71709", DBG,   s * 145.0, -140.0, -662.0, r_side, custom_shape=f"v1_cockpit_side_hi_{side}")
        m.place_ldu("71709", DBG,   s * 145.0, -205.0, -662.0, r_side, custom_shape=f"v1_cockpit_side_lo_{side}")
        m.place_ldu("2780",  BLACK, s * 140.0, -140.0, -595.0, R_PIN_Z, custom_shape=f"v1_cockpit_side_pin_{side}")
        m.place_ldu("2780",  BLACK, s * 140.0, -220.0, -595.0, R_PIN_Z, custom_shape=f"v1_cockpit_side_pin_{side}")
    # Forward-Tapering Nose Cheeks (64393/64681 upper + 64391/64683 lower chin tapering smoothly to radome!)
    m.place_ldu("64393", LBG, -125.0, -165.0, -745.0, R_TAPER_FWD, custom_shape="v1_nose_cheek_L")
    m.place_ldu("64681", LBG,  125.0, -165.0, -745.0, R_TAPER_FWD, custom_shape="v1_nose_cheek_R")
    m.place_ldu("64391", DBG, -140.0, -245.0, -775.0, R_TAPER_FWD, custom_shape="v1_nose_chin_L")
    m.place_ldu("64683", DBG,  140.0, -245.0, -775.0, R_TAPER_FWD, custom_shape="v1_nose_chin_R")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 115.0, -170.0, -740.0, R_PIN_X, custom_shape="v1_nose_pin")
    # Nose Underbelly Panel (pinned directly to cockpit bulkhead @ Z=-760!)
    Rx_chin_b = _rot_x_ld(-8.0)
    m.place_ldu("71709", DBG,   0.0, -305.0, -715.0, _mat_mul(Rx_chin_b, R_PAN_BOT_Z), custom_shape="v1_nose_belly")
    m.place_ldu("2780",  BLACK, 0.0, -280.0, -760.0, R_PIN_Y,                          custom_shape="v1_nose_belly_pin")
    # Rounded Nose Radome Tip pointing FORWARD (-Z -> reaches Z = -1044 LDU, 4 LDU clear of radome ring!)
    R_RADOME_FWD = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    m.place_ldu("3705",   BLACK, 0.0, -180.0, -982.0, R_PIN_Z,      custom_shape="v1_nose_radome_axle")
    m.place_ldu("44375b", DBG,   0.0, -180.0, -988.0, R_RADOME_FWD, custom_shape="v1_nose_radome_dish6")
    m.place_ldu("86500",  BLACK, 0.0, -180.0, -1004.0, R_RADOME_FWD, custom_shape="v1_nose_radome_dome4")
    # Iconic V-22 Chin FLIR Sensor Turret anchored directly under nose keel @ Z=-940!
    m.place_ldu("32523", DBG,   0.0, -270.0, -940.0, R_BEAM_X_HY, custom_shape="v1_nose_flir_mount")
    m.place_ldu("6222",  BLACK, 0.0, -280.0, -940.0, R_ID,        custom_shape="v1_nose_flir_cyl")
    m.place_ldu("86500", BLACK, 0.0, -304.0, -940.0, orient_axes((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)), custom_shape="v1_nose_flir_dome")

    # ========================================================================
    # MODULE 4: FULL-SPAN HORIZONTAL STABILIZER & TWIN SWEPT H-TAIL VERTICAL FINS (`sub_v1_coda_h_tail.ldr`)
    # ========================================================================
    m.next_step("Impennaggio a H (Stabilizzatore Orizzontale 770 LDU + Doppia Deriva Verticale a Freccia)", "Tailboom & H-Tail")

    # 4A. Full-Span Horizontal Stabilizer Internal Spars (Z=+1240 & Z=+1400, Y=+50, X=[-369..+369]!)
    for z_hs in (1240.0, 1400.0):
        m.place_ldu("32278", DBG, 0.0, 50.0, z_hs, R_BEAM_X_HY, custom_shape="v1_htail_spar_ctr")
        for s in (-1, 1):
            m.place_ldu("32525", DBG,   s * 260.0, 50.0, z_hs, R_BEAM_X_HY, custom_shape="v1_htail_spar_out")
            m.place_ldu("32316", LBG,   s * 180.0, 30.0, z_hs, R_BEAM_X_HY, custom_shape="v1_htail_splice")
            m.place_ldu("2780",  BLACK, s * 140.0, 40.0, z_hs, R_PIN_Y,     custom_shape="v1_htail_pin")
            m.place_ldu("2780",  BLACK, s * 180.0, 40.0, z_hs, R_PIN_Y,     custom_shape="v1_htail_pin")
    # Lock Horizontal Stabilizer Spars rigidly to Tailboom Longerons (X=±120, Y=20)
    for s in (-1, 1):
        m.place_ldu("32278", DBG,   s * 120.0, 20.0, 1290.0, R_BEAM_Z_HY, custom_shape="v1_htail_root_tie")
        m.place_ldu("2780",  BLACK, s * 120.0, 30.0, 1180.0, R_PIN_Y,     custom_shape="v1_htail_pin")
        m.place_ldu("2780",  BLACK, s * 120.0, 35.0, 1240.0, R_PIN_Y,     custom_shape="v1_htail_pin")
        m.place_ldu("2780",  BLACK, s * 120.0, 35.0, 1400.0, R_PIN_Y,     custom_shape="v1_htail_pin")

    # Horizontal Stabilizer Smooth Skin (Top @ Y=72, Bottom @ Y=10 clear below Y=30 bot_rib, LE @ X=±265, Z=1202!)
    for x_hs in (-250.0, 0.0, 250.0):
        m.place_ldu("64782", LBG, x_hs, 72.0, 1265.0, R_PAN_TOP_X, custom_shape="v1_htail_skin_top_f")
        m.place_ldu("64782", LBG, x_hs, 72.0, 1375.0, R_PAN_TOP_X, custom_shape="v1_htail_skin_top_r")
        m.place_ldu("64782", DBG, x_hs, 10.0, 1320.0, R_PAN_BOT_X, custom_shape="v1_htail_skin_bot")
    for s in (-1, 1):
        m.place_ldu("18944", DBG,   s * 265.0, 50.0, 1202.0, R_18944_LE_X, custom_shape="v1_htail_le_curve")
        m.place_ldu("32524", DBG,   s * 260.0, 30.0, 1320.0, R_BEAM_Z_HY,  custom_shape="v1_htail_bot_rib")
        m.place_ldu("2780",  BLACK, s * 260.0, 40.0, 1260.0, R_PIN_Y,      custom_shape="v1_htail_pin")
        m.place_ldu("2780",  BLACK, s * 260.0, 40.0, 1380.0, R_PIN_Y,      custom_shape="v1_htail_pin")
    for x_hp in (-300.0, -80.0, 80.0, 300.0):
        m.place_ldu("2780", BLACK, x_hp, 60.0, 1240.0, R_PIN_Y, custom_shape="v1_htail_pin")
        m.place_ldu("2780", BLACK, x_hp, 60.0, 1400.0, R_PIN_Y, custom_shape="v1_htail_pin")

    # 4B. TWIN VERTICAL H-TAIL FINS (X = ±390 LDU, Y = [-90..+420], -18° Rearward-Swept Curved LE hugging fin!)
    Rx_fin_le = _rot_x_ld(-18.0)  # tilts UP (-Y_ld) cleanly AFT (+Z) hugging the V-22 fin silhouette!
    for s, r_vpan in ((-1, R_PAN_VERT_L), (1, R_PAN_VERT_R)):
        side = "L" if s < 0 else "R"
        xf = s * 390.0
        m.place_ldu("32278", DBG, xf,  90.0, 1360.0, R_BEAM_Y_HX, custom_shape=f"v1_fin_spar_lo_{side}")
        m.place_ldu("32525", DBG, xf, 310.0, 1420.0, R_BEAM_Y_HX, custom_shape=f"v1_fin_spar_hi_{side}")
        m.place_ldu("32278", DBG, xf, 260.0, 1500.0, R_BEAM_Y_HX, custom_shape=f"v1_fin_spar_te_{side}")
        # Horizontal fin ribs (@ Y=70, Y=220, Y=400)
        for y_fr, z_fr in ((70.0, 1322.0), (220.0, 1420.0), (400.0, 1470.0)):
            part_fr = "32525" if y_fr == 70.0 else ("32524" if y_fr == 220.0 else "32316")
            m.place_ldu(part_fr, LBG, xf - s * 20.0, y_fr, z_fr, R_BEAM_Z_HX, custom_shape=f"v1_fin_rib_{side}")
        for z_fp in (1240.0, 1400.0):
            m.place_ldu("2780", BLACK, xf - s * 20.0, 60.0, z_fp, R_PIN_Y, custom_shape=f"v1_fin_root_pin_{side}")
        m.place_ldu("2780", BLACK, xf - s * 10.0,  70.0, 1360.0, R_PIN_X, custom_shape=f"v1_fin_pin_{side}")
        m.place_ldu("2780", BLACK, xf - s * 10.0, 220.0, 1360.0, R_PIN_X, custom_shape=f"v1_fin_pin_{side}")
        m.place_ldu("2780", BLACK, xf - s * 10.0, 220.0, 1420.0, R_PIN_X, custom_shape=f"v1_fin_pin_{side}")
        m.place_ldu("2780", BLACK, xf - s * 10.0, 220.0, 1500.0, R_PIN_X, custom_shape=f"v1_fin_pin_{side}")
        m.place_ldu("2780", BLACK, xf - s * 10.0, 400.0, 1420.0, R_PIN_X, custom_shape=f"v1_fin_pin_{side}")
        m.place_ldu("2780", BLACK, xf - s * 10.0, 400.0, 1500.0, R_PIN_X, custom_shape=f"v1_fin_pin_{side}")
        # Smooth Glossy Fin Aerodynamic Skins + Rearward-Swept Curved LE (hugged cleanly against fin!)
        m.place_ldu("64782", LBG, xf + s * 20.0, 160.0, 1370.0, r_vpan, custom_shape=f"v1_fin_skin_lo_f_{side}")
        m.place_ldu("64782", LBG, xf + s * 20.0, 160.0, 1480.0, r_vpan, custom_shape=f"v1_fin_skin_lo_r_{side}")
        m.place_ldu("71709", DBG, xf + s * 20.0, 345.0, 1480.0, r_vpan, custom_shape=f"v1_fin_skin_hi_{side}")
        m.place_ldu("71709", DBG, xf + s * 20.0, -20.0, 1410.0, r_vpan, custom_shape=f"v1_fin_ventral_{side}")
        m.place_ldu("18944", DBG, xf, 240.0, 1295.0, _mat_mul(Rx_fin_le, R_18944_LE_Y), custom_shape=f"v1_fin_le_swept_{side}")
        m.place_ldu("2780",  BLACK, xf - s * 20.0, 120.0, 1260.0, R_PIN_Y, custom_shape=f"v1_fin_le_pin_{side}")
        for y_sp in (100.0, 220.0, 360.0):
            m.place_ldu("2780", BLACK, xf + s * 10.0, y_sp, 1480.0, R_PIN_X, custom_shape=f"v1_fin_skin_pin_{side}")

    # ========================================================================
    # MODULE 5: LIGHTWEIGHT TRICYCLE LANDING GEAR (`sub_v1_carrello.ldr`, Ground Line Y = -390 LDU!)
    # ========================================================================
    m.next_step("Carrello Triciclo Leggero (linea suolo Y=-390 LDU: anteriore + principale sotto sponson)", "Landing Gear")

    R_WHEEL_X = orient_axes((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    # 5A. Nose Twin-Wheel Gear @ Z=-840, X=0 anchored rigidly to nose_keel_tip via 5L crossbeam!
    m.place_ldu("32316", DBG,   0.0, -280.0, -840.0, R_BEAM_X_HY, custom_shape="v1_nose_gear_crossbeam")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 40.0, -270.0, -840.0, R_PIN_Y, custom_shape="v1_nose_gear_pin")
    m.place_ldu("2780",  BLACK, 0.0, -290.0, -840.0, R_PIN_Y,     custom_shape="v1_nose_gear_pin")
    m.place_ldu("32523", DBG,   0.0, -325.0, -840.0, R_BEAM_Y_HX, custom_shape="v1_nose_gear_strut")
    m.place_ldu("3705",  BLACK, 0.0, -350.0, -840.0, R_PIN_X,     custom_shape="v1_nose_gear_axle")
    m.place_ldu("6222",  BLACK, -12.0, -350.0, -840.0, R_WHEEL_X, custom_shape="v1_nose_wheel")
    m.place_ldu("6222",  BLACK,  36.0, -350.0, -840.0, R_WHEEL_X, custom_shape="v1_nose_wheel")
    # 5B. Main Twin-Wheel Gear under Sponsons @ Z=+80, X=±210 (3L strut @ Y=-340 cleanly below Y=-300 brace!)
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        xm = s * 210.0
        m.place_ldu("32523", DBG,   xm, -340.0,  80.0, R_BEAM_Y_HX, custom_shape=f"v1_main_gear_strut_{side}")
        m.place_ldu("3705",  BLACK, xm, -350.0,  80.0, R_PIN_X,     custom_shape=f"v1_main_gear_axle_{side}")
        m.place_ldu("6222",  BLACK, xm - 12.0, -350.0, 80.0, R_WHEEL_X, custom_shape=f"v1_main_wheel_{side}")
        m.place_ldu("6222",  BLACK, xm + 36.0, -350.0, 80.0, R_WHEEL_X, custom_shape=f"v1_main_wheel_{side}")
        m.place_ldu("32524", DBG,   xm, -300.0,  20.0, R_BEAM_Z_HY, custom_shape=f"v1_main_gear_brace_{side}")
        m.place_ldu("2780",  BLACK, xm, -290.0, -40.0, R_PIN_Y,     custom_shape=f"v1_main_gear_pin_{side}")
        m.place_ldu("2780",  BLACK, xm, -310.0,  80.0, R_PIN_Y,     custom_shape=f"v1_main_gear_pin_{side}")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build Complete V-22 Osprey V1 (Scale 1:17.03, Full External Shell on W1 v5).")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "v1_full_osprey"))
    args = parser.parse_args()

    model = build_v1_full_osprey()
    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")
    for fl in floating[:30]:
        print("  FLOATING:", fl)

    owc_theta_rad = math.asin(math.sqrt(700.0) / 40.0)
    meta = {
        "id": "v1",
        "title": "V-22 Osprey Completo V1 (Scala Reale 1:17,03) — Copertura Esterna Integrale su Meccanica W1 v5",
        "subtitle": "Fusoliera cava + Sponson + Portellone chiuso + Cabina/Muso + Coda ad H + Flaperon + Carrello su meccanica W1 v5",
        "scale": "Scala Reale 1:17,03 (151,2 × 104,8 × 43,0 cm · Ala 83,2 cm)",
        "exclusions": [
            "Velivolo completo in scala uniforme 1:17,03 allineato 1:1 su Osprey1.png (portellone posteriore chiuso non apribile)",
            "Integra 100% della meccanica portante W1 v5 (cardani 61903, ralle 60T, OEI 40-40-60, PRGB 3:1, 3D EAPS)",
        ],
        "pivotY": 200.0,
        "pivotZ": -80.0,
        "rootY": 140.0,
        "rootZ": 0.0,
        "wormY": 200.0,
        "wormZ": 10.0,
        "syncY": 140.0,
        "syncZ": 110.0,
        "syncTipY": 200.0,
        "syncTipZ": 30.0,
        "ttX": 900.0,
        "nacX": 1040.0,
        "wingDX": 720.0,
        "rotorZ": -40.0,
        "engZ": -140.0,
        "idlerDX": round(40.0 * math.sin(owc_theta_rad), 3),
        "idlerZ": -110.0,
        "owcOutDeg": 16.6,
        "brakeY": 180.0,
        "brakeZ": 40.0,
    }
    finalize_study(
        study_id="v22_v1",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_v1_full_osprey",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={
            "sub_w1_copertura_ala",
            "sub_w1_carenatura_nacella_sx",
            "sub_w1_carenatura_nacella_dx",
            "sub_v1_fusoliera_sponson",
            "sub_v1_muso_cabina",
        },
        meta=meta,
    )
    if floating:
        raise SystemExit(f"ERROR: {len(floating)} floating/disconnected parts detected!")


if __name__ == "__main__":
    main()
