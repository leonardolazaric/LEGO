"""V-22 Osprey Complete Aircraft Study V1 v2 (Scale-True 1:17.03 — Solid Closed-Shell Airframe & 100% Real-Joint Verified):
  - Inherits 100% of W1 v6 (971 pcs, 0/0/0 CLEAN, 971/971 in ONE real-joint mechanical chain, 0 floating, 0 under-constrained panels):
      * Angled Covered Wing (+4.76° Dihedral, -6.34° Sweep, 8x 61903 Double-Cardan U-Joints, exact odd-10 laminated spars)
      * Dual Option A-Slim Teardrop Nacelles (178->78 LDU, Control+ Large 22169, OEI 40-40-60, PRGB 3:1, 3D EAPS Chin Intake)
      * 67.2 cm Proprotors double-pinned to 44374 vertical sockets + 8x8 Blunt Dome Spinners + XL Tilt Motor 22172 + MWGB
  - Adds the COMPLETE, SOLID, GAP-FREE 1:17.03 External Airframe calibrated 1:1 to Osprey1.png:
      1. Wing Trailing-Edge Flaperons (`sub_v1_flaperons.ldr`) — flush 64782 LBG flaperons double-pinned to wing_te_closeout
      2. Closed-Shell Cabin Fuselage + Complete Sponsons + Closed Non-Opening Rear Cargo Ramp (`sub_v1_fusoliera_sponson.ldr`):
          * Zero-gap stacked cabin walls (Y=+50 down to Y=-310, 2 LDU flush seams, pinned edge-to-edge & into every ring bulkhead)
          * Continuous stepped/enclosed dorsal spine & wing-root fairing (zero open bays around XL tilt motor!)
          * Closed top, outer wall, bottom belly, and front/aft tapered cones on BOTH sponsons
          * Exact Pythagorean +23.7° closed non-opening rear cargo ramp (36-stud stringers pinned at Z=500 & Z=1160) + solid stepped side walls
      3. Enclosed Faceted V-22 Cockpit & Sleek Nose (`sub_v1_muso_cabina.ldr`):
          * Real System stud-clutched 3823 Trans-Clear windscreens mounted on 3702 Technic bricks + 3020 plates!
          * Closed cockpit side walls, glare hood, tapering nose cheeks, closed belly, solid radome collar & axled FLIR turret
      4. Blueprint-Exact H-Tail (`sub_v1_coda_h_tail.ldr`, shifted +60 LDU aft to match Osprey1.png Z=1480/1595!):
          * Closed top & bottom horizontal stabilizer skins + double-end-pinned 18944 leading edge
          * Double-sided smooth vertical fins (outer + inner skins locked through internal spars with 3L blue pins!) + solid pinned swept LE + ventral sub-fin
      5. Blueprint-Exact Tricycle Landing Gear (`sub_v1_carrello.ldr`, Nose @ Z=-880, Main @ Z=+140 under mid-sponson, Ground Y=-390 LDU)

Verified 0/0/0 CLEAN (0 voxel collisions, 0 Technic 3D OBB overlaps, 0 Rebrickable catalog issues)
AND 100% STRICT REAL-JOINT MECHANICAL CONNECTIVITY (`audit_mechanical_joints`: N/N in ONE chain, 0 floating, 0 zero-joint, 0 panels < 2 pins).
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from v22.common import (  # noqa: E402
    BLACK,
    BLUE,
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
from v22.joint_audit import audit_mechanical_joints, print_joint_report  # noqa: E402


SUBMODELS = list(W1_SUBMODELS) + [
    ("sub_v1_flaperons.ldr",         "Flaperon Alari Posteriori SX/DX (+4,8° Diedro, -6,3° Freccia, doppia cerniera sul bordo d'uscita)"),
    ("sub_v1_fusoliera_sponson.ldr", "Fusoliera Chiusa Senza Buchi + Dorso Continuo + Sponson Chiusi + Portellone Posteriore Chiuso (non apribile)"),
    ("sub_v1_muso_cabina.ldr",       "Cabina Piloti & Muso Chiuso (vetri 3823 su stud reali 3702/3020, guance, radome & FLIR)"),
    ("sub_v1_coda_h_tail.ldr",       "Trave di Coda & Impennaggio a H (allineato Osprey1.png Z=1480/1595, derive chiuse su entrambi i lati)"),
    ("sub_v1_carrello.ldr",          "Carrello Triciclo Leggero (anteriore Z=-880 + principale Z=+140 sotto sponson, linea suolo Y=-390)"),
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
    # 1. Start from the 100% verified 0/0/0 & 971/971 real-joint-certified W1 v6 core!
    m = build_w1_wing_dual_nacelles()
    m.title = "V-22 Osprey Completo V1 v5 (Scala 1:17,03) — Ibrido Mattoncini Classici + Cunei Doppio-Curvi + Tile Lisci"

    # Standard det=+1 orientation matrices (LDraw Y-down):
    R_ID          = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))
    R_BEAM_X_HY   = orient_axes(( 0.0,  0.0, -1.0), ( 0.0,  1.0,  0.0), ( 1.0,  0.0,  0.0))
    R_BEAM_X_HZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0))
    R_BEAM_Z_HX   = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))
    R_BEAM_Y_HX   = orient_axes(( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0))
    R_BEAM_Y_HZ   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))

    # 48989 90-degree cross-block matrices:
    # Local 48989: center peghole (0,0,0) along Z; end pegholes (0,±20,0) along X.
    # R_48989_CY_EZ_HX: center hole (0,0,0) along Y; end holes at (0,0,±20) along X!
    R_48989_CY_EZ_HX = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))
    # R_48989_CY_EX_HZ: center hole (0,0,0) along Y; end holes at (±20,0,0) along Z!
    R_48989_CY_EX_HZ = orient_axes(( 0.0,  0.0, -1.0), ( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0))
    # R_48989_CX_EY_HZ: center hole (0,0,0) along X; end holes at (0,±20,0) along Z!
    R_48989_CX_EY_HZ = orient_axes(( 0.0,  0.0,  1.0), ( 0.0,  1.0,  0.0), (-1.0,  0.0,  0.0))

    # Flat panel 64782 / 71709 smooth-side-out matrices (smooth face = -Y_local):
    R_PAN_TOP_X   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))   # X-long, smooth UP
    R_PAN_BOT_X   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0))   # X-long, smooth DOWN
    R_PAN_TOP_Z   = orient_axes(( 0.0,  0.0,  1.0), ( 0.0,  1.0,  0.0), (-1.0,  0.0,  0.0))   # Z-long, smooth UP
    R_PAN_BOT_Z   = orient_axes(( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0))   # Z-long, smooth DOWN
    R_PAN_SIDE_R  = orient_axes(( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0))   # Z-long, smooth +X Right
    R_PAN_SIDE_L  = orient_axes(( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0))   # Z-long, smooth -X Left
    R_PAN_VERT_R  = orient_axes(( 0.0, -1.0,  0.0), (-1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0))   # Y-long, smooth +X Right
    R_PAN_VERT_L  = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))   # Y-long, smooth -X Left
    R_PAN_FWD_X   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))   # X-long, smooth -Z Forward
    R_PAN_AFT_X   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0), ( 0.0,  1.0,  0.0))   # X-long, smooth +Z Aft

    # Curved 18944 (arch faces -Y_local; real end pegholes at (-10, 0, ±120) along X_local):
    R_18944_LE_X  = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))   # X-long, curve -Z, Y-holes at x±120!

    # Exact semi-wing frames matching W1 v7 (for Flaperons!):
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
    #   Exact odd-10 grid: hinge brackets under tilt_sync_wing_axle -> rear hinge spar @ z=160 -> flaperons @ z=200!
    # ========================================================================
    m.next_step("Flaperon Alari Posteriori SX/DX (+4,8° Diedro, -6,3° Freccia)", "Wing Flaperons")
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        # 2 flush 5x11 LBG flaperons per semi-wing: x_fl=250 [141..359] & x_fl=470 [361..579] (2 LDU flush seam!)
        for x_fl, x_sp, pk_sp, tag_fl in ((250.0, 250.0, "32525", "inb"), (470.0, 470.0, "40490", "outb")):
            place_wing(s, "64782", LBG, x_fl, 20.0, 200.0, R_PAN_TOP_X, f"v1_flaperon_{tag_fl}_{side}")
            place_wing(s, pk_sp,   DBG, x_sp,  0.0, 160.0, R_BEAM_X_HY, f"v1_flap_spar_{tag_fl}_{side}")
        # 4 under-axle hinge brackets (y=-20 -> 5 LDU below tilt_sync_wing_axle!) pinned to wing_bot_aft @ z=100 & flap_spar @ z=160!
        for x_bk in (150.0, 290.0, 430.0, 490.0):
            place_wing(s, "32316", DBG,   x_bk, -20.0, 140.0, R_BEAM_Z_HY, f"v1_flap_hinge_{side}")
            place_wing(s, "2780",  BLACK, x_bk, -30.0, 100.0, R_PIN_Y,     f"v1_flap_pin_{side}")
            place_wing(s, "2780",  BLACK, x_bk, -10.0, 160.0, R_PIN_Y,     f"v1_flap_pin_{side}")
        # 4 upper hinge pins locking flap_spar (y=0, z=160) cleanly into flaperons (y=+20, z=160)!
        for x_hg in (170.0, 330.0, 390.0, 550.0):
            place_wing(s, "2780",  BLACK, x_hg,  10.0, 160.0, R_PIN_Y,     f"v1_flap_pin_{side}")

    # ========================================================================
    # MODULE 2: SOLID CLOSED-SHELL CABIN + CONTINUOUS DORSAL SPINE + CLOSED SPONSONS + CLOSED REAR RAMP
    #   ALL beams, bulkheads, 48989 90-deg blocks, and skin panels on EXACT EVEN-20 GRID!
    # ========================================================================
    m.next_step("Fusoliera Chiusa Senza Buchi + Dorso Continuo + Sponson Chiusi + Portellone Chiuso", "Fuselage & Sponsons")

    # 2A. Cabin Upper (Y=+40) & Lower (Y=-280) Longerons @ X=±120 (Z=-560..+540) locked directly to W1 fuse_cross_bar (Y=+60)!
    # Lengths chosen so splices sit at Z=-260, +20, +240 — 100% DISJOINT from ALL 6 bulkheads (-540,-320,-100,+120,+340,+500)!
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        for z_l, pk_l in ((-420.0, "32278"), (-120.0, "32278"), (140.0, "32525"), (400.0, "32278")):
            m.place_ldu(pk_l, DBG, s * 120.0,   40.0, z_l, R_BEAM_Z_HY, custom_shape=f"v1_fuse_long_up_{side}")
            m.place_ldu(pk_l, DBG, s * 120.0, -280.0, z_l, R_BEAM_Z_HY, custom_shape=f"v1_fuse_long_lo_{side}")
        for z_sp, z_p1, z_p2 in ((-260.0, -280.0, -240.0), (20.0, 0.0, 40.0), (240.0, 220.0, 260.0)):
            m.place_ldu("32523", LBG,   s * 120.0,   20.0, z_sp, R_BEAM_Z_HY, custom_shape=f"v1_fuse_splice_up_{side}")
            m.place_ldu("32523", LBG,   s * 120.0, -260.0, z_sp, R_BEAM_Z_HY, custom_shape=f"v1_fuse_splice_lo_{side}")
            for zp in (z_p1, z_p2):
                m.place_ldu("2780", BLACK, s * 120.0,   30.0, zp, R_PIN_Y, custom_shape=f"v1_fuse_pin_{side}")
                m.place_ldu("2780", BLACK, s * 120.0, -270.0, zp, R_PIN_Y, custom_shape=f"v1_fuse_pin_{side}")
        # Direct vertical shear pins into W1 v6 fuse_cross_bar (Y=60, Z=-60, +60, +200, +320)!
        for z_w1 in (-60.0, 60.0, 200.0, 320.0):
            m.place_ldu("2780", BLACK, s * 120.0, 50.0, z_w1, R_PIN_Y, custom_shape=f"v1_w1_saddle_pin_{side}")

    # 6 Cabin Ring Bulkheads at EXACT Panel Corner Stations: Z = -540, -320, -100, +120, +340, +500!
    CABIN_BHS = [
        (-540.0,  20.0),   # 48989 at -520 (X-hole at -540)
        (-320.0, -20.0),   # 48989 at -340 (X-hole at -320, clear of splice at -260)
        (-100.0, -20.0),   # 48989 at -120 (X-hole at -100)
        ( 120.0,  20.0),   # 48989 at +140 (X-hole at +120)
        ( 340.0,  20.0),   # 48989 at +360 (X-hole at +340, clear of splice at +240)
        ( 500.0, -20.0),   # 48989 at +480 (X-hole at +500, clear of tailboom splice at +560!)
    ]
    for z_bh, dz_b in CABIN_BHS:
        m.place_ldu("32278", DBG, 0.0, -300.0, z_bh, R_BEAM_X_HY, custom_shape="v1_fuse_floor_rib")
        if z_bh < -120.0 or z_bh > 360.0:
            m.place_ldu("32278", LBG, 0.0, 60.0, z_bh, R_BEAM_X_HY, custom_shape="v1_fuse_roof_rib")
        for s in (-1, 1):
            m.place_ldu("32278", LBG,   s * 140.0, -120.0, z_bh,        R_BEAM_Y_HX,      custom_shape="v1_fuse_side_pillar")
            m.place_ldu("2780",  BLACK, s * 120.0, -290.0, z_bh,        R_PIN_Y,          custom_shape="v1_fuse_rib_pin")
            if z_bh < -120.0 or z_bh > 360.0:
                m.place_ldu("2780", BLACK, s * 120.0, 50.0, z_bh,       R_PIN_Y,          custom_shape="v1_fuse_rib_pin")
            m.place_ldu("48989", LBG,   s * 120.0,   20.0, z_bh + dz_b, R_48989_CY_EZ_HX, custom_shape="v1_fuse_bh_90deg_up")
            m.place_ldu("2780",  BLACK, s * 120.0,   30.0, z_bh + dz_b, R_PIN_Y,          custom_shape="v1_fuse_rib_pin")
            m.place_ldu("2780",  BLACK, s * 130.0,   20.0, z_bh,        R_PIN_X,          custom_shape="v1_fuse_rib_pin")
            m.place_ldu("48989", LBG,   s * 120.0, -260.0, z_bh + dz_b, R_48989_CY_EZ_HX, custom_shape="v1_fuse_bh_90deg_lo")
            m.place_ldu("2780",  BLACK, s * 120.0, -270.0, z_bh + dz_b, R_PIN_Y,          custom_shape="v1_fuse_rib_pin")
            m.place_ldu("2780",  BLACK, s * 130.0, -260.0, z_bh,        R_PIN_X,          custom_shape="v1_fuse_rib_pin")

    # 2B. ZERO-GAP STACKED CABIN SIDE WALLS (Y=+50 down to Y=-310, 2 LDU flush seams, pinned edge-to-edge & into EVERY bulkhead!)
    CABIN_Z_PANS = (-460.0, -240.0, -20.0, 200.0, 420.0)
    for s, r_side in ((-1, R_PAN_SIDE_L), (1, R_PAN_SIDE_R)):
        side = "L" if s < 0 else "R"
        for idx_p, z_p in enumerate(CABIN_Z_PANS):
            # Row 1 (Y=0 -> [-49..+49]) & Row 2 (Y=-100 -> [-149..-51], 2 LDU flush seam!)
            m.place_ldu("64782", LBG, s * 160.0,    0.0, z_p, r_side, custom_shape=f"v1_fuse_side_r1_{side}")
            m.place_ldu("64782", LBG, s * 160.0, -100.0, z_p, r_side, custom_shape=f"v1_fuse_side_r2_{side}")
            for dz_y in (-60.0, 60.0):
                m.place_ldu("2780", BLACK, s * 160.0, -50.0, z_p + dz_y, R_PIN_Y, custom_shape=f"v1_fuse_seam_y_{side}")
            if idx_p < len(CABIN_Z_PANS) - 1:
                z_seam = z_p + 110.0
                m.place_ldu("2780", BLACK, s * 160.0,   40.0, z_seam, R_PIN_Z, custom_shape=f"v1_fuse_seam_z_{side}")
                m.place_ldu("2780", BLACK, s * 160.0,  -40.0, z_seam, R_PIN_Z, custom_shape=f"v1_fuse_seam_z_{side}")
                m.place_ldu("2780", BLACK, s * 160.0,  -60.0, z_seam, R_PIN_Z, custom_shape=f"v1_fuse_seam_z_{side}")
                m.place_ldu("2780", BLACK, s * 160.0, -140.0, z_seam, R_PIN_Z, custom_shape=f"v1_fuse_seam_z_{side}")
            # Rows 3 & 4 forward of sponsons (Z=-460 & Z=-240 -> covers Y=-151 down to Y=-309 with ZERO gap!):
            if z_p <= -200.0:
                m.place_ldu("64782", DBG, s * 160.0, -200.0, z_p, r_side, custom_shape=f"v1_fuse_side_r3_{side}")
                for dz_y in (-60.0, 60.0):
                    m.place_ldu("2780", BLACK, s * 160.0, -150.0, z_p + dz_y, R_PIN_Y, custom_shape=f"v1_fuse_seam_y_{side}")
                # Row 4 bottom skirt: 71709 (long-side rim holes at dz = ±20!) covering Y=-280 [-309..-251] flush to belly!
                m.place_ldu("71709", DBG, s * 160.0, -280.0, z_p, r_side, custom_shape=f"v1_fuse_side_r4_{side}")
                for dz_y in (-20.0, 20.0):
                    m.place_ldu("2780", BLACK, s * 160.0, -250.0, z_p + dz_y, R_PIN_Y, custom_shape=f"v1_fuse_seam_y_{side}")
        # Pin wall directly into EVERY cabin bulkhead pillar (X=±140 -> X=±160)!
        for z_bh, _ in CABIN_BHS:
            m.place_ldu("2780", BLACK, s * 150.0,  -40.0, z_bh, R_PIN_X, custom_shape=f"v1_fuse_wall_pin_{side}")
            m.place_ldu("2780", BLACK, s * 150.0,  -60.0, z_bh, R_PIN_X, custom_shape=f"v1_fuse_wall_pin_{side}")
            m.place_ldu("2780", BLACK, s * 150.0, -140.0, z_bh, R_PIN_X, custom_shape=f"v1_fuse_wall_pin_{side}")
            if z_bh < -200.0:
                m.place_ldu("2780", BLACK, s * 150.0, -240.0, z_bh, R_PIN_X, custom_shape=f"v1_fuse_wall_pin_{side}")

        # Upper Cabin Shoulder Closeout Rails @ X=±140, Y=+80 (clear of W1 wing_root_cleat @ Z=+60, spliced & pinned rigidly!)
        # Fwd pair: 32278 @ -420 ([-560..-280]) + 32525 @ -160 ([-260..-60]) spliced @ -260 (Y=100)
        # Aft pair: 32278 @ +320 ([+180..+460]) + 32523 @ +500 ([+480..+520]) spliced @ +480 (Y=100)
        for z_ch, pk_ch in ((-420.0, "32278"), (-160.0, "32525"), (320.0, "32278"), (500.0, "32523")):
            m.place_ldu(pk_ch, LBG, s * 140.0, 80.0, z_ch, R_BEAM_Z_HY, custom_shape=f"v1_fuse_shoulder_{side}")
        # Splice fwd (-280 to -260) and aft (+460 to +480) on Y=+60 (clear of roof_ribs @ -320/+500 & dorsal risers @ Y=100!)
        for z_sp_sh, z1_sh, z2_sh in ((-280.0, -300.0, -260.0), (460.0, 440.0, 480.0)):
            m.place_ldu("32523", LBG,   s * 140.0, 60.0, z_sp_sh, R_BEAM_Z_HY, custom_shape=f"v1_fuse_shoulder_sp_{side}")
            m.place_ldu("2780",  BLACK, s * 140.0, 70.0, z1_sh,   R_PIN_Y,     custom_shape=f"v1_fuse_shoulder_pin_{side}")
            m.place_ldu("2780",  BLACK, s * 140.0, 70.0, z2_sh,   R_PIN_Y,     custom_shape=f"v1_fuse_shoulder_pin_{side}")
        for z_sp_pin in (-540.0, -320.0, 200.0, 320.0, 500.0):
            m.place_ldu("2780", BLACK, s * 140.0, 70.0, z_sp_pin, R_PIN_Y, custom_shape=f"v1_fuse_shoulder_pin_{side}")

    # 2C. ZERO-GAP CABIN BELLY FLOOR (Y=-320, 11 consecutive X-wide 64782 DBG panels from Z=-549 to Z=+549!)
    BELLY_ZS = (-500.0, -400.0, -300.0, -200.0, -100.0, 0.0, 100.0, 200.0, 300.0, 400.0, 500.0)
    for idx_b, z_b in enumerate(BELLY_ZS):
        m.place_ldu("64782", DBG, 0.0, -320.0, z_b, R_PAN_BOT_X, custom_shape="v1_fuse_belly_skin")
        if idx_b < len(BELLY_ZS) - 1:
            for sx_z in (-40.0, 40.0):
                m.place_ldu("2780", BLACK, sx_z, -320.0, z_b + 50.0, R_PIN_Z, custom_shape="v1_fuse_belly_seam")
    for z_bh, _ in CABIN_BHS:
        for sx_p in (-80.0, 80.0):
            m.place_ldu("2780", BLACK, sx_p, -310.0, z_bh, R_PIN_Y, custom_shape="v1_fuse_belly_pin")

    # 2D. CONTINUOUS CLOSED DORSAL SPINE & WING-ROOT FAIRING (Z=-540..+510 — ZERO W1 collisions, ZERO open bays over XL motor!)
    for z_rf in (-500.0, -400.0):
        m.place_ldu("64782", LBG, 0.0, 80.0, z_rf, R_PAN_TOP_X, custom_shape="v1_fuse_roof_fwd")
    for sx_p in (-80.0, 80.0):
        m.place_ldu("2780", BLACK, sx_p, 70.0, -540.0, R_PIN_Y, custom_shape="v1_fuse_roof_pin")
        m.place_ldu("2780", BLACK, sx_p, 70.0, -360.0, R_PIN_Y, custom_shape="v1_fuse_roof_pin")
    for sx_z in (-40.0, 40.0):
        m.place_ldu("2780", BLACK, sx_z, 80.0, -450.0, R_PIN_Z, custom_shape="v1_fuse_roof_seam")

    # Flat Dorsal Wing-Root & XL-Tilt-Motor Core Deck (Z=-120, +160, +260 @ Y=220) + Supports for Continuous 5-12-13 Ramps!
    # Z=+200 uses full 15L bar; Z=-160 & Z=+300 use 11L bar + Y=180 5L bridge so (s*140, Y=200) is 100% FREE for ramp 48989!
    m.place_ldu("64782", LBG, 0.0, 220.0, 160.0, R_PAN_TOP_X, custom_shape="v1_fuse_dorsal_roof")
    m.place_ldu("32278", DBG, 0.0, 200.0, 200.0, R_BEAM_X_HY, custom_shape="v1_fuse_dorsal_bar")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 80.0, 210.0, 200.0, R_PIN_Y, custom_shape="v1_fuse_dorsal_pin")
        y_lv_200 = [80, 100, 120, 140, 160, 180, 200]
        for y_st in (100, 120, 140, 160, 180):
            m.place_ldu("32523", DBG, s * 140.0, float(y_st), 200.0, R_BEAM_Z_HY, custom_shape="v1_fuse_dorsal_riser")
        for k_l in range(len(y_lv_200) - 1):
            z_pin = 200.0 if (k_l == len(y_lv_200) - 2 or (len(y_lv_200) - 2 - k_l) % 2 == 0) else 180.0
            m.place_ldu("2780", BLACK, s * 140.0, 0.5 * (y_lv_200[k_l] + y_lv_200[k_l + 1]), z_pin, R_PIN_Y, custom_shape="v1_fuse_dorsal_pin")

    # Forward Wing-Root Dorsal Cap (Z=-120, Y=220) & Aft XL-Motor Cap (Z=+260, Y=220)
    m.place_ldu("64782", LBG, 0.0, 220.0, -120.0, R_PAN_TOP_X, custom_shape="v1_fuse_dorsal_roof")
    m.place_ldu("64782", LBG, 0.0, 220.0,  260.0, R_PAN_TOP_X, custom_shape="v1_fuse_dorsal_roof")
    for sx_z in (-40.0, 40.0):
        m.place_ldu("2780", BLACK, sx_z, 220.0, -70.0, R_PIN_Z, custom_shape="v1_fuse_dorsal_seam")

    # Ramp Upper Anchor Bars @ Z=-160 & Z=+300 (11L 32525 @ Y=200 + 5L 32316 @ Y=180 -> X=±140, Y=200 is 100% FREE!)
    # Note: Z=-160 riser sits at X=±100 (clearing wing_le_main 18944 @ X=±143, Y<=170!); Z=+300 riser sits at X=±140!
    for z_ab, dz_r, x_ris in ((-160.0, 20.0, 100.0), (300.0, -20.0, 140.0)):
        m.place_ldu("32525", DBG, 0.0, 200.0, z_ab, R_BEAM_X_HY, custom_shape="v1_fuse_dorsal_bar")
        for s in (-1, 1):
            m.place_ldu("2780",  BLACK, s *  80.0, 210.0, z_ab, R_PIN_Y,     custom_shape="v1_fuse_dorsal_pin")
            m.place_ldu("32316", DBG,   s * 120.0, 180.0, z_ab, R_BEAM_X_HY, custom_shape="v1_fuse_dorsal_riser")
            m.place_ldu("2780",  BLACK, s * 100.0, 190.0, z_ab, R_PIN_Y,     custom_shape="v1_fuse_dorsal_pin")
            if x_ris > 120.0:
                y_lv = [80, 100, 120, 140, 160]
                for y_st in (100, 120, 140, 160):
                    m.place_ldu("32523", DBG, s * 140.0, float(y_st), z_ab, R_BEAM_Z_HY, custom_shape="v1_fuse_dorsal_riser")
                for k_l in range(len(y_lv) - 1):
                    z_pin = (z_ab + dz_r) if (k_l % 2 == 1) else z_ab
                    m.place_ldu("2780", BLACK, s * 140.0, 0.5 * (y_lv[k_l] + y_lv[k_l + 1]), z_pin, R_PIN_Y, custom_shape="v1_fuse_dorsal_pin")
                m.place_ldu("6558", BLUE, s * 140.0, 180.0, z_ab, R_PIN_Y, custom_shape="v1_fuse_dorsal_pin")
            else:
                # Z=-160: cantilevered 32316 bridge @ Y=180 pins UP directly to 48989 @ (s*140, 200, -160) with ZERO 18944 overlap!
                m.place_ldu("2780", BLACK, s * 140.0, 190.0, z_ab, R_PIN_Y, custom_shape="v1_fuse_dorsal_pin")

    for s in (-1, 1):
        # Forward 5-12-13 Continuous Dorsal Ramp Anchors @ X=±140 -> Rails in open corridor X=±120:
        # P0=(s*120, 100, -420) -> P1=(s*120, 200, -180) (L=260.000 LDU = 13 studs, 22.62 deg!)
        m.place_ldu("48989", LBG,   s * 140.0, 100.0, -400.0, R_48989_CY_EZ_HX, custom_shape="v1_dors_ramp_f_anch")
        m.place_ldu("2780",  BLACK, s * 140.0,  90.0, -400.0, R_PIN_Y,          custom_shape="v1_dors_ramp_f_pin")
        m.place_ldu("2780",  BLACK, s * 130.0, 100.0, -420.0, R_PIN_X,          custom_shape="v1_dors_ramp_f_pin")
        m.place_ldu("48989", LBG,   s * 140.0, 200.0, -160.0, R_48989_CY_EZ_HX, custom_shape="v1_dors_ramp_f_anch")
        m.place_ldu("2780",  BLACK, s * 130.0, 200.0, -180.0, R_PIN_X,          custom_shape="v1_dors_ramp_f_pin")

        # Aft 5-12-13 Continuous Dorsal Ramp Anchors @ X=±140 -> Rails in open corridor X=±120:
        # P0=(s*120, 200, +320) -> P1=(s*120, 100, +560) (L=260.000 LDU = 13 studs, -22.62 deg — clears roof @ +310 & XL motor @ +350!)
        m.place_ldu("48989", LBG,   s * 140.0, 200.0,  300.0, R_48989_CY_EZ_HX, custom_shape="v1_dors_ramp_a_anch")
        m.place_ldu("2780",  BLACK, s * 130.0, 200.0,  320.0, R_PIN_X,          custom_shape="v1_dors_ramp_a_pin")
        # Lower aft anchor @ Z=+540 via 32523 splice on v1_fuse_shoulder (ends @ +529, 2 LDU clear of Z=+560!)
        m.place_ldu("32523", LBG,   s * 140.0,  60.0,  540.0, R_BEAM_Z_HY,      custom_shape="v1_dors_ramp_a_anch")
        m.place_ldu("2780",  BLACK, s * 140.0,  70.0,  520.0, R_PIN_Y,          custom_shape="v1_dors_ramp_a_pin")
        m.place_ldu("32523", LBG,   s * 140.0,  80.0,  560.0, R_BEAM_Z_HY,      custom_shape="v1_dors_ramp_a_anch")
        m.place_ldu("2780",  BLACK, s * 140.0,  70.0,  560.0, R_PIN_Y,          custom_shape="v1_dors_ramp_a_pin")
        m.place_ldu("48989", LBG,   s * 140.0, 100.0,  540.0, R_48989_CY_EZ_HX, custom_shape="v1_dors_ramp_a_anch")
        m.place_ldu("2780",  BLACK, s * 140.0,  90.0,  540.0, R_PIN_Y,          custom_shape="v1_dors_ramp_a_pin")
        m.place_ldu("2780",  BLACK, s * 130.0, 100.0,  560.0, R_PIN_X,          custom_shape="v1_dors_ramp_a_pin")

    # Closed Dorsal Side Cheeks flush at X=±160 right above Cabin Row 1 (top=+49 -> flush 2 LDU seam at Y=+50!)
    for s, r_side in ((-1, R_PAN_SIDE_L), (1, R_PAN_SIDE_R)):
        side = "L" if s < 0 else "R"
        m.place_ldu("71709", DBG, s * 160.0,  80.0, -240.0, r_side, custom_shape=f"v1_fuse_dorsal_cheek_f_{side}")
        for z_ck in (-260.0, -220.0):
            m.place_ldu("2780", BLACK, s * 160.0, 50.0, z_ck, R_PIN_Y, custom_shape=f"v1_fuse_dorsal_cheek_pin_{side}")
        m.place_ldu("64782", LBG, s * 160.0, 100.0,  240.0, r_side, custom_shape=f"v1_fuse_dorsal_cheek_r_{side}")
        for z_ck in (180.0, 260.0):
            m.place_ldu("2780", BLACK, s * 160.0, 50.0, z_ck, R_PIN_Y, custom_shape=f"v1_fuse_dorsal_cheek_pin_{side}")

    # 2E. COMPLETE CLOSED SPONSONS (Top Deck Y=-160 + Outer Wall X=±260 + Bottom Belly Y=-300 + Front & Aft End Caps — ZERO gaps!)
    SPON_BHS = ((-100.0, 20.0), (120.0, 20.0), (340.0, 20.0), (500.0, -20.0))
    SPON_Z_PANS = ((0.0, "64782"), (220.0, "64782"), (400.0, "71709"))
    for s, r_side in ((-1, R_PAN_SIDE_L), (1, R_PAN_SIDE_R)):
        side = "L" if s < 0 else "R"
        for z_sl in (40.0, 360.0):
            m.place_ldu("32278", LBG, s * 160.0, -180.0, z_sl, R_BEAM_Z_HY, custom_shape=f"v1_spon_rail_hi_{side}")
            m.place_ldu("32278", DBG, s * 160.0, -260.0, z_sl, R_BEAM_Z_HY, custom_shape=f"v1_spon_rail_lo_{side}")
        m.place_ldu("32523", LBG,   s * 160.0, -200.0, 200.0, R_BEAM_Z_HY, custom_shape=f"v1_spon_rail_sp_{side}")
        m.place_ldu("32523", DBG,   s * 160.0, -280.0, 200.0, R_BEAM_Z_HY, custom_shape=f"v1_spon_rail_sp_{side}")
        for z_sp in (180.0, 220.0):
            m.place_ldu("2780", BLACK, s * 160.0, -190.0, z_sp, R_PIN_Y, custom_shape=f"v1_spon_pin_{side}")
            m.place_ldu("2780", BLACK, s * 160.0, -270.0, z_sp, R_PIN_Y, custom_shape=f"v1_spon_pin_{side}")

        for z_sr, dz_p in SPON_BHS:
            # Both ribs 5L (32316 @ X=±200 -> [±151..±249], 100% clear of fuse_long_lo @ ±120 & spon_wall @ ±260!)
            m.place_ldu("32316", DBG,   s * 200.0, -280.0, z_sr, R_BEAM_X_HY, custom_shape=f"v1_spon_rib_lo_{side}")
            m.place_ldu("32316", LBG,   s * 200.0, -200.0, z_sr, R_BEAM_X_HY, custom_shape=f"v1_spon_rib_hi_{side}")
            m.place_ldu("2780",  BLACK, s * 160.0, -190.0, z_sr, R_PIN_Y,     custom_shape=f"v1_spon_pin_{side}")
            m.place_ldu("2780",  BLACK, s * 160.0, -270.0, z_sr, R_PIN_Y,     custom_shape=f"v1_spon_pin_{side}")
            # Lock sponson rail_lo (X=±160, Y=-260) into cabin side pillar (X=±140, Y=-240, z_sr) at z_lk = z_sr - 20 (clear of deck pins!)
            if z_sr in (120.0, 340.0, 500.0):
                z_lk = z_sr - 20.0
                m.place_ldu("48989", LBG,   s * 160.0, -240.0, z_lk, R_48989_CY_EZ_HX, custom_shape=f"v1_spon_root_90_{side}")
                m.place_ldu("2780",  BLACK, s * 160.0, -250.0, z_lk, R_PIN_Y,          custom_shape=f"v1_spon_pin_{side}")
                m.place_ldu("2780",  BLACK, s * 150.0, -240.0, z_sr, R_PIN_X,          custom_shape=f"v1_spon_pin_{side}")
            # Mid-sponson outer vertical posts (at Z=+120 & Z=+340 — 100% clear of front/aft end caps!)
            if z_sr in (120.0, 340.0):
                z_post = z_sr + dz_p
                m.place_ldu("32316", DBG,   s * 240.0, -220.0, z_post, R_BEAM_Y_HX,      custom_shape=f"v1_spon_post_{side}")
                m.place_ldu("48989", LBG,   s * 220.0, -220.0, z_sr,   R_48989_CY_EZ_HX, custom_shape=f"v1_spon_90deg_{side}")
                m.place_ldu("2780",  BLACK, s * 220.0, -210.0, z_sr,   R_PIN_Y,          custom_shape=f"v1_spon_pin_{side}")
                m.place_ldu("2780",  BLACK, s * 230.0, -220.0, z_post, R_PIN_X,          custom_shape=f"v1_spon_pin_{side}")
                m.place_ldu("48989", LBG,   s * 220.0, -260.0, z_sr,   R_48989_CY_EZ_HX, custom_shape=f"v1_spon_90deg_{side}")
                m.place_ldu("2780",  BLACK, s * 220.0, -270.0, z_sr,   R_PIN_Y,          custom_shape=f"v1_spon_pin_{side}")
                m.place_ldu("2780",  BLACK, s * 230.0, -260.0, z_post, R_PIN_X,          custom_shape=f"v1_spon_pin_{side}")

        # CLOSED SPONSON TOP DECK (Y=-160) & BOTTOM BELLY (Y=-300)
        for idx_s, (z_dk, pk_dk) in enumerate(SPON_Z_PANS):
            m.place_ldu(pk_dk, LBG if pk_dk == "64782" else DBG, s * 200.0, -160.0, z_dk, R_PAN_TOP_Z, custom_shape=f"v1_spon_top_{side}")
            m.place_ldu(pk_dk, DBG,                               s * 200.0, -300.0, z_dk, R_PAN_BOT_Z, custom_shape=f"v1_spon_bot_{side}")
            dz_c = 80.0 if pk_dk == "64782" else 40.0
            for z_c in (z_dk - dz_c, z_dk + dz_c):
                m.place_ldu("2780", BLACK, s * 160.0, -170.0, z_c, R_PIN_Y, custom_shape=f"v1_spon_deck_pin_{side}")
                m.place_ldu("6558", BLUE,  s * 160.0, -280.0, z_c, R_PIN_Y, custom_shape=f"v1_spon_deck_pin_{side}")
            if idx_s < len(SPON_Z_PANS) - 1:
                z_seam = z_dk + (110.0 if pk_dk == "64782" else 70.0)
                # Use X=±200, ±220 (20 LDU clear of main gear pin @ X=±180!)
                for sx_z in (200.0, 220.0):
                    m.place_ldu("2780", BLACK, s * sx_z, -160.0, z_seam, R_PIN_Z, custom_shape=f"v1_spon_seam_z_{side}")
                    m.place_ldu("2780", BLACK, s * sx_z, -300.0, z_seam, R_PIN_Z, custom_shape=f"v1_spon_seam_z_{side}")

        # CLOSED SPONSON OUTER WALL (X=±260, TWO flush stacked rows -> ZERO SLITS!)
        for idx_s, (z_dk, pk_dk) in enumerate(SPON_Z_PANS):
            if pk_dk == "64782":
                m.place_ldu("64782", DBG, s * 260.0, -220.0, z_dk, r_side, custom_shape=f"v1_spon_wall_hi_{side}")
                m.place_ldu("71709", DBG, s * 260.0, -300.0, z_dk, r_side, custom_shape=f"v1_spon_wall_lo_{side}")
                for dz_y in (-20.0, 20.0):
                    m.place_ldu("2780", BLACK, s * 260.0, -270.0, z_dk + dz_y, R_PIN_Y, custom_shape=f"v1_spon_wall_seam_y_{side}")
            else:
                # Aft tapered sponson wall (2x 71709 @ Y=-200 [-229..-171] & Y=-260 [-289..-231] -> flush 2 LDU seam at Y=-230!)
                m.place_ldu("71709", DBG, s * 260.0, -200.0, z_dk, r_side, custom_shape=f"v1_spon_wall_hi_{side}")
                m.place_ldu("71709", DBG, s * 260.0, -260.0, z_dk, r_side, custom_shape=f"v1_spon_wall_lo_{side}")
                for dz_y in (-20.0, 20.0):
                    m.place_ldu("2780", BLACK, s * 260.0, -230.0, z_dk + dz_y, R_PIN_Y, custom_shape=f"v1_spon_wall_seam_y_{side}")
            if idx_s < len(SPON_Z_PANS) - 1:
                z_seam = z_dk + (110.0 if pk_dk == "64782" else 70.0)
                m.place_ldu("2780", BLACK, s * 260.0, -180.0, z_seam, R_PIN_Z, custom_shape=f"v1_spon_wall_seam_z_{side}")
                m.place_ldu("2780", BLACK, s * 260.0, -220.0, z_seam, R_PIN_Z, custom_shape=f"v1_spon_wall_seam_z_{side}")
        # Pin outer sponson wall directly into mid-sponson posts (X=±240, Z=+140 & Z=+360, Y=-180 clear of post 90deg pins @ Y=-220)!
        for z_wp, y_wp in ((140.0, -180.0), (360.0, -180.0)):
            m.place_ldu("2780", BLACK, s * 250.0, y_wp, z_wp, R_PIN_X, custom_shape=f"v1_spon_wall_pin_{side}")

        # CLOSED SPONSON FRONT & AFT END CAPS (71709 @ X=±200, Y=-220, Z=-120 fwd & Z=+480 aft, locked to rib_hi/lo via 48989!)
        R_CAP_FWD = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))
        R_CAP_AFT = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0), ( 1.0,  0.0,  0.0))
        m.place_ldu("71709", DBG, s * 200.0, -220.0, -120.0, R_CAP_FWD, custom_shape=f"v1_spon_cap_fwd_{side}")
        m.place_ldu("71709", DBG, s * 200.0, -220.0,  480.0, R_CAP_AFT, custom_shape=f"v1_spon_cap_aft_{side}")
        for z_rb, dz_cp in ((-100.0, -10.0), (500.0, -10.0)):
            for y_cp, dy_p in ((-180.0, -10.0), (-260.0, -10.0)):
                m.place_ldu("48989", LBG,   s * 200.0, y_cp,        z_rb,         R_48989_CY_EX_HZ, custom_shape=f"v1_spon_cap_90deg_{side}")
                m.place_ldu("2780",  BLACK, s * 200.0, y_cp + dy_p, z_rb,         R_PIN_Y,          custom_shape=f"v1_spon_cap_pin_{side}")
                m.place_ldu("2780",  BLACK, s * 180.0, y_cp,        z_rb + dz_cp, R_PIN_Z,          custom_shape=f"v1_spon_cap_pin_{side}")

    # 2F. CLOSED AFT TAILBOOM & EXACT PYTHAGOREAN +23.50° CLOSED NON-OPENING REAR CARGO RAMP (Z=+500 -> +1220!)
    # Upper tailboom longerons @ X=±120, Y=+40: 32525 @ 660 ([560..760]), 32525 @ 880 ([780..980]), 32525 @ 1100 ([1000..1200])
    # Splices at Z=560, 780, 1000 — 100% CLEAR of ALL bulkheads (Z=500, 720, 940, 1160) AND H-tail LE (1212)!
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        for z_tl in (660.0, 880.0, 1100.0):
            m.place_ldu("32525", DBG, s * 120.0, 40.0, z_tl, R_BEAM_Z_HY, custom_shape=f"v1_tailboom_long_up_{side}")
        for z_sp, zp1, zp2 in ((560.0, 540.0, 580.0), (780.0, 760.0, 800.0), (1000.0, 980.0, 1020.0)):
            m.place_ldu("32523", LBG,   s * 120.0, 20.0, z_sp, R_BEAM_Z_HY, custom_shape=f"v1_tailboom_splice_{side}")
            m.place_ldu("2780",  BLACK, s * 120.0, 30.0, zp1,  R_PIN_Y,     custom_shape=f"v1_tailboom_pin_{side}")
            m.place_ldu("2780",  BLACK, s * 120.0, 30.0, zp2,  R_PIN_Y,     custom_shape=f"v1_tailboom_pin_{side}")

    # 3 Stepped Aft Tailboom Ring Bulkheads @ Z = +720 (Y_bot=-200), +940 (Y_bot=-100), +1160 (Y_bot=0)!
    # Belly ribs are 13L (41239 -> X=[-120..+120], 2 LDU clear of vertical side pillars @ X=±140!)
    TAIL_BHS = [
        ( 720.0, -200.0, "32525", -80.0, -180.0),
        ( 940.0, -100.0, "32524", -40.0,  -80.0),
        (1160.0,    0.0, "32523",   0.0,    0.0),
    ]
    for z_tb, y_bot_tb, pk_pil, y_mid_pil, y_lo_90 in TAIL_BHS:
        m.place_ldu("32278", LBG, 0.0, 60.0,     z_tb, R_BEAM_X_HY, custom_shape="v1_tailboom_roof_rib")
        m.place_ldu("41239", DBG, 0.0, y_bot_tb, z_tb, R_BEAM_X_HY, custom_shape="v1_tailboom_belly_rib")
        for s in (-1, 1):
            m.place_ldu("2780",  BLACK, s * 120.0, 50.0,      z_tb,        R_PIN_Y,          custom_shape="v1_tailboom_pin")
            m.place_ldu(pk_pil,  LBG,   s * 140.0, y_mid_pil, z_tb,        R_BEAM_Y_HX,      custom_shape="v1_tailboom_pillar")
            m.place_ldu("48989", LBG,   s * 120.0, 20.0,      z_tb - 20.0, R_48989_CY_EZ_HX, custom_shape="v1_tailboom_90deg_up")
            m.place_ldu("2780",  BLACK, s * 120.0, 30.0,      z_tb - 20.0, R_PIN_Y,          custom_shape="v1_tailboom_pin")
            m.place_ldu("2780",  BLACK, s * 130.0, 20.0,      z_tb,        R_PIN_X,          custom_shape="v1_tailboom_pin")
            if z_tb < 1100.0:
                m.place_ldu("48989", LBG,   s * 120.0, y_lo_90,         z_tb - 20.0, R_48989_CY_EZ_HX, custom_shape="v1_tailboom_90deg_lo")
                m.place_ldu("2780",  BLACK, s * 130.0, y_lo_90,         z_tb,        R_PIN_X,          custom_shape="v1_tailboom_pin")
                m.place_ldu("32523", DBG,   s * 120.0, y_bot_tb - 20.0, z_tb - 20.0, R_BEAM_Z_HY,      custom_shape="v1_tailboom_belly_tab")
                m.place_ldu("2780",  BLACK, s * 120.0, y_bot_tb - 10.0, z_tb,        R_PIN_Y,          custom_shape="v1_tailboom_pin")
                m.place_ldu("6558",  BLUE,  s * 120.0, y_bot_tb,        z_tb - 20.0, R_PIN_Y,          custom_shape="v1_tailboom_pin")
        if z_tb > 1100.0:
            for y_st in (20.0, 40.0):
                m.place_ldu("32523", DBG, 0.0, y_st, z_tb, R_BEAM_X_HY, custom_shape="v1_tailboom_end_stack")
            m.place_ldu("2780", BLACK,  20.0, 10.0, z_tb, R_PIN_Y, custom_shape="v1_tailboom_pin")
            m.place_ldu("2780", BLACK, -20.0, 30.0, z_tb, R_PIN_Y, custom_shape="v1_tailboom_pin")
            m.place_ldu("2780", BLACK,  20.0, 50.0, z_tb, R_PIN_Y, custom_shape="v1_tailboom_pin")

    # CLOSED TAILBOOM DORSAL ROOF (Y=+80, X=0 -> 7 flush 64782 LBG panels from Z=+551 to Z=+1249!)
    TB_ROOF_ZS = (560.0, 660.0, 760.0, 860.0, 960.0, 1060.0, 1160.0)
    for idx_r, z_tr in enumerate(TB_ROOF_ZS):
        m.place_ldu("64782", LBG, 0.0, 80.0, z_tr, R_PAN_TOP_X, custom_shape="v1_tailboom_roof_skin")
        if idx_r < len(TB_ROOF_ZS) - 1:
            for sx_z in (-40.0, 40.0):
                m.place_ldu("2780", BLACK, sx_z, 80.0, z_tr + 50.0, R_PIN_Z, custom_shape="v1_tailboom_roof_seam")
    for z_tb in (720.0, 940.0, 1160.0):
        for sx_p in (-80.0, 80.0):
            m.place_ldu("2780", BLACK, sx_p, 70.0, z_tb, R_PIN_Y, custom_shape="v1_tailboom_roof_pin")

    # CLOSED STEPPED TAILBOOM SIDE WALLS (ZERO triangular holes! Covers Z=+531..+1189 flush with cabin wall X=±160!)
    for s, r_side in ((-1, R_PAN_SIDE_L), (1, R_PAN_SIDE_R)):
        side = "L" if s < 0 else "R"
        for z_ts in (640.0, 860.0, 1080.0):
            m.place_ldu("64782", LBG, s * 160.0, 0.0, z_ts, r_side, custom_shape=f"v1_tailboom_side_r1_{side}")
            z_sm = z_ts - 110.0
            m.place_ldu("2780", BLACK, s * 160.0,  40.0, z_sm, R_PIN_Z, custom_shape=f"v1_tailboom_seam_z_{side}")
            m.place_ldu("2780", BLACK, s * 160.0, -40.0, z_sm, R_PIN_Z, custom_shape=f"v1_tailboom_seam_z_{side}")
        for z_ts in (640.0, 860.0):
            m.place_ldu("64782", DBG, s * 160.0, -100.0, z_ts, r_side, custom_shape=f"v1_tailboom_side_r2_{side}")
            for dz_y in (-60.0, 60.0):
                m.place_ldu("2780", BLACK, s * 160.0, -50.0, z_ts + dz_y, R_PIN_Y, custom_shape=f"v1_tailboom_seam_y_{side}")
        m.place_ldu("2780", BLACK, s * 160.0,  -60.0, 750.0, R_PIN_Z, custom_shape=f"v1_tailboom_seam_z_{side}")
        m.place_ldu("2780", BLACK, s * 160.0, -140.0, 750.0, R_PIN_Z, custom_shape=f"v1_tailboom_seam_z_{side}")
        m.place_ldu("64782", DBG, s * 160.0, -200.0, 640.0, r_side, custom_shape=f"v1_tailboom_side_r3_{side}")
        for dz_y in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, s * 160.0, -150.0, 640.0 + dz_y, R_PIN_Y, custom_shape=f"v1_tailboom_seam_y_{side}")
        m.place_ldu("2780", BLACK, s * 150.0,  -40.0,  720.0, R_PIN_X, custom_shape=f"v1_tailboom_wall_pin_{side}")
        m.place_ldu("2780", BLACK, s * 150.0, -140.0,  720.0, R_PIN_X, custom_shape=f"v1_tailboom_wall_pin_{side}")
        m.place_ldu("2780", BLACK, s * 150.0,  -40.0,  940.0, R_PIN_X, custom_shape=f"v1_tailboom_wall_pin_{side}")
        m.place_ldu("2780", BLACK, s * 150.0,  -60.0,  940.0, R_PIN_X, custom_shape=f"v1_tailboom_wall_pin_{side}")
        m.place_ldu("2780", BLACK, s * 150.0,    0.0, 1160.0, R_PIN_X, custom_shape=f"v1_tailboom_wall_pin_{side}")

    # EXACT PYTHAGOREAN 460-200-500 (+23.50°) CLOSED NON-OPENING REAR CARGO RAMP (Z=562..1160, ZERO belly overlap!)
    rmp_dz, rmp_dy = 460.0, 200.0
    rmp_L = math.hypot(rmp_dz, rmp_dy)  # 501.60 LDU (25.08 studs, ±0.80 LDU/end!)
    ez_rmp = (0.0, rmp_dy / rmp_L, rmp_dz / rmp_L)
    ey_rmp = (0.0, rmp_dz / rmp_L, -rmp_dy / rmp_L)
    R_RMP_LD = _conj_ldraw(orient_axes((1.0, 0.0, 0.0), ey_rmp, ez_rmp))

    def place_ramp2(part_key: str, color: int, x_loc: float, y_loc: float, z_along: float, R_local, tag: str):
        wx = x_loc
        wy = -240.0 + z_along * ez_rmp[1] + y_loc * ey_rmp[1]
        wz =  700.0 + z_along * ez_rmp[2] + y_loc * ey_rmp[2]
        m.place_ldu(part_key, color, wx, wy, wz, _mat_mul(R_RMP_LD, R_local), custom_shape=tag)

    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        for z_rs in (-40.0, 180.0, 400.0):
            place_ramp2("32525", DBG, s * 80.0, -20.0, z_rs, R_BEAM_Z_HY, f"v1_ramp_stringer_{side}")
        for z_sp, z1, z2 in ((80.0, 60.0, 80.0), (300.0, 280.0, 300.0)):
            place_ramp2("32523", LBG,   s * 80.0,   0.0, z_sp, R_BEAM_Z_HY, f"v1_ramp_splice_{side}")
            place_ramp2("2780",  BLACK, s * 80.0, -10.0, z1,   R_PIN_Y,     f"v1_ramp_pin_{side}")
            place_ramp2("2780",  BLACK, s * 80.0, -10.0, z2,   R_PIN_Y,     f"v1_ramp_pin_{side}")
        # REAL X-HINGE #1 at z_along=0 (Z=700, Y=-240 -> 20 LDU clear below Z=720 belly_rib @ Y=-200!)
        place_ramp2("48989", LBG,   s * 80.0,   0.0,  20.0, R_48989_CY_EZ_HX, f"v1_ramp_hinge_90_{side}")
        place_ramp2("2780",  BLACK, s * 80.0, -10.0,  20.0, R_PIN_Y,          f"v1_ramp_hinge_pin_{side}")
        m.place_ldu("48989", LBG,   s * 60.0, -240.0, 720.0, R_48989_CY_EZ_HX, custom_shape=f"v1_ramp_bh_90_{side}")
        m.place_ldu("6558",  BLUE,  s * 60.0, -220.0, 720.0, R_PIN_Y,          custom_shape=f"v1_ramp_bh_pin_{side}")
        m.place_ldu("2780",  BLACK, s * 70.0, -240.0, 700.0, R_PIN_X,          custom_shape=f"v1_ramp_hinge_x_{side}")
        # REAL X-HINGE #2 at z_along=500 (Z=1160, Y=-40 -> 20 LDU clear below Z=1160 belly_rib @ Y=0!)
        place_ramp2("48989", LBG,   s * 80.0,   0.0,  480.0, R_48989_CY_EZ_HX, f"v1_ramp_hinge_90_{side}")
        place_ramp2("2780",  BLACK, s * 80.0, -10.0,  480.0, R_PIN_Y,          f"v1_ramp_hinge_pin_{side}")
        m.place_ldu("32523", DBG,   s * 60.0, -20.0, 1180.0, R_BEAM_Z_HY,      custom_shape=f"v1_ramp_bh_tab_{side}")
        m.place_ldu("2780",  BLACK, s * 60.0, -10.0, 1160.0, R_PIN_Y,          custom_shape=f"v1_ramp_bh_pin_{side}")
        m.place_ldu("48989", LBG,   s * 60.0, -40.0, 1180.0, R_48989_CY_EZ_HX, custom_shape=f"v1_ramp_bh_90_{side}")
        m.place_ldu("2780",  BLACK, s * 60.0, -30.0, 1180.0, R_PIN_Y,          custom_shape=f"v1_ramp_bh_pin_{side}")
        m.place_ldu("2780",  BLACK, s * 70.0, -40.0, 1160.0, R_PIN_X,          custom_shape=f"v1_ramp_hinge_x_{side}")

    # 6 FLUSH CLOSED REAR CARGO RAMP PANELS (64782 DBG @ y_loc=-40, z_along=-100..+400 -> Z=562..1120)
    RAMP_PANS = (-100.0, 0.0, 100.0, 200.0, 300.0, 400.0)
    for idx_rp, z_rp in enumerate(RAMP_PANS):
        place_ramp2("64782", DBG, 0.0, -40.0, z_rp, R_PAN_BOT_X, "v1_closed_rear_ramp")
        for s_x in (-1, 1):
            if (z_rp - 40.0) not in (60.0, 80.0, 280.0, 300.0):
                place_ramp2("2780", BLACK, s_x * 80.0, -30.0, z_rp - 40.0, R_PIN_Y, "v1_ramp_skin_pin")
            if (z_rp + 40.0) not in (60.0, 80.0, 280.0, 300.0):
                place_ramp2("2780", BLACK, s_x * 80.0, -30.0, z_rp + 40.0, R_PIN_Y, "v1_ramp_skin_pin")
        if idx_rp < len(RAMP_PANS) - 1:
            for sx_z in (-40.0, 40.0):
                place_ramp2("2780", BLACK, sx_z, -40.0, z_rp + 50.0, R_PIN_Z, "v1_ramp_seam_z")

    # ========================================================================
    # MODULE 3: ENCLOSED FACETED V-22 COCKPIT & SLEEK NOSE (`sub_v1_muso_cabina.ldr`)
    #   100% REAL STUD-MOUNTED 3823 WINDSCREENS + CLOSED SIDE CHEEKS + CLOSED RADOME COLLAR + AXLED FLIR!
    # ========================================================================
    m.next_step("Cabina Piloti & Muso Chiuso (vetri 3823 su stud reali 3702/3020, guance, radome & FLIR)", "Cockpit & Nose")

    # 3A. Forward Cockpit Keel Frame (Z=-540 -> -980) pinned directly into Z=-540 cabin floor rib (Y=-300)!
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        # Keel main rails @ X=±80, Y=-280 (15L 32278 @ Z=-680 -> [-820..-540]) + nose tip rails @ X=±40, Y=-260 (7L 32524 @ Z=-880 -> [-940..-820])
        m.place_ldu("32278", DBG,   s * 60.0, -280.0, -680.0, R_BEAM_Z_HY, custom_shape=f"v1_nose_keel_{side}")
        m.place_ldu("2780",  BLACK, s * 60.0, -290.0, -540.0, R_PIN_Y,     custom_shape=f"v1_nose_pin_{side}")
        m.place_ldu("32524", DBG,   s * 40.0, -260.0, -880.0, R_BEAM_Z_HY, custom_shape=f"v1_nose_keel_tip_{side}")
        m.place_ldu("40490", LBG,   s * 100.0,  40.0, -620.0, R_BEAM_Z_HY, custom_shape=f"v1_cockpit_roof_rail_{side}")
        m.place_ldu("2780",  BLACK, s * 100.0,  50.0, -540.0, R_PIN_Y,     custom_shape=f"v1_nose_pin_{side}")

    # 3 Cockpit & Nose Bulkheads @ Z=-680, Z=-820, Z=-940:
    # bh680_lo = 15L 32278 [-140..+140] supporting aft anchors of 5-12-13 tapered nose cheeks!
    m.place_ldu("32278", DBG,   0.0, -300.0, -680.0, R_BEAM_X_HY, custom_shape="v1_cockpit_bh680_lo")
    m.place_ldu("32525", BLACK, 0.0,   60.0, -640.0, R_BEAM_X_HY, custom_shape="v1_windshield_brow")
    for s in (-1, 1):
        m.place_ldu("2780",  BLACK, s *  60.0, -290.0, -680.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 100.0,   50.0, -640.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("32278", BLACK, s * 120.0, -120.0, -680.0, R_BEAM_Y_HX,      custom_shape="v1_cockpit_post_680")
        m.place_ldu("48989", LBG,   s * 100.0, -260.0, -700.0, R_48989_CY_EZ_HX, custom_shape="v1_cockpit_90deg")
        m.place_ldu("32523", DBG,   s * 100.0, -280.0, -680.0, R_BEAM_Z_HY,      custom_shape="v1_cockpit_tab")
        m.place_ldu("2780",  BLACK, s * 100.0, -290.0, -680.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 100.0, -270.0, -700.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 110.0, -260.0, -680.0, R_PIN_X,          custom_shape="v1_nose_pin")
        m.place_ldu("48989", LBG,   s * 100.0,   20.0, -660.0, R_48989_CY_EZ_HX, custom_shape="v1_cockpit_90deg")
        m.place_ldu("2780",  BLACK, s * 100.0,   30.0, -660.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 110.0,   20.0, -680.0, R_PIN_X,          custom_shape="v1_nose_pin")
        # Aft anchor tab for 5-12-13 tapered nose cheek rail @ (s*140, Y=-300, Z=-700):
        m.place_ldu("32523", DBG,   s * 140.0, -320.0, -680.0, R_BEAM_Z_HY,      custom_shape="v1_cheek_aft_tab")
        m.place_ldu("2780",  BLACK, s * 140.0, -310.0, -680.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 140.0, -310.0, -700.0, R_PIN_Y,          custom_shape="v1_cheek_aft_pin")

    # Bulkhead Z=-820 (tightened to X=±60/±80 so tucked-in 5-12-13 tapered nose cheeks sweep cleanly outside!)
    m.place_ldu("32524", DBG,   0.0, -300.0, -820.0, R_BEAM_X_HY, custom_shape="v1_cockpit_bh820_lo")
    m.place_ldu("32316", DBG,   0.0, -280.0, -820.0, R_BEAM_X_HY, custom_shape="v1_cockpit_bh820_mid")
    m.place_ldu("32524", BLACK, 0.0, -100.0, -820.0, R_BEAM_X_HY, custom_shape="v1_cockpit_glareshield")
    for s in (-1, 1):
        m.place_ldu("2780",  BLACK, s *  60.0, -290.0, -820.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s *  20.0, -290.0, -820.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s *  40.0, -270.0, -820.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        # Vertical 11L post @ X=±80 ([-260..-60]) rises straight to windshield lower anchor @ Y=-60 (30 LDU above nose cheek!)
        m.place_ldu("32525", BLACK, s *  80.0, -160.0, -820.0, R_BEAM_Y_HX,      custom_shape="v1_cockpit_post_820")
        m.place_ldu("48989", LBG,   s *  60.0, -260.0, -800.0, R_48989_CY_EZ_HX, custom_shape="v1_cockpit_90deg820")
        m.place_ldu("2780",  BLACK, s *  60.0, -270.0, -800.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s *  70.0, -260.0, -820.0, R_PIN_X,          custom_shape="v1_nose_pin")
        m.place_ldu("48989", LBG,   s *  60.0, -140.0, -840.0, R_48989_CY_EZ_HX, custom_shape="v1_cockpit_90deg820")
        m.place_ldu("2780",  BLACK, s *  70.0, -140.0, -820.0, R_PIN_X,          custom_shape="v1_nose_pin")
        m.place_ldu("32523", BLACK, s *  60.0, -120.0, -840.0, R_BEAM_Z_HY,      custom_shape="v1_glare_tab")
        m.place_ldu("2780",  BLACK, s *  60.0, -110.0, -820.0, R_PIN_Y,          custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s *  60.0, -130.0, -840.0, R_PIN_Y,          custom_shape="v1_nose_pin")

    # Bulkhead Z=-940 (Radome Collar Ring @ Y=-180, Z=-940 carrying central radome axle & FLIR!):
    m.place_ldu("32316", DBG, 0.0, -280.0, -940.0, R_BEAM_X_HY, custom_shape="v1_nose_bh940_lo")
    m.place_ldu("32316", DBG, 0.0, -180.0, -940.0, R_BEAM_X_HZ, custom_shape="v1_nose_radome_ring")
    for s in (-1, 1):
        # Single 3L 6558 pin @ (s*40, Y=-280, Z=-940) locks keel_tip(-260) + bh940_lo(-280) + 5-12-13 cheek_rail(-300)!
        m.place_ldu("6558",  BLUE,  s * 40.0, -280.0, -940.0, R_PIN_Y,     custom_shape="v1_cheek_fwd_pin")
        # 3L posts at X=±20, Y=-200, Z=-920 ([-220..-180], 20 LDU clear of keel_tip @ X=±40!)
        m.place_ldu("32523", DBG,   s * 20.0, -200.0, -920.0, R_BEAM_Y_HZ, custom_shape="v1_nose_post_940")
        m.place_ldu("2780",  BLACK, s * 20.0, -180.0, -930.0, R_PIN_Z,     custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 20.0, -220.0, -930.0, R_PIN_Z,     custom_shape="v1_nose_pin")
    # Single centered 48989 @ (0, -220, -940) connecting BOTH posts (X=±20) cleanly DOWN to bh940_lo (-280)!
    m.place_ldu("48989", LBG,   0.0, -220.0, -940.0, R_48989_CY_EX_HZ, custom_shape="v1_nose_90deg940")
    m.place_ldu("32523", DBG,   0.0, -260.0, -940.0, R_BEAM_X_HY,      custom_shape="v1_nose_riser940")
    m.place_ldu("32523", DBG,   0.0, -240.0, -940.0, R_BEAM_X_HY,      custom_shape="v1_nose_riser940")
    m.place_ldu("2780",  BLACK, -20.0, -270.0, -940.0, R_PIN_Y,        custom_shape="v1_nose_pin")
    m.place_ldu("2780",  BLACK,  20.0, -250.0, -940.0, R_PIN_Y,        custom_shape="v1_nose_pin")
    m.place_ldu("2780",  BLACK,   0.0, -230.0, -940.0, R_PIN_Y,        custom_shape="v1_nose_pin")

    # 3B. CONTINUOUS SINGLE-PLANE 3-4-5 PYTHAGOREAN WINDSHIELD ANCHORS (36.87 deg — ZERO DOUBLE STEP!)
    #   P_bot = (s*80, -60, -860) -> P_top = (s*80, +60, -700) (L = 200.000 LDU = 10.000 studs, clears brow & cheeks!)
    for s in (-1, 1):
        # Sleek 3L horizontal link @ (s*100, -60, -840) locks post_820(Z=-820) straight to ws_pillar(Z=-860), 30 LDU above cheek!
        m.place_ldu("32523", BLACK, s * 100.0, -60.0, -840.0, R_BEAM_Z_HX,      custom_shape="v1_ws_anch_lo")
        m.place_ldu("2780",  BLACK, s *  90.0, -60.0, -820.0, R_PIN_X,          custom_shape="v1_ws_pin")
        m.place_ldu("2780",  BLACK, s *  90.0, -60.0, -860.0, R_PIN_X,          custom_shape="v1_ws_pin")
        # Upper anchor @ (s*100, +60, -700) via 48989 @ (s*100, +60, -680) on v1_cockpit_roof_rail (Y=+40)
        m.place_ldu("48989", LBG,   s * 100.0,  60.0, -680.0, R_48989_CY_EZ_HX, custom_shape="v1_ws_anch_hi")
        m.place_ldu("2780",  BLACK, s * 100.0,  50.0, -680.0, R_PIN_Y,          custom_shape="v1_ws_pin")
        m.place_ldu("2780",  BLACK, s *  90.0,  60.0, -700.0, R_PIN_X,          custom_shape="v1_ws_pin")

    # Cockpit Roof Cap (64782 LBG @ Y=+80, Z=-600) + Brow Cap (71709 DBG @ Y=+80, Z=-680)
    m.place_ldu("64782", LBG, 0.0, 80.0, -600.0, R_PAN_TOP_X, custom_shape="v1_cockpit_roof_cap")
    for sx_p in (-80.0, 80.0):
        m.place_ldu("2780", BLACK, sx_p, 70.0, -640.0, R_PIN_Y, custom_shape="v1_nose_pin")
    for sx_z in (-40.0, 40.0):
        m.place_ldu("2780", BLACK, sx_z, 80.0, -550.0, R_PIN_Z, custom_shape="v1_nose_seam_z")
    m.place_ldu("71709", DBG, 0.0, 80.0, -680.0, R_PAN_TOP_X, custom_shape="v1_cockpit_brow_cap")
    for sx_z in (-20.0, 20.0):
        m.place_ldu("2780", BLACK, sx_z, 80.0, -650.0, R_PIN_Z, custom_shape="v1_nose_seam_z")

    # 3C. COMPLETE ENCLOSED COCKPIT & NOSE CORE (Glare Hood + Cockpit Side Walls + Flush Belly + Radome + FLIR)
    m.place_ldu("71709", DBG,   0.0, -100.0, -880.0, R_PAN_TOP_X, custom_shape="v1_nose_hood")
    m.place_ldu("71709", DBG,   0.0, -100.0, -940.0, R_PAN_TOP_X, custom_shape="v1_nose_hood_tip")
    m.place_ldu("32316", DBG,   0.0, -120.0, -860.0, R_BEAM_X_HY, custom_shape="v1_nose_hood_bar")
    for s in (-1, 1):
        m.place_ldu("2780",  BLACK, s * 20.0, -100.0, -910.0, R_PIN_Z,     custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 40.0, -110.0, -860.0, R_PIN_Y,     custom_shape="v1_nose_pin")
        m.place_ldu("32523", DBG,   s * 20.0, -140.0, -840.0, R_BEAM_Z_HY, custom_shape="v1_nose_hood_tie")
        m.place_ldu("6558",  BLUE,  s * 20.0, -120.0, -820.0, R_PIN_Y,     custom_shape="v1_nose_pin")
        m.place_ldu("2780",  BLACK, s * 20.0, -130.0, -860.0, R_PIN_Y,     custom_shape="v1_nose_pin")

    # ENCLOSED COCKPIT SIDE WALLS (5 stacked flush 71709 rows @ X=±140, Z=-640; forward nose cheeks are continuous 5-12-13!)
    for s, r_side in ((-1, R_PAN_SIDE_L), (1, R_PAN_SIDE_R)):
        side = "L" if s < 0 else "R"
        CK_YS = (-20.0, -80.0, -140.0, -200.0, -260.0)
        for idx_cy, y_cy in enumerate(CK_YS):
            m.place_ldu("71709", DBG, s * 140.0, y_cy, -640.0, r_side, custom_shape=f"v1_cockpit_side_{idx_cy}_{side}")
            m.place_ldu("2780", BLACK, s * 130.0, y_cy + 20.0, -680.0, R_PIN_X, custom_shape=f"v1_cockpit_side_pin_{side}")
            if idx_cy > 0:
                for z_sy in (-660.0, -620.0):
                    m.place_ldu("2780", BLACK, s * 140.0, y_cy + 30.0, z_sy, R_PIN_Y, custom_shape=f"v1_cockpit_seam_y_{side}")

    # CLOSED FLUSH NOSE BELLY (Z=-550 to Z=-910 @ Y=-320 — ZERO chin step, clears nose gear @ -840 & FLIR @ -940!)
    for z_nb, pk_nb in ((-600.0, "64782"), (-700.0, "64782"), (-800.0, "71709"), (-880.0, "71709")):
        m.place_ldu(pk_nb, DBG, 0.0, -320.0, z_nb, R_PAN_BOT_X, custom_shape="v1_nose_belly")
    for sx_z in (-40.0, 40.0):
        m.place_ldu("2780", BLACK, sx_z, -320.0, -550.0, R_PIN_Z, custom_shape="v1_nose_belly_seam")
        m.place_ldu("2780", BLACK, sx_z, -320.0, -650.0, R_PIN_Z, custom_shape="v1_nose_belly_seam")
    for sx_z in (-20.0, 20.0):
        m.place_ldu("2780", BLACK, sx_z, -320.0, -750.0, R_PIN_Z, custom_shape="v1_nose_belly_seam")
    for sx_p in (-40.0, 40.0):
        m.place_ldu("2780", BLACK, sx_p, -310.0, -680.0, R_PIN_Y, custom_shape="v1_nose_belly_pin")
        m.place_ldu("2780", BLACK, sx_p, -310.0, -820.0, R_PIN_Y, custom_shape="v1_nose_belly_pin")
        # 4L axle (3705 @ Y=-290 -> [-330..-250]) locks nose_belly(-320) + nose_gear_crossbeam(-280) + keel_tip(-260) cleanly!
        m.place_ldu("3705", BLACK, sx_p, -290.0, -860.0, R_PIN_Y, custom_shape="v1_nose_belly_pin")

    # SOLID RADOME COLLAR + ROUNDED NOSE RADOME CONE + AXLED CHIN FLIR
    R_RADOME_FWD = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    m.place_ldu("3706",   BLACK, 0.0, -180.0, -980.0, R_PIN_Z,      custom_shape="v1_nose_radome_axle")
    m.place_ldu("6222",   DBG,   0.0, -180.0, -974.0, R_RADOME_FWD, custom_shape="v1_nose_radome_collar")
    m.place_ldu("44375b", DBG,   0.0, -180.0, -990.0, R_RADOME_FWD, custom_shape="v1_nose_radome_dish6")
    m.place_ldu("86500",  BLACK, 0.0, -180.0, -990.0, R_RADOME_FWD, custom_shape="v1_nose_radome_dome4")
    m.place_ldu("32073", BLACK, 0.0, -320.0, -940.0, R_PIN_Y, custom_shape="v1_nose_flir_axle")
    m.place_ldu("6222",  BLACK, 0.0, -332.0, -940.0, R_ID,    custom_shape="v1_nose_flir_cyl")
    m.place_ldu("86500", BLACK, 0.0, -356.0, -940.0, orient_axes((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)), custom_shape="v1_nose_flir_dome")

    # ========================================================================
    # MODULE 4: BLUEPRINT-EXACT H-TAIL (+60 LDU AFT -> Z_stab=1469, Z_fin=1570, X_fin=±400! `sub_v1_coda_h_tail.ldr`)
    #   EVEN-20 Y-GRID (Y_spar=60, Y_top=80 flush with tailboom roof!, Y_bot=20) + DOUBLE-SIDED SOLID FINS!
    # ========================================================================
    m.next_step("Impennaggio a H (Allineato Osprey1.png Z=1480/1595 + Derive Chiuse Su Entrambi i Lati)", "Tailboom & H-Tail")

    # 4A. Full-Span Horizontal Stabilizer Internal Spars @ Z = +1280 & Z = +1460, Y = +60!
    for z_hs in (1280.0, 1460.0):
        m.place_ldu("32278", DBG, 0.0, 60.0, z_hs, R_BEAM_X_HY, custom_shape="v1_htail_spar_ctr")
        for s in (-1, 1):
            m.place_ldu("32525", DBG,   s * 260.0, 60.0, z_hs, R_BEAM_X_HY, custom_shape="v1_htail_spar_out")
            # 3L splice @ X=±160, Y=40 (spans [±140..±180] — 100% clear of root_tie @ ±120!)
            m.place_ldu("32523", LBG,   s * 160.0, 40.0, z_hs, R_BEAM_X_HY, custom_shape="v1_htail_splice")
            m.place_ldu("2780",  BLACK, s * 140.0, 50.0, z_hs, R_PIN_Y,     custom_shape="v1_htail_pin")
            m.place_ldu("2780",  BLACK, s * 180.0, 50.0, z_hs, R_PIN_Y,     custom_shape="v1_htail_pin")
    # Lock Horizontal Stabilizer Spars rigidly to Tailboom Longerons (X=±120, Y=40 ends at Z=1200!)
    # Lower splice beam (32316 5L @ Y=20, Z=1220 -> [1180..1260]) clears tailboom 90deg (@1140) & htail bot skin (@1271) AND anchors 18944 via 6558 @ Z=1240!
    for s in (-1, 1):
        m.place_ldu("32525", DBG,   s * 120.0, 40.0, 1360.0, R_BEAM_Z_HY, custom_shape="v1_htail_root_tie")   # [1260..1460]
        m.place_ldu("32316", LBG,   s * 120.0, 20.0, 1220.0, R_BEAM_Z_HY, custom_shape="v1_htail_root_sp")    # [1180..1260]
        m.place_ldu("2780",  BLACK, s * 120.0, 30.0, 1180.0, R_PIN_Y,     custom_shape="v1_htail_pin")
        m.place_ldu("2780",  BLACK, s * 120.0, 30.0, 1260.0, R_PIN_Y,     custom_shape="v1_htail_pin")
        m.place_ldu("2780",  BLACK, s * 120.0, 50.0, 1280.0, R_PIN_Y,     custom_shape="v1_htail_pin")
        m.place_ldu("2780",  BLACK, s * 120.0, 50.0, 1460.0, R_PIN_Y,     custom_shape="v1_htail_pin")

    # Closed Top (Y=80, FLUSH with tailboom roof!) & Closed Bottom (Y=20) Stabilizer Smooth Skins
    for x_hs in (-220.0, 0.0, 220.0):
        m.place_ldu("64782", LBG, x_hs, 80.0, 1320.0, R_PAN_TOP_X, custom_shape="v1_htail_skin_top_f")
        m.place_ldu("64782", LBG, x_hs, 80.0, 1420.0, R_PAN_TOP_X, custom_shape="v1_htail_skin_top_r")
        m.place_ldu("64782", DBG, x_hs, 20.0, 1320.0, R_PAN_BOT_X, custom_shape="v1_htail_skin_bot_f")
        m.place_ldu("64782", DBG, x_hs, 20.0, 1420.0, R_PAN_BOT_X, custom_shape="v1_htail_skin_bot_r")
        for dx_z in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, x_hs + dx_z, 80.0, 1370.0, R_PIN_Z, custom_shape="v1_htail_seam_z")
            m.place_ldu("2780", BLACK, x_hs + dx_z, 20.0, 1370.0, R_PIN_Z, custom_shape="v1_htail_seam_z")
    # Staggered vertical pins (100% DISJOINT spar holes!):
    m.place_ldu("2780", BLACK,  -80.0, 70.0, 1280.0, R_PIN_Y, custom_shape="v1_htail_skin_pin")
    m.place_ldu("2780", BLACK,   80.0, 70.0, 1460.0, R_PIN_Y, custom_shape="v1_htail_skin_pin")
    m.place_ldu("6558", BLUE,    80.0, 40.0, 1280.0, R_PIN_Y, custom_shape="v1_htail_skin_pin")
    m.place_ldu("6558", BLUE,   -80.0, 40.0, 1460.0, R_PIN_Y, custom_shape="v1_htail_skin_pin")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 300.0, 70.0, 1280.0, R_PIN_Y, custom_shape="v1_htail_skin_pin")
        m.place_ldu("6558", BLUE,  s * 300.0, 40.0, 1460.0, R_PIN_Y, custom_shape="v1_htail_skin_pin")
        for z_xs in (1300.0, 1340.0, 1400.0, 1440.0):
            m.place_ldu("2780", BLACK, s * 110.0, 80.0, z_xs, R_PIN_X, custom_shape="v1_htail_seam_x")
            m.place_ldu("2780", BLACK, s * 110.0, 20.0, z_xs, R_PIN_X, custom_shape="v1_htail_seam_x")

    # Curved Stabilizer Leading Edge (2x 18944 @ X=±240, Y=70, Z=1240 -> end Y-holes at X=±120 & X=±360, Y=60, Z=1240!)
    for s in (-1, 1):
        m.place_ldu("18944", DBG,   s * 240.0, 70.0, 1240.0, R_18944_LE_X, custom_shape="v1_htail_le_curve")
        # Inner end (X=±120) pins DOWN via 6558 @ Y=40 into v1_htail_root_sp (Y=20, Z=1240 — 20 LDU clear below 18944!)
        m.place_ldu("6558",  BLUE,  s * 120.0, 40.0, 1240.0, R_PIN_Y,      custom_shape="v1_htail_le_pin")
        # Outer end (X=±360) pins DOWN via 6558 @ Y=40 into 32523 tab (Y=20, Z=1260) pinned UP via 6558 to htail_spar_out (Y=60, Z=1280)!
        m.place_ldu("32523", DBG,   s * 360.0, 20.0, 1260.0, R_BEAM_Z_HY,  custom_shape="v1_htail_le_tab")
        m.place_ldu("6558",  BLUE,  s * 360.0, 40.0, 1240.0, R_PIN_Y,      custom_shape="v1_htail_le_pin")
        m.place_ldu("6558",  BLUE,  s * 360.0, 40.0, 1280.0, R_PIN_Y,      custom_shape="v1_htail_le_pin")

    # 4B. DOUBLE-SIDED SOLID TWIN H-TAIL VERTICAL FINS (X = ±400 -> Outer ±420, Inner ±380 — 100% clear of htail @ ±360!)
    for s, r_vout, r_vin in ((-1, R_PAN_VERT_L, R_PAN_VERT_R), (1, R_PAN_VERT_R, R_PAN_VERT_L)):
        side = "L" if s < 0 else "R"
        xf = s * 400.0
        # 4 Vertical Internal Fin Spars on EXACT EVEN-20 Y-grid (X=±400, R_BEAM_Y_HX):
        m.place_ldu("32278", DBG, xf, 120.0, 1380.0, R_BEAM_Y_HX, custom_shape=f"v1_fin_spar_f_{side}")   # [-20..+260]
        m.place_ldu("32278", DBG, xf, 100.0, 1460.0, R_BEAM_Y_HX, custom_shape=f"v1_fin_spar_m_{side}")   # [-40..+240]
        m.place_ldu("32524", DBG, xf, 340.0, 1460.0, R_BEAM_Y_HX, custom_shape=f"v1_fin_spar_hi_{side}")  # [+280..+400]
        m.place_ldu("32278", DBG, xf, 240.0, 1560.0, R_BEAM_Y_HX, custom_shape=f"v1_fin_spar_te_{side}")  # [+100..+380]

        # Direct Zero-Collision Fin Root Lock: 48989 @ (s*360, Y=80, Z=1460) pins DOWN (Y=70) to htail_spar_out (Y=60, Z=1460)
        # AND pins OUTWARD (X=s*370, Y=80, Z=1480) straight into inner fin skin v1_fin_sk_la_in (corner X-hole @ Y=80, Z=1480)!
        m.place_ldu("48989", LBG,   s * 360.0, 80.0, 1460.0, R_48989_CY_EZ_HX, custom_shape=f"v1_fin_root_90_{side}")
        m.place_ldu("2780",  BLACK, s * 360.0, 70.0, 1460.0, R_PIN_Y,          custom_shape=f"v1_fin_root_pin_{side}")
        m.place_ldu("2780",  BLACK, s * 370.0, 80.0, 1480.0, R_PIN_X,          custom_shape=f"v1_fin_root_pin_{side}")

        # DOUBLE-SIDED SMOOTH AERODYNAMIC FIN SKINS (Outer X=s*420 + Inner X=s*380 -> ZERO hollow skeleton look!):
        for x_sk, r_sk, tag_side in ((xf + s * 20.0, r_vout, "out"), (xf - s * 20.0, r_vin, "in")):
            m.place_ldu("64782", LBG, x_sk, 160.0, 1420.0, r_sk, custom_shape=f"v1_fin_sk_lf_{tag_side}_{side}")
            m.place_ldu("64782", LBG, x_sk, 160.0, 1520.0, r_sk, custom_shape=f"v1_fin_sk_la_{tag_side}_{side}")
            m.place_ldu("71709", DBG, x_sk, 340.0, 1480.0, r_sk, custom_shape=f"v1_fin_sk_uf_{tag_side}_{side}")
            m.place_ldu("71709", DBG, x_sk, 340.0, 1540.0, r_sk, custom_shape=f"v1_fin_sk_ua_{tag_side}_{side}")
            m.place_ldu("71709", DBG, x_sk, -20.0, 1420.0, r_sk, custom_shape=f"v1_fin_sk_ven_{tag_side}_{side}")
            m.place_ldu("71709", DBG, x_sk, 140.0, 1340.0, r_sk, custom_shape=f"v1_fin_sk_le_{tag_side}_{side}")
            # Exact real rim-hole Z-pins & Y-pins locking ALL 6 skin panels on each face (double Y-pins on ventral sub-fin!)
            m.place_ldu("2780", BLACK, x_sk, 120.0, 1370.0, R_PIN_Z, custom_shape=f"v1_fin_seam_z_{side}")
            m.place_ldu("2780", BLACK, x_sk, 160.0, 1370.0, R_PIN_Z, custom_shape=f"v1_fin_seam_z_{side}")
            m.place_ldu("2780", BLACK, x_sk, 120.0, 1470.0, R_PIN_Z, custom_shape=f"v1_fin_seam_z_{side}")
            m.place_ldu("2780", BLACK, x_sk, 200.0, 1470.0, R_PIN_Z, custom_shape=f"v1_fin_seam_z_{side}")
            m.place_ldu("2780", BLACK, x_sk, 320.0, 1510.0, R_PIN_Z, custom_shape=f"v1_fin_seam_z_{side}")
            m.place_ldu("2780", BLACK, x_sk, 360.0, 1510.0, R_PIN_Z, custom_shape=f"v1_fin_seam_z_{side}")
            m.place_ldu("2780", BLACK, x_sk,  50.0, 1400.0, R_PIN_Y, custom_shape=f"v1_fin_seam_y_{side}")
            m.place_ldu("2780", BLACK, x_sk,  50.0, 1440.0, R_PIN_Y, custom_shape=f"v1_fin_seam_y_{side}")
            m.place_ldu("2780", BLACK, x_sk, 270.0, 1460.0, R_PIN_Y, custom_shape=f"v1_fin_seam_y_{side}")
            m.place_ldu("2780", BLACK, x_sk, 270.0, 1540.0, R_PIN_Y, custom_shape=f"v1_fin_seam_y_{side}")

        # 3L Blue Through-Pins (6558 @ X=xf) locking INNER skin + INTERNAL SPAR + OUTER skin together!
        for y_tp, z_tp in (
            ( 80.0, 1380.0), (240.0, 1380.0),
            ( 80.0, 1460.0), (240.0, 1460.0),
            (300.0, 1460.0), (380.0, 1460.0),
            (120.0, 1560.0), (240.0, 1560.0), (380.0, 1560.0),
        ):
            m.place_ldu("6558", BLUE, xf, y_tp, z_tp, R_PIN_X, custom_shape=f"v1_fin_sandwich_pin_{side}")

    # ========================================================================
    # MODULE 5: BLUEPRINT-EXACT TRICYCLE LANDING GEAR (`sub_v1_carrello.ldr`)
    #   Nose Gear @ Z=-880, Main Gear @ Z=+140, X=±200 (under mid-sponson), Level Axle Y=-380 (Ground Y=-420)!
    # ========================================================================
    m.next_step("Carrello Triciclo Leggero (Anteriore Z=-880 + Principale Z=+140, suolo Y=-420)", "Landing Gear")

    R_WHEEL_X = orient_axes((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))

    # 5A. Nose Twin-Wheel Gear @ Z = -840, X = 0 (locked to keel_tip + nose_belly by dual 4L axles @ X=±40, Z=-860!)
    m.place_ldu("32316", DBG,   0.0, -280.0, -860.0, R_BEAM_X_HY,      custom_shape="v1_nose_gear_crossbeam")
    m.place_ldu("48989", LBG,  20.0, -300.0, -860.0, R_48989_CY_EZ_HX, custom_shape="v1_nose_gear_90deg")
    m.place_ldu("2780",  BLACK, 20.0, -290.0, -860.0, R_PIN_Y,         custom_shape="v1_nose_gear_pin")
    m.place_ldu("32316", DBG,   0.0, -340.0, -840.0, R_BEAM_Y_HX,      custom_shape="v1_nose_gear_strut")  # [-380..-300]
    m.place_ldu("2780",  BLACK, 10.0, -300.0, -840.0, R_PIN_X,         custom_shape="v1_nose_gear_pin")
    m.place_ldu("3705",  BLACK,  0.0, -380.0, -840.0, R_PIN_X,         custom_shape="v1_nose_gear_axle")
    m.place_ldu("6222",  BLACK, -12.0, -380.0, -840.0, R_WHEEL_X,      custom_shape="v1_nose_wheel")
    m.place_ldu("6222",  BLACK,  36.0, -380.0, -840.0, R_WHEEL_X,      custom_shape="v1_nose_wheel")

    # 5B. Main Twin-Wheel Gear under Mid-Sponsons @ Z = +140, X = ±200 (level on Y = -420 ground, clear of sponson & 48989!)
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        xm = s * 200.0
        m.place_ldu("48989", LBG,   s * 180.0, -320.0, 120.0, R_48989_CY_EZ_HX, custom_shape=f"v1_main_gear_90_{side}")
        m.place_ldu("6558",  BLUE,  s * 180.0, -300.0, 120.0, R_PIN_Y,          custom_shape=f"v1_main_gear_pin_{side}")
        m.place_ldu("32316", DBG,   xm,        -360.0, 140.0, R_BEAM_Y_HX,      custom_shape=f"v1_main_gear_strut_{side}")  # [-400..-320]
        m.place_ldu("2780",  BLACK, s * 190.0, -320.0, 140.0, R_PIN_X,          custom_shape=f"v1_main_gear_pin_{side}")
        m.place_ldu("3705",  BLACK, xm,        -380.0, 140.0, R_PIN_X,          custom_shape=f"v1_main_gear_axle_{side}")
        m.place_ldu("6222",  BLACK, xm - 12.0, -380.0, 140.0, R_WHEEL_X,        custom_shape=f"v1_main_wheel_{side}")
        m.place_ldu("6222",  BLACK, xm + 36.0, -380.0, 140.0, R_WHEEL_X,        custom_shape=f"v1_main_wheel_{side}")

    # ========================================================================
    # MODULE 6: OPTION B — FULL SYSTEM SNOT CURVED AERODYNAMIC SHELL (ALL 5 ZONES!)
    # ========================================================================
    from v22.v1_option_b_skin import add_option_b_system_snot_shell
    add_option_b_system_snot_shell(m)

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build Complete V-22 Osprey V1 v5 (Hybrid Classic Bricks + Compound-Curved Wedges + Smooth Tiles).")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "v1_full_osprey"))
    args = parser.parse_args()

    model = build_v1_full_osprey()
    jrep = audit_mechanical_joints(model)
    print_joint_report(jrep, "V1 v5 (Ibrido Mattoncini Classici + Cunei Doppio-Curvi + Tile Lisci) Strict LEGO Mechanical Joint Audit", max_show=40)

    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")

    owc_theta_rad = math.asin(math.sqrt(700.0) / 40.0)
    meta = {
        "id": "v1",
        "title": "V-22 Osprey Completo V1 v5 — Ibrido Mattoncini Classici + Cunei Doppio-Curvi 43710/43711 + Tile Lisci",
        "subtitle": "Cabina/muso/dorso sigillati senza buchi: mattoncini 3004/3010/3005 + cunei 43710/43711/41769/41770 + tile lisci + audit 100% giunti",
        "scale": "Scala Reale 1:17,03 (151,2 × 104,4 × 44,2 cm · Ala 83,2 cm)",
        "exclusions": [
            "Audit giunti meccanici reali LDraw (pin-in-hole, axle-in-hole, stud-clutch, gear-mesh): 100% in UNA catena rigida, 0 pezzi flottanti",
            "V1 v5 Zero-Buchi: cunei doppio-curvi 43710/43711 su muso e sopracciglio 13-stud, montanti A-pillar 41769/41770, pareti rampe dorsali sigillate, spalle rialzate +2 stud",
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
    if jrep["floating_parts"]:
        raise SystemExit(f"ERROR: {len(jrep['floating_parts'])} floating/disconnected parts in real-joint audit!")
    if jrep["zero_joint_parts"]:
        raise SystemExit(f"ERROR: {len(jrep['zero_joint_parts'])} parts with ZERO mechanical joints!")
    if jrep["under_constrained_panels"]:
        raise SystemExit(f"ERROR: {len(jrep['under_constrained_panels'])} panels with < 2 real joints!")


if __name__ == "__main__":
    main()
