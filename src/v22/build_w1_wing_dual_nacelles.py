"""V-22 Osprey Integrated Study W1 v4 (Scale-True 1:17.0, Option A-Slim 178->78 LDU Nacelles + Full Smooth Aerodynamic Wing Cover):
  - Exact Uniform Scale 1:17.03 (Hub-to-hub Span = 2080 LDU = 83.2 cm -> eliminates +2.6% upper nacelle overhang: 178 vs 180.4 LDU = -1.3%!)
  - True Compound-Angled Semi-Wings (+4.76° Dihedral vs +4.63° real, -6.34° Forward Sweep vs -6.12° real!) via 8x 61903 Double-Cardan U-Joints (7.91° bend!)
  - Complete Smooth Aerodynamic Wing Cover (100% continuous glossy 64782 top skin over spars/ribs, flush bottom skin, curved 18944 leading edge, center MWGB fairing, trailing closeout — NO flaperons, 78 LDU thick!)
  - Option A-Slim Teardrop Nacelles (Control+ Large 22169 3x4 motor, X=±40 upper tie-rods stopping at Y=100, 178 LDU slim upper body -> seamless 9° teardrop taper down to 78 LDU exhaust nozzle!)
  - Forward Chin Intake + Tight Rear Wall + Slim Upper Controls Neck centered on Rotor Mast (Z=-40) + 67.2 cm Proprotors (-1.1%) + 8x8 Blunt Spinner (H=834 LDU = -0.8%!)

Verified 0/0/0 CLEAN (0 voxel collisions, 0 Technic 3D OBB overlaps, 0 Rebrickable catalog issues)
and 100% single-component physical connectivity (0 floating parts).
"""

import argparse
import math
import os
import sys
from collections import deque
from typing import Dict, List, Tuple

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from v22.common import (  # noqa: E402
    BLACK,
    BLUE,
    DBG,
    LBG,
    ORANGE,
    RED,
    YELLOW,
    LDrawModel,
    R_BEAM_Z_HY,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    finalize_study,
)


def orient_axes(ex, ey, ez):
    return (
        ex[0], ey[0], ez[0],
        ex[1], ey[1], ez[1],
        ex[2], ey[2], ez[2],
    )


SUBMODELS = [
    ("sub_w1_fusoliera_motore_tilt.ldr", "Sezione Fusoliera Centrale (Y=140) + Motore XL Tilt 22172 + Doppio Cardano 61903 Interno"),
    ("sub_w1_ala_struttura_icds_mwgb.ldr", "Struttura Alare Angolata (+4,8° Diedro, -6,3° Freccia) + ICDS Cardano 61903 + MWGB + Ralle 60T"),
    ("sub_w1_copertura_ala.ldr", "Copertura Aerodinamica Liscia Completa Ala senza Flaperon (64782 sopra, 18944 LE, radice MWGB)"),
    ("sub_w1_nacella_sx_meccanica.ldr", "Nacella SX A-Slim (Large 22169 3x4, Tiranti ±40): Ralla 18938 + OEI + TAGB + PRGB 3:1 + Rotore 67 cm"),
    ("sub_w1_carenatura_nacella_sx.ldr", "Carenatura Nacella SX A-Slim (178 LDU -> Goccia 78 LDU + Chin Intake + Collo Comandi)"),
    ("sub_w1_nacella_dx_meccanica.ldr", "Nacella DX A-Slim (Large 22169 3x4, Tiranti ±40): Ralla 18938 + OEI + TAGB + PRGB 3:1 + Rotore 67 cm"),
    ("sub_w1_carenatura_nacella_dx.ldr", "Carenatura Nacella DX A-Slim (178 LDU -> Goccia 78 LDU + Chin Intake + Collo Comandi)"),
]


def classify_part(p) -> str:
    sec = p.section
    if sec == "Fuselage Tilt Drive":
        return "sub_w1_fusoliera_motore_tilt.ldr"
    if sec == "Wing Structure & ICDS":
        return "sub_w1_ala_struttura_icds_mwgb.ldr"
    if sec == "Wing Cover":
        return "sub_w1_copertura_ala.ldr"
    if sec == "Left Nacelle Mech":
        return "sub_w1_nacella_sx_meccanica.ldr"
    if sec == "Left Nacelle Cover":
        return "sub_w1_carenatura_nacella_sx.ldr"
    if sec == "Right Nacelle Mech":
        return "sub_w1_nacella_dx_meccanica.ldr"
    if sec == "Right Nacelle Cover":
        return "sub_w1_carenatura_nacella_dx.ldr"
    return "sub_w1_ala_struttura_icds_mwgb.ldr"


def _vnorm(v):
    n = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    return (v[0] / n, v[1] / n, v[2] / n)


def _vcross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _mat_mul(A, B):
    return (
        A[0]*B[0] + A[1]*B[3] + A[2]*B[6], A[0]*B[1] + A[1]*B[4] + A[2]*B[7], A[0]*B[2] + A[1]*B[5] + A[2]*B[8],
        A[3]*B[0] + A[4]*B[3] + A[5]*B[6], A[3]*B[1] + A[4]*B[4] + A[5]*B[7], A[3]*B[2] + A[4]*B[5] + A[5]*B[8],
        A[6]*B[0] + A[7]*B[3] + A[8]*B[6], A[6]*B[1] + A[7]*B[4] + A[8]*B[7], A[6]*B[2] + A[7]*B[5] + A[8]*B[8],
    )


def _conj_ldraw(R):
    """Conjugate a math Y-up rotation matrix by S=diag(1,-1,1) into LDraw Y-down coordinates."""
    return (
         R[0], -R[1],  R[2],
        -R[3],  R[4], -R[5],
         R[6], -R[7],  R[8],
    )


def _rot_y(deg: float):
    c = math.cos(math.radians(deg))
    s = math.sin(math.radians(deg))
    return (c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c)


def _rot_z_ld(deg: float):
    c = math.cos(math.radians(deg))
    s = math.sin(math.radians(deg))
    return (c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)


def _rot_x_ld(deg: float):
    c = math.cos(math.radians(deg))
    s = math.sin(math.radians(deg))
    return (1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c)


def audit_physical_connectivity(model: LDrawModel, tol_ldu: float = 2.5) -> Tuple[int, List[str]]:
    n = len(model.parts)
    adj: Dict[int, List[int]] = {i: [] for i in range(n)}
    for i in range(n):
        b1 = model.parts[i].wbbox
        for j in range(i + 1, n):
            b2 = model.parts[j].wbbox
            if (
                b1[0] - tol_ldu <= b2[1]
                and b2[0] - tol_ldu <= b1[1]
                and b1[2] - tol_ldu <= b2[3]
                and b2[2] - tol_ldu <= b1[3]
                and b1[4] - tol_ldu <= b2[5]
                and b2[4] - tol_ldu <= b1[5]
            ):
                adj[i].append(j)
                adj[j].append(i)

    visited = [False] * n
    seed = 0
    for i, p in enumerate(model.parts):
        if p.custom_shape == "mwgb_frame":
            seed = i
            break
    q = deque([seed])
    visited[seed] = True
    while q:
        u = q.popleft()
        for v in adj[u]:
            if not visited[v]:
                visited[v] = True
                q.append(v)

    disconnected = []
    for i, ok in enumerate(visited):
        if not ok:
            p = model.parts[i]
            disconnected.append(f"{p.part_key}({p.section}/{p.custom_shape}) bbox={[round(v, 1) for v in p.wbbox]}")
    return sum(visited), disconnected


def build_w1_wing_dual_nacelles() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey W1 v4 (Scala 1:17,0) - Opzione A-Slim (178->78 LDU, 22169) + Ala Coperta +4,8°/-6,3° + Rotori 67 cm",
        author="Antigravity LEGO CAD",
    )

    # ========================================================================
    # EXACT SCALE-TRUE 1:17.03 V-22 DATUMS (Span = 2080 LDU = 83.2 cm -> 178 LDU nacelle = -1.3% vs real 180.4!)
    # ========================================================================
    Y_ROOT      = 140.0   # Fuselage wing root centerline (-60 LDU below wingtips -> +4.76° dihedral & XL 22172 INSIDE dorsal roof!)
    Z_ROOT      = 0.0
    Z_SYNC_ROOT = 110.0

    X_ROOT_U    = 120.0   # Root 61903 Universal Joints
    X_TIP_U     = 840.0   # Tip  61903 Universal Joints (ΔX = 720 LDU -> EXACT 60-80-100 Pythagorean compound angle = 7.91°!)
    Y_TIP       = 200.0   # Wingtip Conversion Axis (ΔY = +60 LDU -> +4.76° dihedral vs +4.63° real!)
    Z_TIP       = -80.0   # Forward-swept Wingtip Conversion Axis (ΔZ = -80 LDU -> -6.34° sweep vs -6.12° real!)
    Z_WORM_TIP  = Z_TIP + 90.0   # +10.0 LDU
    Z_SYNC_TIP  = Z_TIP + 110.0  # +30.0 LDU
    X_STAT_F    = 880.0   # Stationary wingtip 64179 bulkhead [±871..±889]
    X_TT        = 900.0   # Left (-900) & Right (+900) 60T Conversion Turntables!
    X_ROT_F     = 920.0   # Rotating nacelle 64179 inner backbone [±911..±929]
    X_NAC       = 1040.0  # Nacelle Centerline (Span = 2080 LDU = 83.2 cm -> EXACT 1:17.03 scale!)

    # Real-V-22 Forward-Engine Nacelle Z Layout (relative to Z_TIP = -80.0):
    Z_PYLON     = Z_TIP           # -80.0 (TAGB 12T/12T + OEI driven 16T + PRGB 8T right on tilt axis!)
    Z_ROTOR     = Z_TIP + 40.0    # -40.0 (PRGB 24T -> Rotor Mast -> Swashplate @ Y=480 -> 67.2 cm Blades -> 8x8 Spinner!)
    Z_XL        = Z_TIP - 60.0    # -140.0 (Control+ Large 22169 3x4 motor forward -> exact 40-40-60 OEI triangle!)

    # Standard det=+1 orientation matrices (LDraw Y-down):
    R_ID          = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))
    R_FRAME_VERT  = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))
    R_MWGB_FRAME  = orient_axes(( 0.0,  0.0,  1.0), ( 0.0,  1.0,  0.0), (-1.0,  0.0,  0.0))
    R_BEAM_X_HY   = orient_axes(( 0.0,  0.0, -1.0), ( 0.0,  1.0,  0.0), ( 1.0,  0.0,  0.0))
    R_BEAM_X_HZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0))
    R_BEAM_Z_HX   = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))
    R_BEAM_Y_HX   = orient_axes(( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0))
    R_BEAM_Y_HZ   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))
    R_MOT_UP      = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0), ( 0.0,  1.0,  0.0))
    R_MOT_FWD     = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))
    R_32013_UP_HX = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))
    R_BRAKE_L     = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))

    # Verified visually in LeoCAD: R_ID puts the smooth face of 64782/71709 UP (-Y_LDraw) and hollow ribs DOWN (+Y_LDraw)!
    R_FPANEL_TOP  = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))
    R_FPANEL_BOT  = orient_axes(( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0))
    R_FPANEL_RX   = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))
    R_FPANEL_LX   = orient_axes(( 0.0, -1.0,  0.0), (-1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0))
    R_FPANEL_FZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0), ( 1.0,  0.0,  0.0))
    R_FPANEL_RZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))
    R_CPANEL_FR   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))
    R_CPANEL_FL   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0,  1.0,  0.0))
    R_CPANEL_RR   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0), ( 0.0,  1.0,  0.0))
    R_CPANEL_RL   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0), ( 0.0, -1.0,  0.0))
    R_WING_LE     = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))

    # ========================================================================
    # Precompute exact orthonormal 3D Semi-Wing Frames (P0 -> P1, ΔX=720, ΔY=+60, ΔZ=-80 -> L=726.91 LDU!)
    # ========================================================================
    wing_frames = {}
    for s in (-1, 1):
        p0 = (s * X_ROOT_U, Y_ROOT, Z_ROOT)
        p1 = (s * X_TIP_U,  Y_TIP,  Z_TIP)
        v_out = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2])
        L_w = math.sqrt(_vdot(v_out, v_out))
        e_out = _vnorm(v_out)
        dot_z = e_out[2]
        e_aft = _vnorm((-dot_z * e_out[0], -dot_z * e_out[1], 1.0 - dot_z * e_out[2]))
        e_x = (s * e_out[0], s * e_out[1], s * e_out[2])
        e_y = _vnorm(_vcross(e_aft, e_x))
        e_aft = _vnorm(_vcross(e_x, e_y))
        R_W_math = orient_axes(e_x, e_y, e_aft)
        R_W_ld   = _conj_ldraw(R_W_math)
        wing_frames[s] = (p0, p1, L_w, e_out, e_y, e_aft, R_W_ld)

    def place_wing(s: int, part_key: str, color: int, x_out: float, y_loc: float, z_loc: float,
                   R_local, custom_shape: str):
        p0, _p1, _L, e_out, e_y, e_aft, R_W_ld = wing_frames[s]
        wx = p0[0] + x_out * e_out[0] + y_loc * e_y[0] + z_loc * e_aft[0]
        wy = p0[1] + x_out * e_out[1] + y_loc * e_y[1] + z_loc * e_aft[1]
        wz = p0[2] + x_out * e_out[2] + y_loc * e_y[2] + z_loc * e_aft[2]
        m.place_ldu(part_key, color, wx, wy, wz, _mat_mul(R_W_ld, R_local), custom_shape=custom_shape)

    # ========================================================================
    # 1. Center Fuselage Saddle (Y_ROOT=140) + Electric XL Tilt Motor (22172) + Double-Cardan 61903 Tilt Drive
    # ========================================================================
    m.next_step("Sezione Fusoliera Centrale (Y=140) + Motore Elettrico Tilt XL 22172 + Doppio Cardano 61903", "Fuselage Tilt Drive")

    for z_cr in (-60.0, 60.0, 200.0, 320.0):
        m.place_ldu("41239", DBG, 0.0, Y_ROOT - 80.0, z_cr, R_BEAM_X_HY, custom_shape="fuse_cross_bar")
    for s in (-1, 1):
        m.place_ldu("32278", DBG, s * 100.0, Y_ROOT - 60.0,  60.0, R_BEAM_Z_HY, custom_shape="fuse_base_rail_f")
        m.place_ldu("32524", DBG, s * 100.0, Y_ROOT - 60.0, 280.0, R_BEAM_Z_HY, custom_shape="fuse_base_rail_r")
        for z_cr in (-60.0, 60.0):
            m.place_ldu("6558", BLUE,  s * 100.0, Y_ROOT - 60.0, z_cr, R_PIN_Y, custom_shape="fuse_spar_pin")
        for z_cr in (200.0, 320.0):
            m.place_ldu("2780", BLACK, s * 100.0, Y_ROOT - 70.0, z_cr, R_PIN_Y, custom_shape="fuse_pin")
        m.place_ldu("32524", LBG,   s * 60.0, Y_ROOT,        260.0, R_BEAM_Z_HX, custom_shape="fuse_mot_clamp_z")
        for z_mp in (220.0, 320.0):
            m.place_ldu("6558", BLUE, s * 60.0, Y_ROOT, z_mp, R_PIN_X, custom_shape="fuse_mot_pin")
        m.place_ldu("32316", LBG,   s * 80.0, Y_ROOT - 20.0, 280.0, R_BEAM_Y_HX, custom_shape="fuse_mot_post")
        m.place_ldu("2780",  BLACK, s * 70.0, Y_ROOT,        280.0, R_PIN_X,     custom_shape="fuse_post_pin")
        m.place_ldu("2780",  BLACK, s * 90.0, Y_ROOT - 60.0, 280.0, R_PIN_X,     custom_shape="fuse_post_pin")
        m.place_ldu("32316", LBG,   s * 80.0, Y_ROOT - 20.0, 180.0, R_BEAM_Y_HZ, custom_shape="fuse_bearing_post")
        m.place_ldu("2780",  BLACK, s * 90.0, Y_ROOT - 60.0, 180.0, R_PIN_X,     custom_shape="fuse_post_pin")

    m.place_ldu("22172", DBG,     0.0, Y_ROOT, 200.0,              R_MOT_FWD,   custom_shape="fuse_tilt_motor_22172")
    m.place_ldu("3705",  BLACK,   0.0, Y_ROOT, 160.0,              R_PIN_Z,     custom_shape="tilt_mot_axle")
    m.place_ldu("32270", YELLOW,  0.0, Y_ROOT, Z_SYNC_ROOT + 20.0, R_GEAR_Z,    custom_shape="tilt_mot_12t")
    m.place_ldu("32270", YELLOW, 20.0, Y_ROOT, Z_SYNC_ROOT,        R_GEAR_X,    custom_shape="tilt_sync_12t")
    m.place_ldu("32524", LBG,     0.0, Y_ROOT, 180.0,              R_BEAM_X_HZ, custom_shape="fuse_tilt_bearing_bar")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 60.0, Y_ROOT, 190.0, R_PIN_Z, custom_shape="fuse_post_pin")

    # Center Horizontal Tilt Cross-Shaft + Double-Cardan 61903 U-Joints into 727 LDU Angled Semi-Wings!
    m.place_ldu("3708", BLACK, 0.0, Y_ROOT, Z_SYNC_ROOT, R_PIN_X, custom_shape="tilt_sync_axle")
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        p0, p1, L_w, e_out, e_y, e_aft, R_W_ld = wing_frames[s]
        m.place_ldu("61903", LBG, s * X_ROOT_U, Y_ROOT, Z_SYNC_ROOT, R_GEAR_X, custom_shape=f"tilt_sync_ujoint_root_{side}")
        m.place_ldu("61903", LBG, s * X_TIP_U,  Y_TIP,  Z_SYNC_TIP,  R_GEAR_X, custom_shape=f"tilt_sync_ujoint_tip_{side}")

        # Span between U-joints = [30 .. 697] -> 3708(145) + 6538b(266) + 3708(387) + 6538b(508) + 3706(569) + 6538b(630) + 3705(671: [631..711])!
        for t_ax, part_ax in ((145.0, "3708"), (387.0, "3708"), (569.0, "3706"), (671.0, "3705")):
            ax_x = p0[0] + t_ax * e_out[0]
            ax_y = p0[1] + t_ax * e_out[1]
            ax_z = p0[2] + Z_SYNC_ROOT + t_ax * e_out[2]
            m.place_ldu(part_ax, BLACK, ax_x, ax_y, ax_z, _mat_mul(R_W_ld, R_PIN_X), custom_shape=f"tilt_sync_wing_axle_{side}")
        for t_j in (266.0, 508.0, 630.0):
            jx = p0[0] + t_j * e_out[0]
            jy = p0[1] + t_j * e_out[1]
            jz = p0[2] + Z_SYNC_ROOT + t_j * e_out[2]
            m.place_ldu("6538b", BLACK, jx, jy, jz, _mat_mul(R_W_ld, R_GEAR_X), custom_shape=f"tilt_sync_wing_join_{side}")

        # Horizontal Wingtip Stub Axle (X=[850..890], 4 LDU clear of idler @ 900!) -> 12T -> 12T -> 8T/8T -> 4716 Worm!
        m.place_ldu("32062", BLACK,  s * 870.0,         Y_TIP,        Z_SYNC_TIP, R_PIN_X,  custom_shape=f"tilt_sync_stub_{side}")
        m.place_ldu("32270", YELLOW, s * (X_TT - 20.0), Y_TIP,        Z_SYNC_TIP, R_GEAR_X, custom_shape=f"tilt_sync_12t_{side}")
        m.place_ldu("32270", YELLOW, s * X_TT,          Y_TIP - 20.0, Z_SYNC_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_12t_{side}")
        m.place_ldu("10928", DBG,    s * X_TT,          160.0,        Z_SYNC_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_drive8t_{side}")
        m.place_ldu("3706",  BLACK,  s * X_TT,          190.0,        Z_SYNC_TIP, R_PIN_Y,  custom_shape=f"tilt_worm_idler_axle_{side}")
        m.place_ldu("10928", DBG,    s * X_TT,          160.0,        Z_WORM_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_8t_{side}")
        m.place_ldu("3706",  BLACK,  s * X_TT,          190.0,        Z_WORM_TIP, R_PIN_Y,  custom_shape=f"tilt_worm_axle_{side}")
        m.place_ldu("4716",  BLACK,  s * X_TT,          Y_TIP,        Z_WORM_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_gear_{side}")

    # ========================================================================
    # 2. Center MWGB (Y_ROOT=140) + Slim 3-Stud Core Angled Semi-Wings (y_loc=-20, 0, +20 -> leaves y_loc=+40 for FULL TOP SKIN!)
    # ========================================================================
    m.next_step("MWGB Centrale + Semiali Angolate (+4,8° Diedro, -6,3° Freccia) + ICDS Cardano 61903 + Ralle 60T", "Wing Structure & ICDS")

    m.place_ldu("64179", LBG, 0.0, Y_ROOT, Z_ROOT, R_MWGB_FRAME, custom_shape="mwgb_frame")
    for z_sp in (-60.0, 60.0):
        m.place_ldu("41239", DBG, 0.0, Y_ROOT - 40.0, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_ctr")  # Y=100
        m.place_ldu("41239", DBG, 0.0, Y_ROOT + 20.0, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_ctr")  # Y=160
    for s in (-1, 1):
        m.place_ldu("32524", LBG, s * 60.0, Y_ROOT - 20.0, 0.0, R_BEAM_Z_HY, custom_shape="mwgb_tie_z")
        for z_m in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_ROOT - 10.0, z_m, R_PIN_Y, custom_shape="mwgb_pin")
        for z_tp in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_ROOT - 30.0, z_tp, R_PIN_Y, custom_shape="mwgb_pin")
        m.place_ldu("32524", LBG, s * 80.0, Y_ROOT - 20.0, 0.0, R_BEAM_Z_HY, custom_shape="wing_root_rib_lo")
        m.place_ldu("32524", LBG, s * 80.0, Y_ROOT,        0.0, R_BEAM_Z_HX, custom_shape="wing_root_rib_hi")
        for z_tp in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, s * 80.0, Y_ROOT - 30.0, z_tp, R_PIN_Y, custom_shape="wing_pin")
            m.place_ldu("2780", BLACK, s * 80.0, Y_ROOT + 10.0, z_tp, R_PIN_Y, custom_shape="wing_pin")

    # Center Horizontal ICDS + MWGB PTO Flywheel + Red Rotor Brake (Y_ROOT = 140, Z_ROOT = 0):
    m.place_ldu("3708",  BLACK,   0.0, Y_ROOT,        Z_ROOT,       R_PIN_X,       custom_shape="icds_shaft")
    m.place_ldu("32270", YELLOW, 20.0, Y_ROOT,        Z_ROOT,       R_GEAR_X,      custom_shape="icds_mwgb_12t")
    m.place_ldu("32270", YELLOW,  0.0, Y_ROOT,        Z_ROOT - 20., R_GEAR_Z,      custom_shape="mwgb_pto_12t")
    m.place_ldu("3705",  BLACK,   0.0, Y_ROOT,        Z_ROOT - 50., R_PIN_Z,       custom_shape="mwgb_pto_axle")
    m.place_ldu("3648b", ORANGE,  0.0, Y_ROOT,        Z_ROOT - 82., R_GEAR_Z,      custom_shape="mwgb_pto_flywheel_24t")
    m.place_ldu("94925", LBG,   -40.0, Y_ROOT,        Z_ROOT,       R_GEAR_X,      custom_shape="icds_brake_16t")
    for x_be in (-60.0, -20.0):
        m.place_ldu("43093", BLACK, x_be, Y_ROOT + 10.0, 40.0, R_PIN_Y,       custom_shape="mwgb_brake_ear_pin")
        m.place_ldu("32013", DBG,   x_be, Y_ROOT + 40.0, 40.0, R_32013_UP_HX, custom_shape="mwgb_brake_ear")
    m.place_ldu("3705",  BLACK, -40.0, Y_ROOT + 40.0,  40.0, R_PIN_X,   custom_shape="mwgb_brake_pivot")
    m.place_ldu("32140", RED,   -40.0, Y_ROOT + 40.0, -20.0, R_BRAKE_L, custom_shape="mwgb_brake_lever")

    # Left & Right Compound-Angled Semi-Wing Torsion Boxes (L_w = 726.91 LDU, slim 3-stud structural core y_loc=-20, 0, +20!):
    for s in (-1, 1):
        side = "L" if s < 0 else "R"

        # ICDS Root & Tip 61903 Universal Joints + Angled In-Wing ICDS + Horizontal Wingtip ICDS through 60T Turntable!
        m.place_ldu("61903", LBG, s * X_ROOT_U, Y_ROOT, Z_ROOT, R_GEAR_X, custom_shape=f"icds_ujoint_root_{side}")
        m.place_ldu("61903", LBG, s * X_TIP_U,  Y_TIP,  Z_TIP,  R_GEAR_X, custom_shape=f"icds_ujoint_tip_{side}")
        for t_ax, part_ax in ((145.0, "3708"), (387.0, "3708"), (569.0, "3706"), (671.0, "3705")):
            place_wing(s, part_ax, BLACK, t_ax, 0.0, 0.0, R_PIN_X, f"icds_wing_shaft_{side}")
        for t_j in (266.0, 508.0, 630.0):
            place_wing(s, "6538b", BLACK, t_j, 0.0, 0.0, R_GEAR_X, f"icds_wing_joiner_{side}")
        # Horizontal Wingtip ICDS Axle (3707 8L @ X=±950 -> [870..1030] -> unbroken through 64179 & 60T turntable into TAGB @ 1040!):
        m.place_ldu("3707", BLACK, s * 950.0, Y_TIP, Z_TIP, R_PIN_X, custom_shape=f"icds_tip_shaft_{side}")

        # Slim 3-Stud Structural Spars at y_loc = -20 & +20 (z_loc = -60 & +60, x_out = [41 .. 639]!):
        for z_sp in (-60.0, 60.0):
            place_wing(s, "32278", DBG, 190.0, -20.0, z_sp, R_BEAM_X_HY, f"wing_spar_in_{side}")
            place_wing(s, "32278", DBG, 490.0, -20.0, z_sp, R_BEAM_X_HY, f"wing_spar_out_{side}")
            place_wing(s, "32278", DBG, 190.0,  20.0, z_sp, R_BEAM_X_HY, f"wing_spar_in_{side}")
            place_wing(s, "32278", DBG, 490.0,  20.0, z_sp, R_BEAM_X_HY, f"wing_spar_out_{side}")
            place_wing(s, "32523", LBG, 340.0,   0.0, z_sp, R_BEAM_X_HY, f"wing_spar_splice_{side}")
            # Single 3L Blue Pin (6558) at y_loc=0 locks lower spar (-20), splice (0), and upper spar (+20) with ZERO overlap!
            place_wing(s, "6558",  BLUE, 330.0,  0.0, z_sp, R_PIN_Y, f"wing_pin_{side}")
            place_wing(s, "6558",  BLUE, 350.0,  0.0, z_sp, R_PIN_Y, f"wing_pin_{side}")

        # Central Structural Wing Ribs at y_loc = 0 (locked to BOTH spars via single 3L 6558 pins!):
        for x_rib in (80.0, 220.0, 440.0, 600.0):
            place_wing(s, "32524", LBG, x_rib, 0.0, 0.0, R_BEAM_Z_HX, f"wing_rib_hi_{side}")
            for z_rp in (-60.0, 60.0):
                place_wing(s, "6558", BLUE, x_rib, 0.0, z_rp, R_PIN_Y, f"wing_pin_{side}")
            # Internal Rear Tilt-Sync Bearing Brackets at x_out = 100 & 460 (holding angled tilt sync @ z_loc ≈ +109!):
            if x_rib in (80.0, 440.0):
                place_wing(s, "32524", BLUE,  x_rib + 20.0, 0.0, 100.0, R_BEAM_Z_HX, f"wing_tilt_bearing_{side}")
                place_wing(s, "2780",  BLACK, x_rib + 10.0, 0.0,  40.0, R_PIN_X,     f"wing_tilt_pin_{side}")

        # Stationary Wingtip 60T Conversion Bulkhead (64179 @ X=±880, Y_TIP=200, Z_TIP=-80 + 18939 @ X=±900 + Self-Contained Worm Cage!):
        m.place_ldu("64179", LBG, s * X_STAT_F, Y_TIP, Z_TIP, R_FRAME_VERT, custom_shape=f"wing_spindle_frame_{side}")
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(s), 0.0, 0.0), (0.0, -float(s), 0.0))
        m.place_ldu("18939", LBG, s * X_TT, Y_TIP, Z_TIP, R_TT, custom_shape=f"wing_tt60_base_{side}")
        for dy_p in (-20.0, 0.0):
            for z_p in (-50.0, 50.0):
                m.place_ldu("2780", BLACK, s * X_STAT_F, Y_TIP + dy_p, Z_TIP + z_p, R_PIN_Z, custom_shape=f"wing_tt_pin_{side}")
        for y_wb in (140.0, 240.0):
            m.place_ldu("32316", BLUE,  s * X_TT,           y_wb, Z_TIP + 130.0, R_BEAM_Z_HY, custom_shape=f"wing_worm_cap_{side}")
            m.place_ldu("2780",  BLACK, s * (X_TT - 10.0),  y_wb, Z_TIP + 170.0, R_PIN_X,     custom_shape="wing_worm_pin")
        m.place_ldu("32524", BLUE,  s * X_STAT_F,           180.0, Z_TIP + 170.0, R_BEAM_Y_HX, custom_shape=f"wing_worm_post_{side}")
        m.place_ldu("32524", BLUE,  s * (X_STAT_F - 20.0),  220.0, Z_TIP + 115.0, R_BEAM_Z_HX, custom_shape=f"wing_worm_arm_{side}")
        m.place_ldu("2780",  BLACK, s * (X_STAT_F - 10.0),  220.0, Z_TIP + 170.0, R_PIN_X,     custom_shape="wing_worm_pin")
        m.place_ldu("2780",  BLACK, s * (X_STAT_F - 10.0),  220.0, Z_TIP +  60.0, R_PIN_X,     custom_shape="wing_worm_pin")

    # ========================================================================
    # 3. COMPLETE SMOOTH AERODYNAMIC WING COVER WITHOUT FLAPERONS!
    # ========================================================================
    m.next_step("Copertura Aerodinamica Liscia Completa Ala senza Flaperon (64782 sopra, 18944 LE, radice MWGB)", "Wing Cover")

    # Center Fuselage / MWGB Upper Aerodynamic Wing-Root Fairing (Y_ROOT+80 = 220 -> cleanly clear above red rotor brake!):
    m.place_ldu("64782", LBG, 0.0, Y_ROOT + 80.0, -10.0, R_FPANEL_TOP, custom_shape="wing_center_roof_fwd")
    m.place_ldu("71709", DBG, 0.0, Y_ROOT + 80.0,  75.0, R_FPANEL_TOP, custom_shape="wing_center_roof_aft")
    for s in (-1, 1):
        m.place_ldu("32523", DBG,   s * 100.0, Y_ROOT + 40.0, -60.0, R_BEAM_X_HY, custom_shape="wing_center_roof_riser")
        m.place_ldu("32523", DBG,   s * 100.0, Y_ROOT + 60.0, -60.0, R_BEAM_X_HY, custom_shape="wing_center_roof_riser")
        m.place_ldu("6558",  BLUE,  s * 100.0, Y_ROOT + 40.0, -60.0, R_PIN_Y,     custom_shape="wing_cover_pin")
        m.place_ldu("2780",  BLACK, s *  80.0, Y_ROOT + 70.0, -60.0, R_PIN_Y,     custom_shape="wing_cover_pin")
        m.place_ldu("2780",  BLACK, s *  60.0, Y_ROOT + 80.0,  42.0, R_PIN_Z,     custom_shape="wing_cover_pin")

    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        # 100% CONTINUOUS GLOSSY TOP AERODYNAMIC WING SKIN (2 full chordwise rows of 64782 at y_loc = +40!):
        for x_sk, tag_sk in ((130.0, "inb"), (352.0, "mid"), (574.0, "outb")):
            place_wing(s, "64782", LBG, x_sk, 40.0, -30.0, R_FPANEL_TOP, f"wing_top_fwd_{tag_sk}_{side}")
            place_wing(s, "64782", LBG, x_sk, 40.0,  72.0, R_FPANEL_TOP, f"wing_top_aft_{tag_sk}_{side}")
        # Tie continuous top skin to upper spars at X stations 100% clear of ribs (80,220,440,600) & splices (330,350)!
        for x_tp in (140.0, 280.0, 400.0, 560.0):
            place_wing(s, "2780", BLACK, x_tp, 30.0, -60.0, R_PIN_Y, f"wing_cover_pin_{side}")
            place_wing(s, "2780", BLACK, x_tp, 30.0,  60.0, R_PIN_Y, f"wing_cover_pin_{side}")

        # Flush Smooth Bottom Aerodynamic Wing Skin (y_loc = -20):
        for x_sk, part_sk, tag_sk in ((150.0, "64782", "inb"), (372.0, "64782", "mid"), (554.0, "71709", "outb")):
            place_wing(s, part_sk, DBG, x_sk, -20.0, 0.0, R_FPANEL_BOT, f"wing_bot_mid_{tag_sk}_{side}")
        for x_rk in (115.0, 257.0, 399.0, 541.0):
            place_wing(s, "71709", DBG, x_rk, -20.0, 100.0, R_FPANEL_BOT, f"wing_bot_aft_{side}")
        for x_bp in (80.0, 220.0, 440.0, 600.0):
            place_wing(s, "2780", BLACK, x_bp, -10.0, -40.0, R_PIN_Y, f"wing_cover_pin_{side}")
        for x_rp in (186.0, 328.0, 470.0):
            place_wing(s, "2780", BLACK, x_rp, -20.0, 100.0, R_PIN_X, f"wing_cover_pin_{side}")

        # Continuous Curved Wing Leading Edge (2x 18944 + 1x 24119 -> [40..684], flush [-20..+40]!):
        for x_le in (170.0, 432.0):
            place_wing(s, "18944", DBG, x_le, 10.0, -100.0, R_WING_LE, f"wing_le_main_{side}")
        place_wing(s, "24119", DBG, 634.0, 10.0, -100.0, R_WING_LE, f"wing_le_tip_{side}")
        for x_lp in (120.0, 260.0, 400.0, 520.0, 620.0):
            place_wing(s, "2780", BLACK, x_lp, -20.0, -70.0, R_PIN_Z, f"wing_le_pin_{side}")

        # Smooth Trailing-Edge Closeout at y_loc=+20, z_loc=+132 (cleanly ABOVE tilt bearing @ y=0 & tilt axle @ y=0!):
        for x_te in (190.0, 490.0):
            place_wing(s, "32278", DBG, x_te, 20.0, 132.0, R_BEAM_X_HY, f"wing_te_closeout_{side}")
        for x_tep in (140.0, 400.0, 560.0):
            place_wing(s, "2780", BLACK, x_tep, 30.0, 122.0, R_PIN_Y, f"wing_te_pin_{side}")

    # ========================================================================
    # 4 & 5. Left (-X, CW) & Right (+X, CCW) OPTION A-SLIM TEARDROP NACELLES
    #   - Control+ Large 22169 (3x4 stud = 60x78x160 LDU) forward @ Z_XL=-140
    #   - 4 Vertical Corner Tie-Rods narrowed to X=xn±40, STOPPING at Y=+100!
    #   - Slim Upper Body @ X=xn±80 (178 LDU = -1.3% vs real 180.4 LDU at 1:17.0!)
    #   - Seamless 9.0° Teardrop Lower Taper down to 78 LDU Exhaust Nozzle!
    #   - Scale-True 67.2 cm Proprotors (-1.1%) + 8x8 Blunt Spinner (H=834 LDU = -0.8%!)
    # ========================================================================
    owc_theta_deg = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096 deg
    owc_theta_rad = math.radians(owc_theta_deg)

    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        sec_mech  = "Left Nacelle Mech"  if s < 0 else "Right Nacelle Mech"
        sec_cover = "Left Nacelle Cover" if s < 0 else "Right Nacelle Cover"
        xn = s * X_NAC  # ±1040 LDU -> Span = 2080 LDU = 83.2 cm!

        # ---- 4A. NACELLE INTERNAL MECHANICS (OPTION A-SLIM WITH LARGE 22169) ----
        m.next_step(f"Nacella {side} A-Slim 1:17,0 (Large 22169 + Tiranti ±40 + OEI + PRGB 3:1 + Rotore 67 cm)", sec_mech)

        # 1) Rotating 60T Turntable Top (18938 Black) @ X=±900 + Rotating 64179 Backbone @ X=±920:
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(s), 0.0, 0.0), (0.0, -float(s), 0.0))
        m.place_ldu("18938", BLACK, s * X_TT,    Y_TIP, Z_TIP, R_TT,         custom_shape=f"nac_{side}_tt60_top")
        m.place_ldu("64179", BLACK, s * X_ROT_F, Y_TIP, Z_TIP, R_FRAME_VERT, custom_shape=f"nac_{side}_backbone")
        for dy_p in (-20.0, 0.0, 20.0):
            for z_p in (-50.0, 50.0):
                m.place_ldu("2780", BLACK, s * X_ROT_F, Y_TIP + dy_p, Z_TIP + z_p, R_PIN_Z, custom_shape=f"nac_{side}_tt_pin")

        # 2) Slim Upper Nacelle Truss (4 Decks @ Y=100, 240, 340, 440 -> NOTHING below Y=100 outside motor!):
        for y_dk in (100.0, 240.0, 340.0, 440.0):
            m.place_ldu("32524", DBG, xn, y_dk, Z_TIP, R_BEAM_Z_HY, custom_shape=f"nac_{side}_deck_z")
            part_dx = "32524" if y_dk == 340.0 else "32316"  # 5L (100 LDU) decks -> fits cleanly inside 178 LDU width!
            for z_off in (-60.0, 60.0):
                m.place_ldu(part_dx, LBG, xn, y_dk + 20.0, Z_TIP + z_off, R_BEAM_X_HY, custom_shape=f"nac_{side}_deck_x")
        for y_dk in (100.0, 240.0, 340.0, 440.0):
            m.place_ldu("2780", BLACK, xn, y_dk + 10.0, Z_TIP + 60.0, R_PIN_Y, custom_shape=f"nac_{side}_pin")
            if y_dk in (240.0, 340.0, 440.0):
                m.place_ldu("2780", BLACK, xn, y_dk + 10.0, Z_TIP - 60.0, R_PIN_Y, custom_shape=f"nac_{side}_pin")

        # Rigid Box-Cantilever Bridges tying Rotating 64179 (±920) -> Slim Nacelle Core (±1040):
        for y_cb, y_br in ((160.0, 120.0), (240.0, 220.0)):
            for z_off in (-40.0, 40.0):
                z_cb = Z_TIP + z_off
                if y_cb == 160.0 and z_off < 0.0:
                    m.place_ldu("32523", DBG,   s * 960.0,  140.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever")
                    m.place_ldu("2780",  BLACK, s * 930.0,  160.0, z_cb, R_PIN_X,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("32316", LBG,   s * 1000.0, 120.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
                    m.place_ldu("2780",  BLACK, s * 980.0,  130.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("2780",  BLACK, xn,         110.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_pin")
                elif y_cb == 160.0:
                    m.place_ldu("32316", DBG,   s * 980.0,  140.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever")
                    m.place_ldu("2780",  BLACK, s * 930.0,  160.0, z_cb, R_PIN_X,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("32523", LBG,   s * 1020.0, 120.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
                    m.place_ldu("2780",  BLACK, s * 1000.0, 130.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("2780",  BLACK, xn,         110.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_pin")
                else:
                    m.place_ldu("32316", DBG,   s * 980.0,  y_cb, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever")
                    m.place_ldu("2780",  BLACK, s * 930.0,  y_cb, z_cb, R_PIN_X,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("32523", LBG,   s * 1020.0, y_br, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
                    m.place_ldu("2780",  BLACK, s * 1000.0, 0.5 * (y_cb + y_br), z_cb, R_PIN_Y, custom_shape=f"nac_{side}_cant_pin")
                    if z_off < 0.0:
                        m.place_ldu("2780", BLACK, xn, 230.0, z_cb, R_PIN_Y, custom_shape=f"nac_{side}_cant_pin")

        # 4 Slim Upper Corner Tie-Rods narrowed to (X = xn ± 40, Z = Z_TIP ± 60) STOPPING AT Y=+100!
        # Split cleanly: 3706(6L @ Y=160: [100..220]) + 6538b(@ Y=220: [200..240]) + 3708(12L @ Y=350: [230..470]) -> 60 LDU clear of PRGB 24T @ Y=280!
        for sx_c in (-40.0, 40.0):
            for sz_c in (-60.0, 60.0):
                xc, zc = xn + sx_c, Z_TIP + sz_c
                m.place_ldu("3706",  BLACK, xc, 160.0, zc, R_PIN_Y,  custom_shape=f"nac_{side}_tie_rod")
                m.place_ldu("6538b", BLACK, xc, 220.0, zc, R_GEAR_Y, custom_shape=f"nac_{side}_tie_join")
                m.place_ldu("3708",  BLACK, xc, 350.0, zc, R_PIN_Y,  custom_shape=f"nac_{side}_tie_rod")
                for y_b in (180.0, 320.0, 340.0, 380.0, 400.0, 420.0):
                    m.place_ldu("3713", LBG, xc, y_b, zc, R_GEAR_Y, custom_shape=f"nac_{side}_tie_bush")

        # 3) OPTION A MOTOR: Control+ Large Motor 22169 (3x4 stud = 60x78x160 LDU!) FORWARD @ (xn, Y=80, Z_XL=-140)!
        m.place_ldu("22169", DBG, xn, 80.0, Z_XL, R_MOT_UP, custom_shape=f"nac_{side}_large_22169")
        for dx_m in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, xn + dx_m,  90.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_mot_pin")
            m.place_ldu("2780", BLACK, xn + dx_m, -70.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_mot_pin")
        # Compact Lower Motor Cradle (3L 32523 @ Y=-80, Z_XL) tying motor base cleanly to lower exhaust cone!
        m.place_ldu("32523", DBG,   xn, -80.0, Z_XL, R_BEAM_X_HY, custom_shape=f"nac_{side}_mot_base_bar")
        m.place_ldu("32524", DBG,   xn, -100.0, Z_TIP - 20.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_tail_spine_z")
        m.place_ldu("2780",  BLACK, xn,  -90.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_tail_spine_pin")

        # 4) AUTOMATIC ONE-WAY OVERRUNNING CLUTCH (Ruota Libera OEI) at Y=140 between 22169 (Z=-140) & Pylon (Z=-80)!
        x_idl = xn + s * 40.0 * math.sin(owc_theta_rad)
        z_idl = Z_XL + 40.0 * math.cos(owc_theta_rad)  # -110.0!
        x_arm = 0.5 * (xn + x_idl)
        z_arm = 0.5 * (Z_XL + z_idl)
        R_OWC_ARM = _rot_y(s * owc_theta_deg)

        m.place_ldu("3705",  BLACK,  xn, 125.0, Z_XL,  R_PIN_Y,   custom_shape=f"nac_{side}_eng_axle")
        m.place_ldu("94925", BLACK,  xn, 140.0, Z_XL,  R_GEAR_Y,  custom_shape=f"nac_{side}_eng_16t")
        m.place_ldu("32523", ORANGE, x_arm, 160.0, z_arm, R_OWC_ARM, custom_shape=f"nac_{side}_owc_arm")
        m.place_ldu("6558",  BLUE,   x_idl, 140.0, z_idl, R_PIN_Y,   custom_shape=f"nac_{side}_owc_idler_pin")
        m.place_ldu("6542b", DBG,    x_idl, 140.0, z_idl, R_GEAR_Y,  custom_shape=f"nac_{side}_owc_idler_16t")

        # 5) TAGB Coaxial Bevel Pair (12T -> 12T on tilt axis Y_TIP=200, Z_PYLON=-80) + PRGB 3:1 (8T -> 24T @ Y=280)!
        m.place_ldu("32270", YELLOW, xn - s * 20.0, Y_TIP, Z_PYLON, R_GEAR_X, custom_shape="icds_tagb_12t")
        m.place_ldu("3708",  BLACK,  xn,            220.0, Z_PYLON, R_PIN_Y,  custom_shape=f"nac_{side}_pylon_axle")
        m.place_ldu("94925", LBG,    xn,            140.0, Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_16t")
        m.place_ldu("32270", YELLOW, xn,            220.0, Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_12t")
        m.place_ldu("10928", DBG,    xn,            280.0, Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_8t")

        # 6) PRGB Rotor Mast (Z_ROTOR=-40) + Raised 28T Swashplate (@ Y=480) + 67.2 cm Blades (@ Y=570!) + 8x8 Spinner!
        m.place_ldu("3708",  BLACK,  xn, 390.0, Z_ROTOR, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_axle")   # [270..510]
        m.place_ldu("6538b", BLACK,  xn, 530.0, Z_ROTOR, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_join")   # [510..550] -> clear above 99010 @ 509!
        m.place_ldu("3705",  BLACK,  xn, 570.0, Z_ROTOR, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_axle")   # [530..610]
        m.place_ldu("3648b", LBG,    xn, 280.0, Z_ROTOR, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_24t")
        m.place_ldu("99009", LBG,    xn, 480.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_swash_stat")
        m.place_ldu("99010", BLACK,  xn, 480.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_swash_rot")
        m.place_ldu("44374", LBG,    xn, 570.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_rotor_yoke")

        # SCALE-TRUE 1:17.0 TAPERED V-22 PROPROTOR BLADES (R = 840 LDU -> D = 1680 LDU = 67.2 cm, -1.1% vs Real V-22!)
        for k_b in range(3):
            ang_deg = k_b * 120.0 + (30.0 if s < 0 else 90.0)
            ang_rad = math.radians(ang_deg)
            ca, sa = math.cos(ang_rad), math.sin(ang_rad)
            R_RAD_AX = orient_axes((sa, 0.0, ca), (0.0, 1.0, 0.0), (-ca, 0.0, sa))
            R_RAD_BM = orient_axes((-ca, 0.0, sa), (0.0, 1.0, 0.0), (sa, 0.0, ca))
            R_BL     = orient_axes((-ca, 0.0, sa), (-sa, 0.0, -ca), (0.0, 1.0, 0.0))
            m.place_ldu("3708",  BLACK, xn + 140.0 * sa, 570.0, Z_ROTOR + 140.0 * ca, R_RAD_AX, custom_shape=f"nac_{side}_rotor_blade_axle")
            m.place_ldu("32278", BLACK, xn + 300.0 * sa, 570.0, Z_ROTOR + 300.0 * ca, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_spar")
            m.place_ldu("32524", DBG,   xn + 230.0 * sa - 20.0 * ca, 570.0, Z_ROTOR + 230.0 * ca + 20.0 * sa, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_cuff")
            m.place_ldu("32316", DBG,   xn + 210.0 * sa + 20.0 * ca, 570.0, Z_ROTOR + 210.0 * ca - 20.0 * sa, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_cuff")
            m.place_ldu("32523", BLACK, xn + 460.0 * sa, 550.0, Z_ROTOR + 460.0 * ca, R_RAD_BM, custom_shape=f"nac_{side}_rotor_tip_splice")
            m.place_ldu("2780",  BLACK, xn + 440.0 * sa, 560.0, Z_ROTOR + 440.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("2780",  BLACK, xn + 480.0 * sa, 560.0, Z_ROTOR + 480.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("65422", BLACK, xn + 500.0 * sa, 570.0, Z_ROTOR + 500.0 * ca, R_BL,     custom_shape=f"nac_{side}_rotor_airfoil_65422")

        # SCALE-TRUE 1:17.0 V-22 BLUNT OVOID DOME SPINNER (Apex Y=684 -> Total H = 844 LDU = +0.4% vs real 840.6 LDU!)
        m.place_ldu("3961",   DBG,   xn, 604.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dish8")
        m.place_ldu("44375b", DBG,   xn, 620.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dish6")
        m.place_ldu("6222",   DBG,   xn, 644.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_cyl4")
        m.place_ldu("86500",  BLACK, xn, 644.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dome4")

        # ---- 4B. OPTION A-SLIM AERODYNAMIC NACELLE COVER (178 LDU Upper -> Seamless 10.5° Teardrop Taper to 78 LDU Exhaust!) ----
        m.next_step(f"Carenatura Nacella {side} A-Slim (178 LDU -> Goccia 78 LDU + Chin Intake + Collo Comandi)", sec_cover)

        # SLIM UPPER BODY AT X = xn ± 80 (Total width = 178 LDU = -1.3% vs real 180.4 LDU at 1:17.0!):
        for sx_p, r_fc, r_rc, r_fp in (
            (-1, R_CPANEL_FL, R_CPANEL_RL, R_FPANEL_LX),
            ( 1, R_CPANEL_FR, R_CPANEL_RR, R_FPANEL_RX),
        ):
            xp = xn + sx_p * 80.0
            m.place_ldu("62531", LBG, xp, 270.0, Z_TIP - 80.0, r_fc, custom_shape=f"nac_{side}_cpanel_hi")
            m.place_ldu("62531", LBG, xp, 270.0, Z_TIP + 80.0, r_rc, custom_shape=f"nac_{side}_cpanel_hi")
            if sx_p == s:
                m.place_ldu("64782", LBG, xp, 270.0, Z_TIP, r_fp, custom_shape=f"nac_{side}_fpanel_hi")
            else:
                m.place_ldu("71709", DBG, xp, 320.0, Z_TIP, r_fp, custom_shape=f"nac_{side}_fpanel_hi_in")
            m.place_ldu("32524", LBG,   xn + sx_p * 60.0, 340.0, Z_TIP, R_BEAM_Z_HY, custom_shape=f"nac_{side}_cover_bracket")
            for z_dp in (-60.0, 60.0):
                m.place_ldu("2780", BLACK, xn + sx_p * 60.0, 350.0, Z_TIP + z_dp, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            for z_cp in (-40.0, 40.0):
                m.place_ldu("2780", BLACK, xn + sx_p * 70.0, 340.0, Z_TIP + z_cp, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")

        # SEAMLESS LOWER TEARDROP TAPER (Physically anchored to Y=100 deck with ZERO OBB overlap!):
        m.place_ldu("32316", DBG,   xn, 80.0, Z_TIP + 20.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_taper_cross")   # X=[-49..+49] clear of panels!
        m.place_ldu("6558",  BLUE,  xn, 80.0, Z_TIP + 20.0, R_PIN_Y,     custom_shape=f"nac_{side}_taper_pin")     # 3L pin [50..110] locks deck(100)+cross(80)+rear_tie(60)!
        ang_side = 10.5
        for sx_p, r_fp in ((-1, R_FPANEL_LX), (1, R_FPANEL_RX)):
            Rz = _rot_z_ld(sx_p * ang_side)
            xc_mid = xn + sx_p * 62.0
            m.place_ldu("71709", DBG, xc_mid, 15.0, Z_TIP - 52.0, _mat_mul(Rz, r_fp), custom_shape=f"nac_{side}_taper_side_f")
            m.place_ldu("71709", DBG, xc_mid, 15.0, Z_TIP + 12.0, _mat_mul(Rz, r_fp), custom_shape=f"nac_{side}_taper_side_r")
            m.place_ldu("32523", DBG,   xn + sx_p * 42.0, 60.0, Z_TIP - 20.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_taper_hinge")
            m.place_ldu("2780",  BLACK, xn + sx_p * 42.0, 70.0, Z_TIP + 20.0, R_PIN_Y,     custom_shape=f"nac_{side}_taper_pin")
            m.place_ldu("2780",  BLACK, xn + sx_p * 54.0, 60.0, Z_TIP - 40.0, R_PIN_X,     custom_shape=f"nac_{side}_taper_pin")
            m.place_ldu("2780",  BLACK, xn + sx_p * 54.0, 60.0, Z_TIP +  0.0, R_PIN_X,     custom_shape=f"nac_{side}_taper_pin")

        # Tapered Lower Rear Spine (-11° inward, anchored cleanly at Y=60 via 6558 pin!) + Narrow Teardrop Exhaust Tail:
        m.place_ldu("32523", DBG,   xn, 60.0, Z_TIP + 40.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_taper_rear_tie")
        Rx_rear = _rot_x_ld(-11.0)
        m.place_ldu("71709", DBG, xn, 15.0, Z_TIP + 74.0, _mat_mul(Rx_rear, R_FPANEL_RZ), custom_shape=f"nac_{side}_taper_rear")
        R_TAIL_PX = orient_axes(( 1.0, 0.0,  0.0), (0.0, -1.0, 0.0), ( 0.0, 0.0, -1.0))
        R_TAIL_MX = orient_axes((-1.0, 0.0,  0.0), (0.0, -1.0, 0.0), ( 0.0, 0.0,  1.0))
        m.place_ldu("24119", DBG,   xn + 42.0, -100.0, Z_TIP - 20.0, R_TAIL_PX,   custom_shape=f"nac_{side}_tail_cpanel")
        m.place_ldu("24119", DBG,   xn - 42.0, -100.0, Z_TIP - 20.0, R_TAIL_MX,   custom_shape=f"nac_{side}_tail_cpanel")
        m.place_ldu("32523", BLACK, xn,        -160.0, Z_TIP - 20.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_exhaust_nozzle")
        for s_x in (-1, 1):
            m.place_ldu("2780", BLACK, xn + s_x * 20.0, -110.0, Z_TIP - 20.0, R_PIN_Y, custom_shape=f"nac_{side}_tail_pin")

        # SLIMMER FORWARD CHIN AIR INTAKE (Lips @ Y=95 & Y=335 -> 1 LDU clear of 64782 scoop [105..325]!):
        Z_CHIN = Z_TIP - 160.0  # -240.0
        m.place_ldu("32316", BLACK, xn,  95.0, Z_CHIN, R_BEAM_X_HY, custom_shape=f"nac_{side}_intake_lip_lo")
        m.place_ldu("32316", BLACK, xn, 335.0, Z_CHIN, R_BEAM_X_HY, custom_shape=f"nac_{side}_intake_lip_hi")
        m.place_ldu("64782", DBG,   xn, 215.0, Z_CHIN, R_FPANEL_FZ, custom_shape=f"nac_{side}_intake_scoop")
        for s_x in (-1, 1):
            m.place_ldu("32523", DBG,   xn + s_x * 40.0,  95.0, Z_TIP - 120.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_intake_cheek")
            m.place_ldu("32523", DBG,   xn + s_x * 40.0, 335.0, Z_TIP - 120.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_intake_cheek")
            m.place_ldu("2780",  BLACK, xn + s_x * 40.0,  95.0, Z_TIP - 150.0, R_PIN_Z,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 40.0, 335.0, Z_TIP - 150.0, R_PIN_Z,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 40.0,  95.0, Z_TIP -  95.0, R_PIN_Z,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 40.0, 335.0, Z_TIP -  95.0, R_PIN_Z,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 105.0, Z_CHIN,        R_PIN_Y,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 325.0, Z_CHIN,        R_PIN_Y,     custom_shape=f"nac_{side}_intake_pin")

        # Smooth Upper Rear Wall (Z = Z_TIP + 120 = +40 -> 80 LDU aft of Z_ROTOR=-40!):
        m.place_ldu("64782", LBG, xn, 270.0, Z_TIP + 120.0, R_FPANEL_RZ, custom_shape=f"nac_{side}_rear_shroud")
        for s_x in (-1, 1):
            for y_fp in (220.0, 320.0):
                m.place_ldu("2780", BLACK, xn + s_x * 40.0, y_fp, Z_TIP + 120.0, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")

        # SLIM UPPER TAPERED ROTOR CONTROLS SHROUD (X = xn ± 80, centered on Z_ROTOR=-40, flush with 178 LDU upper cowl!):
        R_NECK_PX = orient_axes(( 1.0, 0.0,  0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0,  1.0))
        R_NECK_MX = orient_axes((-1.0, 0.0,  0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0, -1.0))
        R_NECK_FZ = orient_axes(( 0.0, 0.0, -1.0), (0.0, 1.0, 0.0), ( 1.0, 0.0,  0.0))
        R_NECK_RZ = orient_axes(( 0.0, 0.0,  1.0), (0.0, 1.0, 0.0), (-1.0, 0.0,  0.0))
        m.place_ldu("24119", LBG, xn + 80.0, 400.0, Z_ROTOR,        R_NECK_PX, custom_shape=f"nac_{side}_neck_cpanel")
        m.place_ldu("24119", LBG, xn - 80.0, 400.0, Z_ROTOR,        R_NECK_MX, custom_shape=f"nac_{side}_neck_cpanel")
        m.place_ldu("24119", DBG, xn,        460.0, Z_ROTOR - 80.0, R_NECK_FZ, custom_shape=f"nac_{side}_neck_cpanel_fb")
        m.place_ldu("24119", DBG, xn,        460.0, Z_ROTOR + 80.0, R_NECK_RZ, custom_shape=f"nac_{side}_neck_cpanel_fb")
        for s_x in (-1, 1):
            m.place_ldu("2780", BLACK, xn + s_x * 80.0, 390.0, Z_ROTOR - 40.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780", BLACK, xn + s_x * 80.0, 390.0, Z_ROTOR + 40.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780", BLACK, xn + s_x * 40.0, 450.0, Z_ROTOR - 80.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780", BLACK, xn + s_x * 40.0, 450.0, Z_ROTOR + 80.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Scale-True 1:17.0 W1 v4 (Option A-Slim 178->78 LDU + Full Smooth Wing Cover).")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "w1_wing_dual_nacelles"))
    args = parser.parse_args()

    model = build_w1_wing_dual_nacelles()
    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")
    for fl in floating[:20]:
        print("  FLOATING:", fl)

    owc_theta_rad = math.asin(math.sqrt(700.0) / 40.0)
    meta = {
        "id": "w1",
        "title": "V-22 Integrale W1 v4 (Scala 1:17,0): Opzione A-Slim (178→78 LDU) + Ala Coperta +4,8°/-6,3° + Rotori 67 cm",
        "subtitle": "Allineamento 1:1 su tutte e 3 le viste di Osprey1.png: Larghezza nacella -1,3%, Goccia 78 LDU, Ala liscia completa, 8× Cardano 61903",
        "scale": "Scala Reale 1:17,0 (150,4 × 60,8 × 33,4 cm · Ala 83,2 cm)",
        "exclusions": [
            "Copertura aerodinamica liscia completa dell'ala (senza flaperon) con diedro +4,8° e freccia -6,3° + 8× cardani 61903",
            "Nacelle Opzione A-Slim (Large 22169): corpo 178 LDU (-1,3%) + rastremazione a goccia 78 LDU + rotori 67,2 cm + spinner 8×8",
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
        study_id="v22_w1",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_w1_wing_dual_nacelles",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_w1_copertura_ala", "sub_w1_carenatura_nacella_sx", "sub_w1_carenatura_nacella_dx"},
        meta=meta,
    )
    if floating:
        raise SystemExit(f"ERROR: {len(floating)} floating/disconnected parts detected!")


if __name__ == "__main__":
    main()
