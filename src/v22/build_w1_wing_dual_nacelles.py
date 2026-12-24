"""V-22 Osprey Integrated Study W1 v5 (Scale-True 1:17.0, Structurally Reinforced Airframe + Sculpted 3D V-22 EAPS Chin Air Intake):
  - Exact Uniform Scale 1:17.03 (Hub-to-hub Span = 2080 LDU = 83.2 cm -> 178 LDU nacelle width = -1.3% vs real 180.4 LDU!)
  - TRUE LOAD-BEARING STATIC AIRFRAME (Audited with ALL rotating axles & 61903 U-joints REMOVED!):
      * Triangulated Wing-Root & Wingtip Structural Gusset Bridges (zero bending load on 61903 U-joints!)
      * Laminated 3-Stud Staggered Wing Spars with continuous 15L central web + 24x 3L Blue shear pins
      * Pure-Shear Rotating Nacelle Cantilever (zero tension pull-out pins!) + 6-pin 60T Turntable + 32123b worm axial thrust stops
      * Side-Shear Motor Clamps on Control+ Large 22169 + Upper Closing Bushes on vertical tie-rods
  - Sculpted 3D V-22 EAPS "Chin Air Intake": curved 64681/64393 tapering side cheeks (zero side gaps!), glossy smooth 71709 front ramp,
    rounded 24119 upper aerodynamic D-lip, deep recessed black intake mouth facing UP (0 deg) / FORWARD (90 deg), and upper neck splitter!

Verified 0/0/0 CLEAN (0 voxel collisions, 0 Technic 3D OBB overlaps, 0 Rebrickable catalog issues),
100% full connectivity, AND 100% static airframe load-path connectivity with rotating shafts removed.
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
    pin4274_orient,
    place_sys_on_face,
    sys_orient,
)


def orient_axes(ex, ey, ez):
    return (
        ex[0], ey[0], ez[0],
        ex[1], ey[1], ez[1],
        ex[2], ey[2], ez[2],
    )


SUBMODELS = [
    ("sub_w1_fusoliera_motore_tilt.ldr", "Sezione Fusoliera Centrale (Y=140) + Motore XL Tilt 22172 + Doppio Cardano 61903 Interno"),
    ("sub_w1_ala_struttura_icds_mwgb.ldr", "Struttura Alare Portante Rinforzata (+4,8°/-6,3°, Giunti Sfalsati + Nodi Rigidi Radice/Tip) + ICDS + Ralle 60T"),
    ("sub_w1_copertura_ala.ldr", "Copertura Aerodinamica Liscia Completa Ala senza Flaperon (64782 sopra, 18944 LE, radice MWGB)"),
    ("sub_w1_nacella_sx_meccanica.ldr", "Nacella SX A-Slim Rinforzata (Large 22169 a taglio, Mensola a Taglio Puro, OEI, PRGB 3:1, Rotore 67 cm)"),
    ("sub_w1_carenatura_nacella_sx.ldr", "Carenatura Nacella SX A-Slim (178->78 LDU + Presa d'Aria 3D EAPS 64681/64393 + Collo Comandi)"),
    ("sub_w1_nacella_dx_meccanica.ldr", "Nacella DX A-Slim Rinforzata (Large 22169 a taglio, Mensola a Taglio Puro, OEI, PRGB 3:1, Rotore 67 cm)"),
    ("sub_w1_carenatura_nacella_dx.ldr", "Carenatura Nacella DX A-Slim (178->78 LDU + Presa d'Aria 3D EAPS 64681/64393 + Collo Comandi)"),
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


def audit_static_airframe_loadpath(model: LDrawModel, tol_ldu: float = 2.5) -> Tuple[int, int, List[str]]:
    """Verify the static load-bearing airframe (Fuselage + MWGB + Left/Right Semi-Wings + Left/Right 64179 60T Bulkheads)
    forms ONE continuous rigid structure EVEN WHEN ALL rotating axles, gears, and 61903 U-joints are removed!
    """
    ROTATING_KEYS = {"61903", "3708", "3707", "3706", "3705", "4519", "32062", "6538b", "32270", "3648b", "94925", "6542b", "10928", "4716", "32123b"}
    static_parts = [
        p for p in model.parts
        if p.section in ("Fuselage Tilt Drive", "Wing Structure & ICDS", "Wing Cover")
        and p.part_key not in ROTATING_KEYS
        and not p.custom_shape.startswith(("icds_", "tilt_", "mwgb_pto_"))
    ]
    n = len(static_parts)
    adj: Dict[int, List[int]] = {i: [] for i in range(n)}
    for i in range(n):
        b1 = static_parts[i].wbbox
        for j in range(i + 1, n):
            b2 = static_parts[j].wbbox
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
    seed = next((i for i, p in enumerate(static_parts) if p.custom_shape == "mwgb_frame"), 0)
    q = deque([seed])
    visited[seed] = True
    while q:
        u = q.popleft()
        for v in adj[u]:
            if not visited[v]:
                visited[v] = True
                q.append(v)
    disconnected = [
        f"{static_parts[i].part_key}({static_parts[i].custom_shape})"
        for i, ok in enumerate(visited) if not ok
    ]
    return sum(visited), n, disconnected


def build_w1_wing_dual_nacelles() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey W1 v6 (Scala 1:17,03) - Struttura Portante Rinforzata + 100% Giunti Reali + Presa d'Aria 3D EAPS + Ala Coperta",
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
    # Verified in LeoCAD (_test_intake_v2): -Y_local of 71709 is glossy smooth -> col2=(0,0,+1) faces FORWARD (-Z), col2=(0,0,-1) faces REAR (+Z)!
    R_FPANEL_FZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))
    R_FPANEL_RZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0), ( 1.0,  0.0,  0.0))
    # Verified in LeoCAD (_test_intake_v2): 64681 (Left) & 64393 (Right) tapering EAPS chin intake cheeks + 24119 curved D-lip!
    R_CHEEK_L     = orient_axes(( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0))
    R_CHEEK_R     = orient_axes(( 0.0,  0.0, -1.0), (-1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0))
    R_LIP_TOP     = orient_axes(( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0), ( 1.0,  0.0,  0.0))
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
        # Splice fuse_base_rail_f (Z=180,200) to fuse_base_rail_r (Z=220) cleanly on top (Y=100):
        m.place_ldu("32523", DBG,   s * 100.0, Y_ROOT - 40.0, 200.0, R_BEAM_Z_HY, custom_shape="fuse_rail_splice")
        m.place_ldu("2780",  BLACK, s * 100.0, Y_ROOT - 50.0, 180.0, R_PIN_Y,     custom_shape="fuse_rail_splice_pin")
        m.place_ldu("2780",  BLACK, s * 100.0, Y_ROOT - 50.0, 220.0, R_PIN_Y,     custom_shape="fuse_rail_splice_pin")
        for z_cr in (-60.0, 60.0):
            m.place_ldu("6558", BLUE,  s * 100.0, Y_ROOT - 60.0, z_cr, R_PIN_Y, custom_shape="fuse_spar_pin")
        for z_cr in (200.0, 320.0):
            m.place_ldu("2780", BLACK, s * 100.0, Y_ROOT - 70.0, z_cr, R_PIN_Y, custom_shape="fuse_pin")
        # Motor side clamp (R_BEAM_Z_HX, X-holes @ Z=200..320) pinned to 22172 motor at Z=220,320
        # AND bridged cleanly to fuse_cross_bar (Y=60, Z=320) via 32316 vertical post (X=±80, Y=120, Z=300) + 48989 90-deg block!
        m.place_ldu("32524", LBG,   s * 60.0, Y_ROOT,        260.0, R_BEAM_Z_HX, custom_shape="fuse_mot_clamp_z")
        for z_mp in (220.0, 320.0):
            m.place_ldu("6558", BLUE, s * 60.0, Y_ROOT, z_mp, R_PIN_X, custom_shape="fuse_mot_pin")
        m.place_ldu("32316", LBG,   s * 80.0, Y_ROOT - 20.0, 300.0, R_BEAM_Y_HX, custom_shape="fuse_mot_post")
        m.place_ldu("2780",  BLACK, s * 70.0, Y_ROOT,        300.0, R_PIN_X,     custom_shape="fuse_post_pin")
        m.place_ldu("48989", LBG,   s * 60.0, Y_ROOT - 60.0, 320.0, orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)), custom_shape="fuse_mot_90deg")
        m.place_ldu("2780",  BLACK, s * 60.0, Y_ROOT - 70.0, 320.0, R_PIN_Y,     custom_shape="fuse_post_pin")
        m.place_ldu("2780",  BLACK, s * 70.0, Y_ROOT - 60.0, 300.0, R_PIN_X,     custom_shape="fuse_post_pin")

    m.place_ldu("22172", DBG,     0.0, Y_ROOT, 200.0,              R_MOT_FWD,   custom_shape="fuse_tilt_motor_22172")
    m.place_ldu("3705",  BLACK,   0.0, Y_ROOT, 160.0,              R_PIN_Z,     custom_shape="tilt_mot_axle")
    m.place_ldu("32270", YELLOW,  0.0, Y_ROOT, Z_SYNC_ROOT + 20.0, R_GEAR_Z,    custom_shape="tilt_mot_12t")
    m.place_ldu("32270", YELLOW, 20.0, Y_ROOT, Z_SYNC_ROOT,        R_GEAR_X,    custom_shape="tilt_sync_12t")
    m.place_ldu("32524", LBG,     0.0, Y_ROOT, 180.0,              R_BEAM_X_HZ, custom_shape="fuse_tilt_bearing_bar")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 20.0, Y_ROOT, 190.0, R_PIN_Z, custom_shape="fuse_post_pin")

    # Center Horizontal Tilt Cross-Shaft + Double-Cardan 61903 U-Joints into 727 LDU Angled Semi-Wings!
    m.place_ldu("3708", BLACK, 0.0, Y_ROOT, Z_SYNC_ROOT, R_PIN_X, custom_shape="tilt_sync_axle")
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        p0, p1, L_w, e_out, e_y, e_aft, R_W_ld = wing_frames[s]
        m.place_ldu("61903", LBG, s * X_ROOT_U, Y_ROOT, Z_SYNC_ROOT, R_GEAR_X, custom_shape=f"tilt_sync_ujoint_root_{side}")
        m.place_ldu("61903", LBG, s * X_TIP_U,  Y_TIP,  Z_SYNC_TIP,  R_GEAR_X, custom_shape=f"tilt_sync_ujoint_tip_{side}")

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

        m.place_ldu("32062", BLACK,  s * 870.0,         Y_TIP,        Z_SYNC_TIP, R_PIN_X,  custom_shape=f"tilt_sync_stub_{side}")
        m.place_ldu("32270", YELLOW, s * (X_TT - 20.0), Y_TIP,        Z_SYNC_TIP, R_GEAR_X, custom_shape=f"tilt_sync_12t_{side}")
        m.place_ldu("32270", YELLOW, s * X_TT,          Y_TIP - 20.0, Z_SYNC_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_12t_{side}")
        m.place_ldu("10928", DBG,    s * X_TT,          160.0,        Z_SYNC_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_drive8t_{side}")
        m.place_ldu("3706",  BLACK,  s * X_TT,          190.0,        Z_SYNC_TIP, R_PIN_Y,  custom_shape=f"tilt_worm_idler_axle_{side}")
        m.place_ldu("10928", DBG,    s * X_TT,          160.0,        Z_WORM_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_8t_{side}")
        m.place_ldu("3706",  BLACK,  s * X_TT,          190.0,        Z_WORM_TIP, R_PIN_Y,  custom_shape=f"tilt_worm_axle_{side}")
        m.place_ldu("4716",  BLACK,  s * X_TT,          Y_TIP,        Z_WORM_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_gear_{side}")
        m.place_ldu("32123b", LBG,   s * X_TT,          225.5,        Z_WORM_TIP, R_GEAR_Y, custom_shape=f"tilt_worm_stop_{side}")

    # ========================================================================
    # 2. Center MWGB (Y_ROOT=140) + EXACT-GRID LAMINATED STAGGERED SEMI-WINGS + RIGID ROOT/TIP TRUSS BRIDGES!
    # ========================================================================
    m.next_step("MWGB Centrale + Semiali Portanti Rinforzate (Giunti Sfalsati + Nodi Rigidi Radice/Tip) + Ralle 60T", "Wing Structure & ICDS")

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
        m.place_ldu("32524", LBG, s * 80.0, Y_ROOT,        0.0, R_BEAM_Z_HY, custom_shape="wing_root_rib_hi")
        for z_tp in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, s * 80.0, Y_ROOT - 30.0, z_tp, R_PIN_Y, custom_shape="wing_pin")
            m.place_ldu("2780", BLACK, s * 80.0, Y_ROOT + 10.0, z_tp, R_PIN_Y, custom_shape="wing_pin")
        for z_tie in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, s * 80.0, Y_ROOT - 10.0, z_tie, R_PIN_Y, custom_shape="wing_pin")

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

    # Left & Right Compound-Angled Semi-Wing Torsion Boxes (ALL spars, webs, ribs, and pins on EXACT ODD-10 stud grid!):
    for s in (-1, 1):
        side = "L" if s < 0 else "R"

        m.place_ldu("61903", LBG, s * X_ROOT_U, Y_ROOT, Z_ROOT, R_GEAR_X, custom_shape=f"icds_ujoint_root_{side}")
        m.place_ldu("61903", LBG, s * X_TIP_U,  Y_TIP,  Z_TIP,  R_GEAR_X, custom_shape=f"icds_ujoint_tip_{side}")
        for t_ax, part_ax in ((145.0, "3708"), (387.0, "3708"), (569.0, "3706"), (671.0, "3705")):
            place_wing(s, part_ax, BLACK, t_ax, 0.0, 0.0, R_PIN_X, f"icds_wing_shaft_{side}")
        for t_j in (266.0, 508.0, 630.0):
            place_wing(s, "6538b", BLACK, t_j, 0.0, 0.0, R_GEAR_X, f"icds_wing_joiner_{side}")
        m.place_ldu("3707", BLACK, s * 950.0, Y_TIP, Z_TIP, R_PIN_X, custom_shape=f"icds_tip_shaft_{side}")

        # EXACT-PHASE LAMINATED 3-STUD STAGGERED WING SPARS (holes strictly at ODD multiples of 10: 50, 70, ..., 650!):
        p0_w, _p1_w, _Lw, e_out_w, e_y_w, e_aft_w, _R_w = wing_frames[s]
        for z_sp in (-60.0, 60.0):
            place_wing(s, "32278", DBG, 190.0,  20.0, z_sp, R_BEAM_X_HY, f"wing_spar_up_in_{side}")   # [50..330]
            place_wing(s, "32278", DBG, 490.0,  20.0, z_sp, R_BEAM_X_HY, f"wing_spar_up_out_{side}")  # [350..630]
            place_wing(s, "32525", DBG, 150.0, -20.0, z_sp, R_BEAM_X_HY, f"wing_spar_lo_in_{side}")   # [50..250]
            place_wing(s, "32278", DBG, 410.0, -20.0, z_sp, R_BEAM_X_HY, f"wing_spar_lo_mid_{side}")  # [270..550]
            place_wing(s, "32316", DBG, 610.0, -20.0, z_sp, R_BEAM_X_HY, f"wing_spar_lo_out_{side}")  # [570..650]
            place_wing(s, "32278", LBG, 350.0,   0.0, z_sp, R_BEAM_X_HY, f"wing_spar_web_{side}")     # [210..490]
            # Place 6558 shear pins ONLY at odd-10 holes 100% FREE of cover & LE pins!
            for x_wp in (230.0, 330.0, 370.0, 390.0, 410.0, 470.0):
                place_wing(s, "6558", BLUE, x_wp, 0.0, z_sp, R_PIN_Y, f"wing_web_pin_{side}")

            # RIGID WING-ROOT LAMINATED SPAR WEB BRIDGE (pin at x=70 on front z=-60, x=50 on rear z=+60 -> ZERO cover pin conflict!):
            place_wing(s, "32523", LBG,  70.0, 0.0, z_sp, R_BEAM_X_HY, f"wing_root_web_{side}")       # [50..90]
            x_rwp = 70.0 if z_sp < 0.0 else 50.0
            place_wing(s, "6558",  BLUE, x_rwp, 0.0, z_sp, R_PIN_Y,    f"wing_root_web_pin_{side}")

            # RIGID WINGTIP LAMINATED SPAR WEB BRIDGE (5L 32316 @ 670 -> [630..710], 40 LDU clear of wing_rib_hi @ 590!):
            place_wing(s, "32316", LBG, 670.0, 0.0, z_sp, R_BEAM_X_HY, f"wing_tip_web_{side}")        # [630..710]
            place_wing(s, "6558",  BLUE, 630.0, 0.0, z_sp, R_PIN_Y,    f"wing_tip_web_pin_{side}")

        # REAL PIVOTED 4-STUD SWEEP GUSSET on rear spar (z=+60): x_piv=±140 -> wing_spar_lo_in @ xo=90 (L=78.06 LDU, ±0.97 LDU/end, ZERO cover pin conflict!)
        hx_90 = p0_w[0] + 90.0 * e_out_w[0] + (-20.0) * e_y_w[0] + 60.0 * e_aft_w[0]
        hz_90 = p0_w[2] + 90.0 * e_out_w[2] + (-20.0) * e_y_w[2] + 60.0 * e_aft_w[2]
        x_piv = s * 140.0
        ux_g, uz_g = (hx_90 - x_piv), (hz_90 - 60.0)
        ln_g = math.hypot(ux_g, uz_g)
        ez_g = (ux_g / ln_g, 0.0, uz_g / ln_g)
        ey_g = (0.0, 1.0, 0.0)
        ex_g = _vcross(ey_g, ez_g)
        R_CLEAT = _conj_ldraw(orient_axes(ex_g, ey_g, ez_g))
        cx_g, cz_g = 0.5 * (x_piv + hx_90), 0.5 * (60.0 + hz_90)
        m.place_ldu("32316", LBG,   cx_g,  Y_ROOT - 60.0, cz_g, R_CLEAT, custom_shape=f"wing_root_cleat_{side}")
        m.place_ldu("2780",  BLACK, x_piv, Y_ROOT - 50.0, 60.0, R_PIN_Y, custom_shape=f"wing_root_anchor_pin_{side}")
        m.place_ldu("6558",  BLUE,  hx_90, Y_ROOT - 36.0, hz_90, R_PIN_Y, custom_shape=f"wing_root_anchor_pin_{side}")

        # Wingtip cross-rib at x_out=710, y_loc=-20 (100% clear of wing_tip_web @ y_loc=0 & wing_spar_lo_out ending @ 650!)
        place_wing(s, "32524", LBG,   710.0, -20.0,  0.0, R_BEAM_Z_HY, f"wing_tip_rib_{side}")
        for z_sp in (-60.0, 60.0):
            place_wing(s, "2780", BLACK, 710.0, -10.0, z_sp, R_PIN_Y, f"wing_tip_rib_pin_{side}")

        # PURE-SHEAR WINGTIP 64179 YOKE AT Z_TIP ± 40 (matches 64179 REAL Y-holes @ X=±880, Z=Z_TIP±40!)
        for z_off in (-40.0, 40.0):
            z_ty = Z_TIP + z_off
            m.place_ldu("32316", LBG,   s * 840.0, Y_TIP + 60.0, z_ty, R_BEAM_X_HY, custom_shape=f"wing_tip_yoke_up_{side}")
            m.place_ldu("32316", LBG,   s * 840.0, Y_TIP - 60.0, z_ty, R_BEAM_X_HY, custom_shape=f"wing_tip_yoke_lo_{side}")
            m.place_ldu("2780",  BLACK, s * X_STAT_F, Y_TIP + 50.0, z_ty, R_PIN_Y,  custom_shape=f"wing_tip_yoke_pin_{side}")
            m.place_ldu("2780",  BLACK, s * X_STAT_F, Y_TIP - 50.0, z_ty, R_PIN_Y,  custom_shape=f"wing_tip_yoke_pin_{side}")
        # Single clean 3L blue shear pin at (s*820, Y=160, Z_TIP-40) bridging yoke_lo (140) DIRECTLY into wing_tip_rib (Y=178.6) with ZERO overlap!
        m.place_ldu("6558", BLUE, s * 820.0, 160.0, Z_TIP - 40.0, R_PIN_Y, custom_shape=f"wing_tip_yoke_pin_{side}")

        # Central Structural Wing Ribs at EXACT ODD-10 stations (110, 230, 450, 590)!
        R_48989_W = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
        for x_rib in (110.0, 230.0, 450.0, 590.0):
            if x_rib in (110.0, 590.0):
                place_wing(s, "32524", LBG, x_rib, 0.0, 0.0, R_BEAM_Z_HX, f"wing_rib_hi_{side}")
                dx_b = 20.0 if x_rib < 300.0 else -20.0
                place_wing(s, "48989", LBG,   x_rib + dx_b, 0.0, -40.0, R_48989_W, f"wing_rib_90deg_{side}")
                place_wing(s, "2780",  BLACK, x_rib + 0.5 * dx_b, 0.0, -20.0, R_PIN_X, f"wing_pin_{side}")
            else:
                place_wing(s, "32316", LBG, x_rib, 0.0, 0.0, R_BEAM_Z_HX, f"wing_rib_mid_{side}")
        for x_tb in (130.0, 570.0):
            place_wing(s, "32524", BLUE,  x_tb, 0.0, 100.0, R_BEAM_Z_HX, f"wing_tilt_bearing_{side}")
            place_wing(s, "2780",  BLACK, x_tb + (-10.0 if x_tb < 200.0 else 10.0), 0.0, 60.0, R_PIN_X, f"wing_tilt_pin_{side}")

        # Stationary Wingtip 60T Conversion Bulkhead (64179 @ X=±880, Y_TIP=200, Z_TIP=-80 + 18939 @ X=±900 + Worm Cage!):
        m.place_ldu("64179", LBG, s * X_STAT_F, Y_TIP, Z_TIP, R_FRAME_VERT, custom_shape=f"wing_spindle_frame_{side}")
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(s), 0.0, 0.0), (0.0, -float(s), 0.0))
        m.place_ldu("18939", LBG, s * X_TT, Y_TIP, Z_TIP, R_TT, custom_shape=f"wing_tt60_base_{side}")
        for dy_p in (-20.0, 0.0, 20.0):
            for z_p in (-50.0, 50.0):
                if dy_p == 20.0 and z_p > 0.0:
                    continue
                m.place_ldu("2780", BLACK, s * X_STAT_F, Y_TIP + dy_p, Z_TIP + z_p, R_PIN_Z, custom_shape=f"wing_tt_pin_{side}")
        for y_wb in (140.0, 240.0):
            m.place_ldu("32316", BLUE, s * X_TT, y_wb, Z_TIP + 130.0, R_BEAM_Z_HY, custom_shape=f"wing_worm_cap_{side}")
        m.place_ldu("32524", BLUE,  s * (X_STAT_F - 20.0),  240.0, Z_TIP + 120.0, R_BEAM_Z_HX, custom_shape=f"wing_worm_arm_{side}")
        m.place_ldu("32524", BLUE,  s * X_STAT_F,           180.0, Z_TIP + 180.0, R_BEAM_Y_HX, custom_shape=f"wing_worm_post_{side}")
        m.place_ldu("2780",  BLACK, s * (X_STAT_F - 10.0),  240.0, Z_TIP +  60.0, R_PIN_X,     custom_shape="wing_worm_pin")
        m.place_ldu("2780",  BLACK, s * (X_STAT_F - 10.0),  240.0, Z_TIP + 180.0, R_PIN_X,     custom_shape="wing_worm_pin")

    # ========================================================================
    # 3. OPTION B SMOOTH CAMBERED SYSTEM SNOT AIRFOIL WING COVER (ZERO HOLES, 100% REAL JOINTS!)
    # ========================================================================
    m.next_step("Copertura Aerodinamica System SNOT Ala (Profilo Alare Curvo 88930 + Tile Lisce 87079, 0 Buchi)", "Wing Cover")

    R_4274_UP = pin4274_orient((0.0, 1.0, 0.0))
    m.place_ldu("64782", LBG, 0.0, Y_ROOT + 80.0, -20.0, R_FPANEL_TOP, custom_shape="wing_center_roof_fwd")
    m.place_ldu("71709", DBG, 0.0, Y_ROOT + 80.0,  62.0, R_FPANEL_TOP, custom_shape="wing_center_roof_aft")
    for s in (-1, 1):
        m.place_ldu("32523", DBG,   s * 100.0, Y_ROOT + 40.0, -60.0, R_BEAM_X_HY, custom_shape="wing_center_roof_riser")
        m.place_ldu("32523", DBG,   s * 100.0, Y_ROOT + 60.0, -60.0, R_BEAM_X_HY, custom_shape="wing_center_roof_riser")
        m.place_ldu("6558",  BLUE,  s * 100.0, Y_ROOT + 40.0, -60.0, R_PIN_Y,     custom_shape="wing_cover_pin")
        m.place_ldu("2780",  BLACK, s *  80.0, Y_ROOT + 70.0, -60.0, R_PIN_Y,     custom_shape="wing_cover_pin")
        m.place_ldu("2780",  BLACK, s *  20.0, Y_ROOT + 80.0,  31.0, R_PIN_Z,     custom_shape="wing_cover_pin")

    R_SYS_UP_Z = sys_orient((0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    R_SYS_UP_X = sys_orient((0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
    R_SYS_UP_MZ = sys_orient((0.0, 1.0, 0.0), (0.0, 0.0, -1.0))

    # Exact bay pin X-stations avoiding internal 6558 web pins (at 50, 70, 330, 350, 370, 630)!
    WING_SNOT_BAYS = [
        ( 80.0, ( 90.0, 110.0)),
        (160.0, (130.0, 190.0)),
        (240.0, (210.0, 270.0)),
        (320.0, (290.0, 310.0)),
        (400.0, (430.0,)),
        (480.0, (450.0, 510.0)),
        (560.0, (530.0, 590.0)),
        (640.0, (610.0,)),
    ]
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        # Trailing-edge structural closeout spar @ exact Z=120 (pinned UP to wing_snot_base via 4274 @ Z=120!)
        for x_te in (190.0, 490.0):
            place_wing(s, "32278", DBG, x_te, 20.0, 120.0, R_BEAM_X_HY, f"wing_te_closeout_{side}")
        for xp_te in (90.0, 270.0, 450.0, 610.0):
            place_wing(s, "4274", LBG, xp_te, 30.0, 120.0, R_4274_UP, f"wing_te_snot_pin_{side}")

        for x_bay, x_pins in WING_SNOT_BAYS:
            for xp_w in x_pins:
                for zp_w in (-60.0, 60.0):
                    place_wing(s, "4274", LBG, xp_w, 30.0, zp_w, R_4274_UP, f"wing_snot_pin_{side}")
            # Base plate 3030 (4x10): length 10 along Z_loc ([-70..+130]), width 4 along X_loc ([x_bay-40..x_bay+40]), y=[30..38]
            place_wing(s, "3030",  LBG, x_bay, 38.0,  30.0, R_SYS_UP_X,  f"wing_snot_base_{side}")
            # Curved Leading-Edge Airfoil Slope 88930 (high at Z=-30, curves down to Z=-70, y=[38..54])
            place_wing(s, "88930", LBG, x_bay, 38.0, -50.0, R_SYS_UP_Z,  f"wing_snot_le_curve_{side}")
            # Airfoil Max-Camber Crest (Z=[-30..+10], y=[38..46..54] flush with 88930!)
            place_wing(s, "3020",  LBG, x_bay, 46.0, -10.0, R_SYS_UP_Z,  f"wing_snot_crest_pl_{side}")
            place_wing(s, "87079", LBG, x_bay, 54.0, -10.0, R_SYS_UP_Z,  f"wing_snot_crest_tl_{side}")
            # Curved Aft Airfoil Sweep Down 88930 (high at Z=+10 [54], curves down to Z=+50 [46])
            place_wing(s, "88930", LBG, x_bay, 38.0,  30.0, R_SYS_UP_MZ, f"wing_snot_mid_curve_{side}")
            # Smooth Tiled Trailing Deck (Z=[+50..+130], y=[38..46])
            place_wing(s, "87079", LBG, x_bay, 46.0,  70.0, R_SYS_UP_Z,  f"wing_snot_te_tile_{side}")
            place_wing(s, "87079", LBG, x_bay, 46.0, 110.0, R_SYS_UP_Z,  f"wing_snot_te_tile_{side}")

        for x_sk, tag_sk in ((170.0, "inb"), (430.0, "mid")):
            place_wing(s, "64782", DBG, x_sk, -40.0, -20.0, R_FPANEL_BOT, f"wing_bot_mid_{tag_sk}_{side}")
            for dx_c in (-80.0, 80.0):
                place_wing(s, "2780", BLACK, x_sk + dx_c, -30.0, -60.0, R_PIN_Y, f"wing_cover_pin_{side}")
        for x_rk in (110.0, 250.0, 390.0, 530.0):
            place_wing(s, "71709", DBG, x_rk, -40.0, 80.0, R_FPANEL_BOT, f"wing_bot_aft_{side}")
            for dx_c in (-40.0, 40.0):
                place_wing(s, "2780", BLACK, x_rk + dx_c, -30.0, 60.0, R_PIN_Y, f"wing_cover_pin_{side}")

        for x_le in (170.0, 430.0):
            place_wing(s, "18944", DBG, x_le, 10.0, -100.0, R_WING_LE, f"wing_le_main_{side}")
            for dx_e in (-120.0, 120.0):
                xe = x_le + dx_e
                place_wing(s, "32523", DBG,   xe, -40.0, -80.0,  R_BEAM_Z_HY, f"wing_le_tab_{side}")
                place_wing(s, "6558",  BLUE,  xe, -20.0, -100.0, R_PIN_Y,     f"wing_le_pin_{side}")
                place_wing(s, "2780",  BLACK, xe, -30.0, -60.0,  R_PIN_Y,     f"wing_le_pin_{side}")
        # Wingtip leading edge 24119 @ x=630 (clear of 18944 ending @ 559!): real Y-holes at x=590 & x=670, y=-10, z=-140!
        place_wing(s, "24119", DBG, 630.0, 10.0, -100.0, R_WING_LE, f"wing_le_tip_{side}")
        for xe_tip, y_sp_pin, p_sp_key in ((590.0, -30.0, "2780"), (670.0, -20.0, "6558")):
            place_wing(s, "32316", DBG,      xe_tip, -40.0, -100.0, R_BEAM_Z_HY, f"wing_le_tab_{side}")
            place_wing(s, "6558",  BLUE,     xe_tip, -20.0, -140.0, R_PIN_Y,     f"wing_le_pin_{side}")
            place_wing(s, p_sp_key, BLACK if p_sp_key == "2780" else BLUE, xe_tip, y_sp_pin, -60.0, R_PIN_Y, f"wing_le_pin_{side}")

    # ========================================================================
    # 4 & 5. Left (-X, CW) & Right (+X, CCW) OPTION A-SLIM TEARDROP NACELLES
    # ========================================================================
    owc_theta_deg = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096 deg
    owc_theta_rad = math.radians(owc_theta_deg)

    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        sec_mech  = "Left Nacelle Mech"  if s < 0 else "Right Nacelle Mech"
        sec_cover = "Left Nacelle Cover" if s < 0 else "Right Nacelle Cover"
        xn = s * X_NAC  # ±1040 LDU

        m.next_step(f"Nacella {side} A-Slim 1:17,0 (Large 22169 + Tiranti ±40 + OEI + PRGB 3:1 + Rotore 67 cm)", sec_mech)

        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(s), 0.0, 0.0), (0.0, -float(s), 0.0))
        m.place_ldu("18938", BLACK, s * X_TT,    Y_TIP, Z_TIP, R_TT,         custom_shape=f"nac_{side}_tt60_top")
        m.place_ldu("64179", BLACK, s * X_ROT_F, Y_TIP, Z_TIP, R_FRAME_VERT, custom_shape=f"nac_{side}_backbone")
        for dy_p in (-20.0, 0.0, 20.0):
            for z_p in (-50.0, 50.0):
                m.place_ldu("2780", BLACK, s * X_ROT_F, Y_TIP + dy_p, Z_TIP + z_p, R_PIN_Z, custom_shape=f"nac_{side}_tt_pin")

        for y_dk in (100.0, 240.0, 340.0, 440.0):
            m.place_ldu("32524", DBG, xn, y_dk, Z_TIP, R_BEAM_Z_HY, custom_shape=f"nac_{side}_deck_z")
            part_dx = "32524" if y_dk == 340.0 else "32316"
            for z_off in (-60.0, 60.0):
                m.place_ldu(part_dx, LBG, xn, y_dk + 20.0, Z_TIP + z_off, R_BEAM_X_HY, custom_shape=f"nac_{side}_deck_x")
        for y_dk in (100.0, 240.0, 340.0, 440.0):
            m.place_ldu("2780", BLACK, xn, y_dk + 10.0, Z_TIP + 60.0, R_PIN_Y, custom_shape=f"nac_{side}_pin")
            if y_dk in (240.0, 340.0, 440.0):
                m.place_ldu("2780", BLACK, xn, y_dk + 10.0, Z_TIP - 60.0, R_PIN_Y, custom_shape=f"nac_{side}_pin")

        for z_off in (-40.0, 40.0):
            z_cb = Z_TIP + z_off
            m.place_ldu("32524", DBG,   s * 980.0,   260.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever_up")
            m.place_ldu("2780",  BLACK, s * X_ROT_F, 250.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_shear_pin")
            m.place_ldu("2780",  BLACK, xn,          250.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_shear_pin")
            m.place_ldu("32316", DBG,   s * 960.0,   140.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever_lo")
            m.place_ldu("2780",  BLACK, s * X_ROT_F, 150.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_shear_pin")
            m.place_ldu("32316", LBG,   s * 1000.0,  120.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
            m.place_ldu("2780",  BLACK, s * 980.0,   130.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_shear_pin")
            m.place_ldu("2780",  BLACK, s * 1000.0,  130.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_shear_pin")
            m.place_ldu("2780",  BLACK, xn,          110.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_shear_pin")

        # 4 Slim Upper Corner Tie-Rods (X = xn ± 40, Z = Z_TIP ± 60) with OFFSET 6536 perpendicular axle-to-pin connectors!
        for sx_c in (-40.0, 40.0):
            sx_s = 1.0 if sx_c > 0.0 else -1.0
            is_inner = (sx_s != float(s))
            for sz_c in (-60.0, 60.0):
                sz_s = 1.0 if sz_c > 0.0 else -1.0
                xc, zc = xn + sx_c, Z_TIP + sz_c
                m.place_ldu("3706",  BLACK, xc, 160.0, zc, R_PIN_Y,  custom_shape=f"nac_{side}_tie_rod")
                m.place_ldu("6538b", BLACK, xc, 220.0, zc, R_GEAR_Y, custom_shape=f"nac_{side}_tie_join")
                m.place_ldu("3708",  BLACK, xc, 360.0, zc, R_PIN_Y,  custom_shape=f"nac_{side}_tie_rod")   # [240..480]
                for y_b in (400.0, 420.0):
                    m.place_ldu("3713", LBG, xc, y_b, zc, R_GEAR_Y, custom_shape=f"nac_{side}_tie_bush")
                # Y=340 6536: peghole offset INWARD in Z to (xc, 340, Z_TIP±40) with hole axis X (locks cover_bracket + outer 64782!)
                R_6536_ZIN_HX  = orient_axes((0.0, 1.0, 0.0), (0.0, 0.0, -sz_s), (-sz_s, 0.0, 0.0))
                R_6536_XOUT_HZ = orient_axes((0.0, 1.0, 0.0), (sx_s, 0.0, 0.0),  (0.0, 0.0, -sx_s))
                R_6536_XIN_HZ  = orient_axes((0.0, 1.0, 0.0), (-sx_s, 0.0, 0.0), (0.0, 0.0,  sx_s))
                m.place_ldu("6536", DBG, xc, 340.0, zc, R_6536_ZIN_HX, custom_shape=f"nac_{side}_tie_mount_x")
                if is_inner:
                    # Inner side (71709 only spans Z_TIP±29): 6536 Z-mounts at Y=300 AND Y=180 (front) -> 2 solid pins on BOTH inner 62531!
                    m.place_ldu("6536", DBG, xc, 300.0, zc, R_6536_XOUT_HZ, custom_shape=f"nac_{side}_tie_mount_z")
                    if sz_c < 0.0:
                        m.place_ldu("6536", DBG, xc, 180.0, zc, R_6536_XOUT_HZ, custom_shape=f"nac_{side}_tie_mount_z_lo")
                if sz_c > 0.0:
                    # Rear tie_rod: 6536 at Y=180 (20 LDU clear of 6538b @ 220!) pointing INWARD in X to (xn±20, 180, Z_TIP+60) along Z!
                    m.place_ldu("6536", DBG, xc, 180.0, zc, R_6536_XIN_HZ, custom_shape=f"nac_{side}_rear_mount_z")
                elif not is_inner:
                    m.place_ldu("3713", LBG, xc, 180.0, zc, R_GEAR_Y, custom_shape=f"nac_{side}_tie_bush")

        # 3) OPTION A MOTOR: Control+ Large Motor 22169 FORWARD @ (xn, Y=80, Z_XL=-140) WITH REAL SIDE-SHEAR CLAMPS (5L 32316 spanning Z=-160..-80)!
        m.place_ldu("22169", DBG, xn, 80.0, Z_XL, R_MOT_UP, custom_shape=f"nac_{side}_large_22169")
        for dx_m in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, xn + dx_m,  90.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_mot_pin")
            m.place_ldu("2780", BLACK, xn + dx_m, -70.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_mot_pin")
        for sx_m in (-1, 1):
            m.place_ldu("32316", DBG,   xn + sx_m * 40.0, 80.0, Z_XL + 20.0, R_BEAM_Z_HX, custom_shape=f"nac_{side}_mot_shear_strap")
            m.place_ldu("2780",  BLACK, xn + sx_m * 30.0, 80.0, Z_XL - 20.0, R_PIN_X,     custom_shape=f"nac_{side}_mot_shear_pin")
            m.place_ldu("2780",  BLACK, xn + sx_m * 30.0, 80.0, Z_XL + 20.0, R_PIN_X,     custom_shape=f"nac_{side}_mot_shear_pin")
        m.place_ldu("32523", DBG,   xn, -80.0, Z_XL,         R_BEAM_X_HY, custom_shape=f"nac_{side}_mot_base_bar")
        m.place_ldu("32524", DBG,   xn, -100.0, Z_TIP - 20.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_tail_spine_z")
        m.place_ldu("2780",  BLACK, xn,  -90.0, Z_XL,         R_PIN_Y,     custom_shape=f"nac_{side}_tail_spine_pin")

        # 4) AUTOMATIC ONE-WAY OVERRUNNING CLUTCH (Ruota Libera OEI) at Y=140:
        x_idl = xn + s * 40.0 * math.sin(owc_theta_rad)
        z_idl = Z_XL + 40.0 * math.cos(owc_theta_rad)
        x_arm = 0.5 * (xn + x_idl)
        z_arm = 0.5 * (Z_XL + z_idl)
        R_OWC_ARM = _rot_y(s * owc_theta_deg)

        m.place_ldu("3705",  BLACK,  xn, 125.0, Z_XL,  R_PIN_Y,   custom_shape=f"nac_{side}_eng_axle")
        m.place_ldu("94925", BLACK,  xn, 140.0, Z_XL,  R_GEAR_Y,  custom_shape=f"nac_{side}_eng_16t")
        m.place_ldu("32523", ORANGE, x_arm, 160.0, z_arm, R_OWC_ARM, custom_shape=f"nac_{side}_owc_arm")
        m.place_ldu("6558",  BLUE,   x_idl, 140.0, z_idl, R_PIN_Y,   custom_shape=f"nac_{side}_owc_idler_pin")
        m.place_ldu("6542b", DBG,    x_idl, 140.0, z_idl, R_GEAR_Y,  custom_shape=f"nac_{side}_owc_idler_16t")

        # 5) TAGB Coaxial Bevel Pair + PRGB 3:1:
        m.place_ldu("32270", YELLOW, xn - s * 20.0, Y_TIP, Z_PYLON, R_GEAR_X, custom_shape="icds_tagb_12t")
        m.place_ldu("3708",  BLACK,  xn,            220.0, Z_PYLON, R_PIN_Y,  custom_shape=f"nac_{side}_pylon_axle")
        m.place_ldu("94925", LBG,    xn,            140.0, Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_16t")
        m.place_ldu("32270", YELLOW, xn,            220.0, Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_12t")
        m.place_ldu("10928", DBG,    xn,            280.0, Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_8t")

        # 6) PRGB Rotor Mast + Swashplate + 67.2 cm Blades + Spinner:
        m.place_ldu("3708",  BLACK,  xn, 400.0, Z_ROTOR, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_axle")
        m.place_ldu("6538b", BLACK,  xn, 530.0, Z_ROTOR, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_join")
        m.place_ldu("3705",  BLACK,  xn, 570.0, Z_ROTOR, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_axle")
        m.place_ldu("3648b", LBG,    xn, 280.0, Z_ROTOR, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_24t")
        m.place_ldu("99009", LBG,    xn, 480.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_swash_stat")
        m.place_ldu("99010", BLACK,  xn, 480.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_swash_rot")
        yoke_phase = 30.0 if s < 0 else 90.0
        m.place_ldu("44374", LBG, xn, 570.0, Z_ROTOR, _rot_y(yoke_phase), custom_shape=f"nac_{side}_rotor_yoke")

        for k_b in range(3):
            ang_deg = k_b * 120.0 + yoke_phase
            ang_rad = math.radians(ang_deg)
            ca, sa = math.cos(ang_rad), math.sin(ang_rad)
            R_RAD_BM   = orient_axes((-ca, 0.0, sa), (0.0, 1.0, 0.0), (sa, 0.0, ca))
            R_RAD_TANG = orient_axes(( sa, 0.0, ca), (0.0, 1.0, 0.0), (-ca, 0.0, sa))
            R_BL       = orient_axes((-ca, 0.0, sa), (-sa, 0.0, -ca), (0.0, 1.0, 0.0))
            m.place_ldu("32525", BLACK, xn + 140.0 * sa, 550.0, Z_ROTOR + 140.0 * ca, R_RAD_BM, custom_shape=f"nac_{side}_rotor_inboard_spar")
            m.place_ldu("43093", BLACK, xn +  40.0 * sa, 560.0, Z_ROTOR +  40.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("32278", BLACK, xn + 300.0 * sa, 570.0, Z_ROTOR + 300.0 * ca, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_spar")
            m.place_ldu("2780",  BLACK, xn + 160.0 * sa, 560.0, Z_ROTOR + 160.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("2780",  BLACK, xn + 220.0 * sa, 560.0, Z_ROTOR + 220.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("32524", DBG,   xn + 220.0 * sa - 20.0 * ca, 570.0, Z_ROTOR + 220.0 * ca + 20.0 * sa, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_cuff")
            m.place_ldu("32316", DBG,   xn + 220.0 * sa + 20.0 * ca, 570.0, Z_ROTOR + 220.0 * ca - 20.0 * sa, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_cuff")
            m.place_ldu("32523", BLACK, xn + 260.0 * sa, 550.0, Z_ROTOR + 260.0 * ca, R_RAD_TANG, custom_shape=f"nac_{side}_rotor_cuff_tie")
            for dt_c in (-20.0, 0.0, 20.0):
                m.place_ldu("2780", BLACK, xn + 260.0 * sa + dt_c * ca, 560.0, Z_ROTOR + 260.0 * ca - dt_c * sa, R_PIN_Y, custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("32523", BLACK, xn + 460.0 * sa, 550.0, Z_ROTOR + 460.0 * ca, R_RAD_BM, custom_shape=f"nac_{side}_rotor_tip_splice")
            m.place_ldu("2780",  BLACK, xn + 440.0 * sa, 560.0, Z_ROTOR + 440.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("2780",  BLACK, xn + 480.0 * sa, 560.0, Z_ROTOR + 480.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("65422", BLACK, xn + 500.0 * sa, 570.0, Z_ROTOR + 500.0 * ca, R_BL,     custom_shape=f"nac_{side}_rotor_airfoil_65422")

        m.place_ldu("3961",   DBG,   xn, 604.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dish8")
        m.place_ldu("44375b", DBG,   xn, 620.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dish6")
        m.place_ldu("6222",   DBG,   xn, 644.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_cyl4")
        m.place_ldu("86500",  BLACK, xn, 644.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dome4")

        # ---- 4B. OPTION A-SLIM AERODYNAMIC NACELLE COVER — 100% REAL-HOLE PINNED & 0 OBB OVERLAPS! ----
        m.next_step(f"Carenatura Nacella {side} A-Slim (178->78 LDU + Presa d'Aria 3D EAPS + Collo Comandi)", sec_cover)

        for sx_p, r_fc, r_rc, r_fp in (
            (-1, R_CPANEL_FL, R_CPANEL_RL, R_FPANEL_LX),
            ( 1, R_CPANEL_FR, R_CPANEL_RR, R_FPANEL_RX),
        ):
            xp = xn + sx_p * 80.0
            m.place_ldu("62531", LBG, xp, 260.0, Z_TIP - 80.0, r_fc, custom_shape=f"nac_{side}_cpanel_hi")
            m.place_ldu("62531", LBG, xp, 260.0, Z_TIP + 80.0, r_rc, custom_shape=f"nac_{side}_cpanel_hi")
            m.place_ldu("32524", LBG, xn + sx_p * 60.0, 340.0, Z_TIP, R_BEAM_Z_HX, custom_shape=f"nac_{side}_cover_bracket")
            for sz_b in (-40.0, 40.0):
                if sx_p == s:
                    m.place_ldu("6558", BLUE,  xn + sx_p * 60.0, 340.0, Z_TIP + sz_b, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")
                else:
                    m.place_ldu("2780", BLACK, xn + sx_p * 50.0, 340.0, Z_TIP + sz_b, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")
            if sx_p == s:
                # Outer side: 64782 pins directly to BOTH front & rear 62531 at Y=220 & Y=300 (ZERO conflict with Y=340 6558!)
                m.place_ldu("64782", LBG, xp, 260.0, Z_TIP, r_fp, custom_shape=f"nac_{side}_fpanel_hi")
                for y_cz in (220.0, 300.0):
                    m.place_ldu("2780", BLACK, xp, y_cz, Z_TIP - 55.0, R_PIN_Z, custom_shape=f"nac_{side}_cover_pin")
                    m.place_ldu("2780", BLACK, xp, y_cz, Z_TIP + 55.0, R_PIN_Z, custom_shape=f"nac_{side}_cover_pin")
            else:
                # Inner side: 71709 (Z=[-29..+29]) pinned to cover_bracket + 32523 cpanel_braces at Z_TIP±40 (100% clear of 71709!)
                m.place_ldu("71709", DBG, xp, 300.0, Z_TIP, r_fp, custom_shape=f"nac_{side}_fpanel_hi_in")
                for z_cp in (-20.0, 20.0):
                    m.place_ldu("2780", BLACK, xn + sx_p * 70.0, 340.0, Z_TIP + z_cp, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")
                for sz_b in (-60.0, 60.0):
                    z_br = Z_TIP + (-40.0 if sz_b < 0 else 40.0)
                    z_p1 = Z_TIP + (-50.0 if sz_b < 0 else 50.0)
                    z_p2 = Z_TIP + (-55.0 if sz_b < 0 else 55.0)
                    m.place_ldu("32523", DBG,   xn + sx_p * 60.0, 300.0, z_br, R_BEAM_X_HZ, custom_shape=f"nac_{side}_cpanel_brace")
                    m.place_ldu("2780",  BLACK, xn + sx_p * 60.0, 300.0, z_p1, R_PIN_Z,     custom_shape=f"nac_{side}_cover_pin")
                    m.place_ldu("6558",  BLUE,  xp,               300.0, z_p2, R_PIN_Z,     custom_shape=f"nac_{side}_cover_pin")
                # 2nd lower brace for inner front 62531 at Y=180 (gives >= 2 solid real pins on EVERY 62531!)
                m.place_ldu("32523", DBG,   xn + sx_p * 60.0, 180.0, Z_TIP - 40.0, R_BEAM_X_HZ, custom_shape=f"nac_{side}_cpanel_brace_lo")
                m.place_ldu("2780",  BLACK, xn + sx_p * 60.0, 180.0, Z_TIP - 50.0, R_PIN_Z,     custom_shape=f"nac_{side}_cover_pin")
                m.place_ldu("6558",  BLUE,  xp,               180.0, Z_TIP - 55.0, R_PIN_Z,     custom_shape=f"nac_{side}_cover_pin")

        # SEAMLESS LOWER TEARDROP TAPER (taper_drop INSIDE at X=xn±20, Z=-100 -> ZERO OBB overlap!):
        ang_side = 10.5
        for sx_p, r_fp in ((-1, R_FPANEL_LX), (1, R_FPANEL_RX)):
            Rz = _rot_z_ld(sx_p * ang_side)
            xc_mid = xn + sx_p * 62.0
            m.place_ldu("71709", DBG, xc_mid, 19.0, Z_TIP - 60.0, _mat_mul(Rz, r_fp), custom_shape=f"nac_{side}_taper_side_f")
            m.place_ldu("71709", DBG, xc_mid, 19.0, Z_TIP + 20.0, _mat_mul(Rz, r_fp), custom_shape=f"nac_{side}_taper_side_r")
            m.place_ldu("32524", DBG,   xn + sx_p * 40.0, 58.0, Z_TIP - 20.0, R_BEAM_Z_HX, custom_shape=f"nac_{side}_taper_hinge")
            m.place_ldu("32523", DBG,   xn + sx_p * 20.0, 80.0, Z_TIP - 20.0, R_BEAM_Y_HX, custom_shape=f"nac_{side}_taper_drop")
            m.place_ldu("2780",  BLACK, xn + sx_p * 30.0, 80.0, Z_TIP - 20.0, R_PIN_X,     custom_shape=f"nac_{side}_taper_pin")
            m.place_ldu("2780",  BLACK, xn + sx_p * 30.0, 59.0, Z_TIP - 20.0, R_PIN_X,     custom_shape=f"nac_{side}_taper_pin")
            for z_tp in (-80.0, -40.0, 0.0, 40.0):
                m.place_ldu("6558", BLUE, xn + sx_p * 55.0, 58.0, Z_TIP + z_tp, R_PIN_X, custom_shape=f"nac_{side}_taper_pin")

        # Tapered Lower Rear Spine bridged cleanly ABOVE deck_x (X=xn+s*20 -> 0 OBB overlap with nac_pin or taper_pin!):
        m.place_ldu("32523", DBG,   xn + s * 20.0, 140.0, Z_TIP + 80.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_taper_rear_tie_z")
        m.place_ldu("2780",  BLACK, xn + s * 20.0, 130.0, Z_TIP + 60.0, R_PIN_Y,     custom_shape=f"nac_{side}_taper_pin")
        m.place_ldu("32523", DBG,   xn,            120.0, Z_TIP + 80.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_taper_rear_tie_mid")
        m.place_ldu("2780",  BLACK, xn + s * 20.0, 130.0, Z_TIP + 80.0, R_PIN_Y,     custom_shape=f"nac_{side}_taper_pin")
        m.place_ldu("32523", DBG,   xn,            100.0, Z_TIP + 80.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_taper_rear_tie_x")
        m.place_ldu("2780",  BLACK, xn,            110.0, Z_TIP + 80.0, R_PIN_Y,     custom_shape=f"nac_{side}_taper_pin")
        Rx_rear = _rot_x_ld(-11.0)
        m.place_ldu("71709", DBG, xn, 15.0, Z_TIP + 68.0, _mat_mul(Rx_rear, R_FPANEL_RZ), custom_shape=f"nac_{side}_taper_rear")
        for dx_r in (-20.0, 20.0):
            m.place_ldu("6558", BLUE, xn + dx_r, 80.0, Z_TIP + 80.0, R_PIN_Y, custom_shape=f"nac_{side}_taper_pin")

        R_TAIL_PX = orient_axes(( 1.0, 0.0,  0.0), (0.0, -1.0, 0.0), ( 0.0, 0.0, -1.0))
        R_TAIL_MX = orient_axes((-1.0, 0.0,  0.0), (0.0, -1.0, 0.0), ( 0.0, 0.0,  1.0))
        m.place_ldu("24119", DBG, xn + 42.0, -100.0, Z_TIP - 20.0, R_TAIL_PX, custom_shape=f"nac_{side}_tail_cpanel")
        m.place_ldu("24119", DBG, xn - 42.0, -100.0, Z_TIP - 20.0, R_TAIL_MX, custom_shape=f"nac_{side}_tail_cpanel")
        for z_tc in (-20.0, 20.0):
            m.place_ldu("32316", DBG,   xn, -80.0, Z_TIP + z_tc, R_BEAM_X_HY, custom_shape=f"nac_{side}_tail_cross")
            m.place_ldu("2780",  BLACK, xn, -90.0, Z_TIP + z_tc, R_PIN_Y,     custom_shape=f"nac_{side}_tail_pin")
            for s_x in (-1, 1):
                m.place_ldu("2780", BLACK, xn + s_x * 40.0, -90.0, Z_TIP + z_tc, R_PIN_Y, custom_shape=f"nac_{side}_tail_pin")
        m.place_ldu("32316", BLACK, xn, -140.0, Z_TIP - 20.0, R_BEAM_Z_HX, custom_shape=f"nac_{side}_exhaust_nozzle")
        for z_ex in (-60.0, 20.0):
            m.place_ldu("6558", BLUE, xn, -140.0, Z_TIP + z_ex, R_PIN_X, custom_shape=f"nac_{side}_tail_pin")

        # SCULPTED 3D V-22 EAPS "CHIN AIR INTAKE":
        Z_CHIN_M = Z_TIP - 140.0
        m.place_ldu("64681", LBG, xn - 40.0, 340.0, Z_CHIN_M, R_CHEEK_L, custom_shape=f"nac_{side}_intake_cheek_L")
        m.place_ldu("64393", LBG, xn + 40.0, 340.0, Z_CHIN_M, R_CHEEK_R, custom_shape=f"nac_{side}_intake_cheek_R")
        R_LIP_SMOOTH = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0))
        m.place_ldu("24119", DBG, xn, 400.0, Z_TIP - 120.0, R_LIP_SMOOTH, custom_shape=f"nac_{side}_intake_d_lip")
        m.place_ldu("71709", DBG, xn, 250.0, Z_TIP - 160.0, R_FPANEL_FZ, custom_shape=f"nac_{side}_intake_chin_ramp")
        for s_x in (-1, 1):
            m.place_ldu("32524", DBG,   xn + s_x * 20.0, 340.0, Z_TIP - 100.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_intake_brace")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 350.0, Z_TIP -  60.0, R_PIN_Y,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("6558",  BLUE,  xn + s_x * 20.0, 325.0, Z_TIP - 160.0, R_PIN_Y,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("6558",  BLUE,  xn + s_x * 40.0, 365.0, Z_TIP - 160.0, R_PIN_Y,     custom_shape=f"nac_{side}_intake_lip_pin")
        m.place_ldu("32316", BLACK, xn, 360.0, Z_TIP - 140.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_intake_throat_hi")
        m.place_ldu("32523", DBG,   xn, 360.0, Z_TIP - 100.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_intake_splitter")
        for s_x in (-1, 1):
            m.place_ldu("2780", BLACK, xn + s_x * 20.0, 350.0, Z_TIP - 140.0, R_PIN_Y, custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780", BLACK, xn + s_x * 20.0, 350.0, Z_TIP - 100.0, R_PIN_Y, custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780", BLACK, xn + s_x * 40.0, 355.0, Z_TIP - 140.0, R_PIN_Y, custom_shape=f"nac_{side}_intake_pin")

        # Smooth Upper Rear Wall (64782 @ Y=260, Z_TIP+100) locked via SINGLE continuous 5L 32316 rear_brace (X=xn, Y=180)!
        m.place_ldu("64782", LBG, xn, 260.0, Z_TIP + 100.0, R_FPANEL_RZ, custom_shape=f"nac_{side}_rear_shroud")
        m.place_ldu("32316", DBG, xn, 180.0, Z_TIP +  80.0, R_BEAM_X_HZ, custom_shape=f"nac_{side}_rear_brace")
        for s_x in (-1, 1):
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 180.0, Z_TIP +  70.0, R_PIN_Z,     custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 40.0, 180.0, Z_TIP +  90.0, R_PIN_Z,     custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("32523", DBG,   xn + s_x * 20.0, 380.0, Z_TIP +  80.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_rear_tie")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 370.0, Z_TIP +  60.0, R_PIN_Y,     custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 370.0, Z_TIP + 100.0, R_PIN_Y,     custom_shape=f"nac_{side}_cover_pin")

        # SLIM UPPER TAPERED ROTOR CONTROLS SHROUD (rear 24119 at Y=460, Z_TIP+120 -> 100% clear of 99010 & neck_cpanel!):
        R_NECK_PX = orient_axes(( 1.0, 0.0,  0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0,  1.0))
        R_NECK_MX = orient_axes((-1.0, 0.0,  0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0, -1.0))
        R_NECK_FZ = orient_axes(( 0.0, 0.0, -1.0), (0.0, 1.0, 0.0), ( 1.0, 0.0,  0.0))
        R_NECK_RZ = orient_axes(( 0.0, 0.0,  1.0), (0.0, 1.0, 0.0), (-1.0, 0.0,  0.0))
        m.place_ldu("24119", LBG, xn + 80.0, 400.0, Z_ROTOR,       R_NECK_PX, custom_shape=f"nac_{side}_neck_cpanel")
        m.place_ldu("24119", LBG, xn - 80.0, 400.0, Z_ROTOR,       R_NECK_MX, custom_shape=f"nac_{side}_neck_cpanel")
        m.place_ldu("24119", DBG, xn,        480.0, Z_TIP -  60.0, R_NECK_FZ, custom_shape=f"nac_{side}_neck_cpanel_fb")
        m.place_ldu("24119", DBG, xn,        460.0, Z_TIP + 120.0, R_NECK_RZ, custom_shape=f"nac_{side}_neck_cpanel_fb")
        for s_x in (-1, 1):
            m.place_ldu("6558",  BLUE,  xn + s_x * 80.0, 385.0, Z_ROTOR - 40.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("6558",  BLUE,  xn + s_x * 80.0, 385.0, Z_ROTOR + 40.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 470.0, Z_TIP -  60.0,  R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("32316", DBG,   xn + s_x * 20.0, 440.0, Z_TIP +  80.0,  R_BEAM_Z_HY, custom_shape=f"nac_{side}_neck_rear_tie")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 450.0, Z_TIP +  60.0,  R_PIN_Y,     custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 450.0, Z_TIP + 120.0,  R_PIN_Y,     custom_shape=f"nac_{side}_cover_pin")

        # OPTION B SYSTEM SNOT ROUNDED COWLING OVER OUTER FLANK, REAR SHROUD & EAPS CHIN RAMP (lightweight, 0 holes!):
        # 1) Outer Nacelle Convex Curved Cowling (over nac_fpanel_hi @ X = xn + s*80 -> free face holes @ Y=180, Z_TIP±40!)
        x_out_face = xn + s * 90.0
        n_out = (float(s), 0.0, 0.0)
        R_4274_OUT = pin4274_orient(n_out)
        for dz_np in (-40.0, 40.0):
            m.place_ldu("4274", LBG, x_out_face, 180.0, Z_TIP + dz_np, R_4274_OUT, custom_shape=f"nac_{side}_snot_pin")
        # Backing plates: 2x 3832 (2x10, Z=Z_TIP±30, Y=150..350) + center 4477 (1x10, Z=Z_TIP) bridged at Y=160 & Y=340 by 3623 (1x3)!
        for dz_pl in (-30.0, 30.0):
            place_sys_on_face(m, "3832", LBG, x_out_face, 250.0, Z_TIP + dz_pl, n_out, (0.0, 0.0, 1.0), f"nac_{side}_snot_base")
        place_sys_on_face(m, "4477", LBG, x_out_face, 250.0, Z_TIP, n_out, (0.0, 0.0, 1.0), f"nac_{side}_snot_base")
        x_l2 = x_out_face + s * 8.0
        for y_br in (160.0, 340.0):
            place_sys_on_face(m, "3623",  LBG, x_l2,        y_br, Z_TIP, n_out, (0.0, 1.0, 0.0), f"nac_{side}_snot_cap")
            place_sys_on_face(m, "63864", LBG, x_l2 + s*8., y_br, Z_TIP, n_out, (0.0, 1.0, 0.0), f"nac_{side}_snot_cap")
        # Curved front & aft rounded edges (88930 4x2x2/3 curved slopes curving smoothly into the 62531 curved corners!)
        for y_cv in (210.0, 290.0):
            place_sys_on_face(m, "88930", LBG, x_l2, y_cv, Z_TIP - 30.0, n_out, (0.0, 0.0,  1.0), f"nac_{side}_snot_curve")
            place_sys_on_face(m, "88930", LBG, x_l2, y_cv, Z_TIP + 30.0, n_out, (0.0, 0.0, -1.0), f"nac_{side}_snot_curve")
        # Smooth center crown flush at x_l2 + 16 (3460 1x8 plate + 4162 1x8 tile!)
        place_sys_on_face(m, "3460", LBG, x_l2,        250.0, Z_TIP, n_out, (0.0, 0.0, 1.0), f"nac_{side}_snot_crown")
        place_sys_on_face(m, "4162", LBG, x_l2 + s*8., 250.0, Z_TIP, n_out, (0.0, 0.0, 1.0), f"nac_{side}_snot_crown")

        # 2) Upper Rear Shroud Rounded Cowling (over nac_rear_shroud @ Z_TIP+100 -> free face holes @ Y=340, X=xn±40!)
        z_rear_face = Z_TIP + 110.0
        n_rear = (0.0, 0.0, 1.0)
        R_4274_REAR = pin4274_orient(n_rear)
        for dx_np in (-40.0, 40.0):
            m.place_ldu("4274", LBG, xn + dx_np, 340.0, z_rear_face, R_4274_REAR, custom_shape=f"nac_{side}_snot_pin")
        for dx_pl in (-30.0, 30.0):
            place_sys_on_face(m, "3832", LBG, xn + dx_pl, 250.0, z_rear_face, n_rear, (1.0, 0.0, 0.0), f"nac_{side}_snot_rear")
        place_sys_on_face(m, "4477", LBG, xn, 250.0, z_rear_face, n_rear, (1.0, 0.0, 0.0), f"nac_{side}_snot_rear")
        z_rl2 = z_rear_face + 8.0
        for y_br in (160.0, 340.0):
            place_sys_on_face(m, "3623",  LBG, xn, y_br, z_rl2,        n_rear, (0.0, 1.0, 0.0), f"nac_{side}_snot_rear")
            place_sys_on_face(m, "63864", LBG, xn, y_br, z_rl2 + 8.0,  n_rear, (0.0, 1.0, 0.0), f"nac_{side}_snot_rear")
        for y_cv in (210.0, 290.0):
            place_sys_on_face(m, "88930", LBG, xn - 30.0, y_cv, z_rl2, n_rear, ( 1.0, 0.0, 0.0), f"nac_{side}_snot_rear")
            place_sys_on_face(m, "88930", LBG, xn + 30.0, y_cv, z_rl2, n_rear, (-1.0, 0.0, 0.0), f"nac_{side}_snot_rear")
        place_sys_on_face(m, "3460", LBG, xn, 250.0, z_rl2,       n_rear, (1.0, 0.0, 0.0), f"nac_{side}_snot_rear")
        place_sys_on_face(m, "4162", LBG, xn, 250.0, z_rl2 + 8.0, n_rear, (1.0, 0.0, 0.0), f"nac_{side}_snot_rear")

        # 3) Rounded EAPS Chin Intake Nose Lip (over nac_intake_chin_ramp @ Z_TIP-160 -> free face holes @ Y=210, X=xn±20!)
        z_eaps_face = Z_TIP - 170.0
        n_fwd = (0.0, 0.0, -1.0)
        R_4274_FWD = pin4274_orient(n_fwd)
        for dx_ep in (-20.0, 20.0):
            m.place_ldu("4274", LBG, xn + dx_ep, 210.0, z_eaps_face, R_4274_FWD, custom_shape=f"nac_{side}_snot_eaps_pin")
        # 3021 (2x3) @ Y=220 (Y-studs 210, 230) & Y=280 (Y-studs 270, 290), bridged cleanly at Y=250 by 3623 (1x3) @ z_eaps_face - 8!
        place_sys_on_face(m, "3021",  DBG, xn, 220.0, z_eaps_face,       n_fwd, (0.0, 1.0, 0.0), f"nac_{side}_snot_eaps")
        place_sys_on_face(m, "3021",  DBG, xn, 280.0, z_eaps_face,       n_fwd, (0.0, 1.0, 0.0), f"nac_{side}_snot_eaps")
        place_sys_on_face(m, "3623",  DBG, xn, 250.0, z_eaps_face - 8.0, n_fwd, (1.0, 0.0, 0.0), f"nac_{side}_snot_eaps")
        place_sys_on_face(m, "63864", DBG, xn, 250.0, z_eaps_face - 16.0, n_fwd, (1.0, 0.0, 0.0), f"nac_{side}_snot_eaps")
        for dx_e in (-20.0, 20.0):
            place_sys_on_face(m, "11477", DBG, xn + dx_e, 280.0, z_eaps_face - 8.0, n_fwd, (0.0, -1.0, 0.0), f"nac_{side}_snot_eaps")
            place_sys_on_face(m, "11477", DBG, xn + dx_e, 220.0, z_eaps_face - 8.0, n_fwd, (0.0,  1.0, 0.0), f"nac_{side}_snot_eaps")
        place_sys_on_face(m, "3070b", DBG, xn, 290.0, z_eaps_face - 8.0, n_fwd, (0.0, 1.0, 0.0), f"nac_{side}_snot_eaps")
        place_sys_on_face(m, "3070b", DBG, xn, 210.0, z_eaps_face - 8.0, n_fwd, (0.0, 1.0, 0.0), f"nac_{side}_snot_eaps")

    return m


def main():
    from v22.joint_audit import audit_mechanical_joints, print_joint_report
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Scale-True 1:17.0 W1 v6 (100% Real-Joint Verified Wing + Nacelles).")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "w1_wing_dual_nacelles"))
    args = parser.parse_args()

    model = build_w1_wing_dual_nacelles()
    jrep = audit_mechanical_joints(model)
    print_joint_report(jrep, "W1 v7 (Opzione B System SNOT) Strict LEGO Mechanical Joint Audit")
    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")

    owc_theta_rad = math.asin(math.sqrt(700.0) / 40.0)
    meta = {
        "id": "w1",
        "title": "V-22 Integrale W1 v7 (Opzione B System SNOT · 1:17,03): Profilo Alare Curvo 88930 + Nacelle Arrotondate + 100% Giunti Reali",
        "subtitle": "Audit giunti reali LDraw 100% (0 flottanti) + Pelle ala System SNOT (88930/87079) + Carenature nacelle curve SNOT",
        "scale": "Scala Reale 1:17,03 (151,2 × 60,5 × 34,2 cm · Ala 83,2 cm)",
        "exclusions": [
            "Audit giunti meccanici reali (pin-in-hole, axle-in-hole, stud-clutch, gear-mesh): 100% in UNA catena rigida, 0 pezzi flottanti",
            "Opzione B System SNOT: profilo alare bombato (88930 + tile 87079 senza fori) + carenature nacelle arrotondate + EAPS 3D",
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
    if jrep["floating_parts"]:
        raise SystemExit(f"ERROR: {len(jrep['floating_parts'])} floating/disconnected parts in real-joint audit!")
    if jrep["zero_joint_parts"]:
        raise SystemExit(f"ERROR: {len(jrep['zero_joint_parts'])} parts with ZERO mechanical joints!")
    if jrep["under_constrained_panels"]:
        raise SystemExit(f"ERROR: {len(jrep['under_constrained_panels'])} panels with < 2 real joints!")


if __name__ == "__main__":
    main()
