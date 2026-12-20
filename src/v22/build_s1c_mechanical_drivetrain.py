"""
V-22 Osprey Study 1C (v22_s1c):
True Mechanical V-22 Osprey Drivetrain Bench — Pure LEGO Technic Mechanical Object
(Ralla Grande 60T 18938/18939 + Doppia Ruota Libera Unidirezionale Automatica OEI + 100% Manuale).

Verified 100% physically interconnected mechanical chain (0 floating parts, 0 voxel collisions,
0 3D OBB SAT overlaps, 0 Rebrickable catalog mismatches):
  1. Dual Hollow Conversion Spindles (2x Large 60T Turntables 18938 Black + 18939 LBG):
     - Stationary 18939 bases pinned directly (6x 2780 pins each) onto vertical 64179 (5x7 open-center) bench frames
     - Rotating 18938 60T tops carry vertical 64179 tilting gearbox backbones (0 deg Helicopter <-> 90 deg Airplane)
     - Single Front Blue 24T Tilt Handwheel -> mirrored 12T bevels -> twin 4716 Worm Gears directly meshing
       both 60T outer rings (exact 60:1 self-locking irreversible synchronized tilt!)
  2. Continuous Interconnect Drive Shaft (ICDS) & Central Midwing Gearbox (MWGB):
     - Continuous Black ICDS shaft passes LITERALLY THROUGH THE OPEN CENTER of both 60T turntables & 64179 frames!
     - Central MWGB (open 64179 frame): 12T perp 12T bevel PTO driving a rear Orange 24T Accessory Flywheel,
       plus a real hinged manual Red Rotor Brake lever engaging a 16T brake gear on the ICDS!
  3. Left & Right Open Tilting Gearbox Units (TAGB + Pylon Driveshaft + PRGB + Automatic One-Way Overrunning Clutch):
     - TAGB (Tilt-Axis Gearbox): coaxial 12T perp 12T bevel pair right on the tilt axis (naturally counter-rotating
       real V-22 directions: Left CW and Right CCW from one single ICDS shaft, staying meshed across 0 -> 90 deg tilt!)
     - Pylon-Mounted Driveshaft: vertical shaft carrying TAGB 12T bevel (bottom) -> 8T pinion (top)
     - PRGB (Proprotor Gearbox): 8T -> 24T (3:1 reduction) driving the exposed Yellow/Red Proprotor Output Pointer
       (NO blades, NO spinner, NO fake aerodynamic shells!)
     - Real Gravity-Independent Automatic One-Way Overrunning Clutch (Ruota Libera Unidirezionale Automatica) on EACH side:
       Engine 16T (94925 Black @ Z=+100) drives DBG 16T Idler (6542b on 6558 friction pin) carried inside an Orange
       32523 sandwich swinging arm pivoting freely on the Engine shaft (exact 40-40-60 LDU triangle, theta=41.41 deg).
       Forward drive self-wedges the idler into exact 40.0 LDU mesh with PRGB 16T (94925 LBG @ Z=+40); if an engine
       stops (OEI) or reverses, the spinning PRGB gear automatically kicks the Orange arm outward (+16.6 deg against
       the Blue stop rail), silently decoupling the failed engine with ZERO drag at ANY tilt angle (0 -> 90 deg)!
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from collections import deque
from typing import List, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import (
    BLACK,
    BLUE,
    DBG,
    LBG,
    ORANGE,
    R_BEAM_X_HZ,
    R_BEAM_Z_HY,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_LONG_Z,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    R_RIB_Y,
    RED,
    YELLOW,
    finalize_study,
    rot_y_mat,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_banco_e_tilt_60t.ldr", "Banco aperto con doppi montanti 64179, ralle fisse 18939 (60T) e comando tilt manuale 60:1 a viti senza fine 4716"),
    ("sub_icds_e_mwgb.ldr",      "Albero passante ICDS dentro le ralle 60T, scatola centrale MWGB (64179), volano PTO Orange e leva freno rotore Red"),
    ("sub_gruppo_sx_oei.ldr",    "Gruppo basculante SX su ralla 18938: TAGB 12T, PRGB 3:1 (CW) e ruota libera unidirezionale automatica OEI (braccio Orange + 6542b)"),
    ("sub_gruppo_dx_oei.ldr",    "Gruppo basculante DX su ralla 18938: TAGB 12T controrotante, PRGB 3:1 (CCW) e ruota libera unidirezionale automatica OEI"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "ICDS & MWGB":
        return "sub_icds_e_mwgb.ldr"
    if sec == "Left Tilting Unit":
        return "sub_gruppo_sx_oei.ldr"
    if sec == "Right Tilting Unit":
        return "sub_gruppo_dx_oei.ldr"
    return "sub_banco_e_tilt_60t.ldr"


def _vec_norm(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    l = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
    return (v[0] / l, v[1] / l, v[2] / l)


def orient_axes(
    lx_world: Tuple[float, float, float],
    ly_world: Tuple[float, float, float],
    lz_world: Tuple[float, float, float],
) -> Tuple[float, ...]:
    """Build 3x3 LDraw rotation matrix whose columns are LDraw world directions (Y down) of local (+X, +Y, +Z)."""
    ex = _vec_norm(lx_world)
    ey = _vec_norm(ly_world)
    ez = _vec_norm(lz_world)
    return (
        ex[0], ey[0], ez[0],
        ex[1], ey[1], ez[1],
        ex[2], ey[2], ez[2],
    )


def audit_physical_connectivity(model: LDrawModel, tol_ldu: float = 2.5) -> Tuple[int, List[str]]:
    """Verify every single part belongs to ONE physically connected mechanical object anchored to baseplate."""
    n = len(model.parts)
    if n == 0:
        return 0, []
    adj = [[] for _ in range(n)]
    bboxes = [p.wbbox for p in model.parts]
    for i in range(n):
        bi = bboxes[i]
        for j in range(i + 1, n):
            bj = bboxes[j]
            if (
                bi[0] - tol_ldu <= bj[1] and bi[1] + tol_ldu >= bj[0]
                and bi[2] - tol_ldu <= bj[3] and bi[3] + tol_ldu >= bj[2]
                and bi[4] - tol_ldu <= bj[5] and bi[5] + tol_ldu >= bj[4]
            ):
                adj[i].append(j)
                adj[j].append(i)

    visited = [False] * n
    q = deque([0])
    visited[0] = True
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
            disconnected.append(f"{p.part_key}({p.section}/{p.custom_shape}) bbox={[round(v,1) for v in p.wbbox]}")
    return sum(visited), disconnected


def build_s1c_mechanical_drivetrain() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Study 1C - Trasmissione Meccanica Pura LEGO Technic (Ralle 60T, Frizioni OEI 6539/6542b/6641, 100% Manuale)",
        author="Antigravity LEGO CAD",
    )

    # Exact mechanical datums (Y_up in LDU; LDraw Y = -Y_up):
    Y_WORM   = 78.0    # sy=8..10 Technic brick pinhole (8*8 + 14 = 78.0!)
    Y_TILT   = 166.0   # Exact 88.0 LDU above Y_WORM -> 18938 bottom (89.3) clears 3701 (88.0) while meshing 4716 (89.4 > 88.0)!
    X_TT     = 260.0   # Left (-260) and Right (+260) 60T Conversion Spindle centerlines
    X_STAT_F = 220.0   # Stationary 64179 (5x7 frame) inboard of 18939 (X=[210,230], flush against 18939 @ 230!)
    X_ROT_F  = 300.0   # Rotating 64179 (5x7 frame) outboard of 18938 (X=[290,310], flush against 18938 @ 290!)
    X_GEAR   = 336.0   # Tilting gearbox shaft plane (26 LDU outboard of 64179 [310] -> clears 16T R=21.9 & 6539 R=20!)
    X_OUT_F  = 370.0   # Outer vertical structural tie-columns (24 LDU outboard of X_GEAR -> clears 16T R=21.9!)
    Z_SYNC   = 120.0   # Front synchronized tilt cross-shaft centerline (exact 3700 px pinhole at sz=5..6!)

    # ========================================================================
    # 1. Open Bench Frame, Dual 60T Conversion Spindles & 60:1 Worm Tilt Drive
    # ========================================================================
    m.next_step("Banco aperto, montanti 64179, ralle 60T (18939) e comando tilt 60:1 a viti senza fine 4716", "Bench & Tilt 60T")

    # Rigid open-grid studful baseplate (sx=-16..+15 -> X=[-320,+320], sz=-6..+7 -> Z=[-120,+140])
    m.fill_layer({(sx, sz): DBG for sx in range(-16, 16) for sz in range(-6, 8)}, sy0=0, kind="plate", grain="x")
    for sx_r in (-16, -8, 0, 8):
        m.place_grid("3738", LBG, sx_r, 1, -5, high_dir="pz")
        m.place_grid("3738", LBG, sx_r, 1,  4, high_dir="pz")

    # Left & Right Stationary 60T Spindle Bulkheads & Dual 4716 Worm-Gear Bearings
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        sx_col = -11 if s < 0 else 10
        for sz_c in (-4, 2):  # Z=[-80,-40] and Z=[+40,+80]
            for sy_b in (1, 4, 7):
                m.fill_layer({(sx_col, sz_c): DBG, (sx_col, sz_c + 1): DBG}, sy0=sy_b, kind="brick", grain="z")
            m.fill_layer({(sx_col, sz_c): DBG, (sx_col, sz_c + 1): DBG}, sy0=10, kind="plate", grain="z")
            m.place_grid("3700", LBG, sx_col, 11, sz_c, high_dir="px")

        # Vertical Stationary 64179 (5x7 Open-Center Frame, LBG) at X = s*220, Y_TILT = 166, Z = 0:
        R_FRAME_VERT = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
        m.place_ldu("64179", LBG, s * X_STAT_F, Y_TILT, 0.0, R_FRAME_VERT, custom_shape=f"bench_spindle_frame_{side}")
        # Flush inboard gussets at X = s*190 (X=s*[181,199], 1 LDU clear inboard of 3700 [200,220]!)
        for z_g in (-60.0, 60.0):
            m.place_ldu("32523", LBG, s * 190.0, 116.0, z_g, R_RIB_Y, custom_shape=f"bench_gusset_{side}")
            m.place_ldu("6558", BLACK, s * 205.0, 126.0, z_g, R_PIN_X, custom_shape=f"bench_frame_anchor_{side}")
            m.place_ldu("2780", BLACK, s * 200.0, 102.0, z_g, R_PIN_X, custom_shape=f"bench_frame_anchor_{side}")

        # Stationary 60T Large Turntable Base (18939 LBG) centered at (s*260, 166, 0), flush against 64179 @ s*230!
        R_TT = orient_axes((0.0, -1.0, 0.0), (-float(s), 0.0, 0.0), (0.0, 0.0, float(s)))
        m.place_ldu("18939", LBG, s * X_TT, Y_TILT, 0.0, R_TT, custom_shape=f"bench_turntable_60t_base_{side}")
        for dy_p in (-40.0, 40.0):
            for z_p in (-20.0, 0.0, 20.0):
                m.place_ldu("2780", BLACK, s * (X_STAT_F + 10.0), Y_TILT + dy_p, z_p, R_PIN_X, custom_shape=f"bench_tt_pin_{side}")

        # --- Dual Aligned Worm-Gear Bearing Pillars (X = s*260, Z = -60 and Z = +60, Y_WORM = 78.0!) ---
        sx_w3701 = -15 if s < 0 else 11
        sx_wpil  = -14 if s < 0 else 12
        for sz_w in (-3, 2):
            for sy_w in (1, 4):
                m.fill_layer({(sx_wpil, sz_w): DBG, (sx_wpil + 1, sz_w): DBG}, sy0=sy_w, kind="brick", grain="x")
            m.fill_layer({(sx_wpil, sz_w): DBG, (sx_wpil + 1, sz_w): DBG}, sy0=7, kind="plate", grain="x")
            m.place_grid("3701", BLUE, sx_w3701, 8, sz_w, high_dir="pz")
        m.place_ldu("3708",  BLACK,  s * X_TT, Y_WORM,  25.0, R_PIN_Z,  custom_shape=f"tilt_worm_axle_{side}")
        m.place_ldu("4716",  BLACK,  s * X_TT, Y_WORM,   0.0, R_GEAR_Z, custom_shape=f"tilt_worm_gear_{side}")
        m.place_ldu("3713",  LBG,    s * X_TT, Y_WORM, -30.0, R_GEAR_Z, custom_shape=f"tilt_worm_bush_{side}")
        m.place_ldu("3713",  LBG,    s * X_TT, Y_WORM,  30.0, R_GEAR_Z, custom_shape=f"tilt_worm_bush_{side}")
        m.place_ldu("32270", YELLOW, s * X_TT, Y_WORM, Z_SYNC - 20.0, R_GEAR_Z, custom_shape=f"tilt_worm_12t_{side}")
        m.place_ldu("32270", YELLOW, s * (X_TT - 20.0), Y_WORM, Z_SYNC, R_GEAR_X, custom_shape="tilt_sync_12t")

    # Front Synchronized Tilt Cross-Shaft (X = -250..+250, Y_WORM = 78.0, Z = +120.0 -> sz=5..6!)
    for sx_sb in (-10, -3, 2, 9):
        for sy_sb in (1, 4):
            m.fill_layer({(sx_sb, 5): DBG, (sx_sb, 6): DBG}, sy0=sy_sb, kind="brick", grain="z")
        m.fill_layer({(sx_sb, 5): DBG, (sx_sb, 6): DBG}, sy0=7, kind="plate", grain="z")
        m.place_grid("3700", BLUE, sx_sb, 8, 5, high_dir="px")
    # Sync Cross-Shaft with joiner cleanly offset at X=-40 (clear of 12T bevel @ X=+20!):
    # Left 3707 (8L=160): [-242,-82] -> joiner @ -81 -> Right 3708 (12L=240): [-80,+160] -> joiner @ +161 -> 3705 (4L=80): [+162,+242]!
    m.place_ldu("3707",  BLACK, -162.0, Y_WORM, Z_SYNC, R_PIN_X,  custom_shape="tilt_sync_axle")
    m.place_ldu("6538b", BLACK,  -81.0, Y_WORM, Z_SYNC, R_GEAR_X, custom_shape="tilt_sync_join")
    m.place_ldu("3708",  BLACK,   38.0, Y_WORM, Z_SYNC, R_PIN_X,  custom_shape="tilt_sync_axle")
    m.place_ldu("6538b", BLACK,  158.0, Y_WORM, Z_SYNC, R_GEAR_X, custom_shape="tilt_sync_join")
    m.place_ldu("3705",  BLACK,  199.0, Y_WORM, Z_SYNC, R_PIN_X,  custom_shape="tilt_sync_axle")
    # Front Center Tilt Manual Handwheel (Blue 24T + Red Handle) — bearing at sz=8 (Z=[+160,+180], 10 LDU clear of 12T @ Z=+140!)
    m.place_ldu("32270", YELLOW,  20.0, Y_WORM, Z_SYNC,        R_GEAR_X, custom_shape="tilt_sync_12t")
    m.place_ldu("32270", YELLOW,   0.0, Y_WORM, Z_SYNC + 20.0, R_GEAR_Z, custom_shape="tilt_crank_12t")
    m.fill_layer({(sx, sz): DBG for sx in (-2, -1, 0, 1) for sz in (7, 8)}, sy0=0, kind="plate", grain="x")
    for sy_hb in (1, 4):
        m.fill_layer({(-2, 8): DBG, (-1, 8): DBG, (0, 8): DBG, (1, 8): DBG}, sy0=sy_hb, kind="brick", grain="x")
    m.fill_layer({(-2, 8): DBG, (-1, 8): DBG, (0, 8): DBG, (1, 8): DBG}, sy0=7, kind="plate", grain="x")
    m.place_grid("3701", BLUE, -2, 8, 8, high_dir="pz")  # Exact Z-bore at X=0, Y_WORM=78.0, Z=[+160,+180]!
    m.place_ldu("3705",  BLACK,  0.0, Y_WORM, 168.0, R_PIN_Z,  custom_shape="tilt_crank_axle")
    m.place_ldu("3648b", BLUE,   0.0, Y_WORM, 195.0, R_GEAR_Z, custom_shape="tilt_crank_24t")
    m.place_ldu("43093", BLACK,  0.0, Y_WORM + 20.0, 203.0, R_PIN_Z,  custom_shape="tilt_crank_handle_pin")
    m.place_ldu("3713",  RED,    0.0, Y_WORM + 20.0, 217.0, R_GEAR_Z, custom_shape="tilt_crank_handle")

    # ========================================================================
    # 2. Continuous ICDS Through Both 60T Turntables + Central MWGB (PTO & Rotor Brake)
    # ========================================================================
    m.next_step("Albero passante ICDS dentro le ralle 60T, scatola centrale MWGB, volano PTO Orange e freno rotore Red", "ICDS & MWGB")

    # Central MWGB Support Columns (sx=-3 and sx=+2 -> X=[-60,-40] and [+40,+60], sz=-2..+1 -> Z=[-40,+40])
    for sx_m in (-3, 2):
        for sy_m in (1, 4, 7):
            m.fill_layer({(sx_m, -2): DBG, (sx_m, -1): DBG, (sx_m, 0): DBG, (sx_m, 1): DBG}, sy0=sy_m, kind="brick", grain="z")
        m.fill_layer({(sx_m, -2): DBG, (sx_m, -1): DBG, (sx_m, 0): DBG, (sx_m, 1): DBG}, sy0=10, kind="plate", grain="z")
        m.place_grid("3701", LBG, sx_m, 11, -2, high_dir="px")

    # Horizontal Open-Center MWGB Gearbox Frame (64179 LBG, centered at X=0, Y_TILT=166, Z=0, Y_up=[156,176]!):
    R_MWGB_FRAME = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))
    m.place_ldu("64179", LBG, 0.0, Y_TILT, 0.0, R_MWGB_FRAME, custom_shape="mwgb_frame")
    # 4 vertical LBG 32523 (3L) support struts cleanly INSIDE X=±50, Y_up=[97,155] (flush below MWGB [156] & flush inside 3701 [40..60]!)
    for x_ms in (-50.0, 50.0):
        for z_ms in (-40.0, 40.0):
            # Placed cleanly OUTSIDE X=±70 at X=±80? Wait: Z=±40 has 3701 ending at Z=±40!
            # Place 32523 at X=±50, Z=±50 (flush outside Z=[-40,+40] of 3701!), Y_up=[97,155] (flush below MWGB [156]!)
            z_out = -50.0 if z_ms < 0 else 50.0
            m.place_ldu("32523", LBG, x_ms, 126.0, z_out, R_RIB_Y, custom_shape="mwgb_support")
            m.place_ldu("2780", BLACK, x_ms, 156.0, z_out - (5.0 if z_out > 0 else -5.0), R_PIN_Y, custom_shape="mwgb_pin")
            m.place_ldu("2780", BLACK, x_ms, 102.0, z_out - (10.0 if z_out > 0 else -10.0), R_PIN_Z, custom_shape="mwgb_pin")

    # Continuous Interconnect Drive Shaft (ICDS) passing SMOOTH & UNBROKEN THROUGH BOTH 60T TURNTABLES!
    # Center 3708 ([-120,+120]) -> 6538b (±121) -> 3705 4L (±[122,200]) -> 6538b (±201, CLEAR inboard of 18939 [230]!) ->
    # 3706 6L (±[202,322]) passing unbroken right through Stationary 64179, 18939, 18938, Rotating 64179 -> TAGB 12T @ ±316!
    m.place_ldu("3708",  BLACK,    0.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")
    for s in (-1, 1):
        m.place_ldu("6538b", BLACK, s * 121.0, Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3705",  BLACK, s * 161.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")
        m.place_ldu("6538b", BLACK, s * 201.0, Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3706",  BLACK, s * 262.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")

    # MWGB Bevel PTO (12T 32270 on ICDS @ X=+20 perp 12T 32270 @ X=0, Z=-20 -> cleanly inside 64179 open window!)
    m.place_ldu("32270", YELLOW, 20.0, Y_TILT,   0.0, R_GEAR_X, custom_shape="icds_mwgb_12t")
    m.place_ldu("32270", YELLOW,  0.0, Y_TILT, -20.0, R_GEAR_Z, custom_shape="mwgb_pto_12t")
    m.place_ldu("3705",  BLACK,   0.0, Y_TILT, -50.0, R_PIN_Z,  custom_shape="mwgb_pto_axle")
    m.place_ldu("3648b", ORANGE,  0.0, Y_TILT, -82.0, R_GEAR_Z, custom_shape="mwgb_pto_flywheel_24t")
    m.place_ldu("43093", BLACK,   0.0, Y_TILT + 20.0, -90.0, R_PIN_Z,  custom_shape="mwgb_pto_ind_pin")
    m.place_ldu("3713",  YELLOW,  0.0, Y_TILT + 20.0, -104.0, R_GEAR_Z, custom_shape="mwgb_pto_indicator")

    # REAL MECHANICAL ROTOR BRAKE ON MWGB (Red Locking Lever + 16T LBG Brake Gear on ICDS at X = -25!)
    # Two vertical 32523 upright pivot ears pinned flush OUTSIDE MWGB 64179 at Z=+60 (X=-40 and X=0 -> Y_up=206 pinhole!)
    m.place_ldu("94925", LBG,   -25.0, Y_TILT,  0.0, R_GEAR_X, custom_shape="icds_brake_16t")
    for x_be in (-36.0, 4.0):
        m.place_ldu("32523", DBG,   x_be, Y_TILT + 20.0, 60.0, R_RIB_Y, custom_shape="mwgb_brake_ear")
        m.place_ldu("2780",  BLACK, x_be, Y_TILT,        50.0, R_PIN_Z, custom_shape="mwgb_brake_ear_pin")
    m.place_ldu("3705",  BLACK, -16.0, Y_TILT + 40.0, 60.0, R_PIN_X,  custom_shape="mwgb_brake_pivot")
    m.place_ldu("32523", RED,   -16.0, Y_TILT + 40.0, 40.0, R_LONG_Z, custom_shape="mwgb_brake_lever")
    m.place_ldu("43093", BLACK, -16.0, Y_TILT + 50.0, 40.0, R_PIN_Y,  custom_shape="mwgb_brake_pin")
    m.place_ldu("3713",  RED,   -16.0, Y_TILT + 62.0, 40.0, R_GEAR_Y, custom_shape="mwgb_brake_knob")

    # ========================================================================
    # 3 & 4. Left & Right Open Tilting Gearbox Units (60T Top + TAGB + Pylon + PRGB + OEI Clutch!)
    # ========================================================================
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        sec_name = "Left Tilting Unit" if s < 0 else "Right Tilting Unit"
        m.next_step(f"Gruppo basculante {side} su ralla 18938: TAGB 12T, albero pilone, PRGB 3:1 e frizione OEI (6539/6542b/6641)", sec_name)

        # 1) Rotating 60T Large Turntable Top (18938 Black) centered at (s*260, 166, 0), meshing 4716 Worm @ Y=78!
        R_TT = orient_axes((0.0, -1.0, 0.0), (-float(s), 0.0, 0.0), (0.0, 0.0, float(s)))
        m.place_ldu("18938", BLACK, s * X_TT, Y_TILT, 0.0, R_TT, custom_shape=f"nac_{side}_turntable_60t")

        # 2) Rotating 64179 (5x7 Open-Center Frame, Black) pinned DIRECTLY onto 18938 outboard face (X = s*300)!
        R_FRAME_VERT = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
        m.place_ldu("64179", BLACK, s * X_ROT_F, Y_TILT, 0.0, R_FRAME_VERT, custom_shape=f"nac_{side}_backbone")
        for dy_p in (-40.0, 40.0):
            for z_p in (-20.0, 0.0, 20.0):
                m.place_ldu("2780", BLACK, s * (X_ROT_F - 10.0), Y_TILT + dy_p, z_p, R_PIN_X, custom_shape=f"nac_{side}_tt_pin")

        # 3) Open Rigid Tilting Gearbox Cage — EXACT 20-LDU (1-stud) REAL PINHOLE GRID!
        # 40490 vertical columns @ Y=216 -> real X-pinholes at Y = 136, 156, 176, 196, 216, 236, 256, 276, 296!
        # 40490 horizontal rails @ Y=136, 256, 296 -> real Y-pinholes at Z = -40, 0 (Pylon), +40 (Rotor), +80 (Engine), +120!
        for y_rail in (136.0, 256.0, 296.0):
            m.place_ldu("40490", LBG, s * X_GEAR, y_rail, 40.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_gear_rail")
        for z_col in (-40.0, 120.0):
            m.place_ldu("40490", DBG, s * X_OUT_F, 216.0, z_col, R_RIB_Y, custom_shape=f"nac_{side}_cage_col")
            z_tie = -60.0 if z_col < 0 else 140.0
            z_pin = -50.0 if z_col < 0 else 130.0
            for y_tie in (136.0, 256.0, 296.0):
                m.place_ldu("32523", DBG, s * 340.0, y_tie, z_tie, R_BEAM_X_HZ, custom_shape=f"nac_{side}_cage_tie")
                m.place_ldu("2780", BLACK, s * X_GEAR,  y_tie, z_pin, R_PIN_Z, custom_shape=f"nac_{side}_cage_pin")
                m.place_ldu("2780", BLACK, s * X_OUT_F, y_tie, z_pin, R_PIN_Z, custom_shape=f"nac_{side}_cage_pin")
        # Rear Structural Bridge Beams linking Rotating 64179 (X=s*300, Z=-60, Y=116/196) to Outer Rear Column (X=s*370, Z=-40)!
        for y_br in (116.0, 196.0):
            m.place_ldu("32523", DBG, s * 340.0, y_br, -60.0, R_BEAM_X_HZ, custom_shape=f"nac_{side}_cage_bridge")
            m.place_ldu("2780", BLACK, s * 310.0, y_br, -60.0, R_PIN_X, custom_shape=f"nac_{side}_cage_pin")
            m.place_ldu("2780", BLACK, s * X_OUT_F, y_br, -50.0, R_PIN_Z, custom_shape=f"nac_{side}_cage_pin")

        # 4) TAGB (Tilt-Axis Gearbox — 90 deg Coaxial Bevel Pair RIGHT ON THE TILT AXIS!):
        m.place_ldu("32270", YELLOW, s * (X_GEAR - 20.0), Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_tagb_12t")
        m.place_ldu("3706",  BLACK,  s * X_GEAR, 240.0, 0.0, R_PIN_Y,  custom_shape=f"nac_{side}_pylon_axle")
        m.place_ldu("32270", YELLOW, s * X_GEAR, 186.0, 0.0, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_12t")
        m.place_ldu("3647",  YELLOW, s * X_GEAR, 276.0, 0.0, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_8t")
        m.place_ldu("32123b", LBG,   s * X_GEAR, 311.0, 0.0, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_bush")

        # 5) PRGB Main Proprotor Output Shaft (Shaft 2, X = s*336, Z = +40, Y_up = [136, 355]):
        # Note: real V-22 rotation directions -> Left Rotor = CW (-Y), Right Rotor = CCW (+Y)!
        m.place_ldu("3708",  BLACK,  s * X_GEAR, 250.0, 40.0, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_axle")
        m.place_ldu("94925", LBG,    s * X_GEAR, 216.0, 40.0, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_16t")
        m.place_ldu("3648b", LBG,    s * X_GEAR, 276.0, 40.0, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_24t")
        m.place_ldu("3648b", YELLOW, s * X_GEAR, 330.0, 40.0, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_flange_24t")
        m.place_ldu("32523", RED,    s * X_GEAR, 350.0, 40.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_rotor_pointer")
        m.place_ldu("43093", BLACK,  s * X_GEAR, 340.0, 60.0, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_ptr_pin")

        # 6) MANUAL ENGINE INPUT + AUTOMATIC ONE-WAY OVERRUNNING CLUTCH (Ruota Libera Automatica OEI!)
        # Shaft 3 (Engine Input) at exact 40490 pinhole #8: X = s*336, Z = +100 (Delta-Z = 60.0 LDU from Rotor @ Z=+40!)
        # Exact isosceles 40-40-60 LDU gear triangle (16T <-> 16T = 40.0 LDU mesh!):
        #   - Engine 16T (94925 Black) keyed onto Shaft 3 @ (s*336, Y=216, Z=100)
        #   - Orange 32523 Sandwich Swinging Carrier (Y=198 bottom, Y=234 top) pivots FREELY on Shaft 3
        #   - DBG 6542b 16T Idler Gear on 6558 Blue Friction Pin sits at exact theta_in = 41.41 deg outboard:
        #       X_idl = s*(336 + 26.46) = s*362.46, Z_idl = 70.0 -> dist(Idler, Rotor) = 40.000 LDU EXACT!
        #   - Forward Drive (L=CW, R=CCW): self-wedges INWARD into exact 40.0 LDU mesh with PRGB 16T!
        #   - OEI Failure / Reverse: spinning PRGB kicks Orange arm OUTWARD +16.6 deg to theta_out = 58.0 deg
        #     against the Blue mechanical stop rail (X=s*388), cleanly separating gears by 8.9 LDU with ZERO drag!
        theta_deg = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096 deg
        theta_rad = math.radians(theta_deg)
        x_idl = s * (X_GEAR + 40.0 * math.sin(theta_rad))
        z_idl = 100.0 - 40.0 * math.cos(theta_rad)  # Exact 70.0 LDU!
        x_arm = 0.5 * (s * X_GEAR + x_idl)
        z_arm = 0.5 * (100.0 + z_idl)               # Exact 85.0 LDU!
        R_ARM = rot_y_mat(-s * theta_deg)

        m.place_ldu("3707",  BLACK,  s * X_GEAR, 180.0, 100.0, R_PIN_Y,  custom_shape=f"nac_{side}_eng_axle")
        m.place_ldu("3648b", RED,    s * X_GEAR, 106.0, 100.0, R_GEAR_Y, custom_shape=f"nac_{side}_eng_crank_24t")
        m.place_ldu("43093", BLACK,  s * X_GEAR,  96.0, 120.0, R_PIN_Y,  custom_shape=f"nac_{side}_eng_handle_pin")
        m.place_ldu("3713",  YELLOW, s * X_GEAR,  84.0, 120.0, R_GEAR_Y, custom_shape=f"nac_{side}_eng_handle")
        m.place_ldu("94925", BLACK,  s * X_GEAR, 216.0, 100.0, R_GEAR_Y, custom_shape=f"nac_{side}_eng_gear_16t")
        # Orange Swinging Sandwich Carrier + DBG 16T Idler on Blue 6558 Friction Pin (exact 20-LDU Y spacing: 196 / 216 / 236!):
        m.place_ldu("32523", ORANGE, x_arm, 196.0, z_arm, R_ARM, custom_shape=f"nac_{side}_owc_arm")
        m.place_ldu("32523", ORANGE, x_arm, 236.0, z_arm, R_ARM, custom_shape=f"nac_{side}_owc_arm")
        m.place_ldu("6558",  BLUE,   x_idl, 216.0, z_idl, R_PIN_Y, custom_shape=f"nac_{side}_owc_idler_pin")
        m.place_ldu("6542b", DBG,    x_idl, 216.0, z_idl, R_GEAR_Y, custom_shape=f"nac_{side}_owc_idler_16t")
        # Blue Outward Freewheel Travel-Stop Rail pinned flush outside front column @ X=s*390, Y=196, Z=+100 (keeps gears 100% visible!):
        m.place_ldu("32523", BLUE,   s * (X_OUT_F + 20.0), 196.0, 100.0, R_LONG_Z, custom_shape=f"nac_{side}_owc_stop_rail")
        m.place_ldu("2780",  BLACK,  s * (X_OUT_F + 10.0), 196.0, 120.0, R_PIN_X,  custom_shape=f"nac_{side}_owc_stop_pin")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Study 1C: Pure Mechanical Drivetrain (60T + Automatic One-Way OEI Freewheel + Manual).")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "s1c_mechanical_drivetrain"))
    args = parser.parse_args()

    model = build_s1c_mechanical_drivetrain()
    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")
    for fl in floating[:10]:
        print("  FLOATING:", fl)

    theta_in_deg = math.degrees(math.asin(math.sqrt(700.0) / 40.0))
    theta_in_rad = math.radians(theta_in_deg)
    meta = {
        "id": "s1c",
        "title": "Studio 1C: Trasmissione Meccanica Pura V-22 (Ralle 60T + Ruota Libera Automatica OEI + 100% Manuale)",
        "subtitle": "Oggetto meccanico reale: 2x Ralle 60T 18938/18939 + Tilt 60:1 (4716) + ICDS coassiale + MWGB/Freno + TAGB controrotante + PRGB 3:1 + 2x Ruote Libere Automatiche OEI",
        "scale": "Banco Meccanico",
        "exclusions": [
            "100% catena meccanica aperta e interconnessa (0 pezzi fluttuanti, 0 carenature finte)",
            "Senza ala, senza pale rotore e senza ogiva/spinner",
        ],
        "pivotY": 166.0,
        "pivotZ": 0.0,
        "wormY": 78.0,
        "syncZ": 120.0,
        "ttX": 260.0,
        "gearX": 336.0,
        "rotorZ": 40.0,
        "engZ": 100.0,
        "idlerDX": round(40.0 * math.sin(theta_in_rad), 3),
        "idlerZ": round(100.0 - 40.0 * math.cos(theta_in_rad), 3),
        "owcOutDeg": 16.6,
        "brakeY": 206.0,
        "brakeZ": 60.0,
    }
    finalize_study(
        study_id="v22_s1c",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_s1c_mechanical_drivetrain",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups=set(),
        meta=meta,
    )
    if floating:
        raise SystemExit(f"ERROR: {len(floating)} floating/disconnected parts detected!")


if __name__ == "__main__":
    main()
