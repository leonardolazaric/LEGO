"""
V-22 Osprey Nacelle — Sottomodello N2 v2 (v22_n2):
Piatto Oscillante Tri-Pala Cinematically Exact (Modello Multibody COMSOL / RecurDyn) in LEGO Technic Puro:
  - Ralla Grande 60T (18939 LBG fissa / 18938 Black rotante) con collari 64179 innestati su tutti e 12 i fori reali!
  - Cardano Reale a 2 Assi a Vista (U: Anello Cardanico 64179 Green su Pitch X + Slitta 32034 Red su Roll Z)
    scorrevole sul Mast continuo (Giunto Cilindrico C: traslazione z + rotazione psi disaccoppiate)!
  - Forbice Anti-Rotazione Reale R-R-S (Green: 32524 + forcella simmetrica 2x 6632 + 32174 Ball Socket su sfera 32474)
    allineata ESATTAMENTE sul piano dell'asse di Roll (Y = Y_GIMBAL = 280.0 LDU -> 0.000 LDU di impuntamento in Collettivo, Pitch e Roll)!
  - 3x Mini Linear Actuator Reali 92693c01 in catena 3x P-S-S (verticali fissi + 3 bielle sferiche 2739a su 6 sfere 6628,
    supporti 48989 a doppio pin parallelo -> ZERO giochi parassiti e ZERO impuntamento radiale)!
  - Forbice di Trascinamento Rotante Reale R-R-S (Orange: 32316 + forcella simmetrica 2x 6632 + 32174 Ball Socket su sfera 32474)
    che trasmette 1:1 la rotazione psi dal Mast al piatto rotante Yellow senza impuntarsi in Pitch/Roll!

Verifica obbligatoria:
  - 0 collisioni voxel, 0 compenetrazioni 3D OBB SAT, 0 errori catalogo Rebrickable
  - 100% catena cinematica connessa (0 pezzi fluttuanti)
  - Rendering LeoCAD real-mesh + simulatore WebGL1 con CINEMATICA INVERSA 3D ESATTA (pistoni 92696 mobili,
    cardano 2 assi reale, bielle 2739a inclinate 3D, ginocchi di entrambe le forbici R-R-S risolti analiticamente).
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
    GREEN,
    LBG,
    ORANGE,
    R_BEAM_Z_HY,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    RED,
    YELLOW,
    finalize_study,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_n2_telaio_e_mast.ldr",            "Telaio aperto PRGB (64179 + longheroni 15L), albero rotore continuo e manovella Yellow 24T"),
    ("sub_n2_attuatori_lineari.ldr",        "3x Mini Linear Actuator 92693c01 (3x P-S-S) con rinvii conici 12T, manovelle e 3 bielle 2739a"),
    ("sub_n2_cardano_e_anti_rotazione.ldr", "Cardano reale a 2 assi (slitta 32034 Red + anello 64179 Green) e Forbice Anti-Rotazione R-R-S"),
    ("sub_n2_piatto_fisso_60t.ldr",         "Ralla fissa 60T (18939) in collare 64179 + culla Pitch Blue + 3 attacchi rigidi 48989"),
    ("sub_n2_piatto_rotante_e_forbice.ldr", "Ralla rotante 60T (18938) in collare Yellow 64179 + 3 sfere passo Red + Forbice Rotante R-R-S Orange"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Actuators":
        return "sub_n2_attuatori_lineari.ldr"
    if sec == "Gimbal & Anti-Rotation":
        return "sub_n2_cardano_e_anti_rotazione.ldr"
    if sec == "Fixed Swashplate":
        return "sub_n2_piatto_fisso_60t.ldr"
    if sec == "Rotating Swashplate":
        return "sub_n2_piatto_rotante_e_forbice.ldr"
    return "sub_n2_telaio_e_mast.ldr"


def _vec_norm(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    l = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
    return (v[0] / l, v[1] / l, v[2] / l)


def _cross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def orient_axes(
    lx_world: Tuple[float, float, float],
    ly_world: Tuple[float, float, float],
    lz_world: Tuple[float, float, float],
) -> Tuple[float, ...]:
    """Build det=+1 LDraw 3x3 rotation matrix whose columns are LDraw world directions (Y down) of local (+X, +Y, +Z)."""
    ex = _vec_norm(lx_world)
    ey = _vec_norm(ly_world)
    ez = _vec_norm(lz_world)
    return (
        ex[0], ey[0], ez[0],
        ex[1], ey[1], ez[1],
        ex[2], ey[2], ez[2],
    )


def beam_in_plane(
    p1: Tuple[float, float, float],
    p2: Tuple[float, float, float],
    hole_axis_ldraw: Tuple[float, float, float],
) -> Tuple[float, float, float, Tuple[float, ...]]:
    """Center (x, y_up, z) and det=+1 rotation for a beam (local +Z from p1->p2, local +Y = hole_axis_ldraw)."""
    dx = p2[0] - p1[0]
    dy_up = p2[1] - p1[1]
    dz = p2[2] - p1[2]
    ez = _vec_norm((dx, -dy_up, dz))  # LDraw Y = -Y_up
    ey = _vec_norm(hole_axis_ldraw)
    ex = _vec_norm(_cross(ey, ez))
    return 0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1]), 0.5 * (p1[2] + p2[2]), orient_axes(ex, ey, ez)


def thin_beam_6632_from_to(
    p_start: Tuple[float, float, float],
    p_end: Tuple[float, float, float],
    hole_axis_ldraw: Tuple[float, float, float],
) -> Tuple[float, float, float, Tuple[float, ...]]:
    """Origin (at p_start, local Z=0 -> local Z=40 at p_end!) and det=+1 rotation for 6632.dat."""
    dx = p_end[0] - p_start[0]
    dy_up = p_end[1] - p_start[1]
    dz = p_end[2] - p_start[2]
    ez = _vec_norm((dx, -dy_up, dz))
    ey = _vec_norm(hole_axis_ldraw)
    ex = _vec_norm(_cross(ey, ez))
    return p_start[0], p_start[1], p_start[2], orient_axes(ex, ey, ez)


def socket_32174_from_ball(
    p_ball: Tuple[float, float, float],
    p_axle: Tuple[float, float, float],
    axle_axis_ldraw: Tuple[float, float, float],
) -> Tuple[float, float, float, Tuple[float, ...]]:
    """
    Place 32174.dat (ball socket center at local Z=-20, perp axle hole along local Y at local Z=+20).
    Center sits at midpoint of p_ball and p_axle (dist = 40.0 LDU), local +Z points from p_ball -> p_axle,
    local +Y points along axle_axis_ldraw.
    """
    dx = p_axle[0] - p_ball[0]
    dy_up = p_axle[1] - p_ball[1]
    dz = p_axle[2] - p_ball[2]
    ez = _vec_norm((dx, -dy_up, dz))
    ey = _vec_norm(axle_axis_ldraw)
    ex = _vec_norm(_cross(ey, ez))
    return 0.5 * (p_ball[0] + p_axle[0]), 0.5 * (p_ball[1] + p_axle[1]), 0.5 * (p_ball[2] + p_axle[2]), orient_axes(ex, ey, ez)


def solve_2bar_knee(
    p_a: Tuple[float, float],
    p_b: Tuple[float, float],
    l1: float,
    l2: float,
    side: float = 1.0,
) -> Tuple[float, float]:
    """Analytical 2D intersection of circles (p_a, l1) and (p_b, l2) in (u, v) plane; side=+1/-1 selects bend direction."""
    du = p_b[0] - p_a[0]
    dv = p_b[1] - p_a[1]
    d = math.hypot(du, dv)
    a = (l1 * l1 - l2 * l2 + d * d) / (2.0 * d)
    h = math.sqrt(max(0.0, l1 * l1 - a * a))
    ux, uv = du / d, dv / d
    # Perpendicular: (-uv, ux) * side
    return (p_a[0] + a * ux - side * h * uv, p_a[1] + a * uv + side * h * ux)


def audit_physical_connectivity(model: LDrawModel, tol_ldu: float = 2.5) -> Tuple[int, List[str]]:
    """Verify every single part belongs to ONE physically connected mechanical object."""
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
            disconnected.append(f"{p.part_key}({p.section}/{p.custom_shape}) bbox={[round(v, 1) for v in p.wbbox]}")
    return sum(visited), disconnected


def build_n2_swashplate_actuators() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Nacelle N2 v2 - Ralla 60T + Cardano 2 Assi + Forbici R-R-S + 3x Attuatori P-S-S",
        author="Antigravity LEGO CAD",
    )

    # Exact 20-LDU real-LEGO pinhole datums (Y_up in LDU; LDraw Y = -Y_up):
    Y_SKID     = 20.0   # Bench runner skids resting flat on table (Y_up=[10,30])
    Y_DRIVE    = 40.0   # Manual 24T handwheels + 4x bevel pairs (12T perp 12T)
    Y_DECK_LO  = 60.0   # Lower PRGB structural deck (lower 64179 + crossbeams)
    Y_ACT_0    = 120.0  # 3x Mini Linear Actuator 92693 origin (trunnions at Y=120 & Y=140!)
    Y_DECK_HI  = 120.0  # Upper PRGB structural deck (upper 64179 + actuator lower clamps)
    Y_ANTI_0   = 180.0  # Rear PRGB tower hinge R (axis X) for Anti-Rotation Scissor R-R-S @ (0, 180, +140)!
    Y_PISTON   = 240.0  # Contracted 92693 piston eye (extends +60 LDU -> Y=300.0 at full collective!)
    Y_GIMBAL   = 280.0  # CENTER OF 2-AXIS REAL GIMBAL U (64179 Green) + SLIDER C (32034 Red) + ANTI-ROT BALL (0, 280, +140)!
    Y_SW_LO    = 300.0  # Blue Fixed Swashplate side rails (X=±60, Z=-120..+120)
    Y_SW_FLG   = 320.0  # 18939 Bottom 60T Turntable flange holes & nested 64179 carrier + 3x Blue crossbeams!
    Y_SW_BALL  = 340.0  # Origin of Large 60T Turntable (18939 LBG / 18938 Black) + 3x Actuator Balls (240+100=340!)
    Y_SW_ROT   = 360.0  # 18938 Top 60T flange holes & nested Yellow 64179 + 3x Red Pitch Balls + Rot Scissor Ball!
    Y_SCISSOR  = 460.0  # Orange Rotating Scissor R-R-S mast hub 6536 (at full collective Y_SW_ROT=420 -> +40 LDU clear!)

    # Exact det=+1 LDraw orientation matrices:
    R_ID            = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))   # 64179: X[-50,+50], Z[-70,+70]
    R_FRAME_H_X     = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))  # 64179: X[-70,+70], Z[-50,+50]
    R_BEAM_X_HY     = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # Beam along X, holes along Y
    R_BEAM_X_HZ     = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0))  # Beam along X, holes along Z
    R_BEAM_Z_HX     = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # Beam along Z, holes along X
    R_BEAM_Y_HX     = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # Vertical beam (Y), holes along X
    R_BEAM_Y_HZ     = orient_axes((-1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)) # Vertical beam (Y), holes along Z
    R_LA_UP_Z       = orient_axes((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)) # 92693 UP (+Y_up), trunnions & piston eye along Z
    R_TOWBALL_PX    = orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)) # ball +10 X, pin -X
    R_TOWBALL_MX    = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))   # ball -10 X, pin +X
    R_TOWBALL_PZ    = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # ball +10 Z, pin -Z
    R_TOWBALL_MZ    = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))  # ball -10 Z, pin +Z
    R_LINK_UP_Z     = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))  # 2739a UP (+100 Y_up), open along Z
    R_32013_DN_HZ   = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))   # Hangs 40 LDU down -> Z-bore
    R_32013_DN_HX   = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))  # Hangs 40 LDU down -> X-bore
    R_32034_SLIDER  = orient_axes((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # Central pinhole vertical (Y), Z-axles
    R_48989_X_PINY  = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))   # Length X (±20), 4 pins Y, 2 holes Z!
    R_48989_Y_PINZ  = orient_axes((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)) # Length Y (±20), 4 pins Z, 2 holes X!
    R_32474_OPEN_MZ = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))  # Blind axle enters from -Z (ball faces +Z)
    R_32474_OPEN_PX = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))   # Blind axle enters from +X (ball faces -X)
    R_6536_MAST_MX  = orient_axes((0.0, -1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, -1.0))

    # ========================================================================
    # 1. Open PRGB Nacelle Structural Frame + Continuous Rotor Mast + Rear Yellow Crank
    # ========================================================================
    m.next_step("Telaio aperto PRGB (64179 + longheroni 15L), albero rotore continuo e manovella Yellow 24T", "Frame & Mast")

    # Central Open-Center 64179 Frames (Lower Y=60, Upper Y=120; R_FRAME_H_X -> X[-70,+70], Z[-50,+50]!)
    for y_f in (Y_DECK_LO, Y_DECK_HI):
        m.place_ldu("64179", LBG, 0.0, y_f, 0.0, R_FRAME_H_X, custom_shape="frame_center_64179")
        m.place_ldu("32316", LBG, 0.0, y_f + 20.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_mast_bearing")
        for z_p in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, 0.0, y_f + 10.0, z_p, R_PIN_Y, custom_shape="frame_pin")

    # Lower Deck X-Crossbeams at Y_DECK_LO=60 (holes Y):
    m.place_ldu("32278", DBG, 0.0, Y_DECK_LO, -120.0, R_BEAM_X_HY, custom_shape="frame_crossbeam_lo")
    m.place_ldu("32525", DBG, 0.0, Y_DECK_LO,   60.0, R_BEAM_X_HY, custom_shape="frame_crossbeam_lo")
    m.place_ldu("32278", DBG, 0.0, Y_DECK_LO,  120.0, R_BEAM_X_HY, custom_shape="frame_crossbeam_lo")

    # Perimeter Skids (Y=20), Mid Z-Rails (Y=80), Upper Z-Rails (Y=160! Clears Y=120/140 clamps cleanly!):
    for s in (-1, 1):
        m.place_ldu("32278", DBG, s * 140.0, Y_SKID, 0.0, R_BEAM_Z_HY, custom_shape="frame_skid")
        m.place_ldu("32278", DBG, s * 140.0,  80.0,  0.0, R_BEAM_Z_HY, custom_shape="frame_rail_mid")
        m.place_ldu("32278", DBG, s * 140.0, 160.0,  0.0, R_BEAM_Z_HY, custom_shape="frame_rail_hi")
        # Inner lower LBG Z-rail (41239 13L, Z=-120..+120) at X=±60, Y=80 (3706 inner rods already pin Z=±40!)
        m.place_ldu("41239", LBG, s * 60.0, 80.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_inner")
        for z_p in (-120.0, 60.0, 120.0):
            m.place_ldu("2780", BLACK, s * 60.0, 70.0, z_p, R_PIN_Y, custom_shape="frame_pin")
        # Inner upper LBG Z-rail (32278 15L, Z=-140..+140 -> supports front clamp & rear tower!) at X=±60, Y=160
        m.place_ldu("32278", LBG, s * 60.0, 160.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_hi")
        # 4 Corner Vertical Tie-Rods (3707 8L Black, Y=10..170 -> center 90) locking Y=20, 60, 80, 160 @ (X=±140, Z=±120):
        for z_c in (-120.0, 120.0):
            m.place_ldu("3707",   BLACK, s * 140.0,  90.0, z_c, R_PIN_Y,  custom_shape="frame_corner_rod")
            m.place_ldu("3713",   LBG,   s * 140.0,  40.0, z_c, R_GEAR_Y, custom_shape="frame_corner_bush")
            m.place_ldu("3713",   LBG,   s * 140.0, 100.0, z_c, R_GEAR_Y, custom_shape="frame_corner_bush")
            m.place_ldu("3713",   LBG,   s * 140.0, 120.0, z_c, R_GEAR_Y, custom_shape="frame_corner_bush")
            m.place_ldu("3713",   LBG,   s * 140.0, 140.0, z_c, R_GEAR_Y, custom_shape="frame_corner_bush")
        # 2 Inner Vertical Tie-Rods (3706 6L Black, Y=50..170 -> center 110) locking lower 64179(60), rail_inner(80), upper 64179(120), rail_hi(160) @ (X=±60, Z=±40):
        for z_i in (-40.0, 40.0):
            m.place_ldu("3706", BLACK, s * 60.0, 110.0, z_i, R_PIN_Y,  custom_shape="frame_inner_rod")
            m.place_ldu("3713", LBG,   s * 60.0, 100.0, z_i, R_GEAR_Y, custom_shape="frame_corner_bush")
            m.place_ldu("3713", LBG,   s * 60.0, 140.0, z_i, R_GEAR_Y, custom_shape="frame_corner_bush")

    # Actuator Trunnion Clamp Beams (Z-holes!) at Y=120 & Y=140:
    # - Z=-80 (rear clamp of Act A): 32278 15L at Y=120 & Y=140
    # - Z=+100 (rear clamp of Act B & C): 32278 15L at Y=120 & Y=140
    # - Z=+20 (front clamp of Act B & C): 2x side 32523 3L (X=±100..±140 -> center ±120) at BOTH Y=120 & Y=140 (clears upper 64179 & mast bearing!)
    for y_c in (120.0, 140.0):
        m.place_ldu("32278", DBG, 0.0, y_c, -80.0, R_BEAM_X_HZ, custom_shape="frame_clamp_front")
        m.place_ldu("32278", DBG, 0.0, y_c, 100.0, R_BEAM_X_HZ, custom_shape="frame_clamp_rear")
    for s in (-1, 1):
        for y_c in (120.0, 140.0):
            m.place_ldu("32523", DBG, s * 120.0, y_c, 20.0, R_BEAM_X_HZ, custom_shape="frame_clamp_mid")
        # Hang Z=-80, Z=+20, Z=+100 clamps rigidly from Y=160 rails via 32013 (all dz=-20 -> 100% clear of corner rods @ Z=+120 & rear tower!):
        for z_cl, dz in ((-80.0, -20.0), (20.0, -20.0), (100.0, -20.0)):
            m.place_ldu("43093", BLACK, s * 140.0, 150.0, z_cl + dz, R_PIN_Y,       custom_shape="frame_pin")
            m.place_ldu("32013", LBG,   s * 140.0, 120.0, z_cl + dz, R_32013_DN_HZ, custom_shape="frame_clamp_hanger")
            m.place_ldu("2780",  BLACK, s * 140.0, 120.0, z_cl + 0.5 * dz, R_PIN_Z, custom_shape="frame_pin")
            m.place_ldu("32523", DBG,   s * 120.0, 120.0, z_cl + dz, R_BEAM_Y_HZ,   custom_shape="frame_clamp_tie")
            m.place_ldu("2780",  BLACK, s * 120.0, 120.0, z_cl + 0.5 * dz, R_PIN_Z, custom_shape="frame_pin")
            m.place_ldu("2780",  BLACK, s * 120.0, 140.0, z_cl + 0.5 * dz, R_PIN_Z, custom_shape="frame_pin")
            if z_cl in (-80.0, 100.0):
                m.place_ldu("43093", BLACK, s * 60.0, 150.0, z_cl + dz, R_PIN_Y,       custom_shape="frame_pin")
                m.place_ldu("32013", LBG,   s * 60.0, 120.0, z_cl + dz, R_32013_DN_HZ, custom_shape="frame_clamp_hanger")
                m.place_ldu("2780",  BLACK, s * 60.0, 120.0, z_cl + 0.5 * dz, R_PIN_Z, custom_shape="frame_pin")

    # Continuous Spinning Rotor Mast (X=0, Z=0): unbroken 12L 3708 from Y=234..474 through ENTIRE Gimbal + Swashplate + Scissor zone!
    m.place_ldu("3707",  BLACK, 0.0, 110.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_lo")    # Y=[30..190]
    m.place_ldu("6538b", BLACK, 0.0, 191.0, 0.0, R_GEAR_Y, custom_shape="mast_joiner")     # Y=[171..211]
    m.place_ldu("32062", BLACK, 0.0, 212.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_mid")   # Y=[192..232]
    m.place_ldu("6538b", BLACK, 0.0, 233.0, 0.0, R_GEAR_Y, custom_shape="mast_joiner")     # Y=[213..253]
    m.place_ldu("3708",  BLACK, 0.0, 354.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_hi")    # Y=[234..474] UNBROKEN!
    m.place_ldu("3713",  LBG,   0.0, 100.0, 0.0, R_GEAR_Y, custom_shape="mast_bush")

    # Rear Manual Rotor Spin Drive (Y_DRIVE=40, Z=+20..+204 -> Yellow 24T Handwheel!):
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE,   0.0, R_GEAR_Y, custom_shape="mast_bevel_12t")
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE,  20.0, R_GEAR_Z, custom_shape="rotor_crank_12t")
    m.place_ldu("3707",  BLACK,  0.0, Y_DRIVE,  90.0, R_PIN_Z,  custom_shape="rotor_crank_axle")
    m.place_ldu("6538b", BLACK,  0.0, Y_DRIVE, 171.0, R_GEAR_Z, custom_shape="rotor_crank_join")
    m.place_ldu("4519",  BLACK,  0.0, Y_DRIVE, 202.0, R_PIN_Z,  custom_shape="rotor_crank_axle")
    m.place_ldu("3648b", YELLOW, 0.0, Y_DRIVE, 204.0, R_GEAR_Z, custom_shape="rotor_crank_24t")
    m.place_ldu("43093", BLACK,  0.0, Y_DRIVE + 20.0, 212.0, R_PIN_Z, custom_shape="rotor_crank_pin")
    m.place_ldu("3713",  RED,    0.0, Y_DRIVE + 20.0, 226.0, R_GEAR_Z, custom_shape="rotor_crank_knob")
    m.place_ldu("32523", LBG,   0.0, 80.0, 100.0, R_BEAM_Z_HY,   custom_shape="frame_crank_mount")
    m.place_ldu("2780",  BLACK, 0.0, 70.0, 120.0, R_PIN_Y,       custom_shape="frame_pin")
    m.place_ldu("43093", BLACK, 0.0, 70.0, 100.0, R_PIN_Y,       custom_shape="frame_hanger_pin")
    m.place_ldu("32013", LBG,   0.0, Y_DRIVE, 100.0, R_32013_DN_HZ, custom_shape="frame_crank_bearing")

    # ========================================================================
    # 2. 3x Mini Linear Actuators (92693c01) in Exact 3x P-S-S Chain + Manual Bevel Drives + 3x 2739a Pushrods
    # ========================================================================
    m.next_step("3x Mini Linear Actuator 92693c01 (3x P-S-S), rinvii conici 12T e 3 bielle sferiche 2739a", "Actuators")

    # --- ACTUATOR A: FRONT / PITCH @ (0, Y_ACT_0=120, -120), R_LA_UP_Z ---
    m.place_ldu("92693", LBG, 0.0, Y_ACT_0, -120.0, R_LA_UP_Z, custom_shape="act_A_body")
    m.place_ldu("2780", BLACK, 0.0, 120.0,  -90.0, R_PIN_Z, custom_shape="act_A_pin")
    m.place_ldu("2780", BLACK, 0.0, 140.0,  -90.0, R_PIN_Z, custom_shape="act_A_pin")
    # Front clamp bar @ Z=-160 (Y=120 & Y=140) + continuous 3L 6558 pins skewering trunnion (-140) + clamp (-160) + crank bearing (-180)!
    m.place_ldu("32524", DBG, 0.0, 120.0, -160.0, R_BEAM_X_HZ, custom_shape="act_A_front_clamp")
    m.place_ldu("32524", DBG, 0.0, 140.0, -160.0, R_BEAM_X_HZ, custom_shape="act_A_front_clamp")
    m.place_ldu("6558",  BLUE, 0.0, 120.0, -160.0, R_PIN_Z, custom_shape="act_A_pin")
    m.place_ldu("6558",  BLUE, 0.0, 140.0, -160.0, R_PIN_Z, custom_shape="act_A_pin")
    for s in (-1, 1):
        m.place_ldu("32316", LBG,   s * 60.0, 180.0, -140.0, R_BEAM_Z_HY,   custom_shape="act_A_side_arm")
        m.place_ldu("2780",  BLACK, s * 60.0, 170.0, -120.0, R_PIN_Y,       custom_shape="act_A_pin")
        m.place_ldu("2780",  BLACK, s * 60.0, 170.0, -140.0, R_PIN_Y,       custom_shape="act_A_pin")
        m.place_ldu("43093", BLACK, s * 60.0, 170.0, -180.0, R_PIN_Y,       custom_shape="act_A_pin")
        m.place_ldu("32013", LBG,   s * 60.0, 140.0, -180.0, R_32013_DN_HZ, custom_shape="act_A_hanger")
        m.place_ldu("2780",  BLACK, s * 60.0, 140.0, -170.0, R_PIN_Z,       custom_shape="act_A_pin")
        m.place_ldu("32523", DBG,   s * 40.0, 120.0, -180.0, R_BEAM_Y_HZ,   custom_shape="act_A_tie")
        m.place_ldu("2780",  BLACK, s * 40.0, 120.0, -170.0, R_PIN_Z,       custom_shape="act_A_pin")
        m.place_ldu("2780",  BLACK, s * 40.0, 140.0, -170.0, R_PIN_Z,       custom_shape="act_A_pin")
    # Axial Drive A -> Front Blue 24T Handwheel (Y_DRIVE=40, vertical 32524 bearing directly from front clamp Z=-160!):
    m.place_ldu("6538b", BLACK,  0.0, 130.0, -120.0, R_GEAR_Y, custom_shape="act_A_drive_join")
    m.place_ldu("32073", BLACK,  0.0,  80.0, -120.0, R_PIN_Y,  custom_shape="act_A_drive_axle")  # 5L: Y=[30..130]
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE, -120.0, R_GEAR_Y, custom_shape="act_A_drive_12t")
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE, -140.0, R_GEAR_Z, custom_shape="act_A_crank_12t")
    m.place_ldu("32073", BLACK,  0.0, Y_DRIVE, -180.0, R_PIN_Z,  custom_shape="act_A_crank_axle")  # 5L: Z=[-230..-130]
    m.place_ldu("3648b", BLUE,   0.0, Y_DRIVE, -206.0, R_GEAR_Z, custom_shape="act_A_crank_24t")
    m.place_ldu("43093", BLACK,  0.0, Y_DRIVE + 20.0, -214.0, R_PIN_Z, custom_shape="act_A_crank_pin")
    m.place_ldu("3713",  RED,    0.0, Y_DRIVE + 20.0, -228.0, R_GEAR_Z, custom_shape="act_A_crank_knob")
    # Vertical bearing post (32524 7L LBG, holes Z, Y=40..160 -> center Y=100) at (0, 100, -180), pinned by 6558 @ Y=120 & Y=140!
    m.place_ldu("32524", LBG,   0.0, 100.0, -180.0, R_BEAM_Y_HZ, custom_shape="act_A_crank_bearing")
    # Piston Towball A (ball at (0, 240, -140)!) & 2739a Pushrod A (Y=240 -> Y=340!):
    m.place_ldu("6628",   LBG,   0.0, Y_PISTON, -130.0, R_TOWBALL_MZ, custom_shape="act_A_piston_ball")
    m.place_ldu("32005a", BLACK, 0.0, Y_PISTON, -140.0, R_LINK_UP_Z,  custom_shape="act_A_pushrod")

    # --- ACTUATORS B (-100, 120, +60) & C (+100, 120, +60), R_LA_UP_Z ---
    for s, tag, crank_col in ((-1, "B", GREEN), (1, "C", ORANGE)):
        x_a = s * 100.0
        m.place_ldu("92693", LBG, x_a, Y_ACT_0, 60.0, R_LA_UP_Z, custom_shape=f"act_{tag}_body")
        for y_tp in (120.0, 140.0):
            m.place_ldu("2780", BLACK, x_a, y_tp, 30.0, R_PIN_Z, custom_shape=f"act_{tag}_pin")
            m.place_ldu("2780", BLACK, x_a, y_tp, 90.0, R_PIN_Z, custom_shape=f"act_{tag}_pin")
        m.place_ldu("6538b", BLACK,  x_a,           130.0, 60.0, R_GEAR_Y, custom_shape=f"act_{tag}_drive_join")
        m.place_ldu("32073", BLACK,  x_a,            80.0, 60.0, R_PIN_Y,  custom_shape=f"act_{tag}_drive_axle")
        m.place_ldu("32270", YELLOW, x_a,         Y_DRIVE, 60.0, R_GEAR_Y, custom_shape=f"act_{tag}_drive_12t")
        m.place_ldu("32270", YELLOW, s * 120.0,   Y_DRIVE, 60.0, R_GEAR_X, custom_shape=f"act_{tag}_crank_12t")
        m.place_ldu("3705",  BLACK,  s * 148.0,   Y_DRIVE, 60.0, R_PIN_X,  custom_shape=f"act_{tag}_crank_axle")
        m.place_ldu("3648b", crank_col, s * 168.0, Y_DRIVE, 60.0, R_GEAR_X, custom_shape=f"act_{tag}_crank_24t")
        m.place_ldu("43093", BLACK,  s * 176.0,   Y_DRIVE + 20.0, 60.0, R_PIN_X, custom_shape=f"act_{tag}_crank_pin")
        m.place_ldu("3713",  RED,    s * 190.0,   Y_DRIVE + 20.0, 60.0, R_GEAR_X, custom_shape=f"act_{tag}_crank_knob")
        m.place_ldu("43093", BLACK, s * 140.0, 70.0, 60.0, R_PIN_Y,       custom_shape=f"act_{tag}_pin")
        m.place_ldu("32013", LBG,   s * 140.0, Y_DRIVE, 60.0, R_32013_DN_HX, custom_shape=f"act_{tag}_crank_bearing")
        # Piston Towball B/C (ball at (s*100, 240, +80)!) & 2739a Pushrod (Y=240 -> Y=340!):
        m.place_ldu("6628",   LBG,   x_a, Y_PISTON, 70.0, R_TOWBALL_PZ, custom_shape=f"act_{tag}_piston_ball")
        m.place_ldu("32005a", BLACK, x_a, Y_PISTON, 80.0, R_LINK_UP_Z,  custom_shape=f"act_{tag}_pushrod")

    # ========================================================================
    # 3. REAL 2-Axis Gimbal U (64179 Green) + Cylindrical Slider C (32034 Red) + REAL R-R-S Anti-Rotation Scissor!
    # ========================================================================
    m.next_step("Cardano reale a 2 assi (slitta 32034 Red + anello 64179 Green) e Forbice Anti-Rotazione R-R-S", "Gimbal & Anti-Rotation")

    # Cylindrical Slider C (Red 32034) on Mast at (0, Y_GIMBAL=280, 0):
    m.place_ldu("32034", RED, 0.0, Y_GIMBAL, 0.0, R_32034_SLIDER, custom_shape="gimbal_slider")
    # 2-Axis Gimbal Ring U (Green 64179) at (0, Y_GIMBAL=280, 0):
    m.place_ldu("64179", GREEN, 0.0, Y_GIMBAL, 0.0, R_ID, custom_shape="gimbal_ring")
    for s in (-1, 1):
        # Roll Axis (Z): 3705 4L Black (Z=±[10..90]) keyed in 32034 & pivoting in 64179 Z-holes (0, 280, ±60)
        m.place_ldu("3705", BLACK, 0.0, Y_GIMBAL, s * 50.0, R_PIN_Z,  custom_shape="gimbal_roll_axle")
        m.place_ldu("3713", LBG,   0.0, Y_GIMBAL, s * 40.0, R_GEAR_Z, custom_shape="gimbal_roll_bush")
        m.place_ldu("3713", LBG,   0.0, Y_GIMBAL, s * 80.0, R_GEAR_Z, custom_shape="gimbal_roll_bush")
        # Pitch Axis (X): 4519 3L Black (X=±[25..85]) pivoting in 64179 X-holes (±40, 280, 0) & Blue Pitch bearings (±60, 280, 0)
        m.place_ldu("4519",   BLACK, s * 55.0, Y_GIMBAL, 0.0, R_PIN_X,  custom_shape="gimbal_pitch_axle")
        m.place_ldu("32123b", LBG,   s * 25.0, Y_GIMBAL, 0.0, R_GEAR_X, custom_shape="gimbal_pitch_bush")
        m.place_ldu("3713",   LBG,   s * 80.0, Y_GIMBAL, 0.0, R_GEAR_X, custom_shape="gimbal_pitch_bush")

    # Rear PRGB Anti-Rotation Tower supporting Base Hinge R (axis X) at (0, Y_ANTI_0=180, Z=+160):
    R_48989_Z_PINY = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))  # Length Z (±20), 4 pins Y, 2 end holes X!
    for z_t in (120.0, 140.0):
        m.place_ldu("32524", DBG, 0.0, 140.0, z_t, R_BEAM_X_HY, custom_shape="anti_tower_bar")
        for s in (-1, 1):
            m.place_ldu("2780", BLACK, s * 60.0, 150.0, z_t, R_PIN_Y, custom_shape="anti_tower_pin")
    for s in (-1, 1):
        m.place_ldu("32523", DBG,   s * 20.0, 160.0, 140.0, R_BEAM_Z_HY,    custom_shape="anti_tower_leg")
        m.place_ldu("2780",  BLACK, s * 20.0, 150.0, 120.0, R_PIN_Y,        custom_shape="anti_tower_pin")
        m.place_ldu("2780",  BLACK, s * 20.0, 150.0, 140.0, R_PIN_Y,        custom_shape="anti_tower_pin")
        m.place_ldu("48989", LBG,   s * 20.0, 180.0, 140.0, R_48989_Z_PINY, custom_shape="anti_tower_mount")
    m.place_ldu("4519",   BLACK, 0.0, Y_ANTI_0, 120.0, R_PIN_X,  custom_shape="anti_tower_tie_axle")
    m.place_ldu("4519",   BLACK, 0.0, Y_ANTI_0, 160.0, R_PIN_X,  custom_shape="anti_base_axle")
    for s in (-1, 1):
        m.place_ldu("32123b", LBG, s * 35.0, Y_ANTI_0, 160.0, R_GEAR_X, custom_shape="anti_base_bush")

    # Anti-Rotation Scissor R-R-S Kinematics (X=0 plane; Base=(160, 180), Ball=(140, 280), L1=120 [32524], L2=80 [2x 6632 + 32174]):
    p_anti_base = (160.0, Y_ANTI_0)  # (Z, Y_up)
    p_anti_ball = (140.0, Y_GIMBAL)  # (Z, Y_up) — EXACTLY on Roll axis Y=280.0!
    p_anti_knee = solve_2bar_knee(p_anti_base, p_anti_ball, 120.0, 80.0, side=-1.0)
    az_mid = 0.5 * (p_anti_knee[0] + p_anti_ball[0])
    ay_mid = 0.5 * (p_anti_knee[1] + p_anti_ball[1])
    cx, cy, cz, r_lo = beam_in_plane((0.0, p_anti_base[1], p_anti_base[0]), (0.0, p_anti_knee[1], p_anti_knee[0]), (1.0, 0.0, 0.0))
    m.place_ldu("32524", GREEN, cx, cy, cz, r_lo, custom_shape="anti_arm_lo")
    m.place_ldu("32062", BLACK, 0.0, p_anti_knee[1], p_anti_knee[0], R_PIN_X, custom_shape="anti_knee_axle")
    for s in (-1, 1):
        ox, oy, oz, r_fork = thin_beam_6632_from_to(
            (s * 15.0, p_anti_knee[1], p_anti_knee[0]),
            (s * 15.0, ay_mid, az_mid),
            (1.0, 0.0, 0.0),
        )
        m.place_ldu("6632", GREEN, ox, oy, oz, r_fork, custom_shape="anti_arm_hi_fork")
    m.place_ldu("32062", BLACK, 0.0, ay_mid, az_mid, R_PIN_X, custom_shape="anti_mid_axle")
    sx, sy, sz, r_sock = socket_32174_from_ball(
        (0.0, p_anti_ball[1], p_anti_ball[0]),
        (0.0, ay_mid, az_mid),
        (1.0, 0.0, 0.0),
    )
    m.place_ldu("32174", GREEN, sx, sy, sz, r_sock, custom_shape="anti_arm_hi_socket")

    # ========================================================================
    # 4. Fixed Non-Rotating Swashplate: 18939 (60T Base) + Nested 64179 + Blue Pitch Yoke + 3x 48989 Rigid Ball Mounts
    # ========================================================================
    m.next_step("Ralla fissa 60T (18939) in collare 64179 + culla Pitch Blue + 3 attacchi rigidi 48989", "Fixed Swashplate")

    m.place_ldu("18939", LBG, 0.0, Y_SW_BALL, 0.0, R_ID, custom_shape="sw_fix_18939")
    m.place_ldu("64179", LBG, 0.0, Y_SW_FLG,  0.0, R_FRAME_H_X, custom_shape="sw_fix_frame")
    # Center pin (Z=0) locks 18939 to 64179; front/rear pins (Z=±20) use continuous 3L 6558 pins skewering 18939(±40)+64179(±60)+Pitch struts(±80)!
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 50.0, Y_SW_FLG, 0.0, R_PIN_X, custom_shape="sw_fix_pin")
        m.place_ldu("32523", BLUE, s * 60.0, Y_GIMBAL, 0.0, R_BEAM_Z_HX, custom_shape="sw_fix_pitch_bearing")
        for z_m in (-20.0, 20.0):
            m.place_ldu("32523", BLUE,  s * 80.0, Y_SW_LO,  z_m, R_BEAM_Y_HX, custom_shape="sw_fix_pitch_strut")
            m.place_ldu("6558",  BLUE,  s * 60.0, Y_SW_FLG, z_m, R_PIN_X,     custom_shape="sw_fix_pin")
            m.place_ldu("2780",  BLACK, s * 70.0, Y_GIMBAL, z_m, R_PIN_X,     custom_shape="sw_fix_pin")

    # Blue Side Rails at X=±60, Y_SW_LO=300 (41239 13L, holes Y, Z=-120..+120, pinned UP into 64179 @ Z=±40):
    for s in (-1, 1):
        m.place_ldu("41239", BLUE, s * 60.0, Y_SW_LO, 0.0, R_BEAM_Z_HY, custom_shape="sw_fix_side_rail")
        for z_p in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_SW_LO + 10.0, z_p, R_PIN_Y, custom_shape="sw_fix_pin")

    # 3 Blue Horizontal Crossbeams at Y_SW_FLG=320 (holes Y, pinned DOWN into Blue Side Rails @ X=±60):
    # Rear Crossbeam uses 32278 (15L Blue, X=-140..+140) so 48989 B/C mounts sit at X=±120 (+14.3 LDU clear of 60T gear R=76.7)!
    m.place_ldu("32524", BLUE, 0.0, Y_SW_FLG, -120.0, R_BEAM_X_HY, custom_shape="sw_fix_bar_front")
    m.place_ldu("32278", BLUE, 0.0, Y_SW_FLG,   60.0, R_BEAM_X_HY, custom_shape="sw_fix_bar_rear")
    m.place_ldu("32524", BLUE, 0.0, Y_SW_FLG,  120.0, R_BEAM_X_HY, custom_shape="sw_fix_bar_anti")
    for s in (-1, 1):
        for z_b in (-120.0, 60.0, 120.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_SW_LO + 10.0, z_b, R_PIN_Y, custom_shape="sw_fix_pin")

    # 3x Rigid Double-Pin 48989 Ball Mounts at Y_SW_BALL=340.0 (ZERO rotation! +14 LDU clear outside 60T gear!):
    # - Actuator A: 48989 at (+20, 340, -120) -> Z-hole at (0, 340, -120) -> 6628 ball at EXACT (0, 340, -140)!
    m.place_ldu("48989", LBG,  20.0, Y_SW_BALL, -120.0, R_48989_X_PINY, custom_shape="sw_fix_mount_A")
    m.place_ldu("6628",  LBG,   0.0, Y_SW_BALL, -130.0, R_TOWBALL_MZ,   custom_shape="sw_fix_ball_A")
    # - Actuators B & C: 48989 at (±120, 340, +60) (pins at ±100 & ±140!) -> Z-holes at (±100, 340, +60) -> 6628 balls at EXACT (±100, 340, +80)!
    for s, tag in ((-1, "B"), (1, "C")):
        m.place_ldu("48989", LBG, s * 120.0, Y_SW_BALL, 60.0, R_48989_X_PINY, custom_shape=f"sw_fix_mount_{tag}")
        m.place_ldu("6628",  LBG, s * 100.0, Y_SW_BALL, 70.0, R_TOWBALL_PZ,   custom_shape=f"sw_fix_ball_{tag}")

    # Anti-Rotation Ball Mount on Blue Swashplate at EXACT (0, Y_GIMBAL=280.0, Z=+140.0) (EXACT Roll-axis plane!):
    m.place_ldu("32316", BLUE,  0.0, Y_SW_LO,  120.0, R_BEAM_X_HY,     custom_shape="sw_fix_anti_drop")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 40.0, Y_SW_LO + 10.0, 120.0, R_PIN_Y, custom_shape="sw_fix_pin")
    m.place_ldu("48989", LBG,  20.0, Y_GIMBAL, 120.0, R_48989_X_PINY,  custom_shape="sw_fix_anti_mount")
    m.place_ldu("43093", BLACK, 0.0, Y_GIMBAL, 130.0, R_PIN_Z,         custom_shape="sw_fix_anti_pin")
    m.place_ldu("32474", RED,   0.0, Y_GIMBAL, 140.0, R_32474_OPEN_MZ, custom_shape="sw_fix_anti_ball")

    # ========================================================================
    # 5. Rotating Swashplate: 18938 (60T Top) + Nested Yellow 64179 + 3x Red Pitch Balls + REAL R-R-S Orange Scissor!
    # ========================================================================
    m.next_step("Ralla rotante 60T (18938) in collare Yellow 64179 + 3 sfere passo Red + Forbice Rotante R-R-S Orange", "Rotating Swashplate")

    m.place_ldu("18938", BLACK,  0.0, Y_SW_BALL, 0.0, R_ID, custom_shape="sw_rot_18938")
    m.place_ldu("64179", YELLOW, 0.0, Y_SW_ROT,  0.0, R_FRAME_H_X, custom_shape="sw_rot_collar")
    for s in (-1, 1):
        for z_p in (-20.0, 0.0, 20.0):
            if s == -1 and z_p == -20.0:
                continue  # Replaced by continuous 4L 3705 axle carrying Rotating Scissor Ball at (-100, 360, -20)!
            m.place_ldu("2780", BLACK, s * 50.0, Y_SW_ROT, z_p, R_PIN_X, custom_shape="sw_rot_pin")

    # 3x Red Pitch-Link Towballs (6628, ~120 deg apart, ready for N1's 3x Red 32293 blade pitch links!):
    m.place_ldu("6628", RED,   0.0, Y_SW_ROT, -50.0, R_TOWBALL_MZ, custom_shape="sw_rot_pitch_ball_1")
    m.place_ldu("6628", RED,  70.0, Y_SW_ROT,  40.0, R_TOWBALL_PX, custom_shape="sw_rot_pitch_ball_2")
    m.place_ldu("6628", RED, -70.0, Y_SW_ROT,  40.0, R_TOWBALL_MX, custom_shape="sw_rot_pitch_ball_3")

    # Rotating Scissor Ball Joint (32474 Red) at EXACT (-100, Y_SW_ROT=360, -20) (+10.5 LDU clear of 60T gear & Yellow 64179!):
    m.place_ldu("3705",   BLACK, -65.0, Y_SW_ROT, -20.0, R_PIN_X,         custom_shape="sw_rot_scissor_axle")
    m.place_ldu("32123b", LBG,   -25.0, Y_SW_ROT, -20.0, R_GEAR_X,        custom_shape="sw_rot_scissor_bush")
    m.place_ldu("32474",  RED,  -100.0, Y_SW_ROT, -20.0, R_32474_OPEN_PX, custom_shape="sw_rot_scissor_ball")

    # REAL R-R-S Rotating Drive Scissor (Orange, Z=-20 plane; Top=(-20, 460), Ball=(-100, 360), L1=120 [32524], L2=80 [2x 6632 + 32174]):
    m.place_ldu("6536",   BLACK, 0.0, Y_SCISSOR,        0.0, R_6536_MAST_MX, custom_shape="scissor_mast_hub")
    m.place_ldu("32123b", LBG,   0.0, Y_SCISSOR - 15.0, 0.0, R_GEAR_Y,       custom_shape="scissor_mast_bush")
    m.place_ldu("32123b", LBG,   0.0, Y_SCISSOR + 15.0, 0.0, R_GEAR_Y,       custom_shape="scissor_mast_bush")
    p_sc_top  = (-20.0,  Y_SCISSOR)  # (X, Y_up)
    p_sc_ball = (-100.0, Y_SW_ROT)   # (X, Y_up)
    p_sc_knee = solve_2bar_knee(p_sc_top, p_sc_ball, 120.0, 80.0, side=-1.0)
    sx_mid = 0.5 * (p_sc_knee[0] + p_sc_ball[0])
    sy_mid = 0.5 * (p_sc_knee[1] + p_sc_ball[1])
    Z_SC = -20.0
    m.place_ldu("3673", LBG, p_sc_top[0], p_sc_top[1], -10.0, R_PIN_Z, custom_shape="scissor_pin_top")
    cx, cy, cz, r_sc_hi = beam_in_plane((p_sc_top[0], p_sc_top[1], Z_SC), (p_sc_knee[0], p_sc_knee[1], Z_SC), (0.0, 0.0, 1.0))
    m.place_ldu("32524", ORANGE, cx, cy, cz, r_sc_hi, custom_shape="scissor_arm_hi")
    m.place_ldu("32062", BLACK, p_sc_knee[0], p_sc_knee[1], Z_SC, R_PIN_Z, custom_shape="scissor_knee_axle")
    for s in (-1, 1):
        ox, oy, oz, r_fork = thin_beam_6632_from_to(
            (p_sc_knee[0], p_sc_knee[1], Z_SC + s * 15.0),
            (sx_mid, sy_mid, Z_SC + s * 15.0),
            (0.0, 0.0, 1.0),
        )
        m.place_ldu("6632", ORANGE, ox, oy, oz, r_fork, custom_shape="scissor_arm_lo_fork")
    m.place_ldu("32062", BLACK, sx_mid, sy_mid, Z_SC, R_PIN_Z, custom_shape="scissor_mid_axle")
    sx, sy, sz, r_sock = socket_32174_from_ball(
        (p_sc_ball[0], p_sc_ball[1], Z_SC),
        (sx_mid, sy_mid, Z_SC),
        (0.0, 0.0, 1.0),
    )
    m.place_ldu("32174", ORANGE, sx, sy, sz, r_sock, custom_shape="scissor_arm_lo_socket")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Nacelle Submodel N2 v2: 60T Gimbal Swashplate + R-R-S Scissors + 3x P-S-S Linear Actuators.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "n2_swashplate_actuators"))
    args = parser.parse_args()

    model = build_n2_swashplate_actuators()
    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")
    for fl in floating[:10]:
        print("  FLOATING:", fl)

    meta = {
        "id": "n2",
        "title": "Nacella N2 v2: Ralla 60T + Cardano Reale 2 Assi + Forbici R-R-S + 3 Attuatori P-S-S",
        "subtitle": "Cinematica Multibody Esatta (COMSOL/RecurDyn): Ralla 60T (18939/18938) + Cardano 64179/32034 + Forbice Anti-Rotazione R-R-S + 3x 92693 P-S-S + Forbice Rotante R-R-S",
        "scale": "Sezione Nacella ~1:9",
        "exclusions": [
            "100% catena cinematica esatta senza iperstaticita (Grubler-Kutzbach: 3 GdL comando + 1 spin mast)",
            "Cinematica Inversa 3D reale nel simulatore: pistoni 92696 mobili, cardano 2 assi, 3 bielle 2739a 3D e 2 forbici R-R-S",
        ],
        "gimbalY": 280.0,
        "swBallY": 340.0,
        "swRotY": 360.0,
        "swStroke": 60.0,
        "actA": [0.0, -140.0],
        "actB": [-100.0, 80.0],
        "actC": [100.0, 80.0],
        "actBaseA": [0.0, -120.0],
        "actBaseB": [-100.0, 60.0],
        "actBaseC": [100.0, 60.0],
        "driveY": 40.0,
        "pistonY": 240.0,
        "plateBallY": 340.0,
        "antiBase": [0.0, 180.0, 160.0],
        "antiBall": [0.0, 280.0, 140.0],
        "antiL1": 120.0,
        "antiL2": 80.0,
        "scissorTop": [-20.0, 460.0, -20.0],
        "scissorBall": [-100.0, 360.0, -20.0],
        "scissorL1": 120.0,
        "scissorL2": 80.0,
    }
    finalize_study(
        study_id="v22_n2",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_n2_swashplate_actuators",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups=set(),
        meta=meta,
    )
    if floating:
        raise SystemExit(f"ERROR: {len(floating)} floating/disconnected parts detected!")


if __name__ == "__main__":
    main()
