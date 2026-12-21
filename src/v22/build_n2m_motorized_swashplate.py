"""
V-22 Osprey Nacelle — Sottomodello N2-M (v22_n2m, Opzione A):
Variante Motorizzata Fly-by-Wire del Piatto Oscillante Tri-Pala N2 v2:
  - 3x Motori Ufficiali LEGO Control+ Large (22169 / 88013, con encoder assoluto!)
    montati VERTICALI IN COLONNA PRGB coassiali direttamente sotto i 3 Mini Linear Actuator 92693c01
    (ZERO rinvii conici sugli attuatori, accoppiamento diretto 1:1 motore -> 92693c01!).
  - Gabbia Strutturale PRGB a Doppia Flangia (Testa Y=200/220 + Coda Y=40/60):
    ogni motore 22169 e ancorato con 12 pin reali (8 laterali su 4 colonne 40490 + 2 testa + 2 fondo),
    con fori centrali aperti sul fondo per l'uscita pulita dei 3 cavi Powered Up sotto la base rialzata.
  - Ingombro in pianta (12.0 x 12.8 cm sul fusto PRGB) PIU STRETTO della versione manuale (19.0 cm),
    pensato per entrare direttamente dentro la gondola cilindrica del V-22 Osprey!
  - Testa cinematica superiore 100% identica e validata rispetto a N2 v2:
    Ralla 60T (18939/18938) + Cardano reale 2 assi (64179 Green + 32034 Red) +
    Forbice Anti-Rotazione R-R-S (Green) + Forbice Rotante R-R-S (Orange) + 3x bielle 2739a.

Verifica obbligatoria:
  - 0 collisioni voxel, 0 compenetrazioni 3D OBB SAT, 0 errori catalogo Rebrickable
  - 100% catena cinematica fisicamente connessa (0 pezzi fluttuanti)
  - Rendering LeoCAD real-mesh + simulatore WebGL1 con cinematica inversa 3D esatta.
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
    ("sub_n2m_gabbia_prgb_e_mast.ldr",       "Gabbia PRGB a doppia flangia (testa + coda), 3 cuscinetti mast e manovella rotore Yellow"),
    ("sub_n2m_motori_22169_e_attuatori.ldr", "3x Motori Control+ Large 22169 (Opzione A) coassiali -> 3x 92693c01 + 3 bielle 2739a"),
    ("sub_n2m_cardano_e_anti_rotazione.ldr", "Cardano reale a 2 assi (slitta 32034 Red + anello 64179 Green) e Forbice Anti-Rotazione R-R-S"),
    ("sub_n2m_piatto_fisso_60t.ldr",         "Ralla fissa 60T (18939) in collare 64179 + culla Pitch Blue + 3 attacchi rigidi 48989"),
    ("sub_n2m_piatto_rotante_e_forbice.ldr", "Ralla rotante 60T (18938) in collare Yellow 64179 + 3 sfere passo Red + Forbice Rotante R-R-S Orange"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Motors & Actuators":
        return "sub_n2m_motori_22169_e_attuatori.ldr"
    if sec == "Gimbal & Anti-Rotation":
        return "sub_n2m_cardano_e_anti_rotazione.ldr"
    if sec == "Fixed Swashplate":
        return "sub_n2m_piatto_fisso_60t.ldr"
    if sec == "Rotating Swashplate":
        return "sub_n2m_piatto_rotante_e_forbice.ldr"
    return "sub_n2m_gabbia_prgb_e_mast.ldr"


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
    dx = p2[0] - p1[0]
    dy_up = p2[1] - p1[1]
    dz = p2[2] - p1[2]
    ez = _vec_norm((dx, -dy_up, dz))
    ey = _vec_norm(hole_axis_ldraw)
    ex = _vec_norm(_cross(ey, ez))
    return 0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1]), 0.5 * (p1[2] + p2[2]), orient_axes(ex, ey, ez)


def thin_beam_6632_from_to(
    p_start: Tuple[float, float, float],
    p_end: Tuple[float, float, float],
    hole_axis_ldraw: Tuple[float, float, float],
) -> Tuple[float, float, float, Tuple[float, ...]]:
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
    du = p_b[0] - p_a[0]
    dv = p_b[1] - p_a[1]
    d = math.hypot(du, dv)
    a = (l1 * l1 - l2 * l2 + d * d) / (2.0 * d)
    h = math.sqrt(max(0.0, l1 * l1 - a * a))
    ux, uv = du / d, dv / d
    return (p_a[0] + a * ux - side * h * uv, p_a[1] + a * uv + side * h * ux)


def audit_physical_connectivity(model: LDrawModel, tol_ldu: float = 2.5) -> Tuple[int, List[str]]:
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


def build_n2m_motorized_swashplate() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Nacelle N2-M (Opzione A) - 3x Control+ L-Motor 22169 in Colonna PRGB + Swashplate 60T",
        author="Antigravity LEGO CAD",
    )

    # Exact 20-LDU real-LEGO datums (DY = +160 LDU over N2 v2 for the 8-stud PRGB motor column!):
    DY         = 160.0
    Y_SKID     = 20.0          # Bench runner skids (Y_up=[10,30]; leaves 20 LDU under tail deck for cables!)
    Y_DRIVE    = 40.0          # Lower motor tail deck + central Mast bevel 12T/12T + Yellow rotor crank
    Y_LO_FLG   = 60.0          # Lower PRGB Flange (motor tail side pins Z_local=+140 & lower 64179!)
    Y_MOT      = 200.0         # 3x Control+ Large Motor 22169 origin (head side pins Y=200, top face Y=210, bottom face Y=50!)
    Y_DECK_LO  = 60.0  + DY    # 220.0: Upper PRGB Motor-Head Deck (bolted directly to 22169 top faces @ Y=210!)
    Y_ACT_0    = 120.0 + DY    # 280.0: 3x Mini Linear Actuator 92693 origin (trunnions at Y=280 & Y=300!)
    Y_DECK_HI  = 120.0 + DY    # 280.0: Upper PRGB structural deck (upper 64179 + actuator clamps)
    Y_ANTI_0   = 180.0 + DY    # 340.0: Rear PRGB tower hinge R for Anti-Rotation Scissor R-R-S @ (0, 340, +160)
    Y_PISTON   = 240.0 + DY    # 400.0: Contracted 92693 piston eye (extends +60 LDU -> Y=460.0!)
    Y_GIMBAL   = 280.0 + DY    # 440.0: Center of 2-Axis Real Gimbal U (64179 Green) + Slider C (32034 Red) + Anti-Rot Ball!
    Y_SW_LO    = 300.0 + DY    # 460.0: Blue Fixed Swashplate side rails
    Y_SW_FLG   = 320.0 + DY    # 480.0: 18939 Bottom 60T flange holes & nested 64179 + 3x Blue crossbeams
    Y_SW_BALL  = 340.0 + DY    # 500.0: Origin of Large 60T Turntable (18939/18938) + 3x Actuator Balls (400+100=500!)
    Y_SW_ROT   = 360.0 + DY    # 520.0: 18938 Top 60T flange holes & nested Yellow 64179 + 3x Red Pitch Balls
    Y_SCISSOR  = 460.0 + DY    # 620.0: Orange Rotating Scissor R-R-S mast hub 6536

    # Exact det=+1 LDraw orientation matrices:
    R_ID            = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))   # 64179: X[-50,+50], Z[-70,+70]
    R_FRAME_H_X     = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))  # 64179: X[-70,+70], Z[-50,+50]
    R_BEAM_X_HY     = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # Beam along X, holes along Y
    R_BEAM_X_HZ     = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0))  # Beam along X, holes along Z
    R_BEAM_Z_HX     = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # Beam along Z, holes along X
    R_BEAM_Y_HX     = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # Vertical beam (Y), holes along X
    R_BEAM_Y_HZ     = orient_axes((-1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)) # Vertical beam (Y), holes along Z
    R_LA_UP_Z       = orient_axes((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)) # 92693 UP (+Y_up), trunnions & piston eye along Z
    R_MOT_UP_X3     = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))  # 22169 UP: output +Y_up (Z=-10 -> Y+10), 3-stud X, 4-stud Z!
    R_TOWBALL_PX    = orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0))
    R_TOWBALL_MX    = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    R_TOWBALL_PZ    = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
    R_TOWBALL_MZ    = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))
    R_LINK_UP_Z     = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    R_32013_DN_HZ   = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    R_32013_DN_HX   = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    R_32034_SLIDER  = orient_axes((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    R_48989_X_PINY  = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    R_48989_Z_PINY  = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    R_32474_OPEN_MZ = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    R_32474_OPEN_PX = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    R_6536_MAST_MX  = orient_axes((0.0, -1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, -1.0))

    # ========================================================================
    # 1. Double-Flange Motorized PRGB Structural Cage + 3-Bearing Rotor Mast + Rear Yellow Crank
    # ========================================================================
    m.next_step("Gabbia PRGB a doppia flangia (testa + coda), 3 cuscinetti mast e manovella rotore Yellow", "PRGB Cage & Mast")

    # --- 1A. LOWER PRGB BASE & TAIL FLANGE (Y_SKID=20, Y_DRIVE=40, Y_LO_FLG=60) ---
    # Central Mast Bearing Frame #1 at Y_LO_FLG=60 (R_ID -> X[-50,+50], Z[-70,+70]: 100% clear of all 3 motors!)
    m.place_ldu("64179", LBG, 0.0, Y_LO_FLG, 0.0, R_ID, custom_shape="prgb_lower_64179")
    m.place_ldu("32316", LBG, 0.0, Y_LO_FLG + 20.0, 0.0, R_BEAM_X_HY, custom_shape="prgb_mast_bearing_lo")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 40.0, Y_LO_FLG + 10.0, 0.0, R_PIN_Y, custom_shape="prgb_pin")

    # Bench Skids at Y_SKID=20 (X=±140 outer 15L & X=±60 inner 13L -> leaves 20 LDU cable exit channel under all 3 motors!)
    for s in (-1, 1):
        m.place_ldu("32278", DBG, s * 140.0, Y_SKID, 0.0, R_BEAM_Z_HY, custom_shape="prgb_skid_outer")
        m.place_ldu("41239", LBG, s * 60.0,  Y_SKID, 0.0, R_BEAM_Z_HY, custom_shape="prgb_skid_inner")

    # Tail-Flange Crossbeams at Y_DRIVE=40 (holes Y; sit directly under motor bottoms Y=50 with center hole open for cables!)
    # - Front Motor A Tail Bar at Z=-120 (15L DBG): pins UP into Motor A bottom (±20, 50, -120) & DOWN into skids (±60, ±140)!
    m.place_ldu("32278", DBG, 0.0, Y_DRIVE, -120.0, R_BEAM_X_HY, custom_shape="prgb_tail_bar_A")
    # - Central Frame Tie Bar at Z=-60 (15L DBG): locks lower 64179 front flange (±40, 50, -60) & skids (±60, ±140)!
    m.place_ldu("32278", DBG, 0.0, Y_DRIVE,  -60.0, R_BEAM_X_HY, custom_shape="prgb_tail_bar_mid")
    # - Rear Base Split Tie Bars at Z=+120 (2x 5L 32316 at X=±100): leaves central X[-51,+51] wide open for rear Mast crank!
    # - Split B & C Tail Bars at Z=+60 (2x 5L 32316 at X=±100): pins UP into Motor B/C bottoms (±80, ±120) & clears central X=0 crank!
    for s in (-1, 1):
        m.place_ldu("32316", DBG, s * 100.0, Y_DRIVE,  60.0, R_BEAM_X_HY, custom_shape="prgb_tail_bar_BC")
        m.place_ldu("32316", DBG, s * 100.0, Y_DRIVE, 120.0, R_BEAM_X_HY, custom_shape="prgb_tail_bar_rear")
        # Pin tail bars down to outer skids (X=±140) and inner skids (X=±60):
        for z_p in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, s * 140.0, 30.0, z_p, R_PIN_Y, custom_shape="prgb_pin")
        for z_p in (-120.0, 60.0):  # Z=-60 skewered by prgb_mid_tie_rod, Z=+120 skewered by rear bridge post!
            m.place_ldu("2780", BLACK, s * 60.0, 30.0, z_p, R_PIN_Y, custom_shape="prgb_pin")
        # Pin lower 64179 down into Z=-60 bar at X=±40:
        m.place_ldu("2780", BLACK, s * 40.0, 50.0, -60.0, R_PIN_Y, custom_shape="prgb_pin")

    # --- 1B. UPPER PRGB DECKS (Y_DECK_LO=220, Y_DECK_HI=280) & ACTUATOR CLAMP STRUCTURE ---
    # Central Open-Center 64179 Frames #2 (Y=220) and #3 (Y=280) (R_FRAME_H_X -> X[-70,+70], Z[-50,+50], exact N2 v2 layout!)
    for y_f in (Y_DECK_LO, Y_DECK_HI):
        m.place_ldu("64179", LBG, 0.0, y_f, 0.0, R_FRAME_H_X, custom_shape="frame_center_64179")
        m.place_ldu("32316", LBG, 0.0, y_f + 20.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_mast_bearing")
        for z_p in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, 0.0, y_f + 10.0, z_p, R_PIN_Y, custom_shape="frame_pin")

    # Motor-Head Deck Crossbeams at Y_DECK_LO=220 (holes Y; bolt DIRECTLY onto 22169 motor head faces @ Y=210!):
    # - Z=-140 & Z=-100 (15L DBG): skewer Motor A top face front/rear pinholes (0, 210, -140/-100)
    # - Z=+40: SPLIT into 2x 3L 32523 at X=±120 (X=[±91..±149]) -> clears central 64179 (X=[-70..+70]) & bolts Motors B/C @ (±100, 210, +40)!
    # - Z=+80 & Z=+120 (15L DBG): skewer Motor B & C top face rear pinholes (±100, 210, +80) & close rear deck!
    for z_d, tag in ((-140.0, "head_A_f"), (-100.0, "head_A_r"), (80.0, "head_BC_r"), (120.0, "head_rear")):
        m.place_ldu("32278", DBG, 0.0, Y_DECK_LO, z_d, R_BEAM_X_HY, custom_shape=f"prgb_head_bar_{tag}")
    for s in (-1, 1):
        m.place_ldu("32523", DBG, s * 120.0, Y_DECK_LO, 40.0, R_BEAM_X_HY, custom_shape="prgb_head_bar_head_BC_f")

    # Upper Deck Z-Rails (Y=240 mid & Y=320 hi, identical geometry to N2 v2 shifted by +DY!):
    for s in (-1, 1):
        m.place_ldu("32278", DBG, s * 140.0,  80.0 + DY, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_mid")
        m.place_ldu("32278", DBG, s * 140.0, 160.0 + DY, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_hi")
        m.place_ldu("41239", LBG, s * 60.0,   80.0 + DY, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_inner")
        m.place_ldu("32278", LBG, s * 60.0,  160.0 + DY, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_hi")
        # Pin Motor-Head Deck bars (Y=220) UP into outer rail_mid (X=±140, Y=240) and inner rail_inner (X=±60, Y=240):
        for z_p in (-140.0, -100.0, 40.0, 80.0):
            m.place_ldu("2780", BLACK, s * 140.0, Y_DECK_LO + 10.0, z_p, R_PIN_Y, custom_shape="frame_pin")
        for z_p in (-100.0, 80.0, 120.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_DECK_LO + 10.0, z_p, R_PIN_Y, custom_shape="frame_pin")

        # 4 FULL-HEIGHT PRGB Corner Vertical Tie-Rods locking Base(20) + Tail(40) + Head(220) + Mid(240) + Hi(320) @ (X=±140, Z=±120):
        for z_c in (-120.0, 120.0):
            m.place_ldu("3708",  BLACK, s * 140.0, 130.0, z_c, R_PIN_Y,  custom_shape="prgb_corner_rod_lo")
            m.place_ldu("6538b", BLACK, s * 140.0, 270.0, z_c, R_GEAR_Y, custom_shape="prgb_corner_join")
            m.place_ldu("3705",  BLACK, s * 140.0, 290.0, z_c, R_PIN_Y,  custom_shape="prgb_corner_rod_hi")
            for y_b in (60.0, 80.0, 100.0, 120.0, 140.0, 160.0, 180.0, 200.0, 300.0):
                m.place_ldu("3713", LBG, s * 140.0, y_b, z_c, R_GEAR_Y, custom_shape="prgb_corner_bush")

        # Inner Upper Vertical Tie-Rods (3706 6L Black, Y=[210..330] -> center 270) locking 64179(220), rail_inner(240), 64179(280), rail_hi(320):
        for z_i in (-40.0, 40.0):
            m.place_ldu("3706", BLACK, s * 60.0, 110.0 + DY, z_i, R_PIN_Y,  custom_shape="frame_inner_rod")
            m.place_ldu("3713", LBG,   s * 60.0, 100.0 + DY, z_i, R_GEAR_Y, custom_shape="frame_corner_bush")
            m.place_ldu("3713", LBG,   s * 60.0, 140.0 + DY, z_i, R_GEAR_Y, custom_shape="frame_corner_bush")

        # 2 Inner PRGB Column Tie-Rods locking Skid(20) + Tail Bar(40) + Upper Rail Inner(240) @ (X=±60, Z=-60):
        m.place_ldu("3708", BLACK, s * 60.0, 130.0, -60.0, R_PIN_Y, custom_shape="prgb_mid_tie_rod")
        for y_b in (60.0, 80.0, 100.0, 120.0, 140.0, 160.0, 180.0, 200.0, 220.0):
            m.place_ldu("3713", LBG, s * 60.0, y_b, -60.0, R_GEAR_Y, custom_shape="prgb_mid_tie_bush")

    # Actuator Trunnion Clamp Beams (Z-holes!) at Y=280 & Y=300 (exact N2 v2 geometry + DY!):
    for y_c in (120.0 + DY, 140.0 + DY):
        m.place_ldu("32278", DBG, 0.0, y_c, -80.0, R_BEAM_X_HZ, custom_shape="frame_clamp_front")
        m.place_ldu("32278", DBG, 0.0, y_c, 100.0, R_BEAM_X_HZ, custom_shape="frame_clamp_rear")
    for s in (-1, 1):
        for y_c in (120.0 + DY, 140.0 + DY):
            m.place_ldu("32523", DBG, s * 120.0, y_c, 20.0, R_BEAM_X_HZ, custom_shape="frame_clamp_mid")
        for z_cl, dz in ((-80.0, -20.0), (20.0, -20.0), (100.0, -20.0)):
            m.place_ldu("43093", BLACK, s * 140.0, 150.0 + DY, z_cl + dz, R_PIN_Y,       custom_shape="frame_pin")
            m.place_ldu("32013", LBG,   s * 140.0, 120.0 + DY, z_cl + dz, R_32013_DN_HZ, custom_shape="frame_clamp_hanger")
            m.place_ldu("2780",  BLACK, s * 140.0, 120.0 + DY, z_cl + 0.5 * dz, R_PIN_Z, custom_shape="frame_pin")
            m.place_ldu("32523", DBG,   s * 120.0, 120.0 + DY, z_cl + dz, R_BEAM_Y_HZ,   custom_shape="frame_clamp_tie")
            m.place_ldu("2780",  BLACK, s * 120.0, 120.0 + DY, z_cl + 0.5 * dz, R_PIN_Z, custom_shape="frame_pin")
            m.place_ldu("2780",  BLACK, s * 120.0, 140.0 + DY, z_cl + 0.5 * dz, R_PIN_Z, custom_shape="frame_pin")
            if z_cl in (-80.0, 100.0):
                m.place_ldu("43093", BLACK, s * 60.0, 150.0 + DY, z_cl + dz, R_PIN_Y,       custom_shape="frame_pin")
                m.place_ldu("32013", LBG,   s * 60.0, 120.0 + DY, z_cl + dz, R_32013_DN_HZ, custom_shape="frame_clamp_hanger")
                m.place_ldu("2780",  BLACK, s * 60.0, 120.0 + DY, z_cl + 0.5 * dz, R_PIN_Z, custom_shape="frame_pin")

    # Continuous Spinning Rotor Mast (X=0, Z=0) cleanly staggered between all 3 bearings (Y=80, Y=240, Y=300)!
    m.place_ldu("3707",  BLACK, 0.0, 110.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_lo")   # 8L:  Y=[30..190]
    m.place_ldu("6538b", BLACK, 0.0, 191.0, 0.0, R_GEAR_Y, custom_shape="mast_joiner")    # 2L:  Y=[171..211]
    m.place_ldu("3707",  BLACK, 0.0, 272.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_mid")  # 8L:  Y=[192..352]
    m.place_ldu("6538b", BLACK, 0.0, 353.0, 0.0, R_GEAR_Y, custom_shape="mast_joiner")    # 2L:  Y=[333..373]
    m.place_ldu("32062", BLACK, 0.0, 374.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_sub")  # 2L:  Y=[354..394]
    m.place_ldu("6538b", BLACK, 0.0, 395.0, 0.0, R_GEAR_Y, custom_shape="mast_joiner")    # 2L:  Y=[375..415]
    m.place_ldu("3708",  BLACK, 0.0, 516.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_hi")   # 12L: Y=[396..636] UNBROKEN!
    m.place_ldu("3713",  LBG,   0.0, 100.0, 0.0, R_GEAR_Y, custom_shape="mast_bush_lo")
    m.place_ldu("3713",  LBG,   0.0, 260.0, 0.0, R_GEAR_Y, custom_shape="mast_bush_hi")

    # Rear Manual Rotor Spin Drive (Y_DRIVE=40, X=0 corridor between Motors B & C -> Yellow 24T Handwheel @ Z=+204!):
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE,   0.0, R_GEAR_Y, custom_shape="mast_bevel_12t")
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE,  20.0, R_GEAR_Z, custom_shape="rotor_crank_12t")
    m.place_ldu("3707",  BLACK,  0.0, Y_DRIVE,  90.0, R_PIN_Z,  custom_shape="rotor_crank_axle")
    m.place_ldu("6538b", BLACK,  0.0, Y_DRIVE, 171.0, R_GEAR_Z, custom_shape="rotor_crank_join")
    m.place_ldu("4519",  BLACK,  0.0, Y_DRIVE, 202.0, R_PIN_Z,  custom_shape="rotor_crank_axle")
    m.place_ldu("3648b", YELLOW, 0.0, Y_DRIVE, 204.0, R_GEAR_Z, custom_shape="rotor_crank_24t")
    m.place_ldu("43093", BLACK,  0.0, Y_DRIVE + 20.0, 212.0, R_PIN_Z, custom_shape="rotor_crank_pin")
    m.place_ldu("3713",  RED,    0.0, Y_DRIVE + 20.0, 226.0, R_GEAR_Z, custom_shape="rotor_crank_knob")
    # Elevated Rear Crank Bridge at Y=80, Z=+120 (clears Y=40 crank axle!) supported by 2x vertical 4L posts @ (X=±60, Z=+120):
    m.place_ldu("32524", LBG,   0.0, 80.0, 120.0, R_BEAM_X_HY,   custom_shape="frame_crank_bridge")
    for s in (-1, 1):
        m.place_ldu("3705", BLACK, s * 60.0, 50.0, 120.0, R_PIN_Y,  custom_shape="frame_crank_post")  # Y=[10..90]
        m.place_ldu("3713", LBG,   s * 60.0, 60.0, 120.0, R_GEAR_Y, custom_shape="frame_crank_bush")
    m.place_ldu("43093", BLACK, 0.0, 70.0,    120.0, R_PIN_Y,       custom_shape="frame_hanger_pin")
    m.place_ldu("32013", LBG,   0.0, Y_DRIVE, 120.0, R_32013_DN_HZ, custom_shape="frame_crank_bearing")

    # ========================================================================
    # 2. 3x Control+ Large Motors (22169) in Vertical PRGB Column -> Direct Coaxial 3x 92693c01 + 3x 2739a Pushrods
    # ========================================================================
    m.next_step("3x Motori Control+ Large 22169 (Opzione A) coassiali -> 3x 92693c01 + 3 bielle 2739a", "Motors & Actuators")

    # --- 2A. 3x VERTICAL CONTROL+ LARGE MOTORS 22169 (DBG = color 72, Rebrickable verified!) ---
    # Each motor sits at Y_MOT=200 (output face Y=210, head side pins Y=200, tail side pins Y=60, bottom face Y=50):
    # - Motor A: (0, 200, -120) -> 4 vertical clamping columns 40490 (9L) at X=±40, Z=-140 & -100!
    # - Motor B: (-100, 200, +60) -> 4 vertical clamping columns 40490 (9L) at X=-140 & -60, Z=+40 & +80!
    # - Motor C: (+100, 200, +60) -> 4 vertical clamping columns 40490 (9L) at X=+60 & +140, Z=+40 & +80!
    motor_specs = [
        ("A",    0.0, -120.0, (-40.0,   40.0), (-140.0, -100.0)),
        ("B", -100.0,   60.0, (-140.0, -60.0), (  40.0,   80.0)),
        ("C",  100.0,   60.0, (  60.0, 140.0), (  40.0,   80.0)),
    ]
    for tag, mx, mz, side_xs, side_zs in motor_specs:
        # Official LEGO Control+ Large Motor (22169, DBG = 72) vertical coaxial!
        m.place_ldu("22169", DBG, mx, Y_MOT, mz, R_MOT_UP_X3, custom_shape=f"motor_{tag}_22169")

        # Direct 1:1 Coaxial Drive Axle (32073 5L Black, Y=[190..290] -> 1 stud inside motor 40940 + 1 stud inside 92693 joiner 6538b!)
        m.place_ldu("32073", BLACK, mx, 240.0, mz, R_PIN_Y,  custom_shape=f"motor_{tag}_direct_axle")
        m.place_ldu("6538b", BLACK, mx, 290.0, mz, R_GEAR_Y, custom_shape=f"act_{tag}_drive_join")

        # Top-Face Vertical Pins (2x 2780 at Y=210 -> bolts motor head directly into Y_DECK_LO=220 crossbeams!)
        for zp in side_zs:
            m.place_ldu("2780", BLACK, mx, 210.0, zp, R_PIN_Y, custom_shape=f"motor_{tag}_head_pin")

        # Bottom-Face Vertical Pins (2x 2780 at Y=50 -> bolts motor tail directly into Y_DRIVE=40 tail bars; center hole open for cable!)
        for dx_b in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, mx + dx_b, 50.0, mz, R_PIN_Y, custom_shape=f"motor_{tag}_tail_pin")

        # 4 Vertical Side-Clamping Columns (40490 9L LBG, Y=[40..200] -> center Y=120, holes X) locking BOTH head (Y=200) & tail (Y=60)!
        for sx_c in side_xs:
            sign_in = 1.0 if sx_c < mx else -1.0  # Direction from column toward motor side wall
            for sz_c in side_zs:
                m.place_ldu("40490", LBG, sx_c, 120.0, sz_c, R_BEAM_Y_HX, custom_shape=f"motor_{tag}_clamp_col")
                # Head side pin (Y=200) & Tail side pin (Y=60):
                m.place_ldu("2780", BLACK, sx_c + sign_in * 10.0, 200.0, sz_c, R_PIN_X, custom_shape=f"motor_{tag}_side_pin")
                m.place_ldu("2780", BLACK, sx_c + sign_in * 10.0,  60.0, sz_c, R_PIN_X, custom_shape=f"motor_{tag}_side_pin")

        # Lower Cross-Tie Axles at Y=40 (pass under motor bottom Y=50, locking the 2 opposite side-columns together in shear!)
        # For A (span 80 LDU -> 32073 5L at Y=40, Z=-140 & -100): wait, Z=-120 has tail bar! Z=-140 & -100 are completely FREE at Y=40!
        # For B & C (span 80 LDU -> 32073 5L at Y=40, Z=+40 & +80): Z=+60 has tail bar! Z=+40 & +80 are completely FREE at Y=40!
        for sz_c in side_zs:
            m.place_ldu("32073", BLACK, mx, Y_DRIVE, sz_c, R_PIN_X, custom_shape=f"motor_{tag}_tail_tie_axle")

    # --- 2B. 3x MINI LINEAR ACTUATORS (92693c01) IN EXACT 3x P-S-S CHAIN (IDENTICAL TO N2 v2 + DY!) ---
    # ACTUATOR A: FRONT / PITCH @ (0, Y_ACT_0=280, -120), R_LA_UP_Z
    m.place_ldu("92693", LBG, 0.0, Y_ACT_0, -120.0, R_LA_UP_Z, custom_shape="act_A_body")
    m.place_ldu("2780", BLACK, 0.0, 120.0 + DY, -90.0, R_PIN_Z, custom_shape="act_A_pin")
    m.place_ldu("2780", BLACK, 0.0, 140.0 + DY, -90.0, R_PIN_Z, custom_shape="act_A_pin")
    m.place_ldu("32524", DBG, 0.0, 120.0 + DY, -160.0, R_BEAM_X_HZ, custom_shape="act_A_front_clamp")
    m.place_ldu("32524", DBG, 0.0, 140.0 + DY, -160.0, R_BEAM_X_HZ, custom_shape="act_A_front_clamp")
    m.place_ldu("2780", BLACK, 0.0, 120.0 + DY, -150.0, R_PIN_Z, custom_shape="act_A_pin")
    m.place_ldu("2780", BLACK, 0.0, 140.0 + DY, -150.0, R_PIN_Z, custom_shape="act_A_pin")
    for s in (-1, 1):
        m.place_ldu("32316", LBG,   s * 60.0, 180.0 + DY, -140.0, R_BEAM_Z_HY,   custom_shape="act_A_side_arm")
        m.place_ldu("2780",  BLACK, s * 60.0, 170.0 + DY, -120.0, R_PIN_Y,       custom_shape="act_A_pin")
        m.place_ldu("2780",  BLACK, s * 60.0, 170.0 + DY, -140.0, R_PIN_Y,       custom_shape="act_A_pin")
        m.place_ldu("43093", BLACK, s * 60.0, 170.0 + DY, -180.0, R_PIN_Y,       custom_shape="act_A_pin")
        m.place_ldu("32013", LBG,   s * 60.0, 140.0 + DY, -180.0, R_32013_DN_HZ, custom_shape="act_A_hanger")
        m.place_ldu("2780",  BLACK, s * 60.0, 140.0 + DY, -170.0, R_PIN_Z,       custom_shape="act_A_pin")
        m.place_ldu("32523", DBG,   s * 40.0, 120.0 + DY, -180.0, R_BEAM_Y_HZ,   custom_shape="act_A_tie")
        m.place_ldu("2780",  BLACK, s * 40.0, 120.0 + DY, -170.0, R_PIN_Z,       custom_shape="act_A_pin")
        m.place_ldu("2780",  BLACK, s * 40.0, 140.0 + DY, -170.0, R_PIN_Z,       custom_shape="act_A_pin")
    m.place_ldu("6628",   LBG,   0.0, Y_PISTON, -130.0, R_TOWBALL_MZ, custom_shape="act_A_piston_ball")
    m.place_ldu("32005a", BLACK, 0.0, Y_PISTON, -140.0, R_LINK_UP_Z,  custom_shape="act_A_pushrod")

    # ACTUATORS B (-100, 280, +60) & C (+100, 280, +60), R_LA_UP_Z
    for s, tag in ((-1, "B"), (1, "C")):
        x_a = s * 100.0
        m.place_ldu("92693", LBG, x_a, Y_ACT_0, 60.0, R_LA_UP_Z, custom_shape=f"act_{tag}_body")
        for y_tp in (120.0 + DY, 140.0 + DY):
            m.place_ldu("2780", BLACK, x_a, y_tp, 30.0, R_PIN_Z, custom_shape=f"act_{tag}_pin")
            m.place_ldu("2780", BLACK, x_a, y_tp, 90.0, R_PIN_Z, custom_shape=f"act_{tag}_pin")
        m.place_ldu("6628",   LBG,   x_a, Y_PISTON, 70.0, R_TOWBALL_PZ, custom_shape=f"act_{tag}_piston_ball")
        m.place_ldu("32005a", BLACK, x_a, Y_PISTON, 80.0, R_LINK_UP_Z,  custom_shape=f"act_{tag}_pushrod")

    # ========================================================================
    # 3. REAL 2-Axis Gimbal U (64179 Green) + Cylindrical Slider C (32034 Red) + REAL R-R-S Anti-Rotation Scissor!
    # ========================================================================
    m.next_step("Cardano reale a 2 assi (slitta 32034 Red + anello 64179 Green) e Forbice Anti-Rotazione R-R-S", "Gimbal & Anti-Rotation")

    m.place_ldu("32034", RED,   0.0, Y_GIMBAL, 0.0, R_32034_SLIDER, custom_shape="gimbal_slider")
    m.place_ldu("64179", GREEN, 0.0, Y_GIMBAL, 0.0, R_ID,           custom_shape="gimbal_ring")
    for s in (-1, 1):
        m.place_ldu("3705",   BLACK, 0.0,      Y_GIMBAL, s * 50.0, R_PIN_Z,  custom_shape="gimbal_roll_axle")
        m.place_ldu("3713",   LBG,   0.0,      Y_GIMBAL, s * 40.0, R_GEAR_Z, custom_shape="gimbal_roll_bush")
        m.place_ldu("3713",   LBG,   0.0,      Y_GIMBAL, s * 80.0, R_GEAR_Z, custom_shape="gimbal_roll_bush")
        m.place_ldu("4519",   BLACK, s * 55.0, Y_GIMBAL, 0.0,      R_PIN_X,  custom_shape="gimbal_pitch_axle")
        m.place_ldu("32123b", LBG,   s * 25.0, Y_GIMBAL, 0.0,      R_GEAR_X, custom_shape="gimbal_pitch_bush")
        m.place_ldu("3713",   LBG,   s * 80.0, Y_GIMBAL, 0.0,      R_GEAR_X, custom_shape="gimbal_pitch_bush")

    for z_t in (120.0, 140.0):
        m.place_ldu("32524", DBG, 0.0, 140.0 + DY, z_t, R_BEAM_X_HY, custom_shape="anti_tower_bar")
        for s in (-1, 1):
            m.place_ldu("2780", BLACK, s * 60.0, 150.0 + DY, z_t, R_PIN_Y, custom_shape="anti_tower_pin")
    for s in (-1, 1):
        m.place_ldu("32523", DBG,   s * 20.0, 160.0 + DY, 140.0, R_BEAM_Z_HY,    custom_shape="anti_tower_leg")
        m.place_ldu("2780",  BLACK, s * 20.0, 150.0 + DY, 120.0, R_PIN_Y,        custom_shape="anti_tower_pin")
        m.place_ldu("2780",  BLACK, s * 20.0, 150.0 + DY, 140.0, R_PIN_Y,        custom_shape="anti_tower_pin")
        m.place_ldu("48989", LBG,   s * 20.0, 180.0 + DY, 140.0, R_48989_Z_PINY, custom_shape="anti_tower_mount")
    m.place_ldu("4519", BLACK, 0.0, Y_ANTI_0, 120.0, R_PIN_X, custom_shape="anti_tower_tie_axle")
    m.place_ldu("4519", BLACK, 0.0, Y_ANTI_0, 160.0, R_PIN_X, custom_shape="anti_base_axle")
    for s in (-1, 1):
        m.place_ldu("32123b", LBG, s * 35.0, Y_ANTI_0, 160.0, R_GEAR_X, custom_shape="anti_base_bush")

    p_anti_base = (160.0, Y_ANTI_0)
    p_anti_ball = (140.0, Y_GIMBAL)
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
    # 4. Fixed Non-Rotating Swashplate: 18939 (60T Base) + Nested 64179 + Blue Pitch Yoke + 3x 48989
    # ========================================================================
    m.next_step("Ralla fissa 60T (18939) in collare 64179 + culla Pitch Blue + 3 attacchi rigidi 48989", "Fixed Swashplate")

    m.place_ldu("18939", LBG, 0.0, Y_SW_BALL, 0.0, R_ID,        custom_shape="sw_fix_18939")
    m.place_ldu("64179", LBG, 0.0, Y_SW_FLG,  0.0, R_FRAME_H_X, custom_shape="sw_fix_frame")
    for s in (-1, 1):
        m.place_ldu("2780",  BLACK, s * 50.0, Y_SW_FLG, 0.0, R_PIN_X,     custom_shape="sw_fix_pin")
        m.place_ldu("32523", BLUE,  s * 60.0, Y_GIMBAL, 0.0, R_BEAM_Z_HX, custom_shape="sw_fix_pitch_bearing")
        for z_m in (-20.0, 20.0):
            m.place_ldu("32523", BLUE,  s * 80.0, Y_SW_LO,  z_m, R_BEAM_Y_HX, custom_shape="sw_fix_pitch_strut")
            m.place_ldu("6558",  BLUE,  s * 60.0, Y_SW_FLG, z_m, R_PIN_X,     custom_shape="sw_fix_pin")
            m.place_ldu("2780",  BLACK, s * 70.0, Y_GIMBAL, z_m, R_PIN_X,     custom_shape="sw_fix_pin")

    for s in (-1, 1):
        m.place_ldu("41239", BLUE, s * 60.0, Y_SW_LO, 0.0, R_BEAM_Z_HY, custom_shape="sw_fix_side_rail")
        for z_p in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_SW_LO + 10.0, z_p, R_PIN_Y, custom_shape="sw_fix_pin")

    m.place_ldu("32524", BLUE, 0.0, Y_SW_FLG, -120.0, R_BEAM_X_HY, custom_shape="sw_fix_bar_front")
    m.place_ldu("32278", BLUE, 0.0, Y_SW_FLG,   60.0, R_BEAM_X_HY, custom_shape="sw_fix_bar_rear")
    m.place_ldu("32524", BLUE, 0.0, Y_SW_FLG,  120.0, R_BEAM_X_HY, custom_shape="sw_fix_bar_anti")
    for s in (-1, 1):
        for z_b in (-120.0, 60.0, 120.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_SW_LO + 10.0, z_b, R_PIN_Y, custom_shape="sw_fix_pin")

    m.place_ldu("48989", LBG,  20.0, Y_SW_BALL, -120.0, R_48989_X_PINY, custom_shape="sw_fix_mount_A")
    m.place_ldu("6628",  LBG,   0.0, Y_SW_BALL, -130.0, R_TOWBALL_MZ,   custom_shape="sw_fix_ball_A")
    for s, tag in ((-1, "B"), (1, "C")):
        m.place_ldu("48989", LBG, s * 120.0, Y_SW_BALL, 60.0, R_48989_X_PINY, custom_shape=f"sw_fix_mount_{tag}")
        m.place_ldu("6628",  LBG, s * 100.0, Y_SW_BALL, 70.0, R_TOWBALL_PZ,   custom_shape=f"sw_fix_ball_{tag}")

    m.place_ldu("32316", BLUE,  0.0, Y_SW_LO,  120.0, R_BEAM_X_HY,     custom_shape="sw_fix_anti_drop")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 40.0, Y_SW_LO + 10.0, 120.0, R_PIN_Y, custom_shape="sw_fix_pin")
    m.place_ldu("48989", LBG,  20.0, Y_GIMBAL, 120.0, R_48989_X_PINY,  custom_shape="sw_fix_anti_mount")
    m.place_ldu("43093", BLACK, 0.0, Y_GIMBAL, 130.0, R_PIN_Z,         custom_shape="sw_fix_anti_pin")
    m.place_ldu("32474", RED,   0.0, Y_GIMBAL, 140.0, R_32474_OPEN_MZ, custom_shape="sw_fix_anti_ball")

    # ========================================================================
    # 5. Rotating Swashplate: 18938 (60T Top) + Yellow 64179 + 3x Red Pitch Balls + R-R-S Orange Scissor!
    # ========================================================================
    m.next_step("Ralla rotante 60T (18938) in collare Yellow 64179 + 3 sfere passo Red + Forbice Rotante R-R-S Orange", "Rotating Swashplate")

    m.place_ldu("18938", BLACK,  0.0, Y_SW_BALL, 0.0, R_ID,        custom_shape="sw_rot_18938")
    m.place_ldu("64179", YELLOW, 0.0, Y_SW_ROT,  0.0, R_FRAME_H_X, custom_shape="sw_rot_collar")
    for s in (-1, 1):
        for z_p in (-20.0, 0.0, 20.0):
            if s == -1 and z_p == -20.0:
                continue
            m.place_ldu("2780", BLACK, s * 50.0, Y_SW_ROT, z_p, R_PIN_X, custom_shape="sw_rot_pin")

    m.place_ldu("6628", RED,   0.0, Y_SW_ROT, -50.0, R_TOWBALL_MZ, custom_shape="sw_rot_pitch_ball_1")
    m.place_ldu("6628", RED,  70.0, Y_SW_ROT,  40.0, R_TOWBALL_PX, custom_shape="sw_rot_pitch_ball_2")
    m.place_ldu("6628", RED, -70.0, Y_SW_ROT,  40.0, R_TOWBALL_MX, custom_shape="sw_rot_pitch_ball_3")

    m.place_ldu("3705",   BLACK, -65.0, Y_SW_ROT, -20.0, R_PIN_X,         custom_shape="sw_rot_scissor_axle")
    m.place_ldu("32123b", LBG,   -25.0, Y_SW_ROT, -20.0, R_GEAR_X,        custom_shape="sw_rot_scissor_bush")
    m.place_ldu("32474",  RED,  -100.0, Y_SW_ROT, -20.0, R_32474_OPEN_PX, custom_shape="sw_rot_scissor_ball")

    m.place_ldu("6536",   BLACK, 0.0, Y_SCISSOR,        0.0, R_6536_MAST_MX, custom_shape="scissor_mast_hub")
    m.place_ldu("32123b", LBG,   0.0, Y_SCISSOR - 15.0, 0.0, R_GEAR_Y,       custom_shape="scissor_mast_bush")
    m.place_ldu("32123b", LBG,   0.0, Y_SCISSOR + 15.0, 0.0, R_GEAR_Y,       custom_shape="scissor_mast_bush")
    p_sc_top  = (-20.0,  Y_SCISSOR)
    p_sc_ball = (-100.0, Y_SW_ROT)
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
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Nacelle Submodel N2-M (Option A): 3x Control+ L-Motor 22169 in PRGB Column + 60T Swashplate.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "n2m_motorized_swashplate"))
    args = parser.parse_args()

    model = build_n2m_motorized_swashplate()
    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")
    for fl in floating[:15]:
        print("  FLOATING:", fl)

    DY = 160.0
    meta = {
        "id": "n2m",
        "title": "Nacella N2-M (Opzione A): 3x Motori Control+ L (22169) in Colonna PRGB + Swashplate 60T",
        "subtitle": "Variante Motorizzata Fly-by-Wire: 3x 22169 (88013) verticali coassiali -> 3x 92693c01 in gabbia PRGB a doppia flangia (12 pin/motore, sezione 12.0 x 12.8 cm)",
        "scale": "Sezione Nacella ~1:9 (Motorizzata Fly-by-Wire)",
        "exclusions": [
            "3x Control+ Large Motor 22169 (encoder assoluto) coassiali 1:1 sotto gli attuatori 92693c01 (zero rinvii conici)",
            "Sezione fusto PRGB 12.0 x 12.8 cm (piu stretta della versione manuale 19.0 cm), Hub 88012/45601 remoto in gondola o fusoliera",
        ],
        "gimbalY": 280.0 + DY,
        "swBallY": 340.0 + DY,
        "swRotY": 360.0 + DY,
        "swStroke": 60.0,
        "actA": [0.0, -140.0],
        "actB": [-100.0, 80.0],
        "actC": [100.0, 80.0],
        "actBaseA": [0.0, -120.0],
        "actBaseB": [-100.0, 60.0],
        "actBaseC": [100.0, 60.0],
        "driveY": 40.0,
        "pistonY": 240.0 + DY,
        "plateBallY": 340.0 + DY,
        "antiBase": [0.0, 180.0 + DY, 160.0],
        "antiBall": [0.0, 280.0 + DY, 140.0],
        "antiL1": 120.0,
        "antiL2": 80.0,
        "scissorTop": [-20.0, 460.0 + DY, -20.0],
        "scissorBall": [-100.0, 360.0 + DY, -20.0],
        "scissorL1": 120.0,
        "scissorL2": 80.0,
    }
    finalize_study(
        study_id="v22_n2m",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_n2m_motorized_swashplate",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups=set(),
        meta=meta,
    )
    if floating:
        raise SystemExit(f"ERROR: {len(floating)} floating/disconnected parts detected!")


if __name__ == "__main__":
    main()
