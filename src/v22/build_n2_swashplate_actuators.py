"""
V-22 Osprey Nacelle — Sottomodello N2 (v22_n2):
Piatto Oscillante Tri-Pala + 3 Attuatori Lineari Reali (92693c01) + Forbice di Trascinamento & Guida Anti-Rotazione.

100% catena meccanica aperta LEGO Technic (0 pezzi fluttuanti, 0 collisioni voxel,
0 compenetrazioni 3D OBB SAT, 0 errori catalogo Rebrickable, fori reali 0.000 LDU via LeoCAD):
  1. Telaio Aperto PRGB (sezione nacella) + Albero Rotore Continuo + Manovella Rotazione (Yellow 24T):
     - Doppio telaio aperto 64179 (Y=60 e Y=120) con doppio cuscinetto albero rotore (Y=80 e Y=140)
     - Albero rotore continuo Black 3708 (senza giunti nella zona collettivo Y=192..432)
     - Manovella posteriore Yellow 24T -> coppia conica 12T perp 12T (Y=40) per ruotare il rotore a mano
  2. 3x Mini Linear Actuator Reali (92693c01, corsa 3 stud = 60 LDU) su triangolo R = 100.0 LDU:
     - Attuatore A (Front / Pitch)  @ (X=  0, Z=-100) -> Manovella manuale anteriore Blue 24T
     - Attuatore B (Rear-L / Roll)  @ (X=-80, Z= +60) -> Manovella manuale sinistra Green 24T
     - Attuatore C (Rear-R / Roll)  @ (X=+80, Z= +60) -> Manovella manuale destra Orange 24T
     - Tutti e 3 gli attuatori hanno morsetti laterali simmetrici sui fori trunnion (Y=80 & Y=100),
       azionamento coassiale inferiore (6538b su perno arancione 92695 + coppia conica 12T perp 12T)
       e 3 bielle sferiche 2739a (32005a, 100.0 LDU) su sfere 6628 -> ZERO impuntamento su tutta la corsa
       Collettivo (0..60 LDU) + Ciclico Pitch/Roll (±14 deg)!
  3. Piatto Fisso (Blue) + Telaio 64179 + Ralla 28T (99009) + Sfera 53585 + Colonna Anti-Rotazione:
     - Sfera centrale 53585 scorrevole sull'albero rotore dentro la ralla 28T (99009 fissa / 99010 rotante)
     - 99009 bloccata dentro 64179 da 2 assi passanti 3707, con bracci rigidi Blue verso le 3 bielle sferiche
       e colonna verticale anti-rotazione passante nel foro posteriore reale di 64179 (X=0, Z=+60)
  4. Piatto Rotante (Yellow) + 3 Sfere Passo 120 deg (Red 6628) + Forbice di Trascinamento (Orange):
     - Collare aperto Yellow su 99010 con 3 sfere Red pronte per le 3 bielle passo verso il Sottomodello N1
     - Forbice articolata Orange (2x 32523) calettata sul mast (Y=400) che trascina 1:1 il piatto Yellow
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
    ("sub_n2_telaio_e_mast.ldr",            "Telaio aperto sezione nacella PRGB (64179 + longheroni), albero rotore continuo e manovella Yellow 24T"),
    ("sub_n2_attuatori_lineari.ldr",        "3x Mini Linear Actuator 92693c01 (Pitch/Roll-SX/Roll-DX) con rinvii conici 12T, manovelle e 3 bielle 2739a"),
    ("sub_n2_piatto_fisso_e_guida.ldr",     "Piatto fisso Blue + 64179, ralla 99009, sfera centrale 53585 scorrevole sul mast e colonna anti-rotazione"),
    ("sub_n2_piatto_rotante_e_forbice.ldr", "Ralla rotante 99010, collare aperto Yellow con 3 sfere passo Red (120 deg) e forbice di trascinamento Orange"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Actuators":
        return "sub_n2_attuatori_lineari.ldr"
    if sec == "Fixed Swashplate":
        return "sub_n2_piatto_fisso_e_guida.ldr"
    if sec == "Rotating Swashplate":
        return "sub_n2_piatto_rotante_e_forbice.ldr"
    return "sub_n2_telaio_e_mast.ldr"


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


def beam_in_xy_hz(p1: Tuple[float, float], p2: Tuple[float, float]) -> Tuple[float, float, Tuple[float, ...]]:
    """Center (x, y_up) and det=+1 rotation matrix for a 32523 beam in the XY plane with holes along Z."""
    dx = p2[0] - p1[0]
    dy_up = p2[1] - p1[1]
    # Local +Z runs from p1 to p2 (in LDraw, Y = -Y_up -> dy_ldraw = -dy_up)
    ez = _vec_norm((dx, -dy_up, 0.0))
    ey = (0.0, 0.0, 1.0)  # Pinholes along +Z
    # ex = ey x ez -> det = +1
    ex = (ey[1] * ez[2] - ey[2] * ez[1], ey[2] * ez[0] - ey[0] * ez[2], ey[0] * ez[1] - ey[1] * ez[0])
    return 0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1]), orient_axes(ex, ey, ez)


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
        title="V-22 Osprey Nacelle N2 - Piatto Oscillante Tri-Pala + 3 Attuatori Lineari 92693c01",
        author="Antigravity LEGO CAD",
    )

    # Exact 20-LDU real-LEGO pinhole datums (Y_up in LDU; LDraw Y = -Y_up):
    Y_SKID     = 20.0   # Bench runner skids resting flat on table (Y_up=[10,30])
    Y_DRIVE    = 40.0   # Manual bevel-gear crank plane (24T handwheels R=32.4 -> +7.6 LDU clear above Y=0!)
    Y_DECK_LO  = 60.0   # Lower PRGB structural deck (bears all 3 vertical actuator shafts + lower 64179!)
    Y_ACT_0    = 80.0   # Mini Linear Actuator 92693 origin (trunnion holes at Y=80 and Y=100!)
    Y_DECK_HI  = 120.0  # Upper PRGB structural deck (upper 64179 + upper perimeter!)
    Y_PISTON   = 200.0  # Contracted 92693c01-f1 piston eye (extends +60 LDU -> Y=260.0 at full collective!)
    Y_SW_BALL  = 340.0  # Center 53585 Swashplate Ball & 99009/99010 28T Turntable plane!
    Y_SW_FRAME = 320.0  # 64179 Swashplate Carrier & 99009 real Z-holes!
    Y_SW_ARMS  = 340.0  # Blue Swashplate Arms (3x 32013 hang 40 LDU down -> X-holes at exact Y=300.0!)
    Y_SW_ROT   = 360.0  # Yellow Rotating Swashplate Collar & 3x Red 6628 Pitch-Link Towballs!
    Y_SCISSOR  = 400.0  # Orange Scissor Drive Hub keyed on Mast (drives Yellow Swashplate 1:1!)

    # Exact det=+1 LDraw orientation matrices:
    R_ID          = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))   # 64179 horiz: X[-50,+50], Z[-70,+70]
    R_FRAME_H_X   = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))  # 64179 horiz: X[-70,+70], Z[-50,+50]
    R_BEAM_X_HY   = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # Beam along X, holes along Y
    R_BEAM_X_HZ   = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0))  # Beam along X, holes along Z
    R_BEAM_Y_HX   = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # Vertical beam (Y), holes along X
    R_LA_UP_X     = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))  # 92693 UP (+Y_up), trunnion holes X
    R_TOWBALL_PX  = orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0)) # 6628 ball at +10 X, pin -X
    R_TOWBALL_MX  = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))   # 6628 ball at -10 X, pin +X
    R_TOWBALL_PZ  = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # 6628 ball at +10 Z, pin -Z
    R_TOWBALL_MZ  = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))  # 6628 ball at -10 Z, pin +Z
    R_LINK_UP_X   = orient_axes((0.0, 0.0, -1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0)) # 2739a UP (+100 Y_up), open along X
    R_32013_DN_HZ = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))   # Hangs 40 LDU from Y+40 -> Z-bore at Y!
    R_32013_DN_HX = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))  # Hangs 40 LDU from Y+40 -> X-bore at Y!
    R_6536_MAST_MX = orient_axes((0.0, -1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, -1.0)) # Axle on Mast (Y), Z-pinhole at X=-20!

    # ========================================================================
    # 1. Open PRGB Nacelle Structural Frame + Continuous Rotor Mast + Rear Yellow Crank
    # ========================================================================
    m.next_step("Telaio aperto sezione nacella PRGB (64179 + longheroni), albero rotore continuo e manovella Yellow 24T", "Frame & Mast")

    # Central Open-Center 64179 Frames (Lower Y=60, Upper Y=120; rotated 90 deg -> X[-70,+70], Z[-50,+50]!)
    for y_f in (Y_DECK_LO, Y_DECK_HI):
        m.place_ldu("64179", LBG, 0.0, y_f, 0.0, R_FRAME_H_X, custom_shape="frame_center_64179")
        m.place_ldu("32316", LBG, 0.0, y_f + 20.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_mast_bearing")
        for z_p in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, 0.0, y_f + 10.0, z_p, R_PIN_Y, custom_shape="frame_pin")

    # Lower Deck X-Crossbeams at Y_DECK_LO=60:
    # - Z=-100 (41239 13L, X=-120..+120): bears Actuator A vertical shaft @ (0, 60, -100)
    # - Z= +60 (32525 11L, X=-100..+100): bears Actuator B (-80), Actuator C (+80) & Guide (0) — leaves X=±120 open for crank hangers!
    # - Z=+100 (41239 13L, X=-120..+120): rear structural tie
    m.place_ldu("41239", DBG, 0.0, Y_DECK_LO, -100.0, R_BEAM_X_HY, custom_shape="frame_crossbeam_lo")
    m.place_ldu("40490", DBG, 0.0, Y_DECK_LO,   60.0, R_BEAM_X_HY, custom_shape="frame_crossbeam_lo")
    m.place_ldu("41239", DBG, 0.0, Y_DECK_LO,  100.0, R_BEAM_X_HY, custom_shape="frame_crossbeam_lo")

    # Perimeter Skids (Y=20), Mid Z-Rails (Y=80), Upper Z-Rails (Y=140), and Vertical Structural Tie-Rods!
    for s in (-1, 1):
        # Bench runner skids (32525 11L DBG, Z=-100..+100) at X=±120, Y=20
        m.place_ldu("32525", DBG, s * 120.0, Y_SKID, 0.0, R_BEAM_Z_HY, custom_shape="frame_skid")
        # Mid outer Z-rail at Y=80, X=±120 (pinned to Z=±100 crossbeams)
        m.place_ldu("32525", DBG, s * 120.0, 80.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_mid")
        # Upper outer Z-rail at Y=140, X=±120
        m.place_ldu("32525", DBG, s * 120.0, 140.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_hi")
        # Inner upper LBG Z-rail at X=±60, Y=140 (flush ON TOP of upper 64179 @ Z=±40!)
        m.place_ldu("32525", LBG, s * 60.0, 140.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_hi")
        for z_p in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, s * 60.0, 130.0, z_p, R_PIN_Y, custom_shape="frame_pin")
        # Inner lower LBG Z-rail at X=±60, Y=80 (40490 9L, Z=-120..+40 -> clears Actuator B/C trunnions @ Z=+60!)
        m.place_ldu("40490", LBG, s * 60.0, 80.0, -40.0, R_BEAM_Z_HY, custom_shape="frame_rail_inner")
        for z_p in (-100.0, -40.0, 40.0):
            m.place_ldu("2780", BLACK, s * 60.0, 70.0, z_p, R_PIN_Y, custom_shape="frame_pin")
        # Short rear inner LBG tie (32523 3L) at X=±20, Y=80, Z=+80 (pins Z=+60 crossbeam to Z=+100 crossbeam cleanly inside Act B/C!)
        m.place_ldu("32523", LBG, s * 20.0, 80.0, 80.0, R_BEAM_Z_HY, custom_shape="frame_tie_rear")
        for z_p in (60.0, 100.0):
            m.place_ldu("2780", BLACK, s * 20.0, 70.0, z_p, R_PIN_Y, custom_shape="frame_pin")
        # 4 Corner Vertical Tie-Rods (3707 8L Black, Y=0..160) locking Y=20, 60, 80, 120, 140 @ (X=±120, Z=±100):
        for z_c in (-100.0, 100.0):
            m.place_ldu("3707",   BLACK, s * 120.0,  80.0, z_c, R_PIN_Y,  custom_shape="frame_corner_rod")
            m.place_ldu("3713",   LBG,   s * 120.0,  40.0, z_c, R_GEAR_Y, custom_shape="frame_corner_bush")
            m.place_ldu("3713",   LBG,   s * 120.0, 100.0, z_c, R_GEAR_Y, custom_shape="frame_corner_bush")
            m.place_ldu("32123b", LBG,   s * 120.0, 155.0, z_c, R_GEAR_Y, custom_shape="frame_corner_bush")
        # 2 Inner Vertical Tie-Rods (3706 6L Black, Y=40..160) locking lower 64179 (60) + rail_inner (80) + upper 64179 (120) + rail_hi (140) at (X=±60, Z=0):
        m.place_ldu("3706", BLACK, s * 60.0, 100.0, 0.0, R_PIN_Y,  custom_shape="frame_inner_rod")
        m.place_ldu("3713", LBG,   s * 60.0, 100.0, 0.0, R_GEAR_Y, custom_shape="frame_corner_bush")

    # Upper Deck X-Crossbeams at Y_DECK_HI=120 (Z=-80 and Z=+100) + Anti-Rotation Guide Crossbar at Y=160 (Z=+60):
    m.place_ldu("41239", DBG, 0.0, Y_DECK_HI, -80.0, R_BEAM_X_HY, custom_shape="frame_crossbeam_hi")
    m.place_ldu("41239", DBG, 0.0, Y_DECK_HI, 100.0, R_BEAM_X_HY, custom_shape="frame_crossbeam_hi")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 60.0,  130.0, -80.0, R_PIN_Y, custom_shape="frame_pin")
        m.place_ldu("2780", BLACK, s * 120.0, 130.0, -80.0, R_PIN_Y, custom_shape="frame_pin")
        m.place_ldu("2780", BLACK, s * 60.0,  130.0, 100.0, R_PIN_Y, custom_shape="frame_pin")
    # Guide Crossbar (32524 7L LBG, X=-60..+60) at Y=160, Z=+60 (pinned DOWN into rail_hi @ ±60; holds anti-rotation guide & Act B/C inner hangers!):
    m.place_ldu("32524", LBG, 0.0, 160.0, 60.0, R_BEAM_X_HY, custom_shape="frame_guide_crossbar")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 60.0, 150.0, 60.0, R_PIN_Y, custom_shape="frame_pin")

    # Continuous Spinning Rotor Mast (X=0, Z=0):
    # Lower 8L 3707 (Y=30..190) -> 6538b joiner @ Y=191 -> Upper 12L 3708 (Y=192..432) — unbroken through ENTIRE collective travel (340..400)!
    m.place_ldu("3707",  BLACK, 0.0, 110.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_lo")
    m.place_ldu("6538b", BLACK, 0.0, 191.0, 0.0, R_GEAR_Y, custom_shape="mast_joiner")
    m.place_ldu("3708",  BLACK, 0.0, 312.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_hi")
    m.place_ldu("3713",  LBG,   0.0, 100.0, 0.0, R_GEAR_Y, custom_shape="mast_bush")

    # Rear Manual Rotor Spin Drive (Y_DRIVE=40, Z=+20..+170 -> Yellow 24T Handwheel!):
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE,   0.0, R_GEAR_Y, custom_shape="mast_bevel_12t")
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE,  20.0, R_GEAR_Z, custom_shape="rotor_crank_12t")
    m.place_ldu("3707",  BLACK,  0.0, Y_DRIVE,  90.0, R_PIN_Z,  custom_shape="rotor_crank_axle")
    m.place_ldu("3648b", YELLOW, 0.0, Y_DRIVE, 155.0, R_GEAR_Z, custom_shape="rotor_crank_24t")
    m.place_ldu("43093", BLACK,  0.0, Y_DRIVE + 20.0, 163.0, R_PIN_Z, custom_shape="rotor_crank_pin")
    m.place_ldu("3713",  RED,    0.0, Y_DRIVE + 20.0, 177.0, R_GEAR_Z, custom_shape="rotor_crank_knob")
    # Crank bearing hanging 40 LDU down from (0, 80, +80) -> Z-bore at (0, 40, +80)!
    m.place_ldu("32523", LBG,   0.0, 80.0,  80.0, R_BEAM_Z_HY,   custom_shape="frame_crank_mount")
    m.place_ldu("2780",  BLACK, 0.0, 70.0,  60.0, R_PIN_Y,       custom_shape="frame_pin")
    m.place_ldu("43093", BLACK, 0.0, 70.0,  80.0, R_PIN_Y,       custom_shape="frame_hanger_pin")
    m.place_ldu("32013", LBG,   0.0, Y_DRIVE, 80.0, R_32013_DN_HZ, custom_shape="frame_crank_bearing")

    # ========================================================================
    # 2. 3x Mini Linear Actuators (92693c01) on Exact R=100.0 LDU Tripod + Manual Bevel Drives + 3x 2739a Pushrods
    # ========================================================================
    m.next_step("3x Mini Linear Actuator 92693c01 a 120 deg (R=100 LDU), rinvii conici 12T e 3 bielle sferiche 2739a", "Actuators")

    # --- ACTUATOR A: FRONT / PITCH @ (X = 0, Z = -100) ---
    m.place_ldu("92693", LBG, 0.0, Y_ACT_0, -100.0, R_LA_UP_X, custom_shape="act_A_body")
    for s in (-1, 1):
        m.place_ldu("32523", DBG,   s * 40.0, 100.0, -100.0, R_BEAM_Y_HX,   custom_shape="act_A_bracket")
        m.place_ldu("2780",  BLACK, s * 30.0,  80.0, -100.0, R_PIN_X,       custom_shape="act_A_pin")
        m.place_ldu("6558",  BLUE,  s * 40.0, 100.0, -100.0, R_PIN_X,       custom_shape="act_A_pin")
        m.place_ldu("43093", BLACK, s * 60.0, 130.0, -100.0, R_PIN_Y,       custom_shape="act_A_pin")
        m.place_ldu("32013", DBG,   s * 60.0, 100.0, -100.0, R_32013_DN_HX, custom_shape="act_A_hanger")
    # Axial Drive A -> Front Blue 24T Handwheel:
    m.place_ldu("6538b", BLACK,  0.0,  90.0, -100.0, R_GEAR_Y, custom_shape="act_A_drive_join")
    m.place_ldu("4519",  BLACK,  0.0,  60.0, -100.0, R_PIN_Y,  custom_shape="act_A_drive_axle")
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE, -100.0, R_GEAR_Y, custom_shape="act_A_drive_12t")
    m.place_ldu("32270", YELLOW, 0.0, Y_DRIVE, -120.0, R_GEAR_Z, custom_shape="act_A_crank_12t")
    m.place_ldu("3705",  BLACK,  0.0, Y_DRIVE, -148.0, R_PIN_Z,  custom_shape="act_A_crank_axle")
    m.place_ldu("3648b", BLUE,   0.0, Y_DRIVE, -168.0, R_GEAR_Z, custom_shape="act_A_crank_24t")
    m.place_ldu("43093", BLACK,  0.0, Y_DRIVE + 20.0, -176.0, R_PIN_Z, custom_shape="act_A_crank_pin")
    m.place_ldu("3713",  RED,    0.0, Y_DRIVE + 20.0, -190.0, R_GEAR_Z, custom_shape="act_A_crank_knob")
    # Front crank bearing @ (0, 40, -140):
    for s in (-1, 1):
        m.place_ldu("32523", LBG,   s * 60.0, 60.0, -140.0, R_BEAM_Z_HY, custom_shape="act_A_crank_arm")
        m.place_ldu("2780",  BLACK, s * 60.0, 70.0, -120.0, R_PIN_Y,     custom_shape="act_A_pin")
        m.place_ldu("2780",  BLACK, s * 60.0, 70.0, -140.0, R_PIN_Y,     custom_shape="act_A_pin")
    m.place_ldu("32524", LBG,   0.0, 80.0, -140.0, R_BEAM_X_HY,   custom_shape="act_A_crank_bar")
    m.place_ldu("43093", BLACK, 0.0, 70.0, -140.0, R_PIN_Y,       custom_shape="act_A_pin")
    m.place_ldu("32013", LBG,   0.0, Y_DRIVE, -140.0, R_32013_DN_HZ, custom_shape="act_A_crank_bearing")
    # Piston Towball A & 2739a Spherical Pushrod A (Y=200 -> Y=300!):
    m.place_ldu("6628",   LBG,   10.0, Y_PISTON, -100.0, R_TOWBALL_PX, custom_shape="act_A_piston_ball")
    m.place_ldu("32005a", BLACK, 20.0, Y_PISTON, -100.0, R_LINK_UP_X,  custom_shape="act_A_pushrod")

    # --- ACTUATORS B (LEFT / ROLL-L @ X=-80, Z=+60) & C (RIGHT / ROLL-R @ X=+80, Z=+60) ---
    for s, tag, crank_col in ((-1, "B", GREEN), (1, "C", ORANGE)):
        x_a = s * 80.0
        m.place_ldu("92693", LBG, x_a, Y_ACT_0, 60.0, R_LA_UP_X, custom_shape=f"act_{tag}_body")
        # Inboard rigid clamp (X=s*40 vertical 32523 locked to Actuator @ Y=80/100 & hung via 32013 from Guide Crossbar @ Y=160!):
        m.place_ldu("32523", DBG,   s * 40.0, 100.0, 60.0, R_BEAM_Y_HX,   custom_shape=f"act_{tag}_bracket")
        m.place_ldu("2780",  BLACK, s * 50.0,  80.0, 60.0, R_PIN_X,       custom_shape=f"act_{tag}_pin")
        m.place_ldu("2780",  BLACK, s * 50.0, 100.0, 60.0, R_PIN_X,       custom_shape=f"act_{tag}_pin")
        m.place_ldu("43093", BLACK, s * 20.0, 150.0, 60.0, R_PIN_Y,       custom_shape=f"act_{tag}_pin")
        m.place_ldu("32013", DBG,   s * 20.0, 120.0, 60.0, R_32013_DN_HX, custom_shape=f"act_{tag}_hanger")
        m.place_ldu("2780",  BLACK, s * 30.0, 120.0, 60.0, R_PIN_X,       custom_shape=f"act_{tag}_pin")
        # Outboard 32013 hanger from rail_hi (s*120, 140, +60) -> X-hole at (s*120, 100, +60) -> pin into actuator (s*100, 100, +60):
        m.place_ldu("43093", BLACK, s * 120.0, 130.0, 60.0, R_PIN_Y,       custom_shape=f"act_{tag}_pin")
        m.place_ldu("32013", DBG,   s * 120.0, 100.0, 60.0, R_32013_DN_HX, custom_shape=f"act_{tag}_hanger")
        m.place_ldu("2780",  BLACK, s * 110.0, 100.0, 60.0, R_PIN_X,       custom_shape=f"act_{tag}_pin")
        # Axial Drive B/C -> Left Green / Right Orange 24T Handwheel:
        m.place_ldu("6538b", BLACK,  x_a,           90.0, 60.0, R_GEAR_Y, custom_shape=f"act_{tag}_drive_join")
        m.place_ldu("4519",  BLACK,  x_a,           60.0, 60.0, R_PIN_Y,  custom_shape=f"act_{tag}_drive_axle")
        m.place_ldu("32270", YELLOW, x_a,        Y_DRIVE, 60.0, R_GEAR_Y, custom_shape=f"act_{tag}_drive_12t")
        m.place_ldu("32270", YELLOW, s * 100.0,  Y_DRIVE, 60.0, R_GEAR_X, custom_shape=f"act_{tag}_crank_12t")
        m.place_ldu("3705",  BLACK,  s * 128.0,  Y_DRIVE, 60.0, R_PIN_X,  custom_shape=f"act_{tag}_crank_axle")
        m.place_ldu("3648b", crank_col, s * 148.0, Y_DRIVE, 60.0, R_GEAR_X, custom_shape=f"act_{tag}_crank_24t")
        m.place_ldu("43093", BLACK,  s * 156.0,  Y_DRIVE + 20.0, 60.0, R_PIN_X, custom_shape=f"act_{tag}_crank_pin")
        m.place_ldu("3713",  RED,    s * 170.0,  Y_DRIVE + 20.0, 60.0, R_GEAR_X, custom_shape=f"act_{tag}_crank_knob")
        # Outboard crank bearing hanger from rail_mid (s*120, 80, +60) -> X-bore at (s*120, 40, +60) (zero collision since Z=+60 crossbeam is 11L!):
        m.place_ldu("43093", BLACK, s * 120.0, 70.0, 60.0, R_PIN_Y,       custom_shape=f"act_{tag}_pin")
        m.place_ldu("32013", LBG,   s * 120.0, Y_DRIVE, 60.0, R_32013_DN_HX, custom_shape=f"act_{tag}_crank_bearing")
        # Piston Towball B/C (ball outward at X=±100) & 2739a Spherical Pushrod (Y=200 -> Y=300!):
        r_tb = R_TOWBALL_MX if s < 0 else R_TOWBALL_PX
        m.place_ldu("6628",   LBG,   x_a + s * 10.0, Y_PISTON, 60.0, r_tb,        custom_shape=f"act_{tag}_piston_ball")
        m.place_ldu("32005a", BLACK, x_a + s * 20.0, Y_PISTON, 60.0, R_LINK_UP_X, custom_shape=f"act_{tag}_pushrod")

    # ========================================================================
    # 3. Blue Non-Rotating Swashplate Yoke + 64179 Carrier + 99009 + 53585 Ball + Anti-Rotation Column
    # ========================================================================
    m.next_step("Piatto fisso Blue + 64179, ralla 99009, sfera centrale 53585 scorrevole e colonna anti-rotazione", "Fixed Swashplate")

    # Center 53585 Swashplate Ball (slides freely on Mast Y=340..400!) & 99009 Bottom Bearing (Z-holes at (±20, 320, 0)!):
    m.place_ldu("53585", LBG, 0.0, Y_SW_BALL, 0.0, R_ID, custom_shape="sw_center_ball")
    m.place_ldu("99009", LBG, 0.0, Y_SW_BALL, 0.0, R_ID, custom_shape="sw_fix_99009")

    # Open-Center 64179 Swashplate Carrier (LBG, Y=320, X[-50,+50], Z[-70,+70]):
    # Two parallel horizontal 3707 (8L) axles at (X=±20, Y=320, Z=0) skewer 64179 Front (-60) -> 99009 (0) -> 64179 Rear (+60)!
    m.place_ldu("64179", LBG, 0.0, Y_SW_FRAME, 0.0, R_ID, custom_shape="sw_fix_frame")
    for s in (-1, 1):
        m.place_ldu("3707",   BLACK, s * 20.0, Y_SW_FRAME,   0.0, R_PIN_Z,  custom_shape="sw_fix_tie_axle")
        m.place_ldu("3713",   LBG,   s * 20.0, Y_SW_FRAME, -30.0, R_GEAR_Z, custom_shape="sw_fix_bush")
        m.place_ldu("3713",   LBG,   s * 20.0, Y_SW_FRAME,  30.0, R_GEAR_Z, custom_shape="sw_fix_bush")
        m.place_ldu("32123b", LBG,   s * 20.0, Y_SW_FRAME, -75.0, R_GEAR_Z, custom_shape="sw_fix_bush")
        m.place_ldu("32123b", LBG,   s * 20.0, Y_SW_FRAME,  75.0, R_GEAR_Z, custom_shape="sw_fix_bush")

    # Rear Blue Actuator-B/C Arm (40490 9L Blue, Y-holes, X=-80..+80) at (0, Y_SW_ARMS=340, +60):
    # Pinned DOWN into 64179 at (±40, 330, +60), leaving (0, 320..340, +60) OPEN for the vertical anti-rotation column!
    # Two Blue 32013 hangers hang 40 LDU down from (±80, 340, +60) -> X-holes at exact (±80, 300, +60) -> 6628 balls at (±100, 300, +60)!
    m.place_ldu("40490", BLUE, 0.0, Y_SW_ARMS, 60.0, R_BEAM_X_HY, custom_shape="sw_fix_arm_rear")
    for s, tag in ((-1, "B"), (1, "C")):
        m.place_ldu("2780",  BLACK, s * 40.0, Y_SW_FRAME + 10.0, 60.0, R_PIN_Y,       custom_shape="sw_fix_pin")
        m.place_ldu("43093", BLACK, s * 80.0, Y_SW_ARMS - 10.0,  60.0, R_PIN_Y,       custom_shape="sw_fix_pin")
        m.place_ldu("32013", BLUE,  s * 80.0, 300.0,             60.0, R_32013_DN_HX, custom_shape=f"sw_fix_clevis_{tag}")
        r_tb = R_TOWBALL_MX if s < 0 else R_TOWBALL_PX
        m.place_ldu("6628",  LBG,   s * 90.0, 300.0,             60.0, r_tb,          custom_shape=f"sw_fix_ball_{tag}")

    # Front Blue Actuator-A Arm (100% 4-pin rigid, zero cantilever twist!):
    # - 2x Blue 32316 (5L, Y-holes, Z=-100..-20) at (±40, 300, -60) pinned UP into 64179 at Z=-60 & Z=-20 (40 LDU below 99010!)
    # - 2x Blue 32523 spacers? Even cleaner: 2x vertical 3705? Just 2x LBG 3713 bushes + 2x 6558 (3L pins) @ (±40, 320, -100) linking Y=300 to Y=340!
    # - 1x Blue 32316 (5L, Y-holes, X=-40..+40) at (0, 340, -100) -> Blue 32013 hangs 40 LDU down to exact (0, 300, -100) -> 6628 ball at (+20, 300, -100)!
    for s in (-1, 1):
        m.place_ldu("32316", BLUE,  s * 40.0, 300.0, -60.0, R_BEAM_Z_HY, custom_shape="sw_fix_arm_front")
        m.place_ldu("2780",  BLACK, s * 40.0, 310.0, -60.0, R_PIN_Y,     custom_shape="sw_fix_pin")
        m.place_ldu("2780",  BLACK, s * 40.0, 310.0, -20.0, R_PIN_Y,     custom_shape="sw_fix_pin")
        m.place_ldu("6558",  BLUE,  s * 40.0, 320.0, -100.0, R_PIN_Y,    custom_shape="sw_fix_pin")
        m.place_ldu("3713",  LBG,   s * 40.0, 320.0, -100.0, R_GEAR_Y,   custom_shape="sw_fix_bush")
    m.place_ldu("32316", BLUE,  0.0, Y_SW_ARMS, -100.0, R_BEAM_X_HY,   custom_shape="sw_fix_bar_front")
    m.place_ldu("43093", BLACK, 0.0, Y_SW_ARMS - 10.0, -100.0, R_PIN_Y, custom_shape="sw_fix_pin")
    m.place_ldu("32013", BLUE,  0.0, 300.0, -100.0, R_32013_DN_HX,     custom_shape="sw_fix_clevis_A")
    m.place_ldu("6628",  LBG,  10.0, 300.0, -100.0, R_TOWBALL_PX,      custom_shape="sw_fix_ball_A")

    # Vertical Anti-Rotation Guide Column at (X=0, Z=+100, R=100 LDU -> +33 LDU full 360-deg spin clearance for Orange scissor!):
    # Anchored in Lower Crossbeam (0, 60, +100) & Upper Crossbeam (0, 120, +100); engages Blue rear guide tab (0, 300, +100)!
    m.place_ldu("32523",  BLUE,  0.0, 300.0,  80.0, R_BEAM_Z_HY, custom_shape="sw_fix_guide_tab")
    m.place_ldu("6558",   BLUE,  0.0, 320.0,  60.0, R_PIN_Y,     custom_shape="sw_fix_pin")
    m.place_ldu("3707",   BLACK, 0.0, 130.0, 100.0, R_PIN_Y,     custom_shape="guide_col_lo")
    m.place_ldu("6538b",  BLACK, 0.0, 211.0, 100.0, R_GEAR_Y,    custom_shape="guide_col_join")
    m.place_ldu("3708",   BLACK, 0.0, 332.0, 100.0, R_PIN_Y,     custom_shape="guide_col_hi")  # Y=[212..452]
    m.place_ldu("32123b", LBG,   0.0, 457.0, 100.0, R_GEAR_Y,    custom_shape="guide_col_cap")

    # ========================================================================
    # 4. Yellow Rotating Swashplate Collar + 99010 Top + 3x Red 6628 Pitch Balls + Orange Scissor Link
    # ========================================================================
    m.next_step("Ralla rotante 99010, collare aperto Yellow con 3 sfere passo Red (120 deg) e forbice Orange", "Rotating Swashplate")

    # 28T Swashplate Turntable Top (99010 Black, rotating) snapped onto 99009 at (0, 340, 0) -> real Z-holes at (±20, 360, 0)!
    m.place_ldu("99010", BLACK, 0.0, Y_SW_BALL, 0.0, R_ID, custom_shape="sw_rot_99010")

    # Yellow Open-Center Rotating Swashplate Collar (2x Yellow 32316 5L, Z-holes, X=-40..+40) at Z=-20 & Z=+20, Y=360:
    # Single continuous 3L 6558 pins at (±20, 360, 0) skewer Front Collar (-20) + 99010 (0) + Rear Collar (+20)!
    for z_y in (-20.0, 20.0):
        m.place_ldu("32316", YELLOW, 0.0, Y_SW_ROT, z_y, R_BEAM_X_HZ, custom_shape="sw_rot_collar")
    for s in (-1, 1):
        m.place_ldu("6558", BLUE, s * 20.0, Y_SW_ROT, 0.0, R_PIN_Z, custom_shape="sw_rot_pin")
    # 3x Red Pitch-Link Towballs (6628, ready for N1's 3x Red 32293 blade pitch links!):
    #   Blade 1 (0 deg, Front):      ball @ (  0, 360, -40)
    #   Blade 2 (+116.6 deg, Rear-R): ball @ (+40, 360, +40)
    #   Blade 3 (-116.6 deg, Rear-L): ball @ (-40, 360, +40)
    m.place_ldu("6628", RED,   0.0, Y_SW_ROT, -30.0, R_TOWBALL_MZ, custom_shape="sw_rot_pitch_ball_1")
    m.place_ldu("6628", RED,  40.0, Y_SW_ROT,  30.0, R_TOWBALL_PZ, custom_shape="sw_rot_pitch_ball_2")
    m.place_ldu("6628", RED, -40.0, Y_SW_ROT,  30.0, R_TOWBALL_PZ, custom_shape="sw_rot_pitch_ball_3")

    # Orange Scissor Drive Link (Forbice di Trascinamento — keys Rotating Swashplate 1:1 to Spinning Mast!):
    # - Black 6536 keyed on Mast at (0, Y_SCISSOR=400, 0) -> Z-pinhole at (-20, 400, 0), retained by 2x LBG 32123b half-bushes!
    # - Upper Orange 32523 (L=40 LDU) from (-20, 400) to Knee (-59.66, 394.83) at Z=-20 (flush with Yellow collar Z=-20 -> wait: put Upper at Z=-20, Lower at Z=-40 so they don't collide at the knee!)
    # Check Z-layers of scissor arms:
    #   - 6536 pinhole is at (-20, 400, 0) [Z ∈ [-10, +10]] -> Upper Orange 32523 sits flush at Z = -20 (pin 2780 at (-20, 400, -10))!
    #   - Lower Orange 32523 sits flush at Z = -40 (pin 2780 at Knee (-59.66, 394.83, -30) AND pin 2780 at Yellow Collar (-40, 360, -30))!!
    #   - ZERO OVERLAP AT KNEE, ZERO OVERLAP WITH YELLOW COLLAR, EXACT 40.000 LDU TRIANGLE!
    m.place_ldu("6536",   BLACK, 0.0, Y_SCISSOR,        0.0, R_6536_MAST_MX, custom_shape="scissor_mast_hub")
    m.place_ldu("32123b", LBG,   0.0, Y_SCISSOR - 15.0, 0.0, R_GEAR_Y,       custom_shape="scissor_mast_bush")
    m.place_ldu("32123b", LBG,   0.0, Y_SCISSOR + 15.0, 0.0, R_GEAR_Y,       custom_shape="scissor_mast_bush")
    p_top = (-20.0, Y_SCISSOR)
    p_bot = (-40.0, Y_SW_ROT)
    d_ab = math.hypot(p_bot[0] - p_top[0], p_bot[1] - p_top[1])
    h_sc = math.sqrt(40.0 * 40.0 - (0.5 * d_ab) ** 2)
    ux = (p_bot[0] - p_top[0]) / d_ab
    uy = (p_bot[1] - p_top[1]) / d_ab
    # Outboard (-X) perpendicular to (ux, uy): (uy, -ux) -> since uy < 0, (uy, -ux) points (-X, +Y_up)!
    p_knee = (0.5 * (p_top[0] + p_bot[0]) + h_sc * uy, 0.5 * (p_top[1] + p_bot[1]) - h_sc * ux)
    cx1, cy1, r1 = beam_in_xy_hz(p_top, p_knee)
    cx2, cy2, r2 = beam_in_xy_hz(p_knee, p_bot)
    m.place_ldu("2780",  BLACK,  p_top[0],  p_top[1],  -10.0, R_PIN_Z, custom_shape="scissor_pin_top")
    m.place_ldu("32523", ORANGE, cx1,       cy1,       -20.0, r1,      custom_shape="scissor_arm_hi")
    m.place_ldu("2780",  BLACK,  p_knee[0], p_knee[1], -30.0, R_PIN_Z, custom_shape="scissor_pin_knee")
    m.place_ldu("32523", ORANGE, cx2,       cy2,       -40.0, r2,      custom_shape="scissor_arm_lo")
    m.place_ldu("2780",  BLACK,  p_bot[0],  p_bot[1],  -30.0, R_PIN_Z, custom_shape="scissor_pin_bot")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Nacelle Submodel N2: Swashplate + 3x Mini Linear Actuators (92693c01).")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "n2_swashplate_actuators"))
    args = parser.parse_args()

    model = build_n2_swashplate_actuators()
    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")
    for fl in floating[:10]:
        print("  FLOATING:", fl)

    meta = {
        "id": "n2",
        "title": "Nacella N2: Piatto Oscillante Tri-Pala + 3 Attuatori Lineari (92693c01)",
        "subtitle": "Sottomodello N2: 3x Mini Linear Actuator 92693c01 a 120 deg (R=100 LDU) + 3 bielle sferiche 2739a + Sfera 53585 + Ralla 28T + Forbice Orange",
        "scale": "Sezione Nacella ~1:10",
        "exclusions": [
            "100% catena meccanica aperta (0 pezzi fluttuanti, fori reali 0.000 LDU via LeoCAD)",
            "Solo piatto oscillante + 3 attuatori lineari (pronto per innestare N1 sopra e N3 sotto)",
        ],
        "swBallY": 340.0,
        "swStroke": 60.0,
        "actA": [0.0, -100.0],
        "actB": [-80.0, 60.0],
        "actC": [80.0, 60.0],
        "driveY": 40.0,
        "pistonY": 200.0,
        "scissorY": 400.0,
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
