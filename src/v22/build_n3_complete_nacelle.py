"""
V-22 Osprey Nacelle — Sottomodello N3 (v22_n3, Nacella Completa Motorizzata + Carenatura + Spinner):
Evoluzione completa di N2-M + N1 in una Nacella V-22 Osprey integrale 100% costruibile in LEGO Technic:
  1. Motore Elettrico Principale Rotore (AE1107C): 1x Control+ XL Motor (22172 / 88014, DBG)
     montato verticalmente nella baia motore inferiore, ancorato con 8 pin strutturali reali.
  2. Riduttore PRGB a 2 Stadi stile V-22 reale (rapporto totale 8.333:1 = 25:3):
     - Stadio 1 (Y=220, interasse 40 LDU = 2 stud): 12T (32270) su XL Motor -> 20T (32269) su Layshaft [1.667:1]
     - Stadio 2 (Y=240, interasse 60 LDU = 3 stud): 8T Rinforzato (10928) su Layshaft -> 40T Bull Gear (3649) su Mast [5.000:1]
     - Presa di Forza Laterale ICDS/TAGB (Y=120/140, lato ala -X): coppia conica 20T (32269) -> 12T (32270) [1.667x speed-up]
       con albero orizzontale uscente sull'asse di tilt della nacella!
  3. Catena Fly-by-Wire & Testa Rotore N2-M + N1 (traslata +240 LDU sopra la PRGB):
     3x Control+ L-Motor (22169) -> 3x 92693 -> Cardano 2 Assi + Ralla 60T -> 3x Pitch Links 32293 ->
     Giunto Omocinetico 52730/52731 + Yoke 120 deg (44374 + 6x 22961) + 3x Pitch Horn 32140 + 3x Pale V-22 (65422).
  4. Spinner Aerodinamico Parabolico V-22 (calettato sull'asse centrale dello Yoke, inclinabile con il Gimbal CV):
     4032a + 44375b (Dish 6x6 DBG) + 3943b (Cone 4x4x2 DBG) + 3942c (Cone 2x2x2 Black).
  5. Carenatura Esterna Aerodinamica a Pannelli Curvi Technic (3 gusci rimovibili Cutaway SX / DX / Fronte-Retro):
     Pannelli curvi 62531 (11x2x3), 24119 (7x2x3), pannelli piatti 64782 (5x11) e 71709 (3x7) in livrea bicolore
     USMC Tactical Grey (LBG + DBG) con presa d'aria anteriore inferiore, ugello di scarico posteriore e taglio
     superiore sagomato per il movimento libero della forbice anti-rotazione Green e del piatto oscillante 60T.

Verifica obbligatoria:
  - 0 collisioni voxel, 0 compenetrazioni 3D OBB SAT, 0 errori catalogo Rebrickable
  - 100% catena cinematica fisicamente connessa (0 pezzi fluttuanti)
  - Rendering LeoCAD real-mesh (chiuso + cutaway aperto + dettagli PRGB/spinner) + simulatore WebGL1 6-DOF.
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
    rot_y_mat,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_n3_motore_xl_e_prgb.ldr",          "Motore Control+ XL 22172 + Ruota Libera OEI Automatica + Riduttore PRGB 5:1 (8T-40T) + Presa ICDS"),
    ("sub_n3_gabbia_prgb_e_mast.ldr",        "Gabbia PRGB superiore a doppia flangia + Albero Mast continuo su 5 cuscinetti"),
    ("sub_n3_motori_22169_e_attuatori.ldr",  "3x Motori Control+ Large 22169 coassiali -> 3x 92693c01 + 3 bielle 2739a"),
    ("sub_n3_cardano_e_anti_rotazione.ldr",  "Cardano reale a 2 assi (slitta 32034 Red + anello 64179 Green) e Forbice Anti-Rotazione R-R-S"),
    ("sub_n3_piatto_fisso_60t.ldr",          "Ralla fissa 60T (18939) in collare 64179 + culla Pitch Blue + 3 attacchi sferici P-S-S"),
    ("sub_n3_piatto_rotante_e_forbice.ldr",  "Ralla rotante 60T (18938) in collare Yellow + 3 torrette 120 deg + Forbice Rotante R-R-S Orange"),
    ("sub_n3_yoke_e_pale_v22.ldr",           "Testa Rotore V-22: Giunto CV 52730/52731 + Yoke 120 deg + 3x Pale 65422 + 3x Pitch Links 32293"),
    ("sub_n3_spinner_rotore.ldr",            "Spinner Ovoidale Smussato V-22 (4032a + 3961 Dish 8x8 + 44375b Dish 6x6 + 6222 + 86500 Dome 4x4)"),
    ("sub_n3_carenatura_sx.ldr",             "Carenatura Aerodinamica Lato SX (62531 + 24119 + 64782 + finestra asse ICDS)"),
    ("sub_n3_carenatura_dx.ldr",             "Carenatura Aerodinamica Lato DX (62531 + 24119 + 64782 bicolore LBG/DBG)"),
    ("sub_n3_cofano_fronte_retro.ldr",       "Cofano Fronte-Retro: Presa d'Aria AE1107C, Ugello Scarico e Dorsale Nacella"),
    ("sub_n3_copertura_comandi.ldr",         "Copertura Aerodinamica Comandi Rotore (Collare Swashplate 60T + Blister Forbice + Rastrematura)"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    mapping = {
        "XL Motor & PRGB":       "sub_n3_motore_xl_e_prgb.ldr",
        "PRGB Cage & Mast":      "sub_n3_gabbia_prgb_e_mast.ldr",
        "Motors & Actuators":    "sub_n3_motori_22169_e_attuatori.ldr",
        "Gimbal & Anti-Rotation":"sub_n3_cardano_e_anti_rotazione.ldr",
        "Fixed Swashplate":      "sub_n3_piatto_fisso_60t.ldr",
        "Rotating Swashplate":   "sub_n3_piatto_rotante_e_forbice.ldr",
        "Rotor Yoke & Blades":   "sub_n3_yoke_e_pale_v22.ldr",
        "Rotor Spinner":         "sub_n3_spinner_rotore.ldr",
        "Fairing Left":          "sub_n3_carenatura_sx.ldr",
        "Fairing Right":         "sub_n3_carenatura_dx.ldr",
        "Fairing Front/Rear":    "sub_n3_cofano_fronte_retro.ldr",
        "Controls Shroud":       "sub_n3_copertura_comandi.ldr",
    }
    return mapping.get(sec, "sub_n3_gabbia_prgb_e_mast.ldr")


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


def build_n3_complete_nacelle() -> Tuple[LDrawModel, List[float]]:
    m = LDrawModel(
        title="V-22 Osprey Nacelle N3 Completa - XL 22172 + PRGB 8.33:1 + 3x 22169 + Swashplate 60T + CV Yoke + Pale 65422 + Spinner + Carenatura",
        author="Antigravity LEGO CAD",
    )

    # Exact vertical datums (E = +240 LDU shift for Lower AE1107C XL Motor + 2-Stage PRGB Chamber!):
    E          = 240.0
    DY         = 160.0 + E     # 400.0 over N2 v2
    Y_ENG_BASE = 20.0          # Lower Nacelle Exhaust Floor Ring
    Y_ICDS_20T = 120.0         # Mast 20T Bevel -> 12T Bevel @ Y=140, X=-20 (ICDS Wing-Tilt Interconnect Shaft!)
    Y_ICDS_AX  = 140.0         # Exact Horizontal ICDS Tilt Axis exiting -X side!
    Y_XL_ORIG  = 180.0         # Control+ XL Motor 22172 origin (body Y=[30..190], top output face Y=190, bottom Y=30!)
    Y_PRGB_LO  = 200.0         # PRGB Lower Bearing Plate (bolted directly onto 22172 top face @ Y=190!)
    Y_PRGB_S1  = 220.0         # PRGB Stage 1: 12T (Z=+100) -> 20T (Z=+60) [1.667:1]
    Y_PRGB_S2  = 240.0         # PRGB Stage 2: 8T (Z=+60) -> 40T Bull Gear (Z=0) [5.000:1] -> Total 8.333:1!
    Y_SKID     = 20.0  + E     # 260.0: PRGB Upper Bearing Plate & Floor of 3x 22169 Actuator Motor Bay!
    Y_DRIVE    = 40.0  + E     # 280.0: Lower 3x 22169 tail deck
    Y_LO_FLG   = 60.0  + E     # 300.0: Lower PRGB 64179 frame + 22169 tail side pins
    Y_MOT      = 200.0 + E     # 440.0: 3x Control+ Large Motor 22169 origin (Y=[290..450])
    Y_DECK_LO  = 220.0 + E     # 460.0: Upper 22169 motor-head deck
    Y_ACT_0    = 280.0 + E     # 520.0: 3x Mini Linear Actuator 92693 origin
    Y_DECK_HI  = 280.0 + E     # 520.0: Upper structural deck
    Y_ANTI_0   = 340.0 + E     # 580.0: Rear Anti-Rotation Scissor hinge R @ (0, 580, +160)
    Y_PISTON   = 400.0 + E     # 640.0: Contracted 92693 piston eye (extends +60 -> 700)
    Y_GIMBAL   = 440.0 + E     # 680.0: 2-Axis Gimbal U center
    Y_SW_LO    = 460.0 + E     # 700.0: Blue Fixed Swashplate side rails
    Y_SW_FLG   = 480.0 + E     # 720.0: 18939 Bottom 60T flange
    Y_SW_BALL  = 500.0 + E     # 740.0: 60T Turntable origin + 3x Actuator Balls
    Y_SW_ROT   = 520.0 + E     # 760.0: 18938 Top 60T flange & Yellow collar
    Y_PL_BOT   = 600.0 + E     # 840.0: 3x Yellow Pitch-Link Turret balls
    Y_SCISSOR  = 620.0 + E     # 860.0: Orange Rotating Drive Scissor mast hub
    Y_HUB      = 720.0 + E     # 960.0: Heavy-Duty CV Joint (52731/52730) spherical center!
    Y_YOKE_STAR= 745.0 + E     # 985.0: 44374 3-Blade 120-deg Yoke Star
    Y_YOKE_ARM = 760.0 + E     # 1000.0: 3x 32523 Yoke Arms
    Y_BLADE    = 780.0 + E     # 1020.0: 6x 22961 Feathering Bearings & Blade Pitch Axis!

    # Exact det=+1 LDraw orientation matrices:
    R_ID            = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    R_FRAME_H_X     = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))
    R_BEAM_X_HY     = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
    R_BEAM_X_HZ     = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0))
    R_BEAM_Z_HX     = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    R_BEAM_Y_HX     = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
    R_BEAM_Y_HZ     = orient_axes((-1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    R_LA_UP_Z       = orient_axes((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
    R_MOT_UP_X3     = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    R_TOWBALL_PX    = orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0))
    R_TOWBALL_MX    = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    R_TOWBALL_PZ    = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
    R_TOWBALL_MZ    = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))
    R_LINK_UP_Z     = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    R_32013_DN_HZ   = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    R_32013_DN_HX   = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    R_32013_UP_HZ   = orient_axes((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
    R_32013_UP_HX   = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    R_32034_SLIDER  = orient_axes((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    R_48989_X_PINY  = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    R_48989_Z_PINY  = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    R_32474_OPEN_MZ = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    R_32474_OPEN_PX = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    R_6536_MAST_MX  = orient_axes((0.0, -1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, -1.0))

    # Curved Panel 62531 / 24119 vertical corner orientations (convex outer corner at +localX, -localY!):
    R_CPANEL_FR = orient_axes(( 1.0, 0.0, 0.0), (0.0, 0.0,  1.0), (0.0, -1.0, 0.0))  # +X, -Z corner
    R_CPANEL_FL = orient_axes((-1.0, 0.0, 0.0), (0.0, 0.0,  1.0), (0.0,  1.0, 0.0))  # -X, -Z corner
    R_CPANEL_RR = orient_axes(( 1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0,  1.0, 0.0))  # +X, +Z corner
    R_CPANEL_RL = orient_axes((-1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, -1.0, 0.0))  # -X, +Z corner
    # Flat Panel 64782 / 71709 smooth-face-outward vertical orientations (smooth skin is -local Y; long local X = +Y_up!):
    R_FPANEL_RX = orient_axes((0.0, -1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, -1.0))  # Right wall (+X outward)
    R_FPANEL_LX = orient_axes((0.0, -1.0, 0.0), ( 1.0, 0.0, 0.0), (0.0, 0.0,  1.0))  # Left wall (-X outward)
    R_FPANEL_FZ = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0,  1.0), (-1.0, 0.0, 0.0))  # Front wall (-Z outward)
    R_FPANEL_RZ = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0, -1.0), ( 1.0, 0.0, 0.0))  # Rear wall (+Z outward)

    # ========================================================================
    # 0. AE1107C Control+ XL Drive Motor (22172) + 2-Stage V-22 PRGB (8.33:1) + ICDS Bevel Take-Off!
    # ========================================================================
    m.next_step("Motore Control+ XL 22172 (AE1107C) + Riduttore PRGB 2 Stadi 8.33:1 (12T-20T / 8T-40T) + Presa ICDS", "XL Motor & PRGB")

    # 0A. Lower Engine Bay Chassis (Y_SKID_LO=0, Y_FLOOR=20 -> Motor 22172 Y=[30..190] -> PRGB Deck Y=200!)
    Y_SKID_LO = 0.0
    Y_FLOOR   = 20.0
    for s in (-1, 1):
        m.place_ldu("32278", DBG, s * 140.0, Y_SKID_LO, 0.0, R_BEAM_Z_HY, custom_shape="eng_skid_outer")
        m.place_ldu("41239", DBG, s * 60.0,  Y_SKID_LO, 0.0, R_BEAM_Z_HY, custom_shape="eng_skid_inner")
    for z_b, tag_b in ((-120.0, "front"), (0.0, "mast"), (100.0, "xl_tail"), (120.0, "rear")):
        m.place_ldu("32278", DBG, 0.0, Y_FLOOR, z_b, R_BEAM_X_HY, custom_shape=f"eng_floor_bar_{tag_b}")
        for sx in (-140.0, -60.0, 60.0, 140.0):
            if z_b in (-120.0, 120.0) and abs(sx) == 140.0:
                continue  # Skewered by corner tie-rods!
            m.place_ldu("2780", BLACK, sx, Y_FLOOR - 10.0, z_b, R_PIN_Y, custom_shape="eng_pin")

    # 4 Full-Height Engine-Bay Corner Tie-Rods (X=±140, Z=±120): 3708 (Y=[-5..235]) + 6538b @ Y=230 ([210..250]) -> meets prgb_corner_rod_lo @ Y=250!
    for sx in (-140.0, 140.0):
        for sz in (-120.0, 120.0):
            m.place_ldu("3708",  BLACK, sx, 115.0, sz, R_PIN_Y,  custom_shape="eng_corner_rod")   # Y=[-5..235]
            m.place_ldu("6538b", BLACK, sx, 230.0, sz, R_GEAR_Y, custom_shape="eng_corner_join")  # Y=[210..250] (flush below Y=260 skid!)
            for y_b in (40.0, 60.0, 80.0, 100.0, 120.0, 140.0, 160.0):  # Leaves Y=180 open for prgb_lo_rail_z!
                m.place_ldu("3713", LBG, sx, y_b, sz, R_GEAR_Y, custom_shape="eng_corner_bush")

    # 2 Inner Engine-Bay Tie-Rods at (X=±60, Z=-60) aligned with prgb_mid_tie_rod above -> joiner at Y=160 (80 LDU below 40T Bull Gear!):
    for s in (-1, 1):
        m.place_ldu("3707",  BLACK, s * 60.0,  75.0, -60.0, R_PIN_Y,  custom_shape="eng_inner_rod_lo")  # Y=[-5..155]
        m.place_ldu("6538b", BLACK, s * 60.0, 160.0, -60.0, R_GEAR_Y, custom_shape="eng_inner_join")    # Y=[140..180]
        m.place_ldu("3705",  BLACK, s * 60.0, 210.0, -60.0, R_PIN_Y,  custom_shape="eng_inner_rod_hi")  # Y=[170..250] (bare past 40T @ Y=240!)
        for y_b in (20.0, 40.0, 60.0, 80.0, 100.0, 120.0, 200.0, 220.0):
            m.place_ldu("3713", LBG, s * 60.0, y_b, -60.0, R_GEAR_Y, custom_shape="eng_inner_bush")

    # 0B. Official LEGO Control+ XL Motor (22172, DBG = 72) at (0, Y_XL_ORIG=180, Z=+120): body Y=[30..190], X=[-50..+50], Z=[+71..+169]!
    # Offset Delta-Z = 60.0 LDU from Layshaft (Z=+60) to form the exact 40-40-60 LDU Automatic One-Way OEI Freewheel Triangle!
    m.place_ldu("22172", DBG, 0.0, Y_XL_ORIG, 120.0, R_MOT_UP_X3, custom_shape="xl_motor_22172")
    for sx in (-20.0, 20.0):
        m.place_ldu("2780", BLACK, sx,  30.0, 120.0, R_PIN_Y, custom_shape="xl_tail_pin")
        m.place_ldu("2780", BLACK, sx, 190.0, 120.0, R_PIN_Y, custom_shape="xl_head_pin")
    for s in (-1, 1):
        m.place_ldu("32524", LBG,   s * 60.0,  120.0, 120.0, R_BEAM_Y_HX, custom_shape="xl_clamp_col")   # Y=[51..189]: holes 60..180!
        m.place_ldu("32523", DBG,   s * 80.0,   60.0, 120.0, R_BEAM_Z_HX, custom_shape="xl_side_bridge")
        m.place_ldu("32523", DBG,   s * 80.0,  160.0, 120.0, R_BEAM_Z_HX, custom_shape="xl_side_bridge")
        # Single 3L 6558 pin at X=±60 (X=[±30..±90]) locks 22172 + xl_clamp_col + xl_side_bridge in ONE real LEGO Technic pin!
        m.place_ldu("6558",  BLUE,  s * 60.0,   60.0, 120.0, R_PIN_X,     custom_shape="xl_side_pin")
        m.place_ldu("6558",  BLUE,  s * 60.0,  160.0, 120.0, R_PIN_X,     custom_shape="xl_side_pin")
        m.place_ldu("32524", DBG,   s * 100.0, 120.0, 100.0, R_BEAM_Y_HX, custom_shape="xl_rear_post")   # Y=[51..189] at Z=100!
        m.place_ldu("2780",  BLACK, s * 90.0,   60.0, 100.0, R_PIN_X,     custom_shape="xl_pin")
        m.place_ldu("2780",  BLACK, s * 90.0,  160.0, 100.0, R_PIN_X,     custom_shape="xl_pin")

    # 0C. 2-Stage V-22 PRGB + Automatic One-Way Overrunning Clutch (Ruota Libera OEI) Chamber (Y=200..260):
    for z_g, tag_g in ((-120.0, "front"), (0.0, "mast"), (60.0, "lay"), (120.0, "rear")):
        m.place_ldu("32278", DBG, 0.0, Y_PRGB_LO, z_g, R_BEAM_X_HY, custom_shape=f"prgb_lo_bar_{tag_g}")
    for s in (-1, 1):
        m.place_ldu("32278", LBG, s * 140.0, 180.0, 0.0, R_BEAM_Z_HY, custom_shape="prgb_lo_rail_z")
        for z_p in (0.0, 60.0):
            m.place_ldu("2780", BLACK, s * 140.0, 190.0, z_p, R_PIN_Y, custom_shape="prgb_gb_pin")

    # Stage 1 — Automatic One-Way OEI Freewheel Clutch (Y=220, exact 40-40-60 LDU triangle, theta=41.41 deg!):
    # XL Motor 16T (94925 Black @ Z=+120) -> DBG 16T Idler (6542b on friction pin @ X=+26.46, Z=+90) -> Layshaft 16T (94925 LBG @ Z=+60)!
    # Forward drive self-wedges idler into exact 40.0 LDU mesh; if XL Motor stops (OEI), Layshaft driven by ICDS kicks Orange arm outward!
    owc_theta_deg = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096 deg
    owc_theta_rad = math.radians(owc_theta_deg)
    x_idl = 40.0 * math.sin(owc_theta_rad)      # +26.4575 LDU
    z_idl = 120.0 - 40.0 * math.cos(owc_theta_rad)  # Exact +90.0 LDU!
    x_arm = 0.5 * x_idl
    z_arm = 0.5 * (120.0 + z_idl)               # Exact +105.0 LDU!
    R_OWC_ARM = rot_y_mat(-owc_theta_deg)

    m.place_ldu("3705",  BLACK, 0.0, 210.0,     120.0, R_PIN_Y,  custom_shape="xl_out_axle")     # Y=[170..250] clears prgb_gb_pin @ Y=270!
    m.place_ldu("94925", BLACK, 0.0, Y_PRGB_S1, 120.0, R_GEAR_Y, custom_shape="xl_out_16t")      # Engine 16T Drive Gear
    m.place_ldu("32523", ORANGE, x_arm, Y_PRGB_S2, z_arm, R_OWC_ARM, custom_shape="xl_owc_arm")  # Swinging OEI Carrier @ Y=240!
    m.place_ldu("6558",  BLUE,   x_idl, Y_PRGB_S1, z_idl, R_PIN_Y,   custom_shape="xl_owc_idler_pin")  # Y=[190..250] locks arm + 6542b + retainer!
    m.place_ldu("6542b", DBG,    x_idl, Y_PRGB_S1, z_idl, R_GEAR_Y,  custom_shape="xl_owc_idler_16t")  # Freewheeling 16T Idler!
    m.place_ldu("3713",  LBG,    x_idl, Y_PRGB_LO, z_idl, R_GEAR_Y,  custom_shape="xl_owc_idler_bush") # Lower pin retainer @ Y=200 (clears Z=60 & 120!)
    # Mechanical Blue Outward Travel Stop anchored in prgb_lo_bar_rear (X=+40, Z=+120) catching Orange arm cleanly at OEI kick-out!
    m.place_ldu("4519",  BLACK, 40.0, 225.0,     120.0, R_PIN_Y,  custom_shape="xl_owc_stop_axle")
    m.place_ldu("3713",  BLUE,  40.0, Y_PRGB_S2, 120.0, R_GEAR_Y, custom_shape="xl_owc_stop_post")

    # Layshaft (Z=+60): 16T OEI Driven Gear (Y=220) + 8T Reinforced Pinion (Y=240) -> 40T Bull Gear (Z=0) [5.000:1]!
    m.place_ldu("3705",  BLACK, 0.0, 230.0,      60.0, R_PIN_Y,  custom_shape="prgb_lay_axle")
    m.place_ldu("94925", LBG,   0.0, Y_PRGB_S1,  60.0, R_GEAR_Y, custom_shape="prgb_lay_16t")
    m.place_ldu("10928", DBG,   0.0, Y_PRGB_S2,  60.0, R_GEAR_Y, custom_shape="prgb_lay_8t")
    m.place_ldu("3649",  LBG,   0.0, Y_PRGB_S2,   0.0, R_GEAR_Y, custom_shape="mast_bull_40t")

    # Upper PRGB Bearing Carrier along Z (7L @ X=0, Y=260, Z=[0..120]) holding Mast(0), Layshaft(+60), XL(+120)!
    m.place_ldu("32524", LBG,   0.0, Y_SKID,  60.0, R_BEAM_Z_HY, custom_shape="prgb_hi_carrier_z")
    m.place_ldu("32524", DBG,   0.0, Y_DRIVE,  0.0, R_BEAM_X_HY, custom_shape="prgb_hi_tie_0")
    for sx in (-60.0, 60.0):
        m.place_ldu("2780", BLACK, sx, Y_SKID + 10.0, 0.0, R_PIN_Y, custom_shape="prgb_gb_pin")
    m.place_ldu("2780", BLACK, 0.0, Y_SKID + 10.0, 120.0, R_PIN_Y, custom_shape="prgb_gb_pin")

    # 0D. Authentic V-22 ICDS / TAGB Horizontal Wing-Tilt Power Take-Off (Y_ICDS_AX=140, Z=0, exiting -X side!):
    m.place_ldu("32269", LBG,     0.0, Y_ICDS_20T, 0.0, R_GEAR_Y, custom_shape="mast_icds_20t")
    m.place_ldu("32270", YELLOW, -20.0, Y_ICDS_AX, 0.0, R_GEAR_X, custom_shape="icds_out_12t")
    m.place_ldu("3707",  BLACK, -100.0, Y_ICDS_AX, 0.0, R_PIN_X,  custom_shape="icds_out_axle")
    m.place_ldu("3713",  LBG,    -40.0, Y_ICDS_AX, 0.0, R_GEAR_X, custom_shape="icds_out_bush")
    m.place_ldu("3713",  YELLOW,-170.0, Y_ICDS_AX, 0.0, R_GEAR_X, custom_shape="icds_out_stub")
    m.place_ldu("32524", DBG,   -120.0, Y_ICDS_AX, 0.0, R_BEAM_Z_HX, custom_shape="icds_bearing_bar")
    for zb in (-40.0, 40.0):
        m.place_ldu("43093", BLACK, -140.0, 170.0, zb, R_PIN_Y,       custom_shape="icds_pin")
        m.place_ldu("32013", LBG,   -140.0, 140.0, zb, R_32013_DN_HX, custom_shape="icds_hanger")
        m.place_ldu("2780",  BLACK, -130.0, 140.0, zb, R_PIN_X,       custom_shape="icds_pin")

    # Continuous Rotor Mast through Engine Bay & PRGB (6L Y=[20..140] + 6538b @ Y=160 [140..180] + 12L Y=[180..420] UNBROKEN through 200, 40T@240, 260, 280, 320!):
    m.place_ldu("3706",  BLACK, 0.0,  80.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_eng")   # Y=[20..140]
    m.place_ldu("3713",  LBG,   0.0,  60.0, 0.0, R_GEAR_Y, custom_shape="mast_eng_bush")
    m.place_ldu("6538b", BLACK, 0.0, 160.0, 0.0, R_GEAR_Y, custom_shape="mast_prgb_join")  # Y=[140..180] (100% clear of Y=120 20T & Y=200 bar!)
    m.place_ldu("3708",  BLACK, 0.0, 300.0, 0.0, R_PIN_Y,  custom_shape="mast_axle_lo")    # Y=[180..420] UNBROKEN through 40T Bull Gear & lower bearings!

    # ========================================================================
    # 1. Double-Flange Motorized Actuator Cage (N2-M shifted +240 LDU!) + Upper Rotor Mast
    # ========================================================================
    m.next_step("Gabbia PRGB superiore a doppia flangia + Albero Mast continuo su 5 cuscinetti", "PRGB Cage & Mast")

    m.place_ldu("64179", LBG, 0.0, Y_LO_FLG, 0.0, R_ID, custom_shape="prgb_lower_64179")
    m.place_ldu("32316", LBG, 0.0, Y_LO_FLG + 20.0, 0.0, R_BEAM_X_HY, custom_shape="prgb_mast_bearing_lo")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 40.0, Y_LO_FLG + 10.0, 0.0, R_PIN_Y, custom_shape="prgb_pin")

    for s in (-1, 1):
        m.place_ldu("32278", DBG, s * 140.0, Y_SKID, 0.0, R_BEAM_Z_HY, custom_shape="prgb_skid_outer")
        m.place_ldu("41239", LBG, s * 60.0,  Y_SKID, 0.0, R_BEAM_Z_HY, custom_shape="prgb_skid_inner")

    m.place_ldu("32278", DBG, 0.0, Y_DRIVE, -120.0, R_BEAM_X_HY, custom_shape="prgb_tail_bar_A")
    m.place_ldu("32278", DBG, 0.0, Y_DRIVE,  -60.0, R_BEAM_X_HY, custom_shape="prgb_tail_bar_mid")
    m.place_ldu("32278", DBG, 0.0, Y_DRIVE,  120.0, R_BEAM_X_HY, custom_shape="prgb_tail_bar_rear")
    for s in (-1, 1):
        m.place_ldu("32316", DBG, s * 100.0, Y_DRIVE, 60.0, R_BEAM_X_HY, custom_shape="prgb_tail_bar_BC")
        for z_p in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, s * 140.0, Y_SKID + 10.0, z_p, R_PIN_Y, custom_shape="prgb_pin")
        for z_p in (-120.0, 60.0, 120.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_SKID + 10.0, z_p, R_PIN_Y, custom_shape="prgb_pin")
        m.place_ldu("2780", BLACK, s * 40.0, Y_DRIVE + 10.0, -60.0, R_PIN_Y, custom_shape="prgb_pin")

    for y_f in (Y_DECK_LO, Y_DECK_HI):
        m.place_ldu("64179", LBG, 0.0, y_f, 0.0, R_FRAME_H_X, custom_shape="frame_center_64179")
        m.place_ldu("32316", LBG, 0.0, y_f + 20.0, 0.0, R_BEAM_Z_HY, custom_shape="frame_mast_bearing")
        for z_p in (-40.0, 40.0):
            m.place_ldu("2780", BLACK, 0.0, y_f + 10.0, z_p, R_PIN_Y, custom_shape="frame_pin")

    for z_d, tag in ((-140.0, "head_A_f"), (-100.0, "head_A_r"), (80.0, "head_BC_r"), (120.0, "head_rear")):
        m.place_ldu("32278", DBG, 0.0, Y_DECK_LO, z_d, R_BEAM_X_HY, custom_shape=f"prgb_head_bar_{tag}")
    for s in (-1, 1):
        m.place_ldu("32523", DBG, s * 120.0, Y_DECK_LO, 40.0, R_BEAM_X_HY, custom_shape="prgb_head_bar_head_BC_f")

    for s in (-1, 1):
        m.place_ldu("32278", DBG, s * 140.0,  80.0 + DY, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_mid")
        m.place_ldu("32278", DBG, s * 140.0, 160.0 + DY, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_hi")
        m.place_ldu("41239", LBG, s * 60.0,   80.0 + DY, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_inner")
        m.place_ldu("32278", LBG, s * 60.0,  160.0 + DY, 0.0, R_BEAM_Z_HY, custom_shape="frame_rail_hi")
        for z_p in (-140.0, -100.0, 40.0, 80.0):
            m.place_ldu("2780", BLACK, s * 140.0, Y_DECK_LO + 10.0, z_p, R_PIN_Y, custom_shape="frame_pin")
        for z_p in (-100.0, 80.0, 120.0):
            m.place_ldu("2780", BLACK, s * 60.0, Y_DECK_LO + 10.0, z_p, R_PIN_Y, custom_shape="frame_pin")

        for z_c in (-120.0, 120.0):
            m.place_ldu("3708",  BLACK, s * 140.0, 130.0 + E, z_c, R_PIN_Y,  custom_shape="prgb_corner_rod_lo")
            m.place_ldu("6538b", BLACK, s * 140.0, 270.0 + E, z_c, R_GEAR_Y, custom_shape="prgb_corner_join")
            m.place_ldu("3705",  BLACK, s * 140.0, 290.0 + E, z_c, R_PIN_Y,  custom_shape="prgb_corner_rod_hi")
            for y_b in (60.0, 80.0, 100.0, 120.0, 140.0, 160.0, 180.0, 200.0, 300.0):
                m.place_ldu("3713", LBG, s * 140.0, y_b + E, z_c, R_GEAR_Y, custom_shape="prgb_corner_bush")

        for z_i in (-40.0, 40.0):
            m.place_ldu("3706", BLACK, s * 60.0, 110.0 + DY, z_i, R_PIN_Y,  custom_shape="frame_inner_rod")
            m.place_ldu("3713", LBG,   s * 60.0, 100.0 + DY, z_i, R_GEAR_Y, custom_shape="frame_corner_bush")
            m.place_ldu("3713", LBG,   s * 60.0, 140.0 + DY, z_i, R_GEAR_Y, custom_shape="frame_corner_bush")

        m.place_ldu("3708", BLACK, s * 60.0, 130.0 + E, -60.0, R_PIN_Y, custom_shape="prgb_mid_tie_rod")
        for y_b in (60.0, 80.0, 100.0, 120.0, 140.0, 160.0, 180.0, 200.0, 220.0):
            m.place_ldu("3713", LBG, s * 60.0, y_b + E, -60.0, R_GEAR_Y, custom_shape="prgb_mid_tie_bush")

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

    # Continuous Upper Rotor Mast (starts cleanly inside mast_axle_lo @ Y=420 -> reaches Y=876!)
    m.place_ldu("6538b", BLACK, 0.0, 191.0 + E, 0.0, R_GEAR_Y, custom_shape="mast_joiner")   # Y=[411..451] couples mast_axle_lo(420) & mast_axle_mid!
    m.place_ldu("3707",  BLACK, 0.0, 272.0 + E, 0.0, R_PIN_Y,  custom_shape="mast_axle_mid")
    m.place_ldu("6538b", BLACK, 0.0, 353.0 + E, 0.0, R_GEAR_Y, custom_shape="mast_joiner")
    m.place_ldu("32062", BLACK, 0.0, 374.0 + E, 0.0, R_PIN_Y,  custom_shape="mast_axle_sub")
    m.place_ldu("6538b", BLACK, 0.0, 395.0 + E, 0.0, R_GEAR_Y, custom_shape="mast_joiner")
    m.place_ldu("3708",  BLACK, 0.0, 516.0 + E, 0.0, R_PIN_Y,  custom_shape="mast_axle_hi")
    m.place_ldu("3713",  LBG,   0.0, 100.0 + E, 0.0, R_GEAR_Y, custom_shape="mast_bush_lo")
    m.place_ldu("3713",  LBG,   0.0, 260.0 + E, 0.0, R_GEAR_Y, custom_shape="mast_bush_hi")

    # ========================================================================
    # 2. 3x Control+ Large Motors (22169) -> Direct Coaxial 3x 92693c01 + 3x 2739a Pushrods
    # ========================================================================
    m.next_step("3x Motori Control+ Large 22169 coassiali -> 3x 92693c01 + 3 bielle 2739a", "Motors & Actuators")

    motor_specs = [
        ("A",    0.0, -120.0, (-40.0,   40.0), (-140.0, -100.0)),
        ("B", -100.0,   60.0, (-140.0, -60.0), (  40.0,   80.0)),
        ("C",  100.0,   60.0, (  60.0, 140.0), (  40.0,   80.0)),
    ]
    for tag, mx, mz, side_xs, side_zs in motor_specs:
        m.place_ldu("22169", DBG, mx, Y_MOT, mz, R_MOT_UP_X3, custom_shape=f"motor_{tag}_22169")
        m.place_ldu("32073", BLACK, mx, 240.0 + E, mz, R_PIN_Y,  custom_shape=f"motor_{tag}_direct_axle")
        m.place_ldu("6538b", BLACK, mx, 290.0 + E, mz, R_GEAR_Y, custom_shape=f"act_{tag}_drive_join")
        for zp in side_zs:
            m.place_ldu("2780", BLACK, mx, 210.0 + E, zp, R_PIN_Y, custom_shape=f"motor_{tag}_head_pin")
        for dx_b in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, mx + dx_b, 50.0 + E, mz, R_PIN_Y, custom_shape=f"motor_{tag}_tail_pin")
        for sx_c in side_xs:
            sign_in = 1.0 if sx_c < mx else -1.0
            for sz_c in side_zs:
                m.place_ldu("40490", LBG,   sx_c, 120.0 + E, sz_c, R_BEAM_Y_HX, custom_shape=f"motor_{tag}_clamp_col")
                m.place_ldu("2780",  BLACK, sx_c + sign_in * 10.0, 200.0 + E, sz_c, R_PIN_X, custom_shape=f"motor_{tag}_side_pin")
                m.place_ldu("2780",  BLACK, sx_c + sign_in * 10.0,  60.0 + E, sz_c, R_PIN_X, custom_shape=f"motor_{tag}_side_pin")
        for sz_c in side_zs:
            m.place_ldu("32073", BLACK, mx, Y_DRIVE, sz_c, R_PIN_X, custom_shape=f"motor_{tag}_tail_tie_axle")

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
    m.next_step("Ralla fissa 60T (18939) in collare 64179 + culla Pitch Blue + 3 attacchi sferici P-S-S", "Fixed Swashplate")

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
    # 5. Rotating Swashplate: 18938 (60T Top) + Yellow 64179 + 3x 120-deg Turrets + Orange R-R-S Scissor
    # ========================================================================
    m.next_step("Ralla rotante 60T (18938) in collare Yellow + 3 torrette 120 deg + Forbice Rotante R-R-S Orange", "Rotating Swashplate")

    m.place_ldu("18938", BLACK,  0.0, Y_SW_BALL, 0.0, R_ID,        custom_shape="sw_rot_18938")
    m.place_ldu("64179", YELLOW, 0.0, Y_SW_ROT,  0.0, R_FRAME_H_X, custom_shape="sw_rot_collar")
    for s in (-1, 1):
        for z_p in (-20.0, 0.0, 20.0):
            if s == -1 and z_p == -20.0:
                continue
            m.place_ldu("2780", BLACK, s * 50.0, Y_SW_ROT, z_p, R_PIN_X, custom_shape="sw_rot_pin")

    for sx in (-20.0, 20.0):
        m.place_ldu("32316", YELLOW, sx,  540.0 + E,  -80.0, R_BEAM_Z_HY, custom_shape="sw_rot_turret_0")
        m.place_ldu("2780",  BLACK,  sx,  530.0 + E,  -40.0, R_PIN_Y,     custom_shape="sw_rot_pin")
        m.place_ldu("2780",  BLACK,  sx,  550.0 + E, -100.0, R_PIN_Y,     custom_shape="sw_rot_pin")
    m.place_ldu("32523", YELLOW, 0.0, 560.0 + E, -100.0, R_BEAM_X_HY,   custom_shape="sw_rot_turret_0")
    m.place_ldu("43093", BLACK,  0.0, 570.0 + E, -100.0, R_PIN_Y,       custom_shape="sw_rot_pin")
    m.place_ldu("32013", LBG,    0.0, Y_PL_BOT,  -100.0, R_32013_UP_HZ, custom_shape="sw_rot_turret_0")
    m.place_ldu("6628",  RED,    0.0, Y_PL_BOT,  -110.0, R_TOWBALL_MZ,  custom_shape="sw_rot_pitch_ball_0")
    for s, k_idx, r_tb in ((1, 1, R_TOWBALL_PX), (-1, 2, R_TOWBALL_MX)):
        for rx in (40.0, 60.0):
            m.place_ldu("32523", YELLOW, s * rx, 540.0 + E, 60.0, R_BEAM_Z_HY, custom_shape=f"sw_rot_turret_{k_idx}")
            m.place_ldu("2780",  BLACK,  s * rx, 530.0 + E, 40.0, R_PIN_Y,     custom_shape="sw_rot_pin")
            m.place_ldu("2780",  BLACK,  s * rx, 550.0 + E, 60.0, R_PIN_Y,     custom_shape="sw_rot_pin")
        m.place_ldu("32523", YELLOW, s * 60.0, 560.0 + E, 60.0, R_BEAM_X_HY,   custom_shape=f"sw_rot_turret_{k_idx}")
        m.place_ldu("43093", BLACK,  s * 80.0, 570.0 + E, 60.0, R_PIN_Y,       custom_shape="sw_rot_pin")
        m.place_ldu("32013", LBG,    s * 80.0, Y_PL_BOT,  60.0, R_32013_UP_HX, custom_shape=f"sw_rot_turret_{k_idx}")
        m.place_ldu("6628",  RED,    s * 90.0, Y_PL_BOT,  60.0, r_tb,          custom_shape=f"sw_rot_pitch_ball_{k_idx}")

    m.place_ldu("3705",   BLACK, -65.0, Y_SW_ROT, -20.0, R_PIN_X,         custom_shape="sw_rot_scissor_axle")
    m.place_ldu("32123b", LBG,   -25.0, Y_SW_ROT, -20.0, R_GEAR_X,        custom_shape="sw_rot_scissor_bush")
    m.place_ldu("32474",  RED,  -100.0, Y_SW_ROT, -20.0, R_32474_OPEN_PX, custom_shape="sw_rot_scissor_ball")

    m.place_ldu("6536",   BLACK, 0.0, Y_SCISSOR,        0.0, R_6536_MAST_MX, custom_shape="scissor_mast_hub")
    m.place_ldu("32123b", LBG,   0.0, Y_SCISSOR - 15.0, 0.0, R_GEAR_Y,       custom_shape="scissor_mast_bush")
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
    sx, sy, sz, r_sock = socket_32174_from_ball((p_sc_ball[0], p_sc_ball[1], Z_SC), (sx_mid, sy_mid, Z_SC), (0.0, 0.0, 1.0))
    m.place_ldu("32174", ORANGE, sx, sy, sz, r_sock, custom_shape="scissor_arm_lo_socket")

    # ========================================================================
    # 6. V-22 Rotor Head: CV Joint (52730/52731) + 120-deg Yoke (44374 + 6x 22961) + 3x 32140 + 3x 65422 + 3x 32293
    # ========================================================================
    m.next_step("Testa Rotore V-22: Giunto CV 52730/52731 + Yoke 120 deg + 3x Pale 65422 + 3x Pitch Links 32293", "Rotor Yoke & Blades")

    L_PL         = 160.0
    R_HORN_BALL  = 100.0
    L_HORN       = 60.0
    PHI_BASE_DEG = 180.0 - math.degrees(math.atan2(L_HORN, R_HORN_BALL))
    cb0, sb0     = math.cos(math.radians(PHI_BASE_DEG)), math.sin(math.radians(PHI_BASE_DEG))

    m.place_ldu("6538b", BLACK, 0.0, 650.0 + E, 0.0, R_GEAR_Y, custom_shape="mast_cv_joiner")
    m.place_ldu("4519",  BLACK, 0.0, 685.0 + E, 0.0, R_PIN_Y,  custom_shape="mast_cv_stub")
    R_CV_MALE_UP = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    m.place_ldu("52731", LBG,   0.0, Y_HUB, 0.0, R_CV_MALE_UP, custom_shape="mast_cv_male_52731")

    R_CV_BELL_UP = orient_axes((cb0, 0.0, -sb0), (sb0, 0.0, cb0), (0.0, 1.0, 0.0))
    m.place_ldu("52730", DBG,   0.0, Y_HUB, 0.0, R_CV_BELL_UP, custom_shape="yoke_cv_female_52730")

    R_YOKE_STAR = orient_axes((cb0, 0.0, -sb0), (0.0, 1.0, 0.0), (sb0, 0.0, cb0))
    m.place_ldu("44374", LBG,   0.0, Y_YOKE_STAR, 0.0, R_YOKE_STAR, custom_shape="yoke_star_44374")

    sw_pl_balls = [
        (   0.0, Y_PL_BOT, -120.0),
        ( 100.0, Y_PL_BOT,   60.0),
        (-100.0, Y_PL_BOT,   60.0),
    ]
    blade_theta0_deg: List[float] = []

    def _p3(r_pos: float, v_pos: float, w_off: float, u_vec, v_vec, w_vec):
        return (
            r_pos * u_vec[0] + v_pos * v_vec[0] + w_off * w_vec[0],
            Y_BLADE + r_pos * u_vec[1] + v_pos * v_vec[1] + w_off * w_vec[1],
            r_pos * u_vec[2] + v_pos * v_vec[2] + w_off * w_vec[2],
        )

    for k in range(3):
        if k == 0:
            lx_a, lz_a = 0.0, 1.0
        elif k == 1:
            lx_a, lz_a = -math.sqrt(3.0) * 0.5, -0.5
        else:
            lx_a, lz_a =  math.sqrt(3.0) * 0.5, -0.5
        ux = cb0 * lx_a + sb0 * lz_a
        uz = -sb0 * lx_a + cb0 * lz_a
        vx, vz = uz, -ux
        u_ld = (ux, 0.0, uz)
        v_ld = (vx, 0.0, vz)
        w_ld = (0.0, -1.0, 0.0)

        R_YARM = orient_axes(v_ld, (0.0, 1.0, 0.0), u_ld)
        m.place_ldu("32523", DBG,   40.0 * ux, Y_YOKE_ARM, 40.0 * uz, R_YARM,  custom_shape=f"yoke_arm_{k}")
        m.place_ldu("2780",  BLACK, 20.0 * ux, Y_YOKE_ARM - 10.0, 20.0 * uz, R_PIN_Y, custom_shape=f"yoke_pin_{k}")

        R_BEAR = orient_axes((0.0, 1.0, 0.0), u_ld, v_ld)
        m.place_ldu("22961", LBG, 40.0 * ux, Y_BLADE, 40.0 * uz, R_BEAR, custom_shape=f"yoke_bearing_{k}_in")
        m.place_ldu("22961", LBG, 60.0 * ux, Y_BLADE, 60.0 * uz, R_BEAR, custom_shape=f"yoke_bearing_{k}_out")

        p_sw = sw_pl_balls[k]
        dx_s = p_sw[0] - R_HORN_BALL * ux
        dy_s = p_sw[1] - Y_BLADE
        dz_s = p_sw[2] - R_HORN_BALL * uz
        a_coef = 2.0 * L_HORN * (dx_s * vx + dz_s * vz)
        b_coef = 2.0 * L_HORN * dy_s
        rhs    = (dx_s * dx_s + dy_s * dy_s + dz_s * dz_s) + L_HORN * L_HORN - L_PL * L_PL
        amp = math.hypot(a_coef, b_coef)
        phi_eq = math.atan2(b_coef, a_coef)
        d_ang = math.acos(max(-1.0, min(1.0, rhs / amp)))
        def _wrap(a):
            return (a + math.pi) % (2.0 * math.pi) - math.pi
        c1, c2 = _wrap(phi_eq + d_ang), _wrap(phi_eq - d_ang)
        theta = c1 if abs(c1 - (-0.35)) < abs(c2 - (-0.35)) else c2
        blade_theta0_deg.append(round(math.degrees(theta), 4))

        ct, st = math.cos(theta), math.sin(theta)
        u_up  = (ux, 0.0, uz)
        vp_up = (ct * vx, st, ct * vz)
        wp_up = (-st * vx, ct, -st * vz)
        u_b  = (u_up[0],  -u_up[1],  u_up[2])
        vp_b = (vp_up[0], -vp_up[1], vp_up[2])
        wp_b = (wp_up[0], -wp_up[1], wp_up[2])

        tag_b = f"blade_{k}"
        R_AX_U       = orient_axes(u_b, wp_b, vp_b)
        R_BUSH_U     = orient_axes(wp_b, vp_b, u_b)
        R_BUSH_LEVEL = orient_axes(w_ld, v_ld, u_ld)
        p_sp = _p3(100.0, 0.0, 0.0, u_up, vp_up, wp_up)
        m.place_ldu("3707",   BLACK,  p_sp[0],  p_sp[1],  p_sp[2],  R_AX_U,       custom_shape=f"{tag_b}_spindle")
        p_ret = _p3(25.0, 0.0, 0.0, u_up, vp_up, wp_up)
        m.place_ldu("32123b", YELLOW, p_ret[0], p_ret[1], p_ret[2], R_BUSH_LEVEL, custom_shape=f"{tag_b}_ret_bush")

        R_HORN_32140 = orient_axes(wp_b, (-u_b[0], -u_b[1], -u_b[2]), vp_b)
        p_h = _p3(80.0, 0.0, 0.0, u_up, vp_up, wp_up)
        m.place_ldu("32140", RED, p_h[0], p_h[1], p_h[2], R_HORN_32140, custom_shape=f"{tag_b}_pitch_horn")
        R_TB_OUT = orient_axes((-u_b[0], -u_b[1], -u_b[2]), wp_b, (-vp_b[0], -vp_b[1], -vp_b[2]))
        p_tb = _p3(90.0, L_HORN, 0.0, u_up, vp_up, wp_up)
        m.place_ldu("6628", LBG, p_tb[0], p_tb[1], p_tb[2], R_TB_OUT, custom_shape=f"{tag_b}_horn_ball")

        R_GRIP_6536 = orient_axes(u_b, (-vp_b[0], -vp_b[1], -vp_b[2]), wp_b)
        R_PIN_WP    = orient_axes(wp_b, vp_b, u_b)
        for r_g in (110.0, 130.0, 150.0):
            pg = _p3(r_g, 0.0, 0.0, u_up, vp_up, wp_up)
            m.place_ldu("6536", BLACK, pg[0], pg[1], pg[2], R_GRIP_6536, custom_shape=f"{tag_b}_grip")
            pp = _p3(r_g, -20.0, 10.0, u_up, vp_up, wp_up)
            m.place_ldu("2780", BLACK, pp[0], pp[1], pp[2], R_PIN_WP, custom_shape=f"{tag_b}_grip_pin")
        p_cap = _p3(170.0, 0.0, 0.0, u_up, vp_up, wp_up)
        m.place_ldu("3713", LBG, p_cap[0], p_cap[1], p_cap[2], R_BUSH_U, custom_shape=f"{tag_b}_tip_bush")

        R_BLADE_65422 = orient_axes((-vp_b[0], -vp_b[1], -vp_b[2]), (-u_b[0], -u_b[1], -u_b[2]), wp_b)
        p_bl = _p3(130.0, -20.0, 20.0, u_up, vp_up, wp_up)
        m.place_ldu("65422", BLACK, p_bl[0], p_bl[1], p_bl[2], R_BLADE_65422, custom_shape=f"{tag_b}_airfoil_65422")

        p_hb = _p3(R_HORN_BALL, L_HORN, 0.0, u_up, vp_up, wp_up)
        ez_pl = _vec_norm((p_hb[0] - p_sw[0], -(p_hb[1] - p_sw[1]), p_hb[2] - p_sw[2]))
        inward_ld = _vec_norm((-p_sw[0], 0.0, -p_sw[2]))
        ex_pl = _vec_norm(_cross(inward_ld, ez_pl))
        ey_pl = _vec_norm(_cross(ez_pl, ex_pl))
        R_PL  = orient_axes(ex_pl, ey_pl, ez_pl)
        m.place_ldu("32293", RED, p_sw[0], p_sw[1], p_sw[2], R_PL, custom_shape=f"pitch_link_{k}")

    # ========================================================================
    # 7. V-22 Parabolic Bullet Rotor Spinner (mounted rigidly on Yoke axle -> spins & tilts with CV Gimbal!)
    # ========================================================================
    m.next_step("Spinner Ogivale V-22 (4032a + 44375b Dish 6x6 + 3943b Cone 4x4x2 + 3942c Cone 2x2x2)", "Rotor Spinner")

    # 6538b joiner couples top of 52730 integrated axle (Y=1029.5) to vertical 3705 4L spinner shaft (Y=[1045..1125]):
    # (6538b centered at Y=1030 -> Y=[1010..1050], clears yoke_arm @ Y=1000 & blade ret_bush @ r=25!)
    # Authentic V-22 Osprey Blunt Ovoid Dome Spinner (smooth continuous silhouette, NO pointed tip, NO double saucer step!):
    # 4032a (2x2 axle collar) + 44375b (Dish 6x6 DBG, r=60) + 6222 (Round 4x4 DBG, r=40) + 86500 (Smooth Dome 4x4 Black, r=40)!
    m.place_ldu("6538b",  DBG,   0.0, 1030.0, 0.0, R_GEAR_Y, custom_shape="yoke_spinner_join")
    m.place_ldu("3705",   BLACK, 0.0, 1085.0, 0.0, R_PIN_Y,  custom_shape="yoke_spinner_axle")   # Y=[1045..1125]
    m.place_ldu("4032a",  DBG,   0.0, 1058.0, 0.0, R_ID,     custom_shape="yoke_spinner_plate")  # Y=[1050..1058]
    m.place_ldu("44375b", DBG,   0.0, 1074.0, 0.0, R_ID,     custom_shape="yoke_spinner_dish6")  # Y=[1058..1074], r=60 skirt!
    m.place_ldu("6222",   DBG,   0.0, 1098.0, 0.0, R_ID,     custom_shape="yoke_spinner_cyl4")   # Y=[1074..1098], cylindrical body r=40!
    m.place_ldu("86500",  BLACK, 0.0, 1098.0, 0.0, R_ID,     custom_shape="yoke_spinner_dome4")  # Y=[1098..1138], blunt smooth hemisphere cap!

    # ========================================================================
    # 8. Aerodynamic Nacelle Fairing — Left Shell (-X, removable cutaway!) & Right Shell (+X, removable cutaway!)
    # ========================================================================
    for side_sign, sec_name, tag_s, r_front_c, r_rear_c, r_fpanel in (
        (-1, "Fairing Left",  "fair_L", R_CPANEL_FL, R_CPANEL_RL, R_FPANEL_LX),
        ( 1, "Fairing Right", "fair_R", R_CPANEL_FR, R_CPANEL_RR, R_FPANEL_RX),
    ):
        m.next_step(f"Carenatura Aerodinamica {'Lato SX' if side_sign < 0 else 'Lato DX'} (62531 + 24119 + 64782 + 71709)", sec_name)
        xs = side_sign * 180.0

        # A. 4 Rigid Fairing Mounting Brackets per Side at Z = -80 & +20 (100% free on PRGB outer Z-rails!):
        bracket_specs = [
            ( 20.0, -10.0, (-80.0, 20.0)),  # Pins DOWN into eng_skid_outer (Y=0)
            (240.0,  10.0, (-80.0, 20.0)),  # Pins UP into prgb_skid_outer (Y=260)
            (460.0,  10.0, (-80.0, 20.0)),  # Pins UP into frame_rail_mid (Y=480)
            (580.0, -10.0, (-80.0, 20.0)),  # Pins DOWN into frame_rail_hi (Y=560)
        ]
        for y_st, dy_p, z_list in bracket_specs:
            for z_st in z_list:
                m.place_ldu("32523", DBG if y_st < 250 else LBG, side_sign * 140.0, y_st, z_st, R_BEAM_X_HY, custom_shape=f"{tag_s}_bracket")
                m.place_ldu("2780",  BLACK, side_sign * 140.0, y_st + dy_p, z_st, R_PIN_Y, custom_shape=f"{tag_s}_pin")

        # B. 4 Horizontal Inner Subframe Z-Rails at X = ±160 (13L 41239, Z=[-129..+129], flush behind X=±180 skin!):
        for y_r, dy_b in ((40.0, -10.0), (220.0, 10.0), (480.0, -10.0), (560.0, 10.0)):
            m.place_ldu("41239", DBG if y_r < 250 else LBG, side_sign * 160.0, y_r, 0.0, R_BEAM_Z_HY, custom_shape=f"{tag_s}_rail_z")
            for z_st in (-80.0, 20.0):
                m.place_ldu("2780", BLACK, side_sign * 160.0, y_r + dy_b, z_st, R_PIN_Y, custom_shape=f"{tag_s}_pin")

        # C. 6x Curved Corner Panels per Side (ZERO vertical gap: Lo Y=[30..250], Mid Y=[250..470], Hi Y=[470..610]!):
        m.place_ldu("62531", DBG, xs, 140.0, -140.0, r_front_c, custom_shape=f"{tag_s}_cpanel_f_lo")
        m.place_ldu("62531", DBG, xs, 140.0,  140.0, r_rear_c,  custom_shape=f"{tag_s}_cpanel_r_lo")
        m.place_ldu("62531", LBG, xs, 360.0, -140.0, r_front_c, custom_shape=f"{tag_s}_cpanel_f_mid")
        m.place_ldu("62531", LBG, xs, 360.0,  140.0, r_rear_c,  custom_shape=f"{tag_s}_cpanel_r_mid")
        m.place_ldu("24119", LBG, xs, 540.0, -140.0, r_front_c, custom_shape=f"{tag_s}_cpanel_f_hi")
        m.place_ldu("24119", LBG, xs, 540.0,  140.0, r_rear_c,  custom_shape=f"{tag_s}_cpanel_r_hi")

        # D. Zero-Gap Smooth-Outward Side Flank Tiling (Z=[-130..-30] 64782 + [-30..+30] 3-stud center band + [+30..+130] 64782!):
        for y_fl, col_fl, tier_tag in ((140.0, DBG, "lo"), (360.0, LBG, "mid")):
            for z_sgn in (-1, 1):
                m.place_ldu("64782", col_fl, xs, y_fl, z_sgn * 80.0, r_fpanel, custom_shape=f"{tag_s}_fpanel_{tier_tag}")
                m.place_ldu("32525", col_fl, xs, y_fl, z_sgn * 20.0, R_BEAM_Y_HX, custom_shape=f"{tag_s}_band_{tier_tag}")
                for dy_p in (-20.0, 60.0):
                    m.place_ldu("2780", BLACK, xs, y_fl + dy_p, z_sgn * 130.0, R_PIN_Z, custom_shape=f"{tag_s}_lock_pin")
                    m.place_ldu("2780", BLACK, xs, y_fl + dy_p, z_sgn *  30.0, R_PIN_Z, custom_shape=f"{tag_s}_seam_pin")
            if side_sign < 0 and tier_tag == "lo":
                # Open circular ICDS Wing-Tilt Shaft port at (-180, Y=140, Z=0) framed top/bottom by Orange 5L stripes!
                m.place_ldu("32316", ORANGE, xs,  80.0, 0.0, R_BEAM_Y_HZ, custom_shape=f"{tag_s}_orange_lo_bot")
                m.place_ldu("32316", ORANGE, xs, 200.0, 0.0, R_BEAM_Y_HZ, custom_shape=f"{tag_s}_orange_lo_top")
            else:
                m.place_ldu("32525", ORANGE, xs, y_fl, 0.0, R_BEAM_Y_HZ, custom_shape=f"{tag_s}_orange_{tier_tag}")

        # Upper Shoulder Tier (Y=540, Y=[470..610]): 4x 71709 (3x7 DBG) + Center 7L Orange Stripe -> ZERO GAP across [-130..+130]!
        for z_sgn in (-1, 1):
            m.place_ldu("71709", DBG, xs, 540.0, z_sgn * 100.0, r_fpanel, custom_shape=f"{tag_s}_fpanel_hi_out")
            m.place_ldu("71709", DBG, xs, 540.0, z_sgn *  40.0, r_fpanel, custom_shape=f"{tag_s}_fpanel_hi_in")
            m.place_ldu("2780", BLACK, xs, 540.0, z_sgn * 130.0, R_PIN_Z, custom_shape=f"{tag_s}_lock_pin")
            m.place_ldu("2780", BLACK, xs, 540.0, z_sgn *  70.0, R_PIN_Z, custom_shape=f"{tag_s}_lock_pin")
        m.place_ldu("32524", ORANGE, xs, 540.0, 0.0, R_BEAM_Y_HZ, custom_shape=f"{tag_s}_orange_stripe")
        m.place_ldu("6558",  BLUE,   xs, 540.0, 0.0, R_PIN_Z,     custom_shape=f"{tag_s}_lock_pin")

        # E. Real Perpendicular Skin Clips (43093 + 32013 + 2780) locking X=±160 Z-rails into X=±180 vertical skin band at Z=-20!
        for y_rail, dy_pin, y_clip, r_clip in (
            ( 40.0,  10.0,  80.0, R_32013_UP_HX),
            (220.0, -10.0, 180.0, R_32013_DN_HX),
            (480.0, -10.0, 440.0, R_32013_DN_HX),
        ):
            m.place_ldu("43093", BLACK, side_sign * 160.0, y_rail + dy_pin, -20.0, R_PIN_Y, custom_shape=f"{tag_s}_clip_pin")
            m.place_ldu("32013", LBG,   side_sign * 160.0, y_clip,          -20.0, r_clip,  custom_shape=f"{tag_s}_skin_clip")
            m.place_ldu("2780",  BLACK, side_sign * 170.0, y_clip,          -20.0, R_PIN_X, custom_shape=f"{tag_s}_clip_pin")

    # ========================================================================
    # 9. Front Intake Cowling & Rear Engine Spine / Exhaust Shroud (removable cutaway!)
    # ========================================================================
    m.next_step("Cofano Fronte-Retro: Presa d'Aria AE1107C, Ugello Scarico e Dorsale Nacella", "Fairing Front/Rear")

    # 9A. FRONT COWLING (Z = -180, smooth face -Z outward via R_FPANEL_FZ!):
    m.place_ldu("32278", BLACK, 0.0,  20.0, -180.0, R_BEAM_X_HY, custom_shape="front_intake_lip_lo")
    m.place_ldu("32278", BLACK, 0.0, 240.0, -180.0, R_BEAM_X_HY, custom_shape="front_intake_lip_hi")
    for s in (-1, 1):
        # Outer intake cheeks flush with 62531 corners (X=[±90..±150], Y=[60..200]), leaving wide 9-stud V-22 chin air intake!
        m.place_ldu("71709", DBG,   s * 120.0, 130.0, -180.0, R_FPANEL_FZ, custom_shape="front_intake_cheek")
        m.place_ldu("6558",  BLUE,  s * 120.0,  50.0, -180.0, R_PIN_Y,     custom_shape="front_cheek_pin")
        m.place_ldu("6558",  BLUE,  s * 120.0, 210.0, -180.0, R_PIN_Y,     custom_shape="front_cheek_pin")
        # Twin vertical Black intake splitter vanes (40490 9L at X=±50, pinned cleanly into 71709 cheeks via 6558!)
        m.place_ldu("40490", BLACK, s *  50.0, 130.0, -180.0, R_BEAM_Y_HX, custom_shape="front_intake_vane")
        m.place_ldu("6558",  BLUE,  s *  70.0, 130.0, -180.0, R_PIN_X,     custom_shape="front_vane_pin")
        # Tie front intake lips (Z=-180) back to PRGB front bars (Z=-120) at Y=40 & Y=220 via 5L 32316:
        m.place_ldu("32316", DBG,   s * 100.0,  40.0, -140.0, R_BEAM_Z_HY, custom_shape="front_tie_lo")
        m.place_ldu("2780",  BLACK, s * 100.0,  30.0, -120.0, R_PIN_Y,     custom_shape="front_pin")
        m.place_ldu("2780",  BLACK, s * 100.0,  30.0, -180.0, R_PIN_Y,     custom_shape="front_pin")
        m.place_ldu("32316", DBG,   s * 100.0, 220.0, -140.0, R_BEAM_Z_HY, custom_shape="front_tie_mid")
        m.place_ldu("2780",  BLACK, s * 100.0, 210.0, -120.0, R_PIN_Y,     custom_shape="front_pin")
        m.place_ldu("2780",  BLACK, s * 100.0, 230.0, -180.0, R_PIN_Y,     custom_shape="front_pin")
        m.place_ldu("2780",  BLACK, s * 150.0,  80.0, -180.0, R_PIN_X,     custom_shape="front_corner_pin")
        m.place_ldu("2780",  BLACK, s * 150.0, 180.0, -180.0, R_PIN_X,     custom_shape="front_corner_pin")

    # Mid Front Actuator-Bay Cowling (Y=360, Y=[250..470], Z=-180): 3x 64782 (LBG/DBG/LBG) -> ZERO GAP across [-150..+150]!
    m.place_ldu("64782", DBG, 0.0, 360.0, -180.0, R_FPANEL_FZ, custom_shape="front_panel_mid_ctr")
    for s in (-1, 1):
        m.place_ldu("64782", LBG,   s * 100.0, 360.0, -180.0, R_FPANEL_FZ, custom_shape="front_panel_mid")
        for y_lp in (300.0, 420.0):
            m.place_ldu("2780", BLACK, s * 150.0, y_lp, -180.0, R_PIN_X, custom_shape="front_lock_pin")
            m.place_ldu("2780", BLACK, s *  50.0, y_lp, -180.0, R_PIN_X, custom_shape="front_seam_pin")
        # Upper Front Shoulders (Y=540, Y=[470..610], X=[±90..±150]) flush with 24119 corners & clearing act_A at X=[-90..+90]!
        m.place_ldu("71709", DBG,   s * 120.0, 540.0, -180.0, R_FPANEL_FZ, custom_shape="front_shoulder_hi")
        m.place_ldu("2780",  BLACK, s * 150.0, 540.0, -180.0, R_PIN_X,     custom_shape="front_lock_pin")
        # Short 3L 32523 front ties (Z=[-169..-111] flush behind 64782 @ Z=-170!) at Y=260 & Y=480:
        m.place_ldu("32523", LBG,   s * 100.0, 260.0, -140.0, R_BEAM_Z_HY, custom_shape="front_tie_hi1")
        m.place_ldu("2780",  BLACK, s * 100.0, 270.0, -120.0, R_PIN_Y,     custom_shape="front_pin")
        m.place_ldu("32523", LBG,   s * 100.0, 480.0, -140.0, R_BEAM_Z_HY, custom_shape="front_tie_hi2")
        m.place_ldu("2780",  BLACK, s * 100.0, 470.0, -120.0, R_PIN_Y,     custom_shape="front_pin")

    # 9B. REAR ENGINE SPINE & TAIL EXHAUST SHROUD (Z = +180, smooth face +Z outward via R_FPANEL_RZ!):
    m.place_ldu("32278", BLACK, 0.0, 20.0, 180.0, R_BEAM_X_HY, custom_shape="rear_exhaust_lip_lo")
    m.place_ldu("64782", DBG,   0.0, 140.0, 180.0, R_FPANEL_RZ, custom_shape="rear_panel_lo_ctr")
    m.place_ldu("64782", DBG,   0.0, 360.0, 180.0, R_FPANEL_RZ, custom_shape="rear_panel_mid_ctr")
    for s in (-1, 1):
        m.place_ldu("64782", DBG,   s * 100.0, 140.0, 180.0, R_FPANEL_RZ, custom_shape="rear_panel_lo")
        m.place_ldu("64782", LBG,   s * 100.0, 360.0, 180.0, R_FPANEL_RZ, custom_shape="rear_panel_mid")
        for y_lp in (80.0, 200.0, 300.0, 420.0):
            m.place_ldu("2780", BLACK, s * 150.0, y_lp, 180.0, R_PIN_X, custom_shape="rear_lock_pin")
            m.place_ldu("2780", BLACK, s *  50.0, y_lp, 180.0, R_PIN_X, custom_shape="rear_seam_pin")
        # Upper Rear Shoulders (Y=540, Y=[470..610], X=[±90..±150]) flush with 24119 corners & leaving open arch for Green Anti-Rotation Scissor!
        m.place_ldu("71709", DBG,   s * 120.0, 540.0, 180.0, R_FPANEL_RZ, custom_shape="rear_shoulder_hi")
        m.place_ldu("2780",  BLACK, s * 150.0, 540.0, 180.0, R_PIN_X,     custom_shape="rear_lock_pin")
        # Short 3L 32523 rear ties (Z=[+111..+169] flush behind 64782 @ Z=+170!) at Y=40, 220, 260, 480:
        for y_rt, dy_rt in ((40.0, -10.0), (220.0, -10.0), (260.0, 10.0), (480.0, -10.0)):
            m.place_ldu("32523", DBG if y_rt < 250 else LBG, s * 100.0, y_rt, 140.0, R_BEAM_Z_HY, custom_shape="rear_tie")
            m.place_ldu("2780",  BLACK, s * 100.0, y_rt + dy_rt, 120.0, R_PIN_Y, custom_shape="rear_pin")

    # ========================================================================
    # 10. Aerodynamic Rotor Controls Shroud (Swashplate 60T + Pitch-Link Collar + Tapered Neck, removable cutaway!)
    # ========================================================================
    m.next_step("Copertura Aerodinamica Comandi Rotore (Collare Swashplate 60T + Blister Forbice + Rastrematura)", "Controls Shroud")

    # Vertical corner shroud columns (4x 62531 LBG @ Y=720 -> Y=[610..830], flush on top of 24119 corners @ Y=610!)
    # Plus smooth side flanks (4x 64782 LBG @ X=±180, Z=±80), front shield (3x 64782 LBG/DBG/LBG @ Z=-180),
    # rear split panels (2x 64782 LBG @ Z=+180, X=±100) + rear anti-rotation blister (64782 DBG @ Z=+220) clearing Green scissor!
    for side_sign, r_fc, r_rc, r_fp in (
        (-1, R_CPANEL_FL, R_CPANEL_RL, R_FPANEL_LX),
        ( 1, R_CPANEL_FR, R_CPANEL_RR, R_FPANEL_RX),
    ):
        xs = side_sign * 180.0
        m.place_ldu("62531", LBG, xs, 720.0, -140.0, r_fc, custom_shape="shroud_cpanel_f")
        m.place_ldu("62531", LBG, xs, 720.0,  140.0, r_rc, custom_shape="shroud_cpanel_r")
        for z_sgn in (-1, 1):
            m.place_ldu("64782", LBG, xs, 720.0, z_sgn * 80.0, r_fp, custom_shape="shroud_fpanel_side")
            m.place_ldu("32525", LBG, xs, 720.0, z_sgn * 20.0, R_BEAM_Y_HX, custom_shape="shroud_band_side")
            for y_sp in (660.0, 780.0):
                m.place_ldu("2780", BLACK, xs, y_sp, z_sgn * 130.0, R_PIN_Z, custom_shape="shroud_pin")
                m.place_ldu("2780", BLACK, xs, y_sp, z_sgn *  30.0, R_PIN_Z, custom_shape="shroud_pin")
        m.place_ldu("32525", ORANGE, xs, 720.0, 0.0, R_BEAM_Y_HZ, custom_shape="shroud_orange_stripe")
        # Vertical splice pins locking shroud_fpanel_side (Y=610..830) directly onto fairing upper shoulder (Y=470..610)!
        for z_sp in (-100.0, 100.0):
            m.place_ldu("2780", BLACK, xs, 610.0, z_sp, R_PIN_Y, custom_shape="shroud_splice_pin")

    # Front Controls Cowling (Z = -180, Y = 720 -> Y=[610..830])
    m.place_ldu("64782", DBG, 0.0, 720.0, -180.0, R_FPANEL_FZ, custom_shape="shroud_front_ctr")
    for s in (-1, 1):
        m.place_ldu("64782", LBG, s * 100.0, 720.0, -180.0, R_FPANEL_FZ, custom_shape="shroud_front_side")
        for y_lp in (660.0, 780.0):
            m.place_ldu("2780", BLACK, s * 150.0, y_lp, -180.0, R_PIN_X, custom_shape="shroud_pin")
            m.place_ldu("2780", BLACK, s *  50.0, y_lp, -180.0, R_PIN_X, custom_shape="shroud_pin")
        # Rear Split Cowling (Z = +180, X = ±100) + Rear Anti-Rotation Scissor Blister (Z = +260, X = 0) with flush 71709 side cheeks!
        m.place_ldu("64782", LBG, s * 100.0, 720.0, 180.0, R_FPANEL_RZ, custom_shape="shroud_rear_side")
        m.place_ldu("71709", DBG, s *  60.0, 720.0, 220.0, R_FPANEL_RX if s > 0 else R_FPANEL_LX, custom_shape="shroud_blister_cheek")
        for y_lp in (660.0, 780.0):
            m.place_ldu("2780", BLACK, s * 150.0, y_lp, 180.0, R_PIN_X, custom_shape="shroud_pin")
            m.place_ldu("2780", BLACK, s *  60.0, y_lp, 190.0, R_PIN_Z, custom_shape="shroud_pin")
    m.place_ldu("64782", DBG, 0.0, 720.0, 260.0, R_FPANEL_RZ, custom_shape="shroud_rear_blister")
    for s in (-1, 1):
        for y_lp in (660.0, 780.0):
            m.place_ldu("2780", BLACK, s * 50.0, y_lp, 250.0, R_PIN_X, custom_shape="shroud_pin")

    # Upper Tapered Rotor-Neck Collar (4x 62531 DBG horizontal curved cowls at Y=840 -> convex outer arc tapers smoothly inward to ±150 & up to Y=889!):
    R_NECK_PX = orient_axes(( 1.0, 0.0, 0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0,  1.0))  # Right rim (+X) curving inward & UP (+Y_up)!
    R_NECK_MX = orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0, -1.0))  # Left rim (-X) curving inward & UP (+Y_up)!
    R_NECK_MZ = orient_axes(( 0.0, 0.0,-1.0), (0.0, 1.0, 0.0), ( 1.0, 0.0,  0.0))  # Front rim (-Z) curving inward & UP (+Y_up)!
    R_NECK_PZ = orient_axes(( 0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0,  0.0))  # Rear rim (+Z) curving inward & UP (+Y_up)!
    m.place_ldu("62531", DBG,  180.0, 840.0,    0.0, R_NECK_PX, custom_shape="shroud_neck_cpanel_R")
    m.place_ldu("62531", DBG, -180.0, 840.0,    0.0, R_NECK_MX, custom_shape="shroud_neck_cpanel_L")
    m.place_ldu("62531", DBG,    0.0, 840.0, -180.0, R_NECK_MZ, custom_shape="shroud_neck_cpanel_F")
    m.place_ldu("62531", DBG,    0.0, 840.0,  180.0, R_NECK_PZ, custom_shape="shroud_neck_cpanel_B")
    for s in (-1, 1):
        for z_np in (-80.0, 80.0):
            m.place_ldu("2780", BLACK, s * 180.0, 830.0, z_np, R_PIN_Y, custom_shape="shroud_neck_pin")
        for x_np in (-80.0, 80.0):
            m.place_ldu("2780", BLACK, x_np, 830.0, s * 180.0, R_PIN_Y, custom_shape="shroud_neck_pin")

    return m, blade_theta0_deg


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Complete Motorized Nacelle N3 (XL 22172 + OEI Freewheel + PRGB 5:1 + 3x 22169 + 60T Swashplate + CV Yoke + Blades + Blunt Dome Spinner + Controls Shroud).")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "n3_complete_nacelle"))
    args = parser.parse_args()

    model, blade_theta0_deg = build_n3_complete_nacelle()
    connected_n, floating = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical kinematic connectivity : {connected_n}/{len(model.parts)} parts in ONE chain (floating={len(floating)})")
    print(f"Static coll=0 blade pitch deg   : {blade_theta0_deg}")
    for fl in floating[:15]:
        print("  FLOATING:", fl)

    E = 240.0
    DY = 160.0 + E
    owc_theta_rad = math.asin(math.sqrt(700.0) / 40.0)
    meta = {
        "id": "n3",
        "title": "Nacella N3 Completa: XL 22172 + Ruota Libera OEI + PRGB 5:1 + 3× 22169 + Swashplate 60T + CV Yoke + Spinner V-22 + Carenatura",
        "subtitle": "Nacella V-22 Integrale: XL 22172 → Ruota Libera Automatica OEI (40-40-60) → PRGB 8T/40T + ICDS → 3× 22169/92693 → Testa CV + Spinner Ovoidale + Copertura Comandi",
        "scale": "Nacella Completa ~1:10 (15.1 × 15.1 × 46.5 cm)",
        "exclusions": [
            "Motore XL 22172 → Ruota Libera Automatica OEI (16T/6542b/16T) → PRGB 5:1 (8T-40T Bull Gear) + Presa ICDS 20T-12T",
            "Carenatura a pannelli curvi + Copertura Comandi Rotore (4 gusci cutaway) + Spinner ovoidale smussato V-22 (3961/44375b/6222/86500)",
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
        "driveY": 40.0 + E,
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
        "hubY": 720.0 + E,
        "bladeY": 780.0 + E,
        "plLen": 160.0,
        "hornR": 100.0,
        "hornL": 60.0,
        "phiBaseDeg": round(180.0 - math.degrees(math.atan2(60.0, 100.0)), 6),
        "swPlBalls": [[0.0, 600.0 + E, -120.0], [100.0, 600.0 + E, 60.0], [-100.0, 600.0 + E, 60.0]],
        "bladeTheta0Deg": blade_theta0_deg,
        "prgbRatio": 5.0,
        "prgbLayZ": 60.0,
        "prgbXlZ": 120.0,
        "owcIdlerX": round(40.0 * math.sin(owc_theta_rad), 3),
        "owcIdlerZ": 90.0,
        "owcOutDeg": 16.6,
        "icdsY": 140.0,
    }
    finalize_study(
        study_id="v22_n3",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_n3_complete_nacelle",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_n3_carenatura_sx", "sub_n3_carenatura_dx", "sub_n3_cofano_fronte_retro", "sub_n3_copertura_comandi"},
        meta=meta,
    )
    if floating:
        raise SystemExit(f"ERROR: {len(floating)} floating/disconnected parts detected!")


if __name__ == "__main__":
    main()
