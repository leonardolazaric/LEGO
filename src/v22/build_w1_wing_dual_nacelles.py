"""
V-22 Osprey Integrated Study W1 (v22_w1):
Ala Coperta (senza flaperon) + Trasmissione Sincronizzata S1C Scalata + Motore Elettrico Tilt in Fusoliera
+ Doppia Nacella Basculante Controrotante (Motori XL 22172 + Ruota Libera OEI + PRGB 3:1 + Copertura Comandi + Spinner Ovoidale V-22).

Proporzioni reali Bell-Boeing V-22 Osprey (scala ~1:22):
  - Interasse mozzi rotore (Span): 1280 LDU (51,2 cm) | Diametro rotore (3x 65422): 900 LDU (36,0 cm) -> Gap libero centrale 380 LDU (15,2 cm)!
  - Ralle di conversione 60T (18938/18939) a X = +-500 LDU, Y_TILT = 180 LDU, Z = 0
  - Motore Elettrico Tilt in Fusoliera: 1x Control+ XL Motor (22172) centrale -> albero sincronizzato -> 2x Viti Senza Fine 4716 -> 2x Ralle 60T (60:1 irreversibile!)
  - Albero passante ICDS continuo dentro i centri cavi di entrambe le ralle 60T + MWGB centrale (PTO Orange + Freno Rotore Red)
  - Copertura aerodinamica ala (senza flaperon): bordo d'attacco arrotondato 18944 + dorso/ventre lisci 64782/71709 (rimovibile in Spaccato!)
  - Doppia Nacella Basculante SX (CW) & DX (CCW):
      * 1x Control+ XL Motor (22172) per nacella -> Ruota Libera Automatica OEI (triangolo 40-40-60, braccio Orange + 6542b + fermo Blue)
      * TAGB 12T/12T coassiale sull'asse di tilt + PRGB 3:1 (8T -> 24T) -> Testa Rotore 3 pale 65422 + Copertura Comandi + Spinner Ovoidale Smussato (44375b + 6222 + 86500)
      * Carenatura aerodinamica completa a pannelli curvi 62531/24119 + piatti 64782/71709 (rimovibile in Spaccato!)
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
    ("sub_w1_fusoliera_motore_tilt.ldr",  "Sezione Fusoliera Centrale + Motore Elettrico Tilt XL 22172 + Trasmissione 60:1 (2x Viti 4716)"),
    ("sub_w1_ala_struttura_icds_mwgb.ldr","Struttura Alare + Ralle Fisse 60T (18939) + Albero ICDS Passante + MWGB (PTO + Freno Rotore)"),
    ("sub_w1_copertura_ala.ldr",          "Copertura Aerodinamica Ala senza Flaperon (Bordo d'Attacco 18944 + Dorso/Ventre 64782/71709)"),
    ("sub_w1_nacella_sx_meccanica.ldr",   "Nacella SX Basculante (CW): Ralla 18938 + XL 22172 + Ruota Libera OEI + TAGB + PRGB 3:1 + Rotore + Spinner V-22"),
    ("sub_w1_carenatura_nacella_sx.ldr",  "Copertura Aerodinamica Nacella SX + Copertura Comandi Rotore SX (Cutaway Rimovibile)"),
    ("sub_w1_nacella_dx_meccanica.ldr",   "Nacella DX Basculante (CCW): Ralla 18938 + XL 22172 + Ruota Libera OEI + TAGB + PRGB 3:1 + Rotore + Spinner V-22"),
    ("sub_w1_carenatura_nacella_dx.ldr",  "Copertura Aerodinamica Nacella DX + Copertura Comandi Rotore DX (Cutaway Rimovibile)"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    mapping = {
        "Fuselage Tilt Drive":   "sub_w1_fusoliera_motore_tilt.ldr",
        "Wing Structure & ICDS": "sub_w1_ala_struttura_icds_mwgb.ldr",
        "Wing Cover":            "sub_w1_copertura_ala.ldr",
        "Left Nacelle Mech":     "sub_w1_nacella_sx_meccanica.ldr",
        "Left Nacelle Cover":    "sub_w1_carenatura_nacella_sx.ldr",
        "Right Nacelle Mech":    "sub_w1_nacella_dx_meccanica.ldr",
        "Right Nacelle Cover":   "sub_w1_carenatura_nacella_dx.ldr",
    }
    return mapping.get(sec, "sub_w1_ala_struttura_icds_mwgb.ldr")


def _vec_norm(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    l = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
    return (v[0] / l, v[1] / l, v[2] / l)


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


def build_w1_wing_dual_nacelles() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey W1 - Ala Coperta (senza Flaperon) + Trasmissione 60T + Motore Tilt Fusoliera + 2x Nacelle PRGB/OEI + Spinner V-22",
        author="Antigravity LEGO CAD",
    )

    # Exact V-22 scaled geometric datums (scale ~1:22 -> Span 1280 LDU = 51.2 cm, Rotor D = 900 LDU = 36.0 cm):
    Y_WORM   = 92.0     # Synchronized Tilt Cross-Shaft + Twin 4716 Worm Gears + Fuselage XL Tilt Motor!
    Y_TILT   = 180.0    # Exact 88.0 LDU above Y_WORM (authentic 4716 -> 18938 60T mesh!)
    X_TT     = 500.0    # Left (-500) & Right (+500) 60T Conversion Turntables!
    X_STAT_F = 480.0    # Stationary 64179 wingtip bulkheads [+-470..+-490]
    X_ROT_F  = 520.0    # Rotating 64179 nacelle inner backbones [+-510..+-530]
    X_NAC    = 640.0    # Nacelle Centerline (Span = 1280 LDU = 51.2 cm; nacelle cover [+-540..+-740] clears X_ROT_F=+-520!)
    Z_SYNC   = 120.0    # Synchronized tilt cross-shaft (matches S1C! Keeps worm 12T @ Z=+100 100% clear of 18938 60T!)
    Z_PYLON  = 0.0      # TAGB 12T/12T + OEI driven 16T + PRGB 8T pinion right on tilt axis!
    Z_ROTOR  = -40.0    # PRGB 24T Bull Gear -> Rotor Mast -> Yoke -> 3x 65422 Blades -> Blunt Dome Spinner!
    Z_XL     = 60.0     # Nacelle XL Motor 22172 (Delta-Z = 60.0 LDU from Pylon -> exact 40-40-60 OEI Freewheel Triangle!)

    # Standard det=+1 orientation matrices:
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

    # Flat panel smooth-face-outward orientations (smooth skin is -local Y!):
    R_FPANEL_TOP  = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))
    R_FPANEL_BOT  = orient_axes(( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0))
    R_FPANEL_RX   = orient_axes(( 0.0, -1.0,  0.0), (-1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0))
    R_FPANEL_LX   = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))
    R_FPANEL_FZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))
    R_FPANEL_RZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0), ( 1.0,  0.0,  0.0))
    # Curved panel 62531 / 24119 corner orientations:
    R_CPANEL_FR   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))
    R_CPANEL_FL   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0,  1.0,  0.0))
    R_CPANEL_RR   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0), ( 0.0,  1.0,  0.0))
    R_CPANEL_RL   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0), ( 0.0, -1.0,  0.0))
    # Wing leading-edge curved panel 18944:
    R_WING_LE     = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))

    # ========================================================================
    # 1. Fuselage Center Saddle + Electric Control+ XL Tilt Motor (22172) + 60:1 Synchronized Worm Drive
    # ========================================================================
    m.next_step("Sezione Fusoliera Centrale + Motore Elettrico Tilt XL 22172 + Trasmissione 60:1", "Fuselage Tilt Drive")

    for z_cr in (-60.0, 60.0, 160.0, 260.0):
        m.place_ldu("41239", DBG, 0.0, 32.0, z_cr, R_BEAM_X_HY, custom_shape="fuse_cross_bar")
    for s in (-1, 1):
        # Two flush non-overlapping longitudinal rails at X = ±100, Y = 52: 32278 Z=[-89..+209] + 32524 Z=[+211..+349]!
        m.place_ldu("32278", DBG, s * 100.0, 52.0,  60.0, R_BEAM_Z_HY, custom_shape="fuse_base_rail_f")
        m.place_ldu("32524", DBG, s * 100.0, 52.0, 280.0, R_BEAM_Z_HY, custom_shape="fuse_base_rail_r")
        for z_cr in (-60.0, 60.0, 160.0, 260.0):
            m.place_ldu("2780", BLACK, s * 100.0, 42.0, z_cr, R_PIN_Y, custom_shape="fuse_pin")
        # Vertical fuselage stanchions at X = ±80 pinned horizontally to fuse_base_rail @ Y=52 at offset Zs (zero pin conflict!):
        for z_st in (-60.0, 60.0):
            m.place_ldu("32523", DBG,   s * 80.0,  92.0, z_st, R_BEAM_Y_HX, custom_shape="fuse_stanchion")  # Y=[63..121]
            m.place_ldu("43093", BLACK, s * 80.0, 130.0, z_st, R_PIN_Y,     custom_shape="fuse_spar_pin")
            m.place_ldu("43093", BLACK, s * 80.0,  42.0, z_st, R_PIN_Y,     custom_shape="fuse_base_pin")
        # XL Motor Clamp Beams at X = ±60, Y_WORM = 92, Z = [171..309]:
        m.place_ldu("32524", LBG, s * 60.0, Y_WORM, 240.0, R_BEAM_Z_HX, custom_shape="fuse_mot_clamp_z")
        for z_mp in (210.0, 310.0):
            m.place_ldu("6558", BLUE, s * 60.0, Y_WORM, z_mp, R_PIN_X, custom_shape="fuse_mot_pin")
        # Vertical clamp posts at X = ±80, Z = 260 (clears Z=210/310 pins!) & Z = 160:
        m.place_ldu("32523", LBG,   s * 80.0,  72.0, 260.0, R_BEAM_Y_HX, custom_shape="fuse_mot_post")
        m.place_ldu("43093", BLACK, s * 80.0,  42.0, 260.0, R_PIN_Y,     custom_shape="fuse_base_pin")
        m.place_ldu("2780",  BLACK, s * 70.0,  92.0, 260.0, R_PIN_X,     custom_shape="fuse_post_pin")
        m.place_ldu("32523", LBG,   s * 80.0,  72.0, 160.0, R_BEAM_Y_HZ, custom_shape="fuse_bearing_post")
        m.place_ldu("43093", BLACK, s * 80.0,  42.0, 160.0, R_PIN_Y,     custom_shape="fuse_base_pin")

    # ELECTRIC TILT MOTOR IN FUSELAGE: Control+ XL Motor 22172 (DBG) centered at (0, Y_WORM=92, Z=+190), output -Z!
    m.place_ldu("22172", DBG, 0.0, Y_WORM, 190.0, R_MOT_FWD, custom_shape="fuse_tilt_motor_22172")
    m.place_ldu("4519",  BLACK,   0.0, Y_WORM, 160.0, R_PIN_Z,  custom_shape="tilt_mot_axle")
    m.place_ldu("32270", YELLOW,  0.0, Y_WORM, 140.0, R_GEAR_Z, custom_shape="tilt_mot_12t")
    m.place_ldu("32270", YELLOW, 20.0, Y_WORM, Z_SYNC, R_GEAR_X, custom_shape="tilt_sync_12t")
    m.place_ldu("32524", LBG, 0.0, Y_WORM, 160.0, R_BEAM_X_HZ, custom_shape="fuse_tilt_bearing_bar")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 60.0, Y_WORM, 170.0, R_PIN_Z, custom_shape="fuse_post_pin")

    # Full-Span Synchronized Tilt Cross-Shaft (X = [-484..+484], Y_WORM = 92.0, Z_SYNC = +120.0):
    m.place_ldu("3708", BLACK, 0.0, Y_WORM, Z_SYNC, R_PIN_X, custom_shape="tilt_sync_axle")  # [-120..+120]
    for s in (-1, 1):
        m.place_ldu("6538b", BLACK, s * 121.0, Y_WORM, Z_SYNC, R_GEAR_X, custom_shape="tilt_sync_join")
        m.place_ldu("3708",  BLACK, s * 242.0, Y_WORM, Z_SYNC, R_PIN_X,  custom_shape="tilt_sync_axle")  # [122..362]
        m.place_ldu("6538b", BLACK, s * 363.0, Y_WORM, Z_SYNC, R_GEAR_X, custom_shape="tilt_sync_join")
        m.place_ldu("3706",  BLACK, s * 424.0, Y_WORM, Z_SYNC, R_PIN_X,  custom_shape="tilt_sync_axle")  # [364..484]
        # Twin 12T Bevels at wingtips (Z=+120 -> Z=+100, 100% clear of 60T 18938 @ Z=[-76.7..+76.7]!) driving 4716 Worm Gears!
        m.place_ldu("32270", YELLOW, s * (X_TT - 20.0), Y_WORM, Z_SYNC,        R_GEAR_X, custom_shape="tilt_sync_12t")
        m.place_ldu("32270", YELLOW, s * X_TT,          Y_WORM, Z_SYNC - 20.0, R_GEAR_Z, custom_shape=f"tilt_worm_12t_{'L' if s < 0 else 'R'}")
        m.place_ldu("3708",  BLACK,  s * X_TT,          Y_WORM,  20.0,         R_PIN_Z,  custom_shape=f"tilt_worm_axle_{'L' if s < 0 else 'R'}")  # Z=[-100..+140]
        m.place_ldu("4716",  BLACK,  s * X_TT,          Y_WORM,   0.0,         R_GEAR_Z, custom_shape=f"tilt_worm_gear_{'L' if s < 0 else 'R'}")
        m.place_ldu("3713",  LBG,    s * X_TT,          Y_WORM, -30.0,         R_GEAR_Z, custom_shape=f"tilt_worm_bush_{'L' if s < 0 else 'R'}")
        m.place_ldu("3713",  LBG,    s * X_TT,          Y_WORM,  30.0,         R_GEAR_Z, custom_shape=f"tilt_worm_bush_{'L' if s < 0 else 'R'}")

    # ========================================================================
    # 2. Structural Wing Box, Dual Stationary 60T Turntables (18939), Continuous ICDS & Central MWGB
    # ========================================================================
    m.next_step("Struttura Alare + Ralle Fisse 60T (18939) + Albero ICDS Passante + MWGB", "Wing Structure & ICDS")

    # Central MWGB Open-Center Frame (64179 LBG at X=0, Y_TILT=180, Z=0) bolted straight down to lower wing spars via twin X=±60 ties!
    m.place_ldu("64179", LBG, 0.0, Y_TILT, 0.0, R_MWGB_FRAME, custom_shape="mwgb_frame")
    for s in (-1, 1):
        # Flush horizontal tie at X=±60, Y=160 directly under mwgb_frame (Y=180) & over lower wing_spar_ctr (Y=140) -> ZERO pin/beam overlap!
        m.place_ldu("32524", LBG, s * 60.0, 160.0, 0.0, R_BEAM_Z_HY, custom_shape="mwgb_tie_z")
        for z_m in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, s * 60.0, 170.0, z_m, R_PIN_Y, custom_shape="mwgb_pin")
        for z_tp in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, s * 60.0, 150.0, z_tp, R_PIN_Y, custom_shape="mwgb_pin")

    # Twin Full-Span Main Wing Box Spars (Front Z = -60, Rear Z = +60; Lower Y = 140, Upper Y = 220):
    for y_sp in (140.0, 220.0):
        for z_sp in (-60.0, 60.0):
            m.place_ldu("32278", DBG, 0.0, y_sp, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_ctr")
            for s in (-1, 1):
                m.place_ldu("32278", DBG, s * 320.0, y_sp, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_out")
                m.place_ldu("32523", LBG, s * 160.0, y_sp + (20.0 if y_sp < 180 else -20.0), z_sp, R_BEAM_X_HY, custom_shape="wing_spar_splice")
                for dx_s in (-20.0, 20.0):
                    m.place_ldu("2780", BLACK, s * (160.0 + dx_s), y_sp + (10.0 if y_sp < 180 else -10.0), z_sp, R_PIN_Y, custom_shape="wing_pin")

    # Structural Wing Ribs (at X = ±120, ±240, ±360, ±440) + Offset ICDS Bearing Webs (at X = ±220, ±420 -> ZERO joiner/spindle overlap!)
    for s in (-1, 1):
        for x_rib in (120.0, 240.0, 360.0, 440.0):
            rx = s * x_rib
            m.place_ldu("32524", LBG, rx, 160.0, 0.0, R_BEAM_Z_HY, custom_shape="wing_rib_lo")
            m.place_ldu("32524", LBG, rx, 200.0, 0.0, R_BEAM_Z_HY, custom_shape="wing_rib_hi")
            for z_rp in (-60.0, 60.0):
                m.place_ldu("2780", BLACK, rx, 150.0, z_rp, R_PIN_Y, custom_shape="wing_pin")
                m.place_ldu("2780", BLACK, rx, 210.0, z_rp, R_PIN_Y, custom_shape="wing_pin")
            if x_rib in (240.0, 440.0):
                wx = s * (x_rib - 20.0)
                m.place_ldu("32316", DBG,   wx, 180.0, 0.0, R_BEAM_Y_HX, custom_shape="wing_icds_web")
                m.place_ldu("2780",  BLACK, s * (x_rib - 10.0), 160.0, 0.0, R_PIN_X, custom_shape="wing_web_pin")
                m.place_ldu("2780",  BLACK, s * (x_rib - 10.0), 200.0, 0.0, R_PIN_X, custom_shape="wing_web_pin")

        # Rear Tilt-Shaft Drop Hangers at X = ±200 & ±300 (100% clear of splices @ ±180, ribs & joiners!) supporting Z_SYNC = +120:
        for x_td in (200.0, 300.0):
            tx = s * x_td
            m.place_ldu("32524", BLUE,  tx,           102.0,  80.0, R_BEAM_Y_HZ, custom_shape="wing_tilt_drop")
            m.place_ldu("2780",  BLACK, tx,           140.0,  70.0, R_PIN_Z,     custom_shape="wing_tilt_pin")
            m.place_ldu("32316", BLUE,  tx + s * 20.0, 92.0, 100.0, R_BEAM_Z_HX, custom_shape="wing_tilt_bearing")  # Z=[51..149], holds Z=+120!
            m.place_ldu("2780",  BLACK, tx + s * 10.0, 92.0,  80.0, R_PIN_X,     custom_shape="wing_tilt_pin")

    # Left & Right Stationary Wingtip 60T Conversion Bulkheads (64179 @ X=±480 + 18939 @ X=±500 + Worm Bearings @ Z=±60!):
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        m.place_ldu("64179", LBG, s * X_STAT_F, Y_TILT, 0.0, R_FRAME_VERT, custom_shape=f"wing_spindle_frame_{side}")
        # Bolt stationary 64179 directly to all 4 outer wing box spars @ Y=140/220, Z=±60 (8 LDU clear of wing_tt_pins @ Y=160..200!):
        for y_a in (140.0, 220.0):
            for z_a in (-60.0, 60.0):
                m.place_ldu("2780", BLACK, s * (X_STAT_F - 10.0), y_a, z_a, R_PIN_X, custom_shape="wing_spindle_pin")
        # Stationary 60T Turntable Base (18939 LBG) nested inside 64179 with 6x real Z-pins!
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(s), 0.0, 0.0), (0.0, -float(s), 0.0))
        m.place_ldu("18939", LBG, s * X_TT, Y_TILT, 0.0, R_TT, custom_shape=f"wing_tt60_base_{side}")
        for dy_p in (-20.0, 0.0, 20.0):
            for z_p in (-50.0, 50.0):
                m.place_ldu("2780", BLACK, s * X_STAT_F, Y_TILT + dy_p, z_p, R_PIN_Z, custom_shape=f"wing_tt_pin_{side}")
        # Rigid Worm-Gear Bearing Box hanging from outer wing rib @ X=±440 (Z=±40 drop -> 5L Z=±60 bearing holding 4716 worm @ X=±500, Y_WORM=92!):
        for z_wb in (-60.0, 60.0):
            z_dr = z_wb - (20.0 if z_wb > 0 else -20.0)  # ±40 (clears Z=±60 spar!)
            m.place_ldu("32523", BLUE,  s * 440.0, 112.0, z_dr, R_BEAM_Y_HZ, custom_shape=f"wing_worm_drop_{side}")     # Y=[83..141]
            m.place_ldu("2780",  BLACK, s * 440.0, 150.0, z_dr, R_PIN_Y,     custom_shape="wing_worm_pin")              # Pins into wing_rib_lo @ Y=160!
            m.place_ldu("32316", BLUE,  s * 470.0, Y_WORM, z_wb, R_BEAM_X_HZ, custom_shape=f"wing_worm_bearing_{side}") # X=[421..519], holds X=±500!
            m.place_ldu("2780",  BLACK, s * 440.0, Y_WORM, 0.5 * (z_dr + z_wb), R_PIN_Z, custom_shape="wing_worm_pin")

    # Continuous Interconnect Drive Shaft (ICDS) passing UNBROKEN THROUGH BOTH 60T TURNTABLES from X=-625 to X=+625!
    # 12L @ 0 ([-120..+120]) -> 6538b @ ±121 -> 12L @ ±242 ([122..362]) -> 6538b @ ±375 ([355..395]) -> 12L @ ±505 ([385..625])!
    m.place_ldu("3708", BLACK, 0.0, Y_TILT, 0.0, R_PIN_X, custom_shape="icds_shaft")
    for s in (-1, 1):
        m.place_ldu("6538b", BLACK, s * 121.0, Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3708",  BLACK, s * 242.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")
        m.place_ldu("6538b", BLACK, s * 375.0, Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3708",  BLACK, s * 505.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")   # Unbroken through 60T @ ±500 -> TAGB @ ±620!

    # Central MWGB Bevel PTO (Orange 24T Flywheel) + Hinged Manual Red Rotor Brake:
    m.place_ldu("32270", YELLOW, 20.0, Y_TILT,   0.0, R_GEAR_X, custom_shape="icds_mwgb_12t")
    m.place_ldu("32270", YELLOW,  0.0, Y_TILT, -20.0, R_GEAR_Z, custom_shape="mwgb_pto_12t")
    m.place_ldu("3705",  BLACK,   0.0, Y_TILT, -50.0, R_PIN_Z,  custom_shape="mwgb_pto_axle")
    m.place_ldu("3648b", ORANGE,  0.0, Y_TILT, -82.0, R_GEAR_Z, custom_shape="mwgb_pto_flywheel_24t")
    m.place_ldu("94925", LBG,   -40.0, Y_TILT,   0.0, R_GEAR_X, custom_shape="icds_brake_16t")
    for x_be in (-60.0, -20.0):
        m.place_ldu("43093", BLACK, x_be, Y_TILT + 10.0, 40.0, R_PIN_Y,       custom_shape="mwgb_brake_ear_pin")
        m.place_ldu("32013", DBG,   x_be, Y_TILT + 40.0, 40.0, R_32013_UP_HX, custom_shape="mwgb_brake_ear")
    m.place_ldu("3705",  BLACK, -40.0, Y_TILT + 40.0,  40.0, R_PIN_X,   custom_shape="mwgb_brake_pivot")
    m.place_ldu("32140", RED,   -40.0, Y_TILT + 40.0, -20.0, R_BRAKE_L, custom_shape="mwgb_brake_lever")

    # ========================================================================
    # 3. Aerodynamic Wing Cover WITHOUT Flaperons (Rounded Leading Edge 18944 + Smooth Top/Bottom Skins 64782/71709!)
    # ========================================================================
    m.next_step("Copertura Aerodinamica Ala senza Flaperon (18944 + 64782 + 71709)", "Wing Cover")

    for s in (-1, 1):
        m.place_ldu("64782", LBG, s * 200.0, 240.0, 0.0, R_FPANEL_TOP, custom_shape="wing_skin_top_inb")
        m.place_ldu("71709", DBG, s * 380.0, 240.0, 0.0, R_FPANEL_TOP, custom_shape="wing_skin_top_outb")
        m.place_ldu("64782", DBG, s * 200.0, 120.0, 0.0, R_FPANEL_BOT, custom_shape="wing_skin_bot_inb")
        m.place_ldu("71709", DBG, s * 380.0, 120.0, 0.0, R_FPANEL_BOT, custom_shape="wing_skin_bot_outb")
        m.place_ldu("2780", BLACK, s * 310.0, 240.0, 0.0, R_PIN_X, custom_shape="wing_cover_pin")
        m.place_ldu("2780", BLACK, s * 310.0, 120.0, 0.0, R_PIN_X, custom_shape="wing_cover_pin")
        # Rounded Wing Leading Edge (18944 3x13 Curved DBG):
        m.place_ldu("18944", DBG, s * 270.0, 180.0, -80.0, R_WING_LE, custom_shape="wing_le_main")
        for x_le in (240.0, 360.0):
            m.place_ldu("2780", BLACK, s * x_le, 180.0, -70.0, R_PIN_Z, custom_shape="wing_le_pin")
        # Open Trailing-Edge Rear Spar Trim Beam (Y=220, Z=+80 -> marks clean open flaperon bay, NO flaperons! Pins @ ±200/±300 clear splices!)
        m.place_ldu("32278", LBG, s * 280.0, 220.0, 80.0, R_BEAM_X_HZ, custom_shape="wing_te_spar_open")
        for x_te in (200.0, 300.0):
            m.place_ldu("2780", BLACK, s * x_te, 220.0, 70.0, R_PIN_Z, custom_shape="wing_te_pin")

    # ========================================================================
    # 4 & 5. Left (-X, CW) & Right (+X, CCW) Tilting Nacelles:
    #        60T Rotating Top + XL 22172 + OEI Freewheel + TAGB 12T + PRGB 3:1 + 3x 65422 + Blunt Dome Spinner + Full Cover!
    # ========================================================================
    owc_theta_deg = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096 deg
    owc_theta_rad = math.radians(owc_theta_deg)

    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        sec_mech  = "Left Nacelle Mech"  if s < 0 else "Right Nacelle Mech"
        sec_cover = "Left Nacelle Cover" if s < 0 else "Right Nacelle Cover"
        xn = s * X_NAC  # ±640 LDU

        # ---- 4A. NACELLE INTERNAL MECHANICS ----
        m.next_step(f"Nacella {side} Basculante: Ralla 18938 + XL 22172 + OEI + TAGB + PRGB 3:1 + Rotore + Spinner V-22", sec_mech)

        # 1) Rotating 60T Turntable Top (18938 Black) @ X=±500 + Rotating 64179 Backbone @ X=±520:
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(s), 0.0, 0.0), (0.0, -float(s), 0.0))
        m.place_ldu("18938", BLACK, s * X_TT, Y_TILT, 0.0, R_TT, custom_shape=f"nac_{side}_tt60_top")
        m.place_ldu("64179", BLACK, s * X_ROT_F, Y_TILT, 0.0, R_FRAME_VERT, custom_shape=f"nac_{side}_backbone")
        for dy_p in (-20.0, 0.0, 20.0):
            for z_p in (-50.0, 50.0):
                m.place_ldu("2780", BLACK, s * X_ROT_F, Y_TILT + dy_p, z_p, R_PIN_Z, custom_shape=f"nac_{side}_tt_pin")

        # 2) Compact Structural Nacelle Truss (4 Decks @ Y=-100, 100, 220, 300; outer decks use 9L 40490 [551..729] to anchor cover brackets!):
        for y_dk in (-100.0, 100.0, 220.0, 300.0):
            m.place_ldu("32524", DBG, xn, y_dk, 0.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_deck_z")
            part_dx = "40490" if y_dk in (-100.0, 300.0) else "32524"
            for z_br in (-60.0, 60.0):
                m.place_ldu(part_dx, LBG, xn, y_dk + 20.0, z_br, R_BEAM_X_HY, custom_shape=f"nac_{side}_deck_x")
        for y_dk in (-100.0, 100.0, 220.0, 300.0):
            m.place_ldu("2780", BLACK, xn, y_dk + 10.0, -60.0, R_PIN_Y, custom_shape=f"nac_{side}_pin")
            if y_dk in (-100.0, 220.0, 300.0):
                m.place_ldu("2780", BLACK, xn, y_dk + 10.0, 60.0, R_PIN_Y, custom_shape=f"nac_{side}_pin")

        # Rigid Box-Cantilever Bridges tying Rotating 64179 (±520) -> Nacelle Core (±640)!
        # Lower-rear (Y=140, Z=+40) uses staggered 3L+5L so it clears 16T engine gear (X>=618.4, Y=140, Z=+60) by 29.4 LDU!
        for y_cb, y_br in ((140.0, 120.0), (220.0, 200.0)):
            for z_cb in (-40.0, 40.0):
                if y_cb == 140.0 and z_cb > 0.0:
                    m.place_ldu("32523", DBG,   s * 560.0, y_cb, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever")
                    m.place_ldu("2780",  BLACK, s * 530.0, y_cb, z_cb, R_PIN_X,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("32316", LBG,   s * 600.0, y_br, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
                    m.place_ldu("2780",  BLACK, s * 580.0, 0.5 * (y_cb + y_br), z_cb, R_PIN_Y, custom_shape=f"nac_{side}_cant_pin")
                else:
                    m.place_ldu("32316", DBG,   s * 580.0, y_cb, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever")
                    m.place_ldu("2780",  BLACK, s * 530.0, y_cb, z_cb, R_PIN_X,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("32523", LBG,   s * 620.0, y_br, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
                    m.place_ldu("2780",  BLACK, s * 600.0, 0.5 * (y_cb + y_br), z_cb, R_PIN_Y, custom_shape=f"nac_{side}_cant_pin")
                if y_br == 120.0:
                    m.place_ldu("2780", BLACK, xn, 110.0, z_cb, R_PIN_Y, custom_shape=f"nac_{side}_cant_pin")
                elif z_cb > 0.0:
                    m.place_ldu("2780", BLACK, xn, 210.0, z_cb, R_PIN_Y, custom_shape=f"nac_{side}_cant_pin")

        # 4 Vertical Corner Tie-Rods at (xn ± 60, Z = ±60) locking all 4 decks cleanly:
        for sx_c in (-60.0, 60.0):
            for sz_c in (-60.0, 60.0):
                m.place_ldu("3708",  BLACK, xn + sx_c,  40.0, sz_c, R_PIN_Y,  custom_shape=f"nac_{side}_tie_rod")   # Y=[-80..+160]
                m.place_ldu("6538b", BLACK, xn + sx_c, 180.0, sz_c, R_GEAR_Y, custom_shape=f"nac_{side}_tie_join")  # Y=[160..200]
                m.place_ldu("3707",  BLACK, xn + sx_c, 260.0, sz_c, R_PIN_Y,  custom_shape=f"nac_{side}_tie_rod")   # Y=[180..340]
                for y_b in (-60.0, -40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 80.0, 220.0, 260.0, 280.0):
                    m.place_ldu("3713", LBG, xn + sx_c, y_b, sz_c, R_GEAR_Y, custom_shape=f"nac_{side}_tie_bush")

        # 3) Control+ XL Drive Motor (22172, DBG) inside lower nacelle at (xn, Y=80, Z_XL=+60): body Y=[-70..+90]!
        m.place_ldu("22172", DBG, xn, 80.0, Z_XL, R_MOT_UP, custom_shape=f"nac_{side}_xl_22172")
        for dx_m in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, xn + dx_m, -70.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_xl_pin")
            m.place_ldu("2780", BLACK, xn + dx_m,  90.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_xl_pin")

        # 4) AUTOMATIC ONE-WAY OVERRUNNING CLUTCH (Ruota Libera OEI) at Y=140 between XL Motor (Z=+60) & Pylon Shaft (Z=0)!
        x_idl = xn + s * 40.0 * math.sin(owc_theta_rad)
        z_idl = Z_XL - 40.0 * math.cos(owc_theta_rad)  # Exact +30.0 LDU!
        x_arm = 0.5 * (xn + x_idl)
        z_arm = 0.5 * (Z_XL + z_idl)                   # Exact +45.0 LDU!
        R_OWC_ARM = rot_y_mat(-s * owc_theta_deg)

        m.place_ldu("3705",  BLACK, xn, 125.0, Z_XL, R_PIN_Y,  custom_shape=f"nac_{side}_eng_axle")      # Y=[85..165]
        m.place_ldu("94925", BLACK, xn, 140.0, Z_XL, R_GEAR_Y, custom_shape=f"nac_{side}_eng_16t")
        m.place_ldu("32523", ORANGE, x_arm, 160.0, z_arm, R_OWC_ARM, custom_shape=f"nac_{side}_owc_arm")
        m.place_ldu("6558",  BLUE,   x_idl, 140.0, z_idl, R_PIN_Y,   custom_shape=f"nac_{side}_owc_idler_pin")
        m.place_ldu("6542b", DBG,    x_idl, 140.0, z_idl, R_GEAR_Y,  custom_shape=f"nac_{side}_owc_idler_16t")
        m.place_ldu("4519",  BLACK, xn + s * 40.0, 145.0, Z_XL, R_PIN_Y,  custom_shape=f"nac_{side}_owc_stop_axle")
        m.place_ldu("3713",  BLUE,  xn + s * 40.0, 160.0, Z_XL, R_GEAR_Y, custom_shape=f"nac_{side}_owc_stop_post")

        # 5) TAGB Coaxial Bevel Pair (12T -> 12T right on tilt axis Y=180, Z=0 -> 25 LDU clear above OEI @ Y=140!) + PRGB 3:1 (8T -> 24T)!
        m.place_ldu("32270", YELLOW, xn - s * 20.0, Y_TILT, Z_PYLON, R_GEAR_X, custom_shape="icds_tagb_12t")
        m.place_ldu("3708",  BLACK,  xn,            200.0,  Z_PYLON, R_PIN_Y,  custom_shape=f"nac_{side}_pylon_axle")
        m.place_ldu("94925", LBG,    xn,            140.0,  Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_16t")
        m.place_ldu("32270", YELLOW, xn,            200.0,  Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_12t")
        m.place_ldu("10928", DBG,    xn,            260.0,  Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_8t")

        # 6) PRGB Rotor Mast (Z_ROTOR = -40 -> 8T/24T 3:1!) + 28T Swashplate + 3x 65422 Blades (@ Y=430!) + Low-Slung Blunt Dome V-22 Spinner!
        m.place_ldu("3708",  BLACK,  xn, 360.0, Z_ROTOR, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_axle")   # Y=[240..480] continuous through 24T, swash, yoke & spinner!
        m.place_ldu("3648b", LBG,    xn, 260.0, Z_ROTOR, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_24t")
        m.place_ldu("99009", LBG,    xn, 350.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_swash_stat")
        m.place_ldu("99010", BLACK,  xn, 350.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_swash_rot")
        m.place_ldu("44374", LBG,    xn, 430.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_rotor_yoke")
        for k_b in range(3):
            ang_deg = k_b * 120.0 + (30.0 if s < 0 else 90.0)
            ang_rad = math.radians(ang_deg)
            ca, sa = math.cos(ang_rad), math.sin(ang_rad)
            R_BL = orient_axes((-ca, 0.0, sa), (-sa, 0.0, -ca), (0.0, 1.0, 0.0))
            m.place_ldu("3706",  BLACK, xn + 80.0  * sa, 430.0, Z_ROTOR + 80.0  * ca, orient_axes((sa, 0.0, ca), (0.0, 1.0, 0.0), (-ca, 0.0, sa)), custom_shape=f"nac_{side}_rotor_blade_axle")
            m.place_ldu("65422", BLACK, xn + 110.0 * sa, 430.0, Z_ROTOR + 110.0 * ca, R_BL, custom_shape=f"nac_{side}_rotor_airfoil_65422")

        # AUTHENTIC V-22 OSPREY LOW-SLUNG BLUNT OVOID DOME SPINNER (hugging right onto the 3-blade yoke!)
        m.place_ldu("4032a",  DBG,   xn, 445.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_plate")  # Y=[437..445]
        m.place_ldu("44375b", DBG,   xn, 461.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dish6")  # Y=[445..461]
        m.place_ldu("6222",   DBG,   xn, 485.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_cyl4")   # Y=[461..485]
        m.place_ldu("86500",  BLACK, xn, 485.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dome4")  # Y=[485..525]

        # ---- 4B. AERODYNAMIC NACELLE COVER + ROTOR CONTROLS SHROUD (Removable Cutaway Shell!) ----
        m.next_step(f"Copertura Aerodinamica Nacella {side} + Copertura Comandi Rotore {side}", sec_cover)

        # Curved Corner Columns at (xn ± 100, Z = ±80) -> Lo Y=[ -80..140 ], Hi Y=[ 140..360 ]!
        for sx_p, r_fc, r_rc, r_fp in (
            (-1, R_CPANEL_FL, R_CPANEL_RL, R_FPANEL_LX),
            ( 1, R_CPANEL_FR, R_CPANEL_RR, R_FPANEL_RX),
        ):
            xp = xn + sx_p * 100.0
            m.place_ldu("62531", DBG, xp,  30.0, -80.0, r_fc, custom_shape=f"nac_{side}_cpanel_lo")
            m.place_ldu("62531", DBG, xp,  30.0,  80.0, r_rc, custom_shape=f"nac_{side}_cpanel_lo")
            m.place_ldu("62531", LBG, xp, 250.0, -80.0, r_fc, custom_shape=f"nac_{side}_cpanel_hi")
            m.place_ldu("62531", LBG, xp, 250.0,  80.0, r_rc, custom_shape=f"nac_{side}_cpanel_hi")
            if sx_p == s:  # Outer wingtip flank fully closed!
                m.place_ldu("64782", DBG, xp,  30.0, 0.0, r_fp, custom_shape=f"nac_{side}_fpanel_lo")
                m.place_ldu("64782", LBG, xp, 250.0, 0.0, r_fp, custom_shape=f"nac_{side}_fpanel_hi")
            else:          # Inner wing-side flank leaves clean open circular port around 60T/ICDS/cantilevers @ Y=140..220!
                m.place_ldu("71709", DBG, xp,   0.0, 0.0, r_fp, custom_shape=f"nac_{side}_fpanel_lo_in")  # Y=[-69..+69]
                m.place_ldu("71709", DBG, xp, 290.0, 0.0, r_fp, custom_shape=f"nac_{side}_fpanel_hi_in")  # Y=[+221..+359]
            # Flush Inner Side-Mount Beams (7L 32524 @ X=xn±80, Y=-60 & Y=300) tying 9L decks (Y=-80/320) -> outer flat panels (X=xn±100)!
            for y_st, y_dp in ((-60.0, -70.0), (300.0, 310.0)):
                m.place_ldu("32524", DBG if y_st < 0 else LBG, xn + sx_p * 80.0, y_st, 0.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_cover_bracket")
                for z_dp in (-60.0, 60.0):
                    m.place_ldu("2780", BLACK, xn + sx_p * 80.0, y_dp, z_dp, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
                for z_cp in (-40.0, 40.0):
                    m.place_ldu("2780", BLACK, xn + sx_p * 90.0, y_st, z_cp, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")

        # Smooth Front & Rear Cowling Panels (Z = -120 Front with Chin Air Intake; Z = +120 Rear Exhaust Spine):
        m.place_ldu("32524", BLACK, xn, -70.0, -120.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_intake_lip")
        m.place_ldu("32524", BLACK, xn, 110.0, -120.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_intake_lip")
        m.place_ldu("64782", LBG,   xn, 250.0, -120.0, R_FPANEL_FZ, custom_shape=f"nac_{side}_front_shroud")
        m.place_ldu("64782", DBG,   xn,  30.0,  120.0, R_FPANEL_RZ, custom_shape=f"nac_{side}_rear_lo")
        m.place_ldu("64782", LBG,   xn, 250.0,  120.0, R_FPANEL_RZ, custom_shape=f"nac_{side}_rear_shroud")
        for s_x in (-1, 1):
            for y_fp in (-20.0, 80.0, 200.0, 300.0):
                m.place_ldu("2780", BLACK, xn + s_x * 60.0, y_fp,  120.0, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")
            for y_fp in (200.0, 300.0):
                m.place_ldu("2780", BLACK, xn + s_x * 60.0, y_fp, -120.0, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")

        # Upper Tapered Controls-Shroud Collar (2x 24119 DBG @ Y=370 -> Y=[360..419], 1 LDU clear above fpanels & 6 LDU clear below blades @ 430!)
        R_NECK_PX = orient_axes(( 1.0, 0.0,  0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0,  1.0))
        R_NECK_MX = orient_axes((-1.0, 0.0,  0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0, -1.0))
        m.place_ldu("24119", DBG, xn + 100.0, 370.0, 0.0, R_NECK_PX, custom_shape=f"nac_{side}_neck_cpanel")
        m.place_ldu("24119", DBG, xn - 100.0, 370.0, 0.0, R_NECK_MX, custom_shape=f"nac_{side}_neck_cpanel")
        for s_x in (-1, 1):
            m.place_ldu("2780", BLACK, xn + s_x * 100.0, 360.0, -40.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780", BLACK, xn + s_x * 100.0, 360.0,  40.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Integrated Wing + Dual Tilting Nacelles W1.")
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
        "title": "V-22 Integrale W1: Ala Coperta (no Flaperon) + Motore Tilt Fusoliera + Doppia Nacella PRGB/OEI + Spinner V-22",
        "subtitle": "Scala proporzionata ~1:22: 1× XL 22172 Tilt in Fusoliera (60:1) + 2× Ralle 60T + ICDS/MWGB + 2× Nacelle XL/OEI/PRGB + Coperture Cutaway",
        "scale": "Velivolo Proporzionato ~1:22 (86 × 36 × 26 cm)",
        "exclusions": [
            "Copertura ala senza flaperon (18944 + 64782/71709) + Copertura nacelle & comandi rotore + Spinner ovoidale V-22 (44375b/6222/86500)",
            "Motore elettrico tilt XL 22172 in fusoliera (60:1 irreversibile) + 2× Ruote Libere Automatiche OEI integrate nelle PRGB",
        ],
        "pivotY": 180.0,
        "pivotZ": 0.0,
        "wormY": 92.0,
        "syncZ": 120.0,
        "ttX": 500.0,
        "nacX": 640.0,
        "rotorZ": -40.0,
        "engZ": 60.0,
        "idlerDX": round(40.0 * math.sin(owc_theta_rad), 3),
        "idlerZ": 30.0,
        "owcOutDeg": 16.6,
        "brakeY": 220.0,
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
