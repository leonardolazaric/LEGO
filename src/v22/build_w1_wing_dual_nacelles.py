"""
V-22 Osprey Integrated Study W1 v2 (Scale-True 1:17.7 | Span = 2000 LDU = 80.0 cm):
Allineamento geometrico fedele ai disegni ufficiali Bell-Boeing V-22 Osprey (Osprey1.png):
  - Interasse mozzi rotore (Span): 2000 LDU (80,0 cm) -> scala reale 1:17,7 (14,17 m / 0,80 m)
  - Spessore alare slim 4 stud: 78 LDU (3,12 cm -> 0,55 m eq. vs 0,584 m reale: -5%!)
  - Corda alare (senza flaperon): 257 LDU (10,3 cm -> 1,82 m eq. vs 1,78 m reale: +2%!)
  - Albero sincronizzato tilt 60:1 100% INTERNO al cassone alare (Y=180, Z=+86 -> ZERO sporgenza sotto l'ala!)
  - Motore Elettrico Tilt in Fusoliera (Control+ XL 22172) -> 2x Viti 4716 verticali posteriori -> 2x Ralle 60T (60:1 irreversibile)
  - Albero passante ICDS continuo dentro entrambe le ralle 60T (Y=200, Z=0) + MWGB centrale (PTO Orange + Freno Rotore Red)
  - Doppia Nacella Basculante SX (CW) & DX (CCW) proporzionata 1:17,7 (H = 798 LDU vs 808 reale: -1,2%):
      * Scarico inferiore rastremato a goccia (24119) + Presa d'aria anteriore asimmetrica ("Chin Intake" Z=-160)
      * 1x Control+ XL Motor (22172) per nacella -> Ruota Libera Automatica OEI (40-40-60) -> TAGB 12T + PRGB 3:1 (8T->24T)
      * Rotori 3 pale in scala reale (D = 1620 LDU = 64,8 cm vs 1634 reale: -0,8%! Radice larga composita + punte 65422)
      * Spinner Ovoidale Smussato V-22 in scala (3961 Dish 8x8 + 44375b Dish 6x6 + 6222 + 86500 Dome Black -> Ø 160 LDU: +1,3%!)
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
    ("sub_w1_fusoliera_motore_tilt.ldr",  "Sezione Fusoliera Centrale + Motore Elettrico Tilt XL 22172 + Trasmissione 60:1 Interna all'Ala"),
    ("sub_w1_ala_struttura_icds_mwgb.ldr","Struttura Alare Slim 4-Stud + Ralle Fisse 60T (18939) + ICDS Passante + MWGB (PTO + Freno)"),
    ("sub_w1_copertura_ala.ldr",          "Copertura Aerodinamica Ala Slim (senza Flaperon · 18944 + 64782/71709 a filo)"),
    ("sub_w1_nacella_sx_meccanica.ldr",   "Nacella SX Basculante (CW): Ralla 18938 + XL 22172 + OEI + TAGB + PRGB 3:1 + Rotore 1:17,7 + Spinner V-22"),
    ("sub_w1_carenatura_nacella_sx.ldr",  "Carenatura Nacella SX (Chin Intake + Scarico Rastremato + Copertura Comandi · Cutaway)"),
    ("sub_w1_nacella_dx_meccanica.ldr",   "Nacella DX Basculante (CCW): Ralla 18938 + XL 22172 + OEI + TAGB + PRGB 3:1 + Rotore 1:17,7 + Spinner V-22"),
    ("sub_w1_carenatura_nacella_dx.ldr",  "Carenatura Nacella DX (Chin Intake + Scarico Rastremato + Copertura Comandi · Cutaway)"),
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
        title="V-22 Osprey W1 v2 (Scala 1:17,7) - Ala Slim 4-Stud + Tilt Interno 60:1 + 2x Nacelle OEI/PRGB + Rotori 65 cm + Spinner V-22",
        author="Antigravity LEGO CAD",
    )

    # Exact Scale-True 1:17.7 V-22 geometric datums (Span = 2000 LDU = 80.0 cm, Wing Thickness = 78 LDU = 3.9 stud!):
    Y_TILT   = 200.0    # Conversion tilt axis & continuous ICDS centerline!
    Y_LO     = 160.0    # Slim wing bottom skin & lower spar plane [151..169]
    Y_HI     = 220.0    # Slim wing top skin & upper spar plane [211..229] -> Total Wing Thickness = 78 LDU (-5% vs real!)
    Y_SYNC   = 200.0    # Synchronized tilt cross-shaft 100% INSIDE the slim wing box!
    Z_WORM   = 90.0     # Clean 4716 worm -> 60T turntable mesh (8T @ Z=90 clears 18938 76.7 by 0.9 LDU!)
    Z_SYNC   = 110.0    # Exact +20 LDU aft of worm (exact 1-stud 8T-8T spur mesh -> 100% INSIDE slim rear wing box!)
    Y_WORM   = 200.0    # Vertical 4716 worm gear [180..220] centered directly on Y_TILT=200!
    X_TT     = 860.0    # Left (-860) & Right (+860) 60T Conversion Turntables!
    X_STAT_F = 840.0    # Stationary 64179 wingtip bulkheads [±830..±850]
    X_ROT_F  = 880.0    # Rotating 64179 nacelle inner backbones [±870..±890]
    X_NAC    = 1000.0   # Nacelle Centerline (Span = 2000 LDU = 80.0 cm! Rotor D = 1620 LDU = 64.8 cm -> -0.8% vs real!)
    Z_PYLON  = 0.0      # TAGB 12T/12T + OEI driven 16T + PRGB 8T pinion right on tilt axis!
    Z_ROTOR  = -40.0    # PRGB 24T Bull Gear -> Rotor Mast -> 1:17.7 Tapered Blades -> 8x8 Blunt Dome V-22 Spinner!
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

    # Flat panel smooth-face-outward orientations (smooth skin is +local Y in math Y-up!):
    R_FPANEL_TOP  = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  1.0,  0.0), ( 0.0,  0.0,  1.0))
    R_FPANEL_BOT  = orient_axes(( 1.0,  0.0,  0.0), ( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0))
    R_FPANEL_RX   = orient_axes(( 0.0, -1.0,  0.0), ( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0))
    R_FPANEL_LX   = orient_axes(( 0.0, -1.0,  0.0), (-1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0))
    R_FPANEL_FZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0, -1.0), ( 1.0,  0.0,  0.0))
    R_FPANEL_RZ   = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))
    # Curved panel 62531 / 24119 corner orientations:
    R_CPANEL_FR   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0, -1.0,  0.0))
    R_CPANEL_FL   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0,  1.0), ( 0.0,  1.0,  0.0))
    R_CPANEL_RR   = orient_axes(( 1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0), ( 0.0,  1.0,  0.0))
    R_CPANEL_RL   = orient_axes((-1.0,  0.0,  0.0), ( 0.0,  0.0, -1.0), ( 0.0, -1.0,  0.0))
    # Wing leading-edge curved panel 18944 (3-stud tall Y=[160..220], convex nose forward -Z):
    R_WING_LE     = orient_axes(( 0.0, -1.0,  0.0), ( 0.0,  0.0,  1.0), (-1.0,  0.0,  0.0))

    # ========================================================================
    # 1. Fuselage Center Saddle + Electric Control+ XL Tilt Motor (22172) + IN-WING 60:1 Worm Drive!
    # ========================================================================
    m.next_step("Sezione Fusoliera Centrale + Motore Elettrico Tilt XL 22172 + Trasmissione 60:1 Interna", "Fuselage Tilt Drive")

    for z_cr in (-60.0, 60.0, 200.0, 320.0):
        m.place_ldu("41239", DBG, 0.0, 120.0, z_cr, R_BEAM_X_HY, custom_shape="fuse_cross_bar")
    for s in (-1, 1):
        m.place_ldu("32278", DBG, s * 100.0, 140.0,  60.0, R_BEAM_Z_HY, custom_shape="fuse_base_rail_f")
        m.place_ldu("32524", DBG, s * 100.0, 140.0, 280.0, R_BEAM_Z_HY, custom_shape="fuse_base_rail_r")
        for z_cr in (-60.0, 60.0):
            m.place_ldu("6558", BLUE,  s * 100.0, 140.0, z_cr, R_PIN_Y, custom_shape="fuse_spar_pin")
        for z_cr in (200.0, 320.0):
            m.place_ldu("2780", BLACK, s * 100.0, 130.0, z_cr, R_PIN_Y, custom_shape="fuse_pin")
        # XL Motor Side Clamp Rails at X = ±60, Y_SYNC = 200, Z = [191..329]:
        m.place_ldu("32524", LBG, s * 60.0, Y_SYNC, 260.0, R_BEAM_Z_HX, custom_shape="fuse_mot_clamp_z")
        for z_mp in (220.0, 320.0):
            m.place_ldu("6558", BLUE, s * 60.0, Y_SYNC, z_mp, R_PIN_X, custom_shape="fuse_mot_pin")
        m.place_ldu("32316", LBG,   s * 80.0, 180.0, 280.0, R_BEAM_Y_HX, custom_shape="fuse_mot_post")    # Y=[131..229]
        m.place_ldu("2780",  BLACK, s * 70.0, 200.0, 280.0, R_PIN_X,     custom_shape="fuse_post_pin")
        m.place_ldu("2780",  BLACK, s * 90.0, 140.0, 280.0, R_PIN_X,     custom_shape="fuse_post_pin")
        m.place_ldu("32316", LBG,   s * 80.0, 180.0, 180.0, R_BEAM_Y_HZ, custom_shape="fuse_bearing_post")
        m.place_ldu("2780",  BLACK, s * 90.0, 140.0, 180.0, R_PIN_X,     custom_shape="fuse_post_pin")

    # ELECTRIC TILT MOTOR IN FUSELAGE: Control+ XL Motor 22172 (DBG) at (0, Y_SYNC=200, Z=+200), output -Z into in-wing sync shaft @ Z=+110!
    m.place_ldu("22172", DBG, 0.0, Y_SYNC, 200.0, R_MOT_FWD, custom_shape="fuse_tilt_motor_22172")
    m.place_ldu("3705",  BLACK,   0.0, Y_SYNC, 160.0, R_PIN_Z,  custom_shape="tilt_mot_axle")
    m.place_ldu("32270", YELLOW,  0.0, Y_SYNC, Z_SYNC + 20.0, R_GEAR_Z, custom_shape="tilt_mot_12t")
    m.place_ldu("32270", YELLOW, 20.0, Y_SYNC, Z_SYNC,        R_GEAR_X, custom_shape="tilt_sync_12t")
    m.place_ldu("32524", LBG, 0.0, Y_SYNC, 180.0, R_BEAM_X_HZ, custom_shape="fuse_tilt_bearing_bar")
    for s in (-1, 1):
        m.place_ldu("2780", BLACK, s * 60.0, Y_SYNC, 190.0, R_PIN_Z, custom_shape="fuse_post_pin")

    # Full-Span Synchronized Tilt Cross-Shaft 100% INSIDE THE SLIM 4-STUD WING BOX (X = [-845..+845], Y_SYNC = 200, Z_SYNC = +110)!
    m.place_ldu("3708", BLACK, 0.0, Y_SYNC, Z_SYNC, R_PIN_X, custom_shape="tilt_sync_axle")
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        for x_j, x_ax in ((121.0, 242.0), (363.0, 484.0), (605.0, 726.0)):
            m.place_ldu("6538b", BLACK, s * x_j,  Y_SYNC, Z_SYNC, R_GEAR_X, custom_shape="tilt_sync_join")
            m.place_ldu("3708",  BLACK, s * x_ax, Y_SYNC, Z_SYNC, R_PIN_X,  custom_shape="tilt_sync_axle")
        # Wingtip In-Wing Right-Angle Drive (ZERO OBB overlap, exact 20 LDU 8T-8T spur mesh 100% clear of nacelle cowl!):
        #   12T(X @ ±840, Y=200, Z=+110) -> 12T(Y @ ±860, Y=180, Z=+110) -> 8T(Y @ ±860, Y=160, Z=+110) -> 8T(Y @ ±860, Y=160, Z=+90) -> 4716 Worm(Y @ ±860, Y=200, Z=+90)!
        m.place_ldu("32270", YELLOW, s * (X_TT - 20.0), Y_SYNC,        Z_SYNC, R_GEAR_X, custom_shape="tilt_sync_12t")
        m.place_ldu("32270", YELLOW, s * X_TT,          Y_SYNC - 20.0, Z_SYNC, R_GEAR_Y, custom_shape=f"tilt_worm_12t_{side}")
        m.place_ldu("10928", DBG,    s * X_TT,          160.0,         Z_SYNC, R_GEAR_Y, custom_shape=f"tilt_worm_drive8t_{side}")     # X=[847.6..872.4], Z=[97.6..122.4]
        m.place_ldu("3706",  BLACK,  s * X_TT,          190.0,         Z_SYNC, R_PIN_Y,  custom_shape=f"tilt_worm_idler_axle_{side}")  # Y=[130..250]
        m.place_ldu("10928", DBG,    s * X_TT,          160.0,         Z_WORM, R_GEAR_Y, custom_shape=f"tilt_worm_8t_{side}")          # Z=[77.6..102.4] > 76.7!
        m.place_ldu("3706",  BLACK,  s * X_TT,          190.0,         Z_WORM, R_PIN_Y,  custom_shape=f"tilt_worm_axle_{side}")        # Y=[130..250]
        m.place_ldu("4716",  BLACK,  s * X_TT,          Y_WORM,        Z_WORM, R_GEAR_Y, custom_shape=f"tilt_worm_gear_{side}")        # Y=[180..220], exact mesh!

    # ========================================================================
    # 2. Slim 4-Stud Structural Wing Box (Y=[151..229], Z=[-128..+129]), Dual 60T Turntables, ICDS & MWGB
    # ========================================================================
    m.next_step("Struttura Alare Slim 4-Stud + Ralle Fisse 60T (18939) + Albero ICDS + MWGB", "Wing Structure & ICDS")

    # Central MWGB Open-Center Frame (64179 LBG at X=0, Y_TILT=200, Z=0) bolted cleanly to wing lower spars @ X=±60, Y=160!
    m.place_ldu("64179", LBG, 0.0, Y_TILT, 0.0, R_MWGB_FRAME, custom_shape="mwgb_frame")
    for s in (-1, 1):
        m.place_ldu("32524", LBG, s * 60.0, 180.0, 0.0, R_BEAM_Z_HY, custom_shape="mwgb_tie_z")
        for z_m in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, s * 60.0, 190.0, z_m, R_PIN_Y, custom_shape="mwgb_pin")
        for z_tp in (-60.0, 60.0):
            m.place_ldu("2780", BLACK, s * 60.0, 170.0, z_tp, R_PIN_Y, custom_shape="mwgb_pin")

    # Slim 4-Stud Main Wing Box Spars at Y_LO=160 & Y_HI=220, Z_FRONT=-60 & Z_MID=+60 (Full Span X=[-829..+829]!):
    for y_sp, y_spl, y_spn in ((Y_LO, 180.0, 170.0), (Y_HI, 200.0, 210.0)):
        for z_sp in (-60.0, 60.0):
            m.place_ldu("41239", DBG, 0.0, y_sp, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_ctr")
            for s in (-1, 1):
                m.place_ldu("32278", DBG, s * 280.0, y_sp, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_mid")
                m.place_ldu("32278", DBG, s * 580.0, y_sp, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_out")
                m.place_ldu("32316", DBG, s * 780.0, y_sp, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_tip")
                for x_spl in (130.0, 430.0, 730.0):
                    m.place_ldu("32523", LBG,   s * (x_spl + 10.0), y_spl, z_sp, R_BEAM_X_HY, custom_shape="wing_spar_splice")
                    m.place_ldu("2780",  BLACK, s * (x_spl - 10.0), y_spn, z_sp, R_PIN_Y, custom_shape="wing_pin")
                    m.place_ldu("2780",  BLACK, s * (x_spl + 10.0), y_spn, z_sp, R_PIN_Y, custom_shape="wing_pin")

    # Structural Slim Wing Ribs (at X = ±200, ±300, ±500, ±660, ±800 -> 100% clear of ALL joiners & splices!)
    for s in (-1, 1):
        for x_rib in (200.0, 300.0, 500.0, 660.0, 800.0):
            rx = s * x_rib
            m.place_ldu("32524", LBG, rx, 180.0, 0.0, R_BEAM_Z_HY, custom_shape="wing_rib_lo")
            m.place_ldu("32524", LBG, rx, 200.0, 0.0, R_BEAM_Z_HX, custom_shape="wing_rib_hi")
            for z_rp in (-60.0, 60.0):
                m.place_ldu("2780", BLACK, rx, 170.0, z_rp, R_PIN_Y, custom_shape="wing_pin")
                m.place_ldu("2780", BLACK, rx, 210.0, z_rp, R_PIN_Y, custom_shape="wing_pin")
            # Internal Rear Tilt-Sync Bearing Bracket offset +20 LDU outboard at X=±320 & ±680, Y=200 (pinned @ Z=+40 -> 20 LDU clear of wing_pin!)
            if x_rib in (300.0, 660.0):
                bx = s * (x_rib + 20.0)
                m.place_ldu("32524", BLUE,  bx,             200.0, 100.0, R_BEAM_Z_HX, custom_shape="wing_tilt_bearing")  # Z=[31..169], holds Z=+110!
                m.place_ldu("2780",  BLACK, s * (x_rib+10), 200.0,  40.0, R_PIN_X,     custom_shape="wing_tilt_pin")

    # Left & Right Stationary Wingtip 60T Conversion Bulkheads (64179 @ X=±840 + 18939 @ X=±860 + Clean In-Wing Worm Cage!):
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        m.place_ldu("64179", LBG, s * X_STAT_F, Y_TILT, 0.0, R_FRAME_VERT, custom_shape=f"wing_spindle_frame_{side}")
        for y_a in (Y_LO, Y_HI):
            for z_a in (-60.0, 60.0):
                m.place_ldu("2780", BLACK, s * (X_STAT_F - 10.0), y_a, z_a, R_PIN_X, custom_shape="wing_spindle_pin")
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(s), 0.0, 0.0), (0.0, -float(s), 0.0))
        m.place_ldu("18939", LBG, s * X_TT, Y_TILT, 0.0, R_TT, custom_shape=f"wing_tt60_base_{side}")
        for dy_p in (-20.0, 0.0):
            for z_p in (-50.0, 50.0):
                m.place_ldu("2780", BLACK, s * X_STAT_F, Y_TILT + dy_p, z_p, R_PIN_Z, custom_shape=f"wing_tt_pin_{side}")
        # Clean Non-Overlapping Worm & Idler Bearing Cage:
        #   Caps @ X=±860, Y=140 & 240, Z=+130 (5L 32316 -> Z=[81..179] > 76.7, holds Z=90, Z=110 & Z=170!)
        #   Vertical Post @ X=±840, Y=180, Z=+170 (7L 32524 -> Y=[111..249], Z=[161..179])
        #   Inboard Tie Arm @ X=±820, Y=180, Z=+110 (9L 40490 -> Z=[21..199], pins to wing_rib_lo @ Z=40 & post @ Z=170!)
        for y_wb in (140.0, 240.0):
            m.place_ldu("32316", BLUE, s * X_TT, y_wb, 130.0, R_BEAM_Z_HY, custom_shape=f"wing_worm_cap_{side}")
            m.place_ldu("2780",  BLACK, s * 850.0, y_wb, 170.0, R_PIN_X,   custom_shape="wing_worm_pin")
        m.place_ldu("32524", BLUE,  s * 840.0, 180.0, 170.0, R_BEAM_Y_HX, custom_shape=f"wing_worm_post_{side}")
        m.place_ldu("40490", BLUE,  s * 820.0, 180.0, 110.0, R_BEAM_Z_HX, custom_shape=f"wing_worm_arm_{side}")
        m.place_ldu("2780",  BLACK, s * 830.0, 180.0, 170.0, R_PIN_X,     custom_shape="wing_worm_pin")
        m.place_ldu("2780",  BLACK, s * 810.0, 180.0,  40.0, R_PIN_X,     custom_shape="wing_worm_pin")

    # Continuous Interconnect Drive Shaft (ICDS) passing UNBROKEN THROUGH BOTH 60T TURNTABLES from X=-987 to X=+987!
    m.place_ldu("3708", BLACK, 0.0, Y_TILT, 0.0, R_PIN_X, custom_shape="icds_shaft")
    for s in (-1, 1):
        m.place_ldu("6538b", BLACK, s * 121.0, Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3708",  BLACK, s * 242.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")
        m.place_ldu("6538b", BLACK, s * 363.0, Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3708",  BLACK, s * 484.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")
        m.place_ldu("6538b", BLACK, s * 605.0, Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3706",  BLACK, s * 666.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")
        m.place_ldu("6538b", BLACK, s * 727.0, Y_TILT, 0.0, R_GEAR_X, custom_shape="icds_joiner")
        m.place_ldu("3708",  BLACK, s * 867.0, Y_TILT, 0.0, R_PIN_X,  custom_shape="icds_shaft")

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
    # 3. Slim 4-Stud Aerodynamic Wing Cover WITHOUT Flaperons (Flush Skins @ Y_LO=160 & Y_HI=220 + Rounded Leading Edge 18944!)
    # ========================================================================
    m.next_step("Copertura Aerodinamica Ala Slim 4-Stud senza Flaperon (18944 + 64782/71709 a filo)", "Wing Cover")

    for s in (-1, 1):
        for x_sk, tag_sk in ((210.0, "inb"), (432.0, "mid"), (654.0, "outb")):
            m.place_ldu("64782", LBG, s * x_sk, Y_HI, 0.0, R_FPANEL_TOP, custom_shape=f"wing_skin_top_{tag_sk}")
            m.place_ldu("64782", DBG, s * x_sk, Y_LO, 0.0, R_FPANEL_BOT, custom_shape=f"wing_skin_bot_{tag_sk}")
        for x_sp in (200.0, 500.0, 660.0):
            m.place_ldu("2780", BLACK, s * x_sp, Y_HI - 10.0, -40.0, R_PIN_Y, custom_shape="wing_cover_pin")
            m.place_ldu("2780", BLACK, s * x_sp, Y_LO + 10.0, -40.0, R_PIN_Y, custom_shape="wing_cover_pin")
        # Flush Rear-Chord Cover Panels covering the internal tilt_sync shaft (Z=+108) cleanly from Z=+70 to Z=+130!
        for x_rk in (180.0, 322.0, 464.0, 606.0, 748.0):
            m.place_ldu("71709", DBG, s * x_rk, Y_HI, 100.0, R_FPANEL_TOP, custom_shape="wing_rear_top")
            m.place_ldu("71709", DBG, s * x_rk, Y_LO, 100.0, R_FPANEL_BOT, custom_shape="wing_rear_bot")
        for x_rp in (251.0, 393.0, 535.0, 677.0):
            m.place_ldu("2780", BLACK, s * x_rp, Y_HI, 100.0, R_PIN_X, custom_shape="wing_cover_pin")
            m.place_ldu("2780", BLACK, s * x_rp, Y_LO, 100.0, R_PIN_X, custom_shape="wing_cover_pin")
        # Rounded Wing Leading Edge (3x 18944 3x13 Curved DBG per wing half: X=[81..859], Y=[160..220], Z=[-128..-91]!):
        for x_le in (210.0, 470.0, 730.0):
            m.place_ldu("18944", DBG, s * x_le, 190.0, -100.0, R_WING_LE, custom_shape="wing_le_main")
        # Leading-edge pins at X stations 100% clear of ribs (200,300,500,660,800) & splices (120,140,420,440,720,740)!
        for x_lp in (180.0, 340.0, 540.0, 620.0, 760.0):
            m.place_ldu("2780", BLACK, s * x_lp, Y_LO, -70.0, R_PIN_Z, custom_shape="wing_le_pin")

    # ========================================================================
    # 4 & 5. Left (-X, CW) & Right (+X, CCW) Scale-True 1:17.7 Tilting Nacelles
    # ========================================================================
    owc_theta_deg = math.degrees(math.asin(math.sqrt(700.0) / 40.0))  # 41.4096 deg
    owc_theta_rad = math.radians(owc_theta_deg)

    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        sec_mech  = "Left Nacelle Mech"  if s < 0 else "Right Nacelle Mech"
        sec_cover = "Left Nacelle Cover" if s < 0 else "Right Nacelle Cover"
        xn = s * X_NAC  # ±1000 LDU -> Span = 2000 LDU = 80.0 cm!

        # ---- 4A. NACELLE INTERNAL MECHANICS ----
        m.next_step(f"Nacella {side} 1:17,7: Ralla 18938 + XL 22172 + OEI + TAGB + PRGB 3:1 + Rotore 65 cm + Spinner 8x8", sec_mech)

        # 1) Rotating 60T Turntable Top (18938 Black) @ X=±860 + Rotating 64179 Backbone @ X=±880:
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(s), 0.0, 0.0), (0.0, -float(s), 0.0))
        m.place_ldu("18938", BLACK, s * X_TT, Y_TILT, 0.0, R_TT, custom_shape=f"nac_{side}_tt60_top")
        m.place_ldu("64179", BLACK, s * X_ROT_F, Y_TILT, 0.0, R_FRAME_VERT, custom_shape=f"nac_{side}_backbone")
        for dy_p in (-20.0, 0.0, 20.0):
            for z_p in (-50.0, 50.0):
                m.place_ldu("2780", BLACK, s * X_ROT_F, Y_TILT + dy_p, z_p, R_PIN_Z, custom_shape=f"nac_{side}_tt_pin")

        # 2) Scale-True Structural Nacelle Truss (5 Decks @ Y=-100, 100, 240, 340, 440 -> H=798 LDU total!):
        for y_dk in (-100.0, 100.0, 240.0, 340.0, 440.0):
            m.place_ldu("32524", DBG, xn, y_dk, 0.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_deck_z")
            part_dx = "40490" if y_dk in (-100.0, 340.0) else "32524"
            for z_br in (-60.0, 60.0):
                m.place_ldu(part_dx, LBG, xn, y_dk + 20.0, z_br, R_BEAM_X_HY, custom_shape=f"nac_{side}_deck_x")
        for y_dk in (-100.0, 100.0, 240.0, 340.0, 440.0):
            m.place_ldu("2780", BLACK, xn, y_dk + 10.0, -60.0, R_PIN_Y, custom_shape=f"nac_{side}_pin")
            if y_dk in (-100.0, 240.0, 340.0, 440.0):
                m.place_ldu("2780", BLACK, xn, y_dk + 10.0, 60.0, R_PIN_Y, custom_shape=f"nac_{side}_pin")

        # Rigid Box-Cantilever Bridges tying Rotating 64179 (±880, Y=[150..250]) -> Nacelle Core (±1000)!
        # Lower cleats sit at Y=120 (20 LDU below OEI gears @ Y=140!) -> ZERO overlap with eng_16t / owc_idler!
        for y_cb, y_br in ((160.0, 120.0), (240.0, 220.0)):
            for z_cb in (-40.0, 40.0):
                if y_cb == 160.0 and z_cb > 0.0:
                    m.place_ldu("32523", DBG,   s * 920.0, 140.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever")
                    m.place_ldu("2780",  BLACK, s * 890.0, 160.0, z_cb, R_PIN_X,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("32316", LBG,   s * 960.0, 120.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
                    m.place_ldu("2780",  BLACK, s * 940.0, 130.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("2780",  BLACK, xn,        110.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_pin")
                elif y_cb == 160.0:
                    m.place_ldu("32316", DBG,   s * 940.0, 140.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever")
                    m.place_ldu("2780",  BLACK, s * 890.0, 160.0, z_cb, R_PIN_X,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("32523", LBG,   s * 980.0, 120.0, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
                    m.place_ldu("2780",  BLACK, s * 960.0, 130.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("2780",  BLACK, xn,        110.0, z_cb, R_PIN_Y,     custom_shape=f"nac_{side}_cant_pin")
                else:
                    m.place_ldu("32316", DBG,   s * 940.0, y_cb, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cantilever")
                    m.place_ldu("2780",  BLACK, s * 890.0, y_cb, z_cb, R_PIN_X,     custom_shape=f"nac_{side}_cant_pin")
                    m.place_ldu("32523", LBG,   s * 980.0, y_br, z_cb, R_BEAM_X_HY, custom_shape=f"nac_{side}_cant_cleat")
                    m.place_ldu("2780",  BLACK, s * 960.0, 0.5 * (y_cb + y_br), z_cb, R_PIN_Y, custom_shape=f"nac_{side}_cant_pin")
                    if z_cb > 0.0:
                        m.place_ldu("2780", BLACK, xn, 230.0, z_cb, R_PIN_Y, custom_shape=f"nac_{side}_cant_pin")

        # 4 Vertical Corner Tie-Rods at (xn ± 60, Z = ±60) spanning Y=[-80..+460] with single mid-joiner @ Y=200 (ZERO deck overlap!):
        for sx_c in (-60.0, 60.0):
            for sz_c in (-60.0, 60.0):
                m.place_ldu("3708",  BLACK, xn + sx_c,  60.0, sz_c, R_PIN_Y,  custom_shape=f"nac_{side}_tie_rod")   # Y=[-60..+180]
                m.place_ldu("6538b", BLACK, xn + sx_c, 200.0, sz_c, R_GEAR_Y, custom_shape=f"nac_{side}_tie_join")  # Y=[180..220]
                m.place_ldu("3708",  BLACK, xn + sx_c, 340.0, sz_c, R_PIN_Y,  custom_shape=f"nac_{side}_tie_rod")   # Y=[220..460]
                for y_b in (-60.0, -40.0, -20.0, 0.0, 20.0, 40.0, 60.0, 80.0, 280.0, 300.0, 320.0, 380.0, 400.0, 420.0):
                    m.place_ldu("3713", LBG, xn + sx_c, y_b, sz_c, R_GEAR_Y, custom_shape=f"nac_{side}_tie_bush")

        # 3) Control+ XL Drive Motor (22172, DBG) inside lower nacelle at (xn, Y=80, Z_XL=+60): body Y=[-70..+90]!
        m.place_ldu("22172", DBG, xn, 80.0, Z_XL, R_MOT_UP, custom_shape=f"nac_{side}_xl_22172")
        for dx_m in (-20.0, 20.0):
            m.place_ldu("2780", BLACK, xn + dx_m, -70.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_xl_pin")
            m.place_ldu("2780", BLACK, xn + dx_m,  90.0, Z_XL, R_PIN_Y, custom_shape=f"nac_{side}_xl_pin")

        # 4) AUTOMATIC ONE-WAY OVERRUNNING CLUTCH (Ruota Libera OEI) at Y=140 between XL Motor (Z=+60) & Pylon Shaft (Z=0)!
        x_idl = xn + s * 40.0 * math.sin(owc_theta_rad)
        z_idl = Z_XL - 40.0 * math.cos(owc_theta_rad)
        x_arm = 0.5 * (xn + x_idl)
        z_arm = 0.5 * (Z_XL + z_idl)
        R_OWC_ARM = rot_y_mat(-s * owc_theta_deg)

        m.place_ldu("3705",  BLACK, xn, 125.0, Z_XL, R_PIN_Y,  custom_shape=f"nac_{side}_eng_axle")
        m.place_ldu("94925", BLACK, xn, 140.0, Z_XL, R_GEAR_Y, custom_shape=f"nac_{side}_eng_16t")
        m.place_ldu("32523", ORANGE, x_arm, 160.0, z_arm, R_OWC_ARM, custom_shape=f"nac_{side}_owc_arm")
        m.place_ldu("6558",  BLUE,   x_idl, 140.0, z_idl, R_PIN_Y,   custom_shape=f"nac_{side}_owc_idler_pin")
        m.place_ldu("6542b", DBG,    x_idl, 140.0, z_idl, R_GEAR_Y,  custom_shape=f"nac_{side}_owc_idler_16t")
        m.place_ldu("4519",  BLACK, xn + s * 40.0, 145.0, Z_XL, R_PIN_Y,  custom_shape=f"nac_{side}_owc_stop_axle")
        m.place_ldu("3713",  BLUE,  xn + s * 40.0, 160.0, Z_XL, R_GEAR_Y, custom_shape=f"nac_{side}_owc_stop_post")

        # 5) TAGB Coaxial Bevel Pair (12T -> 12T right on tilt axis Y_TILT=200, Z=0!) + PRGB 3:1 (8T -> 24T @ Y=280)!
        m.place_ldu("32270", YELLOW, xn - s * 20.0, Y_TILT, Z_PYLON, R_GEAR_X, custom_shape="icds_tagb_12t")
        m.place_ldu("3708",  BLACK,  xn,            220.0,  Z_PYLON, R_PIN_Y,  custom_shape=f"nac_{side}_pylon_axle")
        m.place_ldu("94925", LBG,    xn,            140.0,  Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_16t")
        m.place_ldu("32270", YELLOW, xn,            220.0,  Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_12t")
        m.place_ldu("10928", DBG,    xn,            280.0,  Z_PYLON, R_GEAR_Y, custom_shape=f"nac_{side}_pylon_8t")

        # 6) PRGB Rotor Mast (Z_ROTOR=-40 -> 8T/24T 3:1 @ Y=280!) + 28T Swashplate (@ Y=400) + Scale-True 1620 LDU Proprotor (@ Y=550!) + 8x8 Blunt Dome Spinner!
        m.place_ldu("3708",  BLACK,  xn, 360.0, Z_ROTOR, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_axle")
        m.place_ldu("6538b", BLACK,  xn, 490.0, Z_ROTOR, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_join")
        m.place_ldu("3706",  BLACK,  xn, 550.0, Z_ROTOR, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_axle")
        m.place_ldu("3648b", LBG,    xn, 280.0, Z_ROTOR, R_GEAR_Y, custom_shape=f"nac_{side}_rotor_24t")
        m.place_ldu("99009", LBG,    xn, 400.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_swash_stat")
        m.place_ldu("99010", BLACK,  xn, 400.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_swash_rot")
        m.place_ldu("44374", LBG,    xn, 550.0, Z_ROTOR, R_ID,     custom_shape=f"nac_{side}_rotor_yoke")

        # SCALE-TRUE 1:17.7 TAPERED V-22 PROPROTOR BLADES (Radius = 810 LDU -> D = 1620 LDU = 64.8 cm, -0.8% vs Real V-22!)
        for k_b in range(3):
            ang_deg = k_b * 120.0 + (30.0 if s < 0 else 90.0)
            ang_rad = math.radians(ang_deg)
            ca, sa = math.cos(ang_rad), math.sin(ang_rad)
            R_RAD_AX = orient_axes((sa, 0.0, ca), (0.0, 1.0, 0.0), (-ca, 0.0, sa))
            R_RAD_BM = orient_axes((-ca, 0.0, sa), (0.0, 1.0, 0.0), (sa, 0.0, ca))
            R_BL     = orient_axes((-ca, 0.0, sa), (-sa, 0.0, -ca), (0.0, 1.0, 0.0))
            m.place_ldu("3708",  BLACK, xn + 140.0 * sa, 550.0, Z_ROTOR + 140.0 * ca, R_RAD_AX, custom_shape=f"nac_{side}_rotor_blade_axle")
            m.place_ldu("32278", BLACK, xn + 290.0 * sa, 550.0, Z_ROTOR + 290.0 * ca, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_spar")
            m.place_ldu("32524", DBG,   xn + 230.0 * sa - 20.0 * ca, 550.0, Z_ROTOR + 230.0 * ca + 20.0 * sa, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_cuff")
            m.place_ldu("32316", DBG,   xn + 210.0 * sa + 20.0 * ca, 550.0, Z_ROTOR + 210.0 * ca - 20.0 * sa, R_RAD_BM, custom_shape=f"nac_{side}_rotor_root_cuff")
            m.place_ldu("32523", BLACK, xn + 440.0 * sa, 530.0, Z_ROTOR + 440.0 * ca, R_RAD_BM, custom_shape=f"nac_{side}_rotor_tip_splice")
            m.place_ldu("2780",  BLACK, xn + 420.0 * sa, 540.0, Z_ROTOR + 420.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("2780",  BLACK, xn + 460.0 * sa, 540.0, Z_ROTOR + 460.0 * ca, R_PIN_Y,  custom_shape=f"nac_{side}_rotor_pin")
            m.place_ldu("65422", BLACK, xn + 470.0 * sa, 550.0, Z_ROTOR + 470.0 * ca, R_BL,     custom_shape=f"nac_{side}_rotor_airfoil_65422")

        # SCALE-TRUE 1:17.7 V-22 BLUNT OVOID DOME SPINNER (Base Ø 160 LDU = +1.3% vs real!)
        m.place_ldu("3961",   DBG,   xn, 584.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dish8")
        m.place_ldu("44375b", DBG,   xn, 600.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dish6")
        m.place_ldu("6222",   DBG,   xn, 624.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_cyl4")
        m.place_ldu("86500",  BLACK, xn, 624.0, Z_ROTOR, R_ID, custom_shape=f"nac_{side}_rotor_spinner_dome4")

        # ---- 4B. SCALE-TRUE AERODYNAMIC NACELLE COVER (Tapered Lower Exhaust + Forward Chin Intake + Tapered Controls Shroud!) ----
        m.next_step(f"Carenatura Nacella {side} 1:17,7 (Chin Intake + Scarico Rastremato + Copertura Comandi)", sec_cover)

        for sx_p, r_fc, r_rc, r_fp in (
            (-1, R_CPANEL_FL, R_CPANEL_RL, R_FPANEL_LX),
            ( 1, R_CPANEL_FR, R_CPANEL_RR, R_FPANEL_RX),
        ):
            xp = xn + sx_p * 100.0
            m.place_ldu("62531", DBG, xp,  50.0, -80.0, r_fc, custom_shape=f"nac_{side}_cpanel_lo")
            m.place_ldu("62531", DBG, xp,  50.0,  80.0, r_rc, custom_shape=f"nac_{side}_cpanel_lo")
            m.place_ldu("62531", LBG, xp, 270.0, -80.0, r_fc, custom_shape=f"nac_{side}_cpanel_hi")
            m.place_ldu("62531", LBG, xp, 270.0,  80.0, r_rc, custom_shape=f"nac_{side}_cpanel_hi")
            if sx_p == s:
                m.place_ldu("64782", DBG, xp,  50.0, 0.0, r_fp, custom_shape=f"nac_{side}_fpanel_lo")
                m.place_ldu("64782", LBG, xp, 270.0, 0.0, r_fp, custom_shape=f"nac_{side}_fpanel_hi")
            else:
                m.place_ldu("71709", DBG, xp,  10.0, 0.0, r_fp, custom_shape=f"nac_{side}_fpanel_lo_in")
                m.place_ldu("71709", DBG, xp, 320.0, 0.0, r_fp, custom_shape=f"nac_{side}_fpanel_hi_in")
            # Flush Side-Mount Brackets (Y=-60 & Y=340 -> clear of tail_cpanel @ Y=-100 & neck_cpanel @ Y=400!)
            for y_st, y_dp in ((-60.0, -70.0), (340.0, 350.0)):
                m.place_ldu("32524", DBG if y_st < 0 else LBG, xn + sx_p * 80.0, y_st, 0.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_cover_bracket")
                for z_dp in (-60.0, 60.0):
                    m.place_ldu("2780", BLACK, xn + sx_p * 80.0, y_dp, z_dp, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
                for z_cp in (-40.0, 40.0):
                    m.place_ldu("2780", BLACK, xn + sx_p * 90.0, y_st, z_cp, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")

        # TAPERED LOWER EXHAUST TEARDROP TAIL (2x 24119 DBG @ Y=-100 -> Y=[-149..-90], 1 LDU clear below deck_x @ -80!)
        R_TAIL_PX = orient_axes(( 1.0, 0.0,  0.0), (0.0, -1.0, 0.0), ( 0.0, 0.0, -1.0))
        R_TAIL_MX = orient_axes((-1.0, 0.0,  0.0), (0.0, -1.0, 0.0), ( 0.0, 0.0,  1.0))
        m.place_ldu("24119", DBG,   xn + 100.0, -100.0, 0.0, R_TAIL_PX, custom_shape=f"nac_{side}_tail_cpanel")
        m.place_ldu("24119", DBG,   xn - 100.0, -100.0, 0.0, R_TAIL_MX, custom_shape=f"nac_{side}_tail_cpanel")
        # Exhaust nozzle bridge physically tied to both tapered tail cowls @ Y=-140!
        m.place_ldu("32524", BLACK, xn,         -140.0, 0.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_exhaust_nozzle")  # X=[xn-69..xn+69], flush inside tail cowls!
        for s_x in (-1, 1):
            m.place_ldu("2780", BLACK, xn + s_x * 100.0, -85.0, -20.0, R_PIN_Y, custom_shape=f"nac_{side}_tail_pin")
            m.place_ldu("2780", BLACK, xn + s_x * 100.0, -85.0,  20.0, R_PIN_Y, custom_shape=f"nac_{side}_tail_pin")

        # ASYMMETRIC FORWARD CHIN AIR INTAKE (Flush pinned lips @ Y=-20 & +140, Z=-160; cheeks @ Z=-120 clear of lips!)
        m.place_ldu("32524", BLACK, xn,  -20.0, -160.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_intake_lip_lo")
        m.place_ldu("32524", BLACK, xn,  140.0, -160.0, R_BEAM_X_HY, custom_shape=f"nac_{side}_intake_lip_hi")
        m.place_ldu("71709", DBG,   xn,   60.0, -160.0, R_FPANEL_FZ, custom_shape=f"nac_{side}_intake_scoop")  # Y=[-10..+130], flush between lips!
        for s_x in (-1, 1):
            m.place_ldu("32523", DBG,   xn + s_x * 60.0, -20.0, -120.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_intake_cheek")  # Z=[-149..-91]
            m.place_ldu("32523", DBG,   xn + s_x * 60.0, 140.0, -120.0, R_BEAM_Z_HY, custom_shape=f"nac_{side}_intake_cheek")
            m.place_ldu("2780",  BLACK, xn + s_x * 60.0, -20.0, -150.0, R_PIN_Z,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 60.0, 140.0, -150.0, R_PIN_Z,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 60.0, -20.0,  -95.0, R_PIN_Z,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 60.0, 140.0,  -95.0, R_PIN_Z,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, -10.0, -160.0, R_PIN_Y,     custom_shape=f"nac_{side}_intake_pin")
            m.place_ldu("2780",  BLACK, xn + s_x * 20.0, 130.0, -160.0, R_PIN_Y,     custom_shape=f"nac_{side}_intake_pin")

        # Smooth Front Upper Shroud & Rear Exhaust Spine (Z=-120 Front Upper, Z=+120 Rear):
        m.place_ldu("64782", LBG,   xn, 270.0, -120.0, R_FPANEL_FZ, custom_shape=f"nac_{side}_front_shroud")
        m.place_ldu("64782", DBG,   xn,  50.0,  120.0, R_FPANEL_RZ, custom_shape=f"nac_{side}_rear_lo")
        m.place_ldu("64782", LBG,   xn, 270.0,  120.0, R_FPANEL_RZ, custom_shape=f"nac_{side}_rear_shroud")
        for s_x in (-1, 1):
            for y_fp in (0.0, 100.0, 220.0, 320.0):
                m.place_ldu("2780", BLACK, xn + s_x * 60.0, y_fp,  120.0, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")
            for y_fp in (220.0, 320.0):
                m.place_ldu("2780", BLACK, xn + s_x * 60.0, y_fp, -120.0, R_PIN_X, custom_shape=f"nac_{side}_cover_pin")

        # UPPER TAPERED ROTOR CONTROLS SHROUD (Stepping smoothly inward Y=390..510 -> 40 LDU clear below blades @ Y=550!)
        R_NECK_PX = orient_axes(( 1.0, 0.0,  0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0,  1.0))
        R_NECK_MX = orient_axes((-1.0, 0.0,  0.0), (0.0, 1.0, 0.0), ( 0.0, 0.0, -1.0))
        R_NECK_FZ = orient_axes(( 0.0, 0.0, -1.0), (0.0, 1.0, 0.0), ( 1.0, 0.0,  0.0))
        R_NECK_RZ = orient_axes(( 0.0, 0.0,  1.0), (0.0, 1.0, 0.0), (-1.0, 0.0,  0.0))
        m.place_ldu("24119", LBG, xn + 100.0, 400.0, 0.0, R_NECK_PX, custom_shape=f"nac_{side}_neck_cpanel")
        m.place_ldu("24119", LBG, xn - 100.0, 400.0, 0.0, R_NECK_MX, custom_shape=f"nac_{side}_neck_cpanel")
        m.place_ldu("24119", DBG, xn, 470.0, -100.0, R_NECK_FZ, custom_shape=f"nac_{side}_neck_cpanel_fb")
        m.place_ldu("24119", DBG, xn, 470.0,  100.0, R_NECK_RZ, custom_shape=f"nac_{side}_neck_cpanel_fb")
        for s_x in (-1, 1):
            m.place_ldu("2780", BLACK, xn + s_x * 100.0, 390.0, -40.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780", BLACK, xn + s_x * 100.0, 390.0,  40.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
        for s_z in (-1, 1):
            m.place_ldu("2780", BLACK, xn - 40.0, 460.0, s_z * 100.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")
            m.place_ldu("2780", BLACK, xn + 40.0, 460.0, s_z * 100.0, R_PIN_Y, custom_shape=f"nac_{side}_cover_pin")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Scale-True 1:17.7 Integrated Wing + Dual Tilting Nacelles W1 v2.")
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
        "title": "V-22 Integrale W1 v2 (Scala 1:17,7): Ala Slim 4-Stud + Tilt Interno 60:1 + 2× Nacelle OEI/PRGB + Rotori 65 cm",
        "subtitle": "Allineato 1:1 ai blueprint Osprey1.png: Ala 4-stud (-5%) + Tilt XL interno + Nacelle rastremate con Chin Intake + Pale 65 cm (-0,8%) + Spinner 8×8",
        "scale": "Scala Reale 1:17,7 (145 × 65 × 32 cm)",
        "exclusions": [
            "Ala slim 4 stud (spessore -5%, corda +2%, zero flaperon) · Albero tilt 60:1 100% interno al cassone alare",
            "Motore XL Tilt in fusoliera + 2× Nacelle XL/OEI/PRGB con Chin Intake, scarico rastremato, pale 65 cm e spinner 8×8",
        ],
        "pivotY": 200.0,
        "pivotZ": 0.0,
        "wormY": 200.0,
        "wormZ": 90.0,
        "syncY": 200.0,
        "syncZ": 110.0,
        "ttX": 860.0,
        "nacX": 1000.0,
        "rotorZ": -40.0,
        "engZ": 60.0,
        "idlerDX": round(40.0 * math.sin(owc_theta_rad), 3),
        "idlerZ": 30.0,
        "owcOutDeg": 16.6,
        "brakeY": 240.0,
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
