"""
V-22 Osprey Study 2 (v22_s2):
Isolated Hollow Fuselage + Closed Non-Opening Rear Cargo Ramp + Twin-Fin H-Tail Empennage
(NO wing, NO nacelles, NO rotors — isolated airframe structure calibrated to Osprey1.png).

Scale: ~1:25 Airframe Scale (L = 86 studs = 68.8 cm, Cabin W = 12 studs, Sponsons W = 20 studs, H-Tail W = 30 studs).
Colors: Laboratory palette (LBG 12 ring frames F1-F12 & H-tail spars, Black/DBG longerons,
        Tan cabin deck floor, Orange wing-stow carousel saddle, Red elevators/rudders, White 1-click removable thin skin).
"""

from __future__ import annotations

import argparse
import os
import sys
from typing import Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import (
    BLACK,
    DBG,
    LBG,
    ORANGE,
    R_LONG_Z,
    R_PIN_X,
    R_RIB_Y,
    RED,
    TAN,
    WHITE,
    finalize_study,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_scheletro_fusoliera.ldr", "Scheletro cavo: 12 centine ad anello (F1-F12), 4 longheroni, sella rotazione ala & rampa chiusa fissa"),
    ("sub_coda_h_tail.ldr",         "Coda bideriva ad H leggera: stabilizzatore 2 longheroni, doppie derive, equilibratore & timoni Red"),
    ("sub_sponson_laterali.ldr",    "Sponson laterali carenati cavi (telaio LBG + carenatura White)"),
    ("sub_pelle_sx.ldr",            "Pelle esterna sottile Sinistra & muso (White, rimovibile con 1 clic)"),
    ("sub_pelle_dx.ldr",            "Pelle esterna sottile Destra (White, rimovibile con 1 clic)"),
    ("sub_dorso_chiuso.ldr",        "Dorso superiore e ventre posteriore fisso chiuso / non apribile (White, rimovibile con 1 clic)"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "H-Tail Empennage":
        return "sub_coda_h_tail.ldr"
    if sec == "Sponsons":
        return "sub_sponson_laterali.ldr"
    if sec == "Skin Port":
        return "sub_pelle_sx.ldr"
    if sec == "Skin Starboard":
        return "sub_pelle_dx.ldr"
    if sec == "Spine & Closed Ramp Skin":
        return "sub_dorso_chiuso.ldr"
    return "sub_scheletro_fusoliera.ldr"


# Calibrated to Osprey1.png side + top profile (L = 86 studs = 68.8 cm)
# (sz, keel_y, top_y, belly_hw, bulge_hw, deck_hw)
FUSELAGE_TABLE = [
    (0,   7, 11, 2, 2, 1),
    (3,   5, 14, 3, 4, 2),
    (6,   3, 18, 4, 5, 3),   # F1 Cockpit chin
    (12,  2, 23, 5, 6, 5),   # F2 Cockpit rear / windshield crest
    (18,  2, 24, 5, 6, 5),   # F3
    (24,  2, 24, 5, 6, 5),   # F4 Forward wing-stow ring
    (30,  2, 24, 5, 6, 5),   # F5 Mid wing-stow ring
    (36,  2, 24, 5, 6, 5),   # F6 Aft wing-stow ring
    (42,  2, 23, 5, 6, 5),   # F7 Cabin bay
    (48,  2, 22, 5, 6, 5),   # F8 Ramp threshold
    (55,  5, 22, 4, 5, 4),   # F9 Sloping closed ramp mid
    (62,  8, 22, 4, 5, 4),   # F10 Closed ramp hinge closure
    (70, 10, 22, 3, 4, 3),   # F11 Aft tail boom
    (78, 12, 22, 3, 4, 3),   # F12 H-Tail root bulkhead
    (85, 16, 20, 2, 2, 2),   # Tailcone extremity
]


def fus_station(sz: int) -> Tuple[int, int, int, int, int]:
    if sz <= FUSELAGE_TABLE[0][0]:
        return FUSELAGE_TABLE[0][1:]
    if sz >= FUSELAGE_TABLE[-1][0]:
        return FUSELAGE_TABLE[-1][1:]
    for i in range(len(FUSELAGE_TABLE) - 1):
        a, b = FUSELAGE_TABLE[i], FUSELAGE_TABLE[i + 1]
        if a[0] <= sz <= b[0]:
            f = (sz - a[0]) / max(1, b[0] - a[0])
            return tuple(round(a[k] + f * (b[k] - a[k])) for k in range(1, 6))
    return FUSELAGE_TABLE[-1][1:]


def build_s2_fuselage_tail() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Study 2 - Fusoliera Cava con Coda ad H e Portellone Chiuso Fisso (senza ala)",
        author="Antigravity LEGO CAD",
    )

    Y_STR_HI = 17.5   # -140 LDU (main top longerons)
    Y_STR_LO =  7.5   #  -60 LDU (lower belly longerons)
    FRAME_SZ = (6, 12, 18, 24, 30, 36, 42, 48, 55, 62, 70, 78)

    # ========================================================================
    # 1. Hollow Skeleton: 12 Ring Frames + 4 Longerons + Wing-Stow Saddle + Fixed Ramp Braces
    # ========================================================================
    m.next_step("12 Centine cave (F1-F12), 4 longheroni continui, sella carosello ala & chiusura rampa", "Fuselage Skeleton")

    def long_z(pk: str, col: int, sx: int, cy: float, sz0: int, nL: int, tag: str):
        return m.place_free(pk, col, cx_stud=sx + 0.5, cy_plate=cy, cz_stud=sz0 + nL * 0.5, rot=R_LONG_Z, custom_shape=tag)

    # A) Twin Upper Longerons (sx = -4, +3 for sz=6..65 before bw narrows to 4 at sz=66!)
    hi_segs = [(6, 15, "32278"), (21, 13, "41239"), (34, 13, "41239"), (47, 11, "32525"), (58, 7, "32524")]
    hi_splices = [19, 32, 45, 56]
    for sx_u in (-4, 3):
        sx_in = -3 if sx_u == -4 else 2
        for sz0, nL, pk in hi_segs:
            long_z(pk, BLACK, sx_u, Y_STR_HI, sz0, nL, "fus_long_hi")
        for s_sp in hi_splices:
            long_z("32523", DBG, sx_in, Y_STR_HI, s_sp, 3, "fus_splice")
            px = (sx_u + sx_in + 1) * 0.5
            for k in range(3):
                m.place_free("2780", BLACK, cx_stud=px, cy_plate=Y_STR_HI, cz_stud=s_sp + k + 0.5, rot=R_PIN_X, custom_shape="pin_x")

    # Aft tail-boom extension of Upper Longerons (sx = -2, +1, sz = 63..78 -> overlaps Main 58..65 at 63, 64!)
    for sx_a in (-2, 1):
        long_z("32278", BLACK, sx_a, Y_STR_HI, 63, 15, "fus_long_hi_aft")
    for sx_br, px1, px2 in ((-3, -3.0, -2.0), (2, 3.0, 2.0)):
        long_z("32523", DBG, sx_br, Y_STR_HI, 63, 3, "fus_bridge_aft")
        for cz in (63.5, 64.5):
            m.place_free("2780", BLACK, cx_stud=px1, cy_plate=Y_STR_HI, cz_stud=cz, rot=R_PIN_X, custom_shape="pin_x")
        m.place_free("2780", BLACK, cx_stud=px2, cy_plate=Y_STR_HI, cz_stud=65.5, rot=R_PIN_X, custom_shape="pin_x")

    # B) Twin Lower Belly Longerons (sx = -4, +3 for sz = 12..54 -> stops cleanly BEFORE upswept ramp F9=55!)
    lo_segs = [(12, 9, "40490"), (21, 11, "32525"), (32, 13, "41239"), (45, 9, "40490")]
    lo_splices = [19, 31, 43]
    for sx_l in (-4, 3):
        sx_in = -3 if sx_l == -4 else 2
        for sz0, nL, pk in lo_segs:
            long_z(pk, DBG, sx_l, Y_STR_LO, sz0, nL, "fus_long_lo")
        for s_sp in lo_splices:
            long_z("32523", LBG, sx_in, Y_STR_LO, s_sp, 3, "fus_splice")
            px = (sx_l + sx_in + 1) * 0.5
            for k in range(3):
                m.place_free("2780", BLACK, cx_stud=px, cy_plate=Y_STR_LO, cz_stud=s_sp + k + 0.5, rot=R_PIN_X, custom_shape="pin_x")

    # C) Empty Dorsal Wing-Stow Ring Saddle (Orange/DBG perimeter ring at sz = 25..39, sy = 24..26 — NO wing attached!)
    for sy_r, col_r in ((24, DBG), (25, ORANGE)):
        ring = {}
        for sx in range(-4, 4):
            for sz in range(25, 39):
                if sx in (-4, 3) or sz in (25, 26, 37, 38):
                    ring[(sx, sz)] = col_r
        m.fill_layer(ring, sy0=sy_r, kind="plate", grain="x")

    # D) 12 Hollow Ring Formers F1..F12
    for idx_f, sz_f in enumerate(FRAME_SZ, start=1):
        ky, ty, chw, bhw, dhw = fus_station(sz_f)
        if sz_f <= 62:
            if sz_f in (6, 55, 62):
                rib_sxs = (-3, 2)
                pin_xs = (-3.0, 3.0)
            else:
                rib_sxs = (-5, 4)
                pin_xs = (-4.0, 4.0)

            if 12 <= sz_f <= 48:
                rib_pk, cy_rib = "32524", 12.5
            else:
                rib_pk, cy_rib = "32523", Y_STR_HI - 2.5

            for rsx in rib_sxs:
                m.place_free(rib_pk, LBG, cx_stud=rsx + 0.5, cy_plate=cy_rib, cz_stud=sz_f + 0.5, rot=R_RIB_Y, custom_shape=f"fus_rib_F{idx_f}")
            for px in pin_xs:
                m.place_free("2780", BLACK, cx_stud=px, cy_plate=Y_STR_HI, cz_stud=sz_f + 0.5, rot=R_PIN_X, custom_shape="pin_x")
                if 12 <= sz_f <= 48:
                    m.place_free("2780", BLACK, cx_stud=px, cy_plate=Y_STR_LO, cz_stud=sz_f + 0.5, rot=R_PIN_X, custom_shape="pin_x")
        else:
            rib_sxs = (-3, 2)
            for rsx in rib_sxs:
                m.place_free("32523", LBG, cx_stud=rsx + 0.5, cy_plate=17.5, cz_stud=sz_f + 0.5, rot=R_RIB_Y, custom_shape=f"fus_rib_F{idx_f}")
            for px in (-2.0, 2.0):
                m.place_free("2780", BLACK, cx_stud=px, cy_plate=Y_STR_HI, cz_stud=sz_f + 0.5, rot=R_PIN_X, custom_shape="pin_x")

        # Bottom Floor Crossbeam (Tan cabin deck at F1..F8 [sy=3], Fixed Closed Ramp Struts cleanly clear of ribs!)
        fl_hw = max(2, chw - 1)
        fl_sy = (ky + 1)
        fl_col = TAN if sz_f <= 48 else DBG
        fc = {
            (sx, sz_f): fl_col
            for sx in range(-fl_hw, fl_hw)
            if not (sz_f >= 55 and sx in rib_sxs)
            and not (sz_f >= 78 and sx in (-2, 1))
            and m.is_free(sx, sx + 1, fl_sy, fl_sy + 1, sz_f, sz_f + 1)
        }
        if fc:
            m.fill_layer(fc, sy0=fl_sy, kind="plate", grain="x")
        if sz_f <= 48:
            m.fill_layer({(sx, sz_f): TAN for sx in range(-3, 3) if m.is_free(sx, sx + 1, 3, 4, sz_f, sz_f + 1)}, sy0=3, kind="plate", grain="x")

        # Top Crossbeam Roof Frame Tie (sy = ty - 2 .. ty - 1, strictly ABOVE rib top & longerons!)
        top_sy = max(20, ty - 2) if sz_f >= 70 else max(22, ty - 2)
        dhw_tie = max(2, dhw - 1)
        tc = {
            (sx, sz_f): LBG
            for sx in range(-dhw_tie, dhw_tie)
            if not (sz_f >= 70 and sx in rib_sxs)
            and m.is_free(sx, sx + 1, top_sy, top_sy + 1, sz_f, sz_f + 1)
        }
        if tc:
            m.fill_layer(tc, sy0=top_sy, kind="plate", grain="x")
        if sz_f in (6, 12, 70, 78):
            for sx in (-dhw_tie, dhw_tie - 1):
                for sy_v in range(fl_sy + 1, top_sy):
                    if sz_f == 6 and 6 <= sy_v <= 19 and sx in (-3, 2):
                        continue
                    if sz_f in (70, 78) and 13 <= sy_v <= 20 and sx in (-3, 2, -2, 1):
                        continue
                    if sz_f == 12 and 3 <= sy_v <= 21:
                        continue
                    if m.is_free(sx, sx + 1, sy_v, sy_v + 1, sz_f, sz_f + 1):
                        m.place_grid("3024", DBG, sx, sy_v, sz_f)

    # Central Tan Cabin Floor Runner Strings (sy=3 connecting F1..F8 lengthwise) + Fixed Closed Ramp Core Spars (F8..F11)!
    for sy_r in (3,):
        m.fill_layer({(sx, sz): TAN for sx in (-2, 1) for sz in range(7, 48) if m.is_free(sx, sx + 1, sy_r, sy_r + 1, sz, sz + 1)}, sy0=sy_r, kind="plate", grain="z")
    for sz_ramp in range(49, 71):
        ky_r, _, _, _, _ = fus_station(sz_ramp)
        rc = {
            (sx, sz_ramp): DBG
            for sx in (-2, 1)
            if ky_r + 1 <= 12
            and m.is_free(sx, sx + 1, ky_r + 1, ky_r + 2, sz_ramp, sz_ramp + 1)
        }
        if rc:
            m.fill_layer(rc, sy0=ky_r + 1, kind="plate", grain="z")

    # ========================================================================
    # 2. Twin-Fin H-Tail Empennage (`sub_coda_h_tail.ldr`, sz = 74..85, sx = -15..+15)
    # ========================================================================
    m.next_step("Coda bideriva ad H: stabilizzatore 2 longheroni + doppie derive + equilibratore/timoni Red", "H-Tail Empennage")

    # Horizontal Stabilizer (span sx = -14..+14, corda sz = 75..81, height sy = 19..21, fixed above F12!)
    # Two hollow LBG carry-through spars + Red fixed-axis elevator trailing edge!
    for sz_hs in (76, 80):
        m.fill_layer({(sx, sz_hs): LBG for sx in range(-14, 14) if m.is_free(sx, sx + 1, 20, 21, sz_hs, sz_hs + 1)}, sy0=20, kind="plate", grain="x")
    # Thin White horizontal stabilizer top & bottom cover (`sz = 75..81`)
    m.fill_layer({(sx, sz): WHITE for sx in range(-14, 14) for sz in range(75, 82) if (sz != 78 or abs(sx + 0.5) > 4.5) and m.is_free(sx, sx + 1, 21, 22, sz, sz + 1)}, sy0=21, kind="plate", grain="x")
    m.fill_layer({(sx, sz): WHITE for sx in range(-14, 14) for sz in range(75, 82) if (sz != 78 or abs(sx + 0.5) > 4.5) and m.is_free(sx, sx + 1, 19, 20, sz, sz + 1)}, sy0=19, kind="plate", grain="x")
    # Red Full-Span Elevator (sz = 82..84, sy = 20..22)
    m.fill_layer({(sx, sz): RED for sx in range(-14, 14) for sz in (82, 83)}, sy0=20, kind="plate", grain="x")
    m.fill_layer({(sx, sz): RED for sx in range(-14, 14) for sz in (82, 83)}, sy0=21, kind="tile",  grain="x")

    # Twin Cantilevered Vertical Fins at sx = -15 and sx = +14 (matching Osprey1.png taper & ventral tab!)
    for sx_fin in (-15, 14):
        for sy_f in range(13, 37):
            # Sweep LE back linearly: sz_le goes 73 -> 77 as sy goes 19 -> 36; ventral stub below sy=19 covers 75..83
            sz_le = 76 if sy_f < 19 else round(73 + 4.0 * max(0, sy_f - 19) / 17.0)
            sz_te_fin = 81
            fc = {}
            for sz_k in range(sz_le, sz_te_fin + 1):
                col_f = LBG if sz_k in (sz_le + 1, sz_te_fin - 1) and sy_f % 3 == 0 else WHITE
                fc[(sx_fin, sz_k)] = col_f
            m.fill_layer(fc, sy0=sy_f, kind="plate", grain="z")
            # Red Rudder Trailing Edge (sz = 82..84) on each vertical fin!
            if sy_f >= 16:
                m.fill_layer({(sx_fin, 82): RED, (sx_fin, 83): RED}, sy0=sy_f, kind="plate", grain="z")

    # ========================================================================
    # 3. Left & Right Lower Aerodynamic Sponsons (`sub_sponson_laterali.ldr`)
    # ========================================================================
    m.next_step("Sponson laterali cavi (LBG + White, sz=24..54)", "Sponsons")
    for side in (-1, 1):
        sx_in = -7 if side == -1 else 6
        sx_mid = -8 if side == -1 else 7
        sx_ext = -9 if side == -1 else 8
        h_in = "px" if side == -1 else "nx"
        # Internal hollow LBG rib bulkheads at sz = 25, 34, 44, 52
        for sz_sp in (25, 34, 44, 52):
            m.fill_layer({(sx_in, sz_sp): LBG, (sx_mid, sz_sp): LBG}, sy0=3, kind="brick", grain="x")
            m.fill_layer({(sx_in, sz_sp): LBG, (sx_mid, sz_sp): LBG}, sy0=6, kind="brick", grain="x")
        # Thin outer sponson skin (sx_ext & curved top/bottom slopes `15068` / `32803`)
        for sy_s in (4, 5, 6, 7):
            m.fill_layer({(sx_ext, sz): WHITE for sz in range(26, 52)}, sy0=sy_s, kind="plate", grain="z", stagger=sy_s % 2)
        for sz_c in range(26, 52, 2):
            sx_s = sx_ext if side == -1 else sx_mid
            if m.is_free(sx_s, sx_s + 2, 8, 10, sz_c, sz_c + 2):
                m.place_grid("15068", WHITE, sx_s, 8, sz_c, high_dir=h_in)
            if m.is_free(sx_s, sx_s + 2, 2, 4, sz_c, sz_c + 2):
                m.place_grid("32803", WHITE, sx_s, 2, sz_c, high_dir=h_in)
        # Tapering sponson nose & tail wedge caps
        for sz_cap, w_cap in ((24, 2), (25, 2), (52, 2), (53, 1)):
            sx_c0 = sx_in - w_cap + 1 if side == -1 else sx_in
            m.fill_layer({(sx, sz_cap): WHITE for sx in range(sx_c0, sx_c0 + w_cap)}, sy0=4, kind="brick", grain="x")

    # ========================================================================
    # 4 & 5. Thin 1-Click Removable Port & Starboard Side Skins
    # ========================================================================
    def build_side_skin(side: int):
        is_port = (side == -1)
        m.next_step(
            f"Pelle esterna {'Sinistra (Cutaway)' if is_port else 'Destra'}",
            "Skin Port" if is_port else "Skin Starboard",
        )
        h_in = "px" if is_port else "nx"
        for sy in range(2, 24):
            cells = {}
            for sz in range(1, 84):
                ky, ty, chw, bhw, dhw = fus_station(sz)
                if sy < ky or sy >= ty:
                    continue
                if sz >= 72 and sy in (19, 20, 21) and bhw >= 4:
                    continue  # leave H-tail carry-through notch free on sy=19..21!
                sx_outer = -bhw if is_port else (bhw - 1)
                if m.is_free(sx_outer, sx_outer + 1, sy, sy + 1, sz, sz + 1):
                    # Glass cockpit dark windshield glazing band around sz = 3..11, sy = 13..18
                    col = DBG if (3 <= sz <= 11 and 13 <= sy <= 18) else WHITE
                    cells[(sx_outer, sz)] = col
            if cells:
                m.fill_layer(cells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)
        # Upper curved shoulder along cabin flanks (sy = ty-2 .. ty, 15068/11477 outside frame/longeron heights!)
        for sz in range(12, 68, 2):
            _, ty, _, bhw, dhw = fus_station(sz)
            if bhw >= 5 and ty >= 23:
                sx_s = -bhw if is_port else (bhw - 2)
                if m.is_free(sx_s, sx_s + 2, 22, 24, sz, sz + 2):
                    m.place_grid("15068", WHITE, sx_s, 22, sz, high_dir=h_in)

    build_side_skin(+1)
    build_side_skin(-1)

    # ========================================================================
    # 6. Closed Dorsal Roof, Cockpit Glazing Nose & Permanently Closed Fixed Rear Ramp Belly
    # ========================================================================
    m.next_step("Dorso superiore, muso & portellone posteriore chiuso fisso (non apribile)", "Spine & Closed Ramp Skin")

    # Closed Nose Tip + Stepped Cockpit Windshield Cap (sz = 0..13)
    for sy in range(7, 22):
        nc = {}
        for sz in range(0, 12):
            ky, ty, chw, bhw, dhw = fus_station(sz)
            if ky <= sy <= ty and sz < 6:
                for sx in range(-max(1, dhw - 1), max(1, dhw - 1)):
                    col = DBG if (sy >= 13 and sz >= 3) else WHITE
                    if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                        nc[(sx, sz)] = col
        if nc:
            m.fill_layer(nc, sy0=sy, kind="plate", grain="x")

    # Closed Fixed Bottom Belly + Non-Opening Rear Cargo Ramp Belly Skin (sz = 6..84)
    for sy in range(1, 20):
        bc = {}
        for sz in range(3, 85):
            ky, _, chw, bhw, _ = fus_station(sz)
            if sy == ky:
                for sx in range(-chw, chw):
                    if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                        # Highlight closed non-opening rear cargo ramp seam (sz = 49..68) in alternating LBG/White structural ribbing
                        bc[(sx, sz)] = LBG if (49 <= sz <= 68 and sz % 3 == 0) else WHITE
        if bc:
            m.fill_layer(bc, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # Closed Dorsal Roof Fairing & Tailboom Spine (`sy = ty`, tiles + roof crown around empty wing-stow ring)
    by_y_roof = {}
    for sz in range(8, 85):
        _, ty, _, _, dhw = fus_station(sz)
        for sx in range(-dhw, dhw):
            if 25 <= sz < 39 and -4 <= sx < 4:
                continue  # leave wing-stow Orange/DBG ring completely visible & empty!
            if m.is_free(sx, sx + 1, ty, ty + 1, sz, sz + 1):
                by_y_roof.setdefault(ty, {})[(sx, sz)] = WHITE
    for yl, sub in sorted(by_y_roof.items()):
        m.fill_layer(sub, sy0=yl, kind="tile", grain="z")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Study 2: Isolated Fuselage, Closed Fixed Ramp & H-Tail.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "s2_fuselage_tail"))
    args = parser.parse_args()

    model = build_s2_fuselage_tail()
    meta = {
        "id": "s2",
        "title": "Studio 2: Fusoliera Cava con Coda ad H & Portellone Chiuso Fisso",
        "subtitle": "Scala ~1:25 · Senza ala · Portellone posteriore sigillato fisso · 12 centine ad anello F1–F12",
        "scale": "~1:25",
        "exclusions": ["Nessuna ala (sella carosello vuota in Orange)", "Portellone posteriore chiuso non apribile"],
    }
    finalize_study(
        study_id="v22_s2",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_s2_fuselage_tail",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_pelle_sx.ldr", "sub_dorso_chiuso.ldr"},
        meta=meta,
    )


if __name__ == "__main__":
    main()
