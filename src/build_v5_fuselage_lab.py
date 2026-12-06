"""
Parametric Generator for Version v5_fuselage_lab:
Isolated Lightweight Hollow Shipwright Fuselage Study (Centine e Longheroni + Pelle Sottile Chiusa)
Digitized 1:1 from all 15 Formers (A-P) in reference/Macchi_M33_40in_oz4280.pdf (Sheets 1 & 2).

Scope (per user direction):
  - Isolated Macchi M.33 flying-boat hull ONLY (no wing panels, no engine/pylon, no tail surfaces).
  - Optimized shipwright scale: L = 112 studs (89.6 cm) x B_max = 14 studs (11.2 cm), ~1:8.5 scale,
    preserving the exact 8.11:1 length-to-beam ratio and allowing true 15-former hollow construction.
  - Architecture:
      1) Hollow Ring-and-Longeron Skeleton (Centine A..P + Twin 2-Chord Technic Longerons + Keel + Top Spine)
         leaving ~75-80% open hollow interior air between frames.
      2) Thin Closed Outer Skin divided into 7 1-click removable BrickLink Studio MPD submodels (+ optional cradle):
         * sub_culla_studio.ldr        (optional desktop display cradle)
         * sub_carena_inferiore.ldr    (1-2 plate hollow Tan V-bottom hull + saber prow + 4p Redan step)
         * sub_fiancata_dx.ldr         (1-stud thin Red Starboard barrel side + tumblehome)
         * sub_fiancata_sx.ldr         (1-stud thin Red Port barrel side + tumblehome — 1-click cutaway!)
         * sub_ponte_prua.ldr          (hollow arched Red Foredeck A..D)
         * sub_sella_ala_cockpit.ldr   (wing-saddle fairing E..G + Brown leather cockpit coaming ring H..K)
         * sub_ponte_poppa.ldr         (hollow high semi-circular arched Red Turtledeck K..Stern)
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections import defaultdict
from typing import Dict, List, Optional, Tuple
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ldraw_engine import (
    BLACK,
    BROWN,
    DARK_TAN,
    DBG,
    LBG,
    PARTS,
    RED,
    TAN,
    LDrawModel,
    PlacedPart,
    mat_vec3,
    transformed_bbox,
)
from render_4view import render_4view
from render_overlay import render_lego_panel


# ============================================================================
# Exact Technic Rotations & Reference Lattice
# ============================================================================

# Thick straight Liftarms (length = local Z, pin-hole axis = local Y, width = local X):
# R_LONG_Z: length along +Z, holes along X, height 18 LDU along Y (det = +1)
R_LONG_Z: Tuple[float, ...] = (0.0, -1.0, 0.0,  1.0, 0.0, 0.0,  0.0, 0.0, 1.0)
# R_RIB_Y: length along Y, holes along X, thickness 18 LDU along Z (det = +1)
R_RIB_Y: Tuple[float, ...]  = (0.0,  1.0, 0.0,  0.0, 0.0,-1.0, -1.0, 0.0, 0.0)
# R_PIN_X: pins 2780/6558 already have local X as length axis
R_PIN_X: Tuple[float, ...]  = (1.0,  0.0, 0.0,  0.0, 1.0, 0.0,  0.0, 0.0, 1.0)

DATUM_SY   = 30       # Basic Stringer datum (Y_ldraw = -240 LDU)
Y_STR_HI   = 28.75    # -230 LDU (sy=27..30 Technic brick pinhole plane)
Y_STR_LO   = 23.75    # -190 LDU (sy=22..25 Technic brick pinhole plane, -40 LDU below Y_STR_HI!)
Y_KEEL_TR  = 13.75    # -110 LDU (sy=12..15 central deep keel truss!)


# ============================================================================
# Digitized Macchi M.33 15-Former Profile (L = 112 studs, calibrated to oz4280)
# ============================================================================

# (name, sz, keel_y, chine_y, top_y, chine_hw, bulge_hw, deck_hw)
# Rounded clean LEGO-grid half-widths & plate heights matching digitized pixel table:
FORMER_FORE = [
    ("Nose",  0,  25, 26, 30, 1, 1, 1),
    ("A",     4,  18, 21, 32, 3, 3, 2),
    ("B",     8,  14, 18, 34, 4, 5, 3),
    ("C",    12,  10, 13, 36, 5, 6, 4),
    ("D",    19,   6,  9, 37, 6, 7, 5),
    ("E",    26,   4,  6, 37, 6, 7, 5),
    ("F",    33,   3,  5, 37, 6, 7, 5),
    ("G",    39,   2,  4, 37, 6, 7, 5),
    ("H_pre",44,   1,  3, 36, 6, 6, 4),
]
FORMER_AFT = [
    ("H",    45,   5,  7, 30, 6, 6, 4),   # Sharp 4-plate REDAN step UP!
    ("J",    53,   8,  9, 30, 5, 6, 4),   # Cockpit rear bulkhead
    ("K",    62,  11, 12, 41, 5, 5, 4),   # High semi-circular turtledeck starts!
    ("L",    70,  14, 15, 40, 4, 4, 3),
    ("M",    79,  17, 19, 38, 3, 4, 3),
    ("N",    87,  21, 22, 37, 3, 3, 2),
    ("O",    96,  24, 25, 36, 2, 2, 2),
    ("P",   104,  28, 29, 35, 1, 1, 1),
    ("Stern",112, 30, 30, 33, 1, 1, 1),
]


def _interp_list(table, sz: int) -> Tuple[int, int, int, int, int, int]:
    if sz <= table[0][1]:
        t = table[0]
        return t[2], t[3], t[4], t[5], t[6], t[7]
    if sz >= table[-1][1]:
        t = table[-1]
        return t[2], t[3], t[4], t[5], t[6], t[7]
    for i in range(len(table) - 1):
        a, b = table[i], table[i + 1]
        if a[1] <= sz <= b[1]:
            f = (sz - a[1]) / max(1, b[1] - a[1])
            vals = tuple(round(a[k] + f * (b[k] - a[k])) for k in range(2, 8))
            return vals  # (keel_y, chine_y, top_y, chine_hw, bulge_hw, deck_hw)
    return table[-1][2:]


def hull_station(sz: int) -> Tuple[int, int, int, int, int, int]:
    """Return exact (keel_y, chine_y, top_y, chine_hw, bulge_hw, deck_hw) for stud station sz = 0..111."""
    if sz < 45:
        keel_y, chine_y, top_y, chw, bhw, dhw = _interp_list(FORMER_FORE, sz)
    else:
        keel_y, chine_y, top_y, chw, bhw, dhw = _interp_list(FORMER_AFT, sz)
    # Clamp clean physical ordering: keel_y <= chine_y < DATUM_SY <= top_y and dhw <= bhw, chw <= bhw
    chine_y = max(keel_y, chine_y)
    bhw = max(1, bhw)
    chw = max(1, min(chw, bhw))
    dhw = max(1, min(dhw, bhw))
    return keel_y, chine_y, top_y, chw, bhw, dhw


def _verify_liftarm_lattice():
    """Verify exact hole alignment on long Z-longerons and Y-ribs."""
    for pkey, L in (("32278", 15), ("32525", 11), ("40490", 9), ("32523", 3)):
        x0, x1, y0, y1, z0, z1 = transformed_bbox(PARTS[pkey].bbox, R_LONG_Z)
        assert abs((z1 - z0) - (20 * L - 2)) < 1e-6, f"Bad Z length on {pkey}"
        assert abs((x1 - x0) - 20.0) < 1e-6 and abs((y1 - y0) - 18.0) < 1e-6
    x0, x1, y0, y1, z0, z1 = transformed_bbox(PARTS["32523"].bbox, R_RIB_Y)
    assert abs((y1 - y0) - 58.0) < 1e-6 and abs((z1 - z0) - 18.0) < 1e-6


def build_v5_fuselage_lab() -> LDrawModel:
    _verify_liftarm_lattice()

    m = LDrawModel(
        title="Macchi M.33 v5 Fuselage Lab - Studio Centine A-P e Longheroni (1:8.5, 89.6 cm)",
        author="Antigravity LEGO CAD",
    )

    def place_longeron_z(pkey: str, col: int, sx_col: int, cy_p: float, sz0: int, n_holes: int, tag: str):
        """Place an odd-length Liftarm along +Z covering [sz0, sz0+n_holes) at column sx_col, pin holes along X."""
        return m.place_free(pkey, col, cx_stud=sx_col + 0.5, cy_plate=cy_p, cz_stud=sz0 + n_holes * 0.5, rot=R_LONG_Z, custom_shape=tag)

    def place_rib_y(pkey: str, col: int, sx_col: int, cy_mid: float, sz_f: int, tag: str):
        """Place an odd-length vertical Liftarm rib inside 1-stud slice sz_f at column sx_col."""
        return m.place_free(pkey, col, cx_stud=sx_col + 0.5, cy_plate=cy_mid, cz_stud=sz_f + 0.5, rot=R_RIB_Y, custom_shape=tag)

    # Track exact Liftarm Z-occupancies so no plate or brick ever touches a Liftarm vertically/horizontally!
    # We'll keep strict clean corridors:
    #   Main Twin Longerons at sx = -3, +2 spanning sz = 12..62 (HI: sz 12..79, LO: sz 12..69)
    #   Bow Step Longerons  at sx = -2, +1 spanning sz =  4..15 (HI & LO? Wait at A sz=4, chine_y=22!)
    #   Aft Step Longerons  at sx = -2, +1 spanning sz = 62..87 (HI: 58..87, LO: 60..71; centerline sz=84..107!)
    #   Internal Formers strictly in slices SZ_FORMERS = (4, 8, 12, 19, 26, 33, 39, 45, 53, 62, 70, 79, 87, 96, 104)

    FORMER_SLICES = {
        "A": 4, "B": 8, "C": 12, "D": 19, "E": 26, "F": 33, "G": 39,
        "H": 45, "J": 53, "K": 62, "L": 70, "M": 79, "N": 87, "O": 96, "P": 104,
    }
    SZ_LIST = list(FORMER_SLICES.values())
    SZ_SET = set(SZ_LIST)

    # ========================================================================
    # STEP 1: Twin Straight 2-Chord Technic Longerons, Profiled Keel & Top Crown Spine
    # ========================================================================
    m.next_step("Chiglia profilata (KEEL), Longheroni Technic (BASIC STRINGERS) e Dorsale superiore", "Longerons & Keel")

    # 1) Profiled Central Wooden Keel (2 studs wide sx=-1, 0, strictly along bottom curve keel_y .. keel_y+2!)
    #    Deep structural backbone carrying the Redan vertical step wall at sz=44 -> 45!
    for sy in range(1, 31):
        kcells = {}
        for sz in range(1, 111):
            ky, cy, _, _, _, _ = hull_station(sz)
            # Keep keel timber height 2..3 plates above outer keel, leaving central hull wide open!
            k_top = max(ky + 2, min(cy + 1, ky + 3))
            if sy == ky or (ky < sy <= k_top) or (sz == 44 and 1 <= sy <= 6):
                # Avoid hitting deep Keel Truss Liftarm slots at sy=12..15, sz=19..62 (none reach sy=12 for sz=19..62!)
                if not (19 <= sz < 62 and 12 <= sy < 16):
                    for sx in (-1, 0):
                        if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                            kcells[(sx, sz)] = DARK_TAN if sy == ky else TAN
        if kcells:
            m.fill_layer(kcells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # Central Longitudinal Keel Technic Truss (32278 along Y_KEEL_TR = 13.75, sz = 18..63 -> ties Formers D..K at base!)
    # Placed at sx = -1 and sx = 0? Use twin central beams at sx = -1 & 0, staggered!
    # Wait: sz = 18..33 (15L), 33..48 (15L), 48..63 (15L) -> splice with 32523 on adjacent sx=0? Better:
    # Left center sx=-1: 32278(18..33), 32278(33..48), 32278(48..63)
    # Right center sx=0 : staggered! 32525(18..29), 32278(29..44), 32278(44..59), 32316(59..64) — pinned across X with 2780!
    for sz0, nL, pk in ((18, 15, "32278"), (33, 15, "32278"), (48, 15, "32278")):
        place_longeron_z(pk, DBG, -1, Y_KEEL_TR, sz0, nL, "keel_truss")
    for sz0, nL, pk in ((18, 11, "32525"), (29, 15, "32278"), (44, 15, "32278"), (59, 5, "32316")):
        place_longeron_z(pk, DBG,  0, Y_KEEL_TR, sz0, nL, "keel_truss")
    for zp in (19, 26, 33, 39, 45, 53, 62):
        m.place_free("2780", BLACK, cx_stud=0.0, cy_plate=Y_KEEL_TR, cz_stud=zp + 0.5, rot=R_PIN_X, custom_shape="pin_x")

    # 2) Twin 2-Chord Technic "BASIC STRINGER" Longerons:
    #    Main Bays: sx = -3 and sx = +2 (sz = 12..66/67, cleanly BEFORE Former L at sz=70!)
    #    All butt joints sit strictly in open bays between Formers (12,19,26,33,39,45,53,62) and Seat (57..60):
    hi_segs = [(12, 13, "41239"), (25, 11, "32525"), (36, 15, "32278"), (51, 15, "32278")]  # sz = 12..66
    hi_splices = [23, 34, 49]

    lo_segs = [(12, 9, "40490"), (21, 11, "32525"), (32, 15, "32278"), (47, 9, "40490"), (56, 11, "32525")]  # sz = 12..67
    lo_splices = [20, 30, 46, 54]

    for sx_c in (-3, 2):
        sx_in = -2 if sx_c == -3 else 1
        for sz0, nL, pk in hi_segs:
            place_longeron_z(pk, BLACK, sx_c, Y_STR_HI, sz0, nL, "longeron_hi")
        for s_sp in hi_splices:
            place_longeron_z("32523", LBG, sx_in, Y_STR_HI, s_sp, 3, "longeron_splice")
            for k in range(3):
                m.place_free("2780", BLACK, cx_stud=(sx_c + sx_in + 1) * 0.5, cy_plate=Y_STR_HI, cz_stud=s_sp + k + 0.5, rot=R_PIN_X, custom_shape="pin_x")

        for sz0, nL, pk in lo_segs:
            place_longeron_z(pk, DBG, sx_c, Y_STR_LO, sz0, nL, "longeron_lo")
        for s_sp in lo_splices:
            place_longeron_z("32523", LBG, sx_in, Y_STR_LO, s_sp, 3, "longeron_splice")
            for k in range(3):
                m.place_free("2780", BLACK, cx_stud=(sx_c + sx_in + 1) * 0.5, cy_plate=Y_STR_LO, cz_stud=s_sp + k + 0.5, rot=R_PIN_X, custom_shape="pin_x")

    # Bow Inward-Stepped Longerons (sx = -2 & +1, sz = 4..15 overlapping Main on 12..15 -> skips sz=3!)
    for sx_bow in (-2, 1):
        place_longeron_z("32525", BLACK, sx_bow, Y_STR_HI, 4, 11, "longeron_bow_hi")
    for sx_pin_x in (-2.0, 2.0):
        # Pin Bow(-2/+1) <-> Main(-3/+2) at sz = 13, 14 (leaves sz = 12 exclusively for rib_C <-> Main!)
        m.place_free("2780", BLACK, cx_stud=sx_pin_x, cy_plate=Y_STR_HI, cz_stud=13.5, rot=R_PIN_X, custom_shape="pin_x")
        m.place_free("2780", BLACK, cx_stud=sx_pin_x, cy_plate=Y_STR_HI, cz_stud=14.5, rot=R_PIN_X, custom_shape="pin_x")

    # Aft Inward-Stepped Longerons (sx = -2 & +1, Upper sz = 64..84 [stops < 84], Lower sz = 64..75 -> anchors L & M!)
    for sx_aft in (-2, 1):
        place_longeron_z("40490", BLACK, sx_aft, Y_STR_HI, 64, 9,  "longeron_aft_hi")  # 64..73
        place_longeron_z("32525", BLACK, sx_aft, Y_STR_HI, 73, 11, "longeron_aft_hi")  # 73..84 (stops at hole 83!)
        place_longeron_z("32525", DBG,   sx_aft, Y_STR_LO, 64, 11, "longeron_aft_lo")  # 64..75
    for sx_sp_aft in (-1, 0):
        place_longeron_z("32523", LBG, sx_sp_aft, Y_STR_HI, 71, 3, "longeron_splice")  # bridges 72|73 in bay L-M!
        cx_sp = -1.0 if sx_sp_aft == -1 else 1.0
        for k in range(3):
            m.place_free("2780", BLACK, cx_stud=cx_sp, cy_plate=Y_STR_HI, cz_stud=71 + k + 0.5, rot=R_PIN_X, custom_shape="pin_x")
    for sx_pin_x in (-2.0, 2.0):
        # Pin Main(-3/+2) <-> Aft(-2/+1) at sz = 64, 65 (cleanly before L=70!)
        m.place_free("2780", BLACK, cx_stud=sx_pin_x, cy_plate=Y_STR_HI, cz_stud=64.5, rot=R_PIN_X, custom_shape="pin_x")
        m.place_free("2780", BLACK, cx_stud=sx_pin_x, cy_plate=Y_STR_HI, cz_stud=65.5, rot=R_PIN_X, custom_shape="pin_x")
        m.place_free("2780", BLACK, cx_stud=sx_pin_x, cy_plate=Y_STR_LO, cz_stud=64.5, rot=R_PIN_X, custom_shape="pin_x")
        m.place_free("2780", BLACK, cx_stud=sx_pin_x, cy_plate=Y_STR_LO, cz_stud=65.5, rot=R_PIN_X, custom_shape="pin_x")

    # Centerline Stern Tail Spine Longerons (sx = -1 & 0 at Y_STR_HI, monolithic 15L sz = 82..97 -> ties Aft, N, O!)
    place_longeron_z("32278", BLACK, -1, Y_STR_HI, 82, 15, "longeron_stern")
    place_longeron_z("32278", BLACK,  0, Y_STR_HI, 82, 15, "longeron_stern")
    for zp in (82, 83):
        m.place_free("2780", BLACK, cx_stud=-1.0, cy_plate=Y_STR_HI, cz_stud=zp + 0.5, rot=R_PIN_X, custom_shape="pin_x")
        m.place_free("2780", BLACK, cx_stud= 1.0, cy_plate=Y_STR_HI, cz_stud=zp + 0.5, rot=R_PIN_X, custom_shape="pin_x")
    for zp in (84, 96):
        m.place_free("2780", BLACK, cx_stud=0.0, cy_plate=Y_STR_HI, cz_stud=zp + 0.5, rot=R_PIN_X, custom_shape="pin_x")

    # 3) Upper Deck Crown Spine Longeron (TOP SPINE, Light Bluish Gray / Tan):
    #    - Foredeck crown (sx=-1..+1, sy = top_y(sz)-2 .. top_y(sz)-1, sz = 3..25)
    #    - Rear Turtledeck crown (sx=-1..+1, sy = top_y(sz)-2 .. top_y(sz)-1, sz = 62..106)
    for sy_off in (2,):
        scells = {}
        for sz in list(range(4, 26)) + list(range(62, 107)):
            _, _, ty, _, _, _ = hull_station(sz)
            sy_s = ty - sy_off
            for sx in (-1, 0):
                if m.is_free(sx, sx + 1, sy_s, sy_s + 1, sz, sz + 1):
                    scells[(sx, sz)] = TAN
        # Group by sy_s so fill_layer forms strong lengthwise longitudinal planks
        by_y = defaultdict(dict)
        for (sx, sz), col in scells.items():
            _, _, ty, _, _, _ = hull_station(sz)
            by_y[ty - 2][(sx, sz)] = col
        for y_l, sub in sorted(by_y.items()):
            m.fill_layer(sub, sy0=y_l, kind="plate", grain="z")

    # ========================================================================
    # STEP 2: 15 Hollow Ring-Formers (A through P) + Wing-Spar Socket Bulkheads (E, G)
    # ========================================================================
    m.next_step("15 Centine cave ad anello (A-P) con traverse ponte e ordinate longheroni alari (E, G)", "15 Hollow Formers A-P")

    for fname, sz_f in FORMER_SLICES.items():
        ky, cy, ty, chw, bhw, dhw = hull_station(sz_f)
        inner_hw = max(1, bhw - 1)   # Strictly inside the 1-stud outer hull shell!
        top_inner_hw = max(1, dhw - 1)

        # Determine exact Vertical Technic Rib X columns & heights for this station
        if 12 <= sz_f <= 62:
            # Main Wide Bay: Longerons are at sx=-3/+2 -> Vertical Ribs sit flush OUTSIDE at sx=-4/+3!
            rib_sxs = (-4, 3)
            pin_xs = (-3.0, 3.0)
        elif sz_f in (8, 70, 79):
            # Bow B & Mid-Stern L, M: Longerons at sx=-2/+1 -> Vertical Ribs outside at sx=-3/+2!
            rib_sxs = (-3, 2)
            pin_xs = (-2.0, 2.0)
        elif sz_f in (4, 87):
            # Bow A & Tail N: single stud inward rib frame!
            rib_sxs = (-2, 1)
            pin_xs = (-1.0, 1.0)
        else:
            rib_sxs = ()
            pin_xs = ()

        # A) Bottom V-Floor Timber (1-stud thick Tan ring crossbeam at sy = cy .. cy+2, strictly above Keel!)
        floor_hw = max(1, chw - 1)
        if floor_hw >= 2 and sz_f < 96:
            f_sy = max(cy, ky + 1)
            for sy_b in (f_sy, f_sy + 1):
                if 12 <= sy_b < 16 and 18 <= sz_f < 63:
                    # Skip centerline sx=-1..+1 where central Keel Technic Truss sits!
                    fc = {(sx, sz_f): TAN for sx in range(-floor_hw, floor_hw) if sx not in (-1, 0) and m.is_free(sx, sx + 1, sy_b, sy_b + 1, sz_f, sz_f + 1)}
                else:
                    fc = {(sx, sz_f): TAN for sx in range(-floor_hw, floor_hw) if m.is_free(sx, sx + 1, sy_b, sy_b + 1, sz_f, sz_f + 1)}
                if fc:
                    m.fill_layer(fc, sy0=sy_b, kind="plate", grain="x")

        # B) Left & Right Vertical Technic Ribs (LBG Liftarms R_RIB_Y + Black Pins!)
        if rib_sxs:
            # Choose odd-length liftarm height so top reaches Y_STR_HI (28.75) and bottom reaches floor timber (sy ~ f_sy+2):
            avail_h_plates = 30 - max(cy + 1, 14)
            if avail_h_plates >= 18 and 19 <= sz_f <= 53:
                rib_pk, cy_rib = "32524", 21.25   # 7L (5 holes below Y_STR_HI -> reaches sy=12.75!)
            elif avail_h_plates >= 13 and 12 <= sz_f <= 70:
                rib_pk, cy_rib = "32316", 23.75   # 5L centered at Y_STR_LO = 23.75 -> top Y_STR_HI(28.75), bot 18.75!
            elif sz_f in (8, 79, 87):
                rib_pk, cy_rib = "32523", 26.25   # 3L -> top Y_STR_HI(28.75), bot 23.75!
            else:
                rib_pk, cy_rib = None, 0.0

            if rib_pk:
                for rsx in rib_sxs:
                    place_rib_y(rib_pk, LBG, rsx, cy_rib, sz_f, f"rib_{fname}")
                for px_v in pin_xs:
                    m.place_free("2780", BLACK, cx_stud=px_v, cy_plate=Y_STR_HI, cz_stud=sz_f + 0.5, rot=R_PIN_X, custom_shape="pin_x")
                    if rib_pk in ("32316", "32524") and sz_f <= 70:
                        m.place_free("2780", BLACK, cx_stud=px_v, cy_plate=Y_STR_LO, cz_stud=sz_f + 0.5, rot=R_PIN_X, custom_shape="pin_x")

            # For deepest Formers D..H where bottom V-floor sits well below rib bottom, add hollow vertical cheek struts!
            if 19 <= sz_f <= 45:
                strut_bot = max(cy + 2, 10)
                strut_top = 12 if rib_pk == "32524" else 17
                for sy_s in range(strut_bot, strut_top):
                    sc = {(sx, sz_f): TAN for sx in rib_sxs if m.is_free(sx, sx + 1, sy_s, sy_s + 1, sz_f, sz_f + 1)}
                    if sc:
                        m.fill_layer(sc, sy0=sy_s, kind="plate", grain="x")

        # C) Top Deck Crossbeam Tie-Bar at sy = 27..29 (skips cockpit well sz = 46..61!)
        if fname not in ("H", "J"):
            if fname in ("E", "G"):
                # Heavy Wing-Spar Receiver Socket Bulkhead (DBG 1x4 Technic Brick 3701 strictly inside sx=-3/+2 longerons!)
                m.place_grid("3701", DBG, -2, 27, sz_f, high_dir="pz")
            else:
                # 1-stud clear inside longeron corridors!
                span_x = range(-1, 1) if dhw <= 2 else range(-2, 2)
                for sy_d in (27, 28):
                    dc = {
                        (sx, sz_f): TAN
                        for sx in span_x
                        if not ((4 <= sz_f <= 14 or 64 <= sz_f <= 83) and sx in (-2, 1))
                        and not ((82 <= sz_f <= 96) and sx in (-1, 0))
                        and m.is_free(sx, sx + 1, sy_d, sy_d + 1, sz_f, sz_f + 1)
                    }
                    if dc:
                        m.fill_layer(dc, sy0=sy_d, kind="plate", grain="x")

        # D) Hollow Arch Frame for Foredeck (B, C, D) & High Turtledeck (K, L, M, N, O)
        if fname in ("B", "C", "D", "K", "L", "M", "N", "O"):
            arch_hw = max(1, dhw - 1)
            # Only place two hollow arch side legs (sx = -arch_hw, arch_hw - 1) rising to ty - 2 + top cap,
            # leaving interior arch wide OPEN so you see straight through Formers K -> O!!
            for sy_a in range(30, ty - 1):
                ac = {}
                for sx in (-arch_hw, arch_hw - 1):
                    if m.is_free(sx, sx + 1, sy_a, sy_a + 1, sz_f, sz_f + 1):
                        ac[(sx, sz_f)] = TAN
                if ac:
                    m.fill_layer(ac, sy0=sy_a, kind="plate", grain="x")
            # Arch crown bridge at sy = ty - 1 (spanning -arch_hw .. arch_hw - 1)
            cc = {(sx, sz_f): TAN for sx in range(-arch_hw, arch_hw) if m.is_free(sx, sx + 1, ty - 1, ty, sz_f, sz_f + 1)}
            if cc:
                m.fill_layer(cc, sy0=ty - 1, kind="plate", grain="x")

    # ========================================================================
    # STEP 3: Open Cockpit Interior (Hollow Slatted Floor, Seat, Instrument Panel & Cloche)
    # ========================================================================
    m.next_step("Interni abitacolo (pagliolato in legno, sedile pilota, cruscotto e cloche)", "Cockpit Interior")

    # Slatted floor planks above Keel Truss at sy = 15..16 (sz = 46..61, sx = -3..+3)
    m.fill_layer({(sx, sz): DARK_TAN for sx in range(-3, 3) for sz in (47, 48, 51, 52, 55, 56, 59, 60)}, sy0=16, kind="plate", grain="x")
    # Longitudinal floor side stringers tying planks together
    m.fill_layer({(sx, sz): TAN for sx in (-3, 2) for sz in range(46, 62) if m.is_free(sx, sx + 1, 15, 16, sz, sz + 1)}, sy0=15, kind="plate", grain="z")
    # Leather bucket seat centered cleanly between sx = -1..+1 (clear of Y_STR_LO at sx=-2/+1!)
    m.fill_layer({(sx, sz): BROWN for sx in range(-1, 1) for sz in range(57, 61)}, sy0=17, kind="plate", grain="x")
    for sy_b in range(18, 27, 3):
        m.fill_layer({(sx, sz): BROWN for sx in range(-1, 1) for sz in (60,)}, sy0=sy_b, kind="brick", grain="x")
    # Forward instrument bulkhead (sz = 46..47, sy = 25..29) + Cloche stick (sz = 51..52)
    m.fill_layer({(sx, sz): DBG for sx in range(-2, 2) for sz in (46,)}, sy0=26, kind="brick", grain="x")
    m.fill_layer({(sx, sz): BLACK for sx in range(-2, 2) for sz in (47,)}, sy0=28, kind="plate", grain="x")
    m.place_grid("3062b", BLACK, 0, 17, 51, high_dir="pz")
    m.place_grid("3062b", BLACK, 0, 20, 51, high_dir="pz")
    m.place_grid("3062b", RED,   0, 23, 51, high_dir="pz")

    # ========================================================================
    # STEP 4: Removable Desktop Display Cradle (sub_culla_studio.ldr)
    # ========================================================================
    m.next_step("Culla da banco espositiva (rimovibile con 1 clic in Studio)", "Display Cradle")

    for cz, h_top in ((19, 6), (62, 11)):
        # Base rail (sy=0..2)
        m.fill_layer({(sx, sz): BLACK for sx in range(-5, 5) for sz in range(cz - 1, cz + 2)}, sy0=0, kind="plate", grain="x")
        m.fill_layer({(sx, sz): DBG   for sx in range(-4, 4) for sz in range(cz - 1, cz + 2)}, sy0=1, kind="plate", grain="x")
        # Two angled cradle forks cradling keel safely without piercing hull!
        for sy_c in range(2, h_top):
            half_c = 1 if sy_c < h_top - 2 else 3
            cc = {(sx, cz): DBG for sx in (-half_c - 1, half_c) if m.is_free(sx, sx + 1, sy_c, sy_c + 1, cz, cz + 1)}
            if cc:
                m.fill_layer(cc, sy0=sy_c, kind="plate", grain="x")
    # Tie rail connecting front & rear cradle stands at sy=1..2
    m.fill_layer({(sx, sz): BLACK for sx in (-1, 0) for sz in range(21, 61)}, sy0=1, kind="plate", grain="z")

    # ========================================================================
    # STEP 5: Thin Hollow Lower Boat V-Hull Skin (sub_carena_inferiore.ldr)
    # ========================================================================
    m.next_step("Carena inferiore cava a V in legno (Tan): prua a sciabola, redan 4p e poppa slanciata", "Lower Boat Hull Skin")

    # Sculpt smooth 1-to-2-plate hollow V-bottom flanks strictly along exterior keel_y -> chine_y!
    for sz in range(2, 108, 2):
        ky, cy, _, chw, bhw, _ = hull_station(sz)
        _, cy2, _, chw2, _, _ = hull_station(sz + 1)
        sy_slope = min(cy, cy2) - 2
        if chw <= 1:
            continue
        # Outer inverted curved chine flare (`32803`, 2x2x2/3) right under chine edge [chw-2 .. chw)
        if chw >= 3 and sy_slope >= ky:
            if m.is_free(-chw, -chw + 2, sy_slope, sy_slope + 2, sz, sz + 2):
                m.place_grid("32803", TAN, -chw, sy_slope, sz, high_dir="px")
            if m.is_free(chw - 2, chw, sy_slope, sy_slope + 2, sz, sz + 2):
                m.place_grid("32803", TAN, chw - 2, sy_slope, sz, high_dir="nx")
        # Inner V-deadrise (`3747b` 33° 3x2 shallow slope or `3660` 45° 2x2) bridging keel to chine!
        sy_in = max(ky, sy_slope - 2)
        if chw >= 5 and sy_slope - 2 >= ky and m.is_free(-chw + 2, -chw + 4, sy_in, sy_in + 3, sz, sz + 2):
            m.place_grid("3660", TAN, -chw + 2, sy_in, sz, high_dir="px")
            m.place_grid("3660", TAN, chw - 4, sy_in, sz, high_dir="nx")
        elif chw == 4 and sy_slope - 1 >= ky and m.is_free(-2, 0, ky, ky + 3, sz, sz + 2):
            pass

    # Thin 1-plate diagonal shell strips sealing every step on bottom V-hull from keel_y to chine_y (no solid infill!)
    for sy in range(1, 30):
        shell = {}
        for sz in range(1, 111):
            ky, cy, _, chw, bhw, _ = hull_station(sz)
            if sy < ky or sy > cy:
                continue
            # Thin V-hull wall: 1-2 studs wide following linear ramp from keel (w=1) at sy=ky to chine (chw) at sy=cy
            frac = 1.0 if cy == ky else (sy - ky) / (cy - ky)
            w_ext = max(1, min(chw, round(1 + frac * (chw - 1))))
            for sx in (-w_ext, w_ext - 1):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    shell[(sx, sz)] = DARK_TAN if sy == ky else TAN
            # Close 1 stud inward on shallow bottoms so there are zero staircase gaps when seen from below!
            if w_ext >= 2:
                for sx in (-w_ext + 1, w_ext - 2):
                    if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                        shell[(sx, sz)] = TAN
        if shell:
            m.fill_layer(shell, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # Sharp 4-plate vertical REDAN step face at sz = 44 (DARK_TAN structural step lip)
    redan_face = {}
    for sy in range(2, 6):
        for sx in range(-6, 6):
            if m.is_free(sx, sx + 1, sy, sy + 1, 44, 45):
                redan_face[(sx, 44)] = DARK_TAN
        if redan_face:
            m.fill_layer(redan_face, sy0=sy, kind="plate", grain="x")
            redan_face = {}

    # Nose tip rounded saber prow bottom (`24201`, sz = 0..2)
    if m.is_free(-1, 1, 25, 27, 0, 2):
        m.place_grid("24201", RED, -1, 25, 0, high_dir="pz")
        m.place_grid("24201", RED,  0, 25, 0, high_dir="pz")
    for sy_n in (27, 28, 29):
        nc = {(sx, sz): RED for sx in (-1, 0) for sz in (0, 1) if m.is_free(sx, sx + 1, sy_n, sy_n + 1, sz, sz + 1)}
        if nc:
            m.fill_layer(nc, sy0=sy_n, kind="plate", grain="z")

    # ========================================================================
    # STEP 6 & 7: Thin Hollow Starboard & Port Sidewalls with Barrel Tumblehome
    # (1-stud thin closed skin ONLY along outermost column — completely hollow inside!)
    # ========================================================================
    def build_sidewall(side: int):
        is_port = (side == -1)
        name_it = "Sinistra (Cutaway)" if is_port else "Destra"
        sec_tag = "Sidewall Port" if is_port else "Sidewall Starboard"
        m.next_step(f"Fiancata {name_it} sottile (1 stud, pancia convessa + tumblehome)", sec_tag)

        hdir_out_to_in = "px" if is_port else "nx"  # thick/high edge toward centerline X=0!

        # 1) Upper Tumblehome curved shoulder (sy = 28..30, curved slopes tapering from bhw to dhw!)
        for sz in range(2, 108, 2):
            _, cy, _, _, bhw, dhw = hull_station(sz)
            diff = bhw - dhw
            if diff >= 2 and bhw >= 4:
                # 2x2 Curved Slope 15068 (2 plates high sy=28..30, covers [bhw-2 .. bhw))
                sx_pos = -bhw if is_port else (bhw - 2)
                if m.is_free(sx_pos, sx_pos + 2, 28, 30, sz, sz + 2):
                    m.place_grid("15068", RED, sx_pos, 28, sz, high_dir=hdir_out_to_in)
            elif diff >= 1 and bhw >= 3:
                # 1x2x2/3 30deg Slope 85984 (1 stud deep, 2 plates high sy=28..30, strictly outer 1 stud!)
                sx_pos = -bhw if is_port else (bhw - 1)
                if m.is_free(sx_pos, sx_pos + 1, 28, 30, sz, sz + 2):
                    m.place_grid("85984", RED, sx_pos, 28, sz, high_dir=hdir_out_to_in)

        # 2) Thin 1-stud Sidewall Barrel Skin (sy = chine_y .. 29, smoothly stepping outward from chine to bulge)
        for sy in range(3, 30):
            cells = {}
            for sz in range(1, 111):
                _, cy, _, chw, bhw, dhw = hull_station(sz)
                _, cy_prev, _, _, bhw_prev, _ = hull_station(max(0, sz - 1))
                _, cy_next, _, _, bhw_next, _ = hull_station(min(111, sz + 1))
                if sy <= cy or sy >= 30:
                    continue
                # Lower 4 plates flare smoothly out from chw to bhw; upper stays flush at bhw
                # so 15068/85984 curved slopes handle ALL upper inward tumblehome outside ribs/longerons!
                if sy <= cy + 4 and bhw > chw:
                    f = (sy - cy) / 4.0
                    w_at_y = round(chw + f * (bhw - chw))
                else:
                    w_at_y = bhw
                w_at_y = max(1, w_at_y)

                sx_outer = -w_at_y if is_port else (w_at_y - 1)
                # Ensure corner closure when planform steps laterally between adjacent stations
                w_nbr = max(bhw_prev, bhw_next)
                if m.is_free(sx_outer, sx_outer + 1, sy, sy + 1, sz, sz + 1):
                    cells[(sx_outer, sz)] = RED
                if abs(w_nbr - w_at_y) == 1 and sy < 27:
                    sx_bridge = (-w_at_y + 1) if is_port else (w_at_y - 2)
                    if (is_port and sx_bridge <= -5) or ((not is_port) and sx_bridge >= 4):
                        if m.is_free(sx_bridge, sx_bridge + 1, sy, sy + 1, sz, sz + 1):
                            cells[(sx_bridge, sz)] = RED
            if cells:
                m.fill_layer(cells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    build_sidewall(+1)   # Starboard (DX)
    build_sidewall(-1)   # Port (SX — 1-click removable in Studio & WebGL!)

    # ========================================================================
    # STEP 8: Arched Hollow Foredeck Skin (sub_ponte_prua.ldr, sz = 0..25, A -> D)
    # ========================================================================
    m.next_step("Ponte di prua arcuato e cavo (Rosso Corsa, sz=0..25) — rimovibile con 1 clic", "Foredeck Shell")

    # Arched thin shell rising from datum sy=30 up to sy=37 above the forebody, hollow over formers A..D!
    by_y_fore: Dict[int, Dict[Tuple[int, int], int]] = defaultdict(dict)
    for sz in range(1, 25):
        _, _, ty, _, _, dhw = hull_station(sz)
        for sy in range(30, ty):
            frac = (sy - 30) / max(1, ty - 30)
            w_arc = max(1, round(dhw * math.sqrt(max(0.0, 1.0 - frac * frac))))
            if sz <= 2:
                w_arc = 1
            for sx in (-w_arc, w_arc - 1):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    by_y_fore[sy][(sx, sz)] = RED
            if w_arc >= 2 and frac >= 0.55:
                for sx in (-w_arc + 1, w_arc - 2):
                    if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                        by_y_fore[sy][(sx, sz)] = RED
    for sy_f, sub in sorted(by_y_fore.items()):
        m.fill_layer(sub, sy0=sy_f, kind="plate", grain="z", stagger=sy_f % 2)

    # Smooth curved deck shoulders along sz = 2..24 (`15068` facing laterally!)
    for sz in range(2, 24, 2):
        _, _, ty, _, _, dhw = hull_station(sz)
        if dhw >= 4:
            if m.is_free(-dhw, -dhw + 2, 30, 32, sz, sz + 2):
                m.place_grid("15068", RED, -dhw, 30, sz, high_dir="px")
            if m.is_free(dhw - 2, dhw, 30, 32, sz, sz + 2):
                m.place_grid("15068", RED, dhw - 2, 30, sz, high_dir="nx")
    # Smooth rounded crown tiles along nose -> Former D!
    f_tiles = {}
    for sz in range(1, 25):
        _, _, ty, _, _, _ = hull_station(sz)
        for sx in (-1, 0):
            if m.is_free(sx, sx + 1, ty, ty + 1, sz, sz + 1):
                f_tiles[(sx, sz, ty)] = RED
    for yl in sorted({y for (_, _, y) in f_tiles}):
        sub = {(sx, sz): c for (sx, sz, y), c in f_tiles.items() if y == yl}
        m.fill_layer(sub, sy0=yl, kind="tile", grain="z")

    # ========================================================================
    # STEP 9: Wing-Saddle Deck (E..G) & Brown Leather Cockpit Coaming (H..K)
    # ========================================================================
    m.next_step("Sella alare (E-G) con asole longheroni & bordo abitacolo in pelle (Brown)", "Wing Saddle & Cockpit Rim")

    # Wing-saddle deck over E..G (sz = 25..46) with twin wing-spar fairings (sy = 30..36) & smooth top deck
    for sy in range(30, 36):
        sc = {}
        for sz in range(25, 46):
            _, _, ty, _, _, dhw = hull_station(sz)
            w_arc = dhw - (sy - 30) // 2
            w_arc = max(2, min(dhw, w_arc))
            # Leave recessed side wing-spar pockets right at Formers E (sz=26) & G (sz=39) at sy=30..33!
            for sx in (-w_arc, w_arc - 1):
                if sz in (26, 39) and sy < 33 and abs(sx + 0.5) >= 3:
                    continue
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    sc[(sx, sz)] = DBG if sz in (26, 39) else RED
        if sc:
            m.fill_layer(sc, sy0=sy, kind="plate", grain="z")
    # Wing saddle smooth crown deck (sy = 36 plate + 37 tile across sz = 25..45)
    m.fill_layer({(sx, sz): RED for sx in range(-2, 2) for sz in range(25, 45) if m.is_free(sx, sx + 1, 36, 37, sz, sz + 1)}, sy0=36, kind="plate", grain="z")
    m.fill_layer({(sx, sz): RED for sx in range(-2, 2) for sz in range(25, 45) if m.is_free(sx, sx + 1, 37, 38, sz, sz + 1)}, sy0=37, kind="tile", grain="z")

    # Sculpted Cockpit Coaming Ring in Brown Leather (sz = 46..62, open center well sx = -3..+3!)
    for sy in (30, 31):
        rc = {}
        for sz in range(46, 62):
            _, _, _, _, _, dhw = hull_station(sz)
            sx_in = max(2, dhw - 1)
            for sx in (-dhw, -sx_in, sx_in - 1, dhw - 1):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    rc[(sx, sz)] = BROWN if sy == 31 else RED
        if rc:
            m.fill_layer(rc, sy0=sy, kind="plate", grain="z")
    # Leather coaming front brow (sz=45..47) + sloped cockpit side rails (sz=46..61) + headrest fairing!
    m.fill_layer({(sx, sz): BROWN for sx in range(-3, 3) for sz in (46,)}, sy0=32, kind="tile", grain="x")
    m.fill_layer({(sx, sz): BROWN for sx in (-3, 2) for sz in range(47, 61)}, sy0=32, kind="tile", grain="z")
    # Raised headrest fairing transition ahead of Former K (sz = 59..62)
    for sz, top_h in ((59, 36), (60, 38), (61, 40)):
        for sy_h in range(32, top_h):
            hc = {(sx, sz): (BROWN if sz == 59 else RED) for sx in (-2, 1) if m.is_free(sx, sx + 1, sy_h, sy_h + 1, sz, sz + 1)}
            if hc:
                m.fill_layer(hc, sy0=sy_h, kind="plate", grain="x")
        if m.is_free(-1, 1, top_h - 1, top_h, sz, sz + 1):
            m.fill_layer({(-1, sz): RED, (0, sz): RED}, sy0=top_h - 1, kind="plate", grain="x")

    # ========================================================================
    # STEP 10: High Semi-Circular Hollow Rear Turtledeck (sub_ponte_poppa.ldr, K..Stern)
    # ========================================================================
    m.next_step("Ponte posteriore semicircolare (dorso K-Poppa, hollow arch) — rimovibile con 1 clic", "Rear Turtledeck")

    # Interlocking arched thin shell mirroring Sheet 2 Formers K, L, M, N, O, P!
    by_y_turtle: Dict[int, Dict[Tuple[int, int], int]] = defaultdict(dict)
    for sz in range(62, 111):
        _, _, ty, _, _, dhw = hull_station(sz)
        for sy in range(30, ty):
            frac = (sy - 30) / max(1, ty - 30)
            w_arc = max(1, round(dhw * math.sqrt(max(0.0, 1.0 - frac * frac))))
            for sx in (-w_arc, w_arc - 1):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    by_y_turtle[sy][(sx, sz)] = RED
            # Add inner sealing step on gentle upper curve so top arch reads completely closed
            if w_arc >= 2 and frac >= 0.55:
                for sx in (-w_arc + 1, w_arc - 2):
                    if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                        by_y_turtle[sy][(sx, sz)] = RED

    for sy_l, sub in sorted(by_y_turtle.items()):
        m.fill_layer(sub, sy0=sy_l, kind="plate", grain="z", stagger=sy_l % 2)

    # Smooth external lateral curved slopes along lower edge of turtledeck (sy = 30..32) + top crown tiles!
    for sz in range(62, 96, 2):
        _, _, ty, _, _, dhw = hull_station(sz)
        if dhw >= 3 and m.is_free(-dhw, -dhw + 2, 30, 32, sz, sz + 2):
            m.place_grid("15068", RED, -dhw, 30, sz, high_dir="px")
        if dhw >= 3 and m.is_free(dhw - 2, dhw, 30, 32, sz, sz + 2):
            m.place_grid("15068", RED, dhw - 2, 30, sz, high_dir="nx")

    # Smooth tapering spine tiles atop Rear Turtledeck (K -> Stern)
    t_tiles: Dict[int, Dict[Tuple[int, int], int]] = defaultdict(dict)
    for sz in range(62, 111):
        _, _, ty, _, _, _ = hull_station(sz)
        for sx in (-1, 0):
            if m.is_free(sx, sx + 1, ty, ty + 1, sz, sz + 1):
                t_tiles[ty][(sx, sz)] = RED
    for y_t, sub in sorted(t_tiles.items()):
        m.fill_layer(sub, sy0=y_t, kind="tile", grain="z")

    return m


# ============================================================================
# Optimize Foredeck Plate Consolidation Helper (already crisp, keeps exact shells)
# ============================================================================

# Audit keys matching Studio physical Technic rules
AXLE_KEYS = {"3705", "3706", "3707", "3708", "4519", "32073", "32062"}
PIN_KEYS = {"2780", "3673", "6558"}
LIFTARM_KEYS = {"32523", "32316", "32524", "40490", "32525", "41239", "32278"}
HOLE_BRICK_KEYS = {"6541", "3700", "3701", "3894", "3702", "2730", "3895", "3703", "32064a"}


def audit_technic_collisions(model: LDrawModel) -> List[str]:
    """
    Studio-grade 3D AABB collision check across ALL Technic elements (Liftarms, Pins, Axles, Technic Bricks).
    Allows only legal pin-through-hole and axle-through-hole passes.
    """
    issues: List[str] = []
    eps = 0.6
    n = len(model.parts)

    def aabb_hit(a, b) -> bool:
        return (a[0] + eps < b[1] and a[1] - eps > b[0] and
                a[2] + eps < b[3] and a[3] - eps > b[2] and
                a[4] + eps < b[5] and a[5] - eps > b[4])

    pin_carriers = HOLE_BRICK_KEYS | LIFTARM_KEYS
    for i in range(n):
        pi = model.parts[i]
        if PARTS[pi.part_key].solid_voxels:
            continue
        for j in range(i + 1, n):
            pj = model.parts[j]
            ki, kj = pi.part_key, pj.part_key
            if not aabb_hit(pi.wbbox, pj.wbbox):
                continue
            if (ki in PIN_KEYS and kj in pin_carriers) or (kj in PIN_KEYS and ki in pin_carriers):
                continue
            bx0, bx1, by0, by1, bz0, bz1 = pi.wbbox
            cx0, cx1, cy0, cy1, cz0, cz1 = pj.wbbox
            issues.append(
                f"3D overlap: {ki}({pi.custom_shape}) vs {kj}({pj.section}/{pj.custom_shape}) "
                f"X[{max(bx0,cx0):.1f},{min(bx1,cx1):.1f}] Y[{max(by0,cy0):.1f},{min(by1,cy1):.1f}] Z[{max(bz0,cz0):.1f},{min(bz1,cz1):.1f}]"
            )
    return issues


# ============================================================================
# 8-Submodel BrickLink Studio MPD Exporter
# ============================================================================

MPD_SUBMODELS = [
    ("struttura_centine_longheroni.ldr", "Scheletro leggero: Chiglia profilata + 15 Centine cave (A-P) + Longheroni Technic + Abitacolo"),
    ("sub_culla_studio.ldr",             "Culla espositiva da banco (rimovibile con 1 clic per scafo isolato)"),
    ("sub_carena_inferiore.ldr",         "Carena inferiore cava a V in legno (Tan): prua a sciabola + Redan 4p"),
    ("sub_fiancata_dx.ldr",              "Fiancata Destra sottile (pancia convessa + tumblehome)"),
    ("sub_fiancata_sx.ldr",              "Fiancata Sinistra sottile (rimovibile con 1 clic per vista spaccata!)"),
    ("sub_ponte_prua.ldr",               "Ponte di prua arcuato e cavo (A-D)"),
    ("sub_sella_ala_cockpit.ldr",        "Sella alare (E-G) & bordo abitacolo in pelle (H-K)"),
    ("sub_ponte_poppa.ldr",              "Dorso posteriore semicircolare cavo (K-Poppa)"),
]


def classify_part_group(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Display Cradle":
        return "sub_culla_studio.ldr"
    if sec == "Lower Boat Hull Skin":
        return "sub_carena_inferiore.ldr"
    if sec == "Sidewall Starboard":
        return "sub_fiancata_dx.ldr"
    if sec == "Sidewall Port":
        return "sub_fiancata_sx.ldr"
    if sec == "Foredeck Shell":
        return "sub_ponte_prua.ldr"
    if sec == "Wing Saddle & Cockpit Rim":
        return "sub_sella_ala_cockpit.ldr"
    if sec == "Rear Turtledeck":
        return "sub_ponte_poppa.ldr"
    return "struttura_centine_longheroni.ldr"


def export_fuselage_mpd(model: LDrawModel, filepath: str) -> Dict[str, int]:
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    fmt = lambda v: "0" if abs(v) < 1e-6 else f"{v:.4f}".rstrip("0").rstrip(".")

    groups: Dict[str, List[PlacedPart]] = {name: [] for name, _ in MPD_SUBMODELS}
    for pp in model.parts:
        groups[classify_part_group(pp)].append(pp)
    assert sum(len(v) for v in groups.values()) == len(model.parts), "MPD count mismatch!"

    main_name = os.path.basename(filepath)
    lines = [
        f"0 FILE {main_name}",
        f"0 {model.title} (MPD 8 Submodels)",
        f"0 Name: {main_name}",
        f"0 Author: {model.author}",
        "0 !LDRAW_ORG Model",
        "0 !LICENSE Redistributable under CCAL version 2.0",
        "",
    ]
    for name, _ in MPD_SUBMODELS:
        lines.append(f"1 16 0 0 0 1 0 0 0 1 0 0 0 1 {name}")
    lines.extend(["0 NOFILE", ""])

    for name, desc in MPD_SUBMODELS:
        lines.extend([
            f"0 FILE {name}",
            f"0 {desc}",
            f"0 Name: {name}",
            f"0 Author: {model.author}",
            "0 !LDRAW_ORG Model",
            "",
        ])
        for pp in groups[name]:
            spec = PARTS[pp.part_key]
            rstr = " ".join(fmt(v) for v in pp.rot)
            lines.append(f"1 {pp.color} {fmt(pp.tx)} {fmt(pp.ty)} {fmt(pp.tz)} {rstr} {spec.ldraw}")
        lines.extend(["0 NOFILE", ""])

    with open(filepath, "w") as f:
        f.write("\n".join(lines))
    return {name: len(groups[name]) for name, _ in MPD_SUBMODELS}


def export_filtered_viewer_json(model: LDrawModel, exclude_groups: set) -> dict:
    vdata = model.export_viewer_data()
    vdata["parts"] = [vdata["parts"][i] for i, pp in enumerate(model.parts) if classify_part_group(pp) not in exclude_groups]
    return vdata


def export_interactive_html_data(model: LDrawModel) -> dict:
    vdata = model.export_viewer_data()
    groups: Dict[str, list] = defaultdict(list)
    for i, pp in enumerate(model.parts):
        gname = classify_part_group(pp).replace(".ldr", "")
        groups[gname].append(vdata["parts"][i])
    return {
        "groups": {
            g: [[round(v, 1) if isinstance(v, (int, float)) else v for v in p[:10]] for p in plist]
            for g, plist in groups.items()
        }
    }


# ============================================================================
# 1:1 Blueprint Overlay Compositor against oz4280 Sheet 1 Hull Drawings
# ============================================================================

def render_fuselage_blueprint_overlay(
    json_path: str,
    sheet1_path: str,
    out_png: str,
    ref_json_path: Optional[str] = None,
    ink_tint: Tuple[int, int, int] = (8, 35, 130),
    side_title: Optional[str] = None,
    top_title: Optional[str] = None,
    opacity_fade: float = 0.78,
):
    """
    Composite our isolated LEGO Macchi M.33 hull (Side & Top Planform, without cradle)
    directly behind the clean ink lines extracted from Sheet 1 of Macchi_M33_40in_oz4280.pdf!
    """
    data = json.load(open(json_path))
    colors = {int(k): tuple(int(v["hex"].lstrip("#")[i:i+2], 16) for i in (0, 2, 4)) for k, v in data["colors"].items()}
    parts = data["parts"]
    ref_parts = json.load(open(ref_json_path))["parts"] if ref_json_path else parts

    xs = [v for p in ref_parts for v in (p[0], p[1])]
    ys = [v for p in ref_parts for v in (p[2], p[3])]
    zs = [v for p in ref_parts for v in (p[4], p[5])]
    ctr = (0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys)), 0.5 * (min(zs) + max(zs)))

    # 1) Render LEGO Side Profile (nose left -> yaw=-90 deg!) and Top Planform (nose left -> roll/rot)
    # Using yaw_deg = -90 renders Nose (low Z) at LEFT (-X screen) and Stern (high Z) at RIGHT (+X screen)!
    W, H = 1400, 900
    s_side = (W * 0.86) / (max(zs) - min(zs))
    side_img, side_box = render_lego_panel(parts, colors, W, H // 2, yaw_deg=-90, pitch_deg=0, scale=s_side, center=ctr, opacity_fade=opacity_fade)
    # At yaw=-90, pitch=90: Nose (-Z) LEFT, Stern (+Z) RIGHT, Starboard (+X) UP!
    top_img, top_box = render_lego_panel(parts, colors, W, H // 2, yaw_deg=-90, pitch_deg=90, scale=s_side, center=ctr, opacity_fade=opacity_fade)

    if ref_json_path:
        _, align_side_box = render_lego_panel(ref_parts, colors, W, H // 2, yaw_deg=-90, pitch_deg=0, scale=s_side, center=ctr, opacity_fade=opacity_fade)
        _, align_top_box = render_lego_panel(ref_parts, colors, W, H // 2, yaw_deg=-90, pitch_deg=90, scale=s_side, center=ctr, opacity_fade=opacity_fade)
    else:
        align_side_box, align_top_box = side_box, top_box

    # 2) Extract ink line-art from sheet1_hull_views.png (2400 x 1203)
    src = Image.open(sheet1_path).convert("L")
    px = src.load()

    def extract_hull_ink(x0, y0, x1, y1, tint=ink_tint):
        sub = Image.new("RGBA", (x1 - x0, y1 - y0), (0, 0, 0, 0))
        sp = sub.load()
        for yy in range(y0, y1):
            for xx in range(x0, x1):
                v = px[xx, yy]
                if v < 195:
                    a = min(255, int((195 - v) * 2.2))
                    sp[xx - x0, yy - y0] = tint + (a,)
        return sub

    # Side Hull ink bbox from grid_sheet1_hull_views.png: nose x=70 -> stern x=2130, y=104 (K turtledeck peak) -> y=401 (H_pre keel)
    bp_side = extract_hull_ink(68, 102, 2132, 404, tint=ink_tint)
    # Top Planform ink bbox: nose x=70 -> stern x=2130, centerline y=822 (flanks y=690..954)
    bp_top  = extract_hull_ink(68, 690, 2132, 954, tint=ink_tint)

    # Resize each blueprint uniformly to match the exact LEGO hull length (lego_w = maxx - minx)
    # aligning horizontally center-to-center and vertically by datum / centerline!
    lego_side_w = align_side_box[2] - align_side_box[0]
    sc_bp_side = lego_side_w / bp_side.size[0]
    bp_side_r = bp_side.resize((round(lego_side_w), round(bp_side.size[1] * sc_bp_side)), Image.Resampling.LANCZOS)
    sx_off = round(align_side_box[0])
    sy_off = round(align_side_box[3] - bp_side_r.size[1])  # align keel bottom (H_pre bottom = pixel 404) cleanly!
    side_img.alpha_composite(bp_side_r, (sx_off, sy_off))

    lego_top_w = align_top_box[2] - align_top_box[0]
    sc_bp_top = lego_top_w / bp_top.size[0]
    bp_top_r = bp_top.resize((round(lego_top_w), round(bp_top.size[1] * sc_bp_top)), Image.Resampling.LANCZOS)
    tx_off = round(align_top_box[0])
    ty_off = round(0.5 * (align_top_box[1] + align_top_box[3]) - bp_top_r.size[1] * 0.5)
    top_img.alpha_composite(bp_top_r, (tx_off, ty_off))

    canvas = Image.new("RGB", (W, H), (247, 249, 252))
    canvas.paste(side_img.convert("RGB"), (0, 0))
    canvas.paste(top_img.convert("RGB"), (0, H // 2))
    dr = ImageDraw.Draw(canvas)
    dr.line([(0, H // 2), (W, H // 2)], fill=(195, 202, 212), width=2)
    dr.text((18, 12), side_title or "SIDE PROFILE OVERLAY: oz4280 Sheet 1 Blueprint (Navy Ink) vs v5 LEGO Fuselage (L = 112 studs = 89.6 cm)", fill=(25, 35, 55))
    dr.text((18, H // 2 + 12), top_title or "TOP PLANFORM OVERLAY: oz4280 Sheet 1 vs v5 LEGO Fuselage (Max Beam = 14 studs = 11.2 cm)", fill=(25, 35, 55))
    canvas.save(out_png)
    print(f"Saved blueprint overlay: {out_png}")


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description="Build Macchi M.33 v5_fuselage_lab Isolated Lightweight Hull Study.")
    parser.add_argument("--out-dir", default=os.path.join(root, "versions", "v5_fuselage_lab"))
    args = parser.parse_args()
    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)

    model = build_v5_fuselage_lab()

    print(f"=== {model.title} ===")
    print(f"Total parts placed    : {len(model.parts)}")
    print(f"Voxel collisions      : {len(model.collisions)}")
    for c in model.collisions[:15]:
        print("  VOXEL:", c)

    tech_issues = audit_technic_collisions(model)
    print(f"Technic 3D collisions : {len(tech_issues)}")
    for t in tech_issues[:15]:
        print("  STUDIO:", t)

    rb_gz = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch/catalog/elements.csv.gz"
    missing = model.verify_catalog(rb_gz)
    print(f"Catalog mismatches    : {len(missing)}")
    for msg in missing:
        print("  CATALOG:", msg)

    # Physical & hollow volume audit (excluding display cradle)
    hull_parts = [p for p in model.parts if p.section != "Display Cradle"]
    skel_parts = [p for p in hull_parts if classify_part_group(p) == "struttura_centine_longheroni.ldr"]
    skin_parts = [p for p in hull_parts if classify_part_group(p) != "struttura_centine_longheroni.ldr"]

    xs = [v for p in hull_parts for v in (p.wbbox[0], p.wbbox[1])]
    ys = [v for p in hull_parts for v in (p.wbbox[2], p.wbbox[3])]
    zs = [v for p in hull_parts for v in (p.wbbox[4], p.wbbox[5])]

    # Calculate enclosed aerodynamic volume vs actual plastic bounding volume inside hull!
    enclosed_vol = 0.0
    for sz in range(1, 111):
        ky, cy, ty, chw, bhw, dhw = hull_station(sz)
        # Approximate cross-section area in LDU^2 per 20-LDU slice:
        h_plates = (ty - 0.5 * (ky + cy))
        w_avg_studs = (chw + 2 * bhw + dhw) / 2.0  # full width approx
        enclosed_vol += (w_avg_studs * 20.0) * (h_plates * 8.0) * 20.0
    placed_vol = sum(
        (p.wbbox[1] - p.wbbox[0]) * (p.wbbox[3] - p.wbbox[2]) * (p.wbbox[5] - p.wbbox[4])
        for p in hull_parts
    )
    hollow_pct = max(0.0, (1.0 - placed_vol / max(1.0, enclosed_vol)) * 100.0)

    print(f"Hull dimensions       : {(max(zs)-min(zs))*0.04:.1f} cm L x {(max(xs)-min(xs))*0.04:.1f} cm Beam x {(max(ys)-min(ys))*0.04:.1f} cm H")
    print(f"Hull part breakdown   : {len(hull_parts)} hull parts ({len(skel_parts)} skeleton + {len(skin_parts)} thin skin) + {len(model.parts)-len(hull_parts)} cradle")
    print(f"Hollow air cavity est.: {hollow_pct:.1f}% hollow interior (plastic box vol {placed_vol/1e6:.2f}M vs hull vol {enclosed_vol/1e6:.2f}M LDU^3)")

    ldr_path  = os.path.join(out_dir, "macchi_m33_v5_fuselage_lab.ldr")
    mpd_path  = os.path.join(out_dir, "macchi_m33_v5_fuselage_lab.mpd")
    xml_path  = os.path.join(out_dir, "macchi_m33_v5_fuselage_lab_bricklink.xml")
    csv_path  = os.path.join(out_dir, "macchi_m33_v5_fuselage_lab_bom.csv")
    json_path = os.path.join(out_dir, "macchi_m33_v5_fuselage_lab_viewer_data.json")

    scratch_dir = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch"
    closed_json   = os.path.join(scratch_dir, "v5_fuselage_closed.json")
    cutaway_json  = os.path.join(scratch_dir, "v5_fuselage_cutaway.json")
    skeleton_json = os.path.join(scratch_dir, "v5_fuselage_skeleton.json")

    png_closed       = os.path.join(out_dir, "macchi_m33_v5_fuselage_closed_4view.png")
    png_cutaway      = os.path.join(out_dir, "macchi_m33_v5_fuselage_cutaway_4view.png")
    png_overlay      = os.path.join(out_dir, "macchi_m33_v5_fuselage_blueprint_overlay.png")
    png_skel_overlay = os.path.join(out_dir, "macchi_m33_v5_fuselage_skeleton_blueprint_overlay.png")

    model.export_ldraw(ldr_path)
    sub_counts = export_fuselage_mpd(model, mpd_path)
    print("MPD submodels         :", sub_counts)
    model.export_bricklink_xml(xml_path)
    model.export_bom_csv(csv_path)

    full_vdata = model.export_viewer_data()
    with open(json_path, "w") as f:
        json.dump(full_vdata, f)
    with open(closed_json, "w") as f:
        json.dump(export_filtered_viewer_json(model, {"sub_culla_studio.ldr"}), f)
    with open(cutaway_json, "w") as f:
        json.dump(export_filtered_viewer_json(model, {"sub_culla_studio.ldr", "sub_fiancata_sx.ldr", "sub_ponte_prua.ldr", "sub_ponte_poppa.ldr"}), f)
    skeleton_vdata = dict(full_vdata)
    skeleton_vdata["parts"] = [
        full_vdata["parts"][i]
        for i, pp in enumerate(model.parts)
        if pp.section in {"Longerons & Keel", "15 Hollow Formers A-P"}
    ]
    with open(skeleton_json, "w") as f:
        json.dump(skeleton_vdata, f)

    render_4view(closed_json, png_closed)
    render_4view(cutaway_json, png_cutaway)

    sheet1_png = os.path.join(scratch_dir, "m33_pages", "sheet1_hull_views.png")
    if os.path.exists(sheet1_png):
        render_fuselage_blueprint_overlay(closed_json, sheet1_png, png_overlay)
        render_fuselage_blueprint_overlay(
            skeleton_json,
            sheet1_png,
            png_skel_overlay,
            ref_json_path=closed_json,
            ink_tint=(210, 22, 28),
            side_title="SIDE PROFILE OVERLAY (SOLO SCHELETRO): oz4280 Sheet 1 (Red Ink) vs 15 Centine A-P + Longheroni (557 pz)",
            top_title="TOP PLANFORM OVERLAY (SOLO SCHELETRO): oz4280 Sheet 1 vs Chiglia, Longheroni & 15 Ordinate A-P",
            opacity_fade=0.80,
        )

    html_json = os.path.join(scratch_dir, "v5_fuselage_interactive.json")
    with open(html_json, "w") as f:
        json.dump(export_interactive_html_data(model), f)
    print(f"Exported v5_fuselage_lab ({len(full_vdata['bom'])} unique lots): {out_dir}")


if __name__ == "__main__":
    main()
