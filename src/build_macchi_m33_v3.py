"""
Parametric Generator for the Macchi M.33 (1925) — Porco Rosso Edition
Version v3: Blueprint-Exact 1:20 Collector Scale (~48 cm wingspan)

Applies all 4 geometric alignment refinements surfaced by the v2 4-view blueprint overlay:
  1. Wing shifted +3 studs aft (sz = 16..27) to match Top View planform 1:1.
  2. Deeper boat hull (+4 plates) & higher wing shoulder (sy = 15..20) matching Front & Side Views.
  3. Engine pylon & nacelle raised (+6 plates, centerline sy = 37) and shifted +3 studs aft
     so propeller plane aligns dead-on with the original Side View, plus taller vertical fin (sy = 41).
  4. Under-wing stabilizing floats moved outboard to |sx| = 22..24 (75% half-span) matching Front View.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from typing import Dict, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ldraw_engine import (
    BLACK,
    BROWN,
    DARK_TAN,
    DBG,
    GOLD,
    GREEN,
    LBG,
    PARTS,
    RED,
    TAN,
    TRANS_CLEAR,
    WHITE,
    LDrawModel,
    mat_mul3,
    rot_x_mat,
    rot_y_mat,
    rot_z_mat,
)
from render_4view import render_4view
from render_overlay import render_overlay_sheet


# ============================================================================
# Blueprint-Calibrated v3 Profiles (1:20 Scale — 60 stud span x 54 stud length)
# ============================================================================

def hull_chine_hw(sz: int) -> int:
    if sz < 0 or sz > 46:
        return 0
    if sz <= 1:
        return 1
    if sz <= 3:
        return 2
    if sz <= 7:
        return 3
    if sz <= 28:
        return 4  # Full 8-stud flared boat chine
    if sz <= 34:
        return 3
    if sz <= 40:
        return 2
    return 1


def hull_upper_hw(sz: int) -> int:
    if sz < 0 or sz > 46:
        return 0
    if sz <= 1:
        return 1
    if sz <= 4:
        return 2
    if sz <= 30:
        return 3  # 6-stud rounded upper hull above 8-stud chine
    if sz <= 40:
        return 2
    return 1


def hull_keel_y(sz: int) -> int:
    """Deep sweeping curved boat keel from pointed prow (sy=9) down to step (sy=0) at sz=24."""
    if sz <= 1:
        return 8
    if sz <= 3:
        return 6
    if sz <= 5:
        return 5
    if sz <= 8:
        return 4
    if sz <= 11:
        return 3
    if sz <= 14:
        return 2
    if sz <= 17:
        return 1
    if sz <= 24:
        return 0  # Deepest forward planing keel right ahead of redan step!
    # Dramatic 5-plate hydrodynamic step (Redan) at sz = 24 -> 25!
    if sz <= 28:
        return 5
    if sz <= 32:
        return 6
    if sz <= 36:
        return 7
    if sz <= 40:
        return 8
    if sz <= 43:
        return 9
    return 10


def hull_chine_y(sz: int) -> int:
    """Boat chine elevation (widest waterline edge, 8 plates above keel at mid-hull!)."""
    if sz <= 1:
        return 9
    if sz <= 5:
        return 8
    if sz <= 12:
        return 8
    if sz <= 24:
        return 7  # 7 plates of deep V-deadrise below chine!
    if sz <= 28:
        return 8
    if sz <= 34:
        return 9
    if sz <= 40:
        return 10
    return 11


def hull_deck_y(sz: int) -> int:
    """Upper arched boat deck elevation (4 plates taller at mid-body to match Front/Side Views)."""
    if sz <= 1:
        return 10
    if sz <= 3:
        return 12
    if sz <= 6:
        return 13
    if sz <= 10:
        return 15
    if sz <= 14:
        return 16
    if sz <= 31:
        return 17  # High arched wing shoulder & cockpit deck!
    if sz <= 35:
        return 16
    if sz <= 41:
        return 15
    if sz <= 44:
        return 15
    return 16


def wing_chord_bounds(ax: int) -> Tuple[int, int]:
    """Wing chord shifted +3 studs aft (sz = 16..27) to match Top View blueprint 1:1."""
    if ax < 3 or ax > 29:
        return (0, 0)
    if ax <= 10:
        return (16, 27)  # 11-stud root chord
    if ax <= 17:
        return (17, 27)  # 10-stud mid-inner chord
    if ax <= 24:
        return (17, 26)  # 9-stud mid-outer chord
    if ax <= 27:
        return (18, 26)  # 8-stud outer chord
    if ax == 28:
        return (18, 25)
    return (19, 24)      # Rounded wingtip


def wing_base_y(ax: int) -> int:
    """Elevated shoulder wing with authentic upward dihedral (+2 plates from root to tip)."""
    if ax <= 15:
        return 15
    if ax <= 23:
        return 16
    return 17


def build_macchi_m33_v3() -> LDrawModel:
    m = LDrawModel(
        title="Macchi M.33 (1925) - Porco Rosso Edition v3 Blueprint-Exact (1:20 Scale)",
        author="Antigravity LEGO CAD",
    )

    # ========================================================================
    # STEP 1: Deep V-Chine Flying-Boat Hull Bottom (Tan + Dark Tan Keel)
    # ========================================================================
    m.next_step("Carena a V profonda da barca (Tan), prua a sciabola e redan da 5 plate", "Boat Hull Bottom")

    # 1A) Sharp Central V-Keel (2 studs wide, sy = keel .. chine)
    for sy in range(0, 11):
        keel_cells: Dict[Tuple[int, int], int] = {}
        for sz in range(0, 47):
            k = hull_keel_y(sz)
            ch = hull_chine_y(sz)
            if sy < k or sy >= ch:
                continue
            for sx in (-1, 0):
                keel_cells[(sx, sz)] = DARK_TAN if sy == k else TAN
        if keel_cells:
            m.fill_layer(keel_cells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # 1B) Sweeping Boat-Bow Prow Undercut (sz = 0..17)
    for pkey, sx, sy, sz in [
        ("32803", -1, 6, 0),
        ("3747b", -1, 4, 2),
        ("32803", -1, 3, 5),
        ("32803", -1, 2, 8),
        ("32803", -1, 1, 11),
        ("32803", -1, 0, 14),
    ]:
        spec = PARTS[pkey]
        wx, hp, wz = spec.dims
        if m.is_free(sx, sx + wx, sy, sy + hp, sz, sz + wz):
            m.place_grid(pkey, TAN, sx, sy, sz, high_dir="pz")

    # 1C) Deep 45° Lateral V-Bottom Deadrise Flanks (sx = -3..-1 and +1..+3)
    for sz in range(17, 25, 2):  # Main deep planing hull (keel=0)
        if m.is_free(-3, -1, 1, 4, sz, sz + 2):
            m.place_grid("3660", TAN, -3, 1, sz, high_dir="px")
        if m.is_free(1, 3, 1, 4, sz, sz + 2):
            m.place_grid("3660", TAN,  1, 1, sz, high_dir="nx")
    for sz in range(13, 17, 2):  # keel = 1..2
        if m.is_free(-3, -1, 2, 5, sz, sz + 2):
            m.place_grid("3660", TAN, -3, 2, sz, high_dir="px")
        if m.is_free(1, 3, 2, 5, sz, sz + 2):
            m.place_grid("3660", TAN,  1, 2, sz, high_dir="nx")
    for sz, sy_v in [(11, 3), (9, 4), (7, 5), (5, 6)]:
        if m.is_free(-3, -1, sy_v, sy_v + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -3, sy_v, sz, high_dir="px")
        if m.is_free(1, 3, sy_v, sy_v + 2, sz, sz + 2):
            m.place_grid("32803", TAN,  1, sy_v, sz, high_dir="nx")
    if m.is_free(-2, -1, 6, 8, 2, 4):
        m.place_grid("24201", TAN, -2, 6, 2, high_dir="pz")
    if m.is_free(1, 2, 6, 8, 2, 4):
        m.place_grid("24201", TAN,  1, 6, 2, high_dir="pz")

    # 1D) Outer Overhanging Boat Chine Flare (sx = -4..-2 and +2..+4, up to sy = chine_y!)
    for sz in range(13, 25, 2):  # chine at sy=7 -> 3660 or 32803 at sy=5..7!
        if m.is_free(-4, -2, 5, 7, sz, sz + 2):
            m.place_grid("32803", TAN, -4, 5, sz, high_dir="px")
        if m.is_free(2, 4, 5, 7, sz, sz + 2):
            m.place_grid("32803", TAN,  2, 5, sz, high_dir="nx")
        # Extra intermediate V-step plate at sy=4 for sz=17..25 so zero gap between 3660 (1..4) and 32803 (5..7)!
        if sz >= 17:
            for sx in (-3, -2, 1, 2):
                if m.is_free(sx, sx + 1, 4, 5, sz, sz + 2):
                    m.place_grid("3023", TAN, sx, 4, sz, high_dir="px")
    for sz in (9, 11):  # chine at sy=8 -> flare at sy=6..8
        if m.is_free(-4, -2, 6, 8, sz, sz + 2):
            m.place_grid("32803", TAN, -4, 6, sz, high_dir="px")
        if m.is_free(2, 4, 6, 8, sz, sz + 2):
            m.place_grid("32803", TAN,  2, 6, sz, high_dir="nx")

    # 1E) Aft Planing Boat Stern V-Hull behind 5-plate Redan (sz = 25..43)
    for sz in (25, 27):  # hw=4, chine=8 -> flare at sy=6..8
        if m.is_free(-4, -2, 6, 8, sz, sz + 2):
            m.place_grid("32803", TAN, -4, 6, sz, high_dir="px")
        if m.is_free(2, 4, 6, 8, sz, sz + 2):
            m.place_grid("32803", TAN,  2, 6, sz, high_dir="nx")
    for sz in (29, 31, 33):  # hw=3, chine=9 -> flare at sy=7..9
        if m.is_free(-3, -1, 7, 9, sz, sz + 2):
            m.place_grid("32803", TAN, -3, 7, sz, high_dir="px")
        if m.is_free(1, 3, 7, 9, sz, sz + 2):
            m.place_grid("32803", TAN,  1, 7, sz, high_dir="nx")
    for sz in (35, 37, 39):  # hw=2, chine=10 -> narrow curved stern at sy=8..10
        if m.is_free(-2, -1, 8, 10, sz, sz + 2):
            m.place_grid("24201", TAN, -2, 8, sz, high_dir="nz")
        if m.is_free(1, 2, 8, 10, sz, sz + 2):
            m.place_grid("24201", TAN,  1, 8, sz, high_dir="nz")
    for sz, sy in [(29, 5), (33, 6), (37, 7), (41, 8)]:
        if m.is_free(-1, 1, sy, sy + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -1, sy, sz, high_dir="nz")

    # Structural internal Tan backing inside V-hull cavities
    for sy in range(4, 9):
        fill_v: Dict[Tuple[int, int], int] = {}
        for sz in range(2, 35):
            ch = hull_chine_y(sz)
            k = hull_keel_y(sz)
            if sy < k + 1 or sy >= ch:
                continue
            hw_c = hull_chine_hw(sz)
            for sx in range(-hw_c + 1, hw_c - 1):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    fill_v[(sx, sz)] = TAN
        if fill_v:
            m.fill_layer(fill_v, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # ========================================================================
    # STEP 2: Chine Waterline Deck, Tumblehome Red Sides & Longitudinal Spine
    # ========================================================================
    m.next_step("Spigolo di carena, fiancate curve rastremate (Rosso Corsa) e spina interna", "Hull Core & Tumblehome")

    # Chine waterline deck + lower/mid hull walls (sy = 7..14)
    # Cockpit recessed bay: sz = 26..32, sx = -2..2, floor at sy = 11!
    for sy in range(7, 15):
        cells = {}
        for sz in range(0, 47):
            ch = hull_chine_y(sz)
            dk = hull_deck_y(sz)
            if sy < ch or sy >= dk:
                continue
            hw = hull_chine_hw(sz) if sy == ch else hull_upper_hw(sz)
            for sx in range(-hw, hw):
                if sy >= 12 and 26 <= sz <= 32 and -2 <= sx < 2:
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_edge = (sx == -hw or sx == hw - 1 or sz <= 4 or sz >= 39)
                if sy == 11 and 26 <= sz <= 32 and -2 <= sx < 2:
                    cells[(sx, sz)] = DARK_TAN  # Cockpit wooden floorboard!
                elif is_edge:
                    cells[(sx, sz)] = RED
                else:
                    # Keep hollow weight-saving core bays in mid-hull (sy=10..13, sz=8..16) with bulkheads!
                    if 10 <= sy <= 13 and ((9 <= sz <= 14) or (17 <= sz <= 21)) and -1 <= sx <= 0:
                        continue
                    cells[(sx, sz)] = LBG
        if cells:
            m.fill_layer(cells, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # Tumblehome Red sloped gunwales along the 8-stud boat chine (85984: 1 stud wide x 2 tall)
    for sz in range(13, 25, 2):  # chine=7 -> slope at sy=8..10
        if m.is_free(-4, -3, 8, 10, sz, sz + 2):
            m.place_grid("85984", RED, -4, 8, sz, high_dir="px")
        if m.is_free(3, 4, 8, 10, sz, sz + 2):
            m.place_grid("85984", RED,  3, 8, sz, high_dir="nx")
    for sz in [9, 11, 25, 27]:   # chine=8 -> slope at sy=9..11
        if m.is_free(-4, -3, 9, 11, sz, sz + 2):
            m.place_grid("85984", RED, -4, 9, sz, high_dir="px")
        if m.is_free(3, 4, 9, 11, sz, sz + 2):
            m.place_grid("85984", RED,  3, 9, sz, high_dir="nx")
    for sz in [29, 31, 33]:      # chine=9, hw=3 -> upper_hw=2 -> slope at sy=10..12
        if m.is_free(-3, -2, 10, 12, sz, sz + 2):
            m.place_grid("85984", RED, -3, 10, sz, high_dir="px")
        if m.is_free(2, 3, 10, 12, sz, sz + 2):
            m.place_grid("85984", RED,  2, 10, sz, high_dir="nx")

    # ========================================================================
    # STEP 3: Elevated Wing-Through Technic Main Spars & Upper Hull (sy = 15..17)
    # ========================================================================
    m.next_step("Longheroni alari Technic passanti (sz=19,23) e fiancate superiori", "Wing Box & Upper Hull")

    # Twin full-span Technic Main Spars aligned to shifted wing (sz = 19 & sz = 23, sy = 15..18!)
    for spar_z in (19, 23):
        m.place_grid("3703", DBG,  -8, 15, spar_z, high_dir="pz")  # sx = -8..+8
        m.place_grid("3702", LBG, -16, 15, spar_z, high_dir="pz")  # sx = -16..-8
        m.place_grid("3702", LBG,   8, 15, spar_z, high_dir="pz")  # sx = +8..+16
        m.place_grid("3702", LBG, -24, 16, spar_z, high_dir="pz")  # dihedral +1 plate
        m.place_grid("3702", LBG,  16, 16, spar_z, high_dir="pz")

    # Upper hull walls sy = 15..16
    for sy in (15, 16):
        cells = {}
        for sz in range(0, 47):
            dk = hull_deck_y(sz)
            ch = hull_chine_y(sz)
            if sy < ch or sy >= dk:
                continue
            hw = hull_upper_hw(sz)
            for sx in range(-hw, hw):
                if 26 <= sz <= 32 and -2 <= sx < 2:
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_edge = (sx == -hw or sx == hw - 1 or sz <= 6 or sz >= 39)
                cells[(sx, sz)] = RED if is_edge else LBG
        m.fill_layer(cells, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # ========================================================================
    # STEP 4: Cockpit Interior, Leather Coaming, Windscreen & Arched Red Boat Foredeck
    # ========================================================================
    m.next_step("Abitacolo arretrato, sedile in pelle, parabrezza e coperta alta a prua", "Cockpit & Deck")

    # Cockpit interior (sz = 26..32, floor sy = 11 -> open top at sy = 17!)
    m.fill_layer({(sx, sz): BROWN for sx in (-1, 0) for sz in (29, 30, 31)}, sy0=12, kind="plate", grain="x")
    m.place_grid("3004",  BROWN, -1, 13, 31, high_dir="pz")
    m.place_grid("15068", BROWN, -1, 16, 30, high_dir="pz")  # contoured leather headrest

    m.place_grid("3010",  DBG,   -2, 12, 26, high_dir="pz")  # instrument panel
    m.place_grid("2412b", BLACK, -2, 15, 26, high_dir="pz")
    m.place_grid("2412b", BLACK,  0, 15, 26, high_dir="pz")
    m.place_grid("3062b", BLACK,  0, 12, 28, high_dir="pz")  # control stick
    m.place_grid("6141",  RED,    0, 15, 28, high_dir="pz")

    # Leather Coaming Rim (sy = 17, sz = 26..32)
    for sz in range(26, 32, 2):
        m.place_grid("3069b", BROWN, -3, 17, sz, high_dir="px")
        m.place_grid("3069b", BROWN,  2, 17, sz, high_dir="px")
    m.place_grid("3069b", BROWN, -1, 17, 32, high_dir="pz")

    # Trans-Clear Windscreen (3823: 2x4x2) right ahead of cockpit at sz = 24..26, sy = 18..24
    # Add 1-plate Red collar under windscreen at sy = 17
    m.fill_layer({(sx, sz): RED for sx in range(-3, 3) for sz in range(15, 26) if m.is_free(sx, sx+1, 17, 18, sz, sz+1)}, sy0=17, kind="plate", grain="x")
    m.place_grid("3823", TRANS_CLEAR, -2, 18, 24, high_dir="pz")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in range(15, 24)}, sy0=18, kind="tile", grain="z")

    # Arched Red Boat Foredeck (sz = 0..15, rising smoothly from sy=10 to sy=18!)
    m.place_grid("15068", RED, -1, 10, 0, high_dir="pz")   # prow nose sz=0..2, sy=10..12
    m.place_grid("88930", RED, -2, 12, 2, high_dir="pz")   # sz=2..4, sy=12..14
    m.place_grid("15068", RED, -1, 13, 4, high_dir="pz")   # sz=4..6, sy=13..15
    m.place_grid("11477", RED, -2, 13, 4, high_dir="pz")
    m.place_grid("11477", RED,  1, 13, 4, high_dir="pz")
    if m.is_free(-3, -2, 13, 15, 5, 7):
        m.place_grid("11477", RED, -3, 13, 5, high_dir="pz")
    if m.is_free(2, 3, 13, 15, 5, 7):
        m.place_grid("11477", RED,  2, 13, 5, high_dir="pz")
    m.fill_layer({(sx, 6): RED for sx in (-2, -1, 0, 1)}, sy0=13, kind="plate", grain="x")
    m.place_grid("88930", RED, -2, 15, 7, high_dir="pz")   # sz=7..9, sy=15..17
    m.place_grid("88930", RED, -2, 15, 9, high_dir="pz")   # sz=9..11, sy=15..17
    for sz in (7, 9):
        if m.is_free(-3, -2, 15, 17, sz, sz + 2):
            m.place_grid("85984", RED, -3, 15, sz, high_dir="px")
        if m.is_free(2, 3, 15, 17, sz, sz + 2):
            m.place_grid("85984", RED,  2, 15, sz, high_dir="nx")
    for sz in (11, 13):
        m.place_grid("88930", RED, -2, 16, sz, high_dir="pz")  # sz=11..15, sy=16..18
        m.place_grid("85984", RED, -3, 16, sz, high_dir="px")
        m.place_grid("85984", RED,  2, 16, sz, high_dir="nx")

    # Rear Aerodynamic Dorsal Fairing behind cockpit (sz = 33..42)
    for sz in (33, 35):
        if m.is_free(-2, -1, 16, 18, sz, sz + 2):
            m.place_grid("85984", RED, -2, 16, sz, high_dir="px")
        if m.is_free(1, 2, 16, 18, sz, sz + 2):
            m.place_grid("85984", RED,  1, 16, sz, high_dir="nx")
        m.fill_layer({(sx, z): RED for sx in (-1, 0) for z in (sz, sz + 1) if m.is_free(sx, sx+1, 16, 17, z, z+1)}, sy0=16, kind="plate", grain="z")
    for sz in (36, 38, 40):
        if m.is_free(-2, 0, 15, 17, sz, sz + 2):
            m.place_grid("15068", RED, -2, 15, sz, high_dir="px")
        if m.is_free(0, 2, 15, 17, sz, sz + 2):
            m.place_grid("15068", RED,  0, 15, sz, high_dir="nx")

    # ========================================================================
    # STEP 5: Tall Cruciform Tricolor Tail (Raised to match Side & Front Views!)
    # ========================================================================
    m.next_step("Impennaggio a croce rialzato: deriva tricolore (sy=42) e piano ellittico", "Empennage")

    def fin_z_bounds(sy: int) -> Tuple[int, int]:
        if sy < 11:
            return (0, 0)
        if sy <= 15:
            return (42, 51)
        if sy <= 19:
            return (43, 52)
        if sy <= 23:
            return (44, 53)
        if sy <= 28:
            return (45, 54)
        if sy <= 33:
            return (46, 54)
        if sy <= 37:
            return (47, 53)
        if sy <= 39:
            return (48, 52)
        return (0, 0)

    def fin_color(sz: int, sy: int) -> int:
        if sy < 15 or sz <= 44:
            return RED
        if sz <= 47:
            return GREEN
        if sz <= 50:
            return WHITE
        return RED

    # Horizontal stabilizer at sy = 25..27 (cleanly midway up tall vertical fin!)
    for sy in range(11, 40):
        if sy in (25, 26):
            continue
        z0, z1 = fin_z_bounds(sy)
        if z0 >= z1:
            continue
        cells = {}
        for sz in range(z0, z1):
            for sx in (-1, 0):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    cells[(sx, sz)] = fin_color(sz, sy)
        m.fill_layer(cells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    for sy, sz, col in [(16, 41, RED), (20, 42, RED), (24, 43, RED), (29, 44, GREEN), (34, 45, GREEN)]:
        if m.is_free(-1, 1, sy, sy + 3, sz, sz + 2):
            m.place_grid("3039", col, -1, sy, sz, high_dir="pz")
    if m.is_free(-1, 1, 38, 40, 46, 48):
        m.place_grid("15068", GREEN, -1, 38, 46, high_dir="pz")
    if m.is_free(-1, 1, 40, 42, 48, 50):
        m.place_grid("15068", WHITE, -1, 40, 48, high_dir="pz")
    if m.is_free(-1, 1, 40, 42, 50, 52):
        m.place_grid("15068", RED,   -1, 40, 50, high_dir="nz")
    if m.is_free(-1, 1, 38, 40, 52, 54):
        m.place_grid("15068", RED,   -1, 38, 52, high_dir="nz")
    if m.is_free(-1, 1, 9, 11, 47, 49):
        m.place_grid("32803", RED, -1, 9, 47, high_dir="nz")

    # Elliptical Horizontal Stabilizer (span 22 studs at sy = 25..27)
    def tailplane_z_bounds(ax: int) -> Tuple[int, int]:
        if ax > 10:
            return (0, 0)
        if ax <= 3:
            return (44, 53)
        if ax <= 5:
            return (44, 52)
        if ax <= 7:
            return (45, 51)
        if ax <= 9:
            return (46, 50)
        return (47, 49)

    tp_bot = {}
    for sx in range(-11, 11):
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = tailplane_z_bounds(ax)
        for sz in range(z0, z1):
            tp_bot[(sx, sz)] = fin_color(sz, 25) if (-1 <= sx <= 0) else RED
    m.fill_layer(tp_bot, sy0=25, kind="plate", grain="x", stagger=0)

    tp_top_center, tp_top_tiles = {}, {}
    for sx in range(-11, 11):
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = tailplane_z_bounds(ax)
        for sz in range(z0, z1):
            if -1 <= sx <= 0:
                tp_top_center[(sx, sz)] = fin_color(sz, 26)
            else:
                tp_top_tiles[(sx, sz)] = RED
    m.fill_layer(tp_top_center, sy0=26, kind="plate", grain="z")
    m.fill_layer(tp_top_tiles,  sy0=26, kind="tile",  grain="x")

    # ========================================================================
    # STEP 6: Cantilever 60-Stud Wing (Shifted +3 studs aft, elevated sy=15..20!)
    # ========================================================================
    m.next_step("Ali da 60 stud (48 cm) arretrate e rialzate secondo disegno 3-view", "Wings")

    def wing_color(ax: int, is_surface: bool = True) -> int:
        if not is_surface:
            return RED
        if ax in (23, 24):
            return GREEN
        if ax in (25, 26):
            return WHITE
        return RED

    wing_cols = list(range(-30, -3)) + list(range(3, 30))

    for base_y in (15, 16, 17):
        bot_cells = {}
        for sx in wing_cols:
            ax = -1 - sx if sx < 0 else sx
            if wing_base_y(ax) != base_y:
                continue
            z0, z1 = wing_chord_bounds(ax)
            for sz in range(z0, z1):
                if m.is_free(sx, sx + 1, base_y, base_y + 1, sz, sz + 1):
                    bot_cells[(sx, sz)] = wing_color(ax, is_surface=True)
        if base_y == 16:
            for sx in (-16, -15, 14, 15):
                ax = -1 - sx if sx < 0 else sx
                z0, z1 = wing_chord_bounds(ax)
                for sz in range(z0, z1):
                    if m.is_free(sx, sx + 1, 16, 17, sz, sz + 1):
                        bot_cells[(sx, sz)] = wing_color(ax, is_surface=False)
        elif base_y == 17:
            for sx in (-24, -23, 22, 23):
                ax = -1 - sx if sx < 0 else sx
                z0, z1 = wing_chord_bounds(ax)
                for sz in range(z0, z1):
                    if m.is_free(sx, sx + 1, 17, 18, sz, sz + 1):
                        bot_cells[(sx, sz)] = wing_color(ax, is_surface=False)
        m.fill_layer(bot_cells, sy0=base_y, kind="plate", grain="x", stagger=base_y % 2)

    for sy in (16, 17, 18):
        mid_cells = {}
        for sx in wing_cols:
            ax = -1 - sx if sx < 0 else sx
            by = wing_base_y(ax)
            if sy <= by or sy > 18:
                continue
            z0, z1 = wing_chord_bounds(ax)
            for sz in range(z0, z1):
                if sy == 18 and sz < z0 + 2:
                    continue
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    mid_cells[(sx, sz)] = wing_color(ax, is_surface=(sz == z0 or sz == z1 - 1 or sy == 18))
        m.fill_layer(mid_cells, sy0=sy, kind="plate", grain=("z" if sy % 2 else "x"), stagger=sy % 2)

    for side in (-1, 1):
        for ax in range(3, 29):
            sx = (-1 - ax) if side == -1 else ax
            z0, z1 = wing_chord_bounds(ax)
            col = wing_color(ax, is_surface=True)
            if m.is_free(sx, sx + 1, 18, 20, z0, z0 + 2):
                m.place_grid("11477", col, sx, 18, z0, high_dir="pz")

    top_crown_tiles = {}
    top_te_slopes = []
    for sx in wing_cols:
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = wing_chord_bounds(ax)
        col = wing_color(ax, is_surface=True)
        for sz in range(z0 + 2, z1 - 2):
            if m.is_free(sx, sx + 1, 19, 20, sz, sz + 1):
                top_crown_tiles[(sx, sz)] = col
        if m.is_free(sx, sx + 1, 18, 20, z1 - 2, z1):
            top_te_slopes.append((sx, 18, z1 - 2, col))
        else:
            for sz in range(z1 - 2, z1):
                if m.is_free(sx, sx + 1, 19, 20, sz, sz + 1):
                    top_crown_tiles[(sx, sz)] = col

    sub_cap = {(sx, sz): col for (sx, sz), col in top_crown_tiles.items() if m.is_free(sx, sx + 1, 18, 19, sz, sz + 1)}
    m.fill_layer(sub_cap, sy0=18, kind="plate", grain="x")
    m.fill_layer(top_crown_tiles, sy0=19, kind="tile", grain="x")
    for sx, sy, sz, col in top_te_slopes:
        if m.is_free(sx, sx + 1, sy, sy + 2, sz, sz + 2):
            m.place_grid("11477", col, sx, sy, sz, high_dir="nz")

    # ========================================================================
    # STEP 7: Under-Wing Floats Shifted Outboard to |sx| = 22..24 (75% Span!)
    # ========================================================================
    m.next_step("Galleggianti sub-alari spostati verso l'esterno (|sx|=22..24) come da vista frontale", "Wing Floats")

    for side in (-1, 1):
        fx0 = -24 if side == -1 else 22  # 75% half-span matching Front View!
        # Float bottom at sy = 8..12, struts climbing to wing underside at sy = 16!
        m.fill_layer({(sx, sz): TAN for sx in (fx0, fx0 + 1) for sz in range(19, 25)}, sy0=8, kind="plate", grain="z")
        m.fill_layer({(sx, sz): TAN for sx in (fx0, fx0 + 1) for sz in range(18, 26)}, sy0=9, kind="plate", grain="x")
        if m.is_free(fx0, fx0 + 2, 8, 10, 17, 19):
            m.place_grid("32803", TAN, fx0, 8, 17, high_dir="pz")
        if m.is_free(fx0, fx0 + 2, 8, 10, 25, 27):
            m.place_grid("32803", TAN, fx0, 8, 25, high_dir="nz")
        m.fill_layer({(sx, sz): RED for sx in (fx0, fx0 + 1) for sz in range(19, 25)}, sy0=10, kind="plate", grain="z")
        m.place_grid("15068", RED, fx0, 10, 17, high_dir="pz")
        m.place_grid("15068", RED, fx0, 10, 25, high_dir="nz")
        m.fill_layer({(sx, sz): RED for sx in (fx0, fx0 + 1) for sz in (20, 21, 22, 23)}, sy0=11, kind="tile", grain="z")
        for strut_z in (19, 24):
            m.place_grid("3023", LBG, fx0, 11, strut_z, high_dir="pz")
            m.place_grid("3004", LBG, fx0, 12, strut_z, high_dir="pz")
            m.place_grid("3023", DBG, fx0, 15, strut_z, high_dir="pz")

    # ========================================================================
    # STEP 8: Taller Forward-Slanted Open-Truss Engine Pylon (sy = 18..32, shifted +3 studs aft)
    # ========================================================================
    m.next_step("Castello motore rialzato (+6 plate) e arretrato (+3 stud) come da profilo originale", "Engine Pylon")

    # Rises from sy=18 (bridge deck) up to sy=32 (14 plates tall!), slanted cleanly forward
    for leg_x in (-2, 1):
        # Tier 1 (sy = 18..21): front sz=16..18, rear sz=21..23
        m.place_grid("3004",  LBG, leg_x, 18, 16, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 18, 21, high_dir="px")
        m.place_grid("3040b", LBG, leg_x, 18, 14, high_dir="pz")
        # Collar 1 (sy = 21)
        m.place_grid("3623",  DBG, leg_x, 21, 15, high_dir="px")
        m.place_grid("3623",  DBG, leg_x, 21, 20, high_dir="px")
        # Tier 2 (sy = 22..25): front sz=15..17, rear sz=20..22
        m.place_grid("3004",  LBG, leg_x, 22, 15, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 22, 20, high_dir="px")
        # Collar 2 (sy = 25)
        m.place_grid("3623",  DBG, leg_x, 25, 14, high_dir="px")
        m.place_grid("3623",  DBG, leg_x, 25, 19, high_dir="px")
        # Tier 3 (sy = 26..29): front sz=14..16, rear sz=19..21
        m.place_grid("3004",  LBG, leg_x, 26, 14, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 26, 19, high_dir="px")
        # Top mount (sy = 29..32): front sz=14..16, rear sz=19..21
        m.place_grid("3004",  LBG, leg_x, 29, 14, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 29, 19, high_dir="px")

    # Engine Cradle Bridge at sy = 32 (sz = 14..22)
    m.fill_layer({(sx, sz): DBG for sx in range(-2, 2) for sz in range(14, 22)}, sy0=32, kind="plate", grain="x")

    # ========================================================================
    # STEP 9: Raised & Aligned Engine Nacelle (sy = 33..40, sz = 13..28), Brass Radiators & Propeller
    # ========================================================================
    m.next_step("Gondola motore rialzata (sy=37), radiatori in ottone, ogiva ed elica allineata", "Engine Nacelle")

    m.fill_layer({(sx, sz): RED for sx in range(-2, 2) for sz in range(14, 25)}, sy0=33, kind="plate", grain="z")
    for sx in (-2, 0):
        if m.is_free(sx, sx + 2, 32, 34, 13, 15):
            m.place_grid("32803", RED, sx, 32, 13, high_dir="pz")
    if m.is_free(-1, 1, 33, 35, 25, 27):
        m.place_grid("32803", RED, -1, 33, 25, high_dir="nz")

    m.fill_layer({(sx, sz): RED for sx in range(-2, 2) for sz in range(14, 25)}, sy0=34, kind="plate", grain="x")
    for sx in (-1, 0):
        m.place_grid("3702", LBG, sx, 35, 14, high_dir="px")
        m.place_grid("3004", RED, sx, 35, 22, high_dir="px")
    for sx in (-2, 1):
        m.place_grid("3008", RED, sx, 35, 14, high_dir="px")
        m.place_grid("3004", RED, sx, 35, 22, high_dir="px")
    m.fill_layer({(sx, 13): DBG for sx in (-1, 0)}, sy0=34, kind="plate", grain="x")
    m.place_grid("3010", RED, -2, 35, 13, high_dir="pz")

    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (24, 25, 26)}, sy0=35, kind="plate", grain="z")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (24, 25)},     sy0=36, kind="plate", grain="x")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (24, 25)},     sy0=37, kind="plate", grain="z")
    m.place_grid("15068", RED, -1, 36, 26, high_dir="nz")
    m.place_grid("15068", RED, -1, 38, 23, high_dir="nz")

    for sz in range(13, 23, 2):
        m.place_grid("15068", RED, -2, 38, sz, high_dir="px")
        m.place_grid("15068", RED,  0, 38, sz, high_dir="nx")

    # Twin Brass Side Radiators (Pearl Gold 297, sz = 17..21)
    for side in (-1, 1):
        rx0 = -4 if side == -1 else 2
        m.fill_layer({(sx, sz): DBG for sx in (rx0, rx0 + 1) for sz in range(17, 21)}, sy0=34, kind="plate", grain="x")
        m.fill_layer({(sx, sz): GOLD for sx in (rx0, rx0 + 1) for sz in range(17, 21)}, sy0=35, kind="brick", grain="z")
        for sz in range(17, 21):
            m.place_grid("2412b", GOLD, rx0, 38, sz, high_dir="pz")
        ex_x = -3 if side == -1 else 2
        for sz in (15, 16, 21, 22):
            m.place_grid("3062b", DBG, ex_x, 35, sz, high_dir="pz")

    # Propeller Shaft, Metallic Cone Spinner & Wooden 2-Blade Propeller aligned at sz = 12.5!
    m.place_free("3706",  BLACK, cx_stud=0.0, cy_plate=36.5, cz_stud=14.5, rot=rot_y_mat(90), custom_shape="axle")
    m.place_free("3943b", LBG,   cx_stud=0.0, cy_plate=36.5, cz_stud=10.8, rot=rot_x_mat(90), custom_shape="cone_fwd")

    prop_angle = 28.0
    R_prop = mat_mul3(rot_z_mat(prop_angle), rot_x_mat(90))
    m.place_free("3460", BROWN, cx_stud=0.0, cy_plate=36.5, cz_stud=12.5, rot=R_prop, custom_shape="prop_blade")
    rad = math.radians(prop_angle)
    for sign in (-1, 1):
        r_mid = sign * 5.0
        bx = r_mid * math.cos(rad)
        by_plate = 36.5 - (r_mid * 20.0 * math.sin(rad)) / 8.0
        m.place_free("3023", GOLD, cx_stud=bx, cy_plate=by_plate, cz_stud=12.5, rot=R_prop, custom_shape="prop_tip")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description="Build Macchi M.33 Porco Rosso v3 (Blueprint-Exact 1:20).")
    parser.add_argument("--out-dir", default=os.path.join(root, "versions", "v3"))
    args = parser.parse_args()
    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)

    model = build_macchi_m33_v3()

    print(f"=== {model.title} ===")
    print(f"Total parts placed : {len(model.parts)}")
    print(f"Voxel collisions   : {len(model.collisions)}")
    if model.collisions:
        for c in model.collisions[:20]:
            print("  COLLISION:", c)

    n_comp, comp_sizes = model.check_connectivity()
    print(f"Connected components: {n_comp} (sizes: {comp_sizes})")

    rb_gz = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch/catalog/elements.csv.gz"
    missing = model.verify_catalog(rb_gz)
    print(f"Catalog mismatches : {len(missing)}")
    for msg in missing:
        print("  CATALOG:", msg)

    xs = [v for p in model.parts for v in (p.wbbox[0], p.wbbox[1])]
    ys = [v for p in model.parts for v in (p.wbbox[2], p.wbbox[3])]
    zs = [v for p in model.parts for v in (p.wbbox[4], p.wbbox[5])]
    print(f"Physical dimensions: {(max(xs)-min(xs))*0.04:.1f} cm span x {(max(zs)-min(zs))*0.04:.1f} cm len x {(max(ys)-min(ys))*0.04:.1f} cm H")

    ldr_path = os.path.join(out_dir, "macchi_m33_porco_rosso.ldr")
    xml_path = os.path.join(out_dir, "macchi_m33_porco_rosso_bricklink.xml")
    csv_path = os.path.join(out_dir, "macchi_m33_porco_rosso_bom.csv")
    json_path = os.path.join(out_dir, "macchi_m33_viewer_data.json")
    png_path = os.path.join(out_dir, "macchi_m33_4view_render.png")
    ov_path = os.path.join(out_dir, "macchi_m33_overlay_4view.png")

    model.export_ldraw(ldr_path)
    model.export_bricklink_xml(xml_path)
    model.export_bom_csv(csv_path)
    vdata = model.export_viewer_data()
    with open(json_path, "w") as f:
        json.dump(vdata, f)
    render_4view(json_path, png_path)
    render_overlay_sheet(json_path, os.path.join(root, "reference", "Macchi_M.33_3-view.jpg"), ov_path, version_label="LEGO v3 (1:20)")
    print(f"Exported v3 ({len(vdata['bom'])} unique lots): {out_dir}")


if __name__ == "__main__":
    main()
