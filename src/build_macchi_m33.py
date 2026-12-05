"""
Parametric Generator for the Macchi M.33 (1925) — Porco Rosso Edition
Large Collector Scale (~1:20):
  - Wingspan : 60 studs (~48.0 cm)
  - Length   : 54 studs (~43.2 cm)
  - Height   : ~14.5 cm (34 plates cowling / 33 plates tail fin)
  - Livery   : Porco Rosso Crimson Red + Varnished Wood (Tan) Hull Bottom
               + Italian Tricolor (Green / White / Red) Rudder & Wingtips
               + Metallic Gray Pylon + Brass (Pearl Gold) Side Radiators
               + Wooden Propeller + Brown Leather Cockpit
  - Stand    : None (per user request)

Generates:
  - output/macchi_m33_porco_rosso.ldr           (LDraw / BrickLink Studio)
  - output/macchi_m33_porco_rosso_bricklink.xml (BrickLink Wanted List)
  - output/macchi_m33_porco_rosso_bom.csv       (Bill of Materials)
  - output/macchi_m33_viewer_data.json          (3D Interactive Viewer Data)
"""

from __future__ import annotations

import json
import math
import os
import sys
from typing import Dict, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ldraw_engine import (
    BLACK,
    BROWN,
    COLORS,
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

# ============================================================================
# Exact Geometric Profiles Measured from Macchi M.33 3-View & Aeromodelling Plans
# ============================================================================


def hull_half_width(sz: int) -> int:
    """Half-width of fuselage hull in studs (even symmetry: width = 2 * hw)."""
    if sz < 0 or sz > 46:
        return 0
    if sz <= 1:
        return 1
    if sz <= 3:
        return 2
    if sz <= 7:
        return 3
    if sz <= 28:
        return 4  # Full 8-stud beam across planing hull, wing root & cockpit
    if sz <= 33:
        return 3
    if sz <= 39:
        return 2
    return 1      # Slender 2-stud tail cone merging into vertical fin


def hull_keel_y(sz: int) -> int:
    """Bottom keel elevation in plates (0 = lowest keel point ahead of step)."""
    if sz <= 0:
        return 5
    if sz == 1:
        return 4
    if sz <= 3:
        return 3
    if sz <= 5:
        return 2
    if sz <= 8:
        return 1
    if sz <= 22:
        return 0  # Main forward planing bottom down to hydrodynamic step (redan)
    # Sharp hydrodynamic step (redan) at sz = 23: steps UP by 3 plates!
    if sz <= 27:
        return 3
    if sz <= 32:
        return 4
    if sz <= 36:
        return 5
    if sz <= 40:
        return 6
    if sz <= 43:
        return 7
    return 8


def hull_deck_y(sz: int) -> int:
    """Upper deck structural height in plates (curved slopes sit cleanly on top)."""
    if sz <= 1:
        return 8
    if sz <= 3:
        return 10
    if sz <= 6:
        return 11
    if sz <= 10:
        return 12
    if sz <= 12:
        return 13
    if sz <= 29:
        return 14  # Wing shoulder & cockpit deck
    if sz <= 33:
        return 13
    if sz <= 40:
        return 12
    if sz <= 44:
        return 13
    return 14


def hull_wood_top_y(sz: int) -> int:
    """Chine line separating varnished wooden bottom (Tan) from Red upper hull."""
    keel = hull_keel_y(sz)
    if sz <= 3:
        return keel + 2
    if sz <= 22:
        return 5  # Crisp waterline/chine along forward hull
    return min(keel + 2, 10)


def wing_chord_bounds(ax: int) -> Tuple[int, int]:
    """
    Return (z_le, z_te_excl) for wing column at lateral distance ax = 4..29 studs from centerline.
    Matches the slight forward-swept trailing edge & subtle leading-edge taper in Macchi M.33 plans.
    """
    if ax < 4 or ax > 29:
        return (0, 0)
    if ax <= 10:
        return (13, 24)  # 11-stud root chord
    if ax <= 17:
        return (14, 24)  # 10-stud mid-inner chord
    if ax <= 24:
        return (14, 23)  # 9-stud mid-outer chord
    if ax <= 27:
        return (15, 23)  # 8-stud outer chord
    if ax == 28:
        return (15, 22)  # Rounded wingtip start
    return (16, 21)      # Rounded wingtip cap


def wing_base_y(ax: int) -> int:
    """Subtle Macchi M.33 upward dihedral (+2 plates from root to wingtip)."""
    if ax <= 15:
        return 11
    if ax <= 23:
        return 12
    return 13


def build_macchi_m33() -> LDrawModel:
    m = LDrawModel(
        title="Macchi M.33 (1925) - Porco Rosso Edition (1:20 Collector Scale)",
        author="Antigravity LEGO CAD",
    )

    # ========================================================================
    # STEP 1: Lower Hull Keel, V-Chine Bottom & Hydrodynamic Step (Redan)
    # ========================================================================
    m.next_step("Chiglia inferiore, carena a V in legno (Tan) e gradino idrodinamico (Redan)", "Hull Bottom")

    for sy in range(0, 5):
        cells: Dict[Tuple[int, int], int] = {}
        for sz in range(0, 47):
            hw = hull_half_width(sz)
            keel = hull_keel_y(sz)
            wood_top = hull_wood_top_y(sz)
            if sy < keel or sy >= wood_top:
                continue
            rel_y = sy - keel
            if rel_y == 0:
                eff_hw = min(hw, 2)
            elif rel_y == 1:
                eff_hw = min(hw, 3)
            else:
                eff_hw = hw
            for sx in range(-eff_hw, eff_hw):
                cells[(sx, sz)] = DARK_TAN if (rel_y == 0 and -1 <= sx < 1) else TAN
        m.fill_layer(cells, sy0=sy, kind="plate", grain=("z" if sy % 2 == 0 else "x"), stagger=sy % 2)

    # Sculpted inverted slopes along bow prow & aft hull underside (Tan)
    if m.is_free(-2, 2, 1, 4, 5, 8):
        m.place_grid("3747b", TAN, -2, 1, 5, high_dir="pz")
        m.place_grid("3747b", TAN,  0, 1, 5, high_dir="pz")
    if m.is_free(-1, 1, 3, 6, 1, 4):
        m.place_grid("3747b", TAN, -1, 3, 1, high_dir="pz")

    # Aft hull underside step-up transitions using inverted curved slopes (24201)
    for sz, sy in [(28, 3), (33, 4), (37, 5), (41, 6)]:
        hw = min(hull_half_width(sz), 2)
        for sx in range(-hw, hw):
            if m.is_free(sx, sx + 1, sy, sy + 2, sz, sz + 2):
                m.place_grid("24201", TAN, sx, sy, sz, high_dir="nz")

    # ========================================================================
    # STEP 2: Mid-Hull Floor, Longitudinal Technic Spine & Red Hull Sides
    # ========================================================================
    m.next_step("Ponte inferiore, spina dorsale Technic e fiancate Rosso Corsa", "Hull Core")

    # Solid interlocking hull floor plates sy = 5..7
    for sy in range(5, 8):
        cells = {}
        for sz in range(0, 47):
            hw = hull_half_width(sz)
            keel = hull_keel_y(sz)
            wood_top = hull_wood_top_y(sz)
            deck = hull_deck_y(sz)
            if sy < keel or sy >= deck:
                continue
            for sx in range(-hw, hw):
                is_edge = (sx == -hw or sx == hw - 1 or sz <= 3 or sz >= 40)
                if sy < wood_top:
                    cells[(sx, sz)] = TAN
                elif is_edge:
                    cells[(sx, sz)] = RED
                else:
                    cells[(sx, sz)] = LBG if (8 <= sz <= 35) else RED
        m.fill_layer(cells, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # Twin Longitudinal Technic Spine Beams (sy = 8..11, brick height)
    # Placed at sx = -3 and sx = +2 so the 4-stud-wide cockpit (sx=-2..2) stays completely clear!
    # Forward 3703 (sz=8..24) is hidden inside 8-stud beam (LBG); aft 2730 & 3894 reach the tapered skin -> RED!
    for sx in (-3, 2):
        m.place_grid("3703", LBG, sx, 8, 8, high_dir="px")   # sz = 8..24 (16 studs, hidden inside)
        m.place_grid("2730", RED, sx, 8, 24, high_dir="px")  # sz = 24..34 (10 studs, tapers to skin -> RED)
    for sx in (-2, 1):
        m.place_grid("3894", RED, sx, 8, 34, high_dir="px")  # sz = 34..40 (6 studs, exterior skin -> RED)

    # Cockpit wooden floorboards (Dark Tan at sy = 8, sz = 22..29, sx = -2..2)
    m.fill_layer({(sx, sz): DARK_TAN for sx in range(-2, 2) for sz in range(22, 30)}, sy0=8, kind="plate", grain="x")

    # Fill Red outer hull walls & internal core around spine (sy = 8..10)
    for sy in range(8, 11):
        cells = {}
        for sz in range(0, 47):
            hw = hull_half_width(sz)
            keel = hull_keel_y(sz)
            wood_top = hull_wood_top_y(sz)
            deck = hull_deck_y(sz)
            if sy < keel or sy >= deck:
                continue
            for sx in range(-hw, hw):
                if 22 <= sz <= 29 and -2 <= sx < 2:
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_edge = (sx == -hw or sx == hw - 1 or sz <= 3 or sz >= 40)
                if sy < wood_top:
                    cells[(sx, sz)] = TAN
                elif is_edge:
                    cells[(sx, sz)] = RED
                else:
                    cells[(sx, sz)] = DBG if (11 <= sz <= 21) else RED
        m.fill_layer(cells, sy0=sy, kind="plate", grain=("z" if sy % 2 == 0 else "x"), stagger=sy % 2)

    # ========================================================================
    # STEP 3: Transverse Technic Wing Spar & Upper Hull Sides (sy = 11..13)
    # ========================================================================
    m.next_step("Longherone alare Technic passante e fiancate superiori", "Wing Box & Upper Hull")

    # Continuous full-width Twin Technic Main Spars through fuselage & inner/mid wing!
    # Front Spar at sz = 16, Rear Spar at sz = 20, elevation sy = 11..14 (center/inner)
    for spar_z in (16, 20):
        m.place_grid("3703", DBG,  -8, 11, spar_z, high_dir="pz")  # sx = -8..+8
        m.place_grid("3702", LBG, -16, 11, spar_z, high_dir="pz")  # sx = -16..-8
        m.place_grid("3702", LBG,   8, 11, spar_z, high_dir="pz")  # sx = +8..+16
        # Stepped-up mid-wing spar (+1 plate dihedral at sy = 12..15, sx = -24..-16 & +16..+24)
        m.place_grid("3702", LBG, -24, 12, spar_z, high_dir="pz")  # sx = -24..-16
        m.place_grid("3702", LBG,  16, 12, spar_z, high_dir="pz")  # sx = +16..+24

    # Upper hull walls & internal bulkheads sy = 11..13
    for sy in range(11, 14):
        cells = {}
        for sz in range(0, 47):
            hw = hull_half_width(sz)
            deck = hull_deck_y(sz)
            if sy >= deck:
                continue
            for sx in range(-hw, hw):
                if 22 <= sz <= 29 and -2 <= sx < 2:
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_edge = (sx == -hw or sx == hw - 1 or sz <= 5 or sz >= 39)
                cells[(sx, sz)] = RED if is_edge else LBG
        m.fill_layer(cells, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # ========================================================================
    # STEP 4: Cockpit Details, Leather Coaming, Windscreen & Sculpted Red Deck
    # ========================================================================
    m.next_step("Abitacolo con sedile in pelle, cruscotto, parabrezza e coperta curva", "Cockpit & Deck")

    # Pilot Leather Seat (Reddish Brown)
    m.fill_layer({(sx, sz): BROWN for sx in (-1, 0) for sz in (26, 27, 28)}, sy0=9, kind="plate", grain="x")
    m.place_grid("3004",  BROWN, -1, 10, 28, high_dir="pz")
    m.place_grid("15068", BROWN, -1, 13, 27, high_dir="pz")  # contoured leather headrest

    # Instrument Panel & Control Stick
    m.place_grid("3010",  DBG,   -2, 9,  22, high_dir="pz")
    m.place_grid("2412b", BLACK, -2, 12, 22, high_dir="pz")
    m.place_grid("2412b", BLACK,  0, 12, 22, high_dir="pz")
    m.place_grid("3062b", BLACK,  0, 9,  24, high_dir="pz")
    m.place_grid("6141",  RED,    0, 12, 24, high_dir="pz")

    # Cockpit Leather Coaming Rim (sy = 14)
    for sz in range(22, 30, 2):
        m.place_grid("3069b", BROWN, -3, 14, sz, high_dir="px")
        m.place_grid("3069b", BROWN,  2, 14, sz, high_dir="px")
    m.place_grid("3069b", BROWN, -1, 14, 30, high_dir="pz")  # rear leather coaming center

    # Trans-Clear Windscreen (3823: 2x4x2) right ahead of cockpit at sz = 20..22, sy = 14..20
    m.place_grid("3823", TRANS_CLEAR, -2, 14, 20, high_dir="pz")

    # Sculpted Bow Foredeck (sleek & low so propeller clears cleanly!)
    m.place_grid("15068", RED, -1, 8,  0, high_dir="pz")   # Nose tip sz=0..2, sy=8..10
    m.place_grid("88930", RED, -2, 10, 2, high_dir="pz")   # Bow crown sz=2..4, sy=10..12
    # sz = 4..7 (hw=3): smooth rounded crown at sy=11..13
    m.place_grid("15068", RED, -1, 11, 4, high_dir="pz")   # sz=4..6, sx=-1..1
    m.place_grid("11477", RED, -3, 11, 4, high_dir="pz")   # sz=4..6, sx=-3..-2
    m.place_grid("11477", RED, -2, 11, 4, high_dir="pz")   # sz=4..6, sx=-2..-1
    m.place_grid("11477", RED,  1, 11, 4, high_dir="pz")   # sz=4..6, sx=1..2
    m.place_grid("11477", RED,  2, 11, 4, high_dir="pz")   # sz=4..6, sx=2..3
    m.fill_layer({(sx, 6): RED for sx in (-1, 0)}, sy0=11, kind="plate", grain="x")
    m.place_grid("11477", RED, -3, 11, 6, high_dir="px")   # sz=6, sx=-3..-1
    m.place_grid("11477", RED,  1, 11, 6, high_dir="nx")   # sz=6, sx=1..3
    # sz = 7..11 (under propeller sweep! Keep top at sy = 13..14 for crisp clearance)
    m.place_grid("88930", RED, -2, 12, 7, high_dir="pz")   # sz=7..9, sy=12..14
    m.place_grid("88930", RED, -2, 12, 9, high_dir="pz")   # sz=9..11, sy=12..14
    for sz in (8, 10):
        if m.is_free(-4, -2, 12, 14, sz, sz + 2):
            m.place_grid("15068", RED, -4, 12, sz, high_dir="px")
        if m.is_free(2, 4, 12, 14, sz, sz + 2):
            m.place_grid("15068", RED,  2, 12, sz, high_dir="nx")
    # Smooth transition up to pylon base (sz = 11..13, sy = 13..15)
    m.place_grid("88930", RED, -2, 13, 11, high_dir="pz")
    m.place_grid("15068", RED, -4, 13, 11, high_dir="px")
    m.place_grid("15068", RED,  2, 13, 11, high_dir="nx")

    # Center wing-root bridge deck (sz = 13..20, sx = -4..4, sy = 14)
    wing_bridge = {}
    for sz in range(13, 20):
        for sx in range(-4, 4):
            if m.is_free(sx, sx + 1, 14, 15, sz, sz + 1):
                wing_bridge[(sx, sz)] = RED
    m.fill_layer(wing_bridge, sy0=14, kind="plate", grain="x")
    # Smooth Red tiles along center tunnel between pylon legs (sx = -1..1, sz = 13..20, sy = 15)
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in range(13, 20)}, sy0=15, kind="tile", grain="z")
    # Outer fuselage shoulders alongside cockpit & wing root (sx = -4 and +3, sz = 22..29, sy = 14)
    m.fill_layer({(sx, sz): RED for sx in (-4, 3) for sz in range(22, 29)}, sy0=14, kind="tile", grain="z")

    # Rear Fuselage Aerodynamic Dorsal Fairing behind cockpit (sz = 30..42)
    for sz in range(30, 34, 2):
        # hw = 3 (sx = -3..3), deck = 13 -> curved slopes sy = 13..15
        m.place_grid("15068", RED, -3, 13, sz, high_dir="px")
        m.place_grid("15068", RED,  1, 13, sz, high_dir="nx")
        m.fill_layer({(sx, z): RED for sx in (-1, 0) for z in (sz, sz + 1)}, sy0=13, kind="plate", grain="z")
        for z in (sz, sz + 1):
            for sx in (-1, 0):
                if m.is_free(sx, sx + 1, 14, 15, z, z + 1):
                    m.place_grid("3070b", RED, sx, 14, z, high_dir="pz")
    # sz = 34..40 (hw = 2, sx = -2..2), deck = 12 -> sleek 2-wide rounded spine sy = 12..14
    for sz in range(34, 40, 2):
        m.place_grid("15068", RED, -2, 12, sz, high_dir="px")
        m.place_grid("15068", RED,  0, 12, sz, high_dir="nx")
    # Tail fillet transition sz = 40..42 (hw = 1, sx = -1..1)
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (40, 41)}, sy0=12, kind="plate", grain="x")

    # ========================================================================
    # STEP 5: Cruciform Tail — Vertical Fin, Italian Tricolor Rudder & Elliptical Tailplane
    # ========================================================================
    m.next_step("Impennaggio a croce: deriva tricolore (Verde-Bianco-Rosso) e piano ellittico", "Empennage")

    # Vertical Fin & Rudder: sx = -1..1 (2 studs thick), sz = 41..53, rising up to sy = 33!
    # Leading edge sweeps gracefully back from sz = 41 (sy=13) to sz = 47 (sy=31).
    # Porco Rosso Italian Tricolor vertical bands:
    #   sz <= 44: Red (fin root fillet)
    #   sz = 45..47: Green (2)
    #   sz = 48..50: White (15)
    #   sz = 51..53: Red (4)
    def fin_z_bounds(sy: int) -> Tuple[int, int]:
        """Return (z_start, z_end_excl) of the vertical fin at plate level sy."""
        if sy < 10:
            return (0, 0)
        if sy <= 13:
            return (42, 51)
        if sy <= 16:
            return (43, 52)
        if sy <= 19:
            return (44, 53)
        if sy <= 23:
            return (45, 54)
        if sy <= 27:
            return (46, 54)
        if sy <= 30:
            return (47, 53)
        if sy <= 32:
            return (48, 52)
        return (0, 0)

    def fin_color(sz: int, sy: int) -> int:
        if sy < 13:
            return RED
        if sz <= 44:
            return RED
        if sz <= 47:
            return GREEN
        if sz <= 50:
            return WHITE
        return RED

    # Build vertical fin core layers sy = 10..32 (skipping sy = 21..22 where horizontal tailplane passes through!)
    for sy in range(10, 33):
        if sy in (21, 22):
            continue  # Horizontal tailplane passes straight through here for rock-solid cruciform lock!
        z0, z1 = fin_z_bounds(sy)
        if z0 >= z1:
            continue
        cells = {}
        for sz in range(z0, z1):
            for sx in (-1, 0):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    cells[(sx, sz)] = fin_color(sz, sy)
        m.fill_layer(cells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # Sculpted curved leading edge & rounded crown of vertical fin!
    for sy, sz, col in [(13, 41, RED), (16, 42, RED), (19, 43, RED), (23, 44, GREEN), (27, 45, GREEN)]:
        if m.is_free(-1, 1, sy, sy + 3, sz, sz + 2):
            m.place_grid("3039", col, -1, sy, sz, high_dir="pz")
    # Rounded top crown of vertical fin (sy = 31..33 / 33..35)
    if m.is_free(-1, 1, 31, 33, 46, 48):
        m.place_grid("15068", GREEN, -1, 31, 46, high_dir="pz")
    if m.is_free(-1, 1, 33, 35, 48, 50):
        m.place_grid("15068", WHITE, -1, 33, 48, high_dir="pz")
    if m.is_free(-1, 1, 33, 35, 50, 52):
        m.place_grid("15068", RED,   -1, 33, 50, high_dir="nz")
    if m.is_free(-1, 1, 31, 33, 52, 54):
        m.place_grid("15068", RED,   -1, 31, 52, high_dir="nz")

    # Lower stern under-rudder taper (inverted slopes under sz = 47..51)
    if m.is_free(-1, 1, 8, 10, 47, 49):
        m.place_grid("24201", RED, -1, 8, 47, high_dir="nz")
        m.place_grid("24201", RED,  0, 8, 47, high_dir="nz")

    # Elliptical Horizontal Stabilizer (Cruciform Tailplane at sy = 21..23, span sx = -11..+11 = 22 studs!)
    def tailplane_z_bounds(ax: int) -> Tuple[int, int]:
        if ax > 10:
            return (0, 0)
        if ax <= 3:
            return (44, 53)  # 9-stud center chord
        if ax <= 5:
            return (44, 52)  # 8-stud mid-inner chord
        if ax <= 7:
            return (45, 51)  # 6-stud mid-outer chord
        if ax <= 9:
            return (46, 50)  # 4-stud outer ellipse
        return (47, 49)      # Rounded tip cap

    # Bottom structural plate layer (sy = 21) — continuous across centerline for unbreakable cruciform lock!
    tp_bot = {}
    for sx in range(-11, 11):
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = tailplane_z_bounds(ax)
        for sz in range(z0, z1):
            col = fin_color(sz, 21) if (-1 <= sx <= 0) else RED
            tp_bot[(sx, sz)] = col
    m.fill_layer(tp_bot, sy0=21, kind="plate", grain="x", stagger=0)

    # Upper smooth aerodynamic layer (sy = 22) — tiles & center tricolor plates
    tp_top_center = {}
    tp_top_tiles = {}
    for sx in range(-11, 11):
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = tailplane_z_bounds(ax)
        for sz in range(z0, z1):
            if -1 <= sx <= 0:
                tp_top_center[(sx, sz)] = fin_color(sz, 22)
            else:
                tp_top_tiles[(sx, sz)] = RED
    m.fill_layer(tp_top_center, sy0=22, kind="plate", grain="z")
    m.fill_layer(tp_top_tiles,  sy0=22, kind="tile",  grain="x")

    # ========================================================================
    # STEP 6: Cantilever 60-Stud Monoplane Wing with Subtle Dihedral & Tricolor Wingtips
    # ========================================================================
    m.next_step("Ali monoplano da 60 stud (48 cm) con longherone, diedro e bande tricolore", "Wings")

    def wing_color(ax: int, is_surface: bool = True) -> int:
        """Porco Rosso Red wing with bold Italian Tricolor bands near both wingtips!"""
        if not is_surface:
            return RED
        if ax in (23, 24):
            return GREEN
        if ax in (25, 26):
            return WHITE
        return RED

    # Build wing layers across both wings (sx = -30..-4 and +4..+30)
    # 1) Bottom wing skin plate (follows subtle dihedral wing_base_y(ax))
    for base_y in (11, 12, 13):
        bot_cells = {}
        for sx in list(range(-30, -4)) + list(range(4, 30)):
            ax = -1 - sx if sx < 0 else sx
            if wing_base_y(ax) != base_y:
                continue
            z0, z1 = wing_chord_bounds(ax)
            for sz in range(z0, z1):
                if m.is_free(sx, sx + 1, base_y, base_y + 1, sz, sz + 1):
                    bot_cells[(sx, sz)] = wing_color(ax, is_surface=True)
        # Overlap 2 studs inward at dihedral steps for rock-solid cantilever locking!
        if base_y == 12:
            for sx in (-16, -15, 14, 15):
                ax = -1 - sx if sx < 0 else sx
                z0, z1 = wing_chord_bounds(ax)
                for sz in range(z0, z1):
                    if m.is_free(sx, sx + 1, 12, 13, sz, sz + 1):
                        bot_cells[(sx, sz)] = wing_color(ax, is_surface=False)
        elif base_y == 13:
            for sx in (-24, -23, 22, 23):
                ax = -1 - sx if sx < 0 else sx
                z0, z1 = wing_chord_bounds(ax)
                for sz in range(z0, z1):
                    if m.is_free(sx, sx + 1, 13, 14, sz, sz + 1):
                        bot_cells[(sx, sz)] = wing_color(ax, is_surface=False)
        m.fill_layer(bot_cells, sy0=base_y, kind="plate", grain="x", stagger=base_y % 2)

    # 2) Structural mid-wing plate layers (sy = 12, 13, 14) locking the Technic Main Spars top & bottom!
    for sy in (12, 13, 14):
        mid_cells = {}
        for sx in list(range(-30, -4)) + list(range(4, 30)):
            ax = -1 - sx if sx < 0 else sx
            by = wing_base_y(ax)
            # Wing thickness: root (ax<=15) top at sy=14 (+curved/tile at 15), mid (16..23) top at sy=15, outer (24..29) top at sy=15
            max_struct_y = 14 if ax <= 23 else 14
            if sy <= by or sy > max_struct_y:
                continue
            # Leave leading edge 2 studs (z0, z0+1) free on top 2 plates for sleek Curved Slopes!
            z0, z1 = wing_chord_bounds(ax)
            for sz in range(z0, z1):
                if sy == max_struct_y and sz < z0 + 2:
                    continue
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    mid_cells[(sx, sz)] = wing_color(ax, is_surface=(sz == z0 or sz == z1 - 1 or sy == max_struct_y))
        m.fill_layer(mid_cells, sy0=sy, kind="plate", grain=("z" if sy % 2 else "x"), stagger=sy % 2)

    # 3) Rounded Aerodynamic Leading Edge (Curved Slopes 15068 / 11477 facing forward "pz")
    # AND Smooth Tiled Upper Wing Camber Surface (sy = 15)!
    for side in (-1, 1):
        # Leading edge curved slopes along entire span (2-plate tall curved airfoil nose!)
        for ax in range(4, 29):
            sx = (-1 - ax) if side == -1 else ax
            z0, z1 = wing_chord_bounds(ax)
            le_y = 14  # sits on top of sy=13 wing core -> curves cleanly up to sy=16!
            col = wing_color(ax, is_surface=True)
            if m.is_free(sx, sx + 1, le_y, le_y + 2, z0, z0 + 2):
                m.place_grid("11477", col, sx, le_y, z0, high_dir="pz")

    # Upper wing crown plates at sy = 15 (behind leading edge, tapering smoothly to trailing edge!)
    top_crown_tiles = {}
    top_te_slopes = []
    for sx in list(range(-30, -4)) + list(range(4, 30)):
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = wing_chord_bounds(ax)
        col = wing_color(ax, is_surface=True)
        # Mid-chord smooth tiled deck at sy = 15 (from z0+2 to z1-2)
        for sz in range(z0 + 2, z1 - 2):
            if m.is_free(sx, sx + 1, 15, 16, sz, sz + 1):
                top_crown_tiles[(sx, sz)] = col
        # Trailing edge sleek curved taper (z1-2..z1, sy=14..16 or tile at sy=15)
        if m.is_free(sx, sx + 1, 14, 16, z1 - 2, z1):
            top_te_slopes.append((sx, 14, z1 - 2, col))
        else:
            for sz in range(z1 - 2, z1):
                if m.is_free(sx, sx + 1, 15, 16, sz, sz + 1):
                    top_crown_tiles[(sx, sz)] = col

    # Also cap sy = 14 under the mid-chord tiles where needed
    sub_cap = {}
    for (sx, sz), col in top_crown_tiles.items():
        if m.is_free(sx, sx + 1, 14, 15, sz, sz + 1):
            sub_cap[(sx, sz)] = col
    m.fill_layer(sub_cap, sy0=14, kind="plate", grain="x")
    m.fill_layer(top_crown_tiles, sy0=15, kind="tile", grain="x")

    # Trailing edge smooth curved slopes (facing aft "nz")!
    for sx, sy, sz, col in top_te_slopes:
        if m.is_free(sx, sx + 1, sy, sy + 2, sz, sz + 2):
            m.place_grid("11477", col, sx, sy, sz, high_dir="nz")

    # Rounded Wingtip Caps (curved slopes sloping outward on the very tips sx=-30 and +29)
    for sz in range(16, 21):
        if m.is_free(-30, -29, 14, 16, sz, sz + 1):
            pass  # already tiled/sloped cleanly

    # ========================================================================
    # STEP 7: Under-Wing Stabilizing Floats & Twin Metallic Struts
    # ========================================================================
    m.next_step("Galleggianti stabilizzatori sub-alari (Rosso/Tan) e montanti metallici", "Wing Floats")

    # Positioned symmetrically at |sx| = 17..19 (center 18 studs = 60% half-span), sz = 14..24 (10 studs tucked under wing!)
    for side in (-1, 1):
        fx0 = -19 if side == -1 else 17  # 2 studs wide: [-19,-17] and [+17,+19]
        # Float lower varnished wood hull (Tan, sy = 4..6)
        m.fill_layer({(sx, sz): TAN for sx in (fx0, fx0 + 1) for sz in range(16, 22)}, sy0=4, kind="plate", grain="z")
        m.fill_layer({(sx, sz): TAN for sx in (fx0, fx0 + 1) for sz in range(15, 23)}, sy0=5, kind="plate", grain="x")
        # Nose & tail inverted curved slopes in Tan (sy = 4..6)
        for sx in (fx0, fx0 + 1):
            if m.is_free(sx, sx + 1, 4, 6, 14, 16):
                m.place_grid("24201", TAN, sx, 4, 14, high_dir="pz")
            if m.is_free(sx, sx + 1, 4, 6, 22, 24):
                m.place_grid("24201", TAN, sx, 4, 22, high_dir="nz")

        # Float upper deck (Bright Red, sy = 6..8)
        m.fill_layer({(sx, sz): RED for sx in (fx0, fx0 + 1) for sz in range(16, 22)}, sy0=6, kind="plate", grain="z")
        # Streamlined teardrop curved bow & stern on float top (sy = 6..8)
        m.place_grid("15068", RED, fx0, 6, 14, high_dir="pz")  # bow nose
        m.place_grid("15068", RED, fx0, 6, 22, high_dir="nz")  # stern tail
        # Top Red deck tiles between struts
        m.fill_layer({(sx, sz): RED for sx in (fx0, fx0 + 1) for sz in (17, 18, 19, 20)}, sy0=7, kind="tile", grain="z")

        # Twin sturdy vertical metallic struts connecting Float (sy = 7) up to Wing bottom (sy = 12)
        for strut_z in (16, 21):
            m.place_grid("3023", LBG, fx0, 7, strut_z, high_dir="pz")
            m.place_grid("3004", LBG, fx0, 8, strut_z, high_dir="pz")
            m.place_grid("3023", DBG, fx0, 11, strut_z, high_dir="pz")

    # ========================================================================
    # STEP 8: Reinforced Forward-Slanted Open-Truss Engine Pylon (Castello Motore)
    # ========================================================================
    m.next_step("Castello motore (pilone) inclinato in avanti con struttura a traliccio aperto", "Engine Pylon")

    # Twin-strut metallic gantry at sx = -2..-1 (port) and sx = +1..+2 (starboard),
    # with an authentic open space between front & rear legs (just like Macchi M.33 side view!).
    for leg_x in (-2, 1):
        # Tier 1 (sy = 15..18): Front leg sz=13..15, Rear leg sz=18..20
        m.place_grid("3004", LBG, leg_x, 15, 13, high_dir="px")
        m.place_grid("3004", LBG, leg_x, 15, 18, high_dir="px")
        # Sleek forward slope foot on front leg
        m.place_grid("3040b", LBG, leg_x, 15, 11, high_dir="pz")

        # Mid locking collar plates (sy = 18) stepping forward 1 stud cleanly while keeping center open!
        m.place_grid("3623", DBG, leg_x, 18, 12, high_dir="px")  # front collar sz=12..15
        m.place_grid("3623", DBG, leg_x, 18, 17, high_dir="px")  # rear collar sz=17..20

        # Tier 2 (sy = 19..22): Shifted 1 stud forward (Front sz=12..14, Rear sz=17..19)
        m.place_grid("3004", LBG, leg_x, 19, 12, high_dir="px")
        m.place_grid("3004", LBG, leg_x, 19, 17, high_dir="px")

        # Upper locking collar plates (sy = 22)
        m.place_grid("3623", DBG, leg_x, 22, 11, high_dir="px")  # front collar sz=11..14
        m.place_grid("3623", DBG, leg_x, 22, 16, high_dir="px")  # rear collar sz=16..19

        # Tier 3 (sy = 23..26): Top engine mount pillars (sz=11..13 and sz=16..18)
        m.place_grid("3004", LBG, leg_x, 23, 11, high_dir="px")
        m.place_grid("3004", LBG, leg_x, 23, 16, high_dir="px")

    # Transverse Engine Cradle Bridge at sy = 26 connecting both pylon sides (sx = -2..2, sz = 11..19)
    cradle = {(sx, sz): DBG for sx in range(-2, 2) for sz in range(11, 19)}
    m.fill_layer(cradle, sy0=26, kind="plate", grain="x")

    # ========================================================================
    # STEP 9: Streamlined Red Engine Nacelle, Brass Side Radiators, Exhausts & Wooden Propeller
    # ========================================================================
    m.next_step("Gondola motore rossa, radiatori laterali in ottone (Pearl Gold), scarichi ed elica", "Engine Nacelle")

    # Nacelle spans sz = 10..26, centerline at sx = 0, sy = 30 plates (height sy = 27..34), width = 4 studs (sx = -2..2)
    # 1) Nacelle Lower Cowling Belly (sy = 27, Red)
    m.fill_layer({(sx, sz): RED for sx in range(-2, 2) for sz in range(11, 22)}, sy0=27, kind="plate", grain="z")
    # Under-nose & under-tail curved fairing on nacelle belly (sy = 26..28)
    for sx in (-2, -1, 0, 1):
        if m.is_free(sx, sx + 1, 26, 28, 10, 12):
            m.place_grid("24201", RED, sx, 26, 10, high_dir="pz")
    for sx in (-1, 0):
        if m.is_free(sx, sx + 1, 27, 29, 22, 24):
            m.place_grid("24201", RED, sx, 27, 22, high_dir="nz")

    # 2) Nacelle Core Engine Block (sy = 28..31, height = 3 plates = 1 brick!)
    # Central Technic bricks holding the propeller axle (sx = -1 and 0, sz = 11..21)
    # Outer flanks (sx = -2 and +1) in Red with DBG exhaust manifold stubs!
    m.fill_layer({(sx, sz): RED for sx in range(-2, 2) for sz in range(11, 22)}, sy0=28, kind="plate", grain="x")
    # Center longitudinal Technic core at sy = 29..32 (sx = -1..1, sz = 11..21)
    for sx in (-1, 0):
        m.place_grid("3702", LBG, sx, 29, 11, high_dir="px")  # 1x8 Technic brick sz=11..19 (verified LBG!)
        m.place_grid("3004", RED, sx, 29, 19, high_dir="px")  # rear fairing core sz=19..21
    # Nacelle outer Red side walls (sx = -2 and +1, sy = 29..32)
    for sx in (-2, 1):
        m.place_grid("3008", RED, sx, 29, 11, high_dir="px")  # sz = 11..19
        m.place_grid("3004", RED, sx, 29, 19, high_dir="px")  # sz = 19..21
    # Nacelle nose bulkhead (sz = 10, sy = 28..32, sx = -2..2) in Red/DBG behind spinner
    m.fill_layer({(sx, 10): DBG for sx in (-1, 0)}, sy0=28, kind="plate", grain="x")
    m.place_grid("3010", RED, -2, 29, 10, high_dir="pz")  # 1x4 brick cleanly at sz = 10, sx = -2..2!

    # Rear teardrop engine fairing tail cone (sz = 21..25, tapering smoothly to a point!)
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (21, 22, 23)}, sy0=29, kind="plate", grain="z")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (21, 22)},     sy0=30, kind="plate", grain="x")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (21, 22)},     sy0=31, kind="plate", grain="z")
    # Curved tail fairing slopes facing aft ("nz")
    m.place_grid("15068", RED, -1, 30, 23, high_dir="nz")  # tapered teardrop tail tip sz=23..25
    m.place_grid("15068", RED, -1, 32, 20, high_dir="nz")  # upper rear curve sz=20..22

    # 3) Rounded Top Engine Cowling Crown (sy = 32..34, Red curved slopes sz=10..20)
    for sz in range(10, 20, 2):
        m.place_grid("15068", RED, -2, 32, sz, high_dir="px")  # left curved top flank
        m.place_grid("15068", RED,  0, 32, sz, high_dir="nx")  # right curved top flank
    # Exposed V-12 metallic exhaust grilles along top cowling shoulders (sz = 12..18)
    # Place exhaust pipes protruding neatly on both flanks right above the radiators!

    # 4) Signature Macchi M.33 Twin Side Brass Radiators (Pearl Gold 297 + DBG frame)
    # Mounted symmetrically on left (sx = -4..-2) and right (sx = +2..+4) of nacelle, sz = 14..18, sy = 28..32!
    for side in (-1, 1):
        rx0 = -4 if side == -1 else 2  # 2 studs wide protruding laterally from nacelle!
        # Lower & upper DBG mounting brackets locking into nacelle flank
        m.fill_layer({(sx, sz): DBG for sx in (rx0, rx0 + 1) for sz in range(14, 18)}, sy0=28, kind="plate", grain="x")
        # Solid Pearl Gold radiator core (sy = 29..32, brick height!)
        m.fill_layer({(sx, sz): GOLD for sx in (rx0, rx0 + 1) for sz in range(14, 18)}, sy0=29, kind="brick", grain="z")
        # Top Pearl Gold radiator fin grilles (2412b in Pearl Gold 297!) at sy = 32
        for sz in range(14, 18):
            m.place_grid("2412b", GOLD, rx0, 32, sz, high_dir="pz")
        # Exposed Dark Bluish Gray exhaust pipe manifold ahead & behind radiator (sx = -3/+2, sy = 31)
        ex_x = -3 if side == -1 else 2
        m.place_grid("3062b", DBG, ex_x, 29, 12, high_dir="pz")  # front exhaust stub
        m.place_grid("3062b", DBG, ex_x, 29, 13, high_dir="pz")
        m.place_grid("3062b", DBG, ex_x, 29, 18, high_dir="pz")  # rear exhaust stub
        m.place_grid("3062b", DBG, ex_x, 29, 19, high_dir="pz")

    # 5) Horizontal Technic Propeller Shaft, Metallic Nose Spinner (3943b) & Sculpted 2-Blade Wooden Propeller!
    # Propeller shaft centerline: sx = 0.0, sy = 30.5 plates (middle of nacelle!), sz = 10..15
    # Axle 6 (3706, runs along X locally -> rotate 90° around Y to run along Z, spans sz = 8.5..14.5 cleanly inside spinner!)
    m.place_free("3706", BLACK, cx_stud=0.0, cy_plate=30.5, cz_stud=11.5, rot=rot_y_mat(90), custom_shape="axle")

    # Nose Spinner: Cone 4x4x2 with Axle Hole (3943b) in Light Bluish Gray (71)
    # Local cone tip is at Y=0, base at Y=+48 (points toward -Y locally).
    # Rotate +90° around X: local (0, -1, 0) -> world (0, 0, -1) (pointing straight forward toward nose -Z!)
    # Let's check rot_x_mat(+90): [1,0,0, 0,0,-1, 0,1,0] -> (0, -1, 0) maps to (0, 0, -1)! Exact!
    # Base sits at sz = 9.0, tip reaches sz = 6.6 (2.4 studs = 48 LDU long!), centered at cz = 7.8!
    m.place_free("3943b", LBG, cx_stud=0.0, cy_plate=30.5, cz_stud=7.8, rot=rot_x_mat(90), custom_shape="cone_fwd")

    # Sculpted 2-Blade Wooden Propeller (Reddish Brown 70 + Pearl Gold brass tip sheaths!)
    # Mounted cleanly between spinner base (sz=9.0) and nacelle bulkhead (sz=10.0) at cz = 9.5!
    # Angled dynamically at 28° (just like Macchi_M.33_3-view.jpg front view!), span = 12 studs tip-to-tip!
    # Built from interlocked plates/tiles rotated in the X-Y plane (rot_x(90) then rot_z(28°))!
    prop_angle = 28.0
    # Base rotation maps a flat plate (X=length, Z=width, Y=thickness) into vertical propeller plane:
    # rot_x(90): local X -> world X, local Y (thickness 8 LDU) -> world Z, local Z (width) -> world -Y!
    # Then rot_z(prop_angle) tilts the blade in the X-Y plane!
    R_prop = mat_mul3(rot_z_mat(prop_angle), rot_x_mat(90))
    # Central wooden hub + main 1x10 wooden blade spar (4477 in Reddish Brown -> check Rebrickable: use 3460 1x8 + 3023 1x2 tips!)
    # Wait: let's check if 3460 (1x8 plate) and 3023 (1x2 plate) exist in Reddish Brown (70) and Pearl Gold (297):
    # We'll verify automatically via verify_catalog() right when we run!
    # Blade span: 12 studs total (radius = 6 studs -> clears bow deck by >2.5 plates!)
    # Center 1x8 wooden blade (Reddish Brown 70) spanning r = -4..+4 studs
    m.place_free("3460", BROWN, cx_stud=0.0, cy_plate=30.5, cz_stud=9.5, rot=R_prop, custom_shape="prop_blade")
    # Outer blade tips (1x2 plates in Pearl Gold brass tip sheathing at r = ±5 studs!)
    rad = math.radians(prop_angle)
    for sign in (-1, 1):
        r_mid = sign * 5.0  # studs from center
        bx = r_mid * math.cos(rad)
        # Careful: in LDraw Y is down, rot_z(+angle) sends (+1, 0, 0) to (cos, +sin, 0) in LDraw ->
        # in Designer sy (UP = -Y_ldraw/8), dy_ldraw = +r_mid*20*sin(rad) -> dy_plates_up = -dy_ldraw / 8!
        by_plate = 30.5 - (r_mid * 20.0 * math.sin(rad)) / 8.0
        m.place_free("3023", GOLD, cx_stud=bx, cy_plate=by_plate, cz_stud=9.5, rot=R_prop, custom_shape="prop_tip")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out_dir = os.path.join(root, "output")
    os.makedirs(out_dir, exist_ok=True)

    model = build_macchi_m33()

    print(f"=== {model.title} ===")
    print(f"Total parts placed : {len(model.parts)}")
    print(f"Voxel collisions   : {len(model.collisions)}")
    if model.collisions:
        for c in model.collisions[:15]:
            print("  COLLISION:", c)

    # Connectivity check
    n_comp, comp_sizes = model.check_connectivity()
    print(f"Connected components: {n_comp} (sizes: {comp_sizes})")

    # Rebrickable real-part catalog verification
    rb_gz = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch/catalog/elements.csv.gz"
    missing = model.verify_catalog(rb_gz)
    print(f"Catalog mismatches : {len(missing)}")
    for msg in missing:
        print("  CATALOG:", msg)

    # Dimensions in real cm (1 LDU = 0.4 mm)
    xs = [v for p in model.parts for v in (p.wbbox[0], p.wbbox[1])]
    ys = [v for p in model.parts for v in (p.wbbox[2], p.wbbox[3])]
    zs = [v for p in model.parts for v in (p.wbbox[4], p.wbbox[5])]
    w_cm = (max(xs) - min(xs)) * 0.04
    h_cm = (max(ys) - min(ys)) * 0.04
    l_cm = (max(zs) - min(zs)) * 0.04
    print(f"Physical dimensions: {w_cm:.1f} cm wingspan x {l_cm:.1f} cm length x {h_cm:.1f} cm height")

    # Export all deliverables
    ldr_path = os.path.join(out_dir, "macchi_m33_porco_rosso.ldr")
    xml_path = os.path.join(out_dir, "macchi_m33_porco_rosso_bricklink.xml")
    csv_path = os.path.join(out_dir, "macchi_m33_porco_rosso_bom.csv")
    json_path = os.path.join(out_dir, "macchi_m33_viewer_data.json")

    model.export_ldraw(ldr_path)
    model.export_bricklink_xml(xml_path)
    model.export_bom_csv(csv_path)
    vdata = model.export_viewer_data()
    with open(json_path, "w") as f:
        json.dump(vdata, f)

    print(f"Exported:")
    print(f"  LDraw    : {ldr_path}")
    print(f"  BrickLink: {xml_path}")
    print(f"  BOM CSV  : {csv_path}")
    print(f"  Viewer   : {json_path} ({len(vdata['bom'])} unique lots)")


if __name__ == "__main__":
    main()
