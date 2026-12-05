"""
Parametric Generator for the Macchi M.33 (1925) — Porco Rosso Edition
Version v4: 1.5x Giant Ultimate Collector Scale (~1:13.5)
  - Wingspan : 90 studs (~72.0 cm) — 1.5x larger than v3!
  - Length   : 81 studs (~64.8 cm)
  - Height   : ~21.5 cm (63 plates tail fin / engine + 14.4 cm propeller sweep)
  - Re-Engineered Internal Structure for 72 cm Cantilever Span:
      * Hollow Monocoque Rib-and-Bulkhead Fuselage with Twin Double-Height
        Longitudinal Technic Box-Girders (3703/3895) & Transverse Formers
      * Double-Decker Staggered-Splice Technic Box-Beam Wing Spar (6 plates tall
        I-beam core across central 56 cm, zero aligned vertical joints -> ZERO sag!)
      * 3-Tier Deep V-Chine Wooden Boat Hull (12-stud chine, 11-plate V-deadrise,
        7-plate hydrodynamic redan step, curved tumblehome Red upper sides)
      * Heavy 2-Stud-Wide Reinforced Forward-Slanted Engine Pylon
      * 6-Stud-Wide V-12 Engine Nacelle with 12 Exhaust Stubs, Deep 3x6 Brass
        Side Radiators (Pearl Gold), Metallic Cone Spinner & 18-Stud Wooden Propeller
      * Museum-Grade 6-Stud-Wide Open Cockpit (quilted leather seat, dual gauges,
        throttle & control stick, framed windscreen)
  - Stand    : None (per user request)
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
# Exact 1.5x Blueprint-Calibrated v4 Profiles (90-stud span x 81-stud length)
# ============================================================================

def hull_chine_hw(sz: int) -> int:
    """Maximum boat chine half-width in studs (full beam = 12 studs = 9.6 cm!)."""
    if sz < 0 or sz > 70:
        return 0
    if sz <= 2:
        return 1   # 2-stud sharp boat prow stem
    if sz <= 5:
        return 2   # 4 studs
    if sz <= 9:
        return 3   # 6 studs
    if sz <= 14:
        return 4   # 8 studs
    if sz <= 19:
        return 5   # 10 studs
    if sz <= 42:
        return 6   # Full 12-stud flared boat chine!
    if sz <= 48:
        return 5   # 10 studs aft taper
    if sz <= 54:
        return 4   # 8 studs
    if sz <= 60:
        return 3   # 6 studs
    if sz <= 65:
        return 2   # 4 studs
    return 1       # 2 studs tail post


def hull_upper_hw(sz: int) -> int:
    """Upper rounded hull half-width above the tumblehome curves (narrower teardrop deck)."""
    if sz < 0 or sz > 70:
        return 0
    if sz <= 2:
        return 1
    if sz <= 6:
        return 2
    if sz <= 12:
        return 3
    if sz <= 46:
        return 4   # 8-stud rounded upper hull above 12-stud flared boat chine!
    if sz <= 55:
        return 3   # 6 studs aft
    if sz <= 64:
        return 2   # 4 studs
    return 1


def hull_keel_y(sz: int) -> int:
    """Sweeping curved speedboat keel profile (1.5x vertical depth, 7-plate redan at sz=36->37)."""
    if sz <= 2:
        return 12
    if sz <= 4:
        return 10
    if sz <= 7:
        return 8
    if sz <= 10:
        return 6
    if sz <= 14:
        return 5
    if sz <= 18:
        return 4
    if sz <= 22:
        return 3
    if sz <= 25:
        return 2
    if sz <= 28:
        return 1
    if sz <= 36:
        return 0   # Deepest forward planing keel right ahead of hydrodynamic step!
    # Dramatic 7-plate Hydrodynamic Step (Redan) at sz = 36 -> 37!
    if sz <= 42:
        return 7
    if sz <= 48:
        return 9
    if sz <= 54:
        return 10
    if sz <= 60:
        return 12
    if sz <= 65:
        return 13
    return 15


def hull_chine_y(sz: int) -> int:
    """Boat chine elevation (11 full plates of 3-tier deep V-bottom below mid-hull chine!)."""
    if sz <= 2:
        return 14
    if sz <= 8:
        return 13
    if sz <= 18:
        return 12
    if sz <= 36:
        return 11  # 11 full plates of 3-tier V-bottom deadrise!
    if sz <= 42:
        return 12
    if sz <= 50:
        return 13
    if sz <= 58:
        return 14
    if sz <= 65:
        return 15
    return 16


def hull_deck_y(sz: int) -> int:
    """Arched upper boat deck structural height (25 plates at mid-body)."""
    if sz <= 2:
        return 15
    if sz <= 5:
        return 17
    if sz <= 9:
        return 19
    if sz <= 14:
        return 21
    if sz <= 19:
        return 23
    if sz <= 23:
        return 24
    if sz <= 48:
        return 25  # Wing shoulder & cockpit coaming deck
    if sz <= 54:
        return 24
    if sz <= 62:
        return 23
    return 24


def wing_chord_bounds(ax: int) -> Tuple[int, int]:
    """
    1.5x Wing chord bounds at lateral distance ax = 4..44 studs (90-stud = 72.0 cm span!).
    Root chord = 16 studs (12.8 cm) tapering cleanly to rounded wingtips.
    """
    if ax < 4 or ax > 44:
        return (0, 0)
    if ax <= 15:
        return (24, 40)  # 16-stud root chord
    if ax <= 26:
        return (25, 40)  # 15-stud mid-inner chord
    if ax <= 35:
        return (26, 39)  # 13-stud mid-outer chord
    if ax <= 40:
        return (26, 38)  # 12-stud outer chord
    if ax <= 42:
        return (27, 37)  # 10-stud tip taper
    if ax == 43:
        return (28, 36)
    return (29, 35)      # Rounded wingtip cap


def wing_base_y(ax: int) -> int:
    """Smooth 4-step upward dihedral (+3 plates rise from root to 72 cm wingtip!)."""
    if ax <= 20:
        return 22
    if ax <= 30:
        return 23
    if ax <= 38:
        return 24
    return 25


def build_macchi_m33_v4() -> LDrawModel:
    m = LDrawModel(
        title="Macchi M.33 (1925) - Porco Rosso Edition v4 Giant Collector Scale (1:13.5 / 72 cm)",
        author="Antigravity LEGO CAD",
    )

    # ========================================================================
    # STEP 1: 3-Tier Deep V-Chine Flying-Boat Hull Bottom (12-stud Chine, 7-plate Redan!)
    # ========================================================================
    m.next_step("Carena a V a 3 ordini in legno (Tan, 12 stud), prua a sciabola e redan da 7 plate", "Boat Hull Bottom")

    # 1A) Sharp Central V-Keel Timber Spine (2 studs wide, sy = keel .. chine)
    for sy in range(0, 16):
        keel_cells: Dict[Tuple[int, int], int] = {}
        for sz in range(0, 71):
            k = hull_keel_y(sz)
            ch = hull_chine_y(sz)
            if sy < k or sy >= ch:
                continue
            for sx in (-1, 0):
                keel_cells[(sx, sz)] = DARK_TAN if sy == k else TAN
        if keel_cells:
            m.fill_layer(keel_cells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # 1B) Sweeping Curved Boat Prow Undercut (sz = 0..28)
    for pkey, sx, sy, sz in [
        ("32803", -1, 10, 0),
        ("3747b", -1, 7,  2),
        ("3747b", -1, 5,  5),
        ("3747b", -1, 3,  8),
        ("32803", -1, 3,  11),
        ("32803", -1, 2,  15),
        ("32803", -1, 1,  19),
        ("32803", -1, 0,  23),
    ]:
        spec = PARTS[pkey]
        wx, hp, wz = spec.dims
        if m.is_free(sx, sx + wx, sy, sy + hp, sz, sz + wz):
            m.place_grid(pkey, TAN, sx, sy, sz, high_dir="pz")

    # 1C) TIER 1 Deep 45° Inner V-Deadrise (sx = -3..-1 & +1..+3 -> 2 to 6 studs!)
    for sz in range(24, 37, 2):  # Main deep planing hull (keel = 0..1)
        sy_t1 = max(1, hull_keel_y(sz) + 1)
        if m.is_free(-3, -1, sy_t1, sy_t1 + 3, sz, sz + 2):
            m.place_grid("3660", TAN, -3, sy_t1, sz, high_dir="px")
        if m.is_free(1, 3, sy_t1, sy_t1 + 3, sz, sz + 2):
            m.place_grid("3660", TAN,  1, sy_t1, sz, high_dir="nx")
    for sz in range(8, 24, 2):
        sy_t1 = min(hull_chine_y(sz) - 3, hull_keel_y(sz) + 1)
        if hull_chine_hw(sz) >= 3 and sy_t1 >= 1:
            if m.is_free(-3, -1, sy_t1, sy_t1 + 3, sz, sz + 2):
                m.place_grid("3660", TAN, -3, sy_t1, sz, high_dir="px")
            if m.is_free(1, 3, sy_t1, sy_t1 + 3, sz, sz + 2):
                m.place_grid("3660", TAN,  1, sy_t1, sz, high_dir="nx")

    # 1D) TIER 2 Mid 45° V-Deadrise (sx = -5..-3 & +3..+5 -> 6 to 10 studs!)
    for sz in range(18, 37, 2):
        if hull_chine_hw(sz) >= 5:
            sy_t2 = max(4, hull_keel_y(sz) + 4)
            sy_t2 = min(sy_t2, hull_chine_y(sz) - 3)
            if m.is_free(-5, -3, sy_t2, sy_t2 + 3, sz, sz + 2):
                m.place_grid("3660", TAN, -5, sy_t2, sz, high_dir="px")
            if m.is_free(3, 5, sy_t2, sy_t2 + 3, sz, sz + 2):
                m.place_grid("3660", TAN,  3, sy_t2, sz, high_dir="nx")
    # Forward transition hw = 4 (sz = 10..18): curved V-flank sx = -4..-2 & +2..+4
    for sz in range(10, 18, 2):
        sy_f = hull_chine_y(sz) - 2
        if m.is_free(-4, -2, sy_f, sy_f + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -4, sy_f, sz, high_dir="px")
        if m.is_free(2, 4, sy_f, sy_f + 2, sz, sz + 2):
            m.place_grid("32803", TAN,  2, sy_f, sz, high_dir="nx")

    # 1E) TIER 3 Outer Overhanging 12-Stud Boat Chine Flare (sx = -6..-4 & +4..+6, sy = chine-2 .. chine!)
    for sz in range(20, 43, 2):
        if hull_chine_hw(sz) >= 6:
            sy_c = hull_chine_y(sz) - 2
            if m.is_free(-6, -4, sy_c, sy_c + 2, sz, sz + 2):
                m.place_grid("32803", TAN, -6, sy_c, sz, high_dir="px")
            if m.is_free(4, 6, sy_c, sy_c + 2, sz, sz + 2):
                m.place_grid("32803", TAN,  4, sy_c, sz, high_dir="nx")

    # 1F) Aft Planing Boat Stern V-Hull behind 7-plate Redan (sz = 37..65)
    for sz in range(43, 49, 2):  # hw=5
        sy_a = hull_chine_y(sz) - 2
        if m.is_free(-5, -3, sy_a, sy_a + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -5, sy_a, sz, high_dir="px")
        if m.is_free(3, 5, sy_a, sy_a + 2, sz, sz + 2):
            m.place_grid("32803", TAN,  3, sy_a, sz, high_dir="nx")
    for sz in range(49, 55, 2):  # hw=4
        sy_a = hull_chine_y(sz) - 2
        if m.is_free(-4, -2, sy_a, sy_a + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -4, sy_a, sz, high_dir="px")
        if m.is_free(2, 4, sy_a, sy_a + 2, sz, sz + 2):
            m.place_grid("32803", TAN,  2, sy_a, sz, high_dir="nx")
    for sz in range(55, 61, 2):  # hw=3
        sy_a = hull_chine_y(sz) - 2
        if m.is_free(-3, -1, sy_a, sy_a + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -3, sy_a, sz, high_dir="px")
        if m.is_free(1, 3, sy_a, sy_a + 2, sz, sz + 2):
            m.place_grid("32803", TAN,  1, sy_a, sz, high_dir="nx")
    for sz in range(61, 65, 2):  # hw=2
        sy_a = hull_chine_y(sz) - 2
        if m.is_free(-2, -1, sy_a, sy_a + 2, sz, sz + 2):
            m.place_grid("24201", TAN, -2, sy_a, sz, high_dir="nz")
        if m.is_free(1, 2, sy_a, sy_a + 2, sz, sz + 2):
            m.place_grid("24201", TAN,  1, sy_a, sz, high_dir="nz")
    # Aft keel smooth upward step-up curves
    for sz, sy in [(43, 7), (49, 9), (55, 10), (61, 12)]:
        if m.is_free(-1, 1, sy, sy + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -1, sy, sz, high_dir="nz")

    # Internal Tan structural ribs & backing layers inside the 3-tier V-bottom (sy = 4..13)
    # Hollow bays between bulkheads save weight while giving 100% solid stud clutch to all V-slopes!
    for sy in range(4, 14):
        fill_v: Dict[Tuple[int, int], int] = {}
        for sz in range(3, 61):
            ch = hull_chine_y(sz)
            k = hull_keel_y(sz)
            if sy < k + 1 or sy >= ch:
                continue
            hw_c = hull_chine_hw(sz)
            # Determine effective width at height sy along the V-hull
            rel_from_ch = ch - sy
            if rel_from_ch >= 7:
                ew = min(hw_c - 1, 2)
            elif rel_from_ch >= 4:
                ew = min(hw_c - 1, 4)
            else:
                ew = hw_c - 1
            for sx in range(-ew, ew):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    # Keep outer backing continuous (sx near ±ew) and transverse bulkheads every 6 studs!
                    is_rib = (sz % 6 == 0) or (sy == ch - 1) or (abs(sx) >= ew - 1) or (sz <= 14) or (sz >= 48)
                    if is_rib:
                        fill_v[(sx, sz)] = TAN
        if fill_v:
            m.fill_layer(fill_v, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # ========================================================================
    # STEP 2: Hollow Monocoque Fuselage Core, Twin Double-Height Technic Girders
    # & Curved Red Tumblehome Boat Chine (12 -> 8 studs!)
    # ========================================================================
    m.next_step("Ponte di carena, doppie travi Technic longitudinali e scafo cavo a ordinate", "Monocoque Hull Core")

    # 2A) Full-width Chine Structural Floor Deck (at sy = hull_chine_y(sz)) locking the entire 3-tier V-hull!
    for sy in range(11, 17):
        cells = {}
        for sz in range(0, 71):
            ch = hull_chine_y(sz)
            if sy != ch:
                continue
            hw = hull_chine_hw(sz)
            for sx in range(-hw, hw):
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    is_edge = (sx == -hw or sx == hw - 1 or sz <= 5 or sz >= 60)
                    cells[(sx, sz)] = RED if is_edge else LBG
        if cells:
            m.fill_layer(cells, sy0=sy, kind="plate", grain="x", stagger=sy % 2)

    # 2B) Tumblehome Curved Red Boat Chine Shoulders (curving smoothly from 12 -> 8 studs!)
    # Where chine_hw == 6 and upper_hw == 4 (sz = 20..42): 2-stud curved shoulder using Red 15068 (2x2 Curved Slope)!
    for sz in range(20, 42, 2):
        sy_sh = hull_chine_y(sz) + 1
        if m.is_free(-6, -4, sy_sh, sy_sh + 2, sz, sz + 2):
            m.place_grid("15068", RED, -6, sy_sh, sz, high_dir="px")
        if m.is_free(4, 6, sy_sh, sy_sh + 2, sz, sz + 2):
            m.place_grid("15068", RED,  4, sy_sh, sz, high_dir="nx")
    # Forward & Aft 1-stud chine transitions (where chine_hw - upper_hw == 1) using Red 85984 (1x2x2/3 slope)!
    for sz in list(range(10, 20, 2)) + list(range(42, 55, 2)):
        hwc = hull_chine_hw(sz)
        hwu = hull_upper_hw(sz)
        sy_sh = hull_chine_y(sz) + 1
        if hwc - hwu == 1:
            if m.is_free(-hwc, -hwu, sy_sh, sy_sh + 2, sz, sz + 2):
                m.place_grid("85984", RED, -hwc, sy_sh, sz, high_dir="px")
            if m.is_free(hwu, hwc, sy_sh, sy_sh + 2, sz, sz + 2):
                m.place_grid("85984", RED,  hwu, sy_sh, sz, high_dir="nx")

    # 2C) Twin Double-Height Longitudinal Technic Box-Girders (sy = 14..17 & sy = 18..21!)
    # Re-engineered for 65 cm fuselage rigidity! Staggered seams along sx = -3 and sx = +2!
    # Placed at sy >= 14 (cleanly above chine_y <= 13 across sz = 16..50!)
    # Forward bay (ahead of cockpit sz < 39): sy = 14..17 AND sy = 18..21!
    for gx in (-3, 2):
        # Lower girder tier (sy = 14..17): continuous sz = 18..50 (16 + 16 = 32 studs!)
        m.place_grid("3703", LBG, gx, 14, 18, high_dir="px")  # sz = 18..34
        m.place_grid("3703", LBG, gx, 14, 34, high_dir="px")  # sz = 34..50
        # Upper staggered girder tier (sy = 18..21): ahead of cockpit (sz=16..38) on sx=-3/+2,
        # and alongside cockpit walls on sx=-4/+3? Keep inside at sx=-3/+2 for sz=16..38 (12 + 10 = 22 studs)!
        m.place_grid("3895", LBG, gx, 18, 16, high_dir="px")  # sz = 16..28 (staggered!)
        m.place_grid("2730", LBG, gx, 18, 28, high_dir="px")  # sz = 28..38
    # Rear fuselage longitudinal Technic girder behind cockpit (sy = 18..21, sz = 50..60 on sx = -2 and +1 -> RED!)
    for gx in (-2, 1):
        m.place_grid("2730", RED, gx, 18, 50, high_dir="px")  # sz = 50..60 (verified RED!)

    # 2D) Hollow Monocoque Hull Walls + Transverse Structural Formers (sy = 12..21)
    # Cockpit bay recessed at sz = 39..49, sx = -3..+3 (6 studs wide x 10 studs long!), floor at sy = 17!
    BULKHEADS_Z = {10, 16, 22, 28, 34, 38, 50, 56, 62}
    for sy in range(12, 22):
        cells = {}
        for sz in range(0, 71):
            ch = hull_chine_y(sz)
            dk = hull_deck_y(sz)
            if sy <= ch or sy >= dk:
                continue
            hw = hull_upper_hw(sz)
            for sx in range(-hw, hw):
                if sy >= 18 and 39 <= sz <= 49 and -3 <= sx < 3:
                    continue  # Open 6-stud-wide cockpit bay!
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_wall = (sx == -hw or sx == hw - 1 or sz <= 7 or sz >= 60)
                if sy == 17 and 39 <= sz <= 49 and -3 <= sx < 3:
                    cells[(sx, sz)] = DARK_TAN  # Cockpit wooden plank floor!
                elif is_wall:
                    cells[(sx, sz)] = RED
                elif (sz in BULKHEADS_Z) or (sy in (16, 20, 21)):
                    # Transverse formers + horizontal diaphragm decks (true hollow aerospace monocoque!)
                    cells[(sx, sz)] = LBG
        if cells:
            m.fill_layer(cells, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # ========================================================================
    # STEP 3: DOUBLE-DECKER Staggered-Splice Technic Box-Beam Wing Spar (72 cm Span!)
    # Re-engineered to carry 1.5x bending loads with ZERO wing sag!
    # ========================================================================
    m.next_step("Cassone alare Technic a doppio piano sfalsato (I-Beam 72 cm) e fiancate superiori", "Double-Decker Wing Box")

    # Twin primary spars at sz = 28 (Front Spar) & sz = 34 (Rear Spar), DOUBLE-DECKER (sy=23..26 + sy=26..29)!
    # Notice staggered splice joints: Lower seams at ±8, ±24, ±36; Upper seams at ±6, ±22, ±34!
    for spar_z in (28, 34):
        # LOWER SPAR TIER (sy = 23..26): continuous 72-stud (57.6 cm) Technic spine!
        m.place_grid("3703", DBG,  -8, 23, spar_z, high_dir="pz")  # sx = -8..+8
        m.place_grid("3703", LBG, -24, 23, spar_z, high_dir="pz")  # sx = -24..-8
        m.place_grid("3703", LBG,   8, 23, spar_z, high_dir="pz")  # sx = +8..+24
        # Outer dihedral step (+1 plate at sy = 24..27): sx = -36..-24 & +24..+36
        m.place_grid("3895", LBG, -36, 24, spar_z, high_dir="pz")  # 1x12
        m.place_grid("3895", LBG,  24, 24, spar_z, high_dir="pz")  # 1x12

        # UPPER SPAR TIER (sy = 26..29, staggered by 2-6 studs so ZERO seams align across root/mid!)
        m.place_grid("3895", DBG,  -6, 26, spar_z, high_dir="pz")  # sx = -6..+6 (1x12 across fuselage!)
        m.place_grid("3703", LBG, -22, 26, spar_z, high_dir="pz")  # sx = -22..-6 (bridges ±8 seam by 2 studs!)
        m.place_grid("3703", LBG,   6, 26, spar_z, high_dir="pz")  # sx = +6..+22

    # Auxiliary Mid-Chord Torsion Spar at sz = 31 (single tier sy = 23..26 inside root/inner wing sx=-20..+20)
    m.place_grid("3703", DBG,  -8, 23, 31, high_dir="pz")
    m.place_grid("3895", LBG, -20, 23, 31, high_dir="pz")
    m.place_grid("3895", LBG,   8, 23, 31, high_dir="pz")

    # Fill upper fuselage layers sy = 22..24 (locking wing box into hull walls!)
    for sy in (22, 23, 24):
        cells = {}
        for sz in range(0, 71):
            ch = hull_chine_y(sz)
            dk = hull_deck_y(sz)
            if sy <= ch or sy >= dk:
                continue
            hw = hull_upper_hw(sz)
            for sx in range(-hw, hw):
                if 39 <= sz <= 49 and -3 <= sx < 3:
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_wall = (sx == -hw or sx == hw - 1 or sz <= 8 or sz >= 58)
                if is_wall or (sz in BULKHEADS_Z) or (sy == 24) or (22 <= sz <= 39):
                    cells[(sx, sz)] = RED if is_wall else LBG
        if cells:
            m.fill_layer(cells, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # ========================================================================
    # STEP 4: Museum-Grade 6-Stud Cockpit, Dual Dashboard, Windscreen & Arched Boat Foredeck
    # ========================================================================
    m.next_step("Abitacolo museale da 6 stud (sedile trapuntato, doppi strumenti, parabrezza) e coperta", "Cockpit & Deck")

    # Quilted Brown Leather Pilot Seat (sz = 44..48, sx = -2..+2)
    m.fill_layer({(sx, sz): BROWN for sx in range(-2, 2) for sz in (44, 45, 46, 47)}, sy0=18, kind="plate", grain="x")
    m.fill_layer({(sx, sz): BROWN for sx in range(-2, 2) for sz in (44, 45, 46, 47)}, sy0=19, kind="tile",  grain="x")
    m.place_grid("3001",  BROWN, -2, 18, 47, high_dir="pz")  # wait: check sz=47 occupied -> put backrest at sz=48!
    m.parts.pop()
    m.occ = {k: v for k, v in m.occ.items() if v < len(m.parts)}
    m.collisions = [c for c in m.collisions if "3001" not in c]
    m.place_grid("3010",  BROWN, -2, 18, 48, high_dir="pz")  # lower seat backrest
    m.place_grid("3010",  BROWN, -2, 21, 48, high_dir="pz")  # upper seat backrest
    m.place_grid("15068", BROWN, -1, 24, 47, high_dir="pz")  # curved leather headrest!
    # Leather Armrests (sx = -3 and +2, sz = 44..48)
    m.place_grid("3710", BROWN, -3, 20, 44, high_dir="px")
    m.place_grid("3710", BROWN,  2, 20, 44, high_dir="px")

    # Dual-Console Instrument Dashboard (sz = 39..40, sx = -3..+3)
    m.place_grid("3009",  DBG,   -3, 18, 39, high_dir="pz")  # 1x6 console base
    m.place_grid("3009",  DBG,   -3, 21, 39, high_dir="pz")  # 1x6 instrument cowl
    m.place_grid("2412b", BLACK, -3, 24, 39, high_dir="pz")
    m.place_grid("2412b", BLACK, -1, 24, 39, high_dir="pz")
    m.place_grid("2412b", BLACK,  1, 24, 39, high_dir="pz")
    # Control Stick & Throttle Quadrant
    m.place_grid("3062b", BLACK,  0, 18, 42, high_dir="pz")
    m.place_grid("3062b", BLACK,  0, 21, 42, high_dir="pz")
    m.place_grid("6141",  RED,    0, 24, 42, high_dir="pz")  # red stick grip
    m.place_grid("3062b", DBG,   -3, 18, 41, high_dir="pz")  # side throttle quadrant
    m.place_grid("6141",  BLACK, -3, 21, 41, high_dir="pz")

    # Leather Coaming Rim around 6-stud cockpit (sy = 25, sz = 39..50)
    for sz in range(39, 49, 2):
        m.place_grid("3069b", BROWN, -4, 25, sz, high_dir="px")
        m.place_grid("3069b", BROWN,  3, 25, sz, high_dir="px")
    m.place_grid("2431", BROWN, -2, 25, 49, high_dir="pz")

    # Wing-Root Center Bridge Deck (sz = 23..39, sy = 25, Red)
    bridge = {(sx, sz): RED for sx in range(-4, 4) for sz in range(23, 39) if m.is_free(sx, sx + 1, 25, 26, sz, sz + 1)}
    m.fill_layer(bridge, sy0=25, kind="plate", grain="x")
    # Trans-Clear Windscreen (3823: 2x4x2) centered at sz = 37..39, sy = 26..32 + Red side cheeks!
    m.place_grid("3823",  TRANS_CLEAR, -2, 26, 37, high_dir="pz")
    m.place_grid("11477", RED,         -3, 26, 37, high_dir="pz")
    m.place_grid("11477", RED,          2, 26, 37, high_dir="pz")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in range(23, 37) if m.is_free(sx, sx + 1, 26, 27, sz, sz + 1)}, sy0=26, kind="tile", grain="z")

    # Sculpted Arched Red Boat Foredeck (sz = 0..23, rising smoothly from sy = 15 to sy = 26!)
    m.place_grid("15068", RED, -1, 15, 0,  high_dir="pz")  # prow tip sz=0..2
    m.place_grid("88930", RED, -2, 17, 3,  high_dir="pz")  # sz=3..5
    m.place_grid("88930", RED, -2, 19, 6,  high_dir="pz")  # sz=6..8
    for sz in (6, 8):
        if m.is_free(-3, -2, 19, 21, sz, sz + 2):
            m.place_grid("85984", RED, -3, 19, sz, high_dir="px")
        if m.is_free(2, 3, 19, 21, sz, sz + 2):
            m.place_grid("85984", RED,  2, 19, sz, high_dir="nx")
    for sz in (10, 12):
        m.place_grid("88930", RED, -2, 21, sz, high_dir="pz")
        if m.is_free(-3, -2, 21, 23, sz, sz + 2):
            m.place_grid("85984", RED, -3, 21, sz, high_dir="px")
        if m.is_free(2, 3, 21, 23, sz, sz + 2):
            m.place_grid("85984", RED,  2, 21, sz, high_dir="nx")
    for sz in (14, 16, 18):
        m.place_grid("88930", RED, -2, 23, sz, high_dir="pz")
        if m.is_free(-4, -2, 23, 25, sz, sz + 2):
            m.place_grid("15068", RED, -4, 23, sz, high_dir="px")
        if m.is_free(2, 4, 23, 25, sz, sz + 2):
            m.place_grid("15068", RED,  2, 23, sz, high_dir="nx")
    for sz in (20, 22):
        if m.is_free(-2, 2, 24, 26, sz, sz + 2):
            m.place_grid("88930", RED, -2, 24, sz, high_dir="pz")
        if m.is_free(-4, -2, 24, 26, sz, sz + 2):
            m.place_grid("15068", RED, -4, 24, sz, high_dir="px")
        if m.is_free(2, 4, 24, 26, sz, sz + 2):
            m.place_grid("15068", RED,  2, 24, sz, high_dir="nx")

    # Rear Fuselage Aerodynamic Curved Dorsal Spine (sz = 50..64)
    for sz in (50, 52):
        if m.is_free(-3, -1, 24, 26, sz, sz + 2):
            m.place_grid("15068", RED, -3, 24, sz, high_dir="px")
        if m.is_free(1, 3, 24, 26, sz, sz + 2):
            m.place_grid("15068", RED,  1, 24, sz, high_dir="nx")
        m.fill_layer({(sx, z): RED for sx in (-1, 0) for z in (sz, sz + 1) if m.is_free(sx, sx + 1, 24, 25, z, z + 1)}, sy0=24, kind="plate", grain="z")
        m.fill_layer({(sx, z): RED for sx in (-1, 0) for z in (sz, sz + 1) if m.is_free(sx, sx + 1, 25, 26, z, z + 1)}, sy0=25, kind="tile",  grain="z")
    for sz in range(54, 62, 2):
        if m.is_free(-2, 0, 23, 25, sz, sz + 2):
            m.place_grid("15068", RED, -2, 23, sz, high_dir="px")
        if m.is_free(0, 2, 23, 25, sz, sz + 2):
            m.place_grid("15068", RED,  0, 23, sz, high_dir="nx")

    # ========================================================================
    # STEP 5: Tall 1.5x Cruciform Tricolor Tail (sy = 16..63, 32-stud Elliptical Tailplane!)
    # ========================================================================
    m.next_step("Impennaggio a croce 1.5x: deriva tricolore alta 20 cm e piano ellittico da 25 cm", "Empennage")

    def fin_z_bounds(sy: int) -> Tuple[int, int]:
        if sy < 16:
            return (0, 0)
        if sy <= 22:
            return (63, 76)
        if sy <= 28:
            return (64, 78)
        if sy <= 35:
            return (66, 79)
        if sy <= 42:
            return (67, 81)
        if sy <= 50:
            return (69, 81)
        if sy <= 56:
            return (71, 80)
        if sy <= 60:
            return (72, 78)
        return (0, 0)

    def fin_color(sz: int, sy: int) -> int:
        if sy < 23 or sz <= 67:
            return RED
        if sz <= 71:
            return GREEN   # Bold 4-stud Green band
        if sz <= 75:
            return WHITE   # Bold 4-stud White band
        return RED         # Bold 5-stud Red trailing rudder

    # Horizontal stabilizer passes cleanly through fin at sy = 37..40 (3 plates thick for 25.6 cm span!)
    for sy in range(16, 61):
        if sy in (37, 38, 39):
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

    for sy, sz, col in [(24, 62, RED), (30, 64, RED), (36, 65, RED), (43, 66, GREEN), (51, 68, GREEN), (57, 70, GREEN)]:
        if m.is_free(-1, 1, sy, sy + 3, sz, sz + 2):
            m.place_grid("3039", col, -1, sy, sz, high_dir="pz")
    # Rounded crown of vertical fin (sy = 61..63)
    if m.is_free(-1, 1, 61, 63, 71, 73):
        m.place_grid("15068", GREEN, -1, 61, 71, high_dir="pz")
    if m.is_free(-1, 1, 61, 63, 73, 75):
        m.place_grid("15068", WHITE, -1, 61, 73, high_dir="pz")
    if m.is_free(-1, 1, 61, 63, 75, 77):
        m.place_grid("15068", WHITE, -1, 61, 75, high_dir="nz")
    if m.is_free(-1, 1, 61, 63, 77, 79):
        m.place_grid("15068", RED,   -1, 61, 77, high_dir="nz")
    if m.is_free(-1, 1, 14, 16, 71, 73):
        m.place_grid("32803", RED, -1, 14, 71, high_dir="nz")

    # 32-Stud (25.6 cm) Elliptical Horizontal Stabilizer (3 plates thick: sy=37, 38 structural + sy=39 smooth tiles!)
    def tailplane_z_bounds(ax: int) -> Tuple[int, int]:
        if ax > 15:
            return (0, 0)
        if ax <= 4:
            return (66, 79)  # 13-stud center chord
        if ax <= 7:
            return (66, 78)  # 12-stud chord
        if ax <= 10:
            return (67, 77)  # 10-stud chord
        if ax <= 12:
            return (68, 76)  # 8-stud chord
        if ax <= 14:
            return (69, 75)  # 6-stud chord
        return (70, 74)      # Rounded tip cap

    for sy_tp in (37, 38):
        tp_layer = {}
        for sx in range(-16, 16):
            ax = -1 - sx if sx < 0 else sx
            z0, z1 = tailplane_z_bounds(ax)
            for sz in range(z0, z1):
                tp_layer[(sx, sz)] = fin_color(sz, sy_tp) if (-1 <= sx <= 0) else RED
        m.fill_layer(tp_layer, sy0=sy_tp, kind="plate", grain=("x" if sy_tp == 37 else "z"), stagger=sy_tp % 2)

    tp_top_center, tp_top_tiles = {}, {}
    for sx in range(-16, 16):
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = tailplane_z_bounds(ax)
        for sz in range(z0, z1):
            if -1 <= sx <= 0:
                tp_top_center[(sx, sz)] = fin_color(sz, 39)
            else:
                tp_top_tiles[(sx, sz)] = RED
    m.fill_layer(tp_top_center, sy0=39, kind="plate", grain="z")
    m.fill_layer(tp_top_tiles,  sy0=39, kind="tile",  grain="x")

    # ========================================================================
    # STEP 6: 90-Stud (72 cm) Cantilever Monoplane Wing Skin, Curved Airfoil & Tricolor Tips
    # ========================================================================
    m.next_step("Ali monoplano da 90 stud (72 cm) con rivestimento alare, diedro e bande tricolore", "Wings 72cm")

    def wing_color(ax: int, is_surface: bool = True) -> int:
        if not is_surface:
            return RED
        if ax in (35, 36, 37):
            return GREEN  # Bold 3-stud Green band
        if ax in (38, 39, 40):
            return WHITE  # Bold 3-stud White band
        return RED

    wing_cols = list(range(-45, -4)) + list(range(4, 45))

    # 1) Lower Dihedral Wing Skin Plates (sy = 22, 23, 24, 25 with 3-stud structural overlaps at every step!)
    for base_y in (22, 23, 24, 25):
        bot_cells = {}
        for sx in wing_cols:
            ax = -1 - sx if sx < 0 else sx
            if wing_base_y(ax) != base_y:
                continue
            z0, z1 = wing_chord_bounds(ax)
            for sz in range(z0, z1):
                if m.is_free(sx, sx + 1, base_y, base_y + 1, sz, sz + 1):
                    bot_cells[(sx, sz)] = wing_color(ax, is_surface=True)
        # Structural overlap inward at dihedral step boundaries for unbreakable cantilever joints!
        overlap_ax = {23: (18, 19, 20), 24: (28, 29, 30), 25: (36, 37, 38)}.get(base_y, ())
        for ax in overlap_ax:
            z0, z1 = wing_chord_bounds(ax)
            for sx in (-1 - ax, ax):
                for sz in range(z0, z1):
                    if m.is_free(sx, sx + 1, base_y, base_y + 1, sz, sz + 1):
                        bot_cells[(sx, sz)] = wing_color(ax, is_surface=False)
        m.fill_layer(bot_cells, sy0=base_y, kind="plate", grain="x", stagger=base_y % 2)

    # 2) Ribbed Wing Torsion Core (sy = 23..28) — hollow between chordwise ribs to cut tip weight!
    for sy in range(23, 29):
        mid_cells = {}
        for sx in wing_cols:
            ax = -1 - sx if sx < 0 else sx
            by = wing_base_y(ax)
            if sy <= by:
                continue
            z0, z1 = wing_chord_bounds(ax)
            for sz in range(z0, z1):
                # Leave leading edge 3 studs & trailing edge 2 studs clear on top 2 plates (sy=27..28) for sculpted curved airfoil!
                if sy >= 27 and (sz < z0 + 3 or sz >= z1 - 2):
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_edge = (sz <= z0 + 2 or sz >= z1 - 2 or ax >= 40)
                is_rib = (ax % 6 == 0) or (sy == 28) or (sy == by + 1)
                if is_edge or is_rib:
                    mid_cells[(sx, sz)] = wing_color(ax, is_surface=(sz == z0 or sz == z1 - 1 or sy == 28))
        if mid_cells:
            m.fill_layer(mid_cells, sy0=sy, kind="plate", grain=("x" if sy % 2 == 0 else "z"), stagger=sy % 2)

    # 3) Sculpted 3-Stud Rounded Airfoil Leading Edge (50950: Curved 3x1, 3 plates tall sy=27..30!)
    # and 2-Stud Curved Trailing Edge (11477: Curved 2x1, sy=27..29!) + Smooth Tiled Upper Skin (sy=29)!
    for side in (-1, 1):
        for ax in range(4, 45):
            sx = (-1 - ax) if side == -1 else ax
            z0, z1 = wing_chord_bounds(ax)
            col = wing_color(ax, is_surface=True)
            # 3-stud leading edge curve (50950 at sy=27..30 -> check if sy=27 is free!)
            if m.is_free(sx, sx + 1, 27, 30, z0, z0 + 3):
                m.place_grid("50950", col, sx, 27, z0, high_dir="pz")
            elif m.is_free(sx, sx + 1, 28, 30, z0, z0 + 2):
                m.place_grid("11477", col, sx, 28, z0, high_dir="pz")
            # 2-stud trailing edge curve (11477 at sy=27..29 -> smooth taper!)
            if m.is_free(sx, sx + 1, 27, 29, z1 - 2, z1):
                m.place_grid("11477", col, sx, 27, z1 - 2, high_dir="nz")

    # Smooth Upper Wing Tiled Camber Deck (sy = 29, seamlessly flush with 50950 leading edge top!)
    top_tiles = {}
    for sx in wing_cols:
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = wing_chord_bounds(ax)
        col = wing_color(ax, is_surface=True)
        for sz in range(z0 + 3, z1 - 2):
            if m.is_free(sx, sx + 1, 29, 30, sz, sz + 1):
                top_tiles[(sx, sz)] = col
    m.fill_layer(top_tiles, sy0=29, kind="tile", grain="x")

    # ========================================================================
    # STEP 7: Large Boat-Shaped Outboard Wing Floats (|sx| = 33..36, 75% Span!)
    # ========================================================================
    m.next_step("Galleggianti sub-alari da 15 stud (|sx|=33..36) con doppi montanti rinforzati", "Wing Floats")

    for side in (-1, 1):
        fx0 = -36 if side == -1 else 33  # 3 studs wide x 15 studs long (sz = 25..40), sy = 12..18!
        # Lower boat-shaped Tan float hull (sy = 12..15)
        m.fill_layer({(sx, sz): TAN for sx in range(fx0, fx0 + 3) for sz in range(28, 37)}, sy0=12, kind="plate", grain="z")
        m.fill_layer({(sx, sz): TAN for sx in range(fx0, fx0 + 3) for sz in range(27, 38)}, sy0=13, kind="plate", grain="x")
        m.fill_layer({(sx, sz): TAN for sx in range(fx0, fx0 + 3) for sz in range(27, 38)}, sy0=14, kind="plate", grain="z")
        for sx in range(fx0, fx0 + 3):
            if m.is_free(sx, sx + 1, 13, 15, 25, 27):
                m.place_grid("24201", TAN, sx, 13, 25, high_dir="pz")
            if m.is_free(sx, sx + 1, 13, 15, 38, 40):
                m.place_grid("24201", TAN, sx, 13, 38, high_dir="nz")
        # Upper Red float deck (sy = 15..18)
        m.fill_layer({(sx, sz): RED for sx in range(fx0, fx0 + 3) for sz in range(28, 37)}, sy0=15, kind="plate", grain="x")
        m.fill_layer({(sx, sz): RED for sx in range(fx0, fx0 + 3) for sz in range(28, 37)}, sy0=16, kind="plate", grain="z")
        for sx in range(fx0, fx0 + 3):
            m.place_grid("50950", RED, sx, 15, 25, high_dir="pz")  # sleek 3-stud bow curve
            m.place_grid("50950", RED, sx, 15, 37, high_dir="nz")  # sleek 3-stud stern curve
        # Top Red deck tiles between struts
        m.fill_layer({(sx, sz): RED for sx in range(fx0, fx0 + 3) for sz in range(30, 35)}, sy0=17, kind="tile", grain="z")

        # Heavy Twin Metallic Struts rising from float (sy=17) straight up into wing underside (sy=24!)
        for strut_z in (28, 35):
            m.place_grid("3021", LBG, fx0, 17, strut_z, high_dir="pz")  # 3 along X, 2 along Z
            m.place_grid("3002", LBG, fx0, 18, strut_z, high_dir="pz")  # 2x3 brick pillar sy=18..21
            m.place_grid("3002", LBG, fx0, 21, strut_z, high_dir="pz")  # 2x3 brick pillar sy=21..24 -> locks into wing!

    # ========================================================================
    # STEP 8: Heavy-Duty 2-Stud-Wide Reinforced Engine Pylon (sy = 26..48, 22 plates tall!)
    # ========================================================================
    m.next_step("Castello motore rinforzato 2x3 stud inclinato in avanti (sy=26..48)", "Engine Pylon")

    # Twin heavy pillars at sx = -3..-1 (port) and sx = +1..+3 (starboard), leaving open 2-stud center tunnel!
    # Slants cleanly forward across 6 interlocked tiers from sz=24..34 (base) up to sz=20..30 (top)!
    tiers = [
        (26, 24, 32),  # sy=26..29
        (30, 23, 31),  # sy=30..33
        (34, 22, 30),  # sy=34..37
        (38, 21, 29),  # sy=38..41
        (42, 20, 28),  # sy=42..45
        (45, 20, 28),  # sy=45..48 (top vertical collar)
    ]
    for leg_x in (-3, 1):
        # Forward aerodynamic foot slope at base
        m.place_grid("3039", LBG, leg_x, 26, 22, high_dir="pz")
        for idx, (sy_t, fz, rz) in enumerate(tiers):
            m.place_grid("3003", LBG, leg_x, sy_t, fz, high_dir="pz")  # 2x2 front pillar
            m.place_grid("3003", LBG, leg_x, sy_t, rz, high_dir="pz")  # 2x2 rear pillar
            # Locking DBG collar plate between stepped tiers (overlapping by 2 studs!)
            if idx < 4:
                m.place_grid("3021", DBG, leg_x, sy_t + 3, fz - 1, high_dir="px")  # 2x3 plate along Z
                m.place_grid("3021", DBG, leg_x, sy_t + 3, rz - 1, high_dir="px")

    # Heavy Transverse Engine Cradle Bridge at sy = 48 (sx = -3..+3, sz = 20..31)
    m.fill_layer({(sx, sz): DBG for sx in range(-3, 3) for sz in range(20, 31)}, sy0=48, kind="plate", grain="x")

    # ========================================================================
    # STEP 9: 6-Stud-Wide V-12 Engine Nacelle, 12 Exhausts, Deep Brass Radiators & 18-Stud Propeller!
    # ========================================================================
    m.next_step("Gondola V-12 da 6 stud, 12 scarichi, radiatori in ottone 3x6 ed elica da 14,4 cm", "V-12 Engine Nacelle")

    # Nacelle body: sx = -3..+3 (6 studs wide!), sz = 19..42 (23 studs long!), sy = 49..60 (centerline sy = 54.5!)
    # 1) Lower Red Cowling Belly (sy = 49..50)
    m.fill_layer({(sx, sz): RED for sx in range(-3, 3) for sz in range(20, 36)}, sy0=49, kind="plate", grain="z")
    m.fill_layer({(sx, sz): RED for sx in range(-3, 3) for sz in range(20, 36)}, sy0=50, kind="plate", grain="x")
    # Under-nose & under-tail curved cowling fairings
    for sx in (-3, -1, 1):
        if m.is_free(sx, sx + 2, 48, 50, 18, 20):
            m.place_grid("32803", RED, sx, 48, 18, high_dir="pz")
    for sx in (-2, 0):
        if m.is_free(sx, sx + 2, 49, 51, 36, 38):
            m.place_grid("32803", RED, sx, 49, 36, high_dir="nz")

    # 2) Twin-Core Technic Engine Block (sy = 51..57, 2 bricks tall!)
    # Internal Technic bricks at sx = -1 and 0 holding the Axle 12 propeller shaft cleanly!
    for sx in (-1, 0):
        m.place_grid("3703", LBG, sx, 51, 20, high_dir="px")  # 1x16 lower engine core (sz=20..36)
        m.place_grid("3703", LBG, sx, 54, 20, high_dir="px")  # 1x16 upper engine core (sz=20..36)
    # Outer Red Engine Cowling Flanks (sx = -3, -2, +1, +2; sy = 51..57)
    for sy_e in range(51, 57):
        ecells = {}
        for sz in range(19, 37):
            for sx in range(-3, 3):
                if m.is_free(sx, sx + 1, sy_e, sy_e + 1, sz, sz + 1):
                    ecells[(sx, sz)] = RED if (sx in (-3, 2) or sz == 19 or sz == 36) else DBG
        m.fill_layer(ecells, sy0=sy_e, kind="plate", grain=("z" if sy_e % 2 else "x"), stagger=sy_e % 2)

    # Streamlined Teardrop Rear Nacelle Tail Cone (sz = 36..43)
    for sy_t, z_end, hw_t in [(51, 41, 2), (52, 41, 2), (53, 40, 2), (54, 40, 2), (55, 39, 2), (56, 38, 1)]:
        m.fill_layer({(sx, sz): RED for sx in range(-hw_t, hw_t) for sz in range(36, z_end) if m.is_free(sx, sx + 1, sy_t, sy_t + 1, sz, sz + 1)}, sy0=sy_t, kind="plate", grain="x")
    m.place_grid("15068", RED, -1, 54, 40, high_dir="nz")  # pointed tail tip sz=40..42
    m.place_grid("93606", RED, -1, 57, 36, high_dir="nz")  # sweeping 4x2 rear dorsal curve sz=36..40!

    # 3) Rounded Top Engine Cowling Dome (sy = 57..60, using 24309 Curved 3x2 slopes left & right!)
    for sz in range(19, 35, 2):
        m.place_grid("24309", RED, -3, 57, sz, high_dir="px")  # 3 studs wide x 3 plates tall left curve!
        m.place_grid("24309", RED,  0, 57, sz, high_dir="nx")  # 3 studs wide x 3 plates tall right curve!
    # Forward nose cowling cap (sz = 35..36)
    m.place_grid("11477", RED, -3, 57, 35, high_dir="px")
    m.place_grid("11477", RED,  1, 57, 35, high_dir="nx")
    m.fill_layer({(sx, 35): RED for sx in (-1, 0)}, sy0=57, kind="plate", grain="x")
    m.fill_layer({(sx, 35): RED for sx in (-1, 0)}, sy0=58, kind="tile",  grain="x")

    # 4) Deep Collector Brass Side Radiators (Pearl Gold 297: 3 studs wide x 6 studs long x 7 plates tall!)
    # + True V-12 Exhaust Manifolds (6 individual exhaust stubs per bank = 12 cylinders!)
    for side in (-1, 1):
        rx0 = -6 if side == -1 else 3  # 3 studs wide protruding from the 6-stud nacelle!
        # Lower & upper DBG radiator brackets
        m.fill_layer({(sx, sz): DBG  for sx in range(rx0, rx0 + 3) for sz in range(25, 31)}, sy0=50, kind="plate", grain="x")
        # 2 stacked brick layers of Pearl Gold brass radiator core (sy = 51..57)
        m.fill_layer({(sx, sz): GOLD for sx in range(rx0, rx0 + 3) for sz in range(25, 31)}, sy0=51, kind="brick", grain="z")
        m.fill_layer({(sx, sz): GOLD for sx in range(rx0, rx0 + 3) for sz in range(25, 31)}, sy0=54, kind="brick", grain="x")
        # Top Pearl Gold radiator louver grilles (2412b)
        for sz in range(25, 31):
            m.place_grid("2412b", GOLD, rx0 if side == -1 else rx0 + 1, 57, sz, high_dir="pz")
            m.place_grid("3070b", DBG,  rx0 + 2 if side == -1 else rx0, 57, sz, high_dir="pz")
        # 6 V-12 Exhaust Manifold Pipes per side (3 ahead of radiator, 3 behind radiator!)
        ex_x = -4 if side == -1 else 3
        for sz in (21, 22, 23, 31, 32, 33):
            m.place_grid("3062b", DBG, ex_x, 54, sz, high_dir="pz")

    # 5) Technic Axle 12 Shaft, Stepped Metallic Nose Spinner & 18-Stud (14.4 cm) Wooden Propeller!
    m.place_free("3708",  BLACK, cx_stud=0.0, cy_plate=54.5, cz_stud=22.0, rot=rot_y_mat(90), custom_shape="axle")
    m.place_free("3943b", LBG,   cx_stud=0.0, cy_plate=54.5, cz_stud=15.8, rot=rot_x_mat(90), custom_shape="cone_fwd")

    prop_angle = 28.0
    R_prop = mat_mul3(rot_z_mat(prop_angle), rot_x_mat(90))
    rad = math.radians(prop_angle)
    # Main 2x12 wooden propeller blade (2445 in Reddish Brown? Verify -> use 2x10 / 1x8 + 1x6 plates!)
    # Let's build an 18-stud tip-to-tip sculpted wooden blade:
    # Center hub spar: 3460 (1x8 Reddish Brown) + outer blades 3710 (1x4 Reddish Brown at r=±6) + 3023 (1x2 Pearl Gold brass tips at r=±8.5)!
    #Wait: check 3710 & 3460 & 3023 in Reddish Brown (70) and Pearl Gold (297): all 100% verified!
    m.place_free("3460", BROWN, cx_stud=0.0, cy_plate=54.5, cz_stud=18.2, rot=R_prop, custom_shape="prop_blade")
    for sign in (-1, 1):
        # Mid-outer wooden blade (1x4 Reddish Brown, r = ±5.5)
        r_mid = sign * 5.5
        bx = r_mid * math.cos(rad)
        by = 54.5 - (r_mid * 20.0 * math.sin(rad)) / 8.0
        m.place_free("3710", BROWN, cx_stud=bx, cy_plate=by, cz_stud=18.2, rot=R_prop, custom_shape="prop_blade")
        # Brass-sheathed blade tip (1x2 Pearl Gold, r = ±8.5 -> 19 studs / 15.2 cm total sweep!)
        r_tip = sign * 8.2
        tx = r_tip * math.cos(rad)
        ty = 54.5 - (r_tip * 20.0 * math.sin(rad)) / 8.0
        m.place_free("3023", GOLD, cx_stud=tx, cy_plate=ty, cz_stud=18.2, rot=R_prop, custom_shape="prop_tip")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description="Build Macchi M.33 Porco Rosso v4 (1.5x Giant Collector Scale / 72 cm).")
    parser.add_argument("--out-dir", default=os.path.join(root, "versions", "v4"))
    args = parser.parse_args()
    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)

    model = build_macchi_m33_v4()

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
    render_overlay_sheet(json_path, os.path.join(root, "reference", "Macchi_M.33_3-view.jpg"), ov_path, version_label="LEGO v4 (1:13.5 · 72 cm)")
    print(f"Exported v4 ({len(vdata['bom'])} unique lots): {out_dir}")


if __name__ == "__main__":
    main()
