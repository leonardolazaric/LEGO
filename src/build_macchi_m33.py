"""
Parametric Generator for the Macchi M.33 (1925) — Porco Rosso Edition (v2 Boat Hull)
Large Collector Scale (~1:20):
  - Wingspan : 60 studs (~48.0 cm)
  - Length   : 54 studs (~43.2 cm)
  - Height   : ~13.0 cm (34 plates cowling / 33 plates tail fin)
  - Hull     : True Flying-Boat V-Chine Hull (deep sweeping wooden boat prow,
               45° + curved V-deadrise bottom in Tan, crisp overhanging chine,
               4-plate hydrodynamic step / redan, tumblehome curved Red upper hull)
  - Livery   : Porco Rosso Crimson Red + Varnished Wood (Tan) Boat Hull Bottom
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
# Exact Macchi M.33 Flying-Boat Hull & Airframe Profiles (from 3-View & Sheet 1-2)
# ============================================================================


def hull_chine_hw(sz: int) -> int:
    """Maximum hull half-width at the boat chine waterline (total beam = 2 * hw)."""
    if sz < 0 or sz > 46:
        return 0
    if sz <= 1:
        return 1  # Sharp boat bow stem (2 studs)
    if sz <= 3:
        return 2  # 4 studs
    if sz <= 7:
        return 3  # 6 studs
    if sz <= 27:
        return 4  # Full 8-stud flared boat chine
    if sz <= 33:
        return 3  # 6 studs aft taper
    if sz <= 39:
        return 2  # 4 studs
    return 1      # 2 studs tail post


def hull_upper_hw(sz: int) -> int:
    """Upper hull half-width above the chine tumblehome (narrower rounded boat deck)."""
    if sz < 0 or sz > 46:
        return 0
    if sz <= 1:
        return 1
    if sz <= 4:
        return 2
    if sz <= 29:
        return 3  # 6-stud rounded upper hull above the 8-stud flared boat chine!
    if sz <= 39:
        return 2  # 4-stud slender rear fuselage
    return 1      # 2-stud tail cone


def hull_keel_y(sz: int) -> int:
    """
    Continuous sweeping boat-bow rocker keel curve (in plates UP from lowest keel point).
    Follows Sheet 1 keel drawing: upturned pointed bow sweeping gracefully down to the
    deepest point right at the hydrodynamic step (redan) at sz = 23 -> 24.
    """
    if sz <= 1:
        return 7  # Upturned boat prow tip
    if sz <= 3:
        return 5
    if sz <= 5:
        return 4
    if sz <= 8:
        return 3
    if sz <= 11:
        return 2
    if sz <= 15:
        return 1
    if sz <= 23:
        return 0  # Deepest forward planing keel right ahead of redan step!
    # Dramatic 4-plate hydrodynamic step (Redan) at sz = 23 -> 24!
    if sz <= 27:
        return 4
    if sz <= 31:
        return 5
    if sz <= 35:
        return 6
    if sz <= 39:
        return 7
    if sz <= 43:
        return 8
    return 9


def hull_chine_y(sz: int) -> int:
    """Elevation (in plates) of the crisp boat chine (sheer/waterline boundary)."""
    if sz <= 1:
        return 8
    if sz <= 5:
        return 7
    if sz <= 11:
        return 7
    if sz <= 23:
        return 6  # Widest boat chine at sy = 6..7 (6 full plates of deep V-bottom below!)
    if sz <= 27:
        return 7
    if sz <= 33:
        return 8
    if sz <= 39:
        return 9
    return 10


def hull_deck_y(sz: int) -> int:
    """Upper deck structural height in plates (curved slopes crown on top)."""
    if sz <= 1:
        return 9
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


def wing_chord_bounds(ax: int) -> Tuple[int, int]:
    """
    Wing chord bounds (z_le, z_te_excl) at lateral distance ax = 3..29 studs from centerline.
    Starts at ax = 3 to join seamlessly into the narrower 6-stud upper hull above the 8-stud chine!
    """
    if ax < 3 or ax > 29:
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
        title="Macchi M.33 (1925) - Porco Rosso Edition v2 Boat Hull (1:20 Collector Scale)",
        author="Antigravity LEGO CAD",
    )

    # ========================================================================
    # STEP 1: True Flying-Boat V-Chine Lower Hull (Carena a V da Barca + Redan)
    # Sculpted with lateral 45° inverted slopes (3660), inverted curved chines
    # (32803 / 24201), and sweeping forward inverted prow slopes (3747b) in Tan!
    # ========================================================================
    m.next_step("Carena a V da barca in legno (Tan), prua curva a sciabola e gradino (Redan)", "Boat Hull Bottom")

    # 1A) Sharp Central V-Keel Spine (2 studs wide sx = -1..+1) running full length sy = keel..chine
    for sy in range(0, 10):
        keel_cells: Dict[Tuple[int, int], int] = {}
        for sz in range(0, 47):
            k = hull_keel_y(sz)
            ch = hull_chine_y(sz)
            if sy < k or sy >= ch:
                continue
            for sx in (-1, 0):
                # Dark Tan wooden keel plank at the very bottom edge
                keel_cells[(sx, sz)] = DARK_TAN if sy == k else TAN
        if keel_cells:
            m.fill_layer(keel_cells, sy0=sy, kind="plate", grain="z", stagger=sy % 2)

    # 1B) Sweeping Boat-Bow Prow Undercut (sz = 0..15): forward-facing inverted slopes in Tan!
    # Creates the unmistakable curved speedboat bow stem rising smoothly from keel to prow tip.
    # Place 3747b (Inverted 33° 3x2) and 32803 (Inverted Curved 2x2) along the center keel steps!
    bow_steps = [
        ("32803", -1, 5, 0),  # sz = 0..2, sy = 5..7 (under prow tip!)
        ("3747b", -1, 3, 2),  # sz = 2..5, sy = 3..6 (sweeping lower bow stem!)
        ("32803", -1, 2, 5),  # sz = 5..7, sy = 2..4
        ("32803", -1, 1, 8),  # sz = 8..10, sy = 1..3
        ("32803", -1, 0, 12), # sz = 12..14, sy = 0..2
    ]
    for pkey, sx, sy, sz in bow_steps:
        spec = PARTS[pkey]
        wx, hp, wz = spec.dims
        if m.is_free(sx, sx + wx, sy, sy + hp, sz, sz + wz):
            m.place_grid(pkey, TAN, sx, sy, sz, high_dir="pz")

    # 1C) Deep Lateral V-Hull Deadrise (Inner V-Flanks: sx = -3..-1 and +1..+3)
    # Uses Inverted 45° 2x2 Slopes (3660) facing outward (px on left, nx on right)
    # rising steeply at 45° from the sharp 2-stud keel out to 6 studs wide!
    for sz in range(16, 24, 2):  # Main deep planing hull ahead of redan (keel = 0)
        if m.is_free(-3, -1, 1, 4, sz, sz + 2):
            m.place_grid("3660", TAN, -3, 1, sz, high_dir="px")
        if m.is_free(1, 3, 1, 4, sz, sz + 2):
            m.place_grid("3660", TAN,  1, 1, sz, high_dir="nx")

    # Forward-sweeping lower V-flanks (sz = 12..16 where keel = 1)
    for sz in range(12, 16, 2):
        if m.is_free(-3, -1, 2, 5, sz, sz + 2):
            m.place_grid("3660", TAN, -3, 2, sz, high_dir="px")
        if m.is_free(1, 3, 2, 5, sz, sz + 2):
            m.place_grid("3660", TAN,  1, 2, sz, high_dir="nx")

    # Forward curved bow V-flanks (sz = 6..12 where keel = 2..3) using Inverted Curved 2x2 (32803)
    for sz in (10, 8):
        sy_v = 3 if sz == 10 else 4
        if m.is_free(-3, -1, sy_v, sy_v + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -3, sy_v, sz, high_dir="px")
        if m.is_free(1, 3, sy_v, sy_v + 2, sz, sz + 2):
            m.place_grid("32803", TAN,  1, sy_v, sz, high_dir="nx")
    # Narrow bow flare (sz = 4..8, sy = 5..7)
    for sz in (6, 4):
        if m.is_free(-3, -1, 5, 7, sz, sz + 2):
            m.place_grid("32803", TAN, -3, 5, sz, high_dir="px")
        if m.is_free(1, 3, 5, 7, sz, sz + 2):
            m.place_grid("32803", TAN,  1, 5, sz, high_dir="nx")
    # Pointed prow cheeks (sz = 2..4, sx = -2..0 & 0..2 -> fill with 24201 at sx=-2 and +1)
    if m.is_free(-2, -1, 5, 7, 2, 4):
        m.place_grid("24201", TAN, -2, 5, 2, high_dir="pz")
    if m.is_free(1, 2, 5, 7, 2, 4):
        m.place_grid("24201", TAN,  1, 5, 2, high_dir="pz")

    # 1D) Outer Overhanging Boat Chine Flare (sx = -4..-2 and +2..+4)!
    # Flares smoothly from 6 studs out to the full 8-stud wide boat chine using Inverted Curved 2x2 (32803)!
    # Main forward planing chine (sz = 16..24, sy = 4..6 -> sits right atop the 3660 V-flanks!)
    for sz in range(16, 24, 2):
        if m.is_free(-4, -2, 4, 6, sz, sz + 2):
            m.place_grid("32803", TAN, -4, 4, sz, high_dir="px")
        if m.is_free(2, 4, 4, 6, sz, sz + 2):
            m.place_grid("32803", TAN,  2, 4, sz, high_dir="nx")
    # Bow chine rising gently toward the prow (sz = 8..16, sy = 5..7)
    for sz in range(8, 16, 2):
        if m.is_free(-4, -2, 5, 7, sz, sz + 2):
            m.place_grid("32803", TAN, -4, 5, sz, high_dir="px")
        if m.is_free(2, 4, 5, 7, sz, sz + 2):
            m.place_grid("32803", TAN,  2, 5, sz, high_dir="nx")

    # 1E) Aft Planing Boat Stern V-Hull behind the Redan Step (sz = 24..43)
    # Sleek rising wooden V-bottom behind the step!
    # sz = 24..28 (keel=4, chine=7, hw=4): inner V-plates + outer curved V-chine (32803 at sy=5..7)
    for sz in range(24, 28, 2):
        if m.is_free(-4, -2, 5, 7, sz, sz + 2):
            m.place_grid("32803", TAN, -4, 5, sz, high_dir="px")
        if m.is_free(2, 4, 5, 7, sz, sz + 2):
            m.place_grid("32803", TAN,  2, 5, sz, high_dir="nx")
    # sz = 28..34 (keel=5..6, chine=8, hw=3): curved V-flanks (32803 at sy=6..8)
    for sz in range(28, 34, 2):
        if m.is_free(-3, -1, 6, 8, sz, sz + 2):
            m.place_grid("32803", TAN, -3, 6, sz, high_dir="px")
        if m.is_free(1, 3, 6, 8, sz, sz + 2):
            m.place_grid("32803", TAN,  1, 6, sz, high_dir="nx")
    # sz = 34..40 (keel=6..7, chine=9, hw=2): narrow curved V-stern (24201 at sy=7..9)
    for sz in range(34, 40, 2):
        if m.is_free(-2, -1, 7, 9, sz, sz + 2):
            m.place_grid("24201", TAN, -2, 7, sz, high_dir="nz")
        if m.is_free(1, 2, 7, 9, sz, sz + 2):
            m.place_grid("24201", TAN,  1, 7, sz, high_dir="nz")
    # Aft keel step-up inverted curves under center stern
    for sz, sy in [(28, 4), (32, 5), (36, 6), (40, 7)]:
        if m.is_free(-1, 1, sy, sy + 2, sz, sz + 2):
            m.place_grid("32803", TAN, -1, sy, sz, high_dir="nz")

    # Fill internal structural Tan backing inside the V-hull cavities (sy = 4..6) so the entire
    # V-bottom locks solidly into the chine floor above!
    for sy in (4, 5, 6):
        fill_v: Dict[Tuple[int, int], int] = {}
        for sz in range(2, 34):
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
    # STEP 2: Chine Waterline Deck, Tumblehome Red Sides & Longitudinal Technic Spine
    # ========================================================================
    m.next_step("Spigolo di carena, fiancate curve rastremate (Rosso Corsa) e spina Technic", "Hull Core & Tumblehome")

    # 2A) Full-width Chine Structural Floor Deck (at sy = chine_y(sz)) locking the entire V-hull!
    # This is the widest waterline plate of the boat hull (8 studs wide at mid-body):
    # Outer edge is Red (Porco Rosso waterline), interior is LBG/Red!
    for sy in (6, 7, 8, 9):
        cells = {}
        for sz in range(0, 47):
            ch = hull_chine_y(sz)
            dk = hull_deck_y(sz)
            if sy < ch or sy >= dk:
                continue
            # At the chine plate (sy == ch), hull reaches full chine width (8 studs)!
            # Above the chine (sy > ch), hull tapers inward to upper_hw (6 studs -> tumblehome!)
            hw = hull_chine_hw(sz) if sy == ch else hull_upper_hw(sz)
            for sx in range(-hw, hw):
                # Keep cockpit opening clear from sy >= 9
                if sy >= 9 and 22 <= sz <= 29 and -2 <= sx < 2:
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_edge = (sx == -hw or sx == hw - 1 or sz <= 4 or sz >= 38)
                if sy == ch:
                    cells[(sx, sz)] = RED if is_edge else LBG
                else:
                    cells[(sx, sz)] = RED if is_edge else (DARK_TAN if (sy == 8 and 22 <= sz <= 29 and -2 <= sx < 2) else LBG)
        if cells:
            m.fill_layer(cells, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # 2B) Tumblehome Curved Red Chine Shoulders (sy = chine_y + 1 .. +3)
    # Sculpted with Red Curved Slopes (15068 / 11477) curving INWARD from the 8-stud boat chine
    # to the 6-stud upper fuselage — creating the iconic rounded flying-boat cross-section!
    # Mid-body chine shoulder (sz = 16..24, chine=6 -> Red 15068 at sy=7..9 on sx=-4..-2 and +2..+4?
    # Note: sx=-3 and +2 are occupied at sy=7..8 by hull_upper_hw=3, so use 1-stud overhang curved 11477
    # on sx=-4..-2? Wait: 11477 facing px spans 2 studs in X (sx=-4..-2). To avoid overlapping sx=-3,
    # let's place sleek Red 11477 oriented longitudinally or place 15068 at sy=7..9 BEFORE filling sy=8..9 at sx=-3/+2!
    # Wait: sy=7..8 at sx=-3/+2 was already filled above! Even cleaner: leave sx=-4 and +3 as crisp
    # rounded chine gunwale bevels using Red cheese slopes (85984: 2x1x2/3, 1 stud wide in X, 2 studs in Z!)
    # facing laterally (px on left, nx on right) right along the entire 8-stud chine edge!!
    # CHECK 85984 DIMS: local X=[-20,20] (2 studs), Z=[-10,10] (1 stud), Y=[-16,0] (2 plates tall)!
    # When rotated high_dir="px" (local +Z -> +X, local +X -> -Z):
    #   world X span = 1 stud (sx=-4..-3)! world Z span = 2 studs! world Y span = 2 plates!
    #   High side = +X (flush against the 6-stud upper wall at sx=-3!), sloping DOWN outward to sx=-4!!
    # OH!! GENIUS!! 85984 (1x2x2/3 Slope 30°) is ONLY 1 stud wide in X, so it fits PERFECTLY on the
    # 1-stud chine shelf (sx=-4 and sx=+3) with ZERO overlap against the 6-stud upper hull!!
    for sz in range(16, 24, 2):  # chine at sy=6 -> chine gunwale slope at sy=7..9!
        if m.is_free(-4, -3, 7, 9, sz, sz + 2):
            m.place_grid("85984", RED, -4, 7, sz, high_dir="px")
        if m.is_free(3, 4, 7, 9, sz, sz + 2):
            m.place_grid("85984", RED,  3, 7, sz, high_dir="nx")
    for sz in list(range(8, 16, 2)) + list(range(24, 28, 2)):  # chine at sy=7 -> slope at sy=8..10!
        if m.is_free(-4, -3, 8, 10, sz, sz + 2):
            m.place_grid("85984", RED, -4, 8, sz, high_dir="px")
        if m.is_free(3, 4, 8, 10, sz, sz + 2):
            m.place_grid("85984", RED,  3, 8, sz, high_dir="nx")
    # Aft chine gunwale transition (sz = 28..34, chine=8 -> hw=3 -> upper_hw=2 -> 1-stud shelf at sx=-3 and +2!)
    for sz in range(28, 34, 2):
        if m.is_free(-3, -2, 9, 11, sz, sz + 2):
            m.place_grid("85984", RED, -3, 9, sz, high_dir="px")
        if m.is_free(2, 3, 9, 11, sz, sz + 2):
            m.place_grid("85984", RED,  2, 9, sz, high_dir="nx")

    # 2C) Twin Longitudinal Technic Spine Beams (sy = 10..13? No, place at sy = 10..13? Let's check wing spar at sy=11..14!)
    # Place longitudinal Technic spine at sy = 8..11 ONLY inside sx = -2 and +1 (ahead of cockpit sz=8..22)
    # Wait: sy = 8..9 already filled; place continuous Red Technic side stringers at sy = 10..13?
    # Let's check: wing spars pass at sy = 11..14, sz = 16 and sz = 20!
    # So fill sy = 10 cleanly as a full interlocking plate layer (locking the spine & chine together!),
    # and place longitudinal Red Technic side stringers ahead & behind the wing spars!
    layer10 = {}
    for sz in range(2, 47):
        dk = hull_deck_y(sz)
        ch = hull_chine_y(sz)
        if 10 < ch or 10 >= dk:
            continue
        hw = hull_upper_hw(sz)
        for sx in range(-hw, hw):
            if 22 <= sz <= 29 and -2 <= sx < 2:
                continue
            if not m.is_free(sx, sx + 1, 10, 11, sz, sz + 1):
                continue
            is_edge = (sx == -hw or sx == hw - 1 or sz <= 5 or sz >= 38)
            layer10[(sx, sz)] = RED if is_edge else LBG
    m.fill_layer(layer10, sy0=10, kind="plate", grain="z", stagger=0)

    # ========================================================================
    # STEP 3: Wing-Through Structural Technic Spars & Upper Hull (sy = 11..13)
    # ========================================================================
    m.next_step("Longheroni alari Technic passanti e fiancate superiori Rosso Corsa", "Wing Box & Upper Hull")

    # Continuous full-width Twin Technic Main Spars passing straight through the 6-stud upper hull!
    for spar_z in (16, 20):
        m.place_grid("3703", DBG,  -8, 11, spar_z, high_dir="pz")  # sx = -8..+8
        m.place_grid("3702", LBG, -16, 11, spar_z, high_dir="pz")  # sx = -16..-8
        m.place_grid("3702", LBG,   8, 11, spar_z, high_dir="pz")  # sx = +8..+16
        # Stepped-up mid-wing spar (+1 plate dihedral at sy = 12..15)
        m.place_grid("3702", LBG, -24, 12, spar_z, high_dir="pz")
        m.place_grid("3702", LBG,  16, 12, spar_z, high_dir="pz")

    # Longitudinal Red Technic reinforcement stringers along cockpit & rear fuselage (sy = 11..14)
    for sx in (-3, 2):
        m.place_grid("3702", RED, sx, 11, 21, high_dir="px")  # sx=-3/+2, sz=21..29 (cockpit walls!)
    for sx in (-2, 1):
        m.place_grid("2730", RED, sx, 11, 29, high_dir="px")  # sx=-2/+1, sz=29..39? Wait: deck=12 at sz=34!
    # Undo 2730 if sz>=34 exceeds deck=12! Use 3894 (1x6) for sz=29..35? Check deck_y(34)=12 -> top of 11..14 is 14!
    # Let's keep it ultra-clean: pop those two 2730s and use 3701 (1x4) for sz=29..33 (where deck=13 -> fits sy=10..13? No, sy=11..14 is 14).
    # Actually let's simply use our interlocking plate packer for sy = 11..13 AND keep the 3702 cockpit side Technic bricks at sz=21..29 (where deck=14)!
    m.parts = m.parts[:-2]
    m.occ = {k: v for k, v in m.occ.items() if v < len(m.parts)}

    # Fill upper fuselage layers sy = 11..13
    for sy in range(11, 14):
        cells = {}
        for sz in range(0, 47):
            dk = hull_deck_y(sz)
            ch = hull_chine_y(sz)
            if sy < ch or sy >= dk:
                continue
            hw = hull_upper_hw(sz)
            for sx in range(-hw, hw):
                if 22 <= sz <= 29 and -2 <= sx < 2:
                    continue
                if not m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    continue
                is_edge = (sx == -hw or sx == hw - 1 or sz <= 5 or sz >= 38)
                cells[(sx, sz)] = RED if is_edge else LBG
        m.fill_layer(cells, sy0=sy, kind="plate", grain=("x" if sy % 2 else "z"), stagger=sy % 2)

    # ========================================================================
    # STEP 4: Cockpit Details, Leather Coaming, Windscreen & Rounded Boat Foredeck
    # ========================================================================
    m.next_step("Abitacolo con sedile in pelle, cruscotto, parabrezza e coperta curva a barca", "Cockpit & Deck")

    # Pilot Leather Seat (Reddish Brown)
    m.fill_layer({(sx, sz): BROWN for sx in (-1, 0) for sz in (26, 27, 28)}, sy0=9, kind="plate", grain="x")
    m.place_grid("3004",  BROWN, -1, 10, 28, high_dir="pz")
    m.place_grid("15068", BROWN, -1, 13, 27, high_dir="pz")

    # Instrument Panel & Control Stick
    m.place_grid("3010",  DBG,   -2, 9,  22, high_dir="pz")
    m.place_grid("2412b", BLACK, -2, 12, 22, high_dir="pz")
    m.place_grid("2412b", BLACK,  0, 12, 22, high_dir="pz")
    m.place_grid("3062b", BLACK,  0, 9,  24, high_dir="pz")
    m.place_grid("6141",  RED,    0, 12, 24, high_dir="pz")

    # Cockpit Leather Coaming Rim (sy = 14) on the 6-stud upper fuselage
    for sz in range(22, 30, 2):
        m.place_grid("3069b", BROWN, -3, 14, sz, high_dir="px")
        m.place_grid("3069b", BROWN,  2, 14, sz, high_dir="px")
    m.place_grid("3069b", BROWN, -1, 14, 30, high_dir="pz")

    # Trans-Clear Windscreen (3823: 2x4x2) right ahead of cockpit at sz = 20..22, sy = 14..20
    m.place_grid("3823", TRANS_CLEAR, -2, 14, 20, high_dir="pz")

    # Sculpted Rounded Boat Foredeck (sleek domed deck arching up from pointed prow!)
    m.place_grid("15068", RED, -1, 9,  0, high_dir="pz")   # Prow tip sz=0..2, sy=9..11
    m.place_grid("88930", RED, -2, 10, 2, high_dir="pz")   # Forward bow crown sz=2..4, sy=10..12
    # sz = 4..7: smooth rounded boat deck crown
    m.place_grid("15068", RED, -1, 11, 4, high_dir="pz")   # center sz=4..6
    m.place_grid("11477", RED, -2, 11, 4, high_dir="pz")
    m.place_grid("11477", RED,  1, 11, 4, high_dir="pz")
    if m.is_free(-3, -2, 11, 13, 5, 7):
        m.place_grid("11477", RED, -3, 11, 5, high_dir="pz")
    if m.is_free(2, 3, 11, 13, 5, 7):
        m.place_grid("11477", RED,  2, 11, 5, high_dir="pz")
    m.fill_layer({(sx, 6): RED for sx in (-2, -1, 0, 1)}, sy0=11, kind="plate", grain="x")
    # sz = 7..11 (under propeller sweep! Keep top sleek at sy = 12..14 for crisp clearance)
    m.place_grid("88930", RED, -2, 12, 7, high_dir="pz")   # sz=7..9
    m.place_grid("88930", RED, -2, 12, 9, high_dir="pz")   # sz=9..11
    for sz in (7, 9):
        if m.is_free(-3, -2, 12, 14, sz, sz + 2):
            m.place_grid("85984", RED, -3, 12, sz, high_dir="px")
        if m.is_free(2, 3, 12, 14, sz, sz + 2):
            m.place_grid("85984", RED,  2, 12, sz, high_dir="nx")
    # Smooth transition up to pylon base (sz = 11..13, sy = 13..15)
    m.place_grid("88930", RED, -2, 13, 11, high_dir="pz")
    m.place_grid("85984", RED, -3, 13, 11, high_dir="px")
    m.place_grid("85984", RED,  2, 13, 11, high_dir="nx")

    # Center wing-root bridge deck (sz = 13..20, sx = -3..3, sy = 14)
    wing_bridge = {}
    for sz in range(13, 20):
        for sx in range(-3, 3):
            if m.is_free(sx, sx + 1, 14, 15, sz, sz + 1):
                wing_bridge[(sx, sz)] = RED
    m.fill_layer(wing_bridge, sy0=14, kind="plate", grain="x")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in range(13, 20)}, sy0=15, kind="tile", grain="z")

    # Rear Fuselage Aerodynamic Dorsal Fairing behind cockpit (sz = 30..42, upper_hw = 2 -> sx = -2..2!)
    for sz in range(30, 34, 2):
        m.place_grid("85984", RED, -2, 13, sz, high_dir="px")
        m.place_grid("85984", RED,  1, 13, sz, high_dir="nx")
        m.fill_layer({(sx, z): RED for sx in (-1, 0) for z in (sz, sz + 1)}, sy0=13, kind="plate", grain="z")
        for z in (sz, sz + 1):
            for sx in (-1, 0):
                if m.is_free(sx, sx + 1, 14, 15, z, z + 1):
                    m.place_grid("3070b", RED, sx, 14, z, high_dir="pz")
    for sz in range(34, 40, 2):
        m.place_grid("15068", RED, -2, 12, sz, high_dir="px")
        m.place_grid("15068", RED,  0, 12, sz, high_dir="nx")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (40, 41)}, sy0=12, kind="plate", grain="x")

    # ========================================================================
    # STEP 5: Cruciform Tail — Vertical Fin, Italian Tricolor Rudder & Elliptical Tailplane
    # ========================================================================
    m.next_step("Impennaggio a croce: deriva tricolore (Verde-Bianco-Rosso) e piano ellittico", "Empennage")

    def fin_z_bounds(sy: int) -> Tuple[int, int]:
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
        if sy < 13 or sz <= 44:
            return RED
        if sz <= 47:
            return GREEN
        if sz <= 50:
            return WHITE
        return RED

    for sy in range(10, 33):
        if sy in (21, 22):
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

    for sy, sz, col in [(13, 41, RED), (16, 42, RED), (19, 43, RED), (23, 44, GREEN), (27, 45, GREEN)]:
        if m.is_free(-1, 1, sy, sy + 3, sz, sz + 2):
            m.place_grid("3039", col, -1, sy, sz, high_dir="pz")
    if m.is_free(-1, 1, 31, 33, 46, 48):
        m.place_grid("15068", GREEN, -1, 31, 46, high_dir="pz")
    if m.is_free(-1, 1, 33, 35, 48, 50):
        m.place_grid("15068", WHITE, -1, 33, 48, high_dir="pz")
    if m.is_free(-1, 1, 33, 35, 50, 52):
        m.place_grid("15068", RED,   -1, 33, 50, high_dir="nz")
    if m.is_free(-1, 1, 31, 33, 52, 54):
        m.place_grid("15068", RED,   -1, 31, 52, high_dir="nz")
    if m.is_free(-1, 1, 8, 10, 47, 49):
        m.place_grid("32803", RED, -1, 8, 47, high_dir="nz")

    # Elliptical Horizontal Stabilizer (span = 22 studs at sy = 21..23)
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
            tp_bot[(sx, sz)] = fin_color(sz, 21) if (-1 <= sx <= 0) else RED
    m.fill_layer(tp_bot, sy0=21, kind="plate", grain="x", stagger=0)

    tp_top_center, tp_top_tiles = {}, {}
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
    # Joins seamlessly at ax = 3 into the 6-stud upper fuselage ABOVE the 8-stud boat chine!
    # ========================================================================
    m.next_step("Ali monoplano da 60 stud (48 cm) con longherone, diedro e bande tricolore", "Wings")

    def wing_color(ax: int, is_surface: bool = True) -> int:
        if not is_surface:
            return RED
        if ax in (23, 24):
            return GREEN
        if ax in (25, 26):
            return WHITE
        return RED

    wing_cols = list(range(-30, -3)) + list(range(3, 30))

    for base_y in (11, 12, 13):
        bot_cells = {}
        for sx in wing_cols:
            ax = -1 - sx if sx < 0 else sx
            if wing_base_y(ax) != base_y:
                continue
            z0, z1 = wing_chord_bounds(ax)
            for sz in range(z0, z1):
                if m.is_free(sx, sx + 1, base_y, base_y + 1, sz, sz + 1):
                    bot_cells[(sx, sz)] = wing_color(ax, is_surface=True)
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

    for sy in (12, 13, 14):
        mid_cells = {}
        for sx in wing_cols:
            ax = -1 - sx if sx < 0 else sx
            by = wing_base_y(ax)
            if sy <= by or sy > 14:
                continue
            z0, z1 = wing_chord_bounds(ax)
            for sz in range(z0, z1):
                if sy == 14 and sz < z0 + 2:
                    continue
                if m.is_free(sx, sx + 1, sy, sy + 1, sz, sz + 1):
                    mid_cells[(sx, sz)] = wing_color(ax, is_surface=(sz == z0 or sz == z1 - 1 or sy == 14))
        m.fill_layer(mid_cells, sy0=sy, kind="plate", grain=("z" if sy % 2 else "x"), stagger=sy % 2)

    # Rounded Leading Edge Curved Slopes
    for side in (-1, 1):
        for ax in range(3, 29):
            sx = (-1 - ax) if side == -1 else ax
            z0, z1 = wing_chord_bounds(ax)
            col = wing_color(ax, is_surface=True)
            if m.is_free(sx, sx + 1, 14, 16, z0, z0 + 2):
                m.place_grid("11477", col, sx, 14, z0, high_dir="pz")

    top_crown_tiles = {}
    top_te_slopes = []
    for sx in wing_cols:
        ax = -1 - sx if sx < 0 else sx
        z0, z1 = wing_chord_bounds(ax)
        col = wing_color(ax, is_surface=True)
        for sz in range(z0 + 2, z1 - 2):
            if m.is_free(sx, sx + 1, 15, 16, sz, sz + 1):
                top_crown_tiles[(sx, sz)] = col
        if m.is_free(sx, sx + 1, 14, 16, z1 - 2, z1):
            top_te_slopes.append((sx, 14, z1 - 2, col))
        else:
            for sz in range(z1 - 2, z1):
                if m.is_free(sx, sx + 1, 15, 16, sz, sz + 1):
                    top_crown_tiles[(sx, sz)] = col

    sub_cap = {(sx, sz): col for (sx, sz), col in top_crown_tiles.items() if m.is_free(sx, sx + 1, 14, 15, sz, sz + 1)}
    m.fill_layer(sub_cap, sy0=14, kind="plate", grain="x")
    m.fill_layer(top_crown_tiles, sy0=15, kind="tile", grain="x")

    for sx, sy, sz, col in top_te_slopes:
        if m.is_free(sx, sx + 1, sy, sy + 2, sz, sz + 2):
            m.place_grid("11477", col, sx, sy, sz, high_dir="nz")

    # ========================================================================
    # STEP 7: Under-Wing Stabilizing Floats (Boat-shaped) & Metallic Struts
    # ========================================================================
    m.next_step("Galleggianti stabilizzatori sub-alari (Rosso/Tan) e montanti metallici", "Wing Floats")

    for side in (-1, 1):
        fx0 = -19 if side == -1 else 17
        m.fill_layer({(sx, sz): TAN for sx in (fx0, fx0 + 1) for sz in range(16, 22)}, sy0=4, kind="plate", grain="z")
        m.fill_layer({(sx, sz): TAN for sx in (fx0, fx0 + 1) for sz in range(15, 23)}, sy0=5, kind="plate", grain="x")
        if m.is_free(fx0, fx0 + 2, 4, 6, 14, 16):
            m.place_grid("32803", TAN, fx0, 4, 14, high_dir="pz")
        if m.is_free(fx0, fx0 + 2, 4, 6, 22, 24):
            m.place_grid("32803", TAN, fx0, 4, 22, high_dir="nz")
        m.fill_layer({(sx, sz): RED for sx in (fx0, fx0 + 1) for sz in range(16, 22)}, sy0=6, kind="plate", grain="z")
        m.place_grid("15068", RED, fx0, 6, 14, high_dir="pz")
        m.place_grid("15068", RED, fx0, 6, 22, high_dir="nz")
        m.fill_layer({(sx, sz): RED for sx in (fx0, fx0 + 1) for sz in (17, 18, 19, 20)}, sy0=7, kind="tile", grain="z")
        for strut_z in (16, 21):
            m.place_grid("3023", LBG, fx0, 7, strut_z, high_dir="pz")
            m.place_grid("3004", LBG, fx0, 8, strut_z, high_dir="pz")
            m.place_grid("3023", DBG, fx0, 11, strut_z, high_dir="pz")

    # ========================================================================
    # STEP 8: Reinforced Forward-Slanted Open-Truss Engine Pylon
    # ========================================================================
    m.next_step("Castello motore (pilone) inclinato in avanti a traliccio aperto", "Engine Pylon")

    for leg_x in (-2, 1):
        m.place_grid("3004",  LBG, leg_x, 15, 13, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 15, 18, high_dir="px")
        m.place_grid("3040b", LBG, leg_x, 15, 11, high_dir="pz")
        m.place_grid("3623",  DBG, leg_x, 18, 12, high_dir="px")
        m.place_grid("3623",  DBG, leg_x, 18, 17, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 19, 12, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 19, 17, high_dir="px")
        m.place_grid("3623",  DBG, leg_x, 22, 11, high_dir="px")
        m.place_grid("3623",  DBG, leg_x, 22, 16, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 23, 11, high_dir="px")
        m.place_grid("3004",  LBG, leg_x, 23, 16, high_dir="px")

    m.fill_layer({(sx, sz): DBG for sx in range(-2, 2) for sz in range(11, 19)}, sy0=26, kind="plate", grain="x")

    # ========================================================================
    # STEP 9: Streamlined Red Engine Nacelle, Brass Side Radiators, Exhausts & Wooden Propeller
    # ========================================================================
    m.next_step("Gondola motore rossa, radiatori laterali in ottone (Pearl Gold), scarichi ed elica", "Engine Nacelle")

    m.fill_layer({(sx, sz): RED for sx in range(-2, 2) for sz in range(11, 22)}, sy0=27, kind="plate", grain="z")
    for sx in (-2, 0):
        if m.is_free(sx, sx + 2, 26, 28, 10, 12):
            m.place_grid("32803", RED, sx, 26, 10, high_dir="pz")
    if m.is_free(-1, 1, 27, 29, 22, 24):
        m.place_grid("32803", RED, -1, 27, 22, high_dir="nz")

    m.fill_layer({(sx, sz): RED for sx in range(-2, 2) for sz in range(11, 22)}, sy0=28, kind="plate", grain="x")
    for sx in (-1, 0):
        m.place_grid("3702", LBG, sx, 29, 11, high_dir="px")
        m.place_grid("3004", RED, sx, 29, 19, high_dir="px")
    for sx in (-2, 1):
        m.place_grid("3008", RED, sx, 29, 11, high_dir="px")
        m.place_grid("3004", RED, sx, 29, 19, high_dir="px")
    m.fill_layer({(sx, 10): DBG for sx in (-1, 0)}, sy0=28, kind="plate", grain="x")
    m.place_grid("3010", RED, -2, 29, 10, high_dir="pz")

    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (21, 22, 23)}, sy0=29, kind="plate", grain="z")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (21, 22)},     sy0=30, kind="plate", grain="x")
    m.fill_layer({(sx, sz): RED for sx in (-1, 0) for sz in (21, 22)},     sy0=31, kind="plate", grain="z")
    m.place_grid("15068", RED, -1, 30, 23, high_dir="nz")
    m.place_grid("15068", RED, -1, 32, 20, high_dir="nz")

    for sz in range(10, 20, 2):
        m.place_grid("15068", RED, -2, 32, sz, high_dir="px")
        m.place_grid("15068", RED,  0, 32, sz, high_dir="nx")

    for side in (-1, 1):
        rx0 = -4 if side == -1 else 2
        m.fill_layer({(sx, sz): DBG for sx in (rx0, rx0 + 1) for sz in range(14, 18)}, sy0=28, kind="plate", grain="x")
        m.fill_layer({(sx, sz): GOLD for sx in (rx0, rx0 + 1) for sz in range(14, 18)}, sy0=29, kind="brick", grain="z")
        for sz in range(14, 18):
            m.place_grid("2412b", GOLD, rx0, 32, sz, high_dir="pz")
        ex_x = -3 if side == -1 else 2
        for sz in (12, 13, 18, 19):
            m.place_grid("3062b", DBG, ex_x, 29, sz, high_dir="pz")

    # Propeller Shaft (Axle 6 tucked inside spinner), Cone Spinner & Wooden 2-Blade Propeller
    m.place_free("3706", BLACK, cx_stud=0.0, cy_plate=30.5, cz_stud=11.5, rot=rot_y_mat(90), custom_shape="axle")
    m.place_free("3943b", LBG,  cx_stud=0.0, cy_plate=30.5, cz_stud=7.8,  rot=rot_x_mat(90), custom_shape="cone_fwd")

    prop_angle = 28.0
    R_prop = mat_mul3(rot_z_mat(prop_angle), rot_x_mat(90))
    m.place_free("3460", BROWN, cx_stud=0.0, cy_plate=30.5, cz_stud=9.5, rot=R_prop, custom_shape="prop_blade")
    rad = math.radians(prop_angle)
    for sign in (-1, 1):
        r_mid = sign * 5.0
        bx = r_mid * math.cos(rad)
        by_plate = 30.5 - (r_mid * 20.0 * math.sin(rad)) / 8.0
        m.place_free("3023", GOLD, cx_stud=bx, cy_plate=by_plate, cz_stud=9.5, rot=R_prop, custom_shape="prop_tip")

    return m


def main():
    import argparse
    from render_4view import render_4view

    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description="Build Macchi M.33 Porco Rosso LEGO model.")
    parser.add_argument("--out-dir", default=os.path.join(root, "versions", "v2"), help="Output directory for versioned artifacts")
    args = parser.parse_args()

    out_dir = args.out_dir
    os.makedirs(out_dir, exist_ok=True)

    model = build_macchi_m33()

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
    w_cm = (max(xs) - min(xs)) * 0.04
    h_cm = (max(ys) - min(ys)) * 0.04
    l_cm = (max(zs) - min(zs)) * 0.04
    print(f"Physical dimensions: {w_cm:.1f} cm wingspan x {l_cm:.1f} cm length x {h_cm:.1f} cm height")

    ldr_path = os.path.join(out_dir, "macchi_m33_porco_rosso.ldr")
    xml_path = os.path.join(out_dir, "macchi_m33_porco_rosso_bricklink.xml")
    csv_path = os.path.join(out_dir, "macchi_m33_porco_rosso_bom.csv")
    json_path = os.path.join(out_dir, "macchi_m33_viewer_data.json")
    png_path = os.path.join(out_dir, "macchi_m33_4view_render.png")

    model.export_ldraw(ldr_path)
    model.export_bricklink_xml(xml_path)
    model.export_bom_csv(csv_path)
    vdata = model.export_viewer_data()
    with open(json_path, "w") as f:
        json.dump(vdata, f)
    render_4view(json_path, png_path)

    print(f"Exported ({len(vdata['bom'])} unique lots): {out_dir}")


if __name__ == "__main__":
    main()
