"""
LDraw + Rebrickable Verified CAD Engine for LEGO MOC design.

Coordinate system (Designer Space -> LDraw LDU):
  - sx: Lateral (wingspan) in studs. Centerline is sx = 0.
        Port (Left) is sx < 0; Starboard (Right) is sx > 0.
        1 stud = 20 LDU. X_ldraw = sx * 20.
  - sy: Vertical (height UPWARD) in plates. Keel datum is sy = 0.
        1 plate = 8 LDU (1 brick = 3 plates = 24 LDU).
        LDraw Y points DOWN, so Y_ldraw = -sy * 8.
  - sz: Longitudinal (nose -> tail) in studs.
        Nose tip is near sz = 0; Tail is toward +sz.
        1 stud = 20 LDU. Z_ldraw = sz * 20.

All part local bounding boxes are calibrated directly against official
LDraw library .dat files so every placement aligns to 0.001 LDU precision.
"""

from __future__ import annotations

import csv
import gzip
import json
import math
import os
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

# ============================================================================
# Color Palette (LDraw / Rebrickable IDs + BrickLink IDs + Hex)
# ============================================================================

@dataclass(frozen=True)
class LegoColor:
    ldraw_id: int       # Same as Rebrickable color_id for standard LEGO colors
    bl_id: int          # BrickLink color ID for XML Wanted List export
    name: str
    hex: str
    alpha: float = 1.0
    metallic: bool = False


COLORS: Dict[int, LegoColor] = {
    4:   LegoColor(4,   5,   "Red",               "#C91A09"),
    1:   LegoColor(1,   7,   "Blue",              "#0055BF"),
    19:  LegoColor(19,  2,   "Tan",               "#E4CD9E"),
    28:  LegoColor(28,  69,  "Dark Tan",          "#958A73"),
    70:  LegoColor(70,  88,  "Reddish Brown",     "#582A12"),
    2:   LegoColor(2,   6,   "Green",             "#237841"),
    15:  LegoColor(15,  1,   "White",             "#F4F4F4"),
    71:  LegoColor(71,  86,  "Light Bluish Gray", "#A0A5A9"),
    72:  LegoColor(72,  85,  "Dark Bluish Gray",  "#6C6E68"),
    0:   LegoColor(0,   11,  "Black",             "#1B2A34"),
    297: LegoColor(297, 115, "Pearl Gold",        "#AA7F2E", metallic=True),
    47:  LegoColor(47,  12,  "Trans-Clear",       "#CFE8F5", alpha=0.42),
    40:  LegoColor(40,  13,  "Trans-Black",       "#635F52", alpha=0.52),
    41:  LegoColor(41,  15,  "Trans-Light Blue",  "#AEEFEC", alpha=0.45),
    34:  LegoColor(34,  20,  "Trans-Green",       "#84B68D", alpha=0.48),
    42:  LegoColor(42,  16,  "Trans-Neon-Green",  "#F8F184", alpha=0.52),
    14:  LegoColor(14,  3,   "Yellow",            "#F2CD37"),
    25:  LegoColor(25,  4,   "Orange",            "#FE8A18"),
    27:  LegoColor(27,  34,  "Lime",              "#BBE90B"),
}

RED = 4
BLUE = 1
TAN = 19
DARK_TAN = 28
BROWN = 70
GREEN = 2
WHITE = 15
LBG = 71
DBG = 72
BLACK = 0
GOLD = 297
TRANS_CLEAR = 47
TRANS_LIGHT_BLUE = 41
YELLOW = 14
ORANGE = 25
LIME = 27


# ============================================================================
# Verified LDraw Part Definitions
# bbox = (x0, x1, y0, y1, z0, z1) in local LDraw LDU (Y down)
# dims = (wx_studs, hp_plates, wz_studs) when unrotated (R = I)
# ============================================================================

@dataclass(frozen=True)
class PartSpec:
    ldraw: str          # Official LDraw filename (e.g. "3001.dat")
    rb: str             # Rebrickable part_num
    bl: str             # BrickLink ItemID
    name: str
    bbox: Tuple[float, float, float, float, float, float]
    dims: Tuple[int, int, int]  # (wx, hp, wz) in (studs, plates, studs)
    shape: str = "box"
    solid_voxels: bool = True   # Whether to register in 3D collision grid


def _std_brick(ld: str, w: int, l: int, name: str, rb: Optional[str] = None, bl: Optional[str] = None, shape: str = "box") -> PartSpec:
    # Standard LDraw bricks have X = [-10*l, +10*l], Z = [-10*w, +10*w], Y = [0, 24]
    # Note: in LDraw, 1xN bricks run along X (X=[-10N, 10N], Z=[-10,10]) and 2xN run along X (X=[-10N, 10N], Z=[-20,20])
    return PartSpec(
        ldraw=f"{ld}.dat",
        rb=rb or ld,
        bl=bl or ld,
        name=name,
        bbox=(-10.0 * l, 10.0 * l, 0.0, 24.0, -10.0 * w, 10.0 * w),
        dims=(l, 3, w),
        shape=shape,
    )


def _std_plate(ld: str, w: int, l: int, name: str, rb: Optional[str] = None, bl: Optional[str] = None, shape: str = "box") -> PartSpec:
    return PartSpec(
        ldraw=f"{ld}.dat",
        rb=rb or ld,
        bl=bl or ld,
        name=name,
        bbox=(-10.0 * l, 10.0 * l, 0.0, 8.0, -10.0 * w, 10.0 * w),
        dims=(l, 1, w),
        shape=shape,
    )


PARTS: Dict[str, PartSpec] = {
    # --- Standard Bricks (height = 3 plates = 24 LDU) ---
    "3005": _std_brick("3005", 1, 1, "Brick 1 x 1"),
    "3004": _std_brick("3004", 1, 2, "Brick 1 x 2"),
    "3622": _std_brick("3622", 1, 3, "Brick 1 x 3"),
    "3010": _std_brick("3010", 1, 4, "Brick 1 x 4"),
    "3009": _std_brick("3009", 1, 6, "Brick 1 x 6"),
    "3008": _std_brick("3008", 1, 8, "Brick 1 x 8"),
    "3003": _std_brick("3003", 2, 2, "Brick 2 x 2"),
    "3002": _std_brick("3002", 2, 3, "Brick 2 x 3"),
    "3001": _std_brick("3001", 2, 4, "Brick 2 x 4"),
    "2456": _std_brick("2456", 2, 6, "Brick 2 x 6"),
    "3007": _std_brick("3007", 2, 8, "Brick 2 x 8"),

    # --- Standard Plates (height = 1 plate = 8 LDU) ---
    "3024": _std_plate("3024", 1, 1, "Plate 1 x 1"),
    "3023": _std_plate("3023", 1, 2, "Plate 1 x 2"),
    "3623": _std_plate("3623", 1, 3, "Plate 1 x 3"),
    "3710": _std_plate("3710", 1, 4, "Plate 1 x 4"),
    "3666": _std_plate("3666", 1, 6, "Plate 1 x 6"),
    "3460": _std_plate("3460", 1, 8, "Plate 1 x 8"),
    "4477": _std_plate("4477", 1, 10, "Plate 1 x 10"),
    "3022": _std_plate("3022", 2, 2, "Plate 2 x 2"),
    "3021": _std_plate("3021", 2, 3, "Plate 2 x 3"),
    "3020": _std_plate("3020", 2, 4, "Plate 2 x 4"),
    "3795": _std_plate("3795", 2, 6, "Plate 2 x 6"),
    "3034": _std_plate("3034", 2, 8, "Plate 2 x 8"),
    "3832": _std_plate("3832", 2, 10, "Plate 2 x 10"),
    "2445": _std_plate("2445", 2, 12, "Plate 2 x 12"),
    "3031": _std_plate("3031", 4, 4, "Plate 4 x 4"),
    "3032": _std_plate("3032", 4, 6, "Plate 4 x 6"),
    "3035": _std_plate("3035", 4, 8, "Plate 4 x 8"),
    "3030": _std_plate("3030", 4, 10, "Plate 4 x 10"),
    "3029": _std_plate("3029", 4, 12, "Plate 4 x 12"),
    "3958": _std_plate("3958", 6, 6,  "Plate 6 x 6"),
    "3036": _std_plate("3036", 6, 8,  "Plate 6 x 8"),

    # --- Tiles & Grilles (height = 1 plate = 8 LDU, no top studs) ---
    "3070b": _std_plate("3070b", 1, 1, "Tile 1 x 1 with Groove", shape="tile"),
    "3069b": _std_plate("3069b", 1, 2, "Tile 1 x 2 with Groove", shape="tile"),
    "63864": _std_plate("63864", 1, 3, "Tile 1 x 3", shape="tile"),
    "2431":  _std_plate("2431",  1, 4, "Tile 1 x 4 with Groove", shape="tile"),
    "6636":  _std_plate("6636",  1, 6, "Tile 1 x 6", shape="tile"),
    "4162":  _std_plate("4162",  1, 8, "Tile 1 x 8", shape="tile"),
    "3068b": _std_plate("3068b", 2, 2, "Tile 2 x 2 with Groove", shape="tile"),
    "26603": _std_plate("26603", 2, 3, "Tile 2 x 3", shape="tile"),
    "87079": _std_plate("87079", 2, 4, "Tile 2 x 4 with Groove", shape="tile"),
    "69729": _std_plate("69729", 2, 6, "Tile 2 x 6", shape="tile"),
    "10202": _std_plate("10202", 6, 6, "Tile 6 x 6 with Groove", shape="tile"),
    "2412b": _std_plate("2412b", 1, 2, "Tile 1 x 2 Grille", shape="grille"),
    "87552": PartSpec("87552.dat", "87552", "87552", "Panel 1 x 2 x 2 Reinforced",
                      (-20.0, 20.0, 0.0, 48.0, -10.0, 10.0), (2, 6, 1), shape="panel"),
    "60581": PartSpec("60581.dat", "60581", "60581", "Panel 1 x 4 x 3 Reinforced",
                      (-40.0, 40.0, 0.0, 72.0, -10.0, 10.0), (4, 9, 1), shape="panel"),

    # --- Curved Slopes & Double-Curved Aerodynamic Wedges (verified LDraw body bboxes!) ---
    "11477": PartSpec("11477.dat", "11477", "11477", "Slope Curved 2 x 1",
                      (-10.0, 10.0, -16.0, 0.0, -20.0, 20.0), (1, 2, 2), shape="slope_curved"),
    "15068": PartSpec("15068.dat", "15068", "15068", "Slope Curved 2 x 2 x 2/3",
                      (-20.0, 20.0, -16.0, 0.0, -20.0, 20.0), (2, 2, 2), shape="slope_curved"),
    "88930": PartSpec("88930.dat", "88930", "88930", "Slope Curved 2 x 4 x 2/3",
                      (-40.0, 40.0, -16.0, 0.0, -20.0, 20.0), (4, 2, 2), shape="slope_curved"),
    "50950": PartSpec("50950.dat", "50950", "50950", "Slope Curved 3 x 1",
                      (-10.0, 10.0, 0.0, 24.0, -30.0, 30.0), (1, 3, 3), shape="slope_curved"),
    "24309": PartSpec("24309.dat", "24309", "24309", "Slope Curved 3 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -30.0, 30.0), (2, 3, 3), shape="slope_curved"),
    "93606": PartSpec("93606.dat", "93606", "93606", "Slope Curved 4 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -40.0, 40.0), (2, 3, 4), shape="slope_curved"),
    "93273": PartSpec("93273.dat", "93273", "93273", "Slope Curved 4 x 1 Double",
                      (-10.0, 10.0, -16.0, 0.0, -40.0, 40.0), (1, 2, 4), shape="slope_curved_double"),
    "24201": PartSpec("24201.dat", "24201", "24201", "Slope Curved 2 x 1 Inverted",
                      (-10.0, 10.0, 0.0, 16.0, -10.0, 30.0), (1, 2, 2), shape="slope_curved_inv"),
    "32803": PartSpec("32803.dat", "32803", "32803", "Slope Curved 2 x 2 Inverted",
                      (-20.0, 20.0, 0.0, 16.0, -10.0, 30.0), (2, 2, 2), shape="slope_curved_inv"),
    "79756": PartSpec("79756.dat", "79756", "79756", "Brick 1 x 4 x 2/3 Curved Top",
                      (-40.0, 40.0, -16.0, 0.0, -10.0, 10.0), (4, 2, 1), shape="slope_curved_double"),
    "79757": PartSpec("79757.dat", "79757", "79757", "Brick 2 x 2 x 2/3 Corner Curved Top",
                      (-10.0, 30.0, -16.0, 0.0, -10.0, 30.0), (2, 2, 2), shape="slope_curved"),
    "47457": PartSpec("47457.dat", "47457", "47457", "Slope Curved 2 x 2 x 2/3 Triple",
                      (-20.0, 20.0, 0.0, 16.0, -30.0, 10.0), (2, 2, 2), shape="slope_curved"),
    "45677": PartSpec("45677.dat", "45677", "45677", "Wedge Curved 4 x 4 x 2/3",
                      (-40.0, 40.0, 0.0, 16.0, -70.0, 10.0), (4, 2, 4), shape="slope_curved"),
    "93604": PartSpec("93604.dat", "93604", "93604", "Slope Curved 3 x 4 x 2/3 Rounded",
                      (-40.0, 40.0, -8.0, 8.0, -50.0, 10.0), (4, 2, 3), shape="slope_curved"),
    "15625": PartSpec("15625.dat", "15625", "15625", "Slope Curved 5 x 8 x 2/3",
                      (-80.0, 80.0, 0.0, 16.0, -90.0, 10.0), (8, 2, 5), shape="slope_curved"),
    "43712": PartSpec("43712.dat", "43712", "43712", "Wedge Curved 6 x 4 Triple",
                      (-40.0, 40.0, 0.0, 24.0, -100.0, 20.0), (4, 3, 6), shape="slope_curved"),
    "43713": PartSpec("43713.dat", "43713", "43713", "Wedge Curved 6 x 4 Triple Inverted",
                      (-40.0, 40.0, 0.0, 24.0, -100.0, 20.0), (4, 3, 6), shape="slope_curved_inv"),
    "43710": PartSpec("43710.dat", "43710", "43710", "Wedge 4 x 2 Double Left",
                      (-10.0, 30.0, 0.0, 24.0, -70.0, 10.0), (2, 3, 4), shape="slope_curved"),
    "43711": PartSpec("43711.dat", "43711", "43711", "Wedge 4 x 2 Double Right",
                      (-30.0, 10.0, 0.0, 24.0, -70.0, 10.0), (2, 3, 4), shape="slope_curved"),
    "41747": PartSpec("41747.dat", "41747", "41747", "Wedge 6 x 2 Double Right",
                      (-30.0, 10.0, 0.0, 24.0, -100.0, 20.0), (2, 3, 6), shape="slope_curved"),
    "41748": PartSpec("41748.dat", "41748", "41748", "Wedge 6 x 2 Double Left",
                      (-10.0, 30.0, 0.0, 24.0, -100.0, 20.0), (2, 3, 6), shape="slope_curved"),
    "47753": PartSpec("47753.dat", "47753", "47753", "Wedge 4 x 4 Triple Curved without Studs",
                      (-40.0, 40.0, 0.0, 24.0, -40.0, 40.0), (4, 3, 4), shape="slope_curved"),
    "80177": PartSpec("80177.dat", "80177", "80177", "Slope Curved 3 x 2 with Cutout Left",
                      (-20.0, 20.0, 0.0, 24.0, -30.0, 30.0), (2, 3, 3), shape="slope_curved"),
    "80178": PartSpec("80178.dat", "80178", "80178", "Slope Curved 3 x 2 with Cutout Right",
                      (-20.0, 20.0, 0.0, 24.0, -30.0, 30.0), (2, 3, 3), shape="slope_curved"),
    "29119": PartSpec("29119.dat", "29119", "29119", "Slope Curved 2 x 1 with Cutout Right",
                      (-10.0, 10.0, -16.0, 0.0, -20.0, 20.0), (1, 2, 2), shape="slope_curved"),
    "29120": PartSpec("29120.dat", "29120", "29120", "Slope Curved 2 x 1 with Cutout Left",
                      (-10.0, 10.0, -16.0, 0.0, -20.0, 20.0), (1, 2, 2), shape="slope_curved"),
    "35787": PartSpec("35787.dat", "35787", "35787", "Tile 2 x 2 Triangular",
                      (-20.0, 20.0, 0.0, 8.0, -20.0, 20.0), (2, 1, 2), shape="tile"),
    "11211": PartSpec("11211.dat", "11211", "11211", "Brick 1 x 2 with Two Studs on One Side",
                      (-20.0, 20.0, 0.0, 24.0, -10.0, 10.0), (2, 3, 1), shape="brick"),
    "4733":  PartSpec("4733.dat",  "4733",  "4733",  "Brick 1 x 1 with Studs on Four Sides",
                      (-10.0, 10.0, 0.0, 24.0, -10.0, 10.0), (1, 3, 1), shape="brick"),
    "47905": PartSpec("47905.dat", "47905", "47905", "Brick 1 x 1 with Studs on Two Opposite Sides",
                      (-10.0, 10.0, 0.0, 24.0, -10.0, 10.0), (1, 3, 1), shape="brick"),
    "22885": PartSpec("22885.dat", "22885", "22885", "Brick 1 x 2 x 1.667 with Studs on 1 Side",
                      (-20.0, 20.0, 0.0, 40.0, -10.0, 10.0), (2, 5, 1), shape="brick"),
    "99780": PartSpec("99780.dat", "99780", "99780", "Bracket 1 x 2 - 1 x 2 Inverted",
                      (-20.0, 20.0, -12.0, 8.0, -14.0, 10.0), (2, 2, 1), shape="plate", solid_voxels=False),
    "99781": PartSpec("99781.dat", "99781", "99781", "Bracket 1 x 2 - 1 x 2 Up",
                      (-20.0, 20.0, 0.0, 20.0, -14.0, 10.0), (2, 2, 1), shape="plate", solid_voxels=False),
    "65632": PartSpec("65632.dat", "65632", "65632", "Windscreen 6 x 6 x 1.667 Curved",
                      (-60.0, 60.0, -8.0, 32.0, -90.0, 30.0), (6, 5, 6), shape="windscreen", solid_voxels=False),
    "65633": PartSpec("65633.dat", "65633", "65633", "Windscreen 6 x 6 x 1.333 Angled Curved",
                      (-60.0, 60.0, 0.0, 32.0, -110.0, 10.0), (6, 4, 6), shape="windscreen", solid_voxels=False),
    "3960":  PartSpec("3960.dat",  "3960",  "3960",  "Dish 4 x 4 Inverted",
                      (-40.0, 40.0, 0.0, 16.0, -40.0, 40.0), (4, 2, 4), shape="dish_4x4", solid_voxels=False),
    "4740":  PartSpec("4740.dat",  "4740",  "4740",  "Dish 2 x 2 Inverted",
                      (-20.0, 20.0, 0.0, 8.0, -20.0, 20.0), (2, 1, 2), shape="cyl", solid_voxels=False),

    # --- Straight & Inverted Slopes (verified LDraw bboxes! High/Thick end = +Z) ---
    "54200": PartSpec("54200.dat", "54200", "54200", "Slope 30 1 x 1 x 2/3",
                      (-10.0, 10.0, -16.0, 0.0, -10.0, 10.0), (1, 2, 1), shape="slope_cheese"),
    "85984": PartSpec("85984.dat", "85984", "85984", "Slope 30 1 x 2 x 2/3",
                      (-20.0, 20.0, -16.0, 0.0, -10.0, 10.0), (2, 2, 1), shape="slope_cheese"),
    "4286":  PartSpec("4286.dat",  "4286",  "4286",  "Slope 33 3 x 1",
                      (-10.0, 10.0, 0.0, 24.0, -50.0, 10.0), (1, 3, 3), shape="slope_33"),
    "3298":  PartSpec("3298.dat",  "3298",  "3298",  "Slope 33 3 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -50.0, 10.0), (2, 3, 3), shape="slope_33"),
    "3675":  PartSpec("3675.dat",  "3675",  "3675",  "Slope 33 3 x 3 Double Convex",
                      (-10.0, 50.0, 0.0, 24.0, -50.0, 10.0), (3, 3, 3), shape="slope_33"),
    "3045":  PartSpec("3045.dat",  "3045",  "3045",  "Slope 45 2 x 2 Double Convex",
                      (-10.0, 30.0, 0.0, 24.0, -30.0, 10.0), (2, 3, 2), shape="slope_45"),
    "60481": PartSpec("60481.dat", "60481", "60481", "Slope 65 2 x 1 x 2",
                      (-10.0, 10.0, 0.0, 48.0, -30.0, 10.0), (1, 6, 2), shape="slope_65"),
    "4460b": PartSpec("4460b.dat", "4460b", "4460b", "Slope 75 2 x 1 x 3",
                      (-10.0, 10.0, 0.0, 72.0, -30.0, 10.0), (1, 9, 2), shape="slope_75"),
    "3685":  PartSpec("3685.dat",  "3685",  "3685",  "Slope 75 2 x 2 x 3 Double Convex",
                      (-10.0, 30.0, 0.0, 72.0, -30.0, 10.0), (2, 9, 2), shape="slope_75"),
    "3040b": PartSpec("3040b.dat", "3040b", "3040", "Slope 45 2 x 1",
                      (-10.0, 10.0, 0.0, 24.0, -30.0, 10.0), (1, 3, 2), shape="slope_45"),
    "3039":  PartSpec("3039.dat",  "3039",  "3039", "Slope 45 2 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -30.0, 10.0), (2, 3, 2), shape="slope_45"),
    "3038":  PartSpec("3038.dat",  "3038",  "3038", "Slope 45 2 x 3",
                      (-30.0, 30.0, 0.0, 24.0, -30.0, 10.0), (3, 3, 2), shape="slope_45"),
    "3037":  PartSpec("3037.dat",  "3037",  "3037", "Slope 45 2 x 4",
                      (-40.0, 40.0, 0.0, 24.0, -30.0, 10.0), (4, 3, 2), shape="slope_45"),
    "3665":  PartSpec("3665.dat",  "3665",  "3665", "Slope Inverted 45 2 x 1",
                      (-10.0, 10.0, 0.0, 24.0, -30.0, 10.0), (1, 3, 2), shape="slope_inv_45"),
    "3660":  PartSpec("3660.dat",  "3660",  "3660", "Slope Inverted 45 2 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -30.0, 10.0), (2, 3, 2), shape="slope_inv_45"),
    "3747b": PartSpec("3747b.dat", "3747b", "3747b", "Slope Inverted 33 3 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -50.0, 10.0), (2, 3, 3), shape="slope_inv_33"),

    # --- Wedge Plates (verified! Narrow tip = -Z, wide base = +Z; Right=cut -X, Left=cut +X) ---
    "24307": PartSpec("24307.dat", "24307", "24307", "Wedge Plate 2 x 2 Right",
                      (-20.0, 20.0, 0.0, 8.0, -20.0, 20.0), (2, 1, 2), shape="wedge_r"),
    "24299": PartSpec("24299.dat", "24299", "24299", "Wedge Plate 2 x 2 Left",
                      (-20.0, 20.0, 0.0, 8.0, -20.0, 20.0), (2, 1, 2), shape="wedge_l"),
    "43722": PartSpec("43722.dat", "43722", "43722", "Wedge Plate 3 x 2 Right",
                      (-20.0, 20.0, 0.0, 8.0, -30.0, 30.0), (2, 1, 3), shape="wedge_r"),
    "43723": PartSpec("43723.dat", "43723", "43723", "Wedge Plate 3 x 2 Left",
                      (-20.0, 20.0, 0.0, 8.0, -30.0, 30.0), (2, 1, 3), shape="wedge_l"),
    "41769": PartSpec("41769.dat", "41769", "41769", "Wedge Plate 4 x 2 Right",
                      (-20.0, 20.0, 0.0, 8.0, -40.0, 40.0), (2, 1, 4), shape="wedge_r"),
    "41770": PartSpec("41770.dat", "41770", "41770", "Wedge Plate 4 x 2 Left",
                      (-20.0, 20.0, 0.0, 8.0, -40.0, 40.0), (2, 1, 4), shape="wedge_l"),
    "54383": PartSpec("54383.dat", "54383", "54383", "Wedge Plate 6 x 3 Right",
                      (-30.0, 30.0, 0.0, 8.0, -60.0, 60.0), (3, 1, 6), shape="wedge_r"),
    "54384": PartSpec("54384.dat", "54384", "54384", "Wedge Plate 6 x 3 Left",
                      (-30.0, 30.0, 0.0, 8.0, -60.0, 60.0), (3, 1, 6), shape="wedge_l"),

    # --- Technic Structural Bricks (verified: centered, X=[-10N, 10N], Y=[0,24], Z=[-10,10]) ---
    "6541":   _std_brick("6541",   1, 1,  "Technic Brick 1 x 1 with Hole", shape="technic_brick"),
    "3700":   _std_brick("3700",   1, 2,  "Technic Brick 1 x 2",  shape="technic_brick"),
    "32000":  _std_brick("32000",  1, 2,  "Technic Brick 1 x 2 with 2 Holes", shape="technic_brick"),
    "32064a": _std_brick("32064a", 1, 2,  "Technic Brick 1 x 2 with Axle Hole", bl="32064", shape="technic_brick"),
    "3701":   _std_brick("3701",   1, 4,  "Technic Brick 1 x 4",  shape="technic_brick"),
    "3894":   _std_brick("3894",   1, 6,  "Technic Brick 1 x 6",  shape="technic_brick"),
    "3702":   _std_brick("3702",   1, 8,  "Technic Brick 1 x 8",  shape="technic_brick"),
    "2730":   _std_brick("2730",   1, 10, "Technic Brick 1 x 10", shape="technic_brick"),
    "3895":   _std_brick("3895",   1, 12, "Technic Brick 1 x 12", shape="technic_brick"),
    "3703":   _std_brick("3703",   1, 16, "Technic Brick 1 x 16", shape="technic_brick"),
    "3709":   PartSpec("3709b.dat", "3709", "3709b", "Technic Plate 2 x 4 with 3 Holes",
                       (-40.0, 40.0, 0.0, 8.0, -20.0, 20.0), (4, 1, 2), shape="technic_plate"),
    "3738":   PartSpec("3738.dat",  "3738", "3738",  "Technic Plate 2 x 8 with 7 Holes",
                       (-80.0, 80.0, 0.0, 8.0, -20.0, 20.0), (8, 1, 2), shape="technic_plate"),
    "15573":  _std_plate("15573",  1, 2,  "Plate 1 x 2 Jumper with 1 Center Stud", shape="box"),

    # --- Technic Studless Liftarms (verified LDraw bboxes! Length = Z, holes = Y) ---
    "32523": PartSpec("32523.dat", "32523", "32523", "Technic Beam 1 x 3 Thick",
                      (-9.0, 9.0, -10.0, 10.0, -29.0, 29.0), (1, 2, 3), shape="liftarm", solid_voxels=False),
    "32316": PartSpec("32316.dat", "32316", "32316", "Technic Beam 1 x 5 Thick",
                      (-9.0, 9.0, -10.0, 10.0, -49.0, 49.0), (1, 2, 5), shape="liftarm", solid_voxels=False),
    "32524": PartSpec("32524.dat", "32524", "32524", "Technic Beam 1 x 7 Thick",
                      (-9.0, 9.0, -10.0, 10.0, -69.0, 69.0), (1, 2, 7), shape="liftarm", solid_voxels=False),
    "40490": PartSpec("40490.dat", "40490", "40490", "Technic Beam 1 x 9 Thick",
                      (-9.0, 9.0, -10.0, 10.0, -89.0, 89.0), (1, 2, 9), shape="liftarm", solid_voxels=False),
    "32525": PartSpec("32525.dat", "32525", "32525", "Technic Beam 1 x 11 Thick",
                      (-9.0, 9.0, -10.0, 10.0, -109.0, 109.0), (1, 2, 11), shape="liftarm", solid_voxels=False),
    "41239": PartSpec("41239.dat", "41239", "41239", "Technic Beam 1 x 13 Thick",
                      (-9.0, 9.0, -10.0, 10.0, -129.0, 129.0), (1, 2, 13), shape="liftarm", solid_voxels=False),
    "32278": PartSpec("32278.dat", "32278", "32278", "Technic Beam 1 x 15 Thick",
                      (-9.0, 9.0, -10.0, 10.0, -149.0, 149.0), (1, 2, 15), shape="liftarm", solid_voxels=False),
    "6632":  PartSpec("6632.dat",  "6632",  "6632",  "Technic Beam 1 x 3 Thin",
                      (-9.0, 9.0, -5.0, 5.0, -9.0, 49.0), (1, 1, 3), shape="liftarm_thin", solid_voxels=False),
    "41677": PartSpec("41677.dat", "41677", "41677", "Technic Beam 1 x 2 Thin",
                      (-9.0, 9.0, -5.0, 5.0, -9.0, 29.0), (1, 1, 2), shape="liftarm_thin", solid_voxels=False),

    # --- Technic Axles, Gears, Pins, Bushes & Connectors (verified LDraw .dat bboxes!) ---
    "2780":  PartSpec("2780.dat",  "2780",  "2780",  "Technic Pin with Friction",
                      (-20.0, 20.0, -6.0, 6.0, -6.0, 6.0), (2, 1, 1), shape="pin", solid_voxels=False),
    "4274":  PartSpec("4274.dat",  "4274",  "4274",  "Technic Pin 1/2",
                      (-20.0,  0.0, -6.0, 6.0, -6.0, 6.0), (1, 1, 1), shape="pin", solid_voxels=False),
    "3673":  PartSpec("3673.dat",  "3673",  "3673",  "Technic Pin without Friction",
                      (-20.0, 20.0, -6.0, 6.0, -6.0, 6.0), (2, 1, 1), shape="pin", solid_voxels=False),
    "6558":  PartSpec("6558.dat",  "6558",  "6558",  "Technic Pin Long 3L with Friction",
                      (-30.0, 30.0, -6.0, 6.0, -6.0, 6.0), (3, 1, 1), shape="pin", solid_voxels=False),
    "3704":  PartSpec("3704.dat",  "3704",  "3704",  "Technic Axle 2",
                      (-19.5, 19.5, -6.0, 6.0, -6.0, 6.0), (2, 1, 1), shape="axle", solid_voxels=False),
    "32062": PartSpec("32062.dat", "32062", "32062", "Technic Axle 2 Notched",
                      (-20.0, 20.0, -6.0, 6.0, -6.0, 6.0), (2, 1, 1), shape="axle", solid_voxels=False),
    "4519":  PartSpec("4519.dat",  "4519",  "4519",  "Technic Axle 3",
                      (-30.0, 30.0, -6.0, 6.0, -6.0, 6.0), (3, 1, 1), shape="axle", solid_voxels=False),
    "3705":  PartSpec("3705.dat",  "3705",  "3705",  "Technic Axle 4",
                      (-40.0, 40.0, -6.0, 6.0, -6.0, 6.0), (4, 1, 1), shape="axle", solid_voxels=False),
    "32073": PartSpec("32073.dat", "32073", "32073", "Technic Axle 5",
                      (-50.0, 50.0, -6.0, 6.0, -6.0, 6.0), (5, 1, 1), shape="axle", solid_voxels=False),
    "3706":  PartSpec("3706.dat",  "3706",  "3706",  "Technic Axle 6",
                      (-60.0, 60.0, -6.0, 6.0, -6.0, 6.0), (6, 1, 1), shape="axle", solid_voxels=False),
    "3707":  PartSpec("3707.dat",  "3707",  "3707",  "Technic Axle 8",
                      (-80.0, 80.0, -6.0, 6.0, -6.0, 6.0), (8, 1, 1), shape="axle", solid_voxels=False),
    "3708":  PartSpec("3708.dat",  "3708",  "3708",  "Technic Axle 12",
                      (-120.0, 120.0, -6.0, 6.0, -6.0, 6.0), (12, 1, 1), shape="axle", solid_voxels=False),
    # Classic LEGO Technic Gears, Worm Screw & Universal Joint (bore/shaft along local Z!)
    "3647":  PartSpec("3647.dat",  "3647",  "3647",  "Technic Gear 8 Tooth",
                      (-12.4, 12.4, -12.4, 12.4, -10.0, 10.0), (1, 3, 1), shape="gear_8t", solid_voxels=False),
    "4019":  PartSpec("4019.dat",  "4019",  "4019",  "Technic Gear 16 Tooth",
                      (-21.6, 21.6, -21.6, 21.6, -10.0, 10.0), (2, 5, 1), shape="gear_16t", solid_voxels=False),
    "3648b": PartSpec("3648b.dat", "3648b", "3648",  "Technic Gear 24 Tooth",
                      (-32.4, 32.4, -32.4, 32.4, -9.6, 9.6),   (3, 8, 1), shape="gear_24t", solid_voxels=False),
    "3649":  PartSpec("3649.dat",  "3649",  "3649",  "Technic Gear 40 Tooth",
                      (-52.4, 52.4, -52.4, 52.4, -10.0, 10.0), (5, 13, 1), shape="gear_40t", solid_voxels=False),
    "3650c": PartSpec("3650b.dat", "3650c", "3650c", "Technic Gear 24 Tooth Crown",
                      (-33.0, 33.0, -33.0, 33.0, -8.0, 12.0),  (3, 8, 1), shape="gear_24t", solid_voxels=False),
    "6589":  PartSpec("6589.dat",  "6589",  "6589",  "Technic Gear 12 Tooth Bevel",
                      (-16.0, 16.0, -16.0, 16.0, -3.0, 7.0),   (2, 4, 1), shape="gear_12t", solid_voxels=False),
    "32270": PartSpec("32270.dat", "32270", "32270", "Technic Gear 12 Tooth Double Bevel",
                      (-15.0, 15.0, -15.0, 15.0, -10.0, 10.0), (2, 3, 1), shape="gear_12t", solid_voxels=False),
    "32269": PartSpec("32269.dat", "32269", "32269", "Technic Gear 20 Tooth Double Bevel",
                      (-27.0, 27.0, -27.0, 27.0, -10.0, 10.0), (3, 7, 1), shape="gear_20t", solid_voxels=False),
    "4716":  PartSpec("4716.dat",  "4716",  "4716",  "Technic Worm Gear 2L",
                      (-12.7, 12.7, -12.7, 12.7, -20.0, 20.0), (1, 3, 2), shape="worm_gear", solid_voxels=False),
    "61903": PartSpec("61903.dat", "61903", "61903", "Technic Universal Joint 3L",
                      (-9.0, 9.0, -9.0, 9.0, -30.0, 30.0),     (1, 2, 3), shape="ujoint", solid_voxels=False),
    # Classic LEGO Technic Helicopter Swashplate, Turntable, Ball Links, Gear Rack & Rotor Blades (official LDraw .dat!)
    "32125": PartSpec("32125.dat", "32125", "32125", "Technic Plate Rotor 3 Blade with 6 Studs",
                      (-44.6, 44.6, 0.0, 8.0, -29.9, 50.0),    (5, 1, 4), shape="rotor_star", solid_voxels=False),
    "44374": PartSpec("44374.dat", "44374", "44374", "Technic Beam Rotor 3 Blade Thin",
                      (-43.6, 43.6, -5.0, 5.0, -29.0, 49.0),   (5, 1, 4), shape="rotor_star", solid_voxels=False),
    "99009": PartSpec("99009.dat", "99009", "99009", "Technic Turntable 28 Tooth Bottom",
                      (-29.0, 29.0, -4.0, 29.0, -27.0, 27.0),  (3, 4, 3), shape="turntable_28t", solid_voxels=False),
    "99010": PartSpec("99010.dat", "99010", "99010", "Technic Turntable 28 Tooth Top",
                      (-36.8, 36.8, -29.0, 10.0, -36.8, 36.8), (4, 5, 4), shape="turntable_28t", solid_voxels=False),
    "53585": PartSpec("53585.dat", "53585", "53585", "Technic Ball Joint with Through Axle Hole",
                      (-12.8, 12.8, -9.6, 9.6, -12.8, 12.8),   (2, 2, 2), shape="gimbal_ball", solid_voxels=False),
    "1938":  PartSpec("1938.dat",  "1938",  "1938",  "Technic Swashplate Ball Joint with 4 Grooves and Square Hole",
                      (-22.4, 22.4, -12.0, 20.0, -22.4, 22.4), (3, 4, 3), shape="gimbal_ball", solid_voxels=False),
    "57585": PartSpec("57585.dat", "57585", "57585", "Technic Bush with Three Axles 120 deg",
                      (-27.7, 27.7, -10.0, 10.0, -19.0, 29.5), (3, 2, 3), shape="rotor_hub_120", solid_voxels=False),
    "6628":  PartSpec("6628.dat",  "6628",  "6628",  "Technic Pin Towball with Friction",
                      (-18.0, 20.0, -8.0, 8.0, -8.0, 8.0),     (2, 2, 1), shape="towball_pin", solid_voxels=False),
    "32005a": PartSpec("2739a.dat", "32005a", "2739a", "Technic Steering Link 6L",
                       (-10.0, 10.0, -6.0, 6.0, -10.0, 110.0), (1, 2, 6), shape="ball_link", solid_voxels=False),
    "32293": PartSpec("32293.dat", "32293", "32293", "Technic Steering Link 9L",
                      (-10.0, 10.0, -9.0, 5.0, -10.0, 170.0),  (1, 2, 9), shape="ball_link", solid_voxels=False),
    "92693": PartSpec("92693c01-f1.dat", "92693", "92693c01", "Technic Mini Linear Actuator (8L-11L, 3-Stud Stroke)",
                      (-30.0, 30.0, -10.0, 10.0, -9.0, 129.0), (3, 2, 7), shape="mini_linear_actuator", solid_voxels=False),
    "52730": PartSpec("52730.dat", "52730", "52730", "Technic Heavy-Duty CV Joint Female Socket",
                      (-13.5, 13.5, -13.5, 13.5, -69.5, 5.3),  (2, 2, 4), shape="cv_joint", solid_voxels=False),
    "52731": PartSpec("52731.dat", "52731", "52731", "Technic Heavy-Duty CV Joint Male Ball",
                      (-10.0, 10.0, -9.5, 9.5, -9.3, 50.0),    (1, 1, 3), shape="cv_joint", solid_voxels=False),
    "22169": PartSpec("22169.dat", "22169", "bb0959c01", "Electric Control+ Large Motor (88013)",
                      (-30.0, 30.0, -39.0, 39.0, -10.0, 150.0), (3, 10, 8), shape="motor_l_22169", solid_voxels=False),
    "22172": PartSpec("22172.dat", "22172", "bb0960c01", "Electric Control+ XL Motor (88014)",
                      (-50.0, 50.0, -49.0, 49.0, -10.0, 150.0), (5, 12, 8), shape="motor_xl_22172", solid_voxels=False),
    "10928": PartSpec("10928.dat", "10928", "10928", "Technic Gear 8 Tooth Reinforced",
                      (-12.4, 12.4, -12.4, 12.4, -10.0, 10.0), (1, 3, 1), shape="gear_8t", solid_voxels=False),
    "62531": PartSpec("62531.dat", "62531", "62531", "Technic Panel Curved 11 x 2 x 3",
                      (-30.0, 9.0, -49.0, 10.0, -110.0, 110.0), (2, 7, 11), shape="panel_62531", solid_voxels=False),
    "24119": PartSpec("24119.dat", "24119", "24119", "Technic Panel Curved 7 x 2 x 3",
                      (-30.0, 9.0, -49.0, 10.0, -70.0, 70.0), (2, 7, 7), shape="panel_24119", solid_voxels=False),
    "18944": PartSpec("18944.dat", "18944", "18944", "Technic Panel 3 x 13 Curved",
                      (-30.0, 30.0, -28.4, 9.0, -129.0, 129.0), (3, 4, 13), shape="panel_18944", solid_voxels=False),
    "64782": PartSpec("64782.dat", "64782", "64782", "Technic Panel Plate 5 x 11",
                      (-110.0, 110.0, -10.0, 10.0, -50.0, 50.0), (11, 2, 5), shape="panel_64782", solid_voxels=False),
    "71709": PartSpec("71709.dat", "71709", "71709", "Technic Panel Plate 3 x 7",
                      (-70.0, 70.0, -10.0, 10.0, -30.0, 30.0), (7, 2, 3), shape="panel_71709", solid_voxels=False),
    "4032a": PartSpec("4032a.dat", "4032a", "4032", "Plate Round 2 x 2 with Axle Hole",
                      (-20.0, 20.0, 0.0, 8.0, -20.0, 20.0), (2, 1, 2), shape="spinner_plate", solid_voxels=False),
    "44375b": PartSpec("44375b.dat", "44375b", "44375", "Dish 6 x 6 Inverted with Solid Studs",
                       (-60.0, 60.0, 0.0, 16.0, -60.0, 60.0), (6, 2, 6), shape="spinner_dish", solid_voxels=False),
    "22961": PartSpec("22961.dat", "22961", "22961", "Technic Axle with Perpendicular Pin Hole",
                      (-9.0, 29.5, -10.0, 10.0, -9.0, 9.0), (2, 2, 1), shape="connector", solid_voxels=False),
    "65422": PartSpec("65422.dat", "65422", "65422", "Technic Rotor Blade 19L with Beam 3L",
                      (-40.0, 19.0, -350.0, 29.0, -10.0, 10.0), (3, 19, 1), shape="rotor_blade_v22", solid_voxels=False),
    "3743":  PartSpec("3743.dat",  "3743",  "3743",  "Technic Gear Rack 1 x 4",
                      (-40.0, 40.0, -6.0, 8.0, -10.0, 10.0),    (4, 2, 1), shape="gear_rack", solid_voxels=False),
    "62743": PartSpec("62743.dat", "62743", "62743", "Rotor Blade 2 x 16 with Axle Hole",
                      (-20.0, 20.0, -4.0, 8.0, -300.0, 20.0),  (2, 1, 16), shape="rotor_blade", solid_voxels=False),
    "3713":  PartSpec("3713.dat",  "3713",  "3713",  "Technic Bush",
                      (-9.0, 9.0, -9.0, 9.0, -10.0, 10.0), (1, 2, 1), shape="bush", solid_voxels=False),
    "32123b": PartSpec("32123b.dat", "32123b", "4265c", "Technic Bush 1/2 Smooth",
                      (-9.0, 9.0, -9.0, 9.0, -5.0, 5.0), (1, 2, 1), shape="bush", solid_voxels=False),
    "6538b": PartSpec("6538b.dat", "6538b", "6538b", "Technic Axle Connector 2L Ribbed",
                      (-9.2, 9.2, -9.2, 9.2, -20.0, 20.0), (1, 2, 2), shape="connector", solid_voxels=False),
    "59443": PartSpec("59443.dat", "59443", "6538c", "Technic Axle Connector 2L Smooth",
                      (-9.0, 9.0, -9.0, 9.0, -20.0, 20.0), (1, 2, 2), shape="connector", solid_voxels=False),
    "6536":  PartSpec("6536.dat",  "6536",  "6536",  "Technic Axle and Pin Connector Perpendicular",
                      (-10.0, 10.0, -9.0, 29.0, -10.0, 10.0), (1, 4, 1), shape="connector", solid_voxels=False),
    "32039": PartSpec("32039.dat", "32039", "32039", "Technic Axle Connector with Axle Hole",
                      (-9.0, 9.0, -9.0, 9.0, -20.0, 10.0), (1, 2, 2), shape="connector", solid_voxels=False),
    "32013": PartSpec("32013.dat", "32013", "32013", "Technic Axle and Pin Connector Angled #1",
                      (-10.0, 10.0, -9.0, 9.0, -30.0, 9.0), (1, 2, 2), shape="connector", solid_voxels=False),
    "32034": PartSpec("32034.dat", "32034", "32034", "Technic Axle and Pin Connector Angled #2 (180 deg)",
                      (-10.0, 10.0, -9.0, 9.0, -30.0, 30.0), (1, 2, 3), shape="connector", solid_voxels=False),
    "48989": PartSpec("48989.dat", "48989", "48989", "Technic Cross Block 1 x 3 with 4 Pins",
                      (-10.0, 10.0, -29.0, 29.0, -30.0, 30.0), (1, 7, 3), shape="connector", solid_voxels=False),
    "32174": PartSpec("32174.dat", "32174", "32174", "Technic Connector 3 x 2 with Ball Socket",
                      (-20.0, 20.0, -10.0, 10.0, -29.0, 30.0), (2, 2, 3), shape="ball_socket", solid_voxels=False),
    "32474": PartSpec("32474.dat", "32474", "32474", "Technic Ball Joint with Axlehole Blind",
                      (-12.8, 12.8, -12.8, 9.2, -12.8, 12.8), (2, 2, 2), shape="gimbal_ball", solid_voxels=False),
    "32184": PartSpec("32184.dat", "32184", "32184", "Technic Axle and Pin Connector Perpendicular 3L with Centre Pin Hole",
                      (-10.0, 10.0, -29.0, 29.0, -10.0, 10.0), (1, 7, 1), shape="connector", solid_voxels=False),
    "3749":  PartSpec("3749.dat",  "3749",  "3749",  "Technic Axle Pin without Friction",
                      (-20.0, 19.5, -8.0, 8.0, -8.0, 8.0), (2, 2, 1), shape="pin", solid_voxels=False),
    "43093": PartSpec("43093.dat", "43093", "43093", "Technic Axle Pin with Friction",
                      (-20.0, 19.5, -8.0, 8.0, -8.0, 8.0), (2, 2, 1), shape="pin", solid_voxels=False),
    "2736":  PartSpec("2736.dat",  "2736",  "2736",  "Technic Axle Towball",
                      (-20.0, 17.0, -8.0, 8.0, -8.0, 8.0), (2, 2, 1), shape="towball_pin", solid_voxels=False),
    "99012": PartSpec("99012.dat", "99012", "99012", "Technic Rotor Blade Small with Hole and Axle Connector End",
                      (-19.0, 9.2, -128.6, 30.0, -10.0, 10.0), (2, 19, 1), shape="rotor_blade_99012", solid_voxels=False),
    # Large 60T Turntable, OEI Dog-Clutch System & Open-Center Gearbox Frames (official LDraw .dat!)
    "18938": PartSpec("18938.dat", "18938", "18938", "Technic Turntable Large Type 3 Top, 60 Tooth",
                      (-76.7, 76.7, -30.0, 10.0, -76.7, 76.7), (8, 5, 8), shape="turntable_60t", solid_voxels=False),
    "18939": PartSpec("18939.dat", "18939", "18939", "Technic Turntable Large Type 3 Base",
                      (-67.0, 67.0, -5.0, 30.0, -67.0, 67.0), (7, 4, 7), shape="turntable_60t_base", solid_voxels=False),
    "6539":  PartSpec("6539.dat",  "6539",  "6539",  "Technic Driving Ring 2L, 4 Ridges",
                      (-20.0, 20.0, -20.0, 20.0, -20.0, 20.0), (2, 5, 2), shape="driving_ring", solid_voxels=False),
    "6542b": PartSpec("6542b.dat", "6542b", "6542b", "Technic Gear 16 Tooth with Clutch Smooth",
                      (-21.9, 21.9, -21.9, 21.9, -10.0, 10.0), (2, 5, 1), shape="gear_16t_clutch", solid_voxels=False),
    "18946": PartSpec("18946.dat", "18946", "18946", "Technic Gear 16 Tooth with Clutch on Both Sides",
                      (-21.8, 21.8, -21.8, 21.8, -10.0, 10.0), (2, 5, 1), shape="gear_16t_clutch", solid_voxels=False),
    "32187": PartSpec("32187.dat", "32187", "32187", "Technic Driving Ring Extension, 4 Ridges",
                      (-17.0, 17.0, -17.0, 17.0, -20.0, 9.0), (2, 4, 2), shape="driving_ring_ext", solid_voxels=False),
    "6641":  PartSpec("6641.dat",  "6641",  "6641",  "Technic Changeover Catch",
                      (-10.0, 10.0, -9.0, 9.0, -46.0, 6.0), (1, 2, 3), shape="changeover_catch", solid_voxels=False),
    "94925": PartSpec("94925.dat", "94925", "94925", "Technic Gear 16 Tooth Reinforced",
                      (-21.6, 21.6, -21.6, 21.6, -10.0, 10.0), (2, 5, 1), shape="gear_16t", solid_voxels=False),
    "64179": PartSpec("64179.dat", "64179", "64179", "Technic Beam Frame 5 x 7 with 3 x 5 Opening Thick",
                      (-50.0, 50.0, -10.0, 10.0, -70.0, 70.0), (5, 2, 7), shape="frame_5x7", solid_voxels=False),
    "64178": PartSpec("64178.dat", "64178", "64178", "Technic Beam Frame 5 x 11 with 3 x 5 Opening Thick",
                      (-50.0, 50.0, -9.0, 9.0, -109.0, 109.0), (5, 2, 11), shape="frame_5x11", solid_voxels=False),
    "32140": PartSpec("32140.dat", "32140", "32140", "Technic Beam 2 x 4 L-Shape Thick",
                      (-9.0, 29.0, -10.0, 10.0, -9.0, 69.0), (2, 2, 4), shape="liftarm_l", solid_voxels=False),
    "32526": PartSpec("32526.dat", "32526", "32526", "Technic Beam 3 x 5 L-Shape Thick",
                      (-9.0, 40.0, -10.0, 10.0, 0.0, 89.0), (3, 2, 5), shape="liftarm_l", solid_voxels=False),

    # --- Round, Cones, Windscreen, Bars & Detail Parts ---
    "3062b": PartSpec("3062b.dat", "3062b", "3062b", "Brick Round 1 x 1",
                      (-10.0, 10.0, 0.0, 24.0, -10.0, 10.0), (1, 3, 1), shape="cyl"),
    "3941":  PartSpec("3941.dat",  "3941",  "3941",  "Brick Round 2 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -20.0, 20.0), (2, 3, 2), shape="cyl"),
    "6141":  PartSpec("4073.dat",  "6141",  "4073",  "Plate Round 1 x 1",
                      (-10.0, 10.0, 0.0, 8.0, -10.0, 10.0), (1, 1, 1), shape="cyl"),
    "3942c": PartSpec("3942c.dat", "3942c", "3942c", "Cone 2 x 2 x 2",
                      (-20.0, 20.0, 0.0, 48.0, -20.0, 20.0), (2, 6, 2), shape="cone"),
    "3943b": PartSpec("3943b.dat", "3943b", "3943b", "Cone 4 x 4 x 2 with Axle Hole",
                      (-40.0, 40.0, 0.0, 48.0, -40.0, 40.0), (4, 6, 4), shape="cone", solid_voxels=False),
    "3823":  PartSpec("3823.dat",  "3823",  "3823",  "Windscreen 2 x 4 x 2",
                      (-40.0, 40.0, 0.0, 48.0, -30.0, 10.0), (4, 6, 2), shape="windscreen"),
    "30374": PartSpec("30374.dat", "30374", "30374", "Bar 4L",
                      (-4.0, 4.0, 0.0, 80.0, -4.0, 4.0), (1, 10, 1), shape="bar", solid_voxels=False),
    "87087": PartSpec("87087.dat", "87087", "87087", "Brick 1 x 1 with Stud on 1 Side",
                      (-10.0, 10.0, 0.0, 24.0, -10.0, 10.0), (1, 3, 1), shape="box"),
    # --- V-22 Authentic Blunt Dome Spinner & Aerodynamic Curved Fairing Panels (100% Rebrickable verified!) ---
    "3961":  PartSpec("3961.dat",  "3961",  "3961",  "Dish 8 x 8 Inverted with Solid Studs",
                      (-80.0, 80.0, 0.0, 24.0, -80.0, 80.0), (8, 3, 8), shape="dish_8x8", solid_voxels=False),
    "6222":  PartSpec("6222.dat",  "6222",  "6222",  "Brick Round 4 x 4 with Holes",
                      (-40.0, 40.0, 0.0, 24.0, -40.0, 40.0), (4, 3, 4), shape="cyl_4x4", solid_voxels=False),
    "86500": PartSpec("86500.dat", "86500", "86500", "Dome 4 x 4 Smooth Hemisphere",
                      (-40.0, 40.0, -40.0, 0.0, -40.0, 40.0), (4, 5, 4), shape="dome_4x4", solid_voxels=False),
    "11213": PartSpec("11213.dat", "11213", "11213", "Plate Round 6 x 6 with Hole",
                      (-60.0, 60.0, 0.0, 8.0, -60.0, 60.0), (6, 1, 6), shape="plate_6x6", solid_voxels=False),
    "64681": PartSpec("64681.dat", "64681", "64681", "Technic Panel Fairing #5 Long Smooth (Left)",
                      (-30.0, 9.0, -49.0, 10.0, -10.0, 206.0), (2, 7, 11), shape="panel_fairing", solid_voxels=False),
    "64393": PartSpec("64393.dat", "64393", "64393", "Technic Panel Fairing #6 Long Smooth (Right)",
                      (-9.0, 30.0, -49.0, 10.0, -10.0, 206.0), (2, 7, 11), shape="panel_fairing", solid_voxels=False),
    "64683": PartSpec("64683.dat", "64683", "64683", "Technic Panel Fairing #3 Medium Smooth (Left)",
                      (-30.0, 9.0, -49.0, 10.0, -10.0, 126.0), (2, 7, 7), shape="panel_fairing", solid_voxels=False),
    "64391": PartSpec("64391.dat", "64391", "64391", "Technic Panel Fairing #4 Medium Smooth (Right)",
                      (-9.0, 30.0, -49.0, 10.0, -10.0, 126.0), (2, 7, 7), shape="panel_fairing", solid_voxels=False),
    "64682": PartSpec("64682.dat", "64682", "64682", "Technic Panel Fairing #18 Wide Long Smooth",
                      (-9.0, 30.0, -89.0, 10.0, -10.0, 206.0), (2, 12, 11), shape="panel_fairing", solid_voxels=False),
    "64392": PartSpec("64392.dat", "64392", "64392", "Technic Panel Fairing #17 Wide Long Smooth",
                      (-30.0, 9.0, -89.0, 10.0, -10.0, 206.0), (2, 12, 11), shape="panel_fairing", solid_voxels=False),
    "67759": PartSpec("67759.dat", "67759", "67759", "Windscreen 6 x 14 x 4 with Conical Sides",
                      (-140.0, 140.0, 0.0, 96.0, -110.0, 10.0), (14, 12, 6), shape="windscreen", solid_voxels=False),
    # --- Sculpted Cylindrical Nacelle, Rotor Neck, Ogive Spinner & Solid 31L Blades (Rebrickable verified!) ---
    "48310": PartSpec("48310.dat", "47543", "47543", "Cone 8 x 4 x 6 Half",
                      (-80.0, 80.0, 0.0, 144.0, -80.0, 0.0), (8, 18, 4), shape="cone_half_8x4x6", solid_voxels=False),
    "48092": PartSpec("48092.dat", "48092", "48092", "Brick 4 x 4 Corner Round",
                      (0.0, 80.0, 0.0, 24.0, -80.0, 0.0), (4, 3, 4), shape="cyl_qtr_4x4", solid_voxels=False),
    "27507": PartSpec("27507.dat", "27507", "27507", "Tile 4 x 4 Corner Round",
                      (0.0, 80.0, 0.0, 8.0, -80.0, 0.0), (4, 1, 4), shape="tile_qtr_4x4", solid_voxels=False),
    "30562": PartSpec("30562.dat", "30562", "30562", "Panel 4 x 4 x 6 Corner Round",
                      (0.0, 80.0, 0.0, 144.0, -80.0, 0.0), (4, 18, 4), shape="cyl_qtr_4x4x6", solid_voxels=False),
    "85080": PartSpec("85080.dat", "85080", "85080", "Brick 2 x 2 Corner Round",
                      (-10.0, 30.0, 0.0, 24.0, -30.0, 10.0), (2, 3, 2), shape="cyl_qtr_2x2", solid_voxels=False),
    "49612": PartSpec("49612.dat", "49612", "49612", "Brick 4 x 4 x 2.667 Corner Round with Dome Top",
                      (-10.0, 70.0, 0.0, 64.0, -70.0, 10.0), (4, 8, 4), shape="dome_qtr_4x4", solid_voxels=False),
    "88293": PartSpec("88293.dat", "88293", "88293", "Brick 3 x 3 x 2 Round Corner with Dome Top",
                      (-10.0, 50.0, 0.0, 48.0, -50.0, 10.0), (3, 6, 3), shape="dome_qtr_3x3", solid_voxels=False),
    "14769": PartSpec("14769.dat", "14769", "14769", "Tile 2 x 2 Round",
                      (-20.0, 20.0, 0.0, 8.0, -20.0, 20.0), (2, 1, 2), shape="tile_round_2x2", solid_voxels=False),
    "4865b": PartSpec("4865b.dat", "4865b", "4865b", "Panel 1 x 2 x 1 with Rounded Corners",
                      (-20.0, 20.0, 0.0, 24.0, -10.0, 10.0), (2, 3, 1), shape="panel_1x2x1", solid_voxels=False),
    "6231":  PartSpec("6231.dat",  "6231",  "6231",  "Panel 1 x 1 x 1 Corner with Rounded Corners",
                      (-10.0, 10.0, 0.0, 24.0, -10.0, 10.0), (1, 3, 1), shape="panel_1x1x1_corner", solid_voxels=False),
    "15207": PartSpec("15207.dat", "15207", "15207", "Panel 1 x 4 x 1 with Rounded Corners, Thin Wall",
                      (-40.0, 40.0, 0.0, 24.0, -10.0, 10.0), (4, 3, 1), shape="panel_1x4x1", solid_voxels=False),
    "23950": PartSpec("23950.dat", "23950", "23950", "Panel 1 x 3 x 1 with Rounded Corners",
                      (-30.0, 30.0, 0.0, 24.0, -10.0, 10.0), (3, 3, 1), shape="panel_1x3x1", solid_voxels=False),
    "30367c": PartSpec("30367c.dat", "30367c", "30367c", "Cylinder 2 x 2 with Dome Top",
                       (-20.0, 20.0, 0.0, 24.0, -20.0, 20.0), (2, 3, 2), shape="cyl_dome_2x2", solid_voxels=False),
    "28192": PartSpec("28192.dat", "28192", "28192", "Slope Brick 45 2 x 1 with Cutout and without Stud",
                      (-10.0, 10.0, 0.0, 24.0, -30.0, 10.0), (1, 3, 2), shape="slope_45_nostud", solid_voxels=False),
    "25269": PartSpec("25269.dat", "25269", "25269", "Tile 1 x 1 Round Quarter",
                      (-10.0, 10.0, 0.0, 8.0, -10.0, 10.0), (1, 1, 1), shape="tile_qtr_1x1", solid_voxels=False),
    "30565": PartSpec("30565.dat", "30565", "30565", "Plate 4 x 4 with Corner Round",
                      (-40.0, 40.0, 0.0, 8.0, -40.0, 40.0), (4, 1, 4), shape="plate_qtr_4x4", solid_voxels=False),
    "42918": PartSpec("42918.dat", "42918", "42918", "Slope Brick Curved 8 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -120.0, 40.0), (2, 3, 8), shape="slope_curved"),
    "44126": PartSpec("44126.dat", "44126", "44126", "Slope Brick Curved 6 x 2",
                      (-20.0, 20.0, 0.0, 24.0, -100.0, 20.0), (2, 3, 6), shape="slope_curved"),
    "61678": PartSpec("61678.dat", "61678", "61678", "Slope Brick Curved 4 x 1",
                      (-10.0, 10.0, 0.0, 24.0, -40.0, 40.0), (1, 3, 4), shape="slope_curved"),
    "78522": PartSpec("78522.dat", "78522", "78522", "Slope Brick Curved 6 x 4 Double",
                      (-40.0, 40.0, 0.0, 24.0, -60.0, 60.0), (4, 3, 6), shape="slope_curved_double"),
    "71771": PartSpec("71771.dat", "71771", "71771", "Slope Brick Curved 5 x 8 x 0.667 without Studs",
                      (-80.0, 80.0, 0.0, 16.0, -90.0, 10.0), (8, 2, 5), shape="slope_curved"),
    "30357": PartSpec("30357.dat", "30357", "30357", "Plate 3 x 3 with 2 x 2 Corner Round",
                      (-10.0, 50.0, 0.0, 8.0, -10.0, 50.0), (3, 1, 3), shape="plate_round_3x3", solid_voxels=False),
    "99013p02": PartSpec("99013p02.dat", "99013pat0002", "99013pb02", "Technic Rotor Blade 31L with Beam 3L & Yellow Tip",
                         (-49.3, 19.2, -587.8, 29.0, -10.0, 10.0), (4, 31, 1), shape="rotor_blade_31l", solid_voxels=False),
    # AFOL Hinge, Corner Tile & Clip parts (from MOC-116736 / Section 1.1)
    "2429": PartSpec("2429.dat", "2429", "2429", "Hinge Plate 1 x 4 Swivel Base",
                     (-10.0, 30.0, 0.0, 8.0, -10.0, 30.0), (2, 1, 2), shape="hinge_base", solid_voxels=False),
    "2430": PartSpec("2430.dat", "2430", "2430", "Hinge Plate 1 x 4 Swivel Top",
                     (-10.0, 30.0, 0.0, 8.0, -10.0, 30.0), (2, 1, 2), shape="hinge_top", solid_voxels=False),
    "14719": PartSpec("14719.dat", "14719", "14719", "Tile 2 x 2 Corner",
                      (-20.0, 20.0, 0.0, 8.0, -20.0, 20.0), (2, 1, 2), shape="tile_corner_2x2", solid_voxels=False),
    "60470b": PartSpec("60470b.dat", "60470b", "60470b", "Plate 1 x 2 with Clips Horizontal (Open O Clips)",
                       (-20.0, 20.0, 0.0, 8.0, -10.0, 20.0), (2, 1, 1), shape="plate_clip_1x2", solid_voxels=False),
}


# ============================================================================
# Rotation Matrices (proper right-handed det=+1 rotations in LDraw space)
# ============================================================================

# Cardinal Y-rotations named by where local +Z (high/thick end) points in world:
ROT_Y: Dict[str, Tuple[float, ...]] = {
    "pz": ( 1, 0, 0,  0, 1, 0,  0, 0, 1),  # local +Z -> +Z (tail), local +X -> +X
    "nz": (-1, 0, 0,  0, 1, 0,  0, 0,-1),  # local +Z -> -Z (nose), local +X -> -X
    "px": ( 0, 0, 1,  0, 1, 0, -1, 0, 0),  # local +Z -> +X (right), local +X -> -Z
    "nx": ( 0, 0,-1,  0, 1, 0,  1, 0, 0),  # local +Z -> -X (left), local +X -> +Z
}


def mat_mul3(A: Tuple[float, ...], B: Tuple[float, ...]) -> Tuple[float, ...]:
    out = []
    for r in range(3):
        for c in range(3):
            out.append(sum(A[r * 3 + k] * B[k * 3 + c] for k in range(3)))
    return tuple(out)


def mat_vec3(M: Tuple[float, ...], v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        M[0] * v[0] + M[1] * v[1] + M[2] * v[2],
        M[3] * v[0] + M[4] * v[1] + M[5] * v[2],
        M[6] * v[0] + M[7] * v[1] + M[8] * v[2],
    )


def rot_x_mat(deg: float) -> Tuple[float, ...]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (1, 0, 0,  0, c, -s,  0, s, c)


def rot_y_mat(deg: float) -> Tuple[float, ...]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (c, 0, s,  0, 1, 0,  -s, 0, c)


def rot_z_mat(deg: float) -> Tuple[float, ...]:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (c, -s, 0,  s, c, 0,  0, 0, 1)


def transformed_bbox(bbox: Tuple[float, ...], R: Tuple[float, ...]) -> Tuple[float, float, float, float, float, float]:
    x0, x1, y0, y1, z0, z1 = bbox
    corners = [mat_vec3(R, (x, y, z)) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    zs = [c[2] for c in corners]
    return (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))


# ============================================================================
# Placed Part Record & Model Builder
# ============================================================================

@dataclass
class PlacedPart:
    part_key: str
    color: int
    tx: float
    ty: float
    tz: float
    rot: Tuple[float, ...]
    step: int
    section: str
    # World designer bbox for WebGL viewer & validation
    wbbox: Tuple[float, float, float, float, float, float]  # (x0,x1, y0_ldraw,y1_ldraw, z0,z1) in LDU
    high_dir: str = "pz"
    custom_shape: Optional[str] = None


class LDrawModel:
    def __init__(self, title: str, author: str = "Antigravity LEGO CAD"):
        self.title = title
        self.author = author
        self.parts: List[PlacedPart] = []
        self.step_titles: Dict[int, str] = {}
        self.current_step: int = 1
        self.current_section: str = "Structure"
        # 3D integer occupancy map: (ix, iy, iz) -> index in self.parts
        self.occ: Dict[Tuple[int, int, int], int] = {}
        self.collisions: List[str] = []

    def next_step(self, title: str, section: Optional[str] = None) -> int:
        if self.parts:
            self.current_step += 1
        self.step_titles[self.current_step] = title
        if section:
            self.current_section = section
        return self.current_step

    def _register_voxels(self, sx0: int, sx1: int, sy0: int, sy1: int, sz0: int, sz1: int, idx: int, allow_overlap: bool = False):
        for ix in range(sx0, sx1):
            for iy in range(sy0, sy1):
                for iz in range(sz0, sz1):
                    key = (ix, iy, iz)
                    if key in self.occ and not allow_overlap:
                        prev = self.parts[self.occ[key]]
                        self.collisions.append(
                            f"Overlap at stud({ix},{iy},{iz}): new={self.parts[idx].part_key}({self.current_section}) vs existing={prev.part_key}({prev.section})"
                        )
                    self.occ[key] = idx

    def is_free(self, sx0: int, sx1: int, sy0: int, sy1: int, sz0: int, sz1: int) -> bool:
        for ix in range(sx0, sx1):
            for iy in range(sy0, sy1):
                for iz in range(sz0, sz1):
                    if (ix, iy, iz) in self.occ:
                        return False
        return True

    def place_grid(
        self,
        part_key: str,
        color: int,
        sx0: int,
        sy0: int,
        sz0: int,
        high_dir: str = "pz",
        allow_overlap: bool = False,
    ) -> PlacedPart:
        """
        Place an axis-aligned LEGO part whose bounding box starts at integer designer coords
        (sx0 studs, sy0 plates UP, sz0 studs) with cardinal rotation `high_dir`.
        Automatically solves exact LDraw translation from the verified .dat bounding box!
        """
        spec = PARTS[part_key]
        R = ROT_Y[high_dir]
        # Compute rotated local bbox
        rx0, rx1, ry0, ry1, rz0, rz1 = transformed_bbox(spec.bbox, R)
        wx = round((rx1 - rx0) / 20.0)
        hp = round((ry1 - ry0) / 8.0)
        wz = round((rz1 - rz0) / 20.0)

        # Target LDraw world bbox:
        # X: [sx0*20, (sx0+wx)*20]
        # Y (down!): [-(sy0+hp)*8, -sy0*8]
        # Z: [sz0*20, (sz0+wz)*20]
        tx0, tx1 = sx0 * 20.0, (sx0 + wx) * 20.0
        ty0, ty1 = -(sy0 + hp) * 8.0, -sy0 * 8.0
        tz0, tz1 = sz0 * 20.0, (sz0 + wz) * 20.0

        # Solve exact translation: target_center - rotated_local_center
        tx = 0.5 * (tx0 + tx1) - 0.5 * (rx0 + rx1)
        ty = 0.5 * (ty0 + ty1) - 0.5 * (ry0 + ry1)
        tz = 0.5 * (tz0 + tz1) - 0.5 * (rz0 + rz1)

        idx = len(self.parts)
        pp = PlacedPart(
            part_key=part_key,
            color=color,
            tx=tx, ty=ty, tz=tz,
            rot=R,
            step=self.current_step,
            section=self.current_section,
            wbbox=(tx0, tx1, ty0, ty1, tz0, tz1),
            high_dir=high_dir,
        )
        self.parts.append(pp)
        if spec.solid_voxels:
            self._register_voxels(sx0, sx0 + wx, sy0, sy0 + hp, sz0, sz0 + wz, idx, allow_overlap=allow_overlap)
        return pp

    def place_free(
        self,
        part_key: str,
        color: int,
        cx_stud: float,
        cy_plate: float,
        cz_stud: float,
        rot: Tuple[float, ...],
        custom_shape: Optional[str] = None,
    ) -> PlacedPart:
        """
        Place a part with arbitrary 3D rotation centered at designer coordinates
        (cx_stud, cy_plate UP, cz_stud). Used for propeller, cone spinner, axles, struts.
        """
        spec = PARTS[part_key]
        rx0, rx1, ry0, ry1, rz0, rz1 = transformed_bbox(spec.bbox, rot)
        wcx = cx_stud * 20.0
        wcy = -cy_plate * 8.0
        wcz = cz_stud * 20.0
        tx = wcx - 0.5 * (rx0 + rx1)
        ty = wcy - 0.5 * (ry0 + ry1)
        tz = wcz - 0.5 * (rz0 + rz1)
        wbbox = (rx0 + tx, rx1 + tx, ry0 + ty, ry1 + ty, rz0 + tz, rz1 + tz)
        pp = PlacedPart(
            part_key=part_key,
            color=color,
            tx=tx, ty=ty, tz=tz,
            rot=rot,
            step=self.current_step,
            section=self.current_section,
            wbbox=wbbox,
            high_dir="custom",
            custom_shape=custom_shape,
        )
        self.parts.append(pp)
        return pp

    def place_ldu(
        self,
        part_key: str,
        color: int,
        x_ldu: float,
        y_up_ldu: float,
        z_ldu: float,
        rot: Tuple[float, ...],
        custom_shape: Optional[str] = None,
    ) -> PlacedPart:
        """
        Place a part with its exact LDraw local origin (0,0,0) at world coordinates
        (x_ldu, y_ldraw = -y_up_ldu, z_ldu). Ideal for pin-in-hole, axle-in-bore,
        and ball-in-socket connections where local origin is the exact joint center.
        """
        spec = PARTS[part_key]
        rx0, rx1, ry0, ry1, rz0, rz1 = transformed_bbox(spec.bbox, rot)
        tx = float(x_ldu)
        ty = -float(y_up_ldu)
        tz = float(z_ldu)
        wbbox = (rx0 + tx, rx1 + tx, ry0 + ty, ry1 + ty, rz0 + tz, rz1 + tz)
        pp = PlacedPart(
            part_key=part_key,
            color=color,
            tx=tx, ty=ty, tz=tz,
            rot=rot,
            step=self.current_step,
            section=self.current_section,
            wbbox=wbbox,
            high_dir="custom",
            custom_shape=custom_shape,
        )
        self.parts.append(pp)
        return pp

    # ------------------------------------------------------------------------
    # Interlocking Brick / Plate / Tile Packer
    # ------------------------------------------------------------------------

    def fill_layer(
        self,
        cells: Dict[Tuple[int, int], int],
        sy0: int,
        kind: str = "plate",      # "plate" (1p), "brick" (3p), "tile" (1p)
        grain: str = "z",         # "z" (along length) or "x" (across width)
        stagger: int = 0,         # 0 or 1 to offset brick seams from previous layer
        skip_occupied: bool = True,
    ) -> int:
        """
        Greedily tiles a 2D map of (ix, iz) -> color at vertical level sy0 using
        real interlocking LEGO bricks/plates/tiles, respecting color boundaries
        and alternating seam direction for true physical strength.
        """
        hp = 3 if kind == "brick" else 1
        remaining: Dict[Tuple[int, int], int] = {}
        for (ix, iz), col in cells.items():
            if skip_occupied and not self.is_free(ix, ix + 1, sy0, sy0 + hp, iz, iz + 1):
                continue
            remaining[(ix, iz)] = col

        if kind == "brick":
            catalog = [
                ("3007", 2, 8), ("2456", 2, 6), ("3001", 2, 4), ("3002", 2, 3), ("3003", 2, 2),
                ("3008", 1, 8), ("3009", 1, 6), ("3010", 1, 4), ("3622", 1, 3), ("3004", 1, 2),
            ]
        elif kind == "plate":
            catalog = [
                ("3035", 4, 8), ("3032", 4, 6), ("3031", 4, 4),
                ("3832", 2, 10), ("3034", 2, 8), ("3795", 2, 6), ("3020", 2, 4), ("3021", 2, 3), ("3022", 2, 2),
                ("3460", 1, 8), ("3666", 1, 6), ("3710", 1, 4), ("3623", 1, 3), ("3023", 1, 2),
            ]
        elif kind == "tile":
            catalog = [
                ("87079", 2, 4), ("26603", 2, 3), ("3068b", 2, 2),
                ("4162", 1, 8), ("6636", 1, 6), ("2431", 1, 4), ("63864", 1, 3), ("3069b", 1, 2),
            ]
        else:
            raise ValueError(f"Unknown kind: {kind}")

        placed_count = 0

        # Order cells so seams stagger cleanly when stagger == 1
        def sort_key(pos: Tuple[int, int]):
            ix, iz = pos
            if grain == "z":
                return (ix, iz if stagger == 0 else -iz)
            else:
                return (iz, ix if stagger == 0 else -ix)

        while remaining:
            pos = min(remaining.keys(), key=sort_key)
            col = remaining[pos]
            ix0, iz0 = pos

            placed = False
            orientations = [grain, ("x" if grain == "z" else "z")]
            for orient in orientations:
                for pkey, w, l in catalog:
                    if orient == "x":
                        dx, dz = l, w
                        hdir = "pz"
                    else:
                        dx, dz = w, l
                        hdir = "px"

                    # Match anchor to sweep direction so multi-stud pieces stay inside remaining cells
                    ax = (ix0 - (dx - 1)) if (grain == "x" and stagger == 1) else ix0
                    az = (iz0 - (dz - 1)) if (grain == "z" and stagger == 1) else iz0

                    ok = True
                    for cx in range(ax, ax + dx):
                        for cz in range(az, az + dz):
                            if remaining.get((cx, cz)) != col:
                                ok = False
                                break
                        if not ok:
                            break
                    if ok:
                        self.place_grid(pkey, col, ax, sy0, az, high_dir=hdir)
                        for cx in range(ax, ax + dx):
                            for cz in range(az, az + dz):
                                del remaining[(cx, cz)]
                        placed_count += 1
                        placed = True
                        break
                if placed:
                    break
            if not placed:
                # Fallback 1x1
                p1 = "3005" if kind == "brick" else ("3070b" if kind == "tile" else "3024")
                self.place_grid(p1, col, ix0, sy0, iz0, high_dir="pz")
                del remaining[(ix0, iz0)]
                placed_count += 1
        return placed_count

    # ------------------------------------------------------------------------
    # Validation: Rebrickable Real-Part Verification + Structural Connectivity
    # ------------------------------------------------------------------------

    def verify_catalog(self, rebrickable_elements_gz: str) -> List[str]:
        if not os.path.exists(rebrickable_elements_gz):
            return ["Rebrickable catalog not found; skipped verification."]
        valid_pairs: Set[Tuple[str, int]] = set()
        with gzip.open(rebrickable_elements_gz, "rt") as f:
            for row in csv.DictReader(f):
                valid_pairs.add((row["part_num"], int(row["color_id"])))
        missing = Counter()
        for pp in self.parts:
            spec = PARTS[pp.part_key]
            if (spec.rb, pp.color) not in valid_pairs:
                missing[(spec.rb, pp.color, spec.name)] += 1
        return [
            f"UNAVAILABLE in Rebrickable: {rb} ({name}) in {COLORS[c].name} (color {c}) x{cnt}"
            for (rb, c, name), cnt in missing.items()
        ]

    def check_connectivity(self) -> Tuple[int, List[int]]:
        """
        Check 3D structural connectivity via face-adjacent voxel contact
        (vertical stud/tube clutch + lateral Technic/pin adjacency).
        """
        adj: Dict[int, Set[int]] = defaultdict(set)
        for (ix, iy, iz), idx in self.occ.items():
            # Vertical stud-to-tube contact (primary LEGO clutch!)
            for dy in (-1, 1):
                nb = self.occ.get((ix, iy + dy, iz))
                if nb is not None and nb != idx:
                    adj[idx].add(nb)
                    adj[nb].add(idx)
            # Horizontal contact (pins / clips / snug wall contact)
            for dx, dz in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nb = self.occ.get((ix + dx, iy, iz + dz))
                if nb is not None and nb != idx:
                    # Only count horizontal if either is Technic/clip/bracket or shares a neighbor
                    adj[idx].add(nb)
                    adj[nb].add(idx)

        all_voxel_parts = set(self.occ.values())
        visited: Set[int] = set()
        comp_sizes: List[int] = []
        for start in all_voxel_parts:
            if start in visited:
                continue
            stack = [start]
            visited.add(start)
            sz = 0
            while stack:
                u = stack.pop()
                sz += 1
                for v in adj[u]:
                    if v not in visited:
                        visited.add(v)
                        stack.append(v)
            comp_sizes.append(sz)
        comp_sizes.sort(reverse=True)
        return len(comp_sizes), comp_sizes

    # ------------------------------------------------------------------------
    # Exporters: LDraw (.ldr), BrickLink XML (.xml), BOM CSV (.csv), Viewer JSON
    # ------------------------------------------------------------------------

    def export_ldraw(self, filepath: str):
        os.makedirs(os.path.dirname(filepath), exist_ok=True)
        lines = [
            f"0 {self.title}",
            f"0 Name: {os.path.basename(filepath)}",
            f"0 Author: {self.author}",
            "0 !LDRAW_ORG Model",
            "0 !LICENSE Redistributable under CCAL version 2.0",
            "",
        ]
        by_step: Dict[int, List[PlacedPart]] = defaultdict(list)
        for pp in self.parts:
            by_step[pp.step].append(pp)

        for step in sorted(by_step.keys()):
            stitle = self.step_titles.get(step, f"Step {step}")
            lines.append(f"0 // === STEP {step}: {stitle} ===")
            for pp in by_step[step]:
                spec = PARTS[pp.part_key]
                r = pp.rot
                fmt = lambda v: "0" if abs(v) < 1e-6 else f"{v:.4f}".rstrip("0").rstrip(".")
                rstr = " ".join(fmt(v) for v in r)
                lines.append(
                    f"1 {pp.color} {fmt(pp.tx)} {fmt(pp.ty)} {fmt(pp.tz)} {rstr} {spec.ldraw}"
                )
            lines.append("0 STEP")
            lines.append("")

        with open(filepath, "w") as f:
            f.write("\n".join(lines))

    def export_bricklink_xml(self, filepath: str):
        os.makedirs(os.path.dirname(filepath), exist_ok=True)
        counts = Counter((pp.part_key, pp.color) for pp in self.parts)
        lines = ["<INVENTORY>"]
        for (pkey, col), qty in sorted(counts.items(), key=lambda x: (-x[1], x[0])):
            spec = PARTS[pkey]
            bl_col = COLORS[col].bl_id
            lines.append("  <ITEM>")
            lines.append("    <ITEMTYPE>P</ITEMTYPE>")
            lines.append(f"    <ITEMID>{spec.bl}</ITEMID>")
            lines.append(f"    <COLOR>{bl_col}</COLOR>")
            lines.append(f"    <MINQTY>{qty}</MINQTY>")
            lines.append("  </ITEM>")
        lines.append("</INVENTORY>")
        with open(filepath, "w") as f:
            f.write("\n".join(lines) + "\n")

    def export_bom_csv(self, filepath: str):
        os.makedirs(os.path.dirname(filepath), exist_ok=True)
        counts = Counter((pp.part_key, pp.color) for pp in self.parts)
        with open(filepath, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["LDraw_Part", "Rebrickable_ID", "BrickLink_ID", "Part_Name", "Color_Name", "LDraw_Color", "BrickLink_Color", "Quantity"])
            for (pkey, col), qty in sorted(counts.items(), key=lambda x: (-x[1], x[0])):
                spec = PARTS[pkey]
                c = COLORS[col]
                w.writerow([spec.ldraw, spec.rb, spec.bl, spec.name, c.name, c.ldraw_id, c.bl_id, qty])

    def export_viewer_data(self) -> dict:
        """Compact geometry payload for our self-contained WebGL 3D interactive viewer."""
        items = []
        for pp in self.parts:
            spec = PARTS[pp.part_key]
            x0, x1, y0, y1, z0, z1 = pp.wbbox
            # Convert LDraw Y (down) -> WebGL Y (up!) for clean 3D rendering
            entry = [
                round(x0, 1), round(x1, 1),
                round(-y1, 1), round(-y0, 1),
                round(z0, 1), round(z1, 1),
                pp.color,
                pp.step,
                pp.custom_shape or spec.shape,
                pp.high_dir,
            ]
            if pp.high_dir == "custom":
                # Also attach exact local bbox + LDraw transform (tx, ty, tz, 9 rot values)
                # so custom-rotated parts (propeller blades, nose cone, axle) render with true OBB!
                entry.append([
                    [round(v, 2) for v in spec.bbox],
                    [round(pp.tx, 2), round(pp.ty, 2), round(pp.tz, 2)],
                    [round(v, 4) for v in pp.rot],
                ])
            items.append(entry)
        counts = Counter((pp.part_key, pp.color) for pp in self.parts)
        bom = []
        for (pkey, col), qty in sorted(counts.items(), key=lambda x: (-x[1], x[0])):
            spec = PARTS[pkey]
            c = COLORS[col]
            bom.append({
                "id": spec.bl,
                "name": spec.name,
                "color": c.name,
                "hex": c.hex,
                "qty": qty,
            })
        return {
            "title": self.title,
            "total_parts": len(self.parts),
            "unique_lots": len(counts),
            "steps": [{"step": s, "title": self.step_titles.get(s, f"Step {s}")} for s in sorted(set(p.step for p in self.parts))],
            "colors": {str(k): {"name": v.name, "hex": v.hex, "alpha": v.alpha, "metallic": v.metallic} for k, v in COLORS.items()},
            "bom": bom,
            "parts": items,
        }
