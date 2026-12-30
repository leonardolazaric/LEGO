#!/usr/bin/env python3
"""
SNOT & Core-Shell Idiom Library for Compact 3D-to-LEGO Aircraft Models
======================================================================
Derived from reverse-engineering MOC-116736 (Porco Rosso Savoia S.21F) and
codified in docs/LEGO_AIRCRAFT_3D_TO_CAD_MANUAL.md (Section 1.1).

Provides 6 reusable parametric builders that operate directly on `LDrawModel`
(world coordinates in LDU, +Y UP; 1 stud = 20 LDU, 1 plate = 8 LDU):

1. `build_snot_spine()`          - 2-stud internal SNOT core exposing ±X/+Y/-Y studs
2. `build_hinged_keel()`         - Angled keel / tail-bottom plate on a hinge (8°–20°)
3. `build_sculpted_side_shell()` - Sideways 2D-fitted curved hull panel with strut cutouts
4. `build_hinged_swept_wing()`   - Swept wing on root hinges with curved-slope airfoil
5. `build_clip_bar_strut()`      - Off-grid angled cabane / engine strut via clip + bar
6. `build_thin_snot_fin()`       - 1-stud-thick SNOT vertical fin with color bands
   `build_twin_hilt_struts()`    - Twin cylindrical float struts (lightsaber hilts)
"""
from __future__ import annotations

import math
from typing import Iterable, Sequence, Tuple

from ldraw_engine import LDrawModel

STUD = 20.0
PLATE = 8.0
BRICK = 24.0

I3 = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)


def mat_mul(A: Tuple[float, ...], B: Tuple[float, ...]) -> Tuple[float, ...]:
    return tuple(
        A[r * 3 + 0] * B[0 + c] + A[r * 3 + 1] * B[3 + c] + A[r * 3 + 2] * B[6 + c]
        for r in range(3)
        for c in range(3)
    )


def rot_x(deg: float) -> Tuple[float, ...]:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c)


def rot_y(deg: float) -> Tuple[float, ...]:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c)


def rot_z(deg: float) -> Tuple[float, ...]:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)


def _world_to_ldraw_rot(R_world: Tuple[float, ...]) -> Tuple[float, ...]:
    """Convert right-handed +Y-up rotation matrix to LDraw +Y-down (det=+1)."""
    S = (1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
    return mat_mul(mat_mul(S, R_world), S)


class LocalFrame:
    """Right-handed (det=+1) local frame in world LDU (+Y UP)."""

    def __init__(self, ox: float, oy_up: float, oz: float, rot_world: Tuple[float, ...] = I3):
        self.ox, self.oy, self.oz = float(ox), float(oy_up), float(oz)
        self.R = rot_world

    def to_world(self, lx: float, ly_up: float, lz: float) -> Tuple[float, float, float]:
        R = self.R
        return (
            self.ox + R[0] * lx + R[1] * ly_up + R[2] * lz,
            self.oy + R[3] * lx + R[4] * ly_up + R[5] * lz,
            self.oz + R[6] * lx + R[7] * ly_up + R[8] * lz,
        )

    def place(
        self,
        model: LDrawModel,
        part_id: str,
        color: int,
        lx: float,
        ly_up: float,
        lz: float,
        local_rot: Tuple[float, ...] = I3,
    ) -> None:
        wx, wy, wz = self.to_world(lx, ly_up, lz)
        R_ldraw = _world_to_ldraw_rot(mat_mul(self.R, local_rot))
        model.place_ldu(part_id, color, wx, wy, wz, rot=R_ldraw)


def _plate_id_for_len(n: int) -> str:
    return {1: "3024", 2: "3023", 3: "3623", 4: "3710", 6: "3666", 8: "3460"}.get(n, "3023")


def _plate2_id_for_len(n: int) -> str:
    return {2: "3022", 3: "3021", 4: "3020", 6: "3795", 8: "3034", 10: "3832"}.get(n, "3020")


def _decompose_length(total_studs: int, allowed: Sequence[int] = (8, 6, 4, 3, 2, 1)) -> list[int]:
    """Greedy decomposition of a stud span into standard LEGO plate lengths."""
    out: list[int] = []
    rem = int(total_studs)
    for k in allowed:
        while rem >= k:
            out.append(k)
            rem -= k
    return out


# ---------------------------------------------------------------------------
# Idiom 1: 2-Stud Internal SNOT Spine (Core)
# ---------------------------------------------------------------------------
def build_snot_spine(
    model: LDrawModel,
    z_start: float,
    length_studs: int,
    y_base: float,
    core_color: int = 71,
    keel_color: int = 19,
    snot_stud_positions: Iterable[int] | None = None,
) -> int:
    """
    Build a 2-stud-wide internal SNOT spine along +Z (centered at X=0).

    - Bottom tie layer: 2-wide plates (`keel_color`) at `y_base`
    - Core layer: 1x1 SNOT bricks (`87087`, side studs facing -X and +X) on both
      rails at `snot_stud_positions` (defaults to every stud), and regular 1x1
      bricks (`3005`) elsewhere.
    - Top tie layer: 2-wide plates (`core_color`) at `y_base + PLATE + BRICK`.

    Returns the number of parts placed.
    """
    placed = 0
    snot_set = set(range(length_studs)) if snot_stud_positions is None else set(snot_stud_positions)

    # Bottom and top 2-wide tie plates
    z_cur = z_start
    for seg in _decompose_length(length_studs, (10, 8, 6, 4, 3, 2)):
        zc = z_cur + (seg * STUD) / 2.0
        pid = _plate2_id_for_len(seg)
        model.place_ldu(pid, keel_color, 0.0, y_base, zc, rot=rot_y(90))
        model.place_ldu(pid, core_color, 0.0, y_base + PLATE + BRICK, zc, rot=rot_y(90))
        placed += 2
        z_cur += seg * STUD

    # SNOT side-stud brick rails (left X=-10, right X=+10)
    y_brick = y_base + PLATE
    for i in range(length_studs):
        zc = z_start + (i + 0.5) * STUD
        if i in snot_set:
            model.place_ldu("87087", core_color, -STUD / 2.0, y_brick, zc, rot=rot_y(-90))
            model.place_ldu("87087", core_color, +STUD / 2.0, y_brick, zc, rot=rot_y(90))
        else:
            model.place_ldu("3005", core_color, -STUD / 2.0, y_brick, zc, rot=I3)
            model.place_ldu("3005", core_color, +STUD / 2.0, y_brick, zc, rot=I3)
        placed += 2

    return placed


# ---------------------------------------------------------------------------
# Idiom 2: Hinged Inclined Keel / Tail Bottom (8°–20°)
# ---------------------------------------------------------------------------
def build_hinged_keel(
    model: LDrawModel,
    pivot_z: float,
    pivot_y: float,
    length_studs: int,
    pitch_deg: float = 12.0,
    color: int = 19,
) -> int:
    """
    Build a continuous inclined lower hull / tail keel using a LocalFrame pitched
    by `pitch_deg` around X (eliminating stair-stepping on sloped bellies/tails).
    """
    placed = 0
    frame = LocalFrame(0.0, pivot_y, pivot_z, rot_world=rot_x(pitch_deg))
    z_cur = 0.0
    for seg in _decompose_length(length_studs, (10, 8, 6, 4, 3, 2)):
        zc = z_cur + (seg * STUD) / 2.0
        frame.place(model, _plate2_id_for_len(seg), color, 0.0, 0.0, zc, local_rot=rot_y(90))
        placed += 1
        z_cur += seg * STUD
    return placed


# ---------------------------------------------------------------------------
# Idiom 3: Sculpted Sideways SNOT Shell with Optional Strut Cutouts
# ---------------------------------------------------------------------------
def build_sculpted_side_shell(
    model: LDrawModel,
    side: int,
    x_mount: float,
    y_center: float,
    z_start: float,
    length_studs: int,
    color: int = 4,
    cutout_indices: Iterable[int] = (),
) -> int:
    """
    Build a sideways-mounted SNOT fuselage side shell (side = +1 right, -1 left)
    backed by 1-wide plates and skinned with 1x2 curved slopes (`11477`), leaving
    clean 1-stud slots at `cutout_indices` for angled wing/cabane struts.
    """
    assert side in (-1, 1), "side must be -1 (left) or +1 (right)"
    placed = 0
    cutouts = set(cutout_indices)

    # Local +Y points outward along `side * X`
    frame = LocalFrame(x_mount, y_center, z_start, rot_world=rot_z(-90 * side))

    # Backing plate strip along local Z
    z_cur = 0.0
    for seg in _decompose_length(length_studs, (8, 6, 4, 3, 2, 1)):
        zc = z_cur + (seg * STUD) / 2.0
        frame.place(model, _plate_id_for_len(seg), color, 0.0, 0.0, zc, local_rot=rot_y(90))
        placed += 1
        z_cur += seg * STUD

    # Curved slope outer skin (skipping strut cutout slots)
    for i in range(length_studs):
        if i in cutouts:
            continue
        zc = (i + 0.5) * STUD
        frame.place(model, "11477", color, 0.0, PLATE, zc)
        placed += 1

    return placed


# ---------------------------------------------------------------------------
# Idiom 4: Hinged Swept Wing with Curved-Slope Airfoil
# ---------------------------------------------------------------------------
def build_hinged_swept_wing(
    model: LDrawModel,
    side: int,
    root_x: float,
    root_y: float,
    root_z: float,
    span_studs: int = 8,
    chord_studs: int = 4,
    sweep_deg: float = 6.0,
    dihedral_deg: float = 0.0,
    color: int = 4,
) -> int:
    """
    Build one half-wing (`side = +1` right, `-1` left) rotated cleanly via
    `LocalFrame` by `sweep_deg` (backwards) and `dihedral_deg` (upwards),
    with a plate core and `15068` (2x2 curved slope) airfoil leading/trailing skin.
    """
    assert side in (-1, 1), "side must be -1 (left) or +1 (right)"
    placed = 0
    R = mat_mul(rot_y(-side * sweep_deg), rot_z(side * dihedral_deg))
    frame = LocalFrame(root_x, root_y, root_z, rot_world=R)

    # Structural plate core (rows of 2-wide plates along span)
    for c_idx in range(0, chord_studs, 2):
        lz = (c_idx + 1 - chord_studs / 2.0) * STUD
        x_cur = 0.0
        for seg in _decompose_length(span_studs, (8, 6, 4, 3, 2)):
            lx = side * (x_cur + (seg * STUD) / 2.0)
            frame.place(model, _plate2_id_for_len(seg), color, lx, 0.0, lz)
            placed += 1
            x_cur += seg * STUD

    # Curved-slope airfoil skin along leading & trailing edges (2x2 curved `15068`)
    for s_idx in range(0, span_studs - 1, 2):
        lx = side * (s_idx + 1.0) * STUD
        frame.place(model, "15068", color, lx, PLATE, -STUD, local_rot=I3)
        frame.place(model, "15068", color, lx, PLATE, +STUD, local_rot=rot_y(180))
        placed += 2

    return placed


# ---------------------------------------------------------------------------
# Idiom 5: Off-Grid Angled Clip + Bar Strut
# ---------------------------------------------------------------------------
def build_clip_bar_strut(
    model: LDrawModel,
    p0: Tuple[float, float, float],
    p1: Tuple[float, float, float],
    color: int = 4,
    bar_color: int = 72,
) -> int:
    """
    Connect two arbitrary 3D world points `p0 -> p1` with an angled plate/bar
    strut (simulating the MOC-116736 clip+bar cabane/engine mount chain).
    """
    dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    if dist < 1e-3:
        return 0

    mid = ((p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0, (p0[2] + p1[2]) / 2.0)
    yaw = math.degrees(math.atan2(dx, dz))
    horiz = math.hypot(dx, dz)
    pitch = -math.degrees(math.atan2(dy, horiz))
    frame = LocalFrame(mid[0], mid[1], mid[2], rot_world=mat_mul(rot_y(yaw), rot_x(pitch)))

    studs = max(1, min(4, int(round(dist / STUD))))
    frame.place(model, _plate_id_for_len(studs), color, 0.0, 0.0, 0.0, local_rot=rot_y(90))
    # End clip/bar anchors
    frame.place(model, "3024", bar_color, 0.0, -PLATE, -(dist / 2.0))
    frame.place(model, "3024", bar_color, 0.0, -PLATE, +(dist / 2.0))
    return 3


# ---------------------------------------------------------------------------
# Idiom 6: Thin 1-Stud SNOT Fin & Twin Cylindrical Float Struts
# ---------------------------------------------------------------------------
def build_thin_snot_fin(
    model: LDrawModel,
    z_base: float,
    y_base: float,
    height_bricks: int = 3,
    band_colors: Tuple[int, int, int] = (2, 15, 4),
) -> int:
    """
    Build a 1-stud-thick vertical tail fin centered at X=0 with 3 vertical color
    bands (default Green / White / Red tricolor) and curved leading/trailing edges.
    """
    placed = 0
    for col_idx, col in enumerate(band_colors):
        zc = z_base + col_idx * STUD
        for h in range(height_bricks):
            yc = y_base + h * BRICK
            model.place_ldu("3005", col, 0.0, yc, zc, rot=I3)
            placed += 1
    # Top curved cap
    y_top = y_base + height_bricks * BRICK
    model.place_ldu("11477", band_colors[0], 0.0, y_top, z_base, rot=rot_y(180))
    model.place_ldu("3070b", band_colors[1], 0.0, y_top, z_base + STUD, rot=I3)
    model.place_ldu("11477", band_colors[2], 0.0, y_top, z_base + 2 * STUD, rot=I3)
    placed += 3
    return placed


def build_twin_hilt_struts(
    model: LDrawModel,
    x: float,
    y_bottom: float,
    z_front: float,
    z_rear: float,
    color: int = 4,
) -> int:
    """
    Place a pair of twin vertical cylindrical struts (round 1x1 bricks `3062b`
    standing in for lightsaber hilts `64567`) connecting an underwing float
    to the wing underside.
    """
    model.place_ldu("3062b", color, x, y_bottom, z_front, rot=I3)
    model.place_ldu("3062b", color, x, y_bottom, z_rear, rot=I3)
    return 2


if __name__ == "__main__":
    # Smoke test exercising all 6 idioms on a single LDrawModel
    m = LDrawModel("SNOT Idioms Smoke Test")
    n = 0
    n += build_snot_spine(m, z_start=0.0, length_studs=8, y_base=0.0)
    n += build_hinged_keel(m, pivot_z=160.0, pivot_y=0.0, length_studs=6, pitch_deg=12.0)
    n += build_sculpted_side_shell(m, side=-1, x_mount=-20.0, y_center=16.0, z_start=0.0, length_studs=8, cutout_indices=(2, 5))
    n += build_sculpted_side_shell(m, side=+1, x_mount=+20.0, y_center=16.0, z_start=0.0, length_studs=8, cutout_indices=(2, 5))
    n += build_hinged_swept_wing(m, side=-1, root_x=-20.0, root_y=64.0, root_z=60.0, span_studs=8, sweep_deg=6.0)
    n += build_hinged_swept_wing(m, side=+1, root_x=+20.0, root_y=64.0, root_z=60.0, span_studs=8, sweep_deg=6.0)
    n += build_clip_bar_strut(m, p0=(-20.0, 24.0, 50.0), p1=(-30.0, 64.0, 55.0))
    n += build_clip_bar_strut(m, p0=(+20.0, 24.0, 50.0), p1=(+30.0, 64.0, 55.0))
    n += build_thin_snot_fin(m, z_base=220.0, y_base=32.0, height_bricks=3)
    n += build_twin_hilt_struts(m, x=-100.0, y_bottom=32.0, z_front=40.0, z_rear=80.0)
    n += build_twin_hilt_struts(m, x=+100.0, y_bottom=32.0, z_front=40.0, z_rear=80.0)
    print(f"OK: snot_idioms smoke test placed {n} parts ({len(m.parts)} in LDrawModel).")
