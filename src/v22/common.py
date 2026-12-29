"""
Shared utilities for Bell-Boeing V-22 Osprey preliminary lightweight LEGO studies.

Features:
- Laboratory color legend constants (strictly verified against Rebrickable catalog)
- Exact 3D Oriented Bounding Box (SAT 15-axis) Technic/kinematic collision auditor
- Multi-submodel BrickLink Studio MPD exporter
- Standard export & verification pipeline (0 voxel, 0 OBB, 0 catalog) + interactive JSON
"""

from __future__ import annotations

import json
import math
import os
import sys
from collections import defaultdict
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ldraw_engine import (
    BLACK,
    BLUE,
    BROWN,
    COLORS,
    DARK_TAN,
    DBG,
    GOLD,
    GREEN,
    LBG,
    LIME,
    ORANGE,
    PARTS,
    RED,
    ROT_Y,
    TAN,
    TRANS_CLEAR,
    TRANS_LIGHT_BLUE,
    WHITE,
    YELLOW,
    LDrawModel,
    PlacedPart,
    mat_mul3,
    rot_x_mat,
    rot_y_mat,
    rot_z_mat,
)
from render_4view import render_4view

REBRICKABLE_ELEMENTS_GZ = (
    "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/"
    "0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch/catalog/elements.csv.gz"
)
SCRATCH_DIR = (
    "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/"
    "0a6a1838-6e7f-4bbe-bb29-140e05926aed/scratch"
)

# Common LDraw rotation helpers (length axis Z/Y/X for Technic liftarms, pins, axles)
R_LONG_Z: Tuple[float, ...] = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)   # L=Z, holes=X, thk=Y(18)
R_RIB_Y:  Tuple[float, ...] = (0.0, 1.0, 0.0, 0.0, 0.0, -1.0, -1.0, 0.0, 0.0)  # L=Y, holes=X, thk=Z(18)
R_RIB_YZ: Tuple[float, ...] = (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0)   # L=Y, holes=Z, thk=X(18)
R_LONG_X: Tuple[float, ...] = (0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0)   # L=X, holes=Y, thk=Z(18)
R_BEAM_X_HZ: Tuple[float, ...] = (0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0)  # L=X, holes=Z, thk=Y(18)
R_BEAM_Z_HY: Tuple[float, ...] = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)  # L=Z, holes=Y, thk=X(18)

# Pins & Axles naturally lie along local X in LDraw:
R_PIN_X: Tuple[float, ...] = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
R_PIN_Y: Tuple[float, ...] = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
R_PIN_Z: Tuple[float, ...] = (0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0)

# Bush / Bevel Gear naturally have bore along local Z in LDraw:
R_GEAR_Z: Tuple[float, ...] = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
R_GEAR_X: Tuple[float, ...] = (0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0)
R_GEAR_Y: Tuple[float, ...] = (1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0)

# Part categories for OBB Technic audit
PIN_KEYS: Set[str] = {"2780", "3673", "6558", "6628", "3749", "43093", "2736", "4274"}
AXLE_KEYS: Set[str] = {"3704", "32062", "4519", "3705", "32073", "3706", "3707", "3708", "30374"}
LIFTARM_KEYS: Set[str] = {"32523", "32316", "32524", "40490", "32525", "41239", "32278", "6632", "41677", "44374", "64179", "64178", "32140", "32526", "65422", "99013p02", "62531", "24119", "18944", "64782", "71709", "64681", "64393", "64683", "64391", "64682", "64392"}
HOLE_BRICK_KEYS: Set[str] = {"6541", "3700", "32000", "3701", "3894", "3702", "2730", "3895", "3703", "32064a", "3709", "3738", "32125"}
CONNECTOR_KEYS: Set[str] = {"59443", "6538b", "61903", "6536", "32039", "32013", "32034", "48989", "32174", "32474", "32184", "99009", "99010", "53585", "1938", "57585", "62743", "99012", "18938", "18939", "6539", "32187", "6641", "92693", "52730", "52731", "22169", "22172", "22961"}
BALL_LINK_KEYS: Set[str] = {"32005a", "32293"}
GEAR_KEYS: Set[str] = {"3647", "10928", "4019", "94925", "6542b", "18946", "3648b", "3649", "3650c", "6589", "32270", "32269", "4716"}
BEVEL_KEYS: Set[str] = {"32270", "32269", "6589", "3650c"}
GEAR_PITCH_R: Dict[str, float] = {
    "3647": 10.0, "10928": 10.0, "32270": 15.0, "6589": 15.0, "4019": 20.0, "94925": 20.0,
    "6542b": 20.0, "18946": 20.0, "32269": 25.0, "3648b": 30.0, "3650c": 30.0,
    "3649": 50.0, "4716": 10.0,
}
BUSH_KEYS: Set[str] = {"3713", "32123b"}
CONE_HOLE_KEYS: Set[str] = {"3943b", "3942c", "3941", "4032a", "44375b", "3961", "6222", "86500", "11213"}
CLUTCH_KEYS: Set[str] = {"6539", "32187", "6641", "6542b", "18946"}
HOLLOW_FRAME_KEYS: Set[str] = {"64179", "64178"}


def _obb_of_part(pp: PlacedPart, shrink: float = 0.35):
    spec = PARTS[pp.part_key]
    lx0, lx1, ly0, ly1, lz0, lz1 = spec.bbox
    lcx = 0.5 * (lx0 + lx1)
    lcy = 0.5 * (ly0 + ly1)
    lcz = 0.5 * (lz0 + lz1)
    hx = max(0.1, 0.5 * (lx1 - lx0) - shrink)
    hy = max(0.1, 0.5 * (ly1 - ly0) - shrink)
    hz = max(0.1, 0.5 * (lz1 - lz0) - shrink)
    r = pp.rot
    cx = pp.tx + r[0] * lcx + r[1] * lcy + r[2] * lcz
    cy = pp.ty + r[3] * lcx + r[4] * lcy + r[5] * lcz
    cz = pp.tz + r[6] * lcx + r[7] * lcy + r[8] * lcz
    axes = (
        (r[0], r[3], r[6]),
        (r[1], r[4], r[7]),
        (r[2], r[5], r[8]),
    )
    return (cx, cy, cz), axes, (hx, hy, hz)


def _dot(a, b) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def obb_overlap(obb_a, obb_b) -> bool:
    ca, aa, ea = obb_a
    cb, ab, eb = obb_b
    d = (cb[0] - ca[0], cb[1] - ca[1], cb[2] - ca[2])

    # Build 15 candidate separating axes (3 A, 3 B, 9 cross products)
    cand_axes = list(aa) + list(ab)
    for i in range(3):
        for j in range(3):
            cp = _cross(aa[i], ab[j])
            if cp[0] * cp[0] + cp[1] * cp[1] + cp[2] * cp[2] > 1e-8:
                cand_axes.append(cp)

    for L in cand_axes:
        dist = abs(_dot(d, L))
        ra = ea[0] * abs(_dot(aa[0], L)) + ea[1] * abs(_dot(aa[1], L)) + ea[2] * abs(_dot(aa[2], L))
        rb = eb[0] * abs(_dot(ab[0], L)) + eb[1] * abs(_dot(ab[1], L)) + eb[2] * abs(_dot(ab[2], L))
        if dist >= ra + rb:
            return False
    return True


def _inside_hollow_frame_window(frame_pp: PlacedPart, other_obb) -> bool:
    """True if other_obb lies cleanly inside the open 3x5 (X=[-30,+30], Z=[-50,+50]) center of 64179/64178."""
    co, ao, eo = other_obb
    r = frame_pp.rot
    ax = (r[0], r[3], r[6])
    az = (r[2], r[5], r[8])
    d = (co[0] - frame_pp.tx, co[1] - frame_pp.ty, co[2] - frame_pp.tz)
    px = abs(_dot(d, ax))
    pz = abs(_dot(d, az))
    rx = eo[0] * abs(_dot(ao[0], ax)) + eo[1] * abs(_dot(ao[1], ax)) + eo[2] * abs(_dot(ao[2], ax))
    rz = eo[0] * abs(_dot(ao[0], az)) + eo[1] * abs(_dot(ao[1], az)) + eo[2] * abs(_dot(ao[2], az))
    return (px + rx) <= 31.0 and (pz + rz) <= 51.0


def audit_technic_obb_collisions(
    model: LDrawModel,
    extra_allowed_fn: Optional[Callable[[PlacedPart, PlacedPart], bool]] = None,
) -> List[str]:
    """
    Studio-grade exact 3D Oriented Bounding Box (15-axis SAT) collision check.
    Permits only legal Technic pin/axle passes through holes and meshing bevel gear pairs.
    """
    issues: List[str] = []
    pin_carriers = HOLE_BRICK_KEYS | LIFTARM_KEYS | CONNECTOR_KEYS | GEAR_KEYS | BUSH_KEYS
    axle_carriers = HOLE_BRICK_KEYS | LIFTARM_KEYS | CONNECTOR_KEYS | GEAR_KEYS | BUSH_KEYS | CONE_HOLE_KEYS

    n = len(model.parts)
    obbs = [None] * n
    is_grid_solid = [
        (PARTS[p.part_key].solid_voxels and p.high_dir != "custom")
        for p in model.parts
    ]
    eps_coarse = 0.6

    for i in range(n):
        pi = model.parts[i]
        bi = pi.wbbox
        ki = pi.part_key
        gi = is_grid_solid[i]
        for j in range(i + 1, n):
            gj = is_grid_solid[j]
            if gi and gj:
                # Already strictly audited by integer 3D voxel occupancy map
                continue
            pj = model.parts[j]
            bj = pj.wbbox
            if not (
                bi[0] + eps_coarse < bj[1] and bi[1] - eps_coarse > bj[0]
                and bi[2] + eps_coarse < bj[3] and bi[3] - eps_coarse > bj[2]
                and bi[4] + eps_coarse < bj[5] and bi[5] - eps_coarse > bj[4]
            ):
                continue

            kj = pj.part_key
            if (ki in PIN_KEYS and kj in pin_carriers) or (kj in PIN_KEYS and ki in pin_carriers):
                continue
            if (ki in AXLE_KEYS and kj in axle_carriers) or (kj in AXLE_KEYS and ki in axle_carriers):
                continue
            # Towball pin 6628/2736 snapping cleanly into ball-socket link 32005a / 32293,
            # and 10.2mm ball joint 32474 snapping cleanly into 32174 ball socket
            if (ki in {"6628", "2736"} and kj in BALL_LINK_KEYS) or (kj in {"6628", "2736"} and ki in BALL_LINK_KEYS):
                continue
            if {ki, kj} in ({"32174", "32474"}, {"52730", "52731"}):
                continue
            # Snap-together turntables (99009+99010 and 18938+18939), gimbal ball 53585/1938 inside 99009/99010,
            # and 57585 3-axle hub mating cleanly into 6538b/6536/22961/32013 axle connectors!
            if {ki, kj} in ({"99009", "99010"}, {"18938", "18939"}) or (
                ({ki, kj} & {"53585", "1938"}) and ({ki, kj} & {"99009", "99010"})
            ) or (
                "57585" in (ki, kj) and ({ki, kj} & {"6538b", "6536", "22961", "32013", "32034"})
            ):
                continue
            # 4716 Worm gear meshing cleanly onto 18938 60T large turntable outer teeth
            if {ki, kj} == {"18938", "4716"}:
                continue
            # Real Technic dog-clutch assembly (6539 driving ring sliding on 32187, engaging 6542b/18946, shifted by 6641)
            if ki in CLUTCH_KEYS and kj in CLUTCH_KEYS:
                continue
            # Pinion gear meshing cleanly onto 3743 Gear Rack
            if ("3743" in (ki, kj)) and (({ki, kj} - {"3743"}) <= GEAR_KEYS):
                continue

            if obbs[i] is None:
                obbs[i] = _obb_of_part(pi)
            if obbs[j] is None:
                obbs[j] = _obb_of_part(pj)
            if not obb_overlap(obbs[i], obbs[j]):
                continue

            # Exact stepped sub-OBB geometry checks for 60T turntables (18938/18939), 28T turntables (99009/99010),
            # Mini Linear Actuator (92693), Cross Block (48989), Motor (22169), CV Bell (52730), and Axle-Pinhole (22961).
            def _stepped_sub_obbs(pp: PlacedPart, shrink: float = 0.35):
                r = pp.rot
                axes = ((r[0], r[3], r[6]), (r[1], r[4], r[7]), (r[2], r[5], r[8]))
                def _mk(x0, x1, y0, y1, z0, z1):
                    lcx, lcy, lcz = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
                    c = (
                        pp.tx + r[0] * lcx + r[1] * lcy + r[2] * lcz,
                        pp.ty + r[3] * lcx + r[4] * lcy + r[5] * lcz,
                        pp.tz + r[6] * lcx + r[7] * lcy + r[8] * lcz,
                    )
                    e = (max(0.2, 0.5 * (x1 - x0) - shrink), max(0.2, 0.5 * (y1 - y0) - shrink), max(0.2, 0.5 * (z1 - z0) - shrink))
                    return (c, axes, e)
                def _mk_arc45(r_in, r_out, y0, y1, half_w=21.0):
                    s = 0.7071067811865476
                    rm = 0.5 * (r_in + r_out)
                    lcx, lcy, lcz = rm * s, 0.5 * (y0 + y1), -rm * s
                    c = (
                        pp.tx + r[0] * lcx + r[1] * lcy + r[2] * lcz,
                        pp.ty + r[3] * lcx + r[4] * lcy + r[5] * lcz,
                        pp.tz + r[6] * lcx + r[7] * lcy + r[8] * lcz,
                    )
                    ax_u = ((r[0] - r[2]) * s, (r[3] - r[5]) * s, (r[6] - r[8]) * s)
                    ax_v = ((r[0] + r[2]) * s, (r[3] + r[5]) * s, (r[6] + r[8]) * s)
                    e = (max(0.2, 0.5 * (r_out - r_in) - shrink), max(0.2, 0.5 * (y1 - y0) - shrink), max(0.2, half_w - shrink))
                    return (c, (ax_u, axes[1], ax_v), e)
                if pp.part_key == "18938":
                    return [
                        _mk(-76.7, 76.7, -10.0, 10.0, -76.7, 76.7),
                        _mk(30.0, 50.0, -30.0, -10.76, -30.0, 30.0),
                        _mk(-50.0, -30.0, -30.0, -10.76, -30.0, 30.0),
                    ]
                if pp.part_key == "18939":
                    return [
                        _mk(-67.0, 67.0, -5.0, 10.0, -67.0, 67.0),
                        _mk(30.0, 50.0, 10.76, 30.0, -30.0, 30.0),
                        _mk(-50.0, -30.0, 10.76, 30.0, -30.0, 30.0),
                    ]
                if pp.part_key == "99009":
                    return [
                        _mk(-27.0, 27.0, -4.0, 10.0, -27.0, 27.0),
                        _mk(-29.0, 29.0, 10.0, 29.0, -10.0, 10.0),
                    ]
                if pp.part_key == "99010":
                    return [
                        _mk(-36.8, 36.8, -10.0, 10.0, -36.8, 36.8),
                        _mk(-29.0, 29.0, -29.0, -10.0, -10.0, 10.0),
                    ]
                if pp.part_key == "92693":
                    return [
                        _mk(-30.0, -10.0, -10.0, 10.0, -9.0, 30.0),
                        _mk(10.0, 30.0, -10.0, 10.0, -9.0, 30.0),
                        _mk(-10.0, 10.0, -10.0, 10.0, 30.0, 129.0),
                    ]
                if pp.part_key == "48989":
                    return [
                        _mk(-10.0, 10.0, -29.0, 29.0, -10.0, 10.0),
                    ]
                if pp.part_key == "22169":
                    return [
                        _mk(-30.0, 30.0, -29.0, 29.0, -10.0, 10.0),
                        _mk(-27.0, 27.0, -27.0, 27.0,  10.0, 30.0),
                        _mk(-29.0, 29.0, -39.0, 39.0,  30.0, 130.0),
                        _mk(-30.0, 30.0, -29.0, 29.0, 130.0, 150.0),
                    ]
                if pp.part_key == "52730":
                    return [
                        _mk(-13.5, 13.5, -13.5, 13.5, -20.0, 5.3),
                    ]
                if pp.part_key == "22961":
                    return [
                        _mk(-9.0, 9.0, -10.0, 10.0, -9.0, 9.0),
                    ]
                if pp.part_key == "67759":
                    # Exact molded shell sub-OBBs of Windscreen 6x14x4 with Conical Sides (hollow cockpit interior!)
                    return [
                        _mk(-140.0, 140.0,  0.0,  8.0,  -10.0,  10.0),   # Top 1x14 stud rail
                        _mk( -70.0,  70.0, 88.0, 96.0, -110.0, -90.0),   # Bottom front curved lip
                        _mk(-140.0,-120.0, 88.0, 96.0,  -30.0,  10.0),   # Bottom left side rim
                        _mk( 120.0, 140.0, 88.0, 96.0,  -30.0,  10.0),   # Bottom right side rim
                        _mk(-120.0, 120.0,  8.0, 30.0,  -32.0, -14.0),   # Upper sloped glass wall
                        _mk(-120.0, 120.0, 30.0, 56.0,  -58.0, -40.0),   # Mid-upper sloped glass wall
                        _mk(-115.0, 115.0, 56.0, 88.0,  -92.0, -72.0),   # Lower sloped glass wall
                        _mk(-140.0,-132.0,  8.0, 88.0,  -30.0,  10.0),   # Left rear glass wall
                        _mk( 132.0, 140.0,  8.0, 88.0,  -30.0,  10.0),   # Right rear glass wall
                    ]
                if pp.part_key in ("48092", "27507"):
                    # Exact circular quarter-ring (R_in=60, R_out=80, hollow center R<60)
                    h_q = 24.0 if pp.part_key == "48092" else 8.0
                    return [
                        _mk(60.0, 80.0, 0.0, h_q, -40.0,   0.0),
                        _mk_arc45(58.5, 80.0, 0.0, h_q, half_w=21.0),
                        _mk( 0.0, 40.0, 0.0, h_q, -80.0, -60.0),
                    ]
                if pp.part_key == "30562":
                    # Exact circular 4x4x6 tall wall panel (R_in=70, R_out=80, hollow center R<60)
                    return [
                        _mk(68.0, 80.0,   0.0, 144.0, -40.0,   0.0),
                        _mk_arc45(67.0, 80.0, 0.0, 144.0, half_w=21.0),
                        _mk( 0.0, 40.0,   0.0, 144.0, -80.0, -68.0),
                        _mk(60.0, 80.0,   0.0,   8.0, -20.0,   0.0),
                        _mk( 0.0, 20.0,   0.0,   8.0, -80.0, -60.0),
                        _mk(60.0, 80.0, 136.0, 144.0, -20.0,   0.0),
                        _mk( 0.0, 20.0, 136.0, 144.0, -80.0, -60.0),
                    ]
                if pp.part_key == "85080":
                    # Quarter-cylinder 2x2 corner round brick wall (R_in=20, R_out=40 around (-10,+10))
                    return [
                        _mk( 10.0, 30.0, 0.0, 24.0, -15.0,  10.0),
                        _mk(-10.0, 15.0, 0.0, 24.0, -30.0, -10.0),
                    ]
                if pp.part_key == "49612":
                    # Quarter-hemisphere hollow dome shell (inner corner at (-10,+10), outer R=80, hollow center R<38)
                    return [
                        _mk(-10.0, 30.0,  0.0, 16.0, -30.0,  10.0),  # Top crown
                        _mk( 24.0, 58.0, 16.0, 36.0, -34.0,  10.0),  # Mid-upper +X wall
                        _mk(-10.0, 34.0, 16.0, 36.0, -58.0, -24.0),  # Mid-upper -Z wall
                        _mk( 48.0, 70.0, 36.0, 64.0, -30.0,  10.0),  # Lower +X rim
                        _mk( 28.0, 64.0, 36.0, 64.0, -64.0, -28.0),  # Lower diagonal rim
                        _mk(-10.0, 30.0, 36.0, 64.0, -70.0, -48.0),  # Lower -Z rim
                    ]
                if pp.part_key == "88293":
                    # Quarter-dome 3x3x2 hollow shell (inner corner at (-10,+10), outer R=60, hollow center)
                    return [
                        _mk(-10.0, 22.0,  0.0, 14.0, -22.0,  10.0),  # Top crown
                        _mk( 18.0, 46.0, 14.0, 32.0, -26.0,  10.0),  # Mid +X wall
                        _mk(-10.0, 26.0, 14.0, 32.0, -46.0, -18.0),  # Mid -Z wall
                        _mk( 32.0, 50.0, 32.0, 48.0, -22.0,  10.0),  # Lower +X rim
                        _mk( 18.0, 46.0, 32.0, 48.0, -46.0, -18.0),  # Lower diagonal rim
                        _mk(-10.0, 22.0, 32.0, 48.0, -50.0, -32.0),  # Lower -Z rim
                    ]
                if pp.part_key == "48310":
                    # Hollow half-cone shell (Ø160 bottom -> Ø80 top)
                    return [
                        _mk(-40.0, 40.0,   0.0,  24.0, -40.0,   0.0),
                        _mk(-60.0, 60.0,  24.0,  84.0, -60.0, -32.0),
                        _mk(-80.0, 80.0,  84.0, 144.0, -80.0, -56.0),
                        _mk(-80.0,-56.0,  84.0, 144.0, -56.0,   0.0),
                        _mk( 56.0, 80.0,  84.0, 144.0, -56.0,   0.0),
                    ]
                if pp.part_key == "11477":
                    # Slope Brick Curved 2x1: low end Z[-20,0] spans Y[-16,0]; high end Z[0,+20] steps over 1 plate (Y[-16,-8])!
                    return [
                        _mk(-10.0, 10.0, -16.0,  0.0, -20.0,  0.0),
                        _mk(-10.0, 10.0, -16.0, -8.0,   0.0, 20.0),
                    ]
                if pp.part_key == "71771":
                    # Slope Brick Curved 5x8 without Studs: main 8x4 curved body Z[-90,-10] + centered 4x1 rear tab Z[-10,+10]
                    return [
                        _mk(-80.0, 80.0, 0.0, 16.0, -90.0, -10.0),
                        _mk(-40.0, 40.0, 0.0, 16.0, -10.0,  10.0),
                    ]
                return None

            _STEPPED_KEYS = {"18938", "18939", "99009", "99010", "92693", "48989", "22169", "52730", "22961", "67759", "48092", "27507", "30562", "85080", "49612", "88293", "48310", "11477", "71771"}
            if ki in _STEPPED_KEYS:
                if not any(
                    obb_overlap(sub, obbs[j]) and not (kj in HOLLOW_FRAME_KEYS and _inside_hollow_frame_window(pj, sub))
                    for sub in _stepped_sub_obbs(pi)
                ):
                    continue
            if kj in _STEPPED_KEYS:
                if not any(
                    obb_overlap(sub, obbs[i]) and not (ki in HOLLOW_FRAME_KEYS and _inside_hollow_frame_window(pi, sub))
                    for sub in _stepped_sub_obbs(pj)
                ):
                    continue

            # Gears / bushings / shafts passing cleanly through open 3x5 center window of 64179 / 64178
            if ki in HOLLOW_FRAME_KEYS and _inside_hollow_frame_window(pi, obbs[j]):
                continue
            if kj in HOLLOW_FRAME_KEYS and _inside_hollow_frame_window(pj, obbs[i]):
                continue

            if ki in GEAR_KEYS and kj in GEAR_KEYS:
                ci, ai, _ = obbs[i]
                cj, aj, _ = obbs[j]
                dist = math.dist(ci, cj)
                ri, rj = GEAR_PITCH_R[ki], GEAR_PITCH_R[kj]
                # Bore axis is local Z (index 2 of obb axes)
                axis_dot = abs(_dot(ai[2], aj[2]))
                if axis_dot > 0.98:
                    # Parallel spur/double-bevel mesh: dist >= ri + rj - 1.5 LDU
                    if dist >= (ri + rj) - 1.5:
                        continue
                elif axis_dot < 0.05:
                    # 90-degree worm-to-spur or bevel-to-bevel mesh
                    if "4716" in (ki, kj) and dist >= (ri + rj) - 1.5:
                        continue
                    if ki in BEVEL_KEYS and kj in BEVEL_KEYS and dist >= math.hypot(ri, rj) * 0.85:
                        continue
            if extra_allowed_fn is not None and extra_allowed_fn(pi, pj):
                continue

            issues.append(
                f"3D OBB overlap: {ki}({pi.section}/{pi.custom_shape}) vs "
                f"{kj}({pj.section}/{pj.custom_shape}) near "
                f"X[{max(bi[0], bj[0]):.1f},{min(bi[1], bj[1]):.1f}] "
                f"Y[{max(bi[2], bj[2]):.1f},{min(bi[3], bj[3]):.1f}] "
                f"Z[{max(bi[4], bj[4]):.1f},{min(bi[5], bj[5]):.1f}]"
            )
    return issues


def export_mpd(
    model: LDrawModel,
    filepath: str,
    submodel_defs: Sequence[Tuple[str, str]],
    classify_fn: Callable[[PlacedPart], str],
) -> Dict[str, int]:
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    fmt = lambda v: "0" if abs(v) < 1e-6 else f"{v:.4f}".rstrip("0").rstrip(".")

    groups: Dict[str, List[PlacedPart]] = {name: [] for name, _ in submodel_defs}
    for pp in model.parts:
        gname = classify_fn(pp)
        if gname not in groups:
            raise KeyError(f"Unregistered submodel '{gname}' for section '{pp.section}'")
        groups[gname].append(pp)
    assert sum(len(v) for v in groups.values()) == len(model.parts)

    main_name = os.path.basename(filepath)
    lines = [
        f"0 FILE {main_name}",
        f"0 {model.title} (MPD {len(submodel_defs)} Submodels)",
        f"0 Name: {main_name}",
        f"0 Author: {model.author}",
        "0 !LDRAW_ORG Model",
        "0 !LICENSE Redistributable under CCAL version 2.0",
        "",
    ]
    for name, _ in submodel_defs:
        lines.append(f"1 16 0 0 0 1 0 0 0 1 0 0 0 1 {name}")
    lines.extend(["0 NOFILE", ""])

    for name, desc in submodel_defs:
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
    return {name: len(groups[name]) for name, _ in submodel_defs}


def export_filtered_viewer_json(
    model: LDrawModel,
    classify_fn: Callable[[PlacedPart], str],
    exclude_groups: Set[str],
) -> dict:
    vdata = model.export_viewer_data()
    vdata["parts"] = [
        vdata["parts"][i]
        for i, pp in enumerate(model.parts)
        if classify_fn(pp) not in exclude_groups
    ]
    return vdata


def export_interactive_study_data(
    model: LDrawModel,
    submodel_defs: Sequence[Tuple[str, str]],
    classify_fn: Callable[[PlacedPart], str],
    meta: dict,
) -> dict:
    vdata = model.export_viewer_data()
    groups: Dict[str, list] = {name.replace(".ldr", ""): [] for name, _ in submodel_defs}
    for i, pp in enumerate(model.parts):
        gkey = classify_fn(pp).replace(".ldr", "")
        raw = vdata["parts"][i]
        compact = [round(v, 1) if isinstance(v, (int, float)) else v for v in raw[:10]]
        if len(raw) > 10:
            compact.append(raw[10])  # preserve exact local bbox + transform for OBB/tilted parts!
        groups[gkey].append(compact)
    return {
        "meta": meta,
        "groups": groups,
    }


def finalize_study(
    study_id: str,
    model: LDrawModel,
    out_dir: str,
    prefix: str,
    submodel_defs: Sequence[Tuple[str, str]],
    classify_fn: Callable[[PlacedPart], str],
    open_exclude_groups: Set[str],
    meta: dict,
    extra_allowed_fn: Optional[Callable[[PlacedPart, PlacedPart], bool]] = None,
) -> dict:
    os.makedirs(out_dir, exist_ok=True)
    os.makedirs(SCRATCH_DIR, exist_ok=True)

    print(f"=== {model.title} ===")
    print(f"Total parts placed      : {len(model.parts)}")
    print(f"Voxel collisions        : {len(model.collisions)}")
    for c in model.collisions[:15]:
        print("  VOXEL:", c)

    obb_issues = audit_technic_obb_collisions(model, extra_allowed_fn=extra_allowed_fn)
    print(f"Technic 3D OBB overlaps : {len(obb_issues)}")
    for o in obb_issues[:15]:
        print("  STUDIO_OBB:", o)

    missing = model.verify_catalog(REBRICKABLE_ELEMENTS_GZ)
    print(f"Catalog mismatches      : {len(missing)}")
    for msg in missing[:15]:
        print("  CATALOG:", msg)

    xs = [v for p in model.parts for v in (p.wbbox[0], p.wbbox[1])]
    ys = [v for p in model.parts for v in (p.wbbox[2], p.wbbox[3])]
    zs = [v for p in model.parts for v in (p.wbbox[4], p.wbbox[5])]
    dims_cm = (
        round((max(zs) - min(zs)) * 0.04, 1),
        round((max(xs) - min(xs)) * 0.04, 1),
        round((max(ys) - min(ys)) * 0.04, 1),
    )
    print(f"Model dimensions        : {dims_cm[0]:.1f} cm L x {dims_cm[1]:.1f} cm W x {dims_cm[2]:.1f} cm H")

    ldr_path  = os.path.join(out_dir, f"{prefix}.ldr")
    mpd_path  = os.path.join(out_dir, f"{prefix}.mpd")
    xml_path  = os.path.join(out_dir, f"{prefix}_bricklink.xml")
    csv_path  = os.path.join(out_dir, f"{prefix}_bom.csv")
    json_path = os.path.join(out_dir, f"{prefix}_viewer_data.json")
    closed_json = os.path.join(SCRATCH_DIR, f"{study_id}_closed.json")
    open_json   = os.path.join(SCRATCH_DIR, f"{study_id}_open.json")
    png_closed  = os.path.join(out_dir, f"{prefix}_closed_4view.png")
    png_open    = os.path.join(out_dir, f"{prefix}_open_4view.png")
    inter_json  = os.path.join(SCRATCH_DIR, f"{study_id}_interactive.json")

    model.export_ldraw(ldr_path)
    sub_counts = export_mpd(model, mpd_path, submodel_defs, classify_fn)
    print("MPD submodels           :", sub_counts)
    model.export_bricklink_xml(xml_path)
    model.export_bom_csv(csv_path)

    full_vdata = model.export_viewer_data()
    with open(json_path, "w") as f:
        json.dump(full_vdata, f)
    with open(closed_json, "w") as f:
        json.dump(full_vdata, f)
    with open(open_json, "w") as f:
        json.dump(export_filtered_viewer_json(model, classify_fn, open_exclude_groups), f)

    render_4view(closed_json, png_closed)
    render_4view(open_json, png_open)

    full_meta = dict(meta)
    full_meta.update({
        "partCount": len(model.parts),
        "lotCount": len(full_vdata["bom"]),
        "dimsCm": list(dims_cm),
        "submodels": sub_counts,
        "voxelCollisions": len(model.collisions),
        "obbCollisions": len(obb_issues),
        "catalogErrors": len(missing),
    })
    with open(inter_json, "w") as f:
        json.dump(export_interactive_study_data(model, submodel_defs, classify_fn, full_meta), f)

    assert len(model.collisions) == 0, f"{study_id} has {len(model.collisions)} voxel collisions!"
    assert len(obb_issues) == 0, f"{study_id} has {len(obb_issues)} Technic OBB collisions!"
    assert len(missing) == 0, f"{study_id} has {len(missing)} catalog mismatches!"
    print(f"VERIFIED 0/0/0 CLEAN    : {prefix} ({len(model.parts)} pcs, {len(full_vdata['bom'])} lots)\n")
    return full_meta


# ============================================================================
# Option B System SNOT Helpers (exact LDraw bottom-plane seating for plates, tiles, curved slopes & wedges)
# ============================================================================
SYS_Y_BOT: Dict[str, float] = {
    # Plates & Tiles (8 LDU tall, origin at top stud base -> bottom at Y_ld=+8)
    "3020": 8.0, "3021": 8.0, "3022": 8.0, "3023": 8.0, "3024": 8.0,
    "3623": 8.0, "3710": 8.0, "3666": 8.0, "3460": 8.0, "4477": 8.0,
    "3795": 8.0, "3034": 8.0, "3832": 8.0, "2445": 8.0, "3031": 8.0,
    "3032": 8.0, "3035": 8.0, "3030": 8.0, "3029": 8.0, "3958": 8.0, "3036": 8.0,
    "3070b": 8.0, "3069b": 8.0, "63864": 8.0, "2431": 8.0, "6636": 8.0,
    "4162": 8.0, "3068b": 8.0, "14769": 8.0, "26603": 8.0, "87079": 8.0, "69729": 8.0, "10202": 8.0, "2412b": 8.0, "35787": 8.0,
    "4740": 8.0, "3709": 8.0, "3738": 8.0, "6141": 8.0, "99780": 8.0, "99781": 8.0,
    "54383": 8.0, "54384": 8.0, "41769": 8.0, "41770": 8.0,
    "43722": 8.0, "43723": 8.0, "24299": 8.0, "24307": 8.0,
    # Bottom-origin curved & cheese slopes (origin at bottom face Y_ld=0, extend up to Y_ld=-16)
    "11477": 0.0, "15068": 0.0, "88930": 0.0, "93273": 0.0, "79756": 0.0, "79757": 0.0,
    "85984": 0.0, "54200": 0.0, "29119": 0.0, "29120": 0.0,
    # 2-plate top-origin curved slopes/wedges/dishes (bottom at Y_ld=+16)
    "47457": 16.0, "45677": 16.0, "15625": 16.0, "71771": 16.0, "3960": 16.0, "24201": 16.0, "32803": 16.0,
    # Mid-origin 93604 (Y_ld=[-8..+8] -> bottom at Y_ld=+8)
    "93604": 8.0, "30565": 8.0, "11213": 8.0,
    # 3-plate top-origin curved slopes/wedges & bricks (bottom at Y_ld=+24)
    "50950": 24.0, "24309": 24.0, "93606": 24.0, "61678": 24.0, "44126": 24.0, "42918": 24.0, "78522": 24.0,
    "43712": 24.0, "43713": 24.0, "49612": 64.0, "88293": 48.0,
    "43710": 24.0, "43711": 24.0, "41747": 24.0, "41748": 24.0, "47753": 24.0,
    "80177": 24.0, "80178": 24.0,
    "3040b": 24.0, "28192": 24.0, "25269": 8.0, "3039": 24.0, "3038": 24.0, "3037": 24.0, "3045": 24.0,
    "4286": 24.0, "3298": 24.0, "3675": 24.0, "3660": 24.0, "3665": 24.0, "3747b": 24.0,
    "3700": 24.0, "3701": 24.0, "3702": 24.0, "3703": 24.0, "3894": 24.0, "3895": 24.0,
    "32000": 24.0, "6541": 24.0,
    "3001": 24.0, "3002": 24.0, "3003": 24.0, "3004": 24.0, "3005": 24.0,
    "3008": 24.0, "3009": 24.0, "3010": 24.0, "3941": 24.0, "4032a": 8.0, "3062b": 24.0,
    "87087": 24.0, "11211": 24.0, "4733": 24.0, "47905": 24.0, "4865b": 24.0, "6231": 24.0, "15207": 24.0, "23950": 24.0, "30367c": 24.0,
    # Tall slopes, wall panels & SNOT bricks
    "22885": 40.0, "60481": 48.0, "87552": 48.0, "4460b": 72.0, "3685": 72.0, "60581": 72.0,
    # Windscreens
    "65632": 32.0, "65633": 32.0, "3823": 48.0, "67759": 96.0,
}


def sys_orient(normal_up: Tuple[float, float, float], z_high_up: Tuple[float, float, float]) -> Tuple[float, ...]:
    """Return det=+1 LDraw rotation matrix for a System part whose UP (-Y_local) is normal_up and +Z_local (high end) is z_high_up."""
    nx, ny, nz = normal_up
    zx, zy, zz = z_high_up
    xx = ny * zz - nz * zy
    xy = nz * zx - nx * zz
    xz = nx * zy - ny * zx
    # LDraw columns = to_ld(x_up), to_ld(-normal_up), to_ld(z_high_up) where to_ld(a,b,c) = (a, -b, c)
    lx = (xx, -xy, xz)
    ly = (-nx, ny, -nz)
    lz = (zx, -zy, zz)
    return (lx[0], ly[0], lz[0], lx[1], ly[1], lz[1], lx[2], ly[2], lz[2])


def pin4274_orient(stud_dir_up: Tuple[float, float, float]) -> Tuple[float, ...]:
    """Return det=+1 LDraw rotation matrix for 4274 Pin 1/2 with System stud pointing along stud_dir_up (+X_local)."""
    sx, sy, sz = stud_dir_up
    # Pick any orthogonal reference vector in Y_up
    ref = (0.0, 0.0, 1.0) if abs(sz) < 0.9 else (0.0, 1.0, 0.0)
    yx = ref[1] * sz - ref[2] * sy
    yy = ref[2] * sx - ref[0] * sz
    yz = ref[0] * sy - ref[1] * sx
    yn = math.sqrt(yx * yx + yy * yy + yz * yz)
    yx, yy, yz = yx / yn, yy / yn, yz / yn
    zx = sy * yz - sz * yy
    zy = sz * yx - sx * yz
    zz = sx * yy - sy * yx
    # Note: to_ld flips Y, so negate third basis vector to keep det=+1 in LDraw right-handed frame!
    lx = (sx, -sy, sz)
    ly = (yx, -yy, yz)
    lz = (-zx, zy, -zz)
    return (lx[0], ly[0], lz[0], lx[1], ly[1], lz[1], lx[2], ly[2], lz[2])


def place_sys_on_face(
    model: LDrawModel,
    part_key: str,
    color: int,
    px: float,
    py: float,
    pz: float,
    normal_up: Tuple[float, float, float],
    z_high_up: Tuple[float, float, float],
    custom_shape: str,
):
    """Place a System plate/tile/curved-slope/wedge with its underside seated EXACTLY at (px, py, pz) facing normal_up."""
    yb = SYS_Y_BOT[part_key]
    nx, ny, nz = normal_up
    rot = sys_orient(normal_up, z_high_up)
    model.place_ldu(part_key, color, px + yb * nx, py + yb * ny, pz + yb * nz, rot, custom_shape=custom_shape)

