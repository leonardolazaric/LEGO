"""
Shared CAD & Audit Utilities for Leonardo AW609 / BA609 Mechanical LEGO Technic Models.

Registers newly verified official LDraw + Rebrickable compact parts without modifying
existing V-22 study files:
  - 58120     : Electric Power Functions Medium Motor (3x3x6 studs, LBG 71 / DBG 72)
  - 6610      : Technic Steering Link 4L (60.0 LDU center-to-center, Black 0 / LBG 71)
  - 75535     : Technic Pin Connector Round 2L (R=10.0 LDU coaxial hollow sleeve, Red 4 / LBG 71)
  - 18654     : Technic Pin Connector Round 1L (R=9.0 LDU coaxial bearing/collar)
  - 18947     : Technic Transmission Driving Ring 3L (DBG 72)
  - 92693_ext : Technic Mini Linear Actuator 92693c01-f2 (extended 180.0 LDU, LBG 71, RB 92693)

Provides strict 0/0/0 (voxel, 15-axis OBB SAT, Rebrickable catalog) + N/N physical
connectivity auditing and multi-submodel BrickLink Studio MPD export.
"""

from __future__ import annotations

import json
import math
import os
import sys
from collections import deque
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src"))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src", "v22"))

import common as v22_common
from ldraw_engine import (
    BLACK,
    BLUE,
    DBG,
    GREEN,
    LBG,
    ORANGE,
    PARTS,
    RED,
    WHITE,
    YELLOW,
    LDrawModel,
    PartSpec,
    PlacedPart,
    mat_mul3,
    rot_x_mat,
    rot_y_mat,
    rot_z_mat,
)

# Point Rebrickable catalog to workspace scratch/catalog/elements.csv.gz
REBRICKABLE_ELEMENTS_GZ = os.path.join(_REPO_ROOT, "scratch", "catalog", "elements.csv.gz")

# ============================================================================
# Register Official LDraw + Rebrickable Compact AW609 Parts (verified .dat)
# ============================================================================

AW609_EXTRA_PARTS: Dict[str, PartSpec] = {
    "58120": PartSpec(
        "58120.dat", "58120", "58120c01",
        "Electric Power Functions Medium Motor (3x3x6)",
        (-29.0, 29.0, -29.0, 30.0, 0.0, 120.0), (3, 7, 6),
        shape="motor_pf_m_58120", solid_voxels=False,
    ),
    "6610": PartSpec(
        "6610.dat", "6610", "6610",
        "Technic Steering Link 4L (60 LDU Dog-Bone / Pitch Link)",
        (-10.0, 10.0, -6.0, 6.0, -10.0, 70.0), (1, 2, 4),
        shape="ball_link_4l", solid_voxels=False,
    ),
    "75535": PartSpec(
        "75535.dat", "75535", "75535",
        "Technic Pin Connector Round 2L (Coaxial Hollow Sleeve)",
        (-20.0, 20.0, -10.0, 10.0, -10.0, 10.0), (2, 2, 1),
        shape="coax_sleeve_2l", solid_voxels=False,
    ),
    "18654": PartSpec(
        "18654.dat", "18654", "18654",
        "Technic Pin Connector Round 1L (Coaxial Bearing Collar)",
        (-9.0, 9.0, -10.0, 10.0, -9.0, 9.0), (1, 2, 1),
        shape="coax_collar_1l", solid_voxels=False,
    ),
    "18947": PartSpec(
        "18947.dat", "18947", "18947",
        "Technic Driving Ring 3L",
        (-18.0, 18.0, -18.0, 18.0, -28.0, 28.0), (2, 4, 3),
        shape="driving_ring_3l", solid_voxels=False,
    ),
    "92693_ext": PartSpec(
        "92693c01-f2.dat", "92693", "92693c01",
        "Technic Mini Linear Actuator (Extended 180 LDU)",
        (-30.0, 30.0, -10.0, 10.0, -9.0, 189.0), (3, 2, 10),
        shape="mini_linear_actuator", solid_voxels=False,
    ),
    "2817": PartSpec(
        "2817.dat", "2817", "2817",
        "Plate 2 x 2 with Two Pin Holes",
        (-20.0, 20.0, -4.0, 20.0, -20.0, 20.0), (2, 3, 2),
        shape="plate_2x2_holes", solid_voxels=False,
    ),
    "cada_jv5043_body": PartSpec(
        "cada_jv5043_body.dat", "cada_jv5043_body", "cada_jv5043",
        "CaDA Micro Motor JV5043 Housing (2x3x5-plate, 3rd-party PF)",
        (-20.0, 20.0, -24.0, 20.0, 0.0, 63.0), (2, 5, 3),
        shape="motor_cada_jv5043_body", solid_voxels=False,
    ),
    "cada_jv5043_hub": PartSpec(
        "cada_jv5043_hub.dat", "cada_jv5043_hub", "cada_jv5043",
        "CaDA Micro Motor JV5043 Orange Rotating Output Hub (3rd-party PF)",
        (-9.0, 9.0, -9.0, 9.0, -20.0, 0.0), (1, 2, 1),
        shape="motor_cada_jv5043_hub", solid_voxels=False,
    ),
    "18938": PartSpec(
        "18938.dat", "18938", "18938",
        "Technic Turntable 60 Tooth Top (Hollow Swashplate Rotating Ring)",
        (-77.0, 77.0, -30.0, 10.0, -77.0, 77.0), (8, 5, 8),
        shape="turntable_60t_top", solid_voxels=False,
    ),
    "18939": PartSpec(
        "18939.dat", "18939", "18939",
        "Technic Turntable 60 Tooth Bottom (Hollow Swashplate Non-Rot Ring)",
        (-67.0, 67.0, -5.0, 30.0, -67.0, 67.0), (7, 4, 7),
        shape="turntable_60t_bot", solid_voxels=False,
    ),
    "50451": PartSpec(
        "50451.dat", "50451", "50451",
        "Technic Axle 16L (Central Coaxial Collective Pushrod)",
        (-160.0, 160.0, -6.0, 6.0, -6.0, 6.0), (16, 1, 1),
        shape="axle", solid_voxels=False,
    ),
    "3737": PartSpec(
        "3737.dat", "3737", "3737",
        "Technic Axle 10L (Hollow Rotating Mast Torque Shaft)",
        (-100.0, 100.0, -6.0, 6.0, -6.0, 6.0), (10, 1, 1),
        shape="axle", solid_voxels=False,
    ),
}

THIRD_PARTY_PART_KEYS = {"cada_jv5043_body", "cada_jv5043_hub"}
CUSTOM_PARTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts")


def filter_third_party_catalog_msgs(missing: List[str]) -> List[str]:
    """Keep strict Rebrickable validation on all LEGO parts; exclude explicitly registered CaDA 3rd-party motors."""
    return [m for m in missing if not any(k in m for k in THIRD_PARTY_PART_KEYS)]


def inline_custom_parts_in_mpd(path: str) -> None:
    """Append local custom .dat subfiles (e.g. CaDA JV5043) as standard MPD 0 FILE blocks for LeoCAD/Studio."""
    with open(path, "r", encoding="utf-8") as f:
        txt = f.read()
    appended = []
    for k in sorted(THIRD_PARTY_PART_KEYS):
        dat = f"{k}.dat"
        if dat in txt and f"0 FILE {dat}" not in txt:
            dat_path = os.path.join(CUSTOM_PARTS_DIR, dat)
            if os.path.isfile(dat_path):
                with open(dat_path, "r", encoding="utf-8") as df:
                    body = df.read().strip()
                appended.append(f"\n0 FILE {dat}\n{body}\n0 NOFILE\n")
    if appended:
        # Ensure first file in an .ldr converted to .mpd has 0 FILE header if needed
        if not txt.lstrip().startswith("0 FILE "):
            base = os.path.basename(path)
            txt = f"0 FILE {base}\n" + txt + "\n0 NOFILE\n"
        with open(path, "w", encoding="utf-8") as f:
            f.write(txt + "".join(appended))


PARTS.update(AW609_EXTRA_PARTS)

# Register new parts in V-22 OBB audit sets
v22_common.CONNECTOR_KEYS.update({"58120", "75535", "18654", "18947", "92693_ext", "2817", "cada_jv5043_body", "cada_jv5043_hub"})
v22_common.BALL_LINK_KEYS.update({"6610"})
v22_common.CLUTCH_KEYS.update({"18947", "75535", "18654"})


# ============================================================================
# Exact 3D Vector & Frame Helpers (det = +1 right-handed LDraw matrices)
# ============================================================================

def vec_norm(v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    l = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) or 1.0
    return (v[0] / l, v[1] / l, v[2] / l)


def vec_cross(a: Tuple[float, float, float], b: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def orient_axes(
    lx_ld: Tuple[float, float, float],
    ly_ld: Tuple[float, float, float],
    lz_ld: Tuple[float, float, float],
) -> Tuple[float, ...]:
    """Build det=+1 LDraw rotation matrix whose columns are local X, Y, Z expressed in LDraw world (Y-down)."""
    ex = vec_norm(lx_ld)
    ey = vec_norm(ly_ld)
    ez = vec_norm(lz_ld)
    return (
        ex[0], ey[0], ez[0],
        ex[1], ey[1], ez[1],
        ex[2], ey[2], ez[2],
    )


# Standard exact LDraw orientations (Y-down internal, designer inputs are Y-up!)
R_ID          = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
R_BEAM_Z_HY   = R_ID
R_BEAM_X_HY   = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
R_BEAM_X_HZ   = orient_axes((0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0))
R_BEAM_Z_HX   = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
R_BEAM_Y_HX   = orient_axes((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
R_BEAM_Y_HZ   = orient_axes((-1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
R_PIN_X       = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
R_PIN_Y       = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
R_PIN_Z       = (0.0, 0.0, -1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0)
R_GEAR_Z      = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
R_GEAR_X      = (0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0)
R_GEAR_Y      = (1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0)
# 58120 PF Medium Motor: output axle at Z=0, body extends Z=[0..+120]
R_MOT_UP      = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))   # Output UP (+Y_up), body DOWN
R_MOT_DOWN    = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0,  1.0), (0.0, -1.0, 0.0))  # Output DOWN (-Y_up), body UP
R_MOT_FWD     = orient_axes((1.0, 0.0, 0.0), (0.0, 1.0, 0.0),  (0.0, 0.0, 1.0))   # Output FWD (-Z), body AFT (+Z)
R_MOT_AFT     = orient_axes((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0))  # Output AFT (+Z), body FWD (-Z)
R_MOT_PX      = orient_axes((0.0, 0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))   # Output +X, body -X
R_MOT_MX      = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))   # Output -X, body +X


def link_from_to(
    p1_up: Tuple[float, float, float],
    p2_up: Tuple[float, float, float],
    normal_hint_ld: Tuple[float, float, float] = (0.0, 1.0, 0.0),
) -> Tuple[float, float, float, Tuple[float, ...]]:
    """
    Exact placement for steering ball links (6610, 32293, 32005a) whose socket 1 is at local (0,0,0)
    and socket 2 is at local (0,0,+L) along +Z_local. Returns (tx, ty_up, tz, rot).
    """
    dx = p2_up[0] - p1_up[0]
    dy_up = p2_up[1] - p1_up[1]
    dz = p2_up[2] - p1_up[2]
    ez = vec_norm((dx, -dy_up, dz))  # LDraw Y-down
    # Build orthogonal ey close to normal_hint_ld
    dot = ez[0] * normal_hint_ld[0] + ez[1] * normal_hint_ld[1] + ez[2] * normal_hint_ld[2]
    if abs(dot) > 0.95:
        normal_hint_ld = (1.0, 0.0, 0.0)
    ex = vec_norm(vec_cross(normal_hint_ld, ez))
    ey = vec_norm(vec_cross(ez, ex))
    return p1_up[0], p1_up[1], p1_up[2], orient_axes(ex, ey, ez)


def actuator_92693_from_to(
    p_trun_up: Tuple[float, float, float],
    p_eye_up: Tuple[float, float, float],
    trunnion_axis_ld: Tuple[float, float, float] = (1.0, 0.0, 0.0),
) -> Tuple[float, float, float, Tuple[float, ...]]:
    """
    Exact placement for Mini-LA 92693c01-f1 / 92693c01-f2:
    local origin (0,0,0) = trunnion center (mounting pins along local X at ±20),
    local (0,0,+120 or +180) = piston eye (pinhole along local X).
    """
    dx = p_eye_up[0] - p_trun_up[0]
    dy_up = p_eye_up[1] - p_trun_up[1]
    dz = p_eye_up[2] - p_trun_up[2]
    ez = vec_norm((dx, -dy_up, dz))
    ex = vec_norm(trunnion_axis_ld)
    ey = vec_norm(vec_cross(ez, ex))
    ex = vec_norm(vec_cross(ey, ez))
    return p_trun_up[0], p_trun_up[1], p_trun_up[2], orient_axes(ex, ey, ez)


def beam_from_to(
    p1_up: Tuple[float, float, float],
    p2_up: Tuple[float, float, float],
    hole_axis_ld: Tuple[float, float, float],
) -> Tuple[float, float, float, Tuple[float, ...]]:
    """Exact placement for centered Technic beam (32523, 32316, etc.) running from p1 to p2."""
    dx = p2_up[0] - p1_up[0]
    dy_up = p2_up[1] - p1_up[1]
    dz = p2_up[2] - p1_up[2]
    ez = vec_norm((dx, -dy_up, dz))
    ey = vec_norm(hole_axis_ld)
    ex = vec_norm(vec_cross(ey, ez))
    return (
        0.5 * (p1_up[0] + p2_up[0]),
        0.5 * (p1_up[1] + p2_up[1]),
        0.5 * (p1_up[2] + p2_up[2]),
        orient_axes(ex, ey, ez),
    )


def towball_6628_pointing(dir_ball_up: Tuple[float, float, float]) -> Tuple[float, ...]:
    """
    6628.dat has friction pin along -X_local ([-18..0]) and towball at +X_local (+10..+20, ball center near +10/+15).
    Actually in V-22 (build_n3): R_TOWBALL_PX = orient_axes((-1,0,0),(0,1,0),(0,0,-1)) means ball is at -X_local!
    Let's verify: local -X points toward dir_ball_up!
    """
    bx, by_up, bz = vec_norm(dir_ball_up)
    # Local -X = (bx, -by_up, bz) => local +X = (-bx, by_up, -bz)
    ex = (-bx, by_up, -bz)
    ref = (0.0, 1.0, 0.0) if abs(by_up) < 0.9 else (0.0, 0.0, 1.0)
    ez = vec_norm(vec_cross(ex, ref))
    ey = vec_norm(vec_cross(ez, ex))
    return orient_axes(ex, ey, ez)


# ============================================================================
# Connectivity & Full 0/0/0 Audit + Export Pipeline
# ============================================================================

def audit_physical_connectivity(model: LDrawModel, tol_ldu: float = 2.5) -> Tuple[int, List[str]]:
    n = len(model.parts)
    if n == 0:
        return 0, []
    adj: List[List[int]] = [[] for _ in range(n)]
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


def audit_and_export_aw609(
    model: LDrawModel,
    out_dir: str,
    prefix: str,
    submodel_defs: Sequence[Tuple[str, str]],
    classify_fn: Callable[[PlacedPart], str],
    meta: dict,
    extra_allowed_fn: Optional[Callable[[PlacedPart, PlacedPart], bool]] = None,
) -> dict:
    os.makedirs(out_dir, exist_ok=True)

    print(f"=== {model.title} ===")
    print(f"Total parts placed      : {len(model.parts)}")
    print(f"Voxel collisions        : {len(model.collisions)}")
    for c in model.collisions[:20]:
        print("  VOXEL:", c)

    obb_issues = v22_common.audit_technic_obb_collisions(model, extra_allowed_fn=extra_allowed_fn)
    print(f"Technic 3D OBB overlaps : {len(obb_issues)}")
    for o in obb_issues[:25]:
        print("  STUDIO_OBB:", o)

    missing = filter_third_party_catalog_msgs(model.verify_catalog(REBRICKABLE_ELEMENTS_GZ))
    print(f"Catalog mismatches      : {len(missing)}")
    for msg in missing[:20]:
        print("  CATALOG:", msg)

    conn_count, disc = audit_physical_connectivity(model, tol_ldu=2.5)
    print(f"Physical connectivity   : {conn_count}/{len(model.parts)} connected (floating={len(disc)})")
    for d in disc[:20]:
        print("  FLOATING:", d)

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
    inter_path = os.path.join(out_dir, f"{prefix}_interactive.json")

    model.export_ldraw(ldr_path)
    inline_custom_parts_in_mpd(ldr_path)
    sub_counts = v22_common.export_mpd(model, mpd_path, submodel_defs, classify_fn)
    inline_custom_parts_in_mpd(mpd_path)
    print("MPD submodels           :", sub_counts)
    model.export_bricklink_xml(xml_path)
    model.export_bom_csv(csv_path)

    full_vdata = model.export_viewer_data()
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(full_vdata, f)

    full_meta = dict(meta)
    full_meta.update({
        "partCount": len(model.parts),
        "lotCount": len(full_vdata["bom"]),
        "dimsCm": list(dims_cm),
        "submodels": sub_counts,
        "voxelCollisions": len(model.collisions),
        "obbCollisions": len(obb_issues),
        "catalogErrors": len(missing),
        "connectedParts": conn_count,
        "floatingParts": len(disc),
    })
    inter_data = v22_common.export_interactive_study_data(model, submodel_defs, classify_fn, full_meta)
    with open(inter_path, "w", encoding="utf-8") as f:
        json.dump(inter_data, f)

    assert len(model.collisions) == 0, f"Has {len(model.collisions)} voxel collisions!"
    assert len(obb_issues) == 0, f"Has {len(obb_issues)} Technic OBB collisions!"
    assert len(missing) == 0, f"Has {len(missing)} catalog mismatches!"
    assert len(disc) == 0, f"Has {len(disc)} floating parts!"
    print(f"VERIFIED 0/0/0 + {conn_count}/{len(model.parts)} CLEAN : {prefix}\n")
    return full_meta
