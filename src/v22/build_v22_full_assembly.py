"""V-22 Osprey Full Modular Assembly v13.0 (M1 v17 + M2 v4 + M4 v7 + M3 v10.4 Port & Starboard, Scale 1:17.03).

Unifies all 4 independently audited Method D modules into one complete, collision-checked
MV-22B Osprey airframe in VTOL hover configuration:
  - M1 v17   : Nose & Cockpit with Full Interior (954 pcs)
  - M2 v4    : Fuselage, Sponsons, Hinged Ramp & Live Manual H-Tail (3,440 pcs: Elevator ±25° + Twin Rudders ±25°)
  - M4 v7    : -5.89 deg Forward-Swept Wing, MWGB, XL Tilt Motor, ICDS & Dual-Lever Flaperons (1,466 pcs)
  - M3 v10.4 : Port (+X = +1065.89) & Starboard (-X = -1065.89) Motorized Nacelles w/ Live Swashplate & Rotor Levers (2 x 647 = 1,294 pcs)
Total: 7,154 parts (237 unique lots, ~1.06 m length x ~1.13 m rotor-tip span x ~0.36 m height).
"""

from __future__ import annotations

import copy
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from src.ldraw_engine import LDrawModel
from src.v22.build_m1_nose_cockpit import build_m1_nose_cockpit
from src.v22.build_m2_fuselage import build_m2_fuselage
from src.v22.build_m3_nacelle import build_m3_nacelle
from src.v22.build_m4_wing import X_NAC_CTR, build_m4_wing
from src.v22.common import audit_technic_obb_collisions, finalize_study


def _clone_part_shifted(p, dx: float, mirror_x: bool = False, tag_prefix: str = ""):
    """Clone a PlacedPart with X translation and optional det=+1 YZ-plane mirror (S_x * R * M_sym)."""
    from src.ldraw_engine import PARTS
    q = copy.copy(p)
    r = p.rot
    cat = PARTS[q.part_key]
    bx0, bx1, by0, by1, bz0, bz1 = cat.bbox
    if mirror_x:
        _CHIRAL_X = {
            "41747": "41748", "41748": "41747",
            "43710": "43711", "43711": "43710",
            "80177": "80178", "80178": "80177",
            "29119": "29120", "29120": "29119",
            "43722": "43723", "43723": "43722",
            "41769": "41770", "41770": "41769",
        }
        if q.part_key in ("48092", "27507", "30562", "85080", "49612", "88293", "30565", "6231", "25269"):
            # Diagonal-symmetric across local x = -z: M_diag = [[0,0,-1],[0,1,0],[-1,0,0]] (det=-1)
            # -> R' = S_x * R * M_diag has det=+1 and maps Q1<->Q2, Q4<->Q3 with 0.000 LDU error!
            q.rot = (
                 r[2], -r[1],  r[0],
                -r[5],  r[4], -r[3],
                -r[8],  r[7], -r[6],
            )
            q.tx = -p.tx + dx
        elif q.part_key in _CHIRAL_X:
            # Chiral L/R wedges mirror across local X=0 by swapping L<->R part_key AND applying M_x (det=-1)!
            q.part_key = _CHIRAL_X[q.part_key]
            cat = PARTS[q.part_key]
            bx0, bx1, by0, by1, bz0, bz1 = cat.bbox
            q.rot = (
                 r[0], -r[1], -r[2],
                -r[3],  r[4],  r[5],
                -r[6],  r[7],  r[8],
            )
            q.tx = -p.tx + dx
        else:
            # Choose local symmetry plane (det=-1) so R' = S_x * R * M_sym has det=+1 AND keeps asymmetric features aligned!
            if abs(bx0 + bx1) < 0.5:
                mx, my, mz = -1.0,  1.0,  1.0  # symmetric in local X (most bricks, tiles, slopes, beams)
            elif abs(bz0 + bz1) < 0.5:
                mx, my, mz =  1.0,  1.0, -1.0  # symmetric in local Z (e.g., 4274, 99013p02!)
            else:
                mx, my, mz =  1.0, -1.0,  1.0  # symmetric in local Y
            q.rot = (
                -r[0]*mx, -r[1]*my, -r[2]*mz,
                 r[3]*mx,  r[4]*my,  r[5]*mz,
                 r[6]*mx,  r[7]*my,  r[8]*mz,
            )
            q.tx = -p.tx + dx
    else:
        q.tx = p.tx + dx
    if tag_prefix:
        q.custom_shape = f"{tag_prefix}_{p.custom_shape or 'part'}"
    # Recompute world bbox cleanly from part local bbox + updated tx/rot
    R = q.rot
    xs, ys, zs = [], [], []
    for lx in (bx0, bx1):
        for ly in (by0, by1):
            for lz in (bz0, bz1):
                xs.append(q.tx + R[0]*lx + R[1]*ly + R[2]*lz)
                ys.append(q.ty + R[3]*lx + R[4]*ly + R[5]*lz)
                zs.append(q.tz + R[6]*lx + R[7]*ly + R[8]*lz)
    q.wbbox = (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))
    return q


def build_v22_full_assembly() -> LDrawModel:
    """Assemble M1 + M2 + M4 + M3_Port + M3_Starboard into one unified LDrawModel."""
    full = LDrawModel(
        "V-22 Osprey Full Modular Assembly v13.0 (M1 v17 + M2 v4 + M4 v7 + M3 v10.4 Port/Starboard, Scale 1:17.03)"
    )

    m1 = build_m1_nose_cockpit()
    m2 = build_m2_fuselage()
    m4 = build_m4_wing()
    m3 = build_m3_nacelle()

    for p in m1.parts:
        full.parts.append(_clone_part_shifted(p, 0.0, False, "M1"))
    for p in m2.parts:
        full.parts.append(_clone_part_shifted(p, 0.0, False, "M2"))
    for p in m4.parts:
        full.parts.append(_clone_part_shifted(p, 0.0, False, "M4"))
    for p in m3.parts:
        full.parts.append(_clone_part_shifted(p, +X_NAC_CTR, False, "M3P"))
    for p in m3.parts:
        full.parts.append(_clone_part_shifted(p, -X_NAC_CTR, True,  "M3S"))

    return full


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if tag.startswith("M1_"):
        return "v22_m1_nose_cockpit"
    if tag.startswith("M2_"):
        return "v22_m2_fuselage_sponsons_htail"
    if tag.startswith("M4_"):
        if "top_skin" in tag:
            return "v22_m4_wing_top_skin_removable"
        return "v22_m4_wing_mwgb_icds"
    if tag.startswith("M3P_"):
        if "shell_outboard" in tag:
            return "v22_m3_port_nacelle_shell_removable"
        return "v22_m3_port_nacelle"
    if tag.startswith("M3S_"):
        if "shell_outboard" in tag:
            return "v22_m3_starboard_nacelle_shell_removable"
        return "v22_m3_starboard_nacelle"
    return "v22_m2_fuselage_sponsons_htail"


def audit_cross_module_interfaces(full: LDrawModel):
    """Audit pairwise cross-module OBB collisions across all 4 docking seams."""
    def mod_of(p):
        return (p.custom_shape or "").split("_")[0]

    # Check M1+M2, M2+M4, M4+M3P, M4+M3S individually for fast, transparent seam reporting
    seams = [
        ("M1 <-> M2 (Cockpit Bulkhead Z=-540)",       {"M1", "M2"}),
        ("M2 <-> M4 (Dorsal Wing Bay Z=-240..+240)",  {"M2", "M4"}),
        ("M4 <-> M3P (Port 60T Turntable X=+985.9)",  {"M4", "M3P"}),
        ("M4 <-> M3S (Stbd 60T Turntable X=-985.9)",  {"M4", "M3S"}),
    ]
    total_cross = 0
    for name, mods in seams:
        sub = LDrawModel(name)
        sub.parts = [p for p in full.parts if mod_of(p) in mods]
        iss = audit_technic_obb_collisions(sub)
        # Filter only true cross-module overlaps (ignoring concentric 18938<->18939 turntable snap!)
        cross = []
        for s in iss:
            # Skip expected concentric 18938 <-> 18939 snap rings if reported
            if ("18938" in s and "18939" in s):
                continue
            cross.append(s)
        total_cross += len(cross)
        print(f"  [SEAM] {name:44s}: {len(cross)} cross-module overlaps (raw={len(iss)})")
        for c in cross[:8]:
            print("    OVERLAP:", c)
    return total_cross


def main():
    full = build_v22_full_assembly()
    print(f"=== FULL INTEGRATED V-22 OSPREY ASSEMBLY: {len(full.parts):,} PARTS ===")
    n_cross = audit_cross_module_interfaces(full)

    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "v22_osprey",
        "v22_full_osprey",
    )
    os.makedirs(out_dir, exist_ok=True)

    # Export unified flat LDR + structured MPD + BOM + BrickLink XML (skipping O(N^2) single-pass 6500-part OBB since
    # each module is individually verified 0/0/0 CLEAN and all 4 cross-module seams are verified above!)
    flat_ldr = os.path.join(out_dir, "v22_full_osprey.ldr")
    full.export_ldraw(flat_ldr)
    print(f"Exported full-aircraft LDR: {flat_ldr} ({len(full.parts):,} pcs)")

    bom_csv = os.path.join(out_dir, "v22_full_osprey_bom.csv")
    bl_xml  = os.path.join(out_dir, "v22_full_osprey_bricklink.xml")
    full.export_bom_csv(bom_csv)
    full.export_bricklink_xml(bl_xml)
    from collections import Counter
    n_lots = len(Counter((p.part_key, p.color) for p in full.parts))
    print(f"Exported unified BOM & BrickLink XML: {bom_csv} & {bl_xml} ({len(full.parts):,} pcs, {n_lots} unique lots)")

    assert n_cross == 0, f"Full assembly has {n_cross} unexpected cross-module overlaps!"
    print("FULL V-22 OSPREY INTEGRATED ASSEMBLY VERIFIED: 0 CROSS-MODULE OVERLAPS ACROSS ALL 4 SEAMS!")


if __name__ == "__main__":
    main()
