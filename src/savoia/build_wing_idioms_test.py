#!/usr/bin/env python3
"""
Savoia S.21F Parasol Wing v4 — Fixed sweep sign (swept BACKWARD), flush
wedge-tapered wingtips, closed root seam, and verified directly on the
real LeoCAD orthographic top-view render.
"""
import os
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if os.path.join(REPO_ROOT, "src") not in sys.path:
    sys.path.insert(0, os.path.join(REPO_ROOT, "src"))

from ldraw_engine import LDrawModel
from snot_idioms import (
    I3,
    PLATE,
    STUD,
    LocalFrame,
    build_twin_hilt_struts,
    mat_mul,
    rot_y,
    rot_z,
)

C_RED = 4
C_GREEN = 2
C_DBG = 72


def build_savoia_wing_v4() -> LDrawModel:
    m = LDrawModel("Savoia S.21F Wing v4 (Real-Render Verified)")

    # 1. Central Parasol Hub (4 studs wide x 6 studs chord, closed root)
    m.place_ldu("3031", C_RED, 0.0, 0.0, -STUD, rot=I3)                          # 4x4 front-center
    m.place_ldu("3020", C_RED, 0.0, 0.0, +2.0 * STUD, rot=I3)                    # 2x4 trailing center
    m.place_ldu("87079", C_RED, 0.0, PLATE, 0.0, rot=I3)                         # 2x4 smooth center tile
    m.place_ldu("15068", C_RED, -STUD, PLATE, -2.0 * STUD, rot=I3)               # LE curved slope
    m.place_ldu("15068", C_RED, +STUD, PLATE, -2.0 * STUD, rot=I3)
    m.place_ldu("3023", C_DBG, -STUD, PLATE, +1.5 * STUD, rot=I3)                # engine mount
    m.place_ldu("3023", C_DBG, +STUD, PLATE, +1.5 * STUD, rot=I3)

    # 2. Left & Right Hinged Swept Half-Wings
    # NOTE: In LDraw (+Y down, -Z forward/nose, +Z aft/tail),
    # positive rot_y(+side * sweep_deg) sweeps the wing BACKWARD (+Z)!
    sweep_deg = 9.0
    dihedral_deg = 1.5
    straight_span = 12

    for side in (-1, 1):
        # Overlap root_x slightly inward (1.8 studs) so rotated half-wing meets center hub with zero V-gap
        root_x = side * 1.8 * STUD
        R = mat_mul(rot_y(+side * sweep_deg), rot_z(side * dihedral_deg))
        wf = LocalFrame(root_x, 0.0, 0.0, rot_world=R)

        # Structural 6-stud-chord plate core (Z = -2, 0, +2 studs)
        for row_z in (-2.0 * STUD, 0.0, +2.0 * STUD):
            wf.place(m, "3034", C_RED, side * 4.0 * STUD, 0.0, row_z)   # 2x8
            wf.place(m, "3020", C_RED, side * 10.0 * STUD, 0.0, row_z)  # 2x4

        # Airfoil top skin: leading/trailing 15068 + central 2x6 smooth tiles
        for s_idx in range(0, straight_span, 2):
            lx = side * (s_idx + 1.0) * STUD
            wf.place(m, "15068", C_RED, lx, PLATE, -2.0 * STUD, local_rot=I3)
            wf.place(m, "15068", C_RED, lx, PLATE, +2.0 * STUD, local_rot=rot_y(180))
        wf.place(m, "69729", C_RED, side * 3.0 * STUD, PLATE, 0.0)
        wf.place(m, "69729", C_RED, side * 9.0 * STUD, PLATE, 0.0)

        # Flush Tapered Elliptical Wingtip (lx = 12..16 studs) — zero detached parts!
        # Mid & trailing 2x4 base plates extending to lx = 16 studs
        wf.place(m, "3020", C_RED, side * 14.0 * STUD, 0.0, 0.0)         # 2x4 mid-tip (Z=-1..+1)
        wf.place(m, "3020", C_RED, side * 14.0 * STUD, 0.0, +2.0 * STUD) # 2x4 trailing tip (Z=+1..+3)

        # Leading-edge flush 3x2 wedge plate (`43723` right / `43722` left) tapering smoothly from Z=-3 to Z=-1
        w32 = "43723" if side == 1 else "43722"
        wf.place(m, w32, C_RED, side * 13.5 * STUD, 0.0, -2.0 * STUD, local_rot=rot_y(-90 * side))

        # Top smooth curved skin over the tapered tip
        wf.place(m, "15068", C_RED, side * 13.0 * STUD, PLATE, 0.0, local_rot=I3)
        wf.place(m, "15068", C_RED, side * 13.0 * STUD, PLATE, +2.0 * STUD, local_rot=rot_y(180))
        wf.place(m, "11477", C_RED, side * 15.0 * STUD, PLATE, 0.0, local_rot=I3)
        wf.place(m, "15068", C_RED, side * 15.0 * STUD, PLATE, +2.0 * STUD, local_rot=rot_y(180))

        # Wingtip nav light at outer trailing corner
        nav_col = C_RED if side == -1 else C_GREEN
        wf.place(m, "3070b", nav_col, side * 16.5 * STUD, 0.0, +2.0 * STUD)

        # Underwing twin-hilt float struts at ~60% span
        fx, fy, fz = wf.to_world(side * 9.0 * STUD, -PLATE, 0.0)
        build_twin_hilt_struts(m, x=fx, y_bottom=fy, z_front=fz - STUD, z_rear=fz + STUD, color=C_RED)

    return m


if __name__ == "__main__":
    model = build_savoia_wing_v4()
    out_dir = os.path.join(REPO_ROOT, "porco_rosso", "lego_s21")
    os.makedirs(out_dir, exist_ok=True)
    out_mpd = os.path.join(out_dir, "savoia_wing_idioms_v4.mpd")
    model.export_ldraw(out_mpd)
    print(f"Saved {out_mpd} with {len(model.parts)} parts.")
