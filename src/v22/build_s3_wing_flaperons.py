"""
V-22 Osprey Study 3 (v22_s3):
Hollow 2-Spar Semi-Wing + Dual Independent FBW Actuated Flaperons
(Fly-By-Wire ONLY: dedicated local rear-spar actuators + Orange FCC bus, ZERO mechanical stick linkage).

Scale: ~1:15 Wing Lab Scale (Right semi-wing 42 studs = 33.6 cm span, 20 studs = 16.0 cm chord).
Colors: Laboratory palette (LBG/DBG 2-spar torsion box & 7 hollow ribs, White removable top skin,
        Orange FBW electrical bus & empty shaft rings, Blue local actuators, Yellow actuator horns/clamps 32064a,
        Red Inboard & Outboard Flaperons, Green root FCC junction box).
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import (
    BLACK,
    BLUE,
    DBG,
    GREEN,
    LBG,
    ORANGE,
    R_GEAR_X,
    R_LONG_X,
    R_PIN_X,
    R_RIB_YZ,
    RED,
    WHITE,
    YELLOW,
    finalize_study,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_struttura_semiala.ldr", "Scatola alare cava a 2 longheroni, 7 centine, bus FBW Orange, anelli albero & corpi attuatori Blue"),
    ("sub_attuatori_fbw.ldr",     "Biellismi mobili degli attuatori FBW locali (aste/manovelle Yellow, zero rinvio meccanico alla cabina)"),
    ("sub_flaperon_interno.ldr",  "Flaperon Interno Red (sx=5..20) incernierato su morsetti 32064a"),
    ("sub_flaperon_esterno.ldr",  "Flaperon Esterno Red (sx=22..38) incernierato su morsetti 32064a"),
    ("sub_pelle_sup_int.ldr",     "Pannello superiore sottile Interno (White, rimovibile con 1 clic)"),
    ("sub_pelle_sup_est.ldr",     "Pannello superiore sottile Esterno (White, rimovibile con 1 clic)"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "FBW Actuators":
        return "sub_attuatori_fbw.ldr"
    if sec == "Flaperon Inboard":
        return "sub_flaperon_interno.ldr"
    if sec == "Flaperon Outboard":
        return "sub_flaperon_esterno.ldr"
    if sec == "Top Skin Inboard":
        return "sub_pelle_sup_int.ldr"
    if sec == "Top Skin Outboard":
        return "sub_pelle_sup_est.ldr"
    return "sub_struttura_semiala.ldr"


def build_s3_wing_flaperons() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Study 3 - Semiala Cava con Flaperoni FBW & Attuatori Locali (no stick)",
        author="Antigravity LEGO CAD",
    )

    Y_SPAR_HI = 18.75   # -150 LDU (upper spar chord)
    Y_SPAR_LO = 13.75   # -110 LDU (lower spar chord; 5.0 plates = 40.0 LDU pitch -> exact 32523 rib holes!)
    Y_HINGE   = 14.75   # -118 LDU (flaperon hinge axis)
    Z_HINGE   = 15.0    # 300.0 LDU

    def spar_x(pk: str, col: int, sx0: int, nL: int, cy: float, sz: int, tag: str):
        return m.place_free(pk, col, cx_stud=sx0 + nL * 0.5, cy_plate=cy, cz_stud=sz + 0.5, rot=R_LONG_X, custom_shape=tag)

    # ========================================================================
    # 1. Hollow 2-Spar Composite Box + 7 Ribs + Empty Shaft Rings + FBW Bus + Local Actuators
    # ========================================================================
    m.next_step("Scatola alare 2 longheroni, 7 centine, bus FBW Orange (nessun collegamento meccanico cabina)", "Wing Structure")

    # Root Lab Pedestal & Flight Control Computer (FCC) FBW Junction Box (sx = -2 .. +3)
    m.fill_layer({(sx, sz): DBG for sx in range(-2, 4) for sz in range(2, 15)}, sy0=0, kind="plate", grain="x")
    for sy_p in range(1, 10, 3):
        m.fill_layer({(sx, sz): LBG for sx in (-1, 0, 1) for sz in (4, 12)}, sy0=sy_p, kind="brick", grain="z")
    m.fill_layer({(sx, sz): LBG for sx in range(-1, 4) for sz in range(3, 14)}, sy0=10, kind="plate", grain="x")
    # Pure FBW Junction Box at root (Green FCC node + Orange fiber-optic bus along sz=6, zero mechanical rods/gears leaving root!)
    m.fill_layer({(0, 5): GREEN, (1, 5): GREEN, (0, 6): ORANGE, (1, 6): ORANGE}, sy0=13, kind="brick", grain="x")
    m.fill_layer({(sx, 6): ORANGE for sx in range(2, 36)}, sy0=12, kind="plate", grain="x")

    # Thin 1-Plate Lower Aerodynamic Wing Skin (White, sy = 11, sz = 2..13 [recessed cove sz=13..14 for flaperons!])
    m.fill_layer({(sx, sz): WHITE for sx in range(2, 41) for sz in range(2, 13)}, sy0=11, kind="plate", grain="x")

    # Leading-Edge D-Nose Fairing (White curved slopes 11477 upper + 24201 lower along sz = 0..4, sx = 2..40)
    for sx_le in range(2, 40, 2):
        m.fill_layer({(sx_le, 2): WHITE, (sx_le + 1, 2): WHITE, (sx_le, 3): WHITE, (sx_le + 1, 3): WHITE}, sy0=12, kind="brick", grain="x")
        m.place_grid("24201", WHITE, sx_le,     12, 0, high_dir="pz")
        m.place_grid("24201", WHITE, sx_le + 1, 12, 0, high_dir="pz")
        m.place_grid("11477", WHITE, sx_le,     19, 0, high_dir="pz")
        m.place_grid("11477", WHITE, sx_le + 1, 19, 0, high_dir="pz")
    m.fill_layer({(sx, sz): WHITE for sx in range(2, 40) for sz in (2, 3)}, sy0=15, kind="brick", grain="x")
    m.fill_layer({(sx, sz): WHITE for sx in range(2, 40) for sz in (1, 2, 3)}, sy0=18, kind="plate", grain="x")
    m.fill_layer({(sx, sz): WHITE for sx in range(2, 40) for sz in (2, 3)},    sy0=19, kind="plate", grain="x")
    m.fill_layer({(sx, sz): WHITE for sx in range(2, 40) for sz in (2, 3)},    sy0=20, kind="tile",  grain="x")

    # Twin Spars (Front sz=4 Black + Rear sz=12 DBG) spanning sx = 2..40 (15L + 13L + 10? -> 15L(2..17) + 15L(17..32) + 9L(32..41))
    spar_segs = [(2, 15, "32278"), (17, 15, "32278"), (32, 9, "40490")]
    spar_splices = [15, 30]  # bays between ribs (4, 10, 16, 21, 27, 33, 39) -> wait 15 hits 16? No, 15+3=18 -> splice 15,16,17!
    # Shift joints cleanly to open bays between ribs (4, 10, 16, 21, 27, 33, 39):
    # Use 11L(2..13 -> joint 12|13, splice 11..14 bay 10-16!), 15L(13..28 -> joint 27|28? Put 13..26 13L -> joint 25|26, splice 24..27! Wait 27 is rib!),
    # 13L(2..15 -> 14|15), 11L(15..26 -> joint 25|26, 21<25<27 -> put 11L(2..13) + 11L(13..24) + 15L(24..39)!):
    # Joints: 12|13 (splice 11..14 strictly inside bay 10..16!), 23|24 (splice 22..25 strictly inside bay 21..27!) -> ZERO rib clash!
    spar_segs = [(2, 11, "32525"), (13, 11, "32525"), (24, 15, "32278")]  # sx = 2..39!
    spar_splices = [11, 22]

    from common import R_PIN_Z
    for sz_sp, sz_adj, col_sp, tag_sp in ((4, 5, BLACK, "front_spar"), (12, 11, DBG, "rear_spar")):
        for sx0, nL, pk in spar_segs:
            spar_x(pk, col_sp, sx0, nL, Y_SPAR_HI, sz_sp, tag_sp)
            spar_x(pk, col_sp, sx0, nL, Y_SPAR_LO, sz_sp, tag_sp)
        pz_s = 0.5 * (sz_sp + sz_adj + 1.0)
        for s_sp in spar_splices:
            spar_x("32523", LBG, s_sp, 3, Y_SPAR_HI, sz_adj, "spar_splice")
            spar_x("32523", LBG, s_sp, 3, Y_SPAR_LO, sz_adj, "spar_splice")
            for k in range(3):
                m.place_free("2780", BLACK, cx_stud=s_sp + k + 0.5, cy_plate=Y_SPAR_HI, cz_stud=pz_s, rot=R_PIN_Z, custom_shape="pin_z")
                m.place_free("2780", BLACK, cx_stud=s_sp + k + 0.5, cy_plate=Y_SPAR_LO, cz_stud=pz_s, rot=R_PIN_Z, custom_shape="pin_z")

    # 7 Hollow Wing Ribs at sx = 4, 10, 16, 21, 27, 33, 39 (vertical LBG 32523 at sz=5 & 11, chord plates between sz=5..12)
    RIB_SXS = (4, 10, 16, 21, 27, 33, 39)
    for sx_r in RIB_SXS:
        # Vertical Technic posts inside Front & Rear Spar holes (sz=5 & sz=11, Y=16.25 spanning 13.75..18.75)
        for sz_p, pz_pin in ((5, 5.0), (11, 12.0)):
            m.place_free("32523", LBG, cx_stud=sx_r + 0.5, cy_plate=16.25, cz_stud=sz_p + 0.5, rot=R_RIB_YZ, custom_shape="wing_rib_post")
            m.place_free("2780", BLACK, cx_stud=sx_r + 0.5, cy_plate=Y_SPAR_HI, cz_stud=pz_pin, rot=R_PIN_Z, custom_shape="pin_z")
            m.place_free("2780", BLACK, cx_stud=sx_r + 0.5, cy_plate=Y_SPAR_LO, cz_stud=pz_pin, rot=R_PIN_Z, custom_shape="pin_z")
        # Top & Bottom Hollow Rib Chords (sy=19 top chord flush under sy=20 skin, sy=12 bottom chord avoiding Orange bus)
        m.fill_layer({(sx_r, sz): LBG for sz in range(6, 11)}, sy0=19, kind="plate", grain="z")
        m.fill_layer({(sx_r, sz): LBG for sz in range(7, 11)}, sy0=12, kind="plate", grain="z")
        # Empty Interconnect Driveshaft Bearing Saddle Ring (Orange arch at sz=8..10, showing empty shaft corridor — NO shaft!)
        if sx_r in (4, 16, 27, 39):
            m.place_grid("3700", ORANGE, sx_r, 13, 8, high_dir="px")  # Z=8..10, empty center bore at Y=14.75!

    # Wingtip End Cap Rib fairing at sx = 40..42 (White aerodynamic cap, ready for tilt pylon)
    m.fill_layer({(40, sz): LBG for sz in range(3, 14)}, sy0=12, kind="brick", grain="z")
    m.fill_layer({(40, sz): LBG for sz in range(3, 14)}, sy0=15, kind="brick", grain="z")
    m.fill_layer({(41, sz): WHITE for sz in range(2, 15)}, sy0=13, kind="brick", grain="z")

    # 4 Dedicated Local FBW Actuator Housings mounted aft of Rear Spar at bay centers sx = 7, 13 (Inb), 24, 30 (Outb)!
    ACT_SXS = (7, 13, 24, 30)
    for sx_a in ACT_SXS:
        # Blue fixed FBW actuator housing cleanly inside Rear Spar bay (sz=8..11), ending in Blue 6541 bore at sy=15..18 (pinhole 16.75)
        for sy_a in (15, 16):
            m.fill_layer({(sx_a, sz): BLUE for sz in (8, 9, 10, 11)}, sy0=sy_a, kind="plate", grain="z")
        m.place_grid("6541", BLUE, sx_a, 15, 13, high_dir="pz")
        m.fill_layer({(sx_a, 7): ORANGE}, sy0=15, kind="plate", grain="z")

    # ========================================================================
    # 2. Moving FBW Actuator Rams / Output Cranks (`sub_attuatori_fbw.ldr`)
    # ========================================================================
    R_RIB_YZ_UP = (1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0)  # L=+Y_up(-z_local), thk=X, holes=Z
    m.next_step("Aste attuatori FBW locali e leve comando (Yellow, zero link verso cabina)", "FBW Actuators")
    for sx_a in ACT_SXS:
        # Yellow 3L pushrod 4519 (Rebrickable Yellow!) emerging from Blue 6541 bore (cy=16.75) cleanly above flap_axle (14.75)
        m.place_free("4519",  YELLOW, cx_stud=sx_a + 0.5, cy_plate=16.75,   cz_stud=13.75, rot=R_PIN_Z,     custom_shape="fbw_ram")
        m.place_free("41677", YELLOW, cx_stud=sx_a + 0.5, cy_plate=Y_HINGE, cz_stud=15.0,  rot=R_RIB_YZ_UP, custom_shape="fbw_horn")

    # ========================================================================
    # 3 & 4. Inboard & Outboard Red Flaperons (`32064a` Hinged on Continuous X-Axles at Z=300)
    # ========================================================================
    def build_flaperon(name_it: str, sec_name: str, sx0: int, sx1: int, clamp_sxs: tuple, is_inb: bool):
        m.next_step(name_it, sec_name)
        span = sx1 - sx0  # 15 studs Inboard (5..20 -> 12L+3L) or 16 studs Outboard (22..38 -> 12L+4L)
        m.place_free("3708", BLACK, cx_stud=sx0 + 6.0, cy_plate=Y_HINGE, cz_stud=Z_HINGE, rot=R_PIN_X, custom_shape="flap_axle")
        if span == 15:
            m.place_free("4519", BLACK, cx_stud=sx0 + 13.5, cy_plate=Y_HINGE, cz_stud=Z_HINGE, rot=R_PIN_X, custom_shape="flap_axle")
        else:
            m.place_free("3705", BLACK, cx_stud=sx0 + 14.0, cy_plate=Y_HINGE, cz_stud=Z_HINGE, rot=R_PIN_X, custom_shape="flap_axle")
        for sx_c in clamp_sxs:
            # 32064a (1x2 axle brick) rotated high_dir="px" -> spans sx_c..sx_c+1, sy=13..16, sz=14..16 (hole at Z=300!)
            m.place_grid("32064a", YELLOW, sx_c, 13, 14, high_dir="px")
        # Yellow end-collars keeping flaperons axially captive
        m.place_free("3713", YELLOW, cx_stud=sx0 + 0.5, cy_plate=Y_HINGE, cz_stud=Z_HINGE, rot=R_GEAR_X, custom_shape="flap_bush")
        m.place_free("3713", YELLOW, cx_stud=sx1 - 0.5, cy_plate=Y_HINGE, cz_stud=Z_HINGE, rot=R_GEAR_X, custom_shape="flap_bush")
        # Hollow aerofoil flaperon body (Red plates/tiles, sz = 16..20, top flush with sy=17, recessed gap on sz=14..16!)
        m.fill_layer({(sx, sz): RED for sx in range(sx0, sx1) for sz in (16, 17, 18, 19)}, sy0=13, kind="plate", grain="x")
        m.fill_layer({(sx, sz): RED for sx in range(sx0, sx1) for sz in (16, 17, 18)},     sy0=14, kind="plate", grain="x")
        m.fill_layer({(sx, sz): RED for sx in range(sx0, sx1) for sz in (16, 17, 18)},     sy0=15, kind="plate", grain="x")
        m.fill_layer({(sx, sz): RED for sx in range(sx0, sx1) for sz in (16, 17)},         sy0=16, kind="plate", grain="x")
        m.fill_layer({(sx, sz): YELLOW for sx in range(sx0, sx1) for sz in (19,)},         sy0=14, kind="tile",  grain="x")

    build_flaperon("Flaperon Interno FBW (sx=5..20)",  "Flaperon Inboard",   5, 20, (8, 17), True)
    build_flaperon("Flaperon Esterno FBW (sx=22..38)", "Flaperon Outboard", 22, 38, (26, 35), False)

    # ========================================================================
    # 5 & 6. Thin 1-Click Removable Upper Wing Skin Panels (`White`)
    # ========================================================================
    for name_it, sec_name, sx0, sx1 in (
        ("Pannello Superiore Interno rimovibile con 1 clic", "Top Skin Inboard",  4, 21),
        ("Pannello Superiore Esterno rimovibile con 1 clic", "Top Skin Outboard", 21, 40),
    ):
        m.next_step(name_it, sec_name)
        m.fill_layer({(sx, sz): WHITE for sx in range(sx0, sx1) for sz in range(4, 14)}, sy0=20, kind="plate", grain="x")
        m.fill_layer({(sx, sz): WHITE for sx in range(sx0, sx1) for sz in range(4, 13)}, sy0=21, kind="tile",  grain="x")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Study 3: Hollow Semi-Wing & FBW Flaperons.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "s3_wing_flaperons"))
    args = parser.parse_args()

    model = build_s3_wing_flaperons()
    meta = {
        "id": "s3",
        "title": "Studio 3: Semiala Cava & Flaperoni FBW con Attuatori Locali",
        "subtitle": "Scala ~1:15 · Nessuno stick cabina (puro Fly-By-Wire) · 2 longheroni + 7 centine + flaperoni ind.",
        "scale": "~1:15",
        "exclusions": ["Nessun rinvio meccanico verso la cabina (puro bus FBW Orange + attuatori locali Blue)"],
        "hingeZ": 300.0,
        "hingeY": 118.0,
    }
    finalize_study(
        study_id="v22_s3",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_s3_wing_flaperons",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_pelle_sup_int.ldr", "sub_pelle_sup_est.ldr"},
        meta=meta,
    )


if __name__ == "__main__":
    main()
