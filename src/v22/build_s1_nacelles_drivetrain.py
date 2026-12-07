"""
V-22 Osprey Study 1 (v22_s1):
Twin Tilting Nacelles + Internal AE1107C Turboshafts + Cross-Wing Interconnect Driveshaft
(NO wing structure, NO rotor blades/hub/spinner — isolated propulsion & drivetrain lab).

Scale: ~1:22 Drivetrain Bench Scale (52 studs / 41.6 cm span between nacelle centerlines).
Colors: Laboratory palette (LBG frame, DBG gearboxes, Yellow bevels/couplings, Red AE1107C engine,
        Blue conversion actuators, Orange conversion spindles, White removable cutaway cowlings).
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
    LBG,
    ORANGE,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_LONG_X,
    R_LONG_Z,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    R_RIB_Y,
    R_RIB_YZ,
    RED,
    ROT_Y,
    WHITE,
    YELLOW,
    finalize_study,
    rot_x_mat,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_banco_trasmissione.ldr",    "Banco laboratorio, Midwing Gearbox (MWGB) e supporti cuscinetto lungo l'asse alare (senza ala)"),
    ("sub_albero_interconnessione.ldr", "Albero di interconnessione coassiale (Black + giunti Yellow) e ingranaggi TAGB/MWGB"),
    ("sub_nacella_sx_struttura.ldr",  "Nacella Sinistra cava (gabbia LBG + AE1107C Red + TAGB/PRGB DBG + attuatore Blue)"),
    ("sub_nacella_dx_struttura.ldr",  "Nacella Destra cava (gabbia LBG + AE1107C Red + TAGB/PRGB DBG + attuatore Blue)"),
    ("sub_carenatura_sx.ldr",         "Carenatura esterna sottile Sinistra (White, rimovibile con 1 clic)"),
    ("sub_carenatura_dx.ldr",         "Carenatura esterna sottile Destra (White, rimovibile con 1 clic)"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Interconnect Shaft":
        return "sub_albero_interconnessione.ldr"
    if sec == "Nacelle Port":
        return "sub_nacella_sx_struttura.ldr"
    if sec == "Nacelle Starboard":
        return "sub_nacella_dx_struttura.ldr"
    if sec == "Cowling Port":
        return "sub_carenatura_sx.ldr"
    if sec == "Cowling Starboard":
        return "sub_carenatura_dx.ldr"
    return "sub_banco_trasmissione.ldr"


def build_s1_nacelles_drivetrain() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Study 1 - Nacelle, Motori AE1107C e Trasmissione Passante (senza ala e rotori)",
        author="Antigravity LEGO CAD",
    )

    Y_PIVOT = 18.75   # Interconnect & nacelle tilt pivot height (plates -> -150 LDU)
    Y_ENG   = 10.75   # Engine centerline parallel below pylon shaft (-86 LDU; 64 LDU below Y_PIVOT)

    # ========================================================================
    # 1. Static Bench, MWGB, Shaft Bearing Supports & Conversion Spindles
    # ========================================================================
    m.next_step("Banco laboratorio, Midwing Gearbox (MWGB) e perni di conversione", "Lab Bench & MWGB")

    # Open LBG lab rail spanning sx = -23 .. +23 (Z = -2 .. +3)
    m.fill_layer({(sx, sz): LBG for sx in range(-23, 23) for sz in (-1, 0, 1, 2)}, sy0=0, kind="plate", grain="x")
    m.fill_layer({(sx, sz): DBG for sx in range(-23, 23) for sz in (0, 1)}, sy0=1, kind="plate", grain="x")

    # Pedestal towers supporting Interconnect Shaft bearings & MWGB at sx = -22, -15, -8, -3, +2, +7, +14, +21
    # Note: 3700 at sy=17..20 puts pinhole right at sy=18.75 = Y_PIVOT with bore along X when high_dir="px"!
    for sx_p, col_top, col_col in (
        (-22, ORANGE, LBG),   # Port conversion spindle mount
        (-15, DBG,    LBG),   # Port single bearing pedestal
        (-8,  DBG,    LBG),   # Port double bearing pedestal
        (-3,  DBG,    DBG),   # MWGB left wall
        ( 2,  DBG,    DBG),   # MWGB right wall
        ( 7,  DBG,    LBG),   # Starboard double bearing pedestal
        (14,  DBG,    LBG),   # Starboard single bearing pedestal
        (21,  ORANGE, LBG),   # Starboard conversion spindle mount
    ):
        for sy_c in range(2, 17, 3):
            m.fill_layer({(sx_p, 0): col_col, (sx_p, 1): col_col}, sy0=sy_c, kind="brick", grain="z")
        m.place_grid("3700", col_top, sx_p, 17, 0, high_dir="px")  # X bore on sy=18.75, Z=0..2!

    # Midwing Gearbox (MWGB) open housing & rotor-brake tower (sx = -2..+2, clearing Z=0..3 gear cavity!)
    m.fill_layer({(sx, sz): DBG for sx in (-2, -1, 0, 1) for sz in (0, 1, 2)}, sy0=14, kind="plate", grain="x")
    m.fill_layer({(sx, sz): DBG for sx in (-2, -1, 0, 1) for sz in (0, 1, 2)}, sy0=15, kind="plate", grain="x")
    m.fill_layer({(sx, sz): DBG for sx in (-2, -1, 0, 1) for sz in (3,)}, sy0=14, kind="brick", grain="x")
    m.place_grid("3701", DBG, -2, 17, 3, high_dir="pz")  # rear MWGB Z-bore wall supporting mwgb_acc_axle (sy=18.75, sz=3)!
    # Rotor brake assembly (Orange disc + Black caliper atop rear MWGB tower at sy=20..24, Z=2..4)
    m.fill_layer({(sx, sz): DBG for sx in (-2, -1, 0, 1) for sz in (2, 3)}, sy0=21, kind="plate", grain="x")
    m.place_grid("3941", ORANGE, -1, 22, 2, high_dir="pz")
    m.place_grid("3069b", BLACK, -1, 25, 2, high_dir="pz")

    # ========================================================================
    # 2. Continuous Cross-Wing Interconnect Driveshaft + TAGB Pivot Bevels
    # ========================================================================
    m.next_step("Albero di interconnessione coassiale e ingranaggi conici 90 deg", "Interconnect Shaft")

    # 5 collinear non-overlapping axle segments covering X = [-520, +520] (cz = 1.0, cy = 18.75)
    for cx_a, ak in ((-22.0, "3707"), (-12.0, "3708"), (0.0, "3708"), (12.0, "3708"), (22.0, "3707")):
        m.place_free(ak, BLACK, cx_stud=cx_a, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_PIN_X, custom_shape="interconnect_axle")

    # Yellow flexible couplings (59443) strictly in open bays between pedestals!
    for cx_j in (-18.0, -6.0, 6.0, 18.0):
        m.place_free("59443", YELLOW, cx_stud=cx_j, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="flex_coupling")

    # Yellow spacing bushes flanking MWGB & conversion spindles
    for cx_b in (-16.0, -9.0, -3.5, 3.5, 9.0, 16.0):
        m.place_free("3713", YELLOW, cx_stud=cx_b, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="bush")

    # Center MWGB bevel gear pair driving accessory/brake shaft toward +Z
    m.place_free("32270", YELLOW, cx_stud=0.0, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="gear_mwgb_x")
    m.place_free("32270", YELLOW, cx_stud=1.0, cy_plate=Y_PIVOT, cz_stud=2.0, rot=R_GEAR_Z, custom_shape="gear_mwgb_z")
    m.place_free("32062", BLACK,  cx_stud=1.0, cy_plate=Y_PIVOT, cz_stud=3.0, rot=R_PIN_Z,  custom_shape="mwgb_acc_axle")

    # Left & Right TAGB Coaxial Tilt-Pivot Bevel Gears (cx = ±24.5, cz = 1.0)
    m.place_free("32270", YELLOW, cx_stud=-24.5, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="gear_tagb_in_L")
    m.place_free("32270", YELLOW, cx_stud= 24.5, cy_plate=Y_PIVOT, cz_stud=1.0, rot=R_GEAR_X, custom_shape="gear_tagb_in_R")

    # ========================================================================
    # 3 & 4. Left & Right Hollow Nacelles (Cage + TAGB + AE1107C + PRGB + Actuator)
    # ========================================================================
    R_DRUM_Z = rot_x_mat(90.0)  # horizontal round turbine barrel along Z!

    def build_nacelle(side: int):
        is_port = (side == -1)
        sec_str = "Nacelle Port" if is_port else "Nacelle Starboard"
        sec_cowl = "Cowling Port" if is_port else "Cowling Starboard"
        sx_c = -26 if is_port else 25
        cx_mid = sx_c + 0.5   # -25.5 Left, +25.5 Right!
        sx_in = -24 if is_port else 23
        sx_out = -28 if is_port else 27
        sx_rib_x = (sx_out + 1) if is_port else (sx_out - 1)  # 1 stud inside outer rail (-27 / +26), strictly above engine!
        sx_rail_lo, sx_rail_hi = min(sx_in, sx_out), max(sx_in, sx_out)

        m.next_step(f"Nacella {'Sinistra' if is_port else 'Destra'}: TAGB, AE1107C & PRGB", sec_str)

        # A) Lightweight Hollow LBG Technic Side Frames (Y = 21.25 / 16.25 -> 40 LDU vertical pitch matching 32523 3L ribs!)
        m.place_free("32278", LBG, cx_stud=sx_out + 0.5, cy_plate=21.25, cz_stud=-3.5, rot=R_LONG_Z, custom_shape="nac_rail_hi")
        m.place_free("32524", LBG, cx_stud=sx_out + 0.5, cy_plate=21.25, cz_stud=7.5,  rot=R_LONG_Z, custom_shape="nac_rail_hi")
        m.place_free("32278", LBG, cx_stud=sx_out + 0.5, cy_plate=16.25, cz_stud=-3.5, rot=R_LONG_Z, custom_shape="nac_rail_lo")
        m.place_free("32524", LBG, cx_stud=sx_out + 0.5, cy_plate=16.25, cz_stud=7.5,  rot=R_LONG_Z, custom_shape="nac_rail_lo")
        # Splices & vertical ribs on sx_rib_x (-27/+26), pinned cleanly into sx_out (-28/+27)!
        m.place_free("32523", DBG, cx_stud=sx_rib_x + 0.5, cy_plate=21.25, cz_stud=4.5, rot=R_LONG_Z, custom_shape="nac_splice")
        m.place_free("32523", DBG, cx_stud=sx_rib_x + 0.5, cy_plate=16.25, cz_stud=4.5, rot=R_LONG_Z, custom_shape="nac_splice")
        px_r = 0.5 * (sx_out + sx_rib_x + 1.0)
        for sz_sp in (3, 4, 5):
            m.place_free("2780", BLACK, cx_stud=px_r, cy_plate=21.25, cz_stud=sz_sp + 0.5, rot=R_PIN_X, custom_shape="pin_x")
            m.place_free("2780", BLACK, cx_stud=px_r, cy_plate=16.25, cz_stud=sz_sp + 0.5, rot=R_PIN_X, custom_shape="pin_x")
        for sz_rib in (-10, -5, 1, 9):
            m.place_free("32523", LBG, cx_stud=sx_rib_x + 0.5, cy_plate=18.75, cz_stud=sz_rib + 0.5, rot=R_RIB_Y, custom_shape="nac_rib")
            m.place_free("2780", BLACK, cx_stud=px_r, cy_plate=21.25, cz_stud=sz_rib + 0.5, rot=R_PIN_X, custom_shape="pin_x")
            m.place_free("2780", BLACK, cx_stud=px_r, cy_plate=16.25, cz_stud=sz_rib + 0.5, rot=R_PIN_X, custom_shape="pin_x")

        # Inner Nacelle Side Frame at sx_in (split cleanly around Z=0..2 conversion spindle port!)
        m.place_free("32524", LBG, cx_stud=sx_in + 0.5, cy_plate=21.25, cz_stud=-7.5, rot=R_LONG_Z, custom_shape="nac_rail_in_fwd")
        m.place_free("32524", LBG, cx_stud=sx_in + 0.5, cy_plate=16.25, cz_stud=-7.5, rot=R_LONG_Z, custom_shape="nac_rail_in_fwd")
        m.place_free("32524", LBG, cx_stud=sx_in + 0.5, cy_plate=21.25, cz_stud=7.5,  rot=R_LONG_Z, custom_shape="nac_rail_in_aft")
        m.place_free("32524", LBG, cx_stud=sx_in + 0.5, cy_plate=16.25, cz_stud=7.5,  rot=R_LONG_Z, custom_shape="nac_rail_in_aft")

        # Bottom Nacelle Frame Belly tying left & right walls together (sy = 6..8, cleanly below AE1107C!)
        m.fill_layer({(sx, sz): DBG for sx in range(sx_rail_lo, sx_rail_hi + 1) for sz in (-10, -5, 4, 9)}, sy0=6, kind="plate", grain="x")
        m.fill_layer({(sx, sz): LBG for sx in (sx_out, sx_in) for sz in range(-10, 11) if sz not in (0, 1, 2) or sx == sx_out}, sy0=7, kind="plate", grain="z")
        for sz_b in (-10, -5, 9):
            m.fill_layer({(sx_out, sz_b): LBG, (sx_in, sz_b): LBG}, sy0=8, kind="brick", grain="z")
            m.fill_layer({(sx_out, sz_b): LBG, (sx_in, sz_b): LBG}, sy0=11, kind="plate", grain="z")

        # B) Tilt-Axis Gearbox (TAGB) + Pylon Driveshaft + Nose PRGB + Exposed Rotor Stub (NO rotor!)
        m.place_grid("6541", DBG, sx_c, 17, -10, high_dir="pz")  # PRGB front bearing (Z[-200,-180])
        m.place_grid("6541", DBG, sx_c, 17,  -6, high_dir="pz")  # PRGB rear bearing (Z[-120,-100], clear of transfer gears!)
        m.place_grid("6541", DBG, sx_c, 17,   1, high_dir="pz")  # TAGB aft thrust bearing (Z[20,40])
        m.place_free("3708", BLACK, cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=-6.5, rot=R_PIN_Z, custom_shape="pylon_driveshaft")
        m.place_free("3713", YELLOW, cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=-11.5, rot=R_GEAR_Z, custom_shape="prgb_output_stub_collar")
        m.place_free("32270", YELLOW, cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=0.0, rot=R_GEAR_Z, custom_shape="gear_tagb_pylon")

        # PRGB Reduction Stage & Transfer Drive (28.28 LDU 90-deg bevels + 32062 2L vertical drop axle!)
        m.place_free("32270", YELLOW, cx_stud=cx_mid, cy_plate=Y_PIVOT, cz_stud=-8.5, rot=R_GEAR_Z, custom_shape="gear_prgb_hi")
        m.place_free("32270", YELLOW, cx_stud=cx_mid, cy_plate=16.25,   cz_stud=-7.5, rot=R_GEAR_Y, custom_shape="gear_prgb_xfer_hi")
        m.place_free("32270", YELLOW, cx_stud=cx_mid, cy_plate=13.25,   cz_stud=-7.5, rot=R_GEAR_Y, custom_shape="gear_prgb_xfer_lo")
        m.place_free("32062", BLACK,  cx_stud=cx_mid, cy_plate=14.75,   cz_stud=-7.5, rot=R_PIN_Y,  custom_shape="prgb_drop_axle")

        # C) Internal Rolls-Royce AE1107C Turboshaft Engine (Red core + DBG intake/diffuser + IR exhaust, sz = -7 .. +10)
        m.place_free("32270", YELLOW, cx_stud=cx_mid, cy_plate=Y_ENG, cz_stud=-6.5, rot=R_GEAR_Z, custom_shape="gear_eng_out")
        m.place_free("3707",  BLACK,  cx_stud=cx_mid, cy_plate=Y_ENG, cz_stud=-3.0, rot=R_PIN_Z,  custom_shape="eng_main_axle")
        # Engine front & rear 1x1 mounts (DBG 6541 at sz = -5 and +7, sy = 9..12 -> pinhole 10.75 = Y_ENG!)
        m.place_grid("6541", DBG, sx_c, 9, -5, high_dir="pz")
        m.place_grid("6541", DBG, sx_c, 9,  7, high_dir="pz")
        for cz_d, col_d in ((-2.5, RED), (-1.2, ORANGE), (0.1, RED), (1.4, RED), (2.7, DBG), (4.0, RED), (5.3, DBG)):
            m.place_free("3941", col_d, cx_stud=cx_mid, cy_plate=Y_ENG, cz_stud=cz_d, rot=R_DRUM_Z, custom_shape="ae1107c_core")
        # Rear IR Exhaust Suppressor Box Duct (sz = +8..+11, DBG + Black)
        m.fill_layer({(sx, sz): DBG for sx in (sx_c - 1, sx_c, sx_c + 1) for sz in (8, 9, 10)}, sy0=9, kind="plate", grain="z")
        m.fill_layer({(sx, sz): BLACK for sx in (sx_c - 1, sx_c, sx_c + 1) for sz in (8, 9, 10)}, sy0=12, kind="plate", grain="z")

        # D) Blue Hydraulic Conversion Tilt Actuator beneath Conversion Spindle (Z = -4..+2, sy = 9..15)
        sx_act = (sx_in + 1) if is_port else (sx_in - 1)
        m.fill_layer({(sx_act, -3): ORANGE, (sx_act, -2): BLUE, (sx_act, -1): BLUE, (sx_act, 0): BLUE}, sy0=9, kind="brick", grain="z")
        m.place_free("4519", BLACK, cx_stud=sx_act + 0.5, cy_plate=13.5, cz_stud=1.0, rot=R_PIN_Z, custom_shape="conv_actuator_ram")

        # E) Thin 1-Click Removable White Cutaway Nacelle Cowling (`sub_carenatura_*.ldr`)
        m.next_step(f"Carenatura esterna {'Sinistra' if is_port else 'Destra'} rimovibile con 1 clic", sec_cowl)
        sx_cowl_ext = (sx_out - 1) if is_port else (sx_out + 1)
        for sy_w in range(10, 23, 3):
            m.fill_layer({(sx_cowl_ext, sz): WHITE for sz in range(-9, 9)}, sy0=sy_w, kind="brick", grain="z")
        m.fill_layer({(sx, sz): WHITE for sx in range(min(sx_cowl_ext, sx_out), max(sx_cowl_ext, sx_out) + 1) for sz in range(-9, 9)}, sy0=23, kind="plate", grain="z")
        h_in = "px" if is_port else "nx"
        for sz_c in range(-8, 8, 2):
            sx_s = sx_cowl_ext if is_port else (sx_cowl_ext - 1)
            if m.is_free(sx_s, sx_s + 2, 24, 26, sz_c, sz_c + 2):
                m.place_grid("15068", WHITE, sx_s, 24, sz_c, high_dir=h_in)
        m.fill_layer({(sx, sz): WHITE for sx in (sx_c - 1, sx_c, sx_c + 1) for sz in range(-9, -4)}, sy0=24, kind="tile", grain="z")

    build_nacelle(-1)  # Port (SX)
    build_nacelle(+1)  # Starboard (DX)
    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Study 1: Twin Nacelles & Interconnect Drivetrain.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "s1_nacelles_drivetrain"))
    args = parser.parse_args()

    model = build_s1_nacelles_drivetrain()
    meta = {
        "id": "s1",
        "title": "Studio 1: Nacelle, Motori AE1107C & Trasmissione Passante",
        "subtitle": "Scala ~1:22 · Senza ala né rotori · Turboshaft Red, Ingranaggi Yellow, Attuatori Blue",
        "scale": "~1:22",
        "exclusions": ["Nessuna ala (solo supporti/banco MWGB)", "Nessun rotore/mozzo/spinner (solo perno PRGB uscente)"],
        "pivotY": 150.0,
        "pivotZ": 20.0,
    }
    finalize_study(
        study_id="v22_s1",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_s1_nacelles_drivetrain",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_carenatura_sx.ldr", "sub_carenatura_dx.ldr"},
        meta=meta,
    )


if __name__ == "__main__":
    main()
