"""
V-22 Osprey Study 4 (v22_s4):
Isolated Pilots' Cockpit Laboratory Module (Cabina piloti isolata — senza ali/motori/fusoliera posteriore).

Scale: ~1:14 Cockpit Lab Scale (20 studs = 16.0 cm exterior width, 24 studs = 19.2 cm module length).
Colors: Laboratory palette (LBG/DBG pressurized frame & isolation bulkhead, Black/DBG dual armored seats & deck,
        Green/Lime 4x MFD glass cockpit + rear FCC mission computer, Yellow/Red dual cyclic sticks & dual left-hand TCLs,
        Orange nose FLIR turret & terminated rear FBW bus, Trans-Clear 47 greenhouse canopy glazing, White removable outer shell).
"""

from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import (
    BLACK,
    DBG,
    GREEN,
    LBG,
    LIME,
    ORANGE,
    R_GEAR_X,
    R_GEAR_Y,
    R_PIN_Y,
    RED,
    TRANS_CLEAR,
    WHITE,
    YELLOW,
    finalize_study,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_struttura_cabina.ldr",       "Cella pressurizzata cava LBG/DBG, paratia isolamento posteriore, pod FLIR e bus FBW Orange"),
    ("sub_sedili_piloti.ldr",          "Doppi sedili corazzati Black/DBG pilota (DX) e copilota (SX) con cinture Yellow"),
    ("sub_plancia_mfd.ldr",            "Cruscotto antiriflesso Black e 4 Display Multifunzione (MFD) Green/Lime + EICAS Orange"),
    ("sub_comandi_volo.ldr",           "Doppi Stick Ciclici centrali e doppie manette sinistre TCL (Yellow/Red)"),
    ("sub_vetratura_canopy.ldr",       "Vetratura serra anteriore 3823 e lucernari superiori (Trans-Clear 47 rimovibile con 1 clic)"),
    ("sub_guscio_esterno_cabina.ldr",  "Musetto radome aerodinamico e carenature laterali continue White (rimovibili 1 clic)"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Pilot Seats":
        return "sub_sedili_piloti.ldr"
    if sec == "MFD Dash":
        return "sub_plancia_mfd.ldr"
    if sec == "Flight Controls":
        return "sub_comandi_volo.ldr"
    if sec == "Canopy Glazing":
        return "sub_vetratura_canopy.ldr"
    if sec == "Outer Shell":
        return "sub_guscio_esterno_cabina.ldr"
    return "sub_struttura_cabina.ldr"


def build_s4_cockpit() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Study 4 - Cabina Piloti Isolata (Scala ~1:14, doppi comandi, 4 MFD)",
        author="Antigravity LEGO CAD",
    )

    # ========================================================================
    # 1. Pressurized Structural Tub, Bulkheads, FLIR Pod & Lab Stand (`sub_struttura_cabina.ldr`)
    # ========================================================================
    m.next_step("Cella strutturale cabina isolata, piedistallo e paratia posteriore FBW", "Cockpit Structure")

    # Lab test bench base & twin cradle pedestals (sy=0..4; free under-chin bay sz=0..6)
    m.fill_layer({(sx, sz): DBG for sx in range(-9, 9) for sz in range(5, 24)}, sy0=0, kind="plate", grain="x")
    for sz_c in (7, 8, 19, 20):
        for sy_c in (1, 2, 3, 4):
            m.fill_layer({(sx, sz_c): LBG for sx in range(-6, 6)}, sy0=sy_c, kind="plate", grain="x")

    # Pressurized floor keels (sy=5) + main deck pan (sy=6, sx=-7..7, sz=5..23)
    m.fill_layer({(sx, sz): DBG for sx in (-5, -4, 3, 4) for sz in range(5, 23)}, sy0=5, kind="plate", grain="z")
    m.fill_layer({(sx, sz): LBG for sx in range(-7, 7) for sz in range(5, 23)}, sy0=6, kind="plate", grain="x")

    # Forward chin radome tray & bottom FLIR turret (Orange/DBG hanging at sz=1..5, sy=2..5)
    m.fill_layer({(sx, sz): LBG    for sx in range(-3, 3) for sz in range(3, 6)}, sy0=6, kind="plate", grain="x")
    m.fill_layer({(sx, sz): ORANGE for sx in (-1, 0) for sz in (2, 3, 4)}, sy0=5, kind="plate", grain="z")
    m.fill_layer({(sx, sz): DBG    for sx in (-1, 0) for sz in (2, 3)}, sy0=2, kind="brick", grain="x")
    m.fill_layer({(sx, sz): ORANGE for sx in (-1, 0) for sz in (1,)}, sy0=3, kind="plate", grain="x")

    # Structural nose bulkhead frame (sz=4, sx=-4..4, sy=7..12)
    for sy_b in (7, 10):
        m.fill_layer({(sx, 4): LBG for sx in range(-4, 4)}, sy0=sy_b, kind="brick", grain="x")

    # Structural perimeter sills (sy=7..9 at sx=-7 & +6), left console pad (sx=-6, sz=13..15), & center tunnel (sx=-1..1)
    for sx_w in (-7, 6):
        m.fill_layer({(sx_w, sz): LBG for sz in range(6, 22)}, sy0=7, kind="brick", grain="z")
    m.fill_layer({(-6, sz): DBG for sz in range(13, 16)}, sy0=7, kind="brick", grain="z")
    m.fill_layer({(sx, sz): DBG for sx in (-1, 0) for sz in range(8, 21)}, sy0=7, kind="brick", grain="z")

    # Structural canopy pillars at front windshield corners (sz=7) & mid-bow arch (sz=13)
    for sy_m in (10, 13, 16):
        m.fill_layer({(sx, 7):  LBG for sx in (-7, 6)}, sy0=sy_m, kind="brick", grain="x")
        m.fill_layer({(sx, 13): LBG for sx in (-7, 6)}, sy0=sy_m, kind="brick", grain="x")

    # Rear Isolation Bulkhead (sz=22): sealed structural diaphragm separating cockpit from absent fuselage!
    for sy_r in (7, 10, 13, 16, 19):
        m.fill_layer({(sx, 22): LBG for sx in range(-7, 7)}, sy0=sy_r, kind="brick", grain="x")
    m.fill_layer({(sx, 22): DBG for sx in range(-6, 6)}, sy0=22, kind="plate", grain="x")
    # Overhead centerline structural spine connecting front header (sz=9) -> mid arch -> rear bulkhead
    m.fill_layer({(sx, sz): LBG for sx in (-1, 0) for sz in range(9, 23)}, sy0=20, kind="plate", grain="z")
    m.fill_layer({(sx, sz): LBG for sx in (-1, 0) for sz in range(10, 22)}, sy0=21, kind="plate", grain="z")

    # Rear-mounted Isolated FBW Mission Computer & Terminated Fiber-Optic Bus (Green FCC + Orange terminal at sz=23)
    m.fill_layer({(sx, 23): GREEN  for sx in range(-3, 3)}, sy0=10, kind="brick", grain="x")
    m.fill_layer({(sx, 23): GREEN  for sx in range(-3, 3)}, sy0=13, kind="brick", grain="x")
    m.fill_layer({(sx, 23): ORANGE for sx in (-1, 0)}, sy0=16, kind="brick", grain="x")
    m.fill_layer({(sx, 23): ORANGE for sx in (-1, 0)}, sy0=9,  kind="plate", grain="x")

    # ========================================================================
    # 2. Dual Armored Pilot & Copilot Seats + Rudder Pedals (`sub_sedili_piloti.ldr`)
    # ========================================================================
    m.next_step("Doppi sedili corazzati pilota/copilota Black/DBG con poggiatesta e pedaliera", "Pilot Seats")
    for seat_x0 in (-5, 2):  # Left copilot (-5..-2), Right pilot (+2..+5)
        m.fill_layer({(seat_x0, 7): DBG, (seat_x0 + 3, 7): DBG}, sy0=7, kind="plate", grain="x")
        m.fill_layer({(seat_x0 + 1, 7): YELLOW, (seat_x0 + 2, 7): YELLOW}, sy0=7, kind="tile", grain="x")
        m.fill_layer({(sx, sz): BLACK for sx in range(seat_x0, seat_x0 + 4) for sz in range(16, 21)}, sy0=7, kind="plate", grain="x")
        m.fill_layer({(sx, sz): DBG   for sx in range(seat_x0, seat_x0 + 4) for sz in range(17, 20)}, sy0=8, kind="plate", grain="x")
        for sy_s in (9, 12, 15):
            m.fill_layer({(sx, 20): BLACK for sx in range(seat_x0 + 1, seat_x0 + 3)}, sy0=sy_s, kind="brick", grain="x")
            m.fill_layer({(sx, 19): DBG   for sx in (seat_x0, seat_x0 + 3)}, sy0=sy_s, kind="brick", grain="x")
        m.fill_layer({(sx, 20): DBG    for sx in range(seat_x0 + 1, seat_x0 + 3)}, sy0=18, kind="plate", grain="x")
        m.fill_layer({(sx, 19): YELLOW for sx in (seat_x0, seat_x0 + 3)},         sy0=18, kind="tile",  grain="x")

    # ========================================================================
    # 3. 4-MFD Glass Instrument Panel & Glare Shield (`sub_plancia_mfd.ldr`)
    # ========================================================================
    m.next_step("Cruscotto antiriflesso e 4 Display Multifunzione (MFD) Green/Lime", "MFD Dash")
    m.fill_layer({(sx, 8): BLACK for sx in range(-6, 6)}, sy0=8, kind="plate", grain="x")
    m.fill_layer({(sx, 9): BLACK for sx in range(-6, 6)}, sy0=8, kind="plate", grain="x")
    m.fill_layer({(sx, 8): DBG   for sx in range(-6, 6)}, sy0=9, kind="plate", grain="x")

    for mfd_x0 in (-6, -3, 1, 4):
        m.fill_layer({(sx, 8): GREEN for sx in (mfd_x0, mfd_x0 + 1)}, sy0=10, kind="plate", grain="x")
        m.fill_layer({(sx, 9): GREEN for sx in (mfd_x0, mfd_x0 + 1)}, sy0=10, kind="plate", grain="x")
        m.fill_layer({(sx, 8): LIME  for sx in (mfd_x0, mfd_x0 + 1)}, sy0=11, kind="plate", grain="x")
        m.place_grid("85984", LIME, mfd_x0, 11, 9, high_dir="pz")
    m.fill_layer({(-1, 8): ORANGE, (0, 8): ORANGE, (-1, 9): ORANGE, (0, 9): ORANGE}, sy0=10, kind="plate", grain="x")
    m.fill_layer({(-1, 8): BLACK,  (0, 8): BLACK},  sy0=11, kind="plate", grain="x")
    m.fill_layer({(sx, sz): BLACK for sx in range(-6, 6) for sz in (7, 8, 9)}, sy0=13, kind="plate", grain="x")

    # ========================================================================
    # 4. Dual Cyclic Sticks & Dual Left-Hand Thrust Control Levers (`sub_comandi_volo.ldr`)
    # ========================================================================
    m.next_step("Doppi Stick Ciclici centrali e doppie Manette Sinistre TCL (Yellow/Red)", "Flight Controls")
    # Dual Center Cyclic Sticks (cx = -3.0 & +4.0, sz = 12.5, cleanly centered before seats; zero 3713/6536 overlap!)
    for cx_stick in (-3.0, 4.0):
        m.place_free("3713", BLACK,  cx_stud=cx_stick, cy_plate=8.25,  cz_stud=12.5, rot=R_GEAR_Y, custom_shape="cyclic_stick")
        m.place_free("4519", BLACK,  cx_stud=cx_stick, cy_plate=10.75, cz_stud=12.5, rot=R_PIN_Y,  custom_shape="cyclic_stick")
        m.place_free("3713", RED,    cx_stud=cx_stick, cy_plate=12.25, cz_stud=12.5, rot=R_GEAR_Y, custom_shape="cyclic_stick")
        m.place_free("3713", YELLOW, cx_stud=cx_stick, cy_plate=14.6,  cz_stud=12.5, rot=R_GEAR_X, custom_shape="cyclic_stick")

    # Dual Left-Hand Thrust Control Levers (TCL): Copilot left console (cx=-5.3 on DBG sy=10), Pilot center-left (cx=0.5 on DBG sy=10)
    # Using Black 3713 base (Rebrickable verified!) + Red 32062 shaft + Yellow 3713 grip
    for cx_tcl, cy_base in ((-5.3, 11.25), (0.5, 11.25)):
        m.place_free("3713",  BLACK,  cx_stud=cx_tcl, cy_plate=cy_base,        cz_stud=14.5, rot=R_GEAR_Y, custom_shape="tcl_lever")
        m.place_free("32062", RED,    cx_stud=cx_tcl, cy_plate=cy_base + 1.5,  cz_stud=14.5, rot=R_PIN_Y,  custom_shape="tcl_lever")
        m.place_free("3713",  YELLOW, cx_stud=cx_tcl, cy_plate=cy_base + 3.25, cz_stud=14.5, rot=R_GEAR_X, custom_shape="tcl_lever")

    # ========================================================================
    # 5. Greenhouse Windscreens & Skylight Canopy (`sub_vetratura_canopy.ldr`)
    # ========================================================================
    m.next_step("Vetratura parabrezza 3823 e lucernari superiori Trans-Clear (rimovibile 1 clic)", "Canopy Glazing")
    # Twin main V-22 raked windscreens 3823 (sz=7..9, sy=14..20, sx=-5..-1 & +1..+5)
    m.place_grid("3823", TRANS_CLEAR, -5, 14, 7, high_dir="pz")
    m.place_grid("3823", TRANS_CLEAR,  1, 14, 7, high_dir="pz")
    # Center windscreen divider & outer A-pillar mullions (LBG framing around Trans-Clear glazing)
    for sx_m in (-1, 0, -6, 5):
        m.fill_layer({(sx_m, 8): LBG}, sy0=14, kind="brick", grain="x")
        m.fill_layer({(sx_m, 8): LBG}, sy0=17, kind="brick", grain="x")
    # Side pilot greenhouse quarter windows (Trans-Clear 3004/3009 at sx=-7 & +6, sz=9..12 & 14..20)
    for sx_q in (-7, 6):
        m.fill_layer({(sx_q, sz): TRANS_CLEAR for sz in range(9, 13)},  sy0=14, kind="brick", grain="z")
        m.fill_layer({(sx_q, sz): TRANS_CLEAR for sz in range(9, 13)},  sy0=17, kind="brick", grain="z")
        m.fill_layer({(sx_q, sz): TRANS_CLEAR for sz in range(14, 21)}, sy0=14, kind="brick", grain="z")
        m.fill_layer({(sx_q, sz): TRANS_CLEAR for sz in range(14, 21)}, sy0=17, kind="brick", grain="z")
    # Overhead eyebrow skylights (strictly Rebrickable-valid Trans-Clear 3020 [2x4], 3023 [1x2], 3068b [2x2], 2431 [1x4] tiles)
    m.fill_layer({(sx, sz): LBG for sx in (-7, 6) for sz in range(9, 22)}, sy0=20, kind="plate", grain="z")

    # Wait: do clean overhead glazing right here without loops overlapping:
    for sx_pan in (-5, 1):
        for sz_row in (9, 11, 13, 15, 17, 19):
            m.place_grid("3020", TRANS_CLEAR, sx_pan, 20, sz_row, high_dir="pz")
            m.place_grid("3068b", TRANS_CLEAR, sx_pan,     21, sz_row, high_dir="pz")
            m.place_grid("3068b", TRANS_CLEAR, sx_pan + 2, 21, sz_row, high_dir="pz")
        m.place_grid("3710", TRANS_CLEAR, sx_pan, 20, 21, high_dir="pz")
        m.place_grid("2431", TRANS_CLEAR, sx_pan, 21, 21, high_dir="pz")
    # Front inner edge strip over center mullions sx=-6 & +5 (sz=9..21): fill empty columns sx=-6 and +5 at sy=20!
    for sz_edge in range(9, 21, 2):
        m.place_grid("3023", TRANS_CLEAR, -6, 20, sz_edge, high_dir="px")
        m.place_grid("3023", TRANS_CLEAR,  5, 20, sz_edge, high_dir="px")
        m.place_grid("3069b", TRANS_CLEAR, -6, 21, sz_edge, high_dir="px")
        m.place_grid("3069b", TRANS_CLEAR,  5, 21, sz_edge, high_dir="px")

    # ========================================================================
    # 6. Sleek Continuous Nose Radome & Cheek Fairings (`sub_guscio_esterno_cabina.ldr`)
    # ========================================================================
    m.next_step("Musetto radome aerodinamico White e carenature laterali continue (rimovibili 1 clic)", "Outer Shell")

    # Forward Nose Radome Dome (sz = 0..6, completely clear of sz=4 bulkhead sy=7..12 and sz=6 walls)
    m.fill_layer({(sx, 2): WHITE for sx in range(-3, 3)}, sy0=7,  kind="brick", grain="x")
    m.fill_layer({(sx, 3): WHITE for sx in range(-4, 4)}, sy0=7,  kind="brick", grain="x")
    m.fill_layer({(sx, 3): WHITE for sx in range(-3, 3)}, sy0=10, kind="brick", grain="x")
    m.fill_layer({(sx, 1): WHITE for sx in range(-2, 2)}, sy0=8,  kind="brick", grain="x")
    # Upper curved nose fairing sloping smoothly up into forward windscreen apron (sz=0..6)
    for sx_n in range(-2, 2):
        m.place_grid("11477", WHITE, sx_n, 11, 0, high_dir="pz")
    for sx_n in range(-4, 4, 2):
        m.place_grid("15068", WHITE, sx_n, 13, 2, high_dir="pz")
    for sx_n in range(-6, 6, 2):
        m.place_grid("15068", WHITE, sx_n, 13, 5, high_dir="pz")
    # Lower curved nose chin fairings (sz=0..5 flanking FLIR bay sx=-1..1)
    for sx_n in (-4, 2):
        m.place_grid("32803", WHITE, sx_n, 5, 1, high_dir="pz")
        m.fill_layer({(sx_n, 3): WHITE, (sx_n + 1, 3): WHITE}, sy0=5, kind="plate", grain="x")
    for sx_n in (-2, -1, 0, 1):
        m.place_grid("24201", WHITE, sx_n, 6, 0, high_dir="pz")

    # Forward cheek apron bricks at sz=5 (sx=-7,-6,-5 & +4,+5,+6, sy=7..12, fairing cleanly into side cheeks)
    for sx_cheek in (-7, -6, -5, 4, 5, 6):
        m.fill_layer({(sx_cheek, 5): WHITE}, sy0=7,  kind="brick", grain="x")
        m.fill_layer({(sx_cheek, 5): WHITE}, sy0=10, kind="brick", grain="x")

    # Left & Right Outer Aerodynamic Cheek Walls & Continuous 11477/24201 Side Fillets (step=1 -> ZERO gaps!)
    for sx_wall, sx_fillet, high_x in ((-8, -9, "px"), (7, 7, "nx")):
        m.fill_layer({(sx_wall, sz): WHITE for sz in range(5, 22)}, sy0=8,  kind="brick", grain="z")
        m.fill_layer({(sx_wall, sz): WHITE for sz in range(5, 22)}, sy0=11, kind="brick", grain="z")
        for sz_c in range(6, 22):
            m.place_grid("24201", WHITE, sx_fillet, 6,  sz_c, high_dir=high_x)
            m.place_grid("11477", WHITE, sx_fillet, 14, sz_c, high_dir=high_x)

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Study 4: Isolated Cockpit Module.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "s4_cockpit"))
    args = parser.parse_args()

    model = build_s4_cockpit()
    meta = {
        "id": "s4",
        "title": "Studio 4: Cabina Piloti Isolata",
        "subtitle": "Scala ~1:14 · Modulo autonomo stagno · Doppi ciclici + doppie TCL + 4 MFD · Bus FBW terminato su paratia",
        "scale": "~1:14",
        "exclusions": ["Modulo cabina isolato: nessuna semiala, nessuna nacelle, nessuna fusoliera posteriore"],
        "stickPivotZ": 250.0,
        "stickPivotY": 66.0,
        "tclPivotZ": 290.0,
        "tclPivotY": 90.0,
    }
    finalize_study(
        study_id="v22_s4",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_s4_cockpit",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_guscio_esterno_cabina.ldr", "sub_vetratura_canopy.ldr"},
        meta=meta,
    )


if __name__ == "__main__":
    main()
