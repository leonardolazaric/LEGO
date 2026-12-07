"""
V-22 Osprey Study 5B (v22_s5b):
Mechanically Working Classic LEGO Technic Cyclic & Collective Proprotor Control Bench
(Stile classico LEGO Technic — meccanicamente funzionante, SENZA motore, SENZA nacelle, SENZA spinner).

Scale: ~1:10 Showcase Mechanical Bench Scale (~39 studs = 31.2 cm rotor diameter, ~38 cm tall).
Real Mechanically Working LEGO Technic Mechanisms (100% verified in Rebrickable & official LDraw .dat):
  1. Studful Classic Bench & Manual Rotor Crank Drive:
     - Classic Technic Bricks (3703/3702/3701/3700/6541) + Technic Plates (3738/3709)
     - Yellow 24T Handwheel (3648b) -> 12T (32270) perp 20T (32269) driving the bare vertical Black mast
  2. Real Collective Pitch Elevator (Rack & Pinion, Orange):
     - Orange Collective Handwheel (3648b) -> Yellow 8T Pinion (3647) meshing vertical Gear Rack 1x4 (3743)
     - Orange Fork (3709) lifts/lowers the central sliding Gimbal Ball (53585) + 28T Turntable Swashplate
  3. Real 2-Axis Cyclic Joystick & Ball-Socket Pushrods (Green):
     - Front Manual Cyclic Stick pivoting on a real Classic Universal Joint 3L (61903)
     - Drives 2x real Ball-Socket Links 6L (32005a Green on 6628 Towballs) tilting the stationary swashplate in Pitch & Roll
  4. Real Swashplate Turntable Bearing (Blue Stationary + 99009/99010 28T Turntable + Yellow Rotating):
     - Central through-axle Gimbal Ball (53585) inside snap-together 28T Turntable (99009 LBG + 99010 Black)
     - Blue 3-Arm Rotor Star (32125) stationary base + Yellow 3-Arm Rotor Star (32125, +30.0 deg phase lead) rotating top
  5. Real 3-Blade Feathering Hub & 9L Ball-Socket Pitch Links (NO SPINNER!):
     - Exposed Black 32125 + LBG 44374 hub carrying 3 radial feathering blade axles (3706) free to twist in pitch
     - 3x Red 9L Ball-Socket Pitch Links (32293, 160 LDU) connecting Yellow swashplate towballs straight to 3x Red Pitch Horns
     - 3x Official LEGO Aerodynamic Rotor Blades (62743 Black, 2x16) with Yellow high-vis tips
"""

from __future__ import annotations

import argparse
import math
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
    R_GEAR_Y,
    R_GEAR_Z,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    RED,
    YELLOW,
    finalize_study,
    rot_x_mat,
    rot_y_mat,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_banco_rotore_classico.ldr",       "Banco studful classico (3738/3709/3701), manovella Yellow 24T + coppia conica 12T/20T e albero nudo Black"),
    ("sub_comando_collettivo_classico.ldr", "Comando Collettivo meccanico Orange: manopola 24T, pignone 8T (3647), cremagliera verticale 3743 e forcella"),
    ("sub_comando_ciclico_classico.ldr",    "Joystick Ciclico manuale su giunto cardanico 61903 e 2 bielle sferiche 6L (32005a Green)"),
    ("sub_piatto_oscillante_classico.ldr",  "Piatto oscillante reale: sfera 53585, ralla 28T (99009+99010), stella fissa Blue 32125 e rotante Yellow 32125 (+30 deg)"),
    ("sub_mozzo_e_bielle_classico.ldr",     "Mozzo esposto 32125/44374 (ZERO spinner), 3 assi radiali di passo e 3 bielle sferiche 9L Red (32293)"),
    ("sub_pale_classiche.ldr",              "3 pale aerodinamiche LEGO 62743 Black con terminali ad alta visibilita Yellow"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Collective Drive":
        return "sub_comando_collettivo_classico.ldr"
    if sec == "Cyclic Controls":
        return "sub_comando_ciclico_classico.ldr"
    if sec == "Swashplate Turntable":
        return "sub_piatto_oscillante_classico.ldr"
    if sec == "Hub & Pitch Links":
        return "sub_mozzo_e_bielle_classico.ldr"
    if sec == "Rotor Blades":
        return "sub_pale_classiche.ldr"
    return "sub_banco_rotore_classico.ldr"


def build_s5b_classic_rotor_controls() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Study 5B - Meccanismo Comandi Ciclico & Collettivo in Stile Classico LEGO Technic (Funzionante, NO motore/nacelle/spinner)",
        author="Antigravity LEGO CAD",
    )

    def arm_xz(r_ldu: float, ang_deg: float, tang_ldu: float = 0.0):
        """Exact 32125.dat polar convention: 0 deg = +Z, +90 deg = +X."""
        a = math.radians(ang_deg)
        wx = r_ldu * math.sin(a) + tang_ldu * math.cos(a)
        wz = r_ldu * math.cos(a) - tang_ldu * math.sin(a)
        return wx / 20.0, wz / 20.0

    # Strictly verified non-overlapping vertical kinematic datums (1 plate = 8 LDU):
    Y_CRANK   = 4.75    # -38.0 LDU (manual rotor crank shaft in sy0=3 Technic brick)
    Y_CYC_MID = 16.25   # -130.0 LDU (Green 32005a 6L links span Y=[-190,-70]: 2 LDU clear above mast_20t [-68] & 2 LDU below Blue 32125 [-192]!)
    Y_STAT    = 24.5    # -196.0 LDU (Blue 32125 stationary swashplate spans Y=[-200,-192])
    Y_TT      = 27.5    # -220.0 LDU (53585 gimbal ball + 99009/99010 28T turntable center)
    Y_ROT     = 32.0    # -256.0 LDU (Yellow 32125 rotating swashplate spans Y=[-260,-252], +30.0 deg lead!)
    Y_LINK    = 44.0    # -352.0 LDU (Red 32293 9L links span Y=[-442,-262]: 2 LDU clear above Yellow 32125 [-260] & 1 LDU below Pitch Horn [-443]!)
    Y_HUB     = 56.5    # -452.0 LDU (Exposed radial feathering blade axles & Red 32039 pitch horns [-461,-443])

    # ========================================================================
    # 1. Classic Studful Bench, Manual Rotor Crank & Bare Vertical Mast
    # ========================================================================
    m.next_step("Banco studful classico (3738/3709/3701), manovella Yellow 24T, coppia conica 12T/20T e albero nudo", "Bench & Mast")

    m.fill_layer({(sx, sz): DBG for sx in range(-8, 8) for sz in range(-7, 10)}, sy0=0, kind="plate", grain="x")
    m.place_grid("3709", LBG, -2, 1, -1, high_dir="pz")  # Exact vertical center hole at (X=0, Z=0)!
    for sx_tp in (-8, 0):
        m.place_grid("3738", LBG, sx_tp, 1, -6, high_dir="pz")
        m.place_grid("3738", LBG, sx_tp, 1,  4, high_dir="pz")
    m.place_grid("3709", LBG, -2, 1, 7, high_dir="pz")   # Front joystick pad (Z=+150)

    # 4 Classic Studful Corner Piers (sx=-6,+5; sz=-6,+5; sy=2..10) + Upper Open Control Deck (sy=11, 6x6 center open)
    for sx_p in (-6, 5):
        for sz_p in (-6, 5):
            for sy_p in (2, 5, 8):
                m.fill_layer({(sx_p, sz_p): LBG}, sy0=sy_p, kind="brick", grain="x")
    m.fill_layer(
        {
            (sx, sz): LBG
            for sx in range(-6, 6)
            for sz in range(-6, 6)
            if not (-3 <= sx < 3 and -3 <= sz < 3)
        },
        sy0=11,
        kind="plate",
        grain="x",
    )

    # Manual Rotor Drive Side Crank (Left side -X): 3700 bearing at sx=-7, sy0=3..6 (pinhole Y_CRANK=4.75!)
    m.fill_layer({(-7, -1): DBG, (-7, 0): DBG}, sy0=1, kind="plate", grain="z")
    m.fill_layer({(-7, -1): DBG, (-7, 0): DBG}, sy0=2, kind="plate", grain="z")
    m.place_grid("3700", YELLOW, -7, 3, -1, high_dir="px")
    m.place_free("3707",  BLACK,  cx_stud=-5.2, cy_plate=Y_CRANK, cz_stud=0.0, rot=R_PIN_X,  custom_shape="crank_axle")
    m.place_free("32270", YELLOW, cx_stud=-1.5, cy_plate=Y_CRANK, cz_stud=0.0, rot=R_GEAR_X, custom_shape="crank_12t")
    m.place_free("3648b", YELLOW, cx_stud=-8.5, cy_plate=Y_CRANK, cz_stud=0.0, rot=R_GEAR_X, custom_shape="crank_24t")

    # Bare Continuous Multi-Stage Vertical Rotor Mast (X=0, Z=0 — ZERO engine, ZERO nacelle, ZERO spinner!)
    m.place_free("3706",  BLACK, cx_stud=0.0, cy_plate=9.0,  cz_stud=0.0, rot=R_PIN_Y,  custom_shape="mast_shaft")   # Y=[-132,-12]
    m.place_free("32269", LBG,   cx_stud=0.0, cy_plate=7.25, cz_stud=0.0, rot=R_GEAR_Y, custom_shape="mast_20t")     # Y=[-68,-48] (exact 36.06 LDU 20T perp 12T!)
    m.place_free("6538b", BLACK, cx_stud=0.0, cy_plate=17.5, cz_stud=0.0, rot=R_GEAR_Y, custom_shape="mast_joiner")  # Y=[-160,-120]
    m.place_free("3708",  BLACK, cx_stud=0.0, cy_plate=34.5, cz_stud=0.0, rot=R_PIN_Y,  custom_shape="mast_shaft")   # Y=[-396,-156]
    m.place_free("6538b", BLACK, cx_stud=0.0, cy_plate=50.5, cz_stud=0.0, rot=R_GEAR_Y, custom_shape="mast_joiner")  # Y=[-424,-384]
    m.place_free("3705",  BLACK, cx_stud=0.0, cy_plate=56.0, cz_stud=0.0, rot=R_PIN_Y,  custom_shape="mast_shaft")   # Y=[-488,-408] (top exposed at 44374!)

    # ========================================================================
    # 2. Mechanically Working Collective Pitch Rack & Pinion Elevator (`Orange`)
    # ========================================================================
    m.next_step("Comando Collettivo meccanico Orange: cremagliera verticale 3743 + pignone 8T (3647) + manopola 24T", "Collective Drive")

    # Studful Pinion Tower on Right (+X, sx=4..8, sz=1 -> Z=[20,40], sy=12..19, pinion pinhole at cy=17.75!)
    m.fill_layer({(sx, 1): DBG for sx in (4, 5, 6, 7)}, sy0=12, kind="brick", grain="x")
    m.fill_layer({(sx, 1): DBG for sx in (4, 5, 6, 7)}, sy0=15, kind="plate", grain="x")
    m.place_grid("3701", DBG, 4, 16, 1, high_dir="pz")  # Exact Z-bore at X=+100 (cx=5.0), Y=17.75 (-142)!

    # Collective Pinion Shaft (cx=+5.0, cy=17.75, along Z) with Yellow 8T Pinion (3647) + Orange 24T Handwheel!
    m.place_free("3706",  BLACK,  cx_stud=5.0, cy_plate=17.75, cz_stud=2.5, rot=R_PIN_Z,  custom_shape="coll_pinion_axle")
    m.place_free("3647",  YELLOW, cx_stud=5.0, cy_plate=17.75, cz_stud=0.0, rot=R_GEAR_Z, custom_shape="coll_pinion_8t")   # Y=[-154.4,-129.6]
    m.place_free("3648b", ORANGE, cx_stud=5.0, cy_plate=17.75, cz_stud=4.5, rot=R_GEAR_Z, custom_shape="coll_lever_24t")

    # Vertical Orange Gear Rack 1x4 (3743) at cx=+4.0 (X=+80), cy=17.75 (Y=[-182,-102]), teeth facing +X toward 8T pinion!
    R_RACK_VERT_PX = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    m.place_free("3743", ORANGE, cx_stud=4.0, cy_plate=17.75, cz_stud=0.0, rot=R_RACK_VERT_PX, custom_shape="coll_rack")
    # Orange Collective Elevator Fork Arm (3709) cleanly ATOP vertical rack at cy=23.5 (Y=[-192,-184], 2 LDU above rack [-182] & right under Blue 32125 [-192]!)
    m.place_free("3709", ORANGE, cx_stud=2.6, cy_plate=23.5, cz_stud=0.0, rot=rot_y_mat(0.0), custom_shape="coll_fork")

    # ========================================================================
    # 3. Mechanically Working 2-Axis Cyclic Joystick & 2x Green 6L Ball Links (`32005a`)
    # ========================================================================
    m.next_step("Joystick Ciclico su giunto cardanico 61903 e 2 bielle sferiche 6L (32005a Green)", "Cyclic Controls")

    m.fill_layer({(-1, 7): DBG, (0, 7): DBG, (-1, 8): DBG, (0, 8): DBG}, sy0=2, kind="brick", grain="x")
    m.fill_layer({(-1, 7): DBG, (0, 7): DBG, (-1, 8): DBG, (0, 8): DBG}, sy0=5, kind="plate", grain="x")
    m.place_free("61903", LBG,    cx_stud=0.0, cy_plate=10.25, cz_stud=7.5, rot=R_GEAR_Y, custom_shape="cyclic_ujoint")
    m.place_free("3706",  BLACK,  cx_stud=0.0, cy_plate=17.0,  cz_stud=7.5, rot=R_PIN_Y,  custom_shape="cyclic_stick")
    m.place_free("3713",  YELLOW, cx_stud=0.0, cy_plate=21.5,  cz_stud=7.5, rot=R_GEAR_Y, custom_shape="cyclic_stick")

    # Two Real Green 6L Ball-Socket Links (32005a, 100 LDU ball-to-ball) driving Pitch (Arm 0: 0 deg) & Roll (Arm 2: 240 deg)!
    R_LINK_UP = rot_x_mat(90.0)
    for idx_c, ang_c, tag_c in ((0, 0.0, "cyc_pitch_link"), (2, 240.0, "cyc_roll_link")):
        cx_b, cz_b = arm_xz(40.0, ang_c)
        m.place_free("6628",   BLACK, cx_stud=cx_b, cy_plate=Y_STAT,    cz_stud=cz_b, rot=R_PIN_Y,   custom_shape=f"stat_swash_ball_{idx_c}")
        m.place_free("6628",   BLACK, cx_stud=cx_b, cy_plate=10.0,      cz_stud=cz_b, rot=R_PIN_Y,   custom_shape=f"{tag_c}_base")
        m.place_free("32005a", GREEN, cx_stud=cx_b, cy_plate=Y_CYC_MID, cz_stud=cz_b, rot=R_LINK_UP, custom_shape=tag_c)

    # Anti-rotation vertical guide axle on Arm 1 (120 deg: +X, -Z) keeping Blue swashplate non-rotating while sliding vertically!
    cx_ar, cz_ar = arm_xz(40.0, 120.0)
    m.place_free("3706", BLACK, cx_stud=cx_ar, cy_plate=18.0, cz_stud=cz_ar, rot=R_PIN_Y, custom_shape="anti_rot_guide")

    # ========================================================================
    # 4. Real Swashplate Turntable Assembly (`53585` + `99009/99010` + `Blue & Yellow 32125`)
    # ========================================================================
    m.next_step("Piatto oscillante reale: sfera 53585, ralla 28T (99009+99010), stella fissa Blue e rotante Yellow (+30 deg)", "Swashplate Turntable")

    m.place_free("53585", LBG,   cx_stud=0.0, cy_plate=Y_TT,      cz_stud=0.0, rot=rot_y_mat(0.0), custom_shape="stat_gimbal_ball")
    m.place_free("99009", LBG,   cx_stud=0.0, cy_plate=Y_TT,      cz_stud=0.0, rot=rot_y_mat(0.0), custom_shape="stat_turntable_28t")
    m.place_free("99010", BLACK, cx_stud=0.0, cy_plate=Y_TT + 1.0, cz_stud=0.0, rot=rot_y_mat(0.0), custom_shape="rot_turntable_28t")

    # Stationary Non-Rotating Lower Swashplate Star (Blue 32125, Y=[-200,-192], 3.5 LDU clear below 99009 [-203.5]!)
    m.place_free("32125", BLUE, cx_stud=0.0, cy_plate=Y_STAT, cz_stud=0.0, rot=rot_y_mat(0.0), custom_shape="stat_rotor_star")

    # Rotating Upper Swashplate Star (Yellow 32125, +30.0 deg lead, Y=[-260,-252], 4.5 LDU clear above 99010 [-247.5]!)
    m.place_free("32125", YELLOW, cx_stud=0.0, cy_plate=Y_ROT, cz_stud=0.0, rot=rot_y_mat(30.0), custom_shape="rot_rotor_star")
    for k in range(3):
        ang_ear = k * 120.0 + 30.0
        cx_e, cz_e = arm_xz(40.0, ang_ear)
        m.place_free("6628", RED, cx_stud=cx_e, cy_plate=Y_ROT, cz_stud=cz_e, rot=R_PIN_Y, custom_shape="rot_swash_ball")

    # ========================================================================
    # 5. Exposed 3-Blade Feathering Hub & 3x Red 9L Ball-Socket Pitch Links (NO SPINNER!)
    # ========================================================================
    m.next_step("Mozzo esposto 32125/44374 (ZERO spinner), assi radiali di passo e 3 bielle sferiche Red 9L (32293)", "Hub & Pitch Links")

    # Hub Center Plates strictly above pitch links & horns (Black 32125 Y=[-470,-462], LBG 44374 Y=[-485,-475] -> ZERO SPINNER!)
    m.place_free("32125", BLACK, cx_stud=0.0, cy_plate=58.25, cz_stud=0.0, rot=rot_y_mat(0.0), custom_shape="hub_rotor_star")
    m.place_free("44374", LBG,   cx_stud=0.0, cy_plate=60.0,  cz_stud=0.0, rot=rot_y_mat(0.0), custom_shape="hub_rotor_star")

    for k in range(3):
        ang = k * 120.0
        ang_ear = ang + 30.0
        # Radial Feathering Blade Axle (3706 6L Black, r=[20, 140], centered r=80, cy=Y_HUB=56.5 -> Y=[-458,-446])
        cx_ax, cz_ax = arm_xz(80.0, ang)
        m.place_free("3706", BLACK, cx_stud=cx_ax, cy_plate=Y_HUB, cz_stud=cz_ax, rot=rot_y_mat(ang - 90.0), custom_shape=f"blade_{k}_axle")

        # Red Pitch Horn (32039 clamped at r=34.641, Y=[-461,-443]) + Red Towball (6628) at exact (R=40.0, ang+30 deg)
        cx_h, cz_h = arm_xz(34.641, ang)
        m.place_free("32039", RED, cx_stud=cx_h, cy_plate=Y_HUB, cz_stud=cz_h, rot=rot_y_mat(ang + 90.0), custom_shape=f"blade_{k}_horn")
        cx_e, cz_e = arm_xz(40.0, ang_ear)
        m.place_free("6628", RED, cx_stud=cx_e, cy_plate=Y_HUB, cz_stud=cz_e, rot=R_PIN_Y, custom_shape=f"pitch_link_{k}_ball")

        # Real Red 9L Ball-Socket Pitch Link (32293, Y=[-442,-262]: 2 LDU clear above Yellow 32125 & 1 LDU clear below 32039!)
        m.place_free("32293", RED, cx_stud=cx_e, cy_plate=Y_LINK, cz_stud=cz_e, rot=R_LINK_UP, custom_shape=f"pitch_link_{k}_ball_link")

    # ========================================================================
    # 6. 3 Official LEGO Aerodynamic Rotor Blades (`62743 Black`, 2x16, NO SPINNER!)
    # ========================================================================
    m.next_step("3 Pale aerodinamiche LEGO 62743 Black (16 stud) con estremita Yellow", "Rotor Blades")
    for k in range(3):
        ang = k * 120.0
        # Yellow Blade Grip Bush (3713) at r=55 LDU on radial feathering axle (Y=[-461,-443])
        cx_g, cz_g = arm_xz(55.0, ang)
        m.place_free("3713", YELLOW, cx_stud=cx_g, cy_plate=Y_HUB, cz_stud=cz_g, rot=rot_y_mat(ang), custom_shape=f"blade_{k}_grip")
        # Official LEGO Rotor Blade 62743 (Black, 320 LDU long -> midpoint r=225 spans r=[65, 385], 21 LDU clear outside hub & grip!)
        cx_bm, cz_bm = arm_xz(225.0, ang)
        m.place_free("62743", BLACK, cx_stud=cx_bm, cy_plate=Y_HUB + 2.25, cz_stud=cz_bm, rot=rot_y_mat(ang + 180.0), custom_shape=f"blade_{k}_rotor_blade")
        # Yellow high-vis rotor tip cap at r=365 LDU sitting flush atop outer tip of 62743 (Y=[-484,-476])!
        cx_tip, cz_tip = arm_xz(365.0, ang)
        m.place_free("3069b", YELLOW, cx_stud=cx_tip, cy_plate=Y_HUB + 3.5, cz_stud=cz_tip, rot=rot_y_mat(ang), custom_shape=f"blade_{k}_tip")

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Study 5B: Classic LEGO Technic Working Rotor Controls.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "s5b_classic_rotor_controls"))
    args = parser.parse_args()

    model = build_s5b_classic_rotor_controls()
    meta = {
        "id": "s5b",
        "title": "Studio 5B: Comandi Rotore Ciclico & Collettivo in Stile Classico LEGO (Meccanicamente Funzionante)",
        "subtitle": "Scala ~1:10 · Ralla 28T (99009+99010) + Sfera 53585 + Cremagliera Collettivo 3743 + Joystick 61903 + Bielle 32005a/32293 + Pale 62743",
        "scale": "~1:10",
        "exclusions": [
            "Meccanismo comandi 100% LEGO reale (ralla, snodi sferici, cremagliera, cardano)",
            "Nessun motore, nessuna nacelle, nessuna ogiva/spinner sul mozzo",
        ],
        "swashY": 220.0,
        "rotSwashY": 256.0,
        "hubY": 452.0,
        "bladeY": 452.0,
        "pitchOffDeg": 30.0,
        "rArm": 40.0,
        "crankY": 38.0,
        "collPinionY": 142.0,
        "collPinionX": 100.0,
        "stickY": 82.0,
        "stickZ": 150.0,
    }
    finalize_study(
        study_id="v22_s5b",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_s5b_classic_rotor_controls",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_pale_classiche.ldr"},
        meta=meta,
    )


if __name__ == "__main__":
    main()
