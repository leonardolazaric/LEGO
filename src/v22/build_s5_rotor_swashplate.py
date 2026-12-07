"""
V-22 Osprey Study 5 (v22_s5):
Exposed 3-Blade Proprotor Hub + Swashplate Cyclic & Collective Pitch Mechanism
(Rotori con meccanismo di comando ciclico e collettivo — SENZA motore, SENZA nacelle, SENZA spinner).

Scale: ~1:10 Showcase Kinematic Mechanism Bench Scale (~45.0 studs = 36.0 cm rotor span, ~27 cm mast height).
Colors: Laboratory palette (DBG/LBG open lattice test pedestal, Black exposed central mast,
        Orange vertical collective pitch lever/slider, Green lower 3x fixed servos on platform,
        Blue non-rotating lower swashplate hex-star, Yellow rotating upper swashplate hex-star (+14.04 deg),
        Red vertical pitch-link pushrods & blade pitch horns, Black/White/Yellow 3 proprotor blades).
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
    R_BEAM_X_HZ,
    R_GEAR_Y,
    R_PIN_Y,
    R_RIB_Y,
    RED,
    WHITE,
    YELLOW,
    finalize_study,
    mat_mul3,
    rot_y_mat,
)
from ldraw_engine import LDrawModel, PlacedPart

SUBMODELS = [
    ("sub_piedistallo_albero.ldr",   "Piedistallo aperto LBG/DBG e albero centrale nudo Black (ZERO motore/nacelle/spinner)"),
    ("sub_carrello_collettivo.ldr",  "Slitta/leva comando Collettivo Orange coassiale sull'albero"),
    ("sub_piatto_fisso_ciclico.ldr", "Piatto oscillante fisso non-rotante Blue e 3 servocomandi inferiori Green a 120 deg"),
    ("sub_piatto_rotante.ldr",       "Piatto oscillante superiore rotante Yellow con orecchie bielle sfasate +14.04 deg"),
    ("sub_mozzo_rotore.ldr",         "Mozzo gimbal a 3 bracci esposto DBG/Black (rigorosamente SENZA ogiva/spinner)"),
    ("sub_bielle_passo.ldr",         "3 bielle passo ciclico/collettivo e squadrette offset Red"),
    ("sub_pale_rotore.ldr",          "3 pale proprotor sagomate Black/White con estremita ad alta visibilita Yellow"),
]


def classify_part(pp: PlacedPart) -> str:
    sec = pp.section
    if sec == "Collective Slider":
        return "sub_carrello_collettivo.ldr"
    if sec == "Stationary Swashplate":
        return "sub_piatto_fisso_ciclico.ldr"
    if sec == "Rotating Swashplate":
        return "sub_piatto_rotante.ldr"
    if sec == "Rotor Hub":
        return "sub_mozzo_rotore.ldr"
    if sec == "Pitch Links":
        return "sub_bielle_passo.ldr"
    if sec == "Rotor Blades":
        return "sub_pale_rotore.ldr"
    return "sub_piedistallo_albero.ldr"


def build_s5_rotor_swashplate() -> LDrawModel:
    m = LDrawModel(
        title="V-22 Osprey Study 5 - Rotore Ciclico & Collettivo Esposto (NO motore, NO nacelle, NO spinner)",
        author="Antigravity LEGO CAD",
    )

    def rad_xz(r_ldu: float, phi_deg: float, tang_ldu: float = 0.0):
        """Convert (radial r, azimuth phi_deg, tangent tang_ldu) to (cx_stud, cz_stud)."""
        ph = math.radians(phi_deg)
        wx = r_ldu * math.cos(ph) - tang_ldu * math.sin(ph)
        wz = r_ldu * math.sin(ph) + tang_ldu * math.cos(ph)
        return wx / 20.0, wz / 20.0

    def rot_beam_rad(phi_deg: float):
        return mat_mul3(rot_y_mat(-phi_deg), R_BEAM_X_HZ)

    def rot_rib_rad(phi_deg: float):
        return mat_mul3(rot_y_mat(-phi_deg), R_RIB_Y)

    # 2-plane alternating regular hexagon of 3L beams (side length = circumradius = 40.0 LDU)
    R_HEX = 40.0
    R_APOTH = R_HEX * math.sqrt(3.0) * 0.5                 # 34.641 LDU -> inner radius 24.64 > mast!
    R_ARM_MID = 80.0                                       # 5L 32316 holes at r = 40, 60, 80, 100, 120!
    R_EARS = 80.0
    R_PITCH_EAR = math.hypot(R_EARS, 20.0)                 # 82.4621 LDU
    PHI_PITCH_OFF = math.degrees(math.atan2(20.0, R_EARS)) # 14.0362 deg!

    def place_hex_ring(pk: str, col: int, cy_lo: float, cy_hi: float, phi0: float, shape_tag: str):
        """Place alternating 2-plane regular hex collar (k=0,2,4 at cy_lo; k=1,3,5 at cy_hi)."""
        for k in range(6):
            cy_pl = cy_lo if (k % 2 == 0) else cy_hi
            mid_ang = phi0 + k * 60.0 + 30.0
            beam_ang = phi0 + k * 60.0 + 120.0
            cx, cz = rad_xz(R_APOTH, mid_ang)
            m.place_free(pk, col, cx_stud=cx, cy_plate=cy_pl, cz_stud=cz, rot=rot_beam_rad(beam_ang), custom_shape=shape_tag)

    # ========================================================================
    # 1. Open Pedestal & Split Bare Rotor Mast (`sub_piedistallo_albero.ldr`)
    # ========================================================================
    m.next_step("Piedistallo aperto LBG/DBG e albero centrale nudo Black (nessun motore/nacelle/spinner)", "Mast & Pedestal")

    # Lab Bench Base Plate (DBG, sx=-8..8, sz=-8..8, sy=0)
    m.fill_layer({(sx, sz): DBG for sx in range(-8, 8) for sz in range(-8, 8)}, sy0=0, kind="plate", grain="x")
    # 4 corner open lattice support piers (sx=-6, +5; sz=-6, +5; sy=1..7)
    for sx_p in (-6, 5):
        for sz_p in (-6, 5):
            m.fill_layer({(sx_p, sz_p): LBG}, sy0=1, kind="brick", grain="x")
            m.fill_layer({(sx_p, sz_p): LBG}, sy0=4, kind="brick", grain="x")
    # Upper Servo Deck Ring (sy=7, sx=-6..6, sz=-6..6 with symmetric 4x4 central aperture sx=-2..2, sz=-2..2)
    m.fill_layer(
        {
            (sx, sz): LBG
            for sx in range(-6, 6)
            for sz in range(-6, 6)
            if not (-2 <= sx < 2 and -2 <= sz < 2)
        },
        sy0=7,
        kind="plate",
        grain="x",
    )

    # Lower Mast Bearing Pedestal at base center (3941 Black sy=1..4 -> cy=4.0 -> Y=[-32,-8])
    m.place_free("3941", BLACK, cx_stud=0.0, cy_plate=4.0, cz_stud=0.0, rot=rot_y_mat(0.0), custom_shape="mast_ped")

    # Split Coaxial Exposed Rotor Mast Shaft (NO engine, NO nacelle, NO spinner):
    # - Lower 3L axle 4519 (cy=4.75 -> Y=[-68,-8])
    # - Coaxial 2L coupler 59443 (cy=8.5 -> Y=[-88,-48], cleanly inside open 4x4 deck hole!)
    # - Upper 12L main mast 3708 (cy=24.0 -> Y=[-312,-72], 4 LDU clear from 4519 inside 59443!)
    m.place_free("4519",  BLACK, cx_stud=0.0, cy_plate=4.75, cz_stud=0.0, rot=R_PIN_Y,  custom_shape="mast_shaft")
    m.place_free("59443", BLACK, cx_stud=0.0, cy_plate=8.5,  cz_stud=0.0, rot=R_GEAR_Y, custom_shape="mast_coupler")
    m.place_free("3708",  BLACK, cx_stud=0.0, cy_plate=24.75, cz_stud=0.0, rot=R_PIN_Y,  custom_shape="mast_shaft")

    # ========================================================================
    # 2. Collective Pitch Slider & Bench T-Handle (`sub_carrello_collettivo.ldr`)
    # ========================================================================
    m.next_step("Slitta comando Collettivo Orange sull'albero con maniglia a T frontale", "Collective Slider")
    # Collective 7L 32524 lever arm (cy=12.25 -> Y=[-107,-89]; spans Z=[-9,+129], hole0 at mast Z=0)
    m.place_free("32524", ORANGE, cx_stud=0.0, cy_plate=12.25, cz_stud=3.0, rot=rot_beam_rad(90.0), custom_shape="coll_carr")
    # Front 3L T-handle outside servo circle (cy=14.75 -> Y=[-127,-109], Z=[111,129]) + lock pin
    m.place_free("32523", ORANGE, cx_stud=0.0, cy_plate=14.75, cz_stud=6.0, rot=R_BEAM_X_HZ,        custom_shape="coll_carr")
    m.place_free("2780",  BLACK,  cx_stud=0.0, cy_plate=13.5,  cz_stud=6.0, rot=R_PIN_Y,            custom_shape="coll_carr")

    # ========================================================================
    # 3. Stationary Non-Rotating Swashplate (`Blue`) + 3 Fixed Servos (`Green`) (`sub_piatto_fisso_ciclico.ldr`)
    # ========================================================================
    m.next_step("Piatto fisso ciclico esagonale Blue e 3 servocomandi inferiori Green a 120 gradi", "Stationary Swashplate")
    place_hex_ring("32523", BLUE, cy_lo=15.0, cy_hi=17.5, phi0=0.0, shape_tag="stat_swash")
    for k in range(3):
        phi = k * 120.0
        cx_a, cz_a = rad_xz(R_ARM_MID, phi)
        m.place_free("32316", BLUE, cx_stud=cx_a, cy_plate=20.0, cz_stud=cz_a, rot=rot_beam_rad(phi), custom_shape="stat_swash")

        # Fixed Green Cyclic/Collective Mix Servo under ear (r=80.0, phi) on sy=7 deck
        cx_e, cz_e = rad_xz(R_EARS, phi)
        m.place_free("32523", GREEN, cx_stud=cx_e, cy_plate=12.0,  cz_stud=cz_e, rot=rot_rib_rad(phi), custom_shape="fixed_servo")
        m.place_free("3705",  BLACK, cx_stud=cx_e, cy_plate=15.75, cz_stud=cz_e, rot=R_PIN_Y,          custom_shape=f"servo_rod_{k}")

    # Vertex pins locking Blue alternating hex planes & radial arms (vertices k=0..5 at R_HEX=40)
    for k_v in range(6):
        cx_v, cz_v = rad_xz(R_HEX, k_v * 60.0)
        if k_v % 2 == 0:
            # Even vertices join Plane A (15.0) + Plane B (17.5) + Radial Arm (20.0): Y=[-170,-110]
            m.place_free("6558", BLUE,  cx_stud=cx_v, cy_plate=17.5,  cz_stud=cz_v, rot=R_PIN_Y, custom_shape="stat_swash")
        else:
            # Odd vertices join Plane A (15.0) + Plane B (17.5): Y=[-150,-110]
            m.place_free("2780", BLACK, cx_stud=cx_v, cy_plate=16.25, cz_stud=cz_v, rot=R_PIN_Y, custom_shape="stat_swash")

    # Low-friction LBG axial race bush between Stationary (20.0->-169) and Rotating (23.0->-175) swashplates!
    m.place_free("32123b", LBG, cx_stud=0.0, cy_plate=21.5, cz_stud=0.0, rot=R_GEAR_Y, custom_shape="stat_swash")

    # ========================================================================
    # 4. Rotating Upper Swashplate Star (`Yellow`, lead +14.04 deg) (`sub_piatto_rotante.ldr`)
    # ========================================================================
    m.next_step("Piatto rotante superiore Yellow sfasato +14.04 deg con esagono 2-piani", "Rotating Swashplate")
    place_hex_ring("32523", YELLOW, cy_lo=25.5, cy_hi=28.0, phi0=PHI_PITCH_OFF, shape_tag="rot_swash")
    for k in range(3):
        phi_r = k * 120.0 + PHI_PITCH_OFF
        cx_a, cz_a = rad_xz(R_PITCH_EAR, phi_r)
        m.place_free("32316", YELLOW, cx_stud=cx_a, cy_plate=23.0, cz_stud=cz_a, rot=rot_beam_rad(phi_r), custom_shape="rot_swash")

    for k_v in range(6):
        cx_v, cz_v = rad_xz(R_HEX, k_v * 60.0 + PHI_PITCH_OFF)
        if k_v % 2 == 0:
            # Even vertices join Rotating Arm (23.0) + Plane A (25.5) + Plane B (28.0): Y=[-234,-174]
            m.place_free("6558", BLACK, cx_stud=cx_v, cy_plate=25.5,  cz_stud=cz_v, rot=R_PIN_Y, custom_shape="rot_swash")
        else:
            m.place_free("2780", BLACK, cx_stud=cx_v, cy_plate=26.75, cz_stud=cz_v, rot=R_PIN_Y, custom_shape="rot_swash")

    # ========================================================================
    # 5. Exposed 3-Blade Gimbaled Hub (`DBG`/`Black`, NO SPINNER!) (`sub_mozzo_rotore.ldr`)
    # ========================================================================
    m.next_step("Mozzo gimbal a 3 bracci DBG/Black (senza ogiva/spinner)", "Rotor Hub")
    place_hex_ring("32523", DBG, cy_lo=32.0, cy_hi=34.5, phi0=0.0, shape_tag="rotor_hub")
    for k in range(3):
        phi = k * 120.0
        cx_a, cz_a = rad_xz(R_ARM_MID, phi)
        m.place_free("32316", BLACK, cx_stud=cx_a, cy_plate=37.0, cz_stud=cz_a, rot=rot_beam_rad(phi), custom_shape="rotor_hub")

    for k_v in range(6):
        cx_v, cz_v = rad_xz(R_HEX, k_v * 60.0)
        if k_v % 2 == 0:
            # Even vertices join Plane A (32.0) + Plane B (34.5) + Hub Arm (37.0): Y=[-306,-246]
            m.place_free("6558", BLACK, cx_stud=cx_v, cy_plate=34.5,  cz_stud=cz_v, rot=R_PIN_Y, custom_shape="rotor_hub")
        else:
            m.place_free("2780", BLACK, cx_stud=cx_v, cy_plate=33.25, cz_stud=cz_v, rot=R_PIN_Y, custom_shape="rotor_hub")

    # Exposed top central retaining nut on 3708 mast (Y=[-323,-305], NO SPINNER!)
    m.place_free("3713", YELLOW, cx_stud=0.0, cy_plate=39.25, cz_stud=0.0, rot=R_GEAR_Y, custom_shape="rotor_hub")

    # ========================================================================
    # 6. 3 Vertical Cyclic/Collective Pitch-Link Pushrods & Offset Horns (`sub_bielle_passo.ldr`)
    # ========================================================================
    m.next_step("3 Bielle passo ciclico/collettivo e squadrette offset Red", "Pitch Links")
    for k in range(3):
        phi = k * 120.0
        phi_ear = phi + PHI_PITCH_OFF
        # Horizontal tangent Red 41677 offset pitch horn at (r=80.0, T=0..20, cy=34.75 -> Y=[-283,-273])
        cx_h0, cz_h0 = rad_xz(R_EARS, phi, tang_ldu=0.0)
        m.place_free(
            "41677", RED,
            cx_stud=cx_h0, cy_plate=34.75, cz_stud=cz_h0,
            rot=rot_beam_rad(phi + 90.0),
            custom_shape=f"pitch_link_{k}",
        )
        # Vertical 6558 pivot pin joining horn hole0 (34.75) through hub arm (37.0) & blade cuff (39.5): Y=[-330,-270]
        m.place_free("6558", BLACK, cx_stud=cx_h0, cy_plate=37.5, cz_stud=cz_h0, rot=R_PIN_Y, custom_shape=f"pitch_link_{k}")

        # Vertical Red 3706 (6L = ±60 LDU) Pitch-Link Pushrod at exact (r=82.462, phi_ear), cy=29.0 -> Y=[-292,-172]
        # Coaxially threads BOTH Yellow rotating swashplate ear (cy=23.0=-184) AND Pitch Horn tip (cy=34.75=-278)!
        cx_pl, cz_pl = rad_xz(R_PITCH_EAR, phi_ear)
        m.place_free("3706", RED, cx_stud=cx_pl, cy_plate=29.0, cz_stud=cz_pl, rot=R_PIN_Y, custom_shape=f"pitch_link_{k}")

    # ========================================================================
    # 7. 3 Proprotor Blades (`Black`/`White`/`Yellow`, NO SPINNER!) (`sub_pale_rotore.ldr`)
    # ========================================================================
    m.next_step("3 Pale proprotor Black/White/Yellow ad alta visibilita (diametro 45 studs)", "Rotor Blades")
    for k in range(3):
        phi = k * 120.0
        btag = f"blade_{k}"
        r_mat = rot_beam_rad(phi)

        # Yellow 3L Blade Root Cuff (r=80.0 -> [51,109], cy=39.5 -> Y=[-325,-307])
        cx_c, cz_c = rad_xz(80.0, phi)
        m.place_free("32523", YELLOW, cx_stud=cx_c, cy_plate=39.5, cz_stud=cz_c, rot=r_mat, custom_shape=btag)

        # White 7L Upper Blade Root Adapter (r=140.0 -> [71,209], cy=42.0 -> Y=[-345,-327])
        cx_w, cz_w = rad_xz(140.0, phi)
        m.place_free("32524", WHITE, cx_stud=cx_w, cy_plate=42.0, cz_stud=cz_w, rot=r_mat, custom_shape=btag)

        # Black 15L Main Proprotor Blade Spar (r=260.0 -> [111,409], cy=39.5 -> Y=[-325,-307])
        cx_b, cz_b = rad_xz(260.0, phi)
        m.place_free("32278", BLACK, cx_stud=cx_b, cy_plate=39.5, cz_stud=cz_b, rot=r_mat, custom_shape=btag)

        # Yellow 5L High-Visibility Rotor Tip (r=400.0 -> [351,449], cy=42.0 -> Y=[-345,-327])
        cx_t, cz_t = rad_xz(400.0, phi)
        m.place_free("32316", YELLOW, cx_stud=cx_t, cy_plate=42.0, cz_stud=cz_t, rot=r_mat, custom_shape=btag)

        # Vertical pins locking hub arm -> cuff -> White adapter -> Black blade -> Yellow tip!
        for r_pin, cy_p in ((100.0, 38.25), (120.0, 40.75), (160.0, 40.75), (200.0, 40.75), (360.0, 40.75), (400.0, 40.75)):
            cx_p, cz_p = rad_xz(r_pin, phi)
            m.place_free("2780", BLACK, cx_stud=cx_p, cy_plate=cy_p, cz_stud=cz_p, rot=R_PIN_Y, custom_shape=btag)

    return m


def main():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    parser = argparse.ArgumentParser(description="Build V-22 Osprey Study 5: Exposed Proprotor & Swashplate Mechanism.")
    parser.add_argument("--out-dir", default=os.path.join(root, "v22_osprey", "s5_rotor_swashplate"))
    args = parser.parse_args()

    model = build_s5_rotor_swashplate()
    meta = {
        "id": "s5",
        "title": "Studio 5: Rotore Tri-Pala con Ciclico & Collettivo (senza motore/nacelle/spinner)",
        "subtitle": "Scala ~1:10 Banco Cinematica · Piatto fisso Blue + piatto rotante Yellow + bielle passo Red",
        "scale": "~1:10",
        "exclusions": ["Nessun motore AE1107C, nessuna nacelle, nessuna ogiva/spinner sul mozzo"],
        "swashStatY": 160.0,
        "swashRotY": 184.0,
        "hubY": 296.0,
        "bladeY": 320.0,
        "pitchOffDeg": 14.0362,
        "rArm": 80.0,
    }
    finalize_study(
        study_id="v22_s5",
        model=model,
        out_dir=args.out_dir,
        prefix="v22_s5_rotor_swashplate",
        submodel_defs=SUBMODELS,
        classify_fn=classify_part,
        open_exclude_groups={"sub_pale_rotore.ldr"},
        meta=meta,
    )


if __name__ == "__main__":
    main()
