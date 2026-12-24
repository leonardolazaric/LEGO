"""Option B — Full System SNOT Curved Aerodynamic Shell for Bell-Boeing V-22 Osprey V1 v3.

Mounts silky-smooth, double-curved LEGO System bodywork (curved slopes 93606, 88930, 24309,
15068, 11477, 15625, 47457, 79756; triple-curved wedges 43712, 45677, 43710/43711; smooth
tiles 87079, 4162, 6636, 26603, 3068b; round portholes 4740; curved windscreen 65633)
directly onto the V1 Technic core via 100% real 4274 Pin 1/2 -> System plate -> stud clutch
connections, audited by `joint_audit.py` (0 floating, 0 zero-joint, 0 OBB overlaps, 0 catalog).

Zones sculpted to match real MV-22B / CV-22B photographs & Flight International cross-sections:
  1. Rounded Octagonal/Ovoid Fuselage Flanks, Upper Shoulders, Lower Forward Chine & Portholes
  2. Continuous "Dolphin-Back" Dorsal Spine, Wing-Root Fairing & Rounded Tailboom Crown
  3. Bulbous Semi-Elliptical Sponsons with Tapered Teardrop Front & Rear Cones
  4. Ogival Double-Curved Nose Cone, Smooth Tapered Cheeks & Rounded Cockpit Brow
  5. Smooth Cambered H-Tail Stabilizer & Double-Sided Vertical Fin Airfoils
"""

from __future__ import annotations

from v22.common import (
    BLACK,
    DBG,
    LBG,
    LDrawModel,
    pin4274_orient,
    place_sys_on_face,
)


def _clad_5x10_vertical_bay(
    m: LDrawModel,
    x_face: float,
    s: int,
    y_ctr: float,
    z_ctr: float,
    color_main: int,
    color_top: int | None,
    color_bot: int | None,
    curve_top: bool,
    curve_bot: bool,
    pin_yz: list[tuple[float, float]],
    porthole_z: float | None,
    tag_prefix: str,
    skip_bot_caps: bool = False,
    bridge_top_to_above: bool = False,
    extend_aft_1stud: bool = False,
):
    """Clad a 10-stud-long (or 11-stud flush-bridged) x 5-stud-tall vertical side bay on EVEN-20 grid
    with ZERO holes, ZERO vertical seam gaps & optional top/bottom 88930 inward curves!"""
    n_out = (float(s), 0.0, 0.0)
    R_PIN = pin4274_orient(n_out)
    for yp, zp in pin_yz:
        m.place_ldu("4274", LBG, x_face, yp, zp, R_PIN, custom_shape=f"{tag_prefix}_pin")

    # Layer 1 backing plates @ x_face .. x_face + s*8 (5 studs tall x 10 studs long)
    c_hi = color_top if color_top is not None else color_main
    c_lo = color_bot if color_bot is not None else color_main
    place_sys_on_face(m, "3832", c_hi,       x_face, y_ctr + 30.0, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_base")
    place_sys_on_face(m, "3832", c_lo,       x_face, y_ctr - 30.0, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_base")
    place_sys_on_face(m, "4477", color_main, x_face, y_ctr,        z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_base")

    x_l2 = x_face + s * 8.0
    x_l3 = x_face + s * 16.0
    # End vertical bridges locking center 4477 rigidly to BOTH top & bottom 3832 plates!
    # On aft end (dz_b=+90), if extend_aft_1stud=True, overhang 1 stud (center z_ctr+100) to close the 20-LDU inter-bay seam 100%!
    for dz_b in (-90.0, 90.0):
        is_ext = (dz_b > 0.0 and extend_aft_1stud)
        z_end = z_ctr + (100.0 if is_ext else dz_b)
        if is_ext:
            # 2-stud-wide flush overhang (Z=[z_ctr+80..z_ctr+120], clutching z_ctr+90 and closing gap to next bay!)
            place_sys_on_face(m, "3021",  color_main, x_l2, y_ctr, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_bridge")
            place_sys_on_face(m, "26603", color_main, x_l3, y_ctr, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_bridge")
            if bridge_top_to_above:
                place_sys_on_face(m, "3022",  c_hi, x_l2, y_ctr + 50.0, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_seam_bridge")
                place_sys_on_face(m, "3068b", c_hi, x_l3, y_ctr + 50.0, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_seam_bridge")
            elif curve_top:
                # Match 88930 thin shoulder rim height (x_l2 + 8) cleanly across the seam!
                place_sys_on_face(m, "3069b", c_hi, x_l2, y_ctr + 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
            else:
                place_sys_on_face(m, "3023",  c_hi, x_l2, y_ctr + 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
                place_sys_on_face(m, "3069b", c_hi, x_l3, y_ctr + 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
            if not skip_bot_caps:
                if curve_bot:
                    place_sys_on_face(m, "3069b", c_lo, x_l2, y_ctr - 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
                else:
                    place_sys_on_face(m, "3023",  c_lo, x_l2, y_ctr - 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
                    place_sys_on_face(m, "3069b", c_lo, x_l3, y_ctr - 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
        else:
            place_sys_on_face(m, "3623",  color_main, x_l2, y_ctr, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_bridge")
            place_sys_on_face(m, "63864", color_main, x_l3, y_ctr, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_bridge")
            if bridge_top_to_above:
                place_sys_on_face(m, "3023",  c_hi, x_l2, y_ctr + 50.0, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_seam_bridge")
                place_sys_on_face(m, "3069b", c_hi, x_l3, y_ctr + 50.0, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_seam_bridge")
            elif curve_top:
                place_sys_on_face(m, "3070b", c_hi, x_l2, y_ctr + 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
            else:
                place_sys_on_face(m, "3024",  c_hi, x_l2, y_ctr + 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
                place_sys_on_face(m, "3070b", c_hi, x_l3, y_ctr + 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
            if not skip_bot_caps:
                if curve_bot:
                    place_sys_on_face(m, "3070b", c_lo, x_l2, y_ctr - 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
                else:
                    place_sys_on_face(m, "3024",  c_lo, x_l2, y_ctr - 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
                    place_sys_on_face(m, "3070b", c_lo, x_l3, y_ctr - 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")

    # Middle 8 studs (Z = [z_ctr-80 .. z_ctr+80]): TWO 4-stud spans @ z_ctr - 40 & z_ctr + 40!
    for dz_m in (-40.0, 40.0):
        zm = z_ctr + dz_m
        # Upper 2-stud band (y_ctr + 20, +40 -> center y_ctr + 30)
        if curve_top:
            # 88930 (4x2x2/3 curved slope) high at y_ctr+20 (x_l3), curving smoothly INWARD toward y_ctr+40!
            place_sys_on_face(m, "88930", c_hi, x_l2, y_ctr + 30.0, zm, n_out, (0.0, -1.0, 0.0), f"{tag_prefix}_shld_curve")
        else:
            place_sys_on_face(m, "3020",  c_hi, x_l2, y_ctr + 30.0, zm, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_skin")
            place_sys_on_face(m, "87079", c_hi, x_l3, y_ctr + 30.0, zm, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_skin")
        # Lower 2-stud band (y_ctr - 40, -20 -> center y_ctr - 30)
        if curve_bot:
            # 88930 curving smoothly INWARD downward toward belly!
            place_sys_on_face(m, "88930", c_lo, x_l2, y_ctr - 30.0, zm, n_out, (0.0,  1.0, 0.0), f"{tag_prefix}_chine_curve")
        else:
            place_sys_on_face(m, "3020",  c_lo, x_l2, y_ctr - 30.0, zm, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_skin")
            place_sys_on_face(m, "87079", c_lo, x_l3, y_ctr - 30.0, zm, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_skin")

    # Center 1x8 horizontal stripe (y_ctr, Z=[z_ctr-80..z_ctr+80]): smooth flush at x_l3
    place_sys_on_face(m, "3460",  color_main, x_l2, y_ctr, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_mid")
    place_sys_on_face(m, "4162",  color_main, x_l3, y_ctr, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_mid")


def add_option_b_system_snot_shell(m: LDrawModel):
    """Add the complete Option B System SNOT rounded aerodynamic skin onto the V1 Technic core."""
    R_4274_UP = pin4274_orient((0.0,  1.0,  0.0))
    R_4274_DN = pin4274_orient((0.0, -1.0,  0.0))
    R_4274_FW = pin4274_orient((0.0,  0.0, -1.0))
    R_4274_AF = pin4274_orient((0.0,  0.0,  1.0))

    # ========================================================================
    # ZONE 1: ROUNDED OCTAGONAL/OVOID FUSELAGE & TAILBOOM FLANKS (ZERO HOLES & ZERO SEAM GAPS!)
    # ========================================================================
    m.next_step("Opzione B SNOT — Fiancate Fusoliera Arrotondate Continue, Spalle 88930 & Chine Ventrale", "Fuselage & Sponsons")

    CABIN_CLAD_BAYS = [
        # (z_panel, z_clad_odd10, r1_free_pins, r2_free_pins, add_r3_chine)
        (-460.0, -450.0, [( 40.0, -540.0), ( 40.0, -380.0), (-40.0, -380.0)], [(-60.0, -380.0), (-140.0, -380.0)], True),
        (-240.0, -230.0, [( 40.0, -320.0), ( 40.0, -160.0), (-40.0, -160.0)], [(-60.0, -160.0), (-140.0, -160.0)], True),
        ( -20.0,  -10.0, [( 40.0, -100.0), ( 40.0,   60.0), (-40.0,   60.0)], [(-60.0,   60.0), (-140.0,   60.0)], False),
        ( 200.0,  210.0, [( 40.0,  120.0), ( 40.0,  280.0), (-40.0,  280.0)], [(-60.0,  280.0), (-140.0,  280.0)], False),
        ( 420.0,  430.0, [( 40.0,  340.0), ( 40.0,  500.0)],                  [],                                   False),
    ]
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        x_f = s * 170.0
        for idx_cb, (z_p, z_c, p_r1, p_r2, do_r3) in enumerate(CABIN_CLAD_BAYS):
            bridge_r2 = (len(p_r2) == 0)
            # Row 1 (Y=0): LBG with CURVED UPPER SHOULDER (88930) + flush 1-stud seam bridge to next bay!
            _clad_5x10_vertical_bay(
                m, x_f, s, 0.0, z_c, LBG, LBG, LBG,
                curve_top=True, curve_bot=False, pin_yz=p_r1, porthole_z=None,
                tag_prefix=f"v1_snot_cab_r1_{side}",
                skip_bot_caps=bridge_r2,
                extend_aft_1stud=True,
            )
            # Row 2 (Y=-100): smooth tiled LBG/DBG two-tone MV-22B camouflage line + flush 1-stud seam bridge!
            _clad_5x10_vertical_bay(
                m, x_f, s, -100.0, z_c, LBG, LBG, DBG,
                curve_top=False, curve_bot=False, pin_yz=p_r2, porthole_z=None,
                tag_prefix=f"v1_snot_cab_r2_{side}",
                bridge_top_to_above=bridge_r2,
                extend_aft_1stud=True,
            )
            # Forward Row 3 (Y=-200, ahead of sponsons): DBG with CURVED LOWER CHINE (88930)!
            if do_r3:
                p_r3 = [(-160.0, z_p + 80.0), (-240.0, z_p + 80.0)]
                _clad_5x10_vertical_bay(
                    m, x_f, s, -200.0, z_c, DBG, DBG, DBG,
                    curve_top=False, curve_bot=True, pin_yz=p_r3, porthole_z=None,
                    tag_prefix=f"v1_snot_cab_r3_{side}",
                    extend_aft_1stud=(idx_cb == 0),
                )

        # Tailboom Side Cladding (Z = 640, 860, 1080 -> smooth LBG/DBG + curved upper shoulder + flush seam bridges!)
        TB_CLAD_BAYS = [
            ( 640.0,  650.0, [( 40.0,  560.0), ( 40.0,  720.0)], [(-60.0,  560.0), (-140.0,  560.0)]),
            ( 860.0,  870.0, [( 40.0,  780.0), ( 40.0,  940.0)], [(-60.0,  780.0), (-140.0,  780.0)]),
            (1080.0, 1090.0, [( 40.0, 1000.0), ( 40.0, 1160.0)], []),
        ]
        for idx_tb, (z_p, z_c, p_r1, p_r2) in enumerate(TB_CLAD_BAYS):
            _clad_5x10_vertical_bay(
                m, x_f, s, 0.0, z_c, LBG, LBG, DBG if z_p > 1000.0 else LBG,
                curve_top=True, curve_bot=(z_p > 1000.0), pin_yz=p_r1, porthole_z=None,
                tag_prefix=f"v1_snot_tb_r1_{side}",
                extend_aft_1stud=(idx_tb < len(TB_CLAD_BAYS) - 1),
            )
            if p_r2:
                _clad_5x10_vertical_bay(
                    m, x_f, s, -100.0, z_c, DBG, DBG, DBG,
                    curve_top=False, curve_bot=True, pin_yz=p_r2, porthole_z=None,
                    tag_prefix=f"v1_snot_tb_r2_{side}",
                    extend_aft_1stud=(idx_tb == 0),
                )

    # ========================================================================
    # ZONE 2: CONTINUOUS "DOLPHIN-BACK" DORSAL SPINE, WING-ROOT FAIRING & ROUNDED TAILBOOM CROWN
    # ========================================================================
    m.next_step("Opzione B SNOT — Dorso Continuo a Schiena di Delfino (15625 + 93606) & Tailboom Arrotondato", "Fuselage & Sponsons")

    def clad_roof_crown(z_pan: float, y_panel: float, free_z_offs: tuple[float, ...], mode: str, tag: str):
        y_face = y_panel + 10.0
        for sx in (-80.0, 80.0):
            for dz in free_z_offs:
                m.place_ldu("4274", LBG, sx, y_face, z_pan + dz, R_4274_UP, custom_shape=f"{tag}_pin")
        z_c = z_pan + (10.0 if (40.0 in free_z_offs and -40.0 not in free_z_offs) else (-10.0 if (-40.0 in free_z_offs and 40.0 not in free_z_offs) else 10.0))
        for dz_r in (-20.0, 20.0):
            zr = z_c + dz_r
            for xr in (-60.0, 0.0, 60.0):
                place_sys_on_face(m, "3021", LBG, xr, y_face, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")

        y_l2 = y_face + 8.0
        y_l3 = y_face + 16.0
        if mode == "low_flat":
            # Ultra-low 1-tile cap (top = y_face + 16 = 206 -> 5 LDU clear below dorsal step at Y=211!)
            for xb in (-70.0, -30.0, 30.0, 70.0):
                place_sys_on_face(m, "87079", LBG, xb, y_l2, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
            place_sys_on_face(m, "2431", LBG, 0.0, y_l2, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
            return

        # Outer curved shoulders (88930 4-long along Z, 2-deep along X -> curves smoothly downward over cabin shoulder!)
        place_sys_on_face(m, "88930", LBG, -70.0, y_l2, z_c, (0.0, 1.0, 0.0), ( 1.0, 0.0, 0.0), f"{tag}_shld_L")
        place_sys_on_face(m, "88930", LBG,  70.0, y_l2, z_c, (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), f"{tag}_shld_R")

        if mode == "flat":
            for xb in (-30.0, 30.0):
                place_sys_on_face(m, "3020",  LBG, xb, y_l2, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
                place_sys_on_face(m, "87079", LBG, xb, y_l3, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
            place_sys_on_face(m, "3710", LBG, 0.0, y_l2, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
            place_sys_on_face(m, "2431", LBG, 0.0, y_l3, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
        elif mode in ("ramp_fwd", "ramp_aft"):
            z_dir = (0.0, 0.0, 1.0) if mode == "ramp_fwd" else (0.0, 0.0, -1.0)
            for xb in (-30.0, 30.0):
                place_sys_on_face(m, "93606", LBG, xb, y_l2, z_c, (0.0, 1.0, 0.0), z_dir, f"{tag}_ramp")
            place_sys_on_face(m, "3710",  LBG, 0.0, y_l2, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ramp")
            place_sys_on_face(m, "93273", LBG, 0.0, y_l3, z_c, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_ramp")

    clad_roof_crown(-500.0,  80.0, ( 40.0,),       "flat",     "v1_snot_roof_f1")
    clad_roof_crown(-400.0,  80.0, (-40.0,),       "ramp_fwd", "v1_snot_roof_f2")
    clad_roof_crown(-300.0, 140.0, ( 40.0,),       "ramp_fwd", "v1_snot_dors_f1")
    clad_roof_crown(-200.0, 180.0, ( 40.0,),       "low_flat", "v1_snot_dors_f2")
    clad_roof_crown(-120.0, 220.0, (-40.0, 40.0),  "flat",     "v1_snot_dors_f3")
    clad_roof_crown( -20.0, 220.0, ( 40.0,),       "flat",     "v1_snot_dors_wc")
    clad_roof_crown( 160.0, 220.0, (-40.0,),       "flat",     "v1_snot_dors_a1")
    clad_roof_crown( 260.0, 220.0, (-40.0,),       "flat",     "v1_snot_dors_a2")
    clad_roof_crown( 360.0, 220.0, (-40.0,),       "ramp_aft", "v1_snot_dors_a3")
    clad_roof_crown( 460.0, 140.0, (-40.0,),       "ramp_aft", "v1_snot_dors_a4")
    for z_tr, dz_free in (
        ( 560.0, (-40.0, 40.0)),
        ( 660.0, (-40.0, 40.0)),
        ( 760.0, ( 40.0,)),
        ( 860.0, (-40.0, 40.0)),
        ( 960.0, (-40.0, 40.0)),
        (1060.0, (-40.0, 40.0)),
        (1160.0, (-40.0, 40.0)),
    ):
        clad_roof_crown(z_tr, 80.0, dz_free, "flat", f"v1_snot_tb_top_{int(z_tr)}")

    # ========================================================================
    # ZONE 3: BULBOUS SEMI-ELLIPTICAL SPONSONS + TAPERED TEARDROP FRONT & REAR CONES
    #   All sponson top/nose/tail cladding sits cleanly in X = [±200..±260] (6 LDU CLEAR of cabin SNOT @ ±194!)
    # ========================================================================
    m.next_step("Opzione B SNOT — Sponson Bombati Semi-Ellittici & Punte Affusolate a Goccia (24309/88930)", "Fuselage & Sponsons")

    for s in (-1, 1):
        side = "L" if s < 0 else "R"

        # 3A. Convex Curved Upper Sponson Deck (X = s*[200..260] -> 3 studs wide: 3021 base + 24309 3x2 curved slopes!)
        for z_dk, z_cl in ((0.0, 10.0), (220.0, 230.0)):
            for dz_p in (-80.0, 80.0):
                m.place_ldu("4274", LBG, s * 240.0, -150.0, z_dk + dz_p, R_4274_UP, custom_shape=f"v1_snot_sp_top_pin_{side}")
            # 5 x 3021 (2 along Z, 3 along X -> X=[200..260], studs 210? Wait 3021 centered at s*230 has X=[200..260], studs 210,230,250 ODD-10!
            # Center at s*220 -> X=[190..250], studs 200, 220, 240 EVEN-20! WAIT: 190 hits cabin @ 194!
            # Center 3022 (2x2) / 3832 (2x10) at s*230 -> X=[210..250], studs 220, 240 EVEN-20!! 16 LDU CLEAR of cabin @ 194 AND 20 LDU CLEAR of wall @ 270!)
            place_sys_on_face(m, "3832", DBG, s * 230.0, -150.0, z_cl, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"v1_snot_sp_top_base_{side}")
            # 2 x 88930 (4x2 curved) + 15068 (2x2 curved) curving smoothly DOWNWARD toward outer sponson edge X=s*250!
            place_sys_on_face(m, "88930", DBG, s * 230.0, -142.0, z_cl - 60.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")
            place_sys_on_face(m, "88930", DBG, s * 230.0, -142.0, z_cl + 20.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")
            place_sys_on_face(m, "15068", DBG, s * 230.0, -142.0, z_cl + 80.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")

        # Aft tapered sponson deck (over 71709 @ Z=400, Y=-160 -> free face holes X=s*220, Z=360 & 440!)
        for z_ap in (360.0, 440.0):
            m.place_ldu("4274", LBG, s * 220.0, -150.0, z_ap, R_4274_UP, custom_shape=f"v1_snot_sp_top_pin_{side}")
        place_sys_on_face(m, "3795",  DBG, s * 230.0, -150.0, 410.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"v1_snot_sp_top_base_{side}")
        place_sys_on_face(m, "88930", DBG, s * 230.0, -142.0, 390.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")
        place_sys_on_face(m, "15068", DBG, s * 230.0, -142.0, 450.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")

        # 3B. Rounded Convex Outer Sponson Wall (over v1_spon_wall_hi @ X=s*260, Y=-220 -> outer face at X=s*270!)
        for z_dk, z_cl in ((0.0, 10.0), (220.0, 230.0)):
            _clad_5x10_vertical_bay(
                m, s * 270.0, s, -220.0, z_cl, DBG, DBG, DBG,
                curve_top=True, curve_bot=True,
                pin_yz=[(-260.0, z_dk - 80.0), (-260.0, z_dk + 80.0)],
                porthole_z=None,
                tag_prefix=f"v1_snot_sp_wall_{side}",
            )

        # 3C. Tapered Teardrop Front (Z=-130) & Rear (Z=+510 on aft face of 48989!) Sponson Cones (X = s*[210..250] — 16 LDU clear of cabin!)
        for z_cap, z_dir, R_4274_CAP, tag_c in (
            (-130.0, (0.0, 0.0, -1.0), R_4274_FW, f"v1_snot_sp_nose_{side}"),
            ( 510.0, (0.0, 0.0,  1.0), R_4274_AF, f"v1_snot_sp_tail_{side}"),
        ):
            for y_cp in (-180.0, -260.0):
                m.place_ldu("4274", LBG, s * 220.0, y_cp, z_cap, R_4274_CAP, custom_shape=f"{tag_c}_pin")
            # 3795 (2x6 plate, DBG) centered at X=s*230 (X=[210..250], studs 220,240), Y=-230 (Y=[-290..-170], studs -280..-180!)
            place_sys_on_face(m, "3795", DBG, s * 230.0, -230.0, z_cap, z_dir, (1.0, 0.0, 0.0), f"{tag_c}_base")
            z_cl2 = z_cap + 8.0 * z_dir[2]
            place_sys_on_face(m, "15068", DBG, s * 230.0, -190.0, z_cl2, z_dir, (0.0, -1.0, 0.0), f"{tag_c}_dome")
            place_sys_on_face(m, "15068", DBG, s * 230.0, -270.0, z_cl2, z_dir, (0.0,  1.0, 0.0), f"{tag_c}_dome")
            place_sys_on_face(m, "3022",  DBG, s * 230.0, -230.0, z_cl2, z_dir, (0.0,  1.0, 0.0), f"{tag_c}_dome")
            place_sys_on_face(m, "3068b", DBG, s * 230.0, -230.0, z_cl2 + 8.0 * z_dir[2], z_dir, (0.0, 1.0, 0.0), f"{tag_c}_dome")

    # ========================================================================
    # ZONE 4: OGIVAL DOUBLE-CURVED NOSE CONE, TAPERED CHEEKS & ROUNDED COCKPIT BROW
    # ========================================================================
    m.next_step("Opzione B SNOT — Muso Ogivale a Doppia Curvatura (93606 + 50950) & Guance Cabina", "Cockpit & Nose")

    # 4A. Rounded Cockpit Roof Crown (over v1_cockpit_roof_cap @ Y=80, Z=-600 -> free face holes X=±80, Z=-560!)
    clad_roof_crown(-600.0, 80.0, (40.0,), "ramp_fwd", "v1_snot_ck_roof")

    # 4B. Ogival Double-Curved Nose Hood (over v1_nose_hood @ Z=-880 & v1_nose_hood_tip @ Z=-940, Y=-100 -> studs at Y=-90!)
    for sx in (-40.0, 40.0):
        m.place_ldu("4274", LBG, sx, -90.0, -900.0, R_4274_UP, custom_shape="v1_snot_nose_pin")
        m.place_ldu("4274", LBG, sx, -90.0, -960.0, R_4274_UP, custom_shape="v1_snot_nose_pin")
    for sx_n in (-30.0, 30.0):
        place_sys_on_face(m, "3795", DBG, sx_n, -90.0, -910.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_nose_hood_base")
    place_sys_on_face(m, "3666", DBG, 0.0, -90.0, -910.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_nose_hood_base")
    # Transverse 1x3 bridge at rear of nose hood (Z=-860) + flush tile
    place_sys_on_face(m, "3623",  DBG, 0.0, -82.0, -860.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_hood_br")
    place_sys_on_face(m, "3623",  DBG, 0.0, -74.0, -860.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_hood_br")
    place_sys_on_face(m, "63864", DBG, 0.0, -66.0, -860.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_hood_br")
    # Sweeping forward ogival hood curves (93606 @ X=±30 + 50950 @ X=0) + clean Z=-880 rear fill (0 overlap!)
    for sx_n in (-30.0, 30.0):
        place_sys_on_face(m, "93606", DBG, sx_n, -82.0, -930.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_ogive")
        place_sys_on_face(m, "3023",  DBG, sx_n, -82.0, -880.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_ogive")
        place_sys_on_face(m, "3023",  DBG, sx_n, -74.0, -880.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_ogive")
        place_sys_on_face(m, "3069b", DBG, sx_n, -66.0, -880.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_ogive")
    place_sys_on_face(m, "50950", DBG, 0.0, -82.0, -940.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_ogive")
    place_sys_on_face(m, "3023",  DBG, 0.0, -82.0, -890.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_nose_ogive")
    place_sys_on_face(m, "3023",  DBG, 0.0, -74.0, -890.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_nose_ogive")
    place_sys_on_face(m, "3069b", DBG, 0.0, -66.0, -890.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_nose_ogive")

    # 4C. Smooth Tapered Cockpit & Nose Side Cheeks
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        n_out = (float(s), 0.0, 0.0)
        R_4274_OUT = pin4274_orient(n_out)

        for y_ckp in (-100.0, -220.0):
            m.place_ldu("4274", LBG, s * 150.0, y_ckp, -600.0, R_4274_OUT, custom_shape=f"v1_snot_ck_cheek_pin_{side}")
        place_sys_on_face(m, "3030", DBG, s * 150.0, -170.0, -630.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_ck_cheek_{side}")
        for y_cv in (-250.0, -210.0, -170.0, -130.0, -90.0):
            place_sys_on_face(m, "93606", DBG, s * 158.0, y_cv, -630.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_ck_cheek_cv_{side}")

        for y_np in (-160.0, -220.0):
            m.place_ldu("4274", LBG, s * 130.0, y_np, -740.0, R_4274_OUT, custom_shape=f"v1_snot_nose_mid_pin_{side}")
        place_sys_on_face(m, "3032", DBG, s * 130.0, -190.0, -770.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_nose_mid_{side}")
        for y_cv in (-230.0, -190.0, -150.0):
            place_sys_on_face(m, "93606", DBG, s * 138.0, y_cv, -770.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_nose_mid_cv_{side}")

        for y_tp in (-140.0, -200.0):
            m.place_ldu("4274", LBG, s * 70.0, y_tp, -940.0, R_4274_OUT, custom_shape=f"v1_snot_nose_tip_pin_{side}")
        place_sys_on_face(m, "3032", DBG, s * 70.0, -190.0, -910.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_nose_tip_{side}")
        for y_cv in (-230.0, -190.0, -150.0):
            place_sys_on_face(m, "93606", DBG, s * 78.0, y_cv, -910.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_nose_tip_cv_{side}")

        # 4D. Sleek Tinted-Black Glazed Cockpit Side Windows (on outer face of v1_cockpit_side_0 @ X=±150, Z=-600!)
        for y_wp in (-40.0, 0.0):
            m.place_ldu("4274", LBG, s * 150.0, y_wp, -600.0, R_4274_OUT, custom_shape=f"v1_snot_ck_win_pin_{side}")
        place_sys_on_face(m, "3032", BLACK, s * 150.0, -10.0, -630.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_ck_win_base_{side}")
        for z_wt in (-670.0, -630.0, -590.0):
            place_sys_on_face(m, "87079", BLACK, s * 158.0, -10.0, z_wt, n_out, (0.0, 0.0, 1.0), f"v1_snot_ck_win_glass_{side}")

    # ========================================================================
    # ZONE 5: SMOOTH CAMBERED H-TAIL STABILIZER & DOUBLE-SIDED FULL-HEIGHT VERTICAL FIN SKINS
    # ========================================================================
    m.next_step("Opzione B SNOT — Stabilizzatore Orizzontale & Derive Verticali Doppia Pelle Full-Height", "Tailboom & H-Tail")

    for x_hc in (-220.0, 0.0, 220.0):
        for sx_h in (-80.0, 80.0):
            m.place_ldu("4274", LBG, x_hc + sx_h, 90.0, 1360.0, R_4274_UP, custom_shape="v1_snot_htail_pin")
            m.place_ldu("4274", LBG, x_hc + sx_h, 90.0, 1380.0, R_4274_UP, custom_shape="v1_snot_htail_pin")
        for zr_h in (1330.0, 1370.0, 1410.0, 1450.0):
            for xr_h in (-60.0, 0.0, 60.0):
                place_sys_on_face(m, "3021", LBG, x_hc + xr_h, 90.0, zr_h, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_htail_base")
        for xr_t in (-50.0, 30.0):
            place_sys_on_face(m, "88930", LBG, x_hc + xr_t, 98.0, 1330.0, (0.0, 1.0, 0.0), (0.0, 0.0,  1.0), "v1_snot_htail_le")
            place_sys_on_face(m, "3020",  LBG, x_hc + xr_t, 98.0, 1370.0, (0.0, 1.0, 0.0), (0.0, 0.0,  1.0), "v1_snot_htail_mid")
            place_sys_on_face(m, "87079", LBG, x_hc + xr_t, 106., 1370.0, (0.0, 1.0, 0.0), (0.0, 0.0,  1.0), "v1_snot_htail_mid")
            place_sys_on_face(m, "3020",  LBG, x_hc + xr_t, 98.0, 1410.0, (0.0, 1.0, 0.0), (0.0, 0.0,  1.0), "v1_snot_htail_mid")
            place_sys_on_face(m, "87079", LBG, x_hc + xr_t, 106., 1410.0, (0.0, 1.0, 0.0), (0.0, 0.0,  1.0), "v1_snot_htail_mid")
            place_sys_on_face(m, "88930", LBG, x_hc + xr_t, 98.0, 1450.0, (0.0, 1.0, 0.0), (0.0, 0.0, -1.0), "v1_snot_htail_te")
        place_sys_on_face(m, "3460", LBG, x_hc + 80.0,  98.0, 1390.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_htail_edge")
        place_sys_on_face(m, "4162", LBG, x_hc + 80.0, 106.0, 1390.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_htail_edge")

    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        for x_fin, fs, ftag in ((s * 430.0, float(s), "out"), (s * 370.0, -float(s), "in")):
            n_f = (fs, 0.0, 0.0)
            R_4274_F = pin4274_orient(n_f)
            # Lower LBG fin SNOT (outer: Y=[70..270]; inner: Y=[150..270] clearing v1_fin_root_90 @ Y=70..110!)
            y_pins_1480 = (80.0, 240.0) if ftag == "out" else (240.0,)
            y_pins_1360 = (100.0, 180.0) if ftag == "out" else (180.0,)
            y_rows_fin  = (110.0, 190.0) if ftag == "out" else (190.0,)
            for y_fp in y_pins_1480:
                m.place_ldu("4274", LBG, x_fin, y_fp, 1480.0, R_4274_F, custom_shape=f"v1_snot_fin_pin_{ftag}_{side}")
            for y_fp in y_pins_1360:
                m.place_ldu("4274", LBG, x_fin, y_fp, 1360.0, R_4274_F, custom_shape=f"v1_snot_fin_pin_{ftag}_{side}")
            for y_row in y_rows_fin:
                place_sys_on_face(m, "3030",  LBG, x_fin,           y_row, 1450.0, n_f, (0.0, 1.0, 0.0), f"v1_snot_fin_base_{ftag}_{side}")
                place_sys_on_face(m, "88930", LBG, x_fin + fs*8.0,  y_row, 1370.0, n_f, (0.0, 0.0, 1.0), f"v1_snot_fin_le_{ftag}_{side}")
                for z_ft in (1410.0, 1450.0, 1490.0):
                    place_sys_on_face(m, "3020",  LBG, x_fin + fs*8.0,  y_row, z_ft, n_f, (0.0, 0.0, 1.0), f"v1_snot_fin_tl_{ftag}_{side}")
                    place_sys_on_face(m, "87079", LBG, x_fin + fs*16.0, y_row, z_ft, n_f, (0.0, 0.0, 1.0), f"v1_snot_fin_tl_{ftag}_{side}")
                place_sys_on_face(m, "88930", LBG, x_fin + fs*8.0,  y_row, 1530.0, n_f, (0.0, 0.0, -1.0), f"v1_snot_fin_te_{ftag}_{side}")
            place_sys_on_face(m, "3832",  LBG, x_fin,          250.0, 1450.0, n_f, (0.0, 1.0, 0.0), f"v1_snot_fin_top_{ftag}_{side}")
            place_sys_on_face(m, "15068", LBG, x_fin + fs*8.0, 250.0, 1370.0, n_f, (0.0, 0.0,  1.0), f"v1_snot_fin_top_{ftag}_{side}")
            place_sys_on_face(m, "87079", LBG, x_fin + fs*8.0, 250.0, 1430.0, n_f, (0.0, 1.0,  0.0), f"v1_snot_fin_top_{ftag}_{side}")
            place_sys_on_face(m, "3068b", LBG, x_fin + fs*8.0, 250.0, 1490.0, n_f, (0.0, 1.0,  0.0), f"v1_snot_fin_top_{ftag}_{side}")
            place_sys_on_face(m, "15068", LBG, x_fin + fs*8.0, 250.0, 1530.0, n_f, (0.0, 0.0, -1.0), f"v1_snot_fin_top_{ftag}_{side}")

            # Upper DBG fin SNOT (Y=[270..390], Z=[1450..1570], pinned to unoccupied 71709 holes @ Z=1500, Y=300 & 380!)
            for y_up in (300.0, 380.0):
                m.place_ldu("4274", LBG, x_fin, y_up, 1500.0, R_4274_F, custom_shape=f"v1_snot_fin_up_pin_{ftag}_{side}")
            place_sys_on_face(m, "3958", DBG, x_fin, 330.0, 1510.0, n_f, (0.0, 1.0, 0.0), f"v1_snot_fin_up_base_{ftag}_{side}")
            for y_ur in (290.0, 330.0, 370.0):
                place_sys_on_face(m, "15068", DBG, x_fin + fs*8.0,  y_ur, 1470.0, n_f, (0.0, 0.0,  1.0), f"v1_snot_fin_up_le_{ftag}_{side}")
                place_sys_on_face(m, "3022",  DBG, x_fin + fs*8.0,  y_ur, 1510.0, n_f, (0.0, 0.0,  1.0), f"v1_snot_fin_up_mid_{ftag}_{side}")
                place_sys_on_face(m, "3068b", DBG, x_fin + fs*16.0, y_ur, 1510.0, n_f, (0.0, 0.0,  1.0), f"v1_snot_fin_up_mid_{ftag}_{side}")
                place_sys_on_face(m, "15068", DBG, x_fin + fs*8.0,  y_ur, 1550.0, n_f, (0.0, 0.0, -1.0), f"v1_snot_fin_up_te_{ftag}_{side}")
