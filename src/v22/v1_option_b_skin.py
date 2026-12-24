"""Option B — Full System SNOT Curved Aerodynamic Shell for Bell-Boeing V-22 Osprey V1 v4.

Mounts silky-smooth, double-curved LEGO System bodywork AND exact Pythagorean continuous-slope
aerodynamic surfaces (zero stepped terraces!) onto the V1 Technic core via 100% real 4274 Pin 1/2
-> System plate -> stud clutch connections, audited by `joint_audit.py` (0 floating, 0 zero-joint,
0 OBB overlaps, 0 Rebrickable catalog errors).

Zones sculpted to match authentic MV-22B / CV-22B photographs & Flight International cross-sections:
  1. Continuous Zero-Seam Rounded Fuselage & Tailboom Flanks (88930 shoulders + lower forward chine)
  2. Continuous Pythagorean 5-12-13 (22.62 deg) Forward & Aft Dorsal Ramps + Rounded Tailboom Crown
  3. Bulbous Semi-Elliptical Sponsons with Tapered Teardrop Front & Rear Cones
  4. Zero-Step Cockpit & Nose: Single-Plane 3-4-5 (36.87 deg) Glazed Windshield, Smooth Brow,
     Continuous Tapered 5-12-13 (22.62 deg) Nose Cheeks, Oblique Quarter-Windows & Side Glazing
  5. Smooth Cambered H-Tail Stabilizer & Double-Sided Full-Height Vertical Fin Airfoils
"""

from __future__ import annotations

from v22.common import (
    BLACK,
    BLUE,
    DBG,
    LBG,
    TRANS_LIGHT_BLUE,
    LDrawModel,
    R_BEAM_Z_HY,
    R_PIN_X,
    R_PIN_Y,
    SYS_Y_BOT,
    pin4274_orient,
    place_sys_on_face,
    sys_orient,
)


def orient_axes(col0, col1, col2):
    return (col0[0], col1[0], col2[0], col0[1], col1[1], col2[1], col0[2], col1[2], col2[2])


R_BEAM_Z_HX = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
R_BEAM_Y_HX = orient_axes((0.0,  0.0, 1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
R_BEAM_X_HY = orient_axes((0.0,  0.0, 1.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))


def _vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _mat_mul(A, B):
    return tuple(
        A[r * 3 + 0] * B[0 * 3 + c] + A[r * 3 + 1] * B[1 * 3 + c] + A[r * 3 + 2] * B[2 * 3 + c]
        for r in range(3) for c in range(3)
    )


def _conj_ldraw(M):
    return (M[0], -M[1], M[2], -M[3], M[4], -M[5], M[6], -M[7], M[8])


def _make_frame_helpers(
    m: LDrawModel,
    origin: tuple[float, float, float],
    ex: tuple[float, float, float],
    ey: tuple[float, float, float],
    ez: tuple[float, float, float],
):
    """Build exact det=+1 world-to-LDraw placement helpers for an arbitrary orthonormal 3D frame."""
    R_F_LD = _conj_ldraw(orient_axes(ex, ey, ez))
    ox, oy, oz = origin

    def place_f(part_key: str, color: int, lx: float, ly: float, lz: float, R_local, tag: str):
        wx = ox + lx * ex[0] + ly * ey[0] + lz * ez[0]
        wy = oy + lx * ex[1] + ly * ey[1] + lz * ez[1]
        wz = oz + lx * ex[2] + ly * ey[2] + lz * ez[2]
        m.place_ldu(part_key, color, wx, wy, wz, _mat_mul(R_F_LD, R_local), custom_shape=tag)

    def place_sys_f(
        part_key: str,
        color: int,
        lx: float,
        ly: float,
        lz: float,
        n_loc: tuple[float, float, float],
        fwd_loc: tuple[float, float, float],
        tag: str,
    ):
        y_bot = SYS_Y_BOT[part_key]
        px = lx + n_loc[0] * y_bot
        py = ly + n_loc[1] * y_bot
        pz = lz + n_loc[2] * y_bot
        place_f(part_key, color, px, py, pz, sys_orient(n_loc, fwd_loc), tag)

    return place_f, place_sys_f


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
    raise_shoulder_2stud: bool = False,
):
    """Clad a 10-stud-long (or 11-stud flush-bridged) x 5-stud-tall (or 7-stud raised-shoulder) vertical side bay
    on EVEN-20 grid with ZERO holes, ZERO vertical seam gaps & optional top/bottom curves!"""
    n_out = (float(s), 0.0, 0.0)
    R_PIN = pin4274_orient(n_out)
    for yp, zp in pin_yz:
        m.place_ldu("4274", LBG, x_face, yp, zp, R_PIN, custom_shape=f"{tag_prefix}_pin")

    c_hi = color_top if color_top is not None else color_main
    c_lo = color_bot if color_bot is not None else color_main
    place_sys_on_face(m, "3832", c_hi,       x_face, y_ctr + 30.0, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_base")
    place_sys_on_face(m, "3832", c_lo,       x_face, y_ctr - 30.0, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_base")
    place_sys_on_face(m, "4477", color_main, x_face, y_ctr,        z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_base")
    if raise_shoulder_2stud:
        # Classic 2x10 plate extending upper flank +2 studs (Y=[+50..+90]) flush up to 13-stud roof crown!
        place_sys_on_face(m, "3832", c_hi, x_face, y_ctr + 70.0, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_base_hi")

    x_l2 = x_face + s * 8.0
    x_l3 = x_face + s * 16.0
    for dz_b in (-90.0, 90.0):
        is_ext = (dz_b > 0.0 and extend_aft_1stud)
        z_end = z_ctr + (100.0 if is_ext else dz_b)
        if is_ext:
            place_sys_on_face(m, "3021",  color_main, x_l2, y_ctr, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_bridge")
            place_sys_on_face(m, "26603", color_main, x_l3, y_ctr, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_bridge")
            if raise_shoulder_2stud:
                # Bridge Y=+50 seam cleanly with 2x2 plate+tile @ Y=[+30..+70] + 15068 curved shoulder @ Y=[+50..+90]!
                place_sys_on_face(m, "3023",  c_hi, x_l2, y_ctr + 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
                place_sys_on_face(m, "3069b", c_hi, x_l3, y_ctr + 40.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap")
                place_sys_on_face(m, "3022",  c_hi, x_l2, y_ctr + 70.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap_hi")
                place_sys_on_face(m, "3068b", c_hi, x_l3, y_ctr + 70.0, z_end, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_cap_hi")
            elif bridge_top_to_above:
                place_sys_on_face(m, "3022",  c_hi, x_l2, y_ctr + 50.0, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_seam_bridge")
                place_sys_on_face(m, "3068b", c_hi, x_l3, y_ctr + 50.0, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_seam_bridge")
            elif curve_top:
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
            if raise_shoulder_2stud:
                # 1x3 vertical plate+tile (Y=[+30..+90]) rigidly locks base_hi (Y=[+50..+90]) across the Y=+50 seam!
                place_sys_on_face(m, "3623",  c_hi, x_l2, y_ctr + 60.0, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_cap_hi")
                place_sys_on_face(m, "63864", c_hi, x_l3, y_ctr + 60.0, z_end, n_out, (0.0, 0.0, 1.0), f"{tag_prefix}_cap_hi")
            elif bridge_top_to_above:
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

    for dz_m in (-40.0, 40.0):
        zm = z_ctr + dz_m
        if raise_shoulder_2stud:
            # Smooth glossy vertical flank up to Y=+50 + curved 88930 shoulder at Y=[+50..+90] meeting 13-stud roof!
            place_sys_on_face(m, "3020",  c_hi, x_l2, y_ctr + 30.0, zm, n_out, (0.0,  1.0, 0.0), f"{tag_prefix}_skin")
            place_sys_on_face(m, "87079", c_hi, x_l3, y_ctr + 30.0, zm, n_out, (0.0,  1.0, 0.0), f"{tag_prefix}_skin")
            place_sys_on_face(m, "88930", c_hi, x_l2, y_ctr + 70.0, zm, n_out, (0.0, -1.0, 0.0), f"{tag_prefix}_shld_curve")
        elif curve_top:
            place_sys_on_face(m, "88930", c_hi, x_l2, y_ctr + 30.0, zm, n_out, (0.0, -1.0, 0.0), f"{tag_prefix}_shld_curve")
        else:
            place_sys_on_face(m, "3020",  c_hi, x_l2, y_ctr + 30.0, zm, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_skin")
            place_sys_on_face(m, "87079", c_hi, x_l3, y_ctr + 30.0, zm, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_skin")
        if curve_bot:
            place_sys_on_face(m, "88930", c_lo, x_l2, y_ctr - 30.0, zm, n_out, (0.0,  1.0, 0.0), f"{tag_prefix}_chine_curve")
        else:
            place_sys_on_face(m, "3020",  c_lo, x_l2, y_ctr - 30.0, zm, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_skin")
            place_sys_on_face(m, "87079", c_lo, x_l3, y_ctr - 30.0, zm, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_skin")

    place_sys_on_face(m, "3460",  color_main, x_l2, y_ctr, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_mid")
    place_sys_on_face(m, "4162",  color_main, x_l3, y_ctr, z_ctr, n_out, (0.0, 1.0, 0.0), f"{tag_prefix}_mid")


def _build_dorsal_ramp_5_12_13(
    m: LDrawModel,
    origin: tuple[float, float, float],
    slope_sign: float,
    tag: str,
):
    """Build an exact Pythagorean 5-12-13 (22.62 deg, L=260 LDU = 13 studs) continuous curved SNOT
    dorsal fairing ramp with SEALED classic wedge-plate (54383/54384) + smooth-tile triangular side walls!

    slope_sign = +1.0: rises forward->aft (+22.62 deg, P0=(±120,100,-420) -> P1=(±120,200,-180))
    slope_sign = -1.0: descends forward->aft (-22.62 deg, P0=(±120,200,+320) -> P1=(±120,100,+560))
    """
    R_48989_CY_EZ_HX = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
    R_4274_UP_L = pin4274_orient((0.0, 1.0, 0.0))
    sg = slope_sign

    ex = (1.0, 0.0, 0.0)
    ez = (0.0, sg * 5.0 / 13.0, 12.0 / 13.0)
    ey = (0.0, 12.0 / 13.0, -sg * 5.0 / 13.0)  # det = +1, points UP normal to ramp!
    place_f, place_sys_f = _make_frame_helpers(m, origin, ex, ey, ez)

    # 2 inclined 15L rails (32278) @ X=±120, z_loc=+10 -> exact holes at z_loc=-130 (P0) & +130 (P1)!
    R_4274_PX = pin4274_orient(( 1.0, 0.0, 0.0))
    R_4274_NX = pin4274_orient((-1.0, 0.0, 0.0))
    for s in (-1, 1):
        R_4274_SX = R_4274_PX if s > 0 else R_4274_NX
        n_s = (float(s), 0.0, 0.0)
        place_f("32278", LBG, s * 120.0, 0.0, 10.0, R_BEAM_Z_HX, f"{tag}_rail")
        for zp in (-70.0, 70.0):
            place_f("48989", LBG,   s * 100.0,  0.0, zp,        R_48989_CY_EZ_HX, f"{tag}_norm")
            place_f("2780",  BLACK, s * 110.0,  0.0, zp - 20.0, R_PIN_X,          f"{tag}_pin")
            place_f("2780",  BLACK, s * 110.0,  0.0, zp + 20.0, R_PIN_X,          f"{tag}_pin")
            place_f("4274",  LBG,   s * 100.0, 10.0, zp,        R_4274_UP_L,      f"{tag}_snot_pin")

        # SEALED TRIANGULAR SIDE FAIRING WALL (4 stepped classic LBG plates + vertical smooth LBG tiles!)
        # Clears v1_fuse_shoulder (Y<=90) by 22+ LDU & clears v1_fuse_dorsal_riser by 30+ LDU, sealing the ramp side 100%!
        for zs in (-30.0, 30.0):
            place_f("4274", LBG, s * 130.0, 0.0, zs, R_4274_SX, f"{tag}_side_pin")
        place_sys_f("3460", LBG, s * 130.0,   0.0,   0.0,      n_s, (0.0, 1.0, 0.0), f"{tag}_side_base")
        place_sys_f("3710", LBG, s * 130.0, -20.0,  40.0 * sg, n_s, (0.0, 1.0, 0.0), f"{tag}_side_base")
        place_sys_f("3623", LBG, s * 130.0, -40.0,  50.0 * sg, n_s, (0.0, 1.0, 0.0), f"{tag}_side_base")
        place_sys_f("3023", LBG, s * 130.0, -60.0,  60.0 * sg, n_s, (0.0, 1.0, 0.0), f"{tag}_side_base")
        # Vertical smooth LBG tiles rigidly bridging ALL 4 stepped plate rows into ONE monolithic glossy side fairing!
        place_sys_f("2431",  LBG, s * 138.0, -30.0,  70.0 * sg, n_s, (0.0, 0.0, 1.0), f"{tag}_side_tile")
        place_sys_f("2431",  LBG, s * 138.0, -30.0,  50.0 * sg, n_s, (0.0, 0.0, 1.0), f"{tag}_side_tile")
        place_sys_f("63864", LBG, s * 138.0, -20.0,  30.0 * sg, n_s, (0.0, 0.0, 1.0), f"{tag}_side_tile")
        place_sys_f("3069b", LBG, s * 138.0, -10.0,  10.0 * sg, n_s, (0.0, 0.0, 1.0), f"{tag}_side_tile")
        place_sys_f("2431",  LBG, s * 138.0,   0.0, -40.0 * sg, n_s, (0.0, 1.0, 0.0), f"{tag}_side_tile")

    # Layer 1 (y_loc = +10, 11 studs wide X=[-110..+110] EVEN-20, 12 studs long z=[-120..+120] ODD-10!)
    for zr in (-100.0, -60.0, -20.0, 20.0, 60.0, 100.0):
        place_sys_f("3020", LBG, -70.0, 10.0, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")
        place_sys_f("3021", LBG,   0.0, 10.0, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")
        place_sys_f("3020", LBG,  70.0, 10.0, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")

    # Layer 2 (y_loc = +18): Curved 88930 outer shoulders @ X=±90 + staggered cross-bridged center deck!
    for zm in (-80.0, 0.0, 80.0):
        place_sys_f("88930", LBG, -90.0, 18.0, zm, (0.0, 1.0, 0.0), ( 1.0, 0.0, 0.0), f"{tag}_shld_L")
        place_sys_f("88930", LBG,  90.0, 18.0, zm, (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), f"{tag}_shld_R")
    # Staggered Layer 2 plates & Layer 3 glossy tiles bridging ALL X and Z seams into one rigid sheet!
    for zb in (-80.0, -40.0, 0.0, 40.0, 80.0):
        place_sys_f("3020",  LBG, -30.0, 18.0, zb, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_mid")
        place_sys_f("87079", LBG, -30.0, 26.0, zb, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_mid")
        place_sys_f("3021",  LBG,  40.0, 18.0, zb, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_mid")
        place_sys_f("26603", LBG,  40.0, 26.0, zb, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_mid")
    for ze in (-110.0, 110.0):
        place_sys_f("3710",  LBG, -30.0, 18.0, ze, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_end")
        place_sys_f("2431",  LBG, -30.0, 26.0, ze, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_end")
        place_sys_f("3623",  LBG,  40.0, 18.0, ze, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_end")
        place_sys_f("63864", LBG,  40.0, 26.0, ze, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_end")


def add_option_b_system_snot_shell(m: LDrawModel):
    """Add the complete Option B System SNOT rounded aerodynamic skin onto the V1 Technic core."""
    R_4274_UP = pin4274_orient((0.0,  1.0,  0.0))
    R_4274_FW = pin4274_orient((0.0,  0.0, -1.0))
    R_4274_AF = pin4274_orient((0.0,  0.0,  1.0))
    R_48989_CY_EZ_HX = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))

    # ========================================================================
    # ZONE 1: ROUNDED OCTAGONAL/OVOID FUSELAGE & TAILBOOM FLANKS (ZERO HOLES & SEALED UPPER SHOULDER COVE!)
    # ========================================================================
    m.next_step("Opzione B SNOT — Fiancate Fusoliera Arrotondate Continue, Spalle Rialzate 88930 & Chine Ventrale", "Fuselage & Sponsons")

    CABIN_CLAD_BAYS = [
        (-460.0, -450.0, [( 40.0, -540.0), ( 40.0, -380.0), (-40.0, -380.0)], [(-60.0, -380.0), (-140.0, -380.0)], True,  True),
        (-240.0, -230.0, [( 40.0, -320.0), ( 40.0, -160.0), (-40.0, -160.0)], [(-60.0, -160.0), (-140.0, -160.0)], True,  False),
        ( -20.0,  -10.0, [( 40.0, -100.0), ( 40.0,   60.0), (-40.0,   60.0)], [(-60.0,   60.0), (-140.0,   60.0)], False, False),
        ( 200.0,  210.0, [( 40.0,  120.0), ( 40.0,  280.0), (-40.0,  280.0)], [(-60.0,  280.0), (-140.0,  280.0)], False, False),
        ( 420.0,  430.0, [( 40.0,  340.0), ( 40.0,  500.0)],                  [],                                   False, True),
    ]
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        x_f = s * 170.0
        for idx_cb, (z_p, z_c, p_r1, p_r2, do_r3, do_hi) in enumerate(CABIN_CLAD_BAYS):
            bridge_r2 = (len(p_r2) == 0)
            _clad_5x10_vertical_bay(
                m, x_f, s, 0.0, z_c, LBG, LBG, LBG,
                curve_top=True, curve_bot=False, pin_yz=p_r1, porthole_z=None,
                tag_prefix=f"v1_snot_cab_r1_{side}",
                skip_bot_caps=bridge_r2,
                extend_aft_1stud=True,
                raise_shoulder_2stud=do_hi,
            )
            _clad_5x10_vertical_bay(
                m, x_f, s, -100.0, z_c, LBG, LBG, DBG,
                curve_top=False, curve_bot=False, pin_yz=p_r2, porthole_z=None,
                tag_prefix=f"v1_snot_cab_r2_{side}",
                bridge_top_to_above=bridge_r2,
                extend_aft_1stud=True,
            )
            if do_r3:
                p_r3 = [(-160.0, z_p + 80.0), (-240.0, z_p + 80.0)]
                _clad_5x10_vertical_bay(
                    m, x_f, s, -200.0, z_c, DBG, DBG, DBG,
                    curve_top=False, curve_bot=True, pin_yz=p_r3, porthole_z=None,
                    tag_prefix=f"v1_snot_cab_r3_{side}",
                    extend_aft_1stud=(idx_cb == 0),
                )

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
                raise_shoulder_2stud=True,
            )
            if p_r2:
                _clad_5x10_vertical_bay(
                    m, x_f, s, -100.0, z_c, DBG, DBG, DBG,
                    curve_top=False, curve_bot=True, pin_yz=p_r2, porthole_z=None,
                    tag_prefix=f"v1_snot_tb_r2_{side}",
                    extend_aft_1stud=(idx_tb == 0),
                )

    # ========================================================================
    # ZONE 2: ZERO-STEP CONTINUOUS "DOLPHIN-BACK" DORSAL SPINE (5-12-13 RAMPS!) & TAILBOOM CROWN
    # ========================================================================
    m.next_step("Opzione B SNOT — Dorso Continuo Senza Gradini (Rampe Pitagoriche 5-12-13 ±22,6°) & Tailboom", "Fuselage & Sponsons")

    def clad_roof_crown(z_pan: float, y_panel: float, free_z_offs: tuple[float, ...], mode: str, tag: str, wide_13: bool = False):
        y_face = y_panel + 10.0
        for sx in (-80.0, 80.0):
            for dz in free_z_offs:
                m.place_ldu("4274", LBG, sx, y_face, z_pan + dz, R_4274_UP, custom_shape=f"{tag}_pin")
        z_c = z_pan + (10.0 if (40.0 in free_z_offs and -40.0 not in free_z_offs) else (-10.0 if (-40.0 in free_z_offs and 40.0 not in free_z_offs) else 10.0))
        y_l2 = y_face + 8.0
        y_l3 = y_face + 16.0
        if wide_13:
            # Full 13-stud width (X=[-130..+130]) covering exposed cabin/tailboom upper shoulder rails completely!
            for dz_r in (-20.0, 20.0):
                zr = z_c + dz_r
                place_sys_on_face(m, "3795", LBG, -70.0, y_face, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")
                place_sys_on_face(m, "3795", LBG,  70.0, y_face, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")
                place_sys_on_face(m, "3023", LBG,   0.0, y_face, zr, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_base")
            place_sys_on_face(m, "88930", LBG, -110.0, y_l2, z_c, (0.0, 1.0, 0.0), ( 1.0, 0.0, 0.0), f"{tag}_shld_L")
            place_sys_on_face(m, "88930", LBG,  110.0, y_l2, z_c, (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), f"{tag}_shld_R")
            for xb in (-70.0, 70.0):
                place_sys_on_face(m, "3020",  LBG, xb, y_l2, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
                place_sys_on_face(m, "87079", LBG, xb, y_l3, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
            for xb in (-40.0, 40.0):
                place_sys_on_face(m, "3710",  LBG, xb, y_l2, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
                place_sys_on_face(m, "2431",  LBG, xb, y_l3, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
            for dz_r in (-20.0, 20.0):
                zr = z_c + dz_r
                place_sys_on_face(m, "3021",  LBG, 0.0, y_l2, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_ctr")
                place_sys_on_face(m, "26603", LBG, 0.0, y_l3, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_ctr")
        else:
            # 11-stud width (X=[-110..+110]) matching the 11-stud 5-12-13 dorsal ramps seamlessly!
            for dz_r in (-20.0, 20.0):
                zr = z_c + dz_r
                place_sys_on_face(m, "3020", LBG, -70.0, y_face, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")
                place_sys_on_face(m, "3021", LBG,   0.0, y_face, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")
                place_sys_on_face(m, "3020", LBG,  70.0, y_face, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_base")
            place_sys_on_face(m, "88930", LBG, -90.0, y_l2, z_c, (0.0, 1.0, 0.0), ( 1.0, 0.0, 0.0), f"{tag}_shld_L")
            place_sys_on_face(m, "88930", LBG,  90.0, y_l2, z_c, (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), f"{tag}_shld_R")
            for dz_r in (-20.0, 20.0):
                zr = z_c + dz_r
                for xb in (-40.0, 40.0):
                    place_sys_on_face(m, "3021",  LBG, xb, y_l2, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_ctr")
                    place_sys_on_face(m, "26603", LBG, xb, y_l3, zr, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), f"{tag}_ctr")
            place_sys_on_face(m, "3710", LBG, 0.0, y_l2, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")
            place_sys_on_face(m, "2431", LBG, 0.0, y_l3, z_c, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"{tag}_ctr")

    # Smooth wide 13-stud cabin roof behind cockpit (Z=-500)
    clad_roof_crown(-500.0,  80.0, ( 40.0,),      "flat", "v1_snot_roof_f1", wide_13=True)
    # CONTINUOUS FORWARD 5-12-13 DORSAL RAMP (+22.62 deg, Z=-420 -> -180, ZERO STEPS!)
    _build_dorsal_ramp_5_12_13(m, (0.0, 150.0, -300.0), +1.0, "v1_snot_dors_ramp_f")
    # Flat 11-stud wing-root & XL-motor dorsal deck (Z=-120, -20, +160, +260 @ Y=220, flush with 11-stud ramps!)
    clad_roof_crown(-120.0, 220.0, ( 40.0,),      "flat", "v1_snot_dors_f3", wide_13=False)
    clad_roof_crown( -20.0, 220.0, ( 40.0,),      "flat", "v1_snot_dors_wc", wide_13=False)
    clad_roof_crown( 160.0, 220.0, (-40.0,),      "flat", "v1_snot_dors_a1", wide_13=False)
    clad_roof_crown( 260.0, 220.0, (-40.0,),      "flat", "v1_snot_dors_a2", wide_13=False)
    # CONTINUOUS AFT 5-12-13 DORSAL RAMP (-22.62 deg, Z=+320 -> +560, ZERO STEPS & clears roof + XL motor!)
    _build_dorsal_ramp_5_12_13(m, (0.0, 150.0,  440.0), -1.0, "v1_snot_dors_ramp_a")
    # Smooth wide 13-stud rounded tailboom crown (Z=660..1160 @ Y=80; Z=560 is cleanly covered by aft ramp!)
    for z_tr, dz_free in (
        ( 660.0, (-40.0, 40.0)),
        ( 760.0, ( 40.0,)),
        ( 860.0, (-40.0, 40.0)),
        ( 960.0, (-40.0, 40.0)),
        (1060.0, (-40.0, 40.0)),
        (1160.0, (-40.0, 40.0)),
    ):
        clad_roof_crown(z_tr, 80.0, dz_free, "flat", f"v1_snot_tb_top_{int(z_tr)}", wide_13=True)

    # ========================================================================
    # ZONE 3: BULBOUS SEMI-ELLIPTICAL SPONSONS + TAPERED TEARDROP FRONT & REAR CONES
    # ========================================================================
    m.next_step("Opzione B SNOT — Sponson Bombati Semi-Ellittici & Punte Affusolate a Goccia (88930/15068)", "Fuselage & Sponsons")

    for s in (-1, 1):
        side = "L" if s < 0 else "R"

        for z_dk, z_cl in ((0.0, 10.0), (220.0, 230.0)):
            for dz_p in (-80.0, 80.0):
                m.place_ldu("4274", LBG, s * 240.0, -150.0, z_dk + dz_p, R_4274_UP, custom_shape=f"v1_snot_sp_top_pin_{side}")
            place_sys_on_face(m, "3832", DBG, s * 230.0, -150.0, z_cl, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"v1_snot_sp_top_base_{side}")
            place_sys_on_face(m, "88930", DBG, s * 230.0, -142.0, z_cl - 60.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")
            place_sys_on_face(m, "88930", DBG, s * 230.0, -142.0, z_cl + 20.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")
            place_sys_on_face(m, "15068", DBG, s * 230.0, -142.0, z_cl + 80.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")

        for z_ap in (360.0, 440.0):
            m.place_ldu("4274", LBG, s * 220.0, -150.0, z_ap, R_4274_UP, custom_shape=f"v1_snot_sp_top_pin_{side}")
        place_sys_on_face(m, "3795",  DBG, s * 230.0, -150.0, 410.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), f"v1_snot_sp_top_base_{side}")
        place_sys_on_face(m, "88930", DBG, s * 230.0, -142.0, 390.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")
        place_sys_on_face(m, "15068", DBG, s * 230.0, -142.0, 450.0, (0.0, 1.0, 0.0), (-float(s), 0.0, 0.0), f"v1_snot_sp_top_cv_{side}")

        for z_dk, z_cl in ((0.0, 10.0), (220.0, 230.0)):
            _clad_5x10_vertical_bay(
                m, s * 270.0, s, -220.0, z_cl, DBG, DBG, DBG,
                curve_top=True, curve_bot=True,
                pin_yz=[(-260.0, z_dk - 80.0), (-260.0, z_dk + 80.0)],
                porthole_z=None,
                tag_prefix=f"v1_snot_sp_wall_{side}",
                extend_aft_1stud=(z_dk == 0.0),
            )

        for z_cap, z_dir, R_4274_CAP, tag_c in (
            (-130.0, (0.0, 0.0, -1.0), R_4274_FW, f"v1_snot_sp_nose_{side}"),
            ( 510.0, (0.0, 0.0,  1.0), R_4274_AF, f"v1_snot_sp_tail_{side}"),
        ):
            for y_cp in (-180.0, -260.0):
                m.place_ldu("4274", LBG, s * 220.0, y_cp, z_cap, R_4274_CAP, custom_shape=f"{tag_c}_pin")
            place_sys_on_face(m, "3795", DBG, s * 230.0, -230.0, z_cap, z_dir, (1.0, 0.0, 0.0), f"{tag_c}_base")
            z_cl2 = z_cap + 8.0 * z_dir[2]
            place_sys_on_face(m, "15068", DBG, s * 230.0, -190.0, z_cl2, z_dir, (0.0, -1.0, 0.0), f"{tag_c}_dome")
            place_sys_on_face(m, "15068", DBG, s * 230.0, -270.0, z_cl2, z_dir, (0.0,  1.0, 0.0), f"{tag_c}_dome")
            place_sys_on_face(m, "3022",  DBG, s * 230.0, -230.0, z_cl2, z_dir, (0.0,  1.0, 0.0), f"{tag_c}_dome")
            place_sys_on_face(m, "3068b", DBG, s * 230.0, -230.0, z_cl2 + 8.0 * z_dir[2], z_dir, (0.0, 1.0, 0.0), f"{tag_c}_dome")

    # ========================================================================
    # ZONE 4: ZERO-HOLE MULTI-CURVATURE COCKPIT GREENHOUSE, CLASSIC BRICK+TILE COMPOUND NOSE & SEALED A-PILLARS
    # ========================================================================
    m.next_step("Opzione B V1 v5 — Cabina/Muso Senza Buchi: Mattoncini Classici + Cunei Doppio-Curvi 43710/43711 + Tile Lisci", "Cockpit & Nose")

    # 4A. Wide 13-stud Cockpit Roof + Wide 13-stud Compound-Curved Brow (43710/43711 double-curved temples + 88930!)
    clad_roof_crown(-600.0, 80.0, (40.0,), "flat", "v1_snot_ck_roof", wide_13=True)
    for sx in (-40.0, 40.0):
        m.place_ldu("4274", LBG, sx, 90.0, -700.0, R_4274_UP, custom_shape="v1_snot_ck_brow_pin")
        m.place_ldu("4274", LBG, sx, 90.0, -660.0, R_4274_UP, custom_shape="v1_snot_ck_brow_pin")
    for z_br in (-690.0, -650.0):
        place_sys_on_face(m, "3795", LBG, -70.0, 90.0, z_br, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_base")
        place_sys_on_face(m, "3795", LBG,  70.0, 90.0, z_br, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_base")
    place_sys_on_face(m, "3710", LBG, 0.0, 90.0, -670.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_ck_brow_base")
    # Compound double-curved 4x2 wedges (43711 Left / 43710 Right) sculpting forehead temples in BOTH X & Z!
    place_sys_on_face(m, "43711", LBG, -100.0,  98.0, -640.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_temple_L")
    place_sys_on_face(m, "3070b", LBG, -100.0, 122.0, -640.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_temple_L")
    place_sys_on_face(m, "43710", LBG,  100.0,  98.0, -640.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_temple_R")
    place_sys_on_face(m, "3070b", LBG,  100.0, 122.0, -640.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_temple_R")
    # Center 9 studs (X=[-90..+90]): curved brow lip @ Z=-690 + smooth-tiled rear deck @ Z=-650 bridging all seams!
    place_sys_on_face(m, "88930", LBG, -50.0, 98.0, -690.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_curve")
    place_sys_on_face(m, "11477", LBG,   0.0, 98.0, -690.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_curve")
    place_sys_on_face(m, "88930", LBG,  50.0, 98.0, -690.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_curve")
    for xb in (-60.0, 0.0, 60.0):
        place_sys_on_face(m, "3021",  LBG, xb,  98.0, -650.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_top")
        place_sys_on_face(m, "26603", LBG, xb, 106.0, -650.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ck_brow_top")

    # 4B. WIDE 11-STUD CONTINUOUS SINGLE-PLANE 3-4-5 PYTHAGOREAN GLAZED WINDSHIELD (36.87 deg, ZERO STEPS!)
    ws_ex = (1.0, 0.0, 0.0)
    ws_ez = (0.0, 0.6, 0.8)    # along windshield plane from bottom to top
    ws_ey = (0.0, 0.8, -0.6)   # outward normal (UP & FORWARD!), det = +1
    place_ws, place_sys_ws = _make_frame_helpers(m, (0.0, 0.0, -780.0), ws_ex, ws_ey, ws_ez)

    for s in (-1, 1):
        place_ws("32525", BLACK, s * 80.0, 0.0, 0.0, R_BEAM_Z_HX, "v1_snot_ws_pillar")
        for z_wn in (-60.0, 60.0):
            place_ws("48989", LBG,   s * 60.0,  0.0, z_wn,        R_48989_CY_EZ_HX, "v1_snot_ws_norm")
            place_ws("2780",  BLACK, s * 70.0,  0.0, z_wn - 20.0, R_PIN_X,          "v1_snot_ws_pin")
            place_ws("2780",  BLACK, s * 70.0,  0.0, z_wn + 20.0, R_PIN_X,          "v1_snot_ws_pin")
            place_ws("4274",  LBG,   s * 60.0, 10.0, z_wn,        R_4274_UP,        "v1_snot_ws_snot_pin")

    for x_b in (-90.0, -50.0, 50.0, 90.0):
        place_sys_ws("3021", BLACK, x_b, 10.0, -60.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_ws_base")
        place_sys_ws("3795", BLACK, x_b, 10.0,  30.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_ws_base")
    for x_c in (-20.0, 0.0, 20.0):
        place_sys_ws("3623", BLACK, x_c, 10.0, -60.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_ws_base")
        place_sys_ws("3666", BLACK, x_c, 10.0,  30.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_ws_base")

    for x_tr, pk_tr in ((-70.0, "2431"), (0.0, "63864"), (70.0, "2431")):
        place_sys_ws(pk_tr, DBG, x_tr, 18.0, -80.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ws_trim_lo")
        place_sys_ws(pk_tr, LBG, x_tr, 18.0,  80.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ws_trim_hi")
    for x_ml in (-100.0, 0.0, 100.0):
        place_sys_ws("2431",  BLACK, x_ml, 18.0, -30.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_ws_mullion")
        place_sys_ws("63864", BLACK, x_ml, 18.0,  40.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_ws_mullion")
    for s in (-1, 1):
        for x_gl in (30.0, 70.0):
            place_sys_ws("3069b", TRANS_LIGHT_BLUE, s * x_gl, 18.0, -60.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_ws_glass")
            for z_gl in (-30.0, 10.0, 50.0):
                place_sys_ws("3068b", TRANS_LIGHT_BLUE, s * x_gl, 18.0, z_gl, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_ws_glass")

    # 4C. SOLID CLASSIC-BRICK + COMPOUND-CURVED (43710/43711) + SMOOTH-TILED 7-STUD NOSE HOOD (ZERO SIDE HOLES!)
    for sx in (-40.0, 40.0):
        m.place_ldu("4274", LBG, sx, -90.0, -900.0, R_4274_UP, custom_shape="v1_snot_nose_pin")
        m.place_ldu("4274", LBG, sx, -90.0, -960.0, R_4274_UP, custom_shape="v1_snot_nose_pin")
    for sx_n in (-50.0, 50.0):
        place_sys_on_face(m, "3795", DBG, sx_n, -90.0, -910.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_nose_hood_base")
    for sx_c in (-20.0, 0.0, 20.0):
        place_sys_on_face(m, "3666", DBG, sx_c, -90.0, -910.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_nose_hood_base")
    # Compound double-curved 4x2 nose shoulders (43711 Left / 43710 Right) tapering in BOTH X & Z right into cheeks & radome!
    place_sys_on_face(m, "43711", DBG, -40.0, -82.0, -900.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_compound_L")
    place_sys_on_face(m, "3070b", DBG, -40.0, -58.0, -900.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_compound_L")
    place_sys_on_face(m, "43710", DBG,  40.0, -82.0, -900.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_compound_R")
    place_sys_on_face(m, "3070b", DBG,  40.0, -58.0, -900.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_compound_R")
    # Center ogival front (3x 50950 @ Z=-940) + classic LEGO bricks (3004/3010/3005) covered with smooth glossy DBG tiles!
    for sx_c in (-20.0, 0.0, 20.0):
        place_sys_on_face(m, "50950", DBG, sx_c, -82.0, -940.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_ogive")
        place_sys_on_face(m, "3004",  DBG, sx_c, -82.0, -890.0, (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), "v1_snot_nose_brick")
    for sx_s in (-50.0, 50.0):
        place_sys_on_face(m, "3004",  DBG, sx_s, -82.0, -880.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_brick")
    # Rear Z=-860 cowl row: 2 stacked classic plates + smooth tiles (top Y=-58 -> 8 LDU clear below windshield 48989 @ Y=-50!)
    for y_cp in (-82.0, -74.0):
        place_sys_on_face(m, "3710", DBG, -30.0, y_cp, -860.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_cowl")
        place_sys_on_face(m, "3623", DBG,  40.0, y_cp, -860.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_cowl")
    # Smooth DBG tiles capping ALL classic nose bricks & cowl plates, bridging every X seam seamlessly!
    place_sys_on_face(m, "63864", DBG,   0.0, -58.0, -900.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_tile")
    place_sys_on_face(m, "2431",  DBG, -30.0, -58.0, -880.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_tile")
    place_sys_on_face(m, "63864", DBG,  40.0, -58.0, -880.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_tile")
    place_sys_on_face(m, "2431",  DBG, -30.0, -66.0, -860.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_tile")
    place_sys_on_face(m, "63864", DBG,  40.0, -66.0, -860.0, (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), "v1_snot_nose_tile")

    # 4D. RAISED SEALED COCKPIT SIDE HEADERS + FLUSH 5-12-13 TAPERED CHEEKS + WEDGE-SEALED OBLIQUE CORNER WINDOWS!
    R_4274_PX = pin4274_orient((1.0, 0.0, 0.0))
    for s in (-1, 1):
        side = "L" if s < 0 else "R"
        n_out = (float(s), 0.0, 0.0)
        R_4274_OUT = pin4274_orient(n_out)

        for y_ckp in (-100.0, -220.0):
            m.place_ldu("4274", LBG, s * 150.0, y_ckp, -600.0, R_4274_OUT, custom_shape=f"v1_snot_ck_cheek_pin_{side}")
        place_sys_on_face(m, "3030", DBG, s * 150.0, -170.0, -630.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_ck_cheek_{side}")
        for y_cv in (-250.0, -210.0, -170.0, -130.0, -90.0):
            place_sys_on_face(m, "93606", DBG, s * 158.0, y_cv, -630.0, n_out, (0.0, 0.0, 1.0), f"v1_snot_ck_cheek_cv_{side}")

        # Full-height cockpit side window + LBG temple header rising all the way to Y=+90 (ZERO exposed Technic brow holes!)
        for y_wp in (-40.0, 0.0):
            m.place_ldu("4274", LBG, s * 150.0, y_wp, -600.0, R_4274_OUT, custom_shape=f"v1_snot_ck_win_pin_{side}")
        place_sys_on_face(m, "3795", DBG,   s * 150.0, -30.0, -630.0, n_out, (0.0, 1.0, 0.0), f"v1_snot_ck_win_base_{side}")
        place_sys_on_face(m, "3032", BLACK, s * 150.0,  30.0, -630.0, n_out, (0.0, 1.0, 0.0), f"v1_snot_ck_win_base_{side}")
        place_sys_on_face(m, "3666", LBG,   s * 150.0,  80.0, -630.0, n_out, (0.0, 1.0, 0.0), f"v1_snot_ck_win_base_{side}")
        place_sys_on_face(m, "6636", DBG,   s * 158.0, -40.0, -630.0, n_out, (0.0, 1.0, 0.0), f"v1_snot_ck_win_frame_{side}")
        for z_wt in (-670.0, -630.0, -590.0):
            place_sys_on_face(m, "3068b", TRANS_LIGHT_BLUE, s * 158.0, -10.0, z_wt, n_out, (0.0, 1.0, 0.0), f"v1_snot_ck_win_glass_{side}")
        place_sys_on_face(m, "6636",  BLACK, s * 158.0, 20.0, -630.0, n_out, (0.0,  1.0, 0.0), f"v1_snot_ck_win_frame_{side}")
        place_sys_on_face(m, "3666",  LBG,   s * 158.0, 40.0, -630.0, n_out, (0.0,  1.0, 0.0), f"v1_snot_ck_hdr_{side}")
        place_sys_on_face(m, "6636",  LBG,   s * 166.0, 40.0, -630.0, n_out, (0.0,  1.0, 0.0), f"v1_snot_ck_hdr_{side}")
        place_sys_on_face(m, "88930", LBG,   s * 158.0, 70.0, -650.0, n_out, (0.0, -1.0, 0.0), f"v1_snot_ck_hdr_cv_{side}")
        place_sys_on_face(m, "15068", LBG,   s * 158.0, 70.0, -590.0, n_out, (0.0, -1.0, 0.0), f"v1_snot_ck_hdr_cv_{side}")

        ck_ex = (s * 12.0 / 13.0, 0.0, -5.0 / 13.0)
        ck_ey = (0.0, 1.0, 0.0)
        ck_ez = _vcross(ck_ex, ck_ey)
        place_ck, place_sys_ck = _make_frame_helpers(m, (s * 90.0, -300.0, -820.0), ck_ex, ck_ey, ck_ez)

        # Horizontal 15L tapered rail @ x_loc=0, y_loc=0, z_loc=-10*s -> exact Y-holes @ ±130!
        place_ck("32278", DBG, 0.0, 0.0, -10.0 * s, R_BEAM_Z_HY, f"v1_snot_cheek_rail_{side}")
        place_ck("48989", LBG,     0.0,  20.0,  50.0 * s, R_48989_CY_EZ_HX, f"v1_snot_cheek_90_{side}")
        place_ck("2780",  BLACK,   0.0,  10.0,  50.0 * s, R_PIN_Y,          f"v1_snot_cheek_pin_{side}")
        place_ck("4274",  LBG,    10.0,  20.0,  70.0 * s, R_4274_PX,        f"v1_snot_cheek_snot_pin_{side}")
        place_ck("32525", DBG,     0.0, 180.0,  70.0 * s, R_BEAM_Y_HX,      f"v1_snot_cheek_post_{side}")
        for sy in (80.0, 100.0, 160.0, 240.0, 280.0):
            place_ck("4274", LBG, 10.0, sy, 70.0 * s, R_4274_PX, f"v1_snot_cheek_snot_pin_{side}")
        place_ck("48989", LBG,     0.0,  20.0, -90.0 * s, R_48989_CY_EZ_HX, f"v1_snot_cheek_90_{side}")
        place_ck("2780",  BLACK,   0.0,  10.0, -90.0 * s, R_PIN_Y,          f"v1_snot_cheek_pin_{side}")
        place_ck("4274",  LBG,    10.0,  20.0, -70.0 * s, R_4274_PX,        f"v1_snot_cheek_snot_pin_{side}")
        place_ck("32524", DBG,     0.0, 120.0, -70.0 * s, R_BEAM_Y_HX,      f"v1_snot_cheek_post_{side}")
        for sy in (80.0, 100.0, 160.0):
            place_ck("4274", LBG, 10.0, sy, -70.0 * s, R_4274_PX, f"v1_snot_cheek_snot_pin_{side}")

        # Continuous Flush Tapered DBG Cheek Skin (x_loc=+10, y_loc=[+10..+190] -> Y=[-290..-110], flush under nose hood!)
        for z_hb in (-60.0, 60.0):
            place_sys_ck("3032", DBG, 10.0,  50.0, z_hb, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), f"v1_snot_cheek_base_{side}")
            place_sys_ck("3795", DBG, 10.0, 110.0, z_hb, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), f"v1_snot_cheek_base_{side}")
            place_sys_ck("3795", DBG, 10.0, 150.0, z_hb, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), f"v1_snot_cheek_base_{side}")
            place_sys_ck("3666", DBG, 10.0, 180.0, z_hb, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), f"v1_snot_cheek_base_{side}")
        for z_m in (-80.0, 0.0, 80.0):
            place_sys_ck("88930", DBG, 18.0,  30.0, z_m, (1.0, 0.0, 0.0), (0.0,  1.0, 0.0), f"v1_snot_cheek_chine_{side}")
            place_sys_ck("88930", DBG, 18.0, 170.0, z_m, (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), f"v1_snot_cheek_shld_{side}")
        for y_m in (70.0, 110.0):
            place_sys_ck("15068", DBG, 18.0, y_m, -100.0 * s, (1.0, 0.0, 0.0), (0.0, 0.0, float(s)), f"v1_snot_cheek_nosecap_{side}")
            place_sys_ck("3022",  DBG, 18.0, y_m,  -60.0 * s, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),      f"v1_snot_cheek_mid_{side}")
            place_sys_ck("3068b", DBG, 26.0, y_m,  -60.0 * s, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),      f"v1_snot_cheek_mid_{side}")
            for z_t in (0.0, 80.0 * s):
                place_sys_ck("3020",  DBG, 18.0, y_m, z_t, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), f"v1_snot_cheek_mid_{side}")
                place_sys_ck("87079", DBG, 26.0, y_m, z_t, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), f"v1_snot_cheek_mid_{side}")
        place_sys_ck("11477", DBG, 18.0, 140.0, -100.0 * s, (1.0, 0.0, 0.0), (0.0, 0.0, float(s)), f"v1_snot_cheek_nosecap_{side}")
        place_sys_ck("3023",  DBG, 18.0, 140.0,  -60.0 * s, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),      f"v1_snot_cheek_mid_{side}")
        place_sys_ck("3069b", DBG, 26.0, 140.0,  -60.0 * s, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),      f"v1_snot_cheek_mid_{side}")
        for z_t in (0.0, 80.0 * s):
            place_sys_ck("3710", DBG, 18.0, 140.0, z_t, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), f"v1_snot_cheek_mid_{side}")
            place_sys_ck("2431", DBG, 26.0, 140.0, z_t, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), f"v1_snot_cheek_mid_{side}")

        # FULL-HEIGHT SEALED OBLIQUE CORNER GREENHOUSE + DIAGONAL 41769/41770 A-PILLAR WEDGE (CLOSES WINDSHIELD CORNER GAP!)
        # Aft 3 studs (z=[+60..+120]*s, y=[190..350] -> Y=[-110..+50]) + diagonal front wedge (z=[+20..+60]*s, y=[190..270])!
        pk_wa = "41770" if s > 0 else "41769"
        place_sys_ck("3034",  BLACK, 10.0, 270.0,  80.0 * s, (1.0, 0.0, 0.0), (0.0,  0.0, 1.0), f"v1_snot_qwin_base_{side}")
        place_sys_ck("3460",  BLACK, 10.0, 270.0, 110.0 * s, (1.0, 0.0, 0.0), (0.0,  0.0, 1.0), f"v1_snot_qwin_base_{side}")
        place_sys_ck(pk_wa,   BLACK, 10.0, 230.0,  40.0 * s, (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), f"v1_snot_qwin_apillar_{side}")
        # Lower DBG sill bridging wedge + 3034 + 3460 into ONE monolithic wrap-around corner assembly!
        place_sys_ck("2431",  DBG,   18.0, 200.0,  80.0 * s, (1.0, 0.0, 0.0), (0.0,  1.0, 0.0), f"v1_snot_qwin_frame_{side}")
        # Wrap-around Trans-Light Blue (41) corner glass + Black A-pillar edge + smooth LBG temple curve at top!
        place_sys_ck("3068b", TRANS_LIGHT_BLUE, 18.0, 230.0,  60.0 * s, (1.0, 0.0, 0.0), (0.0,  1.0, 0.0), f"v1_snot_qwin_glass_{side}")
        place_sys_ck("3068b", TRANS_LIGHT_BLUE, 18.0, 230.0, 100.0 * s, (1.0, 0.0, 0.0), (0.0,  1.0, 0.0), f"v1_snot_qwin_glass_{side}")
        place_sys_ck("3070b", BLACK,            18.0, 260.0,  50.0 * s, (1.0, 0.0, 0.0), (0.0,  1.0, 0.0), f"v1_snot_qwin_frame_{side}")
        place_sys_ck("3069b", TRANS_LIGHT_BLUE, 18.0, 270.0,  70.0 * s, (1.0, 0.0, 0.0), (0.0,  0.0, 1.0), f"v1_snot_qwin_glass_{side}")
        place_sys_ck("3068b", TRANS_LIGHT_BLUE, 18.0, 270.0, 100.0 * s, (1.0, 0.0, 0.0), (0.0,  1.0, 0.0), f"v1_snot_qwin_glass_{side}")
        place_sys_ck("63864", BLACK,            18.0, 300.0,  90.0 * s, (1.0, 0.0, 0.0), (0.0,  1.0, 0.0), f"v1_snot_qwin_frame_{side}")
        place_sys_ck("15068", LBG,              18.0, 330.0, 100.0 * s, (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), f"v1_snot_qwin_hdr_{side}")
        place_sys_ck("11477", LBG,              18.0, 330.0,  70.0 * s, (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), f"v1_snot_qwin_hdr_{side}")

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

            for y_up in (300.0, 380.0):
                m.place_ldu("4274", LBG, x_fin, y_up, 1500.0, R_4274_F, custom_shape=f"v1_snot_fin_up_pin_{ftag}_{side}")
            place_sys_on_face(m, "3958", DBG, x_fin, 330.0, 1510.0, n_f, (0.0, 1.0, 0.0), f"v1_snot_fin_up_base_{ftag}_{side}")
            for y_ur in (290.0, 330.0, 370.0):
                place_sys_on_face(m, "15068", DBG, x_fin + fs*8.0,  y_ur, 1470.0, n_f, (0.0, 0.0,  1.0), f"v1_snot_fin_up_le_{ftag}_{side}")
                place_sys_on_face(m, "3022",  DBG, x_fin + fs*8.0,  y_ur, 1510.0, n_f, (0.0, 0.0,  1.0), f"v1_snot_fin_up_mid_{ftag}_{side}")
                place_sys_on_face(m, "3068b", DBG, x_fin + fs*16.0, y_ur, 1510.0, n_f, (0.0, 0.0,  1.0), f"v1_snot_fin_up_mid_{ftag}_{side}")
                place_sys_on_face(m, "15068", DBG, x_fin + fs*8.0,  y_ur, 1550.0, n_f, (0.0, 0.0, -1.0), f"v1_snot_fin_up_te_{ftag}_{side}")
