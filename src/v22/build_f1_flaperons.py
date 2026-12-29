"""V-22 Osprey F1 — Isolated Dual-Lever Manual Flaperon Mechanism Bench (1:17.03).

Uses EXACT M4 v5 wing & centerbox datums (X_ROOT_PIV=170.0, Z_ROOT_PIV=-10.0, SWEEP=-5.887 deg,
Y_TILT=160.0) so this mechanism drops cleanly into M4 v6 with ZERO coordinate shifts and ZERO
interference with the Control+ XL Tilt Motor (22172), MWGB bevel gearbox, or ICDS cross-shaft!

Architecture:
  - 100% Independent Left (SX, -X, RED lever) & Right (DX, +X, YELLOW lever) manual controls.
  - Coaxial orthogonal lever drive shafts @ (Y=+140.0, Z=+150.0, X=±70..±170) clearing 22172 XL
    motor (X=-50..+50) and its 32524 clamp beams (X=±60) cleanly.
  - Exact 0.000 LDU intersecting-axis 61903 Universal Joint 3L @ (X=±178.22, Y=+140.0, Z=+150.0)
    bridging the orthogonal centerbox shaft (Z=+150) into the -5.887 deg swept wing flaperon
    torque tube (w=+160.0, Y=+140.0) with only a 5.89 deg bend angle!
  - 4-bar parallel friction damper per lever (4x black 2780 friction pins working in parallel)
    for smooth, zero-sag stepless hold across the entire -15 deg (Aileron UP) to +70 deg (Hover)
    deflection range, plus mechanical stop pins on the bearing rails.
  - 4 fixed swept bearing ribs per wing (48989 cross-block + 32524 7L beam) cantilevered off
    the M4 rear spar (w=+60, Y=+160), carrying the free-rotating flaperon torque tube in round
    pinholes at w=+160, Y=+140.
  - Split Inboard (u=60..340) + Outboard (u=360..700) Method D aerodynamic flaperon panels
    locked with positive-drive 32140 L-beams (cross-axle holes!) onto the torque tube.
"""

from __future__ import annotations

import math
import os
import sys
from typing import Tuple

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from src.ldraw_engine import LDrawModel
from src.v22.common import (
    BLACK,
    BLUE,
    DBG,
    LBG,
    RED,
    YELLOW,
    R_BEAM_Z_HY,
    R_GEAR_X,
    R_GEAR_Y,
    R_GEAR_Z,
    R_PIN_X,
    R_PIN_Y,
    R_PIN_Z,
    audit_technic_obb_collisions,
    finalize_study,
    pin4274_orient,
    place_sys_on_face,
)
from src.v22.joint_audit import audit_mechanical_joints
from src.v22.build_m4_wing import (
    COS_SW,
    L_SPAR,
    N_NX,
    N_NZ,
    N_PX,
    N_PZ,
    N_UP,
    R_ID,
    SIN_SW,
    SWEEP_DEG,
    X_NAC_CTR,
    X_ROOT_PIV,
    X_STAT_F,
    X_TIP_PIV,
    X_TT,
    Y_TILT,
    Z_ROOT_PIV,
    Z_TILT,
    SweptWingFrame,
    mat_mul,
    orient_axes,
)

# Exact Flaperon Hinge & Lever Datums (100% compatible with M4 v5!)
Y_FLAP = 140.0       # Torque-tube & lever shaft elevation (clears all 3 wing dihedral zones + XL motor clamps!)
W_FLAP = 160.0       # Swept chordwise hinge line (matches M4's black flaperon hinge seam!)
Z_LEVER = 150.0      # Exact ODD-10 Technic grid Z where w=+160 intersects centerbox!
# Exact 3D intersection of orthogonal line (Z=Z_LEVER) and swept line (w=W_FLAP):
#   Z(u, W_FLAP) = Z_ROOT_PIV - u*SIN_SW + W_FLAP*COS_SW = Z_LEVER
U_UJ_FLAP = (Z_ROOT_PIV + W_FLAP * COS_SW - Z_LEVER) / SIN_SW     # -8.227 LDU
X_UJ_FLAP = X_ROOT_PIV + U_UJ_FLAP * COS_SW + W_FLAP * SIN_SW     # 178.226 LDU

# Standard Technic beam orientations (LDraw Y-down)
R_BEAM_X_HY = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # len X, holes Y
R_BEAM_Z_HX = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # len Z, holes X
R_FRAME_X   = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # 64179 vertical in YZ
# 48989: center hole along Z_local, 2 outer holes at Y_local=±20 along X_local.
# Map X_local -> u (+X), Y_local -> w (+Z), Z_local -> Y_world (+Y = -Y_ld)!
R_48989_HY_W = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))


def rot_x_ldraw(deg: float) -> Tuple[float, ...]:
    """Rotate around local +X axis so +Z (aft) pitches DOWN (+Y_ld / -Y_world) for positive deg!
    In LDraw (X right, Y_ld down, Z aft):
      v_y' =  cos(r)*v_y + sin(r)*v_z
      v_z' = -sin(r)*v_y + cos(r)*v_z
    Check: v=(0, 0, +60) -> (0, +60*sin(r) [DOWN], +60*cos(r)).
           v=(0, -60 [UP], 0) -> (0, -60*cos(r), +60*sin(r) [AFT]).
    """
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (1.0, 0.0, 0.0,  0.0, c, s,  0.0, -s, c)


def rotate_point_about_x(dy_world: float, dz: float, deg: float) -> Tuple[float, float]:
    """Rotate offset (dy_world UP, dz AFT) so deg>0 pitches +dz DOWN and +dy_world AFT."""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (dy_world * c - dz * s, dy_world * s + dz * c)


class RotatingFlaperonFrame:
    """Rigid-body rotating coordinate frame attached to a swept flaperon torque tube (w=W_FLAP, Y=Y_FLAP).

    Local coordinates (u, vy, vw):
      - u  : spanwise OUTBOARD along swept hinge axis (same u as SweptWingFrame)
      - vy : perpendicular UP from hinge axis (rotates with flaperon deflection deg!)
      - vw : chordwise AFT from hinge axis (vw = w - W_FLAP; rotates DOWN for deg > 0!)
    """

    def __init__(self, side: int, deg: float):
        self.s = side
        self.sw = SweptWingFrame(side)
        self.deg = deg
        self.R_ROT = rot_x_ldraw(deg)
        # Combined world rotation matrix for local parts aligned with swept frame at deg=0
        self.R_WORLD = mat_mul(self.sw.R_SW, self.R_ROT)
        r = math.radians(deg)
        c, s = math.cos(r), math.sin(r)
        # World unit vectors of rotated (vy_up, vw_aft):
        # vy_up(deg) = cos(deg)*N_UP + sin(deg)*sw.ew
        # vw_aft(deg) = -sin(deg)*N_UP + cos(deg)*sw.ew
        self.e_vy = (s * self.sw.ew[0],  c, s * self.sw.ew[2])
        self.e_vw = (c * self.sw.ew[0], -s, c * self.sw.ew[2])
        self.e_u  = self.sw.eu

    def world_pt(self, u: float, vy: float, vw: float) -> Tuple[float, float, float]:
        # Hinge point at (u, Y_FLAP, W_FLAP)
        hx, hy, hz = self.sw.world_pt(u, Y_FLAP, W_FLAP)
        wx = hx + vy * self.e_vy[0] + vw * self.e_vw[0]
        wy = hy + vy * self.e_vy[1] + vw * self.e_vw[1]
        wz = hz + vy * self.e_vy[2] + vw * self.e_vw[2]
        return (wx, wy, wz)

    def place_ldu(self, model: LDrawModel, pk: str, color: int, u: float, vy: float, vw: float,
                  R_local, tag: str):
        wx, wy, wz = self.world_pt(u, vy, vw)
        R_w = mat_mul(self.R_WORLD, R_local)
        model.place_ldu(pk, color, wx, wy, wz, R_w, custom_shape=tag)

    def place_sys(self, model: LDrawModel, pk: str, color: int, u: float, vy_bot: float, vw: float,
                  zh_local: str = "fwd", tag: str = "f1_flap"):
        wx, wy, wz = self.world_pt(u, vy_bot, vw)
        if zh_local == "aft":
            zh = self.e_vw
        elif zh_local == "fwd":
            zh = (-self.e_vw[0], -self.e_vw[1], -self.e_vw[2])
        elif zh_local == "out":
            zh = self.e_u
        else:
            zh = (-self.e_u[0], -self.e_u[1], -self.e_u[2])
        place_sys_on_face(model, pk, color, wx, wy, wz, self.e_vy, zh, custom_shape=tag)


def build_f1_flaperons(deg_left: float = 0.0, deg_right: float = 0.0) -> LDrawModel:
    """Build isolated F1 Dual-Lever Manual Flaperon Bench with independent SX (-X) & DX (+X) angles."""
    model = LDrawModel(
        f"V-22 Osprey F1 — Dual-Lever Manual Flaperon Bench (SX={deg_left:+.0f} deg, DX={deg_right:+.0f} deg)"
    )

    tag_ref  = "f1_reference_chassis"
    tag_bear = "f1_bearing_frame"

    # =========================================================================
    # 1. REFERENCE M4 v5 CENTERBOX CHASSIS, XL TILT MOTOR (22172) & ICDS
    #    (Exact M4 v5 coordinates — proves 0.0 LDU clearance with existing drivetrain!)
    # =========================================================================
    model.place_ldu("22172", DBG, 0.0, 120.0, 110.0, R_ID, custom_shape=tag_ref)
    for sx in (-1, 1):
        # XL motor side clamp beams (X=±60, Y=140, Z=90..210)
        model.place_ldu("32524", DBG,   sx * 60.0, 140.0, 150.0, R_BEAM_Z_HX, custom_shape=tag_ref)
        model.place_ldu("2780",  BLACK, sx * 50.0, 140.0, 130.0, R_PIN_X,     custom_shape=tag_ref)
        model.place_ldu("2780",  BLACK, sx * 50.0, 140.0, 170.0, R_PIN_X,     custom_shape=tag_ref)

    # Centerbox main structural spars (Y=+160, Z=-50 & +30, X=-130..+130)
    for z_cs in (-50.0, 30.0):
        for sx in (-1, 1):
            model.place_ldu("32524", DBG, sx * 70.0, 160.0, z_cs, R_BEAM_X_HY, custom_shape=tag_ref)
        model.place_ldu("32316", LBG, 10.0, 140.0, z_cs, R_BEAM_X_HY, custom_shape=tag_ref)
        xp_list = (-30.0, -10.0, 10.0, 30.0) if z_cs < 0 else (-30.0, 30.0)
        for xp_s in xp_list:
            model.place_ldu("2780", BLACK, xp_s, 150.0, z_cs, R_PIN_Y, custom_shape=tag_ref)

    # Cross-bridges linking Z=-50, Z=-10, Z=+30 + ICDS pillow-blocks + root pivot receivers
    R_6536_XY = orient_axes((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    for sx in (-1, 1):
        for xb in (110.0, 130.0):
            model.place_ldu("32316", DBG,   sx * xb, 140.0, -10.0, R_BEAM_Z_HY, custom_shape=tag_ref)
            model.place_ldu("2780",  BLACK, sx * xb, 150.0, -50.0, R_PIN_Y,     custom_shape=tag_ref)
            model.place_ldu("2780",  BLACK, sx * xb, 150.0,  30.0, R_PIN_Y,     custom_shape=tag_ref)
        model.place_ldu("6536",  BLACK, sx * 110.0, Y_TILT, Z_ROOT_PIV, R_6536_XY, custom_shape=tag_ref)
        model.place_ldu("2780",  BLACK, sx * 110.0, 150.0,  -30.0,      R_PIN_Y,   custom_shape=tag_ref)
        model.place_ldu("32316", LBG,   sx * 130.0, 120.0, -10.0, R_BEAM_X_HY, custom_shape=tag_ref)
        model.place_ldu("2780",  BLACK, sx * 110.0, 130.0, -10.0, R_PIN_Y,     custom_shape=tag_ref)
        model.place_ldu("2780",  BLACK, sx * 130.0, 130.0, -10.0, R_PIN_Y,     custom_shape=tag_ref)

    # Central MWGB bevel gearbox & ICDS center shaft (Y=+160, Z=-10)
    model.place_ldu("3707",  BLACK,   0.0, Y_TILT, Z_ROOT_PIV, R_PIN_X,  custom_shape=tag_ref)
    for sx in (-1, 1):
        model.place_ldu("6538b", BLACK, sx *  80.0, Y_TILT, Z_ROOT_PIV, R_GEAR_X, custom_shape=tag_ref)
        model.place_ldu("3705",  BLACK, sx * 120.0, Y_TILT, Z_ROOT_PIV, R_PIN_X,  custom_shape=tag_ref)
    model.place_ldu("32270", YELLOW, 20.0, Y_TILT, Z_ROOT_PIV,        R_GEAR_X, custom_shape=tag_ref)
    model.place_ldu("32270", YELLOW,  0.0, Y_TILT, Z_ROOT_PIV + 20.0, R_GEAR_Z, custom_shape=tag_ref)
    model.place_ldu("3705",  BLACK,   0.0, 120.0, 70.0, R_PIN_Z,  custom_shape=tag_ref)
    model.place_ldu("3648b", LBG,     0.0, 120.0, 70.0, R_GEAR_Z, custom_shape=tag_ref)
    model.place_ldu("10928", DBG,     0.0, 160.0, 70.0, R_GEAR_Z, custom_shape=tag_ref)
    model.place_ldu("3705",  BLACK,   0.0, 160.0, 50.0, R_PIN_Z,  custom_shape=tag_ref)

    # =========================================================================
    # 2. CENTERBOX DUAL-LEVER OUTER BEARING RAILS (X=±120, Y=140, Z=70..190)
    #    Uses existing M4 32524 XL-motor clamps (X=±60) as INNER bearing rails!
    #    Clears 22172 (X=±50), Z=30 cross-bridges (Z<=30) AND 61903 (18.2 LDU clear)!
    # =========================================================================
    for sx in (-1, 1):
        # Outer bearing rail @ X=±120, Y=140, Z=130 (32524 7L: Z=70..190, holes along X -> Z=150 shaft!)
        model.place_ldu("32524", DBG, sx * 120.0, 140.0, 130.0, R_BEAM_Z_HX, custom_shape=tag_bear)
        # Two rigid cross-tie axles (Z=90 & Z=110) locking outer rail (X=±120) to inner motor-clamp rail (X=±60)!
        # Z=110 cross-tie ALSO acts as a physical forward (-15 deg UP) overtravel stop for the lever!
        for z_tie in (90.0, 110.0):
            model.place_ldu("3705", BLACK, sx * 90.0, 140.0, z_tie, R_PIN_X,  custom_shape=tag_bear)  # 4L: ±50..±130
            if z_tie < 100.0:
                model.place_ldu("3713", LBG, sx * 80.0, 140.0, z_tie, R_GEAR_X, custom_shape=tag_bear)
            model.place_ldu("3713", LBG, sx * 100.0, 140.0, z_tie, R_GEAR_X, custom_shape=tag_bear)

    # =========================================================================
    # 3. LEFT (SX, -X, RED LEVER) & RIGHT (DX, +X, YELLOW LEVER) SWEPT WINGS,
    #    DUAL MANUAL LEVERS, 4-BAR FRICTION DAMPERS, 61903 U-JOINTS & FLAPERONS
    # =========================================================================
    R_UJ_X          = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # 61903 axle along X
    R_32140_LEVER_0 = orient_axes((0.0, 0.0, -1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # long leg UP (+Y), foot FWD (-Z)
    R_32140_UPPER_0 = orient_axes((0.0, 0.0,  1.0), (1.0, 0.0, 0.0), (0.0,  1.0, 0.0))  # long leg DOWN, foot AFT (+Z)
    R_32140_FLAP_0  = orient_axes((0.0, 1.0,  0.0), (-1.0, 0.0, 0.0), (0.0,  0.0, 1.0))  # under-wing flap horn!
    R_BEAM_UP_HX    = orient_axes((0.0, 0.0,  1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))  # len +Y_world, holes X
    R_KNOB_PX       = orient_axes((0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))   # 32474 axlehole faces +X
    R_KNOB_NX       = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))   # 32474 axlehole faces -X

    for side in (-1, 1):
        sw = SweptWingFrame(side)
        deg = deg_left if side < 0 else deg_right
        col_lever = RED if side < 0 else YELLOW  # SX (-X) = RED, DX (+X) = YELLOW!
        tag_side = "f1_left_flaperon" if side < 0 else "f1_right_flaperon"
        rf = RotatingFlaperonFrame(side, deg)

        # --- A) REFERENCE M4 v5 SWEPT WINGBOX SPARS, ICDS & 60T WINGTIP ---
        sw.place_ldu(model, "2780",  BLACK,   0.0, 130.0,  0.0, R_PIN_Y,     tag_ref)
        sw.place_ldu(model, "32524", DBG,    60.0, 140.0,  0.0, R_BEAM_X_HY, tag_ref)
        sw.place_ldu(model, "32524", LBG,   100.0, 120.0,  0.0, R_BEAM_Z_HY, tag_ref)
        sw.place_ldu(model, "2780",  BLACK, 100.0, 130.0,  0.0, R_PIN_Y,     tag_ref)
        for w_sp in (-60.0, 60.0):
            sw.place_ldu(model, "32523", DBG,   100.0, 140.0, w_sp, R_BEAM_X_HY, tag_ref)
            sw.place_ldu(model, "2780",  BLACK, 100.0, 130.0, w_sp, R_PIN_Y,     tag_ref)
            sw.place_ldu(model, "2780",  BLACK,  80.0, 150.0, w_sp, R_PIN_Y,     tag_ref)
            sw.place_ldu(model, "2780",  BLACK, 120.0, 150.0, w_sp, R_PIN_Y,     tag_ref)
            sw.place_ldu(model, "32278", DBG,   180.0, 160.0, w_sp, R_BEAM_X_HY, tag_ref)  # u=40..320
            sw.place_ldu(model, "32278", DBG,   480.0, 160.0, w_sp, R_BEAM_X_HY, tag_ref)  # u=340..620
            sw.place_ldu(model, "32316", DBG,   680.0, 160.0, w_sp, R_BEAM_X_HY, tag_ref)  # u=640..720
            for u_sp, u_ps in ((320.0, (280.0, 320.0, 340.0, 360.0)), (620.0, (580.0, 620.0, 640.0, 660.0))):
                sw.place_ldu(model, "32316", LBG, u_sp, 140.0, w_sp, R_BEAM_X_HY, tag_ref)
                for up in u_ps:
                    sw.place_ldu(model, "2780", BLACK, up, 150.0, w_sp, R_PIN_Y, tag_ref)
        for u_rib in (200.0, 440.0, 520.0):
            sw.place_ldu(model, "32524", LBG,   u_rib, 140.0,   0.0, R_BEAM_Z_HY, tag_ref)
            sw.place_ldu(model, "2780",  BLACK, u_rib, 150.0, -60.0, R_PIN_Y,     tag_ref)
            sw.place_ldu(model, "2780",  BLACK, u_rib, 150.0,  60.0, R_PIN_Y,     tag_ref)
        sw.place_ldu(model, "32524", LBG,   700.0, 120.0,   0.0, R_BEAM_Z_HY, tag_ref)
        sw.place_ldu(model, "32316", DBG,   740.0, 140.0,   0.0, R_BEAM_X_HY, tag_ref)
        sw.place_ldu(model, "2780",  BLACK, 700.0, 130.0,   0.0, R_PIN_Y,     tag_ref)
        for w_sp in (-60.0, 60.0):
            sw.place_ldu(model, "32523", DBG,   700.0, 140.0, w_sp, R_BEAM_X_HY, tag_ref)
            sw.place_ldu(model, "2780",  BLACK, 700.0, 130.0, w_sp, R_PIN_Y,     tag_ref)
            sw.place_ldu(model, "2780",  BLACK, 680.0, 150.0, w_sp, R_PIN_Y,     tag_ref)
            sw.place_ldu(model, "2780",  BLACK, 720.0, 150.0, w_sp, R_PIN_Y,     tag_ref)
        # ICDS cross-shaft (w=0, Y=+160)
        sw.place_ldu(model, "61903", LBG,     0.0, Y_TILT, 0.0, R_UJ_X,   tag_ref)
        sw.place_ldu(model, "3708",  BLACK, 140.0, Y_TILT, 0.0, R_PIN_X,  tag_ref)
        sw.place_ldu(model, "6538b", BLACK, 260.0, Y_TILT, 0.0, R_GEAR_X, tag_ref)
        sw.place_ldu(model, "3708",  BLACK, 380.0, Y_TILT, 0.0, R_PIN_X,  tag_ref)
        sw.place_ldu(model, "6538b", BLACK, 500.0, Y_TILT, 0.0, R_GEAR_X, tag_ref)
        sw.place_ldu(model, "3708",  BLACK, 620.0, Y_TILT, 0.0, R_PIN_X,  tag_ref)
        sw.place_ldu(model, "61903", LBG,   760.0, Y_TILT, 0.0, R_UJ_X,   tag_ref)
        # Wingtip stationary 64179 & 18939 60T turntable
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(side), 0.0, 0.0), (0.0, -float(side), 0.0))
        model.place_ldu("64179", BLACK, side * X_STAT_F, Y_TILT, Z_TILT, R_FRAME_X, custom_shape=tag_ref)
        model.place_ldu("18939", LBG,   side * X_TT,     Y_TILT, Z_TILT, R_TT,      custom_shape=tag_ref)
        for dy_p in (-20.0, 0.0, 20.0):
            for dz_p in (-50.0, 50.0):
                model.place_ldu("2780", BLACK, side * X_STAT_F, Y_TILT + dy_p, Z_TILT + dz_p, R_PIN_Z, custom_shape=tag_ref)
        for dz_c in (-40.0, 40.0):
            model.place_ldu("32523", DBG,   side * X_TIP_PIV, 100.0, Z_TILT + dz_c, R_BEAM_X_HY, custom_shape=tag_ref)
            model.place_ldu("2780",  BLACK, side * X_STAT_F,  110.0, Z_TILT + dz_c, R_PIN_Y,     custom_shape=tag_ref)
            model.place_ldu("2780",  BLACK, side * X_TIP_PIV, 110.0, Z_TILT + dz_c, R_PIN_Y,     custom_shape=tag_ref)
        model.place_ldu("32316", DBG,   side * X_TIP_PIV, 120.0, Z_TILT, R_BEAM_Z_HY, custom_shape=tag_ref)
        model.place_ldu("2780",  BLACK, side * X_TIP_PIV, 130.0, Z_TILT, R_PIN_Y,     custom_shape=tag_ref)

        # --- B) 4 FIXED SWEPT FLAPERON HINGE BEARING RIBS (100% clear of M4 ribs & splices!) ---
        # Journal bearings sit at u = 40, 260, 500, 560 (w=+160, Y=+140).
        for u_48, u_32 in ((60.0, 40.0), (240.0, 260.0), (480.0, 500.0), (540.0, 560.0)):
            u_pin = 0.5 * (u_48 + u_32)
            sw.place_ldu(model, "48989", LBG,   u_48,  Y_FLAP,  60.0, R_48989_HY_W, tag_bear)
            sw.place_ldu(model, "2780",  BLACK, u_48,  150.0,   60.0, R_PIN_Y,      tag_bear)
            sw.place_ldu(model, "32524", LBG,   u_32,  Y_FLAP, 100.0, R_BEAM_Z_HX,  tag_bear)  # w=40..160!
            sw.place_ldu(model, "2780",  BLACK, u_pin, Y_FLAP,  40.0, R_PIN_X,      tag_bear)
            sw.place_ldu(model, "2780",  BLACK, u_pin, Y_FLAP,  80.0, R_PIN_X,      tag_bear)

        # --- C) INDEPENDENT MANUAL CONTROL LEVER + ALL-2780 4-BAR FRICTION DAMPER (Y=140, Z=150) ---
        R_LEV_ROT = rot_x_ldraw(deg)
        # 1) Coaxial Orthogonal Lever Drive Shaft (32073 5L axle: X=±60..±160 -> inner rail ±60, outer rail ±120, 61903 ±158.2!)
        model.place_ldu("32073",  BLACK,  side * 110.0, Y_FLAP, Z_LEVER, mat_mul(R_LEV_ROT, R_PIN_X),  custom_shape=tag_side)
        model.place_ldu("32123b", YELLOW, side * 135.0, Y_FLAP, Z_LEVER, mat_mul(R_LEV_ROT, R_GEAR_X), custom_shape=tag_side)

        # 2) Ergonomic Goose-Neck Manual Control Lever (clears 22172 & 32524 even past +70 deg Hover!)
        #    Primary 32140 @ X=±80 (foot FWD @ dy=+60, dz=-20) + Upper 32140 @ X=±60 (dy=+60..+120, dz=-20) + 32474 twin knobs!
        model.place_ldu("32140", col_lever, side * 80.0, Y_FLAP, Z_LEVER, mat_mul(R_LEV_ROT, R_32140_LEVER_0), custom_shape=tag_side)
        dy_20,  dz_20  = rotate_point_about_x( 20.0,   0.0, deg)
        dy_60a, dz_60a = rotate_point_about_x( 60.0,   0.0, deg)
        dy_60f, dz_60f = rotate_point_about_x( 60.0, -20.0, deg)
        dy_top, dz_top = rotate_point_about_x(120.0, -20.0, deg)
        model.place_ldu("32140", col_lever, side * 60.0, Y_FLAP + dy_top, Z_LEVER + dz_top, mat_mul(R_LEV_ROT, R_32140_UPPER_0), custom_shape=tag_side)
        model.place_ldu("2780",  BLACK,     side * 70.0, Y_FLAP + dy_60a, Z_LEVER + dz_60a, mat_mul(R_LEV_ROT, R_PIN_X),         custom_shape=tag_side)
        model.place_ldu("2780",  BLACK,     side * 70.0, Y_FLAP + dy_60f, Z_LEVER + dz_60f, mat_mul(R_LEV_ROT, R_PIN_X),         custom_shape=tag_side)
        R_KNOB_S = R_KNOB_PX if side > 0 else R_KNOB_NX
        model.place_ldu("32062", BLACK,     side * 50.0, Y_FLAP + dy_top, Z_LEVER + dz_top, mat_mul(R_LEV_ROT, R_PIN_X),         custom_shape=tag_side)
        model.place_ldu("32474", BLACK,     side * 36.0, Y_FLAP + dy_top, Z_LEVER + dz_top, mat_mul(R_LEV_ROT, R_KNOB_S),        custom_shape=tag_side)

        # 3) All-20-LDU 4-Bar Parallelogram Friction Damper (3x full-depth black 2780 friction pins in parallel!)
        #    Input crank = 32140 lever itself (dy=+20 hole @ Z=150, X=±80).
        #    Follower crank = 32523 (3L) @ X=±80, pivoted at (Y=140, Z=210) on inner rail (X=±60) -> 60 LDU behind Z=150!
        model.place_ldu("32523", BLACK, side *  80.0, Y_FLAP + dy_20, 210.0 + dz_20, mat_mul(R_LEV_ROT, R_BEAM_UP_HX), custom_shape=tag_side)
        model.place_ldu("2780",  BLACK, side *  70.0, Y_FLAP,         210.0,         R_PIN_X,                          custom_shape=tag_side)
        #    Horizontal coupler = 32316 (5L, holes -40,-20,0,+20,+40) @ X=±100, Z=190+dz_20 (-40 hits 150+dz_20, +20 hits 210+dz_20!)
        model.place_ldu("32316", LBG,   side * 100.0, Y_FLAP + dy_20, 190.0 + dz_20, R_BEAM_Z_HX,                      custom_shape=tag_side)
        model.place_ldu("2780",  BLACK, side *  90.0, Y_FLAP + dy_20, Z_LEVER + dz_20, R_PIN_X,                        custom_shape=tag_side)
        model.place_ldu("2780",  BLACK, side *  90.0, Y_FLAP + dy_20, 210.0   + dz_20, R_PIN_X,                        custom_shape=tag_side)

        # --- D) 61903 UNIVERSAL JOINT @ EXACT INTERSECTION (X=±178.22, Y=+140.0, Z=+150.0) ---
        model.place_ldu("61903", LBG, side * X_UJ_FLAP, Y_FLAP, Z_LEVER, mat_mul(R_LEV_ROT, R_UJ_X), custom_shape=tag_side)

        # --- E) FULL-SPAN -5.89 DEG SWEPT FLAPERON TORQUE TUBE (w=+160, Y=+140, u=10..730) ---
        rf.place_ldu(model, "3707",  BLACK,  90.0, 0.0, 0.0, R_PIN_X,  tag_side)  # 8L:  u=10..170
        rf.place_ldu(model, "6538b", BLACK, 170.0, 0.0, 0.0, R_GEAR_X, tag_side)  # u=150..190
        rf.place_ldu(model, "3708",  BLACK, 290.0, 0.0, 0.0, R_PIN_X,  tag_side)  # 12L: u=170..410
        rf.place_ldu(model, "6538b", BLACK, 410.0, 0.0, 0.0, R_GEAR_X, tag_side)  # u=390..430
        rf.place_ldu(model, "3708",  BLACK, 530.0, 0.0, 0.0, R_PIN_X,  tag_side)  # 12L: u=410..650
        rf.place_ldu(model, "6538b", BLACK, 650.0, 0.0, 0.0, R_GEAR_X, tag_side)  # u=630..670
        rf.place_ldu(model, "3705",  BLACK, 690.0, 0.0, 0.0, R_PIN_X,  tag_side)  # 4L:  u=650..730
        rf.place_ldu(model, "3713",  LBG,   710.0, 0.0, 0.0, R_GEAR_X, tag_side)  # tip retaining bush!

        # --- F) SPLIT INBOARD (u=100..340) & OUTBOARD (u=380..620) HINGED FLAPERON BLADES ---
        R_4274_VY = pin4274_orient(rf.e_vy)
        panels = [
            (110.0, 350.0, 120.0, 300.0, 220.0, "41239"),  # Inboard Flaperon Panel (12 studs, studs @ EVEN-20 u!)
            (390.0, 630.0, 440.0, 580.0, 500.0, "41239"),  # Outboard Flaperon Panel (12 studs, studs @ EVEN-20 u!)
        ]
        for u0_p, u1_p, ua, ub, u_sc, pk_sp in panels:
            for ur in (ua, ub):
                rf.place_ldu(model, "32140", col_lever, ur,        0.0,  0.0, R_32140_FLAP_0, tag_side)
                rf.place_ldu(model, "48989", LBG,       ur + 20.0, 0.0, 40.0, R_48989_HY_W,   tag_side)
                rf.place_ldu(model, "2780",  BLACK,     ur + 10.0, 0.0, 20.0, R_PIN_X,        tag_side)
                rf.place_ldu(model, "2780",  BLACK,     ur + 10.0, 0.0, 60.0, R_PIN_X,        tag_side)
                rf.place_ldu(model, "2780",  BLACK,     ur + 20.0, 10.0, 40.0, R_PIN_Y,       tag_side)
            rf.place_ldu(model, pk_sp, DBG, u_sc, 20.0, 40.0, R_BEAM_X_HY, tag_side)
            occupied_u = {int(ua + 20), int(ub + 20)}
            for u_42 in range(int(u0_p) + 10, int(u1_p) - 10, 40):
                if u_42 in occupied_u:
                    continue
                wx4, wy4, wz4 = rf.world_pt(float(u_42), 30.0, 40.0)
                model.place_ldu("4274", LBG, wx4, wy4, wz4, R_4274_VY, custom_shape=tag_side)
            _build_flaperon_skin(model, rf, u0_p, u1_p, tag_side)

    return model


def _build_flaperon_skin(model: LDrawModel, rf: RotatingFlaperonFrame, u0_p: float, u1_p: float, tag_side: str):
    """Place monolithic 2x12 backing plates + sleek DBG 24309/85984 airfoil skin on a rotating flaperon panel."""
    u_mid = 0.5 * (u0_p + u1_p)
    # Two monolithic 2x12 plates (2445) spanning the entire 12-stud panel (vw=+10..+50 & vw=+50..+90, locked by 24309s above!)
    rf.place_sys(model, "2445", DBG, u_mid, 30.0, 30.0, "aft", tag_side)  # locks straight onto ALL 4274 stud-pins @ vw=+40!
    rf.place_sys(model, "2445", DBG, u_mid, 30.0, 70.0, "aft", tag_side)  # cross-lapped rigidly by 24309s spanning vw=+10..+70!
    u_cur = u0_p
    while u_cur + 40.0 <= u1_p + 0.1:
        rf.place_sys(model, "24309", DBG, u_cur + 20.0, 38.0, 40.0, "fwd", tag_side)  # vw=+10..+70
        rf.place_sys(model, "85984", DBG, u_cur + 20.0, 38.0, 80.0, "fwd", tag_side)  # vw=+70..+90
        u_cur += 40.0


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if "left_flaperon" in tag:
        return "f1_left_lever_and_flaperon"
    if "right_flaperon" in tag:
        return "f1_right_lever_and_flaperon"
    if "bearing_frame" in tag:
        return "f1_flaperon_bearing_frame"
    return "f1_reference_wingbox_chassis"


def main():
    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "v22_osprey",
        "f1_flaperons",
    )
    os.makedirs(out_dir, exist_ok=True)

    submodel_defs = [
        ("f1_reference_wingbox_chassis", "Reference M4 v5 Centerbox, 22172 XL Tilt Motor, ICDS & -5.89 deg Twin Spars"),
        ("f1_flaperon_bearing_frame",    "Centerbox Dual-Lever Bearing Rails, Travel Stops & 8x Swept Hinge Ribs"),
        ("f1_left_lever_and_flaperon",   "Left (SX) RED Manual Lever, 4-Bar Friction Damper, 61903 U-Joint & Split Flaperon"),
        ("f1_right_lever_and_flaperon",  "Right (DX) YELLOW Manual Lever, 4-Bar Friction Damper, 61903 U-Joint & Split Flaperon"),
    ]

    # 1. Neutral Cruise (0 / 0 deg) — full finalize_study + 0/0/0 + rigid chain audit
    model_0 = build_f1_flaperons(0.0, 0.0)
    finalize_study(
        study_id="f1_flaperons",
        model=model_0,
        out_dir=out_dir,
        prefix="v22_f1_flaperons",
        submodel_defs=submodel_defs,
        classify_fn=_classify,
        open_exclude_groups=set(),
        meta={
            "title": "V-22 Osprey F1 — Dual-Lever Manual Flaperon Bench (0/0 deg Cruise)",
            "scale": "1:17.03",
            "sweep_deg": -round(SWEEP_DEG, 3),
            "y_flap": Y_FLAP,
            "w_flap": W_FLAP,
            "z_lever": Z_LEVER,
            "x_uj_flap": round(X_UJ_FLAP, 3),
        },
    )
    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (F1 Cruise 0/0 deg) ===")
    ja0 = audit_mechanical_joints(model_0)
    print(f"F1 (0/0) Joint Audit: {ja0['largest_component_size']}/{ja0['total_parts']} in 1 rigid chain, "
          f"components={ja0['num_components']}, floating={len(ja0['floating_parts'])}, "
          f"zero_joint={len(ja0['zero_joint_parts'])}, panels<2={len(ja0['under_constrained_panels'])}")
    if ja0["floating_parts"]:
        print("  FLOATING SAMPLE:", ja0["floating_parts"][:15])
    if ja0["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja0["zero_joint_parts"][:15])
    assert ja0["num_components"] == 1 and len(ja0["floating_parts"]) == 0 and len(ja0["zero_joint_parts"]) == 0, \
        "F1 Cruise 0/0 mechanical joint audit failed!"

    # 2. Multi-Pose Live Kinematic Deflection Verification (Differential Roll & Full VTOL Hover!)
    for label, dl, dr, fname in (
        ("Differential Roll (SX -15 deg / DX +45 deg)", -15.0, 45.0, "v22_f1_flaperons_roll.ldr"),
        ("VTOL Hover Flap (SX +70 deg / DX +70 deg)",    70.0, 70.0, "v22_f1_flaperons_hover.ldr"),
    ):
        mp = build_f1_flaperons(dl, dr)
        obb = audit_technic_obb_collisions(mp)
        jap = audit_mechanical_joints(mp)
        print(f"=== KINEMATIC POSE AUDIT: {label} ===")
        print(f"  OBB overlaps={len(obb)}, rigid={jap['largest_component_size']}/{jap['total_parts']}, "
              f"comps={jap['num_components']}, floating={len(jap['floating_parts'])}, zero_joint={len(jap['zero_joint_parts'])}")
        for o in obb[:8]:
            print("    OBB:", o)
        mp.export_ldraw(os.path.join(out_dir, fname))
        assert len(obb) == 0, f"{label} has {len(obb)} OBB collisions!"
        assert jap["num_components"] == 1 and len(jap["floating_parts"]) == 0 and len(jap["zero_joint_parts"]) == 0, \
            f"{label} mechanical joint audit failed!"


if __name__ == "__main__":
    main()
