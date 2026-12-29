"""V-22 Osprey M4 v1 — Method D Smooth Hybrid Swept-Forward Airfoil Wing, Center MWGB,
Electric XL Tilt Drive, Full-Span ICDS Cross-Shaft & Wingtip 60T Turntable Bulkheads (1:17.03).

Calibrated directly against v22.ac real 3D OML (S = 151.00 LDU/m, dy = 94.81, dz = 186.67):
  - Exact M1/M2/M3 grid (Y0 = -302.0, P_STEP = 8.0; Technic holes at Y = +120, +140, +160).
  - Seamless multi-module docking interfaces:
      * Centerbox docks into M2 Fuselage dorsal bay (X=[-100..+100], Y_bot=+66.0, Z=[-240..+320])
        directly atop M2's 3 Technic anchor rails (Z=-190, -10, +170), clearing M2's lateral
        carousel fairings (X=±100..±160, Y<=+90.0).
      * Left (-X) & Right (+X) Wingtip Stationary 60T Turntable Bases (18939) sit at:
          X_TT = ±995.99 LDU, Y_TILT = +160.0 LDU, Z_TILT = -90.0 LDU
        mating concentrically with M3 Port & Starboard Nacelles (centered at X = ±1075.99 LDU
        vs v22.ac real nacelle centerline ±1073.65 LDU — 2.34 LDU = 0.9 mm accuracy on 86 cm span!).
  - Aerodynamic Fidelity (Method D):
      * Exact -5.74 deg forward-swept continuous airfoil panels (chord = 400 LDU vs v22.ac 408 LDU,
        thickness = 88 LDU rising gently in 3 dihedral steps Y=+98..+186 -> +114..+202 vs v22.ac
        +100..+182 -> +117..+199).
      * Sculpted 24309 curved DBG leading edge + inverted 32803 LBG lower cuff, 100% studless DBG
        macro-tile upper skin (removable in Open Cutaway mode), recessed black 2412b flaperon
        hinge seam, and tapered 24309/85984 trailing-edge flaperon.
"""

from __future__ import annotations

import math
import os
import sys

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

Y0 = -302.0
P_STEP = 8.0

COL_UPPER = DBG    # 72 Dark Bluish Gray (tactical MV-22B upper wing skin)
COL_LOWER = LBG    # 71 Light Bluish Gray (counter-shaded lower wing skin)
COL_DARK  = BLACK  # 0 Black (flaperon hinge seam & de-ice leading edge accents)
COL_CORE  = DBG

N_UP = (0.0,  1.0,  0.0)
N_PX = (1.0,  0.0,  0.0)
N_NX = (-1.0, 0.0,  0.0)
N_PZ = (0.0,  0.0,  1.0)
N_NZ = (0.0,  0.0, -1.0)

R_ID = (1.0, 0.0, 0.0,  0.0, 1.0, 0.0,  0.0, 0.0, 1.0)

# Exact Wing Sweep & M3 Nacelle Docking Datums (X_ROOT_PIV=170.0 matches odd-10 System stud grid!):
X_ROOT_PIV = 170.0
Z_ROOT_PIV = -10.0
L_SPAR     = 780.0   # 39 studs exact from root pivot (u=0) to wingtip clevis pivot (u=780)!
SIN_SW     = 80.0 / L_SPAR                  # 0.102564 -> exact dZ = -80.0 LDU (Z=-10 -> Z=-90!)
COS_SW     = math.sqrt(1.0 - SIN_SW * SIN_SW)  # 0.994726
SWEEP_DEG  = math.degrees(math.asin(SIN_SW))   # 5.887 deg forward sweep (vs 6.12 deg real!)
X_TIP_PIV  = X_ROOT_PIV + L_SPAR * COS_SW   # 945.886 LDU (tip clevis pivot, 20 LDU inboard of 64179!)
X_STAT_F   = X_TIP_PIV + 20.0               # 965.886 LDU (stationary 64179 wingtip bulkhead!)
X_TT       = X_STAT_F  + 20.0               # 985.886 LDU (18939 base & M3 18938 top snap concentrically!)
X_NAC_CTR  = X_TT      + 80.0               # 1065.886 LDU (vs v22.ac 1073.65 LDU -> 7.8 LDU / 3.1 mm!)
Y_TILT     = 160.0
Z_TILT     = -90.0

# Integrated F1 Dual-Lever Manual Flaperon Hinge & Lever Datums (0.000 LDU intersecting 61903 U-joint!)
Y_FLAP    = 140.0
W_FLAP    = 160.0
Z_LEVER   = 150.0
U_UJ_FLAP = (Z_ROOT_PIV + W_FLAP * COS_SW - Z_LEVER) / SIN_SW     # -8.227 LDU
X_UJ_FLAP = X_ROOT_PIV + U_UJ_FLAP * COS_SW + W_FLAP * SIN_SW     # 178.226 LDU

PLATE_1X = [(10, "4477"), (8, "3460"), (6, "3666"), (4, "3710"), (3, "3623"), (2, "3023"), (1, "3024")]
PLATE_2X = [(12, "2445"), (10, "3832"), (8, "3034"), (6, "3795"), (4, "3020"), (3, "3021"), (2, "3022")]
PLATE_4X = [(12, "3029"), (10, "3030"), (8, "3035"), (6, "3032"), (4, "3031")]
TILE_1X  = [(8, "4162"), (6, "6636"), (4, "2431"), (3, "63864"), (2, "3069b"), (1, "3070b")]
TILE_2X  = [(6, "69729"), (4, "87079"), (3, "26603"), (2, "3068b")]


def y_plate(p: int) -> float:
    return Y0 + P_STEP * p


def orient_axes(ex, ey, ez):
    return (ex[0], ey[0], ez[0], ex[1], ey[1], ez[1], ex[2], ey[2], ez[2])


def mat_mul(A, B):
    return (
        A[0]*B[0] + A[1]*B[3] + A[2]*B[6], A[0]*B[1] + A[1]*B[4] + A[2]*B[7], A[0]*B[2] + A[1]*B[5] + A[2]*B[8],
        A[3]*B[0] + A[4]*B[3] + A[5]*B[6], A[3]*B[1] + A[4]*B[4] + A[5]*B[7], A[3]*B[2] + A[4]*B[5] + A[5]*B[8],
        A[6]*B[0] + A[7]*B[3] + A[8]*B[6], A[6]*B[1] + A[7]*B[4] + A[8]*B[7], A[6]*B[2] + A[7]*B[5] + A[8]*B[8],
    )


def rot_y_ldraw(deg: float):
    """Right-handed rotation around vertical Y axis in LDraw Y-down space."""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (c, 0.0, s,  0.0, 1.0, 0.0,  -s, 0.0, c)


def _ps(model: LDrawModel, pk: str, color: int, x: float, y: float, z: float,
        normal_up=N_UP, z_high=N_PZ, tag: str = "m4_centerbox"):
    place_sys_on_face(model, pk, color, x, y, z, normal_up, z_high, custom_shape=tag)


def _fill_rect_orth(model: LDrawModel, x0: float, x1: float, z0: float, z1: float,
                    y_bot: float, color: int, is_brick: bool = False, tag: str = "m4_centerbox",
                    z_strips: bool = False):
    nx = int(round((x1 - x0) / 20.0))
    nz = int(round((z1 - z0) / 20.0))
    if nx <= 0 or nz <= 0:
        return
    if is_brick:
        iz = 0
        while iz < nz:
            rem_z = nz - iz
            if rem_z >= 2 and not z_strips:
                zc = z0 + (iz + 1.0) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    if rem_x >= 4:
                        w, pk = 4, "3001"
                    elif rem_x == 3:
                        w, pk = 3, "3002"
                    elif rem_x == 2:
                        w, pk = 2, "3003"
                    else:
                        w, pk = 1, "3004"
                    zh = N_PZ if w >= 2 else N_PX
                    _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, zh, tag)
                    ix += w
                iz += 2
            else:
                zc = z0 + (iz + 0.5) * 20.0
                ix = 0
                while ix < nx:
                    rem_x = nx - ix
                    for w, pk in ((8, "3008"), (6, "3009"), (4, "3010"), (2, "3004"), (1, "3005")):
                        if rem_x >= w:
                            _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                            ix += w
                            break
                iz += 1
        return

    if z_strips:
        ix = 0
        while ix < nx:
            rem_x = nx - ix
            if rem_x >= 4 and nz >= 4:
                sw, table = 4, PLATE_4X
            elif rem_x >= 2 and nz >= 2:
                sw, table = 2, PLATE_2X
            else:
                sw, table = 1, PLATE_1X
            xc = x0 + (ix + 0.5 * sw) * 20.0
            iz = 0
            while iz < nz:
                rem_z = nz - iz
                placed = False
                for l, pk in table:
                    if rem_z >= l:
                        _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5 * l) * 20.0, N_UP, N_PX, tag)
                        iz += l
                        placed = True
                        break
                if not placed:
                    pk = "3710" if sw == 4 else ("3023" if sw == 2 else "3024")
                    _ps(model, pk, color, xc, y_bot, z0 + (iz + 0.5) * 20.0, N_UP, N_PZ, tag)
                    iz += 1
            ix += sw
    else:
        iz = 0
        while iz < nz:
            rem_z = nz - iz
            if rem_z >= 4 and nx >= 4:
                sw, table = 4, PLATE_4X
            elif rem_z >= 2 and nx >= 2:
                sw, table = 2, PLATE_2X
            else:
                sw, table = 1, PLATE_1X
            zc = z0 + (iz + 0.5 * sw) * 20.0
            ix = 0
            while ix < nx:
                rem_x = nx - ix
                placed = False
                for l, pk in table:
                    if rem_x >= l:
                        _ps(model, pk, color, x0 + (ix + 0.5 * l) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                        ix += l
                        placed = True
                        break
                if not placed:
                    pk = "3710" if sw == 4 else ("3023" if sw == 2 else "3024")
                    _ps(model, pk, color, x0 + (ix + 0.5) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                    ix += 1
            iz += sw


def _fill_tiles_orth(model: LDrawModel, x0: float, x1: float, z0: float, z1: float,
                     y_bot: float, color: int, tag: str = "m4_top_skin"):
    nx = int(round((x1 - x0) / 20.0))
    nz = int(round((z1 - z0) / 20.0))
    if nx <= 0 or nz <= 0:
        return
    iz = 0
    while iz < nz:
        rem_z = nz - iz
        if rem_z >= 6 and nx >= 6:
            zc = z0 + (iz + 3.0) * 20.0
            ix = 0
            while ix + 6 <= nx:
                _ps(model, "10202", color, x0 + (ix + 3.0) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                ix += 6
            if ix < nx:
                _fill_tiles_orth(model, x0 + ix * 20.0, x1, z0 + iz * 20.0, z0 + (iz + 6) * 20.0, y_bot, color, tag)
            iz += 6
        elif rem_z >= 2:
            zc = z0 + (iz + 1.0) * 20.0
            ix = 0
            while ix < nx:
                rem_x = nx - ix
                placed = False
                for w, pk in TILE_2X:
                    if rem_x >= w:
                        _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                        ix += w
                        placed = True
                        break
                if not placed:
                    _ps(model, "3069b", color, x0 + (ix + 0.5) * 20.0, y_bot, zc, N_UP, N_PX, tag)
                    ix += 1
            iz += 2
        else:
            zc = z0 + (iz + 0.5) * 20.0
            ix = 0
            while ix < nx:
                rem_x = nx - ix
                for w, pk in TILE_1X:
                    if rem_x >= w:
                        _ps(model, pk, color, x0 + (ix + 0.5 * w) * 20.0, y_bot, zc, N_UP, N_PZ, tag)
                        ix += w
                        break
            iz += 1


class SweptWingFrame:
    """Right-handed (det=+1) local swept-wing coordinate builder for Port (s=+1) & Starboard (s=-1).

    In local coordinates (u, y, w):
      - u >= 0 runs OUTBOARD along the wing span from root pivot (u=0) to tip pivot (u=L_SPAR=780).
      - y is global World Y (vertical UP, identical to M1/M2/M3).
      - w runs CHORDWISE AFT (+w = trailing edge, -w = leading edge, w=0 = main ICDS spar).
    """

    def __init__(self, side: int):
        self.s = side
        # Forward sweep around vertical Y axis:
        #   Port (s=+1): u -> (+cos, 0, -sin), w -> (+sin, 0, +cos)
        #   Stbd (s=-1): u -> (-cos, 0, -sin), w -> (-sin, 0, +cos)
        # To keep det=+1 for local System parts, define basis (ex, ey, ez):
        #   Port (s=+1): ex = +e_u = (+cos, 0, -sin), ez = +e_w = (+sin, 0, +cos)  [yaw = +SWEEP_DEG]
        #   Stbd (s=-1): ex = -e_u = (+cos, 0, +sin), ez = +e_w = (-sin, 0, +cos)  [yaw = -SWEEP_DEG]
        self.yaw_deg = SWEEP_DEG if side > 0 else -SWEEP_DEG
        self.R_SW = rot_y_ldraw(self.yaw_deg)
        self.eu = (side * COS_SW, 0.0, -SIN_SW)
        self.ew = (side * SIN_SW, 0.0,  COS_SW)
        self.ex = (COS_SW, 0.0, -side * SIN_SW)  # +1 along local part X
        self.ez = (side * SIN_SW, 0.0, COS_SW)   # +1 along local part Z (aft!)

    def world_pt(self, u: float, y: float, w: float):
        wx = self.s * X_ROOT_PIV + u * self.eu[0] + w * self.ew[0]
        wz = Z_ROOT_PIV          + u * self.eu[2] + w * self.ew[2]
        return (wx, y, wz)

    def place_ldu(self, model: LDrawModel, pk: str, color: int, u: float, y: float, w: float,
                  R_local, tag: str):
        wx, wy, wz = self.world_pt(u, y, w)
        R_world = mat_mul(self.R_SW, R_local)
        model.place_ldu(pk, color, wx, wy, wz, R_world, custom_shape=tag)

    def place_sys(self, model: LDrawModel, pk: str, color: int, u: float, y_bot: float, w: float,
                  zh_local: str = "aft", tag: str = "m4_wing"):
        """Place an upright System plate/brick/tile/slope in the swept frame.
        zh_local: 'aft' (+w), 'fwd' (-w), 'out' (+u), 'in' (-u).
        """
        wx, wy, wz = self.world_pt(u, y_bot, w)
        if zh_local == "aft":
            zh = self.ew
        elif zh_local == "fwd":
            zh = (-self.ew[0], 0.0, -self.ew[2])
        elif zh_local == "out":
            zh = self.eu
        elif zh_local == "in":
            zh = (-self.eu[0], 0.0, -self.eu[2])
        else:
            zh = self.ew
        place_sys_on_face(model, pk, color, wx, wy, wz, N_UP, zh, custom_shape=tag)

    def fill_rect(self, model: LDrawModel, u0: float, u1: float, w0: float, w1: float,
                  y_bot: float, color: int, is_brick: bool = False, tag: str = "m4_wing",
                  w_strips: bool = False):
        nu = int(round((u1 - u0) / 20.0))
        nw = int(round((w1 - w0) / 20.0))
        if nu <= 0 or nw <= 0:
            return
        if is_brick:
            iw = 0
            while iw < nw:
                rem_w = nw - iw
                if rem_w >= 2 and not w_strips:
                    wc = w0 + (iw + 1.0) * 20.0
                    iu = 0
                    while iu < nu:
                        rem_u = nu - iu
                        if rem_u >= 4:
                            l, pk = 4, "3001"
                        elif rem_u == 3:
                            l, pk = 3, "3002"
                        elif rem_u == 2:
                            l, pk = 2, "3003"
                        else:
                            l, pk = 1, "3004"
                        zh = "aft" if l >= 2 else "out"
                        self.place_sys(model, pk, color, u0 + (iu + 0.5 * l) * 20.0, y_bot, wc, zh, tag)
                        iu += l
                    iw += 2
                else:
                    wc = w0 + (iw + 0.5) * 20.0
                    iu = 0
                    while iu < nu:
                        rem_u = nu - iu
                        for l, pk in ((8, "3008"), (6, "3009"), (4, "3010"), (2, "3004"), (1, "3005")):
                            if rem_u >= l:
                                self.place_sys(model, pk, color, u0 + (iu + 0.5 * l) * 20.0, y_bot, wc, "aft", tag)
                                iu += l
                                break
                    iw += 1
            return

        if w_strips:
            iu = 0
            while iu < nu:
                rem_u = nu - iu
                if rem_u >= 4 and nw >= 4:
                    sw, table = 4, PLATE_4X
                elif rem_u >= 2 and nw >= 2:
                    sw, table = 2, PLATE_2X
                else:
                    sw, table = 1, PLATE_1X
                uc = u0 + (iu + 0.5 * sw) * 20.0
                iw = 0
                while iw < nw:
                    rem_w = nw - iw
                    placed = False
                    for l, pk in table:
                        if rem_w >= l:
                            self.place_sys(model, pk, color, uc, y_bot, w0 + (iw + 0.5 * l) * 20.0, "out", tag)
                            iw += l
                            placed = True
                            break
                    if not placed:
                        pk = "3710" if sw == 4 else ("3023" if sw == 2 else "3024")
                        self.place_sys(model, pk, color, uc, y_bot, w0 + (iw + 0.5) * 20.0, "aft", tag)
                        iw += 1
                iu += sw
        else:
            iw = 0
            while iw < nw:
                rem_w = nw - iw
                if rem_w >= 4 and nu >= 4:
                    sw, table = 4, PLATE_4X
                elif rem_w >= 2 and nu >= 2:
                    sw, table = 2, PLATE_2X
                else:
                    sw, table = 1, PLATE_1X
                wc = w0 + (iw + 0.5 * sw) * 20.0
                iu = 0
                while iu < nu:
                    rem_u = nu - iu
                    placed = False
                    for l, pk in table:
                        if rem_u >= l:
                            self.place_sys(model, pk, color, u0 + (iu + 0.5 * l) * 20.0, y_bot, wc, "aft", tag)
                            iu += l
                            placed = True
                            break
                    if not placed:
                        pk = "3710" if sw == 4 else ("3023" if sw == 2 else "3024")
                        self.place_sys(model, pk, color, u0 + (iu + 0.5) * 20.0, y_bot, wc, "out", tag)
                        iu += 1
                iw += sw

    def fill_tiles(self, model: LDrawModel, u0: float, u1: float, w0: float, w1: float,
                   y_bot: float, color: int, tag: str = "m4_top_skin"):
        nu = int(round((u1 - u0) / 20.0))
        nw = int(round((w1 - w0) / 20.0))
        if nu <= 0 or nw <= 0:
            return
        iw = 0
        while iw < nw:
            rem_w = nw - iw
            if rem_w >= 6 and nu >= 6:
                wc = w0 + (iw + 3.0) * 20.0
                iu = 0
                while iu + 6 <= nu:
                    self.place_sys(model, "10202", color, u0 + (iu + 3.0) * 20.0, y_bot, wc, "aft", tag)
                    iu += 6
                if iu < nu:
                    self.fill_tiles(model, u0 + iu * 20.0, u1, w0 + iw * 20.0, w0 + (iw + 6) * 20.0, y_bot, color, tag)
                iw += 6
            elif rem_w >= 2:
                wc = w0 + (iw + 1.0) * 20.0
                iu = 0
                while iu < nu:
                    rem_u = nu - iu
                    placed = False
                    for l, pk in TILE_2X:
                        if rem_u >= l:
                            self.place_sys(model, pk, color, u0 + (iu + 0.5 * l) * 20.0, y_bot, wc, "aft", tag)
                            iu += l
                            placed = True
                            break
                    if not placed:
                        self.place_sys(model, "3069b", color, u0 + (iu + 0.5) * 20.0, y_bot, wc, "out", tag)
                        iu += 1
                iw += 2
            else:
                wc = w0 + (iw + 0.5) * 20.0
                iu = 0
                while iu < nu:
                    rem_u = nu - iu
                    for l, pk in TILE_1X:
                        if rem_u >= l:
                            self.place_sys(model, pk, color, u0 + (iu + 0.5 * l) * 20.0, y_bot, wc, "aft", tag)
                            iu += l
                            break
                iw += 1


def rot_x_ldraw(deg: float):
    """Rotate around local +X so +Z (aft) pitches DOWN (+Y_ld / -Y_world) for positive deg."""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (1.0, 0.0, 0.0,  0.0, c, s,  0.0, -s, c)


def rotate_point_about_x(dy_world: float, dz: float, deg: float):
    """Rotate offset (dy_world UP, dz AFT) so deg>0 pitches +dz DOWN and +dy_world AFT."""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return (dy_world * c - dz * s, dy_world * s + dz * c)


class RotatingFlaperonFrame:
    """Rigid-body rotating coordinate frame attached to a swept flaperon torque tube (w=W_FLAP, Y=Y_FLAP)."""

    def __init__(self, side: int, deg: float):
        self.s = side
        self.sw = SweptWingFrame(side)
        self.deg = deg
        self.R_ROT = rot_x_ldraw(deg)
        self.R_WORLD = mat_mul(self.sw.R_SW, self.R_ROT)
        r = math.radians(deg)
        c, s = math.cos(r), math.sin(r)
        self.e_vy = (s * self.sw.ew[0],  c, s * self.sw.ew[2])
        self.e_vw = (c * self.sw.ew[0], -s, c * self.sw.ew[2])
        self.e_u  = self.sw.eu

    def world_pt(self, u: float, vy: float, vw: float):
        hx, hy, hz = self.sw.world_pt(u, Y_FLAP, W_FLAP)
        return (
            hx + vy * self.e_vy[0] + vw * self.e_vw[0],
            hy + vy * self.e_vy[1] + vw * self.e_vw[1],
            hz + vy * self.e_vy[2] + vw * self.e_vw[2],
        )

    def place_ldu(self, model: LDrawModel, pk: str, color: int, u: float, vy: float, vw: float,
                  R_local, tag: str):
        wx, wy, wz = self.world_pt(u, vy, vw)
        model.place_ldu(pk, color, wx, wy, wz, mat_mul(self.R_WORLD, R_local), custom_shape=tag)

    def place_sys(self, model: LDrawModel, pk: str, color: int, u: float, vy_bot: float, vw: float,
                  zh_local: str = "fwd", tag: str = "m4_flaperons"):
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


def _fill_notched_u_strip(sw: SweptWingFrame, model: LDrawModel, u0: float, u1: float,
                          w0: float, w1: float, y_bot: float, color: int,
                          notches, tag: str, is_brick: bool = False):
    """Fill [u0..u1] x [w0..w1] while skipping any 1-stud notch (un0, un1) where a hinge bearing rib passes."""
    segs = [(u0, u1)]
    for n0, n1 in notches:
        nxt = []
        for a, b in segs:
            if n1 <= a + 0.1 or n0 >= b - 0.1:
                nxt.append((a, b))
            else:
                if a < n0 - 0.1:
                    nxt.append((a, n0))
                if b > n1 + 0.1:
                    nxt.append((n1, b))
        segs = nxt
    for a, b in segs:
        sw.fill_rect(model, a, b, w0, w1, y_bot, color, is_brick, tag, w_strips=False)


def build_m4_wing(deg_left: float = 0.0, deg_right: float = 0.0) -> LDrawModel:
    """Build complete M4 v6 Method D Smooth Hybrid V-22 Osprey Wing with Live F1 Dual-Lever Manual Flaperons (1:17.03)."""
    model = LDrawModel(
        f"V-22 Osprey M4 v6 — Method D Wing + Dual-Lever Manual Flaperons (SX={deg_left:+.0f} deg, DX={deg_right:+.0f} deg)"
    )

    R_BEAM_X_HY     = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # length X, holes Y
    R_BEAM_Z_HX     = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # length Z, holes X
    R_FRAME_X       = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))  # 64179 vertical in YZ plane
    R_48989_HY_W    = orient_axes((1.0, 0.0,  0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0)) # 48989 center Y_world, outer u
    R_UJ_X          = orient_axes((0.0, 0.0, -1.0), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))  # 61903 axle along X
    R_32140_LEVER_0 = orient_axes((0.0, 0.0, -1.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0)) # primary lever UP, foot FWD
    R_32140_UPPER_0 = orient_axes((0.0, 0.0,  1.0), (1.0, 0.0, 0.0), (0.0,  1.0, 0.0)) # upper lever DOWN, foot AFT
    R_32140_FLAP_0  = orient_axes((0.0, 1.0,  0.0), (-1.0, 0.0, 0.0), (0.0,  0.0, 1.0))# under-wing flap horn
    R_BEAM_UP_HX    = orient_axes((0.0, 0.0,  1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))# follower crank UP, holes X
    R_KNOB_PX       = orient_axes((0.0, 1.0,  0.0), (-1.0, 0.0, 0.0), (0.0,  0.0, 1.0))# 32474 axlehole faces +X
    R_KNOB_NX       = orient_axes((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0,  0.0, 1.0)) # 32474 axlehole faces -X
    R_4274_UP       = pin4274_orient((0.0, 1.0, 0.0))

    # =========================================================================
    # 1. CENTER WINGBOX, M2 DOCKING FEET, MWGB & ELECTRIC XL TILT MOTOR (22172)
    # =========================================================================
    for sx in (-1, 1):
        x0_s, x1_s = (-100.0, -60.0) if sx < 0 else (60.0, 100.0)
        _fill_rect_orth(model, x0_s, x1_s, -240.0, 320.0, y_plate(46), COL_LOWER, True, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -60.0, 60.0, 260.0, 320.0, y_plate(46), COL_LOWER, True, "m4_centerbox", z_strips=False)

    # Centerbox Bay Deck @ p=49 (Y=+90..+98)
    _fill_rect_orth(model,  -60.0,   60.0, -240.0,  40.0, y_plate(49), COL_LOWER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -100.0,  -60.0, -240.0, 320.0, y_plate(49), COL_LOWER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,   60.0,  100.0, -240.0, 320.0, y_plate(49), COL_LOWER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  -60.0,   60.0,  260.0, 320.0, y_plate(49), COL_LOWER, False, "m4_centerbox", z_strips=False)
    # Full-width Centerbox Floor Deck @ p=50 (Y=+98..+106, staggered across Z=0 & Z=+240 to lock fwd+mid+aft into 1 chain!)
    _fill_rect_orth(model,  -60.0,   60.0, -240.0,  -40.0, y_plate(50), COL_LOWER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  -60.0,   60.0,  -40.0,   40.0, y_plate(50), COL_LOWER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  -60.0,   60.0,  260.0,  320.0, y_plate(50), COL_UPPER, False, "m4_centerbox", z_strips=False)
    for sx in (-1, 1):
        _fill_rect_orth(model,  60.0 if sx > 0 else -160.0, 160.0 if sx > 0 else  -60.0, -240.0, -160.0, y_plate(50), COL_UPPER, False, "m4_centerbox", z_strips=True)
        _fill_rect_orth(model,  60.0 if sx > 0 else -180.0, 180.0 if sx > 0 else  -60.0, -160.0, -100.0, y_plate(50), COL_UPPER, False, "m4_centerbox", z_strips=False)
        _fill_rect_orth(model,  60.0 if sx > 0 else -180.0, 180.0 if sx > 0 else  -60.0, -100.0,  -60.0, y_plate(50), COL_LOWER, False, "m4_centerbox", z_strips=False)
        _fill_rect_orth(model,  60.0 if sx > 0 else -180.0, 180.0 if sx > 0 else  -60.0,  -60.0,   60.0, y_plate(50), COL_LOWER, False, "m4_centerbox", z_strips=False)
        _fill_rect_orth(model,  60.0 if sx > 0 else -180.0, 180.0 if sx > 0 else  -60.0,   60.0,  160.0, y_plate(50), COL_LOWER, False, "m4_centerbox", z_strips=False)
        _fill_rect_orth(model,  60.0 if sx > 0 else -180.0, 180.0 if sx > 0 else  -60.0,  160.0,  220.0, y_plate(50), COL_UPPER, False, "m4_centerbox", z_strips=False)
        _fill_rect_orth(model,  60.0 if sx > 0 else -160.0, 160.0 if sx > 0 else  -60.0,  220.0,  320.0, y_plate(50), COL_UPPER, False, "m4_centerbox", z_strips=True)
        _fill_rect_orth(model, 160.0 if sx > 0 else -180.0, 180.0 if sx > 0 else -160.0,  220.0,  240.0, y_plate(50), COL_UPPER, False, "m4_centerbox", z_strips=False)
        # Front wingbox vertical shear column locking p=50 centerbox floor rigidly UP into p=59 centerbox roof!
        x160_0, x160_1 = (100.0, 160.0) if sx > 0 else (-160.0, -100.0)
        _fill_rect_orth(model, x160_0, x160_1, -100.0, -80.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x160_0, x160_1, -100.0, -80.0, y_plate(54), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x160_0, x160_1, -100.0, -80.0, y_plate(57), COL_UPPER, False, "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x160_0, x160_1, -100.0, -80.0, y_plate(58), COL_UPPER, False, "m4_centerbox", z_strips=False)

    # =========================================================================
    # M4 v5/v6 STREAMLINED LONGITUDINAL FORWARD DORSAL COWLING (Z=-420..-120)
    # =========================================================================
    _fill_rect_orth(model,  -80.0,   80.0, -400.0, -340.0, y_plate(46), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  -80.0,   80.0, -380.0, -240.0, y_plate(47), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -100.0,  100.0, -380.0, -360.0, y_plate(48), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model, -120.0,  120.0, -360.0, -300.0, y_plate(48), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model, -140.0,  140.0, -300.0, -280.0, y_plate(48), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model, -160.0,  160.0, -280.0, -240.0, y_plate(48), COL_UPPER, False, "m4_centerbox", z_strips=False)

    _fill_rect_orth(model, -120.0,  120.0, -320.0, -240.0, y_plate(49), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -120.0,  120.0, -320.0, -240.0, y_plate(50), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model, -120.0,  120.0, -320.0, -260.0, y_plate(51), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -120.0,  120.0, -260.0, -200.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
    _fill_rect_orth(model, -120.0,  120.0, -260.0, -200.0, y_plate(54), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -120.0,  120.0, -200.0, -120.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
    _fill_rect_orth(model, -120.0,  120.0, -200.0, -120.0, y_plate(54), COL_UPPER, True,  "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -120.0,  120.0, -200.0, -120.0, y_plate(57), COL_UPPER, False, "m4_centerbox", z_strips=False)

    _ps(model, "88930", COL_UPPER, -40.0, y_plate(47), -400.0, N_UP, N_PZ, "m4_centerbox")
    _ps(model, "88930", COL_UPPER,  40.0, y_plate(47), -400.0, N_UP, N_PZ, "m4_centerbox")
    for xc_r in (-60.0, -20.0, 20.0, 60.0):
        _ps(model, "24309", COL_UPPER, xc_r, y_plate(49), -350.0, N_UP, N_PZ, "m4_centerbox")
    for sx in (-1, 1):
        _ps(model, "50950", COL_UPPER,  90.0 * sx, y_plate(49), -350.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "3024",  COL_UPPER, 110.0 * sx, y_plate(49), -330.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "11477", COL_UPPER, 110.0 * sx, y_plate(49), -340.0, N_UP, N_PZ, "m4_centerbox")
    for xc_r in (-100.0, -60.0, -20.0, 20.0, 60.0, 100.0):
        _ps(model, "24309", COL_UPPER, xc_r, y_plate(52), -290.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "24309", COL_UPPER, xc_r, y_plate(55), -230.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "93606", COL_UPPER, xc_r, y_plate(58), -160.0, N_UP, N_PZ, "m4_centerbox")

    for sx in (-1, 1):
        x140_0, x140_1 = (120.0, 140.0) if sx > 0 else (-140.0, -120.0)
        x160_0, x160_1 = (120.0, 160.0) if sx > 0 else (-160.0, -120.0)
        x180_0, x180_1 = (160.0, 180.0) if sx > 0 else (-180.0, -160.0)
        _fill_rect_orth(model, x140_0, x140_1, -300.0, -280.0, y_plate(49), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x160_0, x160_1, -280.0, -240.0, y_plate(49), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x160_0, x160_1, -240.0, -180.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x160_0, x160_1, -240.0, -180.0, y_plate(54), COL_UPPER, False, "m4_centerbox", z_strips=True)
        _fill_rect_orth(model, x160_0, x160_1, -180.0, -120.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x160_0, x160_1, -180.0, -120.0, y_plate(54), COL_UPPER, True,  "m4_centerbox", z_strips=True)
        _fill_rect_orth(model, x160_0, x160_1, -180.0, -160.0, y_plate(57), COL_UPPER, False, "m4_centerbox", z_strips=False)
        x_w180_0, x_w180_1 = (120.0, 180.0) if sx > 0 else (-180.0, -120.0)
        _fill_rect_orth(model, x_w180_0, x_w180_1, -160.0, -120.0, y_plate(57), COL_UPPER, False, "m4_centerbox", z_strips=False)
        _ps(model, "50950", COL_UPPER, 130.0 * sx, y_plate(52), -270.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "3024",  COL_UPPER, 150.0 * sx, y_plate(52), -250.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "11477", COL_UPPER, 150.0 * sx, y_plate(52), -260.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "24309", COL_UPPER, 140.0 * sx, y_plate(55), -210.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "24309", COL_UPPER, 140.0 * sx, y_plate(58), -150.0, N_UP, N_PZ, "m4_centerbox")
        _fill_rect_orth(model, x180_0, x180_1, -160.0, -100.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=True)
        _fill_rect_orth(model, x180_0, x180_1, -160.0, -100.0, y_plate(54), COL_UPPER, True,  "m4_centerbox", z_strips=True)
        _fill_rect_orth(model, x180_0, x180_1, -120.0, -100.0, y_plate(57), COL_UPPER, False, "m4_centerbox", z_strips=True)
        _ps(model, "50950", COL_UPPER, 170.0 * sx, y_plate(58), -130.0, N_UP, N_PZ, "m4_centerbox")

    # B) Central MWGB + Electric XL Tilt Motor (22172) + F1 Outer Lever Bearing Rails (X=±120)!
    model.place_ldu("22172", DBG, 0.0, 120.0, 110.0, R_ID, custom_shape="m4_drivetrain")
    R_6536_XY = orient_axes((1.0,  0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
    for sx in (-1, 1):
        model.place_ldu("32524", DBG,   sx *  60.0, 140.0, 150.0, R_BEAM_Z_HX, custom_shape="m4_drivetrain")
        model.place_ldu("2780",  BLACK, sx *  50.0, 140.0, 130.0, R_PIN_X,     custom_shape="m4_drivetrain")
        model.place_ldu("2780",  BLACK, sx *  50.0, 140.0, 170.0, R_PIN_X,     custom_shape="m4_drivetrain")
        model.place_ldu("32524", DBG,   sx * 120.0, 140.0, 130.0, R_BEAM_Z_HX, custom_shape="m4_flaperons")
        for z_tie in (90.0, 110.0):
            model.place_ldu("3705", BLACK, sx *  90.0, 140.0, z_tie, R_PIN_X,  custom_shape="m4_flaperons")
            if z_tie < 100.0:
                model.place_ldu("3713", LBG, sx *  80.0, 140.0, z_tie, R_GEAR_X, custom_shape="m4_flaperons")
            model.place_ldu("3713", LBG,   sx * 100.0, 140.0, z_tie, R_GEAR_X, custom_shape="m4_flaperons")

    for z_cs in (-50.0, 30.0):
        for sx in (-1, 1):
            model.place_ldu("32524", DBG, sx * 70.0, 160.0, z_cs, R_BEAM_X_HY, custom_shape="m4_drivetrain")
            for x_42 in (50.0, 70.0, 90.0):
                model.place_ldu("4274", LBG, sx * x_42, 170.0, z_cs, R_4274_UP, custom_shape="m4_drivetrain")
        model.place_ldu("32316", LBG, 10.0, 140.0, z_cs, R_BEAM_X_HY, custom_shape="m4_drivetrain")
        xp_list = (-30.0, -10.0, 10.0, 30.0) if z_cs < 0 else (-30.0, 30.0)
        for xp_s in xp_list:
            model.place_ldu("2780", BLACK, xp_s, 150.0, z_cs, R_PIN_Y, custom_shape="m4_drivetrain")

    for sx in (-1, 1):
        for xb in (110.0, 130.0):
            model.place_ldu("32316", DBG,   sx * xb, 140.0, -10.0, R_BEAM_Z_HY, custom_shape="m4_drivetrain")
            model.place_ldu("2780",  BLACK, sx * xb, 150.0, -50.0, R_PIN_Y,     custom_shape="m4_drivetrain")
            model.place_ldu("2780",  BLACK, sx * xb, 150.0,  30.0, R_PIN_Y,     custom_shape="m4_drivetrain")
        model.place_ldu("6536",  BLACK, sx * 110.0, Y_TILT, Z_ROOT_PIV, R_6536_XY, custom_shape="m4_drivetrain")
        model.place_ldu("2780",  BLACK, sx * 110.0, 150.0,  -30.0,      R_PIN_Y,   custom_shape="m4_drivetrain")
        model.place_ldu("32316", LBG,   sx * 130.0, 120.0, -10.0, R_BEAM_X_HY, custom_shape="m4_drivetrain")
        model.place_ldu("2780",  BLACK, sx * 110.0, 130.0, -10.0, R_PIN_Y,     custom_shape="m4_drivetrain")
        model.place_ldu("2780",  BLACK, sx * 130.0, 130.0, -10.0, R_PIN_Y,     custom_shape="m4_drivetrain")

    model.place_ldu("3707",  BLACK,   0.0, Y_TILT, Z_ROOT_PIV, R_PIN_X,  custom_shape="m4_drivetrain")
    for sx in (-1, 1):
        model.place_ldu("6538b", BLACK, sx *  80.0, Y_TILT, Z_ROOT_PIV, R_GEAR_X, custom_shape="m4_drivetrain")
        model.place_ldu("3705",  BLACK, sx * 120.0, Y_TILT, Z_ROOT_PIV, R_PIN_X,  custom_shape="m4_drivetrain")
    model.place_ldu("32270", YELLOW, 20.0, Y_TILT, Z_ROOT_PIV,        R_GEAR_X, custom_shape="m4_drivetrain")
    model.place_ldu("32270", YELLOW,  0.0, Y_TILT, Z_ROOT_PIV + 20.0, R_GEAR_Z, custom_shape="m4_drivetrain")
    model.place_ldu("3705",  BLACK,   0.0, 120.0, 70.0, R_PIN_Z,  custom_shape="m4_drivetrain")
    model.place_ldu("3648b", LBG,     0.0, 120.0, 70.0, R_GEAR_Z, custom_shape="m4_drivetrain")
    model.place_ldu("10928", DBG,     0.0, 160.0, 70.0, R_GEAR_Z, custom_shape="m4_drivetrain")
    model.place_ldu("3705",  BLACK,   0.0, 160.0, 50.0, R_PIN_Z,  custom_shape="m4_drivetrain")

    # Centerbox Upper Deck @ p=59 (Y=+170..+178) with CLEAN TWIN-LEVER QUADRANT SLOTS (X=-120..-20 & +20..+120, Z=+100..+260)!
    _fill_rect_orth(model, -180.0, -160.0, -100.0, 160.0, y_plate(59), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  160.0,  180.0, -100.0, 160.0, y_plate(59), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -160.0, -120.0, -120.0, 160.0, y_plate(59), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  120.0,  160.0, -120.0, 160.0, y_plate(59), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -120.0,  -20.0, -120.0, 100.0, y_plate(59), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model,   40.0,  120.0, -120.0, 100.0, y_plate(59), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model,  -20.0,   40.0, -120.0, -40.0, y_plate(59), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,   20.0,   40.0,   80.0, 100.0, y_plate(59), COL_UPPER, False, "m4_centerbox", z_strips=True)
    # Sleek Center Divider Spine Bridge (X=-20..+20, Z=+80..+260, p=59..61 flush with +1 plate overlapping fairing cap!)
    _ps(model, "3034",  COL_UPPER,   0.0, y_plate(59), 160.0, N_UP, N_PX, "m4_centerbox")  # 2x8 plate: X=-20..+20, Z=+80..+240
    _ps(model, "3023",  COL_UPPER,   0.0, y_plate(59), 250.0, N_UP, N_PZ, "m4_centerbox")  # 1x2 plate: X=-20..+20, Z=+240..+260
    _ps(model, "3666",  COL_UPPER,   0.0, y_plate(60),  90.0, N_UP, N_PZ, "m4_centerbox")  # 1x6 plate: X=-60..+60, Z=+80..+100
    _ps(model, "3795",  COL_UPPER,   0.0, y_plate(60), 160.0, N_UP, N_PX, "m4_centerbox")  # 2x6 plate: X=-20..+20, Z=+100..+220
    _ps(model, "6636",  COL_UPPER,   0.0, y_plate(61),  90.0, N_UP, N_PZ, "m4_top_skin")   # 1x6 tile:  X=-60..+60, Z=+80..+100 (+194!)
    _ps(model, "69729", COL_UPPER,   0.0, y_plate(61), 160.0, N_UP, N_PX, "m4_top_skin")   # 2x6 tile:  Z=+100..+220 (flush +194!)
    _ps(model, "11477", COL_UPPER, -10.0, y_plate(60), 240.0, N_UP, N_NZ, "m4_centerbox")  # slopes +194 -> +183 cleanly onto aft turtleback!
    _ps(model, "11477", COL_UPPER,  10.0, y_plate(60), 240.0, N_UP, N_NZ, "m4_centerbox")

    # M4 v7 OVERLAPPING DORSAL FAIRING CAP (p=60 anchor plates + p=61 cantilevered tiles X=±140..±220 -> 0% Wing-Root Sweep Wedge Gap!)
    # Smooth curved forward transition (Z=-120..-80, X=-140..+140, p=60: Y=+178..+194 flush with p=61 cap!)
    _ps(model, "88930", COL_UPPER,  -40.0, y_plate(60), -100.0, N_UP, N_PZ, "m4_centerbox")
    _ps(model, "88930", COL_UPPER,   40.0, y_plate(60), -100.0, N_UP, N_PZ, "m4_centerbox")
    for sx in (-1, 1):
        _ps(model, "15068", COL_UPPER, 100.0 * sx, y_plate(60), -100.0, N_UP, N_PZ, "m4_centerbox")
        _ps(model, "11477", COL_UPPER, 130.0 * sx, y_plate(60), -100.0, N_UP, N_PZ, "m4_centerbox")
    # Structural p=60 anchor deck underneath p=61 cap (strictly within centerbox X=-180..+180 -> 0 collision with swept wing!)
    _fill_rect_orth(model, -180.0, -140.0, -100.0, 160.0, y_plate(60), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  140.0,  180.0, -100.0, 160.0, y_plate(60), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -140.0,  140.0,  -80.0,  80.0, y_plate(60), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model, -140.0,  -60.0,   80.0, 100.0, y_plate(60), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model,   60.0,  140.0,   80.0, 100.0, y_plate(60), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model, -140.0, -120.0,  100.0, 160.0, y_plate(60), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  120.0,  140.0,  100.0, 160.0, y_plate(60), COL_UPPER, False, "m4_centerbox", z_strips=True)
    # Glass-smooth Centerbox Roof Macro-Tiles @ p=61 (Y=+186..+194) + Cantilevered Wing-Root Overhang (X=±140..±220, Z=-120..+160)!
    _fill_tiles_orth(model, -140.0,  140.0,  -80.0,   80.0, y_plate(61), COL_UPPER, "m4_top_skin")
    _fill_tiles_orth(model, -140.0,  -60.0,   80.0,  100.0, y_plate(61), COL_UPPER, "m4_top_skin")
    _fill_tiles_orth(model,   60.0,  140.0,   80.0,  100.0, y_plate(61), COL_UPPER, "m4_top_skin")
    _fill_tiles_orth(model, -140.0, -120.0,  100.0,  160.0, y_plate(61), COL_UPPER, "m4_top_skin")
    _fill_tiles_orth(model,  120.0,  140.0,  100.0,  160.0, y_plate(61), COL_UPPER, "m4_top_skin")
    for sx in (-1, 1):
        # 7x monolithic 2x4 tiles (87079) spanning X=±140..±220 (2 studs gripped on centerbox p=60 + 2 studs overhanging swept wing root!)
        # Glides flush atop the swept wing's 100% studless Y=+186.0 tiles -> 100% eliminates the -5.89 deg triangular sweep gap!
        for zc_ov in (-100.0, -60.0, -20.0, 20.0, 60.0, 100.0, 140.0):
            _ps(model, "87079", COL_UPPER, 180.0 * sx, y_plate(61), zc_ov, N_UP, N_PZ, "m4_top_skin")

    # =========================================================================
    # M4 v6 STREAMLINED AFT TURTLEBACK (Z=+260..+380) & OUTER CHEEKS (X=±120..±180)
    # =========================================================================
    _fill_rect_orth(model,  -80.0,   80.0, 260.0, 320.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
    _fill_rect_orth(model,  -80.0,   80.0, 260.0, 320.0, y_plate(54), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model,  -80.0,   80.0, 320.0, 380.0, y_plate(53), COL_UPPER, False, "m4_centerbox", z_strips=True)
    _fill_rect_orth(model, -100.0,  100.0, 320.0, 340.0, y_plate(54), COL_UPPER, False, "m4_centerbox", z_strips=False)
    _fill_rect_orth(model,  -80.0,   80.0, 260.0, 340.0, y_plate(55), COL_UPPER, False, "m4_centerbox", z_strips=False)
    for xc_t2 in (-60.0, -20.0, 20.0, 60.0):
        _ps(model, "93606", COL_UPPER, xc_t2, y_plate(56), 300.0, N_UP, N_NZ, "m4_centerbox")

    _ps(model, "88930", COL_UPPER, -40.0, y_plate(54), 360.0, N_UP, N_NZ, "m4_centerbox")
    _ps(model, "88930", COL_UPPER,  40.0, y_plate(54), 360.0, N_UP, N_NZ, "m4_centerbox")

    for sx in (-1, 1):
        x120_0, x120_1 = ( 80.0, 120.0) if sx > 0 else (-120.0,  -80.0)
        x140_0, x140_1 = (120.0, 140.0) if sx > 0 else (-140.0, -120.0)
        x160_0, x160_1 = (120.0, 160.0) if sx > 0 else (-160.0, -120.0)
        x140b_0, x140b_1 = (140.0, 160.0) if sx > 0 else (-160.0, -140.0)
        x180_0, x180_1 = (160.0, 180.0) if sx > 0 else (-180.0, -160.0)

        _fill_rect_orth(model, x120_0, x120_1, 260.0, 320.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x120_0, x120_1, 260.0, 320.0, y_plate(54), COL_UPPER, False, "m4_centerbox", z_strips=True)
        _ps(model, "24309", COL_UPPER, 100.0 * sx, y_plate(55), 290.0, N_UP, N_NZ, "m4_centerbox")
        _ps(model, "11477", COL_UPPER,  90.0 * sx, y_plate(54), 340.0, N_UP, N_NZ, "m4_centerbox")

        _fill_rect_orth(model, x140b_0, x140b_1, 160.0, 240.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=True)
        _fill_rect_orth(model, x140b_0, x140b_1, 180.0, 240.0, y_plate(54), COL_UPPER, True,  "m4_centerbox", z_strips=True)  # Z=160..180 open for 61903 U-joint!
        _fill_rect_orth(model, x140_0,  x140_1,  200.0, 240.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=True)
        _fill_rect_orth(model, x140_0,  x140_1,  200.0, 240.0, y_plate(54), COL_UPPER, True,  "m4_centerbox", z_strips=True)
        _ps(model, "93606", COL_UPPER, 140.0 * sx, y_plate(57), 200.0, N_UP, N_NZ, "m4_centerbox")
        _fill_rect_orth(model, x160_0, x160_1, 240.0, 280.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _fill_rect_orth(model, x140_0, x140_1, 280.0, 300.0, y_plate(51), COL_UPPER, True,  "m4_centerbox", z_strips=False)
        _ps(model, "50950", COL_UPPER, 130.0 * sx, y_plate(54), 270.0, N_UP, N_NZ, "m4_centerbox")
        _ps(model, "3024",  COL_UPPER, 150.0 * sx, y_plate(54), 250.0, N_UP, N_NZ, "m4_centerbox")
        _ps(model, "11477", COL_UPPER, 150.0 * sx, y_plate(54), 260.0, N_UP, N_NZ, "m4_centerbox")
        _ps(model, "3069b", COL_UPPER, 150.0 * sx, y_plate(51), 300.0, N_UP, N_PX, "m4_centerbox")
        _ps(model, "3070b", COL_UPPER, 130.0 * sx, y_plate(51), 310.0, N_UP, N_PZ, "m4_centerbox")

        _ps(model, "3010", COL_UPPER, 170.0 * sx, y_plate(51), 200.0, N_UP, N_PX, "m4_centerbox")  # monolithic 1x4 Z=160..240!
        _fill_rect_orth(model, x180_0, x180_1, 180.0, 220.0, y_plate(54), COL_UPPER, True,  "m4_centerbox", z_strips=True)  # Z=160..180 open for 61903 U-joint!
        _ps(model, "50950", COL_UPPER, 170.0 * sx, y_plate(57), 190.0, N_UP, N_NZ, "m4_centerbox")
        _ps(model, "54200", COL_UPPER, 170.0 * sx, y_plate(54), 230.0, N_UP, N_NZ, "m4_centerbox")

    # =========================================================================
    # 2. LEFT (-X) & RIGHT (+X) SWEPT-FORWARD AIRFOIL SEMI-WINGS + LIVE F1 FLAPERONS
    # =========================================================================
    hinge_rib_pairs = ((60.0, 40.0), (240.0, 260.0), (480.0, 500.0), (540.0, 560.0))
    rib_notches = [(u_32 - 10.0, u_32 + 10.0) for _, u_32 in hinge_rib_pairs]

    for side in (-1, 1):
        sw = SweptWingFrame(side)
        deg = deg_left if side < 0 else deg_right
        col_lever = RED if side < 0 else YELLOW  # SX (-X) = RED, DX (+X) = YELLOW!
        rf = RotatingFlaperonFrame(side, deg)

        tag_sp = "m4_wing_spars"
        tag_sh = "m4_wing_shell"
        tag_tp = "m4_top_skin"
        tag_ic = "m4_drivetrain"
        tag_fl = "m4_flaperons"

        # A) Internal Twin-Spar Load-Bearing Wingbox (Y=+140..+160)
        sw.place_ldu(model, "2780",  BLACK,   0.0, 130.0,  0.0, R_PIN_Y,     tag_sp)
        sw.place_ldu(model, "32524", DBG,    60.0, 140.0,  0.0, R_BEAM_X_HY, tag_sp)
        sw.place_ldu(model, "32524", LBG,   100.0, 120.0,  0.0, R_BEAM_Z_HY, tag_sp)
        sw.place_ldu(model, "2780",  BLACK, 100.0, 130.0,  0.0, R_PIN_Y,     tag_sp)
        for w_sp in (-60.0, 60.0):
            sw.place_ldu(model, "32523", DBG,   100.0, 140.0, w_sp, R_BEAM_X_HY, tag_sp)
            sw.place_ldu(model, "2780",  BLACK, 100.0, 130.0, w_sp, R_PIN_Y,     tag_sp)
            sw.place_ldu(model, "2780",  BLACK,  80.0, 150.0, w_sp, R_PIN_Y,     tag_sp)
            sw.place_ldu(model, "2780",  BLACK, 120.0, 150.0, w_sp, R_PIN_Y,     tag_sp)

        for w_sp in (-60.0, 60.0):
            sw.place_ldu(model, "32278", DBG, 180.0, 160.0, w_sp, R_BEAM_X_HY, tag_sp)
            sw.place_ldu(model, "32278", DBG, 480.0, 160.0, w_sp, R_BEAM_X_HY, tag_sp)
            sw.place_ldu(model, "32316", DBG, 680.0, 160.0, w_sp, R_BEAM_X_HY, tag_sp)
            for u_sp, u_ps in ((320.0, (280.0, 320.0, 340.0, 360.0)), (620.0, (580.0, 620.0, 640.0, 660.0))):
                sw.place_ldu(model, "32316", LBG, u_sp, 140.0, w_sp, R_BEAM_X_HY, tag_sp)
                for up in u_ps:
                    sw.place_ldu(model, "2780", BLACK, up, 150.0, w_sp, R_PIN_Y, tag_sp)
            u42_list = (60.0, 140.0, 180.0, 240.0, 260.0, 300.0) if w_sp < 0 else (140.0, 180.0, 260.0, 300.0)
            for u_42 in u42_list:
                sw.place_ldu(model, "4274", LBG, u_42, 170.0, w_sp, R_4274_UP, tag_sp)

        for u_rib in (200.0, 440.0, 520.0):
            sw.place_ldu(model, "32524", LBG,   u_rib, 140.0,   0.0, R_BEAM_Z_HY, tag_sp)
            sw.place_ldu(model, "2780",  BLACK, u_rib, 150.0, -60.0, R_PIN_Y,     tag_sp)
            sw.place_ldu(model, "2780",  BLACK, u_rib, 150.0,  60.0, R_PIN_Y,     tag_sp)

        sw.place_ldu(model, "32524", LBG,   700.0, 120.0,   0.0, R_BEAM_Z_HY, tag_sp)
        sw.place_ldu(model, "32316", DBG,   740.0, 140.0,   0.0, R_BEAM_X_HY, tag_sp)
        sw.place_ldu(model, "2780",  BLACK, 700.0, 130.0,   0.0, R_PIN_Y,     tag_sp)
        for w_sp in (-60.0, 60.0):
            sw.place_ldu(model, "32523", DBG,   700.0, 140.0, w_sp, R_BEAM_X_HY, tag_sp)
            sw.place_ldu(model, "2780",  BLACK, 700.0, 130.0, w_sp, R_PIN_Y,     tag_sp)
            sw.place_ldu(model, "2780",  BLACK, 680.0, 150.0, w_sp, R_PIN_Y,     tag_sp)
            sw.place_ldu(model, "2780",  BLACK, 720.0, 150.0, w_sp, R_PIN_Y,     tag_sp)

        # B) Full-Span Swept ICDS Cross-Shaft (w = 0.0, Y = +160.0, u = 0..780)
        sw.place_ldu(model, "61903", LBG,     0.0, Y_TILT, 0.0, R_UJ_X,   tag_ic)
        sw.place_ldu(model, "3708",  BLACK, 140.0, Y_TILT, 0.0, R_PIN_X,  tag_ic)
        sw.place_ldu(model, "6538b", BLACK, 260.0, Y_TILT, 0.0, R_GEAR_X, tag_ic)
        sw.place_ldu(model, "3708",  BLACK, 380.0, Y_TILT, 0.0, R_PIN_X,  tag_ic)
        sw.place_ldu(model, "6538b", BLACK, 500.0, Y_TILT, 0.0, R_GEAR_X, tag_ic)
        sw.place_ldu(model, "3708",  BLACK, 620.0, Y_TILT, 0.0, R_PIN_X,  tag_ic)
        sw.place_ldu(model, "61903", LBG,   760.0, Y_TILT, 0.0, R_UJ_X,   tag_ic)

        # C) Wingtip Stationary 64179 Bulkhead + 18939 60T Turntable Base + 4716 Worm Drive
        R_TT = orient_axes((0.0, 0.0, 1.0), (-float(side), 0.0, 0.0), (0.0, -float(side), 0.0))
        model.place_ldu("64179", BLACK, side * X_STAT_F, Y_TILT, Z_TILT, R_FRAME_X, custom_shape="m4_wingtip_tt")
        model.place_ldu("18939", LBG,   side * X_TT,     Y_TILT, Z_TILT, R_TT,      custom_shape="m4_wingtip_tt")
        for dy_p in (-20.0, 0.0, 20.0):
            for dz_p in (-50.0, 50.0):
                model.place_ldu("2780", BLACK, side * X_STAT_F, Y_TILT + dy_p, Z_TILT + dz_p, R_PIN_Z, custom_shape="m4_wingtip_tt")
        for dz_c in (-40.0, 40.0):
            model.place_ldu("32523", DBG,   side * X_TIP_PIV, 100.0, Z_TILT + dz_c, R_BEAM_X_HY, custom_shape="m4_wingtip_tt")
            model.place_ldu("2780",  BLACK, side * X_STAT_F,  110.0, Z_TILT + dz_c, R_PIN_Y,     custom_shape="m4_wingtip_tt")
            model.place_ldu("2780",  BLACK, side * X_TIP_PIV, 110.0, Z_TILT + dz_c, R_PIN_Y,     custom_shape="m4_wingtip_tt")
        model.place_ldu("32316", DBG,   side * X_TIP_PIV, 120.0, Z_TILT, R_BEAM_Z_HY, custom_shape="m4_wingtip_tt")
        model.place_ldu("2780",  BLACK, side * X_TIP_PIV, 130.0, Z_TILT, R_PIN_Y,     custom_shape="m4_wingtip_tt")
        model.place_ldu("32525", DBG,   side * X_STAT_F, 220.0,  -50.0, R_BEAM_Z_HY, custom_shape="m4_wingtip_tt")
        model.place_ldu("2780",  BLACK, side * X_STAT_F, 210.0, -130.0, R_PIN_Y,     custom_shape="m4_wingtip_tt")
        model.place_ldu("2780",  BLACK, side * X_STAT_F, 210.0,  -50.0, R_PIN_Y,     custom_shape="m4_wingtip_tt")
        model.place_ldu("3706",  BLACK, side * X_STAT_F, 160.0,   10.0, R_PIN_Y,     custom_shape="m4_wingtip_tt")
        model.place_ldu("4716",  BLACK, side * X_STAT_F, 160.0,   10.0, R_GEAR_Y,    custom_shape="m4_wingtip_tt")

        # D) INTEGRATED F1 MANUAL FLAPERON MECHANISM (Lever, 4-Bar Damper, 61903 U-Joint, 4 Hinge Ribs & 2 Live Blades!)
        for u_48, u_32 in hinge_rib_pairs:
            u_pin = 0.5 * (u_48 + u_32)
            sw.place_ldu(model, "48989", LBG,   u_48,  Y_FLAP,  60.0, R_48989_HY_W, tag_fl)
            sw.place_ldu(model, "2780",  BLACK, u_48,  150.0,   60.0, R_PIN_Y,      tag_fl)
            sw.place_ldu(model, "32524", LBG,   u_32,  Y_FLAP, 100.0, R_BEAM_Z_HX,  tag_fl)
            sw.place_ldu(model, "2780",  BLACK, u_pin, Y_FLAP,  40.0, R_PIN_X,      tag_fl)
            sw.place_ldu(model, "2780",  BLACK, u_pin, Y_FLAP,  80.0, R_PIN_X,      tag_fl)

        R_LEV_ROT = rot_x_ldraw(deg)
        model.place_ldu("32073",  BLACK,  side * 110.0, Y_FLAP, Z_LEVER, mat_mul(R_LEV_ROT, R_PIN_X),  custom_shape=tag_fl)
        model.place_ldu("32123b", YELLOW, side * 135.0, Y_FLAP, Z_LEVER, mat_mul(R_LEV_ROT, R_GEAR_X), custom_shape=tag_fl)
        model.place_ldu("32140", col_lever, side * 80.0, Y_FLAP, Z_LEVER, mat_mul(R_LEV_ROT, R_32140_LEVER_0), custom_shape=tag_fl)
        dy_20,  dz_20  = rotate_point_about_x( 20.0,   0.0, deg)
        dy_60a, dz_60a = rotate_point_about_x( 60.0,   0.0, deg)
        dy_60f, dz_60f = rotate_point_about_x( 60.0, -20.0, deg)
        dy_top, dz_top = rotate_point_about_x(120.0, -20.0, deg)
        model.place_ldu("32140", col_lever, side * 60.0, Y_FLAP + dy_top, Z_LEVER + dz_top, mat_mul(R_LEV_ROT, R_32140_UPPER_0), custom_shape=tag_fl)
        model.place_ldu("2780",  BLACK,     side * 70.0, Y_FLAP + dy_60a, Z_LEVER + dz_60a, mat_mul(R_LEV_ROT, R_PIN_X),         custom_shape=tag_fl)
        model.place_ldu("2780",  BLACK,     side * 70.0, Y_FLAP + dy_60f, Z_LEVER + dz_60f, mat_mul(R_LEV_ROT, R_PIN_X),         custom_shape=tag_fl)
        R_KNOB_S = R_KNOB_PX if side > 0 else R_KNOB_NX
        model.place_ldu("32062", BLACK,     side * 50.0, Y_FLAP + dy_top, Z_LEVER + dz_top, mat_mul(R_LEV_ROT, R_PIN_X),         custom_shape=tag_fl)
        model.place_ldu("32474", BLACK,     side * 36.0, Y_FLAP + dy_top, Z_LEVER + dz_top, mat_mul(R_LEV_ROT, R_KNOB_S),        custom_shape=tag_fl)
        model.place_ldu("32523", BLACK, side *  80.0, Y_FLAP + dy_20, 210.0 + dz_20, mat_mul(R_LEV_ROT, R_BEAM_UP_HX), custom_shape=tag_fl)
        model.place_ldu("2780",  BLACK, side *  70.0, Y_FLAP,         210.0,         R_PIN_X,                          custom_shape=tag_fl)
        model.place_ldu("32316", LBG,   side * 100.0, Y_FLAP + dy_20, 190.0 + dz_20, R_BEAM_Z_HX,                      custom_shape=tag_fl)
        model.place_ldu("2780",  BLACK, side *  90.0, Y_FLAP + dy_20, Z_LEVER + dz_20, R_PIN_X,                        custom_shape=tag_fl)
        model.place_ldu("2780",  BLACK, side *  90.0, Y_FLAP + dy_20, 210.0   + dz_20, R_PIN_X,                        custom_shape=tag_fl)

        model.place_ldu("61903", LBG, side * X_UJ_FLAP, Y_FLAP, Z_LEVER, mat_mul(R_LEV_ROT, R_UJ_X), custom_shape=tag_fl)
        rf.place_ldu(model, "3707",  BLACK,  90.0, 0.0, 0.0, R_PIN_X,  tag_fl)
        rf.place_ldu(model, "6538b", BLACK, 170.0, 0.0, 0.0, R_GEAR_X, tag_fl)
        rf.place_ldu(model, "3708",  BLACK, 290.0, 0.0, 0.0, R_PIN_X,  tag_fl)
        rf.place_ldu(model, "6538b", BLACK, 410.0, 0.0, 0.0, R_GEAR_X, tag_fl)
        rf.place_ldu(model, "3708",  BLACK, 530.0, 0.0, 0.0, R_PIN_X,  tag_fl)
        rf.place_ldu(model, "3713",  LBG,   640.0, 0.0, 0.0, R_GEAR_X, tag_fl)

        R_4274_VY = pin4274_orient(rf.e_vy)
        # M4 v7 TIGHT REALISTIC 2-SEGMENT V-22 FLAPERONS (u=90..650 bay = 560 LDU):
        #   - Root gap:   6.0 LDU (2.4 mm) [u=90..96]
        #   - Inboard:   13 studs (260 LDU) [u=96..356], 3 ribs @ 126, 206, 306 (4274 @ 146, 226, 326)
        #   - Split gap:  8.0 LDU (3.2 mm) [u=356..364] (down 5x from 40 LDU / 16 mm!)
        #   - Outboard:  14 studs (280 LDU) [u=364..644], 3 ribs @ 374, 454, 594 (4274 @ 394, 474, 614)
        #   - Tip gap:    6.0 LDU (2.4 mm) [u=644..650]
        flap_panels = [
            # Inboard 13 studs (96..356): 3030 (4x10, 96..296) + 3020 (4x2 along vw, 296..336) + 3710 (4x1 along vw, 336..356)
            (96.0,  356.0, (126.0, 206.0, 306.0), (
                (96.0,  296.0, "3030", "aft"),
                (296.0, 336.0, "3020", "fwd_w"),
                (336.0, 356.0, "3710", "fwd_w"),
            )),
            # Outboard 14 studs (364..644): 3032 (4x6, 364..484) + 3035 (4x8, 484..644) — seam @ 484 locked by 88930 (444..524)!
            (364.0, 644.0, (374.0, 454.0, 594.0), (
                (364.0, 484.0, "3032", "aft"),
                (484.0, 644.0, "3035", "aft"),
            )),
        ]
        for u0_p, u1_p, ribs_u, backing_segs in flap_panels:
            for ur in ribs_u:
                rf.place_ldu(model, "32140", col_lever, ur,        0.0,  0.0, R_32140_FLAP_0, tag_fl)
                rf.place_ldu(model, "48989", LBG,       ur + 20.0, 0.0, 40.0, R_48989_HY_W,   tag_fl)
                rf.place_ldu(model, "2780",  BLACK,     ur + 10.0, 0.0, 20.0, R_PIN_X,        tag_fl)
                rf.place_ldu(model, "2780",  BLACK,     ur + 10.0, 0.0, 60.0, R_PIN_X,        tag_fl)
                wx4, wy4, wz4 = rf.world_pt(ur + 20.0, 10.0, 40.0)
                model.place_ldu("4274", LBG, wx4, wy4, wz4, R_4274_VY, custom_shape=tag_fl)
            for ua, ub, pk_pl, orient_m in backing_segs:
                u_mid = 0.5 * (ua + ub)
                if orient_m == "fwd_w":
                    # 4-stud length along vw (+10..+90) -> z_high along e_u!
                    wxp, wyp, wzp = rf.world_pt(u_mid, 10.0, 50.0)
                    place_sys_on_face(model, pk_pl, COL_UPPER, wxp, wyp, wzp, rf.e_vy, rf.e_u, custom_shape=tag_fl)
                else:
                    rf.place_sys(model, pk_pl, COL_UPPER, u_mid, 10.0, 50.0, "aft", tag_fl)
            u_cur = u0_p
            while u_cur < u1_p - 0.1:
                rem = u1_p - u_cur
                if rem >= 80.0 - 0.1:
                    rf.place_sys(model, "88930", COL_UPPER, u_cur + 40.0, 18.0, 30.0, "fwd", tag_fl)
                    u_cur += 80.0
                elif rem >= 40.0 - 0.1:
                    rf.place_sys(model, "15068", COL_UPPER, u_cur + 20.0, 18.0, 30.0, "fwd", tag_fl)
                    u_cur += 40.0
                else:
                    rf.place_sys(model, "11477", COL_UPPER, u_cur + 10.0, 18.0, 30.0, "fwd", tag_fl)
                    u_cur += 20.0
            u_cur = u0_p
            while u_cur < u1_p - 0.1:
                rem = u1_p - u_cur
                if rem >= 120.0 - 0.1 and (rem - 120.0 < 0.1 or rem - 120.0 >= 40.0 - 0.1):
                    rf.place_sys(model, "69729", COL_UPPER, u_cur + 60.0, 18.0, 70.0, "aft", tag_fl)
                    u_cur += 120.0
                elif rem >= 80.0 - 0.1:
                    rf.place_sys(model, "87079", COL_UPPER, u_cur + 40.0, 18.0, 70.0, "aft", tag_fl)
                    u_cur += 80.0
                elif rem >= 60.0 - 0.1:
                    rf.place_sys(model, "26603", COL_UPPER, u_cur + 30.0, 18.0, 70.0, "aft", tag_fl)
                    u_cur += 60.0
                else:
                    rf.place_sys(model, "3068b", COL_UPPER, u_cur + 20.0, 18.0, 70.0, "aft", tag_fl)
                    u_cur += 40.0

        # E) Method D Glass-Smooth Fixed Swept Airfoil Shell (w = -150..+150 + flush cantilevered cove lip w=+150..+170!)
        zones = [
            ( 30.0, 350.0, 50, 59),  # Zone 1 Root: Y = +98..+186
            (350.0, 530.0, 51, 60),  # Zone 2 Mid:  Y = +106..+194
            (530.0, 770.0, 52, 61),  # Zone 3 Tip:  Y = +114..+202
        ]
        for z_idx, (u0, u1, p_lo, p_hi) in enumerate(zones):
            # Clean 12-stud lower skin w=-110..+130 (even 6+6 studs: -110..+10 & +10..+130!) ending flush at rear cove bulkhead w=+130,
            # leaving authentic V-22 open lower flap cove so 32140 flap horns clear across -15..+70 deg!
            u_lo_end = 690.0 if z_idx == 2 else u1
            sw.fill_rect(model, u0, u_lo_end, -110.0,  10.0, y_plate(p_lo), COL_LOWER, False, tag_sh, w_strips=True)
            sw.fill_rect(model, u0, u_lo_end,   10.0, 130.0, y_plate(p_lo), COL_LOWER, False, tag_sh, w_strips=True)
            if z_idx == 2:
                sw.fill_rect(model, 690.0, u1, -110.0, -90.0, y_plate(p_lo), COL_LOWER, False, tag_sh, w_strips=False)
                sw.fill_rect(model, 650.0, u1,  130.0, 210.0, y_plate(p_lo), COL_LOWER, False, tag_sh, w_strips=True)
            # Single w-spanning cross-tie strip on p_lo+1 at u0+20..u0+60 (locks w=-110..+10 <-> +10..+130, clears recessed rear wall w=+110..+130!)
            sw.fill_rect(model, u0 + 20.0, min(u0 + 60.0, u_lo_end), -90.0, 110.0, y_plate(p_lo + 1), COL_LOWER, False, tag_sh, w_strips=True)

            sw.fill_rect(model, u0, u1, -110.0, -90.0, y_plate(p_lo + 1), COL_CORE, False, tag_sh, w_strips=False)
            sw.fill_rect(model, u0, u1, -110.0, -90.0, y_plate(p_lo + 2), COL_CORE, False, tag_sh, w_strips=False)
            # Authentic V-22 recessed flap cove bulkhead at w=+110..+130 (+15.86 LDU clearance to rotating w=+160 torque tube across -15..+70 deg!)
            for p_rw in range(p_lo + 1, p_hi):
                _fill_notched_u_strip(sw, model, u0, u1, 110.0, 130.0, y_plate(p_rw), COL_CORE, rib_notches, tag_sh)

            sw.fill_rect(model, u0, u1, -150.0, -90.0, y_plate(p_lo + 3), COL_LOWER, False, tag_sh, w_strips=True)
            sw.fill_rect(model, u0, u1, -150.0, -90.0, y_plate(p_lo + 4), COL_CORE,  True,  tag_sh, w_strips=False)
            sw.fill_rect(model, u0, u1, -150.0, -90.0, y_plate(p_lo + 7), COL_UPPER, False, tag_sh, w_strips=True)
            u_cur = u0
            while u_cur + 40.0 <= u1 + 0.1:
                sw.place_sys(model, "32803", COL_LOWER, u_cur + 20.0, y_plate(p_lo + 1), -140.0, "aft", tag_sh)
                sw.place_sys(model, "24309", COL_UPPER, u_cur + 20.0, y_plate(p_lo + 8), -120.0, "aft", tag_sh)
                u_cur += 40.0
            if u1 - u_cur >= 20.0 - 0.1:
                sw.place_sys(model, "24201", COL_LOWER, u_cur + 10.0, y_plate(p_lo + 1), -140.0, "aft", tag_sh)
                sw.place_sys(model, "50950", COL_UPPER, u_cur + 10.0, y_plate(p_lo + 8), -120.0, "aft", tag_sh)

            # Monolithic p_hi structural deck spanning w=-90..+150 (12 studs = 3029 4x12!) locking spars directly to cove lip!
            if z_idx == 2:
                sw.fill_rect(model, u0,    650.0, -90.0, 150.0, y_plate(p_hi), COL_UPPER, False, tag_sh, w_strips=True)
                sw.fill_rect(model, 650.0, u1,    -90.0,  90.0, y_plate(p_hi), COL_UPPER, False, tag_sh, w_strips=True)
                sw.fill_rect(model, 650.0, u1,     90.0, 170.0, y_plate(p_hi), COL_UPPER, False, tag_sh, w_strips=True)
            else:
                sw.fill_rect(model, u0, u1, -90.0, 150.0, y_plate(p_hi), COL_UPPER, False, tag_sh, w_strips=True)
            # M4 v7 FLUSH CANTILEVERED UPPER FLAP COVE LIP (w=+130..+170 anchored on w=+130..+150 of p_hi across u=90..650!):
            #   Closes longitudinal gap at Cruise (0 deg, flaperon nose @ w=+170), yet clears -15 deg Roll UP (Y=175.4 < 178.0)!
            if z_idx == 0:
                sw.fill_tiles(model, 30.0,  90.0, -90.0, 150.0, y_plate(p_hi + 1), COL_UPPER, tag_tp)
                sw.fill_tiles(model, 90.0, 350.0, -90.0, 130.0, y_plate(p_hi + 1), COL_UPPER, tag_tp)
                sw.fill_tiles(model, 90.0, 350.0, 130.0, 170.0, y_plate(p_hi + 1), COL_UPPER, tag_tp)
            elif z_idx == 1:
                sw.fill_tiles(model, u0, u1, -90.0, 130.0, y_plate(p_hi + 1), COL_UPPER, tag_tp)
                sw.fill_tiles(model, u0, u1, 130.0, 170.0, y_plate(p_hi + 1), COL_UPPER, tag_tp)
            else:
                sw.fill_tiles(model, 530.0, 650.0, -90.0, 130.0, y_plate(p_hi + 1), COL_UPPER, tag_tp)
                sw.fill_tiles(model, 530.0, 650.0, 130.0, 170.0, y_plate(p_hi + 1), COL_UPPER, tag_tp)
                sw.fill_tiles(model, 650.0, u1,    -90.0, 150.0, y_plate(p_hi + 1), COL_UPPER, tag_tp)

            if z_idx == 2:
                sw.fill_rect(model, 650.0, u1, 150.0, 170.0, y_plate(p_lo + 1), COL_CORE,  False, tag_sh, w_strips=False)
                sw.fill_rect(model, 650.0, u1, 150.0, 170.0, y_plate(p_lo + 2), COL_CORE,  False, tag_sh, w_strips=False)
                sw.fill_rect(model, 650.0, u1, 150.0, 210.0, y_plate(p_lo + 3), COL_LOWER, False, tag_sh, w_strips=True)
                sw.fill_rect(model, 650.0, u1, 210.0, 250.0, y_plate(p_lo + 3), COL_LOWER, False, tag_sh, w_strips=True)
                sw.fill_rect(model, 650.0, u1, 150.0, 230.0, y_plate(p_lo + 4), COL_CORE,  True,  tag_sh, w_strips=False)
                sw.fill_rect(model, 650.0, u1, 150.0, 170.0, y_plate(p_lo + 7), COL_UPPER, False, tag_sh, w_strips=False)
                sw.fill_rect(model, 650.0, u1, 150.0, 170.0, y_plate(p_lo + 8), COL_UPPER, False, tag_sh, w_strips=False)
                u_tip = 650.0
                while u_tip + 40.0 <= u1 + 0.1:
                    sw.place_sys(model, "2412b", COL_DARK,  u_tip + 20.0, y_plate(p_hi + 1), 160.0, "aft", tag_sh)
                    sw.place_sys(model, "24309", COL_UPPER, u_tip + 20.0, y_plate(p_lo + 7), 200.0, "fwd", tag_sh)
                    sw.place_sys(model, "85984", COL_UPPER, u_tip + 20.0, y_plate(p_lo + 4), 240.0, "fwd", tag_sh)
                    u_tip += 40.0

        # Cross-lap bridges locking dihedral Zone 1 <-> Zone 2 (u=350) and Zone 2 <-> Zone 3 (u=530) on w=-90..+110!
        # Strictly below Y=+130 (p_step_lo+1 = 52 @ Y=114..122 and 53 @ Y=122..130), zero collision with Y=130..150 ribs!
        for u_lap, p_step_lo in ((350.0, 51), (530.0, 52)):
            sw.fill_rect(model, u_lap - 20.0, u_lap,        -90.0, 110.0, y_plate(p_step_lo),     COL_LOWER, False, tag_sh, w_strips=True)
            sw.fill_rect(model, u_lap - 20.0, u_lap + 20.0, -90.0, 110.0, y_plate(p_step_lo + 1), COL_LOWER, False, tag_sh, w_strips=False)

        # Inboard Static Root Trailing-Edge Fillet (u=10..90, w=+10..+250; p>=57 Y=+154 -> +5 LDU ABOVE 61903 & torque tube!)
        # Monolithic 6-stud p=50 (w=10..130) cross-lapped u=10..50 directly on p=51 (w=+10..+110) into Zone 1 p=50!
        sw.fill_rect(model, 10.0, 30.0,  10.0, 130.0, y_plate(50), COL_LOWER, False, tag_sh, w_strips=True)
        sw.fill_rect(model, 10.0, 50.0,  10.0, 110.0, y_plate(51), COL_LOWER, False, tag_sh, w_strips=False)  # cross-lap u=30 on p=51!
        sw.fill_rect(model, 10.0, 30.0, 110.0, 130.0, y_plate(51), COL_CORE,  True,  tag_sh, w_strips=False)
        sw.fill_rect(model, 10.0, 30.0, 110.0, 130.0, y_plate(54), COL_CORE,  True,  tag_sh, w_strips=False)
        sw.fill_rect(model, 10.0, 30.0, 110.0, 130.0, y_plate(57), COL_UPPER, False, tag_sh, w_strips=False)
        sw.fill_rect(model, 10.0, 30.0, 110.0, 170.0, y_plate(58), COL_UPPER, False, tag_sh, w_strips=True)
        sw.fill_rect(model, 10.0, 30.0,  10.0, 170.0, y_plate(59), COL_UPPER, False, tag_sh, w_strips=True)
        sw.fill_tiles(model, 10.0, 30.0,  10.0, 150.0, y_plate(60), COL_UPPER, tag_tp)
        # Static root TE shroud u=10..90 over w=+150..+250 (w=150..210 3-stud + w=210..250 2-stud -> ZERO isolated 1-stud strip!)
        sw.fill_rect(model, 10.0, 90.0, 150.0, 210.0, y_plate(57), COL_UPPER, False, tag_sh, w_strips=True)
        sw.fill_rect(model, 10.0, 90.0, 210.0, 250.0, y_plate(57), COL_UPPER, False, tag_sh, w_strips=True)
        sw.fill_rect(model, 30.0, 90.0, 150.0, 170.0, y_plate(58), COL_UPPER, False, tag_sh, w_strips=False)
        sw.fill_rect(model, 30.0, 90.0, 150.0, 170.0, y_plate(59), COL_UPPER, False, tag_sh, w_strips=False)
        for u_rf in (10.0, 50.0):
            sw.place_sys(model, "2412b", COL_DARK,  u_rf + 20.0, y_plate(60), 160.0, "aft", tag_sh)
            sw.place_sys(model, "24309", COL_UPPER, u_rf + 20.0, y_plate(58), 200.0, "fwd", tag_sh)
            sw.place_sys(model, "85984", COL_UPPER, u_rf + 20.0, y_plate(58), 240.0, "fwd", tag_sh)
        # Step 2 V-gap root seal u=-10..+10 across w=+210..+250 (tied solidly to u=10..30 via u-oriented 3023 @ p=56!)
        sw.fill_rect(model, -10.0, 10.0, 210.0, 250.0, y_plate(57), COL_UPPER, False, tag_sh, w_strips=True)
        sw.place_sys(model, "11477", COL_UPPER,  0.0, y_plate(58), 230.0, "fwd", tag_sh)
        sw.place_sys(model, "3023",  COL_UPPER, 10.0, y_plate(56), 220.0, "aft", tag_sh)  # spans u=-10..+30 (w=210..230)!

    return model


def build_m4_wing_clean(deg_left: float = 0.0, deg_right: float = 0.0) -> LDrawModel:
    """Clean refactored builder with integrated F1 Dual-Lever Manual Flaperons."""
    return build_m4_wing(deg_left, deg_right)


def _classify(pp) -> str:
    tag = pp.custom_shape or ""
    if "flaperons" in tag:
        return "m4_dual_lever_manual_flaperons"
    if "drivetrain" in tag:
        return "m4_mwgb_tilt_icds_drivetrain"
    if "wingtip_tt" in tag:
        return "m4_wingtip_60t_turntables"
    if "spars" in tag:
        return "m4_swept_technic_wing_spars"
    if "top_skin" in tag:
        return "m4_removable_upper_wing_skin"
    if "centerbox" in tag:
        return "m4_center_wingbox_fairing"
    return "m4_swept_airfoil_shell"


def main():
    model = build_m4_wing(0.0, 0.0)

    submodel_defs = [
        ("m4_center_wingbox_fairing",    "Center Wingbox, M2 Dorsal Bay Docking Shoes, Fairing & Twin-Lever Quadrant"),
        ("m4_mwgb_tilt_icds_drivetrain", "Center MWGB Bevel Gearbox, Control+ XL Tilt Motor (22172) & ICDS Cross-Shaft"),
        ("m4_swept_technic_wing_spars",  "Left & Right -5.89 deg Forward-Swept Laminated Technic Twin-Spar Wingboxes"),
        ("m4_wingtip_60t_turntables",    "Left & Right Stationary 64179 Bulkheads, 18939 60T Turntable Bases & 4716 Worm Drives"),
        ("m4_dual_lever_manual_flaperons","Integrated F1 Dual RED/YELLOW Levers, 4-Bar Friction Dampers, 61903 U-Joints & Live Split Flaperons"),
        ("m4_swept_airfoil_shell",       "Method D Swept Airfoil Leading Edges, LBG Lower Skins & Root/Tip Static TE"),
        ("m4_removable_upper_wing_skin", "Removable Cutaway Glass-Smooth DBG Macro-Tile Upper Wing Skins"),
    ]

    out_dir = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "v22_osprey",
        "m4_wing",
    )
    os.makedirs(out_dir, exist_ok=True)

    finalize_study(
        study_id="m4_wing",
        model=model,
        out_dir=out_dir,
        prefix="v22_m4_wing",
        submodel_defs=submodel_defs,
        classify_fn=_classify,
        open_exclude_groups={"m4_removable_upper_wing_skin"},
        meta={
            "title": "V-22 Osprey M4 v7 — Overlapping Dorsal Fairing Cap + Tight 2-Segment Flaperons & Flush Cove Lip",
            "scale": "1:17.03",
            "sweep_deg": -round(SWEEP_DEG, 3),
            "x_tt": round(X_TT, 3),
            "x_nac_ctr": round(X_NAC_CTR, 3),
            "y_tilt": Y_TILT,
            "z_tilt": Z_TILT,
            "y_flap": Y_FLAP,
            "w_flap": W_FLAP,
            "z_lever": Z_LEVER,
        },
    )

    print("=== STRICT REAL-JOINT MECHANICAL AUDIT (M4 v7 Cruise 0/0 deg) ===")
    ja = audit_mechanical_joints(model)
    print(f"M4 v7 (0/0) Joint Audit: {ja['largest_component_size']}/{ja['total_parts']} in 1 rigid chain, "
          f"components={ja['num_components']}, floating={len(ja['floating_parts'])}, "
          f"zero_joint={len(ja['zero_joint_parts'])}, panels<2={len(ja['under_constrained_panels'])}")
    if ja["floating_parts"]:
        print("  FLOATING SAMPLE:", ja["floating_parts"][:20])
    if ja["zero_joint_parts"]:
        print("  ZERO_JOINT SAMPLE:", ja["zero_joint_parts"][:20])
    assert ja["num_components"] == 1 and len(ja["floating_parts"]) == 0 and len(ja["zero_joint_parts"]) == 0, \
        "M4 v7 Cruise 0/0 mechanical joint audit failed!"

    # Live 3-Pose Kinematic Deflection Audit for Full Faired M4 v7 Wing!
    for label, dl, dr, fname in (
        ("M4 v7 Differential Roll (SX -15 deg / DX +45 deg)", -15.0, 45.0, "v22_m4_wing_roll.ldr"),
        ("M4 v7 VTOL Hover Flap (SX +70 deg / DX +70 deg)",    70.0, 70.0, "v22_m4_wing_hover.ldr"),
    ):
        mp = build_m4_wing(dl, dr)
        obb = audit_technic_obb_collisions(mp)
        jap = audit_mechanical_joints(mp)
        print(f"=== KINEMATIC POSE AUDIT: {label} ===")
        print(f"  OBB overlaps={len(obb)}, rigid={jap['largest_component_size']}/{jap['total_parts']}, "
              f"comps={jap['num_components']}, floating={len(jap['floating_parts'])}, zero_joint={len(jap['zero_joint_parts'])}")
        for o in obb[:10]:
            print("    OBB:", o)
        mp.export_ldraw(os.path.join(out_dir, fname))
        assert len(obb) == 0, f"{label} has {len(obb)} OBB collisions!"
        assert jap["num_components"] == 1 and len(jap["floating_parts"]) == 0 and len(jap["zero_joint_parts"]) == 0, \
            f"{label} mechanical joint audit failed!"


if __name__ == "__main__":
    main()
