"""
Pure-Python 4-View Orthographic & 3/4 Isometric Renderer for LDraw Viewer JSON.
Renders:
  - Top-Left     : Side Profile
  - Top-Right    : Front View (showing V-chine boat hull & dihedral!)
  - Bottom-Left  : Top Planform
  - Bottom-Right : 3/4 Isometric Hero View
"""

from __future__ import annotations

import json
import math
import struct
import sys
import zlib


def hex_rgb(h: str):
    h = h.lstrip("#")
    return (int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16))


def render_4view(json_path: str, out_png: str):
    data = json.load(open(json_path))
    colors = {int(k): hex_rgb(v["hex"]) for k, v in data["colors"].items()}
    parts = data["parts"]

    xs = [v for p in parts for v in (p[0], p[1])]
    ys = [v for p in parts for v in (p[2], p[3])]
    zs = [v for p in parts for v in (p[4], p[5])]
    cx = 0.5 * (min(xs) + max(xs))
    cy = 0.5 * (min(ys) + max(ys))
    cz = 0.5 * (min(zs) + max(zs))

    W, H = 1200, 900
    img = bytearray([245, 247, 250] * (W * H))

    def draw_view(vx0, vy0, vw, vh, yaw_deg, pitch_deg, scale):
        cyaw, syaw = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
        cpit, spit = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))

        def proj(x, y, z):
            x -= cx; y -= cy; z -= cz
            x1 = x * cyaw - z * syaw
            z1 = x * syaw + z * cyaw
            y2 = y * cpit - z1 * spit
            z2 = y * spit + z1 * cpit
            return (vx0 + vw * 0.5 + x1 * scale, vy0 + vh * 0.5 - y2 * scale, z2)

        lx, ly, lz = 0.45, 0.72, 0.52
        tris = []  # (zavg, p0, p1, p2, rgb, is_trans)

        def emit_tri(v0, v1, v2, rgb, is_trans):
            p0, p1, p2 = proj(*v0), proj(*v1), proj(*v2)
            ax, ay = p1[0] - p0[0], p1[1] - p0[1]
            bx, by = p2[0] - p0[0], p2[1] - p0[1]
            if ax * by - ay * bx >= 0:
                return
            e1 = (v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2])
            e2 = (v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2])
            nx = e1[1] * e2[2] - e1[2] * e2[1]
            ny = e1[2] * e2[0] - e1[0] * e2[2]
            nz = e1[0] * e2[1] - e1[1] * e2[0]
            nlen = math.hypot(nx, ny, nz)
            if nlen < 1e-6:
                return
            nx /= nlen; ny /= nlen; nz /= nlen
            nx1 = nx * cyaw - nz * syaw
            nz1 = nx * syaw + nz * cyaw
            ny2 = ny * cpit - nz1 * spit
            nz2 = ny * spit + nz1 * cpit
            shade = 0.44 + 0.56 * max(0.0, nx1 * lx + ny2 * ly + nz2 * lz)
            c = (min(255, int(rgb[0] * shade)), min(255, int(rgb[1] * shade)), min(255, int(rgb[2] * shade)))
            zavg = (p0[2] + p1[2] + p2[2]) / 3.0
            tris.append((zavg, p0, p1, p2, c, is_trans))

        def emit_quad(v0, v1, v2, v3, rgb, is_trans):
            emit_tri(v0, v1, v2, rgb, is_trans)
            emit_tri(v0, v2, v3, rgb, is_trans)

        for p in parts:
            x0, x1, y0, y1, z0, z1, col, step, shape, hdir = p[:10]
            rgb = colors.get(col, (180, 180, 180))
            is_trans = (col == 47)

            if shape == "cone_fwd":
                xm, ym = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
                rx, ry = 0.5 * (x1 - x0), 0.5 * (y1 - y0)
                tip = (xm, ym, z0)
                base_c = (xm, ym, z1)
                segs = 16
                for i in range(segs):
                    a0 = (i / segs) * math.tau
                    a1 = ((i + 1) / segs) * math.tau
                    q0 = (xm + math.cos(a0) * rx, ym + math.sin(a0) * ry, z1)
                    q1 = (xm + math.cos(a1) * rx, ym + math.sin(a1) * ry, z1)
                    emit_tri(tip, q1, q0, rgb, False)
                    emit_tri(base_c, q0, q1, rgb, False)
                continue

            if len(p) > 10:
                lb, t, r = p[10]
                lx0, lx1, ly0, ly1, lz0, lz1 = lb
                sh = str(shape or "")

                def _xf(vx, vy, vz):
                    return (
                        r[0] * vx + r[1] * vy + r[2] * vz + t[0],
                        -(r[3] * vx + r[4] * vy + r[5] * vz + t[1]),
                        r[6] * vx + r[7] * vy + r[8] * vz + t[2],
                    )

                gear_teeth = None
                for tag_t, nt in (("_8t", 8), ("_12t", 12), ("_16t", 16), ("_20t", 20), ("_24t", 24), ("_40t", 28)):
                    if tag_t in sh:
                        gear_teeth = nt
                        break

                if gear_teeth is not None:
                    r_out = 0.5 * (lx1 - lx0)
                    r_in = r_out * 0.78
                    segs = gear_teeth * 2
                    f_pts = []
                    b_pts = []
                    for k in range(segs):
                        ang = (k * 2.0 * math.pi) / segs
                        rad = r_out if (k % 2 == 0) else r_in
                        cx_l, cy_l = rad * math.cos(ang), rad * math.sin(ang)
                        f_pts.append(_xf(cx_l, cy_l, lz1))
                        b_pts.append(_xf(cx_l, cy_l, lz0))
                    c_f = _xf(0.0, 0.0, lz1)
                    c_b = _xf(0.0, 0.0, lz0)
                    for k in range(segs):
                        k2 = (k + 1) % segs
                        emit_quad(b_pts[k], b_pts[k2], f_pts[k2], f_pts[k], rgb, is_trans)
                        emit_tri(c_f, f_pts[k], f_pts[k2], rgb, is_trans)
                        emit_tri(c_b, b_pts[k2], b_pts[k], rgb, is_trans)
                    continue

                if "spindle_frame" in sh or "backbone" in sh or "mwgb_frame" in sh:
                    # Authentic hollow 64179 (5x7 Open-Center Technic Frame): 4 perimeter rails + open 3x5 center window!
                    def _emit_fr(x0l, x1l, y0l, y1l, z0l, z1l):
                        lv = [
                            (x0l, y0l, z0l), (x1l, y0l, z0l), (x1l, y1l, z0l), (x0l, y1l, z0l),
                            (x0l, y0l, z1l), (x1l, y0l, z1l), (x1l, y1l, z1l), (x0l, y1l, z1l),
                        ]
                        vv = [_xf(vx, vy, vz) for vx, vy, vz in lv]
                        for a, b, ci, d in ((0,1,2,3),(4,7,6,5),(0,3,7,4),(1,5,6,2),(3,2,6,7),(0,4,5,1)):
                            emit_quad(vv[a], vv[b], vv[ci], vv[d], rgb, is_trans)
                    _emit_fr(lx0, lx0 + 20.0, ly0, ly1, lz0, lz1)       # -X rail
                    _emit_fr(lx1 - 20.0, lx1, ly0, ly1, lz0, lz1)       # +X rail
                    _emit_fr(lx0 + 20.0, lx1 - 20.0, ly0, ly1, lz0, lz0 + 20.0)  # -Z rail
                    _emit_fr(lx0 + 20.0, lx1 - 20.0, ly0, ly1, lz1 - 20.0, lz1)  # +Z rail
                    continue

                if "turntable" in sh:
                    # Authentic HOLLOW annular turntable ring (60T or 28T) so ICDS shaft is visibly passing through center!
                    is_60t = "60t" in sh
                    r_out = 0.5 * (lx1 - lx0)
                    r_mid = r_out * (0.90 if is_60t else 0.84)
                    r_hole = r_out * (0.44 if is_60t else 0.38)
                    segs = 40 if is_60t else 28
                    bo, to, bi, ti = [], [], [], []
                    for k in range(segs):
                        ang = (k * 2.0 * math.pi) / segs
                        rad = r_out if (k % 2 == 0) else r_mid
                        ca, sa = math.cos(ang), math.sin(ang)
                        bo.append(_xf(rad * ca, ly0, rad * sa))
                        to.append(_xf(rad * ca, ly1, rad * sa))
                        bi.append(_xf(r_hole * ca, ly0, r_hole * sa))
                        ti.append(_xf(r_hole * ca, ly1, r_hole * sa))
                    for k in range(segs):
                        k2 = (k + 1) % segs
                        emit_quad(bo[k], bo[k2], to[k2], to[k], rgb, is_trans)   # outer toothed wall
                        emit_quad(bi[k2], bi[k], ti[k], ti[k2], rgb, is_trans)   # inner hollow bore wall
                        emit_quad(ti[k], to[k], to[k2], ti[k2], rgb, is_trans)   # top annular face
                        emit_quad(bi[k2], bo[k2], bo[k], bi[k], rgb, is_trans)   # bottom annular face
                    continue

                if "clutch_ring" in sh or "clutch_ext" in sh:
                    # Grooved cylindrical Technic Driving Ring (6539) / Extension (32187) along local Z
                    segs = 12
                    rad = 0.5 * (lx1 - lx0) * 0.92
                    b_pts = [_xf(rad * math.cos(k*2*math.pi/segs), rad * math.sin(k*2*math.pi/segs), lz0) for k in range(segs)]
                    t_pts = [_xf(rad * math.cos(k*2*math.pi/segs), rad * math.sin(k*2*math.pi/segs), lz1) for k in range(segs)]
                    c_b = _xf(0.0, 0.0, lz0); c_t = _xf(0.0, 0.0, lz1)
                    for k in range(segs):
                        k2 = (k + 1) % segs
                        emit_quad(b_pts[k], b_pts[k2], t_pts[k2], t_pts[k], rgb, is_trans)
                        emit_tri(c_t, t_pts[k], t_pts[k2], rgb, is_trans)
                        emit_tri(c_b, b_pts[k2], b_pts[k], rgb, is_trans)
                    continue

                if "rotor_star" in sh:
                    # 3-blade 120-deg star (32125 / 44374): central hub + 3 arms at 0 (+Z), 120, 240 deg
                    def _emit_local_box(x0l, x1l, y0l, y1l, z0l, z1l, ang_deg=0.0):
                        ca, sa = math.cos(math.radians(ang_deg)), math.sin(math.radians(ang_deg))
                        lv = [
                            (x0l, y0l, z0l), (x1l, y0l, z0l), (x1l, y1l, z0l), (x0l, y1l, z0l),
                            (x0l, y0l, z1l), (x1l, y0l, z1l), (x1l, y1l, z1l), (x0l, y1l, z1l),
                        ]
                        vv = [_xf(vx * ca - vz * sa, vy, vx * sa + vz * ca) for vx, vy, vz in lv]
                        for a, b, ci, d in ((0,1,2,3),(4,7,6,5),(0,3,7,4),(1,5,6,2),(3,2,6,7),(0,4,5,1)):
                            emit_quad(vv[a], vv[b], vv[ci], vv[d], rgb, is_trans)
                    for ang_arm in (0.0, 120.0, 240.0):
                        _emit_local_box(-9.0, 9.0, ly0, ly1, -9.0, 49.0, ang_arm)
                    continue

                if "ball_link" in sh:
                    # Slim pushrod shaft with end socket collars along local Z (0..L)
                    def _emit_sub(x0l, x1l, y0l, y1l, z0l, z1l):
                        lv = [
                            (x0l, y0l, z0l), (x1l, y0l, z0l), (x1l, y1l, z0l), (x0l, y1l, z0l),
                            (x0l, y0l, z1l), (x1l, y0l, z1l), (x1l, y1l, z1l), (x0l, y1l, z1l),
                        ]
                        vv = [_xf(vx, vy, vz) for vx, vy, vz in lv]
                        for a, b, ci, d in ((0,1,2,3),(4,7,6,5),(0,3,7,4),(1,5,6,2),(3,2,6,7),(0,4,5,1)):
                            emit_quad(vv[a], vv[b], vv[ci], vv[d], rgb, is_trans)
                    _emit_sub(-3.5, 3.5, -3.5, 3.5, lz0 + 10.0, lz1 - 10.0)
                    _emit_sub(-8.5, 8.5, -5.0, 5.0, lz0, lz0 + 16.0)
                    _emit_sub(-8.5, 8.5, -5.0, 5.0, lz1 - 16.0, lz1)
                    continue

                if "rotor_blade_99012" in sh:
                    # Authentic 99012 Technic Rotor Blade: cylindrical axial socket (Y=+10..+30) + swept airfoil blade (Y=0..-128.6)
                    def _emit_b(x0l, x1l, y0l, y1l, z0l, z1l):
                        lv = [
                            (x0l, y0l, z0l), (x1l, y0l, z0l), (x1l, y1l, z0l), (x0l, y1l, z0l),
                            (x0l, y0l, z1l), (x1l, y0l, z1l), (x1l, y1l, z1l), (x0l, y1l, z1l),
                        ]
                        vv = [_xf(vx, vy, vz) for vx, vy, vz in lv]
                        for a, b, ci, d in ((0,1,2,3),(4,7,6,5),(0,3,7,4),(1,5,6,2),(3,2,6,7),(0,4,5,1)):
                            emit_quad(vv[a], vv[b], vv[ci], vv[d], rgb, is_trans)
                    # Axial root collar + pinhole lug
                    _emit_b(-9.0, 9.0, -6.0, 30.0, -9.0, 9.0)
                    # Swept tapered aerodynamic airfoil along -Y (0 -> -128.6)
                    lv = [
                        (-12.0, -4.0, -3.5), (9.0, -4.0, -3.5), (9.0, -4.0, 3.5), (-12.0, -4.0, 3.5),
                        (-18.5, -128.6, -2.0), (8.0, -128.6, -2.0), (8.0, -128.6, 2.0), (-18.5, -128.6, 2.0),
                    ]
                    vv = [_xf(vx, vy, vz) for vx, vy, vz in lv]
                    for a, b, ci, d in ((0,1,2,3),(4,7,6,5),(0,3,7,4),(1,5,6,2),(3,2,6,7),(0,4,5,1)):
                        emit_quad(vv[a], vv[b], vv[ci], vv[d], rgb, is_trans)
                    continue

                if "rotor_blade" in sh:
                    # Sleek tapered 2x16 aerodynamic rotor blade along -Z (62743: Z=[-300, +20])
                    lv = [
                        (-11.0, ly0, lz1), (11.0, ly0, lz1), (11.0, ly1, lz1), (-11.0, ly1, lz1),
                        (-18.0, ly0, lz0), (18.0, ly0, lz0), (14.0, ly1, lz0), (-14.0, ly1, lz0),
                    ]
                    vv = [_xf(vx, vy, vz) for vx, vy, vz in lv]
                    for a, b, ci, d in ((0,1,2,3),(4,7,6,5),(0,3,7,4),(1,5,6,2),(3,2,6,7),(0,4,5,1)):
                        emit_quad(vv[a], vv[b], vv[ci], vv[d], rgb, is_trans)
                    continue

                if "coll_rack" in sh:
                    # Gear rack 1x4 (3743) with visible gear teeth along local -Y
                    def _emit_r(x0l, x1l, y0l, y1l, z0l, z1l):
                        lv = [
                            (x0l, y0l, z0l), (x1l, y0l, z0l), (x1l, y1l, z0l), (x0l, y1l, z0l),
                            (x0l, y0l, z1l), (x1l, y0l, z1l), (x1l, y1l, z1l), (x0l, y1l, z1l),
                        ]
                        vv = [_xf(vx, vy, vz) for vx, vy, vz in lv]
                        for a, b, ci, d in ((0,1,2,3),(4,7,6,5),(0,3,7,4),(1,5,6,2),(3,2,6,7),(0,4,5,1)):
                            emit_quad(vv[a], vv[b], vv[ci], vv[d], rgb, is_trans)
                    _emit_r(lx0, lx1, 0.0, ly1, lz0, lz1)
                    for tx_i in range(-36, 37, 8):
                        _emit_r(tx_i - 2.2, tx_i + 2.2, ly0, 0.5, lz0 + 1.0, lz1 - 1.0)
                    continue

                if "worm_gear" in sh or "ae1107c" in sh or "gimbal_ball" in sh:
                    # Cylindrical barrel / worm screw along local Z (or Y for 3941 / 53585)
                    is_y_cyl = ("ae1107c" in sh or "gimbal_ball" in sh)
                    segs = 12
                    if is_y_cyl:
                        rad = 0.5 * (lx1 - lx0)
                        b_pts = [_xf(rad * math.cos(k * 2 * math.pi / segs), ly0, rad * math.sin(k * 2 * math.pi / segs)) for k in range(segs)]
                        t_pts = [_xf(rad * math.cos(k * 2 * math.pi / segs), ly1, rad * math.sin(k * 2 * math.pi / segs)) for k in range(segs)]
                        c_b = _xf(0.0, ly0, 0.0); c_t = _xf(0.0, ly1, 0.0)
                    else:
                        rad = 0.5 * (lx1 - lx0)
                        b_pts = [_xf(rad * math.cos(k * 2 * math.pi / segs), rad * math.sin(k * 2 * math.pi / segs), lz0) for k in range(segs)]
                        t_pts = [_xf(rad * math.cos(k * 2 * math.pi / segs), rad * math.sin(k * 2 * math.pi / segs), lz1) for k in range(segs)]
                        c_b = _xf(0.0, 0.0, lz0); c_t = _xf(0.0, 0.0, lz1)
                    for k in range(segs):
                        k2 = (k + 1) % segs
                        emit_quad(b_pts[k], b_pts[k2], t_pts[k2], t_pts[k], rgb, is_trans)
                        emit_tri(c_t, t_pts[k], t_pts[k2], rgb, is_trans)
                        emit_tri(c_b, b_pts[k2], b_pts[k], rgb, is_trans)
                    continue

                local_v = [
                    (lx0, ly0, lz0), (lx1, ly0, lz0), (lx1, ly1, lz0), (lx0, ly1, lz0),
                    (lx0, ly0, lz1), (lx1, ly0, lz1), (lx1, ly1, lz1), (lx0, ly1, lz1),
                ]
                v = [_xf(vx, vy, vz) for vx, vy, vz in local_v]
                faces = [(0, 1, 2, 3), (4, 7, 6, 5), (0, 3, 7, 4), (1, 5, 6, 2), (3, 2, 6, 7), (0, 4, 5, 1)]
                for a, b, c_i, d in faces:
                    emit_quad(v[a], v[b], v[c_i], v[d], rgb, is_trans)
                continue

            eps = 0.55
            if x1 - x0 > 4: x0 += eps; x1 -= eps
            if y1 - y0 > 3: y0 += eps; y1 -= eps
            if z1 - z0 > 4: z0 += eps; z1 -= eps
            v = [
                (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
                (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
            ]
            if shape in ("slope_curved", "slope_45", "slope_cheese", "windscreen"):
                dy = (y1 - y0) * 0.80
                if hdir == "pz":
                    v[2] = (x1, y1 - dy, z0); v[3] = (x0, y1 - dy, z0)
                elif hdir == "nz":
                    v[6] = (x1, y1 - dy, z1); v[7] = (x0, y1 - dy, z1)
                elif hdir == "px":
                    v[3] = (x0, y1 - dy, z0); v[7] = (x0, y1 - dy, z1)
                elif hdir == "nx":
                    v[2] = (x1, y1 - dy, z0); v[6] = (x1, y1 - dy, z1)
            elif shape in ("slope_inv_45", "slope_inv_33", "slope_curved_inv"):
                dy = (y1 - y0) * 0.82
                if hdir == "pz":
                    v[0] = (x0, y0 + dy, z0); v[1] = (x1, y0 + dy, z0)
                elif hdir == "nz":
                    v[4] = (x0, y0 + dy, z1); v[5] = (x1, y0 + dy, z1)
                elif hdir == "px":
                    v[0] = (x0, y0 + dy, z0); v[4] = (x0, y0 + dy, z1)
                elif hdir == "nx":
                    v[1] = (x1, y0 + dy, z0); v[5] = (x1, y0 + dy, z1)

            faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 4, 7, 3), (1, 2, 6, 5), (3, 7, 6, 2), (0, 1, 5, 4)]
            for a, b, c_i, d in faces:
                emit_quad(v[a], v[b], v[c_i], v[d], rgb, is_trans)

        tris.sort(key=lambda q: q[0])

        for _, a, b, c, col_rgb, is_trans in tris:
            minx = max(vx0, int(min(a[0], b[0], c[0])))
            maxx = min(vx0 + vw - 1, int(max(a[0], b[0], c[0])))
            miny = max(vy0, int(min(a[1], b[1], c[1])))
            maxy = min(vy0 + vh - 1, int(max(a[1], b[1], c[1])))
            denom = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
            if abs(denom) < 1e-5:
                continue
            invd = 1.0 / denom
            r, g, bl = col_rgb
            alpha = 0.45 if is_trans else 1.0
            for py in range(miny, maxy + 1):
                row = py * W
                for px in range(minx, maxx + 1):
                    w1 = ((b[1] - c[1]) * (px - c[0]) + (c[0] - b[0]) * (py - c[1])) * invd
                    w2 = ((c[1] - a[1]) * (px - c[0]) + (a[0] - c[0]) * (py - c[1])) * invd
                    w3 = 1.0 - w1 - w2
                    if w1 >= -1e-4 and w2 >= -1e-4 and w3 >= -1e-4:
                        off = (row + px) * 3
                        if alpha < 0.99:
                            img[off] = int(img[off] * (1 - alpha) + r * alpha)
                            img[off + 1] = int(img[off + 1] * (1 - alpha) + g * alpha)
                            img[off + 2] = int(img[off + 2] * (1 - alpha) + bl * alpha)
                        else:
                            img[off] = r; img[off + 1] = g; img[off + 2] = bl

    span_ldu = max(xs) - min(xs)
    height_ldu = max(ys) - min(ys)
    len_ldu = max(zs) - min(zs)
    s_side = min((600 * 0.78) / max(len_ldu, 1.0), (450 * 0.80) / max(height_ldu, 1.0))
    s_front = min((600 * 0.84) / max(span_ldu, 1.0), (450 * 0.80) / max(height_ldu, 1.0))
    s_top = min((600 * 0.78) / max(span_ldu, 1.0), (450 * 0.80) / max(len_ldu, 1.0))
    s_iso = min((600 * 0.76) / max(span_ldu, len_ldu, 1.0), (450 * 0.76) / max(height_ldu, 1.0))

    draw_view(0,   0,   600, 450, yaw_deg=90,  pitch_deg=0,   scale=s_side)   # Side Profile
    draw_view(600, 0,   600, 450, yaw_deg=180, pitch_deg=0,   scale=s_front)  # Front View
    draw_view(0,   450, 600, 450, yaw_deg=0,   pitch_deg=90,  scale=s_top)    # Top Planform
    draw_view(600, 450, 600, 450, yaw_deg=142, pitch_deg=24,  scale=s_iso)    # 3/4 Isometric

    for x in range(W):
        off = (450 * W + x) * 3
        img[off:off + 3] = bytes([200, 205, 212])
    for y in range(H):
        off = (y * W + 600) * 3
        img[off:off + 3] = bytes([200, 205, 212])

    raw = bytearray()
    stride = W * 3
    for y in range(H):
        raw.append(0)
        raw.extend(img[y * stride:(y + 1) * stride])

    def chunk(tag, payload):
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", W, H, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw), 6)
    with open(out_png, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b""))
    print("Rendered 4-view PNG:", out_png)


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print("Usage: python3 render_4view.py <viewer_data.json> <out.png>")
        sys.exit(1)
    render_4view(sys.argv[1], sys.argv[2])
