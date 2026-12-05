"""
Blueprint Overlay Renderer: Composites our 1:20 LEGO Macchi M.33 orthographic renders
directly against the original Macchi M.33 3-view reference drawing
(reference/Macchi_M.33_3-view.jpg) across Side, Front, and Top views + 3/4 Hero view.

Output: 1600 x 1200 high-resolution 4-panel engineering comparison PNG.
"""

from __future__ import annotations

import json
import math
import os
import sys
from PIL import Image, ImageDraw, ImageFont


def hex_rgb(h: str):
    h = h.lstrip("#")
    return (int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16))


def extract_clean_blueprints(ref_jpg: str):
    """
    Isolate the 3 orthographic drawings from reference/Macchi_M.33_3-view.jpg cleanly
    with zero overlap between neighboring views, and return RGBA line-art layers
    (crisp dark-navy technical contour lines on transparent background) plus exact ink bboxes.
    """
    gray = Image.open(ref_jpg).convert("L")
    W, H = gray.size
    px = gray.load()

    def build_rgba(mask_fn, tint=(10, 38, 120)):
        out = Image.new("RGBA", (W, H), (0, 0, 0, 0))
        op = out.load()
        minx, miny, maxx, maxy = W, H, 0, 0
        for y in range(H - 27):  # strip bottom copyright banner
            for x in range(W):
                if not mask_fn(x, y):
                    continue
                v = px[x, y]
                if v < 215:
                    # Crisp alpha ramp for technical lines
                    a = min(255, int((215 - v) * 2.1))
                    op[x, y] = (tint[0], tint[1], tint[2], a)
                    if v < 165:
                        if x < minx: minx = x
                        if x > maxx: maxx = x
                        if y < miny: miny = y
                        if y > maxy: maxy = y
        crop = out.crop((minx, miny, maxx + 1, maxy + 1))
        return crop

    # 1) Front View: x >= 241, y <= 176
    front = build_rgba(lambda x, y: x >= 241 and y <= 176)

    # 2) Side View: x >= 265, y >= 346, excluding bottom-right "Macchi M.33" text (x > 645 and y > 476)
    side = build_rgba(lambda x, y: x >= 265 and y >= 346 and not (x > 645 and y > 476))

    # 3) Top View: left wing/fuselage (x <= 240, y <= 504) + right tail (240 < x <= 452 and 176 < y <= 344)
    top_raw = build_rgba(
        lambda x, y: (x <= 240 and y <= 504) or (240 < x <= 452 and 176 < y <= 344)
    )
    # Rotate Top View 90 deg clockwise so nose (was Left) points UP, matching LEGO Top View!
    top = top_raw.transpose(Image.Transpose.ROTATE_270)

    return {"side": side, "front": front, "top": top}


def render_lego_panel(parts, colors, vw, vh, yaw_deg, pitch_deg, scale, center, bg=(247, 249, 252), opacity_fade=0.88):
    """Render one orthographic or 3/4 view of the LEGO model into an RGB Pillow Image, returning (img, bbox2d)."""
    cx, cy, cz = center
    cyaw, syaw = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cpit, spit = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))

    def proj(x, y, z):
        x -= cx; y -= cy; z -= cz
        x1 = x * cyaw - z * syaw
        z1 = x * syaw + z * cyaw
        y2 = y * cpit - z1 * spit
        z2 = y * spit + z1 * cpit
        return (vw * 0.5 + x1 * scale, vh * 0.5 - y2 * scale, z2)

    lx, ly, lz = 0.45, 0.72, 0.52
    tris = []
    minx, miny, maxx, maxy = vw, vh, 0.0, 0.0

    def update_bounds(p):
        nonlocal minx, miny, maxx, maxy
        if p[0] < minx: minx = p[0]
        if p[0] > maxx: maxx = p[0]
        if p[1] < miny: miny = p[1]
        if p[1] > maxy: maxy = p[1]

    def emit_tri(v0, v1, v2, rgb, is_trans):
        p0, p1, p2 = proj(*v0), proj(*v1), proj(*v2)
        update_bounds(p0); update_bounds(p1); update_bounds(p2)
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
        shade = 0.48 + 0.52 * max(0.0, nx1 * lx + ny2 * ly + nz2 * lz)
        # Lighten slightly toward background on overlay views so dark blueprint lines read razor-sharp!
        r = int((min(255, rgb[0] * shade)) * opacity_fade + bg[0] * (1.0 - opacity_fade))
        g = int((min(255, rgb[1] * shade)) * opacity_fade + bg[1] * (1.0 - opacity_fade))
        b = int((min(255, rgb[2] * shade)) * opacity_fade + bg[2] * (1.0 - opacity_fade))
        zavg = (p0[2] + p1[2] + p2[2]) / 3.0
        tris.append((zavg, p0, p1, p2, (r, g, b), is_trans))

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
            tip = (xm, ym, z0); base_c = (xm, ym, z1)
            segs = 16
            for i in range(segs):
                a0 = (i / segs) * math.tau; a1 = ((i + 1) / segs) * math.tau
                q0 = (xm + math.cos(a0) * rx, ym + math.sin(a0) * ry, z1)
                q1 = (xm + math.cos(a1) * rx, ym + math.sin(a1) * ry, z1)
                emit_tri(tip, q1, q0, rgb, False)
                emit_tri(base_c, q0, q1, rgb, False)
            continue

        if len(p) > 10:
            lb, t, r = p[10]
            lx0, lx1, ly0, ly1, lz0, lz1 = lb
            local_v = [
                (lx0, ly0, lz0), (lx1, ly0, lz0), (lx1, ly1, lz0), (lx0, ly1, lz0),
                (lx0, ly0, lz1), (lx1, ly0, lz1), (lx1, ly1, lz1), (lx0, ly1, lz1),
            ]
            v = []
            for vx, vy, vz in local_v:
                wx = r[0] * vx + r[1] * vy + r[2] * vz + t[0]
                wy = r[3] * vx + r[4] * vy + r[5] * vz + t[1]
                wz = r[6] * vx + r[7] * vy + r[8] * vz + t[2]
                v.append((wx, -wy, wz))
            for a, b, c_i, d in [(0,1,2,3),(4,7,6,5),(0,3,7,4),(1,5,6,2),(3,2,6,7),(0,4,5,1)]:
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
            if hdir == "pz": v[2]=(x1,y1-dy,z0); v[3]=(x0,y1-dy,z0)
            elif hdir == "nz": v[6]=(x1,y1-dy,z1); v[7]=(x0,y1-dy,z1)
            elif hdir == "px": v[3]=(x0,y1-dy,z0); v[7]=(x0,y1-dy,z1)
            elif hdir == "nx": v[2]=(x1,y1-dy,z0); v[6]=(x1,y1-dy,z1)
        elif shape in ("slope_inv_45", "slope_inv_33", "slope_curved_inv"):
            dy = (y1 - y0) * 0.82
            if hdir == "pz": v[0]=(x0,y0+dy,z0); v[1]=(x1,y0+dy,z0)
            elif hdir == "nz": v[4]=(x0,y0+dy,z1); v[5]=(x1,y0+dy,z1)
            elif hdir == "px": v[0]=(x0,y0+dy,z0); v[4]=(x0,y0+dy,z1)
            elif hdir == "nx": v[1]=(x1,y0+dy,z0); v[5]=(x1,y0+dy,z1)
        for a, b, c_i, d in [(0,3,2,1),(4,5,6,7),(0,4,7,3),(1,2,6,5),(3,7,6,2),(0,1,5,4)]:
            emit_quad(v[a], v[b], v[c_i], v[d], rgb, is_trans)

    tris.sort(key=lambda q: q[0])

    img = Image.new("RGBA", (vw, vh), bg + (255,))
    draw = ImageDraw.Draw(img, "RGBA")
    for _, a, b, c, rgb, is_trans in tris:
        alpha = 115 if is_trans else 255
        draw.polygon([(a[0], a[1]), (b[0], b[1]), (c[0], c[1])], fill=rgb + (alpha,))

    return img, (minx, miny, maxx, maxy)


def composite_blueprint_aligned(panel_img: Image.Image, lego_bbox, bp_img: Image.Image, align_mode: str):
    """
    Scale the original blueprint uniformly (preserving true aspect ratio!) to match the LEGO model's
    primary dimension (length in Side, wingspan in Front & Top) and composite on top.
    """
    lx0, ly0, lx1, ly1 = lego_bbox
    lw = lx1 - lx0
    lh = ly1 - ly0
    bw, bh = bp_img.size

    if align_mode == "side":
        # Match nose-to-tail fuselage length (width in side view) AND align keel bottom!
        s = lw / bw
        nw, nh = round(bw * s), round(bh * s)
        resized = bp_img.resize((nw, nh), Image.Resampling.LANCZOS)
        ox = round(lx0)
        oy = round(ly1 - nh)  # align lowest keel datum!
    elif align_mode == "front":
        # Match exact wingspan (width in front view) AND align hull keel (compensating for drawing's bottom crosshair tick)
        s = lw / bw
        nw, nh = round(bw * s), round(bh * s)
        resized = bp_img.resize((nw, nh), Image.Resampling.LANCZOS)
        ox = round(0.5 * (lx0 + lx1) - 0.5 * nw)
        oy = round(ly1 - nh + 18)
    elif align_mode == "top":
        # Match exact wingspan (width in top view) AND align nose tip!
        s = lw / bw
        nw, nh = round(bw * s), round(bh * s)
        resized = bp_img.resize((nw, nh), Image.Resampling.LANCZOS)
        ox = round(0.5 * (lx0 + lx1) - 0.5 * nw)
        oy = round(ly0 + 0.5 * (lh - nh))
    else:
        return panel_img

    out = panel_img.copy()
    out.alpha_composite(resized, (ox, oy))
    return out


def render_overlay_sheet(json_path: str, ref_jpg: str, out_png: str, version_label: str = "LEGO"):
    data = json.load(open(json_path))
    colors = {int(k): hex_rgb(v["hex"]) for k, v in data["colors"].items()}
    parts = data["parts"]
    total_parts = data.get("total_parts", len(parts))

    xs = [v for p in parts for v in (p[0], p[1])]
    ys = [v for p in parts for v in (p[2], p[3])]
    zs = [v for p in parts for v in (p[4], p[5])]
    center = (0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys)), 0.5 * (min(zs) + max(zs)))
    span_ldu = max(xs) - min(xs)
    len_ldu = max(zs) - min(zs)
    span_cm = span_ldu * 0.04
    len_cm = len_ldu * 0.04

    # Auto-scale orthographic panels to fit any model scale (1:20 or 1:13.5!) cleanly with margin!
    PW, PH = 800, 600
    s_side = (PW * 0.78) / max(len_ldu, 1.0)
    s_front = (PW * 0.84) / max(span_ldu, 1.0)
    s_top = min((PW * 0.80) / max(span_ldu, 1.0), (PH * 0.80) / max(len_ldu, 1.0))
    s_iso = (PW * 0.78) / max(span_ldu, len_ldu, 1.0)

    bps = extract_clean_blueprints(ref_jpg)

    # 1) Side View (yaw = -90° so Nose -Z points LEFT, matching reference drawing 1:1!)
    side_img, side_box = render_lego_panel(parts, colors, PW, PH, yaw_deg=-90, pitch_deg=0, scale=s_side, center=center, opacity_fade=0.80)
    side_ov = composite_blueprint_aligned(side_img, side_box, bps["side"], "side")

    # 2) Front View (yaw = 180° looking straight at nose/propeller)
    front_img, front_box = render_lego_panel(parts, colors, PW, PH, yaw_deg=180, pitch_deg=0, scale=s_front, center=center, opacity_fade=0.80)
    front_ov = composite_blueprint_aligned(front_img, front_box, bps["front"], "front")

    # 3) Top Planform (pitch = 90°, nose pointing UP)
    top_img, top_box = render_lego_panel(parts, colors, PW, PH, yaw_deg=0, pitch_deg=90, scale=s_top, center=center, opacity_fade=0.80)
    top_ov = composite_blueprint_aligned(top_img, top_box, bps["top"], "top")

    # 4) 3/4 Isometric Hero (full saturation)
    iso_img, _ = render_lego_panel(parts, colors, PW, PH, yaw_deg=142, pitch_deg=22, scale=s_iso, center=center, opacity_fade=1.0)

    # Assemble 1600 x 1200 comparison sheet
    sheet = Image.new("RGB", (PW * 2, PH * 2), (247, 249, 252))
    sheet.paste(side_ov.convert("RGB"),  (0, 0))
    sheet.paste(front_ov.convert("RGB"), (PW, 0))
    sheet.paste(top_ov.convert("RGB"),   (0, PH))
    sheet.paste(iso_img.convert("RGB"),  (PW, PH))

    draw = ImageDraw.Draw(sheet)
    draw.line([(0, PH), (PW * 2, PH)], fill=(195, 202, 212), width=2)
    draw.line([(PW, 0), (PW, PH * 2)], fill=(195, 202, 212), width=2)

    try:
        font_title = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 17)
        font_sub = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 13)
    except Exception:
        font_title = ImageFont.load_default()
        font_sub = ImageFont.load_default()

    labels = [
        (20, 16,           f"1. PROFILO LATERALE — Disegno Originale vs {version_label}"),
        (PW + 20, 16,      f"2. VISTA FRONTALE — Carena a V & Diedro ({version_label})"),
        (20, PH + 16,      f"3. VISTA DALL'ALTO — Pianta Alare & Coda ({version_label})"),
        (PW + 20, PH + 16, f"4. VISTA 3/4 — {version_label} ({span_cm:.0f} x {len_cm:.0f} cm · {total_parts} pezzi)"),
    ]
    for lx, ly, text in labels:
        draw.text((lx, ly), text, fill=(24, 34, 52), font=font_title)

    legend = f"Linee blu scuro: Macchi M.33 3-view originale  |  Modello colorato: {version_label} (Porco Rosso)"
    draw.rectangle([(PW + 18, PH * 2 - 42), (PW * 2 - 18, PH * 2 - 14)], fill=(255, 255, 255), outline=(195, 202, 212))
    draw.text((PW + 30, PH * 2 - 36), legend, fill=(10, 38, 120), font=font_sub)

    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    sheet.save(out_png)
    print("Saved 4-view blueprint overlay:", out_png)


if __name__ == "__main__":
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    json_in = sys.argv[1] if len(sys.argv) > 1 else os.path.join(root, "versions", "v3", "macchi_m33_viewer_data.json")
    ref_in = sys.argv[2] if len(sys.argv) > 2 else os.path.join(root, "reference", "Macchi_M.33_3-view.jpg")
    out_p = sys.argv[3] if len(sys.argv) > 3 else os.path.join(root, "versions", "v3", "macchi_m33_overlay_4view.png")
    vlabel = sys.argv[4] if len(sys.argv) > 4 else "LEGO v3"
    render_overlay_sheet(json_in, ref_in, out_p, version_label=vlabel)
