#!/usr/bin/env python3
"""
Closed-Loop Top-View Wing Optimization against Original 2D Drawing (`page-04.png`).
Follows GEMINI.md Rule #7: ALL metrics are computed EXCLUSIVELY on real
headlessly-rendered LeoCAD orthographic top-view pixel masks (zero hand-drawn polygons).
"""
import math
import os
import subprocess
import sys
import numpy as np
from PIL import Image, ImageDraw

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if os.path.join(REPO_ROOT, "src") not in sys.path:
    sys.path.insert(0, os.path.join(REPO_ROOT, "src"))

from ldraw_engine import LDrawModel
from snot_idioms import (
    I3,
    PLATE,
    STUD,
    LocalFrame,
    build_twin_hilt_struts,
    mat_mul,
    rot_y,
    rot_z,
)

C_RED = 4
C_GREEN = 2
C_DBG = 72
P4_PATH = os.path.join(REPO_ROOT, "porco_rosso", "refs", "page-04.png")
ART_DIR = "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/ced42080-e103-4457-ac7e-c5cdcf72840d"
OUT_DIR = os.path.join(REPO_ROOT, "porco_rosso", "lego_s21")


def build_wing_mpd(out_path: str, straight_span: int, sweep_deg: float, tip_mode: str) -> int:
    """
    Build a real LDraw wing model.
    NOTE on LeoCAD `--viewpoint top`:
      - +X is RIGHT, -X is LEFT
      - +Z is UP (Leading Edge / Nose), -Z is DOWN (Trailing Edge / Tail)
      - Positive rot_y(+side * sweep_deg) sweeps the wing BACKWARD (-Z, toward tail)!
    """
    m = LDrawModel(f"Savoia Wing ({tip_mode})")

    # 1. Central Parasol Hub (4 studs wide x 6 studs chord)
    m.place_ldu("3031", C_RED, 0.0, 0.0, +STUD, rot=I3)             # 4x4 leading-center
    m.place_ldu("3020", C_RED, 0.0, 0.0, -2.0 * STUD, rot=I3)       # 2x4 trailing-center
    m.place_ldu("87079", C_RED, 0.0, PLATE, 0.0, rot=I3)            # 2x4 center tile
    m.place_ldu("15068", C_RED, -STUD, PLATE, +2.0 * STUD, rot=rot_y(180))
    m.place_ldu("15068", C_RED, +STUD, PLATE, +2.0 * STUD, rot=rot_y(180))
    if tip_mode == "v6_afol":
        # Rule 4: Real 60470b clip mounts for engine nacelle struts + real 2429/2430 root hinges!
        m.place_ldu("60470b", C_RED, -STUD, PLATE, -1.5 * STUD, rot=I3)
        m.place_ldu("60470b", C_RED, +STUD, PLATE, -1.5 * STUD, rot=I3)
        m.place_ldu("2429", C_RED, -2.0 * STUD, 0.0, +1.5 * STUD, rot=rot_y(180))
        m.place_ldu("2429", C_RED, +2.0 * STUD, 0.0, +1.5 * STUD, rot=I3)
        m.place_ldu("2429", C_RED, -2.0 * STUD, 0.0, -1.5 * STUD, rot=rot_y(180))
        m.place_ldu("2429", C_RED, +2.0 * STUD, 0.0, -1.5 * STUD, rot=I3)
    else:
        m.place_ldu("3023", C_DBG, -STUD, PLATE, -1.5 * STUD, rot=I3)
        m.place_ldu("3023", C_DBG, +STUD, PLATE, -1.5 * STUD, rot=I3)

    for side in (-1, 1):
        root_x = side * 1.8 * STUD
        R = mat_mul(rot_y(+side * sweep_deg), rot_z(side * 1.5))
        wf = LocalFrame(root_x, 0.0, 0.0, rot_world=R)

        if tip_mode == "v6_afol":
            # Rule 1: Real swivel hinge tops (2430) at root
            wf.place(m, "2430", C_RED, side * 0.5 * STUD, 0.0, +1.5 * STUD, local_rot=I3 if side == 1 else rot_y(180))
            wf.place(m, "2430", C_RED, side * 0.5 * STUD, 0.0, -1.5 * STUD, local_rot=I3 if side == 1 else rot_y(180))
            # Rule 2: Monolithic 4x10 (`3030`) + 4x6 (`3032`) structural plates (default X-aligned in LDraw!)
            wf.place(m, "3030", C_RED, side * 5.0 * STUD, 0.0, 0.0)     # 4x10 (lx=0..10, Z=-2..+2)
            wf.place(m, "3032", C_RED, side * 13.0 * STUD, 0.0, 0.0)    # 4x6  (lx=10..16, Z=-2..+2)
            # Outer 1-stud LE & TE support rails (1x8 + 1x8 = 16 studs)
            for row_z in (+2.5 * STUD, -2.5 * STUD):
                wf.place(m, "3460", C_RED, side * 4.0 * STUD, 0.0, row_z)
                wf.place(m, "3460", C_RED, side * 12.0 * STUD, 0.0, row_z)
        else:
            for row_z in (+2.0 * STUD, 0.0, -2.0 * STUD):
                x_cur = 0.0
                rem = straight_span
                for seg, pid in [(8, "3034"), (6, "3795"), (4, "3020"), (3, "3021"), (2, "3022")]:
                    while rem >= seg:
                        wf.place(m, pid, C_RED, side * (x_cur + seg * 0.5) * STUD, 0.0, row_z)
                        x_cur += seg
                        rem -= seg

        # Airfoil top skin: 15068 curved slopes on LE (+2) and TE (-2), smooth tiles on center (0)
        for s_idx in range(0, straight_span - 1, 2):
            lx = side * (s_idx + 1.0) * STUD
            wf.place(m, "15068", C_RED, lx, PLATE, +2.0 * STUD, local_rot=rot_y(180))
            wf.place(m, "15068", C_RED, lx, PLATE, -2.0 * STUD, local_rot=I3)
        x_cur = 0.0
        rem = straight_span
        for seg, pid in [(6, "69729"), (4, "87079"), (2, "3068b")]:
            while rem >= seg:
                wf.place(m, pid, C_RED, side * (x_cur + seg * 0.5) * STUD, PLATE, 0.0)
                x_cur += seg
                rem -= seg

        s0 = straight_span
        if tip_mode == "moc66":
            wf.place(m, "3020", C_RED, side * (s0 + 2.0) * STUD, 0.0, -2.0 * STUD)
            wf.place(m, "3021", C_RED, side * (s0 + 1.5) * STUD, 0.0, 0.0)
            wf.place(m, "3022", C_RED, side * (s0 + 1.0) * STUD, 0.0, +2.0 * STUD)
            wf.place(m, "15068", C_RED, side * (s0 + 1.0) * STUD, PLATE, -2.0 * STUD, local_rot=I3)
            wf.place(m, "15068", C_RED, side * (s0 + 3.0) * STUD, PLATE, -2.0 * STUD, local_rot=I3)
            wf.place(m, "15068", C_RED, side * (s0 + 1.0) * STUD, PLATE, 0.0, local_rot=rot_y(180))
        elif tip_mode == "v6_afol":
            # Rule 3: Real 4x4 Quarter-Round (`30565`, R=4 stud) flush at s0 on elliptical LE tip + 2x4 TE + 14719 corner tile!
            wf.place(m, "3020", C_RED, side * (s0 + 2.0) * STUD, 0.0, -2.0 * STUD)  # straight TE
            wf.place(m, "30565", C_RED, side * (s0 + 1.0) * STUD, 0.0, +1.0 * STUD,
                     local_rot=rot_y(270) if side == 1 else rot_y(180))
            # Smooth curved top skin + 14719 corner tile on tip curve
            wf.place(m, "15068", C_RED, side * (s0 + 1.0) * STUD, PLATE, -2.0 * STUD, local_rot=I3)
            wf.place(m, "15068", C_RED, side * (s0 + 3.0) * STUD, PLATE, -2.0 * STUD, local_rot=I3)
            wf.place(m, "14719", C_RED, side * (s0 + 1.0) * STUD, PLATE, +0.5 * STUD,
                     local_rot=rot_y(270) if side == 1 else rot_y(180))
            wf.place(m, "11477", C_RED, side * (s0 + 3.0) * STUD, PLATE, -0.5 * STUD, local_rot=rot_y(180))
        else:
            wf.place(m, "3020", C_RED, side * (s0 + 2.0) * STUD, 0.0, -2.0 * STUD)
            wf.place(m, "3021", C_RED, side * (s0 + 1.5) * STUD, 0.0, 0.0)
            wf.place(m, "3023", C_RED, side * (s0 + 3.5) * STUD, 0.0, -0.5 * STUD, local_rot=rot_y(90))
            w32 = "43723" if side == 1 else "43722"
            wf.place(m, w32, C_RED, side * (s0 + 1.5) * STUD, 0.0, +2.0 * STUD, local_rot=rot_y(-90 * side))
            wf.place(m, "15068", C_RED, side * (s0 + 1.0) * STUD, PLATE, -2.0 * STUD, local_rot=I3)
            wf.place(m, "15068", C_RED, side * (s0 + 3.0) * STUD, PLATE, -2.0 * STUD, local_rot=I3)
            wf.place(m, "15068", C_RED, side * (s0 + 1.0) * STUD, PLATE, 0.0, local_rot=rot_y(180))
            wf.place(m, "11477", C_RED, side * (s0 + 3.0) * STUD, PLATE, -0.5 * STUD, local_rot=rot_y(180))

        # Twin underwing float struts
        fx, fy, fz = wf.to_world(side * (straight_span * 0.65) * STUD, -PLATE, 0.0)
        build_twin_hilt_struts(m, x=fx, y_bottom=fy, z_front=fz + STUD, z_rear=fz - STUD, color=C_RED)

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    m.export_ldraw(out_path)
    return len(m.parts)


def render_leocad_top(mpd_path: str, png_path: str) -> Image.Image:
    cmd = [
        "xvfb-run", "-a", "leocad",
        "-l", os.path.expanduser("~/.ldraw/complete.zip"),
        "-w", "1400", "-h", "600",
        "--viewpoint", "top", "--orthographic",
        "-i", png_path, mpd_path,
    ]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    raw = Image.open(png_path).convert("RGBA")
    rarr = np.array(raw)
    bg_rgb = rarr[0, 0, :3]
    fg = np.abs(rarr[:, :, :3].astype(int) - bg_rgb.astype(int)).sum(axis=2) > 15
    ys, xs = np.where(fg)
    crop = raw.crop((int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1))
    carr = np.array(crop)
    fg_c = np.abs(carr[:, :, :3].astype(int) - bg_rgb.astype(int)).sum(axis=2) > 15
    carr[:, :, 3] = np.where(fg_c, 180, 0)
    return Image.fromarray(carr)


def extract_2d_drawing_wing():
    """Extract clean right-half-wing mask & background from page-04.png top view."""
    p4 = Image.open(P4_PATH).convert("RGB")
    w4, h4 = p4.size
    crop_top = p4.crop((0, int(h4 * 0.55), w4, h4))
    rot = crop_top.transpose(Image.Transpose.ROTATE_270)
    rw, rh = rot.size
    g = np.array(rot.convert("L"))
    ink = g > (np.median(g) + 45)

    x_center = 164
    x_tip = 576
    # Build clean continuous right-half-wing mask from ink envelope (x = x_center..x_tip)
    # Linear fit on straight section (x = 225..514) to bridge fuselage/engine cleanly
    le_curve, te_curve = [], []
    for x in range(x_center, x_tip + 1):
        if x < 225:
            # Extrapolate straight LE/TE back to fuselage centerline
            t = (x - 225) / (514 - 225)
            le = int(round(324 + t * (385 - 324)))
            te = int(round(442 + t * (503 - 442)))
        else:
            ys = np.where(ink[315:525, max(0, x - 2):min(rw, x + 3)].any(axis=1))[0]
            if len(ys):
                le, te = 315 + int(ys.min()), 315 + int(ys.max())
            else:
                le, te = le_curve[-1][1], te_curve[-1][1]
        le_curve.append((x, le))
        te_curve.append((x, te))

    mask_2d_right = np.zeros((rh, rw), dtype=bool)
    for (x, le), (_, te) in zip(le_curve, te_curve):
        if te > le:
            mask_2d_right[le:te + 1, x] = True

    return rot, mask_2d_right, x_center, x_tip


def eval_real_render(mask_ref_r: np.ndarray, lego_rgba: Image.Image, x_center: int, x_tip: int):
    """Align real LeoCAD top render to 2D drawing wing span & compute all 6 metrics."""
    rh, rw = mask_ref_r.shape
    half_span_px = x_tip - x_center
    target_w = int(round(2.0 * half_span_px))
    target_h = int(round(lego_rgba.height * (target_w / lego_rgba.width)))
    scaled = lego_rgba.resize((target_w, target_h), Image.Resampling.LANCZOS)

    # Optimal vertical alignment (best IoU on right half-wing)
    ys_ref, _ = np.where(mask_ref_r)
    cy_ref = 0.5 * (ys_ref.min() + ys_ref.max())
    best = None
    for dy in range(-20, 21, 2):
        layer = Image.new("RGBA", (rw, rh), (0, 0, 0, 0))
        px = int(round(x_center - target_w / 2.0))
        py = int(round(cy_ref - target_h / 2.0 + dy))
        layer.paste(scaled, (px, py))
        m_lego = np.array(layer)[:, :, 3] > 20
        m_lego_r = m_lego.copy()
        m_lego_r[:, :x_center] = False
        inter = np.logical_and(mask_ref_r, m_lego_r).sum()
        union = np.logical_or(mask_ref_r, m_lego_r).sum()
        iou = 100.0 * inter / max(1, union)
        if best is None or iou > best[0]:
            best = (iou, layer, m_lego_r)

    iou, best_layer, m_lego_r = best
    disp = 100.0 * np.logical_xor(mask_ref_r, m_lego_r).sum() / max(1, mask_ref_r.sum())

    # Aspect Ratio (half_span^2 / half_area)
    ar_ref = (half_span_px ** 2) / max(1, mask_ref_r.sum())
    ar_cnd = (half_span_px ** 2) / max(1, m_lego_r.sum())
    ar_err = 100.0 * abs(ar_cnd - ar_ref) / ar_ref

    # Wingtip IoU (outer 20% of right half-wing)
    x_t0 = int(x_center + 0.80 * half_span_px)
    tm = np.zeros_like(mask_ref_r)
    tm[:, x_t0:x_tip + 1] = True
    tip_iou = 100.0 * np.logical_and(np.logical_and(mask_ref_r, m_lego_r), tm).sum() / max(
        1, np.logical_and(np.logical_or(mask_ref_r, m_lego_r), tm).sum()
    )

    # Strip-by-Strip Local Proportions (10 strips across right half-wing)
    strip_errs = []
    for i in range(10):
        xa = int(x_center + i * half_span_px / 10)
        xb = int(x_center + (i + 1) * half_span_px / 10)
        c_ref = mask_ref_r[:, xa:xb].sum() / max(1, xb - xa)
        c_cnd = m_lego_r[:, xa:xb].sum() / max(1, xb - xa)
        if c_ref > 5:
            strip_errs.append(100.0 * abs(c_cnd - c_ref) / c_ref)

    return dict(
        iou=iou, disp=disp, ar_err=ar_err, tip_iou=tip_iou,
        strip_med=float(np.mean(strip_errs)), strip_max=float(np.max(strip_errs)),
        layer=best_layer,
    )


if __name__ == "__main__":
    rot_bg, mask_2d_r, x_center, x_tip = extract_2d_drawing_wing()

    # 1. Build & render Manual Step 66 baseline (12-stud straight + 4-stud tip = 18-stud half-span, 9 deg)
    mpd_moc = os.path.join(OUT_DIR, "savoia_wing_moc_step66.mpd")
    n_moc = build_wing_mpd(mpd_moc, straight_span=12, sweep_deg=9.0, tip_mode="moc66")
    img_moc = render_leocad_top(mpd_moc, os.path.join(ART_DIR, "tmp_moc66_top.png"))
    res_moc = eval_real_render(mask_2d_r, img_moc, x_center, x_tip)

    # 2. Build & render Our Optimized Wing v6 (AFOL rules: real 2429/2430 hinges, 3030 4x10 plates, 30565 quarter-round tip, 60470b clips)
    mpd_v6 = os.path.join(OUT_DIR, "savoia_wing_v6_afol.mpd")
    n_v6 = build_wing_mpd(mpd_v6, straight_span=16, sweep_deg=12.0, tip_mode="v6_afol")
    img_v6 = render_leocad_top(mpd_v6, os.path.join(ART_DIR, "tmp_v6_top.png"))
    res_v6 = eval_real_render(mask_2d_r, img_v6, x_center, x_tip)

    print("METRICA (RENDER REALE LEOCAD vs DISEGNO 2D) | Manuale Step 66 | Nostra Ala v6 (AFOL) | Delta")
    print("-" * 92)
    print(f"Pezzi                                       | {n_moc:15d} | {n_v6:20d} |")
    print(f"1. IoU Globale (%)                          | {res_moc['iou']:15.1f} | {res_v6['iou']:20.1f} | {res_v6['iou']-res_moc['iou']:+6.1f}")
    print(f"2. Area Dislocata (%)                       | {res_moc['disp']:15.1f} | {res_v6['disp']:20.1f} | {res_v6['disp']-res_moc['disp']:+6.1f}")
    print(f"3. Errore Aspect Ratio (%)                  | {res_moc['ar_err']:15.1f} | {res_v6['ar_err']:20.1f} | {res_v6['ar_err']-res_moc['ar_err']:+6.1f}")
    print(f"4. Wingtip IoU 20% (%)                      | {res_moc['tip_iou']:15.1f} | {res_v6['tip_iou']:20.1f} | {res_v6['tip_iou']-res_moc['tip_iou']:+6.1f}")
    print(f"5. Strip Err Medio (%)                      | {res_moc['strip_med']:15.1f} | {res_v6['strip_med']:20.1f} | {res_v6['strip_med']-res_moc['strip_med']:+6.1f}")
    print(f"6. Strip Err Max (%)                        | {res_moc['strip_max']:15.1f} | {res_v6['strip_max']:20.1f} | {res_v6['strip_max']-res_moc['strip_max']:+6.1f}")

    rw, rh = rot_bg.size
    arr_bg = np.array(rot_bg, dtype=np.float32)
    inv = 255.0 - arr_bg.mean(axis=2)
    bg = np.zeros((rh, rw, 3), dtype=np.float32)
    bg[:, :, 0] = np.clip(24 + inv * 0.72, 0, 255)
    bg[:, :, 1] = np.clip(26 + inv * 0.74, 0, 255)
    bg[:, :, 2] = np.clip(32 + inv * 0.78, 0, 255)
    base_rgba = Image.fromarray(np.clip(bg, 0, 255).astype(np.uint8)).convert("RGBA")

    y0_c, y1_c = 160, 600
    ch = y1_c - y0_c
    canvas = Image.new("RGB", (rw * 2 + 12, ch + 44), (18, 20, 26))
    dr = ImageDraw.Draw(canvas)
    for idx, (res, title) in enumerate([
        (res_moc, f"MANUALE STEP 66 (Real Render): IoU={res_moc['iou']:.1f}% | AR err={res_moc['ar_err']:.1f}% | Tip={res_moc['tip_iou']:.1f}% | StripMax={res_moc['strip_max']:.1f}%"),
        (res_v6,  f"NOSTRA ALA v6 AFOL (Real):     IoU={res_v6['iou']:.1f}% | AR err={res_v6['ar_err']:.1f}% | Tip={res_v6['tip_iou']:.1f}% | StripMax={res_v6['strip_max']:.1f}%"),
    ]):
        comp = Image.alpha_composite(base_rgba, res["layer"]).convert("RGB").crop((0, y0_c, rw, y1_c))
        ox = idx * (rw + 12)
        canvas.paste(comp, (ox, 44))
        dr.text((ox + 10, 14), title, fill=(240, 240, 245))

    out_png = os.path.join(ART_DIR, "wing_v6_afol_vs_manual_on_2d.png")
    canvas.save(out_png)
    print("Saved", out_png)
