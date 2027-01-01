"""
Headless LeoCAD Real-Mesh Renderer for Leonardo AW609 Mechanical Model.

Generates:
  1. Full dual-nacelle 4-view orthographic/iso sheet (aw609_m1_leocad_4view.png)
  2. Full dual-nacelle HD isometric view (aw609_m1_leocad_iso.png)
  3. 4 dedicated full-frame mechanical close-ups (real LDraw .dat meshes!):
       - aw609_m1_closeup_rotor_head.png  (28T swashplate, coaxial sleeve, 3x dog-bones 6610, upper green mixer)
       - aw609_m1_closeup_prgb_oei.png    (58120 turbine, OEI orange freewheel arm, PRGB 3:1, 2x 58120+92693)
       - aw609_m1_closeup_pca_spindle.png (Hollow 28T spindle, ICDS pass-through, TAGB, 92693 PCA actuator)
       - aw609_m1_closeup_mwgb.png        (Central MWGB, PTO flywheel, Red rotor brake, PCA 58120 motor)
"""

from __future__ import annotations

import os
import sys
import tempfile

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src"))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src", "aw609"))

from PIL import Image, ImageDraw
import render_leocad as rl
import build_aw609_mechanics as bld


def _export_subset_ldr(model, pred, out_ldr: str) -> int:
    sub = bld.LDrawModel(title="AW609 Close-up Subset", author="Antigravity LEGO CAD")
    for pp in model.parts:
        if pred(pp):
            sub.parts.append(pp)
    sub.export_ldraw(out_ldr)
    return len(sub.parts)


def render_all() -> None:
    out_dir = os.path.join(_REPO_ROOT, "aw609", "m1_mechanics_bench")
    mpd_path = os.path.join(out_dir, "aw609_m1_mechanics.mpd")

    # 1. Build model to get exact part count & subset renders
    model = bld.build_aw609_mechanics()

    # 2. Full 4-view sheet & HD iso
    rl.render_4view_sheet(
        mpd_path,
        os.path.join(out_dir, "aw609_m1_leocad_4view.png"),
        title=f"Leonardo AW609 / BA609 — Full Dual-Nacelle Mechanics (1:13.0, {len(model.parts)} pcs, 0/0/0 CLEAN)",
    )
    rl.render_view(
        mpd_path,
        os.path.join(out_dir, "aw609_m1_leocad_iso.png"),
        width=1600,
        height=950,
        camera_angles=(26, 32),
    )
    print("Rendered full 4-view & iso.")

    # 3. Dedicated Mechanical Close-ups from real model subset .ldr files
    closeups = [
        (
            "aw609_m1_closeup_rotor_head.png",
            "AW609 DX Rotor Head: 28T Swashplate + Coaxial Sleeve + 3x 6610 Dog-Bones + Upper 3-Lever Green Mixer",
            lambda p: (
                p.section in ("DX Controls", "DX Rotor Head", "DX Upper Mixer")
                and p.part_key != "99013p02"
                and (-p.wbbox[3]) >= 340.0  # Y_up >= 340 (from 6539 collective ring up to Collective Head!)
            ),
            (22, 38),
        ),
        (
            "aw609_m1_closeup_prgb_oei.png",
            "AW609 DX Powertrain Cutaway: 58120 Turbine + Orange OEI Clutch (40-40-60) + PRGB 3:1 (8T->24T) + TAGB",
            lambda p: (
                p.section == "DX Powertrain"
                and ("prgb_hi_" not in p.custom_shape)
            ),
            (38, 128),
        ),
        (
            "aw609_m1_closeup_pca_spindle.png",
            "AW609 DX Conversion Spindle 28T + Coaxial ICDS + TAGB + 12T Bevel-Driven 92693 PCA Linear Actuator",
            lambda p: (
                p.wbbox[0] >= 680.0
                and p.wbbox[1] <= 1120.0
                and (-p.wbbox[2]) <= 310.0
            ),
            (24, 222),
        ),
        (
            "aw609_m1_closeup_mwgb.png",
            "AW609 Central MWGB: ICDS + 12T PTO -> 24T Flywheel + Aligned Red Rotor Brake + Central 58120 PCA Motor",
            lambda p: (
                p.wbbox[0] >= -160.0
                and p.wbbox[1] <= 160.0
            ),
            (26, 42),
        ),
    ]

    panel_paths = []
    with tempfile.TemporaryDirectory() as tmp:
        for fname, label, pred, angles in closeups:
            sub_ldr = os.path.join(tmp, fname.replace(".png", ".ldr"))
            n_sub = _export_subset_ldr(model, pred, sub_ldr)
            out_png = os.path.join(out_dir, fname)
            rl.render_view(sub_ldr, out_png, width=1200, height=820, camera_angles=angles)
            print(f"Rendered {fname} ({n_sub} parts)")
            panel_paths.append((label, out_png))

    # Combine the 4 close-ups into a single crisp 2x2 mechanical detail sheet
    pw, ph = 960, 656
    hdr = 46
    pad = 12
    sheet = Image.new("RGB", (pw * 2 + pad * 3, ph * 2 + pad * 3 + hdr), (242, 245, 250))
    draw = ImageDraw.Draw(sheet)
    draw.rectangle([0, 0, sheet.width, hdr], fill=(15, 23, 42))
    draw.text((16, 14), "Leonardo AW609 — Mechanical Detail Close-Ups (LeoCAD Official LDraw .dat Meshes)", fill=(248, 250, 252))
    for idx, (label, p_img) in enumerate(panel_paths):
        im = Image.open(p_img).convert("RGB").resize((pw, ph), Image.Resampling.LANCZOS)
        col, row = idx % 2, idx // 2
        x0 = pad + col * (pw + pad)
        y0 = hdr + pad + row * (ph + pad)
        sheet.paste(im, (x0, y0))
        draw.rectangle([x0, y0, x0 + pw, y0 + ph], outline=(148, 163, 184), width=2)
        draw.rectangle([x0 + 8, y0 + 8, x0 + pw - 8, y0 + 32], fill=(15, 23, 42))
        draw.text((x0 + 16, y0 + 14), label, fill=(250, 204, 21))
    detail_sheet = os.path.join(out_dir, "aw609_m1_leocad_closeups_sheet.png")
    sheet.save(detail_sheet)
    print(f"Saved 2x2 close-up sheet: {detail_sheet}")


if __name__ == "__main__":
    render_all()
