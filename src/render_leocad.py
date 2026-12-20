"""
Headless Real-LDraw Multi-View CAD Renderer powered by LeoCAD + Official LDraw Library.

Renders authentic official LDraw .dat triangle meshes (real gear teeth, 60T/28T turntables,
driving rings 6539, changeover catches 6641, open-center 64179 frames, Technic pinholes)
without requiring a GUI display (via Xvfb + Mesa software OpenGL).

Usage:
  python3 src/render_leocad.py <model.mpd> [--out-sheet sheet.png] [--out-iso iso.png] [--export-obj model.obj]
"""

from __future__ import annotations

import argparse
import os
import subprocess
import tempfile
from pathlib import Path
from typing import List, Tuple

from PIL import Image, ImageDraw

DEFAULT_LDRAW_LIB = "/home/antigravity/.ldraw/complete.zip"


def render_view(
    model_path: str,
    out_png: str,
    width: int = 1200,
    height: int = 800,
    camera_angles: Tuple[float, float] | None = None,
    viewpoint: str | None = None,
    orthographic: bool = False,
    lib_path: str = DEFAULT_LDRAW_LIB,
    aa_samples: int = 4,
    line_width: float = 1.4,
) -> None:
    cmd = [
        "xvfb-run", "-a", "-s", f"-screen 0 {max(width, 1600)}x{max(height, 1200)}x24",
        "leocad",
        "-l", lib_path,
        "-i", out_png,
        "-w", str(width),
        "-h", str(height),
        "--shading", "full",
        "--aa-samples", str(aa_samples),
        "--line-width", str(line_width),
    ]
    if orthographic:
        cmd.append("--orthographic")
    if camera_angles is not None:
        cmd.extend(["--camera-angles", str(camera_angles[0]), str(camera_angles[1])])
    elif viewpoint is not None:
        cmd.extend(["--viewpoint", viewpoint])
    cmd.append(model_path)

    env = os.environ.copy()
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env.setdefault("XDG_RUNTIME_DIR", "/tmp/runtime-antigravity")
    os.makedirs(env["XDG_RUNTIME_DIR"], exist_ok=True)
    res = subprocess.run(cmd, env=env, capture_output=True, text=True, check=False)
    if res.returncode != 0 or not os.path.exists(out_png):
        raise RuntimeError(f"LeoCAD render failed ({res.returncode}): {res.stderr or res.stdout}")


def export_obj(model_path: str, out_obj: str, lib_path: str = DEFAULT_LDRAW_LIB) -> None:
    cmd = [
        "xvfb-run", "-a", "-s", "-screen 0 800x600x24",
        "leocad",
        "-l", lib_path,
        "-obj", out_obj,
        model_path,
    ]
    env = os.environ.copy()
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env.setdefault("XDG_RUNTIME_DIR", "/tmp/runtime-antigravity")
    os.makedirs(env["XDG_RUNTIME_DIR"], exist_ok=True)
    res = subprocess.run(cmd, env=env, capture_output=True, text=True, check=False)
    if res.returncode != 0 or not os.path.exists(out_obj):
        raise RuntimeError(f"LeoCAD OBJ export failed ({res.returncode}): {res.stderr or res.stdout}")


def render_4view_sheet(
    model_path: str,
    out_sheet: str,
    title: str = "",
    lib_path: str = DEFAULT_LDRAW_LIB,
) -> None:
    views: List[Tuple[str, dict]] = [
        ("ISO FRONT-RIGHT (3/4)", {"camera_angles": (24, 35), "orthographic": False}),
        ("ISO REAR-LEFT (3/4)",   {"camera_angles": (24, 215), "orthographic": False}),
        ("FRONT ELEVATION (ORTHO)", {"viewpoint": "front", "orthographic": True}),
        ("TOP PLAN (ORTHO)",        {"viewpoint": "top", "orthographic": True}),
    ]
    pw, ph = 960, 620
    header_h = 46
    pad = 12
    sheet = Image.new("RGB", (pw * 2 + pad * 3, ph * 2 + pad * 3 + header_h), (242, 245, 250))
    draw = ImageDraw.Draw(sheet)
    draw.rectangle([0, 0, sheet.width, header_h], fill=(15, 23, 42))
    draw.text((16, 14), title or f"LeoCAD Official LDraw Render — {Path(model_path).name}", fill=(248, 250, 252))

    with tempfile.TemporaryDirectory() as tmp:
        for idx, (label, kwargs) in enumerate(views):
            p_img = os.path.join(tmp, f"v{idx}.png")
            render_view(model_path, p_img, width=pw, height=ph, lib_path=lib_path, **kwargs)
            im = Image.open(p_img).convert("RGB")
            col, row = idx % 2, idx // 2
            x0 = pad + col * (pw + pad)
            y0 = header_h + pad + row * (ph + pad)
            sheet.paste(im, (x0, y0))
            draw.rectangle([x0, y0, x0 + pw, y0 + ph], outline=(148, 163, 184), width=2)
            draw.rectangle([x0 + 8, y0 + 8, x0 + 235, y0 + 30], fill=(15, 23, 42))
            draw.text((x0 + 16, y0 + 13), label, fill=(250, 204, 21))

    Path(out_sheet).parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_sheet)
    print(f"Rendered LeoCAD 4-view sheet: {out_sheet} ({os.path.getsize(out_sheet):,} bytes)")


def main() -> None:
    parser = argparse.ArgumentParser(description="Headless LeoCAD real-LDraw .dat renderer.")
    parser.add_argument("model", help="Path to .mpd or .ldr file")
    parser.add_argument("--out-sheet", help="Output 2x2 multi-view PNG sheet")
    parser.add_argument("--out-iso", help="Output single high-res isometric PNG")
    parser.add_argument("--export-obj", help="Optional Wavefront OBJ export path for trimesh analysis")
    parser.add_argument("--title", default="", help="Title banner for the 4-view sheet")
    parser.add_argument("--lib", default=DEFAULT_LDRAW_LIB, help="LDraw complete.zip or directory path")
    args = parser.parse_args()

    if args.out_iso:
        render_view(args.model, args.out_iso, width=1600, height=1000, camera_angles=(24, 35), lib_path=args.lib)
        print(f"Rendered LeoCAD iso: {args.out_iso} ({os.path.getsize(args.out_iso):,} bytes)")
    if args.out_sheet:
        render_4view_sheet(args.model, args.out_sheet, title=args.title, lib_path=args.lib)
    if args.export_obj:
        export_obj(args.model, args.export_obj, lib_path=args.lib)
        print(f"Exported Wavefront OBJ: {args.export_obj} ({os.path.getsize(args.export_obj):,} bytes)")


if __name__ == "__main__":
    main()
