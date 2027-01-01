"""
Rigorous 3D Kinematic & Collision Audit + LeoCAD Real-Mesh Close-Up Renderer
for the AW609 Gimballed Yoke & 3x 6610 Dog-Bone Drive Links under Flapping (0°, +6°, +11°).

Performs:
  1. Exact 3D rotation of the DX Yoke + Blades + Pitch Horns about the Trunnion gimbal center (X0, 600, 0).
  2. Exact kinematic re-alignment of the 3x 6610 Dog-Bone Drive Links and 3x 6610 Short Pitch Links,
     printing real ball-to-ball length deltas (mm & LDU) and ball-socket cone angles (deg).
  3. Full 3D OBB SAT collision check at 0°, +6°, and +11° flapping against the stationary mast,
     Splined Trunnion (44374+57585), 3x vertical Red collective rods (3708), and 3x cyclic rods (32293).
  4. Headless LeoCAD real-mesh renders (official .dat parts):
     - Isolated Yoke + Trunnion + 3x Dog-Bones + Collective Rods (0°, +6°, +11° side-by-side & zoomed)
     - Full Rotor Head (including 28T swashplate, cyclic rods, green upper mixer, pitch links) at +11° flapping!
"""

from __future__ import annotations

import copy
import math
import os
import sys
import tempfile
from typing import Dict, List, Tuple

import numpy as np
from PIL import Image, ImageDraw

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src"))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src", "aw609"))

import render_leocad as rl
import build_aw609_mechanics as bld
from common_609 import (
    LDrawModel,
    PlacedPart,
    PARTS,
    link_from_to,
    v22_common,
)


def rot_x_yup(deg: float) -> np.ndarray:
    """Rotation matrix in Y-up coordinates around +X axis (tilts +Y toward +Z for +deg)."""
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=float)


def rot_axis_yup(axis: np.ndarray, rad: float) -> np.ndarray:
    u = axis / (np.linalg.norm(axis) + 1e-12)
    x, y, z = u
    c, s, t = math.cos(rad), math.sin(rad), 1.0 - math.cos(rad)
    return np.array([
        [t*x*x + c,   t*x*y - s*z, t*x*z + s*y],
        [t*x*y + s*z, t*y*y + c,   t*y*z - s*x],
        [t*x*z - s*y, t*y*z + s*x, t*z*z + c  ],
    ], dtype=float)


def yup_rot_to_ldraw_rot(R_yup: np.ndarray) -> np.ndarray:
    """Convert 3x3 rotation in Y-up to LDraw Y-down: S * R_yup * S where S = diag(1, -1, 1)."""
    S = np.diag([1.0, -1.0, 1.0])
    return S @ R_yup @ S


def _recompute_wbbox(pp: PlacedPart) -> None:
    R_new = np.array(pp.rot, dtype=float).reshape(3, 3)
    lb = PARTS[pp.part_key].bbox
    corners = np.array([
        [lx, ly, lz]
        for lx in (lb[0], lb[1])
        for ly in (lb[2], lb[3])
        for lz in (lb[4], lb[5])
    ], dtype=float)
    wc = (R_new @ corners.T).T + np.array([pp.tx, pp.ty, pp.tz])
    pp.wbbox = (
        float(wc[:, 0].min()), float(wc[:, 0].max()),
        float(wc[:, 1].min()), float(wc[:, 1].max()),
        float(wc[:, 2].min()), float(wc[:, 2].max()),
    )


def apply_rigid_yup(pp: PlacedPart, R_yup: np.ndarray, pivot_yup: np.ndarray) -> None:
    """Apply rigid rotation R_yup about pivot_yup in-place to a PlacedPart (stored in LDraw Y-down)."""
    p_yup = np.array([pp.tx, -pp.ty, pp.tz], dtype=float)
    p_new = pivot_yup + R_yup @ (p_yup - pivot_yup)
    R_ld_delta = yup_rot_to_ldraw_rot(R_yup)
    R_old = np.array(pp.rot, dtype=float).reshape(3, 3)
    R_new = R_ld_delta @ R_old
    pp.tx, pp.ty, pp.tz = float(p_new[0]), float(-p_new[1]), float(p_new[2])
    pp.rot = tuple(float(v) for v in R_new.reshape(9))
    _recompute_wbbox(pp)


def set_link_placement(pp: PlacedPart, p0_yup: Tuple[float, float, float], p1_yup: Tuple[float, float, float], hint_yup: Tuple[float, float, float]) -> None:
    tx, ty_up, tz, r_lk = link_from_to(p0_yup, p1_yup, normal_hint_ld=hint_yup)
    pp.tx, pp.ty, pp.tz = float(tx), float(-ty_up), float(tz)
    pp.rot = tuple(float(v) for v in r_lk)
    _recompute_wbbox(pp)


def build_flapped_dx_head(flap_deg: float, include_blades: bool = False) -> Tuple[LDrawModel, Dict]:
    """Build DX Rotor Head with exact gimbal flapping = flap_deg (around nacelle X-axis at Trunnion center)."""
    base = bld.build_aw609_mechanics()
    X0 = 1000.0
    Y_TRUN = 600.0
    Y_BLADE = 620.0
    Y_MIXER = 680.0
    pivot = np.array([X0, Y_TRUN, 0.0], dtype=float)
    R_gim = rot_x_yup(flap_deg)
    tan_d3 = math.tan(math.radians(15.0))

    sub = LDrawModel(title=f"AW609 DX Yoke Gimbal Flap {flap_deg:+.1f} deg", author="Antigravity LEGO CAD")

    # Keep DX rotor head + upper mixer + top of mast/swashplate
    for pp in base.parts:
        if pp.section not in ("DX Powertrain", "DX Controls", "DX Rotor Head", "DX Upper Mixer"):
            continue
        if (not include_blades) and pp.part_key == "99013p02":
            continue
        # Keep everything from Y_up >= 490 (above 28T rotating deck up to Collective Head)
        if (-pp.wbbox[3]) < 490.0:
            continue
        sub.parts.append(copy.deepcopy(pp))

    phi_t0 = math.radians(90.0 - math.degrees(math.atan2(60.0, 40.0)))
    r_yoke_db = math.hypot(40.0, 60.0)

    # Precompute per-blade transforms & diagnostics
    diag = {
        "flap_deg": flap_deg,
        "dogbones": [],
        "pitch_links": [],
        "yoke_ring_shift_ldu": 60.0 * math.sin(math.radians(flap_deg)),
    }

    blade_R: Dict[int, np.ndarray] = {}
    blade_pivot: Dict[int, np.ndarray] = {}
    horn_ball_new: Dict[int, np.ndarray] = {}

    for k in range(3):
        phi_t = math.radians(k * 120.0) + phi_t0
        phi_b = math.radians(k * 120.0 + 90.0)
        phi_p = math.radians(k * 120.0 + 60.0)
        bx, bz = math.cos(phi_b), math.sin(phi_b)

        p_trun = np.array([X0 + 40.0 * math.cos(phi_t), Y_TRUN, 40.0 * math.sin(phi_t)])
        p_yoke0 = np.array([X0 + r_yoke_db * bx, Y_TRUN, r_yoke_db * bz])
        p_yoke1 = pivot + R_gim @ (p_yoke0 - pivot)

        v0 = p_yoke0 - p_trun
        v1 = p_yoke1 - p_trun
        L0 = float(np.linalg.norm(v0))
        L1 = float(np.linalg.norm(v1))
        cone_deg = math.degrees(math.acos(np.clip(np.dot(v0, v1) / (L0 * L1), -1.0, 1.0)))
        # Angle of link relative to trunnion ball stem (+Y) and yoke ball stem (R_gim @ +Y)
        u_link = v1 / L1
        stem_t = np.array([0.0, 1.0, 0.0])
        stem_y = R_gim @ np.array([0.0, 1.0, 0.0])
        tilt_at_trun = abs(90.0 - math.degrees(math.acos(np.clip(np.dot(u_link, stem_t), -1.0, 1.0))))
        tilt_at_yoke = abs(90.0 - math.degrees(math.acos(np.clip(np.dot(u_link, stem_y), -1.0, 1.0))))

        diag["dogbones"].append({
            "k": k,
            "L0_ldu": round(L0, 3),
            "L1_ldu": round(L1, 3),
            "delta_L_ldu": round(L1 - L0, 3),
            "delta_L_mm": round((L1 - L0) * 0.4, 3),
            "link_swing_deg": round(cone_deg, 2),
            "ball_tilt_trun_deg": round(tilt_at_trun, 2),
            "ball_tilt_yoke_deg": round(tilt_at_yoke, 2),
            "p_trun": tuple(p_trun),
            "p_yoke1": tuple(p_yoke1),
        })

        # Exact physical delta-3 pitch-flap coupling: solve blade feathering angle theta_d3 so rigid 6610 pitch link
        # maintains its EXACT 60.000 LDU ball-to-ball length between stationary mixer end & flapping pitch horn!
        u_bld_world = R_gim @ np.array([bx, 0.0, bz])
        blade_pivot[k] = pivot + R_gim @ (np.array([X0, Y_BLADE, 0.0]) - pivot)
        p_h0 = np.array([X0 + 80.0 * math.cos(phi_p), Y_BLADE, 80.0 * math.sin(phi_p)])
        p_h_gim = pivot + R_gim @ (p_h0 - pivot)
        p_mix_p = np.array([X0 + 80.0 * math.cos(phi_p), Y_MIXER, 80.0 * math.sin(phi_p)])

        # Binary / bisection search on theta in [-45°, +45°] for |p_h(theta) - p_mix_p| = 60.000 LDU
        def _pl_err(th: float) -> float:
            ph = blade_pivot[k] + rot_axis_yup(u_bld_world, th) @ (p_h_gim - blade_pivot[k])
            return float(np.linalg.norm(ph - p_mix_p)) - 60.0

        lo_t, hi_t = math.radians(-40.0), math.radians(40.0)
        # Note: +th raises p_h (+Y), shortening distance to p_mix_p above -> err decreases with th
        if _pl_err(lo_t) * _pl_err(hi_t) <= 0.0:
            for _ in range(50):
                mid = 0.5 * (lo_t + hi_t)
                if _pl_err(mid) > 0.0:
                    lo_t = mid
                else:
                    hi_t = mid
            theta_d3 = 0.5 * (lo_t + hi_t)
        else:
            theta_d3 = -tan_d3 * math.radians(flap_deg) * math.sin(phi_b)

        R_feath = rot_axis_yup(u_bld_world, theta_d3)
        blade_R[k] = R_feath
        p_h_final = blade_pivot[k] + R_feath @ (p_h_gim - blade_pivot[k])
        horn_ball_new[k] = p_h_final

        pl_len = float(np.linalg.norm(p_h_final - p_mix_p))
        diag["pitch_links"].append({
            "k": k,
            "L0_ldu": 60.0,
            "L1_ldu": round(pl_len, 3),
            "delta_L_mm": round((pl_len - 60.0) * 0.4, 3),
            "theta_d3_deg": round(math.degrees(theta_d3), 2),
            "p_top": tuple(p_mix_p),
            "p_bot": tuple(p_h_final),
        })

    # Apply transforms to all moving parts in sub
    for pp in sub.parts:
        sh = pp.custom_shape
        if not sh.startswith("DX_"):
            continue
        body = sh[3:]

        # Yoke rigid parts (including yoke_db_ball_0..2!)
        if body.startswith("yoke_"):
            apply_rigid_yup(pp, R_gim, pivot)
            continue

        # Blade + pitch horn parts (gimbal + exact rigid-link delta-3 feathering!)
        for k in range(3):
            if body.endswith(f"_{k}") and (
                body.startswith("blade_")
                or body.startswith("pitch_horn_")
                or body.startswith("horn_ball_")
            ):
                apply_rigid_yup(pp, R_gim, pivot)
                apply_rigid_yup(pp, blade_R[k], blade_pivot[k])
                break
            if body == f"dogbone_6610_{k}":
                db = diag["dogbones"][k]
                set_link_placement(pp, db["p_trun"], db["p_yoke1"], (0.0, 1.0, 0.0))
                break
            if body == f"pitch_link_6610_{k}":
                pl = diag["pitch_links"][k]
                phi_piv = math.radians(k * 120.0 + 30.0)
                set_link_placement(pp, pl["p_top"], pl["p_bot"], (math.cos(phi_piv), 0.0, math.sin(phi_piv)))
                break

    # Run full 3D OBB SAT collision audit on the flapped assembly!
    overlaps = v22_common.audit_technic_obb_collisions(sub, extra_allowed_fn=bld._aw609_extra_allowed)
    diag["obb_overlap_count"] = len(overlaps)
    diag["obb_overlaps"] = overlaps
    return sub, diag


def export_filtered_ldr(model: LDrawModel, pred, path: str) -> int:
    m = LDrawModel(title=model.title, author=model.author)
    for pp in model.parts:
        if pred(pp):
            m.parts.append(pp)
    m.export_ldraw(path)
    return len(m.parts)


def main() -> None:
    out_dir = os.path.join(_REPO_ROOT, "aw609", "m1_mechanics_bench")
    os.makedirs(out_dir, exist_ok=True)

    print("=== AW609 YOKE GIMBAL FLAPPING KINEMATIC & 3D OBB COLLISION AUDIT ===")
    models_by_deg = {}
    for deg in (0.0, 6.0, 11.0):
        m_flap, diag = build_flapped_dx_head(deg, include_blades=False)
        models_by_deg[deg] = (m_flap, diag)
        print(f"\n--- Flapping = {deg:+.1f} deg ---")
        print(f"  Yoke lower ring lateral shift at Y=540 : {diag['yoke_ring_shift_ldu']:+.2f} LDU ({diag['yoke_ring_shift_ldu']*0.4:+.2f} mm)")
        for db in diag["dogbones"]:
            print(
                f"  Dog-Bone 6610 #{db['k']}: L={db['L1_ldu']:.3f} LDU (ΔL={db['delta_L_ldu']:+.3f} LDU / {db['delta_L_mm']:+.2f} mm), "
                f"ball tilt trun={db['ball_tilt_trun_deg']:.1f}°, yoke={db['ball_tilt_yoke_deg']:.1f}°"
            )
        for pl in diag["pitch_links"]:
            print(
                f"  Pitch Link 6610 #{pl['k']}: L={pl['L1_ldu']:.3f} LDU (ΔL={pl['delta_L_mm']:+.2f} mm), δ3 pitch={pl['theta_d3_deg']:+.2f}°"
            )
        print(f"  3D OBB SAT Overlaps at {deg:+.1f}° : {diag['obb_overlap_count']}")
        for ov in diag["obb_overlaps"]:
            print("    OVERLAP:", ov)

    # Render crisp LeoCAD real-mesh detail sheet (6 panels: 3x2!)
    def pred_yoke_core(p: PlacedPart) -> bool:
        sh = p.custom_shape
        return (
            sh.startswith("DX_yoke_")
            or sh.startswith("DX_dogbone_")
            or sh.startswith("DX_trun")
            or sh.startswith("DX_splined_")
            or sh.startswith("DX_coll_xfer_rod_")
            or sh in ("DX_mast_hi_axle", "DX_upper_guide_axle", "DX_coll_lo_spider")
        )

    panels = [
        (0.0,  pred_yoke_core, (10, 90),  "1. YOKE + TRUNNION + DOG-BONE: 0° (PIANO NEUTRO · VISTA LATERALE)"),
        (6.0,  pred_yoke_core, (10, 90),  "2. FLAPPEGGIO +6° (VISTA LATERALE PURA · MAST FISSO, YOKE INCLINATO)"),
        (11.0, pred_yoke_core, (10, 90),  "3. FLAPPEGGIO MAX +11° (VISTA LATERALE · CONTROLLO LUCI ANELLO/ASTE)"),
        (11.0, pred_yoke_core, (68, 30),  "4. FLAPPEGGIO +11° DALL'ALTO: ANELLO APERTO, TRUNNION & 3x DOG-BONE 6610"),
        (11.0, pred_yoke_core, (24, 38),  "5. FLAPPEGGIO +11° ISO 3/4: DETTAGLIO SNODI SFERICI 6628 & DOG-BONE 6610"),
        (11.0, lambda p: True, (18, 42),  "6. TESTA ROTORE COMPLETA A +11° (CON MIXER VERDE, CICLICO & PITCH LINKS)"),
    ]

    imgs = []
    with tempfile.TemporaryDirectory() as tmp:
        for idx, (deg, pred, angles, title) in enumerate(panels):
            m_flap, _ = models_by_deg[deg]
            ldr_p = os.path.join(tmp, f"yoke_flap_{idx}.ldr")
            png_p = os.path.join(out_dir, f"aw609_yoke_flap_panel_{idx+1}.png")
            n = export_filtered_ldr(m_flap, pred, ldr_p)
            rl.render_view(ldr_p, png_p, width=1050, height=760, camera_angles=angles)
            imgs.append((title, png_p, n))
            print(f"Rendered panel {idx+1} ({n} parts): {png_p}")

    # Compose 3x2 high-res verification sheet
    pw, ph = 840, 608
    hdr, pad = 52, 12
    sheet = Image.new("RGB", (pw * 3 + pad * 4, ph * 2 + pad * 3 + hdr), (240, 244, 249))
    draw = ImageDraw.Draw(sheet)
    draw.rectangle([0, 0, sheet.width, hdr], fill=(15, 23, 42))
    draw.text(
        (18, 16),
        "Leonardo AW609 — Verifica Gimbal Yoke & 3x Dog-Bone 6610 sotto Flappeggio Reale (0° / +6° / +11° · LeoCAD .dat Reali)",
        fill=(248, 250, 252),
    )
    for idx, (title, p_img, _) in enumerate(imgs):
        im = Image.open(p_img).convert("RGB").resize((pw, ph), Image.Resampling.LANCZOS)
        col, row = idx % 3, idx // 3
        x0 = pad + col * (pw + pad)
        y0 = hdr + pad + row * (ph + pad)
        sheet.paste(im, (x0, y0))
        draw.rectangle([x0, y0, x0 + pw, y0 + ph], outline=(148, 163, 184), width=2)
        draw.rectangle([x0 + 6, y0 + 6, x0 + pw - 6, y0 + 32], fill=(15, 23, 42))
        draw.text((x0 + 14, y0 + 13), title, fill=(250, 204, 21))

    out_sheet = os.path.join(out_dir, "aw609_m1_yoke_gimbal_flapping_sheet.png")
    sheet.save(out_sheet)
    print(f"Saved 3x2 Yoke Gimbal Flapping Sheet: {out_sheet}")


if __name__ == "__main__":
    main()
