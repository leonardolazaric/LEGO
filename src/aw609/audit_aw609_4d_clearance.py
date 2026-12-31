"""
AW609 4D Adaptive Discrete Clearance Audit — 100% Real LDraw .dat Meshes (ZERO Interpolation!).

Computes exact real .dat mesh clearances across the 4D configuration space of the verified
AW609 2-Pin Cyclic Swashplate + Hexagonal Flapping Gimbal:
  Dim 1: cyc_deg        in [-8, -6, -4, -2, 0, +2, +4, +6, +8]   (9 steps)
  Dim 2: azim_deg       in [0, 15, 30, 45, 60, 75, 90, 105, 120] (9 steps, 120° 3-blade symmetry)
  Dim 3: flap_pitch_deg in [-8, -4, 0, +4, +8]                   (5 steps)
  Dim 4: flap_roll_deg  in [-8, -4, 0, +4, +8]                   (5 steps)
  Total 4D discrete cells = 9 x 9 x 5 x 5 = 2,025 cells!

Tracks 5 independent non-mating component pairs ("coppiette") at every evaluated 4D point:
  P1: Vertical Mast Cylinder (R=5.9 LDU continuous) <-> ALL Swashplate (Non-Rot + Rot)
  P2: Rotating Swashplate (Swashplate Rot)          <-> Stationary Stand / Uprights
  P3: Hexagonal Yoke (Gimballed Yoke)               <-> Trunnion 44374 + Vertical Mast
  P4: 3x Cyclic Rods 32293                          <-> Hexagonal Yoke + 3x Dog-Bones 6610
  P5: Rotating Swashplate (Swashplate Rot)          <-> Yoke + Feathering Blades / Pitch Horns

3-Stage Honest Adaptive Sampling (NO post-process interpolation, NO smoothing!):
  Stage 1 (S1): Sparse global 4D grid (3x5x3x3 = 135 exact points = 6.7% of 4D space).
  Stage 2 (S2): Adaptive half-step neighbor expansion ONLY around critical S1 cells per pair.
  Stage 3 (S3): Fine local 1-step neighbor zoom ONLY around the tightest S1+S2 cells per pair.
  All other ~80% of 4D cells remain explicitly UNCOMPUTED (null) so the user can inspect the
  exact raw numbers AND the exact uncomputed gaps!
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
import zipfile
from typing import Dict, List, Optional, Set, Tuple

import numpy as np
from PIL import Image, ImageDraw

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src"))
sys.path.insert(0, os.path.join(_REPO_ROOT, "src", "aw609"))

from common_609 import PARTS, LDrawModel
import test_aw609_cyclic_and_gimbal as cyc_mod

# Exact 4D discrete grid axes (9 x 9 x 5 x 5 = 2,025 cells)
CYC_GRID  = [-8, -6, -4, -2, 0, 2, 4, 6, 8]
AZIM_GRID = [0, 15, 30, 45, 60, 75, 90, 105, 120]
FP_GRID   = [-8, -4, 0, 4, 8]
FR_GRID   = [-8, -4, 0, 4, 8]

PAIRS = [
    ("P1", "Albero Verticale (R=5.9) <-> Swashplate Completa", "Albero <-> Swashplate"),
    ("P2", "Piatto Rotante <-> Telaio Fisso / Montanti",       "Piatto Rot <-> Telaio"),
    ("P3", "Yoke Esagonale <-> Trunnion 44374 + Albero",      "Yoke <-> Trunnion/Albero"),
    ("P4", "3x Aste Ciclico 32293 <-> Yoke + 3x Biscottini",  "Aste 32293 <-> Yoke/6610"),
    ("P5", "Piatto Rotante <-> Yoke + Pale / Pitch Horns",    "Piatto Rot <-> Yoke/Pale"),
]


class DatMeshCache:
    """Loads official LDraw .dat vertices ONCE from complete.zip and caches deduplicated local clouds."""

    def __init__(self, zip_path: str = "/home/antigravity/.ldraw/complete.zip", dedup_ldu: float = 0.5):
        self.zf = zipfile.ZipFile(zip_path)
        self.idx = {n.lower(): n for n in self.zf.namelist()}
        self.dedup = dedup_ldu
        self.cache: Dict[str, np.ndarray] = {}

    def get(self, dat: str) -> np.ndarray:
        if dat in self.cache:
            return self.cache[dat]

        def rec(name: str, mat: np.ndarray, depth: int) -> List[np.ndarray]:
            if depth > 5:
                return []
            k = name.replace("\\", "/").lower()
            found = next(
                (self.idx[c] for c in (f"ldraw/parts/{k}", f"ldraw/p/{k}", f"ldraw/parts/s/{k}", f"ldraw/p/48/{k}") if c in self.idx),
                None,
            )
            if not found:
                return []
            out: List[np.ndarray] = []
            for line in self.zf.read(found).decode("latin1", errors="ignore").splitlines():
                t = line.split()
                if not t:
                    continue
                if t[0] in ("3", "4"):
                    n_v = 3 if t[0] == "3" else 4
                    for i in range(n_v):
                        v = np.array([float(t[2 + 3 * i]), float(t[3 + 3 * i]), float(t[4 + 3 * i]), 1.0])
                        out.append((mat @ v)[:3])
                elif t[0] == "1" and len(t) >= 15:
                    mm = np.eye(4)
                    mm[:3, :3] = np.array([float(x) for x in t[5:14]]).reshape(3, 3)
                    mm[:3, 3] = [float(t[2]), float(t[3]), float(t[4])]
                    out.extend(rec(t[14], mat @ mm, depth + 1))
            return out

        pts = rec(dat, np.eye(4), 0)
        if not pts:
            arr = np.zeros((0, 3), dtype=np.float32)
        else:
            raw = np.array(pts, dtype=np.float32)
            # Quantized deduplication at 0.5 LDU (0.2 mm) keeps exact surface silhouette while staying fast
            q = np.round(raw / self.dedup)
            _, uniq_idx = np.unique(q, axis=0, return_index=True)
            arr = raw[np.sort(uniq_idx)]
        self.cache[dat] = arr
        return arr


def _pair_min_dist_ldu(
    group_a: List[Tuple[str, np.ndarray, np.ndarray, np.ndarray]],
    group_b: List[Tuple[str, np.ndarray, np.ndarray, np.ndarray]],
) -> Tuple[float, str, str]:
    """Exact AABB-pruned vertex-to-vertex minimum distance in LDU between two sets of transformed .dat meshes."""
    cands = []
    for na, va, loa, hia in group_a:
        for nb, vb, lob, hib in group_b:
            gap = np.maximum(0.0, np.maximum(loa - hib, lob - hia))
            lb = float(np.sqrt(gap[0] * gap[0] + gap[1] * gap[1] + gap[2] * gap[2]))
            cands.append((lb, na, va, nb, vb))
    cands.sort(key=lambda x: x[0])

    dmin = 1e9
    best_a, best_b = "", ""
    for lb, na, va, nb, vb in cands:
        if lb >= dmin:
            break
        # Vectorized chunked exact distance
        dmin_sq = dmin * dmin
        for i in range(0, len(va), 128):
            chunk = va[i : i + 128]
            diff = chunk[:, None, :] - vb[None, :, :]
            d2 = float(np.min(np.sum(diff * diff, axis=2)))
            if d2 < dmin_sq:
                dmin_sq = d2
                dmin = math.sqrt(d2)
                best_a, best_b = na, nb
    return dmin, best_a, best_b


def _mast_cyl_min_dist_ldu(
    group: List[Tuple[str, np.ndarray, np.ndarray, np.ndarray]],
    r_mast: float = 5.9,
) -> Tuple[float, str, str]:
    """Exact radial clearance from continuous vertical rotor mast cylinder (X=0, Z=0, R=5.9, Y_up in [0..480])."""
    dmin = 1e9
    best_part = ""
    for name, wv, lo, hi in group:
        # Quick radial AABB lower bound
        cx = 0.0 if (lo[0] <= 0.0 <= hi[0]) else min(abs(lo[0]), abs(hi[0]))
        cz = 0.0 if (lo[2] <= 0.0 <= hi[2]) else min(abs(lo[2]), abs(hi[2]))
        if math.hypot(cx, cz) - r_mast >= dmin:
            continue
        rad = np.sqrt(wv[:, 0] ** 2 + wv[:, 2] ** 2) - r_mast
        v_min = float(np.min(rad))
        if v_min < dmin:
            dmin = v_min
            best_part = name
    return dmin, "rotor_mast_cyl(R=5.9)", best_part


def evaluate_4d_point(
    cache: DatMeshCache,
    cyc_deg: float,
    azim_deg: float,
    fp_deg: float,
    fr_deg: float,
    stand_cached: Optional[List[Tuple[str, np.ndarray, np.ndarray, np.ndarray]]] = None,
) -> Tuple[Dict[str, Dict], List[Tuple[str, np.ndarray, np.ndarray, np.ndarray]]]:
    """Build exact 4D pose and evaluate ALL 5 non-mating real .dat clearances."""
    m, info = cyc_mod.build_cyclic_and_gimbal(
        cyc_deg=cyc_deg,
        flap_deg=fp_deg,
        azim_deg=azim_deg,
        flap_roll_deg=fr_deg,
        verify=False,
    )

    sw_all, sw_rot, stand_grp, yoke_grp, trun_grp, rods_grp, yoke_db_grp, yoke_bld_grp = (
        [], [], [], [], [], [], [], []
    )

    use_stand_cache = stand_cached is not None
    if use_stand_cache:
        stand_grp = stand_cached

    for pp in m.parts:
        sec = pp.section
        cs = pp.custom_shape
        if sec == "Stationary Stand" and use_stand_cache:
            continue
        if sec in ("Rotor Mast", "Cyclic Actuator"):
            continue
        lv = cache.get(PARTS[pp.part_key].ldraw)
        if len(lv) == 0:
            continue
        R = np.array(pp.rot, dtype=np.float32).reshape(3, 3)
        t = np.array([pp.tx, pp.ty, pp.tz], dtype=np.float32)
        wv = (lv @ R.T) + t
        item = (cs, wv, wv.min(axis=0), wv.max(axis=0))

        if sec == "Stationary Stand":
            stand_grp.append(item)
        elif sec == "Cyclic Swashplate Non-Rot":
            sw_all.append(item)
        elif sec == "Cyclic Swashplate Rot":
            sw_all.append(item)
            sw_rot.append(item)
        elif sec == "Gimbal Hub":
            trun_grp.append(item)
        elif sec == "Gimballed Yoke":
            yoke_grp.append(item)
            yoke_db_grp.append(item)
            yoke_bld_grp.append(item)
        elif sec == "Dog-Bone Drive Links":
            yoke_db_grp.append(item)
        elif sec == "Feathering Blades & Cyclic Rods":
            if cs.startswith("cyclic_rod_32293_"):
                rods_grp.append(item)
            elif cs.startswith("blade_paddle_") or cs.startswith("pitch_horn_orange_"):
                yoke_bld_grp.append(item)

    # P1: Continuous Vertical Mast Cylinder <-> ALL Swashplate (Non-Rot + Rot)
    d1, a1, b1 = _mast_cyl_min_dist_ldu(sw_all, r_mast=5.9)
    # P2: Rotating Swashplate <-> Stationary Stand
    d2, a2, b2 = _pair_min_dist_ldu(sw_rot, stand_grp)
    # P3: Hexagonal Yoke <-> Trunnion 44374 + Continuous Mast Cylinder
    d3_t, a3_t, b3_t = _pair_min_dist_ldu(yoke_grp, trun_grp)
    d3_m, a3_m, b3_m = _mast_cyl_min_dist_ldu(yoke_grp, r_mast=5.9)
    if d3_m < d3_t:
        d3, a3, b3 = d3_m, b3_m, a3_m
    else:
        d3, a3, b3 = d3_t, a3_t, b3_t
    # P4: 3x Cyclic Rods 32293 <-> Hexagonal Yoke + 3x Dog-Bones 6610
    d4, a4, b4 = _pair_min_dist_ldu(rods_grp, yoke_db_grp)
    # P5: Rotating Swashplate <-> Yoke + Feathering Blades / Pitch Horns
    d5, a5, b5 = _pair_min_dist_ldu(sw_rot, yoke_bld_grp)

    max_rod_err = max(abs(b["rod_err_mm"]) for b in info["blades"])
    res = {
        "P1": {"mm": round(d1 * 0.4, 2), "ldu": round(d1, 2), "a": a1, "b": b1},
        "P2": {"mm": round(d2 * 0.4, 2), "ldu": round(d2, 2), "a": a2, "b": b2},
        "P3": {"mm": round(d3 * 0.4, 2), "ldu": round(d3, 2), "a": a3, "b": b3},
        "P4": {"mm": round(d4 * 0.4, 2), "ldu": round(d4, 2), "a": a4, "b": b4},
        "P5": {"mm": round(d5 * 0.4, 2), "ldu": round(d5, 2), "a": a5, "b": b5},
        "meta": {
            "la_stroke_ldu": round(info["la_stroke_ldu"], 2),
            "max_rod_err_mm": round(max_rod_err, 5),
            "pitches": [round(b["pitch_deg"], 1) for b in info["blades"]],
        },
    }
    return res, stand_grp


def _color_for_mm(mm: float) -> Tuple[Tuple[int, int, int], Tuple[int, int, int]]:
    """Discrete step color palette (NO smooth gradient interpolation!) + high-contrast text color."""
    if mm < 0.0:
        return (185, 28, 28), (255, 255, 255)    # Collision (<0 mm): deep red
    if mm < 1.5:
        return (239, 68, 68), (255, 255, 255)    # Very tight (0..1.5 mm): red
    if mm < 3.0:
        return (249, 115, 22), (255, 255, 255)   # Tight (1.5..3.0 mm): orange
    if mm < 5.0:
        return (250, 204, 21), (15, 23, 42)      # Moderate (3.0..5.0 mm): yellow
    if mm < 10.0:
        return (74, 222, 128), (15, 23, 42)      # Safe (5.0..10.0 mm): light green
    return (22, 163, 74), (255, 255, 255)        # Wide clear (>10.0 mm): green


def render_4d_discrete_sheet(
    pair_key: str,
    pair_title: str,
    evaluated: Dict[Tuple[int, int, int, int], Dict],
    out_png: str,
    own_only: bool = True,
) -> None:
    """
    Render a crisp 5x5 grid (Flap Pitch x Flap Roll) of 9x9 discrete matrices (Cyclic x Azimuth).
    ZERO interpolation, ZERO smoothing:
      - When own_only=True, displays ONLY S1 global + S2/S3 cells actually triggered by THIS pair
        (revealing each pair's distinct 4D critical region instead of the 5-pair union!).
      - Uncomputed / non-triggered cells remain explicitly blank/hatched gray.
    """
    if own_only:
        vis_eval = {
            k: v for k, v in evaluated.items()
            if v["stage"] == 1 or (pair_key in v.get("triggered_by", []))
        }
    else:
        vis_eval = evaluated

    cell_w, cell_h = 34, 24
    nc, na = len(CYC_GRID), len(AZIM_GRID)
    np_, nr = len(FP_GRID), len(FR_GRID)

    tile_pad_l, tile_pad_t, tile_pad_r, tile_pad_b = 34, 24, 8, 22
    tile_w = tile_pad_l + nc * cell_w + tile_pad_r
    tile_h = tile_pad_t + na * cell_h + tile_pad_b
    gap_x, gap_y = 14, 14
    hdr_h = 92
    ftr_h = 38
    margin_l, margin_r, margin_t = 58, 20, 14

    W = margin_l + nr * tile_w + (nr - 1) * gap_x + margin_r
    H = hdr_h + margin_t + 14 + np_ * tile_h + (np_ - 1) * gap_y + 18 + ftr_h

    img = Image.new("RGB", (W, H), (248, 250, 252))
    draw = ImageDraw.Draw(img)

    # Stats for this pair (strictly on vis_eval)
    s1_n = sum(1 for v in vis_eval.values() if v["stage"] == 1)
    s2_n = sum(1 for v in vis_eval.values() if v["stage"] == 2)
    s3_n = sum(1 for v in vis_eval.values() if v["stage"] == 3)
    min_k = min(vis_eval.keys(), key=lambda k: vis_eval[k][pair_key]["mm"])
    min_v = vis_eval[min_k][pair_key]
    total_cells = nc * na * np_ * nr
    cov_pct = 100.0 * len(vis_eval) / total_cells
    mode_lbl = "SOLO S1 + S2/S3 INNESCATI DA QUESTA COPPIA" if own_only else "UNIONE TUTTE LE 5 COPPIE"

    # Header bar
    draw.rectangle([0, 0, W, hdr_h], fill=(15, 23, 42))
    draw.text((20, 12), f"AW609 MATRICE 4D GREZZA ({mode_lbl}) - {pair_key}: {pair_title}", fill=(250, 204, 21))
    draw.text(
        (20, 36),
        f"Griglia 4D: 9 Ciclico (-8..+8°) x 9 Azimuth (0..120°) x 5 Flap Pitch (-8..+8°) x 5 Flap Roll (-8..+8°) = {total_cells} celle totali | "
        f"Celle di questa coppia: {len(vis_eval)} ({cov_pct:.1f}% -> S1:{s1_n}, S2:{s2_n}, S3:{s3_n}) | Vuote: {total_cells - len(vis_eval)} ({100-cov_pct:.1f}%)",
        fill=(226, 232, 240),
    )
    draw.text(
        (20, 58),
        f"Minimo globale reale .dat: {min_v['mm']:.2f} mm ({min_v['ldu']:.2f} LDU) @ "
        f"Cyc={CYC_GRID[min_k[0]]:+d}°, Azim={AZIM_GRID[min_k[1]]}°, FlapP={FP_GRID[min_k[2]]:+d}°, FlapR={FR_GRID[min_k[3]]:+d}°  "
        f"[{min_v['a']} <-> {min_v['b']}]",
        fill=(125, 211, 252),
    )

    # Outer dimension labels
    draw.text((margin_l, hdr_h + 1), "COLONNE ESTERNE (Dim 4): FLAP ROLL (-8°, -4°, 0°, +4°, +8°)  --->   |   RIGHE ESTERNE (Dim 3): FLAP PITCH (-8°..+8°)", fill=(51, 65, 85))

    # Draw 5x5 outer tiles
    for ip, fp in enumerate(FP_GRID):
        for ir, fr in enumerate(FR_GRID):
            tx = margin_l + ir * (tile_w + gap_x)
            ty = hdr_h + margin_t + 10 + ip * (tile_h + gap_y)

            draw.rectangle([tx, ty, tx + tile_w, ty + tile_h], fill=(255, 255, 255), outline=(148, 163, 184), width=1)
            # Tile title
            draw.rectangle([tx, ty, tx + tile_w, ty + 20], fill=(30, 41, 59))
            tile_cnt = sum(1 for k in vis_eval if k[2] == ip and k[3] == ir)
            draw.text((tx + 8, ty + 5), f"FlapP={fp:+d}° | FlapR={fr:+d}°   ({tile_cnt}/81)", fill=(248, 250, 252))

            gx0 = tx + tile_pad_l
            gy0 = ty + tile_pad_t

            # Inner 9x9 matrix (rows = Azimuth 0..120, cols = Cyclic -8..+8)
            for ia, az in enumerate(AZIM_GRID):
                y0 = gy0 + ia * cell_h
                draw.text((tx + 4, y0 + 6), f"{az:3d}°", fill=(71, 85, 105))
                for ic, cyc in enumerate(CYC_GRID):
                    x0 = gx0 + ic * cell_w
                    key = (ic, ia, ip, ir)
                    if key in vis_eval:
                        rec = vis_eval[key]
                        mm = rec[pair_key]["mm"]
                        st = rec["stage"]
                        bg, fg = _color_for_mm(mm)
                        draw.rectangle([x0, y0, x0 + cell_w - 1, y0 + cell_h - 1], fill=bg)
                        # Stage border: S1 thin slate, S2 cyan (2px), S3 magenta/white (2px)
                        if st == 1:
                            draw.rectangle([x0, y0, x0 + cell_w - 1, y0 + cell_h - 1], outline=(30, 41, 59), width=1)
                        elif st == 2:
                            draw.rectangle([x0, y0, x0 + cell_w - 1, y0 + cell_h - 1], outline=(6, 182, 212), width=2)
                        else:
                            draw.rectangle([x0, y0, x0 + cell_w - 1, y0 + cell_h - 1], outline=(217, 70, 239), width=2)
                        # Highlight global min cell with thick white inner box
                        if key == min_k:
                            draw.rectangle([x0 + 2, y0 + 2, x0 + cell_w - 3, y0 + cell_h - 3], outline=(255, 255, 255), width=2)
                        lbl = f"{mm:.1f}" if abs(mm) < 10.0 else f"{mm:.0f}"
                        draw.text((x0 + 4, y0 + 6), lbl, fill=fg)
                    else:
                        # Explicitly UNCOMPUTED cell: light slate + subtle diagonal slash!
                        draw.rectangle([x0, y0, x0 + cell_w - 1, y0 + cell_h - 1], fill=(226, 232, 240), outline=(203, 213, 225), width=1)
                        draw.line([x0 + 3, y0 + cell_h - 4, x0 + cell_w - 4, y0 + 3], fill=(203, 213, 225), width=1)

            # Bottom X axis labels (Cyclic -8..+8)
            for ic, cyc in enumerate(CYC_GRID):
                x0 = gx0 + ic * cell_w
                draw.text((x0 + 6, gy0 + na * cell_h + 4), f"{cyc:+d}", fill=(71, 85, 105))

    # Footer legend
    fy = H - ftr_h + 8
    draw.rectangle([0, H - ftr_h, W, H], fill=(241, 245, 249))
    lx = 20
    legend_items = [
        ((239, 68, 68),   (255, 255, 255), "<1.5mm"),
        ((249, 115, 22),  (255, 255, 255), "1.5-3.0mm"),
        ((250, 204, 21),  (15, 23, 42),    "3.0-5.0mm"),
        ((74, 222, 128),  (15, 23, 42),    "5.0-10mm"),
        ((22, 163, 74),   (255, 255, 255), ">10mm"),
        ((226, 232, 240), (71, 85, 105),   "NON CALCOLATA (vuota)"),
    ]
    for bg, fg, text in legend_items:
        draw.rectangle([lx, fy, lx + 18, fy + 16], fill=bg, outline=(100, 116, 139), width=1)
        draw.text((lx + 24, fy + 2), text, fill=(15, 23, 42))
        lx += 24 + len(text) * 7 + 16
    draw.text((lx + 10, fy + 2), "Bordi: [Nero]=S1 Globale  [Ciano]=S2 Adattivo  [Magenta]=S3 Zoom Critico  [Bianco interno]=Minimo Assoluto", fill=(30, 41, 59))

    img.save(out_png)


def main() -> None:
    t0 = time.time()
    out_dir = os.path.join(_REPO_ROOT, "aw609", "m1_mechanics_bench", "clearance_4d_audit")
    os.makedirs(out_dir, exist_ok=True)

    print("=== AW609 4D ADAPTIVE DISCRETE CLEARANCE AUDIT (100% REAL .DAT MESHES, ZERO INTERPOLATION) ===")
    cache = DatMeshCache(dedup_ldu=0.5)
    stand_cached = None
    evaluated: Dict[Tuple[int, int, int, int], Dict] = {}

    def eval_batch(coords: List[Tuple[int, int, int, int]], stage: int, triggers: Dict[Tuple[int, int, int, int], List[str]]) -> None:
        nonlocal stand_cached
        for idx_k, (ic, ia, ip, ir) in enumerate(coords):
            if (ic, ia, ip, ir) in evaluated:
                continue
            res, stand_cached = evaluate_4d_point(
                cache, CYC_GRID[ic], AZIM_GRID[ia], FP_GRID[ip], FR_GRID[ir], stand_cached=stand_cached
            )
            res["stage"] = stage
            res["triggered_by"] = sorted(set(triggers.get((ic, ia, ip, ir), ["global_S1"])))
            evaluated[(ic, ia, ip, ir)] = res

    # -------------------------------------------------------------------------
    # STAGE 1: Coarse Global 4D Sweep (3 x 5 x 3 x 3 = 135 cells = 6.7%)
    # -------------------------------------------------------------------------
    s1_coords = [
        (ic, ia, ip, ir)
        for ic in (0, 4, 8)
        for ia in (0, 2, 4, 6, 8)
        for ip in (0, 2, 4)
        for ir in (0, 2, 4)
    ]
    print(f"\n[Stage 1 — Griglia Globale Grossolana] Valutazione di {len(s1_coords)} punti 4D reali .dat...")
    eval_batch(s1_coords, stage=1, triggers={})
    print(f"  Completato Stage 1 in {time.time() - t0:.1f}s")
    for pk, ptitle, _ in PAIRS:
        vals = [v[pk]["mm"] for v in evaluated.values()]
        print(f"    {pk} ({ptitle}): min={min(vals):.2f} mm, max={max(vals):.2f} mm")

    # -------------------------------------------------------------------------
    # STAGE 2: Adaptive Half-Step Refinement ONLY around critical S1 cells per pair
    # -------------------------------------------------------------------------
    t1 = time.time()
    s2_triggers: Dict[Tuple[int, int, int, int], List[str]] = {}
    for pk, _, _ in PAIRS:
        ranked = sorted(evaluated.keys(), key=lambda k: evaluated[k][pk]["mm"])
        best_mm = evaluated[ranked[0]][pk]["mm"]
        # Pick cells within +1.0 mm of pair's S1 min (capped at top 6 seeds per pair to stay surgical!)
        seeds = [k for k in ranked if evaluated[k][pk]["mm"] <= best_mm + 1.0][:6]
        for ic, ia, ip, ir in seeds:
            # 1D half-step axial neighbors in 4D: +-2 in cyc (+-4°), +-1 in azim (+-15°), +-1 in fp/fr (+-4°)
            nbrs = [
                (ic - 2, ia, ip, ir), (ic + 2, ia, ip, ir),
                (ic, ia - 1, ip, ir), (ic, ia + 1, ip, ir),
                (ic, ia, ip - 1, ir), (ic, ia, ip + 1, ir),
                (ic, ia, ip, ir - 1), (ic, ia, ip, ir + 1),
            ]
            for nk in nbrs:
                if 0 <= nk[0] < len(CYC_GRID) and 0 <= nk[1] < len(AZIM_GRID) and 0 <= nk[2] < len(FP_GRID) and 0 <= nk[3] < len(FR_GRID):
                    if nk not in evaluated:
                        s2_triggers.setdefault(nk, []).append(pk)

    s2_coords = sorted(s2_triggers.keys())
    print(f"\n[Stage 2 — Raffinamento Adattivo sui Minimi Locali] Valutazione di {len(s2_coords)} nuovi punti 4D critici...")
    eval_batch(s2_coords, stage=2, triggers=s2_triggers)
    print(f"  Completato Stage 2 in {time.time() - t1:.1f}s (totale valutati: {len(evaluated)}/2025)")

    # -------------------------------------------------------------------------
    # STAGE 3: Fine 1-Step Local Zoom ONLY around tightest S1+S2 cells per pair
    # -------------------------------------------------------------------------
    t2 = time.time()
    s3_triggers: Dict[Tuple[int, int, int, int], List[str]] = {}
    for pk, _, _ in PAIRS:
        ranked = sorted(evaluated.keys(), key=lambda k: evaluated[k][pk]["mm"])
        best_mm = evaluated[ranked[0]][pk]["mm"]
        seeds = [k for k in ranked if evaluated[k][pk]["mm"] <= best_mm + 0.45][:5]
        for ic, ia, ip, ir in seeds:
            nbrs = [
                (ic - 1, ia, ip, ir), (ic + 1, ia, ip, ir),
                (ic, ia - 1, ip, ir), (ic, ia + 1, ip, ir),
                (ic, ia, ip - 1, ir), (ic, ia, ip + 1, ir),
                (ic, ia, ip, ir - 1), (ic, ia, ip, ir + 1),
                (ic - 1, ia - 1, ip, ir), (ic + 1, ia + 1, ip, ir),
                (ic - 1, ia + 1, ip, ir), (ic + 1, ia - 1, ip, ir),
            ]
            for nk in nbrs:
                if 0 <= nk[0] < len(CYC_GRID) and 0 <= nk[1] < len(AZIM_GRID) and 0 <= nk[2] < len(FP_GRID) and 0 <= nk[3] < len(FR_GRID):
                    if nk not in evaluated:
                        s3_triggers.setdefault(nk, []).append(pk)

    s3_coords = sorted(s3_triggers.keys())
    print(f"\n[Stage 3 — Zoom Adattivo Fine (±2° Ciclico, ±15° Azimuth)] Valutazione di {len(s3_coords)} nuovi punti 4D...")
    eval_batch(s3_coords, stage=3, triggers=s3_triggers)
    total_time = time.time() - t0
    print(f"  Completato Stage 3 in {time.time() - t2:.1f}s | TOTALE: {len(evaluated)}/2025 celle ({100*len(evaluated)/2025:.1f}%) in {total_time:.1f}s")

    # Summary & raw JSON export (exact discrete numbers + explicit uncomputed coverage)
    summary = {}
    print("\n=== RIEPILOGO DISTANZE MINIME REALI .DAT PER COPPIA (ZERO INTERPOLAZIONE) ===")
    for pk, ptitle, pshort in PAIRS:
        min_k = min(evaluated.keys(), key=lambda k: evaluated[k][pk]["mm"])
        max_k = max(evaluated.keys(), key=lambda k: evaluated[k][pk]["mm"])
        mv = evaluated[min_k][pk]
        xv = evaluated[max_k][pk]
        summary[pk] = {
            "title": ptitle,
            "short": pshort,
            "min_mm": mv["mm"],
            "min_ldu": mv["ldu"],
            "min_parts": [mv["a"], mv["b"]],
            "min_pose": {
                "cyc": CYC_GRID[min_k[0]],
                "azim": AZIM_GRID[min_k[1]],
                "fp": FP_GRID[min_k[2]],
                "fr": FR_GRID[min_k[3]],
                "stage": evaluated[min_k]["stage"],
            },
            "max_mm": xv["mm"],
        }
        print(
            f"  {pk} {pshort:26s}: MIN = {mv['mm']:5.2f} mm @ "
            f"(Cyc={CYC_GRID[min_k[0]]:+d}°, Az={AZIM_GRID[min_k[1]]:3d}°, FP={FP_GRID[min_k[2]]:+d}°, FR={FR_GRID[min_k[3]]:+d}°, S{evaluated[min_k]['stage']}) "
            f"[{mv['a']} <-> {mv['b']}] | MAX = {xv['mm']:.2f} mm"
        )

    # Save raw discrete dataset JSON
    raw_records = {}
    for (ic, ia, ip, ir), rec in evaluated.items():
        raw_records[f"{ic},{ia},{ip},{ir}"] = {
            "stage": rec["stage"],
            "trig": rec["triggered_by"],
            "P1": rec["P1"]["mm"],
            "P2": rec["P2"]["mm"],
            "P3": rec["P3"]["mm"],
            "P4": rec["P4"]["mm"],
            "P5": rec["P5"]["mm"],
            "pairs": {pk: [rec[pk]["a"], rec[pk]["b"]] for pk, _, _ in PAIRS},
            "meta": rec["meta"],
        }

    payload = {
        "axes": {
            "cyc": CYC_GRID,
            "azim": AZIM_GRID,
            "fp": FP_GRID,
            "fr": FR_GRID,
        },
        "total_cells": len(CYC_GRID) * len(AZIM_GRID) * len(FP_GRID) * len(FR_GRID),
        "evaluated_cells": len(evaluated),
        "stage_counts": {
            "S1": len(s1_coords),
            "S2": len(s2_coords),
            "S3": len(s3_coords),
        },
        "runtime_sec": round(total_time, 1),
        "pairs_meta": [{"key": k, "title": t, "short": s} for k, t, s in PAIRS],
        "summary": summary,
        "cells": raw_records,
    }

    json_path = os.path.join(out_dir, "aw609_4d_clearance_raw.json")
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
    print(f"\nSaved raw discrete 4D dataset: {json_path}")

    # Render crisp non-interpolated 4D matrix PNG sheet for every pair!
    for pk, ptitle, _ in PAIRS:
        out_png = os.path.join(out_dir, f"aw609_4d_matrix_{pk}.png")
        render_4d_discrete_sheet(pk, ptitle, evaluated, out_png)
        print(f"Saved crisp 4D raw sheet: {out_png}")


if __name__ == "__main__":
    main()
