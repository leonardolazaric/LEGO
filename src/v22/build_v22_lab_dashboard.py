"""
Unified 5-Tab Interactive WebGL1 Lab Dashboard Generator for the Bell-Boeing V-22 Osprey Studies (s1..s5).

Reads `scratch/v22_s{1..5}_interactive.json` and emits a standalone HTML5/WebGL1 application to:
  1. <LEGO_ROOT>/v22_osprey/v22_osprey_5_studies_lab.html
  2. <ARTIFACT_DIR>/v22_osprey_5_studies_lab.html

Strict constraints:
  - Only allowed external CDN: https://www.gstatic.com/antigravity/web/dev/tailwindcss.min.js
  - Zero external Three.js/CDNs; pure inline WebGL1 double-sided shader + Y-up OBB transforms + 2-pass alpha
"""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import SCRATCH_DIR

ARTIFACT_DIR = (
    "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/"
    "0a6a1838-6e7f-4bbe-bb29-140e05926aed"
)

# Authentic LEGO/LDraw hex RGB LUT keyed by LDraw color ID
LEGO_PALETTE = {
    0:   [30, 34, 41],      # Black
    1:   [20, 92, 185],     # Blue
    2:   [26, 138, 69],     # Green
    4:   [206, 36, 36],     # Red
    14:  [245, 200, 32],    # Yellow
    15:  [243, 246, 250],   # White
    19:  [222, 201, 152],   # Tan
    25:  [245, 118, 22],    # Orange
    27:  [158, 212, 54],    # Lime
    28:  [149, 134, 101],   # Dark Tan
    41:  [140, 206, 238],   # Trans-Light Blue
    47:  [218, 236, 250],   # Trans-Clear (rendered with alpha blend 0.36)
    70:  [104, 66, 40],     # Reddish Brown
    71:  [163, 169, 177],   # Light Bluish Gray (LBG)
    72:  [96, 104, 114],    # Dark Bluish Gray (DBG)
    297: [194, 152, 62],    # Pearl Gold
}


def compact_study(raw: dict) -> dict:
    """Round floats to 1 decimal place (3 for rotation entries) to keep bundle slim & exact."""
    out_groups = {}
    for gname, plist in raw["groups"].items():
        cparts = []
        for p in plist:
            cp = [
                round(p[0], 1), round(p[1], 1),
                round(p[2], 1), round(p[3], 1),
                round(p[4], 1), round(p[5], 1),
                int(p[6]), int(p[7]), str(p[8]), str(p[9]),
            ]
            if len(p) > 10 and p[10] is not None:
                lb6, t3, r9 = p[10]
                cp.append([
                    [round(v, 1) for v in lb6],
                    [round(v, 1) for v in t3],
                    [round(v, 4) for v in r9],
                ])
            cparts.append(cp)
        out_groups[gname] = cparts
    return {"meta": raw["meta"], "groups": out_groups}


def build_html(studies: dict) -> str:
    studies_json = json.dumps(studies, separators=(",", ":"))
    palette_json = json.dumps(LEGO_PALETTE, separators=(",", ":"))

    return f"""<!DOCTYPE html>
<html lang="it">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Bell-Boeing V-22 Osprey — Laboratorio Meccanico LEGO Technic (13 Studi · V1 v4 Zero-Gradini + W1 v7)</title>
<script src="https://www.gstatic.com/antigravity/web/dev/tailwindcss.min.js"></script>
<style>
  html, body {{ margin: 0; padding: 0; height: 100%; background: #0b111c; color: #e2e8f0; font-family: ui-sans-serif, system-ui, -apple-system, sans-serif; overflow: hidden; }}
  canvas {{ display: block; width: 100%; height: 100%; cursor: grab; }}
  canvas:active {{ cursor: grabbing; }}
  ::-webkit-scrollbar {{ width: 6px; }}
  ::-webkit-scrollbar-thumb {{ background: #334155; border-radius: 3px; }}
  .tab-active {{ background: linear-gradient(135deg, #2563eb, #1d4ed8); color: #fff; border-color: #60a5fa; box-shadow: 0 2px 10px rgba(37,99,235,0.45); }}
  .tab-idle {{ background: rgba(30,41,59,0.75); color: #94a3b8; border-color: rgba(71,85,105,0.6); }}
  .tab-idle:hover {{ background: rgba(51,65,85,0.9); color: #f8fafc; }}
</style>
</head>
<body class="flex flex-col h-screen select-none">

<!-- Top Navigation Header & Study Tabs -->
<header class="bg-slate-900/95 border-b border-slate-700/80 px-4 py-2.5 flex flex-wrap items-center justify-between gap-2 z-20 shrink-0">
  <div class="flex items-center gap-3">
    <div class="w-8 h-8 rounded-lg bg-gradient-to-br from-amber-500 to-red-600 flex items-center justify-center font-black text-white text-xs shadow">V22</div>
    <div>
      <h1 class="text-sm font-bold text-white tracking-tight">Bell-Boeing V-22 Osprey · Laboratorio Meccanico LEGO Technic + Pelle System SNOT</h1>
      <p id="hdr-sub" class="text-[11px] text-slate-400">Velivolo Completo V1 v4 Zero-Gradini (1:17,03 · 4411 pz · 0 Flottanti) + Ala/Nacelle W1 v7 (1187 pz · 100% Giunti Reali) · Verificato 0/0/0 Rebrickable</p>
    </div>
  </div>
  <nav id="study-tabs" class="flex flex-wrap gap-1.5"></nav>
</header>

<!-- Main Split Workspace -->
<div class="flex-1 flex min-h-0 relative">

  <!-- WebGL1 Canvas Stage -->
  <div class="flex-1 relative bg-gradient-to-b from-slate-950 via-[#0f172a] to-slate-900">
    <canvas id="gl-canvas"></canvas>

    <!-- Floating Info & Exclusion HUD -->
    <div class="absolute top-3 left-3 pointer-events-none max-w-md space-y-1.5">
      <div class="bg-slate-900/85 backdrop-blur border border-slate-700/80 rounded-lg px-3 py-2 shadow-lg">
        <div class="flex items-center gap-2 flex-wrap">
          <span id="badge-scale" class="px-2 py-0.5 text-[10px] font-bold uppercase rounded bg-sky-500/20 text-sky-300 border border-sky-500/40"></span>
          <span id="badge-pcs"   class="px-2 py-0.5 text-[10px] font-bold rounded bg-emerald-500/20 text-emerald-300 border border-emerald-500/40"></span>
          <span id="badge-dims"  class="px-2 py-0.5 text-[10px] font-medium rounded bg-slate-700/70 text-slate-200 border border-slate-600"></span>
          <span id="badge-audit" class="px-2 py-0.5 text-[10px] font-bold rounded bg-emerald-600/30 text-emerald-200 border border-emerald-400/50">0 Voxel · 0 OBB · 0 Cat</span>
        </div>
        <div id="badge-title" class="text-xs font-semibold text-white mt-1"></div>
        <div id="badge-exclusions" class="text-[11px] text-amber-300 mt-0.5 font-medium"></div>
      </div>
    </div>

    <!-- Bottom Camera Preset Pill Bar -->
    <div class="absolute bottom-3 left-3 flex flex-wrap gap-1.5 bg-slate-900/85 backdrop-blur border border-slate-700/80 rounded-lg p-1.5 shadow-lg">
      <button onclick="setCamPreset('iso')"   class="px-2.5 py-1 text-[11px] font-medium rounded bg-slate-800 hover:bg-slate-700 text-slate-200">Iso 3/4</button>
      <button onclick="setCamPreset('front')" class="px-2.5 py-1 text-[11px] font-medium rounded bg-slate-800 hover:bg-slate-700 text-slate-200">Fronte</button>
      <button onclick="setCamPreset('side')"  class="px-2.5 py-1 text-[11px] font-medium rounded bg-slate-800 hover:bg-slate-700 text-slate-200">Lato</button>
      <button onclick="setCamPreset('top')"   class="px-2.5 py-1 text-[11px] font-medium rounded bg-slate-800 hover:bg-slate-700 text-slate-200">Alto</button>
      <button onclick="setCamPreset('reset')" class="px-2.5 py-1 text-[11px] font-medium rounded bg-blue-600/80 hover:bg-blue-500 text-white">Reset Camera</button>
    </div>

    <!-- Hint Bottom Right -->
    <div class="absolute bottom-3 right-3 text-[10px] text-slate-400 bg-slate-900/75 px-2.5 py-1 rounded border border-slate-800 pointer-events-none">
      Orbita: Tasto Sx · Pan: Tasto Dx / Shift+Sx · Zoom: Rotella
    </div>
  </div>

  <!-- Right Control Sidebar -->
  <aside class="w-80 bg-slate-900/95 border-l border-slate-700/80 flex flex-col overflow-y-auto shrink-0 z-10 p-3.5 space-y-4">

    <!-- Quick Cutaway Presets + Submodels -->
    <section class="space-y-2">
      <div class="flex items-center justify-between">
        <h2 class="text-xs font-bold uppercase tracking-wider text-slate-300">Sotto-assiemi MPD & Cutaway</h2>
        <div class="flex gap-1">
          <button onclick="setCutaway(false)" class="px-2 py-0.5 text-[10px] rounded bg-slate-700 hover:bg-slate-600 text-white font-semibold">Chiuso</button>
          <button onclick="setCutaway(true)"  class="px-2 py-0.5 text-[10px] rounded bg-amber-600 hover:bg-amber-500 text-white font-semibold">Spaccato</button>
        </div>
      </div>
      <div id="submodel-toggles" class="space-y-1.5"></div>
    </section>

    <!-- Dynamic Per-Study Kinematics Section -->
    <section class="border-t border-slate-800 pt-3 space-y-2.5">
      <h2 class="text-xs font-bold uppercase tracking-wider text-amber-400">Cinematica & Analisi Studio</h2>
      <div id="kinematics-panel" class="space-y-2.5 text-xs"></div>
    </section>

    <!-- Laboratory Color Legend -->
    <section class="border-t border-slate-800 pt-3 space-y-1.5">
      <h2 class="text-xs font-bold uppercase tracking-wider text-slate-300">Legenda Colori da Laboratorio</h2>
      <div class="grid grid-cols-2 gap-1.5 text-[10px] text-slate-300">
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#a3a9b1] border border-slate-600"></span>LBG/DBG: Struttura</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#f3f6fa] border border-slate-600"></span>White: Guscio Rimov.</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#ce2424] border border-slate-600"></span>Red: Motore / Flap / Bielle</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#f5c820] border border-slate-600"></span>Yellow: Coppie Coniche / Rot.</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#145cb9] border border-slate-600"></span>Blue: Attuatori / Fisso</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#f57616] border border-slate-600"></span>Orange: OEI / Collettivo</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#1a8a45] border border-slate-600"></span>Green/Lime: Avionica MFD / Servo</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#daecfa]/50 border border-slate-500"></span>Trans-Clear: Canopy</div>
      </div>
    </section>

  </aside>
</div>

<script>
// ==================== EMBEDDED STUDY DATA ====================
const STUDIES = {studies_json};
const PALETTE = {palette_json};

// Open/Cutaway excluded submodel stems per study (matches closed vs open PNGs)
const OPEN_EXCLUDES = {{
  v1:  new Set(["sub_w1_copertura_ala", "sub_w1_carenatura_nacella_sx", "sub_w1_carenatura_nacella_dx", "sub_v1_fusoliera_sponson", "sub_v1_muso_cabina"]),
  w1:  new Set(["sub_w1_copertura_ala", "sub_w1_carenatura_nacella_sx", "sub_w1_carenatura_nacella_dx"]),
  n3:  new Set(["sub_n3_carenatura_sx", "sub_n3_carenatura_dx", "sub_n3_cofano_fronte_retro", "sub_n3_copertura_comandi"]),
  s1c: new Set([]),
  s5b: new Set(["sub_pale_classiche"]),
  s1b: new Set(["sub_carenatura_sx_classica", "sub_carenatura_dx_classica"]),
  s1: new Set(["sub_carenatura_sx", "sub_carenatura_dx"]),
  s2: new Set(["sub_pelle_sx", "sub_pelle_dx", "sub_dorso_chiuso"]),
  s3: new Set(["sub_pelle_sup_int", "sub_pelle_sup_est"]),
  s4: new Set(["sub_guscio_esterno_cabina", "sub_vetratura_canopy"]),
  s5: new Set(["sub_pale_rotore"])
}};

const TAB_LABELS = {{
  v1:  "V1 v4 · Osprey Zero-Gradini 1:17,03 (4411 pz · 0 Flottanti)",
  w1:  "W1 v7 · Ala + Nacelle Opz. B SNOT (1187 pz · 100% Giunti)",
  n3:  "N3 · Nacella Completa (XL 22172 + OEI + PRGB 5:1 + Spinner V-22 + Copertura)",
  n2m: "N2-M + N1 · 3× 22169 + Swashplate 60T + Yoke CV + Pale V-22",
  n2:  "N2 v2 · Manuale (Ralla 60T + Cardano 2 Assi + 3× 92693)",
  s1c: "1C · Trasmissione Pura 60T + Ruota Libera OEI",
  s5b: "5B · Comandi Rotore Classico LEGO (~1:10)",
  s1b: "1B · Trasmissione Classica LEGO (~1:18)",
  s1:  "1 · Nacelle & Trasmissione (~1:22)",
  s2:  "2 · Fusoliera & Coda H (~1:25)",
  s3:  "3 · Semiala & Flaperoni FBW (~1:15)",
  s4:  "4 · Cabina Isolata (~1:14)",
  s5:  "5 · Rotore & Swashplate (~1:10)"
}};

// ==================== GLOBAL STATE ====================
let activeId = "v1";
let gl = null, prog = null;
let cam = {{ yaw: 0.72, pitch: 0.42, dist: 950, target: [0, 120, 0] }};
let centerModel = [0, 120, 0];
let baseRadius = 400;
let groupVisible = {{}};
let drawBuckets = []; // {{ bucketKey, groupName, opaqueBuf, opaqueCount, transBuf, transCount }}
let simTime = 0;
let clipZLimit = 9999;

// Kinematic states
const kin = {{
  w1Tilt: 0, w1Spin: true, w1EngL: true, w1EngR: true, w1Brake: false, w1Phase: 0, w1EngLPhase: 0, w1EngRPhase: 0, w1ArmL: 0, w1ArmR: 0,
  n2Coll: 25, n2Pitch: 0, n2Roll: 0, n2Azim: 0, n2Spin: true, n2GimbalPitch: 0, n2GimbalRoll: 0, n3XlOn: true, n3XlPhase: 0, n3OwcArm: 0,
  s1cTilt: 0, s1cSpin: true, s1cEngL: true, s1cEngR: true, s1cBrake: false, s1cPhase: 0, s1cEngLPhase: 0, s1cEngRPhase: 0, s1cArmL: 0, s1cArmR: 0,
  s5bColl: 5, s5bCycPitch: 0, s5bCycRoll: 0, s5bAzim: 0, s5bSpin: true,
  s1bTilt: 0, s1bSpin: true,
  s1Tilt: 0, s1Spin: true,
  s2ClipPct: 100,
  s3Inb: 0, s3Outb: 0,
  s4Pitch: 0, s4Roll: 0, s4Tcl: 45,
  s5Coll: 5, s5CycPitch: 0, s5CycRoll: 0, s5Azim: 0, s5Spin: true
}};

// ==================== 4x4 MATRIX MATH (Column-Major for WebGL) ====================
function m4Id() {{
  return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]);
}}
function m4Mul(a, b) {{
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++) {{
    for (let r = 0; r < 4; r++) {{
      o[c*4+r] = a[0*4+r]*b[c*4+0] + a[1*4+r]*b[c*4+1] + a[2*4+r]*b[c*4+2] + a[3*4+r]*b[c*4+3];
    }}
  }}
  return o;
}}
function m4Trans(x, y, z) {{
  const m = m4Id(); m[12]=x; m[13]=y; m[14]=z; return m;
}}
function m4RotX(rad) {{
  const c=Math.cos(rad), s=Math.sin(rad);
  return new Float32Array([1,0,0,0, 0,c,s,0, 0,-s,c,0, 0,0,0,1]);
}}
function m4RotY(rad) {{
  const c=Math.cos(rad), s=Math.sin(rad);
  return new Float32Array([c,0,-s,0, 0,1,0,0, s,0,c,0, 0,0,0,1]);
}}
function m4RotZ(rad) {{
  const c=Math.cos(rad), s=Math.sin(rad);
  return new Float32Array([c,s,0,0, -s,c,0,0, 0,0,1,0, 0,0,0,1]);
}}
function m4AxisAngle(axis, rad) {{
  const u = vNorm(axis);
  const x = u[0], y = u[1], z = u[2];
  const c = Math.cos(rad), s = Math.sin(rad), t = 1 - c;
  return new Float32Array([
    t*x*x + c,   t*x*y + s*z, t*x*z - s*y, 0,
    t*x*y - s*z, t*y*y + c,   t*y*z + s*x, 0,
    t*x*z + s*y, t*y*z - s*x, t*z*z + c,   0,
    0,           0,           0,           1
  ]);
}}
function m4RigidInv(m) {{
  // Exact inverse of orthonormal rigid-body 4x4 transform [R t; 0 1] -> [R^T -R^T*t; 0 1]
  const tx = m[12], ty = m[13], tz = m[14];
  return new Float32Array([
    m[0], m[4], m[8],  0,
    m[1], m[5], m[9],  0,
    m[2], m[6], m[10], 0,
    -(m[0]*tx + m[1]*ty + m[2]*tz),
    -(m[4]*tx + m[5]*ty + m[6]*tz),
    -(m[8]*tx + m[9]*ty + m[10]*tz),
    1
  ]);
}}
function m4PivotX(py, pz, deg) {{
  return m4Mul(m4Trans(0, py, pz), m4Mul(m4RotX(deg * Math.PI / 180), m4Trans(0, -py, -pz)));
}}
function m4PivotXYZ(px, py, pz, rxDeg, ryDeg, rzDeg) {{
  let m = m4Id();
  if (rzDeg) m = m4Mul(m4RotZ(rzDeg * Math.PI / 180), m);
  if (rxDeg) m = m4Mul(m4RotX(rxDeg * Math.PI / 180), m);
  if (ryDeg) m = m4Mul(m4RotY(ryDeg * Math.PI / 180), m);
  return m4Mul(m4Trans(px, py, pz), m4Mul(m, m4Trans(-px, -py, -pz)));
}}
function m4MulPt(m, p) {{
  return [
    m[0]*p[0] + m[4]*p[1] + m[8]*p[2]  + m[12],
    m[1]*p[0] + m[5]*p[1] + m[9]*p[2]  + m[13],
    m[2]*p[0] + m[6]*p[1] + m[10]*p[2] + m[14],
  ];
}}
function m4MulDir(m, v) {{
  return [
    m[0]*v[0] + m[4]*v[1] + m[8]*v[2],
    m[1]*v[0] + m[5]*v[1] + m[9]*v[2],
    m[2]*v[0] + m[6]*v[1] + m[10]*v[2],
  ];
}}
function vNorm(v) {{
  const l = Math.hypot(v[0], v[1], v[2]) || 1.0;
  return [v[0]/l, v[1]/l, v[2]/l];
}}
function vCross(a, b) {{
  return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]];
}}
function m4AlignSeg(p0, q0, ref0, p1, q1, ref1) {{
  // Exact rigid-body 4x4 matrix mapping rest segment p0->q0 (hinge/ref axis ref0) to p1->q1 (ref1)
  const z0 = vNorm([q0[0]-p0[0], q0[1]-p0[1], q0[2]-p0[2]]);
  let x0 = vCross(ref0, z0);
  if (Math.hypot(x0[0], x0[1], x0[2]) < 1e-5) x0 = vCross([1,0,0], z0);
  x0 = vNorm(x0);
  const y0 = vCross(z0, x0);
  const z1 = vNorm([q1[0]-p1[0], q1[1]-p1[1], q1[2]-p1[2]]);
  let x1 = vCross(ref1, z1);
  if (Math.hypot(x1[0], x1[1], x1[2]) < 1e-5) x1 = vCross([1,0,0], z1);
  x1 = vNorm(x1);
  const y1 = vCross(z1, x1);
  // R = [x1, y1, z1] * [x0, y0, z0]^T
  const r00 = x1[0]*x0[0]+y1[0]*y0[0]+z1[0]*z0[0], r01 = x1[0]*x0[1]+y1[0]*y0[1]+z1[0]*z0[1], r02 = x1[0]*x0[2]+y1[0]*y0[2]+z1[0]*z0[2];
  const r10 = x1[1]*x0[0]+y1[1]*y0[0]+z1[1]*z0[0], r11 = x1[1]*x0[1]+y1[1]*y0[1]+z1[1]*z0[1], r12 = x1[1]*x0[2]+y1[1]*y0[2]+z1[1]*z0[2];
  const r20 = x1[2]*x0[0]+y1[2]*y0[0]+z1[2]*z0[0], r21 = x1[2]*x0[1]+y1[2]*y0[1]+z1[2]*z0[1], r22 = x1[2]*x0[2]+y1[2]*y0[2]+z1[2]*z0[2];
  const tx = p1[0] - (r00*p0[0] + r01*p0[1] + r02*p0[2]);
  const ty = p1[1] - (r10*p0[0] + r11*p0[1] + r12*p0[2]);
  const tz = p1[2] - (r20*p0[0] + r21*p0[1] + r22*p0[2]);
  return new Float32Array([r00,r10,r20,0, r01,r11,r21,0, r02,r12,r22,0, tx,ty,tz,1]);
}}
function solve2Bar3D(pA, pB, l1, l2, hingeAxis, bendHint) {{
  // Exact 3D analytical knee point K with |K-pA|=l1, |K-pB|=l2, lying in plane perpendicular to hingeAxis
  const dx = pB[0]-pA[0], dy = pB[1]-pA[1], dz = pB[2]-pA[2];
  let d = Math.hypot(dx, dy, dz) || 1.0;
  const maxD = (l1 + l2) - 0.5;
  const dEff = Math.min(d, maxD);
  const u = [dx/d, dy/d, dz/d];
  let perp = vCross(hingeAxis, u);
  if (Math.hypot(perp[0], perp[1], perp[2]) < 1e-5) perp = bendHint;
  perp = vNorm(perp);
  if (perp[0]*bendHint[0] + perp[1]*bendHint[1] + perp[2]*bendHint[2] < 0) {{
    perp = [-perp[0], -perp[1], -perp[2]];
  }}
  const a = (l1*l1 - l2*l2 + dEff*dEff) / (2.0 * dEff);
  const h = Math.sqrt(Math.max(0.0, l1*l1 - a*a));
  return [
    pA[0] + a*u[0] + h*perp[0],
    pA[1] + a*u[1] + h*perp[1],
    pA[2] + a*u[2] + h*perp[2],
  ];
}}
function m4Persp(fovy, aspect, near, far) {{
  const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
  return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}}
function m4LookAt(eye, ctr, up) {{
  let zx=eye[0]-ctr[0], zy=eye[1]-ctr[1], zz=eye[2]-ctr[2];
  let len=Math.hypot(zx,zy,zz)||1; zx/=len; zy/=len; zz/=len;
  let xx=up[1]*zz-up[2]*zy, xy=up[2]*zx-up[0]*zz, xz=up[0]*zy-up[1]*zx;
  len=Math.hypot(xx,xy,xz)||1; xx/=len; xy/=len; xz/=len;
  const yx=zy*xz-zz*xy, yy=zz*xx-zx*xz, yz=zx*xy-zy*xx;
  return new Float32Array([
    xx, yx, zx, 0,
    xy, yy, zy, 0,
    xz, yz, zz, 0,
    -(xx*eye[0]+xy*eye[1]+xz*eye[2]),
    -(yx*eye[0]+yy*eye[1]+yz*eye[2]),
    -(zx*eye[0]+zy*eye[1]+zz*eye[2]),
    1
  ]);
}}

// ==================== WEBGL1 SHADERS ====================
const VS_SRC = `
  attribute vec3 aPos;
  attribute vec3 aNorm;
  attribute vec3 aCol;
  uniform mat4 uProj;
  uniform mat4 uView;
  uniform mat4 uModel;
  varying vec3 vNorm;
  varying vec3 vCol;
  varying float vWorldZ;
  void main() {{
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldZ = wp.z;
    vNorm = normalize(mat3(uModel[0].xyz, uModel[1].xyz, uModel[2].xyz) * aNorm);
    vCol = aCol;
    gl_Position = uProj * uView * wp;
  }}
`;
const FS_SRC = `
  precision mediump float;
  varying vec3 vNorm;
  varying vec3 vCol;
  varying float vWorldZ;
  uniform float uAlpha;
  uniform float uClipZ;
  void main() {{
    if (vWorldZ > uClipZ) discard;
    vec3 n = normalize(vNorm);
    if (!gl_FrontFacing) n = -n;
    vec3 l1 = normalize(vec3(0.45, 0.85, 0.55));
    vec3 l2 = normalize(vec3(-0.6, 0.3, -0.7));
    float d1 = max(dot(n, l1), 0.0);
    float d2 = max(dot(n, l2), 0.0);
    float hemi = 0.42 + 0.14 * n.y;
    vec3 lit = vCol * clamp(hemi + 0.52 * d1 + 0.22 * d2, 0.25, 1.12);
    gl_FragColor = vec4(lit, uAlpha);
  }}
`;

function initGL() {{
  const canvas = document.getElementById("gl-canvas");
  gl = canvas.getContext("webgl", {{ antialias: true, alpha: false }}) || canvas.getContext("experimental-webgl");
  function compile(type, src) {{
    const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); return s;
  }}
  prog = gl.createProgram();
  gl.attachShader(prog, compile(gl.VERTEX_SHADER, VS_SRC));
  gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, FS_SRC));
  gl.linkProgram(prog);
  gl.useProgram(prog);
  prog.aPos   = gl.getAttribLocation(prog, "aPos");
  prog.aNorm  = gl.getAttribLocation(prog, "aNorm");
  prog.aCol   = gl.getAttribLocation(prog, "aCol");
  prog.uProj  = gl.getUniformLocation(prog, "uProj");
  prog.uView  = gl.getUniformLocation(prog, "uView");
  prog.uModel = gl.getUniformLocation(prog, "uModel");
  prog.uAlpha = gl.getUniformLocation(prog, "uAlpha");
  prog.uClipZ = gl.getUniformLocation(prog, "uClipZ");
  gl.enableVertexAttribArray(prog.aPos);
  gl.enableVertexAttribArray(prog.aNorm);
  gl.enableVertexAttribArray(prog.aCol);
  gl.enable(gl.DEPTH_TEST);
  gl.disable(gl.CULL_FACE);

  // Orbit/Pan/Zoom mouse handlers
  let drag = null;
  canvas.addEventListener("contextmenu", e => e.preventDefault());
  canvas.addEventListener("mousedown", e => {{
    drag = {{ btn: e.button, shift: e.shiftKey, x: e.clientX, y: e.clientY }};
  }});
  window.addEventListener("mouseup", () => drag = null);
  window.addEventListener("mousemove", e => {{
    if (!drag) return;
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    drag.x = e.clientX; drag.y = e.clientY;
    if (drag.btn === 2 || drag.shift) {{
      const s = cam.dist * 0.0014;
      const rightX = Math.cos(cam.yaw), rightZ = -Math.sin(cam.yaw);
      cam.target[0] -= dx * s * rightX;
      cam.target[2] -= dx * s * rightZ;
      cam.target[1] += dy * s;
    }} else {{
      cam.yaw   -= dx * 0.008;
      cam.pitch  = Math.max(-1.45, Math.min(1.45, cam.pitch + dy * 0.008));
    }}
  }});
  canvas.addEventListener("wheel", e => {{
    e.preventDefault();
    cam.dist = Math.max(80, Math.min(4500, cam.dist * (e.deltaY > 0 ? 1.12 : 0.89)));
  }}, {{ passive: false }});
}}

// ==================== GEOMETRY MESH BUILDER ====================
function pushTri(arr, v0, v1, v2, n, rgb) {{
  arr.push(
    v0[0],v0[1],v0[2], n[0],n[1],n[2], rgb[0],rgb[1],rgb[2],
    v1[0],v1[1],v1[2], n[0],n[1],n[2], rgb[0],rgb[1],rgb[2],
    v2[0],v2[1],v2[2], n[0],n[1],n[2], rgb[0],rgb[1],rgb[2]
  );
}}
function pushQuad(arr, v0, v1, v2, v3, ctr, rgb) {{
  const ux = v1[0]-v0[0], uy = v1[1]-v0[1], uz = v1[2]-v0[2];
  const vx = v2[0]-v0[0], vy = v2[1]-v0[1], vz = v2[2]-v0[2];
  let nx = uy*vz - uz*vy, ny = uz*vx - ux*vz, nz = ux*vy - uy*vx;
  const nl = Math.hypot(nx, ny, nz) || 1;
  nx /= nl; ny /= nl; nz /= nl;
  const fx = (v0[0]+v2[0])*0.5 - ctr[0], fy = (v0[1]+v2[1])*0.5 - ctr[1], fz = (v0[2]+v2[2])*0.5 - ctr[2];
  if (nx*fx + ny*fy + nz*fz < 0) {{ nx = -nx; ny = -ny; nz = -nz; }}
  const n = [nx, ny, nz];
  pushTri(arr, v0, v1, v2, n, rgb);
  pushTri(arr, v0, v2, v3, n, rgb);
}}
function addBox8(arr, c, rgb) {{
  // c: 8 corners [0..7] where bit 0=x, bit 1=y, bit 2=z
  const ctr = [
    0.125*(c[0][0]+c[1][0]+c[2][0]+c[3][0]+c[4][0]+c[5][0]+c[6][0]+c[7][0]),
    0.125*(c[0][1]+c[1][1]+c[2][1]+c[3][1]+c[4][1]+c[5][1]+c[6][1]+c[7][1]),
    0.125*(c[0][2]+c[1][2]+c[2][2]+c[3][2]+c[4][2]+c[5][2]+c[6][2]+c[7][2]),
  ];
  pushQuad(arr, c[0],c[1],c[3],c[2], ctr, rgb); // z0
  pushQuad(arr, c[4],c[6],c[7],c[5], ctr, rgb); // z1
  pushQuad(arr, c[0],c[4],c[5],c[1], ctr, rgb); // y0
  pushQuad(arr, c[2],c[3],c[7],c[6], ctr, rgb); // y1
  pushQuad(arr, c[0],c[2],c[6],c[4], ctr, rgb); // x0
  pushQuad(arr, c[1],c[5],c[7],c[3], ctr, rgb); // x1
}}

function addPartMesh(arr, pt) {{
  const [x0, x1, y0, y1, z0, z1, col, step, shape, hdir] = pt;
  const rawRgb = PALETTE[col] || [180, 185, 195];
  const rgb = [rawRgb[0]/255, rawRgb[1]/255, rawRgb[2]/255];

  if (pt.length > 10 && pt[10]) {{
    const [lb6, t3, r9] = pt[10];
    const [lx0, lx1, ly0, ly1, lz0, lz1] = lb6;
    const sh = String(shape || "");
    const xf = (lx, ly, lz) => [
      t3[0] + r9[0]*lx + r9[1]*ly + r9[2]*lz,
      -(t3[1] + r9[3]*lx + r9[4]*ly + r9[5]*lz),
      t3[2] + r9[6]*lx + r9[7]*ly + r9[8]*lz,
    ];

    let teeth = 0;
    if (sh.includes("_8t")) teeth = 8;
    else if (sh.includes("_12t") || sh.startsWith("gear_")) teeth = 12;
    else if (sh.includes("_16t")) teeth = 16;
    else if (sh.includes("_20t")) teeth = 20;
    else if (sh.includes("_24t")) teeth = 24;
    else if (sh.includes("_40t")) teeth = 28;

    if (teeth > 0) {{
      const rOut = 0.5 * (lx1 - lx0);
      const rIn = rOut * 0.77;
      const segs = teeth * 2;
      const ctr = xf(0, 0, 0.5*(lz0+lz1));
      const cF = xf(0, 0, lz1), cB = xf(0, 0, lz0);
      const fPts = [], bPts = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs;
        const rad = (k % 2 === 0) ? rOut : rIn;
        const cx = rad * Math.cos(a), cy = rad * Math.sin(a);
        fPts.push(xf(cx, cy, lz1));
        bPts.push(xf(cx, cy, lz0));
      }}
      const nF = [cF[0]-cB[0], cF[1]-cB[1], cF[2]-cB[2]];
      const nl = Math.hypot(nF[0], nF[1], nF[2]) || 1;
      nF[0]/=nl; nF[1]/=nl; nF[2]/=nl;
      const nB = [-nF[0], -nF[1], -nF[2]];
      for (let k = 0; k < segs; k++) {{
        const k2 = (k + 1) % segs;
        pushQuad(arr, bPts[k], bPts[k2], fPts[k2], fPts[k], ctr, rgb);
        pushTri(arr, cF, fPts[k], fPts[k2], nF, rgb);
        pushTri(arr, cB, bPts[k2], bPts[k], nB, rgb);
      }}
      return;
    }}

    if (sh.includes("spindle_frame") || sh.includes("backbone") || sh.includes("mwgb_frame") || sh.includes("64179") || sh === "gimbal_ring" || sh === "sw_fix_frame" || sh === "sw_rot_collar") {{
      // Authentic hollow 64179 (5x7 Open-Center Technic Frame): 4 perimeter rails + open 3x5 center window!
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, rgb);
      }};
      emitSub(lx0, lx0 + 20, ly0, ly1, lz0, lz1);
      emitSub(lx1 - 20, lx1, ly0, ly1, lz0, lz1);
      emitSub(lx0 + 20, lx1 - 20, ly0, ly1, lz0, lz0 + 20);
      emitSub(lx0 + 20, lx1 - 20, ly0, ly1, lz1 - 20, lz1);
      return;
    }}

    if (sh.includes("turntable") || sh.includes("18938") || sh.includes("18939") || sh.includes("tt60_") || sh.includes("_swash_")) {{
      const is60 = sh.includes("60t") || sh.includes("tt60_") || sh.includes("18938") || sh.includes("18939");
      const rOut = 0.5 * (lx1 - lx0);
      const rMid = rOut * (is60 ? 0.90 : 0.84);
      const rHole = rOut * (is60 ? 0.44 : 0.38);
      const segs = is60 ? 40 : 28;
      const ctr = xf(0, 0.5*(ly0+ly1), 0);
      const ao = [], bo = [], ai = [], bi = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs;
        const rad = (k % 2 === 0) ? rOut : rMid;
        const ca = Math.cos(a), sa = Math.sin(a);
        ao.push(xf(rad*ca, ly0, rad*sa));
        bo.push(xf(rad*ca, ly1, rad*sa));
        ai.push(xf(rHole*ca, ly0, rHole*sa));
        bi.push(xf(rHole*ca, ly1, rHole*sa));
      }}
      for (let k = 0; k < segs; k++) {{
        const k2 = (k + 1) % segs;
        pushQuad(arr, ao[k], ao[k2], bo[k2], bo[k], ctr, rgb);
        pushQuad(arr, ai[k2], ai[k], bi[k], bi[k2], ctr, rgb);
        pushQuad(arr, bi[k], bo[k], bo[k2], bi[k2], ctr, rgb);
        pushQuad(arr, ai[k2], ao[k2], ao[k], ai[k], ctr, rgb);
      }}
      return;
    }}

    if (sh.endsWith("_body") && sh.startsWith("act_")) {{
      // Authentic 92693 Mini Linear Actuator static body (trunnion wings Z=[-9..30] + cylinder Z=[20..108])!
      // The moving DBG piston rod 92696 is emitted in the moving act_X_piston_ball bucket so it slides out smoothly!
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1, col) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, col || rgb);
      }};
      emitSub(-30, 30, -9.5, 9.5, -9, 30, rgb);        // Trunnion wings
      emitSub(-9.5, 9.5, -9.5, 9.5, 30, 108, rgb);     // LBG Cylinder barrel
      emitSub(-5.5, 5.5, -5.5, 5.5, -18, 12, [0.99, 0.54, 0.09]); // Orange 92695 drive stub
      return;
    }}

    if (sh.endsWith("_22169")) {{
      // Authentic Control+ Large Motor 22169 stepped housing (LBG front flange + DBG 3x4 barrel + Red 40940 output collar)
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1, col) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, col || rgb);
      }};
      const cLBG = [0.64, 0.66, 0.70];
      const cDBG = [0.36, 0.40, 0.44];
      const cRED = [0.81, 0.14, 0.14];
      const cBLK = [0.12, 0.14, 0.17];
      emitSub(-29.5, 29.5, -28.5, 28.5, -9.5,  10.0, cLBG); // Front head flange (4+4 pins)
      emitSub(-26.5, 26.5, -26.5, 26.5, 10.0,  30.0, cLBG); // Tapered collar
      emitSub(-28.5, 28.5, -38.5, 38.5, 30.0, 129.0, cDBG); // 3x4 main motor barrel
      emitSub(-29.5, 29.5, -28.5, 28.5, 129.0, 149.5, cDBG); // Tail flange (4+2 pins)
      emitSub(-8.5,   8.5,  -8.5,  8.5, -10.5,   8.0, cRED); // Red 40940 rotary output hub
      emitSub(-5.0,   5.0,  -5.0,  5.0, 149.5, 158.0, cBLK); // Powered Up cable exit stub
      return;
    }}

    if (sh.endsWith("_22172")) {{
      // Authentic Control+ XL Motor 22172 (88014): 5x5x8 stepped housing + Red 40940 output hub + rear cable stub
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1, col) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, col || rgb);
      }};
      const cLBG = [0.64, 0.66, 0.70];
      const cDBG = [0.36, 0.40, 0.44];
      const cRED = [0.81, 0.14, 0.14];
      const cBLK = [0.12, 0.14, 0.17];
      emitSub(-30.0, 30.0, -30.0, 30.0, -10.0,  10.0, cLBG); // Front mounting face
      emitSub(-49.0, 49.0, -48.0, 48.0,  10.0, 130.0, cDBG); // 5x5 main XL barrel
      emitSub(-30.0, 30.0, -30.0, 30.0, 130.0, 149.5, cDBG); // Rear tail flange
      emitSub(-9.0,   9.0,  -9.0,  9.0, -11.0,   8.0, cRED); // Red 40940 rotary output collar
      emitSub(-5.5,   5.5,  -5.5,  5.5, 149.5, 159.0, cBLK); // Powered Up cable exit
      return;
    }}

    if (sh.includes("_cpanel_")) {{
      // Authentic quarter-round curved corner Technic panel (62531 11x2x3 & 24119 7x2x3): smooth convex arc sweeping (+X,-Y) -> (-30,-49)!
      const ptsOut = [
        [ 9.0,  10.0],
        [ 9.0, -12.0],
        [ 4.0, -30.0],
        [-7.0, -43.0],
        [-22.0, -49.0],
        [-30.0, -49.0],
      ];
      const ptsIn = [
        [-9.0,  10.0],
        [-2.0, -10.0],
        [-6.0, -24.0],
        [-14.0, -34.0],
        [-24.0, -39.0],
        [-30.0, -39.0],
      ];
      const ctr = xf(-12, -20, 0.5*(lz0+lz1));
      for (let i = 0; i < ptsOut.length - 1; i++) {{
        const o0a = xf(ptsOut[i][0],   ptsOut[i][1],   lz0), o1a = xf(ptsOut[i+1][0], ptsOut[i+1][1], lz0);
        const o0b = xf(ptsOut[i][0],   ptsOut[i][1],   lz1), o1b = xf(ptsOut[i+1][0], ptsOut[i+1][1], lz1);
        const i0a = xf(ptsIn[i][0],    ptsIn[i][1],    lz0), i1a = xf(ptsIn[i+1][0],  ptsIn[i+1][1],  lz0);
        const i0b = xf(ptsIn[i][0],    ptsIn[i][1],    lz1), i1b = xf(ptsIn[i+1][0],  ptsIn[i+1][1],  lz1);
        pushQuad(arr, o0a, o1a, o1b, o0b, ctr, rgb);
        pushQuad(arr, i1a, i0a, i0b, i1b, ctr, rgb);
        pushQuad(arr, o0a, i0a, i1a, o1a, ctr, rgb);
        pushQuad(arr, i0b, o0b, o1b, i1b, ctr, rgb);
      }}
      return;
    }}

    if (sh.includes("spinner_dome4")) {{
      // Authentic V-22 Osprey 86500 Smooth 4x4 Hemisphere Dome (rounded blunt tip, zero needle cone!)
      const stacks = 6, slices = 16;
      const r = 0.5 * (lx1 - lx0);
      const yBot = ly1, h = ly1 - ly0;
      const ctr = xf(0, yBot - h * 0.35, 0);
      const ring = (s) => {{
        const phi = (s / stacks) * (Math.PI * 0.5);
        const rad = r * Math.cos(phi);
        const ly  = yBot - h * Math.sin(phi);
        const pts = [];
        for (let k = 0; k < slices; k++) {{
          const a = (k * 2 * Math.PI) / slices;
          pts.push(xf(rad * Math.cos(a), ly, rad * Math.sin(a)));
        }}
        return pts;
      }};
      const rings = [];
      for (let s = 0; s <= stacks; s++) rings.push(ring(s));
      const cB = xf(0, yBot, 0);
      const nB = vNorm([cB[0]-ctr[0], cB[1]-ctr[1], cB[2]-ctr[2]]);
      for (let s = 0; s < stacks; s++) {{
        for (let k = 0; k < slices; k++) {{
          const k2 = (k + 1) % slices;
          pushQuad(arr, rings[s][k], rings[s][k2], rings[s+1][k2], rings[s+1][k], ctr, rgb);
        }}
      }}
      for (let k = 0; k < slices; k++) {{
        const k2 = (k + 1) % slices;
        pushTri(arr, cB, rings[0][k2], rings[0][k], nB, rgb);
      }}
      return;
    }}

    if (sh.includes("spinner_dish8") || sh.includes("spinner_dish6") || sh.includes("spinner_cyl4") || sh.includes("spinner_cone4") || sh.includes("spinner_cone2") || sh.includes("spinner_plate")) {{
      // V-22 Blunt Ovoid Spinner base stack (3961 Dish 8x8 + 44375b Dish 6x6 + 6222 Round 4x4 Cylinder)
      const segs = 16;
      const rMax = 0.5 * (lx1 - lx0);
      let rTop = rMax, rBot = rMax;
      if (sh.includes("spinner_dish8"))      {{ rBot = rMax; rTop = rMax * 0.72; }}
      else if (sh.includes("spinner_dish6")) {{ rBot = rMax; rTop = rMax * 0.68; }}
      else if (sh.includes("spinner_cone4")) {{ rBot = rMax; rTop = rMax * 0.50; }}
      else if (sh.includes("spinner_cone2")) {{ rBot = rMax; rTop = rMax * 0.42; }}
      const ctr = xf(0, 0.5*(ly0+ly1), 0), cT = xf(0, ly0, 0), cB = xf(0, ly1, 0);
      const tPts = [], bPts = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs, ca = Math.cos(a), sa = Math.sin(a);
        tPts.push(xf(rTop*ca, ly0, rTop*sa));
        bPts.push(xf(rBot*ca, ly1, rBot*sa));
      }}
      const nT = vNorm([cT[0]-cB[0], cT[1]-cB[1], cT[2]-cB[2]]);
      const nB = [-nT[0], -nT[1], -nT[2]];
      for (let k = 0; k < segs; k++) {{
        const k2 = (k + 1) % segs;
        pushQuad(arr, bPts[k], bPts[k2], tPts[k2], tPts[k], ctr, rgb);
        pushTri(arr, cT, tPts[k], tPts[k2], nT, rgb);
        pushTri(arr, cB, bPts[k2], bPts[k], nB, rgb);
      }}
      return;
    }}

    if (sh.includes("clutch_ring") || sh.includes("clutch_ext")) {{
      const segs = 12, rad = 0.5 * (lx1 - lx0) * 0.92;
      const ctr = xf(0, 0, 0.5*(lz0+lz1)), cA = xf(0, 0, lz0), cB = xf(0, 0, lz1);
      const aP = [], bP = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs;
        aP.push(xf(rad*Math.cos(a), rad*Math.sin(a), lz0));
        bP.push(xf(rad*Math.cos(a), rad*Math.sin(a), lz1));
      }}
      const nB = [cB[0]-cA[0], cB[1]-cA[1], cB[2]-cA[2]];
      const nl = Math.hypot(nB[0], nB[1], nB[2]) || 1;
      nB[0]/=nl; nB[1]/=nl; nB[2]/=nl;
      const nA = [-nB[0], -nB[1], -nB[2]];
      for (let k = 0; k < segs; k++) {{
        const k2 = (k + 1) % segs;
        pushQuad(arr, aP[k], aP[k2], bP[k2], bP[k], ctr, rgb);
        pushTri(arr, cB, bP[k], bP[k2], nB, rgb);
        pushTri(arr, cA, aP[k2], aP[k], nA, rgb);
      }}
      return;
    }}

    if (sh.includes("rotor_star") || sh.includes("yoke_star") || sh.includes("rotor_yoke")) {{
      for (const deg of [0, 120, 240]) {{
        const rad = deg * Math.PI / 180, ca = Math.cos(rad), sa = Math.sin(rad);
        const cs = [];
        for (const lz of [-9, 49]) {{
          for (const ly of [ly0, ly1]) {{
            for (const lx of [-9, 9]) {{
              cs.push(xf(lx*ca - lz*sa, ly, lx*sa + lz*ca));
            }}
          }}
        }}
        addBox8(arr, cs, rgb);
      }}
      return;
    }}

    if (sh.includes("ball_link") || sh.startsWith("pitch_link_")) {{
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, rgb);
      }};
      emitSub(-3.4, 3.4, -3.4, 3.4, lz0 + 10, lz1 - 10);
      emitSub(-8.8, 8.8, -6.0, 5.0, lz0, lz0 + 17);
      emitSub(-8.8, 8.8, -6.0, 5.0, lz1 - 17, lz1);
      return;
    }}

    if (sh.includes("52731") || sh.includes("52730")) {{
      // Heavy-Duty CV Joint: 52731 Male Ball + stem, 52730 Female Bell + 3L integrated axle!
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, rgb);
      }};
      if (sh.includes("52731")) {{
        emitSub(-9.2, 9.2, -9.2, 9.2, -9.0, 9.0);     // CV Male ball head
        emitSub(-6.0, 6.0, -6.0, 6.0, 9.0, 49.5);     // Axle socket barrel
      }} else {{
        emitSub(-12.5, 12.5, -12.5, 12.5, -19.5, 5.0); // CV Female bell cup
        emitSub(-4.8, 4.8, -4.8, 4.8, -69.0, -19.5);   // 3L integrated vertical yoke axle
      }}
      return;
    }}

    if (sh.endsWith("_pitch_horn")) {{
      // Authentic 32140 2x4 L-Beam Thick (4L arm Z=[-9..69], 2L stub X=[-9..29] at Z=[51..69])
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, rgb);
      }};
      emitSub(-9, 9, ly0, ly1, -9, 69);
      emitSub(9, 29, ly0, ly1, 51, 69);
      return;
    }}

    if (sh.includes("airfoil_65422")) {{
      // Official LEGO V-22 Osprey 65422 19L Rotor Blade: 3L root beam (Y=[-29..29]) + swept tapered airfoil (Y=[-350..-24])
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, rgb);
      }};
      emitSub(-9.5, 9.5, -29, 29, -9.5, 9.5); // 3-hole root beam
      const foil1 = [
        xf(-26, -24, -4.2), xf(18, -24, -4.2), xf(-39, -180, -3.2), xf(17, -180, -3.2),
        xf(-26, -24,  4.2), xf(18, -24,  4.2), xf(-39, -180,  3.2), xf(17, -180,  3.2),
      ];
      addBox8(arr, foil1, rgb);
      const foil2 = [
        xf(-39, -180, -3.2), xf(17, -180, -3.2), xf(-31, -350, -1.8), xf(13, -350, -1.8),
        xf(-39, -180,  3.2), xf(17, -180,  3.2), xf(-31, -350,  1.8), xf(13, -350,  1.8),
      ];
      addBox8(arr, foil2, rgb);
      return;
    }}

    if (sh.includes("rotor_blade_99012")) {{
      // Authentic 99012 Technic Rotor Blade: cylindrical axial collar (Y=+10..+30) + swept airfoil blade (Y=0..-128.6)
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, rgb);
      }};
      emitSub(-9, 9, -6, 30, -9, 9);
      const bladeC = [
        xf(-12, -4, -3.5), xf(9, -4, -3.5), xf(-18.5, -128.6, -2), xf(8, -128.6, -2),
        xf(-12, -4,  3.5), xf(9, -4,  3.5), xf(-18.5, -128.6,  2), xf(8, -128.6,  2),
      ];
      addBox8(arr, bladeC, rgb);
      return;
    }}

    if (sh.includes("rotor_blade")) {{
      const cs = [
        xf(-18, ly0, lz0), xf(18, ly0, lz0), xf(-14, ly1, lz0), xf(14, ly1, lz0),
        xf(-11, ly0, lz1), xf(11, ly0, lz1), xf(-11, ly1, lz1), xf(11, ly1, lz1),
      ];
      addBox8(arr, cs, rgb);
      return;
    }}

    if (sh.includes("coll_rack")) {{
      const emitSub = (ax0, ax1, ay0, ay1, az0, az1) => {{
        const cs = [];
        for (const lz of [az0, az1])
          for (const ly of [ay0, ay1])
            for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
        addBox8(arr, cs, rgb);
      }};
      emitSub(lx0, lx1, 0, ly1, lz0, lz1);
      for (let tx = -36; tx <= 36; tx += 8) {{
        emitSub(tx - 2.2, tx + 2.2, ly0, 0.5, lz0 + 1, lz1 - 1);
      }}
      return;
    }}

    if (sh === "sw_fix_anti_ball" || sh === "sw_rot_scissor_ball") {{
      // Authentic 32474 10.2mm Ball Joint (sphere r=12.2 LDU!)
      const r = 11.8, stacks = 6, slices = 10;
      const ctr = xf(0, 0, 0);
      for (let i = 0; i < stacks; i++) {{
        const t0 = -Math.PI/2 + i * Math.PI / stacks;
        const t1 = -Math.PI/2 + (i+1) * Math.PI / stacks;
        for (let j = 0; j < slices; j++) {{
          const p0 = j * 2 * Math.PI / slices;
          const p1 = (j+1) * 2 * Math.PI / slices;
          const v00 = xf(r*Math.cos(t0)*Math.cos(p0), r*Math.sin(t0), r*Math.cos(t0)*Math.sin(p0));
          const v10 = xf(r*Math.cos(t0)*Math.cos(p1), r*Math.sin(t0), r*Math.cos(t0)*Math.sin(p1));
          const v11 = xf(r*Math.cos(t1)*Math.cos(p1), r*Math.sin(t1), r*Math.cos(t1)*Math.sin(p1));
          const v01 = xf(r*Math.cos(t1)*Math.cos(p0), r*Math.sin(t1), r*Math.cos(t1)*Math.sin(p0));
          pushQuad(arr, v00, v10, v11, v01, ctr, rgb);
        }}
      }}
      return;
    }}

    if (sh.includes("_ball") || sh.includes("swash_ball") || sh.includes("horn_ball")) {{
      // 6628 Towball Pin: slim stem + chunky octagonal ball head (plus moving DBG 92696 piston rod for act_X_piston_ball!)
      const segs = 8, rBall = 7.6;
      const emitCylX = (xA, xB, rad, col) => {{
        const cUse = col || rgb;
        const ctr = xf(0.5*(xA+xB), 0, 0), cA = xf(xA, 0, 0), cB = xf(xB, 0, 0);
        const aP = [], bP = [];
        for (let k = 0; k < segs; k++) {{
          const a = (k * 2 * Math.PI) / segs;
          aP.push(xf(xA, rad*Math.cos(a), rad*Math.sin(a)));
          bP.push(xf(xB, rad*Math.cos(a), rad*Math.sin(a)));
        }}
        const nB = [cB[0]-cA[0], cB[1]-cA[1], cB[2]-cA[2]];
        const nl = Math.hypot(nB[0], nB[1], nB[2]) || 1;
        nB[0]/=nl; nB[1]/=nl; nB[2]/=nl;
        const nA = [-nB[0], -nB[1], -nB[2]];
        for (let k = 0; k < segs; k++) {{
          const k2 = (k + 1) % segs;
          pushQuad(arr, aP[k], aP[k2], bP[k2], bP[k], ctr, cUse);
          pushTri(arr, cB, bP[k], bP[k2], nB, cUse);
          pushTri(arr, cA, aP[k2], aP[k], nA, cUse);
        }}
      }};
      emitCylX(lx0, 4, 4.8);
      emitCylX(2, lx1, rBall);
      if (sh.endsWith("_piston_ball")) {{
        // Sliding DBG 92696 Piston Eye & Shaft extending down into fixed 92693 barrel!
        // In R_TOWBALL_MZ/PZ: local +X is +Z/-Z (pin enters eye at local X=+10), local +Y is world -Y_up (DOWN)!
        const dbg = [0.42, 0.43, 0.41];
        const emitRodBox = (ax0, ax1, ay0, ay1, az0, az1) => {{
          const cs = [];
          for (const lz of [az0, az1])
            for (const ly of [ay0, ay1])
              for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
          addBox8(arr, cs, dbg);
        }};
        emitRodBox(0, 20, -9, 9, -9, 9);      // Piston eye housing around pin at X=+10
        emitRodBox(3, 17, 9, 86, -7, 7);      // Extending DBG piston shaft sliding inside LBG 92693!
      }}
      return;
    }}

    if ((sh.includes("_axle") || sh.includes("_shaft") || sh.includes("_rod") || sh.endsWith("_spindle") || sh === "mast_cv_stub" || sh.includes("scissor_pin") || sh === "cyclic_stick" || sh.includes("_pin") || sh.includes("_pivot") || sh.includes("_tip")) && (lx1 - lx0) >= 28 && (ly1 - ly0) <= 18 && (lz1 - lz0) <= 18) {{
      // Slim cylindrical Technic axle / pin along local X!
      const isPin = sh.includes("_pin") || sh.includes("_pivot") || sh.includes("_tip");
      const segs = 8, rad = isPin ? 5.2 : 4.8;
      const ctr = xf(0.5*(lx0+lx1), 0, 0), cA = xf(lx0, 0, 0), cB = xf(lx1, 0, 0);
      const aP = [], bP = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs;
        aP.push(xf(lx0, rad*Math.cos(a), rad*Math.sin(a)));
        bP.push(xf(lx1, rad*Math.cos(a), rad*Math.sin(a)));
      }}
      const nB = [cB[0]-cA[0], cB[1]-cA[1], cB[2]-cA[2]];
      const nl = Math.hypot(nB[0], nB[1], nB[2]) || 1;
      nB[0]/=nl; nB[1]/=nl; nB[2]/=nl;
      const nA = [-nB[0], -nB[1], -nB[2]];
      for (let k = 0; k < segs; k++) {{
        const k2 = (k + 1) % segs;
        pushQuad(arr, aP[k], aP[k2], bP[k2], bP[k], ctr, rgb);
        pushTri(arr, cB, bP[k], bP[k2], nB, rgb);
        pushTri(arr, cA, aP[k2], aP[k], nA, rgb);
      }}
      return;
    }}

    if (sh.includes("worm_gear") || sh.includes("ae1107c") || sh.includes("ujoint") || sh.includes("gimbal_ball") || sh.includes("_bush") || sh.includes("_handle") || sh.includes("_joiner")) {{
      const isY = sh.includes("ae1107c") || sh.includes("gimbal_ball");
      const segs = 12;
      const rad = 0.5 * (lx1 - lx0);
      const ctr = xf(0, isY ? 0.5*(ly0+ly1) : 0, isY ? 0 : 0.5*(lz0+lz1));
      const cA = isY ? xf(0, ly0, 0) : xf(0, 0, lz0);
      const cB = isY ? xf(0, ly1, 0) : xf(0, 0, lz1);
      const aPts = [], bPts = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs;
        const u = rad * Math.cos(a), v = rad * Math.sin(a);
        aPts.push(isY ? xf(u, ly0, v) : xf(u, v, lz0));
        bPts.push(isY ? xf(u, ly1, v) : xf(u, v, lz1));
      }}
      const nB = [cB[0]-cA[0], cB[1]-cA[1], cB[2]-cA[2]];
      const nl = Math.hypot(nB[0], nB[1], nB[2]) || 1;
      nB[0]/=nl; nB[1]/=nl; nB[2]/=nl;
      const nA = [-nB[0], -nB[1], -nB[2]];
      for (let k = 0; k < segs; k++) {{
        const k2 = (k + 1) % segs;
        pushQuad(arr, aPts[k], aPts[k2], bPts[k2], bPts[k], ctr, rgb);
        pushTri(arr, cB, bPts[k], bPts[k2], nB, rgb);
        pushTri(arr, cA, aPts[k2], aPts[k], nA, rgb);
      }}
      return;
    }}

    const corners = [];
    for (let bz = 0; bz < 2; bz++) {{
      const lz = bz ? lz1 : lz0;
      for (let by = 0; by < 2; by++) {{
        const ly = by ? ly1 : ly0;
        for (let bx = 0; bx < 2; bx++) {{
          const lx = bx ? lx1 : lx0;
          corners.push(xf(lx, ly, lz));
        }}
      }}
    }}
    addBox8(arr, corners, rgb);
    return;
  }}

  if (shape === "cyl") {{
    const cx = (x0+x1)*0.5, cz = (z0+z1)*0.5;
    const rx = (x1-x0)*0.5, rz = (z1-z0)*0.5;
    const segs = 10, ctr = [cx, (y0+y1)*0.5, cz];
    for (let i = 0; i < segs; i++) {{
      const a0 = i*2*Math.PI/segs, a1 = (i+1)*2*Math.PI/segs;
      const b0 = [cx+rx*Math.cos(a0), y0, cz+rz*Math.sin(a0)];
      const b1 = [cx+rx*Math.cos(a1), y0, cz+rz*Math.sin(a1)];
      const t0 = [cx+rx*Math.cos(a0), y1, cz+rz*Math.sin(a0)];
      const t1 = [cx+rx*Math.cos(a1), y1, cz+rz*Math.sin(a1)];
      pushQuad(arr, b0, b1, t1, t0, ctr, rgb);
      pushTri(arr, [cx, y1, cz], t0, t1, [0,1,0], rgb);
      pushTri(arr, [cx, y0, cz], b1, b0, [0,-1,0], rgb);
    }}
    return;
  }}

  if (shape === "slope_curved" || shape === "slope_cheese" || shape === "windscreen" || shape === "slope_curved_inv") {{
    const inv = (shape === "slope_curved_inv");
    const corners = [
      [x0,y0,z0], [x1,y0,z0], [x0,y1,z0], [x1,y1,z0],
      [x0,y0,z1], [x1,y0,z1], [x0,y1,z1], [x1,y1,z1]
    ];
    const yTip = inv ? y1 - Math.min(8, (y1-y0)*0.7) : y0 + Math.min(8, (y1-y0)*0.35);
    if (!inv) {{
      if (hdir === "pz") {{ corners[2][1] = yTip; corners[3][1] = yTip; }}
      else if (hdir === "nz") {{ corners[6][1] = yTip; corners[7][1] = yTip; }}
      else if (hdir === "px") {{ corners[2][1] = yTip; corners[6][1] = yTip; }}
      else if (hdir === "nx") {{ corners[3][1] = yTip; corners[7][1] = yTip; }}
    }} else {{
      if (hdir === "pz") {{ corners[0][1] = yTip; corners[1][1] = yTip; }}
      else if (hdir === "nz") {{ corners[4][1] = yTip; corners[5][1] = yTip; }}
      else if (hdir === "px") {{ corners[0][1] = yTip; corners[4][1] = yTip; }}
      else if (hdir === "nx") {{ corners[1][1] = yTip; corners[5][1] = yTip; }}
    }}
    addBox8(arr, corners, rgb);
    return;
  }}

  // Standard box/tile slightly inset 0.3 LDU for crisp LEGO brick seam definition!
  const ins = 0.25;
  const ax0=x0+ins, ax1=x1-ins, ay0=y0+ins, ay1=y1-ins, az0=z0+ins, az1=z1-ins;
  addBox8(arr, [
    [ax0,ay0,az0], [ax1,ay0,az0], [ax0,ay1,az0], [ax1,ay1,az0],
    [ax0,ay0,az1], [ax1,ay0,az1], [ax0,ay1,az1], [ax1,ay1,az1]
  ], rgb);
}}

// Assign each part a stable kinematic bucket key
function bucketKeyOf(studyId, gname, pt) {{
  const sh = String(pt[8] || "");
  const cx = 0.5 * (pt[0] + pt[1]);
  if (studyId === "w1" || studyId === "v1") {{
    if (sh.startsWith("tilt_mot_"))  return gname + "::w1_tilt_mot";
    if (sh.startsWith("tilt_sync_wing_") && sh.endsWith("_L")) return gname + "::w1_tilt_wing_L";
    if (sh.startsWith("tilt_sync_wing_") && sh.endsWith("_R")) return gname + "::w1_tilt_wing_R";
    if ((sh.startsWith("tilt_sync_stub_") || sh.startsWith("tilt_sync_12t_")) && sh.endsWith("_L")) return gname + "::w1_tilt_tip_L";
    if ((sh.startsWith("tilt_sync_stub_") || sh.startsWith("tilt_sync_12t_")) && sh.endsWith("_R")) return gname + "::w1_tilt_tip_R";
    if (sh.startsWith("tilt_sync_ujoint_tip_")) return gname + "::w1_tilt_tip_" + sh.slice(-1);
    if (sh.startsWith("tilt_sync_")) return gname + "::w1_tilt_sync";
    if ((sh.startsWith("tilt_worm_12t_") || sh.startsWith("tilt_worm_drive8t_") || sh.startsWith("tilt_worm_idler_axle_")) && sh.endsWith("_L")) return gname + "::w1_tilt_idler_L";
    if ((sh.startsWith("tilt_worm_12t_") || sh.startsWith("tilt_worm_drive8t_") || sh.startsWith("tilt_worm_idler_axle_")) && sh.endsWith("_R")) return gname + "::w1_tilt_idler_R";
    if (sh.startsWith("tilt_worm_") && sh.endsWith("_L")) return gname + "::w1_tilt_worm_L";
    if (sh.startsWith("tilt_worm_") && sh.endsWith("_R")) return gname + "::w1_tilt_worm_R";
    if (sh.startsWith("icds_wing_") && sh.endsWith("_L")) return gname + "::w1_icds_wing_L";
    if (sh.startsWith("icds_wing_") && sh.endsWith("_R")) return gname + "::w1_icds_wing_R";
    if (sh.startsWith("icds_tip_") || sh.startsWith("icds_ujoint_tip_") || sh === "icds_tagb_12t") return gname + "::w1_icds_tip";
    if (sh.startsWith("icds_"))      return gname + "::w1_icds";
    if (sh.startsWith("mwgb_pto_"))  return gname + "::w1_mwgb_pto";
    if (sh === "mwgb_brake_pivot" || sh === "mwgb_brake_lever") return gname + "::w1_mwgb_brake";
    if (gname.includes("nacella_sx") || gname.includes("nacella_dx")) {{
      const side = gname.includes("nacella_sx") ? "L" : "R";
      const pfx = "nac_" + side + "_";
      if (sh.startsWith(pfx + "pylon_")) return gname + "::nac_" + side + "_pylon";
      if (sh.startsWith(pfx + "rotor_") || sh === pfx + "swash_rot") return gname + "::nac_" + side + "_rotor";
      if (sh.startsWith(pfx + "eng_"))   return gname + "::nac_" + side + "_eng";
      if (sh === pfx + "owc_arm" || sh === pfx + "owc_idler_pin") return gname + "::nac_" + side + "_owc_arm";
      if (sh === pfx + "owc_idler_16t")  return gname + "::nac_" + side + "_owc_idler";
      return gname + "::nac_" + side + "_frame";
    }}
    return gname;
  }}
  if (studyId === "n2" || studyId === "n2m" || studyId === "n3") {{
    if (sh.startsWith("xl_out_"))   return gname + "::n3_xl_shaft";
    if (sh === "xl_owc_arm" || sh === "xl_owc_idler_pin" || sh === "xl_owc_idler_bush") return gname + "::n3_owc_arm";
    if (sh === "xl_owc_idler_16t")  return gname + "::n3_owc_idler";
    if (sh.startsWith("prgb_lay_")) return gname + "::n3_lay_shaft";
    if (sh.startsWith("icds_out_")) return gname + "::n3_icds_shaft";
    if (sh.startsWith("mast_") || sh === "scissor_mast_hub" || sh === "scissor_mast_bush" || sh === "scissor_pin_top") return gname + "::n2_mast";
    if (sh.startsWith("rotor_crank_")) return gname + "::n2_rotor_crank";
    if (sh.startsWith("act_A_drive_") || sh === "motor_A_direct_axle") return gname + "::n2_actA_drv";
    if (sh.startsWith("act_A_crank_") && sh !== "act_A_crank_bearing") return gname + "::n2_actA_crk";
    if (sh === "act_A_piston_ball") return gname + "::n2_actA_piston";
    if (sh === "act_A_pushrod")     return gname + "::n2_actA_link";
    if (sh.startsWith("act_B_drive_") || sh === "motor_B_direct_axle") return gname + "::n2_actB_drv";
    if (sh.startsWith("act_B_crank_") && sh !== "act_B_crank_bearing") return gname + "::n2_actB_crk";
    if (sh === "act_B_piston_ball") return gname + "::n2_actB_piston";
    if (sh === "act_B_pushrod")     return gname + "::n2_actB_link";
    if (sh.startsWith("act_C_drive_") || sh === "motor_C_direct_axle") return gname + "::n2_actC_drv";
    if (sh.startsWith("act_C_crank_") && sh !== "act_C_crank_bearing") return gname + "::n2_actC_crk";
    if (sh === "act_C_piston_ball") return gname + "::n2_actC_piston";
    if (sh === "act_C_pushrod")     return gname + "::n2_actC_link";
    if (sh === "gimbal_slider" || sh.startsWith("gimbal_roll_")) return gname + "::n2_gimbal_slider";
    if (sh === "gimbal_ring"   || sh.startsWith("gimbal_pitch_")) return gname + "::n2_gimbal_ring";
    if (sh === "anti_arm_lo") return gname + "::n2_anti_lo";
    if (sh === "anti_knee_axle" || sh === "anti_arm_hi_fork" || sh === "anti_mid_axle" || sh === "anti_arm_hi_socket") return gname + "::n2_anti_hi";
    if (sh.startsWith("sw_fix_")) return gname + "::n2_sw_fix";
    if (sh.startsWith("sw_rot_")) return gname + "::n2_sw_rot";
    if (sh === "scissor_arm_hi") return gname + "::n2_sc_hi";
    if (sh === "scissor_knee_axle" || sh === "scissor_arm_lo_fork" || sh === "scissor_mid_axle" || sh === "scissor_arm_lo_socket") return gname + "::n2_sc_lo";
    if (sh.startsWith("yoke_")) return gname + "::n2m_yoke";
    if (sh.startsWith("blade_0_")) return gname + "::n2m_blade_0";
    if (sh.startsWith("blade_1_")) return gname + "::n2m_blade_1";
    if (sh.startsWith("blade_2_")) return gname + "::n2m_blade_2";
    if (sh === "pitch_link_0") return gname + "::n2m_pl_0";
    if (sh === "pitch_link_1") return gname + "::n2m_pl_1";
    if (sh === "pitch_link_2") return gname + "::n2m_pl_2";
    return gname;
  }}
  if (studyId === "s1c") {{
    if (sh.startsWith("tilt_crank_")) return gname + "::tilt_crank";
    if (sh.startsWith("tilt_sync_")) return gname + "::tilt_sync";
    if (sh.startsWith("tilt_worm_") && sh.endsWith("_L")) return gname + "::tilt_worm_L";
    if (sh.startsWith("tilt_worm_") && sh.endsWith("_R")) return gname + "::tilt_worm_R";
    if (sh.startsWith("icds_")) return gname + "::icds_spin";
    if (sh.startsWith("mwgb_pto_")) return gname + "::mwgb_pto";
    if (sh === "mwgb_brake_pivot" || sh === "mwgb_brake_lever" || sh === "mwgb_brake_pin" || sh === "mwgb_brake_knob") return gname + "::mwgb_brake";
    if (gname === "sub_gruppo_sx_oei" || gname === "sub_gruppo_dx_oei") {{
      const side = (gname === "sub_gruppo_sx_oei") ? "L" : "R";
      const pfx = "nac_" + side + "_";
      if (sh.startsWith(pfx + "pylon_")) return gname + "::nac_" + side + "_pylon";
      if (sh.startsWith(pfx + "rotor_")) return gname + "::nac_" + side + "_rotor";
      if (sh.startsWith(pfx + "eng_")) return gname + "::nac_" + side + "_eng";
      if (sh === pfx + "owc_arm" || sh === pfx + "owc_idler_pin") return gname + "::nac_" + side + "_owc_arm";
      if (sh === pfx + "owc_idler_16t") return gname + "::nac_" + side + "_owc_idler";
      return gname + "::nac_" + side + "_frame";
    }}
    return gname;
  }}
  if (studyId === "s5b") {{
    if (sh.startsWith("crank_")) return gname + "::crank_x";
    if (sh.startsWith("mast_") || sh.startsWith("hub_") || sh === "rot_scissor_pin") return gname + "::spin_mast";
    if (sh === "coll_pinion_axle" || sh === "coll_pinion_8t" || sh === "coll_lever_24t" || sh.startsWith("coll_handle")) return gname + "::coll_pinion";
    if (sh === "coll_rack" || sh === "coll_carrier" || sh.startsWith("coll_fork") || sh === "coll_swash_pivot" || sh.startsWith("coll_guide_slider") || sh === "coll_guide_pin") return gname + "::coll_carriage";
    if (sh === "cyclic_stick" || sh === "cyclic_ujoint" || sh === "cyc_gimbal_hub") return gname + "::cyc_stick";
    if (sh === "cyc_pitch_shaft" || sh === "cyc_pitch_rocker" || sh === "cyc_pitch_pin1") return gname + "::cyc_pitch_rocker";
    if (sh === "cyc_pitch_tierod" || sh === "cyc_pitch_pin2") return gname + "::cyc_pitch_tierod";
    if (sh === "cyc_pitch_bell_axle" || sh === "cyc_pitch_bellcrank" || sh === "cyc_pitch_output" || sh === "cyc_pitch_ball_lo") return gname + "::cyc_pitch_bell";
    if (sh === "cyc_roll_crosslink" || sh === "cyc_roll_pin1" || sh === "cyc_roll_pin2") return gname + "::cyc_roll_cross";
    if (sh === "cyc_roll_shaft" || sh === "cyc_roll_crank_front" || sh === "cyc_roll_rocker" || sh === "cyc_roll_ball_lo") return gname + "::cyc_roll_shaft";
    if (sh === "cyc_pitch_ball_link") return gname + "::cyc_pitch_link";
    if (sh === "cyc_roll_ball_link") return gname + "::cyc_roll_link";
    if (sh.startsWith("stat_")) return gname + "::stat_swash";
    if (sh.startsWith("rot_")) return gname + "::rot_swash";
    if (sh.startsWith("pitch_link_")) return gname + "::pitch_link_" + sh.split("_")[2];
    if (sh.startsWith("blade_")) return gname + "::blade_" + sh.split("_")[1];
    return gname;
  }}
  if (studyId === "s1b") {{
    if (gname === "sub_banco_classico") {{
      if (sh === "mwgb_12t_z" || sh === "mwgb_acc_axle" || sh === "mwgb_16t_drv") return gname + "::mwgb_drv";
      if (sh === "mwgb_16t_brk" || sh === "mwgb_brk_axle" || sh === "mwgb_40t_brake" || sh === "mwgb_brk_bush") return gname + "::mwgb_brk";
      if (sh === "tilt_sync_axle" || sh === "tilt_sync_join" || sh === "tilt_sync_12t_x" || sh === "tilt_crank_12t_x") return gname + "::tilt_sync";
      if (sh === "tilt_crank_12t_z" || sh === "tilt_crank_axle" || sh === "tilt_crank_24t") return gname + "::tilt_crank";
      if (sh === "tilt_worm_gear" || sh === "tilt_worm_axle" || sh === "tilt_worm_12t_z") return gname + (cx < 0 ? "::worm_L" : "::worm_R");
      return gname;
    }}
    if (gname === "sub_albero_cardanico") return gname + "::spin_x";
    if (gname === "sub_nacella_sx_classica" || gname === "sub_carenatura_sx_classica") {{
      if (sh === "pylon_axle" || sh === "pylon_axle_rear" || sh === "tagb_pyl_20t" || sh === "prgb_hi_24t" || sh === "prgb_stub_bush") return gname + "::nac_sx_hi";
      if (sh === "prgb_mid_axle" || sh === "prgb_mid_8t" || sh === "prgb_mid_24t") return gname + "::nac_sx_mid";
      if (sh === "eng_out_8t" || sh === "eng_main_axle" || sh === "eng_joiner") return gname + "::nac_sx_eng";
      return gname + "::nac_sx";
    }}
    if (gname === "sub_nacella_dx_classica" || gname === "sub_carenatura_dx_classica") {{
      if (sh === "pylon_axle" || sh === "pylon_axle_rear" || sh === "tagb_pyl_20t" || sh === "prgb_hi_24t" || sh === "prgb_stub_bush") return gname + "::nac_dx_hi";
      if (sh === "prgb_mid_axle" || sh === "prgb_mid_8t" || sh === "prgb_mid_24t") return gname + "::nac_dx_mid";
      if (sh === "eng_out_8t" || sh === "eng_main_axle" || sh === "eng_joiner") return gname + "::nac_dx_eng";
      return gname + "::nac_dx";
    }}
    return gname;
  }}
  if (studyId === "s1") {{
    if (gname === "sub_albero_interconnessione") {{
      if (sh === "interconnect_axle" || sh === "gear_mwgb_x" || sh.startsWith("gear_tagb_in")) return gname + "::spin_x";
      if (sh === "mwgb_acc_axle" || sh === "gear_mwgb_z") return gname + "::spin_mwgb_z";
      return gname;
    }}
    if (gname === "sub_nacella_sx_struttura" || gname === "sub_carenatura_sx") {{
      if (sh === "eng_main_axle" || sh === "gear_eng_out") return gname + "::nac_sx_eng";
      if (sh === "pylon_driveshaft" || sh === "prgb_output_stub_collar" || sh === "gear_prgb_hi" || sh === "gear_tagb_pylon") return gname + "::nac_sx_pyl";
      if (sh === "prgb_drop_axle") return gname + "::nac_sx_drop";
      return gname + "::nac_sx";
    }}
    if (gname === "sub_nacella_dx_struttura" || gname === "sub_carenatura_dx") {{
      if (sh === "eng_main_axle" || sh === "gear_eng_out") return gname + "::nac_dx_eng";
      if (sh === "pylon_driveshaft" || sh === "prgb_output_stub_collar" || sh === "gear_prgb_hi" || sh === "gear_tagb_pylon") return gname + "::nac_dx_pyl";
      if (sh === "prgb_drop_axle") return gname + "::nac_dx_drop";
      return gname + "::nac_dx";
    }}
    return gname;
  }}
  if (studyId === "s3") {{
    if (gname === "sub_flaperon_interno") return gname + "::flap_inb";
    if (gname === "sub_flaperon_esterno") return gname + "::flap_outb";
    if (gname === "sub_attuatori_fbw") {{
      const side = (cx < 400) ? "inb" : "outb";
      return gname + "::" + sh + "_" + side;
    }}
    return gname;
  }}
  if (studyId === "s4") {{
    if (sh === "cyclic_stick") return gname + (cx < 0 ? "::stick_L" : "::stick_R");
    if (sh === "tcl_lever") return gname + (cx < -30 ? "::tcl_L" : "::tcl_R");
    return gname;
  }}
  if (studyId === "s5") {{
    if (sh === "coll_carr" || sh === "stat_swash" || sh === "rot_swash" || sh === "rotor_hub" ||
        sh.startsWith("servo_rod_") || sh.startsWith("pitch_link_") || sh.startsWith("blade_")) {{
      return gname + "::" + sh;
    }}
    return gname;
  }}
  return gname;
}}

function solveN2IK(meta) {{
  const gY    = meta.gimbalY || 280.0;
  const pY    = meta.pistonY || 240.0;
  const qY    = meta.plateBallY || 340.0;
  const rodL  = qY - pY; // Exact 100.0 LDU (2739a Steering Link 6L)
  const dY    = meta.driveY || 40.0;
  const dy    = kin.n2Coll;
  const pDeg  = kin.n2Pitch, rDeg = kin.n2Roll;
  const azDeg = kin.n2Azim, azRad = azDeg * Math.PI / 180.0;

  // 1. Exact 2-Axis Gimbal U (Roll on Green 64179 around Z, then Pitch on Blue yoke around local X) + Cylindrical Slider C (vertical dy):
  const sliderM = m4Trans(0, dy, 0);
  const ringM   = m4Mul(sliderM, m4PivotXYZ(0, gY, 0, 0, 0, -rDeg));
  const swFixM  = m4Mul(ringM,   m4PivotXYZ(0, gY, 0, pDeg, 0, 0));
  const rotM    = m4RotY(-azRad);
  const swRotM  = m4Mul(swFixM,  rotM);

  // 2. Exact 3x P-S-S Inverse Kinematics (true 3D tilted 2739a pushrods of constant length L=100.0 LDU):
  const actSpec = [
    {{ k: "A", b: meta.actA || [0, -140],   base: meta.actBaseA || [0, -120] }},
    {{ k: "B", b: meta.actB || [-100, 80],  base: meta.actBaseB || [-100, 60] }},
    {{ k: "C", b: meta.actC || [100, 80],   base: meta.actBaseC || [100, 60] }},
  ];
  const acts = {{}};
  for (const s of actSpec) {{
    const P0 = [s.b[0], pY, s.b[1]];
    const Q0 = [s.b[0], qY, s.b[1]];
    const Q1 = m4MulPt(swFixM, Q0);
    const dx = Q1[0] - s.b[0], dz = Q1[2] - s.b[1];
    const vert = Math.sqrt(Math.max(100.0, rodL*rodL - dx*dx - dz*dz));
    const pyNow = Q1[1] - vert;
    const h = pyNow - pY;
    const P1 = [s.b[0], pyNow, s.b[1]];
    acts[s.k] = {{
      h, base: s.base, P0, Q0, P1, Q1,
      linkM: m4AlignSeg(P0, Q0, [0, 0, 1], P1, Q1, [0, 0, 1]),
    }};
  }}

  // 3. Exact 3D R-R-S Anti-Rotation Scissor (Green, base hinge R along X at [0,180,160], ball S on Roll axis [0,280,140]):
  const aBase = meta.antiBase || [0, 180, 160];
  const aQ0   = meta.antiBall || [0, 280, 140];
  const aL1   = meta.antiL1 || 120.0, aL2 = meta.antiL2 || 80.0;
  const aK0   = solve2Bar3D(aBase, aQ0, aL1, aL2, [1, 0, 0], [0, 0, 1]);
  const aQ1   = m4MulPt(swFixM, aQ0);
  const aOffX = aQ1[0] - aBase[0];
  const aQ1p  = [aBase[0], aQ1[1], aQ1[2]];
  const aL2p  = Math.sqrt(Math.max(16.0, aL2*aL2 - aOffX*aOffX));
  const aK1   = solve2Bar3D(aBase, aQ1p, aL1, aL2p, [1, 0, 0], [0, 0, 1]);
  const antiLoM = m4AlignSeg(aBase, aK0, [1, 0, 0], aBase, aK1, [1, 0, 0]);
  const antiHiM = m4AlignSeg(aK0, aQ0, [1, 0, 0], aK1, aQ1, [1, 0, 0]);

  // 4. Exact 3D R-R-S Rotating Drive Scissor (Orange, top hinge R spinning on Mast, ball S on Yellow swashplate):
  const sT0   = meta.scissorTop  || [-20, 460, -20];
  const sQ0   = meta.scissorBall || [-100, 360, -20];
  const sL1   = meta.scissorL1 || 80.0, sL2 = meta.scissorL2 || 80.0;
  const sK0   = solve2Bar3D(sT0, sQ0, sL1, sL2, [0, 0, 1], [-1, 0, 0]);
  const sT1   = m4MulPt(rotM, sT0);
  const sQ1   = m4MulPt(swRotM, sQ0);
  const sH1   = vNorm(m4MulPt(rotM, [0, 0, 1]));
  const sHint = vNorm(m4MulPt(rotM, [-1, 0, 0]));
  const sOff  = (sQ1[0]-sT1[0])*sH1[0] + (sQ1[1]-sT1[1])*sH1[1] + (sQ1[2]-sT1[2])*sH1[2];
  const sQ1p  = [sQ1[0] - sOff*sH1[0], sQ1[1] - sOff*sH1[1], sQ1[2] - sOff*sH1[2]];
  const sL2p  = Math.sqrt(Math.max(16.0, sL2*sL2 - sOff*sOff));
  const sK1   = solve2Bar3D(sT1, sQ1p, sL1, sL2p, sH1, sHint);
  const scHiM = m4AlignSeg(sT0, sK0, [0, 0, 1], sT1, sK1, sH1);
  const scLoM = m4AlignSeg(sK0, sQ0, [0, 0, 1], sK1, sQ1, sH1);

  // 5. Exact 6-DOF V-22 Rotor Head IK (Heavy-Duty CV Gimbal 52730/52731 + 120-deg Yoke 44374 + 3x Feathering Blades 65422 + 3x Pitch Links 32293):
  let yokeM = rotM;
  const bladeM = [rotM, rotM, rotM];
  const plM = [rotM, rotM, rotM];
  const bladePitchDeg = [0, 0, 0];
  if (meta.hubY && meta.swPlBalls && meta.bladeTheta0Deg) {{
    const hubY = meta.hubY;
    const bY = meta.bladeY || 780.0;
    const Lpl = meta.plLen || 160.0;
    const Rhorn = meta.hornR || 100.0;
    const Lhorn = meta.hornL || 60.0;
    const phi0 = (meta.phiBaseDeg || 149.036243) * Math.PI / 180.0;
    const cb0 = Math.cos(phi0), sb0 = Math.sin(phi0);
    const gPitch = kin.n2GimbalPitch || 0.0;
    const gRoll  = kin.n2GimbalRoll  || 0.0;

    // Homokinetic CV Joint centered at (0, hubY, 0): world tip-path-plane flapping tilt + 1:1 constant-velocity azimuth spin!
    const gimbalM = m4PivotXYZ(0, hubY, 0, gPitch, 0, -gRoll);
    yokeM = m4Mul(gimbalM, rotM);
    const yokeInv = m4RigidInv(yokeM);

    const armsLocal = [
      [0.0, 1.0],
      [-Math.sqrt(3.0) * 0.5, -0.5],
      [ Math.sqrt(3.0) * 0.5, -0.5],
    ];
    for (let k = 0; k < 3; k++) {{
      const [lxA, lzA] = armsLocal[k];
      const ux = cb0 * lxA + sb0 * lzA;
      const uz = -sb0 * lxA + cb0 * lzA;
      const vx = uz, vz = -ux;
      const uVec = [ux, 0.0, uz];
      const pSw0 = meta.swPlBalls[k];
      const pSw1 = m4MulPt(swRotM, pSw0);
      // Express transformed swashplate lower ball in Yoke local rigid frame:
      const pSwY = m4MulPt(yokeInv, pSw1);
      const dx = pSwY[0] - Rhorn * ux;
      const dy = pSwY[1] - bY;
      const dz = pSwY[2] - Rhorn * uz;
      const aCoef = 2.0 * Lhorn * (dx * vx + dz * vz);
      const bCoef = 2.0 * Lhorn * dy;
      const rhs = (dx*dx + dy*dy + dz*dz) + Lhorn*Lhorn - Lpl*Lpl;
      const amp = Math.hypot(aCoef, bCoef) || 1e-9;
      const phiEq = Math.atan2(bCoef, aCoef);
      const ratio = Math.max(-1.0, Math.min(1.0, rhs / amp));
      const dAng = Math.acos(ratio);
      const wrap = (a) => ((a + Math.PI) % (2.0 * Math.PI) + 2.0 * Math.PI) % (2.0 * Math.PI) - Math.PI;
      const c1 = wrap(phiEq + dAng), c2 = wrap(phiEq - dAng);
      // Operating pitch branch centered near +0.20 rad (+11 deg, covers [-50..+70 deg] without branch flip!)
      const theta = (Math.abs(c1 - 0.20) < Math.abs(c2 - 0.20)) ? c1 : c2;
      bladePitchDeg[k] = theta * 180.0 / Math.PI;

      const theta0 = meta.bladeTheta0Deg[k] * Math.PI / 180.0;
      const dTheta = theta - theta0;
      // Right-handed Rodrigues rotation around uVec through (0, bY, 0): uVec x vVec = (0, +1, 0) = +wVec!
      const featherM = m4Mul(m4Trans(0, bY, 0), m4Mul(m4AxisAngle(uVec, dTheta), m4Trans(0, -bY, 0)));
      bladeM[k] = m4Mul(yokeM, featherM);

      // Exact rest & current Pitch Horn ball centers -> m4AlignSeg locks 32293 to <1e-12 LDU!
      const ct0 = Math.cos(theta0), st0 = Math.sin(theta0);
      const pH0 = [Rhorn * ux + Lhorn * ct0 * vx, bY + Lhorn * st0, Rhorn * uz + Lhorn * ct0 * vz];
      const pH1 = m4MulPt(bladeM[k], pH0);
      const ref0 = vNorm([-pSw0[0], 0.0, -pSw0[2]]);
      const ref1 = vNorm(m4MulDir(swRotM, ref0));
      plM[k] = m4AlignSeg(pSw0, pH0, ref0, pSw1, pH1, ref1);
    }}
  }}

  return {{ dY, azDeg, azRad, rotM, sliderM, ringM, swFixM, swRotM, acts, antiLoM, antiHiM, scHiM, scLoM, yokeM, bladeM, plM, bladePitchDeg }};
}}

function computeBucketMatrix(study, bkey, t) {{
  const meta = study.meta;
  const parts = bkey.split("::");
  if (parts.length < 2) return m4Id();
  const tag = parts[1];

  if (study.meta.id === "w1" || study.meta.id === "v1") {{
    const pY = meta.pivotY ?? 200, pZ = meta.pivotZ ?? -80;
    const rY = meta.rootY ?? 140,  rZ0 = meta.rootZ ?? 0;
    const sY = meta.syncY ?? 140,  sZ = meta.syncZ ?? 110;
    const stY = meta.syncTipY ?? 200, stZ = meta.syncTipZ ?? 30;
    const wZ = meta.wormZ ?? 10;
    const ttX = meta.ttX ?? 900,   nX = meta.nacX ?? 1040;
    const wDX = meta.wingDX ?? 720;
    const rZ = meta.rotorZ ?? -40, eZ = meta.engZ ?? -140;
    const iDX = meta.idlerDX ?? 26.458, iZ = meta.idlerZ ?? -110;
    const owcOut = meta.owcOutDeg ?? 16.6;
    const bY = meta.brakeY ?? 180, bZ = meta.brakeZ ?? 40;
    const wormDeg = kin.w1Tilt * 60.0;
    const rotorDeg = kin.w1Phase;
    const icdsDeg = rotorDeg * 3.0;
    const tiltM = m4PivotX(pY, pZ, kin.w1Tilt);

    function m4PivotAxis(px, py, pz, ax, ay, az, deg) {{
      const len = Math.hypot(ax, ay, az) || 1;
      const ux = ax / len, uy = ay / len, uz = az / len;
      const rad = deg * Math.PI / 180, c = Math.cos(rad), s = Math.sin(rad), t = 1 - c;
      const R = [
        t*ux*ux + c,      t*ux*uy + s*uz, t*ux*uz - s*uy, 0,
        t*ux*uy - s*uz,   t*uy*uy + c,    t*uy*uz + s*ux, 0,
        t*ux*uz + s*uy,   t*uy*uz - s*ux, t*uz*uz + c,    0,
        0, 0, 0, 1
      ];
      const T1 = [1,0,0,0, 0,1,0,0, 0,0,1,0, -px,-py,-pz,1];
      const T2 = [1,0,0,0, 0,1,0,0, 0,0,1,0,  px, py, pz,1];
      return m4Mul(T2, m4Mul(R, T1));
    }}

    if (tag === "w1_tilt_mot")     return m4PivotXYZ(0, sY, 0, 0, 0, wormDeg);
    if (tag === "w1_tilt_sync")    return m4PivotXYZ(0, sY, sZ, wormDeg, 0, 0);
    if (tag === "w1_tilt_wing_L")  return m4PivotAxis(-120, sY, sZ,  wDX, -60,  80, wormDeg);
    if (tag === "w1_tilt_wing_R")  return m4PivotAxis( 120, sY, sZ,  wDX,  60, -80, wormDeg);
    if (tag === "w1_tilt_tip_L")   return m4PivotXYZ(0, stY, stZ, wormDeg, 0, 0);
    if (tag === "w1_tilt_tip_R")   return m4PivotXYZ(0, stY, stZ, wormDeg, 0, 0);
    if (tag === "w1_tilt_idler_L") return m4PivotXYZ(-ttX, 0, stZ, 0,  wormDeg, 0);
    if (tag === "w1_tilt_idler_R") return m4PivotXYZ( ttX, 0, stZ, 0, -wormDeg, 0);
    if (tag === "w1_tilt_worm_L")  return m4PivotXYZ(-ttX, 0, wZ,  0, -wormDeg, 0);
    if (tag === "w1_tilt_worm_R")  return m4PivotXYZ( ttX, 0, wZ,  0,  wormDeg, 0);
    if (tag === "w1_icds")         return m4PivotXYZ(0, rY, rZ0, -icdsDeg, 0, 0);
    if (tag === "w1_icds_wing_L")  return m4PivotAxis(-120, rY, rZ0,  wDX, -60,  80, -icdsDeg);
    if (tag === "w1_icds_wing_R")  return m4PivotAxis( 120, rY, rZ0,  wDX,  60, -80, -icdsDeg);
    if (tag === "w1_icds_tip")     return m4PivotXYZ(0, pY, pZ, -icdsDeg, 0, 0);
    if (tag === "w1_mwgb_pto")     return m4PivotXYZ(0, rY, 0, 0, 0, -icdsDeg);
    if (tag === "w1_mwgb_brake")   return m4PivotXYZ(0, bY, bZ, kin.w1Brake ? -18 : 0, 0, 0);

    if (tag.startsWith("nac_L_") || tag.startsWith("nac_R_")) {{
      const isL = tag.startsWith("nac_L_");
      const s = isL ? -1 : 1;
      const engDeg = isL ? kin.w1EngLPhase : kin.w1EngRPhase;
      const armT = isL ? kin.w1ArmL : kin.w1ArmR;
      const swingM = m4PivotXYZ(s * nX, 0, eZ, 0, s * armT * owcOut, 0);
      const sub = tag.slice(6);
      if (sub === "frame")     return tiltM;
      if (sub === "pylon")     return m4Mul(tiltM, m4PivotXYZ(s * nX, 0, pZ, 0, -s * icdsDeg, 0));
      if (sub === "rotor")     return m4Mul(tiltM, m4PivotXYZ(s * nX, 0, rZ, 0,  s * rotorDeg, 0));
      if (sub === "eng")       return m4Mul(tiltM, m4PivotXYZ(s * nX, 0, eZ, 0, -s * engDeg, 0));
      if (sub === "owc_arm")   return m4Mul(tiltM, swingM);
      if (sub === "owc_idler") {{
        const idlSpin = m4PivotXYZ(s * (nX + iDX), 0, iZ, 0, s * engDeg, 0);
        return m4Mul(tiltM, m4Mul(swingM, idlSpin));
      }}
      return tiltM;
    }}
    return m4Id();
  }}

  if (study.meta.id === "n2" || study.meta.id === "n2m" || study.meta.id === "n3") {{
    const ik = solveN2IK(meta);
    const A = ik.acts.A, B = ik.acts.B, C = ik.acts.C;
    const xlZ = meta.prgbXlZ || 120;
    const layZ = meta.prgbLayZ || 60;
    const ratio = meta.prgbRatio || 5.0;
    const owcSwing = m4PivotXYZ(0, 0, xlZ, 0, -(kin.n3OwcArm || 0) * (meta.owcOutDeg || 16.6), 0);
    if (tag === "n3_xl_shaft")      return m4PivotXYZ(0, 0, xlZ, 0, ratio * kin.n3XlPhase, 0);
    if (tag === "n3_owc_arm")       return owcSwing;
    if (tag === "n3_owc_idler")     return m4Mul(owcSwing, m4PivotXYZ(meta.owcIdlerX || 26.458, 0, meta.owcIdlerZ || 90, 0, -ratio * kin.n3XlPhase, 0));
    if (tag === "n3_lay_shaft")     return m4PivotXYZ(0, 0, layZ, 0, ratio * ik.azDeg, 0);
    if (tag === "n3_icds_shaft")    return m4PivotXYZ(0, meta.icdsY || 140, 0, -(5.0/3.0) * ik.azDeg, 0, 0);
    if (tag === "n2_mast")          return ik.rotM;
    if (tag === "n2_rotor_crank")   return m4PivotXYZ(0, ik.dY, 0, 0, 0, ik.azDeg);
    if (tag === "n2_actA_drv")      return m4PivotXYZ(A.base[0], 0, A.base[1], 0, A.h * 18.0, 0);
    if (tag === "n2_actA_crk")      return m4PivotXYZ(0, ik.dY, 0, 0, 0, A.h * 18.0);
    if (tag === "n2_actA_piston")   return m4Trans(0, A.h, 0);
    if (tag === "n2_actA_link")     return A.linkM;
    if (tag === "n2_actB_drv")      return m4PivotXYZ(B.base[0], 0, B.base[1], 0, B.h * 18.0, 0);
    if (tag === "n2_actB_crk")      return m4PivotXYZ(0, ik.dY, B.base[1], B.h * 18.0, 0, 0);
    if (tag === "n2_actB_piston")   return m4Trans(0, B.h, 0);
    if (tag === "n2_actB_link")     return B.linkM;
    if (tag === "n2_actC_drv")      return m4PivotXYZ(C.base[0], 0, C.base[1], 0, C.h * 18.0, 0);
    if (tag === "n2_actC_crk")      return m4PivotXYZ(0, ik.dY, C.base[1], -C.h * 18.0, 0, 0);
    if (tag === "n2_actC_piston")   return m4Trans(0, C.h, 0);
    if (tag === "n2_actC_link")     return C.linkM;
    if (tag === "n2_gimbal_slider") return ik.sliderM;
    if (tag === "n2_gimbal_ring")   return ik.ringM;
    if (tag === "n2_anti_lo")       return ik.antiLoM;
    if (tag === "n2_anti_hi")       return ik.antiHiM;
    if (tag === "n2_sw_fix")        return ik.swFixM;
    if (tag === "n2_sw_rot")        return ik.swRotM;
    if (tag === "n2_sc_hi")         return ik.scHiM;
    if (tag === "n2_sc_lo")         return ik.scLoM;
    if (tag === "n2m_yoke")         return ik.yokeM;
    if (tag === "n2m_blade_0")      return ik.bladeM[0];
    if (tag === "n2m_blade_1")      return ik.bladeM[1];
    if (tag === "n2m_blade_2")      return ik.bladeM[2];
    if (tag === "n2m_pl_0")         return ik.plM[0];
    if (tag === "n2m_pl_1")         return ik.plM[1];
    if (tag === "n2m_pl_2")         return ik.plM[2];
    return m4Id();
  }}

  if (study.meta.id === "s1c") {{
    const pY = meta.pivotY || 166, pZ = meta.pivotZ || 0;
    const wY = meta.wormY || 78, sZ = meta.syncZ || 120;
    const ttX = meta.ttX || 260, gX = meta.gearX || 336;
    const rZ = meta.rotorZ || 40, eZ = meta.engZ || 100;
    const iDX = meta.idlerDX || 26.458, iZ = meta.idlerZ || 70;
    const owcOut = meta.owcOutDeg || 16.6;
    const bY = meta.brakeY || 206, bZ = meta.brakeZ || 60;
    const wormDeg = kin.s1cTilt * 60.0;
    const rotorDeg = kin.s1cPhase;
    const icdsDeg = rotorDeg * 3.0;
    const tiltM = m4PivotX(pY, pZ, kin.s1cTilt);

    if (tag === "tilt_crank")  return m4PivotXYZ(0, wY, 0, 0, 0, wormDeg);
    if (tag === "tilt_sync")   return m4PivotXYZ(0, wY, sZ, wormDeg, 0, 0);
    if (tag === "tilt_worm_L") return m4PivotXYZ(-ttX, wY, 0, 0, 0, wormDeg);
    if (tag === "tilt_worm_R") return m4PivotXYZ( ttX, wY, 0, 0, 0, -wormDeg);
    // Real V-22 rotation: ICDS = -icdsDeg -> Left Pylon +3x CCW -> Left Rotor -1x CW; Right Pylon -3x CW -> Right Rotor +1x CCW!
    if (tag === "icds_spin")   return m4PivotXYZ(0, pY, pZ, -icdsDeg, 0, 0);
    if (tag === "mwgb_pto")    return m4PivotXYZ(0, pY, 0, 0, 0, -icdsDeg);
    if (tag === "mwgb_brake")  return m4PivotXYZ(0, bY, bZ, kin.s1cBrake ? -18 : 0, 0, 0);

    if (tag.startsWith("nac_L_") || tag.startsWith("nac_R_")) {{
      const isL = tag.startsWith("nac_L_");
      const s = isL ? -1 : 1;
      const engDeg = isL ? kin.s1cEngLPhase : kin.s1cEngRPhase;
      const armT = isL ? kin.s1cArmL : kin.s1cArmR;
      const swingM = m4PivotXYZ(s * gX, 0, eZ, 0, -s * armT * owcOut, 0);
      const sub = tag.slice(6);
      if (sub === "frame")     return tiltM;
      if (sub === "pylon")     return m4Mul(tiltM, m4PivotXYZ(s * gX, 0, 0,  0, -s * icdsDeg, 0));
      if (sub === "rotor")     return m4Mul(tiltM, m4PivotXYZ(s * gX, 0, rZ, 0,  s * rotorDeg, 0));
      if (sub === "eng")       return m4Mul(tiltM, m4PivotXYZ(s * gX, 0, eZ, 0,  s * engDeg, 0));
      if (sub === "owc_arm")   return m4Mul(tiltM, swingM);
      if (sub === "owc_idler") {{
        const idlSpin = m4PivotXYZ(s * (gX + iDX), 0, iZ, 0, -s * engDeg, 0);
        return m4Mul(tiltM, m4Mul(swingM, idlSpin));
      }}
      return tiltM;
    }}
  }}

  if (study.meta.id === "s5b") {{
    const dy = (kin.s5bColl - 5.0) * 1.4;
    const pDeg = kin.s5bCycPitch, rDeg = kin.s5bCycRoll;
    const pRad = pDeg * Math.PI / 180, rRad = rDeg * Math.PI / 180;
    const azDeg = kin.s5bAzim, azRad = azDeg * Math.PI / 180;
    const rArm = meta.rArm || 60.0;
    const swY = meta.swashY || 274, bY = meta.bladeY || 514;
    const stY = meta.stickY || 54, stZ = meta.stickZ || 120;
    const bellY = meta.bellY || 94, bellZ = meta.bellZ || 60;
    const rollY = meta.rollAxY || 94, rollX = meta.rollAxX || -60;

    if (tag === "crank_x")          return m4PivotXYZ(0, meta.crankY || 46, 0, azDeg * (20 / 12), 0, 0);
    if (tag === "spin_mast")        return m4RotY(-azRad);
    if (tag === "coll_pinion")      return m4PivotXYZ(meta.collPinionX || 100, meta.collPinionY || 126, 0, 0, 0, -dy * 5.73);
    if (tag === "coll_carriage")    return m4Trans(0, dy, 0);
    if (tag === "cyc_stick")        return m4PivotXYZ(0, stY, stZ, pDeg * 1.5, 0, -rDeg * 1.5);
    if (tag === "cyc_pitch_rocker") return m4PivotXYZ(0, stY, stZ, pDeg * 1.5, 0, 0);
    if (tag === "cyc_pitch_tierod") return m4Trans(0, 0, 20.0 * Math.sin(pRad * 1.5));
    if (tag === "cyc_pitch_bell")   return m4PivotXYZ(0, bellY, bellZ, pDeg * 1.5, 0, 0);
    if (tag === "cyc_roll_cross")   return m4Trans(95.0 * Math.sin(rRad * 1.5), 0, 0);
    if (tag === "cyc_roll_shaft")   return m4PivotXYZ(rollX, rollY, 0, 0, 0, -rDeg * 1.8);
    if (tag === "cyc_pitch_link")   return m4Trans(0, dy + 40.0 * Math.sin(pRad), 0);
    if (tag === "cyc_roll_link")    return m4Trans(0, dy - 40.0 * Math.sin(rRad), 0);
    if (tag === "stat_swash")       return m4Mul(m4Trans(0, dy, 0), m4PivotXYZ(0, swY, 0, pDeg, 0, rDeg));
    if (tag === "rot_swash")        return m4Mul(m4Trans(0, dy, 0), m4Mul(m4PivotXYZ(0, swY, 0, pDeg, 0, rDeg), m4RotY(-azRad)));
    if (tag.startsWith("pitch_link_")) {{
      const k = parseInt(tag.slice(11), 10);
      const cur = (k * 120 + (meta.pitchOffDeg || 18.435)) * Math.PI / 180 + azRad;
      const d = dy + rArm * (Math.cos(cur)*Math.sin(pRad) + Math.sin(cur)*Math.sin(rRad));
      return m4Mul(m4Trans(0, d, 0), m4RotY(-azRad));
    }}
    if (tag.startsWith("blade_")) {{
      const k = parseInt(tag.slice(6), 10);
      const angDeg = k * 120;
      const angRad = angDeg * Math.PI / 180;
      const cur = angRad + (meta.pitchOffDeg || 18.435) * Math.PI / 180 + azRad;
      const theta = (kin.s5bColl - 5.0) * 1.4 + (pDeg * Math.cos(cur) + rDeg * Math.sin(cur));
      const toZ = m4Mul(m4RotY(-angRad), m4Trans(0, -bY, 0));
      const twist = m4RotZ(theta * Math.PI / 180);
      const fromZ = m4Mul(m4Trans(0, bY, 0), m4RotY(angRad));
      return m4Mul(m4RotY(-azRad), m4Mul(fromZ, m4Mul(twist, toZ)));
    }}
  }}

  if (study.meta.id === "s1b") {{
    const spinDeg = kin.s1bSpin ? (t * 48) : 0; // Base interconnect/rotor RPM (engine spins 9x faster!)
    const wormDeg = kin.s1bTilt * 24.0;         // Exact 24:1 Worm Gear (4716) -> 24T (3648b) tilt ratio!
    const pY = meta.pivotY || 174, pZ = meta.pivotZ || 20, mY = meta.midY || 134, eY = meta.engY || 94, nX = meta.nacX || 540;
    const tiltM = m4PivotX(pY, pZ, kin.s1bTilt);
    if (tag === "spin_x")      return m4PivotXYZ(0, pY, pZ, spinDeg, 0, 0);
    if (tag === "mwgb_drv")    return m4PivotXYZ(20, pY, 0, 0, 0, spinDeg * (20 / 12));
    if (tag === "mwgb_brk")    return m4PivotXYZ(-20, pY, 0, 0, 0, -spinDeg * (20 / 12));
    if (tag === "tilt_sync")   return m4PivotXYZ(0, mY, 120, wormDeg, 0, 0);
    if (tag === "tilt_crank")  return m4PivotXYZ(90, mY, 0, 0, 0, wormDeg);
    if (tag === "worm_L")      return m4PivotXYZ(-450, mY, 0, 0, 0, wormDeg);
    if (tag === "worm_R")      return m4PivotXYZ(450, mY, 0, 0, 0, -wormDeg);
    if (tag === "nac_sx" || tag === "nac_dx") return tiltM;
    if (tag === "nac_sx_hi")   return m4Mul(tiltM, m4PivotXYZ(-nX, pY, 0, 0, 0, spinDeg));
    if (tag === "nac_dx_hi")   return m4Mul(tiltM, m4PivotXYZ(nX,  pY, 0, 0, 0, -spinDeg));
    if (tag === "nac_sx_mid")  return m4Mul(tiltM, m4PivotXYZ(-nX, mY, 0, 0, 0, -spinDeg * 3.0));
    if (tag === "nac_dx_mid")  return m4Mul(tiltM, m4PivotXYZ(nX,  mY, 0, 0, 0, spinDeg * 3.0));
    if (tag === "nac_sx_eng")  return m4Mul(tiltM, m4PivotXYZ(-nX, eY, 0, 0, 0, spinDeg * 9.0));
    if (tag === "nac_dx_eng")  return m4Mul(tiltM, m4PivotXYZ(nX,  eY, 0, 0, 0, -spinDeg * 9.0));
  }}

  if (study.meta.id === "s1") {{
    const spinDeg = kin.s1Spin ? (t * 140) : 0;
    const tiltM = m4PivotX(meta.pivotY || 150, meta.pivotZ || 20, kin.s1Tilt);
    if (tag === "spin_x")      return m4PivotXYZ(0, meta.pivotY || 150, meta.pivotZ || 20, spinDeg, 0, 0);
    if (tag === "spin_mwgb_z") return m4PivotXYZ(20, 150, 40, 0, 0, spinDeg);
    if (tag === "nac_sx" || tag === "nac_dx") return tiltM;
    if (tag === "nac_sx_pyl")  return m4Mul(tiltM, m4PivotXYZ(-510, 150, 0, 0, 0, spinDeg));
    if (tag === "nac_dx_pyl")  return m4Mul(tiltM, m4PivotXYZ(510,  150, 0, 0, 0, -spinDeg));
    if (tag === "nac_sx_eng")  return m4Mul(tiltM, m4PivotXYZ(-510, 86,  0, 0, 0, spinDeg));
    if (tag === "nac_dx_eng")  return m4Mul(tiltM, m4PivotXYZ(510,  86,  0, 0, 0, -spinDeg));
    if (tag === "nac_sx_drop") return m4Mul(tiltM, m4PivotXYZ(-510, 0, -150, 0, spinDeg, 0));
    if (tag === "nac_dx_drop") return m4Mul(tiltM, m4PivotXYZ(510,  0, -150, 0, -spinDeg, 0));
  }}

  if (study.meta.id === "s3") {{
    const hy = meta.hingeY || 118, hz = meta.hingeZ || 300;
    if (tag === "flap_inb" || tag === "fbw_horn_inb") return m4PivotX(hy, hz, kin.s3Inb);
    if (tag === "flap_outb" || tag === "fbw_horn_outb") return m4PivotX(hy, hz, kin.s3Outb);
    if (tag === "fbw_ram_inb") return m4Trans(0, 0, -Math.sin(kin.s3Inb * Math.PI / 180) * 14);
    if (tag === "fbw_ram_outb") return m4Trans(0, 0, -Math.sin(kin.s3Outb * Math.PI / 180) * 14);
  }}

  if (study.meta.id === "s4") {{
    if (tag === "stick_L") return m4PivotXYZ(-60, meta.stickPivotY || 66, meta.stickPivotZ || 250, kin.s4Pitch, 0, -kin.s4Roll);
    if (tag === "stick_R") return m4PivotXYZ(80, meta.stickPivotY || 66, meta.stickPivotZ || 250, kin.s4Pitch, 0, -kin.s4Roll);
    if (tag === "tcl_L") return m4PivotXYZ(-106, meta.tclPivotY || 90, meta.tclPivotZ || 290, -(kin.s4Tcl - 45) * 0.55, 0, 0);
    if (tag === "tcl_R") return m4PivotXYZ(10, meta.tclPivotY || 90, meta.tclPivotZ || 290, -(kin.s4Tcl - 45) * 0.55, 0, 0);
  }}

  if (study.meta.id === "s5") {{
    const dy = (kin.s5Coll - 5.0) * 1.1;
    const pDeg = kin.s5CycPitch, rDeg = kin.s5CycRoll;
    const pRad = pDeg * Math.PI / 180, rRad = rDeg * Math.PI / 180;
    const azDeg = kin.s5Azim;
    const azRad = azDeg * Math.PI / 180;
    const rArm = meta.rArm || 80.0;
    if (tag === "coll_carr") return m4Trans(0, dy, 0);
    if (tag === "stat_swash") {{
      const swY = meta.swashStatY || 160;
      return m4Mul(m4Trans(0, dy, 0), m4PivotXYZ(0, swY, 0, pDeg, 0, rDeg));
    }}
    if (tag.startsWith("servo_rod_")) {{
      const k = parseInt(tag.slice(10), 10);
      const phi = k * 2 * Math.PI / 3;
      const d = dy + rArm * (Math.cos(phi)*Math.sin(rRad) - Math.sin(phi)*Math.sin(pRad));
      return m4Trans(0, d, 0);
    }}
    if (tag === "rot_swash") {{
      const rwY = meta.swashRotY || 184;
      const spinY = m4RotY(-azRad);
      const tilt = m4PivotXYZ(0, rwY, 0, pDeg, 0, rDeg);
      return m4Mul(m4Trans(0, dy, 0), m4Mul(tilt, spinY));
    }}
    if (tag === "rotor_hub") return m4RotY(-azRad);
    if (tag.startsWith("pitch_link_")) {{
      const k = parseInt(tag.slice(11), 10);
      const cur = (k * 120 + (meta.pitchOffDeg || 14.0362)) * Math.PI / 180 + azRad;
      const d = dy + rArm * (Math.cos(cur)*Math.sin(rRad) - Math.sin(cur)*Math.sin(pRad));
      return m4Mul(m4Trans(0, d, 0), m4RotY(-azRad));
    }}
    if (tag.startsWith("blade_")) {{
      const k = parseInt(tag.slice(6), 10);
      const phi0Deg = k * 120;
      const phi0Rad = phi0Deg * Math.PI / 180;
      const cur = phi0Rad + (meta.pitchOffDeg || 14.0362) * Math.PI / 180 + azRad;
      const theta = (kin.s5Coll - 5.0) * 1.3 + (rDeg * Math.cos(cur) - pDeg * Math.sin(cur));
      const bY = meta.bladeY || 320;
      // Rotate into X alignment, feather around X at bY, rotate back to phi0, then spin azimuth
      const toX = m4Mul(m4RotY(phi0Rad), m4Trans(0, -bY, 0));
      const twist = m4RotX(theta * Math.PI / 180);
      const fromX = m4Mul(m4Trans(0, bY, 0), m4RotY(-phi0Rad));
      const feather = m4Mul(fromX, m4Mul(twist, toX));
      return m4Mul(m4RotY(-azRad), feather);
    }}
  }}
  return m4Id();
}}

// ==================== STUDY LOADING & UI BUILDERS ====================
function rebuildBuffers() {{
  for (const b of drawBuckets) {{
    if (b.opaqueBuf) gl.deleteBuffer(b.opaqueBuf);
    if (b.transBuf) gl.deleteBuffer(b.transBuf);
  }}
  drawBuckets = [];
  const study = STUDIES[activeId];
  const map = new Map();
  let minX=1e9, maxX=-1e9, minY=1e9, maxY=-1e9, minZ=1e9, maxZ=-1e9;

  for (const [gname, plist] of Object.entries(study.groups)) {{
    for (const pt of plist) {{
      minX=Math.min(minX, pt[0]); maxX=Math.max(maxX, pt[1]);
      minY=Math.min(minY, pt[2]); maxY=Math.max(maxY, pt[3]);
      minZ=Math.min(minZ, pt[4]); maxZ=Math.max(maxZ, pt[5]);
      const bk = bucketKeyOf(activeId, gname, pt);
      if (!map.has(bk)) map.set(bk, {{ gname, opaque: [], trans: [] }});
      const rec = map.get(bk);
      addPartMesh((pt[6] === 47 || pt[6] === 41) ? rec.trans : rec.opaque, pt);
    }}
  }}

  centerModel = [(minX+maxX)*0.5, (minY+maxY)*0.5, (minZ+maxZ)*0.5];
  baseRadius = Math.max(180, Math.hypot(maxX-minX, maxY-minY, maxZ-minZ) * 0.55);

  for (const [bucketKey, rec] of map.entries()) {{
    let ob = null, oc = 0, tb = null, tc = 0;
    if (rec.opaque.length) {{
      ob = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, ob);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(rec.opaque), gl.STATIC_DRAW);
      oc = rec.opaque.length / 9;
    }}
    if (rec.trans.length) {{
      tb = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, tb);
      gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(rec.trans), gl.STATIC_DRAW);
      tc = rec.trans.length / 9;
    }}
    drawBuckets.push({{ bucketKey, groupName: rec.gname, opaqueBuf: ob, opaqueCount: oc, transBuf: tb, transCount: tc }});
  }}

  if (activeId === "s2") {{
    const minZS2 = minZ, maxZS2 = maxZ;
    clipZLimit = minZS2 + (maxZS2 - minZS2 + 20) * (kin.s2ClipPct / 100);
    study._zRange = [minZS2, maxZS2];
  }} else {{
    clipZLimit = 999999;
  }}
}}

function selectStudy(sid) {{
  activeId = sid;
  const st = STUDIES[sid];
  groupVisible = {{}};
  for (const gname of Object.keys(st.groups)) groupVisible[gname] = true;

  renderTabs();
  renderBadges();
  renderSubmodelToggles();
  renderKinematicsPanel();
  rebuildBuffers();
  setCamPreset("reset");
}}

function renderTabs() {{
  const nav = document.getElementById("study-tabs");
  nav.innerHTML = "";
  for (const sid of ["v1", "w1", "n3", "n2m", "n2", "s1c", "s5b", "s1b", "s1", "s2", "s3", "s4", "s5"]) {{
    const btn = document.createElement("button");
    btn.className = "px-2.5 py-1.5 text-[11px] font-semibold rounded-md border transition " +
      (sid === activeId ? "tab-active" : "tab-idle");
    btn.textContent = TAB_LABELS[sid];
    btn.onclick = () => selectStudy(sid);
    nav.appendChild(btn);
  }}
}}

function renderBadges() {{
  const m = STUDIES[activeId].meta;
  document.getElementById("badge-scale").textContent = "Scala " + m.scale;
  document.getElementById("badge-pcs").textContent = m.partCount + " pz · " + m.lotCount + " lotti";
  document.getElementById("badge-dims").textContent = m.dimsCm.join(" × ") + " cm";
  document.getElementById("badge-title").textContent = m.title;
  document.getElementById("badge-exclusions").textContent = "Vincoli verificati: " + (m.exclusions || []).join(" · ");
}}

function renderSubmodelToggles() {{
  const wrap = document.getElementById("submodel-toggles");
  wrap.innerHTML = "";
  const st = STUDIES[activeId];
  const entries = Object.entries(st.meta.submodels || {{}});
  for (const [ldrName, cnt] of entries) {{
    const gstem = ldrName.replace(".ldr", "");
    const checked = groupVisible[gstem] !== false;
    const isRemovable = (OPEN_EXCLUDES[activeId] || new Set()).has(gstem);
    const row = document.createElement("label");
    row.className = "flex items-center justify-between gap-2 px-2 py-1.5 rounded bg-slate-800/70 hover:bg-slate-800 border border-slate-700/70 cursor-pointer text-[11px]";
    row.innerHTML = `
      <span class="flex items-center gap-2 truncate">
        <input type="checkbox" class="accent-sky-500 rounded" ${{checked ? "checked" : ""}} onchange="toggleGroup('${{gstem}}', this.checked)" />
        <span class="truncate ${{isRemovable ? 'text-sky-300 font-medium' : 'text-slate-200'}}">${{gstem.replace("sub_","")}}</span>
      </span>
      <span class="text-[10px] text-slate-400 shrink-0">${{cnt}} pz</span>
    `;
    wrap.appendChild(row);
  }}
}}

function toggleGroup(gstem, val) {{
  groupVisible[gstem] = val;
}}

function setCutaway(open) {{
  const ex = OPEN_EXCLUDES[activeId] || new Set();
  for (const gstem of Object.keys(STUDIES[activeId].groups)) {{
    groupVisible[gstem] = open ? !ex.has(gstem) : true;
  }}
  renderSubmodelToggles();
}}

function makeSlider(id, label, min, max, step, val, unit, onInput) {{
  return `
    <div>
      <div class="flex justify-between text-[11px] mb-0.5">
        <span class="text-slate-300">${{label}}</span>
        <span id="val-${{id}}" class="font-mono text-sky-300 font-semibold">${{val}}${{unit}}</span>
      </div>
      <input type="range" min="${{min}}" max="${{max}}" step="${{step}}" value="${{val}}"
        class="w-full accent-amber-500 h-1.5 bg-slate-700 rounded-lg cursor-pointer"
        oninput="document.getElementById('val-${{id}}').textContent=this.value+'${{unit}}'; (${{onInput}})(parseFloat(this.value));" />
    </div>
  `;
}}

function getW1StatusInfo() {{
  if (kin.w1Brake) {{
    return {{ text: "FRENO ROTORE MWGB INSERITO — Catena bloccata", cls: "bg-red-900/50 border-red-500/60 text-red-200" }};
  }}
  if (kin.w1EngL && kin.w1EngR) {{
    return {{ text: "2× XL 22172 ATTIVI — Entrambe le ruote libere OEI ingranate (41,4°) · SX CW / DX CCW", cls: "bg-emerald-900/40 border-emerald-500/50 text-emerald-200" }};
  }}
  if (!kin.w1EngL && kin.w1EngR) {{
    return {{ text: "OEI AUTOMATICO: XL SX SPENTO — Ruota libera SX espulsa (+16,6°), XL DX trascina SX via ICDS!", cls: "bg-amber-900/50 border-amber-500/60 text-amber-200" }};
  }}
  if (kin.w1EngL && !kin.w1EngR) {{
    return {{ text: "OEI AUTOMATICO: XL DX SPENTO — Ruota libera DX espulsa (+16,6°), XL SX trascina DX via ICDS!", cls: "bg-amber-900/50 border-amber-500/60 text-amber-200" }};
  }}
  return {{ text: "ENTRAMBI I MOTORI XL FERMI — Nessuna coppia applicata", cls: "bg-slate-800/80 border-slate-600 text-slate-300" }};
}}

function toggleW1Control(which) {{
  if (which === "L") kin.w1EngL = !kin.w1EngL;
  else if (which === "R") kin.w1EngR = !kin.w1EngR;
  else if (which === "B") kin.w1Brake = !kin.w1Brake;
  renderKinematicsPanel();
}}

function toggleN3Xl() {{
  kin.n3XlOn = !kin.n3XlOn;
  renderKinematicsPanel();
}}

function getS1cStatusInfo() {{
  if (kin.s1cBrake) {{
    return {{ text: "FRENO ROTORE MWGB INSERITO — Catena bloccata", cls: "bg-red-900/50 border-red-500/60 text-red-200" }};
  }}
  if (kin.s1cEngL && kin.s1cEngR) {{
    return {{ text: "2 MOTORI ATTIVI — Entrambi i bracci Orange auto-ingranati (41,4°) · SX CW / DX CCW", cls: "bg-emerald-900/40 border-emerald-500/50 text-emerald-200" }};
  }}
  if (!kin.s1cEngL && kin.s1cEngR) {{
    return {{ text: "OEI AUTOMATICO: MOTORE SX FERMO — Ruota libera SX espulsa (+16,6°), DX trascina SX via ICDS!", cls: "bg-amber-900/50 border-amber-500/60 text-amber-200" }};
  }}
  if (kin.s1cEngL && !kin.s1cEngR) {{
    return {{ text: "OEI AUTOMATICO: MOTORE DX FERMO — Ruota libera DX espulsa (+16,6°), SX trascina DX via ICDS!", cls: "bg-amber-900/50 border-amber-500/60 text-amber-200" }};
  }}
  return {{ text: "ENTRAMBI I MOTORI FERMI — Nessuna coppia applicata", cls: "bg-slate-800/80 border-slate-600 text-slate-300" }};
}}

function toggleS1cControl(which) {{
  if (which === "L") kin.s1cEngL = !kin.s1cEngL;
  else if (which === "R") kin.s1cEngR = !kin.s1cEngR;
  else if (which === "B") kin.s1cBrake = !kin.s1cBrake;
  renderKinematicsPanel();
}}

function updateN2Telemetry() {{
  const el = document.getElementById("n2-telemetry");
  const st = STUDIES[activeId];
  if (!el || !st || (activeId !== "n2" && activeId !== "n2m" && activeId !== "n3")) return;
  const isMot = (activeId === "n2m" || activeId === "n3");
  const ik = solveN2IK(st.meta);
  const fmt = (h) => {{
    const warn = (h < -0.5 || h > 60.5) ? " text-rose-400" : "";
    const extra = isMot ? ` · ${{(h*18).toFixed(0)}}° mot.` : "";
    return `<span class="${{warn}}">${{(h*0.4).toFixed(1)}} mm (${{(h/20).toFixed(2)}} stud${{extra}})</span>`;
  }};
  const prgbRatio = st.meta.prgbRatio || 5.0;
  const prgbHtml = (activeId === "n3")
    ? `<div class="text-amber-300 pt-0.5 border-t border-slate-700/70">PRGB 5:1 + OEI: XL <b>${{kin.n3XlOn ? (kin.n3XlPhase * prgbRatio).toFixed(0) + "°" : "OEI SGANC."}}</b> → Lay <b>${{(ik.azDeg * prgbRatio).toFixed(0)}}°</b> → Mast <b>${{ik.azDeg.toFixed(0)}}°</b> · ICDS <b>${{(ik.azDeg * 5 / 3).toFixed(0)}}°</b></div>`
    : "";
  const bladeHtml = (isMot && st.meta.hubY)
    ? `<div class="text-rose-300 pt-0.5 border-t border-slate-700/70">Passo Pale 65422: P1 <b>${{ik.bladePitchDeg[0].toFixed(1)}}°</b> · P2 <b>${{ik.bladePitchDeg[1].toFixed(1)}}°</b> · P3 <b>${{ik.bladePitchDeg[2].toFixed(1)}}°</b></div>` +
      `<div class="text-cyan-300">Gimbal CV 52730/52731 + Spinner V-22: Pitch ${{kin.n2GimbalPitch.toFixed(1)}}° · Roll ${{kin.n2GimbalRoll.toFixed(1)}}°</div>`
    : "";
  el.innerHTML =
    `<div><span class="text-sky-300 font-bold">${{isMot ? "Mot. A (22169 Fronte)" : "Att. A (Pitch Blue)"}}:</span> ${{fmt(ik.acts.A.h)}}</div>` +
    `<div><span class="text-emerald-300 font-bold">${{isMot ? "Mot. B (22169 SX)" : "Att. B (Roll SX Green)"}}:</span> ${{fmt(ik.acts.B.h)}}</div>` +
    `<div><span class="text-amber-300 font-bold">${{isMot ? "Mot. C (22169 DX)" : "Att. C (Roll DX Orange)"}}:</span> ${{fmt(ik.acts.C.h)}}</div>` +
    `<div class="text-slate-400 pt-0.5 border-t border-slate-700/70">Cardano U: Roll ${{kin.n2Roll.toFixed(1)}}° (Green 64179) · Pitch ${{kin.n2Pitch.toFixed(1)}}° (Blue)</div>` +
    prgbHtml + bladeHtml;
}}

function renderKinematicsPanel() {{
  const pan = document.getElementById("kinematics-panel");
  if (activeId === "w1" || activeId === "v1") {{
    const st = getW1StatusInfo();
    const clsL = kin.w1EngL
      ? "bg-emerald-600/30 border-emerald-400/60 text-emerald-200 hover:bg-emerald-600/45"
      : "bg-amber-600/30 border-amber-400/70 text-amber-200 hover:bg-amber-600/45";
    const clsR = kin.w1EngR
      ? "bg-emerald-600/30 border-emerald-400/60 text-emerald-200 hover:bg-emerald-600/45"
      : "bg-amber-600/30 border-amber-400/70 text-amber-200 hover:bg-amber-600/45";
    const clsB = kin.w1Brake
      ? "bg-red-600/40 border-red-400/70 text-red-100 hover:bg-red-600/55"
      : "bg-slate-800/90 border-slate-600 text-slate-200 hover:bg-slate-700";
    const descW1 = (activeId === "v1")
      ? "Velivolo Completo Bell-Boeing V-22 Osprey V1 v4 Zero-Gradini (Scala 1:17,03 · 104,4 × 151,2 × 44,2 cm · 4411 pz · 0/0/0 · 100% Giunti Reali): nucleo meccanico Technic W1 v7 + pelle System SNOT senza gradini (parabrezza unico 11-stud 3-4-5 a 36,87° Trans-Light Blue, sopracciglio curvo 11-stud, guance muso rastremate 5-12-13 a 22,62° con punte curve 15068, rampe dorsali continue 5-12-13 ±22,62°, tetto 13-stud, coda H doppia pelle, rampa chiusa 23,5°)."
      : "Scala Reale 1:17,03 W1 v7 Opzione B (Ala 83,2 cm · Rotori 67,2 cm · 1187 pz · 100% giunti reali LDraw): profilo alare curvo System SNOT (88930 + 87079), nacelle arrotondate A-Slim, presa d'aria 3D EAPS, 1× XL 22172 Tilt in fusoliera (60:1) + 2× Large 22169 con OEI e ICDS passante.";
    pan.innerHTML =
      makeSlider("w1t", "Motore Elettrico Tilt Fusoliera XL 22172 (60:1 · 0° Eli → 90° Aereo)", 0, 90, 1, kin.w1Tilt, "°", "v => kin.w1Tilt = v") +
      `<div class="grid grid-cols-2 gap-1.5 pt-1">
        <button onclick="toggleW1Control('L')" class="px-2 py-1.5 rounded border text-[10px] font-bold transition ${{clsL}}">
          Motore Nacella SX (22169)<br/><span class="font-normal">${{kin.w1EngL ? "ATTIVO (CW)" : "SPENTO → OEI"}}</span>
        </button>
        <button onclick="toggleW1Control('R')" class="px-2 py-1.5 rounded border text-[10px] font-bold transition ${{clsR}}">
          Motore Nacella DX (22169)<br/><span class="font-normal">${{kin.w1EngR ? "ATTIVO (CCW)" : "SPENTO → OEI"}}</span>
        </button>
      </div>
      <button onclick="toggleW1Control('B')" class="w-full px-2.5 py-1.5 rounded border text-[11px] font-bold transition ${{clsB}}">
        Freno Rotore MWGB (Leva Red): ${{kin.w1Brake ? "BLOCCATO" : "SBLOCCATO"}}
      </button>
      <div id="w1-status" class="px-2.5 py-1.5 rounded border text-[10px] font-semibold leading-snug ${{st.cls}}">${{st.text}}</div>
      <label class="flex items-center gap-2 text-[11px] text-slate-300 cursor-pointer pt-0.5">
        <input type="checkbox" class="accent-emerald-500" ${{kin.w1Spin ? "checked" : ""}} onchange="kin.w1Spin = this.checked" />
        Azionamento continuo (clicca Spaccato in alto + spegni SX o DX per vedere la ruota libera OEI aprirsi!)
      </label>
      <p class="text-[10px] text-slate-400 leading-snug">${{descW1}}</p>`;
  }} else if (activeId === "n2" || activeId === "n2m" || activeId === "n3") {{
    const isMot = (activeId === "n2m" || activeId === "n3");
    const desc = (activeId === "n3")
      ? "Nacella V-22 Integrale N3 (972 pz, 0/0/0): XL 22172 → Ruota Libera Automatica OEI (16T/6542b/16T) → PRGB 5:1 (8T-40T) + ICDS 20T-12T → 3× 22169/92693 → Ralla 60T + CV Yoke + Pale 65422 + Spinner Ovoidale V-22 + Copertura Comandi (4 gusci Cutaway!)."
      : (activeId === "n2m")
      ? "Catena completa Nacella N2-M + N1 (513 pz, 0/0/0): 3× Control+ L-Motor 22169 → 3× 92693 → Ralla 60T + Cardano 2 Assi → 3× Pitch Links 32293 → Giunto Omocinetico 52730/52731 + Yoke 120° (44374 + 6× 22961) + 3× Pale V-22 65422."
      : "Cinematica multibody esatta (COMSOL/RecurDyn): Slitta C (Red 32034) + Cardano U 2 assi (Green 64179) + Ralla 60T (18939/18938) + Forbice Anti-Rotazione R-R-S (Green) + 3× P-S-S (92693 + bielle 2739a) + Forbice Rotante R-R-S (Orange).";
    const gimbalSliders = isMot
      ? makeSlider("n2gp", "Gimbal Flapping Pitch (Giunto CV 52730/52731 · ±8° V-22)", -8, 8, 0.5, kin.n2GimbalPitch, "°", "v => {{ kin.n2GimbalPitch = v; updateN2Telemetry(); }}") +
        makeSlider("n2gr", "Gimbal Flapping Roll (Giunto CV 52730/52731 · ±8° V-22)", -8, 8, 0.5, kin.n2GimbalRoll, "°", "v => {{ kin.n2GimbalRoll = v; updateN2Telemetry(); }}")
      : "";
    const n3OeiBtn = (activeId === "n3")
      ? `<button onclick="toggleN3Xl()" class="w-full px-2.5 py-1.5 rounded border text-[11px] font-bold transition ${{kin.n3XlOn ? 'bg-emerald-600/30 border-emerald-400/60 text-emerald-200 hover:bg-emerald-600/45' : 'bg-amber-600/30 border-amber-400/70 text-amber-200 hover:bg-amber-600/45'}}">
          Motore XL 22172 (Ruota Libera OEI): ${{kin.n3XlOn ? "ATTIVO — Braccio Orange Ingranato (41,4°)" : "SPENTO (OEI) — Braccio Espulso (+16,6°), Trascinato da ICDS!"}}
        </button>`
      : "";
    pan.innerHTML =
      n3OeiBtn +
      makeSlider("n2col", "Collettivo (corsa 92693: 0..60 LDU · 0° pale ≈ 20)", 0, 60, 1, kin.n2Coll, " LDU", "v => {{ kin.n2Coll = v; updateN2Telemetry(); }}") +
      makeSlider("n2pit", "Ciclico Pitch (Cardano asse X · Att. A vs B/C)", -11, 11, 0.5, kin.n2Pitch, "°", "v => {{ kin.n2Pitch = v; updateN2Telemetry(); }}") +
      makeSlider("n2rol", "Ciclico Roll (Cardano asse Z · Att. B vs C)", -11, 11, 0.5, kin.n2Roll, "°", "v => {{ kin.n2Roll = v; updateN2Telemetry(); }}") +
      gimbalSliders +
      makeSlider("n2az",  activeId === "n3" ? "Rotazione Rotore (XL 22172 → OEI → PRGB 5:1 → Mast)" : "Rotazione Albero Rotore (Manovella Yellow 24T)", 0, 360, 1, Math.round(kin.n2Azim), "°", "v => {{ kin.n2Spin=false; kin.n2Azim = v; if (kin.n3XlOn) kin.n3XlPhase = v; document.getElementById('n2-spin-chk').checked=false; updateN2Telemetry(); }}") +
      `<div id="n2-telemetry" class="px-2.5 py-1.5 rounded border border-slate-700 bg-slate-800/80 text-[10px] font-mono space-y-0.5 text-slate-200"></div>
      <label class="flex items-center gap-2 text-[11px] text-slate-300 cursor-pointer pt-0.5">
        <input id="n2-spin-chk" type="checkbox" class="accent-emerald-500" ${{kin.n2Spin ? "checked" : ""}} onchange="kin.n2Spin = this.checked" />
        Rotazione continua (osserva PRGB 5:1 + OEI, ICDS, passo ciclico pale 65422, spinner V-22 e bielle 32293!)
      </label>
      <p class="text-[10px] text-slate-400 leading-snug">${{desc}}</p>`;
    updateN2Telemetry();
  }} else if (activeId === "s1c") {{
    const st = getS1cStatusInfo();
    const clsL = kin.s1cEngL
      ? "bg-emerald-600/30 border-emerald-400/60 text-emerald-200 hover:bg-emerald-600/45"
      : "bg-amber-600/30 border-amber-400/70 text-amber-200 hover:bg-amber-600/45";
    const clsR = kin.s1cEngR
      ? "bg-emerald-600/30 border-emerald-400/60 text-emerald-200 hover:bg-emerald-600/45"
      : "bg-amber-600/30 border-amber-400/70 text-amber-200 hover:bg-amber-600/45";
    const clsB = kin.s1cBrake
      ? "bg-red-600/40 border-red-400/70 text-red-100 hover:bg-red-600/55"
      : "bg-slate-800/90 border-slate-600 text-slate-200 hover:bg-slate-700";
    pan.innerHTML =
      makeSlider("s1ct", "Tilt Ralle 60T (Manovella Blue → 2× Viti 4716 · 60:1)", 0, 90, 1, kin.s1cTilt, "°", "v => kin.s1cTilt = v") +
      `<div class="grid grid-cols-2 gap-1.5 pt-1">
        <button onclick="toggleS1cControl('L')" class="px-2 py-1.5 rounded border text-[10px] font-bold transition ${{clsL}}">
          Motore SX (Manov. Red)<br/><span class="font-normal">${{kin.s1cEngL ? "ATTIVO (CW)" : "SPENTO → OEI"}}</span>
        </button>
        <button onclick="toggleS1cControl('R')" class="px-2 py-1.5 rounded border text-[10px] font-bold transition ${{clsR}}">
          Motore DX (Manov. Red)<br/><span class="font-normal">${{kin.s1cEngR ? "ATTIVO (CCW)" : "SPENTO → OEI"}}</span>
        </button>
      </div>
      <button onclick="toggleS1cControl('B')" class="w-full px-2.5 py-1.5 rounded border text-[11px] font-bold transition ${{clsB}}">
        Freno Rotore MWGB (Leva Red): ${{kin.s1cBrake ? "BLOCCATO" : "SBLOCCATO"}}
      </button>
      <div id="s1c-status" class="px-2.5 py-1.5 rounded border text-[10px] font-semibold leading-snug ${{st.cls}}">${{st.text}}</div>
      <label class="flex items-center gap-2 text-[11px] text-slate-300 cursor-pointer pt-0.5">
        <input type="checkbox" class="accent-emerald-500" ${{kin.s1cSpin ? "checked" : ""}} onchange="kin.s1cSpin = this.checked" />
        Azionamento continuo (spegni SX o DX per vedere il braccio Orange aprirsi automaticamente in ruota libera!)
      </label>
      <p class="text-[10px] text-slate-400 leading-snug">Ruota libera unidirezionale automatica (indipendente dalla gravità 0°→90°, zero elastici): triangolo esatto 40-40-60 LDU con ingranaggio 6542b su pin 6558 + arresto meccanico Blue.</p>`;
  }} else if (activeId === "s5b") {{
    pan.innerHTML =
      makeSlider("s5bcol", "Collettivo Orange (Manopola 24T → Pignone 8T → Cremagliera 3743)", -4, 18, 0.5, kin.s5bColl, "°", "v => kin.s5bColl = v") +
      makeSlider("s5bcp",  "Ciclico Pitch (Joystick 61903 → Biella 32005a)", -12, 12, 0.5, kin.s5bCycPitch, "°", "v => kin.s5bCycPitch = v") +
      makeSlider("s5bcr",  "Ciclico Roll (Joystick 61903 → Biella 32005a)", -12, 12, 0.5, kin.s5bCycRoll, "°", "v => kin.s5bCycRoll = v") +
      makeSlider("s5baz",  "Azimuth Rotore (Manovella Yellow 24T → 12T/20T)", 0, 360, 1, Math.round(kin.s5bAzim), "°", "v => {{ kin.s5bSpin=false; kin.s5bAzim = v; document.getElementById('s5b-spin-chk').checked=false; }}") +
      `<label class="flex items-center gap-2 text-[11px] text-slate-300 cursor-pointer pt-1">
        <input id="s5b-spin-chk" type="checkbox" class="accent-emerald-500" ${{kin.s5bSpin ? "checked" : ""}} onchange="kin.s5bSpin = this.checked" />
        Rotazione automatica rotore & manovella 1,67× (osserva ralla 28T, bielle 32293 & passo pale 62743)
      </label>`;
  }} else if (activeId === "s1b") {{
    pan.innerHTML =
      makeSlider("s1bt", "Manovella Tilt 24:1 (Vite 4716 → 24T Blue, 0°→90°)", 0, 90, 1, kin.s1bTilt, "°", "v => kin.s1bTilt = v") +
      `<label class="flex items-center gap-2 text-[11px] text-slate-300 cursor-pointer pt-1">
        <input type="checkbox" class="accent-emerald-500" ${{kin.s1bSpin ? "checked" : ""}} onchange="kin.s1bSpin = this.checked" />
        Rotazione rapporti reali: AE1107C (9×) → PRGB (-3×) → Rotore/Cardano (1×) → Freno 40T (1,67×)
      </label>
      <p class="text-[11px] text-slate-400 leading-snug pt-1">100% componenti classici LEGO Technic studful (mattoncini forati 3703/3701/3700, piastre 3738/3709, ingranaggi 8T/12T/16T/20T/24T/40T, vite 4716, giunti cardanici 61903).</p>`;
  }} else if (activeId === "s1") {{
    pan.innerHTML =
      makeSlider("s1t", "Tilt Nacelle (0° Aereo → 90° Elicottero)", 0, 90, 1, kin.s1Tilt, "°", "v => kin.s1Tilt = v") +
      `<label class="flex items-center gap-2 text-[11px] text-slate-300 cursor-pointer pt-1">
        <input type="checkbox" class="accent-emerald-500" ${{kin.s1Spin ? "checked" : ""}} onchange="kin.s1Spin = this.checked" />
        Rotazione continua alberi & coppie coniche PRGB/MWGB/TAGB
      </label>`;
  }} else if (activeId === "s2") {{
    pan.innerHTML =
      makeSlider("s2c", "Sezione Longitudinale Fusoliera (Taglio Z)", 15, 100, 1, kin.s2ClipPct, "%",
        "v => {{ kin.s2ClipPct = v; const r = STUDIES.s2._zRange; if (r) clipZLimit = r[0] + (r[1]-r[0]+20)*(v/100); }}") +
      `<p class="text-[11px] text-slate-400 leading-snug">Scorri per sezionare le 12 centine ad anello F1–F12, osservare la sella ala vuota (Orange) e verificare il portellone posteriore chiuso sigillato.</p>`;
  }} else if (activeId === "s3") {{
    pan.innerHTML =
      makeSlider("s3i", "Flaperon Interno Red (-25°..+65°)", -25, 65, 1, kin.s3Inb, "°", "v => kin.s3Inb = v") +
      makeSlider("s3o", "Flaperon Esterno Red (-25°..+65°)", -25, 65, 1, kin.s3Outb, "°", "v => kin.s3Outb = v") +
      `<p class="text-[11px] text-slate-400 leading-snug">Attuazione 100% locale Fly-By-Wire (attuatori Blue + bielle Yellow). Nessun rinvio meccanico alla cabina piloti.</p>`;
  }} else if (activeId === "s4") {{
    pan.innerHTML =
      makeSlider("s4p", "Doppi Stick Ciclici — Pitch (Cabra/Picchia)", -18, 18, 1, kin.s4Pitch, "°", "v => kin.s4Pitch = v") +
      makeSlider("s4r", "Doppi Stick Ciclici — Roll (Rollio)", -18, 18, 1, kin.s4Roll, "°", "v => kin.s4Roll = v") +
      makeSlider("s4t", "Doppie Manette Sinistre TCL (Spinta)", 0, 100, 1, kin.s4Tcl, "%", "v => kin.s4Tcl = v");
  }} else if (activeId === "s5") {{
    pan.innerHTML =
      makeSlider("s5col", "Comando Collettivo Orange (Passo Collettivo)", -4, 18, 0.5, kin.s5Coll, "°", "v => kin.s5Coll = v") +
      makeSlider("s5cp",  "Ciclico Pitch (Inclinazione Longit. Piatto)", -12, 12, 0.5, kin.s5CycPitch, "°", "v => kin.s5CycPitch = v") +
      makeSlider("s5cr",  "Ciclico Roll (Inclinazione Laterale Piatto)", -12, 12, 0.5, kin.s5CycRoll, "°", "v => kin.s5CycRoll = v") +
      makeSlider("s5az",  "Azimuth Rotore (Rotazione Manuale)", 0, 360, 1, Math.round(kin.s5Azim), "°", "v => {{ kin.s5Spin=false; kin.s5Azim = v; document.getElementById('s5-spin-chk').checked=false; }}") +
      `<label class="flex items-center gap-2 text-[11px] text-slate-300 cursor-pointer pt-1">
        <input id="s5-spin-chk" type="checkbox" class="accent-emerald-500" ${{kin.s5Spin ? "checked" : ""}} onchange="kin.s5Spin = this.checked" />
        Rotazione automatica rotore (osserva escursione sinusoidale bielle & pale)
      </label>`;
  }}
}}

function setCamPreset(p) {{
  cam.target = [centerModel[0], centerModel[1], centerModel[2]];
  if (p === "reset" || p === "iso") {{
    cam.yaw = 0.72; cam.pitch = 0.42; cam.dist = baseRadius * 2.15;
  }} else if (p === "front") {{
    cam.yaw = 0.0; cam.pitch = 0.06; cam.dist = baseRadius * 2.1;
  }} else if (p === "side") {{
    cam.yaw = Math.PI * 0.5; cam.pitch = 0.08; cam.dist = baseRadius * 2.1;
  }} else if (p === "top") {{
    cam.yaw = 0.0; cam.pitch = 1.44; cam.dist = baseRadius * 2.25;
  }}
}}

// ==================== RENDER LOOP ====================
function drawBuffer(buf, count, isTrans) {{
  gl.bindBuffer(gl.ARRAY_BUFFER, buf);
  const stride = 9 * 4;
  gl.vertexAttribPointer(prog.aPos,  3, gl.FLOAT, false, stride, 0);
  gl.vertexAttribPointer(prog.aNorm, 3, gl.FLOAT, false, stride, 3 * 4);
  gl.vertexAttribPointer(prog.aCol,  3, gl.FLOAT, false, stride, 6 * 4);
  gl.uniform1f(prog.uAlpha, isTrans ? 0.36 : 1.0);
  gl.drawArrays(gl.TRIANGLES, 0, count);
}}

function frame(ts) {{
  const dt = 0.016;
  simTime += dt;
  if (activeId === "w1" || activeId === "v1") {{
    const driveOn = kin.w1Spin && !kin.w1Brake && (kin.w1EngL || kin.w1EngR);
    if (driveOn) {{
      kin.w1Phase = (kin.w1Phase + dt * 42) % 360000;
      if (kin.w1EngL) kin.w1EngLPhase = (kin.w1EngLPhase + dt * 126) % 360000;
      if (kin.w1EngR) kin.w1EngRPhase = (kin.w1EngRPhase + dt * 126) % 360000;
    }}
    const targetL = (!kin.w1EngL && kin.w1EngR) ? 1.0 : 0.0;
    const targetR = (!kin.w1EngR && kin.w1EngL) ? 1.0 : 0.0;
    kin.w1ArmL += (targetL - kin.w1ArmL) * 0.14;
    kin.w1ArmR += (targetR - kin.w1ArmR) * 0.14;
  }}
  if (activeId === "n2" || activeId === "n2m" || activeId === "n3") {{
    if (kin.n2Spin) {{
      kin.n2Azim = (kin.n2Azim + dt * 55) % 360;
      if (activeId !== "n3" || kin.n3XlOn) kin.n3XlPhase = (kin.n3XlPhase + dt * 55) % 360000;
      const lbl = document.getElementById("val-n2az");
      if (lbl) lbl.textContent = Math.round(kin.n2Azim) + "°";
      if (activeId === "n2m" || activeId === "n3") updateN2Telemetry();
    }}
    if (activeId === "n3") {{
      const tgt = kin.n3XlOn ? 0.0 : 1.0;
      kin.n3OwcArm += (tgt - kin.n3OwcArm) * 0.14;
    }}
  }}
  if (activeId === "s1c") {{
    const driveOn = kin.s1cSpin && !kin.s1cBrake && (kin.s1cEngL || kin.s1cEngR);
    if (driveOn) {{
      kin.s1cPhase = (kin.s1cPhase + dt * 42) % 360000;
      if (kin.s1cEngL) kin.s1cEngLPhase = (kin.s1cEngLPhase + dt * 42) % 360000;
      if (kin.s1cEngR) kin.s1cEngRPhase = (kin.s1cEngRPhase + dt * 42) % 360000;
    }}
    // Automatic one-way freewheel kick-out whenever an engine is OFF while the drivetrain spins via ICDS!
    const targetL = (!kin.s1cEngL && kin.s1cEngR) ? 1.0 : 0.0;
    const targetR = (!kin.s1cEngR && kin.s1cEngL) ? 1.0 : 0.0;
    kin.s1cArmL += (targetL - kin.s1cArmL) * 0.14;
    kin.s1cArmR += (targetR - kin.s1cArmR) * 0.14;
  }}
  if (activeId === "s5" && kin.s5Spin) {{
    kin.s5Azim = (kin.s5Azim + dt * 55) % 360;
    const lbl = document.getElementById("val-s5az");
    if (lbl) lbl.textContent = Math.round(kin.s5Azim) + "°";
  }}
  if (activeId === "s5b" && kin.s5bSpin) {{
    kin.s5bAzim = (kin.s5bAzim + dt * 55) % 360;
    const lbl = document.getElementById("val-s5baz");
    if (lbl) lbl.textContent = Math.round(kin.s5bAzim) + "°";
  }}

  const canvas = gl.canvas;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.floor(canvas.clientWidth * dpr);
  const h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) {{
    canvas.width = w; canvas.height = h;
  }}
  gl.viewport(0, 0, w, h);
  gl.clearColor(0.045, 0.068, 0.11, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

  const eye = [
    cam.target[0] + cam.dist * Math.cos(cam.pitch) * Math.sin(cam.yaw),
    cam.target[1] + cam.dist * Math.sin(cam.pitch),
    cam.target[2] + cam.dist * Math.cos(cam.pitch) * Math.cos(cam.yaw),
  ];
  const proj = m4Persp(42 * Math.PI / 180, w / Math.max(1, h), 8.0, 12000.0);
  const view = m4LookAt(eye, cam.target, [0, 1, 0]);
  gl.uniformMatrix4fv(prog.uProj, false, proj);
  gl.uniformMatrix4fv(prog.uView, false, view);
  gl.uniform1f(prog.uClipZ, activeId === "s2" ? clipZLimit : 999999.0);

  const study = STUDIES[activeId];

  // Pass 1: Opaque
  gl.disable(gl.BLEND);
  gl.depthMask(true);
  for (const b of drawBuckets) {{
    if (!b.opaqueBuf || groupVisible[b.groupName] === false) continue;
    gl.uniformMatrix4fv(prog.uModel, false, computeBucketMatrix(study, b.bucketKey, simTime));
    drawBuffer(b.opaqueBuf, b.opaqueCount, false);
  }}

  // Pass 2: Transparent Canopy Glazing (Trans-Clear 47)
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.depthMask(false);
  for (const b of drawBuckets) {{
    if (!b.transBuf || groupVisible[b.groupName] === false) continue;
    gl.uniformMatrix4fv(prog.uModel, false, computeBucketMatrix(study, b.bucketKey, simTime));
    drawBuffer(b.transBuf, b.transCount, true);
  }}
  gl.depthMask(true);
  gl.disable(gl.BLEND);

  requestAnimationFrame(frame);
}}

window.addEventListener("DOMContentLoaded", () => {{
  initGL();
  selectStudy("v1");
  requestAnimationFrame(frame);
}});
</script>
</body>
</html>
"""


def main():
    studies = {}
    for s_key in ("v1", "w1", "n3", "n2m", "n2", "s1c", "s5b", "s1b", "s1", "s2", "s3", "s4", "s5"):
        p = Path(SCRATCH_DIR) / f"v22_{s_key}_interactive.json"
        with open(p, "r") as f:
            studies[s_key] = compact_study(json.load(f))

    html = build_html(studies)

    root = Path(__file__).resolve().parents[2]
    repo_out = root / "v22_osprey" / "v22_osprey_5_studies_lab.html"
    art_out = Path(ARTIFACT_DIR) / "v22_osprey_5_studies_lab.html"

    repo_out.write_text(html, encoding="utf-8")
    art_out.write_text(html, encoding="utf-8")

    print(f"Wrote {repo_out} ({repo_out.stat().st_size:,} bytes)")
    print(f"Wrote {art_out} ({art_out.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
