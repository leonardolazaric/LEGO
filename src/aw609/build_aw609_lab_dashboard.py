"""
Interactive WebGL1 Kinematic Lab Generator for the Leonardo AW609 / BA609 LEGO Technic Mechanical Model.

Reads `aw609/m1_mechanics_bench/aw609_m1_mechanics_interactive.json` and emits a standalone HTML5/WebGL1
engineering simulator to:
  1. <REPO_ROOT>/aw609/m1_mechanics_bench/aw609_m1_mechanics_lab.html
  2. <ARTIFACT_DIR>/aw609_m1_mechanics_lab.html

Animates ALL authentic AW609 mechanical DOFs with exact analytical 4x4 rigid-body transforms:
  - Twin synchronized PCA 92693 Linear Actuators + Nacelle Conversion Tilt (0 deg -> 95 deg)
  - Counter-rotating Rotor Azimuth (SX CW, DX CCW) + Continuous ICDS + MWGB PTO Flywheel
  - Coaxial Collective (6641 fork + 6539 ring + 75535 Red sleeve inside 28T + Upper Collective Head)
  - Fixed-height Mono-Axis 28T Swashplate Longitudinal Cyclic (-12 deg .. +12 deg)
  - Upper 3-Lever Green 1st-Class Mixer (y_Q = 2*y_P - y_C) + 3x 32293 Rods + 3x 6610 Pitch Links
  - Open-Center Gimballed Yoke Flapping (+/-11 deg Lon/Lat) + delta3=-15 deg + 3x Tangential 6610 Dog-Bones
  - Dual Automatic OEI Freewheel Clutches (Left/Right Engine Failure -> Orange 32523 arm kicks out +16.6 deg)
  - Central MWGB Red Rotor Brake (engages 16T gear and stops rotors/ICDS)
"""

from __future__ import annotations

import json
import os
from pathlib import Path

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
INTERACTIVE_JSON = os.path.join(
    _REPO_ROOT, "aw609", "m1_mechanics_bench", "aw609_m1_mechanics_interactive.json"
)
OUT_REPO_HTML = os.path.join(
    _REPO_ROOT, "aw609", "m1_mechanics_bench", "aw609_m1_mechanics_lab.html"
)
ARTIFACT_DIR = (
    "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/"
    "9935d10f-6bc6-43f7-8767-adbe2a7af1ee"
)
OUT_ARTIFACT_HTML = os.path.join(ARTIFACT_DIR, "aw609_m1_mechanics_lab.html")

LEGO_PALETTE = {
    0:   [30, 34, 41],      # Black
    1:   [22, 98, 196],     # Blue
    2:   [26, 146, 72],     # Green
    4:   [212, 38, 38],     # Red
    14:  [246, 202, 34],    # Yellow
    15:  [243, 246, 250],   # White
    19:  [222, 201, 152],   # Tan
    25:  [246, 122, 24],    # Orange
    27:  [158, 212, 54],    # Lime
    47:  [218, 236, 250],   # Trans-Clear
    71:  [168, 174, 182],   # Light Bluish Gray (LBG)
    72:  [96, 104, 115],    # Dark Bluish Gray (DBG)
    297: [194, 152, 62],    # Pearl Gold
}


def compact_model(raw: dict) -> dict:
    """Round floats cleanly to keep standalone HTML crisp and fast."""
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


def build_html(model_data: dict) -> str:
    data_json = json.dumps(model_data, separators=(",", ":"))
    palette_json = json.dumps(LEGO_PALETTE, separators=(",", ":"))
    n_pcs = sum(len(v) for v in model_data["groups"].values())

    return f"""<!DOCTYPE html>
<html lang="it">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>Leonardo AW609 / BA609 — Simulatore Cinematico Meccanico LEGO Technic (1:13,0 · {n_pcs} pz)</title>
<script src="https://www.gstatic.com/antigravity/web/dev/tailwindcss.min.js"></script>
<style>
  html, body {{ margin: 0; padding: 0; height: 100%; background: #090e18; color: #e2e8f0; font-family: ui-sans-serif, system-ui, -apple-system, sans-serif; overflow: hidden; }}
  canvas {{ display: block; width: 100%; height: 100%; cursor: grab; }}
  canvas:active {{ cursor: grabbing; }}
  ::-webkit-scrollbar {{ width: 6px; }}
  ::-webkit-scrollbar-thumb {{ background: #334155; border-radius: 3px; }}
  input[type=range] {{ accent-color: #f59e0b; }}
  .btn-on  {{ background: linear-gradient(135deg, #059669, #047857); color: #fff; border-color: #34d399; }}
  .btn-off {{ background: rgba(185,28,28,0.85); color: #fecaca; border-color: #f87171; }}
  .btn-std {{ background: rgba(30,41,59,0.85); color: #cbd5e1; border-color: rgba(71,85,105,0.7); }}
  .btn-std:hover {{ background: rgba(51,65,85,0.95); color: #fff; }}
</style>
</head>
<body class="flex flex-col h-screen select-none">

<!-- Top Header -->
<header class="bg-slate-900/95 border-b border-slate-700/80 px-4 py-2 flex flex-wrap items-center justify-between gap-2 z-20 shrink-0">
  <div class="flex items-center gap-3">
    <div class="w-9 h-9 rounded-lg bg-gradient-to-br from-amber-500 via-orange-600 to-red-600 flex items-center justify-center font-black text-white text-xs shadow-lg">609</div>
    <div>
      <h1 class="text-sm font-bold text-white tracking-tight">Leonardo AW609 / BA609 · Simulatore Cinematico Meccanico LEGO Technic</h1>
      <p class="text-[11px] text-slate-400">Scala Naturale 1:13,0 ({n_pcs} pz · 0/0/0 CLEAN · {n_pcs}/{n_pcs} connessi) · 28T Swashplate + Collettivo Coassiale + 3× Dog-Bone 6610 + Mixer Superiore + OEI + PCA 92693</p>
    </div>
  </div>
  <div class="flex flex-wrap items-center gap-1.5">
    <button onclick="setCamPreset('iso')"       class="px-2.5 py-1 text-[11px] font-semibold rounded border btn-std">Vista 3/4</button>
    <button onclick="setCamPreset('rotor_dx')"  class="px-2.5 py-1 text-[11px] font-semibold rounded border btn-std">Testa Rotore &amp; Mixer</button>
    <button onclick="setCamPreset('dogbones')"  class="px-2.5 py-1 text-[11px] font-semibold rounded border btn-std">Dog-Bone &amp; Yoke</button>
    <button onclick="setCamPreset('prgb_oei')"  class="px-2.5 py-1 text-[11px] font-semibold rounded border btn-std">PRGB &amp; Frizione OEI</button>
    <button onclick="setCamPreset('pca_dx')"    class="px-2.5 py-1 text-[11px] font-semibold rounded border btn-std">PCA 92693 &amp; 28T</button>
    <button onclick="setCamPreset('mwgb')"      class="px-2.5 py-1 text-[11px] font-semibold rounded border btn-std">MWGB &amp; Freno</button>
  </div>
</header>

<!-- Main Split Workspace -->
<div class="flex-1 flex min-h-0 relative">

  <!-- WebGL1 Canvas Stage -->
  <div class="flex-1 relative bg-gradient-to-b from-[#070b14] via-[#0e172a] to-[#111c33]">
    <canvas id="gl-canvas"></canvas>

    <!-- Top-Left Live Mechanical Telemetry HUD -->
    <div class="absolute top-3 left-3 pointer-events-none max-w-md space-y-1.5">
      <div class="bg-slate-900/88 backdrop-blur border border-slate-700/80 rounded-lg px-3 py-2 shadow-xl">
        <div class="flex items-center gap-1.5 flex-wrap">
          <span class="px-2 py-0.5 text-[10px] font-bold uppercase rounded bg-sky-500/20 text-sky-300 border border-sky-500/40">Scala 1:13,0</span>
          <span class="px-2 py-0.5 text-[10px] font-bold rounded bg-emerald-500/20 text-emerald-300 border border-emerald-500/40">{n_pcs} pz · 0/0/0</span>
          <span class="px-2 py-0.5 text-[10px] font-medium rounded bg-slate-800 text-slate-200 border border-slate-600">80,0 cm interasse · Ø 60,8 cm</span>
        </div>
        <div id="hud-telemetry" class="text-[11px] text-amber-300 font-mono mt-1.5 leading-snug"></div>
        <div id="hud-status" class="text-[10px] text-slate-300 mt-0.5"></div>
      </div>
    </div>

    <!-- Bottom Left Quick View Buttons -->
    <div class="absolute bottom-3 left-3 flex flex-wrap gap-1.5 bg-slate-900/85 backdrop-blur border border-slate-700/80 rounded-lg p-1.5 shadow-lg">
      <button onclick="setCamPreset('front')" class="px-2 py-1 text-[11px] font-medium rounded bg-slate-800 hover:bg-slate-700 text-slate-200">Fronte</button>
      <button onclick="setCamPreset('side')"  class="px-2 py-1 text-[11px] font-medium rounded bg-slate-800 hover:bg-slate-700 text-slate-200">Lato DX</button>
      <button onclick="setCamPreset('top')"   class="px-2 py-1 text-[11px] font-medium rounded bg-slate-800 hover:bg-slate-700 text-slate-200">Pianta</button>
      <button onclick="toggleBlades()" id="btn-blades" class="px-2 py-1 text-[11px] font-medium rounded bg-slate-800 hover:bg-slate-700 text-amber-300">Nascondi Pale</button>
      <button onclick="resetAll()" class="px-2 py-1 text-[11px] font-semibold rounded bg-blue-600/85 hover:bg-blue-500 text-white">Reset</button>
    </div>

    <!-- Hint Bottom Right -->
    <div class="absolute bottom-3 right-3 text-[10px] text-slate-400 bg-slate-900/80 px-2.5 py-1 rounded border border-slate-800 pointer-events-none">
      Orbita: Tasto Sx · Pan: Tasto Dx / Shift+Sx · Zoom: Rotella
    </div>
  </div>

  <!-- Right Control Sidebar -->
  <aside class="w-[340px] bg-slate-900/95 border-l border-slate-700/80 flex flex-col overflow-y-auto shrink-0 z-10 p-3.5 space-y-3.5">

    <!-- 1. Conversione Nacelle PCA 92693 -->
    <section class="space-y-2">
      <div class="flex items-center justify-between">
        <h2 class="text-xs font-bold uppercase tracking-wider text-amber-400">1. Conversione PCA (2× 92693)</h2>
        <span id="val-tilt" class="text-xs font-mono font-bold text-white">0.0° (HELI)</span>
      </div>
      <input id="sl-tilt" type="range" min="0" max="95" step="0.5" value="0" class="w-full" oninput="onSlider()" />
      <div class="grid grid-cols-3 gap-1.5">
        <button onclick="setTiltPreset(0)"  class="py-1 text-[10px] font-bold rounded border btn-std">0° Elicottero</button>
        <button onclick="setTiltPreset(45)" class="py-1 text-[10px] font-bold rounded border btn-std">45° Transiz.</button>
        <button onclick="setTiltPreset(90)" class="py-1 text-[10px] font-bold rounded border btn-std">90° Aereo</button>
      </div>
      <label class="flex items-center gap-2 text-[11px] text-slate-300 cursor-pointer">
        <input id="chk-auto-tilt" type="checkbox" class="rounded" />
        Ciclo automatico conversione 0° ↔ 95°
      </label>
    </section>

    <!-- 2. Comandi Rotore 100% AW609 -->
    <section class="border-t border-slate-800 pt-3 space-y-2">
      <h2 class="text-xs font-bold uppercase tracking-wider text-emerald-400">2. Comandi Rotore (Mixer Superiore)</h2>
      <div>
        <div class="flex justify-between text-[11px]">
          <span class="text-slate-300">Collettivo Coassiale (manicotto 75535)</span>
          <span id="val-coll" class="font-mono text-red-400 font-bold">0.0 LDU</span>
        </div>
        <input id="sl-coll" type="range" min="-14" max="14" step="0.5" value="0" class="w-full" oninput="onSlider()" />
      </div>
      <div>
        <div class="flex justify-between text-[11px]">
          <span class="text-slate-300">Ciclico Longitudinale (28T mono-asse)</span>
          <span id="val-cyc" class="font-mono text-yellow-300 font-bold">0.0°</span>
        </div>
        <input id="sl-cyc" type="range" min="-12" max="12" step="0.5" value="0" class="w-full" oninput="onSlider()" />
      </div>
      <div class="grid grid-cols-2 gap-2">
        <div>
          <div class="flex justify-between text-[10px]">
            <span class="text-slate-400">Flapping Lon (±11°)</span>
            <span id="val-glon" class="font-mono text-orange-300">0°</span>
          </div>
          <input id="sl-glon" type="range" min="-11" max="11" step="0.5" value="0" class="w-full" oninput="onSlider()" />
        </div>
        <div>
          <div class="flex justify-between text-[10px]">
            <span class="text-slate-400">Flapping Lat (±11°)</span>
            <span id="val-glat" class="font-mono text-orange-300">0°</span>
          </div>
          <input id="sl-glat" type="range" min="-11" max="11" step="0.5" value="0" class="w-full" oninput="onSlider()" />
        </div>
      </div>
      <p class="text-[10px] text-slate-400 leading-tight">
        Legge mixer 1° genere: <span class="font-mono text-emerald-300">Δy_pitch = 2·Δy_coll − Δy_cyc</span> · Accoppiamento <span class="font-mono text-orange-300">δ₃ = −15°</span> sui 3 dog-bone <span class="font-mono">6610</span>.
      </p>
    </section>

    <!-- 3. Propulsione, OEI & Freno Rotore -->
    <section class="border-t border-slate-800 pt-3 space-y-2">
      <div class="flex items-center justify-between">
        <h2 class="text-xs font-bold uppercase tracking-wider text-sky-400">3. Trasmissione, OEI &amp; Freno</h2>
        <button id="btn-play" onclick="toggleSpin()" class="px-2.5 py-0.5 text-[10px] font-bold rounded border btn-on">▶ ROTORI ON</button>
      </div>
      <div>
        <div class="flex justify-between text-[11px]">
          <span class="text-slate-300">Velocità / Azimuth Rotore</span>
          <span id="val-rpm" class="font-mono text-sky-300">24 RPM</span>
        </div>
        <input id="sl-rpm" type="range" min="0" max="60" step="1" value="24" class="w-full" oninput="onSlider()" />
      </div>
      <div class="grid grid-cols-2 gap-1.5">
        <button id="btn-eng-l" onclick="toggleEng('L')" class="py-1.5 px-2 text-[10px] font-bold rounded border btn-on">Turbina SX: ON</button>
        <button id="btn-eng-r" onclick="toggleEng('R')" class="py-1.5 px-2 text-[10px] font-bold rounded border btn-on">Turbina DX: ON</button>
      </div>
      <button id="btn-brake" onclick="toggleBrake()" class="w-full py-1.5 text-[11px] font-bold rounded border btn-std">Freno Rotore MWGB (Leva Rossa): RILASCIATO</button>
    </section>

    <!-- 4. Sotto-assiemi MPD -->
    <section class="border-t border-slate-800 pt-3 space-y-1.5">
      <div class="flex items-center justify-between">
        <h2 class="text-xs font-bold uppercase tracking-wider text-slate-300">4. Sotto-assiemi MPD (11)</h2>
        <button onclick="showAllGroups()" class="px-2 py-0.5 text-[10px] rounded bg-slate-800 hover:bg-slate-700 text-slate-200">Tutti ON</button>
      </div>
      <div id="group-toggles" class="space-y-1"></div>
    </section>

    <!-- 5. Legenda Colori Meccanici -->
    <section class="border-t border-slate-800 pt-3 space-y-1.5">
      <h2 class="text-xs font-bold uppercase tracking-wider text-slate-400">Legenda Funzionale</h2>
      <div class="grid grid-cols-2 gap-1 text-[10px] text-slate-300">
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#d42626] border border-slate-600"></span>Red: Collettivo / Freno</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#1a9248] border border-slate-600"></span>Green: Mixer Superiore</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#f6ca22] border border-slate-600"></span>Yellow: 28T Rot. / Coniche</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#f67a18] border border-slate-600"></span>Orange: OEI / Pitch Horns</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#1662c4] border border-slate-600"></span>Blue: 28T Fissa / Stop OEI</div>
        <div class="flex items-center gap-1.5"><span class="w-3 h-3 rounded-sm bg-[#606873] border border-slate-600"></span>DBG: 58120 / Dog-Bone 6610</div>
      </div>
    </section>

  </aside>
</div>

<script>
// ==================== EMBEDDED AW609 MODEL DATA ====================
const MODEL = {data_json};
const PALETTE = {palette_json};

const GROUP_LABELS = {{
  sub_01_bench_e_ala_strutturale:       "01 · Banco & Ala Strutturale (203)",
  sub_02_mwgb_icds_e_freno_rotore:      "02 · MWGB, ICDS & Freno Rotore (70)",
  sub_03_pca_conversione_nacelle:       "03 · PCA 92693 & Fusi 28T (54)",
  sub_04_nacella_sx_motore_oei_prgb:    "04 · SX Motore 58120 + OEI + PRGB (83)",
  sub_05_nacella_sx_comandi_e_swashplate:"05 · SX Comandi & Swashplate 28T (102)",
  sub_06_nacella_sx_trunnion_yoke_pale: "06 · SX Trunnion, Dog-Bone & Pale (67)",
  sub_07_nacella_sx_mixer_collettivo:   "07 · SX Mixer Superiore & Collettivo (34)",
  sub_08_nacella_dx_motore_oei_prgb:    "08 · DX Motore 58120 + OEI + PRGB (83)",
  sub_09_nacella_dx_comandi_e_swashplate:"09 · DX Comandi & Swashplate 28T (102)",
  sub_10_nacella_dx_trunnion_yoke_pale: "10 · DX Trunnion, Dog-Bone & Pale (67)",
  sub_11_nacella_dx_mixer_collettivo:   "11 · DX Mixer Superiore & Collettivo (34)"
}};

// ==================== GLOBAL STATE ====================
let gl = null, prog = null;
let cam = {{ yaw: 0.62, pitch: 0.36, dist: 2350, target: [0, 320, 0] }};
let groupVisible = {{}};
let hideBlades = false;
let drawBuckets = []; // {{ key, groupName, isBlade, opaqueBuf, opaqueCount }}

const state = {{
  tiltDeg: 0.0,
  autoTilt: false,
  collDisp: 0.0,
  cycDeg: 0.0,
  gimLon: 0.0,
  gimLat: 0.0,
  spinOn: true,
  rpm: 24.0,
  engL: true,
  engR: true,
  brake: false,
  rotorPhase: 0.0,
  engLPhase: 0.0,
  engRPhase: 0.0,
  armL: 0.0,
  armR: 0.0,
  brakeAng: 0.0,
  simTime: 0.0
}};

// ==================== 4x4 MATRIX & VECTOR MATH (Column-Major) ====================
function m4Id() {{ return new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]); }}
function m4Mul(a, b) {{
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++) {{
    for (let r = 0; r < 4; r++) {{
      o[c*4+r] = a[0*4+r]*b[c*4+0] + a[1*4+r]*b[c*4+1] + a[2*4+r]*b[c*4+2] + a[3*4+r]*b[c*4+3];
    }}
  }}
  return o;
}}
function m4Trans(x, y, z) {{ const m = m4Id(); m[12]=x; m[13]=y; m[14]=z; return m; }}
function m4RotX(rad) {{ const c=Math.cos(rad), s=Math.sin(rad); return new Float32Array([1,0,0,0, 0,c,s,0, 0,-s,c,0, 0,0,0,1]); }}
function m4RotY(rad) {{ const c=Math.cos(rad), s=Math.sin(rad); return new Float32Array([c,0,-s,0, 0,1,0,0, s,0,c,0, 0,0,0,1]); }}
function m4RotZ(rad) {{ const c=Math.cos(rad), s=Math.sin(rad); return new Float32Array([c,s,0,0, -s,c,0,0, 0,0,1,0, 0,0,0,1]); }}
function vNorm(v) {{ const l = Math.hypot(v[0], v[1], v[2]) || 1.0; return [v[0]/l, v[1]/l, v[2]/l]; }}
function vCross(a, b) {{ return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]; }}
function m4AxisAngle(axis, rad) {{
  const u = vNorm(axis), x = u[0], y = u[1], z = u[2];
  const c = Math.cos(rad), s = Math.sin(rad), t = 1 - c;
  return new Float32Array([
    t*x*x + c,   t*x*y + s*z, t*x*z - s*y, 0,
    t*x*y - s*z, t*y*y + c,   t*y*z + s*x, 0,
    t*x*z + s*y, t*y*z - s*x, t*z*z + c,   0,
    0, 0, 0, 1
  ]);
}}
function m4PivotX(py, pz, deg) {{
  return m4Mul(m4Trans(0, py, pz), m4Mul(m4RotX(deg * Math.PI / 180), m4Trans(0, -py, -pz)));
}}
function m4PivotY(px, pz, deg) {{
  return m4Mul(m4Trans(px, 0, pz), m4Mul(m4RotY(deg * Math.PI / 180), m4Trans(-px, 0, -pz)));
}}
function m4PivotZ(px, py, deg) {{
  return m4Mul(m4Trans(px, py, 0), m4Mul(m4RotZ(deg * Math.PI / 180), m4Trans(-px, -py, 0)));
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
function m4AlignSeg(p0, q0, ref0, p1, q1, ref1) {{
  const z0 = vNorm([q0[0]-p0[0], q0[1]-p0[1], q0[2]-p0[2]]);
  let x0 = vCross(ref0, z0);
  if (Math.hypot(x0[0], x0[1], x0[2]) < 1e-5) x0 = vCross([1,0,0], z0);
  if (Math.hypot(x0[0], x0[1], x0[2]) < 1e-5) x0 = vCross([0,0,1], z0);
  x0 = vNorm(x0);
  const y0 = vCross(z0, x0);

  const z1 = vNorm([q1[0]-p1[0], q1[1]-p1[1], q1[2]-p1[2]]);
  let x1 = vCross(ref1, z1);
  if (Math.hypot(x1[0], x1[1], x1[2]) < 1e-5) x1 = vCross([1,0,0], z1);
  if (Math.hypot(x1[0], x1[1], x1[2]) < 1e-5) x1 = vCross([0,0,1], z1);
  x1 = vNorm(x1);
  const y1 = vCross(z1, x1);

  const r00 = x1[0]*x0[0]+y1[0]*y0[0]+z1[0]*z0[0], r01 = x1[0]*x0[1]+y1[0]*y0[1]+z1[0]*z0[1], r02 = x1[0]*x0[2]+y1[0]*y0[2]+z1[0]*z0[2];
  const r10 = x1[1]*x0[0]+y1[1]*y0[0]+z1[1]*z0[0], r11 = x1[1]*x0[1]+y1[1]*y0[1]+z1[1]*z0[1], r12 = x1[1]*x0[2]+y1[1]*y0[2]+z1[1]*z0[2];
  const r20 = x1[2]*x0[0]+y1[2]*y0[0]+z1[2]*z0[0], r21 = x1[2]*x0[1]+y1[2]*y0[1]+z1[2]*z0[1], r22 = x1[2]*x0[2]+y1[2]*y0[2]+z1[2]*z0[2];
  const tx = p1[0] - (r00*p0[0] + r01*p0[1] + r02*p0[2]);
  const ty = p1[1] - (r10*p0[0] + r11*p0[1] + r12*p0[2]);
  const tz = p1[2] - (r20*p0[0] + r21*p0[1] + r22*p0[2]);
  return new Float32Array([r00,r10,r20,0, r01,r11,r21,0, r02,r12,r22,0, tx,ty,tz,1]);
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
    xx, yx, zx, 0, xy, yy, zy, 0, xz, yz, zz, 0,
    -(xx*eye[0]+xy*eye[1]+xz*eye[2]),
    -(yx*eye[0]+yy*eye[1]+yz*eye[2]),
    -(zx*eye[0]+zy*eye[1]+zz*eye[2]), 1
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
  void main() {{
    vec4 wp = uModel * vec4(aPos, 1.0);
    vNorm = normalize(mat3(uModel[0].xyz, uModel[1].xyz, uModel[2].xyz) * aNorm);
    vCol = aCol;
    gl_Position = uProj * uView * wp;
  }}
`;
const FS_SRC = `
  precision mediump float;
  varying vec3 vNorm;
  varying vec3 vCol;
  void main() {{
    vec3 n = normalize(vNorm);
    if (!gl_FrontFacing) n = -n;
    vec3 l1 = normalize(vec3(0.48, 0.84, 0.52));
    vec3 l2 = normalize(vec3(-0.62, 0.28, -0.68));
    float d1 = max(dot(n, l1), 0.0);
    float d2 = max(dot(n, l2), 0.0);
    float hemi = 0.42 + 0.14 * n.y;
    vec3 lit = vCol * clamp(hemi + 0.52 * d1 + 0.24 * d2, 0.24, 1.14);
    gl_FragColor = vec4(lit, 1.0);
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
  gl.enableVertexAttribArray(prog.aPos);
  gl.enableVertexAttribArray(prog.aNorm);
  gl.enableVertexAttribArray(prog.aCol);
  gl.enable(gl.DEPTH_TEST);
  gl.disable(gl.CULL_FACE);

  let drag = null;
  canvas.addEventListener("contextmenu", e => e.preventDefault());
  canvas.addEventListener("mousedown", e => {{ drag = {{ btn: e.button, shift: e.shiftKey, x: e.clientX, y: e.clientY }}; }});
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
      cam.yaw  -= dx * 0.008;
      cam.pitch = Math.max(-1.48, Math.min(1.48, cam.pitch + dy * 0.008));
    }}
  }});
  canvas.addEventListener("wheel", e => {{
    e.preventDefault();
    cam.dist = Math.max(120, Math.min(5200, cam.dist * (e.deltaY > 0 ? 1.12 : 0.89)));
  }}, {{ passive: false }});
}}

// ==================== PROCEDURAL LEGO TECHNIC MESH BUILDERS ====================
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
  const ctr = [
    0.125*(c[0][0]+c[1][0]+c[2][0]+c[3][0]+c[4][0]+c[5][0]+c[6][0]+c[7][0]),
    0.125*(c[0][1]+c[1][1]+c[2][1]+c[3][1]+c[4][1]+c[5][1]+c[6][1]+c[7][1]),
    0.125*(c[0][2]+c[1][2]+c[2][2]+c[3][2]+c[4][2]+c[5][2]+c[6][2]+c[7][2]),
  ];
  pushQuad(arr, c[0],c[1],c[3],c[2], ctr, rgb);
  pushQuad(arr, c[4],c[6],c[7],c[5], ctr, rgb);
  pushQuad(arr, c[0],c[4],c[5],c[1], ctr, rgb);
  pushQuad(arr, c[2],c[3],c[7],c[6], ctr, rgb);
  pushQuad(arr, c[0],c[2],c[6],c[4], ctr, rgb);
  pushQuad(arr, c[1],c[5],c[7],c[3], ctr, rgb);
}}
function emitLocalBox(arr, xf, ax0, ax1, ay0, ay1, az0, az1, col) {{
  const cs = [];
  for (const lz of [az0, az1])
    for (const ly of [ay0, ay1])
      for (const lx of [ax0, ax1]) cs.push(xf(lx, ly, lz));
  addBox8(arr, cs, col);
}}

function addPartMesh(arr, pt, subMode) {{
  const [x0, x1, y0, y1, z0, z1, col, step, shape] = pt;
  const rawRgb = PALETTE[col] || [175, 182, 192];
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

    // 1. Gears (8T, 12T, 16T, 20T, 24T)
    let teeth = 0;
    if (sh.includes("_8t")) teeth = 8;
    else if (sh.includes("_12t") || sh.includes("bevel_")) teeth = 12;
    else if (sh.includes("_16t")) teeth = 16;
    else if (sh.includes("_20t")) teeth = 20;
    else if (sh.includes("_24t")) teeth = 24;
    if (teeth > 0) {{
      const rOut = 0.5 * (lx1 - lx0);
      const rIn = rOut * 0.78;
      const segs = teeth * 2;
      const ctr = xf(0, 0, 0.5*(lz0+lz1));
      const cF = xf(0, 0, lz1), cB = xf(0, 0, lz0);
      const fPts = [], bPts = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs;
        const rad = (k % 2 === 0) ? rOut : rIn;
        fPts.push(xf(rad*Math.cos(a), rad*Math.sin(a), lz1));
        bPts.push(xf(rad*Math.cos(a), rad*Math.sin(a), lz0));
      }}
      const nF = vNorm([cF[0]-cB[0], cF[1]-cB[1], cF[2]-cB[2]]);
      const nB = [-nF[0], -nF[1], -nF[2]];
      for (let k = 0; k < segs; k++) {{
        const k2 = (k + 1) % segs;
        pushQuad(arr, bPts[k], bPts[k2], fPts[k2], fPts[k], ctr, rgb);
        pushTri(arr, cF, fPts[k], fPts[k2], nF, rgb);
        pushTri(arr, cB, bPts[k2], bPts[k], nB, rgb);
      }}
      return;
    }}

    // 2. Hollow 28T Turntables (99009 / 99010) — open bore so ICDS & Red coaxial sleeve are 100% visible!
    if (sh.includes("_28t_")) {{
      const rOut = 32.0, rMid = 27.5, rHole = 14.5;
      const segs = 28;
      const ctr = xf(0, 0.5*(ly0+ly1), 0);
      const ao = [], bo = [], ai = [], bi = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs, ca = Math.cos(a), sa = Math.sin(a);
        const rad = (k % 2 === 0) ? rOut : rMid;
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

    // 3. Compact PF Medium Motor 58120 (3x3x6 studs: LBG front face + DBG barrel)
    if (sh.includes("_58120")) {{
      const cLBG = [0.66, 0.68, 0.72];
      const cDBG = [0.36, 0.40, 0.45];
      const cBLK = [0.12, 0.14, 0.18];
      emitLocalBox(arr, xf, -29.5, 29.5, -29.5, 29.5, -10.0, 12.0, cLBG);
      emitLocalBox(arr, xf, -24.0, 24.0, -24.0, 24.0,  12.0, 96.0, cDBG);
      emitLocalBox(arr, xf, -20.0, 20.0, -20.0, 20.0,  96.0, 110.0, cDBG);
      emitLocalBox(arr, xf,  -8.0,  8.0,  -8.0,  8.0, -11.0,  2.0, cBLK);
      return;
    }}

    // 4. Mini Linear Actuator 92693 (split into body vs telescoping rod!)
    if (sh.includes("_92693")) {{
      const cLBG = [0.66, 0.68, 0.72];
      const cDBG = [0.35, 0.39, 0.44];
      const cORG = [0.97, 0.50, 0.10];
      if (subMode === "rod") {{
        // Telescoping piston rod + eye (relative to extended tip lz1 = ~189)
        const zTip = lz1 - 9.0;
        emitLocalBox(arr, xf, -6.5, 6.5, -6.5, 6.5, zTip - 92.0, zTip - 8.0, cDBG);
        emitLocalBox(arr, xf, -9.0, 9.0, -9.0, 9.0, zTip - 8.0, zTip + 9.0, cDBG);
        return;
      }}
      // Static trunnion body + LBG barrel + orange input shaft
      emitLocalBox(arr, xf, -28.0, 28.0, -9.0, 9.0, -9.0, 26.0, cLBG);
      emitLocalBox(arr, xf, -9.5, 9.5, -9.5, 9.5, 26.0, 106.0, cLBG);
      emitLocalBox(arr, xf, -5.5, 5.5, -5.5, 5.5, -18.0, 12.0, cORG);
      if (subMode !== "body") {{
        // Single-piece fallback (e.g., collective actuator)
        emitLocalBox(arr, xf, -6.0, 6.0, -6.0, 6.0, 106.0, lz1 - 8.0, cDBG);
        emitLocalBox(arr, xf, -9.0, 9.0, -9.0, 9.0, lz1 - 8.0, lz1, cDBG);
      }}
      return;
    }}

    // 5. Coaxial Red 75535 Sleeve & 6539 Driving Ring (cylindrical)
    if (sh.includes("sleeve_75535") || sh.includes("ring_6539")) {{
      const segs = 14;
      const rOut = sh.includes("ring_6539") ? 17.5 : 10.0;
      const rIn  = sh.includes("ring_6539") ? 10.2 : 6.2;
      const ctr = xf(0, 0.5*(ly0+ly1), 0);
      const ao = [], bo = [], ai = [], bi = [];
      for (let k = 0; k < segs; k++) {{
        const a = (k * 2 * Math.PI) / segs, ca = Math.cos(a), sa = Math.sin(a);
        if (sh.includes("ring_6539")) {{
          // 6539 axis is local Z
          ao.push(xf(rOut*ca, rOut*sa, lz0)); bo.push(xf(rOut*ca, rOut*sa, lz1));
          ai.push(xf(rIn*ca,  rIn*sa,  lz0)); bi.push(xf(rIn*ca,  rIn*sa,  lz1));
        }} else {{
          // 75535 axis is local Y
          ao.push(xf(rOut*ca, ly0, rOut*sa)); bo.push(xf(rOut*ca, ly1, rOut*sa));
          ai.push(xf(rIn*ca,  ly0, rIn*sa));  bi.push(xf(rIn*ca,  ly1, rIn*sa));
        }}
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

    // 6. Rotor Blades 99013p02 (Airfoil + Yellow Safety Tip!)
    if (sh.includes("blade_31l_")) {{
      const cTip = [0.96, 0.80, 0.14];
      const tipStart = lx1 - 36.0;
      emitLocalBox(arr, xf, lx0, lx0 + 48.0, ly0, ly1, lz0 * 0.72, lz1 * 0.72, rgb);
      emitLocalBox(arr, xf, lx0 + 48.0, tipStart, ly0 * 0.65, ly1 * 0.65, lz0, lz1, rgb);
      emitLocalBox(arr, xf, tipStart, lx1, ly0 * 0.55, ly1 * 0.55, lz0 * 0.85, lz1 * 0.85, cTip);
      return;
    }}

    // 7. Generic Oriented Bounding Box (liftarms, pins, axles, connectors, dog-bones, rods)
    emitLocalBox(arr, xf, lx0, lx1, ly0, ly1, lz0, lz1, rgb);
    return;
  }}

  const cs = [];
  for (const lz of [z0, z1])
    for (const ly of [y0, y1])
      for (const lx of [x0, x1]) cs.push([lx, ly, lz]);
  addBox8(arr, cs, rgb);
}}

// ==================== BUCKET CLASSIFICATION FOR EXACT KINEMATICS ====================
function classifyBucket(gname, pt) {{
  const sh = String(pt[8] || "");
  const cx = 0.5 * (pt[0] + pt[1]);
  const sideTag = cx < 0 ? "SX" : "DX";

  // 1. Wing / Central MWGB / ICDS / PCA
  if (gname === "sub_01_bench_e_ala_strutturale") return [{{ key: "static", subMode: "" }}];
  if (gname === "sub_02_mwgb_icds_e_freno_rotore") {{
    if (sh.startsWith("icds_") || sh === "mwgb_icds_12t" || sh === "mwgb_brake_16t") return [{{ key: "icds_spin", subMode: "" }}];
    if (sh === "mwgb_pto_axle" || sh === "mwgb_pto_12t" || sh === "mwgb_pto_flywheel_24t") return [{{ key: "mwgb_pto_spin", subMode: "" }}];
    if (sh === "mwgb_brake_lever_red") return [{{ key: "mwgb_brake_lever", subMode: "" }}];
    return [{{ key: "static", subMode: "" }}];
  }}
  if (gname === "sub_03_pca_conversione_nacelle") {{
    if (sh === "spindle_28t_rot") return [{{ key: `${{sideTag}}_nac_static`, subMode: "" }}];
    if (sh.startsWith("pca_sync_")) return [{{ key: "pca_sync_spin", subMode: "" }}];
    if (sh === "pca_mot_axle" || sh === "pca_mot_12t") return [{{ key: "pca_mot_spin", subMode: "" }}];
    if (sh === "pca_actuator_92693") {{
      return [
        {{ key: `${{sideTag}}_pca_la_body`, subMode: "body" }},
        {{ key: `${{sideTag}}_pca_la_rod`,  subMode: "rod"  }},
      ];
    }}
    if (sh === "pca_la_in_12t")  return [{{ key: `${{sideTag}}_pca_la_body`, subMode: "" }}];
    if (sh === "pca_piston_pin") return [{{ key: `${{sideTag}}_pca_la_rod`,  subMode: "" }}];
    return [{{ key: "static", subMode: "" }}];
  }}

  // 2. Nacelle Submodels (SX or DX)
  const s = sh.startsWith("SX_") ? "SX" : "DX";
  const body = sh.slice(3);

  // Powertrain & OEI
  if (body === "turb_axle" || body === "oei_drv_16t") return [{{ key: `${{s}}_eng_spin`, subMode: "" }}];
  if (body === "oei_orange_arm" || body === "oei_idl_pin" || body === "oei_idl_16t" || body === "oei_idl_ret") {{
    return [{{ key: `${{s}}_oei_arm`, subMode: "" }}];
  }}
  if (body === "lay_axle" || body === "lay_16t" || body === "lay_8t") return [{{ key: `${{s}}_lay_spin`, subMode: "" }}];
  if (body === "tagb_12t") return [{{ key: `${{s}}_tagb_12t_spin`, subMode: "" }}];
  if (body === "mast_24t" || body === "tagb_20t" || body === "mast_lo_axle" || body === "mast_joiner" || body === "mast_hi_axle" ||
      body === "trunnion_shoulder" || body === "splined_trunnion_hub" || body === "splined_trunnion_star" ||
      body.startsWith("trun_ball_") || body === "upper_guide_axle") {{
    return [{{ key: `${{s}}_mast_spin`, subMode: "" }}];
  }}

  // Coaxial Collective
  if (body === "coll_fork_6641" || body === "coll_bellcrank") return [{{ key: `${{s}}_coll_fork`, subMode: "" }}];
  if (body === "coll_ring_6539" || body === "coll_sleeve_75535" || body === "coll_sleeve_top") return [{{ key: `${{s}}_coll_slide`, subMode: "" }}];
  if (body === "coll_lo_spider" || body.startsWith("coll_xfer_rod_") || body === "coll_hi_catcher" ||
      body === "coll_head_spider" || body === "coll_head_cap" || body.startsWith("coll_arm_") ||
      body.startsWith("mixer_piv_")) {{
    return [{{ key: `${{s}}_coll_head`, subMode: "" }}];
  }}

  // Fixed-Height Mono-Axis 28T Swashplate
  if (body === "swash_28t_fixed" || body === "swash_lug_pin" || body === "swash_pitch_arm" || body === "swash_piv_32013") {{
    return [{{ key: `${{s}}_swash_fixed`, subMode: "" }}];
  }}
  if (body === "swash_28t_rot" || body.startsWith("swrot_") || body.startsWith("sw_arm_") || body.startsWith("sw_ball_")) {{
    return [{{ key: `${{s}}_swash_rot`, subMode: "" }}];
  }}
  if (body === "cyc_la_92693") {{
    return [
      {{ key: `${{s}}_cyc_la_body`, subMode: "body" }},
      {{ key: `${{s}}_cyc_la_rod`,  subMode: "rod"  }},
    ];
  }}
  if (body === "cyc_eye_pin") return [{{ key: `${{s}}_cyc_la_rod`, subMode: "" }}];

  // Yoke (spinning + ±11 deg gimbal flapping)
  if (body.startsWith("yoke_")) return [{{ key: `${{s}}_yoke`, subMode: "" }}];

  // Per-blade indexed components (0, 1, 2)
  const mIdx = body.match(/_([012])$/);
  if (mIdx) {{
    const k = mIdx[1];
    if (body.startsWith("dogbone_6610_"))     return [{{ key: `${{s}}_dogbone_${{k}}`, subMode: "" }}];
    if (body.startsWith("cyclic_rod_32293_")) return [{{ key: `${{s}}_cycrod_${{k}}`, subMode: "" }}];
    if (body.startsWith("mixer_lever_green_") || body.startsWith("mixer_cyc_ball_") || body.startsWith("mixer_pch_ball_")) {{
      return [{{ key: `${{s}}_mixer_${{k}}`, subMode: "" }}];
    }}
    if (body.startsWith("pitch_link_6610_"))  return [{{ key: `${{s}}_pchlink_${{k}}`, subMode: "" }}];
    if (body.startsWith("blade_") || body.startsWith("pitch_horn_") || body.startsWith("horn_ball_")) {{
      return [{{ key: `${{s}}_blade_${{k}}`, subMode: "", isBlade: body.startsWith("blade_31l_") }}];
    }}
  }}

  return [{{ key: `${{s}}_nac_static`, subMode: "" }}];
}}

function buildBuckets() {{
  drawBuckets = [];
  const map = new Map();
  for (const [gname, plist] of Object.entries(MODEL.groups)) {{
    groupVisible[gname] = true;
    for (const pt of plist) {{
      const entries = classifyBucket(gname, pt);
      for (const ent of entries) {{
        const bKey = gname + "::" + ent.key + (ent.isBlade ? "::BLADE" : "");
        if (!map.has(bKey)) {{
          map.set(bKey, {{ key: ent.key, groupName: gname, isBlade: !!ent.isBlade, verts: [] }});
        }}
        addPartMesh(map.get(bKey).verts, pt, ent.subMode);
      }}
    }}
  }}
  for (const b of map.values()) {{
    if (b.verts.length === 0) continue;
    const buf = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buf);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(b.verts), gl.STATIC_DRAW);
    drawBuckets.push({{
      key: b.key,
      groupName: b.groupName,
      isBlade: b.isBlade,
      buf: buf,
      count: b.verts.length / 9
    }});
  }}
}}

// ==================== EXACT ANALYTICAL AW609 KINEMATIC SOLVER ====================
const RAD = Math.PI / 180.0;
const DEG = 180.0 / Math.PI;
const TAN_D3 = Math.tan(15.0 * RAD); // delta3 = -15 deg pitch-flap coupling

function computeTransforms() {{
  const T = {{}};
  const tilt = state.tiltDeg;
  const coll = state.collDisp;
  const cyc  = state.cycDeg;
  const gLon = state.gimLon;
  const gLat = state.gimLat;
  const rPh  = state.rotorPhase; // degrees
  const icdsDeg = (20.0 / 12.0) * rPh;

  T["static"]           = m4Id();
  T["icds_spin"]        = m4PivotX(200, 0, icdsDeg);
  T["mwgb_pto_spin"]    = m4PivotZ(-20, 200, -icdsDeg);
  T["mwgb_brake_lever"] = m4PivotXYZ(80, 260, 0, 0, 0, state.brakeAng);
  T["pca_sync_spin"]    = m4PivotX(120, 120, tilt * 14.0);
  T["pca_mot_spin"]     = m4PivotZ(-20, 120, -tilt * 14.0);

  const M_nac = m4PivotX(200, 0, -tilt);

  for (const s of ["SX", "DX"]) {{
    const side = (s === "SX") ? -1.0 : 1.0;
    const X0 = side * 1000.0;
    const xPca = side * 840.0;
    const azimDeg = side * rPh; // SX CW (-), DX CCW (+)

    // 1. Twin Synchronized PCA Linear Actuators 92693 (clevis [xPca,120,120] <-> moving lug)
    const pClev = [xPca, 120.0, 120.0];
    const pLug0 = [xPca, 200.0, -40.0];
    const pLug1 = m4MulPt(M_nac, pLug0);
    T[`${{s}}_pca_la_body`] = m4AlignSeg(pClev, pLug0, [1,0,0], pClev, pLug1, [1,0,0]);
    T[`${{s}}_pca_la_rod`]  = m4AlignSeg(pLug0, pClev, [1,0,0], pLug1, pClev, [1,0,0]);

    // 2. Nacelle Static & Powertrain + OEI Clutch
    T[`${{s}}_nac_static`] = M_nac;
    const engPh = (s === "SX") ? state.engLPhase : state.engRPhase;
    const armA  = (s === "SX") ? state.armL      : state.armR;
    T[`${{s}}_eng_spin`]      = m4Mul(M_nac, m4PivotY(X0, 100, side * engPh));
    T[`${{s}}_oei_arm`]       = m4Mul(M_nac, m4PivotY(X0, 100, -side * armA));
    T[`${{s}}_lay_spin`]      = m4Mul(M_nac, m4PivotY(X0,  40, -3.0 * azimDeg));
    T[`${{s}}_tagb_12t_spin`] = m4Mul(M_nac, m4PivotX(200,  0, icdsDeg));

    const M_az = m4PivotY(X0, 0, azimDeg);
    T[`${{s}}_mast_spin`] = m4Mul(M_nac, M_az);

    // 3. Coaxial Collective (6641 fork -> 6539 ring -> Red 75535 sleeve -> Upper Collective Head)
    const forkDeg = Math.atan2(coll, 60.0) * DEG;
    T[`${{s}}_coll_fork`]  = m4Mul(M_nac, m4PivotXYZ(X0, 380, 60, -forkDeg, 0, 0));
    T[`${{s}}_coll_slide`] = m4Mul(M_nac, m4Trans(0, coll, 0));
    const M_collHead = m4Mul(m4Trans(0, coll, 0), M_az);
    T[`${{s}}_coll_head`]  = m4Mul(M_nac, M_collHead);

    // 4. Fixed-Height Mono-Axis 28T Swashplate (longitudinal X-pitch ONLY!) + Cyclic 92693 Actuator
    const M_sw = m4PivotXYZ(X0, 440, 0, cyc, 0, 0);
    T[`${{s}}_swash_fixed`] = m4Mul(M_nac, M_sw);
    const M_swRot = m4Mul(M_sw, M_az);
    T[`${{s}}_swash_rot`]   = m4Mul(M_nac, M_swRot);

    const cycClev = [X0, 400.0, -140.0];
    const cycEar0 = [X0, 440.0,  -40.0];
    const cycEar1 = m4MulPt(M_sw, cycEar0);
    T[`${{s}}_cyc_la_body`] = m4Mul(M_nac, m4AlignSeg(cycClev, cycEar0, [1,0,0], cycClev, cycEar1, [1,0,0]));
    T[`${{s}}_cyc_la_rod`]  = m4Mul(M_nac, m4AlignSeg(cycEar0, cycClev, [1,0,0], cycEar1, cycClev, [1,0,0]));

    // 5. Open-Center Gimballed Yoke (±11 deg flapping about Trunnion center [X0, 600, 0])
    const M_gim  = m4PivotXYZ(X0, 600, 0, gLon, 0, side * gLat);
    const M_yoke = m4Mul(M_gim, M_az);
    T[`${{s}}_yoke`] = m4Mul(M_nac, M_yoke);

    // 6. Per-Blade Exact Kinematics: Dog-Bones 6610, Cyclic Rods 32293, Green Mixer Levers, Pitch Links 6610, Blades!
    const phiDbOffset = Math.atan2(40.0, 60.0); // 33.6901 deg exact tangency!
    for (let k = 0; k < 3; k++) {{
      const phiCyc = (k * 120.0) * RAD;
      const phiDb  = phiCyc + phiDbOffset;
      const phiPch = (k * 120.0 + 60.0) * RAD;
      const phiBld = (k * 120.0 + 90.0) * RAD;

      // 6a. Tangential Dog-Bone Drive Link 6610 (Trunnion R=40 -> Yoke R=72.111 at Y=600)
      const T0 = [X0 + 40.0 * Math.cos(phiDb),   600.0, 40.0 * Math.sin(phiDb)];
      const Y0 = [X0 + 72.111 * Math.cos(phiBld), 600.0, 72.111 * Math.sin(phiBld)];
      const T1 = m4MulPt(M_az, T0);
      const Y1 = m4MulPt(M_yoke, Y0);
      T[`${{s}}_dogbone_${{k}}`] = m4Mul(M_nac, m4AlignSeg(T0, Y0, [0,1,0], T1, Y1, [0,1,0]));

      // 6b. Swashplate Rotating Ball & Long Cyclic Rod 32293 (Y=520 -> 680)
      const S0  = [X0 + 80.0 * Math.cos(phiCyc), 520.0, 80.0 * Math.sin(phiCyc)];
      const MC0 = [X0 + 80.0 * Math.cos(phiCyc), 680.0, 80.0 * Math.sin(phiCyc)];
      const MQ0 = [X0 + 80.0 * Math.cos(phiPch), 680.0, 80.0 * Math.sin(phiPch)];
      const H0  = [X0 + 80.0 * Math.cos(phiPch), 620.0, 80.0 * Math.sin(phiPch)];

      const S1  = m4MulPt(M_swRot, S0);
      const dyCyc = S1[1] - 520.0;
      const dyQ   = 2.0 * coll - dyCyc; // Exact 1st-class Green Mixer Lever law!

      const MC1 = m4MulPt(M_az, [MC0[0], 680.0 + dyCyc, MC0[2]]);
      const MQ1 = m4MulPt(M_az, [MQ0[0], 680.0 + dyQ,   MQ0[2]]);

      T[`${{s}}_cycrod_${{k}}`] = m4Mul(M_nac, m4AlignSeg(S0, MC0, [1,0,0], S1, MC1, [1,0,0]));
      T[`${{s}}_mixer_${{k}}`]  = m4Mul(M_nac, m4AlignSeg(MC0, MQ0, [0,1,0], MC1, MQ1, [0,1,0]));

      // 6c. Blade Feathering (+ delta3 = -15 deg pitch-flap coupling!)
      const bldAz = phiBld + azimDeg * RAD;
      const betaRad = (gLon * RAD) * Math.sin(bldAz) - (side * gLat * RAD) * Math.cos(bldAz);
      const thetaRad = Math.atan2(dyQ, 40.0) - TAN_D3 * betaRad;
      const uBld = [Math.cos(phiBld), 0.0, Math.sin(phiBld)];
      const M_feath = m4Mul(m4Trans(X0, 620, 0), m4Mul(m4AxisAngle(uBld, thetaRad), m4Trans(-X0, -620, 0)));
      const M_bld = m4Mul(M_yoke, M_feath);
      T[`${{s}}_blade_${{k}}`] = m4Mul(M_nac, M_bld);

      // 6d. Short Pitch Link 6610 (Green Mixer Pitch End -> Feathering Blade Pitch Horn)
      const H1 = m4MulPt(M_bld, H0);
      T[`${{s}}_pchlink_${{k}}`] = m4Mul(M_nac, m4AlignSeg(MQ0, H0, [1,0,0], MQ1, H1, [1,0,0]));
    }}
  }}
  return T;
}}

// ==================== UI & CAMERA CONTROLS ====================
function buildGroupToggles() {{
  const box = document.getElementById("group-toggles");
  box.innerHTML = "";
  for (const gname of Object.keys(MODEL.groups)) {{
    const lbl = document.createElement("label");
    lbl.className = "flex items-center gap-2 text-[11px] text-slate-300 hover:text-white cursor-pointer";
    lbl.innerHTML = `<input type="checkbox" checked class="rounded accent-amber-500" data-g="${{gname}}" /><span>${{GROUP_LABELS[gname] || gname}}</span>`;
    lbl.querySelector("input").addEventListener("change", e => {{
      groupVisible[gname] = e.target.checked;
    }});
    box.appendChild(lbl);
  }}
}}

function showAllGroups() {{
  for (const k of Object.keys(groupVisible)) groupVisible[k] = true;
  document.querySelectorAll("#group-toggles input").forEach(el => el.checked = true);
}}

function toggleBlades() {{
  hideBlades = !hideBlades;
  document.getElementById("btn-blades").textContent = hideBlades ? "Mostra Pale" : "Nascondi Pale";
}}

function setCamPreset(name) {{
  if (name === "iso")      cam = {{ yaw: 0.62, pitch: 0.36, dist: 2350, target: [0, 320, 0] }};
  if (name === "front")    cam = {{ yaw: 0.00, pitch: 0.06, dist: 2450, target: [0, 330, 0] }};
  if (name === "side")     cam = {{ yaw: 1.57, pitch: 0.14, dist: 1200, target: [1000, 340, 20] }};
  if (name === "top")      cam = {{ yaw: 0.00, pitch: 1.46, dist: 2650, target: [0, 320, 0] }};
  if (name === "rotor_dx") cam = {{ yaw: 0.68, pitch: 0.38, dist: 560,  target: [1000, 560, 0] }};
  if (name === "dogbones") cam = {{ yaw: 0.45, pitch: 0.52, dist: 380,  target: [1000, 610, 0] }};
  if (name === "prgb_oei") cam = {{ yaw: 2.35, pitch: 0.56, dist: 460,  target: [1000, 210, 60] }};
  if (name === "pca_dx")   cam = {{ yaw: -2.42, pitch: 0.38, dist: 520, target: [890, 175, 40] }};
  if (name === "mwgb")     cam = {{ yaw: 0.72, pitch: 0.44, dist: 460,  target: [0, 180, 40] }};
}}

function setTiltPreset(deg) {{
  document.getElementById("chk-auto-tilt").checked = false;
  state.autoTilt = false;
  document.getElementById("sl-tilt").value = deg;
  onSlider();
}}

function onSlider() {{
  state.tiltDeg  = parseFloat(document.getElementById("sl-tilt").value);
  state.collDisp = parseFloat(document.getElementById("sl-coll").value);
  state.cycDeg   = parseFloat(document.getElementById("sl-cyc").value);
  state.gimLon   = parseFloat(document.getElementById("sl-glon").value);
  state.gimLat   = parseFloat(document.getElementById("sl-glat").value);
  state.rpm      = parseFloat(document.getElementById("sl-rpm").value);
  updateLabels();
}}

function toggleSpin() {{
  state.spinOn = !state.spinOn;
  const b = document.getElementById("btn-play");
  b.textContent = state.spinOn ? "▶ ROTORI ON" : "⏸ ROTORI PAUSA";
  b.className = "px-2.5 py-0.5 text-[10px] font-bold rounded border " + (state.spinOn ? "btn-on" : "btn-std");
}}

function toggleEng(which) {{
  if (which === "L") state.engL = !state.engL;
  else               state.engR = !state.engR;
  const bL = document.getElementById("btn-eng-l");
  const bR = document.getElementById("btn-eng-r");
  bL.textContent = state.engL ? "Turbina SX: ON" : "Turbina SX: AVARIA OEI";
  bL.className = "py-1.5 px-2 text-[10px] font-bold rounded border " + (state.engL ? "btn-on" : "btn-off");
  bR.textContent = state.engR ? "Turbina DX: ON" : "Turbina DX: AVARIA OEI";
  bR.className = "py-1.5 px-2 text-[10px] font-bold rounded border " + (state.engR ? "btn-on" : "btn-off");
}}

function toggleBrake() {{
  state.brake = !state.brake;
  const b = document.getElementById("btn-brake");
  b.textContent = state.brake ? "Freno Rotore MWGB: INSERITO (BLOCCO)" : "Freno Rotore MWGB (Leva Rossa): RILASCIATO";
  b.className = "w-full py-1.5 text-[11px] font-bold rounded border " + (state.brake ? "btn-off" : "btn-std");
}}

function resetAll() {{
  document.getElementById("sl-tilt").value = 0;
  document.getElementById("sl-coll").value = 0;
  document.getElementById("sl-cyc").value = 0;
  document.getElementById("sl-glon").value = 0;
  document.getElementById("sl-glat").value = 0;
  document.getElementById("sl-rpm").value = 24;
  document.getElementById("chk-auto-tilt").checked = false;
  state.autoTilt = false;
  state.engL = true; state.engR = true; state.brake = false; state.spinOn = true;
  hideBlades = false;
  document.getElementById("btn-blades").textContent = "Nascondi Pale";
  document.getElementById("btn-play").textContent = "▶ ROTORI ON";
  document.getElementById("btn-play").className = "px-2.5 py-0.5 text-[10px] font-bold rounded border btn-on";
  document.getElementById("btn-eng-l").textContent = "Turbina SX: ON";
  document.getElementById("btn-eng-l").className = "py-1.5 px-2 text-[10px] font-bold rounded border btn-on";
  document.getElementById("btn-eng-r").textContent = "Turbina DX: ON";
  document.getElementById("btn-eng-r").className = "py-1.5 px-2 text-[10px] font-bold rounded border btn-on";
  document.getElementById("btn-brake").textContent = "Freno Rotore MWGB (Leva Rossa): RILASCIATO";
  document.getElementById("btn-brake").className = "w-full py-1.5 text-[11px] font-bold rounded border btn-std";
  showAllGroups();
  onSlider();
  setCamPreset("iso");
}}

function updateLabels() {{
  const mode = state.tiltDeg < 5 ? "HELI" : (state.tiltDeg > 85 ? "AERO" : "CONV");
  document.getElementById("val-tilt").textContent = `${{state.tiltDeg.toFixed(1)}}° (${{mode}})`;
  document.getElementById("val-coll").textContent = `${{state.collDisp >= 0 ? "+" : ""}}${{state.collDisp.toFixed(1)}} LDU`;
  document.getElementById("val-cyc").textContent  = `${{state.cycDeg >= 0 ? "+" : ""}}${{state.cycDeg.toFixed(1)}}°`;
  document.getElementById("val-glon").textContent = `${{state.gimLon.toFixed(0)}}°`;
  document.getElementById("val-glat").textContent = `${{state.gimLat.toFixed(0)}}°`;
  document.getElementById("val-rpm").textContent  = `${{state.rpm.toFixed(0)}} RPM`;

  const M_nac = m4PivotX(200, 0, -state.tiltDeg);
  const pLug = m4MulPt(M_nac, [840, 200, -40]);
  const laLen = Math.hypot(pLug[1] - 120, pLug[2] - 120);
  const collPitchDeg = Math.atan2(2.0 * state.collDisp, 40.0) * DEG;
  const oeiTxt = (state.engL && state.engR) ? "AEO (2/2 Turbine)" :
                 (!state.engL && !state.engR) ? "ENTRAMBE SPENTE" :
                 (!state.engL ? "OEI SX DISINNESCATA -> ICDS ATTIVO" : "OEI DX DISINNESCATA -> ICDS ATTIVO");

  document.getElementById("hud-telemetry").textContent =
    `Tilt ${{state.tiltDeg.toFixed(1)}}° · PCA 92693 L=${{laLen.toFixed(1)}} LDU · Passo Coll ${{collPitchDeg >= 0 ? "+" : ""}}${{collPitchDeg.toFixed(1)}}° · Ciclico ${{state.cycDeg.toFixed(1)}}°`;
  document.getElementById("hud-status").textContent =
    state.brake ? "FRENO ROTORE MWGB INSERITO — ICDS e entrambi i rotori bloccati" :
    `${{oeiTxt}} · Controrotanti SX CW / DX CCW · Azimuth ${{((state.rotorPhase % 360) + 360) % 360 | 0}}°`;
}}

// ==================== MAIN RENDER LOOP ====================
let lastTs = 0;
function render(ts) {{
  const dt = Math.min(0.05, (ts - lastTs) / 1000 || 0.016);
  lastTs = ts;
  state.simTime += dt;

  // Auto-tilt demo loop
  state.autoTilt = document.getElementById("chk-auto-tilt").checked;
  if (state.autoTilt) {{
    state.tiltDeg = 47.5 - 47.5 * Math.cos(state.simTime * 0.55);
    document.getElementById("sl-tilt").value = state.tiltDeg.toFixed(1);
  }}

  // Rotor & OEI dynamics
  const anyEng = state.engL || state.engR;
  const effRpm = (state.spinOn && !state.brake && anyEng) ? state.rpm : 0.0;
  const dRotor = effRpm * 6.0 * dt; // deg/s = RPM * 6
  state.rotorPhase += dRotor;
  if (state.engL && !state.brake && state.spinOn) state.engLPhase += dRotor * 3.0;
  if (state.engR && !state.brake && state.spinOn) state.engRPhase += dRotor * 3.0;

  // Smooth OEI freewheel orange arm kick-out (+16.6 deg to blue stop when engine fails while rotors spin!)
  const tgtArmL = (!state.engL && effRpm > 0.1) ? 16.6 : 0.0;
  const tgtArmR = (!state.engR && effRpm > 0.1) ? 16.6 : 0.0;
  state.armL += (tgtArmL - state.armL) * Math.min(1.0, dt * 8.0);
  state.armR += (tgtArmR - state.armR) * Math.min(1.0, dt * 8.0);
  const tgtBrake = state.brake ? -18.0 : 0.0;
  state.brakeAng += (tgtBrake - state.brakeAng) * Math.min(1.0, dt * 10.0);

  updateLabels();

  const canvas = gl.canvas;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.floor(canvas.clientWidth * dpr);
  const h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) {{ canvas.width = w; canvas.height = h; }}
  gl.viewport(0, 0, w, h);
  gl.clearColor(0.055, 0.082, 0.145, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

  const eye = [
    cam.target[0] + cam.dist * Math.cos(cam.pitch) * Math.sin(cam.yaw),
    cam.target[1] + cam.dist * Math.sin(cam.pitch),
    cam.target[2] + cam.dist * Math.cos(cam.pitch) * Math.cos(cam.yaw),
  ];
  const proj = m4Persp(42 * RAD, w / Math.max(1, h), 10, 14000);
  const view = m4LookAt(eye, cam.target, [0, 1, 0]);
  gl.uniformMatrix4fv(prog.uProj, false, proj);
  gl.uniformMatrix4fv(prog.uView, false, view);

  const T = computeTransforms();
  const stride = 9 * 4;
  for (const b of drawBuckets) {{
    if (!groupVisible[b.groupName]) continue;
    if (hideBlades && b.isBlade) continue;
    const mat = T[b.key] || T["static"];
    gl.uniformMatrix4fv(prog.uModel, false, mat);
    gl.bindBuffer(gl.ARRAY_BUFFER, b.buf);
    gl.vertexAttribPointer(prog.aPos,  3, gl.FLOAT, false, stride, 0);
    gl.vertexAttribPointer(prog.aNorm, 3, gl.FLOAT, false, stride, 12);
    gl.vertexAttribPointer(prog.aCol,  3, gl.FLOAT, false, stride, 24);
    gl.drawArrays(gl.TRIANGLES, 0, b.count);
  }}
  requestAnimationFrame(render);
}}

// ==================== BOOT ====================
window.addEventListener("DOMContentLoaded", () => {{
  initGL();
  buildGroupToggles();
  buildBuckets();
  updateLabels();
  requestAnimationFrame(render);
}});
</script>
</body>
</html>
"""


def main() -> None:
    raw = json.loads(Path(INTERACTIVE_JSON).read_text(encoding="utf-8"))
    comp = compact_model(raw)
    html = build_html(comp)

    os.makedirs(os.path.dirname(OUT_REPO_HTML), exist_ok=True)
    Path(OUT_REPO_HTML).write_text(html, encoding="utf-8")
    os.makedirs(ARTIFACT_DIR, exist_ok=True)
    Path(OUT_ARTIFACT_HTML).write_text(html, encoding="utf-8")
    print(f"Wrote AW609 WebGL1 Kinematic Lab ({len(html):,} bytes):")
    print(f"  Repo     : {OUT_REPO_HTML}")
    print(f"  Artifact : {OUT_ARTIFACT_HTML}")


if __name__ == "__main__":
    main()
