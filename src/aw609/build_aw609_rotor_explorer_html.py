"""
Generate the Standalone Real-Mesh WebGL1 3D Kinematic Explorer for the 100% Real Leonardo AW609
Hollow-Mast + Top-Collective-Head Rotor Head:
  - 2x Stationary CaDA Micro Motors JV5043 (opposite sides of PRGB: Front Collective + Rear Skewed 68.2 deg Cyclic)
  - Front Stationary 92693 -> Bottom Green Collective Rocker (Fig. 4 ITFV) -> Twin Vertical Drag Links -> Central White Pushrod (50451)
  - Hollow PRGB Output (99009/99010 28T driven by 20T 32269) -> Hollow Rotating Mast (2x 3708) -> Hollow Hex Trunnion (R=60)
  - Fixed-Height 60T Tilting Swashplate (18939/18938, NEVER translates vertically!)
  - Top Collective Head (99009/99010 + R=60 Spider) -> 3x Green 32316 Mixing Bellcranks (1:2 ratio) -> 3x Black 6610 Pitch Links + 3x Red 32293 Cyclic Rods!
"""

from __future__ import annotations

import base64
import gzip
import json
import os

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
IN_BUNDLE = os.path.join(_REPO_ROOT, "aw609", "m1_mechanics_bench", "full_rotor_head", "aw609_full_head_kinematics_and_meshes.json")
OUT_REPO = os.path.join(_REPO_ROOT, "aw609", "m1_mechanics_bench", "full_rotor_head", "aw609_rotor_head_3d_explorer.html")
OUT_ART = (
    "/home/antigravity/.gemini/jetski/brain/v1/default/jetski_remote_agents_3p_devbox/"
    "9935d10f-6bc6-43f7-8767-adbe2a7af1ee/aw609_rotor_head_3d_explorer.html"
)

LEGO_PALETTE = {
    0:   [32, 36, 43],      # Black
    1:   [22, 98, 198],     # Blue
    2:   [24, 148, 72],     # Green
    4:   [216, 36, 36],     # Red
    14:  [247, 204, 34],    # Yellow
    15:  [242, 245, 250],   # White
    25:  [246, 122, 24],    # Orange
    71:  [170, 176, 184],   # LBG
    72:  [98, 106, 118],    # DBG
}


def build_explorer_html(bundle_path: str) -> str:
    raw = open(bundle_path, "rb").read()
    meta = json.loads(raw)["meta"]
    gz_b64 = base64.b64encode(gzip.compress(raw, compresslevel=9)).decode("ascii")
    pal_json = json.dumps(LEGO_PALETTE, separators=(",", ":"))

    return f"""<!DOCTYPE html>
<html lang="it">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Leonardo AW609 — Explorer 3D Mast Cavo &amp; Testa Collettivo Reale (.dat WebGL1)</title>
  <script src="https://www.gstatic.com/antigravity/web/dev/tailwindcss.min.js"></script>
  <style>
    html, body {{ margin: 0; padding: 0; height: 100%; overflow: hidden; }}
    canvas {{ display: block; width: 100%; height: 100%; cursor: grab; touch-action: none; }}
    canvas:active {{ cursor: grabbing; }}
    input[type=range] {{ accent-color: var(--primary); }}
  </style>
</head>
<body class="bg-[var(--background)] text-[var(--foreground)] antialiased flex flex-col h-screen select-none">

  <!-- Top Bar -->
  <header class="bg-[var(--card)] border-b border-[var(--border)] px-4 py-2 flex flex-wrap items-center justify-between gap-2 shrink-0">
    <div class="min-w-0">
      <div class="flex flex-wrap items-center gap-2">
        <h1 class="text-sm font-bold tracking-tight">Leonardo AW609 — Mast Cavo + Testa Collettivo Superiore (100% Reale)</h1>
        <span class="text-xs font-mono px-2 py-0.5 rounded bg-[var(--secondary)] text-[var(--secondary-foreground)] border border-[var(--border)]">
          {meta['part_count']} pz · {meta['unique_parts']} mesh .dat reali ({meta['unique_tris']:,} tri)
        </span>
      </div>
      <p class="text-xs text-[var(--muted-foreground)] hidden sm:block">
        Swashplate 60T fisso in quota (solo ciclico) · 2× CaDA JV5043 stazionari · Bilanciere Collettivo Fig.4 + Asta 50451 in Mast Cavo → 3× Mixing Bellcrank 32316.
      </p>
    </div>
    <div class="flex flex-wrap items-center gap-1.5 text-xs">
      <button onclick="setCam('iso')"    class="px-2.5 py-1 rounded-md bg-[var(--primary)] text-[var(--primary-foreground)] hover:opacity-90 font-semibold">ISO 3/4</button>
      <button onclick="setCam('rocker')" class="px-2.5 py-1 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Zoom Bilanciere (Fig.4)</button>
      <button onclick="setCam('swash')"  class="px-2.5 py-1 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Zoom Swashplate 60T</button>
      <button onclick="setCam('top')"    class="px-2.5 py-1 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Zoom Testa Collettivo</button>
      <button onclick="setCam('rear')"   class="px-2.5 py-1 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Retro Ciclico 68.2°</button>
      <button onclick="setCam('side')"   class="px-2.5 py-1 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Laterale</button>
      <button id="btn-panel" onclick="toggleSidebar()" class="sm:hidden px-2.5 py-1 rounded-md bg-[var(--primary)] text-[var(--primary-foreground)]">Controlli</button>
    </div>
  </header>

  <!-- Main Workspace -->
  <div class="flex-1 flex min-h-0 relative overflow-hidden">
    <!-- WebGL Canvas -->
    <div class="flex-1 relative min-w-0 bg-[var(--background)]">
      <canvas id="glcanvas"></canvas>
      <!-- Loading Overlay -->
      <div id="loading" class="absolute inset-0 flex items-center justify-center bg-[var(--background)]/90 z-30">
        <div class="bg-[var(--card)] border border-[var(--border)] rounded-xl px-5 py-4 text-xs font-mono space-y-1 text-center">
          <div class="font-bold text-sm">Caricamento {meta['unique_tris']:,} triangoli reali LDraw .dat...</div>
          <div class="text-[var(--muted-foreground)]">Decompressione gzip + compilazione buffer WebGL1</div>
        </div>
      </div>
      <!-- Bottom-left live kinematic HUD -->
      <div class="hidden sm:block absolute bottom-3 left-3 bg-[var(--card)]/90 backdrop-blur border border-[var(--border)] rounded-lg px-3 py-2 text-xs font-mono space-y-1 pointer-events-none max-w-[390px]">
        <div class="flex justify-between gap-4">
          <span class="text-[var(--muted-foreground)]">92693 Collettivo (Fronte):</span>
          <strong id="hud-la-coll">140.0 LDU (0.00g) ✓</strong>
        </div>
        <div class="flex justify-between gap-4">
          <span class="text-[var(--muted-foreground)]">Bilanciere Verde / Asta ΔY:</span>
          <strong id="hud-rocker">0.0° / 0.0 LDU</strong>
        </div>
        <div class="flex justify-between gap-4">
          <span class="text-[var(--muted-foreground)]">92693 Ciclico (68.2° Retro):</span>
          <strong id="hud-la-cyc">140.0 LDU (0.00g) ✓</strong>
        </div>
        <div class="flex justify-between gap-4">
          <span class="text-[var(--muted-foreground)]">Passo Pale (P0/P1/P2):</span>
          <strong id="hud-blades">0.0° / 0.0° / 0.0°</strong>
        </div>
        <div class="flex justify-between gap-4">
          <span class="text-[var(--muted-foreground)]">Chiusura 3×32293 / 6×6610:</span>
          <strong id="hud-err">0.0000 mm</strong>
        </div>
      </div>
      <div id="hud-mobile" class="sm:hidden absolute bottom-2 left-2 right-2 bg-[var(--card)]/85 backdrop-blur border border-[var(--border)] rounded-md px-2.5 py-1 text-xs font-mono flex items-center justify-between gap-2 pointer-events-none">
        <span id="hud-m-blades">Pale: 0° / 0° / 0°</span>
        <span id="hud-m-err" class="text-[var(--muted-foreground)]">err 0.00mm</span>
      </div>
    </div>

    <!-- Right Controls Sidebar -->
    <aside id="sidebar" class="w-80 shrink-0 bg-[var(--card)] border-l border-[var(--border)] p-4 overflow-y-auto space-y-4 hidden sm:block">
      <!-- Flight Presets -->
      <div class="space-y-1.5">
        <div class="text-xs font-bold uppercase tracking-wider text-[var(--muted-foreground)]">Preset Cinematici</div>
        <div class="grid grid-cols-2 gap-1.5 text-xs">
          <button onclick="applyPreset(0,0,0,0,false)"    class="px-2 py-1.5 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Neutro (0°)</button>
          <button onclick="applyPreset(15,0,0,0,false)"   class="px-2 py-1.5 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Collettivo +15°</button>
          <button onclick="applyPreset(-15,0,0,0,false)"  class="px-2 py-1.5 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Collettivo −15°</button>
          <button onclick="applyPreset(0,8,0,0,true)"     class="px-2 py-1.5 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Ciclico +8° Spin</button>
          <button onclick="applyPreset(12,6,6,0,true)"    class="px-2 py-1.5 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Hover Combinato</button>
          <button onclick="applyPreset(12,6,6,-5,true)"   class="px-2 py-1.5 rounded-md bg-[var(--content)] border border-[var(--border)] hover:opacity-80">Manovra 5D</button>
        </div>
      </div>

      <!-- 5 DOF Sliders -->
      <div class="space-y-3 pt-2 border-t border-[var(--border)]">
        <div class="flex items-center justify-between">
          <span class="text-xs font-bold uppercase tracking-wider text-[var(--muted-foreground)]">Comandi 5 DOF</span>
          <button id="btn-spin" onclick="toggleSpin()" class="px-2.5 py-1 text-xs font-semibold rounded-md bg-[var(--primary)] text-[var(--primary-foreground)]">▶ Ruota Rotore</button>
        </div>

        <div class="space-y-1 text-xs">
          <div class="flex justify-between font-mono">
            <label for="sl-coll" class="font-semibold">1. Collettivo (Asta Centrale)</label>
            <span id="val-coll" class="font-bold">0.0°</span>
          </div>
          <input id="sl-coll" type="range" min="-15" max="15" step="0.5" value="0" class="w-full" />
        </div>

        <div class="space-y-1 text-xs">
          <div class="flex justify-between font-mono">
            <label for="sl-cyc" class="font-semibold">2. Ciclico (Swashplate 60T)</label>
            <span id="val-cyc" class="font-bold">0.0°</span>
          </div>
          <input id="sl-cyc" type="range" min="-8" max="8" step="0.2" value="0" class="w-full" />
        </div>

        <div class="space-y-1 text-xs">
          <div class="flex justify-between font-mono">
            <label for="sl-fp" class="font-semibold">3. Flappeggio Beccheggio</label>
            <span id="val-fp" class="font-bold">0.0°</span>
          </div>
          <input id="sl-fp" type="range" min="-8" max="8" step="0.2" value="0" class="w-full" />
        </div>

        <div class="space-y-1 text-xs">
          <div class="flex justify-between font-mono">
            <label for="sl-fr" class="font-semibold">4. Flappeggio Rollio</label>
            <span id="val-fr" class="font-bold">0.0°</span>
          </div>
          <input id="sl-fr" type="range" min="-8" max="8" step="0.2" value="0" class="w-full" />
        </div>

        <div class="space-y-1 text-xs">
          <div class="flex justify-between font-mono">
            <label for="sl-az" class="font-semibold">5. Azimuth Mast Cavo</label>
            <span id="val-az" class="font-bold">0°</span>
          </div>
          <input id="sl-az" type="range" min="0" max="360" step="1" value="0" class="w-full" />
        </div>
      </div>

      <!-- Visibility Layers -->
      <div class="space-y-2 pt-2 border-t border-[var(--border)] text-xs">
        <div class="font-bold uppercase tracking-wider text-[var(--muted-foreground)]">Visibilità Sottogruppi</div>
        <div id="layer-toggles" class="space-y-1.5"></div>
      </div>

      <!-- Kinematic Chain Summary -->
      <div class="space-y-1.5 pt-2 border-t border-[var(--border)] text-xs text-[var(--muted-foreground)]">
        <div class="font-bold uppercase tracking-wider">Cinematismo 100% Reale AW609</div>
        <ul class="space-y-1 list-disc pl-4">
          <li><strong>Collettivo (Fronte PRGB):</strong> CaDA `JV5043` stazionario → `92693` → Bilanciere Verde `32524` (Fig. 4) → Asta Bianca `50451` dentro il Mast Cavo → Cuscinetto `99009/99010` + Spider `R=60` in cima allo Yoke!</li>
          <li><strong>Ciclico (Retro PRGB 68.2°):</strong> CaDA `JV5043` stazionario → `92693` → Swashplate `60T` (`18939/18938`) <strong>fisso in quota</strong> (`±8°` solo inclinazione!).</li>
          <li><strong>Mixing Superiore (1:2):</strong> 3× Bilancieri Verdi `32316` sommano Ciclico (`3× 32293`) + Collettivo (Spider) e comandano i Pitch Horns tramite 3× `6610`.</li>
          <li><strong>Mast Cavo &amp; Gimbal:</strong> `20T` → `99010` (`28T`) → 2× alberi `3708` (`R=20`) → Trunnion `R=60` → 3× Biscottini `6610` → Yoke `R=100`.</li>
        </ul>
      </div>
    </aside>
  </div>

<script>
const PALETTE = {pal_json};
const GZ_B64 = "{gz_b64}";

// ============================================================================
// Linear Algebra Helpers (3x3 row-major & 4x4 column-major, Y-up)
// ============================================================================
const DEG = Math.PI / 180;
function add3(a,b){{ return [a[0]+b[0], a[1]+b[1], a[2]+b[2]]; }}
function sub3(a,b){{ return [a[0]-b[0], a[1]-b[1], a[2]-b[2]]; }}
function mulS3(a,s){{ return [a[0]*s, a[1]*s, a[2]*s]; }}
function dot3(a,b){{ return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }}
function cross3(a,b){{ return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]; }}
function norm3(a){{ const l = Math.hypot(a[0],a[1],a[2]) || 1; return [a[0]/l, a[1]/l, a[2]/l]; }}
function len3(a){{ return Math.hypot(a[0],a[1],a[2]); }}

function mat3Mul(A, B){{
  return [
    A[0]*B[0]+A[1]*B[3]+A[2]*B[6], A[0]*B[1]+A[1]*B[4]+A[2]*B[7], A[0]*B[2]+A[1]*B[5]+A[2]*B[8],
    A[3]*B[0]+A[4]*B[3]+A[5]*B[6], A[3]*B[1]+A[4]*B[4]+A[5]*B[7], A[3]*B[2]+A[4]*B[5]+A[5]*B[8],
    A[6]*B[0]+A[7]*B[3]+A[8]*B[6], A[6]*B[1]+A[7]*B[4]+A[8]*B[7], A[6]*B[2]+A[7]*B[5]+A[8]*B[8],
  ];
}}
function mat3Vec(A, v){{ return [A[0]*v[0]+A[1]*v[1]+A[2]*v[2], A[3]*v[0]+A[4]*v[1]+A[5]*v[2], A[6]*v[0]+A[7]*v[1]+A[8]*v[2]]; }}
function rotX(deg){{ const r=deg*DEG, c=Math.cos(r), s=Math.sin(r); return [1,0,0, 0,c,-s, 0,s,c]; }}
function rotY(deg){{ const r=deg*DEG, c=Math.cos(r), s=Math.sin(r); return [c,0,s, 0,1,0, -s,0,c]; }}
function rotZ(deg){{ const r=deg*DEG, c=Math.cos(r), s=Math.sin(r); return [c,-s,0, s,c,0, 0,0,1]; }}
function rotAxis(u, rad){{
  const [x,y,z] = norm3(u), c=Math.cos(rad), s=Math.sin(rad), t=1-c;
  return [t*x*x+c, t*x*y-s*z, t*x*z+s*y, t*x*y+s*z, t*y*y+c, t*y*z-s*x, t*x*z-s*y, t*y*z+s*x, t*z*z+c];
}}
function fromRT(R, t){{
  return new Float32Array([R[0],R[3],R[6],0, R[1],R[4],R[7],0, R[2],R[5],R[8],0, t[0],t[1],t[2],1]);
}}
function mat4Trans(tx, ty, tz){{ return fromRT([1,0,0, 0,1,0, 0,0,1], [tx, ty, tz]); }}
function mat4Mul(A, B){{
  const out = new Float32Array(16);
  for(let col=0; col<4; col++){{
    for(let row=0; row<4; row++){{
      out[col*4+row] = A[0*4+row]*B[col*4+0] + A[1*4+row]*B[col*4+1] + A[2*4+row]*B[col*4+2] + A[3*4+row]*B[col*4+3];
    }}
  }}
  return out;
}}
function rigidAround(R, t, piv){{
  const rp = mat3Vec(R, piv);
  return fromRT(R, [piv[0]+t[0]-rp[0], piv[1]+t[1]-rp[1], piv[2]+t[2]-rp[2]]);
}}
function ldrawToYupMat4(r9, t3){{
  const R = [r9[0],-r9[1],r9[2], -r9[3],r9[4],-r9[5], r9[6],-r9[7],r9[8]];
  return fromRT(R, [t3[0], -t3[1], t3[2]]);
}}
function orientLD(lx, ly, lz){{
  const ex=norm3(lx), ey=norm3(ly), ez=norm3(lz);
  return [ex[0],ey[0],ez[0], ex[1],ey[1],ez[1], ex[2],ey[2],ez[2]];
}}
function linkMatYup(p1_up, p2_up, hint_ld){{
  const ez = norm3([p2_up[0]-p1_up[0], -(p2_up[1]-p1_up[1]), p2_up[2]-p1_up[2]]);
  let h = hint_ld;
  if(Math.abs(dot3(ez, h)) > 0.95) h = [1, 0, 0];
  const ex = norm3(cross3(h, ez));
  const ey = norm3(cross3(ez, ex));
  return ldrawToYupMat4(orientLD(ex, ey, ez), [p1_up[0], -p1_up[1], p1_up[2]]);
}}
function act92693MatYup(p_trun_up, p_eye_up, screwDeg){{
  const u_up = norm3(sub3(p_eye_up, p_trun_up));
  const ez = [u_up[0], -u_up[1], u_up[2]];
  let ex = [1, 0, 0];
  const ey = norm3(cross3(ez, ex));
  ex = cross3(ey, ez);
  const r_ld = orientLD(ex, ey, ez);
  const r_bev = orientLD([-ex[0], -ex[1], -ex[2]], ey, [-ez[0], -ez[1], -ez[2]]);
  const p_bev = sub3(p_trun_up, mulS3(u_up, 10.0));
  const m_body = ldrawToYupMat4(r_ld, [p_trun_up[0], -p_trun_up[1], p_trun_up[2]]);
  const m_bev0 = ldrawToYupMat4(r_bev, [p_bev[0], -p_bev[1], p_bev[2]]);
  let m_drive = m_body, m_bev = m_bev0;
  if(screwDeg && Math.abs(screwDeg) > 1e-9){{
    const M_scr = rigidAround(rotAxis(u_up, screwDeg * DEG), [0,0,0], p_trun_up);
    m_drive = mat4Mul(M_scr, m_body);
    m_bev   = mat4Mul(M_scr, m_bev0);
  }}
  return {{
    m_body,
    m_drive,
    m_pist: ldrawToYupMat4(r_ld, [p_eye_up[0], -p_eye_up[1], p_eye_up[2]]),
    m_bev,
    L: len3(sub3(p_eye_up, p_trun_up)),
  }};
}}
function dragBeamMatYup(sx, p_re, p_rc){{
  const pA = [sx, p_re[1], p_re[2]];
  const pB = [sx, p_rc[1], p_rc[2]];
  const mid_ld = [sx, -0.5*(pA[1]+pB[1]), 0.5*(pA[2]+pB[2])];
  const u = norm3(sub3(pB, pA));
  const ez_ld = [u[0], -u[1], u[2]];
  const ey_ld = [1, 0, 0];
  const ex_ld = cross3(ey_ld, ez_ld);
  return ldrawToYupMat4(orientLD(ex_ld, ey_ld, ez_ld), mid_ld);
}}

// ============================================================================
// Exact 5-DOF Hollow-Mast + Top-Collective-Head Kinematic Solver (0.0000 mm!)
// ============================================================================
function solveCollectiveRocker(coll_dy, D){{
  const y_rod = D.Y_ROD_BOT_0 + coll_dy;
  const err = (b) => {{
    const ye = D.Y_ROCKER + D.L_COLL_ARM * Math.sin(b);
    const ze = -60.0 + D.L_COLL_ARM * Math.cos(b);
    return Math.hypot(y_rod - ye, 0.0 - ze) - D.L_DRAG_LINK;
  }};
  let lo = -26*DEG, hi = +26*DEG, flo = err(lo);
  for(let i=0; i<56; i++){{
    const mid = 0.5*(lo+hi);
    if(err(mid)*flo <= 0) hi = mid; else {{ lo = mid; flo = err(mid); }}
  }}
  const b = 0.5*(lo+hi);
  const p_rod_end = [0, D.Y_ROCKER + D.L_COLL_ARM*Math.sin(b), -60.0 + D.L_COLL_ARM*Math.cos(b)];
  const p_act_end = [0, D.Y_ROCKER - D.L_COLL_ARM*Math.sin(b), -60.0 - D.L_COLL_ARM*Math.cos(b)];
  const p_rod_clev = [0, y_rod, 0];
  return {{
    beta_deg: b / DEG,
    p_rod_end, p_act_end, p_rod_clev,
    err_mm: Math.abs(len3(sub3(p_rod_clev, p_rod_end)) - D.L_DRAG_LINK) * 0.4,
  }};
}}

function solveHollowGimbal(fp_deg, fr_deg, D){{
  const R_tilt = mat3Mul(rotZ(fr_deg), rotX(fp_deg));
  const pT = [], pY0 = [];
  for(let k=0; k<3; k++){{
    const phi_t = (k*120 + 90 - D.DELTA_PHI_DEG)*DEG;
    const phi_y = (k*120 + 90)*DEG;
    pT.push([D.R_TRUN*Math.cos(phi_t), 0, D.R_TRUN*Math.sin(phi_t)]);
    pY0.push([D.R_YOKE*Math.cos(phi_y), 0, D.R_YOKE*Math.sin(phi_y)]);
  }}
  let yaw = 0, dx = 0, dz = 0;
  const residual = (yw, x, z) => {{
    const R = mat3Mul(R_tilt, rotY(yw/DEG));
    const res = [0,0,0];
    for(let k=0; k<3; k++){{
      const q = add3(mat3Vec(R, pY0[k]), [x, 0, z]);
      res[k] = len3(sub3(q, pT[k])) - D.L_DB;
    }}
    return res;
  }};
  for(let it=0; it<12; it++){{
    const f0 = residual(yaw, dx, dz);
    if(Math.max(Math.abs(f0[0]), Math.abs(f0[1]), Math.abs(f0[2])) < 1e-9) break;
    const eps = 1e-5;
    const fy = residual(yaw+eps, dx, dz), fx = residual(yaw, dx+eps, dz), fz = residual(yaw, dx, dz+eps);
    const J = [
      (fy[0]-f0[0])/eps, (fx[0]-f0[0])/eps, (fz[0]-f0[0])/eps,
      (fy[1]-f0[1])/eps, (fx[1]-f0[1])/eps, (fz[1]-f0[1])/eps,
      (fy[2]-f0[2])/eps, (fx[2]-f0[2])/eps, (fz[2]-f0[2])/eps,
    ];
    const det = (a,b,c,d,e,f,g,h,i) => a*(e*i-f*h)-b*(d*i-f*g)+c*(d*h-e*g);
    const D0 = det(...J);
    if(Math.abs(D0) < 1e-12) break;
    const b0=-f0[0], b1=-f0[1], b2=-f0[2];
    yaw += det(b0,J[1],J[2], b1,J[4],J[5], b2,J[7],J[8]) / D0;
    dx  += det(J[0],b0,J[2], J[3],b1,J[5], J[6],b2,J[8]) / D0;
    dz  += det(J[0],J[1],b0, J[3],J[4],b1, J[6],J[7],b2) / D0;
  }}
  const R_loc = mat3Mul(R_tilt, rotY(yaw/DEG));
  const t_loc = [dx, 0, dz];
  const links = [];
  let maxErr = 0;
  for(let k=0; k<3; k++){{
    const q = add3(mat3Vec(R_loc, pY0[k]), t_loc);
    maxErr = Math.max(maxErr, Math.abs(len3(sub3(q, pT[k])) - D.L_DB)*0.4);
    links.push({{ p_trun_rel: pT[k], p_yoke_rel: q }});
  }}
  return {{ R_loc, t_loc, links, maxErr }};
}}

function computeKinematicMatrices(){{
  const D = BUNDLE.meta.datums;
  const coll_dy = Math.max(-18.0, Math.min(18.0, (STATE.coll / 15.0) * 18.0));
  const rock = solveCollectiveRocker(coll_dy, D);
  const R_sw_tilt = rotX(STATE.cyc);
  const R_azim = rotY(STATE.az);
  const R_sw_rot = mat3Mul(R_sw_tilt, R_azim);
  const t_coll = [0, coll_dy, 0];

  // 1) Front Stationary Collective Actuator 92693 + CaDA JV5043 shaft spin
  const laCollLen = len3(sub3(rock.p_act_end, D.P_CLEV_COLL));
  const collScrewDeg = (laCollLen - 140.0) * 72.0;
  const laColl = act92693MatYup(D.P_CLEV_COLL, rock.p_act_end, +collScrewDeg);

  // 2) Rear Stationary Longitudinal Cyclic Actuator 92693 (Fixed-Height 60T Swashplate!)
  const p_cyc_eye = add3(D.PIVOT_SW, mat3Vec(R_sw_tilt, sub3(D.P_CYC_EYE_REST, D.PIVOT_SW)));
  const laCycLen = len3(sub3(p_cyc_eye, D.P_CLEV_CYC));
  const cycScrewDeg = (laCycLen - 140.0) * 72.0;
  const laCyc = act92693MatYup(D.P_CLEV_CYC, p_cyc_eye, +cycScrewDeg);

  // 3) Hollow Mast, Gimballed Yoke & Top Collective Spider
  const I4 = mat4Trans(0,0,0);
  const pivot_db = [0, D.Y_DB, 0];
  const piv_spider = [0, D.Y_SPIDER_0, 0];
  const gim = solveHollowGimbal(STATE.fp, STATE.fr, D);
  const R_yoke = mat3Mul(R_azim, gim.R_loc);
  const t_yoke = mat3Vec(R_azim, gim.t_loc);
  const M_yoke = rigidAround(R_yoke, t_yoke, pivot_db);
  const M_spider = rigidAround(R_azim, t_coll, piv_spider);

  const grpM = {{
    "stand": I4,
    "prgb_pinion": rigidAround(rotY(-(28.0 / 20.0) * STATE.az), [0,0,0], [0, 140, 60]),
    "coll_mot_shaft": rigidAround(rotY(+collScrewDeg), [0,0,0], [-70, 205, -120]),
    "coll_drv_shaft": rigidAround(rotX(-collScrewDeg), [0,0,0], [-35, 180, -120]),
    "cyc_mot_shaft":  rigidAround(rotY(+cycScrewDeg),  [0,0,0], [-70, 185, +100]),
    "cyc_drv_shaft":  rigidAround(rotX(-cycScrewDeg),  [0,0,0], [-15, 160, +100]),
    "coll_rocker":    rigidAround(rotX(-rock.beta_deg), [0,0,0], D.P_ROCKER_PIV),
    "coll_pushrod":   mat4Trans(0, coll_dy, 0),
    "swash_nonrot":   rigidAround(R_sw_tilt, [0,0,0], D.PIVOT_SW),
    "swash_rot":      rigidAround(R_sw_rot,  [0,0,0], D.PIVOT_SW),
    "hollow_mast":    rigidAround(R_azim,    [0,0,0], pivot_db),
    "yoke":           M_yoke,
    "coll_spider":    M_spider,
  }};
  const directM = {{
    "coll_drag_link_l": dragBeamMatYup(-40.0, rock.p_rod_end, rock.p_rod_clev),
    "coll_drag_link_r": dragBeamMatYup(+40.0, rock.p_rod_end, rock.p_rod_clev),
    "coll_la_body":   laColl.m_body,
    "coll_la_drive":  laColl.m_drive,
    "coll_la_bev":    laColl.m_bev,
    "coll_la_piston": laColl.m_pist,
    "cyc_la_body":    laCyc.m_body,
    "cyc_la_drive":   laCyc.m_drive,
    "cyc_la_bev":     laCyc.m_bev,
    "cyc_la_piston":  laCyc.m_pist,
  }};

  for(let k=0; k<3; k++){{
    const lk = gim.links[k];
    const pT_w = add3(pivot_db, mat3Vec(R_azim, lk.p_trun_rel));
    const pY_w = add3(pivot_db, mat3Vec(R_azim, lk.p_yoke_rel));
    directM[`dogbone_6610_${{k}}`] = linkMatYup(pT_w, pY_w, [0, 1, 0]);
  }}

  // 4) 3x Green Mixing Bellcranks (32316) + 3x Red Cyclic Rods (32293) + 3x Black Pitch Links (6610) + 3x Blades!
  const pitches = [0, 0, 0];
  let maxErr = Math.max(rock.err_mm, gim.maxErr);

  for(let k=0; k<3; k++){{
    const ang = (k*120 + 90)*DEG;
    const bx = Math.cos(ang), bz = Math.sin(ang);
    const tx = bz, tz = -bx;

    const p_sw_rest = [D.R_BALL_RAD*bx + D.T_CYC_TAN*tx, D.Y_SW_BALL, D.R_BALL_RAD*bz + D.T_CYC_TAN*tz];
    const p_sw_k = add3(D.PIVOT_SW, mat3Vec(R_sw_rot, sub3(p_sw_rest, D.PIVOT_SW)));

    const p_hinge_0 = [100.0*bx, D.Y_SPIDER_0, 100.0*bz];
    const p_hinge_w = add3(add3(piv_spider, t_coll), mat3Vec(R_azim, sub3(p_hinge_0, piv_spider)));
    const u_hinge_w = mat3Vec(R_azim, [bx, 0, bz]);
    const p_mid_sp = add3(add3(piv_spider, t_coll), mat3Vec(R_azim, sub3([D.R_BALL_RAD*bx + D.T_HORN_TAN*tx, D.Y_SPIDER_0, D.R_BALL_RAD*bz + D.T_HORN_TAN*tz], piv_spider)));
    const p_tip_sp = add3(add3(piv_spider, t_coll), mat3Vec(R_azim, sub3([D.R_BALL_RAD*bx + D.T_CYC_TAN*tx,  D.Y_SPIDER_0, D.R_BALL_RAD*bz + D.T_CYC_TAN*tz],  piv_spider)));

    // Bisection for Green Mixing Bellcrank angle alpha_k (32293 cyclic rod = 160 LDU)
    const cycErr = (al) => len3(sub3(add3(p_hinge_w, mat3Vec(rotAxis(u_hinge_w, al), sub3(p_tip_sp, p_hinge_w))), p_sw_k)) - D.L_CYC_ROD;
    let loA = -45*DEG, hiA = +45*DEG, fLoA = cycErr(loA);
    for(let i=0; i<48; i++){{
      const mid = 0.5*(loA+hiA);
      if(cycErr(mid)*fLoA <= 0) hiA = mid; else {{ loA = mid; fLoA = cycErr(mid); }}
    }}
    const alpha_k = 0.5*(loA+hiA);
    const R_mix_k = rotAxis(u_hinge_w, alpha_k);
    const p_tip_fin = add3(p_hinge_w, mat3Vec(R_mix_k, sub3(p_tip_sp, p_hinge_w)));
    const p_mid_fin = add3(p_hinge_w, mat3Vec(R_mix_k, sub3(p_mid_sp, p_hinge_w)));
    maxErr = Math.max(maxErr, Math.abs(len3(sub3(p_tip_fin, p_sw_k)) - D.L_CYC_ROD)*0.4);

    grpM[`mix_lever_${{k}}`] = mat4Mul(rigidAround(R_mix_k, [0,0,0], p_hinge_w), M_spider);
    directM[`cyclic_rod_32293_${{k}}`] = linkMatYup(p_sw_k, p_tip_fin, [bx, 0, bz]);

    // Bisection for Blade Feathering Pitch theta_k (6610 black pitch link = 60 LDU)
    const p_h0_rest = [D.R_BALL_RAD*bx + D.T_HORN_TAN*tx, D.Y_YOKE, D.R_BALL_RAD*bz + D.T_HORN_TAN*tz];
    const p_h_gim = add3(add3(pivot_db, t_yoke), mat3Vec(R_yoke, sub3(p_h0_rest, pivot_db)));
    const p_ax_piv = add3(add3(pivot_db, t_yoke), mat3Vec(R_yoke, sub3([D.R_HORN_AX*bx, D.Y_YOKE, D.R_HORN_AX*bz], pivot_db)));
    const u_bld = mat3Vec(R_yoke, [bx, 0, bz]);

    const plkErr = (th) => len3(sub3(add3(p_ax_piv, mat3Vec(rotAxis(u_bld, th), sub3(p_h_gim, p_ax_piv))), p_mid_fin)) - D.L_PITCH_LINK;
    let loT = -68*DEG, hiT = +68*DEG, fLoT = plkErr(loT);
    for(let i=0; i<48; i++){{
      const mid = 0.5*(loT+hiT);
      if(plkErr(mid)*fLoT <= 0) hiT = mid; else {{ loT = mid; fLoT = plkErr(mid); }}
    }}
    const theta_k = 0.5*(loT+hiT);
    pitches[k] = theta_k / DEG;
    const R_feath = rotAxis(u_bld, theta_k);
    const p_h_fin = add3(p_ax_piv, mat3Vec(R_feath, sub3(p_h_gim, p_ax_piv)));
    maxErr = Math.max(maxErr, Math.abs(len3(sub3(p_h_fin, p_mid_fin)) - D.L_PITCH_LINK)*0.4);

    grpM[`blade_${{k}}`] = mat4Mul(rigidAround(R_feath, [0,0,0], p_ax_piv), M_yoke);
    directM[`pitch_link_6610_${{k}}`] = linkMatYup(p_mid_fin, p_h_fin, [bx, 0, bz]);
  }}

  if(typeof document !== "undefined" && document.getElementById("hud-la-coll")){{
    const cT = collScrewDeg/360.0, yT = cycScrewDeg/360.0;
    document.getElementById("hud-la-coll").textContent = `${{laCollLen.toFixed(1)}} LDU (${{cT>=0?"+":""}}${{cT.toFixed(2)}}g) ${{laCollLen>=120 && laCollLen<=180 ? "✓" : "⚠"}}`;
    document.getElementById("hud-rocker").textContent  = `${{rock.beta_deg>=0?"+":""}}${{rock.beta_deg.toFixed(1)}}° / ${{coll_dy>=0?"+":""}}${{coll_dy.toFixed(1)}} LDU`;
    document.getElementById("hud-la-cyc").textContent  = `${{laCycLen.toFixed(1)}} LDU (${{yT>=0?"+":""}}${{yT.toFixed(2)}}g) ${{laCycLen>=120 && laCycLen<=180 ? "✓" : "⚠"}}`;
    document.getElementById("hud-blades").textContent  = `${{pitches[0].toFixed(1)}}° / ${{pitches[1].toFixed(1)}}° / ${{pitches[2].toFixed(1)}}°`;
    document.getElementById("hud-err").textContent     = `${{maxErr.toFixed(4)}} mm`;
    document.getElementById("hud-m-blades").textContent = `Pale: ${{pitches[0].toFixed(0)}}° / ${{pitches[1].toFixed(0)}}° / ${{pitches[2].toFixed(0)}}°`;
    document.getElementById("hud-m-err").textContent    = `err ${{maxErr.toFixed(2)}}mm`;
  }}

  return {{ grpM, directM }};
}}

// ============================================================================
// WebGL1 Real-Mesh Renderer
// ============================================================================
let gl, prog, uMVP, uModel, uColor;
let BUNDLE = null;
let MESH_GL = {{}};
let INSTS = [];
const STATE = {{ coll: 0, cyc: 0, fp: 0, fr: 0, az: 0, spin: false }};
const VIS = {{
  "Stationary PRGB": true,
  "Collective Rocker": true,
  "Collective Pushrod": true,
  "Collective Actuator": true,
  "Cyclic Swashplate Non-Rot": true,
  "Cyclic Swashplate Rot": true,
  "Cyclic Actuator": true,
  "Hollow Mast & Trunnion": true,
  "Gimballed Yoke": true,
  "Dog-Bone Drive Links": true,
  "Top Collective Spider": true,
  "Mixing Bellcranks & Blades": true,
}};
const CAM = {{ yaw: 0.62, pitch: 0.34, dist: 1020, tx: 0, ty: 300, tz: 0 }};

function setCam(preset){{
  if(preset==='iso')    Object.assign(CAM, {{ yaw: 0.62, pitch: 0.34, dist: 1020, tx: 0, ty: 300, tz: 0 }});
  if(preset==='rocker') Object.assign(CAM, {{ yaw: 2.65, pitch: 0.25, dist: 520,  tx: -10, ty: 120, tz: -70 }});
  if(preset==='swash')  Object.assign(CAM, {{ yaw: 0.85, pitch: 0.32, dist: 540,  tx: 0, ty: 320, tz: 10 }});
  if(preset==='top')    Object.assign(CAM, {{ yaw: 0.55, pitch: 0.42, dist: 520,  tx: 0, ty: 505, tz: 0 }});
  if(preset==='rear')   Object.assign(CAM, {{ yaw: 0.35, pitch: 0.32, dist: 640,  tx: 10, ty: 210, tz: 90 }});
  if(preset==='side')   Object.assign(CAM, {{ yaw: Math.PI/2, pitch: 0.14, dist: 1060, tx: 0, ty: 300, tz: 0 }});
}}
function toggleSidebar(){{
  const sb = document.getElementById("sidebar");
  sb.classList.toggle("hidden"); sb.classList.toggle("absolute");
  sb.classList.toggle("right-0"); sb.classList.toggle("top-0");
  sb.classList.toggle("bottom-0"); sb.classList.toggle("z-20");
}}
function toggleSpin(){{
  STATE.spin = !STATE.spin;
  document.getElementById("btn-spin").textContent = STATE.spin ? "⏸ Pausa Rotore" : "▶ Ruota Rotore";
}}
function applyPreset(coll, cyc, fp, fr, spin){{
  STATE.coll = coll; STATE.cyc = cyc; STATE.fp = fp; STATE.fr = fr; STATE.spin = spin;
  document.getElementById("sl-coll").value = coll;
  document.getElementById("sl-cyc").value  = cyc;
  document.getElementById("sl-fp").value   = fp;
  document.getElementById("sl-fr").value   = fr;
  document.getElementById("btn-spin").textContent = spin ? "⏸ Pausa Rotore" : "▶ Ruota Rotore";
  syncLabels();
}}
function syncLabels(){{
  document.getElementById("val-coll").textContent = `${{STATE.coll >= 0 ? "+" : ""}}${{STATE.coll.toFixed(1)}}°`;
  document.getElementById("val-cyc").textContent  = `${{STATE.cyc >= 0 ? "+" : ""}}${{STATE.cyc.toFixed(1)}}°`;
  document.getElementById("val-fp").textContent   = `${{STATE.fp >= 0 ? "+" : ""}}${{STATE.fp.toFixed(1)}}°`;
  document.getElementById("val-fr").textContent   = `${{STATE.fr >= 0 ? "+" : ""}}${{STATE.fr.toFixed(1)}}°`;
  document.getElementById("val-az").textContent   = `${{Math.round(STATE.az)}}°`;
}}

function buildMeshGL(meshObj){{
  const vs = meshObj.v, idxs = meshObj.i, nTris = idxs.length / 3;
  const pos = new Float32Array(nTris * 9), nrm = new Float32Array(nTris * 9);
  for(let t=0; t<nTris; t++){{
    const i0=idxs[3*t]*3, i1=idxs[3*t+1]*3, i2=idxs[3*t+2]*3;
    const ax=vs[i0], ay=-vs[i0+1], az=vs[i0+2];
    const bx=vs[i1], by=-vs[i1+1], bz=vs[i1+2];
    const cx=vs[i2], cy=-vs[i2+1], cz=vs[i2+2];
    const e1x=bx-ax, e1y=by-ay, e1z=bz-az, e2x=cx-ax, e2y=cy-ay, e2z=cz-az;
    let nx=e1y*e2z-e1z*e2y, ny=e1z*e2x-e1x*e2z, nz=e1x*e2y-e1y*e2x;
    const nl = Math.hypot(nx,ny,nz) || 1; nx/=nl; ny/=nl; nz/=nl;
    const o = t*9;
    pos[o]=ax; pos[o+1]=ay; pos[o+2]=az; pos[o+3]=bx; pos[o+4]=by; pos[o+5]=bz; pos[o+6]=cx; pos[o+7]=cy; pos[o+8]=cz;
    nrm[o]=nx; nrm[o+1]=ny; nrm[o+2]=nz; nrm[o+3]=nx; nrm[o+4]=ny; nrm[o+5]=nz; nrm[o+6]=nx; nrm[o+7]=ny; nrm[o+8]=nz;
  }}
  const pBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, pBuf); gl.bufferData(gl.ARRAY_BUFFER, pos, gl.STATIC_DRAW);
  const nBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, nBuf); gl.bufferData(gl.ARRAY_BUFFER, nrm, gl.STATIC_DRAW);
  return {{ pBuf, nBuf, count: nTris * 3 }};
}}
function perspective(fov, asp, near, far){{
  const f = 1 / Math.tan(fov/2), nf = 1 / (near - far);
  return new Float32Array([f/asp,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}}
function lookAt(eye, tgt, up){{
  const z = norm3(sub3(eye, tgt)), x = norm3(cross3(up, z)), y = cross3(z, x);
  return new Float32Array([x[0],y[0],z[0],0, x[1],y[1],z[1],0, x[2],y[2],z[2],0, -dot3(x,eye),-dot3(y,eye),-dot3(z,eye),1]);
}}

function initGL(){{
  const cv = document.getElementById("glcanvas");
  gl = cv.getContext("webgl", {{ antialias: true, alpha: false }});
  const vsSrc = `
    attribute vec3 aPos; attribute vec3 aNrm;
    uniform mat4 uMVP; uniform mat4 uModel;
    varying vec3 vNrm;
    void main() {{ gl_Position = uMVP * vec4(aPos, 1.0); vNrm = mat3(uModel) * aNrm; }}
  `;
  const fsSrc = `
    precision mediump float; uniform vec3 uColor; varying vec3 vNrm;
    void main() {{
      vec3 n = normalize(vNrm); if (!gl_FrontFacing) n = -n;
      vec3 l1 = normalize(vec3(0.55, 0.80, 0.50)), l2 = normalize(vec3(-0.65, 0.35, -0.55));
      float d1 = max(dot(n, l1), 0.0), d2 = max(dot(n, l2), 0.0);
      vec3 col = uColor * (0.24 + 0.62*d1 + 0.24*d2) + vec3(0.14)*pow(d1, 14.0);
      gl_FragColor = vec4(min(col, vec3(1.0)), 1.0);
    }}
  `;
  const sh = (type, src) => {{ const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); return s; }};
  prog = gl.createProgram(); gl.attachShader(prog, sh(gl.VERTEX_SHADER, vsSrc)); gl.attachShader(prog, sh(gl.FRAGMENT_SHADER, fsSrc));
  gl.linkProgram(prog); gl.useProgram(prog);
  uMVP = gl.getUniformLocation(prog, "uMVP"); uModel = gl.getUniformLocation(prog, "uModel"); uColor = gl.getUniformLocation(prog, "uColor");
  gl.enable(gl.DEPTH_TEST);
}}

function drawFrame(){{
  if(!BUNDLE) return;
  if(STATE.spin){{
    STATE.az = (STATE.az + 1.4) % 360;
    document.getElementById("sl-az").value = Math.round(STATE.az);
    document.getElementById("val-az").textContent = `${{Math.round(STATE.az)}}°`;
  }}
  const cv = document.getElementById("glcanvas");
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.max(1, Math.floor(cv.clientWidth * dpr)), h = Math.max(1, Math.floor(cv.clientHeight * dpr));
  if(cv.width !== w || cv.height !== h){{ cv.width = w; cv.height = h; }}
  gl.viewport(0, 0, w, h);

  const isLight = document.documentElement.classList.contains("light");
  if(isLight) gl.clearColor(0.95, 0.96, 0.98, 1.0); else gl.clearColor(0.06, 0.08, 0.13, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

  const eye = [
    CAM.tx + CAM.dist * Math.cos(CAM.pitch) * Math.sin(CAM.yaw),
    CAM.ty + CAM.dist * Math.sin(CAM.pitch),
    CAM.tz + CAM.dist * Math.cos(CAM.pitch) * Math.cos(CAM.yaw),
  ];
  const asp = w / h, fovDeg = asp < 1.0 ? Math.min(56, 36 / Math.max(0.64, asp)) : 36;
  const VP = mat4Mul(perspective(fovDeg * DEG, asp, 10, 6000), lookAt(eye, [CAM.tx, CAM.ty, CAM.tz], [0, 1, 0]));

  const {{ grpM, directM }} = computeKinematicMatrices();
  const aPos = gl.getAttribLocation(prog, "aPos"), aNrm = gl.getAttribLocation(prog, "aNrm");
  gl.enableVertexAttribArray(aPos); gl.enableVertexAttribArray(aNrm);

  let lastDat = null;
  for(let i=0; i<INSTS.length; i++){{
    const ins = INSTS[i];
    if(!VIS[ins.sec]) continue;
    const M = directM[ins.grp] ? directM[ins.grp] : mat4Mul(grpM[ins.grp], ins.mRest);
    if(ins.dat !== lastDat){{
      const mg = MESH_GL[ins.dat];
      gl.bindBuffer(gl.ARRAY_BUFFER, mg.pBuf); gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, mg.nBuf); gl.vertexAttribPointer(aNrm, 3, gl.FLOAT, false, 0, 0);
      lastDat = ins.dat;
    }}
    const rgb = PALETTE[ins.col] || [160, 165, 175];
    gl.uniform3f(uColor, rgb[0]/255, rgb[1]/255, rgb[2]/255);
    gl.uniformMatrix4fv(uModel, false, M);
    gl.uniformMatrix4fv(uMVP, false, mat4Mul(VP, M));
    gl.drawArrays(gl.TRIANGLES, 0, MESH_GL[ins.dat].count);
  }}
  requestAnimationFrame(drawFrame);
}}

async function boot(){{
  initGL();
  const bin = Uint8Array.from(atob(GZ_B64), c => c.charCodeAt(0));
  const ds = new DecompressionStream("gzip");
  BUNDLE = await new Response(new Blob([bin]).stream().pipeThrough(ds)).json();

  for(const [dat, m] of Object.entries(BUNDLE.meshes)) MESH_GL[dat] = buildMeshGL(m);
  INSTS = BUNDLE.instances.map(p => ({{ ...p, mRest: ldrawToYupMat4(p.r, p.t) }})).sort((a, b) => a.dat.localeCompare(b.dat));

  const lt = document.getElementById("layer-toggles");
  Object.keys(VIS).forEach(sec => {{
    const lbl = document.createElement("label");
    lbl.className = "flex items-center gap-2 cursor-pointer";
    lbl.innerHTML = `<input type="checkbox" checked class="accent-[var(--primary)]" /><span>${{sec}}</span>`;
    lbl.querySelector("input").onchange = e => {{ VIS[sec] = e.target.checked; }};
    lt.appendChild(lbl);
  }});

  const bind = (id, key) => {{ document.getElementById(id).oninput = e => {{ STATE[key] = parseFloat(e.target.value); syncLabels(); }}; }};
  bind("sl-coll", "coll"); bind("sl-cyc", "cyc"); bind("sl-fp", "fp"); bind("sl-fr", "fr"); bind("sl-az", "az");
  syncLabels();

  const cv = document.getElementById("glcanvas");
  let drag = null;
  cv.addEventListener("contextmenu", e => e.preventDefault());
  cv.addEventListener("pointerdown", e => {{
    cv.setPointerCapture(e.pointerId);
    drag = {{ x: e.clientX, y: e.clientY, mode: (e.button===2 || e.shiftKey) ? "pan" : "rot" }};
  }});
  cv.addEventListener("pointermove", e => {{
    if(!drag) return;
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    drag.x = e.clientX; drag.y = e.clientY;
    if(drag.mode === "rot"){{
      CAM.yaw -= dx * 0.008;
      CAM.pitch = Math.max(-1.45, Math.min(1.45, CAM.pitch + dy * 0.008));
    }} else {{
      const s = CAM.dist * 0.0014;
      CAM.tx -= Math.cos(CAM.yaw) * dx * s;
      CAM.tz += Math.sin(CAM.yaw) * dx * s;
      CAM.ty += dy * s;
    }}
  }});
  cv.addEventListener("pointerup", () => {{ drag = null; }});
  cv.addEventListener("wheel", e => {{
    e.preventDefault();
    CAM.dist = Math.max(200, Math.min(2400, CAM.dist * (1 + e.deltaY * 0.001)));
  }}, {{ passive: false }});

  document.getElementById("loading").style.display = "none";
  requestAnimationFrame(drawFrame);
}}
boot();
</script>
</body>
</html>
"""


def main() -> None:
    html = build_explorer_html(IN_BUNDLE)
    for p in (OUT_REPO, OUT_ART):
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, "w", encoding="utf-8") as f:
            f.write(html)
        print(f"Wrote Hollow-Mast 3D Explorer HTML ({len(html)//1024} KB): {p}")


if __name__ == "__main__":
    main()
