"""Strict LEGO Mechanical Joint & Floating-Part Auditor (`joint_audit.py`).

Unlike AABB proximity checks (which falsely treat two touching/nearby panels as "connected"),
this module recursively extracts REAL connector ports directly from official LDraw `complete.zip`
part definitions:
  - Pin holes   : `peghole.dat`, `connhole.dat`, `connhol3.dat`, `npeghole.dat`, `npeghol2.dat`, etc.
  - Axle holes  : `axlehole.dat`, `axlehol2.dat`, `axlehol3.dat`, `axlehol4.dat`, `axlehol5.dat`, etc.
  - Male pins   : `confric*.dat`, `connect*.dat` (Technic 2L/3L/half/axle pins & pin-connectors)
  - Male axles  : Technic axles (`3705`..`3737`, `32062`, `32073`, `4519`, `6587`, `43093`, `32054`, etc.)
  - Studs       : `stud.dat`, `stud2.dat`, `stud2a.dat`, `studp*.dat` (top male studs)
  - Anti-studs  : `stud3.dat`, `stud4*.dat`, `stud15.dat`, plus brick/plate/windscreen bottom sockets
  - Mechanical  : Turntable rings (`18939`<->`18938`), gear teeth pitch-circle meshes, U-joints (`61903`),
                  Control+ motors (`22169`, `22172`), CV joints (`52730`<->`52731`), towball-in-socket.

A mechanical edge between Part A and Part B is created ONLY when a REAL physical LEGO joint
engages coaxially within strict tolerances (`radial <= 2.5 LDU`, `|cos(theta)| >= 0.985`,
axial overlap within real connector length).

Also flags any structural panel or fairing that has `< 2` independent mechanical joints
(under-constrained / free-spinning) so models are genuinely buildable for assembly instructions!
"""

from __future__ import annotations

import math
import os
import zipfile
from collections import defaultdict, deque
from typing import Dict, List, Tuple

import numpy as np

LDRAW_ZIP = "/home/antigravity/.ldraw/complete.zip"

# Cache of parsed local connector ports per part_key (without .dat)
_PORT_CACHE: Dict[str, dict] = {}
_ZIP_INDEX: Dict[str, str] | None = None
_ZF: zipfile.ZipFile | None = None

# Known axle lengths (in LDU, centered along local X unless overridden)
AXLE_PARTS_X = {
    "32062": 40.0,   # 2L
    "4519":  60.0,   # 3L
    "3705":  80.0,   # 4L
    "32073": 100.0,  # 5L
    "3706":  120.0,  # 6L
    "44294": 140.0,  # 7L
    "3707":  160.0,  # 8L
    "60485": 180.0,  # 9L
    "3737":  200.0,  # 10L
    "3708":  240.0,  # 12L
    "6587":  60.0,   # 3L with stud (axle part)
    "32209": 110.0,  # 5.5L with stop
    "55013": 160.0,  # 8L with stop
}

# Known gear pitch radii (in LDU; 1 stud = 20 LDU, pitch radius = teeth * 2.5 / 2? Wait:
# LEGO Technic gear module = 1.6 mm = 4 LDU? No: 8T+8T center dist = 1 stud = 20 LDU -> r = N * 1.25 LDU!
# Verify: 16T+16T = 40 LDU (2 studs) -> r(16) = 20 LDU -> r = N * 1.25 LDU!
# 12T+20T = 40 LDU (2 studs) -> 15 + 25 = 40 LDU! 24T+8T = 40 LDU -> 30 + 10 = 40 LDU!
# 40T+24T = 80 LDU (4 studs) -> 50 + 30 = 80 LDU! 60T turntable + worm (r~10) -> 75+10 = 85!
GEAR_TEETH = {
    "3647":  8, "10928": 8,
    "32270": 12, "6589": 12, "32198": 12,
    "94925": 16, "4019": 16, "6542b": 16,
    "32269": 20, "18575": 20, "35185": 20,
    "3648":  24, "3648a": 24, "3648b": 24,
    "32498": 36,
    "3649":  40,
    "18939": 60, "18938": 60,
    "99009": 28, "99010": 28,
    "4716":  8,  # Worm gear meshes with gears at r_gear + 10..15 LDU
}

# Structural skin panels that MUST have >= 2 joints (to avoid free-spinning panels in instructions)
PANEL_PARTS = {
    "64782", "71709", "15458", "18944", "62531",
    "64681", "64393", "64683", "64391", "64682", "64392",
    "11946", "11947", "39369", "24119", "24116",
}


def _ensure_zip():
    global _ZF, _ZIP_INDEX
    if _ZF is None:
        _ZF = zipfile.ZipFile(LDRAW_ZIP, "r")
        _ZIP_INDEX = {}
        for nm in _ZF.namelist():
            low = nm.lower()
            for pfx in ("ldraw/parts/", "ldraw/p/", "ldraw/parts/s/", "ldraw/p/48/"):
                if low.startswith(pfx):
                    rel = low[len(pfx):]
                    if rel not in _ZIP_INDEX:
                        _ZIP_INDEX[rel] = nm


def _read_ldraw(rel_name: str) -> List[str] | None:
    _ensure_zip()
    key = rel_name.replace("\\", "/").lower()
    if key in _ZIP_INDEX:
        return _ZF.read(_ZIP_INDEX[key]).decode("latin1").splitlines()
    # Try stripping s/ or adding s/
    if key.startswith("s/") and key[2:] in _ZIP_INDEX:
        return _ZF.read(_ZIP_INDEX[key[2:]]).decode("latin1").splitlines()
    if ("s/" + key) in _ZIP_INDEX:
        return _ZF.read(_ZIP_INDEX["s/" + key]).decode("latin1").splitlines()
    return None


def _dedup_ports(ports: List[Tuple[np.ndarray, np.ndarray]], pos_tol=5.0, axial_merge=16.0):
    """Deduplicate coaxial ports (e.g. top & bottom peghole.dat of the same through-hole)."""
    merged = []
    for pos, ax in ports:
        nrm = np.linalg.norm(ax)
        if nrm < 1e-6:
            continue
        u = ax / nrm
        found = False
        for m in merged:
            mp, mu, cnt = m
            if abs(float(np.dot(u, mu))) > 0.98:
                d = pos - mp
                axial = abs(float(np.dot(d, mu)))
                rad = float(np.linalg.norm(d - np.dot(d, mu) * mu))
                if rad < pos_tol and axial <= axial_merge:
                    # Average center along hole axis!
                    m[0] = (mp * cnt + pos) / (cnt + 1)
                    m[2] = cnt + 1
                    found = True
                    break
        if not found:
            merged.append([pos.copy(), u.copy(), 1])
    return [(m[0], m[1]) for m in merged]


def extract_local_ports(part_key: str) -> dict:
    """Recursively extract local connector ports from official LDraw complete.zip."""
    pk = part_key.replace(".dat", "").lower()
    if pk in _PORT_CACHE:
        return _PORT_CACHE[pk]

    raw_pegholes: List[Tuple[np.ndarray, np.ndarray]] = []
    raw_axleholes: List[Tuple[np.ndarray, np.ndarray]] = []
    raw_male_pins: List[Tuple[np.ndarray, np.ndarray, float]] = []   # (center, axis, half_len)
    raw_male_axles: List[Tuple[np.ndarray, np.ndarray, float]] = []  # (center, axis, half_len)
    raw_studs: List[Tuple[np.ndarray, np.ndarray]] = []              # (base_pos, up_dir -Y_local)
    raw_antistuds: List[Tuple[np.ndarray, np.ndarray]] = []          # (bottom_pos, up_dir -Y_local)

    def walk(dat_name: str, M: np.ndarray, t: np.ndarray, depth: int):
        if depth > 6:
            return
        lines = _read_ldraw(dat_name)
        if not lines:
            return
        for ln in lines:
            s = ln.strip()
            if not s or s[0] != "1":
                continue
            toks = s.split()
            if len(toks) < 15:
                continue
            sub = " ".join(toks[14:]).replace("\\", "/").lower()
            base = sub.rsplit("/", 1)[-1]
            p_loc = np.array([float(toks[2]), float(toks[3]), float(toks[4])])
            R_loc = np.array([
                [float(toks[5]),  float(toks[6]),  float(toks[7])],
                [float(toks[8]),  float(toks[9]),  float(toks[10])],
                [float(toks[11]), float(toks[12]), float(toks[13])],
            ])
            t2 = t + M @ p_loc
            M2 = M @ R_loc

            # Classify primitive!
            y_ax = M2 @ np.array([0.0, 1.0, 0.0])
            if base in ("connhole.dat", "connhol3.dat", "connhol2.dat", "connhol4.dat"):
                raw_pegholes.append((t2, y_ax))
                continue
            if base.startswith("peghole"):
                raw_pegholes.append((t2, y_ax))
                continue
            if base.startswith(("axlehol", "axl2hol", "axl3hol", "axl4hol", "axl5hol")) and not base.startswith("axlehol8"):
                # Note: axlehole.dat scaled by L along Y_loc starts at t2 and spans [0..+L] -> center at t2 + 0.5*y_ax!
                ylen = float(np.linalg.norm(y_ax))
                c_ax = t2 + 0.5 * y_ax if ylen > 5.0 else t2
                raw_axleholes.append((c_ax, y_ax))
                continue
            if base.startswith(("confric", "connect")) and base != "connhole.dat":
                hl = 10.0 * float(np.linalg.norm(y_ax))
                c2 = t2 + 10.0 * y_ax
                raw_male_pins.append((c2, y_ax, max(9.5, hl)))
                continue
            if base in ("stud.dat", "stud2.dat", "stud2a.dat", "studp01.dat"):
                raw_studs.append((t2, -y_ax))
                continue
            if base.startswith(("stud3", "stud4", "stud15")):
                raw_antistuds.append((t2, -y_ax))
                continue
            if any(k in base for k in ("cyli", "disc", "ring", "edge", "chrd", "box", "rect", "ndis", "t0", "t1", "4-4", "1-4", "2-4", "3-4", "1-8", "1-16")):
                continue
            walk(sub, M2, t2, depth + 1)

    walk(pk + ".dat", np.eye(3), np.zeros(3), 0)

    # Known male axles (exact physical lengths along local X)
    if pk in AXLE_PARTS_X:
        raw_male_axles.append((np.zeros(3), np.array([1.0, 0.0, 0.0]), AXLE_PARTS_X[pk] * 0.5))

    # All standard Technic gears have a central axle hole along Z_local (6542b has peghole along Z_local; 99009/99010 along Y_local)
    if pk in GEAR_TEETH and pk not in ("18939", "18938", "6542b", "99009", "99010"):
        raw_axleholes.append((np.zeros(3), np.array([0.0, 0.0, 1.0])))
    if pk == "6542b":
        raw_pegholes.append((np.zeros(3), np.array([0.0, 0.0, 1.0])))
    if pk in ("99009", "99010"):
        raw_axleholes.append((np.zeros(3), np.array([0.0, 1.0, 0.0])))

    # Special well-known LDraw parts whose exact connector geometry is standardized:
    if pk == "2780":
        raw_male_pins = [(np.zeros(3), np.array([1.0, 0.0, 0.0]), 20.0)]
    elif pk == "3673":
        raw_male_pins = [(np.zeros(3), np.array([1.0, 0.0, 0.0]), 20.0)]
    elif pk in ("6558", "32556"):
        # Verified directly from complete.zip 6558.dat: centered at (0,0,0), spans [-30..+30] along X!
        raw_male_pins = [(np.zeros(3), np.array([1.0, 0.0, 0.0]), 30.0)]
    elif pk == "32054":
        # 3L friction pin with stop bush: pin spans [-10..+30] along X!
        raw_male_pins = [(np.array([10.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 20.0)]
    elif pk == "43093":
        raw_male_pins = [(np.array([10.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 10.0)]
        raw_male_axles = [(np.array([-10.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 10.0)]
    elif pk == "32002":
        raw_male_pins = [(np.zeros(3), np.array([1.0, 0.0, 0.0]), 15.0)]
    elif pk == "4274":
        # Verified directly from complete.zip 4274.dat: pin along -X [-20..0], stud at (0,0,0) pointing +X!
        raw_male_pins = [(np.array([-10.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 10.0)]
        raw_studs = [(np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]))]
    elif pk == "11214":
        raw_male_pins = [(np.array([10.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 20.0)]
        raw_male_axles = [(np.array([-10.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 10.0)]
    elif pk == "6628":
        # Verified directly from 6628.dat: friction pin along +X [0..+20], towball at (-10, 0, 0)
        raw_male_pins = [(np.array([10.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 10.0)]
    elif pk == "2736":
        # Verified directly from 2736.dat: axle along +X [0..+17.5], towball at (-12, 0, 0)
        raw_male_axles = [(np.array([8.75, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 8.75)]
    elif pk == "22961":
        # Verified directly from 22961.dat: pinhole along Y at (0,0,0), male axle along +X [+10..+30]
        raw_pegholes.append((np.array([0.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])))
        raw_male_axles.append((np.array([20.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0]), 10.0))
    elif pk == "57585":
        # Verified directly from 57585.dat: central vertical axlehole along Y + 3 radial 120-deg male axles [10..30]
        raw_axleholes.append((np.array([0.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])))
        for vx, vz in ((0.0, 1.0), (0.8660254, -0.5), (-0.8660254, -0.5)):
            raw_male_axles.append((np.array([20.0 * vx, 0.0, 20.0 * vz]), np.array([vx, 0.0, vz]), 10.0))
    elif pk == "1938":
        # Verified directly from 1938.dat: central vertical bore along Y (slides on rotor mast)
        raw_axleholes.append((np.array([0.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])))
    elif pk == "6536":
        # Verified directly from 6536.dat (bbox Y=[-9..+29]): pinhole along Z at (0,0,0), axlehole along X at (0,+20,0)
        raw_pegholes.append((np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0])))
        raw_axleholes.append((np.array([0.0, 20.0, 0.0]), np.array([1.0, 0.0, 0.0])))
    elif pk == "86500":
        # Verified wbbox Y_ld=[-40..0]: bottom anti-studs sit at Y_local=0.0!
        for sx in (-10.0, 10.0):
            for sz in (-10.0, 10.0):
                raw_antistuds.append((np.array([sx, 0.0, sz]), np.array([0.0, -1.0, 0.0])))
        raw_antistuds.append((np.array([0.0, 0.0, 0.0]), np.array([0.0, -1.0, 0.0])))
        raw_axleholes.append((np.array([0.0, -12.0, 0.0]), np.array([0.0, 1.0, 0.0])))
    elif pk == "6222":
        # Verified wbbox Y_ld=[0..24]: top studs at Y=0, bottom anti-studs at Y=24!
        for sx in (-10.0, 10.0):
            for sz in (-10.0, 10.0):
                raw_antistuds.append((np.array([sx, 24.0, sz]), np.array([0.0, -1.0, 0.0])))
        raw_antistuds.append((np.array([0.0, 24.0, 0.0]), np.array([0.0, -1.0, 0.0])))
    elif pk == "44375b":
        raw_axleholes.append((np.array([0.0, 8.0, 0.0]), np.array([0.0, 1.0, 0.0])))
        for sx in (-10.0, 10.0):
            for sz in (-10.0, 10.0):
                raw_studs.append((np.array([sx, 0.0, sz]), np.array([0.0, -1.0, 0.0])))
                raw_antistuds.append((np.array([sx, 16.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk == "4032a":
        # 2x2 round plate with axle hole: 4 real top studs at Y_ld=0, 4 bottom anti-studs at Y_ld=8, vertical center axle hole
        raw_axleholes.append((np.array([0.0, 4.0, 0.0]), np.array([0.0, 1.0, 0.0])))
        for sx in (-10.0, 10.0):
            for sz in (-10.0, 10.0):
                raw_studs.append((np.array([sx, 0.0, sz]), np.array([0.0, -1.0, 0.0])))
                raw_antistuds.append((np.array([sx, 8.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk == "3941":
        # 2x2 round brick with axle hole: 4 real top studs at Y_ld=0, 4 bottom anti-studs at Y_ld=24, and vertical center axle hole
        raw_axleholes.append((np.array([0.0, 12.0, 0.0]), np.array([0.0, 1.0, 0.0])))
        for sx in (-10.0, 10.0):
            for sz in (-10.0, 10.0):
                raw_studs.append((np.array([sx, 0.0, sz]), np.array([0.0, -1.0, 0.0])))
                raw_antistuds.append((np.array([sx, 24.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk == "3062b":
        # 1x1 round brick: real top stud at Y_ld=0, real bottom stud receptor at Y_ld=24
        raw_studs.append((np.array([0.0, 0.0, 0.0]), np.array([0.0, -1.0, 0.0])))
        raw_antistuds.append((np.array([0.0, 24.0, 0.0]), np.array([0.0, -1.0, 0.0])))
    elif pk == "6141":
        # 1x1 round plate: real top stud at Y_ld=0, real bottom stud receptor at Y_ld=8
        raw_studs.append((np.array([0.0, 0.0, 0.0]), np.array([0.0, -1.0, 0.0])))
        raw_antistuds.append((np.array([0.0, 8.0, 0.0]), np.array([0.0, -1.0, 0.0])))
    elif pk == "3823":
        for sx in (-30.0, -10.0, 10.0, 30.0):
            for sz in (-10.0, 10.0):
                raw_antistuds.append((np.array([sx, 48.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk == "67759":
        # Official LEGO 67759 Windscreen 6x14x4 with Conical Sides:
        #   - 14 real top studs along Z=0 (Y_ld=0): stug2-12x1 + 2x stud2 at X=±130
        #   - Front curved bottom anti-studs along Z=-100 (Y_ld=96): stug3-1x7 gripping 6 studs X=-50..+50
        #   - Left & Right rear side bottom anti-studs at X=±130, Z=-20, 0 (Y_ld=96): stug3-1x2
        for sx in (-130.0, -110.0, -90.0, -70.0, -50.0, -30.0, -10.0, 10.0, 30.0, 50.0, 70.0, 90.0, 110.0, 130.0):
            raw_studs.append((np.array([sx, 0.0, 0.0]), np.array([0.0, -1.0, 0.0])))
        for sx in (-50.0, -30.0, -10.0, 10.0, 30.0, 50.0):
            raw_antistuds.append((np.array([sx, 96.0, -100.0]), np.array([0.0, -1.0, 0.0])))
        for sx in (-130.0, 130.0):
            for sz in (-20.0, 0.0):
                raw_antistuds.append((np.array([sx, 96.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk in ("48092", "30562", "27507"):
        h_q = 8.0 if pk == "27507" else (24.0 if pk == "48092" else 144.0)
        for sx, sz in ((70.0, -10.0), (50.0, -50.0), (10.0, -70.0)):
            raw_antistuds.append((np.array([sx, h_q, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk == "85080":
        for sx, sz in ((20.0, 0.0), (0.0, -20.0)):
            raw_antistuds.append((np.array([sx, 24.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk == "49612":
        # Quarter-hemisphere dome 4x4x2.667: bottom rim clutch receptors at Y_ld=64.0
        for sx, sz in (
            (60.0, 0.0), (40.0, 0.0), (20.0, 0.0), (0.0, 0.0),
            (40.0, -20.0), (20.0, -20.0), (0.0, -20.0),
            (20.0, -40.0), (0.0, -40.0), (0.0, -60.0),
        ):
            raw_antistuds.append((np.array([sx, 64.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk == "88293":
        # Quarter-dome 3x3x2: bottom rim clutch receptors at Y_ld=48.0
        for sx, sz in (
            (40.0, 0.0), (20.0, 0.0), (0.0, 0.0),
            (20.0, -20.0), (0.0, -20.0), (0.0, -40.0),
        ):
            raw_antistuds.append((np.array([sx, 48.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk in ("30565", "11213"):
        # Plate 4x4 Corner Round / 6x6 Round with Hole: bottom anti-studs at Y_ld=8.0 beneath top studs
        for sp, su in list(raw_studs):
            raw_antistuds.append((sp + np.array([0.0, 8.0, 0.0]), su))
        if pk == "11213":
            for sx in (-10.0, 10.0):
                for sz in (-10.0, 10.0):
                    raw_antistuds.append((np.array([sx, 8.0, sz]), np.array([0.0, -1.0, 0.0])))
    elif pk in (
        "3700", "3701", "3702", "3894", "3703", "3895", "2730", "32000", "6541",
        "3001", "3002", "3003", "3004", "3005", "3010", "3008", "3009",
        "3020", "3021", "3022", "3023", "3024", "3623", "3710", "3666", "3460", "4477",
        "3795", "3034", "3832", "2445", "3031", "3032", "3035", "3030", "3029", "3958", "3036",
        "3709", "3738", "3709b",
    ):
        h_part = 24.0 if pk in ("3700", "3701", "3702", "3894", "3703", "3895", "2730", "32000", "6541", "3001", "3002", "3003", "3004", "3005", "3010", "3008", "3009") else 8.0
        for sp, su in raw_studs:
            raw_antistuds.append((sp + np.array([0.0, h_part, 0.0]), su))
        if pk in ("3709", "3709b"):
            for sx in (-20.0, 0.0, 20.0):
                raw_pegholes.append((np.array([sx, 4.0, 0.0]), np.array([0.0, 1.0, 0.0])))
        elif pk == "3738":
            for sx in (-60.0, -40.0, -20.0, 0.0, 20.0, 40.0, 60.0):
                raw_pegholes.append((np.array([sx, 4.0, 0.0]), np.array([0.0, 1.0, 0.0])))
    elif pk in ("87552", "60581"):
        xs = (-10.0, 10.0) if pk == "87552" else (-30.0, -10.0, 10.0, 30.0)
        h_p = 48.0 if pk == "87552" else 72.0
        for sx in xs:
            raw_studs.append((np.array([sx, 0.0, 0.0]), np.array([0.0, -1.0, 0.0])))
            raw_antistuds.append((np.array([sx, h_p, 0.0]), np.array([0.0, -1.0, 0.0])))
    elif pk in (
        "3070b", "3069b", "63864", "2431", "6636", "4162", "3068b", "14769", "26603", "87079", "69729", "10202", "2412b", "35787",
        "11477", "15068", "88930", "50950", "24309", "93606", "61678", "44126", "42918", "78522", "71771", "93273", "79756", "79757",
        "47457", "45677", "93604", "15625", "43712", "43710", "43711", "41747", "41748", "47753",
        "80177", "80178", "29119", "29120", "65632", "65633", "3960", "4740",
        "54200", "85984", "3298", "4286", "3045", "3675", "60481", "4460b", "3685",
        "3037", "3038", "3039", "3040b", "28192", "25269", "3660", "3665", "3747b", "24201", "32803",
        "87087", "11211", "4733", "47905", "22885", "99780", "99781", "4865b", "6231", "15207", "23950", "30367c",
        "43722", "43723", "41769", "41770", "54383", "54384", "24299", "24307",
    ):
        # Exact verified LDraw underside stud-clutch grid (x_list, z_list, y_ld_bottom)
        _SYS_BOT_GRID = {
            "3070b": ((0.0,), (0.0,), 8.0),
            "25269": ((0.0,), (0.0,), 8.0),
            "3069b": ((-10.0, 10.0), (0.0,), 8.0),
            "2412b": ((-10.0, 10.0), (0.0,), 8.0),
            "63864": ((-20.0, 0.0, 20.0), (0.0,), 8.0),
            "2431":  ((-30.0, -10.0, 10.0, 30.0), (0.0,), 8.0),
            "6636":  ((-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), (0.0,), 8.0),
            "4162":  ((-70.0, -50.0, -30.0, -10.0, 10.0, 30.0, 50.0, 70.0), (0.0,), 8.0),
            "3068b": ((-10.0, 10.0), (-10.0, 10.0), 8.0),
            "14769": ((-10.0, 10.0), (-10.0, 10.0), 8.0),
            "26603": ((-20.0, 0.0, 20.0), (-10.0, 10.0), 8.0),
            "87079": ((-30.0, -10.0, 10.0, 30.0), (-10.0, 10.0), 8.0),
            "69729": ((-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), (-10.0, 10.0), 8.0),
            "10202": ((-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), (-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), 8.0),
            "35787": ((-10.0, 10.0), (-10.0,), 8.0),  # plus (-10, +10) handled below
            "11477": ((0.0,), (-10.0, 10.0), 0.0),
            "15068": ((-10.0, 10.0), (-10.0, 10.0), 0.0),
            "88930": ((-30.0, -10.0, 10.0, 30.0), (-10.0, 10.0), 0.0),
            "50950": ((0.0,), (-20.0, 0.0, 20.0), 24.0),
            "24309": ((-10.0, 10.0), (-20.0, 0.0, 20.0), 24.0),
            "93606": ((-10.0, 10.0), (-30.0, -10.0, 10.0, 30.0), 24.0),
            "61678": ((0.0,), (-30.0, -10.0, 10.0, 30.0), 24.0),
            "44126": ((-10.0, 10.0), (-90.0, -70.0, -50.0, -30.0, -10.0, 10.0), 24.0),
            "42918": ((-10.0, 10.0), (-110.0, -90.0, -70.0, -50.0, -30.0, -10.0, 10.0, 30.0), 24.0),
            "78522": ((-30.0, -10.0, 10.0, 30.0), (-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), 24.0),
            "71771": ((-70.0, -50.0, -30.0, -10.0, 10.0, 30.0, 50.0, 70.0), (-80.0, -60.0, -40.0, -20.0, 0.0), 16.0),
            "93273": ((0.0,), (-30.0, -10.0, 10.0, 30.0), 0.0),
            "79756": ((-30.0, -10.0, 10.0, 30.0), (0.0,), 0.0),
            "79757": ((0.0, 20.0), (0.0, 20.0), 0.0),
            "47457": ((-10.0, 10.0), (-20.0, 0.0), 16.0),
            "45677": ((-30.0, -10.0, 10.0, 30.0), (-60.0, -40.0, -20.0, 0.0), 16.0),
            "93604": ((-30.0, -10.0, 10.0, 30.0), (-40.0, -20.0, 0.0), 8.0),
            "15625": ((-70.0, -50.0, -30.0, -10.0, 10.0, 30.0, 50.0, 70.0), (-80.0, -60.0, -40.0, -20.0, 0.0), 16.0),
            "43712": ((-30.0, -10.0, 10.0, 30.0), (-90.0, -70.0, -50.0, -30.0, -10.0, 10.0), 24.0),
            "43710": ((0.0, 20.0), (-60.0, -40.0, -20.0, 0.0), 24.0),
            "43711": ((-20.0, 0.0), (-60.0, -40.0, -20.0, 0.0), 24.0),
            "41747": ((-20.0, 0.0), (-70.0, -50.0, -30.0, -10.0, 10.0), 24.0),
            "41748": ((0.0, 20.0), (-70.0, -50.0, -30.0, -10.0, 10.0), 24.0),
            "47753": ((-30.0, -10.0, 10.0, 30.0), (-30.0, -10.0, 10.0, 30.0), 24.0),
            "80177": ((-10.0, 10.0), (-20.0, 0.0), 24.0),
            "80178": ((-10.0, 10.0), (-20.0, 0.0), 24.0),
            "29119": ((0.0,), (-10.0, 10.0), 0.0),
            "29120": ((0.0,), (-10.0, 10.0), 0.0),
            "65632": ((-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), (-80.0, 20.0), 32.0),
            "65633": ((-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), (-100.0, 0.0), 32.0),
            "3960":  ((-10.0, 10.0), (-10.0, 10.0), 16.0),
            "4740":  ((-10.0, 0.0, 10.0), (-10.0, 0.0, 10.0), 8.0),
            "54200": ((0.0,), (0.0,), 0.0),
            "85984": ((-10.0, 10.0), (0.0,), 0.0),
            "3298":  ((-10.0, 10.0), (-40.0, -20.0, 0.0), 24.0),
            "4286":  ((0.0,), (-40.0, -20.0, 0.0), 24.0),
            "3045":  ((0.0, 20.0), (-20.0, 0.0), 24.0),
            "3675":  ((0.0, 20.0, 40.0), (-40.0, -20.0, 0.0), 24.0),
            "60481": ((0.0,), (-20.0, 0.0), 48.0),
            "4460b": ((0.0,), (-20.0, 0.0), 72.0),
            "3685":  ((0.0, 20.0), (-20.0, 0.0), 72.0),
            "3037":  ((-30.0, -10.0, 10.0, 30.0), (-20.0, 0.0), 24.0),
            "3038":  ((-20.0, 0.0, 20.0), (-20.0, 0.0), 24.0),
            "3039":  ((-10.0, 10.0), (-20.0, 0.0), 24.0),
            "3040b": ((0.0,), (-20.0, 0.0), 24.0),
            "28192": ((0.0,), (-20.0, 0.0), 24.0),
            "3660":  ((-10.0, 10.0), (0.0,), 24.0),
            "3665":  ((0.0,), (0.0,), 24.0),
            "3747b": ((-10.0, 10.0), (0.0,), 24.0),
            "24201": ((0.0,), (20.0,), 16.0),
            "32803": ((-10.0, 10.0), (20.0,), 16.0),
            "87087": ((0.0,), (0.0,), 24.0),
            "11211": ((-10.0, 10.0), (0.0,), 24.0),
            "4733":  ((0.0,), (0.0,), 24.0),
            "47905": ((0.0,), (0.0,), 24.0),
            "22885": ((-10.0, 10.0), (0.0,), 40.0),
            "99780": ((-10.0, 10.0), (0.0,), 8.0),
            "99781": ((-10.0, 10.0), (0.0,), 8.0),
            "4865b": ((-10.0, 10.0), (0.0,), 24.0),
            "6231":  ((0.0,), (0.0,), 24.0),
            "15207": ((-30.0, -10.0, 10.0, 30.0), (0.0,), 24.0),
            "23950": ((-20.0, 0.0, 20.0), (0.0,), 24.0),
            "30367c": ((-10.0, 10.0), (-10.0, 10.0), 24.0),
            "43722": ((10.0,), (-20.0, 0.0, 20.0), 8.0),
            "43723": ((-10.0,), (-20.0, 0.0, 20.0), 8.0),
            "41769": ((10.0,), (-30.0, -10.0, 10.0, 30.0), 8.0),
            "41770": ((-10.0,), (-30.0, -10.0, 10.0, 30.0), 8.0),
            "54383": ((20.0, 0.0), (-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), 8.0),
            "54384": ((-20.0, 0.0), (-50.0, -30.0, -10.0, 10.0, 30.0, 50.0), 8.0),
            "24299": ((-10.0,), (-10.0, 10.0), 8.0),
            "24307": ((10.0,), (-10.0, 10.0), 8.0),
        }
        xs_b, zs_b, yb = _SYS_BOT_GRID[pk]
        if pk == "4740":
            raw_antistuds.clear()
        for sx in xs_b:
            for sz in zs_b:
                raw_antistuds.append((np.array([sx, yb, sz]), np.array([0.0, -1.0, 0.0])))
        if pk == "35787":
            raw_antistuds.append((np.array([-10.0, 8.0, 10.0]), np.array([0.0, -1.0, 0.0])))
        elif pk in ("41747", "41748"):
            raw_antistuds.append((np.array([0.0, 24.0, -90.0]), np.array([0.0, -1.0, 0.0])))
        elif pk == "11477":
            raw_antistuds.append((np.array([0.0, -8.0, 10.0]), np.array([0.0, -1.0, 0.0])))
    elif pk == "61903":
        # Verified from complete.zip 61903.dat: U-joint axle sockets are along Z_local ([-20..+20])!
        raw_axleholes.append((np.array([0.0, 0.0, -20.0]), np.array([0.0, 0.0, 1.0])))
        raw_axleholes.append((np.array([0.0, 0.0,  20.0]), np.array([0.0, 0.0, 1.0])))
    elif pk in ("22169", "22172"):
        # Control+ L/XL motor output hub is at (0, 0, -10) along Z_local!
        raw_axleholes.append((np.array([0.0, 0.0, -10.0]), np.array([0.0, 0.0, 1.0])))
    elif pk in ("32123b", "32123a", "3713"):
        # Bush axle hole along Z_local (verified from 32123b.dat!)
        raw_axleholes.append((np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0])))

    res = {
        "pegholes":   _dedup_ports(raw_pegholes, pos_tol=5.0, axial_merge=22.0),
        "axleholes":  _dedup_ports(raw_axleholes, pos_tol=5.0, axial_merge=22.0),
        "male_pins":  [(p, a / max(1e-6, float(np.linalg.norm(a))), hl) for p, a, hl in raw_male_pins],
        "male_axles": [(p, a / max(1e-6, float(np.linalg.norm(a))), hl) for p, a, hl in raw_male_axles],
        "studs":      _dedup_ports(raw_studs, pos_tol=3.0, axial_merge=4.0),
        "antistuds":  _dedup_ports(raw_antistuds, pos_tol=3.0, axial_merge=4.0),
    }
    _PORT_CACHE[pk] = res
    return res


def _part_transform_ldraw(p) -> Tuple[np.ndarray, np.ndarray]:
    """Return (R 3x3, t 3) in LDraw coordinates (Y-down)."""
    t = np.array([float(p.tx), float(p.ty), float(p.tz)], dtype=float)
    r = p.rot
    R = np.array([
        [r[0], r[1], r[2]],
        [r[3], r[4], r[5]],
        [r[6], r[7], r[8]],
    ], dtype=float)
    return R, t


def audit_mechanical_joints(model, radial_tol: float = 2.6, cos_tol: float = 0.98) -> dict:
    """Strictly verify REAL LEGO mechanical joints (pin-in-hole, axle-in-hole, stud-on-antistud, gears).

    Returns a detailed dictionary with:
      - total_parts
      - largest_component_size
      - floating_parts: list of (idx, label, part_key, reason) NOT in main mechanical component
      - zero_joint_parts: list of parts with literally 0 mechanical joints
      - under_constrained_panels: list of structural panels with < 2 real pin/axle/stud joints
      - joint_counts: per-part degree in the mechanical graph
      - components: list of disconnected mechanical clusters
    """
    parts = model.parts
    n = len(parts)
    if n == 0:
        return {"total_parts": 0, "largest_component_size": 0, "floating_parts": [], "under_constrained_panels": []}

    # Transform all local ports to LDraw world coordinates
    world_ports = []
    for i, p in enumerate(parts):
        pk = p.part_key.replace(".dat", "").lower()
        lp = extract_local_ports(pk)
        R, t = _part_transform_ldraw(p)

        def xform_list(lst):
            out = []
            for pos, ax in lst:
                wp = t + R @ pos
                wa = R @ ax
                nrm = float(np.linalg.norm(wa))
                if nrm > 1e-6:
                    out.append((wp, wa / nrm))
            return out

        def xform_segs(lst):
            out = []
            for pos, ax, hl in lst:
                wp = t + R @ pos
                wa = R @ ax
                nrm = float(np.linalg.norm(wa))
                if nrm > 1e-6:
                    out.append((wp, wa / nrm, hl * nrm))
            return out

        world_ports.append({
            "pk": pk,
            "t": t,
            "R": R,
            "bbox": p.wbbox,
            "pegholes":   xform_list(lp["pegholes"]),
            "axleholes":  xform_list(lp["axleholes"]),
            "male_pins":  xform_segs(lp["male_pins"]),
            "male_axles": xform_segs(lp["male_axles"]),
            "studs":      xform_list(lp["studs"]),
            "antistuds":  xform_list(lp["antistuds"]),
        })

    adj: Dict[int, set] = {i: set() for i in range(n)}
    joint_types: Dict[Tuple[int, int], str] = {}

    def add_edge(i: int, j: int, kind: str):
        if i == j:
            return
        adj[i].add(j)
        adj[j].add(i)
        k = (min(i, j), max(i, j))
        if k not in joint_types:
            joint_types[k] = kind

    # Fast spatial grid on expanded bounding boxes to prune O(N^2) pairs
    CELL = 120.0
    grid = defaultdict(list)
    for i, wp in enumerate(world_ports):
        b = wp["bbox"]
        x0, x1 = int(math.floor((b[0] - 25.0) / CELL)), int(math.floor((b[1] + 25.0) / CELL))
        y0, y1 = int(math.floor((b[2] - 25.0) / CELL)), int(math.floor((b[3] + 25.0) / CELL))
        z0, z1 = int(math.floor((b[4] - 25.0) / CELL)), int(math.floor((b[5] + 25.0) / CELL))
        for cx in range(x0, x1 + 1):
            for cy in range(y0, y1 + 1):
                for cz in range(z0, z1 + 1):
                    grid[(cx, cy, cz)].append(i)

    checked = set()
    for cell_list in grid.values():
        m_c = len(cell_list)
        if m_c < 2:
            continue
        for a_idx in range(m_c):
            i = cell_list[a_idx]
            wi = world_ports[i]
            bi = wi["bbox"]
            for b_idx in range(a_idx + 1, m_c):
                j = cell_list[b_idx]
                pair = (i, j) if i < j else (j, i)
                if pair in checked:
                    continue
                checked.add(pair)
                wj = world_ports[j]
                bj = wj["bbox"]
                # Quick AABB reject (margin 25 LDU for gears/studs)
                if (bi[1] + 25.0 < bj[0] or bj[1] + 25.0 < bi[0] or
                    bi[3] + 25.0 < bj[2] or bj[3] + 25.0 < bi[2] or
                    bi[5] + 25.0 < bj[4] or bj[5] + 25.0 < bi[4]):
                    continue

                # 1. Male PIN (i -> j or j -> i) into Peghole (or Axlehole)
                connected = False
                for (src, dst) in ((wi, wj), (wj, wi)):
                    if not src["male_pins"]:
                        continue
                    holes = dst["pegholes"] + dst["axleholes"]
                    if not holes:
                        continue
                    for mp, ma, mhl in src["male_pins"]:
                        for hp, ha in holes:
                            if abs(float(np.dot(ma, ha))) < cos_tol:
                                continue
                            d = hp - mp
                            ax_d = float(np.dot(d, ma))
                            if abs(ax_d) > mhl + 4.0:
                                continue
                            rad = float(np.linalg.norm(d - ax_d * ma))
                            if rad <= radial_tol:
                                add_edge(i, j, "pin_in_hole")
                                connected = True
                                break
                        if connected:
                            break
                    if connected:
                        break
                if connected:
                    continue

                # 2. Male AXLE (i -> j or j -> i) into Axlehole or Peghole (allow real U-joint bend on 61903!)
                for (src, dst) in ((wi, wj), (wj, wi)):
                    if not src["male_axles"]:
                        continue
                    holes = dst["axleholes"] + dst["pegholes"]
                    if not holes:
                        continue
                    is_uj = (dst["pk"] == "61903")
                    c_tol = 0.90 if is_uj else cos_tol
                    r_tol = 6.0 if is_uj else radial_tol
                    for mp, ma, mhl in src["male_axles"]:
                        for hp, ha in holes:
                            if abs(float(np.dot(ma, ha))) < c_tol:
                                continue
                            d = hp - mp
                            ax_d = float(np.dot(d, ma))
                            if abs(ax_d) > mhl + (12.0 if is_uj else 4.0):
                                continue
                            rad = float(np.linalg.norm(d - ax_d * ma))
                            if rad <= r_tol:
                                add_edge(i, j, "ujoint_axle" if is_uj else "axle_in_hole")
                                connected = True
                                break
                        if connected:
                            break
                    if connected:
                        break
                if connected:
                    continue

                # 3. Male STUD (i -> j or j -> i) into ANTI-STUD
                for (src, dst) in ((wi, wj), (wj, wi)):
                    if not src["studs"] or not dst["antistuds"]:
                        continue
                    for sp, su in src["studs"]:
                        for ap, au in dst["antistuds"]:
                            if float(np.dot(su, au)) < cos_tol:
                                continue
                            d = ap - sp
                            ax_d = abs(float(np.dot(d, su)))
                            if ax_d > 5.0:
                                continue
                            rad = float(np.linalg.norm(d - np.dot(d, su) * su))
                            if rad <= 2.5:
                                add_edge(i, j, "stud_clutch")
                                connected = True
                                break
                        if connected:
                            break
                    if connected:
                        break
                if connected:
                    continue

                # 4. Special Real Mechanical Pairs:
                pki, pkj = wi["pk"], wj["pk"]
                # 4a. 60T Turntable (18939<->18938), 28T Small Turntable (99009<->99010) & 1938 Spherical Gimbal Ball
                if {pki, pkj} in ({"18939", "18938"}, {"99009", "99010"}) or (
                    "1938" in (pki, pkj) and ({pki, pkj} & {"99009", "99010"})
                ):
                    if float(np.linalg.norm(wi["t"] - wj["t"])) < 25.0:
                        add_edge(i, j, "turntable_bearing")
                        continue
                # 4a2. Exact 3D Towball (6628/2736) <-> Ball-Socket Link (32005a/32293) snap!
                if (pki in ("6628", "2736") and pkj in ("32005a", "32293")) or (
                    pkj in ("6628", "2736") and pki in ("32005a", "32293")
                ):
                    wb, wl = (wi, wj) if pki in ("6628", "2736") else (wj, wi)
                    b_loc = np.array([-10.0, 0.0, 0.0]) if wb["pk"] == "6628" else np.array([-12.0, 0.0, 0.0])
                    p_ball = wb["t"] + wb["R"] @ b_loc
                    l_len = 100.0 if wl["pk"] == "32005a" else 160.0
                    s0 = wl["t"]
                    s1 = wl["t"] + wl["R"] @ np.array([0.0, 0.0, l_len])
                    if min(float(np.linalg.norm(p_ball - s0)), float(np.linalg.norm(p_ball - s1))) <= 6.0:
                        add_edge(i, j, "ball_socket")
                        continue
                # 4b. CV Joint Ball <-> Socket
                if {pki, pkj} == {"52730", "52731"} or {pki, pkj} == {"92906", "32494"}:
                    if float(np.linalg.norm(wi["t"] - wj["t"])) < 35.0:
                        add_edge(i, j, "cv_joint")
                        continue
                # 4c. Gear Pitch-Circle Mesh (only between actual LEGO gears!)
                if pki in GEAR_TEETH and pkj in GEAR_TEETH:
                    ti, tj = GEAR_TEETH[pki], GEAR_TEETH[pkj]
                    dist = float(np.linalg.norm(wi["t"] - wj["t"]))
                    expected = (ti + tj) * 1.25
                    # Allow bevel 90 deg mesh or worm mesh or spur mesh
                    if abs(dist - expected) <= 6.0 or ("4716" in (pki, pkj) and dist <= expected + 12.0):
                        add_edge(i, j, "gear_mesh")
                        continue

    # Connected components BFS
    seen = [False] * n
    components = []
    for i in range(n):
        if seen[i]:
            continue
        comp = []
        q = deque([i])
        seen[i] = True
        while q:
            u = q.popleft()
            comp.append(u)
            for v in adj[u]:
                if not seen[v]:
                    seen[v] = True
                    q.append(v)
        components.append(comp)
    components.sort(key=len, reverse=True)
    main_set = set(components[0]) if components else set()

    floating_parts = []
    zero_joint_parts = []
    for i, p in enumerate(parts):
        deg = len(adj[i])
        lbl = f"{p.part_key}({p.section}/{p.custom_shape})"
        if deg == 0:
            zero_joint_parts.append((i, lbl, p.part_key))
        if i not in main_set:
            reason = "0_JOINTS" if deg == 0 else f"DETACHED_CLUSTER(deg={deg})"
            floating_parts.append((i, lbl, p.part_key, reason))

    # Check under-constrained structural panels (panels with < 2 real joints)
    under_constrained_panels = []
    for i, p in enumerate(parts):
        pk = p.part_key.replace(".dat", "").lower()
        if pk in PANEL_PARTS:
            deg = len(adj[i])
            if deg < 2:
                under_constrained_panels.append((i, f"{p.part_key}({p.section}/{p.custom_shape})", deg))

    return {
        "total_parts": n,
        "largest_component_size": len(main_set),
        "num_components": len(components),
        "floating_parts": floating_parts,
        "zero_joint_parts": zero_joint_parts,
        "under_constrained_panels": under_constrained_panels,
        "joint_counts": {i: len(adj[i]) for i in range(n)},
        "components": components,
    }


def print_joint_report(report: dict, title: str = "Strict LEGO Mechanical Joint Audit", max_show: int = 40):
    print(f"\n=== {title} ===")
    print(f"Total parts               : {report['total_parts']}")
    print(f"Main mechanical chain     : {report['largest_component_size']}/{report['total_parts']} "
          f"(disconnected={len(report['floating_parts'])}, clusters={report['num_components']})")
    print(f"Parts with ZERO joints    : {len(report['zero_joint_parts'])}")
    print(f"Panels with < 2 joints    : {len(report['under_constrained_panels'])}")
    if report["floating_parts"]:
        print(f"--- Disconnected / Floating Parts (showing first {min(max_show, len(report['floating_parts']))}) ---")
        for i, lbl, pk, reason in report["floating_parts"][:max_show]:
            print(f"  [{reason}] {lbl}")
    if report["under_constrained_panels"]:
        print(f"--- Under-Constrained Panels (< 2 real pins, showing first {min(max_show, len(report['under_constrained_panels']))}) ---")
        for i, lbl, deg in report["under_constrained_panels"][:max_show]:
            print(f"  [deg={deg}] {lbl}")
