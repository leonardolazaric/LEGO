# Macchi M.33 (1925) — Porco Rosso Edition (LEGO Collector MOC)

Progetto parametrico LEGO basato sui disegni originali del **Macchi M.33** ([`reference/`](reference/)) con livrea **Porco Rosso** (Rosso Corsa, carena da barca in legno *Tan*, tricolore italiano su deriva e ali, pilone metallico, radiatori laterali in ottone *Pearl Gold*, elica bipala in legno), **senza stand**.

---

## Struttura Versionata del Repository

```text
LEGO/
├── reference/                  # Disegni originali (3-view, tavole ordinate A–O, LEGO Technic 42025 Cargo)
├── src/                        # Motore CAD LDraw/Rebrickable, generatori e renderer
│   ├── ldraw_engine.py         # Motore LDraw calibrato su .dat ufficiali + validatore 0 collisioni/catalogo
│   ├── build_macchi_m33.py     # Generatore v2 (1:20 Scafo a Barca)
│   ├── build_macchi_m33_v3.py  # Generatore v3 (1:20 Allineamento Blueprint 1:1)
│   ├── build_macchi_m33_v4.py      # Generatore v4 (1:13,5 Scala 1,5x — 72 cm, struttura monoscocca/I-Beam)
│   ├── build_b6_ailerons_bench.py  # Generatore B6 (Banco prova spaccato Cloche -> Alettoni differenziali)
│   ├── build_v5_wing_lab.py        # Generatore v5 Wing Lab (Semiala cava Technic: Flap + Alettone)
│   ├── build_v5_fuselage_lab.py    # Generatore v5 Fuselage Lab (15 Centine A-P + Longheroni Technic)
│   ├── v22/                        # Moduli parametrici Bell-Boeing V-22 Osprey (studi + WebGL Lab)
│   │   ├── common.py               # Audit SAT 3D OBB a 15 assi + exporter MPD multi-submodel
│   │   ├── build_s1_nacelles_drivetrain.py
│   │   ├── build_s1b_classic_drivetrain.py
│   │   ├── build_s1c_mechanical_drivetrain.py
│   │   ├── build_s2_fuselage_tail.py
│   │   ├── build_s3_wing_flaperons.py
│   │   ├── build_s4_cockpit.py
│   │   ├── build_s5_rotor_swashplate.py
│   │   ├── build_s5b_classic_rotor_controls.py
│   │   └── build_v22_lab_dashboard.py
│   ├── render_4view.py             # Renderer ortografico a 4 viste
│   ├── render_leocad.py            # Renderer CAD headless con LeoCAD + libreria ufficiale LDraw (.dat reali)
│   └── render_overlay.py           # Renderer sovrapposizione Disegno Originale vs LEGO
├── v22_osprey/                     # Studi Preliminari V-22 Osprey (scale differenziate, colori da laboratorio)
│   ├── reference/                  # Disegni tecnici originali Bell-Boeing V-22 (Osprey1, trittico, trasmissione)
│   ├── s1c_mechanical_drivetrain/  # Banco Meccanico · 291 pz — Trasmissione pura 60T (18938/18939) + ICDS coassiale + 2× ruote libere automatiche OEI (fori reali 0,000 LDU, 100% manuale)
│   ├── s1b_classic_drivetrain/     # ~1:18 · 405 pz — Trasmissione 100% classica LEGO (studful + 8T/12T/16T/20T/24T/40T + vite 4716 + cardani 61903)
│   ├── s1_nacelles_drivetrain/     # ~1:22 · 296 pz — Twin nacelles (AE1107C + TAGB/MWGB/PRGB), no ala, no rotori
│   ├── s2_fuselage_tail/           # ~1:25 · 1.241 pz — Fusoliera cava F1–F12 + coda H, portellone chiuso fisso, no ala
│   ├── s3_wing_flaperons/          # ~1:15 · 416 pz — Semiala cava 2 longheroni/7 centine + flaperoni FBW (no stick)
│   ├── s4_cockpit/                 # ~1:14 · 405 pz — Cabina piloti isolata (4 MFD, doppi ciclici/TCL, canopy)
│   ├── s5b_classic_rotor_controls/ # ~1:10 · 196 pz — Catena cinematica chiusa 100% interconnessa (joystick 61903 -> tiranti/albero -> 32005a -> ralla 28T/53585 -> 32293 -> cuscinetti 32013 -> pale 99012)
│   ├── s5_rotor_swashplate/        # ~1:10 · 121 pz — Rotore esposto + piatto ciclico/collettivo (no motore/nacelle/spinner)
│   ├── v22_osprey_5_studies_lab.html
│   └── README.md
└── versions/
    ├── v1/                         # 1:20 · 961 pezzi   — Prima versione completa
    ├── v2/                         # 1:20 · 901 pezzi   — Carena a V da barca + fiancate rastremate
    ├── v3/                         # 1:20 · 1005 pezzi  — Allineamento 1:1 al disegno 3-view (4 aggiustamenti)
    ├── v4/                         # 1:13,5 · 2324 pz   — Scala 1,5x (72 cm) con struttura interna riprogettata
    ├── b6_ailerons_bench/          # 1:13,5 · 961 pz    — Banco prova spaccato: Cloche -> Alettoni differenziali
    ├── v5_wing_lab/                # 1:13,5 · 660 pz    — Lab semiala Technic cava (42025): Flap + Alettone
    └── v5_fuselage_lab/            # ~1:8,5 · 1960 pz   — Studio fusoliera isolata a 15 centine A-P & longheroni
```

---

## Cronologia Versioni — Macchi M.33

| Versione | Scala | Dimensioni (L × P × H) | Pezzi | Lotti | Novità principali | Cartella |
| :--- | :---: | :---: | :---: | :---: | :--- | :--- |
| **`v5 Fuselage Lab`** *(lab fusoliera)* | **~1:8,5** | **88,8 × 11,2 × 13,1 cm** *(112 × 14 stud)* | **1.960** | **71** | Fusoliera isolata a 15 centine cave (`A–P`) + longheroni Technic doppia corda + guscio sottile 1 stud calibrato 1:1 su `oz4280` (senza motore, ali o coda), culla & coperture rimovibili | [`versions/v5_fuselage_lab/`](versions/v5_fuselage_lab/) · [Dettagli](versions/v5_fuselage_lab/README.md) |
| **`v5 Wing Lab`** *(lab ala cava)* | **~1:13,5** | **39,2 × 17,6 × 10,9 cm** *(semiala 36 cm)* | **660** | **98** | Ala cava stile 42025 + Tav. 2 (2 longheroni *liftarm* + 8 centine), guscio sottile chiuso a 3 pannelli rimovibili, doppio comando Flap (0°→40°) + Alettone via rinvio *Z-Crank* | [`versions/v5_wing_lab/`](versions/v5_wing_lab/) · [Dettagli](versions/v5_wing_lab/README.md) |
| **`B6`** *(lab alettoni)* | **~1:13,5** | **52,0 × 24,0 × 9,0 cm** | **961** | **90** | Banco prova spaccato (*cutaway*): cloche con blocco `32064a`+`15573` → rinvio conico differenziale 90° (`3× 32270`) → alberi di torsione → alettoni su `32064a` | [`versions/b6_ailerons_bench/`](versions/b6_ailerons_bench/) · [Dettagli](versions/b6_ailerons_bench/README.md) |
| **`v4`** *(giant)* | **~1:13,5** (1,5×) | **72,0 × 64,8 × 21,2 cm** | **2.324** | **133** | Fusoliera cava a ordinate, longherone alare Technic *Double-Decker* sfalsato, carena a V a 3 ordini, gondola V-12 (12 scarichi), elica da 14,4 cm | [`versions/v4/`](versions/v4/) · [Changelog](versions/v4/CHANGELOG.md) |
| **`v3`** *(1:20 exact)* | **~1:20** | **48,0 × 43,2 × 14,3 cm** | **1.005** | **109** | Allineamento 1:1 su tutte e 3 le viste: ala arretrata, scafo più profondo, motore/pilone/deriva rialzati, galleggianti al 75% | [`versions/v3/`](versions/v3/) · [Changelog](versions/v3/CHANGELOG.md) |
| **`v2`** | ~1:20 | 48,0 × 43,2 × 12,4 cm | 901 | 99 | Nuova carena a V da barca in *Tan* (`3660` + `32803`), prua curva continua, *redan* da 4 plate, fiancate rastremate | [`versions/v2/`](versions/v2/) · [Changelog](versions/v2/CHANGELOG.md) |
| **`v1`** | ~1:20 | 48,0 × 43,2 × 12,4 cm | 961 | 112 | Prima versione completa 1:20 con longheroni Technic, pilone aperto, radiatori in ottone e deriva tricolore | [`versions/v1/`](versions/v1/) |

---

## Bell-Boeing V-22 Osprey — Studi Preliminari (`v22_osprey/`)

Progetti di studio modulari con struttura cava leggera, **scale diverse** e **colori da laboratorio** (audit `0` voxel / `0` 3D OBB / `0` errori catalogo Rebrickable). Tutti i dettagli e le legende sono in [`v22_osprey/README.md`](v22_osprey/README.md) e nella dashboard 3D a 8 tab [`v22_osprey/v22_osprey_5_studies_lab.html`](v22_osprey/v22_osprey_5_studies_lab.html).

| Studio | Scala | Dimensioni | Pezzi | Lotti | Descrizione | Cartella |
| :--- | :---: | :---: | :---: | :---: | :--- | :--- |
| **Studio 1C** *(Trasmissione Pura 60T + Ruota Libera OEI)* | **Banco Meccanico** | **13,9 × 30,3 × 14,0 cm** | **291** | **53** | **Oggetto meccanico puro (`291/291` parti connesse, verificato foro-per-foro a `0,000 LDU` via LeoCAD, 100% manuale)**: 2× ralle grandi **60T `18938/18939`** annidate nei telai `64179` (6+6 pin radiali lungo `Z`) con **ICDS passante al centro**, tilt **60:1** (`2× 4716` su cuscinetti `32000`), MWGB su jumper `15573` + freno `Red 32140` su `32013`, TAGB `12T` controrotante (SX CW / DX CCW), PRGB `3:1`, **2× ruote libere unidirezionali automatiche OEI** (`32523` Orange + `6542b` su `6558` + arresto `Blue 32140`) | [`v22_osprey/s1c_mechanical_drivetrain/`](v22_osprey/s1c_mechanical_drivetrain/) |
| **Studio 1B** *(Trasmissione Classica LEGO)* | **~1:18** | **17,8 × 49,6 × 9,3 cm** | **405** | **56** | **100% componenti classici LEGO Technic studful (ZERO liftarm)**: mattoncini forati `3703/3701/3700`, PRGB 2 stadi `8T→24T` (`9:1`), TAGB `20T`, cardani `61903`, tilt a vite senza fine `4716→24T` (`24:1`), freno `40T` | [`v22_osprey/s1b_classic_drivetrain/`](v22_osprey/s1b_classic_drivetrain/) |
| **Studio 1** *(Nacelle & Trasmissione)* | **~1:22** | **18,8 × 46,4 × 8,3 cm** | **296** | **48** | Due nacelle (`Red` AE1107C) + trasmissione passante `TAGB/MWGB/PRGB` (`Yellow`), attuatori tilt `Blue` (**no ala, no rotori**) | [`v22_osprey/s1_nacelles_drivetrain/`](v22_osprey/s1_nacelles_drivetrain/) |
| **Studio 2** *(Fusoliera & Coda H)* | **~1:25** | **68,0 × 24,0 × 11,2 cm** | **1.241** | **61** | Fusoliera cava a 12 centine `F1–F12` + coda bi-deriva ad H, rampa posteriore sigillata chiusa (**no ala**) | [`v22_osprey/s2_fuselage_tail/`](v22_osprey/s2_fuselage_tail/) |
| **Studio 3** *(Semiala & Flaperoni FBW)* | **~1:15** | **16,0 × 35,2 × 7,0 cm** | **416** | **68** | Semiala cava 2 longheroni/7 centine + flaperoni interno/esterno con attuatori locali (**puro FBW, no stick cabina**) | [`v22_osprey/s3_wing_flaperons/`](v22_osprey/s3_wing_flaperons/) |
| **Studio 4** *(Cabina Piloti Isolata)* | **~1:14** | **19,2 × 14,4 × 7,4 cm** | **405** | **70** | Cabina isolata stagna: doppi sedili corazzati, **4 MFD**, doppi ciclici & doppie **TCL**, canopy *Trans-Clear* | [`v22_osprey/s4_cockpit/`](v22_osprey/s4_cockpit/) |
| **Studio 5B** *(Comandi Rotore Classico LEGO)* | **~1:10** | **14,4 × 16,4 × 23,0 cm** | **196** | **59** | **Catena cinematica 100% interconnessa (`196/196` parti, 0 fluttuanti)**: joystick `61903` → tirante Pitch & albero Roll → `32005a` + cremagliera guidata `3743` → ralla 28T `99009/99010` + `53585` + asta trascinamento → `32293` → cuscinetti `32013` → pale `99012` (**no motore/nacelle/spinner**) | [`v22_osprey/s5b_classic_rotor_controls/`](v22_osprey/s5b_classic_rotor_controls/) |
| **Studio 5** *(Rotore Ciclico & Collettivo)* | **~1:10** | **31,5 × 27,3 × 13,8 cm** | **121** | **27** | Banco cinematica rotore tri-pala: piatto fisso `Blue`, piatto rotante `Yellow`, collettivo `Orange`, bielle `Red` (**no motore/nacelle/spinner**) | [`v22_osprey/s5_rotor_swashplate/`](v22_osprey/s5_rotor_swashplate/) |

Ogni cartella modello contiene i file pronti all'uso:
- `.ldr` / `.mpd` multi-submodel per **BrickLink Studio** / **LeoCAD**
- `*_bricklink.xml` — Import diretto in **BrickLink Wanted List**
- `*_bom.csv` — Distinta base completa (LDraw / Rebrickable / BrickLink)
- `*_4view_render.png` / `*_closed_4view.png` / `*_open_4view.png`

---

## Rigenerare i modelli
```bash
python3 src/build_macchi_m33_v3.py     # Rigenera versions/v3/
python3 src/build_macchi_m33_v4.py     # Rigenera versions/v4/
python3 src/build_b6_ailerons_bench.py # Rigenera versions/b6_ailerons_bench/
python3 src/build_v5_wing_lab.py       # Rigenera versions/v5_wing_lab/
python3 src/build_v5_fuselage_lab.py   # Rigenera versions/v5_fuselage_lab/
python3 src/v22/build_v22_lab_dashboard.py # Rigenera dashboard WebGL 5 studi V-22
```

