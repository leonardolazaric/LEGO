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
│   ├── render_4view.py             # Renderer ortografico a 4 viste
│   └── render_overlay.py           # Renderer sovrapposizione Disegno Originale vs LEGO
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

## Cronologia Versioni

| Versione | Scala | Dimensioni (L × P × H) | Pezzi | Lotti | Novità principali | Cartella |
| :--- | :---: | :---: | :---: | :---: | :--- | :--- |
| **`v5 Fuselage Lab`** *(lab fusoliera)* | **~1:8,5** | **88,8 × 11,2 × 13,1 cm** *(112 × 14 stud)* | **1.960** | **71** | Fusoliera isolata a 15 centine cave (`A–P`) + longheroni Technic doppia corda + guscio sottile 1 stud calibrato 1:1 su `oz4280` (senza motore, ali o coda), culla & coperture rimovibili | [`versions/v5_fuselage_lab/`](versions/v5_fuselage_lab/) · [Dettagli](versions/v5_fuselage_lab/README.md) |
| **`v5 Wing Lab`** *(lab ala cava)* | **~1:13,5** | **39,2 × 17,6 × 10,9 cm** *(semiala 36 cm)* | **660** | **98** | Ala cava stile 42025 + Tav. 2 (2 longheroni *liftarm* + 8 centine), guscio sottile chiuso a 3 pannelli rimovibili, doppio comando Flap (0°→40°) + Alettone via rinvio *Z-Crank* | [`versions/v5_wing_lab/`](versions/v5_wing_lab/) · [Dettagli](versions/v5_wing_lab/README.md) |
| **`B6`** *(lab alettoni)* | **~1:13,5** | **52,0 × 24,0 × 9,0 cm** | **961** | **90** | Banco prova spaccato (*cutaway*): cloche con blocco `32064a`+`15573` → rinvio conico differenziale 90° (`3× 32270`) → alberi di torsione → alettoni su `32064a` | [`versions/b6_ailerons_bench/`](versions/b6_ailerons_bench/) · [Dettagli](versions/b6_ailerons_bench/README.md) |
| **`v4`** *(giant)* | **~1:13,5** (1,5×) | **72,0 × 64,8 × 21,2 cm** | **2.324** | **133** | Fusoliera cava a ordinate, longherone alare Technic *Double-Decker* sfalsato, carena a V a 3 ordini, gondola V-12 (12 scarichi), elica da 14,4 cm | [`versions/v4/`](versions/v4/) · [Changelog](versions/v4/CHANGELOG.md) |
| **`v3`** *(1:20 exact)* | **~1:20** | **48,0 × 43,2 × 14,3 cm** | **1.005** | **109** | Allineamento 1:1 su tutte e 3 le viste: ala arretrata, scafo più profondo, motore/pilone/deriva rialzati, galleggianti al 75% | [`versions/v3/`](versions/v3/) · [Changelog](versions/v3/CHANGELOG.md) |
| **`v2`** | ~1:20 | 48,0 × 43,2 × 12,4 cm | 901 | 99 | Nuova carena a V da barca in *Tan* (`3660` + `32803`), prua curva continua, *redan* da 4 plate, fiancate rastremate | [`versions/v2/`](versions/v2/) · [Changelog](versions/v2/CHANGELOG.md) |
| **`v1`** | ~1:20 | 48,0 × 43,2 × 12,4 cm | 961 | 112 | Prima versione completa 1:20 con longheroni Technic, pilone aperto, radiatori in ottone e deriva tricolore | [`versions/v1/`](versions/v1/) |

Ogni cartella `versions/vX/` contiene i file pronti all'uso:
- `macchi_m33_porco_rosso.ldr` (o `.mpd` multi-submodel per `B6`, `v5_wing_lab` e `v5_fuselage_lab`) — File LDraw per **BrickLink Studio** / **LeoCAD**
- `*_bricklink.xml` — Import diretto in **BrickLink Wanted List**
- `*_bom.csv` — Distinta base completa (LDraw / Rebrickable / BrickLink)
- `*_4view_render.png` e `*_overlay_4view.png` — Render 4 viste e sovrapposizione con disegno originale

---

## Rigenerare i modelli
```bash
python3 src/build_macchi_m33_v3.py     # Rigenera versions/v3/
python3 src/build_macchi_m33_v4.py     # Rigenera versions/v4/
python3 src/build_b6_ailerons_bench.py # Rigenera versions/b6_ailerons_bench/
python3 src/build_v5_wing_lab.py       # Rigenera versions/v5_wing_lab/
python3 src/build_v5_fuselage_lab.py   # Rigenera versions/v5_fuselage_lab/
```
