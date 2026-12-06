# Macchi M.33 (1925) — Porco Rosso Edition (LEGO Collector MOC)

Progetto parametrico LEGO basato sui disegni originali del **Macchi M.33** ([`reference/`](reference/)) con livrea **Porco Rosso** (Rosso Corsa, carena da barca in legno *Tan*, tricolore italiano su deriva e ali, pilone metallico, radiatori laterali in ottone *Pearl Gold*, elica bipala in legno), **senza stand**.

---

## Struttura Versionata del Repository

```text
LEGO/
├── reference/                  # Disegni originali (3-view + tavole ordinate A–O)
├── src/                        # Motore CAD LDraw/Rebrickable, generatori e renderer
│   ├── ldraw_engine.py         # Motore LDraw calibrato su .dat ufficiali + validatore 0 collisioni/catalogo
│   ├── build_macchi_m33.py     # Generatore v2 (1:20 Scafo a Barca)
│   ├── build_macchi_m33_v3.py  # Generatore v3 (1:20 Allineamento Blueprint 1:1)
│   ├── build_macchi_m33_v4.py      # Generatore v4 (1:13,5 Scala 1,5x — 72 cm, struttura monoscocca/I-Beam)
│   ├── build_b6_ailerons_bench.py  # Generatore B6 (Banco prova spaccato Cloche -> Alettoni differenziali)
│   ├── render_4view.py             # Renderer ortografico a 4 viste
│   └── render_overlay.py           # Renderer sovrapposizione Disegno Originale vs LEGO
└── versions/
    ├── v1/                         # 1:20 · 961 pezzi   — Prima versione completa
    ├── v2/                         # 1:20 · 901 pezzi   — Carena a V da barca + fiancate rastremate
    ├── v3/                         # 1:20 · 1005 pezzi  — Allineamento 1:1 al disegno 3-view (4 aggiustamenti)
    ├── v4/                         # 1:13,5 · 2324 pz   — Scala 1,5x (72 cm) con struttura interna riprogettata
    └── b6_ailerons_bench/          # 1:13,5 · 880 pz    — Banco prova spaccato: Cloche -> Alettoni differenziali
```

---

## Cronologia Versioni

| Versione | Scala | Dimensioni (L × P × H) | Pezzi | Lotti | Novità principali | Cartella |
| :--- | :---: | :---: | :---: | :---: | :--- | :--- |
| **`B6`** *(lab alettoni)* | **~1:13,5** | **52,0 × 24,0 × 8,8 cm** | **880** | **87** | Banco prova spaccato (*cutaway*): cloche in abitacolo → rinvio conico differenziale 90° (`3× 32270`) → alberi di torsione → alettoni mobili opposti | [`versions/b6_ailerons_bench/`](versions/b6_ailerons_bench/) · [Dettagli](versions/b6_ailerons_bench/README.md) |
| **`v4`** *(giant)* | **~1:13,5** (1,5×) | **72,0 × 64,8 × 21,2 cm** | **2.324** | **133** | Fusoliera cava a ordinate, longherone alare Technic *Double-Decker* sfalsato, carena a V a 3 ordini, gondola V-12 (12 scarichi), elica da 14,4 cm | [`versions/v4/`](versions/v4/) · [Changelog](versions/v4/CHANGELOG.md) |
| **`v3`** *(1:20 exact)* | **~1:20** | **48,0 × 43,2 × 14,3 cm** | **1.005** | **109** | Allineamento 1:1 su tutte e 3 le viste: ala arretrata, scafo più profondo, motore/pilone/deriva rialzati, galleggianti al 75% | [`versions/v3/`](versions/v3/) · [Changelog](versions/v3/CHANGELOG.md) |
| **`v2`** | ~1:20 | 48,0 × 43,2 × 12,4 cm | 901 | 99 | Nuova carena a V da barca in *Tan* (`3660` + `32803`), prua curva continua, *redan* da 4 plate, fiancate rastremate | [`versions/v2/`](versions/v2/) · [Changelog](versions/v2/CHANGELOG.md) |
| **`v1`** | ~1:20 | 48,0 × 43,2 × 12,4 cm | 961 | 112 | Prima versione completa 1:20 con longheroni Technic, pilone aperto, radiatori in ottone e deriva tricolore | [`versions/v1/`](versions/v1/) |

Ogni cartella `versions/vX/` contiene i file pronti all'uso:
- `macchi_m33_porco_rosso.ldr` — File LDraw a **9 step** per **BrickLink Studio** / **LeoCAD**
- `macchi_m33_porco_rosso_bricklink.xml` — Import diretto in **BrickLink Wanted List**
- `macchi_m33_porco_rosso_bom.csv` — Distinta base completa (LDraw / Rebrickable / BrickLink)
- `macchi_m33_4view_render.png` e `macchi_m33_overlay_4view.png` — Render 4 viste e sovrapposizione con disegno originale

---

## Rigenerare i modelli
```bash
python3 src/build_macchi_m33_v3.py   # Rigenera versions/v3/
python3 src/build_macchi_m33_v4.py   # Rigenera versions/v4/
```
