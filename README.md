# Macchi M.33 (1925) — Porco Rosso Edition (LEGO 1:20 Collector Scale)

Progetto parametrico LEGO basato sui disegni originali del **Macchi M.33** ([`reference/`](reference/)) in **scala grande (~1:20)**, livrea **Porco Rosso** (Rosso Corsa, carena in legno verniciato *Tan*, tricolore italiano su deriva e estremità alari, pilone metallico, radiatori laterali in ottone *Pearl Gold*, elica bipala in legno), **senza stand**.

---

## Struttura Versionata del Repository

```text
LEGO/
├── reference/              # Disegni originali di riferimento (3-view + tavole ordinate A–O)
├── src/                    # Motore CAD LDraw/Rebrickable, generatore parametrico e renderer 4 viste
│   ├── ldraw_engine.py     # Libreria LDraw calibrata su .dat ufficiali + validatore collisioni/catalogo
│   ├── build_macchi_m33.py # Generatore parametrico della versione corrente
│   └── render_4view.py     # Renderer ortografico a 4 viste (Profilo, Frontale, Pianta, 3/4)
└── versions/               # Versioni archiviate e pronte per BrickLink Studio / BrickLink
    ├── v1/                 # Prima versione (961 pezzi, 112 lotti)
    └── v2/                 # Versione corrente (901 pezzi, 99 lotti) — Carena a V da barca!
```

---

## Cronologia Versioni

| Versione | Pezzi | Lotti | Dimensioni | Novità principali | File |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **`v2`** *(corrente)* | **901** | **99** | 48,0 × 43,2 × 12,4 cm | **Carena a V da barca** con `3660` e `32803` laterali, prua curva continua, *redan* da 4 plate, fiancate superiori rastremate (*tumblehome*) | [`versions/v2/`](versions/v2/) · [Changelog](versions/v2/CHANGELOG.md) |
| **`v1`** | 961 | 112 | 48,0 × 43,2 × 12,4 cm | Prima versione completa 1:20 con longheroni Technic passanti, pilone a traliccio aperto, radiatori in ottone, elica bipala e deriva tricolore | [`versions/v1/`](versions/v1/) |

Ogni cartella `versions/vX/` contiene:
- `macchi_m33_porco_rosso.ldr` — File LDraw a **9 step** apribile in **BrickLink Studio** o **LeoCAD**
- `macchi_m33_porco_rosso_bricklink.xml` — Lista pronta da importare su **BrickLink Wanted List** (*Want → Upload → BrickLink XML*)
- `macchi_m33_porco_rosso_bom.csv` — Distinta base completa con codici LDraw / Rebrickable / BrickLink
- `macchi_m33_4view_render.png` — Render ortografico a 4 viste
- `macchi_m33_3d_viewer.html` — Visualizzatore 3D WebGL interattivo offline

---

## Come generare una nuova versione
```bash
python3 src/build_macchi_m33.py --out-dir versions/v3
```
Ogni build esegue automaticamente:
1. Controllo **0 collisioni** sulla griglia 3D stud/plate;
2. Analisi di **connettività strutturale** (unico corpo rigido connesso);
3. Verifica **100% pezzi+colori reali** sul catalogo Rebrickable;
4. Esportazione `.ldr`, `.xml`, `.csv`, `.json` e render `.png` a 4 viste.
