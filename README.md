# Macchi M.33 (1925) — Porco Rosso Edition (LEGO 1:20 Collector Scale)

Progetto parametrico LEGO basato sui disegni ufficiali del **Macchi M.33** (`Macchi_M.33_3-view.jpg`, `Macchi_M33_40in_oz4280.pdf`) in **scala grande (~1:20)**, livrea **Porco Rosso** (Rosso Corsa, carena in legno verniciato *Tan*, tricolore italiano su deriva e estremità alari, pilone metallico, radiatori laterali in ottone *Pearl Gold*, elica bipala in legno) **senza stand**.

## Specifiche del Modello
- **Dimensioni fisiche**: **48,0 cm** apertura alare (60 stud) × **43,2 cm** lunghezza (54 stud) × **12,4 cm** altezza
- **Pezzi totali**: **961 pezzi** (112 lotti unici)
- **Validazione automatica**:
  - **0 collisioni** nella griglia 3D stud/plate
  - **1 componente connesso** (struttura unica rigida con longheroni Technic passanti)
  - **100% pezzi reali verificati** sul catalogo ufficiale Rebrickable (`elements.csv.gz`) e geometrie LDraw ufficiali (`library.ldraw.org`)

## File generati
- [`output/macchi_m33_porco_rosso.ldr`](output/macchi_m33_porco_rosso.ldr) — Modello LDraw completo diviso in **9 step di montaggio** (apribile direttamente in **BrickLink Studio**, **LeoCAD** o **LDCad** per render fotorealistici e istruzioni PDF)
- [`output/macchi_m33_porco_rosso_bricklink.xml`](output/macchi_m33_porco_rosso_bricklink.xml) — Lista pezzi pronta per l'importazione diretta in una **BrickLink Wanted List** (*Upload → Upload BrickLink XML format*)
- [`output/macchi_m33_porco_rosso_bom.csv`](output/macchi_m33_porco_rosso_bom.csv) — Distinta base completa (codici LDraw, Rebrickable, BrickLink, colori e quantità)
- [`output/macchi_m33_4view_render.png`](output/macchi_m33_4view_render.png) — Render ortografico a 4 viste (profilo, frontale, pianta, isometrica 3/4)

## Rigenerare o modificare il modello
```bash
python3 src/build_macchi_m33.py
```
- Motore CAD LDraw/Rebrickable: [`src/ldraw_engine.py`](src/ldraw_engine.py)
- Generatore parametrico del velivolo: [`src/build_macchi_m33.py`](src/build_macchi_m33.py)
