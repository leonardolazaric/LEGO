# Versione `v5 Fuselage Lab` — Studio Fusoliera Isolata (15 Centine A–P & Longheroni Technic)

Studio esplorativo della sola **fusoliera isolata** del **Macchi M.33 (1925)** in livrea **Porco Rosso** — senza motore/pilone, senza ali e senza impennaggi verticali/orizzontali — sviluppato su scala adattata (**~1:8,5**, **`L = 112 stud` = `88,8 cm`**, **`B_max = 14 stud` = `11,2 cm`**, rapporto **8,11:1** calibrato su Tavola 1 e Tavola 2 di [`reference/Macchi_M33_40in_oz4280.pdf`](../../reference/Macchi_M33_40in_oz4280.pdf)).

L'obiettivo è seguire la **vera carpenteria aeronautico-navale a centine e longheroni (*frames & stringers*)** con uno scheletro Technic leggero e una **pelle esterna sottile e chiusa** (1 stud di spessore) aderente alla silhouette originale, ispezionabile con 1 clic in spaccato.

---

## Architettura Strutturale (`struttura_centine_longheroni.ldr` — 575 pezzi)

1. **Longheroni Continui a Doppia Corda (`BASIC STRINGERS`) + Dorsale + Chiglia**:
   - **Correnti Principali (`sx = -3, +2`, `sz = 12..66/67`)**: doppio corrente superiore (*Black*, `Y_STR_HI = 28.75`) e inferiore (*DBG*, `Y_STR_LO = 23.75`) in liftarm studless (`32278` 1×15, `41239` 1×13, `32525` 1×11, `40490` 1×9) con **giunti sfalsati** e rinforzi `32523` nelle baie libere tra le ordinate.
   - **Raccordi conici Prua (`A–C`) & Poppa (`K–O`)**: longheroni rientrati (`sx = -2, +1`) a prua (`sz = 4..15`) e poppa (`sz = 64..84` sup / `64..75` inf) incernierati ai principali con pin `2780`, proseguendo in una **spina caudale centrale (`sx = -1, 0`, `sz = 82..97`)** fino all'ordinata `O`.
   - **Chiglia in legno profilata + trave inferiore (`Y_KEEL_TR = 13.75`, `sz = 18..63`)**: chiglia sagomata in *Tan*/*Dark Tan* che trasmette il gradino del **Redan (`4 plate` a `sz = 44 → 45`)**, rinforzata longitudinalmente dal traliccio centrale `32278`/`32525` alla base dei telai `D–K`.
2. **15 Centine Cave ad Anello (`A–P`, `sz = 4..104`) + Sedi Alari (`E, G`)**:
   - Costole verticali in liftarm *Light Bluish Gray* (`32524` 7L, `32316` 5L, `32523` 3L) fissate ai correnti con pin neri `2780`, traversi a V inferiori, traverse superiori a ponte e archi dorsali cavi (`B–D` a prua, `K–O` sul dorso semicircolare).
   - **Ordinate `E` (`sz = 26`) e `G` (`sz = 39`)**: ospitano i blocchi Technic `3701` (1×4 DBG) con fori lungo Z e gole laterali nella sella alare per il futuro innesto dei longheroni d'ala.
3. **Interni Abitacolo Aperti (`sz = 46..61`)**:
   - Pagliolato a doghe in *Dark Tan*, sedile in pelle *Reddish Brown*, cruscotto nero/DBG sull'ordinata anteriore e cloche centrale.

---

## Guscio Sottile Rimovibile & Verifica (`0 / 0 / 0`)

| Sottomodello (`.mpd` a 8 moduli) | Ruolo | Pezzi |
| :--- | :--- | :---: |
| `struttura_centine_longheroni.ldr` | Scheletro: chiglia + 15 centine `A–P` + longheroni + abitacolo | **575** |
| `sub_carena_inferiore.ldr` | Carena inferiore cava a V in legno (*Tan*) con *redan* 4 plate e prua a sciabola | **278** |
| `sub_fiancata_dx.ldr` | Fiancata destra sottile (1 stud) con pancia convessa + *tumblehome* | **363** |
| `sub_fiancata_sx.ldr` | Fiancata sinistra sottile *(1 clic `Hide` in Studio / spaccato)* | **341** |
| `sub_ponte_prua.ldr` | Ponte di prua arcuato e cavo (`A–D`) *(1 clic rimovibile)* | **82** |
| `sub_sella_ala_cockpit.ldr` | Sella alare (`E–G`) e coaming abitacolo in pelle *Reddish Brown* (`H–K`) | **137** |
| `sub_ponte_poppa.ldr` | Dorso posteriore semicircolare cavo (`K–Poppa`) *(1 clic rimovibile)* | **143** |
| `sub_culla_studio.ldr` | Culla espositiva da banco *(1 clic rimovibile per fusoliera isolata)* | **41** |

- **Totale modello**: **1.960 pezzi** (**1.919 fusoliera** [575 scheletro + 1.344 pelle sottile] + **41 culla**), **71 lotti** unici.
- **Dimensioni effettive scafo**: **88,8 cm (L) × 11,2 cm (B_max) × 13,1 cm (H)**.
- **Cavità interna cava stimata**: **60,2% di vuoto** sui box di ingombro (interno delle ordinate `A–P` completamente aperto e passante).
- **Verifiche CAD & Catalogo**: **0 collisioni voxel** · **0 collisioni 3D Technic (Studio)** · **0 errori catalogo Rebrickable**.

---

## File Inclusi & Uso in Studio / WebGL

- **Visualizzatore WebGL 3D Interattivo offline**: [`macchi_m33_v5_fuselage_lab.html`](macchi_m33_v5_fuselage_lab.html) — con preset (`Scafo Chiuso`, `Spaccato Museo`, `Solo Centine & Longheroni`), 7 toggle per ogni sottomodello e **Slicer Trasversale `A → P`** (`sz = 2..112`) per tagliare lo scafo su qualsiasi ordinata.
- **BrickLink Studio (`.mpd`)**: apri [`macchi_m33_v5_fuselage_lab.mpd`](macchi_m33_v5_fuselage_lab.mpd) per gestire singolarmente fiancata sinistra, ponte di prua, dorso di poppa e culla (`Hide` con tasto `L`).
- **Tavole 4 viste & Sovrapposizione Blueprint `oz4280` 1:1**:
  - [`macchi_m33_v5_fuselage_closed_4view.png`](macchi_m33_v5_fuselage_closed_4view.png) (scafo chiuso)
  - [`macchi_m33_v5_fuselage_cutaway_4view.png`](macchi_m33_v5_fuselage_cutaway_4view.png) (spaccato museo)
  - [`macchi_m33_v5_fuselage_blueprint_overlay.png`](macchi_m33_v5_fuselage_blueprint_overlay.png) (scafo chiuso 1:1 sopra Tavola 1 `oz4280`)
  - [`macchi_m33_v5_fuselage_skeleton_blueprint_overlay.png`](macchi_m33_v5_fuselage_skeleton_blueprint_overlay.png) (solo scheletro 15 centine `A–P` + longheroni, 557 pz, sopra Tavola 1 `oz4280`)
- **Export parti**: [`macchi_m33_v5_fuselage_lab.ldr`](macchi_m33_v5_fuselage_lab.ldr) · [`macchi_m33_v5_fuselage_lab_bricklink.xml`](macchi_m33_v5_fuselage_lab_bricklink.xml) · [`macchi_m33_v5_fuselage_lab_bom.csv`](macchi_m33_v5_fuselage_lab_bom.csv)
