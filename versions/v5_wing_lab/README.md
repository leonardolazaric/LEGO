# Versione `v5 Wing Lab` — Semiala Technic Cava (Longheroni, Centine & Doppio Comando Flap + Alettone)

Prototipo esplorativo della sola semiala destra (**scala `v4` 1:13,5 — semiala da 36,0 cm dal centro**, corda alla radice **12,8 cm / 16 stud**), nato combinando:
- Ispirazione meccanica dal **LEGO Technic 42025 Cargo Plane** ([`reference/Cargo LEGO.pdf`](../../reference/Cargo%20LEGO.pdf)): longheroni alleggeriti in travi Technic studless (*liftarm*) e rinvio compatto tramite manovelle + biella parallela.
- Struttura alare reale del **Macchi M.33 (Tavola 2)** ([`reference/Macchi_M33_40in_oz4280.pdf`](../../reference/Macchi_M33_40in_oz4280.pdf)): doppio longherone (*Main Spar* + *Rear Spar*), **8 centine discrete** e profilo alare chiuso.

L'obiettivo di questa iterazione è ottenere **una vera ala cava leggera** (~75% di cavità interna vuota al posto dei mattoncini pieni), mantenendo però un **rivestimento esterno chiuso e liscio** stile Porco Rosso (senza i buchi aperti tipici del 42025) tramite **3 pannelli superiori rimovibili**.

---

## Architettura Strutturale & Meccanica

1. **Ossatura alare cava a 2 Longheroni + 8 Centine (`struttura_ala_cava.ldr`)**:
   - **Longherone Anteriore (`sz = 5`, nero)**: doppio corrente superiore/inferiore in liftarm studless (`32278` 1×15, `32525` 1×11, `41239` 1×13, `40490` 1×9) con **giunti sfalsati** rinforzati su `sz = 6` (`32523`). Passa attraverso tutta la culla di radice (`sx = -3 .. +39`) portando il carico a flessione.
   - **Longherone Posteriore (`sz = 9`, DBG)**: doppio corrente con finestra centrale aperta all'altezza della baia di rinvio (`sx = 20..21`, `Y = -138 LDU`) per il passaggio della biella dell'alettone.
   - **8 Centine Technic** (`sx = 4, 10, 15, 19, 22, 28, 34, 39`): montanti verticali `32523` + blocchetti `6541` / `3700` fissati ai longheroni con pin `6558`/`2780`, rastremati esternamente a `sx >= 30` per seguire lo sfinamento del profilo verso l'estremità Tricolore (`sx = 40..44`).
2. **Rivestimento Sottile Chiuso & 3 Pannelli Rimovibili**:
   - **Pelle inferiore da 1 plate** (`sy = 12`) + bordo d'attacco curvo continuo (`24201` + infill + `11477`) fino alla tip arrotondata Verde / Bianca / Rossa.
   - **3 pannelli superiori sottili (2 plate)** asportabili con 1 clic in Studio:
     - `sub_pannello_interno.ldr` (`sx = 4..18`, sopra il Flap)
     - `sub_pannello_rinvio.ldr` (`sx = 19..22`, sportello d'ispezione sopra il meccanismo *Z-Crank*)
     - `sub_pannello_esterno.ldr` (`sx = 23..38`, sopra l'Alettone, con scalino rastremato verso la punta)
3. **Comando #1 — Flap Simmetrico Interno (`0° → +40°` verso il basso)**:
   - Leva di comando con pomello giallo sul lato sinistro della console di radice (`sx = -3`) calettata con `32064a` direttamente sull'albero cerniera (`Z = 240, Y = -118`).
   - Flap scatolato (`sx = 5..18`, bordo d'uscita giallo) fissato tramite **3 morsetti `32064a`** con gola ribassata sul bordo posteriore (`sz = 10..11`) per garantire **0 collisioni** fino a `+40°`.
4. **Comando #2 — Cloche → Ingranaggi Conici 90° → Rinvio *Z-Crank* → Alettone Esterno (`-28° ↔ +28°`)**:
   - La **cloche** (`sx = 0`, albero Z) aziona a 90° la coppia di ingranaggi conici `32270`, trasmettendo il moto lungo l'**albero superiore interno** (`Z = 160, Y = -158`) che passa al di sopra del Flap interno senza mai interferire.
   - Nella **baia di rinvio (`sx = 20..21`)**, due manovelle sottili **`41677`** (2 fori, nessun ingombro extra verso il longherone) + biella orizzontale **`32316`** (1×5 gialla) + perni **`32062`** trasferiscono il moto in basso sull'**albero esterno dell'alettone** (`Z = 240, Y = -118`), dove **3× `32064a`** muovono l'alettone (`sx = 23..38`).

---

## Risultati di Verifica & Confronto con `v4`

| Metrica | `v4` (semiala solida) | **`v5 Wing Lab` (semiala cava)** |
| :--- | :---: | :---: |
| **Apertura semiala** | 36,0 cm dal centro | **36,0 cm** dal centro (identica!) |
| **Struttura interna** | Longherone singolo solido, niente centine, nessuna parte mobile | **2 longheroni *studless* + 8 centine + cavità ~75%** |
| **Comandi integrati** | Nessuno | **Flap (`0°→+40°`) + Alettone via Cloche (`±28°`)** |
| **Volume ingombro plastica (`sx>=4`)** | 11,04M LDU³ (484 pz) | **9,91M LDU³** (**520 pz** con 2 comandi completi) |
| **Totale modello (culla + rig + ala)** | — | **660 pezzi (98 lotti BrickLink)** |
| **Collisioni (Voxel / Studio 3D / Kinematic)** | 0 / — / — | **0 / 0 / 0** (verificato su tutto l'arco `0..40°` e `±28°`) |
| **Errori catalogo Rebrickable** | 0 | **0** |

---

## Uso in BrickLink Studio (`.mpd` a 9 Submodel)
Apri [`macchi_m33_v5_wing_lab.mpd`](macchi_m33_v5_wing_lab.mpd) in BrickLink Studio per avere **9 submodel separati**:
- Clicca uno dei **3 pannelli** (`sub_pannello_interno`, `sub_pannello_rinvio`, `sub_pannello_esterno`) e usa **Hide (`L`)** oppure spostali verso l'alto per aprire l'ala come uno spaccato meccanico.
- Clicca **`sub_flap`** (oppure **`sub_cloche`**, **`sub_albero_alettone_int`**, **`sub_alettone_est`**) e premi **`H` (Hinge)**: il perno di rotazione è già centrato esattamente sull'albero Technic!

Altri file inclusi:
- Modello interattivo 3D offline: [`macchi_m33_v5_wing_lab.html`](macchi_m33_v5_wing_lab.html)
- Render 4 viste: [`macchi_m33_v5_wing_closed_4view.png`](macchi_m33_v5_wing_closed_4view.png) (chiusa) · [`macchi_m33_v5_wing_open_4view.png`](macchi_m33_v5_wing_open_4view.png) (aperta)
- Distinta base & export BrickLink: [`macchi_m33_v5_wing_lab_bricklink.xml`](macchi_m33_v5_wing_lab_bricklink.xml) · [`macchi_m33_v5_wing_lab_bom.csv`](macchi_m33_v5_wing_lab_bom.csv)
