# Project Rules — `leonardolazaric/LEGO`

Queste regole si applicano automaticamente a tutte le conversazioni su questo repository.

## 1. Manuale e Libreria di Riferimento
- Per la conversione 3D → LEGO, seguire integralmente [`docs/LEGO_AIRCRAFT_3D_TO_CAD_MANUAL.md`](docs/LEGO_AIRCRAFT_3D_TO_CAD_MANUAL.md) (Metodo D + Architettura **Core & Shells**).
- Per modelli compatti / minifigure-scale (`larghezza fusoliera ≤ 8 stud`), usare gli idiomi SNOT parametrici in [`src/snot_idioms.py`](src/snot_idioms.py) invece dell'affettatura a mattoni.

## 2. Vincolo Assoluto — Sensore Chiuso sul Render Reale (Regola Ferrea #7)
- Ogni metrica geometrica (`IoU`, `Area Dislocata`, `Strip-by-Strip`, `Wingtip IoU`, `Aspect Ratio`, `HD95`) e ogni overlay di verifica **DEVE** essere calcolato esclusivamente sulla maschera pixel del **render ortografico reale di LeoCAD** (`leocad --viewpoint <view> --orthographic`) oppure sui triangoli reali `.dat` esportati dal `.mpd`.
- È **vietato** sostituire il modello LEGO con poligoni 2D disegnati a mano o sagome derivate/idealizzate per velocizzare il calcolo: se il render reale non è stato generato, la metrica non è valida.

## 3. Metriche Locali Obbligatorie (Anti-Appiattimento)
- Non affidarsi mai alla sola area totale o IoU globale. Verificare sempre anche:
  - **Strip-by-Strip Local Proportions** (`10–20` strisce lungo l'asse principale: `Strip Err Medio` e `Strip Err Max`);
  - **End-Zone / Wingtip IoU** (20% esterno delle estremità);
  - **Errore Aspect Ratio (`ΔAR %`)** e **HD95**.

## 4. Gate Pre-Resoconto — Auto-Calibrazione Orientamenti (Zero Difetti Macroscopici)
- Prima di mostrare un render o un resoconto all'utente, se l'ispezione visiva evidenzia un pezzo asimmetrico ruotato male (es. `90°`/`180°` su wedge, quarter-round `30565`, curved slope) o una fessura evidente, **NON riportarlo "con nota"**: eseguire subito uno sweep automatico sui 4 orientamenti `(0°, 90°, 180°, 270°)` misurando la metrica locale sul render reale LeoCAD e fissare il risultato pulito prima di rispondere.

## 5. Lingua e Stile
- Rispondere sempre in italiano, in modo conciso e tecnicamente onesto.
