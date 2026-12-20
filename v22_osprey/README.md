# Bell-Boeing V-22 Osprey — 5 Studi Preliminari di Laboratorio (LEGO Technic & System)

Serie di **5 studi preliminari isolati** del convertiplano **Bell-Boeing V-22 Osprey**, progettati con struttura leggera cava a **centine, longheroni e gusci sottili rimovibili**, **scale differenziate per singolo studio**, **codifica colori da laboratorio** per funzione meccanica/avionica e **validazione rigorosa 0/0/0** (0 collisioni voxel, 0 compenetrazioni 3D OBB SAT a 15 assi, 0 colori/codici assenti dal catalogo Rebrickable `elements.csv.gz`).

> **Disegni autentici di riferimento ([`reference/`](reference/))**: tavole ingegneristiche originali del Bell-Boeing V-22 Osprey (`Osprey1.png` calibrato su scala `169.0 px/m`, vista trittico, sezione cabina 4-MFD, cinematismo mozzo/piatto oscillante tri-pala e schema trasmissione `TAGB / MWGB / PRGB`), **zero immagini fittizie generate da AI**.

---

## Quadro Riepilogativo degli Studi (`0 / 0 / 0 Clean`)

| Studio | Cartella | Scala | Dimensioni (L × P × H) | Pezzi | Lotti | Audit (Vox/OBB/Cat) | Vincoli & Esclusioni Verificate |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **1C · Trasmissione Pura 60T + Ruota Libera Automatica OEI** *(oggetto meccanico puro)* | [`s1c_mechanical_drivetrain/`](s1c_mechanical_drivetrain/) | **Banco Meccanico** | **13,9 × 30,3 × 14,0 cm** | **291** | **53** | `0 / 0 / 0` (`291/291` connessi) | **Approccio puro oggetto meccanico LEGO Technic (100% aperto e manuale, 0 gusci finti, 0 pezzi fluttuanti, verificato foro-per-foro a `0,000 LDU` su mesh ufficiali LDraw via LeoCAD)**: 2× **ralle grandi 60T `18938/18939`** autenticamente **annidate dentro i telai `64179`** (`X=±250/±290`, bloccate con 6+6 pin radiali `2780` lungo `Z`) con **albero ICDS passante al centro**, tilt irreversibile **60:1** (`2× 4716` su cuscinetti `32000`), **MWGB** aperto (`64179` su colonne `3701` allineate con jumper `15573` + supporti `32523`) con volano PTO `Orange` e **freno rotore `Red 32140`** incernierato su connettori assiali `32013` nei fori `Y` di `64179`, **TAGB `12T⊥12T`** coassiale controrotante (SX CW / DX CCW), **PRGB `3:1`** (`8T→24T`), gabbie basculanti a **ponti `32523` (`Y=106/226`) sui fori `Y` + tiranti verticali**, **2× ruote libere unidirezionali automatiche OEI** (bracci basculanti `Orange 32523` + `6542b` su `6558` in triangolo `40-40-60 LDU` + arresto `Blue 32140` a doppio pin, indipendenti dalla gravità `0°→90°`, zero elastici) · **No ala, no pale, no spinner** |
| **1B · Trasmissione Classica LEGO** *(studful)* | [`s1b_classic_drivetrain/`](s1b_classic_drivetrain/) | **~1:18** | **17,8 × 49,6 × 9,3 cm** | **405** | **56** | `0 / 0 / 0` | **100% componenti classici LEGO Technic (ZERO liftarm)**: mattoncini forati `3703/3701/3700`, piastre `3738/3709`, PRGB a 2 stadi `8T→24T` (`9:1`), TAGB `20T⊥20T`, cardani `61903`, tilt autofrenante a **vite senza fine `4716→24T`** (`24:1`), freno MWGB **`40T`** · **No ala, no rotori** |
| **1 · Nacelle & Trasmissione** *(studless)* | [`s1_nacelles_drivetrain/`](s1_nacelles_drivetrain/) | **~1:22** | **18,8 × 46,4 × 8,3 cm** | **296** | **48** | `0 / 0 / 0` | Motori interni `AE1107C` + trasmissione passante `TAGB–MWGB–PRGB` · **Senza ala, senza rotori/mozzo/spinner** |
| **2 · Fusoliera & Coda H** | [`s2_fuselage_tail/`](s2_fuselage_tail/) | **~1:25** | **68,0 × 24,0 × 11,2 cm** | **1.241** | **61** | `0 / 0 / 0` | Scheletro a **12 centine ad anello F1–F12** + 4 longheroni + coda bi-deriva H · **Senza ala (solo sella Orange), portellone posteriore chiuso fisso non apribile** |
| **3 · Semiala & Flaperoni FBW** | [`s3_wing_flaperons/`](s3_wing_flaperons/) | **~1:15** | **16,0 × 35,2 × 7,0 cm** | **416** | **68** | `0 / 0 / 0` | Scatola alare 2 longheroni + 7 centine + flaperoni interno/esterno indipendenti · **Puro Fly-By-Wire locale (nessuno stick/rinvio alla cabina)** |
| **4 · Cabina Piloti Isolata** | [`s4_cockpit/`](s4_cockpit/) | **~1:14** | **19,2 × 14,4 × 7,4 cm** | **405** | **70** | `0 / 0 / 0` | Doppi sedili corazzati, **4 MFD**, doppi ciclici e doppie manette **TCL**, canopy trasparente · **Modulo isolato (bus FBW terminato su paratia)** |
| **5B · Comandi Rotore Classico LEGO** *(catena cinematica chiusa)* | [`s5b_classic_rotor_controls/`](s5b_classic_rotor_controls/) | **~1:10** | **14,4 × 16,4 × 23,0 cm** | **196** | **59** | `0 / 0 / 0` | **Catena cinematica 100% interconnessa pezzo-per-pezzo (`196/196` parti connesse, 0 fluttuanti)**: doppio cuscinetto albero `3709`, manovella `24T → 12T⊥20T`, collettivo guidato (`24T → 8T 3647 → cremagliera 3743` su asta guida + forcella `32316`), joystick `61903` → **bilanciere/tirante Pitch & albero di torsione Roll** → 2 bielle sferiche `32005a` → telaio `Blue` incernierato su ralla 28T `99009/99010` + sfera `53585` + stella `Yellow 32125/6632` + asta trascinamento → 3 bielle `32293` → squadrette `6536` → **cuscinetti passo `32013`** su mozzo `44374` → **3 pale `99012` calettate assialmente** · **No motore/nacelle/spinner** |
| **5 · Rotore Ciclico & Collettivo** *(studless)* | [`s5_rotor_swashplate/`](s5_rotor_swashplate/) | **~1:10** | **31,5 × 27,3 × 13,8 cm** | **121** | **27** | `0 / 0 / 0` | Piatto fisso `Blue`, piatto rotante `+14,04° Yellow`, collettivo `Orange`, 3 bielle `Red`, 3 servocomandi `Green` · **Senza motore, senza nacelle, senza ogiva/spinner** |

---

## Dashboard 3D Interattiva Unificata (WebGL1)

- **Visualizzatore unificato a 8 tab**: [`v22_osprey_5_studies_lab.html`](v22_osprey_5_studies_lab.html)
- Funzionalità per ogni studio:
  - Toggle istantaneo **Chiuso / Spaccato (*Cutaway*)** e attivazione/disattivazione dei singoli sotto-assiemi `.mpd`.
  - **Studio 1C (Trasmissione Pura 60T + Ruota Libera Automatica OEI)**: Simulazione cinematica completa: **Tilt 60:1** (`0° → 90°`) tramite manovella Blue `24T` e doppie viti senza fine `4716` sulle **ralle cave 60T `18938/18939`** con **ICDS passante al centro**, **ruote libere unidirezionali automatiche OEI** (spegni Motore SX o DX → il braccio `Orange` si apre **automaticamente** di `+16,6°` contro l'arresto `Blue` separando l'ingranaggio folle `6542b` dal `PRGB` con zero attrito mentre l'altro motore trascina entrambi i rotori controrotanti SX CW / DX CCW via `ICDS`!), **freno rotore MWGB** (`Red`) e `PRGB 3:1`.
  - **Studio 5B (Comandi Rotore Classico LEGO — Catena Chiusa)**: Cinematica accoppiata reale su **tutti gli anelli della catena**: **Collettivo** (volantino `24T` → pignone `8T` → cremagliera `3743`/carrello su asta guida → forcella `32316` → ralla 28T + `53585`), **Ciclico Pitch/Roll** (joystick `61903` → bilanciere/tirante `32316` + rinvio `6536` per Pitch, albero torsione `3708` su doppi cuscinetti per Roll → 2 bielle `32005a` → piatto fisso `Blue`), **Rotazione Rotore** (manovella `1,67×` → `12T⊥20T` → albero + asta trascinamento + stella `32125/6632` + 3 bielle `32293` + 3 squadrette `6536` + variazione passo reale sulle 3 pale `99012` nei cuscinetti `32013`).
  - **Studio 1B (Trasmissione Classica LEGO)**: Ingranaggi dentati 3D animati con rapporti meccanici reali (`AE1107C 9× → PRGB -3× → Rotore/Cardano 1× → Freno 40T 1,67×`) + manovella tilt **24:1** accoppiata alle viti senza fine `4716` (`0° → 90°`).
  - **Studio 1**: Tilt continuo delle nacelle `0° → 90°` attorno a `(Y=150, Z=20)` e rotazione concentrica di alberi e coppie coniche.
  - **Studio 2**: Sezionatore longitudinale *Hardware Clip Z* attraverso le 12 centine `F1–F12`, la sella alare vuota e la rampa sigillata.
  - **Studio 3**: Movimentazione indipendente di Flaperon Interno (`-25°..+65°`), Flaperon Esterno (`-25°..+65°`) e bielle locali FBW.
  - **Studio 4**: Inclinazione Pitch/Roll dei doppi stick ciclici, corsa delle doppie manette `TCL` e passaggi *Trans-Clear (47)* semitrasparenti.
  - **Studio 5**: Simulazione cinematica accoppiata **Collettivo**, **Ciclico Pitch/Roll** e **Azimuth rotore** con escursione reale dei servocomandi, piatto oscillante, bielle passo e svergolamento ciclico/collettivo delle 3 pale.

---

## Legenda Colori da Laboratorio

| Colore LDraw / BrickLink | Codice | Significato Funzionale nei 5 Studi |
| :--- | :---: | :--- |
| **LBG / DBG** | `71 / 72` | Struttura primaria cava (centine, longheroni, ordinate, banchi di prova) |
| **White** | `15` | Gusci aerodinamici e carenature sottili rimovibili con 1 clic (*cutaway*) |
| **Red** | `4` | Motori turboshaft `AE1107C` / manovelle motore & freno rotore MWGB `32140` (S1/S1C), Flaperoni mobili (S3), bielle passo/squadrette (S5/S5B) |
| **Yellow** | `14` | Coppie coniche e trasmissioni `32270` (S1/S1C/S5B), flange rotore (S1C), piatto rotante / estremità pale (S5/S5B), aste attuatori FBW (S3) |
| **Blue** | `1` | Manovella/supporti tilt `4716`/`32000` & arresti ruota libera `32140` (S1/S1C), attuatori locali FBW (S3), piatto oscillante fisso non-rotante (S5/S5B) |
| **Orange** | `25` | Bracci basculanti ruota libera OEI `32523` & volano PTO MWGB (S1C), sella ala vuota (S2), bus ottico FBW (S3/S4), cremagliera Collettivo (S5/S5B) |
| **Green / Lime** | `2 / 27` | Calcolatori FCC & 4 Display `MFD` vetro-cabina (S3/S4), comandi e tiranti piatto ciclico (S5/S5B) |
| **Trans-Clear** | `47` | Vetratura anteriore `3823` e lucernari superiori cabina (S4) |

---

## Sotto-assiemi MPD & File Generati

Ogni sottocartella `v22_osprey/sX_*/` contiene:
- `*.mpd` (file multi-submodel BrickLink Studio / LeoCAD) e `*.ldr` piatto
- `*_bricklink.xml` e `*_bom.csv` (distinta base verificata su Rebrickable)
- `*_closed_4view.png` e `*_open_4view.png` (render ortografici + isometrico chiuso e spaccato)
- `*_viewer_data.json` (dati 3D + OBB)

### Rigenerazione da sorgenti Python
```bash
python3 src/v22/build_s1c_mechanical_drivetrain.py
python3 src/v22/build_s1b_classic_drivetrain.py
python3 src/v22/build_s1_nacelles_drivetrain.py
python3 src/v22/build_s2_fuselage_tail.py
python3 src/v22/build_s3_wing_flaperons.py
python3 src/v22/build_s4_cockpit.py
python3 src/v22/build_s5_rotor_swashplate.py
python3 src/v22/build_s5b_classic_rotor_controls.py
python3 src/v22/build_v22_lab_dashboard.py
```
