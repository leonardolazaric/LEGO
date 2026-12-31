# AW609 / BA609 — Riferimenti Tecnici Meccanica (Comandi Rotore & Trasmissione di Potenza)

Raccolta verificata di disegni tecnici ufficiali **Agusta / Bell / Leonardo / NASA** e **brevetti USPTO/EPO** — complementari alla *Tavola 4/4* — focalizzati sulla comprensione cinematica per la ricostruzione in **LEGO Technic**.

---

## Tavola 5 — Catena Comandi Rotore (Swashplate, Attuatori, Gimbal & $\delta_3$)

![Tavola 5 — Catena Comandi Rotore AW609/BA609](aw609_sheet5_rotor_controls.png)

### Pannelli HD estratti (`extracted/rotor_controls/`)
1. [`01_agusta_ba609_rotor_swashplate_cad.png`](extracted/rotor_controls/01_agusta_ba609_rotor_swashplate_cad.png) (*ICAS 2004, A. Caporaletti — Agusta*): CAD 3D della testa rotore BA609 senza ogiva: *mast*, piatto ciclico fisso/rotante (*swashplate*), 3 *pitch links* verticali, giunto cardanico omocinetico (*gimbal CV joint*), giogo tripala (*yoke*) con cuscinetti elastomerici e *slip-ring* de-icing.
2. [`02_erf_ba609_nacelle_actuators_cad.png`](extracted/rotor_controls/02_erf_ba609_nacelle_actuators_cad.png) (*ERF 2002, Fenny & Curd — Bell/Smiths*): Vista CAD della **gondola sinistra (LH Nacelle)** con posizione fisica reale di **Collective Actuator** (3 cilindri in parallelo, lato superiore PRGB) e **Longitudinal Actuator** (ciclico longitudinale, a ~90°).
3. [`03_erf_ba609_itfv_collective_cad.png`](extracted/rotor_controls/03_erf_ba609_itfv_collective_cad.png) (*ERF 2002, Fig. 4*): Evoluzione **ITFV Collective Actuators** — 3 cilindri in parallelo con staffa rigida e bilanciere a L (*bellcrank*) che trasla il piatto ciclico lungo il mast.
4. [`04_nasa_699_aw609_rotor_exploded.png`](extracted/rotor_controls/04_nasa_699_aw609_rotor_exploded.png) (*NASA TM-20210021871, Bell Model 699 = rotore destro AW609*): Esploso ufficiale del mozzo: giunto CV (*gimbal*), *hub* rigido nel piano con 3 bracci (*yoke*) e cuscinetti elastomerici, radice pala cava e ogiva/*skirt fairings* con asole di flappeggio.
5. [`05_nasa_ttr_swashplate_mast_cutaway.png`](extracted/rotor_controls/05_nasa_ttr_swashplate_mast_cutaway.png) (*NASA TM-20210021871, Fig. 7–8*): Sezione dell'albero rotore cavo (*rotor mast*), tubo di supporto/guida del piatto ciclico (*swashplate support tube*) e cuscinetti reggispinta.
6. [`06_bell_patent_delta3_gimbal_hub.png`](extracted/rotor_controls/06_bell_patent_delta3_gimbal_hub.png) (*US20080292468A1 — Bell Helicopter*): Geometria dell'angolo **$\delta_3 = -15^\circ$**, asse di flappeggio del gimbal, asse passo (PCA), *pitch horn* e sezione verticale dello *yoke*.
7. [`07_bell_patent_swashplate_scissors.png`](extracted/rotor_controls/07_bell_patent_swashplate_scissors.png) (*US20150122953A1 & US3841586A — Bell Helicopter*): Piatto ciclico tiltrotor (anello fisso + rotante), *pitch links* e compasse di trascinamento (*scissor/drive links*).
8. [`08_aw609_morphing_flight_controls.png`](extracted/rotor_controls/08_aw609_morphing_flight_controls.png) (*AgustaWestland 2012*): Allocazione comandi AW609 tra **Helicopter Mode** e **Airplane Mode**.

### Specifiche Meccaniche Chiave della Catena Rotore AW609
| Parametro | Valore reale AW609 (NASA Model 699 / Bell) |
|---|---|
| Numero pale / Diametro | `3` pale / `7,92 m` (`26,0 ft`) |
| Regime rotore (Helicopter / Airplane) | `569 rpm` (100%) / `478 rpm` (84%) |
| Escursione passo collettivo | `~61,5°` totali (da hover a crociera 275 kt) |
| Gradi di libertà swashplate AW609 | **2 DOF: Collettivo + Ciclico Longitudinale** *(nessun ciclico laterale!)* |
| Escursione flappeggio gimbal | `±11°` (con finecorsa elastico) |
| Precono (*precone*) / $\delta_3$ | `2,75°` / `-15°` |
| Rollio in Hover / Crociera | Collettivo differenziale DX–SX / Flaperons alari |
| Beccheggio in Hover / Crociera | Ciclico longitudinale simmetrico / Equilibratore coda a T |
| Imbardata in Hover / Crociera | Ciclico longitudinale differenziale / Spinta differenziale (*Rudderless*) |

---

## Tavola 6 — Trasmissione di Potenza (PRGB, TAGB, MWGB, ICDS) & Conversione Nacelle (PCA)

![Tavola 6 — Trasmissione di Potenza e Conversione Nacelle AW609/BA609](aw609_sheet6_powertrain_tilt.png)

### Pannelli HD estratti (`extracted/powertrain_tilt/`)
1. [`01_agusta_ba609_drive_system_cad.png`](extracted/powertrain_tilt/01_agusta_ba609_drive_system_cad.png) (*ICAS 2004, A. Caporaletti — Agusta*): CAD 3D della catena di potenza in gondola: turbina **PT6C-67A**, scatola riduzione **PRGB**, rinvio **TAGB** sull'asse di basculamento e **albero di interconnessione alare (ICDS)**.
2. [`02_agusta_ba609_nacelle_tilt_pca.png`](extracted/powertrain_tilt/02_agusta_ba609_nacelle_tilt_pca.png) (*ICAS 2004, Fig. 23*): CAD 3D del meccanismo di inclinazione nacelle in **Airplane Mode (`0°`)** e **Helicopter Mode (`95°`)**: attuatore **PCA** a doppia vite telescopica sullo *spindle* + **Interconnect Drive Train** nel bordo d'attacco alare.
3. [`03_bell_US5054716_full_drivetrain_iso.png`](extracted/powertrain_tilt/03_bell_US5054716_full_drivetrain_iso.png) (*US5054716A, Fig. 1 — Bell Helicopter*): Assonometria completa della trasmissione tiltrotor tra le due gondole: motori → PRGB → TAGB → albero alare in 4 tronchi → **MWGB** centrale.
4. [`04_bell_US5054716_tagb_bevel_section.png`](extracted/powertrain_tilt/04_bell_US5054716_tagb_bevel_section.png) (*US5054716A, Fig. 2–3*): Pianta alare e **sezione della coppia conica spiroidale (TAGB)** coassiale al perno cavo (*spindle*) di basculamento della gondola.
5. [`05_bell_US5054716_mwgb_gear_schematic.png`](extracted/powertrain_tilt/05_bell_US5054716_mwgb_gear_schematic.png) (*US5054716A, Fig. 4*): Schema cinematico a ruote dentate della **MWGB centrale**: albero passante continuo, prese di forza accessori e **freno rotore** (`ROTOR BRAKE`).
6. [`06_bell_US6247667_pca_retract_extend.png`](extracted/powertrain_tilt/06_bell_US6247667_pca_retract_extend.png) (*US6247667B1 / EP1200307B1, Fig. 2–3 — Bell Helicopter*): Attuatore **PCA** retratto (`0°`) ed esteso (`95°`) con vite a ricircolo telescopica a 2 stadi.
7. [`07_bell_US6247667_pca_mech_schematic.png`](extracted/powertrain_tilt/07_bell_US6247667_pca_mech_schematic.png) (*US6247667B1, Fig. 4*): Schema meccanico completo del sistema di conversione sincronizzato (2 PCA, 2 differenziali planetari, motori primari/backup, frizioni/freni, albero sincronizzatore alare).
8. [`08_erf_drivetrain_topo_and_ba609_prgb.png`](extracted/powertrain_tilt/08_erf_drivetrain_topo_and_ba609_prgb.png) (*ERF 2025 + EP1539573B1 Fig. 6*): Topologia dinamica della trasmissione a gondola basculante (Config. 2 = XV-15 / V-22 / AW609) + gruppo **PT6C-67A / PRGB / spindle** specifico del BA609.

---

## Mappatura Diretta per la Ricostruzione in LEGO Technic

| Sottosistema Reale AW609 | Equivalente Cinematica LEGO Technic Consigliata |
|---|---|
| **ICDS (Albero interconnessione alare)** | Asse Technic continuo ad **alta velocità / bassa coppia** dentro il cassone alare che sincronizza i due rotori controrotanti tramite motore/i centrali in fusoliera/MWGB. |
| **TAGB sullo Spindle** | Coppia di **bevel gear 12T/20T** (o 16T/16T con supporto coassiale) sullo **stesso asse di rotazione della gondola** per ruotare `0°–95°` con rotori in moto continuo. |
| **PRGB (Riduzione in gondola)** | Riduzione finale **a valle della TAGB** (es. `12T→20T` o riduttore planetario vicino al rotore) così l'albero alare lavora a bassa coppia senza torcersi. |
| **Conversione Nacelle (PCA `0°–95°`)** | **Attuatori lineari LEGO (LA / Mini-LA)** inclinati dietro/sotto lo spindle, pilotati da un **secondo albero sincronizzatore nel bordo d'attacco alare** con vite senza fine (autobloccante). |
| **Swashplate 2-DOF AW609** | **Solo Collettivo + Ciclico Longitudinale**: anello fisso/rotante su slitta assiale (collettivo) e imperniato su **un solo asse trasversale** (ciclico longitudinale), azionato da 2 leveraggi lungo la PRGB come in Tavola 5 (`02`, `03`). |
| **Mozzo Gimbal Tripala** | Mozzo a 3 vie (`120°`) su **giunto universale (`61903` / `9244`)** con limitatore a `±11°`, pale con asse di passo e *pitch horn* sfalsato per i 3 *pitch links* verticali (`01`, `04`, `06`). |

---

## Fonti PDF Locali (`pdfs/`) e Link Originali

- [`icas2004_596_ba609.pdf`](pdfs/icas2004_596_ba609.pdf) & [`icas2004_caporaletti_ba609.pdf`](pdfs/icas2004_caporaletti_ba609.pdf) — Agusta / ICAS 2004 ([Paper](http://www.icas.org/icas_archive/ICAS2004/PAPERS/596.PDF), [Slides](http://www.icas.org/media/pdf/ICAS%20Congress%20General%20Lectures/2004/B.%20ICAS%202004-Caporaletti.pdf))
- [`erf_ba609_collective_actuator.pdf`](pdfs/erf_ba609_collective_actuator.pdf) — Bell & Smiths / ERF 2002 ([ERF DSpace](https://dspace-erf.nlr.nl/server/api/core/bitstreams/0adab7e2-08bb-47c9-8395-eb342580d710/content))
- [`nasa_tm2021_699_aw609_rotor.pdf`](pdfs/nasa_tm2021_699_aw609_rotor.pdf), [`nasa_ttr_2018.pdf`](pdfs/nasa_ttr_2018.pdf), [`nasa_ttr_699_vertical_climb.pdf`](pdfs/nasa_ttr_699_vertical_climb.pdf) — NASA Ames Model 699 / AW609 Rotor ([TM-20210021871](https://rotorcraft.arc.nasa.gov/Publications/files/Acree%20TM-20210021871_FINAL.pdf))
- [`aw_path_tiltrotor_2012.pdf`](pdfs/aw_path_tiltrotor_2012.pdf) — AgustaWestland (2012) ([PDF](https://www.aofs.org/wp-content/uploads/2012/11/121122.11-AW-path-to-new-generation-tiltrotor1.pdf))
- [`erf_2025_aw609_drivetrain.pdf`](pdfs/erf_2025_aw609_drivetrain.pdf), [`erf_civil_tiltrotor.pdf`](pdfs/erf_civil_tiltrotor.pdf), [`erf_interconnecting_shaft.pdf`](pdfs/erf_interconnecting_shaft.pdf), [`erf_ata_leonardo.pdf`](pdfs/erf_ata_leonardo.pdf) — ERF DSpace
- [`ansv_final_report_n609ag.pdf`](pdfs/ansv_final_report_n609ag.pdf) — ANSV Final Report AW609 N609AG
- **Brevetti Bell Helicopter Textron**:
  - [`patent_US5054716A_tiltrotor_drive_system.pdf`](pdfs/patent_US5054716A_tiltrotor_drive_system.pdf) ([Google Patents](https://patents.google.com/patent/US5054716A/en))
  - [`patent_US6247667B1_pylon_conversion.pdf`](pdfs/patent_US6247667B1_pylon_conversion.pdf) ([Google Patents](https://patents.google.com/patent/US6247667B1/en))
  - [`patent_EP1200307B1_conversion_actuator.pdf`](pdfs/patent_EP1200307B1_conversion_actuator.pdf) ([Google Patents](https://patents.google.com/patent/EP1200307B1/en))
  - [`patent_US20080292468A1_gimbaled_hub.pdf`](pdfs/patent_US20080292468A1_gimbaled_hub.pdf) ([Google Patents](https://patents.google.com/patent/US20080292468A1/en))
  - [`patent_US20150122953A1_swashplate_drive_link.pdf`](pdfs/patent_US20150122953A1_swashplate_drive_link.pdf) ([Google Patents](https://patents.google.com/patent/US20150122953A1/en))
  - [`patent_US3841586A_swashplate_scissors.pdf`](pdfs/patent_US3841586A_swashplate_scissors.pdf) ([Google Patents](https://patents.google.com/patent/US3841586A/en))
  - [`patent_EP1539573B1_ba609_engine_mount.pdf`](pdfs/patent_EP1539573B1_ba609_engine_mount.pdf) ([Google Patents](https://patents.google.com/patent/EP1539573B1/en))
  - [`patent_EP2626302B1_swashplate_actuators.pdf`](pdfs/patent_EP2626302B1_swashplate_actuators.pdf) ([Google Patents](https://patents.google.com/patent/EP2626302B1/en))
