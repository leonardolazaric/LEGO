# Leonardo AW609 — Workflow Ingegneristico di Progettazione Meccanica LEGO Technic (Handoff per Chat Nacelle)

Questo documento riassume integralmente il **workflow metodologico, gli strumenti di verifica, i vincoli fisici e le lezioni apprese** nella chat dedicata alla meccanica della testa rotore AW609, affinché la chat dedicata alla **nacelle e alla scocca aerodinamica** possa integrare il sottogruppo senza regressioni né compenetrazioni.

---

## 1. Filosofia di Progetto e Regole Ferree

1. **100% Costruibile Fisicamente (Zero "Giunti Magici"):**
   - Ogni connessione è verificata **foro-perno (`round↔round`)**, **croce-croce (`axle↔axle`)** o **giunto sferico (`6628/2736 ↔ 6610/32293`)** direttamente contro le geometrie ufficiali LDraw `.dat` in `complete.zip`.
   - È vietato usare compenetrazioni "logiche" o flessioni elastiche della plastica per chiudere anelli cinematici: ogni meccanismo deve chiudere con **`0,0000 mm` di errore geometrico** su tutti i gradi di libertà.
   - Ogni pezzo e colore è verificato contro il catalogo reale Rebrickable (`scratch/catalog/elements.csv.gz`) — uniche eccezioni note e attese: i 3 sottoparti LDraw `92694 / 92695 / 92696` che insieme compongono l'attuatore ufficiale `92693c01` venduto premontato.
2. **Albero Motore Centrale Sempre Plumb Verticale:**
   - Il *rotor mast* centrale (`3706 + 6538b + 3708 + 6538b + 3707`) **non si inclina mai** con il piatto ciclico né con il gimbal: ruota esclusivamente attorno al proprio asse `Y`.
   - Sia la culla blu non-rotante sia la finestra gialla rotante dello swashplate mantengono un'apertura libera di **`±40 × ±40 LDU`** attorno al mast (`+1,93 .. +2,50 mm` di gioco continuo anche a `±8°` di ciclico).
3. **Sensore Chiuso su Mesh Reali `.dat` (Regola Ferrea #7 & Gate #4):**
   - Nessuna distanza o clearance viene stimata "a occhio" o con bounding box approssimati: ogni verifica di collisione, ogni render HD (`leocad --orthographic` / 3/4) e l'Explorer 3D WebGL1 usano **esclusivamente i triangoli reali ufficiali LDraw `.dat`**.
   - Prima di considerare valido qualsiasi passo, si applica il **Gate Pre-Resoconto**: ispezione visiva dei render LeoCAD + audit di connettività `N/N` (`0` pezzi flottanti) + audit clearance reali `.dat` + verifica di parità numerica JS-vs-Python dell'Explorer 3D.

---

## 2. Sequenza Incrementale del Workflow (5 Fasi Validate)

### Fase 1 — Studio CAD Ufficiali AW609 & Confronto V-22
- Raccolta e analisi delle tavole tecniche ufficiali Agusta / Bell / Leonardo / NASA (`aw609/reference/`):
  - **Tavola 5 (`rotor_controls`):** Swashplate **2-DOF** reale (solo Collettivo + Ciclico Longitudinale, *nessun ciclico laterale*), angolo $\delta_3 = -15^\circ$, gimbal esagonale con 3 *drive links* a biscotto (*dog-bones*) appoggiati al mozzo superiore, e **piano attuatore ciclico non ortogonale (`~65°–70°`)** rispetto all'asse di basculaggio del piatto.
  - **Tavola 6 (`powertrain_tilt`):** Catena di potenza `PT6C-67A → PRGB → TRGB/TAGB (spindle) → ICDS → MWGB` + attuatore di conversione `PCA` separato.
- Allineamento con le soluzioni già collaudate sul V-22 (`src/v22/`): attuatori lineari Mini-LA `92693c01`, motori elettrici compatti PF Medium `58120`, ruota libera automatica OEI (`40-40-60 LDU`) per la trasmissione di coppia.

### Fase 2 — Validazione Separata del Gimbal di Flappeggio (`test_aw609_flapping_gimbal.py`)
- Costruzione del meccanismo di flappeggio puro senza comandi pala per validare la cinematica reale LEGO:
  - *Splined Trunnion* su albero verticale (`2× 44374` + `3× 2736` sfalsati di `Δφ = 46,567°`).
  - *Yoke Esagonale Rigido* a centro aperto (`6× 10288` + `6× 4519` + `3× 6628`).
  - `3×` Biscottini `6610` (`L = 60,00000 LDU`) risolti con **Newton-Raphson 3×3** su `(yaw, dx, dz)` per ottenere `0,00000 mm` di allungamento su qualsiasi `(FlapPitch, FlapRoll) ∈ [±8°, ±8°]`.

### Fase 3 — Swashplate 2-DOF + Audit Adattivo Discreto 4D (`test_aw609_cyclic_and_gimbal.py` & `audit_aw609_4d_clearance.py`)
- Aggiunta del piatto basculante `28T` (`99009 / 99010`) comandato da **2 perni** (perno fisso su `X` + perno mobile sull'attuatore).
- Esecuzione di un **campionatore adattivo discreto 4D** su griglia `9×9×5×5 = 2.025` configurazioni (`FlapPitch × FlapRoll × Cyclic × Azimuth`) in 3 stadi `S1 → S2 → S3` **senza interpolazioni** per coppia di sottogruppi, identificando con esattezza le zone di minimo gioco (report `aw609_4d_clearance_report.md` e mappe per coppia `*_own.png`).

### Fase 4 — Testa Rotore Completa 5-DOF + Correzione Angolo Ciclico Reale `67,38°` (`build_aw609_full_rotor_head.py`)
- **Collettivo posteriore:** motore `58120 #2` → bevel `12T` → `92693 #2` → doppio Bellcrank verde `2× 32526` → Drag-Link rigido verticale `32523` (`40,000 LDU`, bisezione esatta `β_coll`) → **Slitta Elevatrice Verde** su 4 guide verticali `3707` (`ΔY = ±20 LDU` → `±30°` di passo collettivo, `60°` totali!).
- **Ciclico anteriore inclinato a `67,38°` (`22,62°` skew):**
  - Bloccato sulla griglia LEGO con il **triangolo pitagorico esatto `5-12-13`** (`ΔX = 100`, `ΔZ = 240`, ipotenusa `260,00000 LDU` = 13 passi su trave `32278` 15L) → errore griglia **`0,00000 mm`**.
  - Collegato alla culla blu tramite un **Giunto Cardanico Sferico-Cilindrico 3-DOF** (`3749` Rollio `Z` + `3749` Imbardata `Y` + asse rosso `3706` con scorrimento assiale `-0,55..+0,31 mm` per il pistone `92696`) che mantiene ortogonalità esatta **`90,00000°`** sull'asse trunnion con zero flessione plastica.
- **3 Pale con Pitch Horn arancioni (`32523`) + `3× 32293` (`L = 160,000 LDU`):** bisezione esatta per ciascuna pala `k ∈ {0, 1, 2}` (`err = 0,0000 mm`).

### Fase 5 — Export Bundle `.dat` & Explorer 3D WebGL1 con Parità Numerica (`build_aw609_rotor_explorer_html.py`)
- Estrazione automatica di tutte le **34 mesh ufficiali `.dat` (`47.634` triangoli reali)** e delle **317 istanze** raggruppate per corpo rigido cinematico in `aw609_full_head_kinematics_and_meshes.json`.
- Generazione dell'Explorer 3D standalone `aw609_rotor_head_3d_explorer.html` (gzip+base64, 60 FPS WebGL1, 5 slider + Play/Pause + toggle layer + preset camera **"Vista 67° Skew"**).
- **Test automatico di parità 5D (Node.js vs Python):** confronto matrice `4×4` per matrice `4×4` di tutti i **`317 / 317` pezzi** in posa combinata 5D (`Coll=+15°, Cyc=+6°, FP=+6°, FR=-6°, Az=45°`) → `max_t_err = 0,000265 mm`, `max_R_err = 0,000005`.

---

## 3. Come Usare Questo Gruppo nell'Altra Chat (Integrazione Nacelle)

### File Pronti nel Repository (`leonardolazaric/LEGO`)
| File | Ruolo |
|---|---|
| `src/aw609/common_609.py` | Libreria parti LDraw, matrici di orientamento, `audit_physical_connectivity` e verifica catalogo Rebrickable |
| `src/aw609/build_aw609_full_rotor_head.py` | Generatore parametrico 5-DOF `build_full_rotor_head(coll, cyc, fp, fr, az)` + export `.ldr`, bundle JSON e 6 render LeoCAD |
| `src/aw609/build_aw609_rotor_explorer_html.py` | Generatore dell'Explorer 3D WebGL1 standalone |
| `aw609/m1_mechanics_bench/full_rotor_head/aw609_full_rotor_head_0deg.ldr` | File LDraw `.ldr` pronto da importare in posa neutra (`0°`) |
| `aw609/m1_mechanics_bench/full_rotor_head/aw609_full_rotor_head_combined.ldr` | File LDraw `.ldr` in posa combinata (`Coll +15°, Cyc +6°, Flap +6°`) |
| `aw609/m1_mechanics_bench/full_rotor_head/aw609_full_head_kinematics_and_meshes.json` | Bundle completo `.dat` + datums cinematici per simulazioni o merge 3D |
| `aw609/docs/AW609_ROTOR_HEAD_MODEL_AND_KINEMATICS.md` | Specifica tecnica completa di quote, inviluppi 5D spazzati, punti di fissaggio nacelle, BOM 317 pz ed equazioni cinematiche |

### Comandi Rapidi di Rigenerazione e Verifica
```bash
# 1. Rigenera modelli .ldr, bundle .dat JSON e 6 render HD LeoCAD + audit 317/317
python3 -u src/aw609/build_aw609_full_rotor_head.py

# 2. Rigenera l'Explorer 3D WebGL1 standalone
python3 -u src/aw609/build_aw609_rotor_explorer_html.py
```

### Regole Chiave per Costruire la Nacelle Attorno a Questo Modulo
1. **Non invadere mai gli inviluppi 5D spazzati** riportati in `AW609_ROTOR_HEAD_MODEL_AND_KINEMATICS.md` (in particolare: la slitta verde sale/scende di `±20 LDU`, il motore ciclico `58120 #1` sporge sul lato `-X / -Z` inclinato a `22,62°`, il motore collettivo `58120 #2` sporge sul lato `-X / +Z`, e le 3 aste `32293` + anello rotante spazzano un cilindro fino a `R ≈ 161 LDU` attorno al mast).
2. **Usa la sezione `Stationary Stand` come interfaccia strutturale:** la nacelle (e la futura PRGB sottostante) si imbullona rigidamente sui longheroni e sulle traverse `Y = 20 / 40 LDU` della base stazionaria senza toccare alcun organo mobile.
3. **Albero Motore in Ingresso (`Y = 0`):** il mast verticale (`rotor_mast_1`, `3706` 6L) scende fino a **`(X=0, Y=0, Z=0)`** — è il punto esatto di calettamento sull'uscita superiore della **PRGB** (oggetto dello studio successivo in questa chat).
