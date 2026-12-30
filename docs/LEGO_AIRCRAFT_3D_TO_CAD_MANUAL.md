# Manuale Operativo: Conversione di un Modello 3D Aeronautico in un Modello LEGO Fisicamente Costruibile (Metodo D)

> **Come usare questo manuale in un'altra chat:**
> Allega (o incolla) questo documento insieme al tuo modello 3D (`.obj`, `.stl`, `.ac`, `.glb`, `.step`, ecc.) e scrivi:
> *"Segui integralmente questo manuale operativo (Metodo D) per convertire il modello 3D allegato in un modello LEGO fisicamente costruibile, verificato 0/0/0, 100% rigido, con audit multi-piano su mesh reale e rendering LeoCAD ispezionati visivamente."*

---

## 0. Obiettivo e Regole Non Negoziabili

Questo manuale codifica la metodologia validata nello sviluppo di modelli aeronautici LEGO complessi in scala da esposizione/tecnica (es. **MV-22B Osprey 1:17,03 — 6.479 pezzi, 4 moduli indipendenti, `0/0/0 CLEAN`, `100%` catena rigida, `EAI 86,6/100`, IoU 3-viste `85,6%`**).

### Le 7 Regole Ferree (da non violare mai)
1. **Zero "muretto di mattoni" e zero buchi**: non usare voxelizzazione grezza (brick-by-brick a scalini) né soli pannelli Technic a curvatura singola che lasciano vuoti. Applicare il **Metodo D (Patch-First Smooth Hybrid)**.
2. **Solo parti LEGO reali e colori realmente prodotti**: ogni coppia `(part_id, color_id)` deve esistere nel catalogo ufficiale LDraw/Rebrickable/BrickLink.
3. **Costruibilità fisica al 100%**: nessun pezzo fluttuante, nessun incastro "per magia", nessuna compenetrazione. Ogni modulo deve superare **`0/0/0 CLEAN`** e **`100%` in `1` sola catena meccanica rigida**.
4. **Riferimenti autentici**: usare **esclusivamente** la mesh 3D target, disegni tecnici originali (3-viste / sezioni) e foto reali del velivolo. **Mai** usare immagini divulgative generate con AI come riferimento geometrico.
5. **Audit su mesh reale `.dat`, mai su bounding box**: ogni confronto di silhouette, sezione e normali deve caricare i triangoli reali LDraw (`complete.zip`).
6. **Ispezione visiva obbligatoria**: nessun modulo è "finito" finché i rendering real-mesh (LeoCAD headless, 4 viste + Hero 3/4 + cutaway) e le heatmap di sezione non sono stati **esaminati visivamente** per individuare gradini, spigolosità, gap ottici o disallineamenti.
7. **VINCOLO ASSOLUTO — Sensore Chiuso sul Render Reale (mai poligoni approssimanti)**: nei progetti LEGO, ogni metrica geometrica (`IoU`, `Area Dislocata`, `Strip-by-Strip`, `Wingtip IoU`, `AR`, `HD95`) e ogni overlay di verifica **DEVE** essere calcolato esclusivamente sulla maschera pixel del **render ortografico reale di LeoCAD** (o sui triangoli reali `.dat` esportati dal `.mpd`). È **vietato** sostituire il modello LEGO con poligoni 2D disegnati a mano o sagome derivate/idealizzate per "fare prima": se il render reale non è stato generato, la metrica non è valida.

---

## 1. Metodologia di Modellazione: Metodo D (Patch-First Smooth Hybrid)

Il Metodo D combina la fedeltà volumetrica della scultura su mesh 3D con la pulizia estetica dei migliori modelli UCS / Brick Veteran (superfici continue, quasi 100% studless, giunzioni coerenti con le pannellature reali).

### Architettura a 4 Strati
1. **Strato 1 — Scheletro Portante Interno (Technic + System)**:
   - Longheroni principali, ordinate, paratie e telai (`64179`, `32278`, `32524`, `32525`) progettati **intorno ai volumi cavi richiesti** (cabina con sedili/comandi, vano motori/trasmissioni, stiva, vani carrello).
   - Se ci sono meccanismi mobili (superfici mobili, carrelli, eliche/rotori, rampe, cerniere), progettare **prima la cinematica reale** (ingranaggi, ralle, alberi, cuscinetti) e solo dopo vestirla con il guscio aerodinamico.
2. **Strato 2 — Macro-Patch Lisce (Superfici Primarie)**:
   - Coprire le zone a curvatura dolce con **tile grandi** (`10202` 6×6, `69729` 2×6, `87079` 2×4, `26603` 2×3) e **curved slopes larghi** (`24309` 3×2, `93606` 4×2, `15068` 2×2×2/3, `11477` 2×1, `32803` 2×2 inverted).
   - Obiettivo: **ridurre la densità di spigoli** (meno giunzioni visibili = superficie percepita più continua e realistica).
3. **Strato 3 — Pannelli SNOT e Sub-Assiemi Inclinati**:
   - Usare brick SNOT (`22885` 1×2×1⅔, `47905` 1×1 due lati, `87087` 1×1 un lato, `4070` headlight) per "fasciare" fiancate, guance del muso e raccordi pancia-fianco.
   - Per ali a freccia, diedri, derive inclinate o spalle rastremate: costruire un **sistema di riferimento locale ruotato** (con pivot reale su pin/cerniera) invece di scalettare sulla griglia ortogonale.
4. **Strato 4 — Hero Parts & Dettagli Semantici**:
   - **Parabrezza/Canopy**: preferire sempre un pezzo trasparente nativo continuo (es. `67759`, `65633`, `4176`, ecc.) o pannelli trasparenti a filo incorniciati senza "toppe" oblique posticce.
   - **Dettagli che "fanno l'aereo"**: griglie prese d'aria incassate (`2412b` nero), linee di separazione superfici mobili (alettoni/flap/timoni evidenziati da tile scuri o fessure controllate), ogive/spinner centrati su asse reale, luci di navigazione (rosso a sinistra, verde a destra), contromimetizzazione inferiore/superiore (es. DBG sopra, LBG sotto).

### 1.1 Architettura "Core & Shells" e Catalogo dei 6 Idiomi SNOT (Scala Compatta / Minifigure 1:22–1:35)

Quando la fusoliera ha larghezza `≤ 6–8 stud` (tipico dei caccia, idrocorsa e modelli minifigure-scale come il Savoia S.21F / Macchi M.33), l'affettatura a strati orizzontali produce inevitabilmente un effetto "a mattoni". In questi casi applicare l'architettura **Core & Shells** (validata sul reverse-engineering di `MOC-116736`):

1. **Separazione netta Struttura / Pelle**:
   - **Core (Spina dorsale interna)**: larga `2 stud`, composta da brick SNOT (`22885`, `87087`, `4733`, `32952`) che espongono stud su tutti e 4 i lati (`±X`, `+Y`, `-Y`).
   - **Shells (Gusci esterni 2D)**: fiancata SX, fiancata DX, chiglia inferiore e dorso vengono progettati *in piano* facendo il fitting 2D dei profili della mesh 3D con `curved slope` e `wedge plate`, e poi applicati lateralmente/inferiormente alla spina.
2. **Catalogo dei 6 Idiomi Costruttivi Parametrici** (implementati in [`src/snot_idioms.py`](file:///home/antigravity/leonardolazaric/LEGO/src/snot_idioms.py)):

| # | Idioma | Quando attivarlo dalla mesh 3D | Parti LDraw chiave | Funzione Python |
| :-: | :--- | :--- | :--- | :--- |
| **1** | **Spina SNOT Core (`2 stud`)** | Fusoliera snella (`larghezza ≤ 8 stud`) con fiancate curve | `22885`, `87087`, `4733`, `3023`, `3022` | `build_snot_spine()` |
| **2** | **Chiglia / Coda Inclinata su Cerniera** | Profilo inferiore o coda rastremata con pendenza continua `8°–20°` | `2429c01`/`2430`, `3937`/`3938`, `3020`, `11477`/`24309` | `build_hinged_keel()` |
| **3** | **Guscio Laterale Scolpito con Intagli** | Fiancate a doppia curvatura attraversate da montanti/ali | `43722`/`43723`, `41769`/`41770`, `11477`, `15068`, `93606` | `build_sculpted_side_shell()` |
| **4** | **Ala a Freccia su Cerniere + Airfoil** | Ala con angolo di freccia `3°–25°` e profilo alare arrotondato | `2429`/`2430` (pivot radice), `15068` (2×2 curved), `25269`/`30357` (tip) | `build_hinged_swept_wing()` |
| **5** | **Montanti Obliqui Fuori Griglia (Clip + Bar)** | Montanti cabane fusoliera→ala o castello motore a qualunque angolo | `60470b`, `4085d`, `60478`, `63868`, `3023` | `build_clip_bar_strut()` |
| **6** | **Deriva Sottile (`1 stud`) & Micro-Cilindri** | Timone/deriva sottile con bande colore; doppi montanti galleggianti / scarichi | `87087`, `47905`, `11477`, `64567` (lightsaber hilt), `3062b` | `build_thin_snot_fin()`, `build_twin_hilt_struts()` |

3. **Le 4 Regole di Selezione Pezzi AFOL (da applicare sopra gli idiomi)**:
   - **Giunto fisico obbligatorio su ogni `LocalFrame` ruotato**: non ruotare mai un sotto-assieme "in aria"; inserire sempre le cerniere reali (`2429`/`2430`) all'origine di rotazione e chiudere la fessura a V risultante con `wedge plate` (`41769`/`41770` o `43722`/`43723`).
   - **Piastre monolitiche vs strisce parallele**: per ali e ponti strutturali preferire sempre piastre larghe (`3030` 4×10, `3035` 4×8) invece di più file strette affiancate (`2×8`), massimizzando la rigidità flessionale e riducendo i pezzi.
   - **Matching sul raggio di curvatura reale**: quando il contorno 2D ha un arco continuo di raggio `R ≈ 3–4 stud` (es. tip alari ellittiche), usare i pezzi curvi nativi **`30565` (quarter-round 4×4)** o **`30357` (3×3)** + **`14719` (corner tile 2×2)** anziché approssimare con spezzate dritte.
   - **Attacchi funzionali integrati**: integrare direttamente i clip (`60470b`) e i punti d'aggancio del modulo successivo già nello strato strutturale del modulo ospite.
   - **Residual-Mask Fitting (lo spazio vuoto chiama il pezzo)**: per riempire un raccordo asimmetrico (es. triangolo residuo tra arco `30565` e bordo d'uscita), calcolare la maschera residua $R = \text{Target}_{2D} \setminus \text{LEGO}_{\text{corrente}}$ sul render reale LeoCAD; il bounding box e il vettore baricentro $(\Delta x, \Delta y)$ di $R$ determinano univocamente il gemello chirale (`43722` vs `43723`), l'orientamento (`0°/90°/180°/270°`) e la posizione a filo (massimizzando `IoU(pezzo, R)` + `Solidity`).

---

## 2. Fase 1 — Calibrazione della Mesh 3D, Scelta Scala e Contratto di Griglia

Prima di scrivere codice CAD, eseguire sempre uno script di ispezione della mesh 3D target:

### 2.1 Unità e Convenzioni LDraw
| Unità LEGO | LDU | Millimetri reali | Note |
| :--- | :---: | :---: | :--- |
| `1 stud` (passo orizzontale X/Z) | `20 LDU` | `8,0 mm` | Passo Technic = `20 LDU` in X, Y e Z |
| `1 plate` (passo verticale Y) | `8 LDU` | `3,2 mm` | `2,5 plate = 1 stud` (`20 LDU`) |
| `1 brick` (`3 plate`) | `24 LDU` | `9,6 mm` | `5 brick = 6 stud` (`120 LDU`) |
| **Asse Y in LDraw** | **`+Y` = GIÙ** | — | **`Y_ldraw = -Y_world`**! Lavorare internamente con `+Y = SU` e negare Y solo in export LDraw! |

### 2.2 Come Scegliere la Scala Isotropa `S` (in `LDU/metro`)
Calcolare una **singola scala isotropa `S`** (`Scala = 1 : (2500 / S)`):
1. **Vincoli hard (dimensionanti)**:
   - Se ci sono **motori elettrici / trasmissioni Technic** (es. Control+ L `22169` = `60×60×140 LDU`, XL `22172` = `100×100×140 LDU`, ralla `60T` `18938/18939` = `Ø 154 LDU`), scegliere la scala minima che li contiene dentro la sagoma reale senza deformarla.
   - Se è un modello **statico o a meccanica compatta**, ancorare la scala al **parabrezza nativo** migliore (larghezza cockpit in stud) e al **diametro ruote / eliche / ogive** disponibili nel catalogo LEGO.
2. **Regola della risoluzione "pixel-art"**:
   - Un muso/fusoliera con doppia curvatura richiede almeno **8–14 stud di larghezza** per risultare fluido con il Metodo D. Sotto i 6 stud si perdono le curvature; oltre 1,2 m di apertura alare il peso impone longheroni Technic doppi a cassetta e scomposizione modulare.
3. **Registrazione univoca della mesh 3D**:
   - Fissare una sola trasformazione rigida isotropa `(S, dx, dy, dz)` tra la mesh 3D (`m`) e il mondo LDraw (`LDU`), con:
     - piano di simmetria esatto a `X = 0`,
     - muso rivolto verso `-Z` (o `+Z`, ma **coerente ovunque**),
     - piano di appoggio/pancia allineato a un indice plate intero `Y0` (`y_plate(p) = Y0 + 8.0 * p`).

### 2.3 Regola Aurea della Parità di Griglia (`EVEN 20` vs `ODD 10`)
Questa è la causa #1 di pezzi Technic/System che non si agganciano per `10 LDU` (mezzo stud):
- **Caso A**: bordi esterni di una parete/pavimento System su **multipli pari di 20** (es. `X ∈ [-180, +180]`) ⇒ tutti i **centri stud** cadono su **multipli dispari di 10** (`±10, ±30, ±50, ...`).
  ⇒ Tutti i beam Technic e i half-pin `4274` che si agganciano a quel guscio devono avere i fori su **multipli dispari di 10**!
- **Caso B**: bordi esterni del guscio su **multipli dispari di 10** (es. `u ∈ [30, 690]`) ⇒ tutti i **centri stud** cadono su **multipli pari di 20** (`40, 60, 80, ...`).
  ⇒ Tutti i beam Technic e i `4274` adiacenti devono avere i fori su **multipli pari di 20**!
- **Verifica di allineamento verticale System ↔ Technic**:
  - Un foro Technic a quota `Y_hole` accetta un `4274` rivolto verso l'alto (`+Y`) la cui base dello stud è a `Y_hole + 10.0 LDU`.
  - Quindi il piano inferiore del plate System superiore (`y_plate(p)`) deve soddisfare esattamente:
    $$y_{\text{plate}}(p) = Y_{\text{hole}} + 10{,}0\text{ LDU}$$
  - (E verso il basso: `y_top_plate = Y_hole - 10.0 LDU`.) Scegliere `Y0` in modo che `Y0 + 8*p` coincida esattamente con `Y_hole ± 10.0`!

---

## 3. Fase 2 — Scomposizione Modulare e Contratti di Interfaccia

Per qualunque aereo sopra i ~800 pezzi, **non costruire mai tutto in un file unico**. Dividere in **3–5 moduli indipendenti**:
- **`M1` — Muso & Cabina di Pilotaggio** (spesso il modulo esteticamente più critico: va rifinito per primo per fissare lo standard qualitativo e cromatico del progetto!).
- **`M2` — Fusoliera Centrale/Posteriore, Carene/Sponson & Impennaggi** (coda classica, a T, a V o a H).
- **`M3` — Motori / Nacelle / Gondole / Carrelli** (progettato come singolo modulo sinistro `+X` e poi **specchiato esattamente `det = +1`** a destra `-X` nell'assieme finale!).
- **`M4` — Ala, Longherone Principale & Meccanismi Interni** (freccia, diedro, alettoni/flap, ralle o trasmissioni).

### Contratto di Interfaccia (da scrivere prima di iniziare M2/M3/M4)
Per ogni giunto `Mi ↔ Mj`, definire in un modulo condiviso (`common.py` o costanti condivise):
- **Piano di separazione esatto** (es. paratia `Z = Z_M1_M2`),
- **Quote dei punti di aggancio meccanico** (coordinate esatte di pin/stud/ralle/guide),
- **Volume di rispetto (keep-out box)** affinché il guscio di `Mj` non invada mai le carenature di `Mi` (lasciando `≥ 0,5–2,0 LDU` di luce sulle giunzioni non incastrate).

---

## 4. Catalogo Pezzi Verificato & "Gotcha" Geometrici LDraw

### 4.1 Pezzi Fondamentali del Metodo D (tutti verificati Rebrickable/LDraw)
| Categoria | Codici LDraw principali | Uso tipico nel Metodo D |
| :--- | :--- | :--- |
| **Macro-Tile (superfici lisce)** | `10202` (6×6), `69729` (2×6), `87079` (2×4), `26603` (2×3), `3068b` (2×2), `6636` (1×6), `2431` (1×4), `63864` (1×3), `3069b` (1×2), `3070b` (1×1) | Rivestimento esterno quasi 100% studless su dorsi, ali, piani di coda e fiancate SNOT |
| **Curved Slopes (raccordi)** | `24309` (3×2), `93606` (4×2), `15068` (2×2×2/3), `11477` (2×1), `85984` (cheese 1×2), `54200` (cheese 1×1) | Bordi d'attacco alari, raccordo dorso-fianco, profilo radome/ogiva, bordi d'uscita |
| **Inverted Curved Slopes** | `32803` (2×2 inv), `24201` (1×2 inv), `3660` (45° 2×2 inv), `3665` (45° 2×1 inv) | Pancia inferiore, sotto-bordo d'attacco alare, raccordi sponson e code rastremate |
| **Wedge Plates & Slopes** | `80177`/`80178` (curved wedge 3×2 L/R), `43722`/`43723` (wedge plate 3×2 L/R), `24299`/`24307` (2×2 L/R) | Doppie curvature su guance muso, transizioni fusoliera-coda e rastremazioni in pianta |
| **SNOT Bricks & Brackets** | `22885` (1×2×1⅔), `47905` (1×1 2 lati opp.), `87087` (1×1 1 lato), `4070` (headlight), `99780`/`99781` (bracket inv/up) | Gusci laterali lisci, pannelli a 90°, chiusura guance muso |
| **Struttura Technic** | `32278` (15L), `32525` (11L), `32524` (7L), `32316` (5L), `32523` (3L), `64179` (frame 5×7), `39790` (frame 11×15) | Longheroni alari a cassetta, castelli motore, paratie di forza |
| **Giunti & Meccanica** | `2780` (pin frizione), `4274` (half-pin + stud), `6536` (cuscinetto axle+pin), `61903` (giunto cardanico 3L), `18938`/`18939` (ralla 60T), `32270` (bevel 12T), `10928` (8T), `3648b` (24T), `4716` (vite senza fine) | Collegamento rigido Technic↔System, trasmissioni, rotazioni pesanti e rinvii d'angolo |
| **Dettagli Aeronautici** | `2412b` (griglia 1×2), `4073` (plate round 1×1), `3961`/`44375b`/`6222`/`86500` (ogive/dish) | Prese d'aria, sfoghi turbina, luci nav, linee di cerniera flap/alettoni, spinner |

### 4.2 I 7 "Gotcha" Critici da Conoscere in Anticipo
1. **Origine asimmetrica di `32803` e `24201` (Inverted Curved Slopes)**:
   - In LDraw l'origine locale di `32803`/`24201` NON è al centro geometrico ma sulla **fila alta** (`+10 LDU` rispetto al centro lungo la direzione `z_high`, coprendo `[-10, +30]` invece di `[-20, +20]`). Verificare sempre il `bbox` reale dal `.dat` prima di piazzarli!
2. **Specchiatura sinistra ↔ destra (`det(R) = +1` obbligatorio)**:
   - Non scrivere mai matrici con `det = -1` in LDraw. Per specchiare un modulo rispetto al piano `YZ` (`X → -X`), applicare `R' = S_x · R · M_sym`, dove `M_sym` (`det = -1`) è scelto automaticamente dal bounding box locale del pezzo:
     - se `|bx0 + bx1| < 0.5` (simmetrico in X locale: quasi tutti i mattoncini/tile/slope/beam) ⇒ `M_sym = diag(-1, 1, 1)`;
     - altrimenti se `|bz0 + bz1| < 0.5` (es. **`4274`**, asimmetrico lungo X locale perché pin e stud sono opposti!) ⇒ `M_sym = diag(1, 1, -1)`;
     - altrimenti ⇒ `M_sym = diag(1, -1, 1)`.
   - Per parti chirali (wedge destro/sinistro `80177` ↔ `80178`, `43722` ↔ `43723`), scambiare anche il codice pezzo!
3. **Cross-lapping reale (sfalsatura dei giunti)**:
   - In un filler rettangolare automatico (`fill_rect`), alternare sempre l'orientamento delle strisce (`z_strips=True` vs `z_strips=False`) tra layer `p` e `p+1`.
   - **Attenzione ai sub-rettangoli**: se due strati consecutivi vengono divisi allo stesso `Z = Z_cut` (es. per aggirare un vano motore), nessuno strato scavalca `Z_cut` e il modello si spezza in due cluster! Sfalsare sempre `Z_cut` di almeno `1–2 stud` (`20–40 LDU`) tra `p` e `p+1`.
4. **Connessione Technic ↔ System (`4274`)**:
   - Ogni guscio System montato su uno scheletro Technic (es. pelle alare su longheroni) va bloccato con almeno `4–8` half-pin `4274` (o brick Technic con fori `3700`/`3701`/`3702`) allineati alla stessa parità di griglia e a `y_plate = Y_hole + 10.0`.
5. **Pannelli esterni e gusci rimovibili (Cutaway)**:
   - Ogni pannello SNOT o copertura rimovibile deve agganciarsi su **almeno `2` punti distinti** (`panels<2 == 0`), altrimenti ruota su un solo perno/stud.
6. **Spazi di manovra interni (Clearance)**:
   - Lasciare sempre almeno `10–20 LDU` intorno a motori, giunti cardanici `61903` e corone dentate; usare `shrink = 0.35 LDU` nei test OBB per tollerare il gioco nominale LEGO senza mascherare vere collisioni.
7. **Superfici inclinate / Ali a freccia (`LocalFrame`)**:
   - Costruire una classe `LocalFrame(origin, axis_u, axis_y, axis_w)` con base ortonormale destrorsa (`det = +1`) che esponga `place_ldu(...)`, `fill_rect(...)`, `fill_tiles(...)`. In questo modo l'intera ala (longheroni, centine, albero interno, pelle inferiore, bordo d'attacco, flaperon e tile superiori) nasce perfettamente dritta nel suo spazio locale e viene ruotata in blocco all'angolo esatto di freccia/diedro, agganciandosi alla fusoliera tramite un **pivot reale** (`2780` o `3705`) al vertice di radice!

---

## 5. Fase 3 — Workflow Parametrico in Python

Non piazzare parti scrivendo `.ldr` a mano. Creare una piccola architettura Python pulita:
- **`engine.py` / `ldraw_engine.py`**:
  - Catalogo tipizzato di parti con `ldraw_id`, `rebrickable_id`, `bricklink_id`, `bbox` locale reale (estratto dai `.dat`), matrice colori ufficiali LDraw↔BrickLink.
  - Esportatori automatici: `.ldr` (flat), `.mpd` (multi-submodel con sottogruppi per cutaway e fasi di montaggio), `_bom.csv` e `_bricklink.xml` (Wanted List importabile direttamente su BrickLink).
- **Un builder per modulo** (`build_m1_*.py`, `build_m2_*.py`, ...) + **un assemblatore finale** (`build_full_aircraft.py`):
  - Ogni builder termina eseguendo automaticamente **Gate 1 (`0/0/0`)** e **Gate 2 (`100%` catena rigida)** con `assert` bloccante: se anche un solo pezzo collide o fluttua, lo script fallisce subito stampando le coordinate esatte del colpevole!
- **Uno script di audit & rendering per modulo** (`audit_m*.py`) + uno per il velivolo completo (`audit_full_*.py`).

---

## 6. Fase 4 — I 4 Gate Obbligatori di Verifica

Nessun modulo può passare al successivo finché **tutti e 4 i gate** non sono verdi:

### Gate 1 — Audit `0/0/0 CLEAN`
1. **Voxel collisions = `0`**: griglia 3D a risoluzione `10×4×10 LDU` (o `20×8×20`) sulle parti ortogonali System.
2. **Technic / General 3D OBB overlaps = `0`**: test SAT (Separating Axis Theorem) su Oriented Bounding Box di tutte le coppie di parti (gestendo esplicitamente le finestre cave dei frame `64179`/`39790` e i denti ingranati a interasse esatto).
3. **Catalog mismatches = `0`**: tutte le parti e i colori esistono realmente su Rebrickable/BrickLink.

### Gate 2 — Audit di Connettività Fisica Reale (`100%` in `1` Catena Rigida)
Costruire un grafo non orientato dove un arco `(A, B)` esiste **solo** se esiste un vero accoppiamento fisico LEGO:
- **Stud ↔ Anti-stud** (faccia superiore di A combacia con faccia inferiore di B su almeno 1 coppia di stud con tolleranza `≤ 1,5 LDU` in posizione e asse normale parallelo),
- **Pin ↔ Foro Technic** (`2780`, `4274`, `6558`, ecc. coassiale e sovrapposto al foro di un beam/frame),
- **Asse ↔ Foro a croce** (`3705`–`3708` dentro ingranaggi, bussole, cuscinetti, motori, giunti `61903`),
- **Ralla ↔ Ralla / Clip ↔ Barra / Cerniera ↔ Cerniera**.

**Criterio di passaggio (bloccante):**
```text
num_components == 1
floating_parts == 0
zero_joint_parts == 0
panels_with_less_than_2_joints == 0
```

### Gate 3 — Audit Geometrico Multi-Piano su Mesh Reale + Metrica `EAI (0–100)`
Caricare i **triangoli reali** di ogni file `.dat` da `complete.zip` (ricorsivamente attraverso le sub-parti `s/` e primitive `p/`) e confrontarli con la mesh 3D calibrata del velivolo reale:

1. **Confronto 3-Viste (Silhouette IoU)**:
   - Proiezione ortografica su `Profilo Laterale (ZY)`, `Pianta (XZ)` e `Frontale (XY)`.
   - Mappa colori diagnostica standard: **Verde = Match**, **Rosso = Underfill** (c'è aereo reale ma manca LEGO), **Blu = Overfill** (c'è LEGO fuori dalla sagoma reale).
2. **Analisi Sezioni su 3 Famiglie di Piani** (specialmente su muso, fusoliera e profili alari):
   - **Cross-Sections (Station Cuts, `Z = cost`)**: 6–8 stazioni chiave → calcola `IoU %`, `Underfill %`, `Overfill %`, `ΔArea %`.
   - **Waterlines (Piani orizzontali, `Y = cost`)**: verifica la rastremazione in pianta (muso, spalle cabina, fianchi).
   - **Buttock Lines (Piani longitudinali, `X = cost`)**: verifica i profili dorsali/ventrali e la transizione parabrezza→tetto.
3. **Metriche Locali di Proporzione & Alta Curvatura (Anti-Appiattimento)**:
   - L'IoU globale e l'Area Dislocata totale sono sufficienti solo "da lontano": due forme con proporzioni diverse possono avere la stessa area. Per catturare errori di proporzione e punte/raccordi, calcolare sempre:
     - **Profilo di Proporzioni Locali (Strip-by-Strip)**: dividere la silhouette in `N = 10–20` strisce lungo l'asse principale e misurare l'errore di larghezza/corda locale `|c_LEGO(x) - c_3D(x)| / c_3D(x)` (media e peggior striscia).
     - **End-Zone / Wingtip IoU**: IoU calcolato solo sul `20%` esterno delle estremità (punte alari, muso, tip di coda), dove la curvatura è massima.
     - **Errore Aspect Ratio (`ΔAR %`)**: scostamento di `apertura² / area` rispetto alla mesh 3D (target `< 10%`).
     - **HD95 (Hausdorff 95° percentile)**: peggior distanza sul contorno in `%` della semi-apertura (penalizza picchi e gradini invece di mediarli via).
     - **Regolarizzazione Anti-Gradino & Parsimonia del Contorno**: per evitare che l'ottimizzatore aggiunga scalini a `90°` pur di guadagnare `+1%` di IoU, valutare i candidati con `Score = Fit_locale - λ_step · N_gradini_90° - λ_pcs · N_pezzi_bordo` (con `λ_step ≈ 2,5%`, `λ_pcs ≈ 1,0%`), privilegiando un singolo pezzo inclinato/curvo continuo (`wedge` o `quarter-round`) rispetto a più pezzi sfalsati a gradino.
     - **Solidity / Difetto di Convessità Locale (`Area / Area_ConvexHull`)**: calcolata sul render reale LeoCAD nelle zone di estremità/raccordo per intercettare automaticamente **buchi, intagli concavi e pezzi asimmetrici girati al contrario** (`ConcavityDefect = 100 · (1 - Solidity)`). Negli sweep chirali/angolari di wedge e pezzi curvi, penalizzare `ConcavityDefect` (`Score = TipIoU - λ_conv · ConcavityDefect`, con `λ_conv = 2–4`) per forzare l'orientamento chiuso e continuo.
4. **Exterior Aesthetics Index (`EAI`, scala `0–100`)**:
   $$\text{EAI} = 0{,}25\,S_{\text{smooth}} + 0{,}25\,S_{\text{norm}} + 0{,}20\,S_{\text{cont}} + 0{,}15\,S_{\text{perc}} + 0{,}15\,S_{\text{sem}}$$
   - **`S_smooth` (25%) — Levigatezza**: `60%` frazione di superficie esterna studless (tile + curved slopes + glass) + `40%` bassa densità di spigoli Sobel sul render Studio (`100 - max(0, edge_density - 0.08) * 320`).
   - **`S_norm` (25%) — Fedeltà delle normali di superficie**: angolo medio tra normale di ogni triangolo esterno LEGO e il triangolo più vicino sulla mesh 3D reale (premia doppie curvature continue e penalizza superfici piatte/a gradoni).
   - **`S_cont` (20%) — Continuità / Assenza di buchi (Passthrough)**: frazione di pixel vuoti interni chiusi (buchi passanti) sulle viste ortografiche tramite flood-fill dall'esterno (`100 - gap_pct * 25`). Target: **`gap < 0,5%`**.
   - **`S_perc` (15%) — Fedeltà percettiva / Silhouette**: media degli IoU sulle viste ortografiche (e/o contour SSIM rispetto a foto reali).
   - **`S_sem` (15%) — Fedeltà semantica**: presenza e correttezza di parabrezza/lucernari, prese d'aria, raccordi, proporzioni cromatiche e dettagli caratteristici.
   - **Target di qualità**: `EAI ≥ 84/100` per ogni modulo (`≥ 85/100` su muso/ala/nacelle), IoU 3-viste globale `≥ 85%`.

### Gate 4 — Rendering Real-Mesh LeoCAD Headless & Ispezione Visiva
Generare sempre immagini reali con LeoCAD (mai soli wireframe matplotlib!) usando la libreria LDraw completa:
```bash
xvfb-run -a leocad -l /path/to/complete.zip \
  -w 1280 -h 900 \
  --camera-position <cx> <cy> <cz> \
  --camera-target <tx> <ty> <tz> \
  --camera-up 0 -1 0 \
  [--orthographic] \
  --shading=default \
  -i output.png model.mpd
```
*(Nota: per la vista **Top Planform** da sopra con `cy ≪ ty`, impostare `--camera-up 0 0 -1` altrimenti camera-direction e camera-up diventano collineari!)*

Produrre per ogni modulo 3 tavole e **ispezionarle visivamente una per una**:
1. **Tavola Hero / Cutaway**: vista 3/4 esterna chiusa + vista 3/4 aperta/sezionata che mostra la struttura interna e la meccanica.
2. **Tavola 4 Viste Studio**: Front 3/4, Pianta, Frontale, Profilo Laterale.
3. **Tavola Sezioni & Scorecard EAI**: 4–8 sezioni `Rosso/Verde/Blu` + sovrapposizioni 3-viste + barre dei 5 assi EAI.

---

## 7. Fase 5 — Ciclo Iterativo di Rifinitura Chirurgica

Quando un modulo passa i 4 Gate ma presenta ancora imperfezioni visive o scostamenti locali (es. "recupera il rosso" o "addolcisci lo spigolo parabrezza–tetto"):
1. **Leggi le heatmap Rosso/Blu** sulle sezioni `Z`, `Y` e `X` per localizzare la coordinata esatta `(X, Y, Z)` dello scostamento (es. sotto-guancia `Y = -126..-78`, spigolo ciglio `Z = -700`, rastremazione coda).
2. **Intervieni localmente con parti a passo fine**:
   - Sostituisci step di `1 brick` (`24 LDU`) o `1 stud` (`20 LDU`) con combinazioni di `plate` (`8 LDU`), `cheese slope` (`85984`/`54200`), `curved slope 2/3` (`15068`/`11477`), o `wedge curved` (`80177`/`80178`).
   - Non sacrificare mai `S_smooth` (non riempire il rosso aggiungendo mattoncini 1×1 a scalini rumorosi!).
3. **Riesegui tutti e 4 i Gate** ad ogni iterazione: nessuna modifica estetica è accettata se introduce anche 1 collisione OBB o 1 pezzo flottante.

---

## 8. Fase 6 — Integrazione Finale & Checklist di Consegna

Quando tutti i moduli `M1..Mn` sono completati e verificati singolarmente:
1. **Assemblatore unificato (`build_full_aircraft.py`)**:
   - Importa i moduli senza duplicare codice; applica la specchiatura `det = +1` ai moduli simmetrici (es. nacelle o semiali se costruite separatamente).
   - Esegue un **audit OBB incrociato su ogni singolo giunto inter-modulo** (`M1↔M2`, `M2↔M4`, `M4↔M3_L`, `M4↔M3_R`, ecc.) pretendendo **`0` compenetrazioni cross-module** (escludendo solo eventuali anelli concentrici di ralle `18938↔18939` progettati per incastrarsi).
2. **Audit Full-Airframe vs Mesh 3D Completa**:
   - Sovrapposizione 3-viste dell'intero velivolo + tavola Hero Front 3/4 e Rear 3/4 + 4-viste Studio.
   - Tabella riassuntiva con pezzi, lotti, `0/0/0`, `% catena rigida` ed `EAI` per ogni modulo e per l'assieme completo.
3. **Deliverable finali da produrre per l'utente**:
   - [ ] Script Python parametrici per ogni modulo + assemblatore completo.
   - [ ] File `.mpd` modulari (con sottogruppi per cutaway) e `.ldr` completo.
   - [ ] Distinta base `_bom.csv` e Wanted List `_bricklink.xml` per ogni modulo e per l'aereo completo.
   - [ ] Tavole PNG real-mesh LeoCAD + heatmap sezioni/3-viste verificate visivamente.
   - [ ] Report tecnico riassuntivo con dimensioni reali in cm (`L × W × H`), peso/pezzi stimati, note strutturali e giunti inter-modulo.
