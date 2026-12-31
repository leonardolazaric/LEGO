# Leonardo AW609 — Specifica Modello LEGO Technic & Modello Cinematico 5-DOF (Testa Rotore Completa)

Documento tecnico di riferimento da importare nella chat della **nacelle**: contiene **sistema di riferimento, inviluppi spazzati 5D esatti (in LDU, stud e mm), interfaccia meccanica nacelle/PRGB, distinta base (BOM) completa dei 317 pezzi** ed **equazioni cinematiche esatte** implementate in `src/aw609/build_aw609_full_rotor_head.py`.

---

## 1. Sistema di Coordinate, Convenzioni e Scala

- **Unità LDraw:** `1 stud = 20 LDU = 8,0 mm` (`1 LDU = 0,40 mm`).
- **Terna di lavoro (Y-up nel modello cinematico Python/JS; convertita in Y-down `y_ld = -y_up` in export `.ldr`):**
  - **`+Y` (Verticale verso l'alto):** asse del *Rotor Mast* (sempre plumb verticale, ingresso potenza PRGB a `Y = 0`, piano pale a `Y = 480 LDU`, sommità biscottini `6610` a `Y = 500 LDU`).
  - **`+X` (Trasversale — Asse di Inclinazione Swashplate):** asse dei perni fissi del piatto ciclico sulla slitta verde (`X = ±80 LDU`).
  - **`-Z` (Anteriore — Lato Ciclico) / `+Z` (Posteriore — Lato Collettivo):** il gruppo attuatore ciclico (`67,38°`) è sul lato `-Z` (inclinato verso `+X`), il bellcrank e l'attuatore collettivo sono sul lato `+Z`.
- **Riferimento di scala orientativo per la nacelle:**
  - Diametro tip-to-tip degli attacchi pala (`R_HORN_AX = 140 LDU`, estremità paddle `32524` a `~210 LDU`): lo span della culla/swashplate (`±160 LDU` ≈ `128 mm` di diametro esterno rotante) suggerisce una scala complessiva del modello attorno a **1:17 – 1:19** (rotore reale AW609 `7,92 m` → modello `42 – 47 cm` di diametro rotore; diametro nacelle reale `~1,45 m` → `~7,5 – 8,5 cm` nella zona turbina e `~15 – 17 cm` nella zona campana PRGB/attuatori se si racchiudono internamente anche i due motori `58120` di comando, oppure molto più snella spostando i due `58120` lungo l'asse longitudinale della nacelle).

---

## 2. Inviluppi 5D Spazzati Esatti (Calcolati su Mesh Reali `.dat`)

Valori **min..max assoluti** su tutta la combinazione dei 5 DOF (`Coll ∈ [-30°..+30°]`, `Cyc ∈ [-8°..+8°]`, `FlapP/R ∈ [-8°..+8°]`, `Az ∈ [0°..360°]`) — da usare come **volumi di rispetto (keep-out)** per disegnare la carenatura della nacelle:

| Sottogruppo | `X` (LDU / stud / mm) | `Y` (LDU / stud / mm) | `Z` (LDU / stud / mm) |
|---|---|---|---|
| **Tutto il meccanismo (317 pz)** | `-208,9 .. +199,7` (`20,4 st` / `163,5 mm`) | `+0,5 .. +570,6` (`28,5 st` / `228,0 mm`) | `-347,4 .. +292,4` (`32,0 st` / `255,9 mm`) |
| **Zona Nacelle / Comandi (senza testa/pale)** | `-200,0 .. +169,0` (`18,4 st` / `147,6 mm`) | `+0,5 .. +519,5` (`25,9 st` / `207,6 mm`) | `-347,4 .. +292,4` (`32,0 st` / `255,9 mm`) |
| **Solo Base Fissa (`Stationary Stand`, 107 pz)** | `-200,0 .. +169,0` (`18,4 st` / `147,6 mm`) | `+10,0 .. +190,0` (`9,0 st` / `72,0 mm`) | `-347,4 .. +289,0` (`31,8 st` / `254,6 mm`) |
| **Swashplate 2-DOF + Slitta Verde (spazzato)** | `-150,0 .. +134,2` (`14,2 st` / `113,7 mm`) | `+51,0 .. +359,9` (`15,4 st` / `123,6 mm`) | `-160,9 .. +160,9` (`16,1 st` / `128,7 mm`) |
| **Testa Gimbal + Pale (`Y > 270 LDU`)** | `-208,9 .. +199,7` (`20,4 st` / `163,5 mm`) | `+271,8 .. +570,6` (`14,9 st` / `119,5 mm`) | `-211,7 .. +212,2` (`21,2 st` / `169,5 mm`) |

### Punti di Ancoraggio Strutturale per la Nacelle & PRGB
- **Piano di appoggio base centrale:** `3 × 32525` (11L, `X = [-100..+100]`, `Y = 20`) a `Z = -40, 0, +40` + longheroni laterali `32524` a `X = ±100, Y = 40`.
- **4 Guide Verticali Collettivo (`3707`, 8L):** `(X = ±100, Z = ±40, Y = [20..180])` — ottime anche come montanti per irrigidire la gabbia superiore della nacelle.
- **Interfaccia Albero Motore (`PRGB → Mast`):** ingresso croce `3706` centrato in **`(X = 0, Y = 0, Z = 0)`** (asse `+Y`), libero sotto `Y = 20` per calettare la ruota principale (*bull gear*) o il riduttore planetario della PRGB.
- **Nota layout nacelle:** i due motori `58120` di comando si trovano oggi sul lato `-X`:
  - Motore Collettivo `#2` centrato a `(-80, 80, +260)` (sporge fino a `X = -200`).
  - Motore Ciclico `#1` sul telaio inclinato `5-12-13` con fronte a `s = -130, h = 140, Y = 120` (sporge in `-X / -Z`).
  - In fase di integrazione nella nacelle, i due alberi di ingresso bevel (`coll_drv_axle_3705` e `cyc_drv_axle_32073`) possono essere allungati o rinviati con giunti `61903` se si vuole spostare i due motori `58120` in una baia più arretrata/snella senza modificare minimamente la cinematica degli attuatori `92693`.

---

## 3. Architettura del Modello LEGO Technic (14 Sottogruppi — `317 / 317` Connessi)

| # | Sottogruppo (`section`) | Pezzi | Gruppo Cinematico | Funzione Meccanica |
|---:|---|---:|---|---|
| 1 | `Stationary Stand` | 107 | `stand` (fisso) | Banco PRGB, 4 guide `3707`, telaio pitagorico `5-12-13` (`67,38°`), torri bellcrank, `2× 58120` + bevel `12T` |
| 2 | `Collective Carriage` | 39 | `coll_carriage` | Slitta elevatrice verde (traslazione pura `ΔY = ±20 LDU`) con 2 torri perno fisso a `X = ±80` |
| 3 | `Collective Bellcrank` | 5 | `coll_bellcrank` / `coll_drag_link` | Doppio bilanciere `2× 32526` (`P_piv=(0,120,+140)`) + biella verticale rigida `32523` (`40 LDU`) |
| 4 | `Collective Actuator` | 4 | `coll_la_body` / `coll_la_piston` | Mini-LA `92693c01 #2` (`92694/92695/92696`) + bevel `12T` di ingresso (`P_clev=(0,80,+260)`) |
| 5 | `Cyclic Swashplate Non-Rot` | 21 | `swash_nonrot` | Corona fissa `99009`, culla blu aperta `±40×±40`, perni fissi coassiali su `X` |
| 6 | `Cyclic Gimbal Roll` | 2 | `cyc_gimbal_roll` | **Asse 1 Cardano 3-DOF (Rollio `Z`):** `3749` senza attrito + `32013` rosso a `(+20, 180, -80)` |
| 7 | `Cyclic Swivel` | 5 | `cyc_swivel` | **Asse 2 (Imbardata `Y`) + Asse 3 (Scorrimento):** `3749` + `32013` rosso + asse `3706` + `2× 3713` |
| 8 | `Cyclic Swashplate Rot` | 68 | `swash_rot` | Corona rotante `99010`, finestra gialla `±40×±40`, esagono `6× 10288`, `3× 32526`, `3× 6628` inferiori |
| 9 | `Cyclic Actuator` | 4 | `cyc_la_body` / `cyc_la_piston` | Mini-LA `92693c01 #1` + bevel `12T` nel piano inclinato `67,38°` (`5-12-13`) |
| 10 | `Rotor Mast` | 5 | `rotor_mast` | Albero verticale continuo (`3706 + 6538b + 3708 + 6538b + 3707`, `Y = 0..520`), ruota solo su `Y` |
| 11 | `Gimbal Hub` | 6 | `gimbal_hub` | *Splined Trunnion* calettato sul mast (`3713 + 2× 44374 + 3× 2736`, sfalsato `Δφ = 46,567°`) |
| 12 | `Gimballed Yoke` | 30 | `yoke` | Giogo esagonale rigido aperto (`6× 10288 + 6× 4519 + 3× 6628 + 3× 3706` longheroni pala) |
| 13 | `Dog-Bone Drive Links` | 3 | `dogbone_6610_0..2` | `3× 6610` (`L = 60,000 LDU`) di trascinamento coppia e vincolo gimbal |
| 14 | `Feathering Blades & Cyclic Rods` | 18 | `blade_0..2` / `cyclic_rod_32293_0..2` | `3×` pitch horn arancioni `32523` + `6628` + pale gialle `32524` + `3× 32293` (`L = 160,000 LDU`) |

### Distinta Base Sintetica (BOM — 317 Pezzi, 34 `.dat` Unici)
- **Motori & Attuatori:** `2× 58120` (PF Medium Motor, LBG), `2× 92693c01` (Mini Linear Actuator = `2× 92694 + 2× 92695 + 2× 92696`), `1× 99009 + 1× 99010` (Turntable 28T).
- **Ingranaggi & Snodi:** `4× 32270` (12T Double Bevel: `2×` Yellow, `2×` LBG), `12× 10288` (3-way 120°: `6×` Black, `6×` Orange), `2× 44374` (3-blade Rotor Thin, LBG), `3× 2736` (Axle Towball), `9× 6628` (Pin Towball: `6×` Red, `3×` Black), `3× 6610` (4L Dog-Bone), `3× 32293` (9L Pitch Rod), `6× 6536` (`4×` Yellow, `2×` Blue), `19× 32013` (`8×` DBG, `6×` Green, `3×` Yellow, `2×` Red).
- **Travi Technic:** `3× 32278` (15L), `2× 41239` (13L), `9× 32525` (11L: `5×` DBG, `4×` Green), `14× 32524` (7L: `7×` DBG, `3×` Yellow, `2×` Green, `2×` LBG), `12× 32316` (5L: `4×` Yellow, `4×` LBG, `2×` Blue, `2×` Green), `21× 32523` (3L: `6×` LBG, `5×` Yellow, `4×` Blue, `3×` Green, `3×` Orange), `5× 32526` (3×5 L-Beam: `3×` Yellow, `2×` Green).
- **Assi, Perni & Boccole:** `1× 3708` (12L), `5× 3707` (8L), `6× 3706` (6L: `5×` Black, `1×` Red), `1× 32073` (5L), `5× 3705` (4L), `20× 4519` (3L: `17×` Black, `3×` Red), `2× 6538b` (2L Joiner), `70× 2780` (2L Pin), `10× 6558` (3L Pin), `16× 43093` (Axle Pin w/ friction), `2× 3749` (Axle Pin **without friction**, LBG — assi Cardano 3-DOF!), `42× 3713` (Bush: `36×` LBG, `6×` Red).

---

## 4. Modello Cinematico Esatto 5-DOF (Equazioni & Solver)

### Gradi di Libertà Indipendenti (`STATE`)
1. `coll_deg ∈ [-30°, +30°]` — Passo collettivo pale (`60°` totali).
2. `cyc_deg ∈ [-8°, +8°]` — Inclinazione ciclico longitudinale swashplate attorno ad asse `X`.
3. `flap_pitch_deg ∈ [-8°, +8°]` — Flappeggio longitudinale del gimbal yoke.
4. `flap_roll_deg ∈ [-8°, +8°]` — Flappeggio laterale del gimbal yoke.
5. `azim_deg ∈ [0°, 360°]` — Rotazione azimutale del rotore attorno a `+Y`.

### Catena 1 — Collettivo (`coll_deg → Slitta Verde → Bellcrank → 92693 #2`)
- Traslazione verticale della slitta verde:
  $$\Delta y_{\text{coll}} = \operatorname{clip}\!\left(R_{\text{ball,tan}} \sin(\text{coll\_deg}),\, -20,\, +20\right) \quad (R_{\text{ball,tan}} = 40\text{ LDU})$$
- Punto di attacco sul carrello: $P_{\text{carr}} = (0,\, 160 + \Delta y_{\text{coll}},\, 60)$.
- Angolo del bilanciere verde $\beta_{\text{coll}}$ (bisezione in $[-32^\circ, +32^\circ]$, $P_{\text{piv}} = (0, 120, 140)$, $L_{\text{arm}} = 80$, $L_{\text{drag}} = 40$):
  $$P_{\text{tip}}(\beta) = \bigl(0,\; 120 + 80\sin\beta,\; 140 - 80\cos\beta\bigr), \qquad \|P_{\text{carr}} - P_{\text{tip}}(\beta)\| = 40{,}00000\text{ LDU}$$
- Punto di attacco pistone `92693 #2`: $P_{\text{act}}(\beta) = (0,\, 120 + 40\cos\beta,\, 140 + 40\sin\beta)$ con trunnion fisso $P_{\text{clev,coll}} = (0, 80, 260)$ → corsa verificata **`135,2 .. 152,0 LDU`** (`⊂ [120..180]`).

### Catena 2 — Ciclico Inclinato `67,38°` & Cardano 3-DOF (`cyc_deg, coll_dy → 92693 #1`)
- Versori ortonormali esatti del piano pitagorico **`5-12-13`** (skew $\psi = \arctan(5/12) = 22{,}6199^\circ$, angolo con asse `X` = $90^\circ - \psi = \mathbf{67{,}3801^\circ}$):
  $$\mathbf{u}_{\text{fwd}} = \left(-\tfrac{5}{13},\; 0,\; +\tfrac{12}{13}\right), \qquad \mathbf{u}_{\text{trun}} = \left(+\tfrac{12}{13},\; 0,\; +\tfrac{5}{13}\right)$$
- Trunnion fisso ciclico (`P_A = (+20, 60, -80)`, `P_B = (+120, 60, -320)`):
  $$P_{\text{clev,cyc}} = (20, 120, -80) - 140\,\mathbf{u}_{\text{fwd}} - 40\,\mathbf{u}_{\text{trun}}$$
- Rotazione in forma chiusa **Asse 1 (Rollio `Z` su `3749`)** affinché il perno verticale di imbardata $\mathbf{u}_{\text{yaw}}$ resti **sempre perpendicolare a $\mathbf{u}_{\text{trun}}$** ($\mathbf{u}_{\text{yaw}} \cdot \mathbf{u}_{\text{trun}} \equiv 0$):
  $$\varphi_{\text{roll}} = \arctan\!\left(\tfrac{5}{12}\sin(\text{cyc\_deg})\right) \in [-3{,}32^\circ,\, +3{,}32^\circ], \qquad \mathbf{u}_{\text{yaw}} = R_x(\text{cyc\_deg})\,R_z(\varphi_{\text{roll}})\,\hat{\mathbf{y}}$$
- Centro snodo inferiore `cyc_swivel_32013` ($P_{\text{roll},0} = (20, 180, -80)$, $P_{\text{sw},0} = (0, 200, 0)$):
  $$P_{\text{roll}} = P_{\text{sw},0} + (0, \Delta y_{\text{coll}}, 0) + R_x(\text{cyc\_deg})(P_{\text{roll},0} - P_{\text{sw},0}), \qquad P_{\text{swiv}} = P_{\text{roll}} - 40\,\mathbf{u}_{\text{yaw}}$$
- Proiezione dell'occhiello pistone `92696` lungo l'asse di scorrimento `3706` ($\mathbf{u}_{\text{trun}}$):
  $$P_{\text{eye,cyc}} = P_{\text{swiv}} - \bigl[(P_{\text{swiv}} - P_{\text{clev,cyc}})\cdot \mathbf{u}_{\text{trun}}\bigr]\,\mathbf{u}_{\text{trun}}$$
  → corsa verificata **`132,65 .. 152,20 LDU`** (`⊂ [120..180]`), scorrimento assiale **`-0,55 .. +0,31 mm`**, disallineamento angolare **`0,00000°`**.

### Catena 3 — Gimbal Esagonale 3-Link (`flap_pitch_deg, flap_roll_deg, azim_deg → 3× 6610`)
- Con $R_{\text{tilt}} = R_z(\text{flap\_roll}) R_x(\text{flap\_pitch})$, si risolve via **Newton-Raphson 3×3** il vettore $(\text{yaw}, dx, dz)$ che annulla il residuo sui 3 biscottini `6610` ($R_{\text{trun}} = 40$, $R_{\text{yoke}} = 80$, $\Delta\phi = 46{,}56746^\circ$, $L_{\text{db}} = 60\text{ LDU}$):
  $$\bigl\|R_{\text{tilt}} R_y(\text{yaw})\,\mathbf{p}_{Y,k} + (dx, 0, dz) - \mathbf{p}_{T,k}\bigr\| - 60{,}00000 = 0 \quad (k = 0,1,2)$$
- Trasformazione mondo dello yoke: $R_{\text{yoke}} = R_y(\text{azim}) R_{\text{loc}}$, $\mathbf{t}_{\text{yoke}} = R_y(\text{azim})(dx, 0, dz)$ attorno a $(0, 500, 0)$.

### Catena 4 — Feathering Pale (`3× 32293`, `L = 160 LDU`)
- Per ciascuna pala $k \in \{0, 1, 2\}$ (a $90^\circ, 210^\circ, 330^\circ$), nota la sfera inferiore sullo swashplate rotante $P_{\text{sw},k}$ (che ruota con $R_x(\text{cyc}) R_y(\text{azim})$ e trasla di $\Delta y_{\text{coll}}$) e l'asse pala $\mathbf{u}_{\text{bld},k} = R_{\text{yoke}}\hat{\mathbf{b}}_k$ passante per $P_{\text{ax},k}$, si risolve per bisezione $\theta_k \in [-68^\circ, +68^\circ]$ tale che:
  $$\Bigl\|P_{\text{ax},k} + R(\mathbf{u}_{\text{bld},k},\, \theta_k)\bigl(P_{\text{horn,gim},k} - P_{\text{ax},k}\bigr) - P_{\text{sw},k}\Bigr\| = 160{,}00000\text{ LDU}$$

---

## 5. Risultati di Verifica Certificati (Baseline per la Nacelle)

- **Connettività fisica reale:** `317 / 317` pezzi in un'unica catena connessa (`0` flottanti).
- **Clearance minime reali `.dat` sui 9 estremi `Coll × Cyc`:**
  - Cardano 3-DOF ↔ Slitta Verde: **`+1,21 mm`**
  - Pistone `92696` ↔ Slitta Verde: **`+10,37 mm`**
  - Forcella 3-DOF ↔ Telaio: **`+12,36 mm`**
  - Pistone `92696` ↔ Culla Blu: **`+17,03 mm`**
  - Albero Motore ↔ Finestra Swashplate `±40×±40`: **`+1,93 .. +2,50 mm`**
- **Parità 5D Explorer 3D WebGL1 (JS vs Python):** `317 / 317` pezzi (`max_t_err = 0,000265 mm`, `max_R_err = 0,000005`).
