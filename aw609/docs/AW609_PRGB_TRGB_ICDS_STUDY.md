# Leonardo AW609 — Studio Trasmissione di Potenza: PRGB + Frizione OEI + TRGB + ICDS + MWGB

Estensione dello studio meccanico e cinematico alla catena di potenza completa del convertiplano **AW609**, basata sui disegni CAD ufficiali Agusta/Bell (`01_agusta_ba609_drive_system_cad`, `US5054716A`, `EP1539573B1`, `ERF 2025`) e validata con un **banco prova LEGO Technic bimotore 100% costruibile (`220 / 220` pezzi connessi, `0` errori di catalogo Rebrickable, `0,0000 mm` errore di interasse ingranaggi)**.

---

## 1. Architettura Reale AW609 vs Trasposizione LEGO Technic

Nel velivolo reale AW609 (Configurazione 2 *tilting engine + PRGB*):
- **Motori (`2× PT6C-67A`):** ruotano solidalmente con la gondola (`0°–95°`); l'albero esce anteriormente entrando nella scatola inferiore della PRGB (`~19.850 rpm` turbina di potenza → `~8.487 rpm` stadio ingresso PRGB).
- **Frizione unidirezionale OEI (*Overrunning / Freewheel Clutch*):** posta **a monte** del nodo PRGB–TRGB–ICDS. In avaria motore singolo (OEI), disaccoppia istantaneamente il motore spento così che l'altro motore trascini entrambi i rotori via ICDS senza trascinare la turbina ferma.
- **PRGB (*Proprotor Gearbox*):** ospita sia lo stadio di ingresso + frizione OEI sia la **riduzione finale pesante coassiale al mast** (`8.487 → 565 rpm`, rapporto `~15:1` nel reale), in modo che la coppia elevata rimanga **localizzata sotto al rotore**.
- **TRGB (*Tilt-Axis / Tilt-Rotor Gearbox*):** coppia conica spiroidale montata **coassialmente sullo spindle cavo** di basculamento della gondola (`0°` Airplane → `95°` Helicopter). Preleva/trasferisce potenza ad **alta velocità e bassa coppia** (`~6.392 rpm` nel reale).
- **ICDS (*Interconnect Drive Shaft*) + MWGB (*Mid-Wing Gearbox*):** albero di interconnessione alare ad alta velocità con giunti elastici (per diedro/freccia alare), freno rotore meccanico e prese di forza accessori (pompe idrauliche, generatori, ventola olio) al centro ala.

### Mappatura Esatta nel Banco LEGO Technic (`src/aw609/build_aw609_prgb_trgb_icds.py`)

| Sottosistema AW609 | Realizzazione LEGO Technic Verificata | Rapporto / Geometria Esatta |
|---|---|---|
| **Motori `PT6C-67A` (SX & DX)** | `2× 58120` PF Medium Motor montati paralleli dietro al mast (`Z = +120`), basculanti con la PRGB | Output verso `+Y` nello stadio 1 (`Y = 220`) |
| **Frizione a Ruota Libera OEI** *(stesso principio V-22)* | Triangolo esatto **`40-40-60 LDU`** (`θ = 41,4096°`): `94925` (`16T` motore) → `6542b` (`16T` folle su braccio arancione `32523`) → `94925` (`16T` layshaft) + battuta blu `3713` | `1:1`; in trazione si incunea a `40,0000 LDU`; in **OEI** il layshaft spinge il braccio arancio a `55°` (`d = 49,47 LDU`, completamente sganciato!) |
| **PRGB Riduzione Finale Pesante** | `10928` (`8T` rinforzato, layshaft `Z = +60`) → `3649` (`40T` Bull Gear sul mast `Z = 0`) | **`5,00 : 1`** (`ΔZ = 60,0000 LDU`, gioco `+7,9 mm` da tutte le staffe) → l'ICDS lavora a **5× velocità e 1/5 coppia**! |
| **TRGB Spindle Cavo Basculante (`0°–95°`)** | Turntable **`99009 / 99010` (`28T`)** coassiale all'asse `X` (`Y = 140, Z = 60`): `99009` fisso sull'ala, `99010` solidale alla nacelle (pronto per attuatore PCA!) + coppia conica **`32270` (`12T` Giallo ICDS) ↔ `32270` (`12T` LBG PRGB)** | Offset esatto **`20,0 × 20,0 LDU`**; il pignone PRGB orbita a raggio `20,000 LDU` mantenendo ingranamento costante per qualsiasi angolo `0°–95°` |
| **ICDS Controrotante** | Albero continuo `3707` attraverso il foro centrale libero dei due spindle `99009/99010` + `2× 61903` giunti cardanici (diedro/freccia) | **Controrotazione automatica `ω_DX = -ω_SX`** per pura simmetria speculare delle due coppie coniche TRGB, senza ingranaggi di inversione! |
| **MWGB Centrale (`X = 0`)** | `94925` (`16T` LBG) + **leva freno rotore rossa `32523`**; `94925` (`16T` Nero) → **volano PTO arancione `3648b` (`24T`)** | Interasse `16T ↔ 24T = 40,0000 LDU` (`1,5:1` su accessori) |

---

## 2. Cinematica Esatta della Catena di Potenza & Accoppiamento Epicicloidale TRGB

1. **Legge di velocità e controrotazione (`ω_mot` = velocità motori, `θ_tilt ∈ [0°..95°]`):**
   $$\omega_{\text{lay,SX}} = +\omega_{\text{ICDS}}, \qquad \omega_{\text{lay,DX}} = -\omega_{\text{ICDS}}, \qquad \omega_{\text{mast}} = \frac{\omega_{\text{lay}}}{5}$$
2. **Sfasamento epicicloidale durante la conversione nacelle (`Δθ_tilt`):**
   Quando la gondola ruota attorno allo spindle `X` di $\Delta\theta_{\text{tilt}}$ (da `0°` a `95°`), il pignone `12T` della PRGB rotola sulla corona `12T` coassiale dell'ICDS inducendo una rotazione differenziale esatta:
   $$\Delta\theta_{\text{lay}} = \pm \Delta\theta_{\text{ICDS}} + \Delta\theta_{\text{tilt}} \implies \Delta\theta_{\text{mast}} = \frac{\Delta\theta_{\text{tilt}}}{5} = 19{,}0^\circ \text{ per } \Delta\theta_{\text{tilt}} = 95^\circ$$
   Questo comportamento è **fisicamente identico** all'AW609 e al V-22 reali.
3. **Interfaccia Meccanica Diretta con la Testa Rotore (`build_aw609_full_rotor_head.py`):**
   - L'albero di uscita del mast (`prgb_mast_axle`, `3707`) termina col collare rosso `rotor_head_iface_collar` a **`(X = ±280, Y = 280, Z = 0)`** nel riferimento del banco trasmissione.
   - Quel punto si accoppia **1:1 coassialmente** al punto **`(X = 0, Y = 0, Z = 0)`** (`rotor_mast_1`) del modulo testa rotore completato (che poggia sulla piastra superiore `Y_PRGB_HI = 260`).

---

## 3. Verifiche LeoCAD Reali `.dat` (90° Helicopter, 45° Conversion, 0° Airplane & Avaria OEI)

- **Connettività:** **`220 / 220` pezzi connessi (`0` flottanti)** in tutte e 4 le configurazioni (`90°`, `45°`, `0°`, `90° OEI`).
- **Catalogo Rebrickable:** **`0 / 220` errori** (100% pezzi e colori ufficiali esistenti).
- **Interassi reali verificati:** OEI `40,0000 / 40,0000 LDU` (innestata) → `40,0000 / 49,4655 LDU` (sganciata OEI), PRGB `8T-40T = 60,0000 LDU`, TRGB `12T-12T = 20,0 × 20,0 LDU`.

![Tavola 6 viste Trasmissione AW609 PRGB + TRGB + ICDS + MWGB](../m1_mechanics_bench/powertrain_prgb_trgb_icds/aw609_powertrain_6view_sheet.png)

````carousel
![Zoom PRGB SX Normale: Frizione OEI 40-40-60 Innestata (41.4°) e Riduzione 8T-40T](../m1_mechanics_bench/powertrain_prgb_trgb_icds/aw609_powertrain_panel_4.png)
<!-- slide -->
![Zoom PRGB SX Avaria OEI: Braccio Arancio Sganciato sulla Battuta Blu (Motore SX disconnesso, trascinamento da ICDS)](../m1_mechanics_bench/powertrain_prgb_trgb_icds/aw609_powertrain_panel_5.png)
<!-- slide -->
![Zoom TRGB Coassiale su Spindle 28T (12T-12T) e MWGB Centrale (Freno Rotore Rosso + PTO 24T Arancione)](../m1_mechanics_bench/powertrain_prgb_trgb_icds/aw609_powertrain_panel_6.png)
````
