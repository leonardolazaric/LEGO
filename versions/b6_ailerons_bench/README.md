# Versione `B6` — Banco Prova Meccanismo: Cloche → Alettoni Differenziali

Sezione spaccata (*cutaway testbed*) costruita nella stessa scala **`v4` (~1:13,5)** per progettare, validare e testare il meccanismo reale LEGO Technic che collega la **barra di comando (cloche)** nell'abitacolo ai due **alettoni mobili differenziali** (movimento opposto: quando uno sale, l'altro scende).

## Architettura Meccanica Validata
1. **Cloche (`3706` + `6536`) → Albero longitudinale Z (`3708`)**:
   - Inclinando la cloche a destra/sinistra (±25°, limitati meccanicamente dalla feritoia nel pagliolato dell'abitacolo), ruota l'asse longitudinale `3708` sotto il pavimento, guidato da due paratie Technic (`3701` a `sz = 35` e `sz = 44`).
2. **Scatola Ingranaggi Differenziali a 90° (`3 × 32270` 12T Double Bevel)**:
   - Un ingranaggio conico centrale (Nero) sull'asse della cloche ingrana contemporaneamente a 90° con i due ingranaggi conici opposti (Grigio Chiaro) sugli alberi alari SX e DX, bloccati assialmente con boccole `3713` gialle.
   - **Risultato cinematico (rapporto 1:1, gioco minimo)**: inclinando la cloche a **destra** → l'alettone **SX scende** e l'alettone **DX sale** → rollio aerodinamicamente corretto a destra!
3. **Separazione tra Struttura e Comandi**:
   - **Longherone anteriore *Double-Decker* (`sz = 24`)**: I-Beam Technic alto 6 plate a giunti sfalsati, assorbe il 100% della flessione alare senza mai trasmettere attrito agli alberi mobili.
   - **Alberi di torsione posteriori (`sz = 32`)**: due catene indipendenti di assi `3708` + giunti lisci `59443` + `3707` che scorrono liberamente dentro **centine-cuscinetto Technic (`3701` orientati lungo Z)** fino al supporto di estremità (`|sx| = 32`).
4. **Alettoni mobili su doppio appoggio**:
   - Ciascun alettone (15 stud × 4 stud) è calettato rigidamente al proprio albero rotante tramite 3 connettori `32039` gialli ed è sostenuto sia lato radice sia lato estremità alare (zero caduta).

## Fattibilità di integrazione nell'aeroplano intero (`v4` / futuro `v5`)
**SÌ — 100% integrabile nell'aeroplano intero in scala `v4` (72 cm)!**
- **Scoperta chiave di simmetria**: i fori dei mattoncini Technic cadono esattamente *a metà tra due stud*, quindi la nostra **simmetria pari della `v4` (carena 12 stud, fusoliera superiore 8 stud, abitacolo 6 stud)** allinea automaticamente la cloche, tutti i cuscinetti e i 3 ingranaggi conici esattamente sull'asse `X = 0`!
- **Unico accorgimento strutturale per integrarlo nella `v4` intera**: mantenere l'albero posteriore degli alettoni **orizzontale e rettilineo** (senza gradini lungo `sz = 32`), ricavando il diedro positivo visivo rastremando verso l'alto la sola pelle inferiore dell'ala (da 7 plate alla radice a 4 plate in punta), oppure inserendo due **giunti cardanici (`61903`)** alla radice alare se si desidera un diedro fisico inclinato.

## Statistiche `B6`
- **Dimensioni banco prova**: 52,0 cm apertura × 24,0 cm lunghezza × 8,8 cm altezza
- **Pezzi**: **880 pezzi** (87 lotti BrickLink), **0 collisioni**, **100% pezzi reali verificati**
