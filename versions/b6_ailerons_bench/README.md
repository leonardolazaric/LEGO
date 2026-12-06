# Versione `B6` — Banco Prova Meccanismo: Cloche → Alettoni Differenziali

Sezione spaccata (*cutaway testbed*) costruita nella stessa scala **`v4` (~1:13,5)** per progettare, validare e testare il meccanismo reale LEGO Technic che collega la **barra di comando (cloche)** nell'abitacolo ai due **alettoni mobili differenziali** (movimento opposto: quando uno sale, l'altro scende).

## Architettura Meccanica Validata (0 Collisioni in BrickLink Studio)
1. **Cloche (`32064a` + `15573` + `3062b`) → Albero longitudinale Z (`3708`)**:
   - Un mattoncino **`32064a` (*Technic Brick 1×2 with Cross Axle Hole*)** giallo è infilato direttamente sull'asse longitudinale `3708` sotto il pavimento (bloccato assialmente tra due boccole `3713`). Sopra i suoi 2 stud si aggancia una piastra jumper **`15573`** (1 stud centrato su `X = 0`) su cui sale la cloche (`3062b`), guidata dalla feritoia finecorsa (±25°).
2. **Scatola Ingranaggi Differenziali a 90° (`3 × 32270` 12T Double Bevel)**:
   - Un ingranaggio conico centrale (Nero) sull'asse della cloche ingrana contemporaneamente a 90° con i due ingranaggi conici opposti (Grigio Chiaro) sugli alberi alari SX e DX, con **pozzetto ribassato 4×4 nel pavimento** sotto gli ingranaggi (8 LDU di luce sotto i denti) e boccole `3713` gialle libere dalle pareti cuscinetto.
   - **Risultato cinematico (rapporto 1:1, gioco minimo)**: inclinando la cloche a **destra** → l'alettone **SX scende** e l'alettone **DX sale** → rollio aerodinamicamente corretto a destra!
3. **Separazione tra Struttura e Comandi**:
   - **Longherone anteriore *Double-Decker* (`sz = 24`)**: I-Beam Technic alto 6 plate a giunti sfalsati, assorbe il 100% della flessione alare senza mai trasmettere attrito agli alberi mobili.
   - **Alberi di torsione posteriori (`sz = 32`)**: due catene indipendenti di assi `3708` + giunti lisci `59443` + `3707` (con luce interna nei giunti per evitare compenetrazioni) guidate da **centine-cuscinetto Technic (`3701` orientati lungo Z)** fino al supporto d'estremità (`|sx| = 32`).
4. **Fissaggio reale dell'alettone sull'albero (`3 × 32064a` per lato — zero compenetrazioni)**:
   - Al posto di connettori Technic privi di stud, ogni alettone (15 × 5 stud) è fissato all'albero tramite **3 mattoncini `32064a` gialli** (foro a croce + 2 stud superiori + anti-stud inferiori).
   - La **pelle superiore (`sy = 15..16`)** si aggancia agli stud superiori dei `32064a` (sopra l'albero), la **pelle inferiore (`sy = 11`)** si aggancia sotto i `32064a` (sotto l'albero) e l'**anima del bordo d'uscita (`sy = 12..14`)** resta interamente *dietro* l'albero (`sz = 33..36`), lasciando il tunnel attorno all'albero completamente cavo e **1 stud pieno di luce davanti all'alettone** per ruotare liberamente a ±28°.

## Fattibilità di integrazione nell'aeroplano intero (`v4` / futuro `v5`)
**SÌ — 100% integrabile nell'aeroplano intero in scala `v4` (72 cm)!**
- **Scoperta chiave di simmetria**: i fori dei mattoncini Technic cadono esattamente *a metà tra due stud*, quindi la nostra **simmetria pari della `v4` (carena 12 stud, fusoliera superiore 8 stud, abitacolo 6 stud)** allinea automaticamente la cloche, tutti i cuscinetti e i 3 ingranaggi conici esattamente sull'asse `X = 0`!
- **Unico accorgimento strutturale per integrarlo nella `v4` intera**: mantenere l'albero posteriore degli alettoni **orizzontale e rettilineo** (senza gradini lungo `sz = 32`), ricavando il diedro positivo visivo rastremando verso l'alto la sola pelle inferiore dell'ala (da 7 plate alla radice a 4 plate in punta), oppure inserendo due **giunti cardanici (`61903`)** alla radice alare se si desidera un diedro fisico inclinato.

## Statistiche `B6`
- **Dimensioni banco prova**: 52,0 cm apertura × 24,0 cm lunghezza × 9,0 cm altezza
- **Pezzi**: **961 pezzi** (90 lotti BrickLink), **0 collisioni voxel**, **0 collisioni 3D Technic/Studio**, **100% pezzi reali verificati**

## File per BrickLink Studio (`.mpd` a 4 submodel per rotazione in 1 clic)
Oltre al classico `.ldr` piatto, è presente **`macchi_m33_b6_ailerons_bench.mpd`** suddiviso in 4 submodel con il perno d'origine già centrato sugli alberi Technic (`0, -110, 640`):
- `struttura_fissa.ldr` (802 pezzi): scafo, culla, longherone, cuscinetti e ala fissa
- `sub_cloche.ldr` (11 pezzi): cloche completa + albero Z + ingranaggio centrale
- `sub_alettone_sx.ldr` (74 pezzi): ingranaggio + semialbero SX + 3× `32064a` + alettone sinistro
- `sub_alettone_dx.ldr` (74 pezzi): ingranaggio + semialbero DX + 3× `32064a` + alettone destro

In Studio basta cliccare uno dei 3 submodel mobili (o selezionarlo nella *Step List* a destra) e premere **`H` (Hinge)** per ruotarlo attorno all'albero.

