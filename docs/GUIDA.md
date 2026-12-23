# Guida rapida a Kite

Kite è il "cervello di volo" di un drone da riprese, provato in un simulatore. Tu scrivi cosa vuoi filmare, per esempio
*«gira attorno al boschetto e poi segui la macchina rossa»*. Un modello di linguaggio sul tuo PC lo trasforma in un
piano di volo, e il drone simulato lo vola. Niente di quello che fai qui tocca un drone vero.

Questa guida è per chi prova Kite: come avviarlo, come chiedere una ripresa, come correggere il piano e cosa mandarci
quando qualcosa non va. I pulsanti nel programma sono in inglese, e qui sono scritti **così**.

---

## 1. Avviarlo

**Cosa serve:** Windows 10 o 11 a 64 bit, circa 8 GB liberi su disco e una scheda video con circa 8 GB di memoria
(AMD, NVIDIA o Intel, driver aggiornati). Senza una scheda adatta il modello gira sul processore, molto più lentamente.

### Se hai ricevuto lo zip "Kite-tester"

Estrai lo zip in una cartella qualsiasi e fai doppio clic su `Kite.cmd`. Non serve installare nulla; leggi anche il
`LEGGIMI.txt` dentro lo zip.

### Se hai il repository (git o GitHub Desktop)

1. Fai doppio clic su **`Avvia Kite.cmd`**, nella cartella principale del repository.
2. La prima volta controlla che ci sia il **.NET SDK 9**. Se manca, apre la pagina per scaricarlo: scegli *SDK 9.0 →
   Windows x64 Installer*, installalo e fai di nuovo doppio clic su `Avvia Kite.cmd`.
3. La prima volta compila Kite (un minuto o due); le volte dopo parte in pochi secondi.

La finestra nera resta aperta mentre Kite gira: se il programma si chiude da solo, lì c'è il motivo. Copialo e
mandacelo (vedi [sezione 8](#8-se-qualcosa-non-va)).

Per avere l'ultima versione, chiudi Kite e fai doppio clic su **`Aggiorna Kite.cmd`**. Con GitHub Desktop: *Fetch
origin*, poi *Pull origin*.

> Se Windows mostra "Windows ha protetto il PC", clicca *Ulteriori informazioni* → *Esegui comunque*. Lo script fa
> solo quello che c'è scritto sopra: puoi aprirlo con il Blocco note e leggerlo.

---

## 2. Il menu iniziale

All'avvio scegli:

- **dove volare**: *Test field* (campagna con una strada ad anello, un boschetto, una cascina, una macchina rossa e
  alcune persone) oppure *Milano CityLife* (le tre torri, il parco, la piazza);
- **il vento**: *Calm* va bene per iniziare;
- **START IN**: lascia **Written brief**, già selezionato se sei partito da `Avvia Kite.cmd`.

Premi **START**. Si apre la mappa vista dall'alto, con la casella per scrivere in basso a sinistra e il pannello
**Mission** a destra.

---

## 3. La prima volta: scaricare il modello

Al primo avvio, sopra la casella compare *no model on this PC yet* con il pulsante **Download the model (7.0 GB)**.
Cliccalo: Kite scarica il server llama.cpp e il modello Gemma 4 12B, ne controlla l'integrità e poi li usa da solo.

- Sono 7 GB: serve un po' di pazienza. La barra mostra velocità e tempo rimasto.
- **Pause** ferma il download. Al clic successivo riprende da dove era arrivato, anche dopo aver chiuso Kite.
- Quando il pallino accanto ad *ASK THE MODEL* diventa verde con il nome del modello, sei pronto.

Il modello gira sulla scheda video del tuo PC: non manda niente su internet.

> Se usi già LM Studio e c'è un file `kite-llm.json` nella cartella, Kite usa quello e non mostra il pulsante.
> Ricordati di avviare il server di LM Studio, oppure rinomina il file per usare il modello integrato.

---

## 4. Chiedere una ripresa

1. Scrivi nella casella cosa vuoi filmare, in italiano o in inglese.
2. Premi **PLAN IT** (o Invio).
3. In qualche secondo il percorso si disegna sulla mappa passo per passo; a destra compaiono il riassunto e i passi.

Per cominciare, nel pannello a destra c'è **Try one**: clicca un esempio, poi **PLAN IT**.

### Cosa sa fare

| Vuoi... | Prova a scrivere |
|---|---|
| girare attorno a qualcosa | «Fai un giro attorno al boschetto a 40 metri» |
| seguire qualcuno | «Segui l'auto rossa da dietro per 30 secondi» |
| tenere il soggetto da un lato | «...tienila sulla destra dell'inquadratura» |
| fermarti e guardare | «Sali sopra il prato nord a 80 metri e resta fermo 45 secondi a guardare la cascina» |
| percorrere una strada | «Percorri tutto l'anello stradale a 25 metri, a 6 metri al secondo» |
| una ripresa che si apre | «Un reveal lento della cascina» |
| avvicinarti piano | «Avvicinati lentamente all'escursionista partendo da 60 metri» |
| una panoramica | «Vola sopra il prato ovest a 30 metri e fai una panoramica completa» |
| una spirale | «Fai due giri attorno al boschetto salendo da 20 a 60 metri» |
| inquadrare dall'alto | «...poi inquadra il centro del boschetto dall'alto» |
| **fino a quando succede qualcosa** | «Segui la macchina **fino alla prima curva**, poi...» |
| **aspettare il soggetto** | «**Aspetta** sopra il boschetto **che** l'auto rossa **arrivi** all'angolo nord-ovest, poi seguila» |
| **un certo numero di giri** | «...seguila da dietro **per due giri**» |
| impostazioni della camera | «4K a 24 fps, profilo log, otturatore a 180 gradi» |
| come finire | «...e torna a casa» / «...poi atterra lì» |

Puoi mettere più cose in fila con «poi». Il drone esegue i passi in ordine.

### Per farti capire meglio

- **Usa i nomi che vedi sulla mappa**: *boschetto*, *cascina*, *anello stradale*, *Torre Generali*, *auto rossa*,
  *jogger*. Il modello conosce solo quello che c'è sulla mappa.
- **I numeri aiutano**: altezza in metri, durata in secondi, velocità in m/s. Se non li dai, il programma sceglie
  valori ragionevoli.
- Se il modello non capisce, fa una domanda (in giallo). Clicca **Answer in the request box**, aggiungi la risposta in
  fondo alla richiesta e ripremi **PLAN IT**.
- Le persone che non fanno parte delle riprese, come i passanti, non possono essere filmate e non sono sulla mappa:
  nessuno sa in anticipo dove saranno. In volo il drone tiene 30 m da chi vede e non è il soggetto.
- Sulla mappa i partecipanti (auto rossa, jogger...) compaiono come **percorso tratteggiato**: è il giro che la
  produzione ha dato loro, non dove sono adesso. Durante il volo compare quello che vede la camera: il soggetto
  cerchiato, le altre persone in arancione con il loro cerchio di 30 m. Il pulsante **Sim truth** in alto mostra dove
  sono davvero tutti (serve solo per controllare il simulatore).

### La casella di testo

Funziona come un normale campo di testo:

- trascina col mouse per selezionare; doppio clic seleziona una parola, triplo clic tutto il testo;
- **Shift + frecce** estende la selezione; **Ctrl+A** seleziona tutto;
- **Ctrl+C / Ctrl+X / Ctrl+V** copiano, tagliano e incollano; **Ctrl+Z** annulla, **Ctrl+Y** ripete;
- **Shift+Invio** va a capo, **Invio** manda la richiesta.

---

## 5. Controllare e correggere il piano

Nel pannello **Mission**, sotto **Plan**, ci sono i passi numerati, con gli stessi colori del percorso sulla mappa.
**Clicca un passo per modificarlo.**

- **Passi con un percorso** (orbite, spostamenti, strade): clicca **Edit on the map**, oppure trascina direttamente un
  loro punto sulla mappa.
  - Trascina i punti per spostarli.
  - Con lo strumento **Waypoint** (tasto W), un clic su un tratto aggiunge un punto; **Canc** toglie il punto
    selezionato.
  - Sotto la lista dei punti puoi cambiare altezza, velocità, sosta e cosa inquadra la camera.
  - Quando hai finito premi **Done** (o Invio).
- **Passi su un soggetto** (segui, orbita attorno a una persona o a un veicolo, reveal...): compaiono i controlli
  **-** / **+** per distanza, altezza e durata. Se il passo finisce con un evento, come la prima curva, imposti
  quanto aspettare al massimo.
- **Move up** / **Move down** cambiano l'ordine dei passi; **Delete step** toglie il passo selezionato.
- **Undo** (o Ctrl+Z) annulla qualunque modifica.

Dopo una modifica, Kite ricontrolla tutto il piano: area consentita, limite di vista (VLOS), zone vietate, edifici,
batteria e camera.

- In verde, *Your edits check out*: si può volare.
- In rosso, *To fix before flying*: c'è un problema da sistemare. Per esempio, *WP1 is inside no-fly zone
  'Farmhouse'* vuol dire che basta trascinare quel punto fuori dal cerchio rosso.

Se il modello ha prodotto un piano con problemi che non è riuscito a risolvere, li vedi in rosso in alto. Puoi
correggerli tu così, oppure riscrivere la richiesta.

### Le conferme che spettano solo a te

Sotto **Only you can confirm these** ci sono le cose che il programma non può sapere da solo. Per esempio, che la
persona filmata è d'accordo, o che la piazza è vuota. Spunta le caselle: finché non lo fai, il volo non parte.

---

## 6. Volare

Premi **FLY THE PLAN** (o Invio nella mappa) una sola volta. Segui le fasi in basso nel pannello.

1. **ARM** richiede l'armamento via radiocomando e attende la conferma in telemetria.
2. **TAKEOFF** parte solo dopo la conferma, anche usando **T** o il pulsante di decollo dalla vista 3D.
3. Raggiunta la modalità **HOLD** in volo, il planner abilita **SHOT** e avvia il piano. Il decollo con **T** termina in **HOLD**.

Se la conferma di ARM manca per 3 secondi dopo l'armamento, il lancio si ferma.
Controlla collegamento e avvisi prima di riprovare. In vista 3D Invio cambia manualmente lo stato di ARM.

- **Tab** passa alla vista 3D e torna alla mappa. Nella vista 3D vedi anche il riquadro con quello che riprende la
  camera.
- **STOP (hold)** ferma la ripresa. Nel simulatore annulla anche un decollo ancora in coda.
  Se il controllore ha già iniziato la salita, il drone la completa e passa in **HOLD**.
- **FORCE LAND** fa scendere il drone sul posto.
- **KILL MOTORS** (tieni premuto 1 secondo) spegne i motori: è l'emergenza estrema, il drone cade.
- Toccare una levetta (frecce o W/A/S/D nella vista 3D) restituisce subito il comando al "pilota".
- **Esc** riporta al menu iniziale.
- **F1** mostra tutti i comandi della vista 3D.

Prova pure a mettere in difficoltà il drone: vento forte dal menu o dal pannello **WIND**, perdita del collegamento con
**Ctrl+1** / **Ctrl+2**, batteria scarica con **Ctrl+5**. Il drone deve sempre reagire in modo sicuro, e se non lo
fa vogliamo saperlo.

---

## 7. Senza il modello: disegnare a mano

Puoi anche disegnare il percorso da solo:

- **Waypoint** (W): clic sulla mappa per aggiungere punti.
- **Target** (T): clic su una persona o un veicolo per seguirlo con la camera, o su un edificio per inquadrarlo.
- **Example** carica un percorso già pronto.
- **Save** / **Load** salvano e ricaricano in `missions/`.

---

## 8. Se qualcosa non va

Mandaci:

1. **cosa hai scritto** e **cosa ti aspettavi**, più uno screenshot se puoi;
2. la **cartella del log**: dopo ogni richiesta, il pulsante **open log** nel pannello apre la cartella con la
   richiesta, le risposte del modello e il piano. Tutti i log stanno in `logs/` nella cartella di Kite;
3. se Kite si è chiuso da solo, il **testo nella finestra nera** (selezionalo, Invio per copiarlo).

### Problemi comuni

| Cosa vedi | Cosa fare |
|---|---|
| `Avvia Kite.cmd` apre la pagina di .NET | Installa il .NET SDK 9 (Windows x64 Installer) e riprova |
| *La compilazione non è riuscita* | Esegui `Aggiorna Kite.cmd`; se resta, mandaci il testo |
| Il download si ferma o va lento | **Pause** e di nuovo **Download**: riparte da dove era arrivato |
| *start LM Studio's server* in rosso | C'è un `kite-llm.json` che punta a LM Studio: avvia il server di LM Studio, o rinomina il file per usare il modello integrato |
| Il modello è molto lento | Chiudi giochi o programmi che usano la scheda video; la prima richiesta dopo l'avvio è sempre la più lenta |
| *THE PLAN HAS PROBLEMS* | Leggi i punti in rosso nel pannello e correggi il passo indicato (sezione 5), o riformula la richiesta |
| *CONFIRM THE CHECKS ABOVE* | Spunta le conferme sotto *Only you can confirm these* |
| L'interfaccia è troppo piccola o grande | **Ctrl+=** / **Ctrl+-**; **Alt+Invio** a schermo intero |
