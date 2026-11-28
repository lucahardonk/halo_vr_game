# fusion_camera_gyro — AprilTag (Kinect v1) + gyro IMU, orientamento fluido con slerp

Fonde il **tracking AprilTag** della Kinect v1 (dal test `tag_mouse_control`) con il **giroscopio
dell'IMU** (Nano 33 BLE Sense Rev2, via BLE, dal test `bluetooth_test`).

L'idea concordata in fase di brainstorming:

- la **camera** da' la posa **assoluta** del tag, ma solo a ~**30 Hz**;
- il **gyro** dell'IMU — montata **solidale all'AprilTag** — propaga l'orientamento ad **alta
  frequenza** (~100–200 Hz) tra un frame camera e l'altro;
- a ogni frame camera la deriva accumulata dal gyro viene **ritirata con uno slerp dolce**
  (NON un reset secco) verso la posa assoluta.

Niente Madgwick e **niente magnetometro**: la camera e' la verita' a lungo termine, il gyro
da' la fluidita' a breve termine. Risultato: orientamento liscio e a bassa latenza che non
deriva nel tempo.

> IMU e tag sono considerati **lo stesso corpo rigido**: per questo test il frame del gyro
> coincide con quello del tag (nessuna trasformazione, `R_GYRO_TO_TAG = identita'` in
> `fusion.py`). Se un giorno monterai l'IMU ruotata rispetto al tag, basta cambiare quella
> matrice costante.

## Come funziona (due passi)

```
predict(gyro, t)   ad ogni campione IMU :  q <- q (x) dq(omega*dt)     [integrazione corpo-frame]
correct(q_cam, p_cam, t) ad ogni frame  :  q <- slerp(q, q_cam, gain)  [aggancio alla camera]
```

- `--slerp` (default **0.15**) e' il guadagno della correzione: **basso** = piu' liscio, piu'
  "gyro" tra i frame (ma recupera la verita' camera piu' lentamente); **alto** = segue la
  camera piu' da vicino (ma piu' a scatti). 0.15 e' un buon punto di partenza.
- Il **bias statico** del gyro viene stimato automaticamente ai primi ~150 campioni **tenendo
  la scheda ferma** all'avvio (vedi il messaggio "stima bias..." / "bias ok").
- Un **vuoto temporale** oltre 0.5 s (es. tag perso a lungo) non viene integrato, per non
  accumulare un salto.

## Lo ZERO (INVIO) e il controllo mouse

Quando premi **INVIO** registro la **posizione iniziale e l'orientamento correnti**: quello
diventa lo **0**. Da quel momento l'uscita e' **relativa** allo zero:

- orientamento relativo `R/P/Y` in gradi;
- posizione relativa `x/y/z` in metri, espressa nel frame dello zero.

**INVIO fa tre cose insieme:** azzera l'orientamento **e centra il cursore** sul monitor
(calibrando il puntatore sulla posa fusa corrente), **salva lo zero** nel file `transforms.json`
(lo **sovrascrive**) e **ricarica la trasformazione** `centro_tag_imu` dal file (cosi' gli edit a mano si
applicano senza riavviare). Premi INVIO di nuovo in qualunque momento per ri-azzerare +
ri-centrare. Premi **SPAZIO** per mettere **in pausa / riattivare** il movimento del cursore
(utile per riprendere il controllo con la mano).

Nella riga di stato periodica (`[out ...Hz gyro / ...Hz cam] RPY=[...] pos=[...] BTN=...`)
il campo **`BTN`** mostra lo stato dei **7 pulsanti** dell'IMU (bit0..bit6, `1` = premuto),
come nel vecchio visualizzatore `bluetooth_test`.

### Come si muove il cursore

Stesso metodo "laser pointer" della demo `tag_mouse_control` (catena `T1/T2/T3`), **ma guidato
dall'orientamento FUSO** (camera + gyro): il raggio che esce dal tag viene proiettato sul
piano dello schermo. Siccome l'orientamento e' aggiornato dal gyro ad alta frequenza, il
**cursore si muove fluido anche tra un frame camera e l'altro**, e la camera lo riancora
senza deriva.

- Il cursore e' **limitato a un solo monitor** (`--monitor`, default **0**) e, all'INVIO,
  parte **centrato**.
- Backend: su Linux usa un **puntatore virtuale del kernel** (`/dev/uinput`, funziona anche
  su Wayland); se non disponibile ripiega su `pyautogui` (solo X11). Scegli con `--mouse`.
- I tasti **INVIO/SPAZIO sono globali** (letti da `/dev/input`), quindi funzionano anche se la
  finestra della preview non e' in primo piano.
- Per **invertire la direzione** di un asse usa `--invert-x`, `--invert-y`, `--invert-z`
  (prova al volo); per renderlo permanente metti `inverti_assi_xyz` nel JSON (vedi sotto).
  `--no-mirror` disattiva lo specchio X dello schermo (handedness della camera). `--reach`
  regola quanta "portata" (metri) copre mezza larghezza di schermo; `--smooth` (0..1) la morbidezza.
- In modalita' `--demo` il mouse e' **disattivato** apposta (non ruba il cursore nei test);
  usa `--no-mouse` per disattivarlo anche sull'hardware reale.

### Debug orientamento tag vs IMU (overlay + HUD + terminale, attivo di default)

Serve a **chiarire gli assi**: confronta l'orientamento del tag visto dalla camera con
quello dell'IMU misurato dal **solo giroscopio** (nessuna correzione camera).

Come funziona: al primo aggancio del tag (e di nuovo quando il bias gyro e' stimato, a ogni
INVIO o premendo **`r`** nella finestra) l'IMU "gyro-only" viene allineata a `R_tag @ R5`
(R5 = rotazione di `centro_tag_imu` in `transforms.json`). Da li' segue solo il gyro.
**Se R5 e' giusta, ruotando il tag le due terne restano sovrapposte**; se e' sbagliata si
separano subito.

Overlay sull'immagine:

| Elemento | Colore | Significato |
|---|---|---|
| `Tag X/Y/Z` (spesso) | rosso / verde / blu | assi del tag dalla posa AprilTag (X destra, Y giu', Z dentro il tag) |
| `prev X/Y/Z` (sottile) | rosso / verde / blu | IMU **prevista** da T5 (dove pensiamo sia la scheda) |
| `IMU X/Y/Z` | arancione / ciano / magenta | IMU **misurata dal solo gyro** (stessa origine della prevista) |
| `g` | giallo | gravita' dall'accelerometro (media mobile), verso il basso |

HUD in basso a destra: vista 3D del frame camera (`cX/cY/cZ` grigi) con terna tag (`TX..`),
IMU gyro (`IX..`) e gravita' (nell'HUD ruotata con l'orientamento gyro), piu' RPY del tag,
RPY dell'IMU, delta (verde < 10°, arancio < 30°, rosso oltre) e `g` normalizzata nel frame IMU.

A terminale (ogni `--debug-every N` frame con tag, default 3; `--no-debug-orient` per spegnere):

```
[orient] TAG RPY=[...]  IMU(gyro) RPY=[...]  dRPY(IMU-tag)=[...]  |d|=..deg
[orient] angolo freccia IMU(gyro) vs IMU prevista: X=.. Y=.. Z=.. deg   (≈0 allineati, ~180 invertito)
[orient] g norm: IMU=[...] tag=[...] cam=[...]   tilt acc R=.. P=..
[orient] rotaz. deg/s: tag(cam)=[...] dom=+X | IMU->tag=[...] dom=+X (IMU grezzo dom=+X muso) -> OK stesso asse e segno
```

L'ultima riga e' la piu' utile per tarare R5: **ruota il tag deciso (> 40°/s) attorno a un
solo asse** e confronta l'asse di rotazione visto dalla camera (frame tag) con quello del gyro
portato nel frame tag da R5. `ASSI DIVERSI` / `SEGNO INVERTITO` = correggi
`matrice_rotazione_3x3` (righe = assi tag, colonne = assi IMU); `IMU grezzo` dice su quale
asse fisico della scheda (muso/ala-sx/dorso) sta ruotando. Gli RPY sono ZYX in gradi, nel
frame camera; l'IMU RPY e' l'orientamento del tag implicato dal gyro, quindi direttamente
confrontabile con quello del tag. Il gyro deriva lentamente: premi `r` per riallineare.

### Diagnosi assi (`--debug-axes`)

Se muovendo il tag a **destra/sinistra** il cursore si **alza/abbassa** (invece di restare
sulla linea orizzontale), gli assi della camera e quelli dell'IMU **non combaciano**. Con
`--debug-axes` il programma stampa, ad ogni riga, tre righe extra per capirlo:

```
[axes] CAM  vel(cam)=[+..  +..  +..] m/s  dom=+X destra | CAM->tag=[..] dom=+X destra
[axes] IMU  acc_din(imu)=[+.. +.. +..] m/s2 dom=+Y ala-sx | IMU->tag=[..] dom=+X destra
[axes] confronto nel frame TAG -> asse spostamento vs asse accel: SI (stesso asse)
```

- `CAM vel(cam)` = **direzione in cui si sta spostando il tag** vista dalla camera (frame camera:
  X destra, Y giu', Z lontano). `dom` indica l'asse dominante con segno ed etichetta.
- `CAM->tag` = la stessa velocita' riportata nel **frame del tag** (usando l'orientamento fuso).
- `IMU acc_din(imu)` = **accelerazione dinamica** dell'IMU (gravita' gia' sottratta, frame IMU:
  X muso, Y ala-sx, Z dorso).
- `IMU->tag` = la stessa accelerazione portata nel **frame del tag** con la matrice di
  allineamento `centro_tag_imu` (`T5`).
- L'ultima riga confronta, **nel frame del tag**, l'asse dello spostamento (camera) con l'asse
  dell'accelerazione (IMU), **ignorando il segno**: `SI` = stesso asse (allineamento giusto),
  `NO (assi diversi!)` = la matrice di allineamento ruota male (origine del problema dx/sx -> su/giu').

Come usarlo: lancia con `--debug-axes`, poi fai una **spinta decisa** del tag solo verso
**destra** e guarda che `CAM->tag` e `IMU->tag` cadano sullo **stesso asse**. Ripeti per
**alto/basso**. Nota: l'accelerometro misura l'**accelerazione**, non la velocita': durante la
spinta punta nel verso del moto, in **frenata si inverte** — per questo confrontiamo l'asse
(non il verso) e serve un movimento deciso, non lentissimo. In `--demo` l'IMU sintetica manda
solo gravita', quindi `acc_din` resta "fermo": serve l'hardware vero per leggere l'accel.

## Trasformazione, inversione assi e offset (`transforms.json`)

La geometria sta in **un solo file JSON** (`transforms.json`, accanto allo script — override con
`--transforms`), facile da editare a mano. Viene creato ai valori **identita'** al primo avvio.
Contiene **una sola** trasformazione da tarare (`centro_tag_imu`) più lo `zero` automatico.

| blocco | nome | a cosa serve |
|--------|------|--------------|
| `centro_tag_imu` | **Dal centro del tag all'IMU (roto-traslazione)** | posa dell'IMU rispetto al **centro** del tag (non il vertice): la rotazione orienta gli assi dell'IMU su quelli del tag (via `rotazione_gradi_xyz` **oppure** `matrice_rotazione_3x3`), `traslazione_m_xyz` (metri) e' l'offset fisico di montaggio, `inverti_assi_xyz` e' solo una prova rapida di **segno**. |
| `zero` | **Zero (riferimento)** | quaternione + posizione catturati con INVIO. **Sovrascritto** a ogni INVIO in automatico: **non** va editato a mano. La trasformazione sopra viene **conservata**. |

Angoli in **gradi**, ordine **xyz** con `R = Rz @ Ry @ Rx`; traslazioni in **metri**.

### Calibrazione AUTOMATICA degli assi (tasto `c`) — consigliata

La camera (30 Hz) da' l'orientamento assoluto del tag; tra un frame e l'altro lo interpola il
gyro (~100 Hz). Perche' l'interpolazione sia giusta il gyro, che misura nel frame dell'IMU, va
ruotato nel frame del tag con la rotazione di `centro_tag_imu` (R5). **La fusione ora usa R5**
(prima usava sempre l'identita': interpolazione giusta solo se gli assi IMU == assi tag).

Per misurare R5 invece di indovinarla:

1. avvia il programma con IMU connessa, aspetta `bias ok` (scheda ferma);
2. premi **`c`**: per 15 s (`--calib-secs`) ruota il tag avanti e indietro attorno a **tutti e 3
   gli assi**, tenendolo inquadrato (banda arancione con il conto alla rovescia);
3. a fine calibrazione il terminale stampa (righe `[calib]`): matrice stimata IMU -> tag,
   montaggio nominale piu' vicino (es. `tag Y = +IMU Z`), **differenza dalla matrice attuale**
   (`ALLINEATO` < 5 deg), ritardo camera vs gyro in ms, scala gyro (~1.00 = rad/s corretti),
   eccitazione dei 3 assi e coerenza dei dati;
4. premi **`s`** per salvarla in `transforms.json` (`matrice_rotazione_3x3`, azzera gli
   `inverti_assi`), la fusione si aggiorna subito; poi **INVIO** per rifissare lo zero;
5. ripeti `c`: ora deve dire `ALLINEATO`.

Come funziona: IMU e tag sono rigidi, quindi in ogni finestra di 3 frame la rotazione vista dalla
camera (frame tag) e quella integrata dal gyro (frame IMU) differiscono solo per R5; R5 si
ricava ai minimi quadrati (Kabsch/SVD), il ritardo e' quello che rende le coppie piu' coerenti.
Prova senza hardware con un montaggio simulato storto:
`python3 fusion_camera_gyro.py --demo --demo-mount 90 0 180 --auto-calib 2`.

### Allineare gli assi dell'IMU al tag: matrice SO(3)

Quando l'orientamento di montaggio dell'IMU e' **arbitrario** (non lo conosci, oppure poi lo
inclini di proposito) non basta invertire un segno: serve una **vera rotazione SO(3)**, che puo'
anche **scambiare** gli assi (es. X dell'IMU → Y del tag). Per questo c'e'
`centro_tag_imu.matrice_rotazione_3x3`: se la valorizzi (non `null`), **sostituisce**
`rotazione_gradi_xyz`. Convenzione: **righe = asse del tag, colonne = asse dell'IMU**; la matrice
viene proiettata sulla SO(3) piu' vicina (SVD, determinante forzato a +1), quindi basta scrivere una
**matrice di permutazione con segni** — non deve essere perfettamente ortonormale.

```jsonc
// identita' (IMU gia' allineato al tag)
"matrice_rotazione_3x3": [[1,0,0],[0,1,0],[0,0,1]]
// scambia X<->Y (X_imu -> Y_tag, Y_imu -> X_tag), Z invariato
"matrice_rotazione_3x3": [[0,1,0],[1,0,0],[0,0,1]]
// rotazione di +90 deg attorno a Z (X_imu -> Y_tag, Y_imu -> -X_tag)
"matrice_rotazione_3x3": [[0,-1,0],[1,0,0],[0,0,1]]
```

Se preferisci angoli invece della matrice, lascia `matrice_rotazione_3x3: null` e usa
`rotazione_gradi_xyz` (per esempio `[0,0,90]` = +90 deg su Z).

**Roto-traslazione completa SE(3) (matrice 4×4).** Se vuoi definire rotazione **e** traslazione in
un solo oggetto, usa `centro_tag_imu.matrice_rototrasl_4x4`: se valorizzata (non `null`) ha la
**precedenza su tutto** (angoli, matrice 3×3 e `traslazione_m_xyz`). La parte 3×3 e' la rotazione
(proiettata su SO(3)), l'ultima colonna `[:3,3]` e' la traslazione in metri, l'ultima riga deve essere
`[0,0,0,1]`. Per ora l'origine resta a `0,0,0`:

```jsonc
// identita' con origine a 0,0,0
"matrice_rototrasl_4x4": [[1,0,0, 0],
                          [0,1,0, 0],
                          [0,0,1, 0],
                          [0,0,0, 1]]
```

### Inversione rapida di segno (solo per provare)

`inverti_assi_xyz` **non** e' una rotazione: e' uno **specchio** (ribalta il segno/direzione di un
asse, non lo scambia). Serve solo come prova veloce. Ordine **[X, Y, Z]**:

| cosa invertire | `inverti_assi_xyz` |
|---|---|
| asse X | `[true, false, false]` |
| asse Y | `[false, true, false]` |
| asse Z | `[false, false, true]` |
| es. X + Z | `[true, false, true]` |

Salva il file e premi **INVIO** nel programma: l'edit (matrice, angoli, inversioni, offset) si applica
**al volo**, senza riavviare. I flag `--invert-x/-y/-z` fanno lo specchio temporaneamente (per
**provare** quale asse invertire) e si combinano col JSON in **XOR** (flag + JSON sullo stesso asse =
si annullano). Per l'offset di montaggio dell'IMU rispetto al centro del tag usa
`centro_tag_imu.traslazione_m_xyz`.

> Dato che l'INVIO salva lo `zero` nel file, `transforms.json` diventa "modificato" per git: se
> non vuoi tracciare lo zero puoi aggiungerlo a `.gitignore`.

## Camera capovolta (`--rot180`)

Se monti la **camera a testa in giu'**, passa `--rot180`: ruoto il feed di **180 gradi**
prima del rilevamento, cosi' si correggono **sia l'immagine sia le direzioni** in un colpo
solo. Gli intrinseci restano validi perche' il punto principale della Kinect v1 e' il centro
esatto del sensore 640x480.

## File

| file | cosa fa |
|------|---------|
| `fusion_camera_gyro.py` | avvio: apre camera + IMU, ciclo predict/correct, controllo mouse, INVIO=zero+centra |
| `fusion.py` | `GyroCameraFusion`: predict (gyro), correct (slerp verso camera), set_zero, fused_pose, stato pulsanti, snapshot |
| `transforms.py` | trasformazione `centro_tag_imu` (+ `zero` automatico): load/save, matrici euler, inversione assi, `save_zero` |
| `mouse_pointer.py` | controllo mouse "laser pointer": geometria monitor, backend uinput/pyautogui, tasti globali, `ScreenMapper` |
| `quaternion.py` | quaternioni Hamilton (solo numpy): multiply, slerp, matrice, rotvec, euler |
| `camera_tag.py` | `CameraSource` (Kinect v1 + AprilTag, da tag_mouse_control) e `SyntheticCamera` |
| `imu_ble.py` | `ImuBle` (gyro via BlueZ/D-Bus, da bluetooth_test) e `SyntheticImu` |
| `test_fusion.py` | test della matematica, **senza hardware** (solo numpy) |

## Setup (sul NUC, Ubuntu)

Si usa il **venv unico** dei test preliminari. Dalla cartella `test_preliminari/`:

```bash
# pacchetti di sistema (una volta):
sudo apt install python3-venv libfreenect-dev bluez

cd test_preliminari
./setup_venv.sh                 # crea/aggiorna .venv e installa TUTTE le dipendenze
source .venv/bin/activate
```

(Le dipendenze di questo test — numpy, opencv-contrib-python, dbus-fast, **evdev**, **pyautogui**
— sono gia' incluse nel `requirements.txt` aggregato.)

### Permessi per il cursore virtuale (uinput)

Per muovere il cursore con `/dev/uinput` (il backend migliore, funziona anche su Wayland) e per
leggere i tasti globali da `/dev/input` serve una volta sola:

```bash
sudo modprobe uinput
sudo usermod -aG input "$USER"      # poi logout/login
# regola udev per dare accesso al gruppo 'input' su uinput:
echo 'KERNEL=="uinput", GROUP="input", MODE="0660"' | sudo tee /etc/udev/rules.d/99-uinput.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Se non vuoi configurarlo, lo script ripiega su `pyautogui` (solo X11) con `--mouse pyautogui`.

## Uso reale (Kinect + IMU)

1. **Connetti l'IMU dalla GUI Bluetooth di Ubuntu** (come nel test `bluetooth_test`): lo
   script **non** scansiona e **non** si connette, trova via D-Bus il dispositivo `IMU_BTN`
   gia' connesso e attiva le notifiche.
2. Inquadra l'AprilTag con la Kinect. Tieni la **scheda ferma** qualche secondo (stima bias).
3. Avvia:

```bash
cd test_preliminari/fusion_camera_gyro
# tag reale 65 mm, camera capovolta, cursore sul monitor 0:
python3 fusion_camera_gyro.py --tag-size 0.065 --monitor 0 --rot180
# opzionale: --address 18:FE:03:D9:D4:4B  (MAC dell'IMU gia' connessa)
# opzionale: --tag-id 0   --index 0   --slerp 0.12   --no-preview
# direzione al contrario? aggiungi --invert-x / --invert-y / --invert-z
# niente cursore (solo lettura posa)? aggiungi --no-mouse
```

- **INVIO** = fissa lo zero **e centra il cursore** · **SPAZIO** = pausa/riprendi cursore ·
  **q / ESC / Ctrl+C** = esci.
- La finestra mostra il tag rilevato e, in sovrimpressione, Hz gyro/camera, stato bias e
  orientamento/posizione relativi.

## Prova senza hardware (demo sintetica)

Camera e IMU vengono simulate con lo **stesso** moto noto, cosi' puoi vedere la fusione
funzionare senza Kinect ne' BLE:

```bash
cd test_preliminari/fusion_camera_gyro
python3 fusion_camera_gyro.py --demo --no-preview --duration 6 --auto-zero 1.5
```

Dovresti vedere `~150 Hz gyro / ~30 Hz cam` e un RPY/posizione relativi che seguono il moto.

E i test della sola matematica:

```bash
python3 test_fusion.py
```

## Note

- Verificato **in sintetico** su questa macchina (demo + `test_fusion.py`): la matematica e
  l'avvio sono a posto. La catena **hardware reale** (Kinect v1 + BLE) **non** e' testabile
  qui — va provata sul NUC.
- Se durante i movimenti la fusione "combatte" (scatti quando arriva il frame camera), prova
  ad abbassare `--slerp`; se invece l'IMU risulta ruotata rispetto al tag, imposta
  `R_GYRO_TO_TAG` in `fusion.py`.
- Il **controllo mouse** (mapping orientamento fuso -> cursore, metodo `tag_mouse_control`) e' ora
  integrato in `mouse_pointer.py`: verificato **in sintetico** (`test_screen_mapper`), ma la
  prova con mouse reale va fatta sul NUC.
