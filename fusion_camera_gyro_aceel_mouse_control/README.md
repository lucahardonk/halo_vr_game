### fusion_camera_gyro — puntatore AprilTag + gyro IMU

Unisce `tag_mouse_control` (Kinect v1 + AprilTag → mouse "laser pointer") e `bluetooth_test`
(IMU Nano 33 BLE via BlueZ). La camera dà la posa assoluta del tag a ~30 Hz, il gyro (~100 Hz)
propaga l'orientamento fra un frame e l'altro; a ogni frame camera la deriva è ritirata con uno slerp.

### File

| file | cosa fa |
|---|---|
| `fusion_camera_gyro.py` | programma principale: preview, tasti, overlay assi tag + gravità, mouse |
| `fusion.py` | fusione orientamento + posizione e stato condiviso protetto da lock |
| `translation.py` | predizione inerziale breve e correzione traslazionale alpha-beta |
| `transforms.py` / `transforms.json` | matrice 4x4 `T_tag_imu` fra centro tag e centro IMU |
| `camera_tag.py` | Kinect + stima posa AprilTag (da `tag_mouse_control`) |
| `imu_ble.py` | stream BLE dell'IMU_BTN via D-Bus (da `bluetooth_test/test_receiver.py`) |
| `mouse_pointer.py` | geometria monitor, backend mouse, metodo T1/T2/T3 (da `tag_mouse_control`) |
| `quaternion.py` | quaternioni minimi (numpy) |
| `button_input.py` | 9 pulsanti del controller → tasti W S D A Q E R + click sx/dx (pynput, solo sui fronti) |
| `firmware/halo_controller/halo_controller.ino` | firmware Nano 33 BLE Sense Rev2: IMU + 9 pulsanti → BLE 38 byte |
| `test_fusion.py` / `test_translation.py` / `test_buttons.py` | test senza hardware |

### Uso

```bash
source ../.venv/bin/activate
python3 test_fusion.py                                   # 8 test preesistenti
python3 -m unittest -v test_translation                  # test traslazione e overlay
python3 fusion_camera_gyro.py --rot180                   # Kinect capovolta + IMU reale
python3 fusion_camera_gyro.py --rot180 --address 18:FE:03:D9:D4:4B --no-mouse
python3 fusion_camera_gyro.py --demo --no-preview --duration 6 --auto-zero 2   # senza hardware
```

L'IMU va connessa PRIMA dalla GUI Bluetooth di Ubuntu (lo script non scansiona).
`--tag-size` è 0.065 m di default.

Procedura (uguale a `tag_mouse_control`): tag perpendicolare allo schermo a ~50 cm, **INVIO** →
zero e cursore al centro del monitor. **SPAZIO** mette in pausa il cursore, **q** esce.

### Firmware e pulsanti del controller

Caricare `firmware/halo_controller/halo_controller.ino` (librerie `ArduinoBLE` + `Arduino_BMI270_BMM150`).
Tutti i pulsanti sono `INPUT_PULLUP` (un capo al pin, l'altro a GND): premuto = LOW = bit a 1.

| bit | pin | azione PC |
|---|---|---|
| 0 | D2 | tasto W |
| 1 | D3 | tasto S |
| 2 | D4 | tasto D |
| 3 | D5 | tasto A |
| 4 | D6 | tasto Q |
| 5 | D7 | tasto E |
| 6 | D8 | tasto R |
| 7 | D9 | click sinistro |
| 8 | D10 | click destro |

Pacchetto BLE notify (38 byte, little-endian, `struct "<9fH"`):

| byte | campo |
|---|---|
| 0–11 | `float32` ax, ay, az (m/s²) |
| 12–23 | `float32` gx, gy, gz (°/s) |
| 24–35 | `float32` mx, my, mz (µT) |
| 36–37 | `uint16` button_mask (bit 9–15 = 0) |

`imu_ble.decode_payload()` accetta anche il vecchio frame da 37 byte di `bluetooth_test.ino`.
L'emulazione invia press al fronte 0→1 e release al fronte 1→0 (nessuno spam di keydown) e
rilascia tutto alla disconnessione BLE o all'uscita. `--no-buttons` la disattiva; in `--demo` è spenta.
Nota: pynput inietta via X11; su sessione Wayland raggiunge solo finestre XWayland (giochi via
Proton/Wine lo sono di solito). Con la preview OpenCV in primo piano i tasti Q/S/R emulati vengono
ignorati come comandi.

### T_tag_imu: roto-traslazione tag ↔ IMU

`transforms.json` contiene una sola matrice omogenea 4x4:

```
[ R  t ]   R (3x3): assi IMU → assi tag    t (3x1): posizione IMU rispetto al centro tag, metri
[ 0  1 ]   default identità: tag e IMU solidali, stessa origine, stessi assi
```

La fusione usa `R` per portare il giroscopio negli assi del tag (`w_tag = R · w_imu`). Se è
sbagliata il cursore "scappa" fra un frame camera e l'altro e la camera lo riporta indietro a scatti.

Correzione a runtime (finestra camera attiva):

| tasto | effetto |
|---|---|
| `x` `y` `z` | ruota R di +90° attorno all'asse X / Y / Z dell'IMU |
| `X` `Y` `Z` | idem, −90° |
| `i` | identità |
| `s` | salva in `transforms.json` |
| `r` | riallinea l'orientamento solo-gyro al tag (azzera la deriva) |

Il file viene riletto a ogni INVIO (se non ci sono modifiche non salvate), quindi si può anche
editare a mano; la traslazione `t` si imposta solo a mano (non influenza il gyro).

### Come capire se R è giusta

Nell'overlay ci sono la terna del tag (X rosso, Y verde, Z blu, origine = centro del tag) e la
freccia **gialla `g`**: la gravità letta dall'accelerometro, portata nel frame tag con `R`.
A tag fermo e dritto deve puntare in **basso** (nel frame tag = `+Y`, mostrato anche come numero).

In alto c'è **scarto gyro vs tag**: angolo fra il tag visto dalla camera e il tag integrato dal
solo gyro da quando è stato riallineato. Con R giusta resta a pochi gradi anche ruotando il tag
(cresce piano per la deriva: `r` lo azzera); con R sbagliata salta a decine di gradi appena ruoti.
Premi `x/y/z` finché la gravità punta in basso e lo scarto resta piccolo, poi `s` e INVIO.

Convenzioni: tag (dopo il flip in `camera_tag.py`) X destra, Y giù, Z dentro il tag, come la camera.
Segni attualmente confermati dall’utente, NON modificati dalla fusione traslazionale:
accelerometro X negata in `fusion.py`; gyro solo X negata in `imu_ble.rev2_gyro_rad`,
Y/Z invariati. Questo non è una diagnosi generale della libreria Arduino. Poi si applica
`T_tag_imu`. Montaggio attuale:
`T_tag_imu = Rz(+90°)` (IMU X → +Y tag, IMU Y → −X tag, IMU Z → +Z tag).

### Fusione traslazionale e accelerazione lineare

**Unità e frame.** `bluetooth_test/bluetooth_test.ino` converte `readAcceleration` da g a
m/s² con `G_TO_MS2 = 9.80665`, prima di impacchettare `<B9f`. Il receiver conserva quei
valori: **nessuna seconda moltiplicazione per 9,81**. Solo il gyro passa da gradi/s a rad/s.
`Q.matrix(q)` porta dal tag alla camera; `T_tag_imu[:3,:3]` dall’IMU al tag.
La camera, ferma durante la sessione, è il riferimento spaziale (non un frame ROS).

L’accelerometro misura forza specifica `f = a - g`. Si calcola
`f_camera = R_camera_tag @ R_tag_imu @ f_imu`, quindi
`a_camera = f_camera - f_camera_fermo`. La gravità fisica è l’opposto del riferimento fermo.
La vecchia freccia gialla usa ancora il suo filtro: **quel filtro non è usato per sottrarre
gravità durante il moto**. Il riferimento traslazionale resta fisso dopo l’inizializzazione.

**Avvio automatico sicuro.** Tenere tag visibile e scheda ferma fino allo stato
`traslazione: inerziale attiva` (tipicamente qualche secondo, non una durata garantita).
Occorrono bias gyro pronto, almeno 0,8 s di forza stabile vicina a 1 g, bassa velocità angolare,
più osservazioni camera recenti con posizione stabile. Prima, o con il flag A/B, la posizione
resta quella della camera. Cambiare R a runtime invalida il riferimento e richiede una nuova
sosta; INVIO con la stessa matrice non lo cancella. Nessun nuovo tasto di calibrazione.

**Predizione limitata.** Posizione e velocità nel frame camera sono integrate fra osservazioni;
la camera corregge entrambe con alpha=0,65 e beta=0,12. L’uscita di `fused_pose()` alimenta
lo stesso `ScreenMapper` usato dal mouse. L’acquisizione camera ha un thread dedicato, così
l’attesa del frame non blocca il ciclo cursore (cadenza richiesta 144 Hz, effettiva dipendente
dal PC e dalla preview). Il filtro angolare resta complementare con lo stesso slerp e gli stessi
segni; un tempo di posa condiviso evita di integrare due volte gli intervalli camera/gyro.

Limiti di sicurezza: massimo 0,20 s senza camera, 0,10 s senza accelerometro, velocità 1,5 m/s,
spostamento previsto massimo 15 cm dall’ultima osservazione. Nessuna velocità azzerata solo
perché l’accelerazione è piccola: a velocità costante l’accelerazione può essere nulla.
Campioni invalidi/estremi sospendono la predizione; timestamp duplicati o fuori ordine vengono
scartati. Salti camera oltre 25 cm richiedono tre osservazioni coerenti; il recupero inerziale
corregge al massimo 3 cm per osservazione, non teletrasporta il cursore al primo frame ritrovato.

**Freccia ciano `a lin … m/s^2`.** Parte dal centro del tag e mostra l’accelerazione lineare,
espressa negli assi della stessa posa camera disegnata. Lunghezza 8 cm per m/s², massimo 18 cm;
sotto 0,15 m/s² o con dati obsoleti/non validi non viene disegnata. Non mostra posizione o
velocità: in frenata punta contro il moto. Assi, gravità gialla e gyro magenta sono mantenuti.

**Limiti fisici.** Si assume IMU coincidente col centro del tag: se la traslazione della matrice
è non nulla, la nuova fusione passa automaticamente a solo-camera e mostra il motivo, senza
cambiare la matrice. Non è implementata la compensazione centripeta/tangenziale del braccio di
leva. Anche con offset dichiarato zero, un decentramento reale causa errori durante la rotazione.
Bias accelerometrico dipendente dall’orientamento, errore di inclinazione, vibrazioni e latenza
BLE/camera limitano l’accuratezza: è interpolazione breve assistita dalla camera, non odometria.
Il pacchetto BLE non contiene timestamp o contatore del campione IMU e il firmware può ripetere
l’ultima lettura; si usano tempi monotoni di ricezione (camera: fine elaborazione), non una
sincronizzazione hardware. Non è possibile distinguere un sensore congelato che continua a
trasmettere valori plausibili. Se la camera viene spostata, riavviare e ripetere la sosta iniziale.

### Comandi sul NUC e prove A/B

Nella copia locale del NUC (non su questa macchina di sviluppo):

```bash
cd ~/Documents/halo_vr_game
git status --short                  # conserva eventuali tue modifiche, non fare git restore
git switch putatore-imu
git pull --ff-only origin putatore-imu
cd test_preliminari/fusion_camera_gyro
source ../.venv/bin/activate
python3 -m py_compile *.py
python3 test_fusion.py
python3 -m unittest -v test_translation
python3 fusion_camera_gyro.py --demo --no-preview --no-mouse --duration 6 --auto-zero 3
```

La demo ora parte ferma per 3 s e genera forza specifica coerente con accelerazione della
traiettoria, orientamento e montaggio (di default usa la R corrente; `--demo-mount` la sostituisce).
I test verificano il modello software, **non** allineamento o precisione dei sensori reali.

Connettere Arduino dalla GUI Bluetooth, quindi prova reale **senza muovere il mouse**:

```bash
python3 fusion_camera_gyro.py --rot180 --address 18:FE:03:D9:D4:4B --no-mouse
```

1. Attendere `inerziale attiva` con tag e camera fermi. In sosta la freccia ciano dovrebbe
   sparire; controllare anche altre inclinazioni, fermandosi dopo ogni rotazione.
2. Traslare lateralmente senza ruotare: la freccia deve indicare l’accelerazione iniziale,
   diminuire a velocità costante e invertirsi in frenata. Non attendersi una freccia persistente
   nella direzione dello spostamento.
3. Coprire brevemente il tag e scoprirlo: la posizione prevista deve fermarsi e riagganciarsi
   senza una lunga deriva. Le frecce non devono restare accese con dati mancanti.
4. Confronto A/B, stesso montaggio e stessi movimenti:

```bash
python3 fusion_camera_gyro.py --rot180 --address 18:FE:03:D9:D4:4B --no-mouse --no-translation-fusion
```

Con A/B la posizione è solo-camera e la nuova freccia è disattivata; orientamento, gravità e gyro
restano attivi. Per provare il cursore, togliere `--no-mouse`, attendere la sosta, poi INVIO col
tag perpendicolare a circa 50 cm. SPAZIO e tutti i comandi precedenti rimangono invariati.
