# fusion_camera_gyro — puntatore AprilTag + gyro IMU

Unisce `tag_mouse_control` (Kinect v1 + AprilTag → mouse "laser pointer") e `bluetooth_test`
(IMU Nano 33 BLE via BlueZ). La camera dà la posa assoluta del tag a ~30 Hz, il gyro (~100 Hz)
propaga l'orientamento fra un frame e l'altro; a ogni frame camera la deriva è ritirata con uno slerp.

## File

| file | cosa fa |
|---|---|
| `fusion_camera_gyro.py` | programma principale: preview, tasti, overlay assi tag + gravità, mouse |
| `fusion.py` | filtro complementare gyro + camera (`GyroCameraFusion`) |
| `transforms.py` / `transforms.json` | matrice 4x4 `T_tag_imu` fra centro tag e centro IMU |
| `camera_tag.py` | Kinect + stima posa AprilTag (da `tag_mouse_control`) |
| `imu_ble.py` | stream BLE dell'IMU_BTN via D-Bus (da `bluetooth_test/test_receiver.py`) |
| `mouse_pointer.py` | geometria monitor, backend mouse, metodo T1/T2/T3 (da `tag_mouse_control`) |
| `quaternion.py` | quaternioni minimi (numpy) |
| `test_fusion.py` | test senza hardware |

## Uso

```bash
source ../.venv/bin/activate
python3 test_fusion.py                                   # 6 test, solo numpy
python3 fusion_camera_gyro.py --rot180                   # Kinect capovolta + IMU reale
python3 fusion_camera_gyro.py --rot180 --address 18:FE:03:D9:D4:4B --no-mouse
python3 fusion_camera_gyro.py --demo --no-preview --duration 6 --auto-zero 2   # senza hardware
```

L'IMU va connessa PRIMA dalla GUI Bluetooth di Ubuntu (lo script non scansiona).
`--tag-size` è 0.065 m di default.

Procedura (uguale a `tag_mouse_control`): tag perpendicolare allo schermo a ~50 cm, **INVIO** →
zero e cursore al centro del monitor. **SPAZIO** mette in pausa il cursore, **q** esce.

## T_tag_imu: roto-traslazione tag ↔ IMU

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
IMU (verificato sperimentalmente): l'accelerometro della libreria `Arduino_BMI270_BMM150` sul
Nano 33 BLE Rev2 ha la X col segno invertito e `fusion.py` la nega; il giroscopio invece si usa
così com'è (`imu_ble.rev2_gyro_rad`, controllato con la freccia ω su X, Y, Z). Poi si applica
`T_tag_imu`. Montaggio attuale:
`T_tag_imu = Rz(+90°)` (IMU X → +Y tag, IMU Y → −X tag, IMU Z → +Z tag).
