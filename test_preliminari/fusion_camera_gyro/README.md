# fusion_camera_gyro — AprilTag (Kinect v1) + gyro IMU, orientamento fluido con slerp

Fonde il **tracking AprilTag** della Kinect v1 (dal test `mouse_control`) con il **giroscopio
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
(lo **sovrascrive**) e **ricarica le trasformazioni** T4/T5 dal file (cosi' gli edit a mano si
applicano senza riavviare). Premi INVIO di nuovo in qualunque momento per ri-azzerare +
ri-centrare. Premi **SPAZIO** per mettere **in pausa / riattivare** il movimento del cursore
(utile per riprendere il controllo con la mano).

Nella riga di stato periodica (`[out ...Hz gyro / ...Hz cam] RPY=[...] pos=[...] BTN=...`)
il campo **`BTN`** mostra lo stato dei **7 pulsanti** dell'IMU (bit0..bit6, `1` = premuto),
come nel vecchio visualizzatore `bluetooth_test`.

### Come si muove il cursore

Stesso metodo "laser pointer" della demo `mouse_control` (catena `T1/T2/T3`), **ma guidato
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
- Se il cursore va **al contrario** sull'asse x usa `--no-mirror`; se sale quando punti in
  basso usa `--invert-y`. `--reach` regola quanta "portata" (metri) copre mezza larghezza di
  schermo; `--smooth` (0..1) regola la morbidezza.
- In modalita' `--demo` il mouse e' **disattivato** apposta (non ruba il cursore nei test);
  usa `--no-mouse` per disattivarlo anche sull'hardware reale.

## Allineamento assi e offset (`transforms.json`)

Tutte le trasformazioni geometriche stanno in **un solo file JSON** (`transforms.json`, accanto
allo script — override con `--transforms`), facile da editare a mano. Viene creato ai valori
**identita'** al primo avvio. Ogni blocco ha un **nome leggibile** (`_nome`/`_descrizione`): nel
codice si usano i numeri (T4, T5), tu vedi i nomi.

| blocco | nome | a cosa serve |
|--------|------|--------------|
| `tag_imu` | **T4 — Allineamento assi: giroscopio (IMU) → tag** | rotazione che porta gli assi del **gyro** a coincidere con quelli del **tag**. E' il knob principale quando il cursore gira sull'asse sbagliato o al contrario. Solo rotazione (`rotazione_gradi_xyz`). |
| `imu_centro_tag` | **T5 — Da IMU al centro del tag (roto-traslazione)** | posa dell'IMU rispetto al **centro** del tag (non il vertice): rotazione fine applicata al puntamento (`rotazione_gradi_xyz`) + offset fisico di montaggio (`traslazione_m_xyz`, metri). |
| `zero` | **Zero (riferimento)** | quaternione + posizione catturati con INVIO. **Sovrascritto** a ogni INVIO; le altre trasformazioni, editate a mano, vengono **conservate**. |

Angoli in **gradi**, ordine **xyz** con `R = Rz @ Ry @ Rx`; traslazioni in **metri**.

**Per tarare l'allineamento assi:** apri `transforms.json`, modifica
`tag_imu.rotazione_gradi_xyz` (es. `[0, 0, 90]` per ruotare di 90° attorno a Z), salva e premi
**INVIO** nel programma — gli edit si applicano **al volo**, senza riavviare. Se la posizione
del raggio e' giusta ma inclinata, usa `imu_centro_tag.rotazione_gradi_xyz`; per l'offset di
montaggio dell'IMU rispetto al centro del tag usa `imu_centro_tag.traslazione_m_xyz`.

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
| `transforms.py` | trasformazioni in un solo JSON (T4 `tag_imu`, T5 `imu_centro_tag`, `zero`): load/save, matrici euler, `save_zero` |
| `mouse_pointer.py` | controllo mouse "laser pointer": geometria monitor, backend uinput/pyautogui, tasti globali, `ScreenMapper` |
| `quaternion.py` | quaternioni Hamilton (solo numpy): multiply, slerp, matrice, rotvec, euler |
| `camera_tag.py` | `CameraSource` (Kinect v1 + AprilTag, da mouse_control) e `SyntheticCamera` |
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
# cursore al contrario? aggiungi --no-mirror  oppure  --invert-y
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
- Il **controllo mouse** (mapping orientamento fuso -> cursore, metodo `mouse_control`) e' ora
  integrato in `mouse_pointer.py`: verificato **in sintetico** (`test_screen_mapper`), ma la
  prova con mouse reale va fatta sul NUC.
