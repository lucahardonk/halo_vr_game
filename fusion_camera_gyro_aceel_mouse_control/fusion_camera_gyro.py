#!/usr/bin/env python3
"""Puntatore "laser" con AprilTag (Kinect v1) + gyro IMU (Nano 33 BLE) per colmare i 30 Hz della camera.

Stessa procedura di tag_mouse_control: tieni il tag PERPENDICOLARE allo schermo a ~50 cm,
premi INVIO -> quella posa e' lo zero e il cursore va al centro del monitor. Da li' il cursore
segue la normale del tag; fra un frame camera e l'altro l'orientamento e' propagato dal gyro.

Tag e IMU sono solidali. Fra il centro del tag e il centro dell'IMU c'e' la matrice 4x4
T_tag_imu (transforms.json), di default identita' (stessa origine, stessi assi). La sua
rotazione porta il gyro negli assi del tag: se e' sbagliata il cursore "scappa" fra un frame
e l'altro. Si corregge a runtime (finestra camera attiva):

  x / y / z   ruota di +90 gradi attorno all'asse X / Y / Z dell'IMU   (X / Y / Z = -90)
  i           rimetti l'identita'
  s           salva in transforms.json
  r           riallinea l'orientamento solo-gyro al tag (azzera la deriva)
  INVIO       zero + cursore al centro        SPAZIO  pausa/riprendi cursore        q  esci

Overlay: terna del tag (X rosso, Y verde, Z blu) + freccia GIALLA della gravita' letta
dall'accelerometro e portata nel frame tag con T_tag_imu: a tag fermo deve puntare in BASSO.
"Scarto gyro" e' l'angolo fra il tag visto dalla camera e il tag integrato dal solo gyro:
piccolo (pochi gradi, cresce piano) = assi allineati; grande appena ruoti = R sbagliata.

    python3 fusion_camera_gyro.py --rot180                       # Kinect capovolta + IMU reali
    python3 fusion_camera_gyro.py --rot180 --address 18:FE:03:D9:D4:4B
    python3 fusion_camera_gyro.py --demo --no-preview --duration 6   # prova senza hardware
"""
import argparse
import math
import queue
import select
import sys
import threading
import time

import numpy as np

import quaternion as Q
from fusion import GyroCameraFusion
import mouse_pointer as MP
import transforms as TF

WINDOW = "fusion_camera_gyro  (INVIO zero | SPAZIO pausa | x/y/z X/Y/Z ruota R | i identita' | s salva | r riallinea | q esci)"
TAG_LOST_HOLD_S = 0.3
IMU_MIN_HZ = 5.0
AXIS_BGR = ((0, 0, 255), (0, 255, 0), (255, 0, 0))     # X rosso, Y verde, Z blu
GRAV_BGR = (0, 255, 255)                               # giallo


def _pose_to_T(q, p):
    T = np.eye(4)
    T[:3, :3] = Q.matrix(q)
    T[:3, 3] = np.asarray(p, dtype=float)
    return T


# ----------------------------------------------------------------- moto sintetico (--demo)
def make_truth():
    def _from_euler(roll, pitch, yaw):
        r, p, y = roll / 2, pitch / 2, yaw / 2
        cr, cp, cy = math.cos(r), math.cos(p), math.cos(y)
        sr, sp, sy = math.sin(r), math.sin(p), math.sin(y)
        return np.array([cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy])

    epoch = time.monotonic()

    def truth(t):
        u = max(0.0, t - epoch - 3.0)  # sosta iniziale per bias e riferimento
        t = u**3 / (1.0 + u*u)  # partenza con velocità e accelerazione nulle
        q = Q.unit(_from_euler(0.35 * math.sin(0.9 * t), 0.25 * math.sin(0.6 * t), 0.5 * math.sin(0.4 * t)))
        p = np.array([0.06 * math.sin(3.0 * t), 0.02 * math.sin(2.0 * t), 0.6 + 0.02 * math.sin(t)])
        return p, q
    return truth


# ----------------------------------------------------------------- tastiera terminale
def start_terminal_reader(keys):
    def loop():
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.5)
            if r:
                if sys.stdin.readline() == "":
                    break
                keys.put("enter")
    if sys.stdin is not None and sys.stdin.isatty():
        threading.Thread(target=loop, name="stdin-enter", daemon=True).start()


# ----------------------------------------------------------------- disegno
def _txt(cv2, frame, text, org, color=(255, 255, 255), scale=0.5, thick=1):
    cv2.putText(frame, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(frame, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def _project(cv2, p_cam, cam_mtx, dist):
    p = np.asarray(p_cam, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(p)) or p[2] <= 1e-4:
        return None
    img, _ = cv2.projectPoints(p.reshape(1, 1, 3), np.zeros(3), np.zeros(3), cam_mtx, dist)
    u, v = img.reshape(2)
    if not (np.isfinite(u) and np.isfinite(v)):
        return None
    return (int(round(u)), int(round(v)))


def draw_tag_axes(cv2, frame, R_tag, p_tag, cam_mtx, dist, g_tag=None, px_len=110.0):
    """Terna 3D del tag (origine = centro del tag) + gravita' gialla, entrambe nel frame tag.
    Le frecce hanno lunghezza fissa sullo schermo (~px_len) a qualsiasi distanza."""
    o = np.asarray(p_tag, dtype=np.float64)
    o_px = _project(cv2, o, cam_mtx, dist)
    if o_px is None:
        return
    length = max(px_len * max(float(o[2]), 1e-3) / float(cam_mtx[0, 0]), 1e-3)

    def arrow(direction_cam, color, thick, label, scale_len=1.0):
        e_px = _project(cv2, o + direction_cam * length * scale_len, cam_mtx, dist)
        if e_px is None:
            return
        cv2.arrowedLine(frame, o_px, e_px, (0, 0, 0), thick + 3, cv2.LINE_AA, tipLength=0.25)
        cv2.arrowedLine(frame, o_px, e_px, color, thick, cv2.LINE_AA, tipLength=0.25)
        _txt(cv2, frame, label, (e_px[0] + 5, e_px[1] - 5), color, 0.6, 2)

    for k, name in enumerate("XYZ"):
        arrow(R_tag[:, k], AXIS_BGR[k], 5, name)
    if g_tag is not None:
        arrow(R_tag @ np.asarray(g_tag, dtype=float), GRAV_BGR, 3, "g", 0.85)
    cv2.circle(frame, o_px, 5, (0, 0, 0), -1, cv2.LINE_AA)
    cv2.circle(frame, o_px, 3, (255, 255, 255), -1, cv2.LINE_AA)


def draw_gyro_vector(cv2_mod, frame, w_tag, R, t, K, D, scale=0.05):
    """Freccia magenta = velocità angolare ω nel frame tag (right-hand rule).
    Ruotando attorno a +X → freccia in +X, ecc.
    scale: metri per rad/s (default: 1 rad/s = 50mm; cappato a 200mm)."""
    norm = float(np.linalg.norm(w_tag))
    if norm < 0.03:        # sotto 1.7 deg/s non disegnare (rumore)
        return
    cap = 0.20             # max 200 mm
    length_m = min(norm * scale, cap)
    direction = w_tag / norm
    tip = direction * length_m   # punto nel frame tag
    pts3d = np.array([[0.0, 0.0, 0.0], tip], dtype=np.float32).reshape(-1, 1, 3)
    rvec = cv2_mod.Rodrigues(np.asarray(R, dtype=np.float64))[0]
    tvec = np.asarray(t, dtype=np.float64).reshape(3, 1)
    pts2d, _ = cv2_mod.projectPoints(pts3d, rvec, tvec, K, D)
    if not np.all(np.isfinite(pts2d)):
        return
    p0 = tuple(int(v) for v in pts2d[0].ravel())
    p1 = tuple(int(v) for v in pts2d[1].ravel())
    h, ww = frame.shape[:2]
    # disegna solo se entrambi i punti sono nell'immagine (con margine 50px)
    if all(-50 <= p[0] < ww + 50 and -50 <= p[1] < h + 50 for p in [p0, p1]):
        cv2_mod.arrowedLine(frame, p0, p1, (255, 0, 255), 3, tipLength=0.25)
        deg_s = np.degrees(norm)
        label = f"w {deg_s:.0f}d/s"
        cv2_mod.putText(frame, label,
                        (min(max(p1[0] + 6, 0), ww - 80), min(max(p1[1], 12), h - 4)),
                        cv2_mod.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 1, cv2_mod.LINE_AA)


def draw_linear_acceleration(cv2, frame, a_tag, R, p, K, D):
    """Vettore ciano firmato, 8 cm/(m/s²), massimo 18 cm. Non è una velocità."""
    if a_tag is None:
        return
    a_tag = np.asarray(a_tag, dtype=float)
    R, p = np.asarray(R, dtype=float), np.asarray(p, dtype=float)
    if (a_tag.shape != (3,) or R.shape != (3, 3) or p.shape != (3,)
            or not all(np.all(np.isfinite(x)) for x in (a_tag, R, p, K, D))):
        return
    magnitude = float(np.linalg.norm(a_tag))
    if magnitude < 0.15:
        return
    tip = p + R @ (a_tag / magnitude * min(0.08 * magnitude, 0.18))
    start, end = _project(cv2, p, K, D), _project(cv2, tip, K, D)
    if start is None or end is None:
        return
    h, w = frame.shape[:2]
    if not all(-50 <= x < w + 50 and -50 <= y < h + 50 for x, y in (start, end)):
        return
    color = (255, 255, 0)
    cv2.arrowedLine(frame, start, end, (0, 0, 0), 6, cv2.LINE_AA, tipLength=0.25)
    cv2.arrowedLine(frame, start, end, color, 3, cv2.LINE_AA, tipLength=0.25)
    _txt(cv2, frame, f"a lin {magnitude:.2f} m/s^2",
         (min(max(end[0] + 7, 0), max(0, w - 190)), min(max(end[1] - 8, 18), h - 5)), color, 0.5)


def draw_text_block(cv2, frame, lines, y0=22, color=(255, 255, 255)):
    for i, text in enumerate(lines):
        _txt(cv2, frame, text, (10, y0 + i * 22), color, 0.55)


def draw_matrix_panel(cv2, frame, T, dirty):
    """Riquadro in basso a destra con la 4x4 corrente e la lettura per assi."""
    H, W = frame.shape[:2]
    pw, ph = 300, 150
    x0, y0 = W - pw - 6, H - ph - 6
    roi = frame[y0:y0 + ph, x0:x0 + pw]
    roi[:] = (roi * 0.35).astype(roi.dtype)
    cv2.rectangle(frame, (x0, y0), (x0 + pw, y0 + ph), (200, 200, 200), 1)
    title = "T_tag_imu" + ("  (NON salvata: premi s)" if dirty else "  (= transforms.json)")
    _txt(cv2, frame, title, (x0 + 6, y0 + 16), (0, 200, 255) if dirty else (255, 255, 255), 0.42)
    y = y0 + 36
    for row in T:
        _txt(cv2, frame, " ".join(f"{v:+.2f}" for v in row), (x0 + 6, y), (255, 255, 255), 0.42)
        y += 17
    for ln in TF.describe(T)[:3]:
        _txt(cv2, frame, ln, (x0 + 6, y), (200, 255, 200), 0.4)
        y += 15


def status_lines(snap, scarto, g_tag, imu_live):
    if not snap["has_pose"]:
        return ["In attesa della prima posa AprilTag..."]
    gyro = f"gyro {snap['gyro_hz']:.0f} Hz" if imu_live else "gyro ASSENTE (connetti l'IMU via Bluetooth)"
    bias = "bias ok" if snap["bias_ready"] else "bias in stima (tieni ferma la scheda)"
    lines = [f"{gyro} | camera {snap['cam_hz']:.0f} Hz | {bias}"]
    if scarto is not None:
        lines.append(f"scarto gyro vs tag: {scarto:5.1f} gradi   (r = riallinea)")
    if g_tag is not None:
        lines.append("g nel frame tag: [" + " ".join(f"{v:+.2f}" for v in g_tag) + "]  (atteso +Y a tag dritto)")
    if not snap["has_zero"]:
        lines.append("Tag perpendicolare a ~50 cm dallo schermo, poi INVIO (zero + centro).")
    else:
        r, p, y = snap["rpy_rel"]
        lines.append(f"orient. rel  R={r:+6.1f}  P={p:+6.1f}  Y={y:+6.1f}  gradi")
    lines.append("traslazione: " + snap.get("translation_status", "solo camera"))
    return lines


# ----------------------------------------------------------------- argomenti
def parse_args():
    p = argparse.ArgumentParser(description="AprilTag + gyro IMU: puntatore mouse con fusione")
    p.add_argument("--tag-size", type=float, default=0.065, help="lato del quadrato nero del tag (m)")
    p.add_argument("--tag-id", type=int, default=None, help="usa solo questo ID tag")
    p.add_argument("--index", type=int, default=0, help="indice device Kinect")
    p.add_argument("--rot180", action="store_true", help="Kinect capovolta: ruota il feed di 180 gradi")
    p.add_argument("--address", help="MAC dell'IMU_BTN gia' connessa dalla GUI Bluetooth")
    p.add_argument("--slerp", type=float, default=0.15, help="guadagno correzione camera 0..1 (default 0.15)")
    p.add_argument("--transforms", default=None, help="file JSON con T_tag_imu (default: transforms.json accanto allo script)")
    # mouse (stessi flag di tag_mouse_control)
    p.add_argument("--no-translation-fusion", action="store_true",
                   help="A/B: posizione solo camera, senza previsione accelerometrica")
    p.add_argument("--no-mouse", action="store_true", help="non muovere il cursore")
    p.add_argument("--mouse", choices=["auto", "uinput", "pyautogui"], default="auto")
    p.add_argument("--monitor", default="0", help="monitor: indice xrandr, nome, o x,y,w,h (default 0)")
    p.add_argument("--desktop", default="auto", help="desktop virtuale 'WxH' (default auto da xrandr)")
    p.add_argument("--calib-dist", type=float, default=0.5, help="distanza tag-schermo allo zero, m (default 0.5)")
    p.add_argument("--reach", type=float, default=0.30, help="meta' larghezza schermo in metri (default 0.30)")
    p.add_argument("--no-mirror", action="store_true", help="non specchiare l'asse x sullo schermo")
    p.add_argument("--smooth", type=float, default=0.5, help="smoothing cursore 0..0.99 (default 0.5)")
    p.add_argument("--no-buttons", action="store_true",
                   help="non emulare tastiera (W S D A Q E R) e click mouse dai pulsanti del controller")
    # test senza hardware
    p.add_argument("--demo", action="store_true", help="camera + IMU sintetiche")
    p.add_argument("--demo-mount", type=float, nargs=3, default=None, metavar=("RX", "RY", "RZ"),
                   help="solo --demo: IMU montata ruotata di questi gradi (xyz) rispetto al tag")
    p.add_argument("--no-preview", action="store_true", help="nessuna finestra camera")
    p.add_argument("--duration", type=float, default=0.0, help="esci dopo N secondi (0 = infinito)")
    p.add_argument("--auto-zero", type=float, default=0.0, help="INVIO automatico dopo N secondi (test)")
    args = p.parse_args()
    args.slerp = min(max(args.slerp, 0.0), 1.0)
    args.smooth = min(max(args.smooth, 0.0), 0.99)
    if args.tag_size <= 0:
        p.error("--tag-size deve essere > 0")
    return args


def build_sources(args, fusion, buttons=None):
    """buttons: ButtonEmulator opzionale, aggiornato a ogni frame BLE con il button_mask."""
    if args.demo:
        from camera_tag import SyntheticCamera
        from imu_ble import SyntheticImu
        truth = make_truth()
        R_mount = fusion.R_imu_tag.copy()
        if args.demo_mount is not None:
            rx, ry, rz = args.demo_mount
            R_mount = TF.axis_rotation(2, rz) @ TF.axis_rotation(1, ry) @ TF.axis_rotation(0, rx)
        return SyntheticCamera(truth), SyntheticImu(truth, fusion.predict, R_mount=R_mount), "DEMO sintetica"
    from camera_tag import CameraSource
    from imu_ble import ImuBle
    cam = CameraSource(args.tag_size, args.tag_id, args.index, rot180=args.rot180)
    if buttons is None:
        imu = ImuBle(fusion.predict, args.address, on_status=lambda m: print(f"[IMU] {m}", flush=True))
    else:
        def on_frame(gyro_rad, now, values):
            fusion.predict(gyro_rad, now, values)   # fusione/mouse: invariati
            buttons.update(values[0])               # tastiera + click: solo sui fronti
        imu = ImuBle(on_frame, args.address, on_status=lambda m: print(f"[IMU] {m}", flush=True),
                     on_disconnect=buttons.release_all)
    return cam, imu, f"Kinect: {cam.name} | IMU: {imu.name}"


class CameraPump:
    """Acquisizione bloccante fuori dal ciclo mouse; una sola immagine in coda.
    La correzione viene applicata subito nel thread di acquisizione, non dopo il rendering.
    """
    def __init__(self, camera, fusion):
        self.camera, self.fusion = camera, fusion
        self.frames = queue.Queue(maxsize=1)
        self.error = None
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._loop, name="camera-pose", daemon=True)

    def start(self):
        self.thread.start()

    def _loop(self):
        try:
            while not self.stop_event.is_set():
                result = self.camera.read()
                _, pose, stamp, _, _ = result
                if pose is not None:
                    self.fusion.correct(pose["quaternion"], pose["position"], stamp)
                try:
                    self.frames.put_nowait(result)
                except queue.Full:
                    try:
                        self.frames.get_nowait()
                    except queue.Empty:
                        pass
                    self.frames.put_nowait(result)
        except Exception as exc:
            self.error = exc
        finally:
            self.camera.close()

    def poll(self):
        if self.error is not None:
            raise RuntimeError(f"Acquisizione camera terminata: {self.error}") from self.error
        try:
            return self.frames.get_nowait()
        except queue.Empty:
            return None

    def stop(self):
        self.stop_event.set()
        self.thread.join(timeout=2.0)


# ----------------------------------------------------------------- main
def main():
    args = parse_args()
    tf_path = args.transforms or TF.default_path()
    T = TF.load(tf_path)
    dirty = False
    print(f"[transforms] {tf_path}\n{TF.fmt_matrix(T)}")
    for ln in TF.describe(T):
        print(f"[transforms]   {ln}")

    fusion = GyroCameraFusion(slerp_gain=args.slerp, translation=not args.no_translation_fusion)
    fusion.set_r_imu_tag(T[:3, :3], T[:3, 3])

    # ---- pulsanti controller -> tastiera W S D A Q E R + click sinistro/destro (pynput) ----
    buttons = None
    if not args.no_buttons and not args.demo:
        from button_input import make_button_emulator
        try:
            buttons = make_button_emulator(on_error=lambda m: print(f"[pulsanti] {m}", flush=True))
            print(f"[pulsanti] emulazione attiva via {buttons.name}: "
                  "D2=W D3=S D4=D D5=A D6=Q D7=E D8=R D9=click sx D10=click dx")
        except RuntimeError as exc:
            print(f"[pulsanti] disattivati: {exc}")

    try:
        cam, imu, info = build_sources(args, fusion, buttons)
    except RuntimeError as exc:
        print(f"ERRORE: {exc}", file=sys.stderr)
        return 1

    import camera_tag as CT
    est = getattr(cam, "_est", None)
    cam_mtx = getattr(est, "cam_mtx", None)
    cam_mtx = CT._camera_matrix() if cam_mtx is None else cam_mtx
    dist = getattr(est, "dist", None)
    dist = np.zeros(5) if dist is None else dist

    # ---- mouse (metodo T1/T2/T3 di tag_mouse_control, guidato dall'orientamento fuso) ----
    mouse = mapper = listener = None
    center = None
    mouse_enabled = not args.no_mouse and not args.demo
    if mouse_enabled:
        try:
            mon, desk, geo_info = MP.resolve_geometry(args.monitor, args.desktop)
            for ln in geo_info:
                print(ln)
            mouse = MP.make_mouse(args.mouse, mon, desk)
            mapper = MP.ScreenMapper(args.calib_dist, args.reach, not args.no_mirror, False,
                                     args.smooth, mon[2], mon[3])
            center = (mon[2] // 2, mon[3] // 2)
            print(f"[mouse] {mouse.name} | monitor {mon[2]}x{mon[3]}+{mon[0]}+{mon[1]}")
        except Exception as exc:
            print(f"[mouse] disattivato: {exc}")
            mouse = mapper = None
            mouse_enabled = False

    print(info)
    print("INVIO = zero + cursore al centro | SPAZIO = pausa | x/y/z X/Y/Z = ruota R | i = identita' | s = salva | r = riallinea | q = esci")
    imu.start()

    preview = not args.no_preview
    cv2 = None
    if preview:
        try:
            import cv2 as _cv2
            cv2 = _cv2
            cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        except Exception as exc:
            print(f"[preview] disattivata ({exc})")
            preview = False

    keys = queue.Queue()
    start_terminal_reader(keys)
    if mouse_enabled:
        listener = MP.start_global_listener(keys)

    def apply_T(newT, why):
        nonlocal T, dirty
        T = newT
        fusion.set_r_imu_tag(T[:3, :3], T[:3, 3])
        fusion.reseed_gyro()
        dirty = True
        print(f"[transforms] {why}:\n{TF.fmt_matrix(T)}")
        for ln in TF.describe(T):
            print(f"[transforms]   {ln}")

    def do_zero():
        nonlocal T, dirty
        if not dirty:                           # rileggi il file: edit a mano applicati senza riavviare
            try:
                T = TF.load(tf_path)
                fusion.set_r_imu_tag(T[:3, :3], T[:3, 3])
            except (OSError, ValueError) as exc:
                print(f"[transforms] file non valido, tengo la matrice corrente: {exc}")
        fusion.reseed_gyro()
        if not fusion.set_zero():
            print("Nessuna posa: inquadra il tag, poi INVIO.", flush=True)
            return False
        if mapper is not None:
            fp = fusion.fused_pose()
            mapper.calibrate(_pose_to_T(fp[0], fp[1]))
            if mouse is not None:
                mouse.move(*center)
        print("ZERO fissato: cursore al centro, orientamento relativo azzerato.", flush=True)
        return True

    last_pose, last_seen = None, 0.0
    last_print = 0.0
    start = time.monotonic()
    zeroed = active = False
    pump = CameraPump(cam, fusion)
    raw_frame = None
    pump.start()
    try:
        while True:
            now = time.monotonic()
            if args.duration and now - start > args.duration:
                break
            result = pump.poll()
            pose = None
            if result is not None:
                raw_frame, pose, t_cam, _corners, _ids = result
                if pose is not None:
                    last_pose, last_seen = pose, t_cam
            frame = None if raw_frame is None else raw_frame.copy()
            now = time.monotonic()
            if args.auto_zero and not zeroed and now - start > args.auto_zero and do_zero():
                zeroed = active = True

            # ---- tasti ----
            if preview:
                k = cv2.waitKey(1) & 0xFF
                # Tasti iniettati dal controller (es. Q/S/R) con la preview in primo piano non devono
                # diventare comandi (esci/salva/riallinea): li ignoriamo.
                if buttons is not None and k != 255 and buttons.recently_pressed(chr(k).lower()):
                    k = 255
                if k in (13, 10):
                    keys.put("enter")
                elif k == 32:
                    keys.put("space")
                elif k in (ord("q"), 27):
                    break
                elif k == ord("r"):
                    fusion.reseed_gyro()
                elif k == ord("i"):
                    apply_T(np.eye(4), "identita'")
                elif k == ord("s"):
                    TF.save(tf_path, T)
                    dirty = False
                    print(f"[transforms] salvata in {tf_path}", flush=True)
                elif k in (ord("x"), ord("y"), ord("z"), ord("X"), ord("Y"), ord("Z")):
                    ch = chr(k)
                    axis = "xyz".index(ch.lower())
                    deg = 90.0 if ch.islower() else -90.0
                    apply_T(TF.rotate_about_imu_axis(T, axis, deg), f"ruotata di {deg:+.0f} gradi attorno a {ch.upper()} IMU")
            while not keys.empty():
                key = keys.get_nowait()
                if key == "enter":
                    if do_zero():
                        zeroed = active = True
                elif key == "space":
                    active = not active
                    print(f"[mouse] {'ATTIVO' if active else 'IN PAUSA'}", flush=True)

            # ---- cursore dall'orientamento FUSO (alta frequenza) ----
            if mouse_enabled and active and mapper is not None:
                fp = fusion.fused_pose()
                if fp is not None:
                    res = mapper.map(_pose_to_T(fp[0], fp[1]))
                    if res is not None:
                        mouse.move(res[0], res[1])

            snap = fusion.snapshot(now)
            imu_live = snap["gyro_hz"] >= IMU_MIN_HZ
            g_imu = fusion.gravity_imu() if imu_live else None
            g_tag = None if g_imu is None else T[:3, :3] @ g_imu
            show_pose = pose if pose is not None else (
                last_pose if last_pose is not None and now - last_seen < TAG_LOST_HOLD_S else None)
            scarto = None
            if show_pose is not None and imu_live:
                scarto = fusion.gyro_vs_tag_deg(np.array(show_pose["quaternion"]))

            if now - last_print > 0.1:
                last_print = now
                if snap["has_zero"]:
                    r, p, y = snap["rpy_rel"]
                    sc = "" if scarto is None else f"  scarto gyro {scarto:4.1f}deg"
                    print(f"[out {snap['gyro_hz']:3.0f}Hz gyro / {snap['cam_hz']:2.0f}Hz cam] "
                          f"RPY=[{r:+6.1f} {p:+6.1f} {y:+6.1f}]deg{sc}  BTN={snap['btn_str']} | "
                          f"traslazione: {snap['translation_status']}", flush=True)
                elif snap["has_pose"]:
                    print(f"[attesa zero] gyro {snap['gyro_hz']:.0f} Hz, camera {snap['cam_hz']:.0f} Hz, "
                          f"{'bias ok' if snap['bias_ready'] else 'stima bias...'}  BTN={snap['btn_str']} | "
                          f"traslazione: {snap['translation_status']}", flush=True)

            if preview:
                if frame is None:
                    frame = np.zeros((480, 640, 3), dtype=np.uint8)
                if show_pose is not None:
                    draw_tag_axes(cv2, frame, np.asarray(show_pose["R"], dtype=np.float64),
                                  show_pose["position"], cam_mtx, dist, g_tag)
                    draw_gyro_vector(cv2, frame, fusion.w_tag, np.asarray(show_pose["R"], dtype=np.float64),
                                     show_pose["position"], cam_mtx, dist)
                    R_show = np.asarray(show_pose["R"], dtype=np.float64)
                    draw_linear_acceleration(cv2, frame, fusion.linear_acceleration_tag(R_show),
                                             R_show, show_pose["position"], cam_mtx, dist)
                draw_text_block(cv2, frame, status_lines(snap, scarto, g_tag, imu_live))
                draw_matrix_panel(cv2, frame, T, dirty)
                cv2.imshow(WINDOW, frame)
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
            time.sleep(1.0 / 144.0)  # cadenza mouse indipendente dai 30 Hz della camera
    except RuntimeError as exc:
        print(f"ERRORE: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\nCtrl+C: uscita.")
    finally:
        imu.stop()
        if buttons is not None:
            buttons.release_all()  # nessun tasto/click lasciato "incastrato" premuto
        pump.stop()  # il thread camera chiude il device dopo l'ultima lettura
        if mouse is not None:
            mouse.close()
        if listener is not None:
            try:
                listener.stop()
            except Exception:
                pass
        if preview and cv2 is not None:
            cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
