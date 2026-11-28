#!/usr/bin/env python3
"""Fusione AprilTag (Kinect v1) + gyro IMU (BLE) per l'orientamento, con correzione slerp.

La camera (tag_mouse_control) da' la posa ASSOLUTA del tag a ~30 Hz; il gyro dell'IMU, montata
SOLIDALE al tag, propaga l'orientamento ad alta frequenza tra un frame e l'altro. A ogni frame
camera la deriva del gyro viene ritirata con uno slerp dolce verso la posa assoluta.

INVIO  = cattura lo ZERO (posizione + orientamento correnti): da li' l'uscita e' relativa.
q / ESC / Ctrl+C = esci.   (in modalita' --demo tutto e' sintetico, nessun hardware)

    python3 fusion_camera_gyro.py --tag-size 0.05            # Kinect + IMU reali
    python3 fusion_camera_gyro.py --tag-size 0.05 --address 18:FE:03:D9:D4:4B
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

PREVIEW_WINDOW = "fusion_camera_gyro (INVIO = zero+centra, SPAZIO = pausa, q = esci)"
TAG_LOST_HOLD_S = 0.3


def _pose_to_T(q, p):
    """Costruisce la matrice 4x4 T1 (tag->camera) da quaternione fuso + posizione camera."""
    T = np.eye(4)
    T[:3, :3] = Q.matrix(q)
    T[:3, 3] = np.asarray(p, dtype=float)
    return T


# --------------------------------------------------- debug assi (--debug-axes)
# Etichette per asse (positivo, negativo) nei vari frame.
#  Camera (OpenCV) e Tag (dopo FLIP in camera_tag.py): X destra, Y giu', Z lontano dalla camera.
#  IMU (convenzione aeroplano del firmware): X muso, Y ala-sx, Z dorso.
_CAM_LAB = [("destra", "sinistra"), ("giu'", "su"), ("lontano", "vicino")]
_TAG_LAB = [("destra", "sinistra"), ("giu'", "su"), ("lontano", "vicino")]
_IMU_LAB = [("muso", "coda"), ("ala-sx", "ala-dx"), ("dorso", "pancia")]


def _dom_axis(vec, labels, thresh):
    """Asse dominante di un vettore 3D: ritorna (indice|None, stringa_etichetta, modulo).
    Sotto 'thresh' lo consideriamo fermo (indice None) per non leggere il rumore."""
    if vec is None:
        return (None, "n/d", 0.0)
    v = np.asarray(vec, dtype=float)
    if v.size != 3 or not np.all(np.isfinite(v)):
        return (None, "n/d", 0.0)
    i = int(np.argmax(np.abs(v)))
    mag = float(abs(v[i]))
    if mag < thresh:
        return (None, "fermo", mag)
    pos = v[i] >= 0
    name = labels[i][0] if pos else labels[i][1]
    tag = ("+" if pos else "-") + "XYZ"[i]
    return (i, f"{tag} {name}", mag)


def _fmt3(vec):
    if vec is None:
        return "[  n/d  ]"
    v = np.asarray(vec, dtype=float)
    return "[" + " ".join(f"{x:+.2f}" for x in v) + "]"


# ----------------------------------------------------------------- moto sintetico
def make_truth():
    """truth(t) -> (posizione m, quaternione). Moto liscio usato da camera e gyro sintetici."""
    def truth(t):
        roll = 0.35 * math.sin(0.9 * t)
        pitch = 0.25 * math.sin(0.6 * t + 0.5)
        yaw = 0.5 * math.sin(0.4 * t)
        q = Q.unit(_from_euler(roll, pitch, yaw))
        p = np.array([0.03 * math.sin(0.5 * t), 0.02 * math.sin(0.7 * t), 0.6 + 0.05 * math.sin(0.3 * t)])
        return p, q
    return truth


def _from_euler(roll, pitch, yaw):
    r, p, y = roll / 2, pitch / 2, yaw / 2
    cr, cp, cy = math.cos(r), math.cos(p), math.cos(y)
    sr, sp, sy = math.sin(r), math.sin(p), math.sin(y)
    return np.array([cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
                     cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy])


# ----------------------------------------------------------------- tastiera
def start_terminal_reader(keys):
    def loop():
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.5)
            if r:
                line = sys.stdin.readline()
                if line == "":
                    break
                keys.put("enter")
    if sys.stdin is not None and sys.stdin.isatty():
        threading.Thread(target=loop, name="stdin-enter", daemon=True).start()


# ----------------------------------------------------------------- disegno
def draw_preview(cv2, frame, corners, ids, lines):
    if ids is not None and len(ids):
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
    for i, text in enumerate(lines):
        y = 22 + i * 22
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)


# --------------------------------------------- overlay assi 3D (tag + IMU previsto)
# Colori per asse (BGR), convenzione classica: X rosso, Y verde, Z blu.
_AXIS_BGR = ((0, 0, 255), (0, 255, 0), (255, 0, 0))
_AXIS_NAME = ("X", "Y", "Z")


def _project_cam_point(cv2, p_cam, cam_mtx, dist):
    """Proietta un punto 3D del frame camera in pixel. None se dietro la camera (z<=0)."""
    p = np.asarray(p_cam, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(p)) or p[2] <= 1e-4:
        return None
    img, _ = cv2.projectPoints(p.reshape(1, 1, 3), np.zeros(3), np.zeros(3), cam_mtx, dist)
    u, v = img.reshape(2)
    if not (np.isfinite(u) and np.isfinite(v)):
        return None
    return (int(round(u)), int(round(v)))


def _axis_len_m(cam_mtx, T_cam, target_px):
    """Lunghezza in metri che, alla profondita' dell'origine di T_cam, proietta ~target_px
    sullo schermo. Cosi' gli assi restano ben visibili a qualsiasi distanza dal tag."""
    fx = float(cam_mtx[0, 0])
    z = max(float(T_cam[2, 3]), 1e-3)
    return max(target_px * z / fx, 1e-3)


def _draw_axes_frame(cv2, frame, T_cam, cam_mtx, dist, target_px, tag_prefix, thickness):
    """Disegna una terna 3D (3 frecce X/Y/Z) di un frame dato T_cam (frame->camera, 4x4).
    La lunghezza delle frecce e' fissa sullo schermo (~target_px) per restare ben visibile.
    'tag_prefix' precede l'etichetta dell'asse (es. 'Tag', 'IMU'). Ritorna il pixel origine."""
    origin = T_cam[:3, 3]
    o_px = _project_cam_point(cv2, origin, cam_mtx, dist)
    if o_px is None:
        return None
    length = _axis_len_m(cam_mtx, T_cam, target_px)
    for k in range(3):
        end = origin + T_cam[:3, k] * length
        e_px = _project_cam_point(cv2, end, cam_mtx, dist)
        if e_px is None:
            continue
        color = _AXIS_BGR[k]
        cv2.arrowedLine(frame, o_px, e_px, (0, 0, 0), thickness + 3, cv2.LINE_AA, tipLength=0.25)
        cv2.arrowedLine(frame, o_px, e_px, color, thickness, cv2.LINE_AA, tipLength=0.25)
        lbl = f"{tag_prefix}{_AXIS_NAME[k]}"
        cv2.putText(frame, lbl, (e_px[0] + 4, e_px[1] - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(frame, lbl, (e_px[0] + 4, e_px[1] - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
    cv2.circle(frame, o_px, 5, (0, 0, 0), -1, cv2.LINE_AA)
    cv2.circle(frame, o_px, 3, (255, 255, 255), -1, cv2.LINE_AA)
    return o_px


def _draw_legend(cv2, frame):
    """Piccola legenda in alto a sinistra: significato di colori e terne."""
    rows = [("X  (rosso)", _AXIS_BGR[0]), ("Y  (verde)", _AXIS_BGR[1]),
            ("Z  (blu)", _AXIS_BGR[2]), ("g  gravita' (giallo)", (0, 255, 255))]
    y = 20
    cv2.putText(frame, "Tag=spesso  IMU=sottile", (10, y),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(frame, "Tag=spesso  IMU=sottile", (10, y),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    for txt, col in rows:
        y += 18
        cv2.putText(frame, txt, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(frame, txt, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)


def draw_axes_overlay(cv2, frame, pose, T5, acc_grav, cam_mtx, dist, tag_size):
    """Overlay diagnostico 3D sullo stream:
      - terna del TAG rilevato (frecce PIU' SPESSE): com'e' davvero visto dalla camera;
      - terna dell'IMU PREVISTA dalla rototraslazione centro_tag_imu (T5), ovvero DOVE pensiamo
        sia orientata/posizionata la scheda rispetto al tag (frecce piu' sottili; NON una posa
        IMU misurata);
      - freccia della GRAVITA' stimata dall'accelerometro (media mobile), dall'origine IMU.
    Le frecce hanno dimensione fissa sullo schermo per restare visibili a ogni distanza.
    La legenda e' sempre mostrata; le terne compaiono quando il tag e' rilevato."""
    _draw_legend(cv2, frame)
    if pose is None:
        return
    R = np.asarray(pose["R"], dtype=np.float64)
    p = np.asarray(pose["position"], dtype=np.float64)
    T1 = np.eye(4)            # tag -> camera (dal rilevamento AprilTag)
    T1[:3, :3] = R
    T1[:3, 3] = p
    # TAG: terna piena, ~110 px sullo schermo
    _draw_axes_frame(cv2, frame, T1, cam_mtx, dist, 110.0, "Tag ", 5)
    # IMU previsto: T_cam_imu = T1 @ T5  (T5: imu -> centro_tag), ~85 px
    T_cam_imu = T1 @ np.asarray(T5, dtype=np.float64)
    o_imu = _draw_axes_frame(cv2, frame, T_cam_imu, cam_mtx, dist, 85.0, "IMU ", 2)
    # GRAVITA': dall'accelerometro a riposo (la misura punta verso l'ALTO, cioe' -g); la gravita'
    # vera e' nel verso opposto. Disegno la freccia nel verso della gravita' (verso il basso).
    if o_imu is not None and acc_grav is not None:
        g = np.asarray(acc_grav, dtype=np.float64)       # frame IMU, m/s^2 (reazione, verso l'alto)
        n = np.linalg.norm(g)
        if np.isfinite(n) and n > 1e-3:
            g_dir_imu = -g / n                            # verso gravita' (basso) nel frame IMU
            g_dir_cam = T_cam_imu[:3, :3] @ g_dir_imu     # nel frame camera
            g_len = _axis_len_m(cam_mtx, T_cam_imu, 95.0)
            end = T_cam_imu[:3, 3] + g_dir_cam * g_len
            e_px = _project_cam_point(cv2, end, cam_mtx, dist)
            if e_px is not None:
                cv2.arrowedLine(frame, o_imu, e_px, (0, 0, 0), 6, cv2.LINE_AA, tipLength=0.25)
                cv2.arrowedLine(frame, o_imu, e_px, (0, 255, 255), 3, cv2.LINE_AA, tipLength=0.25)
                cv2.putText(frame, "g", (e_px[0] + 4, e_px[1] + 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
                cv2.putText(frame, "g", (e_px[0] + 4, e_px[1] + 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1, cv2.LINE_AA)


def status_lines(snap):
    if not snap["has_pose"]:
        return ["In attesa della prima posa AprilTag..."]
    bias = "ok" if snap["bias_ready"] else "in stima (tieni la scheda ferma)"
    lines = [f"gyro {snap['gyro_hz']:.0f} Hz | camera {snap['cam_hz']:.0f} Hz | bias {bias}"]
    if not snap["has_zero"]:
        lines.append("Premi INVIO per fissare lo ZERO (posizione + orientamento).")
    else:
        r, p, y = snap["rpy_rel"]
        lines.append(f"orient. rel  R={r:+6.1f}  P={p:+6.1f}  Y={y:+6.1f}  (gradi)")
        if snap["position_rel"] is not None:
            px, py, pz = snap["position_rel"]
            lines.append(f"pos. rel     x={px:+.3f} y={py:+.3f} z={pz:+.3f}  (m)")
    return lines


# ----------------------------------------------------------------- main
def parse_args():
    p = argparse.ArgumentParser(description="Fusione AprilTag + gyro IMU (slerp) per l'orientamento")
    p.add_argument("--tag-size", type=float, default=0.05, help="lato del quadrato nero del tag (m)")
    p.add_argument("--tag-id", type=int, default=None, help="usa solo questo ID tag")
    p.add_argument("--index", type=int, default=0, help="indice device Kinect")
    p.add_argument("--address", help="MAC IMU_BTN gia' connessa dalla GUI Ubuntu")
    p.add_argument("--slerp", type=float, default=0.15,
                   help="guadagno correzione camera 0..1 (basso=piu' liscio/piu' gyro; default 0.15)")
    p.add_argument("--transforms", default=None,
                   help="file JSON con la trasformazione centro_tag_imu (+ zero automatico). "
                        "Default: transforms.json accanto allo script (creato ai valori identita' se manca)")
    p.add_argument("--demo", action="store_true", help="camera+IMU SINTETICHE, nessun hardware")
    p.add_argument("--no-preview", action="store_true", help="nessuna finestra camera")
    p.add_argument("--duration", type=float, default=0.0, help="esci dopo N secondi (0 = infinito)")
    p.add_argument("--auto-zero", type=float, default=0.0,
                   help="fissa lo zero automaticamente dopo N secondi (per test non interattivi)")
    # camera montata capovolta
    p.add_argument("--rot180", action="store_true",
                   help="camera a testa in giu': ruota il feed di 180 gradi (immagine + direzioni)")
    # controllo mouse (metodo laser pointer T1/T2/T3, guidato dall'orientamento FUSO)
    p.add_argument("--no-mouse", action="store_true", help="non muovere il cursore (solo lettura posa)")
    p.add_argument("--mouse", choices=["auto", "uinput", "pyautogui"], default="auto",
                   help="backend cursore: auto|uinput|pyautogui (default auto)")
    p.add_argument("--monitor", default="0",
                   help="monitor su cui limitare il cursore: indice xrandr (es. 0), nome, "
                        "oppure x,y,w,h. Default 0")
    p.add_argument("--desktop", default="auto",
                   help="estensione desktop virtuale 'WxH' per scalare il cursore (default auto da xrandr)")
    p.add_argument("--calib-dist", type=float, default=0.5,
                   help="distanza virtuale tag-schermo alla calibrazione, m (default 0.5)")
    p.add_argument("--reach", type=float, default=0.30,
                   help="meta' larghezza schermo in metri di 'portata' del puntamento (default 0.30)")
    p.add_argument("--no-mirror", action="store_true",
                   help="NON specchiare l'asse x sullo schermo (handedness camera; default: specchia)")
    # inversione direzione sul frame di puntamento (equivalente temporaneo di inverti_assi_xyz nel JSON)
    p.add_argument("--invert-x", action="store_true", help="inverti la direzione sull'asse X (prova al volo)")
    p.add_argument("--invert-y", action="store_true", help="inverti la direzione sull'asse Y (prova al volo)")
    p.add_argument("--invert-z", action="store_true", help="inverti la direzione sull'asse Z (prova al volo)")
    p.add_argument("--debug-axes", action="store_true",
                   help="stampa il confronto fra direzione di spostamento del tag (camera) e "
                        "accelerazione dell'IMU, per capire se gli assi combaciano")
    p.add_argument("--no-overlay", action="store_true",
                   help="non disegnare le terne 3D (tag + IMU previsto) e la gravita' sullo stream")
    p.add_argument("--smooth", type=float, default=0.5,
                   help="smoothing cursore 0..1 (0=nessuno, alto=piu' liscio ma piu' lag; default 0.5)")
    args = p.parse_args()
    args.slerp = min(max(args.slerp, 0.0), 1.0)
    args.smooth = min(max(args.smooth, 0.0), 0.99)
    if args.tag_size <= 0:
        p.error("--tag-size deve essere > 0")
    return args


def build_sources(args, fusion):
    """Ritorna (camera, imu, info). In --demo sono sintetiche e condividono lo stesso moto."""
    if args.demo:
        from camera_tag import SyntheticCamera
        from imu_ble import SyntheticImu
        truth = make_truth()
        cam = SyntheticCamera(truth)
        imu = SyntheticImu(truth, fusion.predict)
        return cam, imu, "DEMO sintetica (nessuna Kinect, nessun BLE)"
    from camera_tag import CameraSource
    from imu_ble import ImuBle
    cam = CameraSource(args.tag_size, args.tag_id, args.index, rot180=args.rot180)
    status_lock = threading.Lock()

    def on_status(msg):
        with status_lock:
            print(f"[IMU] {msg}", flush=True)
    imu = ImuBle(fusion.predict, args.address, on_status=on_status)
    return cam, imu, f"Kinect: {cam.name} | IMU: {imu.name}"


def main():
    args = parse_args()

    # ---- trasformazione (un solo file JSON editabile a mano): centro_tag_imu + zero automatico ----
    tf_path = args.transforms or TF.default_path()
    tf_data = TF.load(tf_path)                       # crea il file ai default se manca
    invert_cli = (args.invert_x, args.invert_y, args.invert_z)   # flag CLI: prova al volo
    state = {"T5": TF.t_centro_tag_imu(tf_data, invert_cli)}     # mutabile: ricaricato a ogni INVIO
    d = tf_data["centro_tag_imu"]
    if d.get("matrice_rototrasl_4x4") is not None:
        rot_src = "matrice SE(3) 4x4"
    elif d.get("matrice_rotazione_3x3") is not None:
        rot_src = "matrice SO(3) 3x3"
    else:
        rot_src = f"{d['rotazione_gradi_xyz']} deg (euler)"
    print(f"[transforms] {tf_path}")
    print(f"[transforms]   {d['_nome']}  = rot: {rot_src} / "
          f"{d['traslazione_m_xyz']} m / inverti(JSON)={d.get('inverti_assi_xyz')} + CLI={list(invert_cli)}")

    fusion = GyroCameraFusion(slerp_gain=args.slerp)

    try:
        cam, imu, info = build_sources(args, fusion)
    except RuntimeError as exc:
        print(f"ERRORE: {exc}", file=sys.stderr)
        return 1

    # intrinseci camera per l'overlay 3D (dal rilevatore reale; fallback ai valori Kinect datasheet)
    import camera_tag as _CT
    _est = getattr(cam, "_est", None)
    overlay_mtx = getattr(_est, "cam_mtx", None)
    if overlay_mtx is None:
        overlay_mtx = _CT._camera_matrix()
    overlay_dist = getattr(_est, "dist", None)
    if overlay_dist is None:
        overlay_dist = np.zeros(5)

    # ---- controllo mouse (disattivato in --demo: niente furto del cursore nei test) ----
    mouse_enabled = not args.no_mouse and not args.demo
    mouse = mapper = listener = None
    center = None
    if mouse_enabled:
        try:
            mon, desk, geo_info = MP.resolve_geometry(args.monitor, args.desktop)
            for ln in geo_info:
                print(ln)
            mouse = MP.make_mouse(args.mouse, mon, desk)
            mapper = MP.ScreenMapper(args.calib_dist, args.reach, not args.no_mirror,
                                     False, args.smooth, mon[2], mon[3])
            center = (mon[2] // 2, mon[3] // 2)
            print(f"[mouse] {mouse.name} | monitor {mon[2]}x{mon[3]}+{mon[0]}+{mon[1]} "
                  f"(desktop {desk[2]}x{desk[3]})")
        except Exception as exc:
            print(f"[mouse] disattivato: {exc}")
            mouse = mapper = None
            mouse_enabled = False
    elif args.demo and not args.no_mouse:
        print("[mouse] disattivato in --demo (nessun cursore mosso)")

    print(info)
    print(f"slerp gain = {args.slerp:.2f}  (INVIO = zero+centra, SPAZIO = pausa, q/ESC/Ctrl+C = esci)")
    imu.start()

    preview = not args.no_preview
    cv2 = None
    if preview:
        try:
            import cv2 as _cv2
            cv2 = _cv2
            cv2.namedWindow(PREVIEW_WINDOW, cv2.WINDOW_AUTOSIZE)
        except Exception as exc:
            print(f"[preview] disattivata ({exc})")
            preview = False

    keys = queue.Queue()
    start_terminal_reader(keys)
    if mouse_enabled:
        listener = MP.start_global_listener(keys)   # INVIO/SPAZIO globali anche senza focus
        if listener is not None:
            print(f"[tasti] {getattr(listener, 'name', 'globale')}")

    last_pose, last_seen = None, 0.0
    last_print = 0.0
    dbg_prev_pos, dbg_prev_t, dbg_cam_vel = None, None, None   # --debug-axes: velocita' tag (frame camera)
    start = time.monotonic()
    zeroed = False
    active = False          # cursore attivo (True dopo INVIO; SPAZIO alterna pausa)
    rc = 0

    def do_zero_and_center():
        """INVIO: ricarica le trasformazioni dal JSON (cosi' gli edit a mano si applicano senza
        riavviare), fissa lo zero del gyro, calibra il puntatore sulla posa fusa corrente, centra
        il cursore e SALVA lo zero nel file (sovrascrive). Ritorna True se riuscito (serve una posa)."""
        # rileggi il file: l'utente puo' aver editato centro_tag_imu a mano -> applica al volo
        data = TF.load(tf_path)
        state["T5"] = TF.t_centro_tag_imu(data, invert_cli)

        if not fusion.set_zero():
            print("Nessuna posa disponibile: inquadra il tag (e attendi l'IMU), poi INVIO.", flush=True)
            return False
        if mapper is not None:
            fp = fusion.fused_pose()
            if fp is not None:
                mapper.calibrate(_pose_to_T(fp[0], fp[1]) @ state["T5"])
                if mouse is not None and center is not None:
                    mouse.move(center[0], center[1])
        # salva lo zero nel file (sovrascrive). Disattivato in --demo (test non interattivi).
        if not args.demo:
            z = fusion.get_zero()
            if z is not None:
                TF.save_zero(tf_path, z[0], z[1])
                print(f"ZERO salvato in {tf_path} (sovrascritto); trasformazioni ricaricate.", flush=True)
        print("ZERO fissato: orientamento azzerato e cursore centrato sul monitor.", flush=True)
        return True
    try:
        while True:
            now = time.monotonic()
            if args.duration and now - start > args.duration:
                break

            frame, pose, t_cam, corners, ids = cam.read()
            if pose is not None:
                fusion.correct(np.array(pose["quaternion"]), np.array(pose["position"]), t_cam)
                last_pose, last_seen = pose, t_cam
                if args.debug_axes:                       # velocita' del tag nel frame camera (m/s)
                    tp = np.asarray(pose["position"], dtype=float)
                    if dbg_prev_t is not None and t_cam > dbg_prev_t:
                        v = (tp - dbg_prev_pos) / (t_cam - dbg_prev_t)
                        dbg_cam_vel = v if dbg_cam_vel is None else 0.5 * dbg_cam_vel + 0.5 * v
                    dbg_prev_pos, dbg_prev_t = tp, t_cam

            if args.auto_zero and not zeroed and now - start > args.auto_zero:
                if do_zero_and_center():
                    zeroed = True
                    active = True
                    print(f"[auto] ZERO fissato a t={now - start:.1f}s", flush=True)

            # tasti: finestra preview, poi coda terminale/globale
            if preview:
                k = cv2.waitKey(1) & 0xFF
                if k in (13, 10):
                    keys.put("enter")
                elif k == 32:
                    keys.put("space")
                elif k in (ord("q"), 27):
                    break
            while not keys.empty():
                key = keys.get_nowait()
                if key == "enter":
                    if do_zero_and_center():
                        zeroed = True
                        active = True
                elif key == "space":
                    active = not active
                    print(f"[mouse] {'ATTIVO' if active else 'IN PAUSA'}", flush=True)

            # ---- muovi il cursore dall'orientamento FUSO (alta frequenza tra i frame camera) ----
            if mouse_enabled and active and mapper is not None:
                fp = fusion.fused_pose()
                if fp is not None:
                    res = mapper.map(_pose_to_T(fp[0], fp[1]) @ state["T5"])
                    if res is not None:
                        mouse.move(res[0], res[1])

            snap = fusion.snapshot(now)
            if now - last_print > 0.1:          # stampa ~10 Hz
                last_print = now
                if snap["has_zero"]:
                    r, p, y = snap["rpy_rel"]
                    pos = snap["position_rel"]
                    pos_s = "   pos n/d" if pos is None else f"   pos=[{pos[0]:+.3f} {pos[1]:+.3f} {pos[2]:+.3f}]m"
                    print(f"[out {snap['gyro_hz']:3.0f}Hz gyro / {snap['cam_hz']:2.0f}Hz cam] "
                          f"RPY=[{r:+6.1f} {p:+6.1f} {y:+6.1f}]deg{pos_s}   BTN={snap['btn_str']}", flush=True)
                elif snap["has_pose"]:
                    print(f"[attesa zero] gyro {snap['gyro_hz']:.0f} Hz, camera {snap['cam_hz']:.0f} Hz "
                          f"— {'bias ok' if snap['bias_ready'] else 'stima bias...'}   BTN={snap['btn_str']}", flush=True)

                if args.debug_axes:
                    # (1) direzione spostamento del tag vista dalla CAMERA (frame camera, m/s)
                    i_cam, l_cam, m_cam = _dom_axis(dbg_cam_vel, _CAM_LAB, 0.03)
                    # (2) velocita' camera ruotata nel frame del TAG (usa l'orientamento fuso tag->camera)
                    vel_tag = None
                    fp = fusion.fused_pose()
                    if dbg_cam_vel is not None and fp is not None:
                        vel_tag = Q.matrix(fp[0]).T @ np.asarray(dbg_cam_vel, dtype=float)
                    i_vt, l_vt, _ = _dom_axis(vel_tag, _TAG_LAB, 0.03)
                    # (3) accelerazione dinamica dell'IMU (frame IMU, m/s^2, gravita' sottratta)
                    i_imu, l_imu, m_imu = _dom_axis(snap["acc_dyn"], _IMU_LAB, 0.6)
                    # (4) stessa accel portata nel frame del TAG con la matrice di allineamento T5
                    acc_tag = None
                    if snap["acc_dyn"] is not None:
                        acc_tag = state["T5"][:3, :3] @ np.asarray(snap["acc_dyn"], dtype=float)
                    i_at, l_at, _ = _dom_axis(acc_tag, _TAG_LAB, 0.6)
                    # confronto nel frame TAG (ignora il segno: in decelerazione l'accel si inverte)
                    if i_vt is None or i_at is None:
                        match = "muovi il tag"
                    else:
                        match = "SI (stesso asse)" if i_vt == i_at else "NO (assi diversi!)"
                    print(f"  [axes] CAM  vel(cam)={_fmt3(dbg_cam_vel)} m/s  dom={l_cam:<13}"
                          f" | CAM->tag={_fmt3(vel_tag)} dom={l_vt}", flush=True)
                    print(f"  [axes] IMU  acc_din(imu)={_fmt3(snap['acc_dyn'])} m/s2  dom={l_imu:<11}"
                          f" | IMU->tag={_fmt3(acc_tag)} dom={l_at}", flush=True)
                    print(f"  [axes] confronto nel frame TAG -> asse spostamento vs asse accel: {match}", flush=True)

            if preview:
                if frame is None:
                    frame = np.zeros((480, 640, 3), dtype=np.uint8)
                draw_preview(cv2, frame, corners, ids, status_lines(snap))
                if not args.no_overlay:
                    # posa per l'overlay: quella del frame corrente, o l'ultima se fresca
                    op = pose if pose is not None else (
                        last_pose if (last_pose is not None and now - last_seen < TAG_LOST_HOLD_S) else None)
                    draw_axes_overlay(cv2, frame, op, state["T5"], snap.get("acc_grav"),
                                      overlay_mtx, overlay_dist, args.tag_size)
                cv2.imshow(PREVIEW_WINDOW, frame)
                if cv2.getWindowProperty(PREVIEW_WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
    except KeyboardInterrupt:
        print("\nCtrl+C: uscita.")
    finally:
        imu.stop()
        cam.close()
        if mouse is not None:
            mouse.close()
        if listener is not None:
            try:
                listener.stop()
            except Exception:
                pass
        if preview and cv2 is not None:
            cv2.destroyAllWindows()
    return rc


if __name__ == "__main__":
    sys.exit(main())
