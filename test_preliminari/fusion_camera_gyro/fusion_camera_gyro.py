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

            if preview:
                if frame is None:
                    frame = np.zeros((480, 640, 3), dtype=np.uint8)
                draw_preview(cv2, frame, corners, ids, status_lines(snap))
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
