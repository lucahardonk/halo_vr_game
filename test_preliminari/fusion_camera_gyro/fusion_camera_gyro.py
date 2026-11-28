#!/usr/bin/env python3
"""Fusione AprilTag (Kinect v1) + gyro IMU (BLE) per l'orientamento, con correzione slerp.

La camera (tag_mouse_control) da' la posa ASSOLUTA del tag a ~30 Hz; il gyro dell'IMU, montata
SOLIDALE al tag, propaga l'orientamento ad alta frequenza tra un frame e l'altro. A ogni frame
camera la deriva del gyro viene ritirata con uno slerp dolce verso la posa assoluta.

INVIO  = cattura lo ZERO (posizione + orientamento correnti): da li' l'uscita e' relativa.
q / ESC / Ctrl+C = esci.   (in modalita' --demo tutto e' sintetico, nessun hardware)

    python3 fusion_camera_gyro.py --tag-size 0.065            # Kinect + IMU reali
    python3 fusion_camera_gyro.py --tag-size 0.065 --address 18:FE:03:D9:D4:4B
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
import calib_axes as CA

PREVIEW_WINDOW = "fusion_camera_gyro (INVIO = zero, SPAZIO = pausa, r = riallinea IMU, c = calibra assi, s = salva, q = esci)"
TAG_LOST_HOLD_S = 0.3
IMU_MIN_HZ = 5.0        # sotto questa frequenza gyro considero l'IMU non connessa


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
# IMU MISURATA dal solo gyro: X arancione, Y ciano, Z magenta (BGR).
_IMU_BGR = ((0, 165, 255), (255, 255, 0), (255, 0, 255))
_GRAV_BGR = (0, 255, 255)        # gravita': giallo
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


def _draw_axes_frame(cv2, frame, T_cam, cam_mtx, dist, target_px, tag_prefix, thickness,
                     colors=_AXIS_BGR):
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
        color = colors[k]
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


def _txt(cv2, frame, text, org, color, scale=0.45, thick=1):
    """Testo con bordo nero (leggibile su qualsiasi sfondo)."""
    cv2.putText(frame, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(frame, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def _draw_legend(cv2, frame):
    """Legenda in basso a sinistra (in alto a sinistra ci sono le righe di stato)."""
    rows = [("Tag X/Y/Z  rosso/verde/blu (spesso)", _AXIS_BGR[0]),
            ("prev X/Y/Z IMU prevista da T5 (sottile RGB)", (255, 255, 255)),
            ("IMU X  arancione (solo gyro)", _IMU_BGR[0]),
            ("IMU Y  ciano     (solo gyro)", _IMU_BGR[1]),
            ("IMU Z  magenta   (solo gyro)", _IMU_BGR[2]),
            ("g  gravita' da accelerometro (giallo)", _GRAV_BGR),
            ("tasto r = riallinea IMU gyro al tag", (200, 200, 200))]
    y = frame.shape[0] - 10 - 16 * (len(rows) - 1)
    for txt, col in rows:
        _txt(cv2, frame, txt, (10, y), col, 0.42)
        y += 16


# ------------------------------------------------ debug orientamento tag vs IMU
def _rpy(R):
    """Matrice 3x3 -> [roll, pitch, yaw] in gradi (stessa convenzione ZYX di quaternion.euler_deg)."""
    return Q.euler_deg(Q.quat_from_matrix(R))


def _wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def _rot_angle_deg(R):
    """Angolo (gradi) della rotazione R: distanza geodetica fra due orientamenti."""
    c = (float(np.trace(R)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def _log_so3(R):
    """Vettore rotazione (asse*angolo, rad) da una matrice di rotazione (piccoli/medi angoli)."""
    ang = math.acos(max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0)))
    if ang < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s = math.sin(ang)
    if abs(s) < 1e-6:                      # ~180 deg: asse poco definito, basta per il debug
        return w * 0.5
    return w * (ang / (2.0 * s))


def orientation_debug(R_tag, R5, R_imu_gyro, acc_grav, w_tag=None, w_imu=None):
    """Confronto orientamento TAG (camera) vs IMU (solo gyro). Tutte le matrici sono
    frame->camera. Ritorna un dict con i valori gia' pronti per terminale e HUD.

      R_tag      : tag -> camera (dalla posa AprilTag)
      R5         : IMU -> tag (rotazione di centro_tag_imu in transforms.json)
      R_imu_gyro : IMU -> camera integrata dal SOLO gyro (seminata da R_tag @ R5)
      acc_grav   : accelerometro medio (frame IMU, punta verso l'ALTO a riposo)
      w_tag      : velocita' angolare del tag (rad/s, frame tag) dalla camera
      w_imu      : velocita' angolare del gyro (rad/s, frame IMU, bias tolto)
    """
    d = {"rpy_tag": _rpy(R_tag)}
    R_imu_pred = R_tag @ R5                      # dove il TAG dice che e' l'IMU
    d["R_imu_pred"] = R_imu_pred
    if R_imu_gyro is not None:
        # orientamento del TAG implicato dal gyro (stessa convenzione di rpy_tag -> confrontabile)
        R_tag_from_gyro = R_imu_gyro @ R5.T
        d["rpy_imu"] = _rpy(R_tag_from_gyro)
        d["d_rpy"] = [_wrap180(b - a) for a, b in zip(d["rpy_tag"], d["rpy_imu"])]
        d["d_ang"] = _rot_angle_deg(R_tag.T @ R_tag_from_gyro)
        # ogni asse IMU (gyro) contro il corrispondente asse IMU previsto: angolo fra le frecce
        d["d_axes"] = [math.degrees(math.acos(max(-1.0, min(1.0, float(R_imu_gyro[:, k] @ R_imu_pred[:, k])))))
                       for k in range(3)]
    if acc_grav is not None:
        a = np.asarray(acc_grav, dtype=float)
        n = float(np.linalg.norm(a))
        if np.isfinite(n) and n > 1e-3:
            g_imu = -a / n                          # verso della gravita' (basso), frame IMU
            d["g_imu"] = g_imu
            d["g_tag"] = R5 @ g_imu
            d["g_cam"] = R_imu_pred @ g_imu
            if R_imu_gyro is not None:
                d["g_cam_gyro"] = R_imu_gyro @ g_imu
            # inclinazione assoluta dell'IMU dal solo accelerometro (indipendente da camera/gyro)
            d["tilt_acc"] = [math.degrees(math.atan2(a[1], a[2])),
                             math.degrees(math.atan2(-a[0], math.hypot(a[1], a[2])))]
    if w_tag is not None and w_imu is not None:
        wt = np.degrees(np.asarray(w_tag, dtype=float))
        wi = np.degrees(R5 @ np.asarray(w_imu, dtype=float))   # gyro portato nel frame TAG
        d["w_tag"], d["w_imu_tag"] = wt, wi
        d["w_imu_raw"] = np.degrees(np.asarray(w_imu, dtype=float))
    return d


def _fmt_rpy(v):
    return "[  n/d  ]" if v is None else "[" + " ".join(f"{x:+7.1f}" for x in v) + "]"


def print_orientation_debug(d):
    """Stampa a terminale il confronto tag vs IMU (gradi)."""
    print(f"  [orient] TAG RPY={_fmt_rpy(d.get('rpy_tag'))}  IMU(gyro) RPY={_fmt_rpy(d.get('rpy_imu'))}"
          f"  dRPY(IMU-tag)={_fmt_rpy(d.get('d_rpy'))}"
          + (f"  |d|={d['d_ang']:5.1f}deg" if "d_ang" in d else ""), flush=True)
    if "d_axes" in d:
        ax = d["d_axes"]
        print(f"  [orient] angolo freccia IMU(gyro) vs IMU prevista: X={ax[0]:5.1f}  Y={ax[1]:5.1f}"
              f"  Z={ax[2]:5.1f} deg   (≈0 = assi allineati, ~180 = asse invertito)", flush=True)
    if "g_imu" in d:
        t = d["tilt_acc"]
        print(f"  [orient] g norm: IMU={_fmt3(d['g_imu'])} tag={_fmt3(d['g_tag'])} cam={_fmt3(d['g_cam'])}"
              f"   tilt acc R={t[0]:+6.1f} P={t[1]:+6.1f}", flush=True)
    if "w_tag" in d:
        i_t, l_t, _ = _dom_axis(d["w_tag"], [("+", "-")] * 3, 40.0)
        i_i, l_i, _ = _dom_axis(d["w_imu_tag"], [("+", "-")] * 3, 40.0)
        i_r, l_r, _ = _dom_axis(d["w_imu_raw"], _IMU_LAB, 40.0)
        if i_t is None or i_i is None:
            verdict = "ruota il tag (>40 deg/s) attorno a un asse"
        elif i_t == i_i and (d["w_tag"][i_t] >= 0) == (d["w_imu_tag"][i_i] >= 0):
            verdict = "OK stesso asse e segno"
        elif i_t == i_i:
            verdict = "SEGNO INVERTITO"
        else:
            verdict = "ASSI DIVERSI (correggi la matrice in transforms.json)"
        print(f"  [orient] rotaz. deg/s: tag(cam)={_fmt3(d['w_tag'])} dom={l_t.split()[0]:<3}"
              f" | IMU->tag={_fmt3(d['w_imu_tag'])} dom={l_i.split()[0]:<3}"
              f" (IMU grezzo dom={l_r}) -> {verdict}", flush=True)


def _draw_hud(cv2, frame, R_tag, R_imu_gyro, dbg):
    """Riquadro HUD in basso a destra: vista 3D del frame CAMERA (x destra, y giu', z avanti)
    con terna tag (RGB sottile), terna IMU solo-gyro (arancione/ciano/magenta) e gravita'
    (giallo), piu' i numeri principali. Indipendente dal fatto che il tag sia a fuoco."""
    H, W = frame.shape[:2]
    pw, ph = 230, 250
    x0, y0 = W - pw - 6, H - ph - 6
    roi = frame[y0:y0 + ph, x0:x0 + pw]
    roi[:] = (roi * 0.35).astype(roi.dtype)                 # sfondo scuro semitrasparente
    cv2.rectangle(frame, (x0, y0), (x0 + pw, y0 + ph), (200, 200, 200), 1)
    _txt(cv2, frame, "HUD frame camera", (x0 + 6, y0 + 14), (255, 255, 255), 0.4)

    # vista leggermente ruotata, cosi' anche l'asse Z della camera ha una lunghezza visibile
    a, b = math.radians(-20.0), math.radians(25.0)
    Rx = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    Ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    V = Rx @ Ry
    c = (x0 + pw // 2, y0 + 92)
    s = 62.0

    def arrow(vec, color, thick, label):
        v = V @ np.asarray(vec, dtype=float)
        e = (int(round(c[0] + s * v[0])), int(round(c[1] + s * v[1])))
        cv2.arrowedLine(frame, c, e, (0, 0, 0), thick + 2, cv2.LINE_AA, tipLength=0.2)
        cv2.arrowedLine(frame, c, e, color, thick, cv2.LINE_AA, tipLength=0.2)
        if label:
            _txt(cv2, frame, label, (e[0] + 3, e[1] + 4), color, 0.38)

    # assi camera di riferimento (grigio tenue)
    for k in range(3):
        v = V @ (np.eye(3)[:, k] * 0.55)
        e = (int(round(c[0] + s * v[0])), int(round(c[1] + s * v[1])))
        cv2.line(frame, c, e, (110, 110, 110), 1, cv2.LINE_AA)
        cv2.putText(frame, "c" + _AXIS_NAME[k], (e[0] + 2, e[1] + 2), cv2.FONT_HERSHEY_SIMPLEX,
                    0.32, (140, 140, 140), 1, cv2.LINE_AA)
    if R_tag is not None:
        for k in range(3):
            arrow(R_tag[:, k], _AXIS_BGR[k], 2, "T" + _AXIS_NAME[k])
    if R_imu_gyro is not None:
        for k in range(3):
            arrow(R_imu_gyro[:, k] * 0.85, _IMU_BGR[k], 2, "I" + _AXIS_NAME[k])
    if dbg is not None and "g_cam" in dbg:
        g = dbg.get("g_cam_gyro", dbg["g_cam"])
        arrow(np.asarray(g) * 0.95, _GRAV_BGR, 3, "g")

    # numeri
    y = y0 + ph - 62
    if dbg is None:
        _txt(cv2, frame, "tag non visibile", (x0 + 6, y), (200, 200, 200), 0.38)
        return
    _txt(cv2, frame, "Tag RPY " + " ".join(f"{v:+6.1f}" for v in dbg["rpy_tag"]), (x0 + 6, y), (255, 255, 255), 0.38)
    if "rpy_imu" in dbg:
        _txt(cv2, frame, "IMU RPY " + " ".join(f"{v:+6.1f}" for v in dbg["rpy_imu"]),
             (x0 + 6, y + 15), _IMU_BGR[0], 0.38)
        col = (0, 255, 0) if dbg["d_ang"] < 10 else ((0, 200, 255) if dbg["d_ang"] < 30 else (0, 0, 255))
        _txt(cv2, frame, "dRPY    " + " ".join(f"{v:+6.1f}" for v in dbg["d_rpy"]) + f" |{dbg['d_ang']:.0f}|",
             (x0 + 6, y + 30), col, 0.38)
    if "g_imu" in dbg:
        _txt(cv2, frame, "g(IMU) " + " ".join(f"{v:+.2f}" for v in dbg["g_imu"]),
             (x0 + 6, y + 45), _GRAV_BGR, 0.38)


def draw_axes_overlay(cv2, frame, pose, T5, acc_grav, cam_mtx, dist, tag_size,
                      R_imu_gyro=None, dbg=None):
    """Overlay diagnostico 3D sullo stream:
      - terna del TAG rilevato (frecce RGB PIU' SPESSE): com'e' davvero visto dalla camera;
      - terna dell'IMU PREVISTA dalla rototraslazione centro_tag_imu (T5): frecce RGB sottili,
        etichette 'prev X/Y/Z' (NON una misura: e' dove pensiamo sia la scheda);
      - terna dell'IMU MISURATA dal solo gyro (arancione/ciano/magenta, 'IMU X/Y/Z'),
        disegnata nella stessa origine della prevista: se T5 e' giusto le due terne coincidono;
      - freccia della GRAVITA' (giallo) stimata dall'accelerometro (media mobile);
      - HUD in basso a destra con la vista 3D del frame camera e i numeri.
    Le frecce hanno dimensione fissa sullo schermo per restare visibili a ogni distanza."""
    _draw_legend(cv2, frame)
    R_tag = None if pose is None else np.asarray(pose["R"], dtype=np.float64)
    if pose is not None:
        _draw_image_axes(cv2, frame, pose, R_tag, T5, acc_grav, cam_mtx, dist, R_imu_gyro)
    _draw_hud(cv2, frame, R_tag, R_imu_gyro, dbg)      # HUD per ultimo: sempre sopra le frecce


def _draw_image_axes(cv2, frame, pose, R_tag, T5, acc_grav, cam_mtx, dist, R_imu_gyro):
    """Terne tag / IMU prevista / IMU gyro e gravita' proiettate sull'immagine."""
    p = np.asarray(pose["position"], dtype=np.float64)
    T1 = np.eye(4)            # tag -> camera (dal rilevamento AprilTag)
    T1[:3, :3] = R_tag
    T1[:3, 3] = p
    # TAG: terna piena, ~110 px sullo schermo
    _draw_axes_frame(cv2, frame, T1, cam_mtx, dist, 110.0, "Tag ", 5)
    # IMU previsto: T_cam_imu = T1 @ T5  (T5: imu -> centro_tag), ~85 px
    T_cam_imu = T1 @ np.asarray(T5, dtype=np.float64)
    o_imu = _draw_axes_frame(cv2, frame, T_cam_imu, cam_mtx, dist, 85.0, "prev ", 1)
    # IMU misurato (solo gyro): stessa origine, orientamento dal giroscopio
    if R_imu_gyro is not None:
        T_gyro = T_cam_imu.copy()
        T_gyro[:3, :3] = R_imu_gyro
        _draw_axes_frame(cv2, frame, T_gyro, cam_mtx, dist, 75.0, "IMU ", 3, colors=_IMU_BGR)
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
                cv2.arrowedLine(frame, o_imu, e_px, _GRAV_BGR, 3, cv2.LINE_AA, tipLength=0.25)
                _txt(cv2, frame, "g", (e_px[0] + 4, e_px[1] + 4), _GRAV_BGR, 0.6)


def _with_rot(T, R):
    T = np.array(T, dtype=float)
    T[:3, :3] = R
    return T


def _draw_calib_banner(cv2, frame, orient, now):
    """Banda in alto: avanzamento calibrazione o esito dell'ultima."""
    w = frame.shape[1]
    if orient["calib_until"] is not None:
        left = max(0.0, orient["calib_until"] - now)
        msg = (f"CALIBRAZIONE ASSI: ruota il tag su X, Y e Z ... {left:4.1f}s"
               f"  (pose {len(orient['calib_cam'])})")
        col = (0, 120, 200)
    elif orient["calib_res"] is not None:
        r = orient["calib_res"]
        if not r.get("ok"):
            msg, col = f"CALIB FALLITA: {r.get('motivo')}", (0, 0, 170)
        else:
            e = r.get("err_vs_current_deg", float("nan"))
            ok = e < 5 and r["excitation"] > 0.25
            msg = (f"CALIB: scarto da transforms.json {e:.1f} deg | RMS {r['rms_deg']:.1f} | "
                   f"lag {r['lag_s'] * 1000:+.0f} ms | " + ("ALLINEATO" if ok else "premi s per salvare"))
            col = (0, 140, 0) if ok else (0, 90, 200)
    else:
        return
    cv2.rectangle(frame, (0, 52), (w, 78), col, -1)
    cv2.putText(frame, msg[:95], (8, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)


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
    p.add_argument("--tag-size", type=float, default=0.065, help="lato del quadrato nero del tag (m)")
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
    p.add_argument("--no-debug-orient", action="store_true",
                   help="NON stampare a terminale il confronto orientamento tag vs IMU (RPY, delta, gravita')")
    p.add_argument("--calib-secs", type=float, default=15.0,
                   help="durata della calibrazione assi (tasto c): ruota il tag su TUTTI e 3 gli assi")
    p.add_argument("--auto-calib", type=float, default=0.0,
                   help="avvia la calibrazione assi automaticamente dopo N secondi (test non interattivi)")
    p.add_argument("--demo-mount", type=float, nargs=3, default=None, metavar=("RX", "RY", "RZ"),
                   help="solo --demo: simula IMU montata ruotata di questi gradi (xyz) rispetto al tag")
    p.add_argument("--debug-every", type=int, default=3,
                   help="stampa il debug orientamento ogni N frame camera con tag (1 = ogni frame; default 3)")
    p.add_argument("--smooth", type=float, default=0.5,
                   help="smoothing cursore 0..1 (0=nessuno, alto=piu' liscio ma piu' lag; default 0.5)")
    args = p.parse_args()
    args.slerp = min(max(args.slerp, 0.0), 1.0)
    args.smooth = min(max(args.smooth, 0.0), 0.99)
    args.debug_every = max(1, args.debug_every)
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
        R_mount = None if args.demo_mount is None else TF.euler_matrix(args.demo_mount)
        imu = SyntheticImu(truth, fusion.predict, R_mount=R_mount)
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

    def apply_r5_to_fusion():
        """Il gyro misura nel frame IMU, ma la fusione integra l'orientamento del TAG: va ruotato
        con R5 (IMU -> tag) di transforms.json. Prima la fusione usava SEMPRE l'identita', quindi
        l'interpolazione fra i frame camera era giusta solo se gli assi IMU == assi tag."""
        R5 = state["T5"][:3, :3]
        if np.linalg.det(R5) < 0:
            print("[transforms] ATTENZIONE: inverti_assi rende R5 uno SPECCHIO (det=-1). Per il gyro uso "
                  "la sola rotazione; un montaggio rigido va descritto con matrice_rotazione_3x3.", flush=True)
            R5 = TF.rotation_only(TF.load(tf_path))
        fusion.set_r_gyro_to_tag(R5)
        print("[transforms]   gyro -> tag (usata dalla fusione): " +
              " ".join("[" + " ".join(f"{v:+.2f}" for v in row) + "]" for row in R5), flush=True)
    apply_r5_to_fusion()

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
    # debug orientamento tag vs IMU (gyro-only)
    orient = {"seeded": False, "seed_bias_ready": False, "R_prev": None, "t_prev": None,
              "w_tag": None, "frames": 0,
              "calib_t0": None, "calib_until": None, "calib_cam": [], "calib_res": None}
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
        apply_r5_to_fusion()
        orient["seeded"] = False          # riallinea l'IMU gyro-only al tag con la T5 nuova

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
    def start_calib():
        orient.update(calib_t0=time.monotonic(), calib_cam=[], calib_res=None)
        orient["calib_until"] = orient["calib_t0"] + args.calib_secs
        print(f"[calib] AVVIATA per {args.calib_secs:.0f}s: ruota il tag (con l'IMU) avanti e indietro "
              f"attorno a TUTTI e 3 gli assi, tenendolo inquadrato.", flush=True)

    def finish_calib():
        t0 = orient["calib_t0"]
        orient["calib_until"] = None
        hist = fusion.gyro_history(t0 - 0.5)
        cam_s = orient["calib_cam"]
        res = CA.calibrate([h[0] for h in hist], [h[1] for h in hist],
                           [c[0] for c in cam_s], [c[1] for c in cam_s],
                           R5_current=state["T5"][:3, :3])
        orient["calib_res"] = res
        for ln in CA.report_lines(res):
            print(ln, flush=True)

    def save_calib():
        res = orient["calib_res"]
        if not res or not res.get("ok"):
            print("[calib] niente da salvare: premi 'c' e completa una calibrazione valida.", flush=True)
            return
        R, kind = CA.matrix_to_save(res)
        if args.demo:
            print(f"[calib] (--demo) NON salvo su file; matrice {kind}:\n{np.round(R, 3)}", flush=True)
        else:
            TF.save_rotation(tf_path, R)
            print(f"[calib] matrice {kind} SALVATA in {tf_path} (matrice_rotazione_3x3).", flush=True)
        state["T5"] = TF.t_centro_tag_imu(TF.load(tf_path), invert_cli) if not args.demo else \
            _with_rot(state["T5"], R)
        apply_r5_to_fusion()
        orient["seeded"] = False
        print("[calib] fusione aggiornata. Premi INVIO per rifissare lo zero col nuovo allineamento.", flush=True)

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
                # velocita' angolare del tag dalla camera (rad/s, frame tag) per il confronto col gyro
                R_now = np.asarray(pose["R"], dtype=float)
                if orient["R_prev"] is not None and t_cam - orient["t_prev"] > 1e-3 \
                        and t_cam - orient["t_prev"] < TAG_LOST_HOLD_S:
                    w = _log_so3(orient["R_prev"].T @ R_now) / (t_cam - orient["t_prev"])
                    orient["w_tag"] = w if orient["w_tag"] is None else 0.5 * orient["w_tag"] + 0.5 * w
                orient["R_prev"], orient["t_prev"] = R_now, t_cam
                if orient["calib_until"] is not None:            # calibrazione in corso
                    orient["calib_cam"].append((t_cam, R_now.copy()))
                # (ri)semina l'IMU gyro-only sul tag: al primo aggancio, quando il bias diventa
                # pronto, dopo INVIO o col tasto 'r'
                bias_ok = fusion.bias_ready
                if not orient["seeded"] or (bias_ok and not orient["seed_bias_ready"]):
                    fusion.seed_gyro_only(R_now @ state["T5"][:3, :3])
                    orient["seeded"], orient["seed_bias_ready"] = True, bias_ok
                    if fusion.gyro_count != orient.get("seed_count"):   # niente spam se l'IMU tace
                        orient["seed_count"] = fusion.gyro_count
                        print("[orient] IMU gyro-only riallineata al tag (R_tag @ R5).", flush=True)
                orient["frames"] += 1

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
                elif k == ord("r"):              # riallinea l'IMU gyro-only al tag (azzera la deriva)
                    orient["seeded"] = False
                elif k == ord("c"):
                    keys.put("calib")
                elif k == ord("s"):
                    keys.put("save_calib")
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
                elif key == "calib":
                    start_calib()
                elif key == "save_calib":
                    save_calib()

            if args.auto_calib and orient["calib_t0"] is None and orient["calib_res"] is None \
                    and now - start > args.auto_calib:
                start_calib()
            if orient["calib_until"] is not None and now >= orient["calib_until"]:
                finish_calib()

            # ---- muovi il cursore dall'orientamento FUSO (alta frequenza tra i frame camera) ----
            if mouse_enabled and active and mapper is not None:
                fp = fusion.fused_pose()
                if fp is not None:
                    res = mapper.map(_pose_to_T(fp[0], fp[1]) @ state["T5"])
                    if res is not None:
                        mouse.move(res[0], res[1])

            snap = fusion.snapshot(now)

            # ---- confronto orientamento TAG (camera) vs IMU (solo gyro) + gravita' ----
            dbg_pose = pose if pose is not None else (
                last_pose if (last_pose is not None and now - last_seen < TAG_LOST_HOLD_S) else None)
            # Senza campioni gyro gli assi IMU misurati resterebbero CONGELATI (non integrano nulla)
            # mentre il tag ruota: li nascondo, avviso, e forzo il riallineamento al tag cosi'
            # appena tornano i dati ripartono sovrapposti al tag.
            imu_live = snap["gyro_hz"] >= IMU_MIN_HZ
            if not imu_live:
                orient["seeded"] = False
                if now - start > 1.5 and now - orient.get("t_warn", -1e9) > 2.0:
                    orient["t_warn"] = now
                    print(f"[IMU] NESSUN DATO GYRO ({snap['gyro_hz']:.0f} Hz): assi IMU nascosti. "
                          f"Connetti l'Arduino dalla GUI Bluetooth.", flush=True)
            R_imu_gyro = (None if (not imu_live or snap.get("quaternion_gyro_only") is None)
                          else Q.matrix(snap["quaternion_gyro_only"]))
            orient_dbg = None
            if dbg_pose is not None:
                orient_dbg = orientation_debug(np.asarray(dbg_pose["R"], dtype=float), state["T5"][:3, :3],
                                               R_imu_gyro, snap.get("acc_grav"),
                                               orient["w_tag"], snap.get("gyro_imu"))
                if pose is not None and not args.no_debug_orient and orient["frames"] % args.debug_every == 0:
                    print_orientation_debug(orient_dbg)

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
                    draw_axes_overlay(cv2, frame, dbg_pose, state["T5"], snap.get("acc_grav"),
                                      overlay_mtx, overlay_dist, args.tag_size,
                                      R_imu_gyro=R_imu_gyro, dbg=orient_dbg)
                _draw_calib_banner(cv2, frame, orient, now)
                if not imu_live:
                    h, w = frame.shape[:2]
                    msg = f"IMU NON CONNESSA: gyro {snap['gyro_hz']:.0f} Hz - assi IMU nascosti"
                    cv2.rectangle(frame, (0, h // 2 - 22), (w, h // 2 + 12), (0, 0, 160), -1)
                    cv2.putText(frame, msg, (10, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                                (255, 255, 255), 2, cv2.LINE_AA)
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
