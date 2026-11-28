"""Calibrazione automatica degli assi IMU -> tag (e del ritardo camera vs gyro).

Idea: IMU e tag sono RIGIDAMENTE solidali, quindi ruotano della stessa rotazione, solo
espressa in due terne diverse. Se nello stesso intervallo di tempo
  - la camera vede il tag ruotare di  a_k  (vettore rotazione, frame TAG)
  - il gyro integrato misura          b_k  (vettore rotazione, frame IMU)
allora  a_k = R5 @ b_k  con R5 = rotazione IMU -> tag (quella di transforms.json).
R5 si ricava ai minimi quadrati con Kabsch/SVD su molte coppie (a_k, b_k).

Il ritardo fra camera e gyro (latenza Kinect/USB vs BLE) si stima PRIMA, confrontando le
VELOCITA' ANGOLARI IN MODULO: |w| non dipende dalla terna, quindi non serve conoscere R5.

Funzioni pure (niente thread, niente OpenCV): testabili con dati sintetici.
"""
import math

import numpy as np

import quaternion as Q


# ----------------------------------------------------------------- SO(3)
def log_so3(R):
    """Vettore rotazione (asse*angolo, rad) da matrice di rotazione."""
    c = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    ang = math.acos(c)
    if ang < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s = math.sin(ang)
    if abs(s) < 1e-6:
        return w * 0.5
    return w * (ang / (2.0 * s))


def rot_angle_deg(R):
    c = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    return math.degrees(math.acos(c))


def kabsch(A, B):
    """R (det +1) che minimizza sum ||a_k - R b_k||^2. A, B: (N,3)."""
    H = np.asarray(B, float).T @ np.asarray(A, float)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T)) or 1.0])
    return Vt.T @ D @ U.T


def nearest_signed_permutation(R):
    """Matrice di permutazione con segni (det +1) piu' vicina a R: il montaggio 'nominale'."""
    import itertools
    best, best_err = None, 1e9
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1.0, -1.0), repeat=3):
            P = np.zeros((3, 3))
            for r, (c, s) in enumerate(zip(perm, signs)):
                P[r, c] = s
            if np.linalg.det(P) < 0:
                continue
            err = rot_angle_deg(P.T @ R)
            if err < best_err:
                best, best_err = P, err
    return best, best_err


def describe_matrix(R, tol=0.5):
    """Righe leggibili 'tag X = +IMU Y' per una matrice IMU->tag (righe = assi tag)."""
    out = []
    for r, tag_ax in enumerate("XYZ"):
        c = int(np.argmax(np.abs(R[r])))
        v = R[r, c]
        if abs(v) >= tol:
            out.append(f"tag {tag_ax} = {'+' if v > 0 else '-'}IMU {'XYZ'[c]}")
        else:
            out.append(f"tag {tag_ax} = combinazione {np.round(R[r], 2).tolist()}")
    return out


# ----------------------------------------------------------------- gyro
class GyroTrack:
    """Orientamento cumulativo del gyro (frame IMU) precalcolato, per ottenere in O(log N)
    la rotazione relativa fra due istanti qualsiasi (serve alla ricerca del ritardo)."""

    def __init__(self, t, w):
        self.t = np.asarray(t, float)
        self.w = np.asarray(w, float).reshape(-1, 3)
        Rs = [np.eye(3)]
        for i in range(len(self.t) - 1):
            dt = self.t[i + 1] - self.t[i]
            Rs.append(Rs[-1] @ Q.matrix(Q.quat_from_rotvec(self.w[i] * dt)))
        self.R = np.array(Rs)

    def at(self, tau):
        i = int(np.clip(np.searchsorted(self.t, tau, side="right") - 1, 0, len(self.t) - 1))
        return self.R[i] @ Q.matrix(Q.quat_from_rotvec(self.w[i] * (tau - self.t[i])))

    def rel(self, t0, t1):
        """Vettore rotazione (frame IMU) fra t0 e t1."""
        return log_so3(self.at(t0).T @ self.at(t1))


def _pairs(track, cam_t, cam_R, lag, frames, min_deg):
    A, B = [], []
    for k in range(len(cam_t) - frames):
        t0, t1 = cam_t[k], cam_t[k + frames]
        if t1 - t0 > 0.5:                      # buco nel tracking
            continue
        a = log_so3(cam_R[k].T @ cam_R[k + frames])          # frame TAG
        if math.degrees(np.linalg.norm(a)) < min_deg:
            continue
        g0, g1 = t0 - lag, t1 - lag
        if g0 < track.t[0] or g1 > track.t[-1]:
            continue
        A.append(a)
        B.append(track.rel(g0, g1))                          # frame IMU
    return np.array(A).reshape(-1, 3), np.array(B).reshape(-1, 3)


def _fit(A, B):
    """Kabsch + qualita' normalizzata (1 = coppie perfettamente coerenti)."""
    R = kabsch(A, B)
    RB = B @ R.T
    q = float(np.sum(A * RB) / max(1e-12, math.sqrt(np.sum(A * A) * np.sum(RB * RB))))
    return R, q


# ----------------------------------------------------------------- calibrazione
def calibrate(gyro_t, gyro_w, cam_t, cam_R, R5_current=None, frames=3, min_deg=2.0,
              max_lag=0.2, lag_step=0.005):
    """Stima R5 (IMU -> tag) e il ritardo camera/gyro.

    gyro_t (N,), gyro_w (N,3) rad/s frame IMU (bias tolto); cam_t (M,), cam_R lista di 3x3
    tag->camera. Il ritardo e' quello che rende piu' coerenti le coppie (a_k, R b_k).
    Ritorna un dict con R_est, permutazione nominale, errori, ecc. oppure {'ok': False, ...}."""
    gyro_t = np.asarray(gyro_t, float)
    gyro_w = np.asarray(gyro_w, float).reshape(-1, 3)
    cam_t = np.asarray(cam_t, float)
    cam_R = [np.asarray(R, float) for R in cam_R]
    if len(gyro_t) < 50:
        return {"ok": False, "motivo": f"troppi pochi campioni gyro ({len(gyro_t)}): IMU connessa?"}
    if len(cam_t) < 20:
        return {"ok": False, "motivo": f"troppe poche pose del tag ({len(cam_t)}): tieni il tag inquadrato"}
    track = GyroTrack(gyro_t, gyro_w)

    best = None
    for lag in np.arange(-max_lag, max_lag + 1e-9, lag_step):
        A, B = _pairs(track, cam_t, cam_R, float(lag), frames, min_deg)
        if len(A) < 15:
            continue
        R, q = _fit(A, B)
        if best is None or q > best[2]:
            best = (float(lag), R, q, A, B)
    if best is None:
        n = len(_pairs(track, cam_t, cam_R, 0.0, frames, min_deg)[0])
        return {"ok": False, "motivo": f"poche rotazioni utili ({n}): ruota di piu' il tag"}
    lag, R_est, quality, A, B = best
    RB = B @ R_est.T
    res = A - RB
    rms_deg = math.degrees(float(np.sqrt(np.mean(np.sum(res ** 2, axis=1)))))
    mean_deg = math.degrees(float(np.mean(np.linalg.norm(A, axis=1))))
    # eccitazione: servono rotazioni attorno a TUTTI gli assi, altrimenti R e' mal definita
    sv = np.linalg.svd(B, compute_uv=False)
    excit = float(sv[-1] / sv[0]) if sv[0] > 0 else 0.0
    # scala per proiezione (non distorta dal rumore della camera): ~1 se il gyro e' in rad/s giusti
    scale = float(np.sum(A * RB) / max(1e-12, np.sum(RB * RB)))
    P, p_err = nearest_signed_permutation(R_est)
    out = {
        "ok": True, "R_est": R_est, "R_perm": P, "perm_err_deg": p_err,
        "lag_s": lag, "corr": quality, "rms_deg": rms_deg, "mean_rot_deg": mean_deg,
        "n_pairs": len(A), "excitation": excit, "scale": scale,
        "lag_at_limit": abs(lag) >= max_lag - 1e-9,
    }
    if R5_current is not None:
        R5c = np.asarray(R5_current, float)
        out["err_vs_current_deg"] = rot_angle_deg(R5c.T @ R_est)
        if np.linalg.det(R5c) < 0:
            out["current_is_mirror"] = True
    return out


def report_lines(r):
    """Righe di testo (italiano) per il terminale."""
    if not r.get("ok"):
        return [f"[calib] FALLITA: {r.get('motivo')}"]
    L = ["[calib] ===== RISULTATO CALIBRAZIONE ASSI IMU -> TAG ====="]
    L.append(f"[calib] coppie usate={r['n_pairs']}  rotaz. media/finestra={r['mean_rot_deg']:.1f} deg  "
             f"residuo RMS={r['rms_deg']:.2f} deg")
    L.append(f"[calib] ritardo camera vs gyro = {r['lag_s'] * 1000:+.0f} ms (+ = la camera arriva dopo il gyro)"
             + ("  [AL LIMITE della ricerca: dato poco affidabile]" if r.get("lag_at_limit") else ""))
    L.append(f"[calib] coerenza coppie cam/gyro = {r['corr']:.3f} (1 = perfetta; < 0.9 = dati rumorosi o assi incoerenti)")
    L.append(f"[calib] scala |cam|/|gyro| = {r['scale']:.3f} (atteso ~1.00; diverso = unita' gyro sbagliate)")
    ex = r["excitation"]
    L.append(f"[calib] eccitazione 3 assi = {ex:.2f} "
             + ("(OK)" if ex > 0.25 else "(BASSA: ruota attorno a TUTTI e 3 gli assi e ripeti)"))
    np.set_printoptions(precision=3, suppress=True)
    L.append("[calib] matrice stimata (righe = assi TAG, colonne = assi IMU):")
    for row in r["R_est"]:
        L.append(f"[calib]    [{row[0]:+.3f} {row[1]:+.3f} {row[2]:+.3f}]")
    L.append(f"[calib] montaggio nominale piu' vicino (scarto {r['perm_err_deg']:.1f} deg):")
    for row, txt in zip(r["R_perm"], describe_matrix(r["R_perm"])):
        L.append(f"[calib]    [{row[0]:+.0f} {row[1]:+.0f} {row[2]:+.0f}]   {txt}")
    if "err_vs_current_deg" in r:
        e = r["err_vs_current_deg"]
        verdict = ("ALLINEATO" if e < 5 else "QUASI (piccolo disallineamento)" if e < 15
                   else "NON ALLINEATO")
        L.append(f"[calib] differenza da transforms.json attuale = {e:.1f} deg -> {verdict}")
        if r.get("current_is_mirror"):
            L.append("[calib] ATTENZIONE: transforms.json usa inverti_assi (specchio, det=-1): un montaggio "
                     "rigido e' sempre una ROTAZIONE, usa la matrice invece degli specchi.")
    L.append("[calib] premi 's' per SALVARE la matrice in transforms.json (matrice_rotazione_3x3).")
    return L


def matrix_to_save(r, snap_deg=8.0):
    """Matrice da salvare: la permutazione nominale se vicina (meno rumore), altrimenti la stima."""
    if r["perm_err_deg"] <= snap_deg:
        return r["R_perm"], "nominale (permutazione con segni)"
    return r["R_est"], "stimata (montaggio non a 90 gradi)"
