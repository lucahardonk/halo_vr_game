"""Roto-traslazione fra il CENTRO del tag e il centro dell'IMU, in un JSON editabile a mano.

transforms.json contiene UNA matrice omogenea 4x4 `T_tag_imu` (SE(3)):

    [ R(3x3)  t(3x1) ]      R: assi IMU -> assi tag   (colonne = assi IMU scritti nel frame tag)
    [ 0 0 0     1    ]      t: posizione dell'IMU rispetto al centro del tag, in metri

Default: identita' (R = I, t = 0,0,0): tag e IMU solidali, stessa origine e stessi assi.

La fusione usa R per portare il giroscopio nel frame del tag:  w_tag = R @ w_imu.
Se R e' sbagliata il gyro "spinge" l'orientamento nella direzione sbagliata tra un frame
camera e l'altro. A runtime i tasti x/y/z (e X/Y/Z) ruotano R di +/-90 gradi attorno a un
asse dell'IMU, `i` la rimette a identita', `s` salva qui. La traslazione t si edita a mano.
"""
import json
import os

import numpy as np

KEY = "T_tag_imu"

DEFAULT = {
    "_nota": ("Matrice omogenea 4x4 dal centro del TAG al centro dell'IMU. Blocco 3x3 = rotazione "
              "(assi IMU -> assi tag), ultima colonna = traslazione in METRI, ultima riga = 0 0 0 1. "
              "Riletta a ogni INVIO; sovrascritta dal tasto 's'."),
    KEY: [[1.0, 0.0, 0.0, 0.0],
          [0.0, 1.0, 0.0, 0.0],
          [0.0, 0.0, 1.0, 0.0],
          [0.0, 0.0, 0.0, 1.0]],
}


# ----------------------------------------------------------------- matematica
def nearest_rotation(mat):
    """Proietta una 3x3 qualsiasi sulla rotazione SO(3) piu' vicina (SVD, det forzato a +1).
    Cosi' nel JSON si puo' scrivere a mano una permutazione con segni senza preoccuparsi
    dell'ortonormalita' perfetta."""
    R = np.array(mat, dtype=float).reshape(3, 3)
    U, _, Vt = np.linalg.svd(R)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt)) or 1.0
    return U @ D @ Vt


def axis_rotation(axis, deg):
    """Rotazione 3x3 di `deg` gradi attorno all'asse 0=X, 1=Y, 2=Z."""
    a = np.radians(float(deg))
    c, s = np.cos(a), np.sin(a)
    if axis == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rotate_about_imu_axis(T, axis, deg):
    """Nuova T con la rotazione composta a DESTRA (R @ Rk): ruota attorno a un asse
    dell'IMU, cosi' 'x' significa sempre 'ruota la scheda attorno al suo X'."""
    T = np.array(T, dtype=float)
    T[:3, :3] = nearest_rotation(T[:3, :3] @ axis_rotation(axis, deg))
    T[:3, :3] = np.round(T[:3, :3], 9) + 0.0     # niente -0.0 per multipli di 90 deg
    return T


def sanitize(T):
    """Forza la forma SE(3): rotazione su SO(3), ultima riga [0,0,0,1]."""
    T = np.array(T, dtype=float).reshape(4, 4)
    out = np.eye(4)
    out[:3, :3] = nearest_rotation(T[:3, :3])
    out[:3, 3] = T[:3, 3]
    return out


def describe(T):
    """Righe leggibili: per ogni asse dell'IMU dice a quale asse del tag corrisponde."""
    R = np.asarray(T)[:3, :3]
    rows = []
    for k, name in enumerate("XYZ"):
        col = R[:, k]
        j = int(np.argmax(np.abs(col)))
        sign = "+" if col[j] >= 0 else "-"
        exact = "" if abs(abs(col[j]) - 1.0) < 1e-6 else " (circa)"
        rows.append(f"IMU {name} -> {sign}{'XYZ'[j]} tag{exact}")
    t = np.asarray(T)[:3, 3]
    rows.append(f"offset IMU dal centro tag: [{t[0]:+.3f} {t[1]:+.3f} {t[2]:+.3f}] m")
    return rows


def fmt_matrix(T):
    return "\n".join("  [" + " ".join(f"{v:+.3f}" for v in row) + "]" for row in np.asarray(T, float))


# ----------------------------------------------------------------- IO file
def default_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "transforms.json")


def load(path):
    """Ritorna la 4x4 (sanificata). Se il file manca lo crea con l'identita'."""
    if not os.path.exists(path):
        save(path, np.eye(4))
        return np.eye(4)
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    m = data.get(KEY)
    if m is None:
        raise ValueError(f"{path}: manca la chiave '{KEY}' (matrice 4x4)")
    return sanitize(m)


def save(path, T):
    """Scrive la 4x4 (scrittura atomica)."""
    T = sanitize(T)
    data = dict(DEFAULT)
    data[KEY] = [[round(float(v), 6) + 0.0 for v in row] for row in T]
    rows = ",\n".join("    [" + ", ".join(f"{v:.6f}" for v in row) + "]" for row in data[KEY])
    text = ('{\n  "_nota": ' + json.dumps(data["_nota"], ensure_ascii=False) + ',\n'
            f'  "{KEY}": [\n{rows}\n  ]\n}}\n')
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(text)
    os.replace(tmp, path)
    return T
