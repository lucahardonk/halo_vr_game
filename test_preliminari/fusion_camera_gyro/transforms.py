"""Trasformazioni geometriche del controller, raccolte in UN SOLO file JSON editabile a mano.

Un file solo (`transforms.json`) con tutte le trasformazioni, cosi' si tarano facilmente a mano:

- **tag_imu (T4)** — rotazione di ALLINEAMENTO ASSI dal giroscopio (IMU) al tag. E' il knob
  principale quando il cursore si muove sull'asse sbagliato o al contrario: ruota gli assi del
  giroscopio finche' coincidono con quelli del tag. Solo rotazione.

- **imu_centro_tag (T5)** — roto-traslazione dal frame IMU al CENTRO del tag (non il vertice):
  una rotazione fine aggiuntiva + l'offset fisico di montaggio in metri. Applicata al
  puntamento (inclina/sposta il "raggio" rispetto al tag).

- **zero** — il riferimento catturato con INVIO (quaternione + posizione). Viene SOVRASCRITTO
  a ogni INVIO; le altre trasformazioni, editate a mano, vengono conservate.

Convenzione angoli: GRADI, ordine xyz con R = Rz @ Ry @ Rx (si applica prima X, poi Y, poi Z).
Traslazioni in METRI. L'utente vede i NOMI (campi `_nome`/`_descrizione`); il codice usa i numeri.
"""
import json
import os

import numpy as np

DEFAULT = {
    "_nota": ("Angoli in GRADI (xyz, R = Rz@Ry@Rx), traslazioni in METRI. "
              "Modifica tag_imu/imu_centro_tag a mano; 'zero' e' sovrascritto a ogni INVIO. "
              "Le modifiche vengono rilette a ogni INVIO (non serve riavviare)."),
    "tag_imu": {
        "_nome": "T4 - Allineamento assi: giroscopio (IMU) -> tag",
        "_descrizione": ("Rotazione che porta gli assi del giroscopio a coincidere con quelli "
                         "del tag. Usa questo se il cursore si muove sull'asse sbagliato o al "
                         "contrario (es. ruoti attorno a un asse e il cursore va in un altro)."),
        "rotazione_gradi_xyz": [0.0, 0.0, 0.0],
    },
    "imu_centro_tag": {
        "_nome": "T5 - Da IMU al centro del tag (roto-traslazione)",
        "_descrizione": ("Posa dell'IMU rispetto al CENTRO del tag (non il vertice): rotazione "
                         "fine aggiuntiva applicata al puntamento + offset fisico di montaggio "
                         "in metri. Usa la rotazione per inclinare il raggio, la traslazione per "
                         "l'offset dell'IMU rispetto al centro del tag."),
        "rotazione_gradi_xyz": [0.0, 0.0, 0.0],
        "traslazione_m_xyz": [0.0, 0.0, 0.0],
    },
    "zero": {
        "_nome": "Zero (riferimento) - sovrascritto a ogni INVIO",
        "_descrizione": ("Orientamento e posizione di riferimento catturati con INVIO. Salvati "
                         "qui per registro/debug; le trasformazioni sopra NON vengono toccate."),
        "quaternione_wxyz": None,
        "posizione_m_xyz": None,
    },
}


# ----------------------------------------------------------------- matematica
def euler_matrix(deg_xyz):
    """Matrice di rotazione 3x3 da angoli in gradi (xyz), con R = Rz @ Ry @ Rx."""
    rx, ry, rz = (np.radians(float(a)) for a in deg_xyz)
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def homogeneous(deg_xyz, trans_xyz):
    """Matrice 4x4 (rotazione + traslazione) da gradi (xyz) e metri (xyz)."""
    T = np.eye(4)
    T[:3, :3] = euler_matrix(deg_xyz)
    T[:3, 3] = [float(v) for v in trans_xyz]
    return T


def r_gyro_to_tag(data):
    """T4: rotazione 3x3 giroscopio -> tag."""
    return euler_matrix(data["tag_imu"]["rotazione_gradi_xyz"])


def t_imu_centro_tag(data):
    """T5: roto-traslazione 4x4 IMU -> centro del tag."""
    d = data["imu_centro_tag"]
    return homogeneous(d["rotazione_gradi_xyz"], d["traslazione_m_xyz"])


# ----------------------------------------------------------------- IO file
def _merge(base, loaded):
    """Deep-merge di 'loaded' su una copia di 'base' (tiene i default per le chiavi mancanti)."""
    out = json.loads(json.dumps(base))
    if isinstance(loaded, dict):
        for k, v in loaded.items():
            if k in out and isinstance(out[k], dict) and isinstance(v, dict):
                out[k].update(v)
            else:
                out[k] = v
    return out


def default_path():
    """transforms.json accanto a questo modulo (indipendente dalla cwd)."""
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "transforms.json")


def load(path):
    """Carica le trasformazioni; crea il file con i default se manca. Ritorna sempre un dict completo."""
    if os.path.exists(path):
        with open(path, "r", encoding="utf-8") as f:
            data = _merge(DEFAULT, json.load(f))
    else:
        data = json.loads(json.dumps(DEFAULT))
        save(path, data)
    return data


def save(path, data):
    """Scrittura atomica (tmp + replace) per non corrompere il file in caso di interruzione."""
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    os.replace(tmp, path)


def save_zero(path, quaternion, position):
    """Sovrascrive SOLO lo 'zero' nel file, conservando le trasformazioni editate a mano."""
    data = load(path)
    data["zero"]["quaternione_wxyz"] = [float(v) for v in quaternion]
    data["zero"]["posizione_m_xyz"] = [float(v) for v in position]
    save(path, data)
    return data
