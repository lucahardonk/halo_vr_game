"""Trasformazioni geometriche del controller in UN SOLO file JSON editabile a mano.

`transforms.json` contiene UNA sola trasformazione da tarare a mano:

- **centro_tag_imu** — roto-traslazione dal CENTRO del tag all'IMU: la rotazione orienta
  gli assi dell'IMU su quelli del tag, la traslazione (metri) e' l'offset fisico di
  montaggio dell'IMU rispetto al centro del tag. La rotazione si puo' definire in DUE modi
  alternativi:
    1. `rotazione_gradi_xyz` — angoli di Eulero in gradi (default);
    2. `matrice_rotazione_3x3` — matrice di rotazione SO(3) diretta: se presente (non null)
       SOSTITUISCE gli angoli. Serve per allineare l'IMU al tag quando l'orientamento di
       montaggio e' arbitrario (anche scambio di assi, non solo inversione di segno). Viene
       proiettata sulla SO(3) piu' vicina (SVD, det forzato a +1), quindi basta scrivere una
       matrice di permutazione con segni; non serve che sia perfettamente ortonormale.
  Il campo `inverti_assi_xyz` e' solo una prova rapida di SEGNO (specchio, non rotazione):
  inverte singolarmente gli assi X, Y, Z (equivalente permanente dei flag --invert-x/-y/-z).
  Per allineare/scambiare davvero gli assi usa la matrice SO(3), non lo specchio.

- **zero** — il riferimento catturato con INVIO (quaternione + posizione). Viene SOVRASCRITTO
  a ogni INVIO in automatico: NON va editato a mano. La trasformazione sopra viene conservata.

Convenzione angoli: GRADI, ordine xyz con R = Rz @ Ry @ Rx (si applica prima X, poi Y, poi Z).
Traslazioni in METRI. L'inversione di un asse e' un ribaltamento di segno (specchio): per
invertire X metti `inverti_assi_xyz: [true, false, false]`, per Y `[false, true, false]`,
per Z `[false, false, true]` (combinabili).
"""
import json
import os

import numpy as np

DEFAULT = {
    "_nota": ("Angoli in GRADI (xyz, R = Rz@Ry@Rx), traslazioni in METRI. "
              "Modifica SOLO 'centro_tag_imu' a mano; 'zero' e' sovrascritto a ogni INVIO. "
              "Le modifiche vengono rilette a ogni INVIO (non serve riavviare)."),
    "centro_tag_imu": {
        "_nome": "Dal centro del tag all'IMU (roto-traslazione)",
        "_descrizione": ("Posa dell'IMU rispetto al CENTRO del tag (non il vertice): rotazione "
                         "per orientare/inclinare il raggio + offset fisico di montaggio in metri. "
                         "Per invertire la direzione di un asse usa 'inverti_assi_xyz'."),
        "rotazione_gradi_xyz": [0.0, 0.0, 0.0],
        "_matrice": ("Opzionale: matrice di rotazione 3x3 (SO(3)) dagli assi dell'IMU agli assi "
                     "del tag. Se presente (non null) SOSTITUISCE 'rotazione_gradi_xyz'. Viene "
                     "ri-ortonormalizzata (SVD) e forzata a determinante +1, quindi puoi anche "
                     "scrivere una semplice matrice di permutazione con segni per allineare/scambiare "
                     "gli assi. Righe = asse del tag, colonne = asse dell'IMU."),
        "matrice_rotazione_3x3": None,
        "_matrice4x4": ("Opzionale: roto-traslazione completa SE(3) come matrice 4x4 (omogenea). "
                        "Se presente (non null) ha la PRECEDENZA su tutto: la parte 3x3 (rotazione) "
                        "e' proiettata su SO(3), l'ultima colonna [:3,3] e' la traslazione in metri, "
                        "l'ultima riga deve essere [0,0,0,1]. Per ora l'origine resta a 0,0,0."),
        "matrice_rototrasl_4x4": None,
        "traslazione_m_xyz": [0.0, 0.0, 0.0],
        "_inverti": "true/false per invertire (specchiare) l'asse: [X, Y, Z] (solo prova rapida di segno)",
        "inverti_assi_xyz": [False, False, False],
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


def _flip_matrix(invert_xyz):
    """Matrice 3x3 diagonale di specchio: -1 sugli assi da invertire, +1 sugli altri."""
    s = [-1.0 if bool(v) else 1.0 for v in invert_xyz]
    return np.diag(s)


def nearest_rotation(mat):
    """Proietta una 3x3 qualsiasi sulla rotazione SO(3) piu' vicina (SVD/Procrustes).

    Ri-ortonormalizza e forza il determinante a +1: cosi' si puo' scrivere a mano una
    matrice di permutazione con segni (per scambiare/allineare gli assi) senza doverla
    rendere perfettamente ortonormale."""
    R = np.array(mat, dtype=float).reshape(3, 3)
    U, _, Vt = np.linalg.svd(R)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt)) or 1.0
    return U @ D @ Vt


def rotation_from(data_centro):
    """Rotazione 3x3 dal blocco 'centro_tag_imu': usa 'matrice_rotazione_3x3' se presente
    (ri-ortonormalizzata su SO(3)), altrimenti 'rotazione_gradi_xyz' (Euler)."""
    m = data_centro.get("matrice_rotazione_3x3")
    if m is None:
        return euler_matrix(data_centro["rotazione_gradi_xyz"])
    return nearest_rotation(m)


def t_centro_tag_imu(data, invert_cli=(False, False, False)):
    """Roto-traslazione 4x4 dal centro del tag all'IMU.

    Compone: specchio assi (dal JSON `inverti_assi_xyz`, combinato con i flag CLI
    `invert_cli`) @ rotazione euleriana, piu' la traslazione di montaggio (m).
    L'inversione CLI e quella del JSON si combinano in XOR (entrambe attive = nessuna
    inversione), cosi' i flag servono per provare e il JSON per fissare la scelta."""
    d = data["centro_tag_imu"]
    json_inv = d.get("inverti_assi_xyz", [False, False, False])
    invert = [bool(a) ^ bool(b) for a, b in zip(json_inv, invert_cli)]
    m4 = d.get("matrice_rototrasl_4x4")
    if m4 is not None:                       # SE(3) completa: ha la precedenza su tutto
        M = np.array(m4, dtype=float).reshape(4, 4)
        R = nearest_rotation(M[:3, :3])
        trans = M[:3, 3]
    else:
        R = rotation_from(d)
        trans = [float(v) for v in d["traslazione_m_xyz"]]
    T = np.eye(4)
    T[:3, :3] = _flip_matrix(invert) @ R
    T[:3, 3] = [float(v) for v in trans]
    return T


def rotation_only(data):
    """Sola rotazione SO(3) di centro_tag_imu (senza specchi inverti_assi): IMU -> tag."""
    d = data["centro_tag_imu"]
    m4 = d.get("matrice_rototrasl_4x4")
    if m4 is not None:
        return nearest_rotation(np.array(m4, dtype=float).reshape(4, 4)[:3, :3])
    return rotation_from(d)


def save_rotation(path, R):
    """Salva R (IMU -> tag) come matrice_rotazione_3x3, azzerando specchi e 4x4 che la
    sovrascriverebbero. Traslazione e zero restano invariati."""
    data = load(path)
    d = data["centro_tag_imu"]
    d["matrice_rotazione_3x3"] = [[round(float(v), 6) for v in row] for row in np.asarray(R, float)]
    d["inverti_assi_xyz"] = [False, False, False]
    m4 = d.get("matrice_rototrasl_4x4")
    if m4 is not None:                       # tieni la traslazione della 4x4 nel campo dedicato
        d["traslazione_m_xyz"] = [float(v) for v in np.array(m4, float).reshape(4, 4)[:3, 3]]
        d["matrice_rototrasl_4x4"] = None
    save(path, data)
    return data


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
