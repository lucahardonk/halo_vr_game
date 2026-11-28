#!/usr/bin/env python3
"""Test senza hardware (solo numpy):  python3 test_fusion.py"""
import json
import math
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import quaternion as Q                # noqa: E402
import transforms as TF               # noqa: E402
from fusion import GyroCameraFusion   # noqa: E402
import mouse_pointer as MP            # noqa: E402


def _assert(cond, msg):
    if not cond:
        raise AssertionError(msg)


def _euler_R(rx, ry, rz):
    return TF.axis_rotation(2, rz) @ TF.axis_rotation(1, ry) @ TF.axis_rotation(0, rx)


def test_quaternion_basics():
    q = Q.quat_from_rotvec([0.3, -0.2, 0.5])
    q2 = Q.quat_from_matrix(Q.matrix(q))
    _assert(np.allclose(q, q2) or np.allclose(q, -q2), "roundtrip matrice/quaternione")
    mid = Q.slerp([1, 0, 0, 0], Q.quat_from_rotvec([0, 0, math.pi / 2]), 0.5)
    _assert(abs(Q.euler_deg(mid)[2] - 45) < 1e-6, "slerp a meta' = 45 gradi")


def _run_fusion(R_mount, R_used, secs=2.0, rate=200.0, w_tag=(0.6, -0.4, 0.9)):
    """Simula un tag che ruota con velocita' w_tag (frame tag). L'IMU montata con R_mount misura
    w_imu = R_mount^T w_tag. La fusione usa R_used. Ritorna l'errore (gradi) del SOLO gyro
    rispetto alla verita' dopo `secs` senza correzioni camera (una sola posa iniziale)."""
    f = GyroCameraFusion(slerp_gain=0.15, clock=lambda: 0.0)
    f.set_r_imu_tag(R_used)
    f.bias_ready = True
    q_true = np.array([1.0, 0, 0, 0])
    f.correct(q_true, [0, 0, 0.5], now=0.0)
    w_tag = np.asarray(w_tag, float)
    w_imu = R_mount.T @ w_tag
    dt = 1.0 / rate
    t = 0.0
    f.predict(w_imu, now=t)
    n = int(secs * rate)
    for _ in range(n):
        t += dt
        q_true = Q.unit(Q.multiply(q_true, Q.quat_from_rotvec(w_tag * dt)))
        f.predict(w_imu, now=t)
    return f.gyro_vs_tag_deg(q_true)


def test_fusion_uses_R_imu_tag():
    R_mount = _euler_R(90, 0, 180)               # IMU montata ruotata rispetto al tag
    err_ok = _run_fusion(R_mount, R_mount)
    err_bad = _run_fusion(R_mount, np.eye(3))
    _assert(err_ok < 0.5, f"con la R giusta il gyro segue il tag (err {err_ok:.2f} deg)")
    _assert(err_bad > 30, f"con R identita' su montaggio ruotato l'errore e' grande (err {err_bad:.1f} deg)")


def test_rotate_keys_reach_mount():
    """Dalle identita', con rotazioni di 90 gradi attorno agli assi IMU si raggiunge il montaggio."""
    T = np.eye(4)
    T = TF.rotate_about_imu_axis(T, 0, 90)       # tasto x
    T = TF.rotate_about_imu_axis(T, 2, 90)       # tasto z
    T = TF.rotate_about_imu_axis(T, 2, 90)       # tasto z
    R_target = TF.axis_rotation(0, 90) @ TF.axis_rotation(2, 180)
    _assert(np.allclose(T[:3, :3], R_target, atol=1e-9), "composizione x, z, z")
    _assert(abs(np.linalg.det(T[:3, :3]) - 1) < 1e-9, "resta una rotazione")
    err = _run_fusion(R_target, T[:3, :3])
    _assert(err < 0.5, f"la fusione con la R raggiunta dai tasti segue il tag ({err:.2f} deg)")
    desc = TF.describe(T)
    _assert(desc[0].startswith("IMU X -> -X tag"), desc)


def test_transforms_file():
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "transforms.json")
        T = TF.load(path)                         # crea il file
        _assert(np.allclose(T, np.eye(4)), "default identita'")
        with open(path) as f:
            data = json.load(f)
        _assert(data[TF.KEY][3] == [0.0, 0.0, 0.0, 1.0], "ultima riga 0 0 0 1")
        T2 = TF.rotate_about_imu_axis(T, 1, -90)
        T2[:3, 3] = [0.01, -0.02, 0.003]
        TF.save(path, T2)
        T3 = TF.load(path)
        _assert(np.allclose(T2, T3, atol=1e-6), "save/load conserva rotazione e traslazione")
        # matrice scritta a mano "sporca": viene proiettata su SO(3)
        with open(path, "w") as f:
            json.dump({TF.KEY: [[0, 1.02, 0, 0], [-0.98, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]}, f)
        T4 = TF.load(path)
        _assert(abs(np.linalg.det(T4[:3, :3]) - 1) < 1e-9, "sanificazione SO(3)")


def test_gravity_direction():
    f = GyroCameraFusion(clock=lambda: 0.0)
    for i in range(300):                          # accelerometro a riposo: +9.81 sull'asse "su"
        f.predict([0, 0, 0], now=i * 0.01, values=(0, 0.0, -9.81, 0.0, 0, 0, 0, 0, 0, 0))
    g = f.gravity_imu()
    _assert(np.allclose(g, [0, 1, 0], atol=1e-3), f"gravita' verso il basso: {g}")


def test_zero_and_mapper():
    f = GyroCameraFusion(clock=lambda: 0.0)
    q0 = Q.quat_from_rotvec([0.1, 0.2, 0.3])
    f.correct(q0, [0.1, 0.2, 0.5], now=0.0)
    _assert(f.set_zero(), "zero con posa")
    s = f.snapshot(0.0)
    _assert(max(abs(v) for v in s["rpy_rel"]) < 1e-9, "RPY relativo nullo allo zero")
    m = MP.ScreenMapper(0.5, 0.30, True, False, 0.0, 1920, 1080)
    T1 = np.eye(4); T1[:3, 3] = [0, 0, 0.5]
    m.calibrate(T1)
    px = m.map(T1)
    _assert(px[:2] == (960, 540), "tag allo zero -> centro schermo")
    T1b = T1.copy(); T1b[:3, :3] = TF.axis_rotation(1, 10)   # ruota attorno a Y: si sposta in x
    px2 = m.map(T1b)
    _assert(px2[1] == 540 and px2[0] != 960, "yaw sposta solo x")


def main():
    tests = [v for k, v in globals().items() if k.startswith("test_") and callable(v)]
    failed = 0
    for t in tests:
        try:
            t()
            print(f"  ok   {t.__name__}")
        except Exception as exc:
            failed += 1
            print(f"  FAIL {t.__name__}: {exc}")
    print(f"{len(tests) - failed}/{len(tests)} test passati")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
