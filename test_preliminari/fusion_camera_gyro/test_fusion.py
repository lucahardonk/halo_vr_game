#!/usr/bin/env python3
"""Test della matematica di fusione, eseguibili SENZA hardware (solo numpy).

    python3 test_fusion.py          # dentro test_preliminari/fusion_camera_gyro/

Verifica: round-trip quaternione<->matrice, slerp (estremi + punto medio), che predict()
integri davvero il gyro tra i frame camera, e che set_zero()/snapshot() diano orientamento
e posizione RELATIVI corretti. Non tocca Kinect ne' BLE.
"""
import math
import sys

import numpy as np

import quaternion as Q
from fusion import GyroCameraFusion


def _assert(cond, msg):
    if not cond:
        raise AssertionError(msg)


def _from_euler(roll, pitch, yaw):
    r, p, y = roll / 2, pitch / 2, yaw / 2
    cr, cp, cy = math.cos(r), math.cos(p), math.cos(y)
    sr, sp, sy = math.sin(r), math.sin(p), math.sin(y)
    return Q.unit(np.array([cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
                            cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy]))


def _quat_close(a, b, tol=1e-9):
    a, b = Q.unit(a), Q.unit(b)
    return min(np.linalg.norm(a - b), np.linalg.norm(a + b)) < tol   # q e -q = stesso orient.


def test_matrix_roundtrip():
    for rpy in [(0, 0, 0), (0.3, -0.2, 1.0), (-1.2, 0.9, -2.5), (math.pi/2, 0, 0)]:
        q = _from_euler(*rpy)
        q2 = Q.quat_from_matrix(Q.matrix(q))
        _assert(_quat_close(q, q2, 1e-8), f"roundtrip matrice fallito per {rpy}")
    print("ok  quaternione <-> matrice (round-trip)")


def test_rotvec_and_multiply():
    # ruotare di +90 deg attorno a Z due volte = +180 deg
    dq = Q.quat_from_rotvec([0, 0, math.pi / 2])
    q = Q.unit(Q.multiply(dq, dq))
    _assert(_quat_close(q, [0, 0, 0, 1]), "due rotazioni da 90 attorno a Z != 180")
    print("ok  quat_from_rotvec + multiply")


def test_slerp_endpoints_and_mid():
    q0 = _from_euler(0, 0, 0)
    q1 = _from_euler(0, 0, math.pi / 2)
    _assert(_quat_close(Q.slerp(q0, q1, 0.0), q0), "slerp(t=0) != q0")
    _assert(_quat_close(Q.slerp(q0, q1, 1.0), q1), "slerp(t=1) != q1")
    mid = Q.slerp(q0, q1, 0.5)
    _assert(_quat_close(mid, _from_euler(0, 0, math.pi / 4), 1e-6), "slerp(t=0.5) != 45 deg")
    print("ok  slerp (estremi + punto medio)")


def test_predict_integrates_gyro():
    """Senza correzioni camera, integrando 2 rad/s attorno a Z per 1 s -> ~2 rad di yaw."""
    f = GyroCameraFusion(slerp_gain=0.2)
    f.bias_ready = True          # salta la stima del bias per il test
    f.q = np.array([1.0, 0.0, 0.0, 0.0])   # parti dall'identita' (come dopo il 1o frame camera)
    rate = 2.0                   # rad/s attorno a Z
    t = 0.0
    f.predict([0, 0, rate], now=t)          # primo campione: fissa solo t_gyro
    dt = 1.0 / 200
    for _ in range(200):
        t += dt
        f.predict([0, 0, rate], now=t)
    yaw = math.radians(Q.euler_deg(f.q)[2])
    _assert(abs(yaw - rate * 1.0) < 1e-2, f"integrazione gyro: yaw={yaw:.4f}, atteso ~2.0")
    print(f"ok  predict integra il gyro (yaw={yaw:.3f} rad dopo 1 s a 2 rad/s)")


def test_zero_relative_output():
    """set_zero() cattura il riferimento: subito dopo RPY relativo ~0; poi ruota di noto."""
    f = GyroCameraFusion(slerp_gain=1.0)   # slerp=1 -> q segue esattamente la camera
    q_ref = _from_euler(0.1, -0.2, 0.3)
    p_ref = np.array([0.5, -0.1, 0.8])
    f.correct(q_ref, p_ref, now=0.0)
    _assert(f.set_zero(), "set_zero deve riuscire dopo una posa camera")
    snap = f.snapshot(now=0.0)
    r, p, y = snap["rpy_rel"]
    _assert(max(abs(r), abs(p), abs(y)) < 1e-6, "RPY relativo non nullo subito dopo lo zero")
    _assert(max(abs(c) for c in snap["position_rel"]) < 1e-9, "posizione relativa non nulla allo zero")

    # ruota di +30 deg in yaw rispetto al riferimento, trasla di 10 cm lungo X mondo
    q_new = Q.unit(Q.multiply(q_ref, _from_euler(0, 0, math.radians(30))))
    f.correct(q_new, p_ref + np.array([0.1, 0.0, 0.0]), now=0.1)
    snap = f.snapshot(now=0.1)
    _assert(abs(snap["rpy_rel"][2] - 30.0) < 1e-3, f"yaw relativo {snap['rpy_rel'][2]:.3f} != 30")
    _assert(snap["position_rel"] is not None, "manca la posizione relativa")
    print("ok  set_zero + snapshot (orientamento e posizione relativi allo zero)")


def test_stale_gap_resets():
    """Un vuoto > STALE non deve integrare attraverso il buco (niente salto di orientamento)."""
    f = GyroCameraFusion()
    f.bias_ready = True
    f.q = np.array([1.0, 0.0, 0.0, 0.0])
    f.predict([0, 0, 5.0], now=0.0)
    f.predict([0, 0, 5.0], now=0.0 + f.STALE + 1.0)   # buco enorme
    yaw = abs(Q.euler_deg(f.q)[2])
    _assert(yaw < 1e-6, f"ha integrato attraverso un vuoto stale (yaw={yaw})")
    print("ok  vuoto temporale > STALE non viene integrato")


def test_fused_pose():
    """fused_pose() ritorna None senza posa, poi (q, p_cam) coerenti con l'ultima correzione."""
    f = GyroCameraFusion(slerp_gain=1.0)
    _assert(f.fused_pose() is None, "fused_pose deve essere None prima di una posa")
    q = _from_euler(0.1, 0.2, -0.3)
    p = np.array([0.2, -0.1, 0.7])
    f.correct(q, p, now=0.0)
    fp = f.fused_pose()
    _assert(fp is not None, "fused_pose None dopo una correzione camera")
    _assert(_quat_close(fp[0], q), "fused_pose q diverso dalla posa camera (slerp=1)")
    _assert(np.allclose(fp[1], p), "fused_pose p_cam diverso dalla posizione camera")
    print("ok  fused_pose (None senza posa, poi q/p_cam corretti)")


def test_screen_mapper():
    """ScreenMapper: calibrazione centra il cursore; posa identica resta al centro; una
    rotazione sposta il cursore su un lato. Verifica la catena T1/T2/T3 del controllo mouse."""
    import mouse_pointer as MP
    W, H = 1920, 1080
    m = MP.ScreenMapper(calib_dist=0.5, reach=0.30, mirror=True, invert_y=False,
                        smooth=0.0, screen_w=W, screen_h=H)
    T1 = np.eye(4); T1[2, 3] = 0.6              # tag frontale a 0.6 m (R=I)
    cx, cy = m.calibrate(T1)
    _assert(abs(cx - W // 2) <= 1 and abs(cy - H // 2) <= 1, "calibrazione non centrata")
    res = m.map(T1.copy())
    _assert(res is not None and abs(res[0] - W // 2) <= 2 and abs(res[1] - H // 2) <= 2,
            "posa identica alla calibrazione non resta al centro")
    a = math.radians(10)                         # ruota il tag di 10 deg attorno a Y
    Ry = np.eye(4); Ry[2, 3] = 0.6
    Ry[0, 0] = math.cos(a); Ry[0, 2] = math.sin(a)
    Ry[2, 0] = -math.sin(a); Ry[2, 2] = math.cos(a)
    res2 = m.map(Ry)
    _assert(res2 is not None and res2[0] != W // 2, "una rotazione non muove il cursore")
    print("ok  ScreenMapper (calibra al centro, posa identica resta, rotazione sposta)")


def test_btn_state():
    """predict() estrae lo stato dei 7 pulsanti dal frame BLE (values[0]) -> btn_str."""
    f = GyroCameraFusion()
    f.bias_ready = True
    snap = f.snapshot(now=0.0)
    _assert(snap["btn_str"] == "0000000", f"btn iniziale non nullo: {snap['btn_str']}")
    # values = (btn, ax,ay,az, gx,gy,gz, mx,my,mz); btn=0b1010001 -> bit0,bit4,bit6
    f.predict([0, 0, 0], now=0.0, values=(0b1010001, 0, 0, 9.8, 0, 0, 0, 0, 0, 0))
    snap = f.snapshot(now=0.0)
    _assert(snap["btn_str"] == "1000101", f"btn_str atteso 1000101, ottenuto {snap['btn_str']}")
    _assert(snap["btn"] == 0b1010001, "btn (byte) non corrisponde")
    print("ok  stato pulsanti da predict (btn_str 7 bit)")


def test_transforms_module():
    """Modulo transforms: euler identita', centro_tag_imu default identita', inversione assi
    (JSON e CLI in XOR), roundtrip load/save e save_zero che conserva la trasformazione."""
    import json
    import os
    import tempfile
    import transforms as TF

    # identita' per rotazione nulla
    _assert(np.allclose(TF.euler_matrix([0, 0, 0]), np.eye(3)), "euler_matrix([0,0,0]) != I")
    # centro_tag_imu di default e' l'identita'
    _assert(np.allclose(TF.t_centro_tag_imu(TF.DEFAULT), np.eye(4)), "centro_tag_imu default != I")
    # euler 90 deg attorno a Z
    Rz = TF.euler_matrix([0, 0, 90])
    _assert(np.allclose(Rz @ np.array([1, 0, 0]), [0, 1, 0], atol=1e-9), "Rz(90) errata")

    # inversione assi: X via CLI -> diag(-1,1,1)
    Tx = TF.t_centro_tag_imu(TF.DEFAULT, invert_cli=(True, False, False))
    _assert(np.allclose(np.diag(Tx[:3, :3]), [-1, 1, 1]), "invert X (CLI) errato")
    # XOR: JSON X + CLI X = nessuna inversione
    import copy
    dd = copy.deepcopy(TF.DEFAULT)
    dd["centro_tag_imu"]["inverti_assi_xyz"] = [True, False, False]
    Txx = TF.t_centro_tag_imu(dd, invert_cli=(True, False, False))
    _assert(np.allclose(Txx[:3, :3], np.eye(3)), "XOR JSON+CLI su X non si annulla")
    # Y+Z via JSON
    dd2 = copy.deepcopy(TF.DEFAULT)
    dd2["centro_tag_imu"]["inverti_assi_xyz"] = [False, True, True]
    Tyz = TF.t_centro_tag_imu(dd2)
    _assert(np.allclose(np.diag(Tyz[:3, :3]), [1, -1, -1]), "invert Y+Z (JSON) errato")

    # matrice SO(3) diretta: sostituisce gli angoli. Permutazione X->Y, Y->-X, Z->Z
    dm = copy.deepcopy(TF.DEFAULT)
    dm["centro_tag_imu"]["matrice_rotazione_3x3"] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    dm["centro_tag_imu"]["rotazione_gradi_xyz"] = [11, 22, 33]  # ignorati se c'e' la matrice
    Rm = TF.t_centro_tag_imu(dm)[:3, :3]
    _assert(np.allclose(Rm @ np.array([1, 0, 0]), [0, 1, 0], atol=1e-9), "matrice SO(3): X->Y errato")
    _assert(np.allclose(Rm @ np.array([0, 1, 0]), [-1, 0, 0], atol=1e-9), "matrice SO(3): Y->-X errato")
    _assert(abs(np.linalg.det(Rm) - 1.0) < 1e-9, "matrice SO(3): det != +1")
    # nearest_rotation ri-ortonormalizza e corregge det negativo (riflessione -> rotazione)
    Rn = TF.nearest_rotation([[1, 0, 0], [0, 1, 0], [0, 0, -1]])
    _assert(abs(np.linalg.det(Rn) - 1.0) < 1e-9, "nearest_rotation non ha corretto det negativo")

    # matrice SE(3) 4x4 completa: precedenza su tutto; origine 0,0,0 ma con offset possibile
    ds = copy.deepcopy(TF.DEFAULT)
    ds["centro_tag_imu"]["matrice_rototrasl_4x4"] = [[0, -1, 0, 0.0],
                                                     [1, 0, 0, 0.0],
                                                     [0, 0, 1, 0.0],
                                                     [0, 0, 0, 1]]
    ds["centro_tag_imu"]["matrice_rotazione_3x3"] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]  # ignorata
    ds["centro_tag_imu"]["traslazione_m_xyz"] = [9, 9, 9]                              # ignorata
    Ts = TF.t_centro_tag_imu(ds)
    _assert(np.allclose(Ts[:3, :3] @ np.array([1, 0, 0]), [0, 1, 0], atol=1e-9), "SE(3) 4x4: rot errata")
    _assert(np.allclose(Ts[:3, 3], [0, 0, 0]), "SE(3) 4x4: traslazione dalla 4x4 errata")

    d = tempfile.mkdtemp()
    path = os.path.join(d, "transforms.json")
    try:
        data = TF.load(path)                         # crea il file ai default
        _assert(os.path.exists(path), "load non ha creato il file di default")
        # edita la trasformazione a mano e salva
        data["centro_tag_imu"]["rotazione_gradi_xyz"] = [0, 0, 90]
        data["centro_tag_imu"]["inverti_assi_xyz"] = [True, False, False]
        TF.save(path, data)
        data2 = TF.load(path)
        _assert(data2["centro_tag_imu"]["rotazione_gradi_xyz"] == [0, 0, 90], "edit non persistito")
        _assert(data2["centro_tag_imu"]["inverti_assi_xyz"] == [True, False, False], "inverti non persistito")
        # save_zero sovrascrive SOLO lo zero, conserva la trasformazione
        TF.save_zero(path, [1, 0, 0, 0], [0.1, 0.2, 0.3])
        data3 = TF.load(path)
        _assert(data3["zero"]["quaternione_wxyz"] == [1, 0, 0, 0], "zero quaternione non salvato")
        _assert(data3["zero"]["posizione_m_xyz"] == [0.1, 0.2, 0.3], "zero posizione non salvata")
        _assert(data3["centro_tag_imu"]["rotazione_gradi_xyz"] == [0, 0, 90], "save_zero ha perso la trasformazione!")
        with open(path, encoding="utf-8") as fh:     # il file e' JSON valido
            json.load(fh)
    finally:
        import shutil
        shutil.rmtree(d, ignore_errors=True)
    print("ok  transforms (euler, centro_tag_imu, inversione XOR, load/save, save_zero conserva)")


class _Cv2Stub:
    """Finto cv2 per testare la geometria dell'overlay senza OpenCV installato.
    Implementa projectPoints (pinhole, zero distorsione) e registra le primitive di disegno."""
    FONT_HERSHEY_SIMPLEX = 0
    LINE_AA = 16

    def __init__(self):
        self.arrows = []   # (p0, p1, color)
        self.texts = []    # (testo, pos, color)

    def projectPoints(self, obj, rvec, tvec, mtx, dist):
        p = np.asarray(obj, dtype=float).reshape(3)
        fx, fy, cx, cy = mtx[0, 0], mtx[1, 1], mtx[0, 2], mtx[1, 2]
        u = fx * p[0] / p[2] + cx
        v = fy * p[1] / p[2] + cy
        return np.array([[[u, v]]], dtype=float), None

    def arrowedLine(self, img, p0, p1, color, thick, *a, **k):
        self.arrows.append((tuple(p0), tuple(p1), tuple(color)))

    def putText(self, img, text, pos, *a, **k):
        self.texts.append((text, tuple(pos), a[2] if len(a) > 2 else None))

    def circle(self, *a, **k):
        pass

    def rectangle(self, *a, **k):
        pass

    def line(self, *a, **k):
        pass


def test_axes_overlay():
    import fusion_camera_gyro as FG
    import transforms as TF
    mtx = np.array([[525.0, 0, 319.5], [0, 525.0, 239.5], [0, 0, 1.0]])
    dist = np.zeros(5)
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    # tag frontale a 0.5 m davanti alla camera, orientamento identita'
    pose = dict(R=np.eye(3), position=[0.0, 0.0, 0.5])

    # (1) pose None -> nessuna terna (nessuna freccia); la legenda (solo testi) e' sempre mostrata
    cv = _Cv2Stub()
    FG.draw_axes_overlay(cv, frame, None, np.eye(4), None, mtx, dist, 0.065)
    _assert(not cv.arrows, "overlay disegna frecce con pose None")

    # (2) T5 identita' -> origine IMU coincide con origine tag (stesso pixel)
    cv = _Cv2Stub()
    FG.draw_axes_overlay(cv, frame, pose, np.eye(4), None, mtx, dist, 0.065)
    etichette = [t[0] for t in cv.texts]
    _assert(any(l.startswith("Tag") for l in etichette), "mancano etichette Tag")
    _assert(any(l.startswith("IMU") for l in etichette), "mancano etichette IMU")
    # origini: il tag frontale proietta l'origine al centro ottico (319.5,239.5)
    o_tag = cv.arrows[0][0]
    _assert(abs(o_tag[0] - 319) <= 1 and abs(o_tag[1] - 239) <= 1, f"origine tag inattesa {o_tag}")

    # (3) T5 con traslazione +0.1 m lungo X del tag -> origine IMU spostata a destra (u maggiore)
    T5 = np.eye(4); T5[0, 3] = 0.1
    cv = _Cv2Stub()
    FG.draw_axes_overlay(cv, frame, pose, T5, None, mtx, dist, 0.065)
    # Ogni asse disegna 2 frecce (bordo nero + colore): il tag produce le prime 6 frecce
    # (3 assi x 2), quindi la prima freccia IMU - e la sua origine - e' all'indice 6.
    # Confrontiamo la u dell'origine IMU con quella del tag.
    o_imu = cv.arrows[6][0]
    _assert(o_imu[0] > o_tag[0] + 20, f"origine IMU non spostata a destra: tag={o_tag} imu={o_imu}")

    # (4) gravita': con acc_grav presente c'e' una freccia gialla (0,255,255); senza, nessuna
    cv = _Cv2Stub()
    FG.draw_axes_overlay(cv, frame, pose, np.eye(4), [0.0, 0.0, 9.81], mtx, dist, 0.065)
    _assert(any(c == (0, 255, 255) for (_, _, c) in cv.arrows), "manca la freccia gravita'")
    cv = _Cv2Stub()
    FG.draw_axes_overlay(cv, frame, pose, np.eye(4), None, mtx, dist, 0.065)
    _assert(not any(c == (0, 255, 255) for (_, _, c) in cv.arrows), "freccia gravita' senza dati")
    print("ok  overlay assi 3D (tag+IMU, traslazione T5, gravita', pose assente)")


def test_calib_axes():
    """Calibrazione assi: recupera montaggio IMU->tag, ritardo e scala da dati sintetici."""
    import calib_axes as CA
    import transforms as TF
    rng = np.random.default_rng(0)
    R_true = TF.euler_matrix([90, 0, 180]) @ TF.euler_matrix([3, -2, 4])   # montaggio storto
    lag_true = 0.06                                   # la camera vede 60 ms dopo il gyro
    w_tag = lambda t: np.array([2.0 * math.sin(1.3 * t), 1.6 * math.sin(0.9 * t + 1), 1.8 * math.cos(1.7 * t)])
    gt = np.arange(0.0, 14.0, 0.01)                   # gyro 100 Hz
    gw = np.array([R_true.T @ w_tag(t) for t in gt]) + rng.normal(scale=0.01, size=(len(gt), 3))
    # orientamento vero del tag (frame tag) integrato finemente, poi campionato dalla camera
    fine = np.arange(0.0, 14.0, 0.001)
    Rs, R = [], np.eye(3)
    for t in fine:
        Rs.append(R)
        R = R @ Q.matrix(Q.quat_from_rotvec(w_tag(t) * 0.001))
    ct = np.arange(0.5, 13.5, 1 / 30.0)
    cR = []
    for t in ct:
        Rt = Rs[int(round((t - lag_true) / 0.001))]
        cR.append(Rt @ Q.matrix(Q.quat_from_rotvec(rng.normal(scale=np.radians(0.3), size=3))))
    r = CA.calibrate(gt, gw, ct, cR, R5_current=np.eye(3))
    _assert(r["ok"], f"calib fallita: {r}")
    err = CA.rot_angle_deg(R_true.T @ r["R_est"])
    _assert(err < 1.5, f"R stimata lontana {err:.2f} deg")
    _assert(abs(r["lag_s"] - lag_true) < 0.011, f"lag {r['lag_s']}")
    _assert(abs(r["scale"] - 1.0) < 0.05, f"scala {r['scale']}")
    P_exp = TF.euler_matrix([90, 0, 180])
    _assert(np.allclose(r["R_perm"], P_exp), f"permutazione {r['R_perm']}")
    _assert(r["err_vs_current_deg"] > 90, "doveva risultare NON allineato all'identita'")
    _assert(any("NON ALLINEATO" in ln for ln in CA.report_lines(r)), "report senza verdetto")
    # salvataggio su file + rilettura
    import tempfile, os
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "t.json")
        TF.load(path)
        TF.save_rotation(path, r["R_perm"])
        T5 = TF.t_centro_tag_imu(TF.load(path))
        _assert(np.allclose(T5[:3, :3], P_exp, atol=1e-6), "matrice salvata non riletta")
    print(f"ok  calibrazione assi (err {err:.2f} deg, lag {r['lag_s']*1000:.0f} ms, scala {r['scale']:.3f})")


def main():
    tests = [test_matrix_roundtrip, test_rotvec_and_multiply, test_slerp_endpoints_and_mid,
             test_predict_integrates_gyro, test_zero_relative_output, test_stale_gap_resets,
             test_fused_pose, test_screen_mapper, test_btn_state, test_transforms_module,
             test_axes_overlay, test_calib_axes]
    failed = 0
    for t in tests:
        try:
            t()
        except AssertionError as exc:
            failed += 1
            print(f"FALLITO  {t.__name__}: {exc}")
    print()
    if failed:
        print(f"{failed}/{len(tests)} test FALLITI")
        return 1
    print(f"tutti i {len(tests)} test OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
