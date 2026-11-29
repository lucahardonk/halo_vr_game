"""Test fisici deterministici, senza Kinect/BLE; python3 -m unittest -v test_translation."""
import math
from pathlib import Path
import struct
import unittest

import numpy as np
import quaternion as Q
from fusion import GyroCameraFusion
from translation import TranslationFusion
from imu_ble import SyntheticImu, PAYLOAD_FMT, rev2_gyro_rad
import transforms as TF
import mouse_pointer as MP
from fusion_camera_gyro import _pose_to_T, draw_linear_acceleration

G = np.array([0., 9.80665, 0.])  # gravità fisica nel frame camera di prova
P = np.array([0., 0., 0.6])
MOUNT = TF.axis_rotation(2, 90)


def payload(force_cam, q, mount=MOUNT):
    force_imu = mount.T @ Q.matrix(q).T @ force_cam
    # Codifica inversa dei segni correnti, senza ipotesi sulla libreria Arduino.
    return (0, *(-force_imu[0], force_imu[1], force_imu[2]), 0., 0., 0., 0., 0., 0.)


def initialized(q=None, enabled=True):
    q = np.array([1., 0., 0., 0.]) if q is None else q
    f = GyroCameraFusion(slerp_gain=1, clock=lambda: 1.2, translation=enabled)
    f.set_r_imu_tag(MOUNT)
    f.bias_ready = True
    for i in range(121):
        t = i * .01
        if i % 3 == 0:
            f.correct(q, P, t)
        f.predict([0., 0., 0.], t, payload(-G, q))
    return f


class TranslationTests(unittest.TestCase):
    def test_stationary_nonidentity_and_units(self):
        firmware = (Path(__file__).parent / 'firmware/halo_controller/halo_controller.ino').read_text()
        self.assertIn('payload.ax = x * G_TO_MS2', firmware)
        self.assertIn('G_TO_MS2 = 9.80665f', firmware)
        for rotation in ([.4, -.7, 1.], [math.pi, 0, 0], [0, math.pi/2, 0]):
            q = Q.quat_from_rotvec(rotation)
            f = initialized(q)
            self.assertTrue(f.translation.ready)
            np.testing.assert_allclose(f.translation.reference, -G, atol=1e-10)
            np.testing.assert_allclose(f.linear_acceleration_tag(Q.matrix(q), 1.2), 0, atol=1e-10)
            self.assertAlmostEqual(np.linalg.norm(f.acc_grav), 9.80665, places=8)
            np.testing.assert_allclose(f.fused_pose()[1], P, atol=1e-10)
        # Stesso payload binario del receiver; nessun secondo fattore 9.81.
        raw = struct.unpack(PAYLOAD_FMT, struct.pack(PAYLOAD_FMT, 0, 0, -9.80665, 0, 180, 0, 0, 0, 0, 0))
        np.testing.assert_allclose(rev2_gyro_rad(raw), [-math.pi, 0, 0])
        f = GyroCameraFusion(); f.predict([0, 0, 0], 0, raw)
        self.assertAlmostEqual(f.acc_grav[1], -9.80665, places=5)

    def test_constant_acceleration_analytic(self):
        # Equazioni fisiche nel frame camera: non passano dall'emulazione dei segni.
        f = initialized(); tr = f.translation
        for i in range(1, 11):
            tr.sample(np.array([2., 0, 0]) - G, np.zeros(3), 1.2 + .01*i, True)
        np.testing.assert_allclose(tr.p - P, [.01, 0, 0], atol=1e-10)
        np.testing.assert_allclose(tr.v, [.2, 0, 0], atol=1e-10)

    def test_constant_velocity_and_braking(self):
        f = initialized(); tr = f.translation
        tr.v[:] = [.4, 0, 0]
        for i in range(1, 6):
            tr.sample(-G, np.zeros(3), 1.2 + .01*i, True)
        np.testing.assert_allclose(tr.p-P, [.02, 0, 0], atol=1e-10)
        np.testing.assert_allclose(tr.v, [.4, 0, 0], atol=1e-12)
        tr.sample(np.array([-2., 0, 0])-G, np.zeros(3), 1.26, True)
        self.assertGreater(tr.v[0], 0)
        self.assertLess(tr.linear_camera(1.26)[0], 0)  # frenata opposta alla velocità

    def test_camera_corrections_constrain_bias(self):
        f = initialized(); tr = f.translation
        for i in range(1, 1001):
            t = 1.2 + .01*i
            tr.sample(np.array([.3, 0, 0])-G, np.zeros(3), t, True)
            if i % 3 == 0:
                tr.observe(P, t)
        self.assertLess(np.linalg.norm(tr.p-P), .005)
        self.assertLess(np.linalg.norm(tr.v), .05)
        np.testing.assert_allclose(tr.reference, -G, atol=1e-10)  # non rincorre l'accelerazione

    def test_pure_rotation_does_not_translate(self):
        f = initialized(); q = np.array([1., 0, 0, 0])
        w = np.array([.4, .2, -.3])
        for i in range(1, 201):
            t = 1.2 + .01*i
            q = Q.unit(Q.multiply(q, Q.quat_from_rotvec(w*.01)))
            f.predict(MOUNT.T @ w, t, payload(-G, q))
            if i % 3 == 0:
                f.correct(q, P, t)
        np.testing.assert_allclose(f.fused_pose()[1], P, atol=1e-9)
        np.testing.assert_allclose(f.translation.v, 0, atol=1e-9)
        np.testing.assert_allclose(f.translation.a, 0, atol=1e-9)

    def test_startup_requires_camera_and_stationary_window(self):
        f = GyroCameraFusion(); f.bias_ready = True
        q = np.array([1., 0, 0, 0])
        f.set_r_imu_tag(MOUNT)
        for i in range(100):
            f.predict([0, 0, 0], .01*i, payload(-G, q))
        self.assertIsNone(f.translation.reference)
        # Accelerazione costante durante moto: camera mobile deve impedire l'inizializzazione.
        for i in range(100, 301):
            t = .01*i
            f.correct(q, P + [.1*(t-1), 0, 0], t)
            f.predict([0, 0, 0], t, payload(-G + [0.2, 0, 0], q))
        self.assertIsNone(f.translation.reference)

    def test_camera_dropout_and_reacquisition(self):
        f = initialized(); tr = f.translation
        for i in range(1, 301):
            tr.sample(np.array([12., 0, 0])-G, np.zeros(3), 1.2+.01*i, True)
        self.assertLessEqual(np.linalg.norm(tr.p-P), tr.MAX_TRAVEL+1e-10)
        np.testing.assert_allclose(tr.v, 0)
        self.assertIsNone(tr.linear_camera(4.2))
        target = P + [.5, 0, 0]
        for i in range(1, 41):
            before = tr.p.copy()
            tr.observe(target, 4.2+.03*i)
            self.assertLessEqual(np.linalg.norm(tr.p-before), tr.MAX_CORRECTION+1e-10)
        np.testing.assert_allclose(tr.p, target, atol=1e-6)

    def test_ble_dropout_invalid_and_timestamps(self):
        f = initialized(); q = f.q.copy()
        f.predict([0, 0, 0], 1.21, payload(-G+[1, 0, 0], q))
        before = f.fused_pose()[1]
        f.predict([0, 0, 0], 1.21, payload(-G+[9, 0, 0], q))
        f.predict([0, 0, 0], 1.0, payload(-G+[9, 0, 0], q))
        f.correct(q, [5, 0, .6], 1.)
        np.testing.assert_array_equal(f.fused_pose()[1], before)
        self.assertIsNone(f.linear_acceleration_tag(np.eye(3), 1.4))
        f.predict([0, 0, 0], 2., payload(-G, q))
        np.testing.assert_array_equal(f.fused_pose()[1], before)  # niente integrazione del buco
        for bad in (None, (0, float('nan'), 0, 0), (0, 0, 0, 0), (0, 100, 0, 0)):
            f.predict([0, 0, 0], f.t_gyro+.01, bad)
            self.assertIsNone(f.translation.a)
        old = f.fused_pose()[1]
        f.correct(q, [float('nan'), 0, .5], 3.)
        f.correct([0, 0, 0, 0], P, 3.)
        np.testing.assert_array_equal(old, f.fused_pose()[1])

    def test_isolated_position_outlier(self):
        f = initialized(); p = f.fused_pose()[1]
        f.correct(f.q, [5, 0, .6], 1.23)
        np.testing.assert_allclose(p, f.fused_pose()[1], atol=1e-12)
        f.correct(f.q, P, 1.26)
        np.testing.assert_allclose(p, f.fused_pose()[1], atol=1e-12)

    def test_predicted_position_reaches_real_mouse_mapper(self):
        f = initialized()
        mapper = MP.ScreenMapper(.5, .30, True, False, 0, 1920, 1080)
        mapper.calibrate(_pose_to_T(*f.fused_pose()))
        for i in range(1, 11):
            f.predict([0, 0, 0], 1.2+.01*i, payload(-G+[2, 0, 0], f.q))
        q, p = f.fused_pose()
        result = mapper.map(_pose_to_T(q, p))  # identico al percorso nel main
        np.testing.assert_allclose(p-P, [.01, 0, 0], atol=1e-10)
        self.assertEqual(result[:2], (928, 540))
        np.testing.assert_allclose(result[3], [.01, 0, 0], atol=1e-10)

    def test_disabled_and_nonzero_offset_fallback(self):
        f = initialized(enabled=False)
        f.predict([0, 0, 0], 1.21, payload(-G+[2, 0, 0], f.q))
        np.testing.assert_array_equal(f.fused_pose()[1], P)
        self.assertIsNone(f.linear_acceleration_tag(np.eye(3), 1.21))
        f = initialized(); f.set_r_imu_tag(MOUNT, [.01, 0, 0])
        self.assertFalse(f.translation.ready)
        self.assertIn('offset', f.translation.status(1.2))
        np.testing.assert_array_equal(f.R_imu_tag, MOUNT)

    def test_synthetic_specific_force_matches_trajectory(self):
        q = Q.quat_from_rotvec([.3, -.2, .4])
        def truth(t):
            return P + np.array([t*t, -.5*t*t, .25*t*t]), q
        imu = SyntheticImu(truth, None, bias_deg=(0, 0, 0), noise_deg=0, R_mount=MOUNT)
        vals = imu.values_at(.5)
        corrected = np.array(vals[1:4])*[-1, 1, 1]
        np.testing.assert_allclose(Q.matrix(q) @ MOUNT @ corrected + G, [2, -1, .5], atol=1e-8)
        np.testing.assert_allclose(rev2_gyro_rad(vals), 0, atol=1e-10)

    def test_camera_wait_does_not_block_mouse_updates(self):
        import threading
        from fusion_camera_gyro import CameraPump
        f = initialized()
        waiting, release = threading.Event(), threading.Event()
        class Camera:
            closed = False
            def read(self):
                waiting.set()
                release.wait(2)
                return None, None, 1.31, None, None
            def close(self):
                self.closed = True
        camera = Camera(); pump = CameraPump(camera, f)
        mapper = MP.ScreenMapper(.5, .3, True, False, 0, 1920, 1080)
        mapper.calibrate(_pose_to_T(*f.fused_pose()))
        pump.start()
        try:
            self.assertTrue(waiting.wait(1))
            self.assertIsNone(pump.poll())
            pixels = []
            for i in range(1, 11):
                f.predict([0, 0, 0], 1.2+.01*i, payload(-G+[2, 0, 0], f.q))
                pixels.append(mapper.map(_pose_to_T(*f.fused_pose()))[0])
            self.assertGreater(len(set(pixels)), 5)
            self.assertEqual(pixels[-1], 928)
        finally:
            pump.stop_event.set(); release.set(); pump.stop()
        self.assertFalse(pump.thread.is_alive())
        self.assertTrue(camera.closed)

    def test_acceleration_arrow_projection_and_guards(self):
        import cv2
        K = np.array([[500., 0, 320], [0, 500, 240], [0, 0, 1]])
        def render(a, p=P, R=np.eye(3)):
            image = np.zeros((480, 640, 3), np.uint8)
            draw_linear_acceleration(cv2, image, a, R, p, K, np.zeros(5))
            return image
        for invalid in (None, [0, 0, 0], [.1, 0, 0], [float('nan'), 0, 0]):
            self.assertEqual(render(invalid).sum(), 0)
        self.assertEqual(render([1, 0, 0], p=[0, 0, -.5]).sum(), 0)
        for a, sign in (([1., 0, 0], 1), ([-1., 0, 0], -1)):
            img = render(a)
            x = round(320 + sign*500*.08/.6*.6)
            self.assertTrue(np.array_equal(img[240, x], [255, 255, 0]))
        R = TF.axis_rotation(2, 90)
        img = render([1., 0, 0], R=R)
        self.assertTrue(np.array_equal(img[270, 320], [255, 255, 0]))


if __name__ == '__main__':
    unittest.main()
