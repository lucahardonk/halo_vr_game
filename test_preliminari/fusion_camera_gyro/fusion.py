"""Fusione gyro (alta frequenza) + AprilTag (posa assoluta, ~30 Hz) per l'orientamento del TAG.

Filtro complementare minimo:
  predict()  a ogni campione gyro:   q <- q (x) dq(w_tag * dt)     con  w_tag = R_imu_tag @ w_imu
  correct()  a ogni frame camera:    q <- slerp(q, q_camera, gain)

Tra due frame camera il gyro riempie il buco; quando arriva la camera la deriva viene
ritirata dolcemente. La camera e' la verita' a lungo termine, il gyro la fluidita'.

R_imu_tag e' il blocco 3x3 di T_tag_imu (transforms.json): porta la velocita' angolare
misurata dall'IMU negli assi del tag. Con tag e IMU solidali e stessi assi e' l'identita'.

Per verificare a occhio l'allineamento c'e' anche `q_gyro` : lo stesso orientamento del tag
integrato dal SOLO gyro (nessuna correzione camera) da quando e' stato "seminato" sul tag.
Se R_imu_tag e' giusta resta vicino al tag (deriva lenta); se e' sbagliata si allontana
subito appena ruoti.
"""
import threading
import time

import numpy as np

import quaternion as Q

NUM_BUTTONS = 7      # pulsanti bit-packed nel frame BLE (bit0..bit6, come bluetooth_test.ino)


class GyroCameraFusion:
    """Stato condiviso tra il thread IMU (predict) e il loop camera (correct)."""

    STALE = 0.5          # s: oltre questo vuoto temporale non si integra attraverso il buco
    BIAS_SAMPLES = 150   # campioni fermi per stimare il bias statico del gyro
    BIAS_MAX_RATE = np.radians(3.0)   # |gyro| sotto cui la scheda e' "ferma"
    GRAV_EMA = 0.02      # media mobile lenta dell'accelerometro = direzione della gravita'

    def __init__(self, slerp_gain=0.15, clock=time.monotonic):
        self.slerp_gain = float(slerp_gain)
        self.clock = clock
        self.lock = threading.RLock()
        self.R_imu_tag = np.eye(3)

        self.q = None             # orientamento fuso del tag (tag -> camera)
        self.q_gyro = None        # orientamento del tag dal SOLO gyro (verifica allineamento)
        self.p_cam = None         # ultima posizione del tag (m, frame camera)
        self.t_gyro = None
        self.t_cam = None

        self.q_ref = None         # zero
        self.p_ref = None
        self.R_ref_T = None

        self.btn = 0
        self.acc_grav = None      # accelerometro filtrato (frame IMU, m/s^2): a riposo = -g

        self.bias = np.zeros(3)   # bias gyro (frame IMU)
        self._bias_acc = []
        self.bias_ready = False
        self.w_tag = np.zeros(3)  # ultima velocita' angolare nel frame tag (rad/s), per l'overlay

        self.gyro_count = 0
        self.cam_count = 0
        self._gyro_stamps = []
        self._cam_stamps = []

    # ---------------------------------------------------------------- IMU
    def predict(self, gyro_rad, now=None, values=None):
        """gyro_rad: velocita' angolare (rad/s) nel frame IMU. values: frame BLE grezzo."""
        now = self.clock() if now is None else now
        with self.lock:
            if values is not None:
                try:
                    self.btn = int(values[0]) & ((1 << NUM_BUTTONS) - 1)
                    acc = np.array(values[1:4], dtype=float)
                    acc[0] = -acc[0]  # BMI270 library riporta acc_x con segno invertito su Nano 33 BLE Rev2
                    if acc.size == 3 and np.all(np.isfinite(acc)):
                        if self.acc_grav is None:
                            self.acc_grav = acc.copy()
                        else:
                            a = self.GRAV_EMA
                            self.acc_grav = (1.0 - a) * self.acc_grav + a * acc
                except (TypeError, ValueError, IndexError):
                    pass
            w_imu = np.asarray(gyro_rad, dtype=float)
            if not np.all(np.isfinite(w_imu)):
                return
            self.gyro_count += 1
            self._gyro_stamps.append(now)
            self._trim(self._gyro_stamps, now)

            if not self.bias_ready:              # bias statico: scheda ferma all'avvio
                if np.linalg.norm(w_imu) < self.BIAS_MAX_RATE:
                    self._bias_acc.append(w_imu.copy())
                    if len(self._bias_acc) >= self.BIAS_SAMPLES:
                        self.bias = np.mean(self._bias_acc, axis=0)
                        self.bias_ready = True
                else:
                    self._bias_acc.clear()
            w_imu = w_imu - self.bias
            w_tag = self.R_imu_tag @ w_imu          # <-- roto-traslazione tag/IMU (solo la R)
            self.w_tag = w_tag.copy()

            if self.t_gyro is None:
                self.t_gyro = now
                return
            dt = now - self.t_gyro
            self.t_gyro = now
            if dt <= 0 or dt > self.STALE:
                return
            dq = Q.quat_from_rotvec(w_tag * dt)
            if self.q is not None:
                self.q = Q.unit(Q.multiply(self.q, dq))          # rate nel corpo: moltiplica a destra
            if self.q_gyro is not None:
                self.q_gyro = Q.unit(Q.multiply(self.q_gyro, dq))

    # ---------------------------------------------------------------- camera
    def correct(self, q_cam, p_cam, now=None):
        """q_cam: orientamento assoluto del tag (tag -> camera). p_cam: posizione (m)."""
        now = self.clock() if now is None else now
        with self.lock:
            q_cam = Q.unit(q_cam)
            self.p_cam = np.asarray(p_cam, dtype=float)
            self.t_cam = now
            self.cam_count += 1
            self._cam_stamps.append(now)
            self._trim(self._cam_stamps, now)
            if self.q is None:
                self.q = q_cam
            else:
                self.q = Q.slerp(self.q, q_cam, self.slerp_gain)
            if self.q_gyro is None:
                self.q_gyro = q_cam.copy()

    # ---------------------------------------------------------------- allineamento
    def set_r_imu_tag(self, R):
        with self.lock:
            self.R_imu_tag = np.asarray(R, dtype=float)

    def reseed_gyro(self):
        """Riallinea l'orientamento solo-gyro all'ultima posa (fusa) del tag."""
        with self.lock:
            self.q_gyro = None if self.q is None else self.q.copy()

    def gyro_vs_tag_deg(self, q_cam):
        """Angolo (gradi) fra il tag visto dalla camera e il tag integrato dal solo gyro."""
        with self.lock:
            if self.q_gyro is None:
                return None
            d = Q.unit(Q.multiply(Q.conjugate(Q.unit(q_cam)), self.q_gyro))
            return float(np.degrees(2.0 * np.arccos(min(1.0, abs(d[0])))))

    # ---------------------------------------------------------------- zero
    def set_zero(self):
        with self.lock:
            if self.q is None or self.p_cam is None:
                return False
            self.q_ref = self.q.copy()
            self.p_ref = self.p_cam.copy()
            self.R_ref_T = Q.matrix(self.q_ref).T
            return True

    # ---------------------------------------------------------------- uscita
    def fused_pose(self):
        """(q_fuso, p_cam) del tag, o None se non c'e' ancora una posa."""
        with self.lock:
            if self.q is None or self.p_cam is None:
                return None
            return self.q.copy(), self.p_cam.copy()

    def gravity_imu(self):
        """Versore della gravita' (verso il BASSO) nel frame IMU, o None."""
        with self.lock:
            if self.acc_grav is None:
                return None
            n = float(np.linalg.norm(self.acc_grav))
            if not np.isfinite(n) or n < 1e-3:
                return None
            return -self.acc_grav / n            # l'accelerometro a riposo misura la reazione (+su)

    def snapshot(self, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            has_pose = self.q is not None
            has_zero = self.q_ref is not None
            rpy_rel = p_rel = None
            if has_pose and has_zero:
                q_rel = Q.unit(Q.multiply(Q.conjugate(self.q_ref), self.q))
                rpy_rel = Q.euler_deg(q_rel)
                if self.p_cam is not None:
                    p_rel = (self.R_ref_T @ (self.p_cam - self.p_ref)).tolist()
            return dict(
                has_pose=has_pose, has_zero=has_zero,
                bias_ready=self.bias_ready,
                rpy_rel=rpy_rel, position_rel=p_rel,
                btn_str="".join("1" if self.btn & (1 << i) else "0" for i in range(NUM_BUTTONS)),
                gyro_hz=self._rate(self._gyro_stamps, now),
                cam_hz=self._rate(self._cam_stamps, now),
            )

    # ---------------------------------------------------------------- util
    @staticmethod
    def _trim(stamps, now):
        while stamps and now - stamps[0] > 1.0:
            stamps.pop(0)

    @staticmethod
    def _rate(stamps, now):
        return float(sum(now - t <= 1.0 for t in stamps))
