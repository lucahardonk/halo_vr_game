"""Predittore traslazionale SI, nel frame camera fisso; protetto dal lock di fusion.py.

f = a - g: il riferimento fermo misura -g, non la gravità fisica.
Nessuna rimappatura assi e nessuna conversione g->m/s² qui (già nel firmware).
"""
from collections import deque
import numpy as np


class TranslationFusion:
    CAMERA_HORIZON = 0.20
    IMU_TIMEOUT = 0.10
    MAX_SPEED = 1.5
    MAX_TRAVEL = 0.15
    MAX_CORRECTION = 0.03
    INIT_SECONDS = 0.8

    def __init__(self, enabled=True):
        self.enabled = enabled
        self.offset_ok = True
        self.p = None
        self.v = np.zeros(3)
        self.t = self.t_cam = self.t_acc = None
        self.anchor = None
        self.reference = None
        self.a = None
        self.samples = deque()
        self.cameras = deque()
        self.candidate = None
        self.candidate_count = 0

    @staticmethod
    def bounded(x, limit):
        n = np.linalg.norm(x)
        return x * min(1.0, limit / max(n, 1e-12))

    def reset_reference(self, offset=None):
        if offset is not None:
            # Senza compensazione del braccio di leva, non integrare un sensore decentrato.
            self.offset_ok = bool(np.linalg.norm(offset) < 1e-6)
        self.reference = self.a = self.t_acc = None
        self.samples.clear()
        self.cameras.clear()
        self.v[:] = 0

    def advance(self, now):
        if self.t is None:
            self.t = now
            return
        if now <= self.t:
            return
        if self.ready and self.a is not None and self.t_cam is not None:
            end = min(now, self.t_cam + self.CAMERA_HORIZON,
                      self.t_acc + self.IMU_TIMEOUT)
            dt = max(0.0, end - self.t)
            if dt and np.linalg.norm(self.p - self.anchor) > self.MAX_TRAVEL:
                # Recupero lontano: solo correzioni camera limitate, non proiettare
                # di colpo la posizione sulla sfera attorno alla nuova osservazione.
                self.v[:] = 0
                dt = 0.0
            if dt:
                self.p += self.v * dt + 0.5 * self.a * dt * dt
                self.v = self.bounded(self.v + self.a * dt, self.MAX_SPEED)
                delta = self.p - self.anchor
                if np.linalg.norm(delta) > self.MAX_TRAVEL:
                    self.p = self.anchor + self.bounded(delta, self.MAX_TRAVEL)
                    self.v[:] = 0
            if now > end:
                self.v[:] = 0  # interruzione dati, NON rilevamento di velocità nulla
        self.t = now

    @property
    def ready(self):
        return self.enabled and self.offset_ok and self.reference is not None and self.p is not None

    def observe(self, position, now):
        """Alpha-beta limitato; tre osservazioni coerenti per accettare un salto >25 cm."""
        if self.t_cam is not None and now <= self.t_cam:
            return False
        self.advance(now)
        if self.anchor is not None and np.linalg.norm(position - self.anchor) > 0.25:
            if self.candidate is not None and np.linalg.norm(position - self.candidate) < 0.03:
                self.candidate_count += 1
            else:
                self.candidate_count = 1
            self.candidate = position.copy()
            if self.candidate_count < 3:
                return False
        self.candidate = None
        self.candidate_count = 0
        previous_time = self.t_cam
        gap = float('inf') if previous_time is None else now - previous_time
        self.t_cam = now
        self.anchor = position.copy()
        self.cameras.append((now, position.copy()))
        while self.cameras and now - self.cameras[0][0] > 1.2:
            self.cameras.popleft()
        if not self.ready:
            self.p = position.copy()  # avvio / A-B: percorso originale solo-camera
            self.v[:] = 0
            return True
        error = position - self.p
        self.p += self.bounded(0.65 * error, self.MAX_CORRECTION)
        fresh = self.t_acc is not None and now - self.t_acc <= self.IMU_TIMEOUT
        if gap > self.CAMERA_HORIZON or not fresh or np.linalg.norm(error) > 0.10:
            self.v[:] = 0
            if gap > self.CAMERA_HORIZON:
                self.a = self.t_acc = None  # attendere un NUOVO campione dopo la riacquisizione
        else:
            self.v = self.bounded(self.v + 0.12 * error / max(gap, 0.02), self.MAX_SPEED)
        return True

    def sample(self, force_cam, omega, now, bias_ready):
        """Forza specifica già corretta negli assi e ruotata alla posa corrente."""
        if self.t_acc is not None and now <= self.t_acc:
            return
        valid = (force_cam is not None and np.shape(force_cam) == (3,)
                 and np.all(np.isfinite(force_cam)) and 0.1 < np.linalg.norm(force_cam) < 40)
        if not valid:
            self.a = self.t_acc = None
            self.v[:] = 0
            self.samples.clear()
            self.t = now
            return
        if self.t_acc is not None and now - self.t_acc > self.IMU_TIMEOUT:
            self.samples.clear()
        fresh_camera = self.t_cam is not None and 0 <= now - self.t_cam <= self.IMU_TIMEOUT
        if self.reference is None and self.enabled and self.offset_ok:
            stationary = (bias_ready and fresh_camera and np.linalg.norm(omega) < 0.06
                          and abs(np.linalg.norm(force_cam) - 9.80665) < 1.0)
            if not stationary:
                self.samples.clear()
            else:
                self.samples.append((now, force_cam.copy()))
                while self.samples and now - self.samples[0][0] > 1.0:
                    self.samples.popleft()
                if len(self.samples) >= 40 and now - self.samples[0][0] >= self.INIT_SECONDS:
                    cams = [(t, p) for t, p in self.cameras if t >= self.samples[0][0]]
                    if len(cams) >= 12 and cams[-1][0] - cams[0][0] >= 0.65:
                        ts = np.array([t for t, _ in cams]); ts -= ts.mean()
                        ps = np.array([p for _, p in cams])
                        speed = np.linalg.norm((ts[:, None] * (ps - ps.mean(axis=0))).sum(axis=0) / (ts @ ts))
                        forces = np.array([f for _, f in self.samples])
                        if (np.max(np.linalg.norm(ps - ps.mean(axis=0), axis=1)) < 0.008
                                and speed < 0.015 and np.max(np.std(forces, axis=0)) < 0.12):
                            self.reference = forces.mean(axis=0)
                            self.v[:] = 0
        linear = None if self.reference is None else force_cam - self.reference
        if linear is not None and np.linalg.norm(linear) > 15:
            self.a = self.t_acc = None
            self.v[:] = 0
            self.t = now
            return
        # Il nuovo campione descrive l'intervallo appena trascorso (ZOH destro).
        old_time = self.t_acc
        if old_time is not None and now - old_time > self.IMU_TIMEOUT:
            self.v[:] = 0
            self.t = now  # mai integrare attraverso un buco BLE
        self.a = linear
        self.t_acc = now
        self.advance(now)

    def linear_camera(self, now):
        if (not self.ready or self.a is None or self.t_acc is None or self.t_cam is None
                or not 0 <= now - self.t_acc <= self.IMU_TIMEOUT
                or not 0 <= now - self.t_cam <= self.CAMERA_HORIZON):
            return None
        return self.a.copy()

    def status(self, now):
        if not self.enabled:
            return 'solo camera (A/B)'
        if not self.offset_ok:
            return 'solo camera (offset IMU non nullo)'
        if self.reference is None:
            return 'attesa sosta: tag visibile e fermo'
        return 'inerziale attiva' if self.linear_camera(now) is not None else 'sospesa: dati non recenti'
