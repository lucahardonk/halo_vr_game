"""Controllo mouse "laser pointer" (metodo T1/T2/T3), portato da tag_mouse_control/tag_mouse_control.py.

Qui il mouse NON viene guidato dalla sola camera ma dall'ORIENTAMENTO FUSO (camera + gyro):
ad ogni tick il main costruisce T1 (camera->tag) con la rotazione fusa e la posizione camera,
e lo passa a ScreenMapper. Cosi' il cursore si muove ad alta frequenza (gyro) tra un frame
camera e l'altro, senza deriva a lungo termine (la camera riancora).

Contiene:
- geometria monitor (list_monitors, resolve_geometry) per limitare il cursore a UN monitor;
- backend mouse (UInputMouse per Wayland/X11 via /dev/uinput, PyAutoGuiMouse di ripiego);
- tastiera globale (EvdevKeyboard / pynput) per INVIO (calibra) e SPAZIO (pausa);
- ScreenMapper: T2 (posa di riferimento), calibrate() -> T3, map() -> pixel sullo schermo.
"""
import os
import re
import select
import subprocess
import threading

import numpy as np

# Normale del tag verso la camera/schermo (frame tag; FLIP e' gia' applicato in camera_tag).
POINTING_AXIS = np.array([0.0, 0.0, -1.0])

ABS_MAX = 32767
UINPUT_NAME = "halo-apriltag-pointer"

_XRANDR_RE = re.compile(r"^\s*(\d+):\s+\+?(\*?)(\S+)\s+(\d+)/\d+x(\d+)/\d+\+(-?\d+)\+(-?\d+)")


# ----------------------------------------------------------------- geometria monitor
def list_monitors():
    """[(index, name, primary, x, y, w, h)] da xrandr, o [] se non disponibile."""
    try:
        out = subprocess.run(["xrandr", "--listmonitors"], capture_output=True, text=True, timeout=3).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    mons = []
    for line in out.splitlines():
        m = _XRANDR_RE.match(line)
        if m:
            idx, star, name, w, h, x, y = m.groups()
            mons.append((int(idx), name, star == "*", int(x), int(y), int(w), int(h)))
    return mons


def _parse_rect(text, n, what):
    try:
        vals = [int(v) for v in re.split(r"[,x+]", text.strip().lower()) if v != ""]
    except ValueError:
        vals = []
    if len(vals) != n or any(v <= 0 for v in vals[-2:]):
        raise ValueError(f"{what} non valido: '{text}'")
    return tuple(vals)


def resolve_geometry(monitor_arg, desktop_arg):
    """Ritorna (monitor_rect, desktop_rect, righe_info). monitor_rect = (x,y,w,h)."""
    mons = list_monitors()
    info = [f"  xrandr {i}: {name}{' (primario)' if pr else ''} {w}x{h}+{x}+{y}"
            for i, name, pr, x, y, w, h in mons] or ["  xrandr non disponibile: uso i valori dei flag/default"]

    if "," in monitor_arg:
        mon = _parse_rect(monitor_arg, 4, "--monitor")
    elif mons:
        if monitor_arg == "primary":
            pick = next((m for m in mons if m[2]), mons[0])
        else:
            pick = next((m for m in mons if str(m[0]) == monitor_arg or m[1] == monitor_arg), None)
            if pick is None:
                raise ValueError(f"--monitor '{monitor_arg}' non trovato in xrandr")
        mon = pick[3:7]
    else:
        mon = (0, 0, 3840, 2160)

    if desktop_arg != "auto":
        dw, dh = _parse_rect(desktop_arg, 2, "--desktop")
        desk = (0, 0, dw, dh)
    elif mons:
        x0 = min(m[3] for m in mons); y0 = min(m[4] for m in mons)
        x1 = max(m[3] + m[5] for m in mons); y1 = max(m[4] + m[6] for m in mons)
        desk = (x0, y0, x1 - x0, y1 - y0)
    else:
        desk = (0, 0, mon[0] + mon[2], mon[1] + mon[3])
    if (mon[0] < desk[0] or mon[1] < desk[1] or
            mon[0] + mon[2] > desk[0] + desk[2] or mon[1] + mon[3] > desk[1] + desk[3]):
        raise ValueError(f"il monitor {mon} esce dal desktop {desk}: controlla --monitor/--desktop")
    return mon, desk, info


# ----------------------------------------------------------------- backend mouse
def is_wayland():
    return os.environ.get("XDG_SESSION_TYPE", "").lower() == "wayland" or bool(os.environ.get("WAYLAND_DISPLAY"))


def uinput_problem():
    """None se /dev/uinput e' utilizzabile, altrimenti il motivo leggibile."""
    try:
        import evdev  # noqa: F401
    except ImportError:
        return "modulo python 'evdev' mancante (pip install evdev)"
    if not os.path.exists("/dev/uinput"):
        return "/dev/uinput mancante (sudo modprobe uinput)"
    if not os.access("/dev/uinput", os.W_OK):
        return "nessun permesso su /dev/uinput (regola udev + gruppo 'input', poi logout/login)"
    return None


class UInputMouse:
    name = "uinput (puntatore virtuale kernel, funziona su Wayland)"

    def __init__(self, monitor_rect, desktop_rect):
        from evdev import AbsInfo, UInput, ecodes as e
        self.e = e
        self.mon = monitor_rect
        self.desk = desktop_rect
        caps = {
            e.EV_KEY: [e.BTN_LEFT, e.BTN_RIGHT, e.BTN_MIDDLE],
            e.EV_ABS: [(e.ABS_X, AbsInfo(0, 0, ABS_MAX, 0, 0, 0)),
                       (e.ABS_Y, AbsInfo(0, 0, ABS_MAX, 0, 0, 0))],
        }
        self.ui = UInput(caps, name=UINPUT_NAME)

    def move(self, x, y):
        gx = self.mon[0] + x
        gy = self.mon[1] + y
        ax = int(round((gx - self.desk[0]) / (self.desk[2] - 1) * ABS_MAX))
        ay = int(round((gy - self.desk[1]) / (self.desk[3] - 1) * ABS_MAX))
        self.ui.write(self.e.EV_ABS, self.e.ABS_X, min(max(ax, 0), ABS_MAX))
        self.ui.write(self.e.EV_ABS, self.e.ABS_Y, min(max(ay, 0), ABS_MAX))
        self.ui.syn()

    def close(self):
        try:
            self.ui.close()
        except Exception:
            pass


class PyAutoGuiMouse:
    name = "pyautogui (X11; su Wayland solo finestre XWayland)"

    def __init__(self, monitor_rect, desktop_rect):
        import pyautogui
        pyautogui.FAILSAFE = False
        pyautogui.PAUSE = 0
        self.pg = pyautogui
        self.mon = monitor_rect

    def move(self, x, y):
        self.pg.moveTo(self.mon[0] + x, self.mon[1] + y, _pause=False)

    def close(self):
        pass


def make_mouse(backend, monitor_rect, desktop_rect):
    """backend: auto | uinput | pyautogui."""
    if backend in ("auto", "uinput"):
        problem = uinput_problem()
        if problem is None:
            return UInputMouse(monitor_rect, desktop_rect)
        if backend == "uinput" or is_wayland():
            print(f"[mouse] uinput non utilizzabile: {problem}")
        if backend == "uinput":
            raise RuntimeError(problem)
        if is_wayland():
            print("[mouse] fallback pyautogui: su Wayland il cursore si muove SOLO su finestre XWayland")
    return PyAutoGuiMouse(monitor_rect, desktop_rect)


# ----------------------------------------------------------------- tastiera globale
class EvdevKeyboard:
    """INVIO/SPAZIO globali dalle tastiere reali in /dev/input (niente grab, ok su Wayland)."""

    def __init__(self, keys):
        from evdev import InputDevice, ecodes as e, list_devices
        self.e = e
        self.keys = keys
        self.devices = []
        for path in list_devices():
            try:
                dev = InputDevice(path)
            except OSError:
                continue
            caps = dev.capabilities().get(e.EV_KEY, [])
            if dev.name != UINPUT_NAME and e.KEY_SPACE in caps and e.KEY_ENTER in caps:
                self.devices.append(dev)
            else:
                dev.close()
        if not self.devices:
            raise RuntimeError("nessuna tastiera leggibile in /dev/input (utente nel gruppo 'input'?)")
        self.map = {e.KEY_SPACE: "space", e.KEY_ENTER: "enter", e.KEY_KPENTER: "enter"}
        self.running = True
        threading.Thread(target=self._loop, name="evdev-keys", daemon=True).start()

    def _loop(self):
        fds = {dev.fd: dev for dev in self.devices}
        while self.running and fds:
            r, _, _ = select.select(list(fds), [], [], 0.5)
            for fd in r:
                try:
                    for ev in fds[fd].read():
                        if ev.type == self.e.EV_KEY and ev.value == 1 and ev.code in self.map:
                            self.keys.put(self.map[ev.code])
                except OSError:
                    fds.pop(fd, None)

    def stop(self):
        self.running = False


def start_global_listener(keys):
    """INVIO/SPAZIO globali: prima evdev (anche Wayland), poi pynput (X11). None se assenti."""
    try:
        kb = EvdevKeyboard(keys)
        kb.name = "evdev /dev/input (globale, anche Wayland)"
        return kb
    except Exception as exc:
        print(f"[tasti] evdev non disponibile ({exc})")
    try:
        from pynput import keyboard
    except Exception:
        return None

    def on_press(key):
        if key == keyboard.Key.space:
            keys.put("space")
        elif key == keyboard.Key.enter:
            keys.put("enter")
    try:
        listener = keyboard.Listener(on_press=on_press)
        listener.daemon = True
        listener.start()
        listener.name = "pynput (X11)"
        return listener
    except Exception:
        return None


# ----------------------------------------------------------------- mappatura schermo
def _inv_T(T):
    Ti = np.eye(4)
    R = T[:3, :3]
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ T[:3, 3]
    return Ti


class ScreenMapper:
    """T2 posa di riferimento; calibrate() -> T3; map() proietta la normale del tag sullo schermo."""

    def __init__(self, calib_dist, reach, mirror, invert_y, smooth, screen_w, screen_h):
        self.screen_w = screen_w
        self.screen_h = screen_h
        self.T2 = np.eye(4)
        self.T2[2, 3] = calib_dist
        self.px_per_m = (screen_w / 2.0) / reach
        self.sx = -1.0 if mirror else 1.0
        self.sy = -1.0 if invert_y else 1.0
        self.smooth = smooth
        self.T1_ref = None
        self.T3 = None
        self.filtered = None

    def calibrate(self, T1):
        self.T1_ref = T1.copy()
        self.T3 = self.T2 @ _inv_T(self.T1_ref)
        self.filtered = np.array([self.screen_w / 2.0, self.screen_h / 2.0])
        return self.screen_w // 2, self.screen_h // 2

    def map(self, T1):
        """Ray cast della normale del tag sul piano schermo (z=0 del frame monitor).
        Ritorna (px, py, T_rel, hit) o None se il tag non punta verso lo schermo."""
        if self.T3 is None:
            return None
        T_rel = _inv_T(self.T1_ref) @ T1
        T_virt = self.T3 @ T1
        p = T_virt[:3, 3]
        d = T_virt[:3, :3] @ POINTING_AXIS
        if p[2] <= 0.0 or d[2] > -0.1:
            return None
        s = -p[2] / d[2]
        hit = p + s * d
        px = self.screen_w / 2.0 + self.sx * self.px_per_m * hit[0]
        py = self.screen_h / 2.0 + self.sy * self.px_per_m * hit[1]
        if self.smooth <= 0:
            self.filtered = np.array([px, py])
        else:
            self.filtered = self.smooth * self.filtered + (1.0 - self.smooth) * np.array([px, py])
        fx = int(round(min(max(self.filtered[0], 0), self.screen_w - 1)))
        fy = int(round(min(max(self.filtered[1], 0), self.screen_h - 1)))
        return fx, fy, T_rel, hit
