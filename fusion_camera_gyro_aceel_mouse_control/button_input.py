"""Emulazione tastiera + click mouse dai 9 pulsanti del controller (button_mask del frame BLE).

button_mask (uint16, bit a 1 = premuto, vedi firmware/halo_controller/halo_controller.ino):
  bit0 W   bit1 S   bit2 D   bit3 A   bit4 Q   bit5 E   bit6 R   bit7 MOUSE_LEFT   bit8 MOUSE_RIGHT

Il press/release avviene SOLO sui fronti (confronto con la maschera precedente): tenere premuto
un pulsante genera un unico keydown, non uno spam a ogni pacchetto (~100+ Hz).
Il movimento del cursore NON passa da qui (resta in mouse_pointer.py).
"""
import threading
import time

# (bit, nome, tipo, valore): tipo "key" -> carattere pynput, tipo "mouse" -> "left"/"right"
BUTTON_MAP = (
    (0, "W", "key", "w"),
    (1, "S", "key", "s"),
    (2, "D", "key", "d"),
    (3, "A", "key", "a"),
    (4, "Q", "key", "q"),
    (5, "E", "key", "e"),
    (6, "R", "key", "r"),
    (7, "MOUSE_LEFT", "mouse", "left"),
    (8, "MOUSE_RIGHT", "mouse", "right"),
)
NUM_BUTTONS = len(BUTTON_MAP)
BUTTON_MASK = (1 << NUM_BUTTONS) - 1


def mask_to_names(mask):
    return [name for bit, name, _, _ in BUTTON_MAP if mask & (1 << bit)]


class PynputBackend:
    """Inietta eventi con pynput (X11; su Wayland solo verso finestre XWayland)."""
    name = "pynput"

    def __init__(self):
        from pynput import keyboard, mouse
        self._kb = keyboard.Controller()
        self._mouse = mouse.Controller()
        self._buttons = {"left": mouse.Button.left, "right": mouse.Button.right}

    def press(self, kind, value):
        if kind == "key":
            self._kb.press(value)
        else:
            self._mouse.press(self._buttons[value])

    def release(self, kind, value):
        if kind == "key":
            self._kb.release(value)
        else:
            self._mouse.release(self._buttons[value])


class ButtonEmulator:
    """Converte i cambi di button_mask in press/release. Thread-safe (chiamato dal thread BLE)."""

    def __init__(self, backend=None, clock=time.monotonic, on_error=None):
        self.backend = backend if backend is not None else PynputBackend()
        self.name = getattr(self.backend, "name", type(self.backend).__name__)
        self.clock = clock
        self.on_error = on_error or (lambda msg: None)
        self.state = 0
        self._last_press = {}           # carattere -> istante dell'ultimo press emulato
        self._lock = threading.Lock()

    def update(self, mask):
        """Applica la nuova maschera: press sui bit 0->1, release sui bit 1->0."""
        try:
            mask = int(mask) & BUTTON_MASK
        except (TypeError, ValueError):
            return
        with self._lock:
            changed = mask ^ self.state
            if not changed:
                return
            for bit, name, kind, value in BUTTON_MAP:
                b = 1 << bit
                if not changed & b:
                    continue
                pressed = bool(mask & b)
                try:
                    if pressed:
                        self.backend.press(kind, value)
                        if kind == "key":
                            self._last_press[value] = self.clock()
                    else:
                        self.backend.release(kind, value)
                except Exception as exc:     # un evento fallito non deve fermare lo stream IMU
                    self.on_error(f"{'press' if pressed else 'release'} {name} fallito: {exc}")
                    continue
                self.state ^= b

    def release_all(self):
        """Rilascia tutto cio' che risulta premuto (disconnessione BLE / uscita)."""
        self.update(0)

    def recently_pressed(self, char, window=0.5):
        """True se `char` e' stato premuto via emulazione negli ultimi `window` s (filtro tasti preview)."""
        t = self._last_press.get(char)
        return t is not None and self.clock() - t <= window


def make_button_emulator(on_error=None):
    """ButtonEmulator con pynput, o solleva RuntimeError con il motivo leggibile."""
    try:
        return ButtonEmulator(PynputBackend(), on_error=on_error)
    except Exception as exc:
        raise RuntimeError(f"pynput non utilizzabile ({exc}): pip install pynput, serve una sessione grafica") from exc
