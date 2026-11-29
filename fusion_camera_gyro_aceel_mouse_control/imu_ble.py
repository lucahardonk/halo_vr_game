"""Stream gyro via BLE da IMU_BTN (Nano 33 BLE Sense Rev2), adattato da test_receiver.py.

La connessione la fai TU dalla GUI Bluetooth di Ubuntu: lo script NON scansiona e NON si
connette, trova via D-Bus il dispositivo gia' connesso, attiva le notifiche e per ogni frame
chiama callback(gyro_rad, now, values). Il gyro viene convertito in rad/s; l’accelerometro arriva già in m/s² dal firmware.
Il magnetometro non partecipa alla fusione.

ImuBle gira in un thread di background con il proprio loop asyncio: start()/stop().
SyntheticImu genera gyro coerente con un moto noto, per i test senza hardware.
"""
import asyncio
import math
import struct
import threading
import time

import numpy as np

import quaternion as Q

DEVICE_NAME = "IMU_BTN"
DATA_UUID = "19b10001-e8f2-537e-4f6c-d104768a1214"

BLUEZ = "org.bluez"
DEVICE_IFACE = "org.bluez.Device1"
CHAR_IFACE = "org.bluez.GattCharacteristic1"
PROPS_IFACE = "org.freedesktop.DBus.Properties"

# Frame BLE di firmware/halo_controller/halo_controller.ino (38 byte, little-endian):
#   9 float32 (ax ay az [m/s^2], gx gy gz [deg/s], mx my mz [uT]) + uint16 button_mask
#   bit0=W 1=S 2=D 3=A 4=Q 5=E 6=R 7=MOUSE_LEFT 8=MOUSE_RIGHT (1 = premuto)
BLE_PAYLOAD_FMT = "<9fH"
BLE_PAYLOAD_SIZE = struct.calcsize(BLE_PAYLOAD_FMT)
assert BLE_PAYLOAD_SIZE == 38, BLE_PAYLOAD_SIZE
# Frame del vecchio bluetooth_test.ino (37 byte: uint8 pulsanti PRIMA dei 9 float), ancora accettato.
LEGACY_PAYLOAD_FMT = "<B9f"
LEGACY_PAYLOAD_SIZE = struct.calcsize(LEGACY_PAYLOAD_FMT)
assert LEGACY_PAYLOAD_SIZE == 37, LEGACY_PAYLOAD_SIZE

# Ordine LOGICO di `values` passato ai callback (invariato rispetto a prima, usato da fusion.py):
#   values = (button_mask, ax, ay, az, gx, gy, gz, mx, my, mz)
PAYLOAD_FMT = "<H9f"


def decode_payload(data):
    """bytes BLE -> values nell'ordine logico (button_mask, 9 float), o None se lunghezza ignota."""
    if len(data) == BLE_PAYLOAD_SIZE:
        *floats, buttons = struct.unpack(BLE_PAYLOAD_FMT, data)
        return (buttons, *floats)
    if len(data) == LEGACY_PAYLOAD_SIZE:
        return struct.unpack(LEGACY_PAYLOAD_FMT, data)
    return None


def rev2_gyro_rad(values):
    """values grezzi (10) -> gyro in rad/s nel frame IMU.
    Segni determinati sperimentalmente con l'overlay omega: solo X invertita, Y e Z com'e'.
    (L'accelerometro ha solo la X invertita, corretta in fusion.py.)"""
    g = np.radians(np.array(values[4:7], dtype=float))
    g[0] = -g[0]
    return g


# ----------------------------------------------------------------- BLE reale
class ImuBle:
    def __init__(self, callback, address=None, clock=time.monotonic, on_status=None, on_disconnect=None):
        self.callback = callback
        self.address = address
        self.clock = clock
        self.on_status = on_status or (lambda msg: None)
        # chiamato a fine sessione BLE (disconnessione/arresto): es. rilascia i tasti emulati
        self.on_disconnect = on_disconnect or (lambda: None)
        self._thread = None
        self._loop = None
        self._stop = threading.Event()
        self.name = "BLE IMU_BTN (D-Bus / BlueZ)"

    # ---- API thread
    def start(self):
        self._thread = threading.Thread(target=self._run, name="imu-ble", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        loop = self._loop
        if loop is not None:
            loop.call_soon_threadsafe(lambda: None)
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    def _run(self):
        try:
            asyncio.run(self._main())
        except Exception as exc:         # il test non deve morire se BlueZ non c'e'
            self.on_status(f"IMU BLE terminata: {exc}")

    # ---- D-Bus
    async def _main(self):
        from dbus_fast import BusType, Message, MessageType
        from dbus_fast.aio import MessageBus
        self._dbus = (Message, MessageType)
        self._loop = asyncio.get_running_loop()
        bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
        try:
            while not self._stop.is_set():
                try:
                    await self._session(bus)
                except RuntimeError as exc:
                    self.on_status(f"Errore BlueZ: {exc} — riprovo tra 2s")
                await asyncio.sleep(2.0)
        finally:
            bus.disconnect()

    async def _call(self, bus, **kwargs):
        Message, MessageType = self._dbus
        reply = await bus.call(Message(**kwargs))
        if reply.message_type == MessageType.ERROR:
            raise RuntimeError(f"{reply.error_name}: {reply.body[0] if reply.body else ''}")
        return reply

    async def _objects(self, bus):
        reply = await self._call(bus, destination=BLUEZ, path="/",
                                 interface="org.freedesktop.DBus.ObjectManager",
                                 member="GetManagedObjects")
        return reply.body[0]

    @staticmethod
    def _val(props, key, default=None):
        v = props.get(key)
        return v.value if v is not None else default

    def _find_device(self, objs):
        candidate = None
        for path, ifaces in objs.items():
            props = ifaces.get(DEVICE_IFACE)
            if not props:
                continue
            if self.address:
                match = str(self._val(props, "Address", "")).upper() == self.address.upper()
            else:
                match = DEVICE_NAME in (self._val(props, "Name"), self._val(props, "Alias"))
            if not match:
                continue
            if self._val(props, "Connected", False):
                return path, props
            candidate = props
        return None, candidate

    def _find_char(self, objs, dev_path):
        for path, ifaces in objs.items():
            props = ifaces.get(CHAR_IFACE)
            if props and path.startswith(dev_path + "/") and \
                    str(self._val(props, "UUID", "")).lower() == DATA_UUID:
                return path, props
        return None, None

    async def _wait_device(self, bus):
        last = ""
        while not self._stop.is_set():
            objs = await self._objects(bus)
            dev_path, props = self._find_device(objs)
            if dev_path is None:
                msg = (f"'{self.address or DEVICE_NAME}' noto a BlueZ ma NON connesso: attiva 'Connection' dalla GUI."
                       if props else
                       f"'{self.address or DEVICE_NAME}' non trovato: associalo/connettilo dalla GUI Bluetooth.")
            elif not self._val(props, "ServicesResolved", False):
                msg = "Connesso, attendo la risoluzione dei servizi GATT..."
            else:
                char_path, char_props = self._find_char(objs, dev_path)
                if char_path:
                    return dev_path, props, char_path, char_props
                msg = f"Connesso ma characteristic {DATA_UUID} assente: firmware halo_controller.ino caricato?"
            if msg != last:
                self.on_status(msg)
                last = msg
            await asyncio.sleep(1.0)
        raise RuntimeError("arresto richiesto")

    async def _add_match(self, bus, path, remove=False):
        rule = (f"type='signal',sender='{BLUEZ}',interface='{PROPS_IFACE}',"
                f"member='PropertiesChanged',path='{path}'")
        await self._call(bus, destination="org.freedesktop.DBus", path="/org/freedesktop/DBus",
                         interface="org.freedesktop.DBus",
                         member="RemoveMatch" if remove else "AddMatch", signature="s", body=[rule])

    async def _session(self, bus):
        Message, MessageType = self._dbus
        dev_path, dev_props, char_path, char_props = await self._wait_device(bus)
        self.on_status(f"IMU connessa [{self._val(dev_props, 'Address')}] — streaming gyro avviato.")
        disconnected = asyncio.Event()

        def handler(msg):
            if msg.message_type != MessageType.SIGNAL or msg.member != "PropertiesChanged":
                return None
            iface, changed = msg.body[0], msg.body[1]
            if msg.path == char_path and iface == CHAR_IFACE and "Value" in changed:
                values = decode_payload(bytes(changed["Value"].value))
                if values is None or not np.all(np.isfinite(values)):
                    return None
                self.callback(rev2_gyro_rad(values), self.clock(), values)
            elif msg.path == dev_path and iface == DEVICE_IFACE and "Connected" in changed:
                if not changed["Connected"].value:
                    disconnected.set()
            return None

        matches = []
        bus.add_message_handler(handler)
        try:
            for path in (char_path, dev_path):
                await self._add_match(bus, path)
                matches.append(path)
            await self._call(bus, destination=BLUEZ, path=char_path, interface=CHAR_IFACE, member="StartNotify")
            stop_waiter = asyncio.get_running_loop().create_task(self._wait_stop())
            await asyncio.wait({asyncio.create_task(disconnected.wait()), stop_waiter},
                               return_when=asyncio.FIRST_COMPLETED)
            if disconnected.is_set():
                self.on_status("IMU disconnessa: riconnettila dalla GUI, resto in attesa...")
        finally:
            bus.remove_message_handler(handler)
            try:
                self.on_disconnect()
            except Exception as exc:
                self.on_status(f"on_disconnect fallito: {exc}")
            if not disconnected.is_set():
                try:
                    await self._call(bus, destination=BLUEZ, path=char_path,
                                     interface=CHAR_IFACE, member="StopNotify")
                except Exception:
                    pass
            for path in matches:
                try:
                    await self._add_match(bus, path, remove=True)
                except Exception:
                    pass

    async def _wait_stop(self):
        while not self._stop.is_set():
            await asyncio.sleep(0.2)


# ----------------------------------------------------------------- sintetica
class SyntheticImu:
    """Gyro finto coerente con truth(t) (stesso moto della SyntheticCamera), con bias+rumore."""

    name = "sintetica (nessun BLE)"

    def __init__(self, truth, callback, rate=150.0, bias_deg=(1.1, -0.7, 0.45),
                 noise_deg=0.15, clock=time.monotonic, rng=None, R_mount=None):
        self.truth = truth
        self.callback = callback
        self.period = 1.0 / rate
        self.bias = np.radians(np.array(bias_deg, float))
        self.noise = math.radians(noise_deg)
        self.clock = clock
        self.rng = rng or np.random.default_rng(2)
        # R_mount = rotazione IMU -> tag del montaggio simulato (None = assi coincidenti)
        self.R_mount = None if R_mount is None else np.asarray(R_mount, float)
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._loop, name="imu-synth", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def values_at(self, now):
        """Campione fisico deterministico salvo bias/rumore gyro configurati.
        p è il centro tag; IMU coincidente (offset nullo). Frame camera Y verso il basso.
        """
        h = 1e-3
        p0, q0 = self.truth(now - h)
        p, q = self.truth(now)
        p1, q1 = self.truth(now + h)
        q0, q, q1 = Q.unit(q0), Q.unit(q), Q.unit(q1)
        if np.dot(q0, q) < 0:
            q0 = -q0
        if np.dot(q1, q) < 0:
            q1 = -q1
        qdot = (q1 - q0) / (2 * h)
        omega = 2.0 * Q.multiply(Q.conjugate(q), qdot)[1:]
        mount = np.eye(3) if self.R_mount is None else self.R_mount
        measured = mount.T @ omega + self.bias + self.rng.normal(scale=self.noise, size=3)
        acceleration = (np.asarray(p1) - 2 * np.asarray(p) + np.asarray(p0)) / h**2
        specific_force = mount.T @ Q.matrix(q).T @ (acceleration - np.array([0, 9.80665, 0]))
        # Solo codifica inversa dei segni già in uso, non una prova degli assi hardware.
        raw_acc = specific_force * np.array([-1., 1., 1.])
        raw_gyro = np.degrees(measured) * np.array([-1., 1., 1.])
        return (0, *raw_acc, *raw_gyro, 0., 0., 0.)

    def _loop(self):
        while not self._stop.is_set():
            now = self.clock()
            values = self.values_at(now)
            self.callback(rev2_gyro_rad(values), now, values)
            self._stop.wait(self.period)
