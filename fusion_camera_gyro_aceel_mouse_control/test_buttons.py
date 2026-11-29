"""Test pacchetto BLE 38 byte + emulazione pulsanti, senza BLE/pynput: python3 -m unittest -v test_buttons."""
import struct
import unittest
from pathlib import Path

from button_input import ButtonEmulator, mask_to_names
from fusion import GyroCameraFusion
from imu_ble import BLE_PAYLOAD_FMT, BLE_PAYLOAD_SIZE, LEGACY_PAYLOAD_FMT, decode_payload, rev2_gyro_rad


class FakeBackend:
    name = "fake"

    def __init__(self):
        self.events = []

    def press(self, kind, value):
        self.events.append(("press", value))

    def release(self, kind, value):
        self.events.append(("release", value))


class PayloadTests(unittest.TestCase):
    def test_new_38_byte_layout(self):
        self.assertEqual(BLE_PAYLOAD_SIZE, 38)
        floats = [1.5, -9.80665, 0.25, 180.0, 0.0, -90.0, 30.0, -20.0, 40.0]
        data = struct.pack(BLE_PAYLOAD_FMT, *floats, 0b1_1000_0001)
        self.assertEqual(data[36:38], bytes([0x81, 0x01]))       # uint16 LE in coda
        values = decode_payload(data)
        self.assertEqual(values[0], 0x181)
        self.assertAlmostEqual(values[1], 1.5, places=5)
        self.assertAlmostEqual(values[9], 40.0, places=5)
        self.assertAlmostEqual(rev2_gyro_rad(values)[0], -3.14159265, places=5)
        f = GyroCameraFusion(); f.predict([0, 0, 0], 0, values)
        self.assertEqual(f.btn, 0x181)
        self.assertEqual(f.snapshot(0)["btn_str"], "100000011")
        self.assertEqual(mask_to_names(0x181), ["W", "MOUSE_LEFT", "MOUSE_RIGHT"])

    def test_legacy_37_byte_and_bad_length(self):
        values = decode_payload(struct.pack(LEGACY_PAYLOAD_FMT, 5, *range(9)))
        self.assertEqual(values[0], 5)
        self.assertEqual(values[4], 3.0)
        self.assertIsNone(decode_payload(b"\x00" * 20))

    def test_firmware_matches(self):
        ino = (Path(__file__).parent / "firmware/halo_controller/halo_controller.ino").read_text()
        self.assertIn("static_assert(sizeof(Payload) == 38", ino)
        self.assertIn("{2, 3, 4, 5, 6, 7, 8, 9, 10}", ino)
        self.assertIn("INPUT_PULLUP", ino)
        self.assertIn("uint16_t buttons;", ino)


class EmulatorTests(unittest.TestCase):
    def test_edges_only_no_spam(self):
        be = FakeBackend(); em = ButtonEmulator(be)
        for _ in range(50):
            em.update(0b1)                       # W tenuto premuto per 50 pacchetti
        self.assertEqual(be.events, [("press", "w")])
        em.update(0b1 | 1 << 7)                  # + click sinistro
        em.update(1 << 7)                        # rilascio W
        em.update(1 << 8)                        # sx su, dx giu'
        em.update(0)
        self.assertEqual(be.events, [("press", "w"), ("press", "left"), ("release", "w"),
                                     ("release", "left"), ("press", "right"), ("release", "right")])

    def test_all_keys_and_release_all(self):
        be = FakeBackend(); em = ButtonEmulator(be)
        em.update(0x1FF | 0xFE00)                # bit oltre l'8 ignorati
        self.assertEqual([v for _, v in be.events], list("wsdaqer") + ["left", "right"])
        em.release_all()
        self.assertEqual(em.state, 0)
        self.assertEqual(sum(1 for e, _ in be.events if e == "release"), 9)
        self.assertTrue(em.recently_pressed("q"))
        self.assertFalse(em.recently_pressed("x"))


if __name__ == "__main__":
    unittest.main()
