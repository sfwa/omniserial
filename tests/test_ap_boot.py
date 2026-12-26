"""The ArduPilot (PX4) bootloader protocol (src/ap_boot.c): the codec against the wire format, and
the sessions against a model of the bootloader (tests/host_hal.c)."""

import ctypes
import unittest
import zlib

import omni
L = omni.lib()


def buf(n):
    return (ctypes.c_uint8 * n)()


def raw_crc(data, state=0):
    """CRC-32, reflected 0xEDB88320, no inversion on the way in or out: zlib's with both undone."""
    return ~zlib.crc32(data, ~state & 0xFFFFFFFF) & 0xFFFFFFFF


def image_crc(image, fw_size):
    padded = image + b'\xff' * (-len(image) % 4)
    return raw_crc(padded + b'\xff' * (fw_size - len(padded)))


BOARD_ID = 1062                         # any number: the bootloader reports what it was built with


class Codec(unittest.TestCase):
    def test_commands(self):
        out = buf(260)
        self.assertEqual(L.t_ap_command(0x21, out), 2)
        self.assertEqual(bytes(out[:2]), b'\x21\x20')
        self.assertEqual(L.t_ap_get_device(2, out), 3)
        self.assertEqual(bytes(out[:3]), b'\x22\x02\x20')
        self.assertEqual(L.t_ap_set_baud(921600, out), 6)
        self.assertEqual(bytes(out[:6]), b'\x33' + (921600).to_bytes(4, 'little') + b'\x20')

    def test_prog_multi(self):
        out = buf(260)
        data = bytes(range(252))
        self.assertEqual(L.t_ap_prog_multi(data, 252, out), 255)
        self.assertEqual(bytes(out[:255]), b'\x27\xfc' + data + b'\x20')
        for n in (0, 3, 256):
            self.assertEqual(L.t_ap_prog_multi(bytes(256), n, out), 0, n)

    def test_reply(self):
        data, status = buf(4), buf(1)
        good = (0x12345678).to_bytes(4, 'little') + b'\x12\x10'
        self.assertEqual(L.t_ap_reply(good, 6, 4, data, status), omni.OK)
        self.assertEqual(bytes(data), good[:4])
        self.assertEqual(L.t_ap_reply(b'\x12\x13', 2, 4, data, status), omni.E_RANGE)   # refused
        self.assertEqual(status[0], 0x13)
        self.assertEqual(L.t_ap_reply(b'\x12\x11', 2, 0, data, status), omni.E_RANGE)   # failed
        self.assertEqual(status[0], 0x11)
        for bad in (good[:-1], good[:4] + b'\x10\x12', b'\x00' + good):
            self.assertEqual(L.t_ap_reply(bad, len(bad), 4, data, status), omni.E_RANGE, bad.hex())

    def test_image_crc(self):
        image = bytes((i * 31 + 7) & 0xFF for i in range(1001))     # not a multiple of 4
        self.assertEqual(L.t_ap_image_crc(image, len(image), 4096), image_crc(image, 4096))
        self.assertEqual(L.t_ap_image_crc(b'', 0, 64), raw_crc(b'\xff' * 64))


class Bootloader(unittest.TestCase):
    """Against the model: board 1062, 128 KB of application flash."""

    FW_SIZE = 128 * 1024

    def setUp(self):
        L.host_link_emulate(BOARD_ID, self.FW_SIZE, 0)
        self.assertEqual(L.t_ap_attach(), omni.OK)

    def tearDown(self):
        L.host_link_off()

    def flash(self, at, n):
        out = buf(n)
        L.host_link_flash_get(at, out, n)
        return bytes(out)

    def test_sync_and_identify(self):
        self.assertEqual(L.t_ap_sync(1000), omni.OK)
        self.assertEqual(L.host_link_baud(), 115200)
        out = (ctypes.c_uint32 * 4)()
        self.assertEqual(L.t_ap_identify(out), omni.OK)
        self.assertEqual(list(out), [5, BOARD_ID, 0, self.FW_SIZE])

    def test_sync_retries_until_it_answers(self):
        L.host_link_emulate(BOARD_ID, self.FW_SIZE, 5)                # still resetting
        self.assertEqual(L.t_ap_sync(1000), omni.OK)
        self.assertEqual(L.host_link_exchanges(), 6)
        L.host_link_off()
        self.assertEqual(L.t_ap_sync(500), omni.E_TIMEOUT)            # nothing there
        self.assertEqual(L.host_link_exchanges(), 10)                 # every 50 ms

    def test_sync_through_an_application_still_talking(self):
        """Noise ends an attempt at once, so it must count for the time it took and no more."""
        L.host_link_chatter(500)                                      # 0.17 s of it at 115200
        self.assertEqual(L.t_ap_sync(1000), omni.OK)
        self.assertEqual(L.host_link_exchanges(), 501)
        L.host_link_chatter(1 << 30)                                  # and it does give up
        self.assertEqual(L.t_ap_sync(1000), omni.E_TIMEOUT)
        self.assertAlmostEqual((L.host_link_exchanges() - 501) * 40 / 115200, 1.0, delta=0.01)

    def test_sync_gives_up_in_time_however_noise_comes(self):
        """Noise that comes late, or stops after a byte, costs far more than its bytes' time."""
        for after_us, n in ((40000, 0), (40000, 1), (49000, 1), (0, 1), (10000, 2), (0, 0)):
            with self.subTest(after_us=after_us, bytes=n):
                L.host_link_emulate(BOARD_ID, self.FW_SIZE, 0)
                L.host_link_chatter(1 << 30)
                L.host_link_chatter_late(after_us, n)
                self.assertEqual(L.t_ap_sync(1000), omni.E_TIMEOUT)
                spent = L.host_link_spent_us() / 1e6
                self.assertGreater(spent, 0.99)
                self.assertLess(spent, 1.06)                          # one attempt over, at most

    def test_reflash(self):
        image = bytes((i * 7 + 3) & 0xFF for i in range(70001))       # odd length: padded
        self.assertEqual(L.t_ap_sync(1000), omni.OK)
        self.assertEqual(L.t_ap_flash(image, len(image), self.FW_SIZE), omni.OK)
        self.assertEqual(L.host_link_erases(), 1)
        self.assertEqual(L.host_link_programs(), (len(image) + 251) // 252)
        self.assertLessEqual(L.host_link_max_sent(), 255)
        self.assertEqual(self.flash(32, len(image) - 32), image[32:])
        self.assertEqual(self.flash(0, 32), b'\xff' * 32)              # held back until it boots
        self.assertEqual(L.t_ap_boot(), omni.OK)
        self.assertTrue(L.host_link_booted())
        self.assertEqual(self.flash(0, len(image)), image)
        self.assertEqual(self.flash(len(image), 3), b'\xff' * 3)

    def test_crc_catches_a_bad_cell(self):
        L.host_link_stuck(5000, 0x10)
        image = bytes(8192)
        self.assertEqual(L.t_ap_sync(1000), omni.OK)
        self.assertEqual(L.t_ap_flash(image, len(image), self.FW_SIZE), omni.E_VERIFY)

    def test_image_too_large(self):
        self.assertEqual(L.t_ap_flash(bytes(16), self.FW_SIZE + 4, self.FW_SIZE), omni.E_SPACE)
        self.assertEqual(L.host_link_erases(), 0)

    def test_program_without_erase_fails(self):
        L.host_link_flash_set(0x1000, bytes(256), 256)
        self.assertEqual(L.t_ap_sync(1000), omni.OK)
        crc = ctypes.c_uint32()
        self.assertEqual(L.t_ap_get_crc(ctypes.byref(crc)), omni.OK)
        self.assertEqual(crc.value, raw_crc(b'\xff' * 0x1000 + bytes(256) + b'\xff' * (self.FW_SIZE - 0x1100)))
        # Programming over it, as the address runs on past the first 4 KB.
        self.assertEqual(L.t_ap_program(b'\xff' * 0x1000, 0x1000), omni.OK)
        self.assertEqual(L.t_ap_program(b'\xa5' * 8, 8), omni.E_RANGE)   # FAILED: 0 & 0xA5 is 0


if __name__ == '__main__':
    unittest.main()
