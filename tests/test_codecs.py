"""Codecs against the independent encoders in omni.py and published check values."""

import ctypes
import random
import unittest

import omni
from omni import arr, lib


class Crc(unittest.TestCase):
    def test_check_values(self):
        L = lib()
        # The catalogue check values over "123456789".
        self.assertEqual(L.omni_crc8_d5(0, b'123456789', 9), 0xBC)        # CRC-8/DVB-S2
        self.assertEqual(L.omni_crc8_07(0, b'123456789', 9), 0xF4)        # CRC-8/SMBUS
        self.assertEqual(L.omni_crc16_xmodem(0, b'123456789', 9), 0x31C3)
        self.assertEqual(omni.crc8(b'123456789', 0xD5), 0xBC)
        self.assertEqual(omni.crc8(b'123456789', 0x07), 0xF4)
        self.assertEqual(omni.crc16_xmodem(b'123456789'), 0x31C3)


class Sbus(unittest.TestCase):
    def decode(self, frame):
        values = (ctypes.c_uint16 * 18)()
        meta = (ctypes.c_uint32 * 4)()
        r = lib().t_sbus_decode(bytes(frame), values, meta)
        return r, list(values), list(meta)

    def test_decode_reference_frames(self):
        rng = random.Random(1)
        for _ in range(200):
            ch = [rng.randrange(2048) for _ in range(16)]
            ch17, ch18, lost, fs = (rng.randrange(2) for _ in range(4))
            r, values, meta = self.decode(omni.sbus_frame(ch, ch17, ch18, lost, fs))
            self.assertEqual(r, omni.OK)
            self.assertEqual(values[:16], ch)
            self.assertEqual(values[16:18], [ch17, ch18])
            self.assertEqual(meta[0], omni.YES if fs else omni.NO)
            self.assertEqual(meta[1], omni.YES if lost else omni.NO)

    def test_sbus2_footers(self):
        for footer in (0x04, 0x14, 0x24, 0x34):
            r, _, meta = self.decode(omni.sbus_frame([992] * 16, footer=footer))
            self.assertEqual((r, meta[2], meta[3]), (omni.OK, footer, 1))
        r, _, _ = self.decode(omni.sbus_frame([992] * 16, footer=0x55))
        self.assertEqual(r, omni.E_RANGE)

    def test_encode_matches_reference(self):
        rng = random.Random(2)
        for _ in range(50):
            ch = [rng.randrange(2048) for _ in range(16)]
            out = (ctypes.c_uint8 * 25)()
            self.assertEqual(lib().omni_sbus_encode(arr(ctypes.c_uint16, ch), 0x0C, 0, out), omni.OK)
            self.assertEqual(bytes(out), omni.sbus_frame(ch, 0, 0, 1, 1))


class Ibus(unittest.TestCase):
    def test_14_and_18_channels(self):
        rng = random.Random(3)
        for variant in (0, 1):
            for _ in range(50):
                n = 18 if variant else 14
                ch = [rng.randrange(1000, 2001) for _ in range(n)]
                frame = omni.ibus_rc(ch, variant18=bool(variant))
                values = (ctypes.c_uint16 * 32)()
                present = ctypes.c_uint32()
                self.assertEqual(lib().t_ibus_rc_decode(frame, variant, values, ctypes.byref(present)), omni.OK)
                self.assertEqual(list(values[:n]), ch)
                self.assertEqual(present.value, (1 << n) - 1)
                out = (ctypes.c_uint8 * 32)()
                self.assertEqual(lib().omni_ibus_rc_encode(arr(ctypes.c_uint16, ch, 18), variant, out), omni.OK)
                self.assertEqual(bytes(out), frame)


class Dsm(unittest.TestCase):
    def channels(self, frame, resolution):
        values = (ctypes.c_uint16 * 32)()
        present = ctypes.c_uint32()
        r = lib().t_dsm_channels(bytes(frame), resolution, values, ctypes.byref(present))
        return r, list(values), present.value

    def test_both_resolutions(self):
        pairs11 = [(0, 1024), (1, 200), (2, 2047), (3, 0), (5, 1500), (11, 777)]
        r, values, present = self.channels(omni.dsm_frame(pairs11, 11), 11)
        self.assertEqual(r, omni.OK)
        self.assertEqual(present, sum(1 << c for c, _ in pairs11))
        for c, v in pairs11:
            self.assertEqual(values[c], v)
        pairs10 = [(0, 512), (1, 100), (4, 1023), (6, 1)]
        r, values, present = self.channels(omni.dsm_frame(pairs10, 10, system=0x01), 10)
        self.assertEqual(present, sum(1 << c for c, _ in pairs10))
        for c, v in pairs10:
            self.assertEqual(values[c], v)


class Dshot(unittest.TestCase):
    def test_known_frame(self):
        # Throttle 1046, no telemetry: 0x82C6 (the frame worked through in the DShot write-ups).
        self.assertEqual(omni.dshot_frame(1046), 0x82C6)
        self.assertEqual(lib().omni_dshot_frame(1046, False, False), 0x82C6)

    def test_frames_and_unpack(self):
        L = lib()
        out = (ctypes.c_uint32 * 3)()
        for value in list(range(0, 48)) + list(range(48, 2048, 37)) + [2047]:
            for telem in (False, True):
                for bidir in (False, True):
                    f = omni.dshot_frame(value, telem, bidir)
                    self.assertEqual(L.omni_dshot_frame(value, telem, bidir), f)
                    self.assertEqual(L.t_dshot_unpack(f, int(bidir), out), omni.OK)
                    self.assertEqual((out[0], out[1]), (value, int(telem)))
                    self.assertEqual(out[2], 0 if value == 0 else 1 if value < 48 else 2)
                    # The other convention's checksum is wrong (unless both agree, never: ~x != x).
                    self.assertEqual(L.t_dshot_unpack(f, int(not bidir), out), omni.E_RANGE)

    def test_reply_decode_from_edges(self):
        L = lib()
        hz = 48000000
        for rate in (300, 600):
            bit_ns = 1e6 / rate * 4 / 5
            for value in [0xFFF, 0x000, 0x123, 0xE05, 0x9AB, 0x7FF] + list(range(0, 4096, 97)):
                edges = omni.dshot_reply_edges(value, bit_ns)
                ticks = arr(ctypes.c_uint32, [int(t * hz // 1e9) + 1000 for t, _ in edges])
                levels = arr(ctypes.c_uint8, [lv for _, lv in edges])
                got = ctypes.c_uint16()
                bit_ticks = int(round(bit_ns * hz / 1e9))
                self.assertEqual(L.t_dshot_reply_edges(ticks, levels, len(edges), hz, bit_ticks, ctypes.byref(got)),
                                 omni.OK, (rate, hex(value)))
                self.assertEqual(got.value, value)

    def test_reply_levels_round_trip(self):
        L = lib()
        v = ctypes.c_uint16()
        for value in range(0, 4096, 13):
            levels = L.omni_dshot_reply_levels(value)
            self.assertEqual(L.omni_dshot_reply_unpack(levels, ctypes.byref(v)), omni.OK)
            self.assertEqual(v.value, value)
            self.assertEqual(L.omni_dshot_reply_unpack(levels ^ (1 << 7), ctypes.byref(v)), omni.E_RANGE)

    def test_receive_commands_from_edges(self):
        L = lib()
        hz = 48000000
        for rate in (150, 300, 600):
            for inverted in (False, True):
                frames = [omni.dshot_frame(v, t, inverted) for v, t in [(0, 0), (48, 0), (1046, 1), (2047, 0), (13, 1)]]
                period_ns = int(1e9 / rate * 1000 / 1000 * 40)       # frames 40 bit times apart
                edges = []
                for k, f in enumerate(frames):
                    edges += omni.dshot_edges(f, rate, start_ns=10000 + k * period_ns, inverted=inverted)
                ticks = arr(ctypes.c_uint32, [int(t * hz // 1e9) for t, _ in edges])
                levels = arr(ctypes.c_uint8, [lv for _, lv in edges])
                out = (ctypes.c_uint32 * 64)()
                n = L.t_dshot_rx(ticks, levels, len(edges), hz, out, 16)
                got = [tuple(out[4 * i:4 * i + 4]) for i in range(n)]
                # The first frame only establishes alignment.
                self.assertEqual([g[0] for g in got], frames[1:], (rate, inverted))
                for g in got:
                    self.assertEqual(g[1:], (rate, int(inverted), 1))


if __name__ == '__main__':
    unittest.main()
