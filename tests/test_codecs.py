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
        self.assertEqual(L.omni_crc8_2f(0xFF, b'123456789', 9) ^ 0xFF, 0xDF)   # CRC-8/AUTOSAR
        self.assertEqual(L.omni_crc8_2f(0, b'123456789', 9), omni.crc8(b'123456789', 0x2F, 0))
        self.assertEqual(L.omni_crc16_xmodem(0, b'123456789', 9), 0x31C3)
        self.assertEqual(omni.crc8(b'123456789', 0xD5), 0xBC)
        self.assertEqual(omni.crc8(b'123456789', 0x07), 0xF4)
        self.assertEqual(omni.crc8(b'123456789', 0x2F, 0xFF) ^ 0xFF, 0xDF)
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


class Fourpm(unittest.TestCase):
    def test_cmd_pack_and_unpack(self):
        L = lib()
        raw = (ctypes.c_uint8 * 3)()
        out = (ctypes.c_uint32 * 4)()
        for mode in range(4):
            for direction in (0, 1):
                for seq in (0, 1):
                    for value in (0, 1, 0x123, 0x7FF, 0xAAA, 0xD5A, 0xEA5, 0xFFF):
                        L.t_fourpm_pack_cmd(mode, direction, seq, value, raw)
                        ref = omni.fourpm_cmd(mode, value, dir=direction, seq=seq)
                        self.assertEqual(bytes(raw), ref)
                        self.assertEqual(L.t_fourpm_unpack_cmd(ref, out), omni.OK)
                        self.assertEqual(tuple(out), (mode, direction, seq, value))
        # Every single-bit flip in a command frame fails CRC-8/0x2F.
        ref = omni.fourpm_cmd(omni.FOURPM_MODE_DUTY, 0x5A3, dir=1, seq=1)
        for byte_i in range(3):
            for bit in range(8):
                bad = bytearray(ref)
                bad[byte_i] ^= 1 << bit
                self.assertEqual(L.t_fourpm_unpack_cmd(bytes(bad), out), omni.E_RANGE, (byte_i, bit))

    def test_telem_pack_unpack_and_period(self):
        L = lib()
        self.assertEqual(L.omni_fourpm_encode_period(0), 0xFFF)
        self.assertEqual(L.omni_fourpm_encode_period(70000), 0xFFF)
        self.assertEqual(L.omni_fourpm_decode_period(0xFFF), 0)
        self.assertEqual(L.omni_fourpm_erpm(0), 0)
        self.assertEqual(L.omni_fourpm_erpm(1000), 600)
        for p in [1, 10, 100, 511]:
            code = L.omni_fourpm_encode_period(p)
            self.assertEqual(L.omni_fourpm_decode_period(code), p)
        prev = 0
        for p in [512, 1000, 2500, 10000, 32000, 65000]:
            code = L.omni_fourpm_encode_period(p)
            dec = L.omni_fourpm_decode_period(code)
            self.assertGreaterEqual(dec, prev)
            self.assertLessEqual(abs(dec - p), p // 256 + 1)
            prev = dec

        raw = (ctypes.c_uint8 * 4)()
        out = (ctypes.c_uint32 * 5)()
        for fault in (0, 1):
            for aux_id in range(8):
                for period_code, aux_val in ((0xFFF, 0x00), (0x2A5, 0x3E), (0xC00, 0xFF), (0x001, 0x55)):
                    L.t_fourpm_pack_telem(fault, aux_id, aux_val, period_code, raw)
                    ref = omni.fourpm_telem(period_code, aux_id=aux_id, aux_val=aux_val, fault=fault)
                    self.assertEqual(bytes(raw), ref)
                    self.assertEqual(L.t_fourpm_unpack_telem(ref, out), omni.OK)
                    expect_us = L.omni_fourpm_decode_period(period_code)
                    self.assertEqual(tuple(out), (fault, aux_id, aux_val, period_code, expect_us))
        # Every single-bit flip in a telemetry frame fails CRC-8/0x2F.
        ref = omni.fourpm_telem(0x2A5, aux_id=5, aux_val=0xA3, fault=1)
        for byte_i in range(4):
            for bit in range(8):
                bad = bytearray(ref)
                bad[byte_i] ^= 1 << bit
                self.assertEqual(L.t_fourpm_unpack_telem(bytes(bad), out), omni.E_RANGE, (byte_i, bit))

    def test_timing_and_all_byte_values_round_trip(self):
        L = lib()
        t_out = (ctypes.c_uint32 * 7)()
        for hz in (240000000, 200000000, 48000000, 20000000):
            for scale in (1, 2, 4, 16):
                self.assertEqual(L.t_fourpm_timing(hz, scale, t_out), omni.OK, (hz, scale))
                self.assertGreater(t_out[0], t_out[4])
                self.assertLess(t_out[5], t_out[0])
                self.assertGreater(t_out[6], t_out[0])
        self.assertEqual(L.t_fourpm_timing(8000000, 1, t_out), omni.E_RANGE)
        self.assertEqual(L.t_fourpm_timing(240000000, 0, t_out), omni.E_ARGUMENT)
        self.assertEqual(L.t_fourpm_timing(240000000, 17, t_out), omni.E_ARGUMENT)

        # Every byte value 0x00..0xFF through encode_intervals -> cumulative edges -> decode_edges.
        hz = 240000000
        iv = (ctypes.c_uint32 * 17)()
        decoded = (ctypes.c_uint8 * 4)()
        for b in range(256):
            frame = omni.fourpm_cmd(b & 3, (b << 4) | (b & 0xF), dir=(b >> 2) & 1, seq=(b >> 3) & 1)
            self.assertEqual(L.t_fourpm_encode_intervals(hz, 1, frame, 3, iv), omni.OK)
            ts = [500]
            for d in iv[:13]:
                ts.append((ts[-1] + d) & 0xFFFFFFFF)
            lv = [k & 1 for k in range(14)]
            self.assertEqual(
                L.t_fourpm_decode_edges(arr(ctypes.c_uint32, ts), arr(ctypes.c_uint8, lv), None, 14, hz, 32, 1, decoded, 3),
                omni.OK, b)
            self.assertEqual(bytes(decoded[:3]), frame)

    def test_decode_edges_drift_and_16bit_wrap(self):
        L = lib()
        decoded = (ctypes.c_uint8 * 4)()
        frames = [
            omni.fourpm_cmd(omni.FOURPM_MODE_DUTY, 2048, dir=1, seq=0),
            omni.fourpm_cmd(omni.FOURPM_MODE_CONTROL, 0xEA5, dir=0, seq=1),
            omni.fourpm_telem(0xFFF, aux_id=0, aux_val=0x00, fault=0),
            omni.fourpm_telem(0x2A5, aux_id=2, aux_val=0x60, fault=1),
            omni.fourpm_telem(0x7FF, aux_id=7, aux_val=0xFF, fault=1),
        ]
        for hz, bits, start_tick in ((240000000, 32, 1000), (240000000, 16, 0xFF80), (48000000, 32, 500),
                                     (20000000, 32, 100)):
            mask = (1 << bits) - 1
            for scale in (1, 2, 16) if hz >= 48000000 else (1, 4):
                for drift in (0.85, 0.88, 0.95, 1.0, 1.05, 1.12, 1.15):
                    for fr in frames:
                        edges = omni.fourpm_edges(fr, start_ns=0, scale=scale, drift=drift)
                        ticks = arr(ctypes.c_uint32, [(start_tick + int(round(t * hz / 1e9))) & mask for t, _ in edges])
                        levels = arr(ctypes.c_uint8, [lv for _, lv in edges])
                        r = L.t_fourpm_decode_edges(ticks, levels, None, len(edges), hz, bits, scale, decoded, len(fr))
                        self.assertEqual(r, omni.OK, (hz, bits, scale, drift, fr.hex()))
                        self.assertEqual(bytes(decoded[:len(fr)]), fr)

        # Reject out-of-range sync drift, wrong length, wrong level, discontinuity, bad CRC, bad symbol.
        hz = 240000000
        fr = omni.fourpm_telem(0x2A5, aux_id=1, aux_val=55, fault=0)
        for bad_drift in (0.70, 1.35):
            edges = omni.fourpm_edges(fr, scale=1, drift=bad_drift)
            ticks = arr(ctypes.c_uint32, [int(round(t * hz / 1e9)) for t, _ in edges])
            levels = arr(ctypes.c_uint8, [lv for _, lv in edges])
            self.assertEqual(L.t_fourpm_decode_edges(ticks, levels, None, len(edges), hz, 32, 1, decoded, 4), omni.E_RANGE)

        edges = omni.fourpm_edges(fr, scale=1, drift=1.0)
        ticks = [int(round(t * hz / 1e9)) for t, _ in edges]
        levels = [lv for _, lv in edges]
        # Truncated
        self.assertEqual(L.t_fourpm_decode_edges(arr(ctypes.c_uint32, ticks[:-1]), arr(ctypes.c_uint8, levels[:-1]),
                                               None, 17, hz, 32, 1, decoded, 4), omni.E_RANGE)
        # Wrong starting level (1 instead of 0)
        inv_levels = [lv ^ 1 for lv in levels]
        self.assertEqual(L.t_fourpm_decode_edges(arr(ctypes.c_uint32, ticks), arr(ctypes.c_uint8, inv_levels),
                                               None, 18, hz, 32, 1, decoded, 4), omni.E_RANGE)
        # Interior discontinuity
        flags = [0] * 18
        flags[5] = omni.EDGE_DISCONTINUITY
        self.assertEqual(L.t_fourpm_decode_edges(arr(ctypes.c_uint32, ticks), arr(ctypes.c_uint8, levels),
                                               arr(ctypes.c_uint8, flags), 18, hz, 32, 1, decoded, 4), omni.E_RANGE)
        # Symbol interval below 2*s/8 (bin underflow)
        bad_ticks = list(ticks)
        bad_ticks[2] = bad_ticks[1] + 50
        self.assertEqual(L.t_fourpm_decode_edges(arr(ctypes.c_uint32, bad_ticks), arr(ctypes.c_uint8, levels),
                                               None, 18, hz, 32, 1, decoded, 4), omni.E_RANGE)
        # Bad CRC
        bad_fr = bytearray(fr)
        bad_fr[3] ^= 1
        bad_edges = omni.fourpm_edges(bytes(bad_fr), scale=1, drift=1.0)
        self.assertEqual(L.t_fourpm_decode_edges(
            arr(ctypes.c_uint32, [int(round(t * hz / 1e9)) for t, _ in bad_edges]),
            arr(ctypes.c_uint8, [lv for _, lv in bad_edges]), None, 18, hz, 32, 1, decoded, 4), omni.E_RANGE)

    def test_streaming_rx_interleaved_and_recovery(self):
        L = lib()
        c0 = omni.fourpm_cmd(omni.FOURPM_MODE_DUTY, 1234, dir=0, seq=0)
        t0 = omni.fourpm_telem(0x2A5, aux_id=1, aux_val=48, fault=0)
        c1 = omni.fourpm_cmd(omni.FOURPM_MODE_BRAKE, 500, dir=1, seq=1)
        t1 = omni.fourpm_telem(0x310, aux_id=2, aux_val=96, fault=1)
        # Interleaved FC CMD + minimum 4.0 us turnaround + drifted ESC TELEM.
        for hz, bits in ((20000000, 32), (240000000, 32), (240000000, 16)):
            mask = (1 << bits) - 1
            edges = []
            e = omni.fourpm_edges(c0, start_ns=10000, scale=1, drift=1.0)
            edges += e
            e = omni.fourpm_edges(t0, start_ns=e[-1][0] + 4000, scale=1, drift=1.10)
            edges += e
            e = omni.fourpm_edges(c1, start_ns=e[-1][0] + 50000, scale=1, drift=1.0)
            edges += e
            e = omni.fourpm_edges(t1, start_ns=e[-1][0] + 4000, scale=1, drift=0.90)
            edges += e
            ticks = arr(ctypes.c_uint32, [(0xFF90 + int(round(t * hz / 1e9))) & mask for t, _ in edges])
            levels = arr(ctypes.c_uint8, [lv for _, lv in edges])
            out = (ctypes.c_uint32 * (7 * 8))()
            diag = (ctypes.c_uint32 * 4)()
            n = L.t_fourpm_rx(ticks, levels, None, len(edges), hz, bits, 1, out, 8, diag)
            self.assertEqual(n, 4, (hz, bits))
            self.assertEqual(tuple(diag), (4, 0, 0, 0), (hz, bits))
            expect = [(omni.FOURPM_KIND_CMD, c0), (omni.FOURPM_KIND_TELEM, t0),
                      (omni.FOURPM_KIND_CMD, c1), (omni.FOURPM_KIND_TELEM, t1)]
            for idx, (kind, raw) in enumerate(expect):
                rec = list(out[7 * idx:7 * idx + 7])
                self.assertEqual((rec[0], rec[1], rec[2]), (kind, 1, 1))
                self.assertEqual(bytes(rec[3:3 + len(raw)]), raw)

        # Bad CRC, truncated burst, and discontinuity recovery.
        hz = 48000000
        bad_c = bytearray(c0)
        bad_c[2] ^= 0x80
        e_bad = omni.fourpm_edges(bytes(bad_c), start_ns=10000)
        e_trunc = omni.fourpm_edges(c1, start_ns=e_bad[-1][0] + 20000)[:8]
        e_disc = omni.fourpm_edges(c0, start_ns=e_trunc[-1][0] + 20000)
        e_ok = omni.fourpm_edges(t1, start_ns=e_disc[-1][0] + 20000)
        edges = e_bad + e_trunc + e_disc + e_ok
        flags = [0] * len(edges)
        flags[len(e_bad) + len(e_trunc) + 4] = omni.EDGE_DISCONTINUITY
        ticks = arr(ctypes.c_uint32, [int(round(t * hz / 1e9)) for t, _ in edges])
        levels = arr(ctypes.c_uint8, [lv for _, lv in edges])
        out = (ctypes.c_uint32 * (7 * 8))()
        diag = (ctypes.c_uint32 * 4)()
        n = L.t_fourpm_rx(ticks, levels, arr(ctypes.c_uint8, flags), len(edges), hz, 32, 1, out, 8, diag)
        self.assertEqual(n, 2)                                      # bad_c (crc_ok=0) + e_ok (crc_ok=1)
        self.assertEqual(out[2], 0)
        self.assertEqual((out[7], out[9]), (omni.FOURPM_KIND_TELEM, 1))
        self.assertEqual(bytes(out[10:14]), t1)
        self.assertEqual(diag[0], 1)                                # valid frames
        self.assertGreaterEqual(diag[1], 1)                         # framing errors (truncated)
        self.assertEqual(diag[2], 1)                                # checksum errors
        self.assertEqual(diag[3], 1)                                # discontinuities


if __name__ == '__main__':
    unittest.main()
