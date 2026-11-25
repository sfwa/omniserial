"""SRXL2 against Spektrum's reference implementation (tests/third_party/srxl2, MIT).

The public reference contains only the device (slave) side, so the session is checked
differentially: the reference device and an omniserial port, configured alike, receive the same
scripted master traffic in lockstep and must answer it the same way; and channel data is decoded
by both.
"""

import ctypes
import os
import random
import subprocess
import unittest

import omni
from omni import Port, pin

DEVICE = 0x30
UID = 0x0A0B0C0D


def reference():
    out = os.path.join(omni.BUILD, 'libsrxl2_ref.so')
    srcs = [os.path.join(omni.ROOT, 'tests', 'third_party', 'srxl2', 'spm_srxl.c'),
            os.path.join(omni.ROOT, 'tests', 'srxl2_ref.c')]
    if not os.path.exists(out) or os.path.getmtime(out) < max(os.path.getmtime(s) for s in srcs):
        os.makedirs(omni.BUILD, exist_ok=True)
        subprocess.check_call([omni.CC, '-std=c11', '-O1', '-w', '-fPIC', '-shared',
                               '-I' + os.path.join(omni.ROOT, 'tests', 'third_party', 'srxl2')] + srcs + ['-o', out])
    lib = ctypes.CDLL(out)
    lib.ref_init.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint32, ctypes.c_uint8]
    lib.ref_feed.argtypes = [ctypes.c_char_p, ctypes.c_int]
    lib.ref_run.argtypes = [ctypes.c_int]
    lib.ref_take.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_int]
    lib.ref_baud.restype = ctypes.c_uint32
    lib.ref_channels.argtypes = [ctypes.POINTER(ctypes.c_uint16), ctypes.POINTER(ctypes.c_int8),
                                 ctypes.POINTER(ctypes.c_uint16)]
    lib.ref_channels.restype = ctypes.c_uint32
    return lib


def packets(data):
    out = []
    i = 0
    while i + 3 <= len(data):
        n = data[i + 2]
        out.append(bytes(data[i:i + n]))
        i += n
    return out


class Lockstep:
    """A scripted master, an omniserial port and the reference device on one wire."""

    def __init__(self, device=DEVICE, configured=True):
        omni.reset()
        self.port = Port(rx_pin=0, tx_pin=pin('C', 6, 7), timer=0, timer_pin=0,
                         protocol=omni.SRXL2 if configured else omni.PROTO_NONE, srxl2_policy=omni.SRXL2_DEVICE,
                         srxl2_id=device, srxl2_uid=UID)
        assert self.port.result == omni.OK
        self.ref = reference()
        self.ref.ref_init(device, 10, 0, UID, 1)
        self.t = 0
        self.master_baud = 115200
        self.log = {'omni': [], 'ref': []}

    def send(self, data):
        u = self.port.uart()
        if u['on'] and u['baud'] == self.master_baud:
            self.port.rx(data, omni.RX_IDLE)
        if self.ref.ref_baud() == self.master_baud:
            self.ref.ref_feed(data, len(data))

    def run(self, ms):
        buf = (ctypes.c_uint8 * 8192)()
        for _ in range(ms):
            self.t += 1
            self.port.poll(self.t)
            self.ref.ref_run(1)
            mine = self.port.take_tx()
            self.port.tx_done()
            n = self.ref.ref_take(buf, 8192)
            for who, data in (('omni', mine), ('ref', bytes(buf[:n]))):
                for p in packets(data):
                    self.log[who].append((self.t, p))

    def since(self, who, t):
        return [p for (when, p) in self.log[who] if when > t]


class Handshake(unittest.TestCase):
    def test_announce_matches_reference(self):
        b = Lockstep()
        b.run(300)
        first = {who: b.log[who][0] for who in b.log}
        self.assertEqual(first['omni'][1], first['ref'][1])        # identical bytes
        self.assertEqual(first['omni'][1][4], 0)                   # to device 0: an announcement
        for who in b.log:
            self.assertGreaterEqual(first[who][0], 50, who)
            self.assertLessEqual(first[who][0], 52, who)
        times = [w for w, _ in b.log['omni']]
        self.assertEqual(len(times), 4, times)
        for got, want in zip(times, (50, 100, 150, 200)):
            self.assertLessEqual(abs(got - want), 2, times)

    def test_reply_to_master_matches_reference(self):
        b = Lockstep()
        b.run(300)
        t = b.t
        # The reference treats its own announcement as the answer to a master's first poll and
        # answers the next; the port answers every poll.  Poll twice, as a master does.
        for _ in range(2):
            b.send(omni.srxl2_handshake(0x10, DEVICE))
            b.run(5)
        mine = [p for p in b.since('omni', t) if p[4] == 0x10]
        ref = [p for p in b.since('ref', t) if p[4] == 0x10]
        self.assertEqual(len(mine), 2)
        self.assertTrue(ref)
        self.assertEqual(mine[0], ref[0])

    def test_handshake_to_other_device_ignored(self):
        b = Lockstep()
        b.run(300)
        t = b.t
        b.send(omni.srxl2_handshake(0x10, 0x60))
        b.run(5)
        self.assertEqual(b.since('omni', t), [])
        self.assertEqual([p for p in b.since('ref', t) if p[4] == 0x10], [])

    def test_broadcast_sets_baud_and_silence_restores(self):
        b = Lockstep()
        b.run(300)
        b.send(omni.srxl2_handshake(0x10, DEVICE))
        b.run(2)
        b.send(omni.srxl2_handshake(0x10, 0xFF, baud=1))
        b.run(2)
        self.assertEqual(b.port.uart()['baud'], 400000)
        self.assertEqual(b.ref.ref_baud(), 400000)
        b.run(60)
        self.assertEqual(b.port.uart()['baud'], 115200)
        self.assertEqual(b.ref.ref_baud(), 115200)

    def test_broadcast_without_fast_bit_stays_slow(self):
        b = Lockstep()
        b.run(300)
        b.send(omni.srxl2_handshake(0x10, 0xFF, baud=0))
        b.run(2)
        self.assertEqual(b.port.uart()['baud'], 115200)
        self.assertEqual(b.ref.ref_baud(), 115200)

    def test_running_bus_suppresses_announce(self):
        b = Lockstep()
        ctrl = omni.srxl2_channels([], 0)
        for _ in range(40):
            b.send(ctrl)
            b.run(11)
        self.assertEqual(b.log['omni'], [])
        self.assertEqual(b.log['ref'], [])

    def test_silent_master_restarts_handshake(self):
        b = Lockstep()
        ctrl = omni.srxl2_channels([], 0)
        for _ in range(10):
            b.send(ctrl)
            b.run(11)
        t = b.t
        b.run(200)
        mine, ref = b.since('omni', t), b.since('ref', t)
        self.assertTrue(mine and ref)
        self.assertEqual(mine[0], ref[0])
        first = {who: min(w for w, _ in b.log[who] if w > t) for who in b.log}
        self.assertLessEqual(abs(first['omni'] - first['ref']), 2, first)

    def test_unit_id_not_zero_does_not_announce(self):
        b = Lockstep(device=0x41)
        b.run(400)
        self.assertEqual(b.log['omni'], [])
        self.assertEqual(b.log['ref'], [])

    def test_detected_bus_joins_without_announcing(self):
        """Not configured as SRXL2: the port never announces, and joins when it hears a handshake
        for it while scanning (the reference, always configured, has no such mode)."""
        b = Lockstep(configured=False)
        b.run(300)
        self.assertEqual(b.log['omni'], [])
        t = b.t
        # A master polling for this device, as during its start-up, while the port scans.
        for _ in range(60):
            b.send(omni.srxl2_handshake(0x10, DEVICE))
            b.run(5)
        mine = [p for p in b.since('omni', t) if p[4] == 0x10]
        ref = [p for p in b.since('ref', t) if p[4] == 0x10]
        self.assertTrue(mine)
        self.assertEqual(mine[0], ref[0])
        self.assertEqual([p for _, p in b.log['omni'] if p[4] == 0], [])
        self.assertEqual(b.port.status()['protocol'], omni.SRXL2)

    def test_bad_crc_ignored(self):
        b = Lockstep()
        b.run(300)
        t = b.t
        p = bytearray(omni.srxl2_handshake(0x10, DEVICE))
        p[-1] ^= 1
        b.send(bytes(p))
        b.run(5)
        replies = {who: [q for q in b.since(who, t) if q[4] != 0] for who in b.log}
        self.assertEqual(replies, {'omni': [], 'ref': []})


class Channels(unittest.TestCase):
    def test_channel_data_decoded_alike(self):
        b = Lockstep()
        b.run(300)
        rng = random.Random(5)
        for _ in range(100):
            mask = rng.randrange(1, 1 << 32)
            n = bin(mask).count('1')
            values = [rng.randrange(65536) & ~3 for _ in range(n)]
            rssi = rng.randrange(-100, 100)
            losses = rng.randrange(65536)
            b.send(omni.srxl2_channels(values, mask, rssi=rssi, losses=losses))
            b.run(1)
            ref_values = (ctypes.c_uint16 * 32)()
            r_rssi, r_losses = ctypes.c_int8(), ctypes.c_uint16()
            ref_mask = b.ref.ref_channels(ref_values, ctypes.byref(r_rssi), ctypes.byref(r_losses))
            present, mine, meta = b.port.channels()
            self.assertEqual(present, ref_mask)
            for i in range(32):
                if present & (1 << i):
                    self.assertEqual(mine[i], ref_values[i], i)
            self.assertEqual(r_rssi.value, rssi)

    def test_telemetry_slot_answered(self):
        b = Lockstep()
        b.run(300)
        b.send(omni.srxl2_handshake(0x10, DEVICE))
        b.run(3)
        t = b.t
        b.port.L.t_srxl2_telemetry(0, bytes([0x7E]) + bytes(range(1, 16)))
        b.send(omni.srxl2_channels([32768], 1, reply_id=DEVICE))
        b.run(2)
        mine = [p for p in b.since('omni', t) if p[1] == 0x80]
        ref = [p for p in b.since('ref', t) if p[1] == 0x80]
        self.assertEqual(len(mine), 1)
        self.assertEqual(mine[0], omni.srxl2_packet(0x80, bytes([0xFF, 0x7E]) + bytes(range(1, 16))))
        # The reference answers the slot too (with its own empty telemetry: no sensors configured).
        self.assertTrue(ref)
        self.assertEqual(len(ref[0]), len(mine[0]))


if __name__ == '__main__':
    unittest.main()
