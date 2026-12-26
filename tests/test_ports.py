"""Ports end to end: detection on a simulated wire, sessions, outputs and resource checks."""

import unittest

import omni
from omni import Line, Port, pin, run_line

SBUS_LINE = dict(baud=100000, parity=omni.PARITY_EVEN, stop_bits=2, invert=1)
PLAIN = dict(parity=omni.PARITY_NONE, stop_bits=1, invert=0)


def ev_types(events):
    return [e[0] for e in events]


def detections(events):
    return [(e[3], e[4]) for e in events if e[0] == omni.EV_DETECTION]


class Detection(unittest.TestCase):
    def setUp(self):
        omni.reset()

    def rc_input(self, **kw):
        p = Port(**kw)
        self.assertEqual(p.result, omni.OK)
        return p

    def test_sbus(self):
        p = self.rc_input()
        line = Line(p, **SBUS_LINE)
        ch = [172 + 100 * i for i in range(16)]
        for t in range(0, 2000, 14):
            line.send(t * 1000000, omni.sbus_frame(ch, ch17=1))
        run_line(p, line, 2000)
        s = p.status()
        self.assertEqual((s['detection'], s['protocol'], s['link']), (omni.IDENTIFIED, omni.SBUS, omni.LINK_UP))
        self.assertEqual(s['baud'], 100000)
        present, values, meta = p.channels()
        self.assertEqual(values[:16], ch)
        self.assertEqual(values[16], 1)
        self.assertEqual(present, (1 << 18) - 1)
        self.assertEqual(meta[0], omni.ENC_SBUS)
        self.assertEqual(meta[2], omni.NO)
        self.assertEqual(p.uart()['invert'], 1)
        self.assertEqual(p.take_tx(), b'')          # a receiver input never transmits SBUS

    def test_sbus_through_board_inverter(self):
        """A fixed inverter on the board: the USART must not invert again."""
        p = self.rc_input(flags=omni.HW_INVERTED)
        line = Line(p, hw_inverted=1, **SBUS_LINE)
        for t in range(0, 1500, 7):
            line.send(t * 1000000, omni.sbus_frame([992] * 16))
        run_line(p, line, 1500)
        self.assertEqual(p.status()['protocol'], omni.SBUS)
        self.assertEqual(p.status()['detection'], omni.IDENTIFIED)
        self.assertEqual(p.uart()['invert'], 0)

    def test_sbus_failsafe_counts_as_evidence(self):
        p = self.rc_input()
        line = Line(p, **SBUS_LINE)
        for t in range(0, 1500, 14):
            line.send(t * 1000000, omni.sbus_frame([992] * 16, frame_lost=1, failsafe=1))
        run_line(p, line, 1500)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection'], s['failsafe'], s['frame_lost']),
                         (omni.SBUS, omni.IDENTIFIED, omni.YES, omni.YES))

    def test_fast_sbus(self):
        p = self.rc_input()
        line = Line(p, **dict(SBUS_LINE, baud=200000))
        for t in range(0, 2000, 7):
            line.send(t * 1000000, omni.sbus_frame([1000] * 16))
        run_line(p, line, 2000)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection'], s['baud']), (omni.SBUS, omni.IDENTIFIED, 200000))

    def test_crsf_and_elrs_rates(self):
        for baud in (416666, 420000):
            omni.reset()
            p = self.rc_input()
            line = Line(p, baud=baud, **PLAIN)
            ch = [992 + i for i in range(16)]
            for t in range(0, 1500, 4):
                line.send(t * 1000000, omni.crsf_channels(ch))
                if t % 100 == 0:
                    line.send(t * 1000000 + 500000, omni.crsf_frame(0x14, bytes([60, 0, 100, 0xF6, 0, 2, 3, 70, 90, 5])))
            evs = run_line(p, line, 1500)
            s = p.status()
            self.assertEqual((s['protocol'], s['detection']), (omni.CRSF, omni.IDENTIFIED), baud)
            present, values, meta = p.channels()
            self.assertEqual(values[:16], ch)
            self.assertEqual(meta[0], omni.ENC_CRSF)
            links = [e for e in evs if e[0] == omni.EV_CRSF_LINK]
            self.assertTrue(links)
            self.assertEqual(links[-1][3:8], (60, 100, -10, 2, 90))

    def test_ibus(self):
        p = self.rc_input()
        line = Line(p, baud=115200, **PLAIN)
        ch = [1000 + 50 * i for i in range(14)]
        for t in range(0, 1500, 7):
            line.send(t * 1000000, omni.ibus_rc(ch))
        run_line(p, line, 1500)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection']), (omni.IBUS_RC, omni.IDENTIFIED))
        self.assertEqual(p.channels()[1][:14], ch)

    def test_edge_timing_names_the_rate(self):
        """The edge window times the bits and finds the idle level, though a burst overflows the edge
        ring between polls, so the port goes straight to the right rate instead of scanning."""
        for baud, frame, period in ((115200, omni.ibus_rc([1500] * 14), 7),
                                    (420000, omni.crsf_channels([992] * 16), 4)):
            omni.reset()
            p = self.rc_input()
            line = Line(p, baud=baud, **PLAIN)
            for t in range(0, 200, period):
                line.send(t * 1000000 + 300000, frame)
            for ms in range(200):
                run_line(p, line, ms + 1, start_ms=ms)
                if p.status()['detection'] == omni.IDENTIFIED: break
            self.assertLess(ms, 60, baud)
            self.assertEqual(p.uart()['baud'], 416666 if baud == 420000 else baud)

    def test_dsm_11_bit(self):
        p = self.rc_input()
        line = Line(p, baud=115200, **PLAIN)
        frames = [omni.dsm_frame([(0, 1024), (1, 300), (2, 1700), (3, 1024), (4, 500), (5, 1500), (6, 1024)]),
                  omni.dsm_frame([(7, 1024), (8, 1200), (9, 1024), (10, 900), (11, 1100)])]
        for k, t in enumerate(range(0, 2000, 11)):
            line.send(t * 1000000, frames[k % 2])
        run_line(p, line, 2000)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection']), (omni.DSM, omni.IDENTIFIED))
        present, values, meta = p.channels()
        self.assertEqual(meta[0], omni.ENC_DSM11)
        self.assertEqual(present, (1 << 12) - 1)
        self.assertEqual(values[1], 300)
        self.assertEqual(values[10], 900)

    def test_pwm(self):
        p = self.rc_input()
        line = Line(p)
        edges = []
        for k in range(100):
            t = k * 20000000
            edges += [(t, 1), (t + 1500000, 0)]
        line.edges(edges)
        run_line(p, line, 2000)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection']), (omni.PWM, omni.IDENTIFIED))
        present, values, meta = p.channels()
        self.assertEqual((present, values[0], meta[0]), (1, 15000, omni.ENC_PULSE))
        self.assertFalse(p.uart()['on'])

    def test_ppm(self):
        p = self.rc_input()
        line = Line(p)
        widths = [1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800]
        edges = []
        t = 0
        for _ in range(80):
            for w in widths + [22500 - sum(widths)]:
                edges += [(t * 1000, 0), ((t + 300) * 1000, 1)]       # 300 us low markers
                t += w
        line.edges(edges)
        run_line(p, line, t // 1000)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection']), (omni.PPM, omni.IDENTIFIED))
        present, values, meta = p.channels()
        self.assertEqual(present, (1 << 8) - 1)
        self.assertEqual([round(v / 10) for v in values[:8]], widths)

    def test_dshot_consumer(self):
        p = self.rc_input(role=omni.ROLE_CONSUMER)
        line = Line(p)
        edges = []
        for k in range(1500):
            edges += omni.dshot_edges(omni.dshot_frame(1000 + k % 7), 600, start_ns=k * 1000000 + 3000)
        line.edges(edges)
        evs = run_line(p, line, 1500)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection'], s['dshot_rate']), (omni.DSHOT, omni.IDENTIFIED, 600))
        cmds = [e for e in evs if e[0] == omni.EV_DSHOT]
        self.assertTrue(cmds)
        self.assertIn(cmds[-1][3], range(1000, 1007))

    def test_configured_dshot_consumer_takes_the_rate(self):
        p = self.rc_input(role=omni.ROLE_CONSUMER, protocol=omni.DSHOT)
        line = Line(p)
        edges = []
        for k in range(300):         # a frame every 100 us: every poll ends one with the next's edge
            edges += omni.dshot_edges(omni.dshot_frame(1000), 600, start_ns=k * 100000 + 3000)
        line.edges(edges)
        evs = run_line(p, line, 30)
        self.assertIn(omni.EV_DSHOT, ev_types(evs))
        self.assertEqual((p.status()['link'], p.status()['dshot_rate']), (omni.LINK_UP, 600))

    def test_bad_ibus_variant_refused(self):
        self.assertEqual(Port(ibus_variant=7).result, omni.E_ARGUMENT)

    def test_silence_stays_unknown(self):
        p = self.rc_input()
        events = []
        for ms in range(1, 3000):
            p.poll(ms)
            events += p.events()
        s = p.status()
        self.assertEqual((s['detection'], s['link']), (omni.UNKNOWN, omni.LINK_NONE))
        self.assertEqual(p.take_tx(), b'')
        self.assertNotIn(omni.EV_DETECTION, ev_types(events))

    def test_noise_identifies_nothing(self):
        import random
        rng = random.Random(7)
        p = self.rc_input()
        for ms in range(1, 3000):
            p.rx(bytes(rng.randrange(256) for _ in range(rng.randrange(0, 12))), omni.RX_IDLE if ms % 3 == 0 else 0)
            p.poll(ms)
        self.assertNotEqual(p.status()['detection'], omni.IDENTIFIED)

    def test_fast_polling_keeps_frames_whole(self):
        """Polled every 2 us, a DShot150 frame (107 us) has polls that find nothing, some just after
        a tick."""
        p = self.rc_input(role=omni.ROLE_CONSUMER, protocol=omni.DSHOT)
        p.poll(0)
        hz = p.timer_state()['capture_min_hz']
        edges = [e for k in range(10) for e in
                 omni.dshot_edges(omni.dshot_frame(48 + k), 150, start_ns=(4 * k + 1) * 1000000 - 10000 * k)]
        got, i = [], 0
        for t in range(0, 42000000, 2000):
            while i < len(edges) and edges[i][0] <= t:
                p.edge(edges[i][0] * hz // 1000000000, edges[i][1])
                i += 1
            p.poll(t // 1000000)
            got += [e[3] for e in p.events() if e[0] == omni.EV_DSHOT]
        # The first only marks a gap: a frame is taken once the line has been seen idle.
        self.assertEqual(got, [49 + k for k in range(9)])

    def test_link_follows_the_channels(self):
        """A CRSF receiver that has lost its transmitter stops sending channels but not link
        statistics."""
        stats = omni.crsf_frame(0x14, bytes([120, 0, 0, 0xF6, 0, 2, 3, 70, 0, 5]))
        for redetect in (0, 1):
            omni.reset()
            p = self.rc_input(redetect=redetect)
            line = Line(p, baud=420000, **PLAIN)
            for t in range(3, 1000, 4):
                line.send(t * 1000000, omni.crsf_channels([992] * 16))
            for t in range(1000, 2000, 100):
                line.send(t * 1000000, stats)
            evs = run_line(p, line, 2000)
            self.assertEqual([e[3] for e in evs if e[0] == omni.EV_LINK], [1, 0])
            self.assertEqual(len([e for e in evs if e[0] == omni.EV_CRSF_LINK and e[2] > 1000]), 10)
            # The statistics count as frames, and still say what the receiver is.
            s = p.status()
            self.assertEqual((s['link'], s['detection'], s['protocol']),
                             (omni.LINK_LOST, omni.IDENTIFIED, omni.CRSF))
            self.assertGreaterEqual(s['frames'], 10)
            for ms in range(2000, 2300):                               # silence: detect again if set to
                p.poll(ms)
            self.assertEqual(p.status()['detection'], omni.UNKNOWN if redetect else omni.IDENTIFIED)

    def test_stray_pulses_are_not_channels(self):
        """PWM and PPM frames carry no check: stray edges can look like one, and must not reach the
        application as stick positions."""
        import random
        rng = random.Random(7)
        signals = [[(5000000, 0), (12000000, 1), (13500000, 0), (40000000, 1), (41400000, 0)]]
        for mean_us in (100, 300, 1000, 3000, 10000) * 3:              # a floating pin
            edges, t, level = [], 0, 1
            while t < 1000000000:
                t += int(rng.expovariate(1 / (mean_us * 1000.0)))
                level ^= 1
                edges.append((t, level))
            signals.append(edges)
        for k, edges in enumerate(signals):
            omni.reset()
            p = self.rc_input()
            line = Line(p)
            line.edges(edges)
            evs = run_line(p, line, 1000)
            self.assertFalse({omni.EV_CHANNELS, omni.EV_PULSE, omni.EV_LINK} & set(ev_types(evs)), k)
            self.assertEqual((p.channels()[0], p.status()['link']), (0, omni.LINK_NONE), k)

    def test_unchecked_protocols_wait_for_identification(self):
        def pwm(line):
            line.edges([e for k in range(60) for e in ((k * 20000000 + 1000, 1), (k * 20000000 + 1501000, 0))])

        def ppm(line):
            t = 1000
            for _ in range(60):
                for w in [1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 10900]:
                    line.edges([(t, 0), (t + 300000, 1)])
                    t += w * 1000

        def dsm(line):
            line.baud = 115200
            for k in range(100):
                line.send(k * 11000000, omni.dsm_frame([(i, 1024) for i in range(7)]))

        for name, proto in ((pwm, omni.PWM), (ppm, omni.PPM), (dsm, omni.DSM)):
            omni.reset()
            p = self.rc_input()
            line = Line(p, **PLAIN)
            name(line)
            evs = run_line(p, line, 1100)
            self.assertIn(omni.EV_CHANNELS, ev_types(evs), proto)
            identified = [e[2] for e in evs if e[0] == omni.EV_DETECTION and e[3:5] == (omni.IDENTIFIED, proto)][0]
            for e in evs:
                if e[0] in (omni.EV_CHANNELS, omni.EV_PULSE, omni.EV_LINK):
                    self.assertGreaterEqual(e[2], identified, proto)
                    self.assertEqual(e[1], proto)

    def test_pwm_needs_a_steady_period(self):
        """Pulses of the right width at any spacing are not PWM; an analogue receiver's jitter is."""
        import random
        rng = random.Random(5)
        for jitter, expect in ((0.5, omni.LINK_NONE), (0.02, omni.LINK_UP)):
            omni.reset()
            p = self.rc_input()
            line = Line(p)
            t = 1000000.0
            while t < 1900000000:
                line.edges([(int(t), 1), (int(t) + 1500000, 0)])
                t += 20000000 * (1 + rng.uniform(-jitter, jitter))
            run_line(p, line, 1900)
            self.assertEqual(p.status()['link'], expect, jitter)

    def test_link_lost_keeps_identity(self):
        p = self.rc_input()
        line = Line(p, **SBUS_LINE)
        for t in range(0, 1000, 14):
            line.send(t * 1000000, omni.sbus_frame([992] * 16))
        run_line(p, line, 1000)
        self.assertEqual(p.status()['link'], omni.LINK_UP)
        for ms in range(1000, 1400):
            p.poll(ms)
        s = p.status()
        self.assertEqual((s['link'], s['detection'], s['protocol']), (omni.LINK_LOST, omni.IDENTIFIED, omni.SBUS))
        self.assertIn((omni.EV_LINK, 0), [(e[0], e[3]) for e in p.events()])
        self.assertGreater(p.L.t_age(0, 0, 1400), 200)
        # It comes back without detecting again.
        run_line(p, Line(p, **SBUS_LINE), 1401, start_ms=1400)
        line2 = Line(p, **SBUS_LINE)
        line2.send(1401 * 1000000, omni.sbus_frame([500] * 16))
        run_line(p, line2, 1403, start_ms=1401)
        self.assertEqual(p.status()['link'], omni.LINK_UP)
        self.assertEqual(p.channels()[1][0], 500)

    def test_configured_protocol_listens_at_once(self):
        p = self.rc_input(protocol=omni.CRSF, variant=1)
        p.poll(1)
        u = p.uart()
        self.assertEqual((u['on'], u['baud'], u['duplex']), (1, 420000, omni.DUPLEX_FULL))
        self.assertEqual(p.status()['detection'], omni.IDENTIFIED)

    def test_hal_refusal_is_reported(self):
        omni.lib().host_refuse(6, omni.E_UNSUPPORTED)
        p = self.rc_input(protocol=omni.SBUS)
        evs = p.events()
        self.assertIn((omni.EV_HAL_ERROR, omni.E_UNSUPPORTED), [(e[0], e[3]) for e in evs])

    def test_configured_dsm_resolves_its_format(self):
        p = self.rc_input(protocol=omni.DSM)
        line = Line(p, baud=115200, **PLAIN)
        fr = [omni.dsm_frame([(i, 1024) for i in range(7)]), omni.dsm_frame([(i, 1024) for i in range(7, 12)])]
        for k, t in enumerate(range(0, 300, 11)):
            line.send(t * 1000000, fr[k % 2])
        evs = run_line(p, line, 300)
        self.assertIn(omni.EV_CHANNELS, ev_types(evs))
        self.assertEqual(p.status()['link'], omni.LINK_UP)
        present, values, meta = p.channels()
        self.assertEqual(present, (1 << 12) - 1)

    def test_first_events_carry_the_detected_protocol(self):
        p = self.rc_input()
        line = Line(p, baud=420000, **PLAIN)
        for t in range(0, 500, 4):
            line.send(t * 1000000 + 300000, omni.crsf_channels([992] * 16))
        evs = run_line(p, line, 500)
        first = [e for e in evs if e[0] in (omni.EV_LINK, omni.EV_CHANNELS)][:2]
        self.assertEqual([e[1] for e in first], [omni.CRSF, omni.CRSF])

    def test_pulse_longer_than_its_gap(self):
        """Active high, though the pulse is the longer phase: 1.5 ms in a 2.5 ms PWM period, and
        200 us in a 250 us OneShot125 period."""
        for width, period, proto in ((1500, 2500, omni.PWM), (200, 250, omni.ONESHOT125)):
            omni.reset()
            p = self.rc_input()
            line = Line(p)
            line.edges([e for k in range(2000) for e in [(k * period * 1000 + 5000, 1),
                                                          (k * period * 1000 + 5000 + width * 1000, 0)]])
            run_line(p, line, 400)
            s = p.status()
            self.assertEqual((s['protocol'], s['detection']), (proto, omni.IDENTIFIED), width)
            self.assertEqual(p.channels()[1][0], width * 10, width)


class Srxl2(unittest.TestCase):
    """The device session against Spektrum's reference slave, configured alike, on the same master
    traffic (test_srxl2_reference.py runs it in lockstep); here, the port's behaviour around it."""

    def setUp(self):
        omni.reset()

    def single_wire(self, **kw):
        return Port(rx_pin=0, tx_pin=pin('C', 6, 7), timer_pin=pin('C', 6, 3), **kw)

    def test_passive_receiver_never_answers(self):
        p = self.single_wire()
        line = Line(p, baud=115200, **PLAIN)
        for t in range(0, 1500, 11):
            line.send(t * 1000000, omni.srxl2_handshake(0x10, 0x30))
            line.send(t * 1000000 + 2000000, omni.srxl2_channels([32768] * 4, 0xF, reply_id=0x30))
        run_line(p, line, 1500)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection']), (omni.SRXL2, omni.IDENTIFIED))
        self.assertEqual(p.take_tx(), b'')
        present, values, meta = p.channels()
        self.assertEqual((present, values[0], meta[0]), (0xF, 32768, omni.ENC_SRXL2))

    def test_device_answers_first_handshake(self):
        p = self.single_wire(srxl2_policy=omni.SRXL2_DEVICE, srxl2_id=0x30, srxl2_uid=0x12345678)
        line = Line(p, baud=115200, **PLAIN)
        # Only one handshake: the port must be listening at 115200 when it comes, and answer it.
        line.send(5 * 1000000, omni.srxl2_handshake(0x10, 0x30))
        run_line(p, line, 20)
        u = p.uart()
        self.assertEqual(u['duplex'], omni.DUPLEX_HALF)
        tx = p.take_tx()
        self.assertEqual(tx, omni.srxl2_handshake(0x30, 0x10, priority=10, baud=1, uid=0x12345678))
        self.assertEqual(p.status()['detection'], omni.IDENTIFIED)

    def test_device_follows_baud_broadcast(self):
        p = self.single_wire(srxl2_policy=omni.SRXL2_DEVICE, srxl2_id=0x30)
        line = Line(p, baud=115200, **PLAIN)
        line.send(2 * 1000000, omni.srxl2_handshake(0x10, 0x30))
        line.send(10 * 1000000, omni.srxl2_handshake(0x10, 0xFF, baud=1))
        run_line(p, line, 12)
        p.take_tx()
        p.tx_done()
        p.poll(13)
        self.assertEqual(p.uart()['baud'], 400000)
        # Telemetry when the master hands us the slot.
        p.L.t_srxl2_telemetry(0, bytes(range(16)))
        fast = Line(p, baud=400000, **PLAIN)
        fast.send(14 * 1000000, omni.srxl2_channels([32768] * 2, 3, reply_id=0x30))
        run_line(p, fast, 16, start_ms=13)
        self.assertEqual(p.take_tx(), omni.srxl2_packet(0x80, bytes([0xFF]) + bytes(range(16))))
        # Master silent: back to 115200 after 50 ms.
        p.tx_done()
        for ms in range(16, 90):
            p.poll(ms)
        self.assertEqual(p.uart()['baud'], 115200)

    def test_session_event_once_per_change(self):
        """One event as a master joins and one as the rate changes, not one per telemetry reply."""
        p = self.single_wire(protocol=omni.SRXL2, srxl2_policy=omni.SRXL2_DEVICE, srxl2_id=0x31)
        evs = []

        def heard(ms, data):
            p.rx(data, omni.RX_IDLE)
            p.poll(ms)
            p.tx_done()
            evs.extend(p.events())

        p.poll(1)
        heard(2, omni.srxl2_handshake(0x10, 0x31))
        for k in range(3):
            heard(4 + 3 * k, omni.srxl2_channels([32768] * 4, 0xF, reply_id=0x31))
        heard(13, omni.srxl2_handshake(0x10, 0xFF, baud=1))
        for k in range(3):
            heard(16 + 3 * k, omni.srxl2_channels([32768] * 4, 0xF, reply_id=0x31))
        self.assertEqual([e[3:5] for e in evs if e[0] == omni.EV_SRXL2], [(0x10, 115200), (0x10, 400000)])

    def test_redetect_drops_a_waiting_rate_change(self):
        p = self.single_wire(protocol=omni.SRXL2, srxl2_policy=omni.SRXL2_DEVICE, srxl2_id=0x31)
        p.poll(1)
        p.rx(omni.srxl2_handshake(0x10, 0x31), omni.RX_IDLE)
        p.poll(2)                                                      # answered: a send in flight
        p.rx(omni.srxl2_handshake(0x10, 0xFF, baud=1), omni.RX_IDLE)
        p.poll(3)                                                      # 400000 once it has gone
        self.assertEqual(p.uart()['baud'], 115200)
        p.L.t_redetect(0, 4)
        for ms in range(5, 20):
            p.poll(ms)
        self.assertEqual(p.uart()['baud'], 115200)

    def test_observer_never_answers(self):
        p = self.single_wire(role=omni.ROLE_OBSERVER, srxl2_policy=omni.SRXL2_DEVICE, srxl2_id=0x30)
        line = Line(p, baud=115200, **PLAIN)
        for t in range(0, 500, 11):
            line.send(t * 1000000, omni.srxl2_handshake(0x10, 0x30))
        run_line(p, line, 500)
        self.assertEqual(p.take_tx(), b'')

    def test_configured_device_announces(self):
        p = self.single_wire(protocol=omni.SRXL2, srxl2_policy=omni.SRXL2_DEVICE, srxl2_id=0x30, srxl2_uid=7)
        tx = b''
        for ms in range(1, 300):
            p.poll(ms)
            tx += p.take_tx()
            p.tx_done()
        # Four announcements, 50 ms apart, from 50 ms (7.2.1 step 2).
        hs = omni.srxl2_handshake(0x30, 0x00, priority=10, baud=1, uid=7)
        self.assertEqual(tx, hs * 4)

    def test_detected_device_does_not_announce(self):
        p = self.single_wire(srxl2_policy=omni.SRXL2_DEVICE, srxl2_id=0x30)
        for ms in range(1, 400):
            p.poll(ms)
        self.assertEqual(p.take_tx(), b'')


class Sensors(unittest.TestCase):
    def setUp(self):
        omni.reset()

    def test_ibus_sensor_replies_once_identified(self):
        p = Port(rx_pin=0, tx_pin=pin('C', 6, 7), timer_pin=0, timer=0, role=omni.ROLE_SENSOR)
        self.assertEqual(p.result, omni.OK)
        p.L.t_ibus_sensor(0, 0, 0x01, 2, 400)       # internal voltage, 4.00 V
        p.L.t_ibus_sensor(0, 1, 0x02, 2, 1234)
        line = Line(p, baud=115200, **PLAIN)
        t = 0
        for rnd in range(40):
            for addr in range(1, 4):
                line.send(t * 1000000, omni.ibus_packet(0x80, addr))
                t += 7
        replies = b''
        for ms in range(0, t + 5):
            line.run(ms * 1000000, (ms + 1) * 1000000)
            p.poll(ms + 1)
            replies += p.take_tx()
            p.tx_done()
        self.assertEqual(p.status()['protocol'], omni.IBUS_TELEM)
        # Discovery of addresses 1 and 2 is answered (an echo of the poll); address 3 never.
        self.assertIn(omni.ibus_packet(0x80, 1), replies)
        self.assertIn(omni.ibus_packet(0x80, 2), replies)
        self.assertNotIn(omni.ibus_packet(0x80, 3), replies)

    def test_srxl2_and_ibus_sessions_isolated(self):
        # Preparing SRXL2 telemetry before SRXL2 starts must not clobber pre-registered iBUS sensors.
        p = Port(rx_pin=0, tx_pin=pin('C', 6, 7), timer_pin=0, timer=0, role=omni.ROLE_SENSOR,
                 srxl2_policy=omni.SRXL2_DEVICE, srxl2_id=0x30)
        self.assertEqual(p.result, omni.OK)
        self.assertEqual(p.L.t_has_ibus_sensors(0), 1)
        p.L.t_ibus_sensor(0, 0, 0x01, 2, 400)
        p.L.t_srxl2_telemetry(0, bytes([0xAA] * 16))
        line = Line(p, baud=115200, **PLAIN)
        for rnd in range(20):
            line.send(rnd * 7 * 1000000, omni.ibus_packet(0x80, 1))
        replies = b''
        for ms in range(0, 150):
            line.run(ms * 1000000, (ms + 1) * 1000000)
            p.poll(ms + 1)
            replies += p.take_tx()
            p.tx_done()
        self.assertEqual(p.status()['protocol'], omni.IBUS_TELEM)
        self.assertIn(omni.ibus_packet(0x80, 1), replies)

        # Redetecting into SRXL2 activates the SRXL2 arm and hides iBUS sensors until redetect clears it.
        p.L.t_redetect(0, 200)
        p.poll(201)
        sline = Line(p, baud=115200, **PLAIN)
        sline.send(205 * 1000000, omni.srxl2_handshake(0x10, 0x30))
        run_line(p, sline, 220, start_ms=201)
        self.assertEqual(p.status()['protocol'], omni.SRXL2)
        self.assertEqual(p.L.t_has_ibus_sensors(0), 0)
        p.L.t_redetect(0, 230)
        self.assertEqual(p.L.t_has_ibus_sensors(0), 1)


class EscTelemetry(unittest.TestCase):
    def setUp(self):
        omni.reset()

    def test_requested_telemetry_is_attributed(self):
        p = Port(tx_pin=0, timer=0, timer_pin=0, protocol=omni.ESC_TELEM)
        self.assertEqual(p.result, omni.OK)
        p.poll(1)
        p.L.t_esc_requested(0, 3, 1)
        p.rx(omni.esc_telem(45, 1620, 1234, 56, 789), omni.RX_IDLE)
        p.poll(2)
        evs = [e for e in p.events() if e[0] == omni.EV_ESC_TELEM]
        self.assertEqual(evs[0][3:9], (45, 1620, 1234, 56, 789, 3))
        p.rx(omni.esc_telem(46, 1620, 1234, 56, 789), omni.RX_IDLE)   # nobody asked
        p.poll(40)
        evs = [e for e in p.events() if e[0] == omni.EV_ESC_TELEM]
        self.assertEqual(evs[0][8], 0xFF)


class Outputs(unittest.TestCase):
    def setUp(self):
        omni.reset()

    def test_pwm(self):
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.PWM, period_us=20000, timer_pin=pin('B', 0, 2))
        self.assertEqual(p.result, omni.OK)
        self.assertEqual(p.L.t_pulse(0, 1500000), omni.OK)
        t = p.timer_state()
        self.assertEqual((t['pulse_on'], t['period_ns'], t['width']), (1, 20000000, 1500))
        self.assertEqual(p.L.t_pulse(0, 20000000), omni.E_RANGE)

    def test_actuator_must_be_configured(self):
        self.assertEqual(Port(role=omni.ROLE_ACTUATOR).result, omni.E_ARGUMENT)
        self.assertEqual(Port(role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600).result, omni.E_UNSUPPORTED)  # no DMA
        self.assertEqual(Port(role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=500, dma=1).result, omni.E_ARGUMENT)
        self.assertEqual(Port(role=omni.ROLE_ACTUATOR, protocol=omni.SBUS).result, omni.E_UNSUPPORTED)

    def test_dshot_frames(self):
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600, dma=1)
        self.assertEqual(p.result, omni.OK)
        self.assertEqual(p.L.t_dshot(0, 1046, 0, 1), omni.OK)
        cmp = p.compare()
        bit = 48000000 // 600000
        frame = omni.dshot_frame(1046)
        # 35 % and 70 % of the bit (what BLHeli_S and Bluejay decode reliably; dshot.c says why).
        expect = [(bit * 14 + 10) // 20 if (frame >> (15 - i)) & 1 else (bit * 7 + 10) // 20 for i in range(16)] + [0]
        self.assertEqual(len(cmp), 17)
        self.assertEqual(cmp[16], 0)
        for i in range(16):
            self.assertAlmostEqual(cmp[i], expect[i], delta=1)
        t = p.timer_state()
        self.assertEqual((t['inverted'], t['then_capture'], t['bit_ns']), (0, 0, 1666))
        self.assertEqual(p.L.t_dshot(0, 2048, 0, 1), omni.E_RANGE)

    def test_dshot_widths_configurable(self):
        bit = 48000000 // 600000
        frame = omni.dshot_frame(1046)
        for zero, one in ((375, 750), (364, 727), (300, 800)):
            p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600, dma=1, dshot_zero=zero, dshot_one=one)
            self.assertEqual(p.result, omni.OK)
            self.assertEqual(p.L.t_dshot(0, 1046, 0, 1), omni.OK)
            cmp = p.compare()
            for i in range(16):
                width = one if (frame >> (15 - i)) & 1 else zero
                self.assertAlmostEqual(cmp[i], bit * width / 1000, delta=0.5)
        for zero, one in ((50, 700), (350, 350), (700, 350), (350, 950)):
            p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600, dma=1, dshot_zero=zero, dshot_one=one)
            self.assertEqual(p.result, omni.E_ARGUMENT, (zero, one))

    def test_bidirectional_replies_and_edt(self):
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT_BIDIR, rate=300, dma=1)
        self.assertEqual(p.result, omni.OK)
        hz = 48000000
        bit_ns = 1e6 / 300 * 4 / 5

        def reply(value12, now):
            for t, lv in omni.dshot_reply_edges(value12, bit_ns, start_ns=now * 1000000 + 90000):
                p.edge(int(t * hz // 1000000000), lv)

        self.assertEqual(p.L.t_dshot(0, 0, 0, 1), omni.OK)
        t = p.timer_state()
        self.assertEqual((t['inverted'], t['then_capture']), (1, 1))
        reply(0x2A5, 1)                                  # eRPM period 0x0A5 << 1
        p.poll(2)
        p.poll(4)                                        # quiet for a whole millisecond
        tele = [e for e in p.events() if e[0] == omni.EV_DSHOT_TELEM]
        self.assertEqual(tele[-1][3:5], (0, 0xA5 << 1))
        # EDT: enable six times, the ESC answers with its version.
        for k in range(6):
            self.assertEqual(p.L.t_dshot(0, 13, 1, 10 + k), omni.OK)
        reply(0xE02, 20)
        p.poll(21)
        p.poll(23)
        evs = p.events()
        edts = [e for e in evs if e[0] == omni.EV_EDT]
        self.assertEqual(edts[-1][3:5], (omni.EDT_ON, 2))
        # Now an extended frame is classified: temperature 45 C (type 1: 0x2nn).
        p.L.t_dshot(0, 48, 0, 30)
        reply(0x22D, 30)
        p.poll(31)
        p.poll(33)
        tele = [e for e in p.events() if e[0] == omni.EV_DSHOT_TELEM]
        self.assertEqual(tele[-1][3:5], (1, 0x2D))
        self.assertEqual(p.status()['frames'], 3)

    def test_reply_handed_over_inside_the_next_send(self):
        """What ports/stm32 does when a send comes before its reply window has closed."""
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT_BIDIR, rate=300, dma=1)
        edges = omni.dshot_reply_edges(0x2A5, 1e6 / 300 * 4 / 5)
        sends = [0]

        def hand_over():
            if sends[0]:                                 # nothing before the first send
                for t, level in edges:
                    p.edge(int((sends[0] * 200000 + t) * 48 // 1000), level)
            sends[0] += 1

        callback = omni.CALLBACK(hand_over)
        p.L.host_waveform_on_send(3, callback)
        got = 0
        for k in range(50):                              # a send every 200 us
            self.assertEqual(p.L.t_dshot(0, 1000, 0, k // 5), omni.OK)
            p.poll(k // 5)
            got += len([e for e in p.events() if e[0] == omni.EV_DSHOT_TELEM and e[3:5] == (0, 0xA5 << 1)])
        p.L.host_waveform_on_send(3, omni.CALLBACK())
        self.assertEqual(got, 49)

    def test_impossible_timing_releases_the_timer(self):
        omni.lib().host_waveform_hz(3, 1000000)                 # under two ticks in a DShot600 bit
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600, dma=1)
        self.assertEqual(p.result, omni.E_RANGE)
        self.assertEqual(p.timer_state()['waveform_on'], 0)

    def test_sbus_source(self):
        p = Port(rx_pin=0, role=omni.ROLE_SOURCE, protocol=omni.SBUS)
        self.assertEqual(p.result, omni.OK)
        p.poll(1)
        ch = [100 * i for i in range(16)]
        self.assertEqual(p.L.t_send_channels(0, omni.arr(omni.ctypes.c_uint16, ch), 16, 0), omni.OK)
        self.assertEqual(p.take_tx(), omni.sbus_frame(ch))
        self.assertEqual(p.L.t_send_channels(0, omni.arr(omni.ctypes.c_uint16, ch), 16, 0), omni.E_BUSY)
        p.tx_done()
        self.assertEqual(p.L.t_send_channels(0, omni.arr(omni.ctypes.c_uint16, ch), 16, 0), omni.OK)

    def test_crsf_telemetry_from_receiver_input(self):
        p = Port(protocol=omni.CRSF)
        p.poll(1)
        frame = omni.crsf_frame(0x08, bytes(8))
        self.assertEqual(p.L.t_send(0, frame, len(frame)), omni.OK)
        self.assertEqual(p.take_tx(), frame)

    def test_timer_output_guards_rx_apis(self):
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600, dma=1)
        self.assertEqual(p.result, omni.OK)
        present, _, meta = p.channels()
        self.assertEqual((present, meta[5]), (0, 0))
        self.assertEqual(p.L.t_age(0, 0, 10), 0xFFFFFFFF)
        self.assertEqual(p.L.t_send(0, b'abc', 3), omni.E_STATE)
        self.assertEqual(p.L.t_has_ibus_sensors(0), 0)
        p.L.t_srxl2_telemetry(0, bytes(16))
        p.L.t_esc_requested(0, 1, 10)
        p.L.t_redetect(0, 10)
        # Actuator state remains intact after RX-only API calls.
        self.assertEqual(p.L.t_dshot(0, 1046, 0, 11), omni.OK)


class OutputPorts(Outputs):
    """The same outputs, in an omni_output_port_t: the storage of a port that is only an output."""

    def setUp(self):
        super().setUp()
        Port.small_outputs = True
        self.addCleanup(setattr, Port, 'small_outputs', False)

    def test_other_roles_need_a_full_port(self):
        for role, protocol in ((omni.ROLE_RC_INPUT, omni.PROTO_NONE), (omni.ROLE_CONSUMER, omni.DSHOT),
                               (omni.ROLE_SOURCE, omni.SBUS)):
            p = Port(role=role, protocol=protocol, output=True)
            self.assertEqual(p.result, omni.E_ARGUMENT)
            self.assertEqual((p.uart()['on'], p.timer_state()['capture_on']), (0, 0))


class FailedPorts(unittest.TestCase):
    def test_a_port_that_was_refused_answers_safely(self):
        """An application that carries on after a refused set-up gets no channels, not a crash."""
        for kw in (dict(allowed=0), dict(role=omni.ROLE_ACTUATOR), dict(protocol=omni.CRSF, usart=0),
                   dict(protocol=omni.PWM, timer=0), dict(role=omni.ROLE_RC_INPUT, output=True)):
            omni.reset()
            p = Port(**kw)
            self.assertNotEqual(p.result, omni.OK, kw)
            p.edge(100, 1)
            p.rx(b'abc')
            p.poll(1)
            present, _, meta = p.channels()
            self.assertEqual((present, meta[5], p.L.t_age(0, 0, 10)), (0, 0, 0xFFFFFFFF), kw)
            self.assertEqual(p.L.t_send(0, b'abc', 3), omni.E_STATE, kw)
            self.assertEqual(p.L.t_dshot(0, 0, 0, 1), omni.E_STATE, kw)
            self.assertEqual(p.L.t_has_ibus_sensors(0), 0, kw)
            p.L.t_srxl2_telemetry(0, bytes(16))
            p.L.t_esc_requested(0, 1, 10)
            p.L.t_redetect(0, 10)
            p.L.t_stop(0)
            culprit = omni.ctypes.c_uint32()
            self.assertEqual(p.L.t_check(1, omni.ctypes.byref(culprit)), omni.OK, kw)


class Resources(unittest.TestCase):
    def setUp(self):
        omni.reset()

    def test_conflicts(self):
        L = omni.lib()
        culprit = omni.ctypes.c_uint32()
        # RC input on USART6 / TIM3_CH2 (PC7), motor on TIM3_CH3 (PB0) at PWM: timer shared with
        # capture, different timebases.
        Port(0)
        Port(1, usart=0, timer=3, channel=3, role=omni.ROLE_ACTUATOR, protocol=omni.PWM, timer_pin=pin('B', 0, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        self.assertEqual(culprit.value, 1)
        # Motors on TIM3 CH3 and CH4, both DShot600: fine.
        Port(0, usart=0, timer=3, channel=3, dma=1, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600,
             timer_pin=pin('B', 0, 2))
        Port(1, usart=0, timer=3, channel=4, dma=2, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600,
             timer_pin=pin('B', 1, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.OK)
        # ... but not at different rates, nor on one DMA route.
        Port(1, usart=0, timer=3, channel=4, dma=2, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=300,
             timer_pin=pin('B', 1, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        Port(1, usart=0, timer=3, channel=4, dma=1, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600,
             timer_pin=pin('B', 1, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        # Same USART twice.
        Port(0, timer=0)
        Port(1, timer=0, rx_pin=pin('A', 10, 7), tx_pin=pin('A', 9, 7))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        # Same pin under two functions on two ports.
        Port(0, usart=1, timer=0, rx_pin=pin('A', 10, 7), tx_pin=pin('A', 9, 7))
        Port(1, usart=0, timer=1, channel=3, role=omni.ROLE_ACTUATOR, protocol=omni.PWM, timer_pin=pin('A', 10, 1))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        # Two detecting ports on one timer: pulse protocols alone capture slower than UART or DShot.
        Port(0)
        Port(1, usart=0, timer=3, channel=3, allowed=1 << omni.PWM, timer_pin=pin('B', 0, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        Port(1, usart=0, timer=3, channel=3, role=omni.ROLE_CONSUMER, allowed=(1 << omni.PWM) | (1 << omni.DSHOT),
             timer_pin=pin('B', 0, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.OK)

    def test_wiring_checks(self):
        # SBUS needs an inverting USART or an inverter; iBUS sensor replies need a TX pin.
        self.assertEqual(Port(tx_pin=0, role=omni.ROLE_SENSOR, protocol=omni.IBUS_TELEM).result, omni.E_UNSUPPORTED)
        self.assertEqual(Port(usart=0, protocol=omni.SBUS).result, omni.E_UNSUPPORTED)
        self.assertEqual(Port(timer=0, protocol=omni.PWM).result, omni.E_UNSUPPORTED)
        self.assertEqual(Port(role=omni.ROLE_RC_INPUT, protocol=omni.DSHOT).result, omni.E_UNSUPPORTED)
        # The same when detecting: a sensor that could only be an iBUS sensor, with nothing to reply on.
        self.assertEqual(Port(tx_pin=0, role=omni.ROLE_SENSOR, allowed=1 << omni.IBUS_TELEM).result,
                         omni.E_UNSUPPORTED)

    def test_source_sends_from_init(self):
        p = Port(role=omni.ROLE_SOURCE, protocol=omni.SBUS)
        self.assertEqual(p.result, omni.OK)
        self.assertEqual(p.L.t_send(0, b'', 0), omni.E_ARGUMENT)
        self.assertEqual(p.L.t_send(0, b'abc', 3), omni.OK)
        self.assertEqual(p.take_tx(), b'abc')

    def test_tx_only_source(self):
        p = Port(rx_pin=0, tx_pin=pin('C', 6, 7), timer=0, role=omni.ROLE_SOURCE, protocol=omni.SBUS)
        self.assertEqual(p.result, omni.OK)
        self.assertEqual(p.uart()['duplex'], omni.DUPLEX_TX)

    def test_redetect_ends_a_send_in_flight(self):
        p = Port(role=omni.ROLE_SOURCE, protocol=omni.SBUS)
        self.assertEqual(p.L.t_send(0, b'abc', 3), omni.OK)        # no tx_done: still in flight
        self.assertEqual(p.L.t_send(0, b'abc', 3), omni.E_BUSY)
        p.L.t_redetect(0, 1)
        p.poll(2)
        self.assertEqual(p.L.t_send(0, b'abc', 3), omni.OK)

    def test_stop_releases_pwm(self):
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.PWM)
        self.assertEqual(p.timer_state()['pulse_on'], 1)
        p.L.t_stop(0)
        self.assertEqual(p.timer_state()['pulse_on'], 0)


class Events(unittest.TestCase):
    def setUp(self):
        omni.reset()

    def test_overrun_is_reported_first(self):
        p = Port(protocol=omni.SBUS)
        p.poll(1)
        for k in range(20):
            p.rx(omni.sbus_frame([k] * 16), omni.RX_IDLE)
            p.poll(2 + k)
        evs = p.events()
        self.assertEqual(evs[0][0], omni.EV_OVERRUN)
        self.assertGreater(evs[0][3], 0)
        self.assertEqual(len(evs), 1 + 8)

    def test_byte_ring_overflow_flags_next_byte(self):
        p = Port(protocol=omni.SBUS)
        p.poll(1)
        p.rx(bytes(200))
        p.poll(2)
        self.assertEqual(p.status()['rx_overruns'], 1)


class FourpmPorts(unittest.TestCase):
    def setUp(self):
        omni.reset()

    def test_actuator_tx_and_immediate_reply(self):
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.FOURPM, dma=1)
        self.assertEqual(p.result, omni.OK)
        es = p.edges_state()
        self.assertEqual((es['on'], es['idle_high'], es['sends']), (1, 1, 0))

        self.assertEqual(p.L.t_fourpm(0, omni.FOURPM_MODE_DUTY, 1, 1, 2345, 1), omni.OK)
        es = p.edges_state()
        self.assertEqual((es['sends'], es['reply_edges']), (1, 18))
        iv = p.intervals()
        self.assertEqual(len(iv), 13)
        # Intervals at 240 MHz match the independent reference encoder to within 1 tick.
        ref_edges = omni.fourpm_edges(omni.fourpm_cmd(omni.FOURPM_MODE_DUTY, 2345, dir=1, seq=1), start_ns=0)
        hz = 240000000
        ref_ticks = [int(round(t * hz / 1e9)) for t, _ in ref_edges]
        ref_iv = [ref_ticks[k + 1] - ref_ticks[k] for k in range(13)]
        for a, b in zip(iv, ref_iv):
            self.assertAlmostEqual(a, b, delta=1)

        # Busy until tx_done().
        self.assertEqual(p.L.t_fourpm(0, omni.FOURPM_MODE_DUTY, 0, 0, 100, 1), omni.E_BUSY)
        p.tx_done()

        # 18-edge telemetry reply with +11% ESC oscillator drift decodes on the very first poll.
        telem = omni.fourpm_telem(0x2A5, aux_id=1, aux_val=62, fault=1)
        for t, lv in omni.fourpm_edges(telem, start_ns=100000, scale=1, drift=1.11):
            p.edge(int(round(t * hz / 1e9)), lv)
        p.poll(2)
        evs = p.events()
        self.assertIn((omni.EV_LINK, 1), [(e[0], e[3]) for e in evs])
        tele = [e for e in evs if e[0] == omni.EV_FOURPM_TELEM]
        self.assertEqual(len(tele), 1)
        self.assertEqual(tele[0][1], omni.FOURPM)
        self.assertEqual(tele[0][3:8], (1, 1, 62, 0x2A5, 0x0A5 << 1))

        # Missing reply does not break the next command; bad CRC reply is ignored.
        self.assertEqual(p.L.t_fourpm(0, omni.FOURPM_MODE_STOP, 0, 0, 0, 3), omni.OK)
        p.tx_done()
        p.poll(4)
        self.assertEqual([e for e in p.events() if e[0] == omni.EV_FOURPM_TELEM], [])

        self.assertEqual(p.L.t_fourpm(0, omni.FOURPM_MODE_DUTY, 0, 1, 500, 5), omni.OK)
        p.tx_done()
        bad = bytearray(telem)
        bad[3] ^= 0x04
        for t, lv in omni.fourpm_edges(bytes(bad), start_ns=500000):
            p.edge(int(round(t * hz / 1e9)), lv)
        p.poll(6)
        self.assertEqual([e for e in p.events() if e[0] == omni.EV_FOURPM_TELEM], [])

        # Subsequent valid reply still decodes cleanly.
        self.assertEqual(p.L.t_fourpm(0, omni.FOURPM_MODE_DUTY, 0, 0, 600, 7), omni.OK)
        p.tx_done()
        telem2 = omni.fourpm_telem(0xFFF, aux_id=6, aux_val=128, fault=0)
        for t, lv in omni.fourpm_edges(telem2, start_ns=700000, drift=0.89):
            p.edge(int(round(t * hz / 1e9)), lv)
        p.poll(8)
        tele = [e for e in p.events() if e[0] == omni.EV_FOURPM_TELEM]
        self.assertEqual(len(tele), 1)
        self.assertEqual(tele[0][3:8], (0, 6, 128, 0xFFF, 0))

        # Stop releases the edge HAL.
        p.L.t_stop(0)
        self.assertEqual(p.edges_state()['on'], 0)

    def test_actuator_scaled_and_validation(self):
        p = Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.FOURPM, dma=1, fourpm_scale=4)
        self.assertEqual(p.result, omni.OK)
        self.assertEqual(p.L.t_fourpm(0, omni.FOURPM_MODE_BRAKE, 0, 1, 1024, 1), omni.OK)
        iv = p.intervals()
        self.assertEqual(len(iv), 13)
        # Sync pulse at scale 4, 240 MHz: 128 * 4 * 240 / 49 = 2507.76 ticks.
        self.assertAlmostEqual(iv[0], 2508, delta=1)
        p.tx_done()
        telem = omni.fourpm_telem(0x120, aux_id=2, aux_val=64, fault=0)
        for t, lv in omni.fourpm_edges(telem, start_ns=100000, scale=4, drift=1.05):
            p.edge(int(round(t * 240000000 / 1e9)), lv)
        p.poll(2)
        tele = [e for e in p.events() if e[0] == omni.EV_FOURPM_TELEM]
        self.assertEqual(len(tele), 1)
        self.assertEqual(tele[0][3:8], (0, 2, 64, 0x120, 0x120))

        # Validation checks.
        self.assertEqual(p.L.t_fourpm(0, 4, 0, 0, 0, 3), omni.E_RANGE)
        self.assertEqual(p.L.t_fourpm(0, omni.FOURPM_MODE_DUTY, 0, 0, 4096, 3), omni.E_RANGE)
        self.assertEqual(p.L.t_fourpm_telem(0, 0, 0, 0, 0xFFF), omni.E_STATE)      # actuator cannot send telem
        self.assertEqual(Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.FOURPM).result, omni.E_UNSUPPORTED)
        self.assertEqual(Port(usart=0, role=omni.ROLE_ACTUATOR, protocol=omni.FOURPM, dma=1, fourpm_scale=17).result,
                         omni.E_ARGUMENT)
        self.assertEqual(Port(role=omni.ROLE_RC_INPUT, protocol=omni.FOURPM).result, omni.E_UNSUPPORTED)

    def test_source_cmd_and_telem(self):
        p = Port(usart=0, role=omni.ROLE_SOURCE, protocol=omni.FOURPM, dma=1)
        self.assertEqual(p.result, omni.OK)
        p.poll(1)
        self.assertEqual(p.timer_state()['capture_on'], 0)          # source output does not start input capture
        self.assertEqual(p.L.t_fourpm(0, omni.FOURPM_MODE_DUTY, 0, 1, 777, 1), omni.OK)
        self.assertEqual((p.edges_state()['sends'], p.edges_state()['reply_edges']), (1, 0))
        self.assertEqual(len(p.intervals()), 13)
        p.tx_done()

        self.assertEqual(p.L.t_fourpm_telem(0, 1, 5, 0x83, 0x345), omni.OK)
        self.assertEqual((p.edges_state()['sends'], p.edges_state()['reply_edges']), (2, 0))
        iv = p.intervals()
        self.assertEqual(len(iv), 17)
        # Decode the intervals emitted by the source back through the codec.
        ts = [100]
        for d in iv:
            ts.append((ts[-1] + d) & 0xFFFFFFFF)
        lv = [k & 1 for k in range(18)]
        raw = (omni.ctypes.c_uint8 * 4)()
        self.assertEqual(
            p.L.t_fourpm_decode_edges(omni.arr(omni.ctypes.c_uint32, ts), omni.arr(omni.ctypes.c_uint8, lv), None, 18,
                                    240000000, 32, 1, raw, 4), omni.OK)
        self.assertEqual(bytes(raw), omni.fourpm_telem(0x345, aux_id=5, aux_val=0x83, fault=1))
        p.tx_done()
        self.assertEqual(p.L.t_fourpm_telem(0, 0, 8, 0, 0xFFF), omni.E_RANGE)
        self.assertEqual(p.L.t_fourpm_telem(0, 0, 0, 0, 0x1000), omni.E_RANGE)

    def test_consumer_detects_fourpm(self):
        p = Port(role=omni.ROLE_CONSUMER)
        self.assertEqual(p.result, omni.OK)
        line = Line(p)
        edges = []
        for k in range(40):
            cmd = omni.fourpm_cmd(omni.FOURPM_MODE_DUTY, 1000 + k, dir=k & 1, seq=(k >> 1) & 1)
            edges += omni.fourpm_edges(cmd, start_ns=k * 1000000 + 5000)
        line.edges(edges)
        evs = run_line(p, line, 45)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection'], s['link']), (omni.FOURPM, omni.IDENTIFIED, omni.LINK_UP))
        cmds = [e for e in evs if e[0] == omni.EV_FOURPM_CMD]
        self.assertGreaterEqual(len(cmds), 30)
        self.assertEqual(cmds[-1][3:7], (omni.FOURPM_MODE_DUTY, 39 & 1, (39 >> 1) & 1, 1039))

    def test_observer_sniffs_bidirectional_traffic(self):
        p = Port(role=omni.ROLE_OBSERVER)
        self.assertEqual(p.result, omni.OK)
        line = Line(p)
        edges = []
        for k in range(15):
            cmd = omni.fourpm_cmd(omni.FOURPM_MODE_DUTY, 500 + k * 10, dir=0, seq=k & 1)
            ec = omni.fourpm_edges(cmd, start_ns=k * 1000000 + 5000, drift=1.0)
            tel = omni.fourpm_telem(0x200 + k, aux_id=k & 7, aux_val=40 + k, fault=k == 14)
            et = omni.fourpm_edges(tel, start_ns=ec[-1][0] + 4500, drift=0.91)
            edges += ec + et
        line.edges(edges)
        evs = run_line(p, line, 20)
        s = p.status()
        self.assertEqual((s['protocol'], s['detection'], s['link']), (omni.FOURPM, omni.IDENTIFIED, omni.LINK_UP))
        cmds = [e for e in evs if e[0] == omni.EV_FOURPM_CMD]
        tels = [e for e in evs if e[0] == omni.EV_FOURPM_TELEM]
        self.assertGreaterEqual(len(cmds), 10)
        self.assertGreaterEqual(len(tels), 10)
        self.assertEqual(cmds[-1][3:7], (omni.FOURPM_MODE_DUTY, 0, 14 & 1, 640))
        self.assertEqual(tels[-1][3:7], (1, 14 & 7, 54, 0x20E))
        self.assertEqual(p.edges_state()['sends'], 0)

    def test_fourpm_resource_sharing(self):
        L = omni.lib()
        culprit = omni.ctypes.c_uint32()
        # Two 4PM actuators on TIM3 CH3 and CH4 share one free-running timebase, even at different scales.
        Port(0, usart=0, timer=3, channel=3, dma=1, role=omni.ROLE_ACTUATOR, protocol=omni.FOURPM, fourpm_scale=1,
             timer_pin=pin('B', 0, 2))
        Port(1, usart=0, timer=3, channel=4, dma=2, role=omni.ROLE_ACTUATOR, protocol=omni.FOURPM, fourpm_scale=4,
             timer_pin=pin('B', 1, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.OK)
        # Same DMA route conflicts.
        Port(1, usart=0, timer=3, channel=4, dma=1, role=omni.ROLE_ACTUATOR, protocol=omni.FOURPM,
             timer_pin=pin('B', 1, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        # 4PM and DShot on the same timer conflict (different timer modes / ARR).
        Port(1, usart=0, timer=3, channel=4, dma=2, role=omni.ROLE_ACTUATOR, protocol=omni.DSHOT, rate=600,
             timer_pin=pin('B', 1, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        # 4PM and PWM on the same timer conflict.
        Port(1, usart=0, timer=3, channel=4, role=omni.ROLE_ACTUATOR, protocol=omni.PWM,
             timer_pin=pin('B', 1, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)
        # 4PM actuator and input capture on the same timer conflict.
        Port(1, usart=0, timer=3, channel=4, role=omni.ROLE_CONSUMER, protocol=omni.FOURPM,
             timer_pin=pin('B', 1, 2))
        self.assertEqual(L.t_check(2, omni.ctypes.byref(culprit)), omni.E_CONFLICT)


class FourpmOutputPorts(FourpmPorts):
    """The same, with actuators and sources in an omni_output_port_t."""

    def setUp(self):
        super().setUp()
        Port.small_outputs = True
        self.addCleanup(setattr, Port, 'small_outputs', False)


if __name__ == '__main__':
    unittest.main()
