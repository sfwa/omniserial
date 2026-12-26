"""omniserial on the host, through ctypes, with independent Python encoders to test it against.

The library is built once per process from src/*.c, tests/host_hal.c (a HAL that records what it
is asked) and tests/shim.c (flat entry points).  The encoders here follow the wire specifications
directly and share no code with the C sources, so a matching error in an encoder and its decoder
does not cancel out.
"""

import ctypes
import os
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(ROOT, 'build', 'host')
CC = os.environ.get('CC', 'cc')

# src/omni_defs.h
(PROTO_NONE, PWM, ONESHOT125, PPM, DSHOT, DSHOT_BIDIR, SBUS, CRSF, IBUS_RC, IBUS_TELEM, DSM, SRXL2,
 ESC_TELEM, FOURPM) = range(14)
ROLE_RC_INPUT, ROLE_ACTUATOR, ROLE_CONSUMER, ROLE_SENSOR, ROLE_OBSERVER, ROLE_SOURCE = range(1, 7)
# src/omni.h
OK, E_ARGUMENT, E_RANGE, E_SPACE, E_CONFLICT, E_UNSUPPORTED, E_STATE, E_HAL, E_BUSY, E_TIMEOUT, E_VERIFY = range(11)
RX_FRAMING, RX_PARITY, RX_NOISE, RX_OVERRUN, RX_IDLE, RX_RESTART = 1, 2, 4, 8, 16, 32
EDGE_GAP, EDGE_DISCONTINUITY = 1, 2
HW_INVERTED = 8
UNAVAILABLE, NO, YES = 0, 1, 2
ENC_NONE, ENC_SBUS, ENC_CRSF, ENC_IBUS, ENC_DSM10, ENC_DSM11, ENC_SRXL2, ENC_PULSE = range(8)
PARITY_NONE, PARITY_EVEN, PARITY_ODD = range(3)
DUPLEX_RX, DUPLEX_TX, DUPLEX_HALF, DUPLEX_FULL = range(4)
# src/detect.h
UNKNOWN, CANDIDATE, IDENTIFIED, AMBIGUOUS, LOST = range(5)
# src/port.h
(EV_NONE, EV_DETECTION, EV_LINK, EV_CHANNELS, EV_CRSF_LINK, EV_CRSF_BATTERY, EV_CRSF_GPS, EV_CRSF_ATTITUDE,
 EV_CRSF_OTHER, EV_ESC_TELEM, EV_DSHOT, EV_DSHOT_TELEM, EV_EDT, EV_PULSE, EV_SRXL2, EV_HAL_ERROR, EV_OVERRUN,
 EV_FOURPM_CMD, EV_FOURPM_TELEM) = range(19)
LINK_NONE, LINK_UP, LINK_LOST = range(3)
SRXL2_PASSIVE, SRXL2_DEVICE = 0, 1
EDT_OFF, EDT_REQUESTED, EDT_ON, EDT_DISABLING = range(4)
# src/fourpm.h
FOURPM_MODE_STOP, FOURPM_MODE_DUTY, FOURPM_MODE_BRAKE, FOURPM_MODE_CONTROL = range(4)
FOURPM_KIND_CMD, FOURPM_KIND_TELEM = 0, 1


def pin(port, num, af):
    return ((ord(port) - ord('A') + 1) << 8) | (num << 4) | af


def build():
    srcs = sorted(os.path.join(ROOT, 'src', f) for f in os.listdir(os.path.join(ROOT, 'src')) if f.endswith('.c'))
    srcs += [os.path.join(ROOT, 'tests', 'host_hal.c'), os.path.join(ROOT, 'tests', 'shim.c')]
    headers = [os.path.join(ROOT, 'src', f) for f in os.listdir(os.path.join(ROOT, 'src')) if f.endswith('.h')]
    out = os.path.join(BUILD, 'libomni.so')
    if not os.path.exists(out) or os.path.getmtime(out) < max(os.path.getmtime(p) for p in srcs + headers):
        os.makedirs(BUILD, exist_ok=True)
        subprocess.check_call([CC, '-std=c11', '-O1', '-g', '-Wall', '-Wextra', '-Wshadow', '-Wundef', '-Werror',
                               '-fPIC', '-shared', '-I' + os.path.join(ROOT, 'src')] + srcs + ['-o', out])
    return out


_lib = None


CALLBACK = ctypes.CFUNCTYPE(None)


def lib():
    global _lib
    if _lib is None:
        _lib = ctypes.CDLL(build())
        L = _lib
        u8p = ctypes.POINTER(ctypes.c_uint8)
        u16p = ctypes.POINTER(ctypes.c_uint16)
        u32p = ctypes.POINTER(ctypes.c_uint32)
        L.t_init.argtypes = [ctypes.c_int, u32p, u32p, ctypes.c_uint32]
        L.t_crc16_a001.argtypes = [ctypes.c_char_p, ctypes.c_int]
        L.t_crc16_a001.restype = ctypes.c_uint16
        L.t_esc_connect_message.argtypes = [u8p]
        L.t_esc_address_message.argtypes = [ctypes.c_uint16, u8p]
        L.t_esc_read_message.argtypes = [ctypes.c_uint16, u8p]
        L.t_esc_restart_message.argtypes = [u8p]
        L.t_esc_acknowledged.argtypes = [ctypes.c_char_p, ctypes.c_int]
        L.t_esc_read_reply.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int, u8p]
        L.t_esc_info.argtypes = [ctypes.c_char_p, ctypes.c_int, u32p]
        L.t_esc_connect.argtypes = [u32p]
        L.t_esc_read.argtypes = [ctypes.c_uint32, u8p, ctypes.c_uint32]
        L.t_esc_buffer_message.argtypes = [ctypes.c_uint16, u8p]
        L.t_esc_program_message.argtypes = [u8p]
        L.t_esc_erase_message.argtypes = [u8p]
        L.t_esc_erase.argtypes = [ctypes.c_uint32]
        for name in ('t_esc_write', 't_esc_verify'):
            getattr(L, name).argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
        L.t_esc_flash.argtypes = [ctypes.c_uint16, ctypes.c_uint32, ctypes.c_char_p, ctypes.c_uint32]
        for name in ('t_esc_page', 't_esc_shift', 't_esc_am32_settings'):
            getattr(L, name).argtypes = [ctypes.c_uint16]
        L.t_esc_am32_settings.restype = ctypes.c_uint32
        L.host_onewire_emulate.argtypes = [ctypes.c_uint16, ctypes.c_uint16]
        L.host_onewire_emulate_arm.argtypes = [ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint8]
        L.host_onewire_flash_set.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_int]
        L.host_onewire_flash_get.argtypes = [ctypes.c_uint32, u8p, ctypes.c_int]
        L.host_onewire_stuck.argtypes = [ctypes.c_uint16, ctypes.c_uint8]
        L.host_onewire_reply.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int]
        L.host_onewire_sent.argtypes = [ctypes.c_int, u8p]
        L.host_onewire_baud.restype = ctypes.c_uint32
        L.t_ap_command.argtypes = [ctypes.c_uint8, u8p]
        L.t_ap_get_device.argtypes = [ctypes.c_uint8, u8p]
        L.t_ap_prog_multi.argtypes = [ctypes.c_char_p, ctypes.c_uint16, u8p]
        L.t_ap_set_baud.argtypes = [ctypes.c_uint32, u8p]
        L.t_ap_reply.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int, u8p, u8p]
        L.t_ap_image_crc.argtypes = [ctypes.c_char_p, ctypes.c_uint32, ctypes.c_uint32]
        L.t_ap_image_crc.restype = ctypes.c_uint32
        L.t_ap_sync.argtypes = [ctypes.c_uint32]
        L.t_ap_identify.argtypes = [u32p]
        L.t_ap_program.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
        L.t_ap_get_crc.argtypes = [u32p]
        L.t_ap_flash.argtypes = [ctypes.c_char_p, ctypes.c_uint32, ctypes.c_uint32]
        L.host_link_emulate.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_int]
        L.host_link_flash_get.argtypes = [ctypes.c_uint32, u8p, ctypes.c_int]
        L.host_link_flash_set.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_int]
        L.host_link_stuck.argtypes = [ctypes.c_uint32, ctypes.c_uint8]
        L.host_link_baud.restype = ctypes.c_uint32
        L.t_rx.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_uint8]
        L.t_edge.argtypes = [ctypes.c_int, ctypes.c_uint32, ctypes.c_uint8, ctypes.c_uint8]
        L.t_poll.argtypes = [ctypes.c_int, ctypes.c_uint32]
        L.t_redetect.argtypes = [ctypes.c_int, ctypes.c_uint32]
        L.t_event.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_int32)]
        L.t_status.argtypes = [ctypes.c_int, u32p]
        L.t_channels.argtypes = [ctypes.c_int, u16p, u32p]
        L.t_channels.restype = ctypes.c_uint32
        L.t_age.argtypes = [ctypes.c_int, ctypes.c_uint8, ctypes.c_uint32]
        L.t_age.restype = ctypes.c_uint32
        L.t_check.argtypes = [ctypes.c_int, u32p]
        L.t_pulse.argtypes = [ctypes.c_int, ctypes.c_uint32]
        L.t_dshot.argtypes = [ctypes.c_int, ctypes.c_uint16, ctypes.c_int, ctypes.c_uint32]
        L.t_fourpm.argtypes = [ctypes.c_int, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint32]
        L.t_fourpm_telem.argtypes = [ctypes.c_int, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16]
        L.t_send_channels.argtypes = [ctypes.c_int, u16p, ctypes.c_uint8, ctypes.c_uint8]
        L.t_send.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_uint16]
        L.t_srxl2_telemetry.argtypes = [ctypes.c_int, ctypes.c_char_p]
        L.t_esc_requested.argtypes = [ctypes.c_int, ctypes.c_uint8, ctypes.c_uint32]
        L.t_ibus_sensor.argtypes = [ctypes.c_int, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint32]
        L.t_has_ibus_sensors.argtypes = [ctypes.c_int]
        L.host_uart.argtypes = [ctypes.c_int, u32p]
        L.host_timer.argtypes = [ctypes.c_int, u32p]
        L.host_edges.argtypes = [ctypes.c_int, u32p]
        L.host_intervals.argtypes = [ctypes.c_int, u32p]
        L.host_compare.argtypes = [ctypes.c_int, u16p]
        L.host_take_tx.argtypes = [ctypes.c_int, u8p, ctypes.c_int]
        L.host_refuse.argtypes = [ctypes.c_int, ctypes.c_int]
        L.host_link_chatter.argtypes = [ctypes.c_int]
        L.host_link_chatter_late.argtypes = [ctypes.c_uint32, ctypes.c_int]
        L.host_link_spent_us.restype = ctypes.c_uint64
        L.host_waveform_hz.argtypes = [ctypes.c_int, ctypes.c_uint32]
        L.host_waveform_on_send.argtypes = [ctypes.c_int, CALLBACK]
        L.omni_crc8_d5.argtypes = [ctypes.c_uint8, ctypes.c_char_p, ctypes.c_size_t]
        L.omni_crc8_d5.restype = ctypes.c_uint8
        L.omni_crc8_07.argtypes = [ctypes.c_uint8, ctypes.c_char_p, ctypes.c_size_t]
        L.omni_crc8_07.restype = ctypes.c_uint8
        L.omni_crc8_2f.argtypes = [ctypes.c_uint8, ctypes.c_char_p, ctypes.c_size_t]
        L.omni_crc8_2f.restype = ctypes.c_uint8
        L.omni_crc16_xmodem.argtypes = [ctypes.c_uint16, ctypes.c_char_p, ctypes.c_size_t]
        L.omni_crc16_xmodem.restype = ctypes.c_uint16
        L.omni_dshot_frame.argtypes = [ctypes.c_uint16, ctypes.c_bool, ctypes.c_bool]
        L.omni_dshot_frame.restype = ctypes.c_uint16
        L.omni_dshot_reply_levels.argtypes = [ctypes.c_uint16]
        L.omni_dshot_reply_levels.restype = ctypes.c_uint32
        L.omni_dshot_reply_unpack.argtypes = [ctypes.c_uint32, u16p]
        L.omni_fourpm_encode_period.argtypes = [ctypes.c_uint32]
        L.omni_fourpm_encode_period.restype = ctypes.c_uint16
        L.omni_fourpm_decode_period.argtypes = [ctypes.c_uint16]
        L.omni_fourpm_decode_period.restype = ctypes.c_uint16
        L.omni_fourpm_erpm.argtypes = [ctypes.c_uint16]
        L.omni_fourpm_erpm.restype = ctypes.c_uint32
        L.omni_sbus_encode.argtypes = [u16p, ctypes.c_uint8, ctypes.c_uint8, u8p]
        L.omni_ibus_rc_encode.argtypes = [u16p, ctypes.c_uint8, u8p]
        L.omni_esc_telem_encode.argtypes = [ctypes.c_void_p, u8p]
        L.t_sbus_decode.argtypes = [ctypes.c_char_p, u16p, u32p]
        L.t_dsm_channels.argtypes = [ctypes.c_char_p, ctypes.c_uint8, u16p, u32p]
        L.t_ibus_rc_decode.argtypes = [ctypes.c_char_p, ctypes.c_uint8, u16p, u32p]
        L.t_dshot_unpack.argtypes = [ctypes.c_uint16, ctypes.c_int, u32p]
        L.t_dshot_reply_edges.argtypes = [u32p, u8p, ctypes.c_int, ctypes.c_uint32, ctypes.c_uint32, u16p]
        L.t_dshot_rx.argtypes = [u32p, u8p, ctypes.c_int, ctypes.c_uint32, u32p, ctypes.c_int]
        L.t_fourpm_pack_cmd.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16, u8p]
        L.t_fourpm_unpack_cmd.argtypes = [ctypes.c_char_p, u32p]
        L.t_fourpm_pack_telem.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16, u8p]
        L.t_fourpm_unpack_telem.argtypes = [ctypes.c_char_p, u32p]
        L.t_fourpm_timing.argtypes = [ctypes.c_uint32, ctypes.c_uint8, u32p]
        L.t_fourpm_encode_intervals.argtypes = [ctypes.c_uint32, ctypes.c_uint8, ctypes.c_char_p, ctypes.c_uint8, u32p]
        L.t_fourpm_decode_edges.argtypes = [u32p, u8p, u8p, ctypes.c_int, ctypes.c_uint32, ctypes.c_uint8,
                                          ctypes.c_uint8, u8p, ctypes.c_uint8]
        L.t_fourpm_rx.argtypes = [u32p, u8p, u8p, ctypes.c_int, ctypes.c_uint32, ctypes.c_uint8,
                                ctypes.c_uint8, u32p, ctypes.c_int, u32p]
    return _lib


def arr(ctype, values, n=None):
    values = list(values)
    n = len(values) if n is None else n
    return (ctype * n)(*values)


# ---- Reference encoders (from the specifications) -------------------------------------------

def crc8(data, poly, init=0):
    crc = init
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def crc16_xmodem(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def pack11(values):
    """Channels of 11 bits, least significant bit first (SBUS, CRSF)."""
    bits = 0
    for i, v in enumerate(values):
        bits |= (v & 0x7FF) << (11 * i)
    return bits.to_bytes(len(values) * 11 // 8, 'little')


def sbus_frame(channels, ch17=0, ch18=0, frame_lost=0, failsafe=0, footer=0x00):
    flags = ch17 | (ch18 << 1) | (frame_lost << 2) | (failsafe << 3)
    return bytes([0x0F]) + pack11(channels) + bytes([flags, footer])


def crsf_frame(ftype, payload, sync=0xC8):
    body = bytes([ftype]) + bytes(payload)
    return bytes([sync, len(body) + 1]) + body + bytes([crc8(body, 0xD5)])


def crsf_channels(channels, sync=0xC8):
    return crsf_frame(0x16, pack11(channels), sync)


def ibus_rc(channels, variant18=False):
    words = [0] * 14
    for i in range(14):
        words[i] = channels[i] & (0xFFF if variant18 else 0xFFFF)
    if variant18:
        for k in range(4):  # channels 15..18 in the top nibbles of slots 3k..3k+2
            v = channels[14 + k]
            for j in range(3):
                words[3 * k + j] |= ((v >> (4 * j)) & 0xF) << 12
    body = bytes([0x20, 0x40]) + b''.join(w.to_bytes(2, 'little') for w in words)
    return body + ((0xFFFF - sum(body)) & 0xFFFF).to_bytes(2, 'little')


def ibus_packet(command, address, data=b''):
    body = bytes([4 + len(data), command | address]) + bytes(data)
    return body + ((0xFFFF - sum(body)) & 0xFFFF).to_bytes(2, 'little')


def dsm_frame(pairs, resolution=11, fades=0, system=0xA2):
    words = []
    for cid, v in pairs:
        words.append((cid << 11) | (v & 0x7FF) if resolution == 11 else (cid << 10) | (v & 0x3FF))
    words += [0xFFFF] * (7 - len(words))
    return bytes([fades, system]) + b''.join(w.to_bytes(2, 'big') for w in words)


def srxl2_packet(ptype, payload):
    body = bytes([0xA6, ptype, len(payload) + 5]) + bytes(payload)
    return body + crc16_xmodem(body).to_bytes(2, 'big')


def srxl2_handshake(src, dest, priority=10, baud=1, info=0, uid=0):
    return srxl2_packet(0x21, bytes([src, dest, priority, baud, info]) + uid.to_bytes(4, 'little'))


def srxl2_channels(values, mask, reply_id=0, rssi=-50, losses=0, failsafe=False):
    payload = bytes([1 if failsafe else 0, reply_id, rssi & 0xFF]) + losses.to_bytes(2, 'little') + \
        mask.to_bytes(4, 'little') + b''.join(v.to_bytes(2, 'little') for v in values)
    return srxl2_packet(0xCD, payload)


def esc_telem(temperature, voltage, current, consumption, erpm):
    body = bytes([temperature]) + voltage.to_bytes(2, 'big') + current.to_bytes(2, 'big') + \
        consumption.to_bytes(2, 'big') + erpm.to_bytes(2, 'big')
    return body + bytes([crc8(body, 0x07)])


def dshot_frame(value, telemetry=False, bidir=False):
    v = (value << 1) | int(telemetry)
    csum = (v ^ (v >> 4) ^ (v >> 8)) & 0xF
    if bidir:
        csum = ~csum & 0xF
    return (v << 4) | csum


GCR = [0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17, 0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F]


def dshot_reply_edges(value12, bit_ns, start_ns=0):
    """A bidirectional reply as (time_ns, level) edges: checksum so that the nibbles XOR to 0xF,
    GCR to 20 bits, a 0 start bit then the 20 bits as transitions (1 = level change)."""
    csum = (value12 ^ (value12 >> 4) ^ (value12 >> 8)) & 0xF
    word = (value12 << 4) | (~csum & 0xF)
    gcr = 0
    for k in range(4):
        gcr = (gcr << 5) | GCR[(word >> (12 - 4 * k)) & 0xF]
    edges = [(start_ns, 0)]      # the fall from idle that starts the reply
    level = 0
    for i in range(20):
        bit = (gcr >> (19 - i)) & 1
        if bit:
            level ^= 1
            edges.append((start_ns + (i + 1) * bit_ns, level))
    if level == 0:              # the line returns to idle (high) after the reply
        edges.append((start_ns + 21 * bit_ns, 1))
    return edges


def dshot_edges(frame, rate, start_ns=0, inverted=False):
    """One DShot command as (time_ns, level) edges."""
    bit = 1e6 / rate
    edges = []
    active, idle = (0, 1) if inverted else (1, 0)
    for i in range(16):
        b = (frame >> (15 - i)) & 1
        t = start_ns + i * bit
        edges.append((int(round(t)), active))
        edges.append((int(round(t + bit * (0.75 if b else 0.375))), idle))
    return edges


def fourpm_gray(byte):
    """Self-inverse 2-bit Gray map across four dibits: 00->00, 01->01, 10->11, 11->10."""
    return (byte ^ ((byte & 0xAA) >> 1)) & 0xFF


def fourpm_cmd(mode, value, dir=0, seq=0):
    """3-byte 4PM command frame (FC -> ESC) with CRC-8/AUTOSAR (0x2F, init 0x00)."""
    b0 = ((mode & 3) << 6) | ((1 if dir else 0) << 5) | ((1 if seq else 0) << 4) | ((value >> 8) & 0xF)
    b1 = value & 0xFF
    body = bytes([b0, b1])
    return body + bytes([crc8(body, 0x2F, 0)])


def fourpm_telem(period_code, aux_id=0, aux_val=0, fault=0):
    """4-byte 4PM telemetry reply (ESC -> FC) with CRC-8/AUTOSAR (0x2F, init 0x00)."""
    b0 = ((1 if fault else 0) << 7) | ((aux_id & 7) << 4) | ((period_code >> 8) & 0xF)
    b1 = period_code & 0xFF
    b2 = aux_val & 0xFF
    body = bytes([b0, b1, b2])
    return body + bytes([crc8(body, 0x2F, 0)])


def fourpm_edges(frame_bytes, start_ns=0, scale=1, drift=1.0):
    """Symmetric 4PM frame as (time_ns, level) alternating edges (idle high, first edge falling)."""
    ns_per_cycle = 1e9 * scale * drift / 49000000.0
    bins = (40, 56, 72, 88)
    t = float(start_ns)
    level = 0
    edges = [(int(round(t)), level)]
    t += 128 * ns_per_cycle
    level ^= 1
    edges.append((int(round(t)), level))
    for b in frame_bytes:
        g = fourpm_gray(b)
        for shift in (6, 4, 2, 0):
            t += bins[(g >> shift) & 3] * ns_per_cycle
            level ^= 1
            edges.append((int(round(t)), level))
    return edges


def uart_bits(byte, parity, stop_bits):
    bits = [0] + [(byte >> i) & 1 for i in range(8)]
    if parity == PARITY_EVEN:
        bits.append(bin(byte).count('1') & 1)
    elif parity == PARITY_ODD:
        bits.append(1 - (bin(byte).count('1') & 1))
    return bits + [1] * stop_bits


def uart_edges(data, baud, parity, stop_bits, invert, start_ns):
    """Line transitions of bytes sent back to back from start_ns."""
    bit = 1e9 / baud
    edges = []
    level = 1
    t = start_ns
    for b in data:
        for x in uart_bits(b, parity, stop_bits):
            if x != level:
                edges.append((int(round(t)), x ^ invert))
                level = x
            t += bit
    return edges


# ---- Ports ----------------------------------------------------------------------------------

class Port:
    """One port of the shim, with its board wiring and configuration."""

    small_outputs = False       # timer outputs as omni_output_port_t, not omni_full_port_t

    def __init__(self, index=0, usart=6, timer=3, channel=2, dma=0, rx_pin=None, tx_pin=None, timer_pin=None,
                 flags=0, role=ROLE_RC_INPUT, protocol=PROTO_NONE, allowed=None, variant=0, ibus_variant=0,
                 rate=0, period_us=0, srxl2_policy=SRXL2_PASSIVE, srxl2_id=0, srxl2_uid=0, link_timeout_ms=0,
                 redetect=0, dshot_zero=0, dshot_one=0, fourpm_scale=0, now=0, output=None):
        self.L = lib()
        self.i = index
        self.usart, self.timer = usart, timer
        if output is None:
            output = self.small_outputs and (role == ROLE_ACTUATOR or (role == ROLE_SOURCE and protocol == FOURPM))
        rx_pin = pin('C', 7, 7) if rx_pin is None else rx_pin
        tx_pin = pin('C', 6, 7) if tx_pin is None else tx_pin
        timer_pin = pin('C', 7, 2) if timer_pin is None else timer_pin
        hw = arr(ctypes.c_uint32, [usart, timer, channel, dma, rx_pin, tx_pin, timer_pin, flags])
        cfg = arr(ctypes.c_uint32, [role, protocol, 0xFFFFFFFF if allowed is None else allowed, variant, ibus_variant,
                                    rate, period_us, srxl2_policy, srxl2_id, srxl2_uid, link_timeout_ms, redetect,
                                    dshot_zero, dshot_one, fourpm_scale, int(output)])
        self.result = self.L.t_init(index, hw, cfg, now)
        self.now = now

    def rx(self, data, flags=0):
        self.L.t_rx(self.i, bytes(data), len(data), flags)

    def edge(self, ticks, level, flags=0):
        self.L.t_edge(self.i, ticks & 0xFFFFFFFF, level, flags)

    def poll(self, now=None):
        if now is not None:
            self.now = now
        self.L.t_poll(self.i, self.now & 0xFFFFFFFF)

    def events(self):
        out = []
        v = (ctypes.c_int32 * 9)()
        while self.L.t_event(self.i, v):
            out.append(tuple(v))
        return out

    def status(self):
        v = (ctypes.c_uint32 * 10)()
        self.L.t_status(self.i, v)
        keys = ['detection', 'protocol', 'link', 'failsafe', 'frame_lost', 'baud', 'dshot_rate', 'frames',
                'rx_overruns', 'edge_overruns']
        return dict(zip(keys, list(v)))

    def channels(self):
        values = (ctypes.c_uint16 * 32)()
        meta = (ctypes.c_uint32 * 6)()
        present = self.L.t_channels(self.i, values, meta)
        return present, list(values), list(meta)

    def uart(self):
        v = (ctypes.c_uint32 * 7)()
        self.L.host_uart(self.usart, v)
        keys = ['on', 'starts', 'baud', 'parity', 'stop_bits', 'invert', 'duplex']
        return dict(zip(keys, list(v)))

    def timer_state(self):
        v = (ctypes.c_uint32 * 11)()
        self.L.host_timer(self.timer, v)
        keys = ['capture_on', 'capture_starts', 'capture_min_hz', 'pulse_on', 'period_ns', 'width',
                'waveform_on', 'inverted', 'sends', 'then_capture', 'bit_ns']
        return dict(zip(keys, list(v)))

    def edges_state(self):
        v = (ctypes.c_uint32 * 4)()
        self.L.host_edges(self.timer, v)
        keys = ['on', 'idle_high', 'sends', 'reply_edges']
        return dict(zip(keys, list(v)))

    def intervals(self):
        out = (ctypes.c_uint32 * 24)()
        n = self.L.host_intervals(self.timer, out)
        return list(out[:n])

    def compare(self):
        out = (ctypes.c_uint16 * 32)()
        n = self.L.host_compare(self.timer, out)
        return list(out[:n])

    def take_tx(self):
        out = (ctypes.c_uint8 * 1024)()
        n = self.L.host_take_tx(self.usart, out, 1024)
        return bytes(out[:n])

    def tx_done(self):
        self.L.t_tx_done(self.i)


def reset():
    lib().host_reset()


class Line:
    """A transmitter on a port's wire.  Frames are queued with their start times; each tick
    delivers what the port's current listening configuration would receive: the bytes when its
    UART matches the transmitter's format (within 2.5 % in rate), damaged bytes when it does not,
    and edges when its timer is capturing."""

    def __init__(self, port, baud=None, parity=PARITY_NONE, stop_bits=1, invert=0, hw_inverted=0):
        self.port = port
        self.baud, self.parity, self.stop_bits, self.invert = baud, parity, stop_bits, invert
        self.hw_inverted = hw_inverted
        self.frames = []        # (start_ns, bytes)
        self.raw_edges = []     # (time_ns, level) for non-UART signals

    def send(self, t_ns, data):
        self.frames.append((t_ns, bytes(data)))

    def edges(self, edges):
        self.raw_edges.extend(edges)

    def _matches(self, u):
        if not self.baud or not u['on']:
            return False
        return (abs(u['baud'] - self.baud) <= 0.025 * self.baud and u['parity'] == self.parity and
                u['stop_bits'] == self.stop_bits and (u['invert'] ^ self.hw_inverted) == self.invert)

    def run(self, t0_ns, t1_ns, hz=None):
        p = self.port
        u = p.uart()
        tm = p.timer_state()
        due = [f for f in self.frames if t0_ns <= f[0] < t1_ns]
        if u['on']:
            if self._matches(u):
                for _, data in due:
                    p.rx(data, RX_IDLE)
            else:
                for _, data in due:
                    p.rx(bytes((b * 7 + 3) & 0xFF for b in data[: max(1, len(data) // 2)]), RX_FRAMING)
        if tm['capture_on'] and hz:
            edges = [e for e in self.raw_edges if t0_ns <= e[0] < t1_ns]
            for t, data in due:
                edges += uart_edges(data, self.baud, self.parity, self.stop_bits, self.invert, t)
            for t, level in sorted(edges):
                p.edge(int(t * hz // 1000000000), level)


def run_line(port, line, until_ms, start_ms=0, hz_of=lambda p: p.timer_state()['capture_min_hz']):
    """Advance in 1 ms steps: deliver, poll, collect events (returned)."""
    events = []
    for ms in range(start_ms, until_ms):
        line.run(ms * 1000000, (ms + 1) * 1000000, hz_of(port) or None)
        port.poll(ms + 1)
        events += port.events()
    return events
