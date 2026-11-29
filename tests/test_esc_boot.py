"""The BLHeli bootloader link (src/esc_boot.c): the codec against the wire format, and the sessions
over the host HAL's scripted one-wire link.  The replies are a Bluejay ESC's (an AocodaRC Warrior
3065S, EFM8BB51) as read on a TBS Lucid H7."""

import ctypes
import unittest

import omni

L = omni.lib()


def crc(data):
    """CRC-16/ARC: polynomial 0xA001 reflected, start 0."""
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0xA001 if c & 1 else c >> 1
    return c


def with_crc(data):
    c = crc(data)
    return bytes(data) + bytes([c & 0xFF, c >> 8])


def buf(n):
    return (ctypes.c_uint8 * n)()


INFO = bytes.fromhex('34373164e8b5060130')   # "471d", 0xE8B5, version 6, 1 page, acknowledged


class Codec(unittest.TestCase):
    def test_crc(self):
        self.assertEqual(L.t_crc16_a001(b'123456789', 9) & 0xFFFF, 0xBB3D)    # CRC-16/ARC check value
        self.assertEqual(L.t_crc16_a001(b'BLHeli', 6) & 0xFFFF, 0x7DF4)       # as the 4-way interface sends it

    def test_connect_message(self):
        out = buf(17)
        self.assertEqual(L.t_esc_connect_message(out), 17)
        self.assertEqual(bytes(out), bytes(8) + b'\rBLHeli' + bytes([0xF4, 0x7D]))

    def test_info(self):
        out = (ctypes.c_uint32 * 7)()
        self.assertEqual(L.t_esc_info(INFO, len(INFO), out), omni.OK)
        self.assertEqual(bytes(out[:4]).decode(), '471d')
        self.assertEqual(list(out[4:]), [0xE8B5, 6, 1])
        for bad in (INFO[:8], INFO[:8] + b'\xc1', b'X' + INFO[1:], INFO + b'\x00'):
            self.assertEqual(L.t_esc_info(bad, len(bad), out), omni.E_RANGE, bad.hex())

    def test_address_and_read_messages(self):
        out = buf(6)
        self.assertEqual(L.t_esc_address_message(0x3040, out), 6)
        self.assertEqual(bytes(out), with_crc([0xFF, 0x00, 0x30, 0x40]))
        out = buf(4)
        self.assertEqual(L.t_esc_read_message(64, out), 4)
        self.assertEqual(bytes(out), with_crc([0x03, 64]))
        self.assertEqual(L.t_esc_read_message(256, out), 4)
        self.assertEqual(bytes(out), with_crc([0x03, 0]))
        self.assertEqual(L.t_esc_read_message(0, out), 0)
        self.assertEqual(L.t_esc_read_message(257, out), 0)

    def test_write_and_erase_messages(self):
        out = buf(6)
        self.assertEqual(L.t_esc_buffer_message(64, out), 6)
        self.assertEqual(bytes(out), with_crc([0xFE, 0x00, 0x00, 64]))
        self.assertEqual(L.t_esc_buffer_message(256, out), 6)
        self.assertEqual(bytes(out), with_crc([0xFE, 0x00, 0x01, 0x00]))
        self.assertEqual(L.t_esc_buffer_message(0, out), 0)
        self.assertEqual(L.t_esc_buffer_message(257, out), 0)
        out = buf(4)
        self.assertEqual(L.t_esc_program_message(out), 4)
        self.assertEqual(bytes(out), with_crc([0x01, 0x01]))
        self.assertEqual(L.t_esc_erase_message(out), 4)
        self.assertEqual(bytes(out), with_crc([0x02, 0x01]))

    def test_restart_message(self):
        out = buf(4)
        self.assertEqual(L.t_esc_restart_message(out), 4)
        self.assertEqual(bytes(out), bytes(4))     # command 0, parameter 0, and their CRC, 0

    def test_replies(self):
        self.assertEqual(L.t_esc_acknowledged(b'\x30', 1), omni.OK)
        for bad in (b'', b'\xc1', b'\xc2', b'\x30\x30'):
            self.assertEqual(L.t_esc_acknowledged(bad, len(bad)), omni.E_RANGE)
        data = bytes(range(10))
        good = with_crc(data) + b'\x30'
        out = buf(10)
        self.assertEqual(L.t_esc_read_reply(good, len(good), 10, out), omni.OK)
        self.assertEqual(bytes(out), data)
        for bad in (good[:-1], good[:-1] + b'\xc2', bytes([good[0] ^ 1]) + good[1:], good + b'\x30'):
            self.assertEqual(L.t_esc_read_reply(bad, len(bad), 10, out), omni.E_RANGE)


class Sessions(unittest.TestCase):
    def setUp(self):
        L.host_onewire_reset()
        L.t_esc_forget()

    def reply(self, data, framing=0):
        L.host_onewire_reply(bytes(data), len(data), framing)

    def sent(self):
        out = []
        for k in range(L.host_onewire_sends()):
            b = buf(300)
            n = L.host_onewire_sent(k, b)
            out.append(bytes(b[:n]))
        return out

    def test_connect(self):
        self.reply(INFO)
        out = (ctypes.c_uint32 * 7)()
        self.assertEqual(L.t_esc_connect(out), omni.OK)
        self.assertEqual(list(out[4:]), [0xE8B5, 6, 1])
        self.assertEqual(self.sent(), [bytes(8) + b'\rBLHeli' + bytes([0xF4, 0x7D])])
        self.assertEqual(L.host_onewire_baud(), 19200)

    def test_connect_without_answer(self):
        out = (ctypes.c_uint32 * 7)()
        self.assertEqual(L.t_esc_connect(out), omni.E_TIMEOUT)
        self.reply(INFO[:5], framing=1)
        self.assertEqual(L.t_esc_connect(out), omni.E_RANGE)

    def test_restart(self):
        # Zeros only, enough to finish a 256-byte buffer and its CRC and then restart.
        self.assertEqual(L.t_esc_restart(), omni.OK)
        sent = b''.join(self.sent())
        self.assertGreaterEqual(len(sent), 256 + 2 + 4)
        self.assertEqual(sent, bytes(len(sent)))

    def test_read_in_chunks(self):
        flash = bytes((i * 7 + 3) & 0xFF for i in range(100))
        for start, k in ((0, 64), (64, 36)):
            self.reply(b'\x30')
            self.reply(with_crc(flash[start:start + k]) + b'\x30')
        out = buf(100)
        self.assertEqual(L.t_esc_read(0x3000, out, 100), omni.OK)
        self.assertEqual(bytes(out), flash)
        self.assertEqual(self.sent(), [with_crc([0xFF, 0, 0x30, 0x00]), with_crc([0x03, 64]),
                                       with_crc([0xFF, 0, 0x30, 0x40]), with_crc([0x03, 36])])

    def test_read_stops_at_a_bad_reply(self):
        self.reply(b'\x30')
        good = with_crc(bytes(range(64)))
        self.reply(good[:-1] + bytes([good[-1] ^ 0xFF]) + b'\x30')   # CRC damaged
        out = buf(64)
        self.assertEqual(L.t_esc_read(0x1A00, out, 64), omni.E_RANGE)
        self.assertEqual(len(self.sent()), 2)
        L.host_onewire_reset()
        self.reply(b'\xc1')                                          # address refused
        self.assertEqual(L.t_esc_read(0x1A00, out, 64), omni.E_RANGE)
        L.host_onewire_reset()
        self.assertEqual(L.t_esc_read(0xFFF0, out, 64), omni.E_ARGUMENT)   # past the 16-bit space
        self.assertEqual(L.t_esc_read(1, out, 0xFFFFFFFF), omni.E_ARGUMENT)  # not wrapped round to 0
        self.assertEqual(self.sent(), [])

    def test_write_on_the_wire(self):
        # Set address (acknowledged), set buffer (no reply), the bytes, their CRC (acknowledged),
        # program (acknowledged), as Betaflight's 4-way interface sends them.
        for r in (b'\x30', b'', b'', b'\x30', b'\x30'):
            self.reply(r)
        data = bytes(range(40))
        self.assertEqual(L.t_esc_write(0x1A00, data, len(data)), omni.OK)
        c = crc(data)
        self.assertEqual(self.sent(), [with_crc([0xFF, 0, 0x1A, 0x00]), with_crc([0xFE, 0, 0, 40]), data,
                                       bytes([c & 0xFF, c >> 8]), with_crc([0x01, 0x01])])

    def test_refused_buffer(self):
        self.reply(b'\x30')
        self.reply(b'\xc2')                 # an answer to set buffer is a refusal
        self.assertEqual(L.t_esc_write(0x1A00, bytes(8), 8), omni.E_RANGE)

    def test_erase_on_the_wire(self):
        self.reply(b'\x30')
        self.reply(b'\x30')
        self.assertEqual(L.t_esc_erase(0x1A00), omni.OK)
        self.assertEqual(self.sent(), [with_crc([0xFF, 0, 0x1A, 0x00]), with_crc([0x02, 0x01])])
        L.host_onewire_reset()
        self.reply(b'\x30')
        self.reply(b'\xc5')                 # its own pages
        self.assertEqual(L.t_esc_erase(0x1C00), omni.E_RANGE)


def flash_get(address, n):
    out = buf(n)
    L.host_onewire_flash_get(address, out, n)
    return bytes(out)


class Bootloader(unittest.TestCase):
    """Against a model of the bootloader as BLHeliBootLoad.inc has it (tests/host_hal.c): an
    EFM8BB21 with its bootloader from 0x1C00 and BLHeli_S settings at 0x1A00."""

    def setUp(self):
        L.host_onewire_reset()
        L.host_onewire_emulate(0xE8B2, 0x1C00)
        out = (ctypes.c_uint32 * 7)()
        self.assertEqual(L.t_esc_connect(out), omni.OK)
        self.assertEqual(list(out[4:]), [0xE8B2, 6, 1])

    def test_configure(self):
        """Read the settings page, change it, flash it back; the firmware below is untouched."""
        firmware = bytes((i * 13 + 5) & 0xFF for i in range(0x1A00))
        settings = bytes((i * 3) & 0xFF for i in range(512))
        L.host_onewire_flash_set(0, firmware, len(firmware))
        L.host_onewire_flash_set(0x1A00, settings, 512)
        page = buf(512)
        self.assertEqual(L.t_esc_read(0x1A00, page, 512), omni.OK)
        self.assertEqual(bytes(page), settings)
        changed = bytearray(page)
        changed[0x00:0x04] = b'\x10\x20\x30\x40'
        changed[0x40] = 0xFF                 # bits set again: only an erase can do that
        self.assertEqual(L.t_esc_flash(512, 0x1A00, bytes(changed), 512), omni.OK)
        self.assertEqual(flash_get(0x1A00, 512), bytes(changed))
        self.assertEqual(flash_get(0, 0x1A00), firmware)
        self.assertEqual(L.host_onewire_erases(), 1)
        self.assertEqual(L.t_esc_restart(), omni.OK)
        self.assertEqual(L.host_onewire_state(), 0)       # back to where DShot starts the firmware

    def test_reflash(self):
        old = bytes(0x1A00)
        L.host_onewire_flash_set(0, old, len(old))
        image = bytes((i * 7 + 1) & 0xFF for i in range(0x1A00 - 100))   # its last page part full
        self.assertEqual(L.t_esc_flash(512, 0, image, len(image)), omni.OK)
        self.assertEqual(flash_get(0, len(image)), image)
        self.assertEqual(flash_get(len(image), 100), b'\xff' * 100)      # the rest of that page erased
        self.assertEqual(L.host_onewire_erases(), 13)
        self.assertLessEqual(L.host_onewire_max_sent(), 64)             # short exchanges only

    def test_write_needs_erased_flash(self):
        L.host_onewire_flash_set(0x0400, bytes(64), 64)
        data = b'\xa5' * 64
        self.assertEqual(L.t_esc_write(0x0400, data, 64), omni.OK)
        self.assertEqual(L.t_esc_verify(0x0400, data, 64), omni.E_VERIFY)   # 0 & 0xA5 is 0
        self.assertEqual(L.t_esc_erase(0x0400), omni.OK)
        self.assertEqual(L.t_esc_write(0x0400, data, 64), omni.OK)
        self.assertEqual(L.t_esc_verify(0x0400, data, 64), omni.OK)

    def test_read_back_catches_a_bad_cell(self):
        L.host_onewire_stuck(0x0213, 0x04)
        self.assertEqual(L.t_esc_flash(512, 0x0200, bytes(512), 512), omni.E_VERIFY)

    def test_bootloader_pages_refused(self):
        self.assertEqual(L.t_esc_erase(0x1C00), omni.E_RANGE)
        self.assertEqual(L.t_esc_flash(512, 0x1C00, bytes(512), 512), omni.E_RANGE)
        self.assertEqual(L.t_esc_flash(512, 0x1A10, bytes(16), 16), omni.E_ARGUMENT)   # off a page boundary
        self.assertEqual(L.t_esc_flash(512, 0xFE00, bytes(1024), 1024), omni.E_ARGUMENT)
        # Still in the command loop after the refusals.
        self.assertEqual(L.t_esc_flash(512, 0x0000, bytes(512), 512), omni.OK)


class ArmBootloader(unittest.TestCase):
    """BLHeli_32 and AM32 ESCs: the same protocol against a model of how AM32's bootloader behaves
    (tests/host_hal.c): its erase command erases nothing, a program erases the page it starts on,
    nothing below 0x1000 is written, and 128 KB parts take addresses shifted by 2."""

    def connect(self, size, page, align):
        L.host_onewire_reset()
        L.host_onewire_emulate_arm(size, page, align)
        out = (ctypes.c_uint32 * 7)()
        self.assertEqual(L.t_esc_connect(out), omni.OK)
        self.assertEqual(out[4], size << 8 | 0x06)
        self.assertEqual(out[6], 3)                        # its protocol version

    def test_from_signature(self):
        self.assertEqual(L.t_esc_page(0xE8B2), 512)        # EFM8BB21
        self.assertEqual(L.t_esc_page(0x1F06), 1024)       # 32 KB (STM32F051)
        self.assertEqual(L.t_esc_page(0x3506), 1024)       # 64 KB
        self.assertEqual(L.t_esc_page(0x9006), 512)        # outside the ARM range
        self.assertEqual([L.t_esc_shift(s) for s in (0xE8B2, 0x1F06, 0x3506, 0x2B06, 0x1606)], [0, 0, 0, 2, 2])
        self.assertEqual([L.t_esc_am32_settings(s) for s in (0xE8B2, 0x1F06, 0x3506, 0x2B06)],
                         [0, 0x7C00, 0xF800, 0x1F800])

    def configure(self, size, page, align, settings_at):
        self.connect(size, page, align)
        firmware = bytes((i * 13 + 5) & 0xFF for i in range(settings_at - 0x1000))
        L.host_onewire_flash_set(0x1000, firmware, len(firmware))
        old = bytes([1, 2, 0x0B]) + bytes(range(3, 192))   # byte 2: the bootloader's version
        L.host_onewire_flash_set(settings_at, old, 192)
        settings = buf(192)
        self.assertEqual(L.t_esc_read(settings_at, settings, 192), omni.OK)
        self.assertEqual(bytes(settings), old)
        changed = bytearray(settings)
        changed[17] = 0xFF                   # a bit set again: the page must be erased
        self.assertEqual(L.t_esc_flash(0, settings_at, bytes(changed), 192), omni.OK)
        self.assertEqual(flash_get(settings_at, 192), bytes(changed))
        self.assertEqual(flash_get(0x1000, len(firmware)), firmware)

    def test_configure_32k(self):
        self.configure(0x1F, 1024, 2, 0x7C00)              # STM32F051

    def test_configure_64k(self):
        self.configure(0x35, 2048, 8, 0xF800)              # STM32G071, 2 KB pages

    def test_configure_128k(self):
        """Settings at 0x1F800, reached by addresses shifted by 2."""
        self.configure(0x2B, 2048, 8, 0x1F800)
        self.assertEqual(L.t_esc_read(0x1F802, buf(4), 4), omni.E_ARGUMENT)   # not a multiple of 4

    def test_settings_version_byte(self):
        """The bootloader writes its own version into byte 2 of the settings: changing it fails the
        read-back."""
        self.connect(0x1F, 1024, 2)
        self.assertEqual(L.t_esc_flash(0, 0x7C00, bytes(192), 192), omni.E_VERIFY)
        self.assertEqual(flash_get(0x7C00, 4), bytes([0, 0, 0x0B, 0]))

    def test_reflash_two_kilobyte_pages(self):
        """A 64 KB STM32G071 has 2 KB pages, which its signature does not say: the 1 KB step works,
        the image starting on a page."""
        self.connect(0x35, 2048, 8)
        L.host_onewire_flash_set(0x1000, bytes(0xE800), 0xE800)
        image = bytes((i * 7 + 1) & 0xFF for i in range(0x3000 - 8))     # ends inside a page
        self.assertEqual(L.t_esc_flash(0, 0x1000, image, len(image)), omni.OK)
        self.assertEqual(flash_get(0x1000, len(image)), image)
        self.assertEqual(flash_get(0x1000 + len(image), 8), b'\xff' * 8)
        self.assertEqual(flash_get(0x4000, 16), bytes(16))                # the next page untouched
        self.assertLessEqual(L.host_onewire_max_sent(), 64)

    def test_off_a_real_page(self):
        """On a 1 KB boundary but not a 2 KB one: nothing erases that page, and the read-back says so."""
        self.connect(0x35, 2048, 8)
        L.host_onewire_flash_set(0x1000, bytes(0x1000), 0x1000)
        self.assertEqual(L.t_esc_flash(0, 0x1400, b'\xa5' * 1024, 1024), omni.E_VERIFY)

    def test_refusals(self):
        self.connect(0x1F, 1024, 2)
        self.assertEqual(L.t_esc_flash(0, 0x0C00, bytes(1024), 1024), omni.E_RANGE)    # the bootloader
        self.assertEqual(L.t_esc_read(0x0100, buf(4), 4), omni.E_RANGE)                # reserved addresses
        self.assertEqual(L.t_esc_write(0x1000, bytes(3), 3), omni.E_RANGE)             # half a word
        self.assertEqual(L.t_esc_flash(0, 0x1000, bytes(1024), 1024), omni.OK)
        self.assertEqual(L.t_esc_read(0x10000, buf(4), 4), omni.E_ARGUMENT)            # out of reach


if __name__ == '__main__':
    unittest.main()
