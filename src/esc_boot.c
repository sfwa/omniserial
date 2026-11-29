#include "esc_boot.h"

#include "crc.h"

#if OMNI_ESC_BOOT

/* ---- Codec --------------------------------------------------------------------------------- */

static uint16_t with_crc(uint8_t* msg, uint16_t n)
{
    const uint16_t crc = omni_crc16_a001(0, msg, n);
    msg[n] = (uint8_t)(crc & 0xFFU);
    msg[n + 1U] = (uint8_t)(crc >> 8);
    return (uint16_t)(n + 2U);
}

uint16_t omni_esc_boot_connect_message(uint8_t out[OMNI_ESC_BOOT_CONNECT_SIZE])
{
    /* Betaflight's 4-way interface sends the same: eight sync zeros and a CR ahead of "BLHeli". */
    static const char sign[] = "BLHeli";
    for (unsigned i = 0; i < 8U; i++) out[i] = 0;
    out[8] = 0x0D;
    for (unsigned i = 0; i < 6U; i++) out[9U + i] = (uint8_t)sign[i];
    return (uint16_t)(9U + with_crc(out + 9, 6));
}

int omni_esc_boot_info(const uint8_t* reply, uint16_t n, omni_esc_boot_info_t* out)
{
    if (!reply || !out) return OMNI_E_ARGUMENT;
    if (n != OMNI_ESC_BOOT_INFO_SIZE || reply[0] != '4' || reply[1] != '7' || reply[2] != '1' ||
        reply[8] != OMNI_ESC_BOOT_ACK)
        return OMNI_E_RANGE;
    for (unsigned i = 0; i < 4U; i++) out->revision[i] = (char)reply[i];
    out->revision[4] = '\0';
    out->signature = (uint16_t)((unsigned)reply[4] << 8 | reply[5]);
    out->version = reply[6];
    out->pages = reply[7];
    return OMNI_OK;
}

int omni_esc_boot_is_arm(const omni_esc_boot_info_t* info)
{
    const unsigned hi = info ? info->signature >> 8 : 0U;
    return info && (info->signature & 0xFFU) == 0x06U && hi > 0x00U && hi < 0x90U;
}

uint16_t omni_esc_boot_page(const omni_esc_boot_info_t* info)
{
    return omni_esc_boot_is_arm(info) ? (uint16_t)OMNI_ESC_BOOT_PAGE_ARM : (uint16_t)OMNI_ESC_BOOT_PAGE;
}

unsigned omni_esc_boot_shift(const omni_esc_boot_info_t* info)
{
    const unsigned size = omni_esc_boot_is_arm(info) ? info->signature >> 8 : 0U;
    return size == 0x2BU || size == 0x16U ? 2U : 0U;
}

uint32_t omni_esc_boot_am32_settings(const omni_esc_boot_info_t* info)
{
    switch (omni_esc_boot_is_arm(info) ? info->signature >> 8 : 0U) {
    case 0x1FU: return 0x7C00UL;
    case 0x35U: return 0xF800UL;
    case 0x2BU: return 0x1F800UL;
    default: return 0;
    }
}

uint16_t omni_esc_boot_address_message(uint16_t address, uint8_t out[6])
{
    out[0] = 0xFF;
    out[1] = 0;
    out[2] = (uint8_t)(address >> 8);
    out[3] = (uint8_t)(address & 0xFFU);
    return with_crc(out, 4);
}

uint16_t omni_esc_boot_read_message(uint16_t n, uint8_t out[4])
{
    if (n < 1U || n > 256U) return 0;
    out[0] = 0x03;
    out[1] = (uint8_t)(n & 0xFFU);   /* 256 is sent as 0 */
    return with_crc(out, 2);
}

uint16_t omni_esc_boot_buffer_message(uint16_t n, uint8_t out[6])
{
    if (n < 1U || n > 256U) return 0;
    out[0] = 0xFE;
    out[1] = 0;
    out[2] = (uint8_t)(n >> 8);
    out[3] = (uint8_t)(n & 0xFFU);
    return with_crc(out, 4);
}

uint16_t omni_esc_boot_program_message(uint8_t out[4])
{
    out[0] = 0x01;
    out[1] = 0x01;
    return with_crc(out, 2);
}

uint16_t omni_esc_boot_erase_message(uint8_t out[4])
{
    out[0] = 0x02;
    out[1] = 0x01;
    return with_crc(out, 2);
}

uint16_t omni_esc_boot_restart_message(uint8_t out[4])
{
    out[0] = 0;
    out[1] = 0;
    return with_crc(out, 2);
}

int omni_esc_boot_acknowledged(const uint8_t* reply, uint16_t n)
{
    return reply && n == 1U && reply[0] == OMNI_ESC_BOOT_ACK ? OMNI_OK : OMNI_E_RANGE;
}

int omni_esc_boot_read_reply(const uint8_t* reply, uint16_t reply_n, uint16_t n, uint8_t* data)
{
    if (!reply || !data) return OMNI_E_ARGUMENT;
    if (reply_n != n + 3U || reply[n + 2U] != OMNI_ESC_BOOT_ACK) return OMNI_E_RANGE;
    const uint16_t crc = (uint16_t)(reply[n] | (unsigned)reply[n + 1U] << 8);
    if (omni_crc16_a001(0, reply, n) != crc) return OMNI_E_RANGE;
    for (uint16_t i = 0; i < n; i++) data[i] = reply[i];
    return OMNI_OK;
}

/* ---- Sessions ------------------------------------------------------------------------------ */

#if OMNI_PORTS
/* The reply's first byte within 50 ms of the message, the rest without gaps of more than 3 ms.
 * Flash takes longer: Betaflight's 4-way interface allows 3 s for a page erase and 500 ms for
 * programming a buffer (EFM8 parts take tens of milliseconds). */
#define FIRST_US 50000U
#define GAP_US 3000U
#define ERASE_US 3000000U
#define PROGRAM_US 500000U
/* Set buffer has no reply: a byte within this long is the bootloader refusing it. */
#define QUIET_US 5000U
/* Bytes sent per exchange: a HAL that bit-bangs masks interrupts for an exchange, 34 ms here. */
#define PIECE 64U

static int exchange_within(const omni_port_hw_t* hw, const uint8_t* msg, uint16_t n, uint8_t* rx, uint16_t max,
                           uint32_t first_us, uint16_t* got)
{
    *got = 0;
    const int r = omni_hal_onewire_exchange(hw, OMNI_ESC_BOOT_BAUD, msg, n, rx, max, first_us, GAP_US, got);
    if (r != OMNI_OK && r != OMNI_E_RANGE) return r;
    if (*got == 0U) return OMNI_E_TIMEOUT;
    return r == OMNI_E_RANGE ? OMNI_E_RANGE : OMNI_OK;
}

static int exchange(const omni_port_hw_t* hw, const uint8_t* msg, uint16_t n, uint8_t* rx, uint16_t max,
                    uint16_t* got)
{
    return exchange_within(hw, msg, n, rx, max, FIRST_US, got);
}

/* A message answered by the acknowledgement alone, within first_us. */
static int command(const omni_port_hw_t* hw, const uint8_t* msg, uint16_t n, uint32_t first_us)
{
    uint8_t rx[2];
    uint16_t got;
    const int r = exchange_within(hw, msg, n, rx, sizeof rx, first_us, &got);
    return r != OMNI_OK ? r : omni_esc_boot_acknowledged(rx, got);
}

static int set_address(const omni_port_hw_t* hw, uint16_t address)
{
    uint8_t msg[6];
    return command(hw, msg, omni_esc_boot_address_message(address, msg), FIRST_US);
}

int omni_esc_boot_connect(const omni_port_hw_t* hw, omni_esc_boot_info_t* info)
{
    if (!hw || !info) return OMNI_E_ARGUMENT;
    uint8_t msg[OMNI_ESC_BOOT_CONNECT_SIZE];
    uint8_t rx[OMNI_ESC_BOOT_INFO_SIZE + 4U];
    uint16_t got;
    const int r = exchange(hw, msg, omni_esc_boot_connect_message(msg), rx, sizeof rx, &got);
    return r != OMNI_OK ? r : omni_esc_boot_info(rx, got, info);
}

/* A byte offset the bootloader can be sent: a multiple of 4 when it shifts addresses, and with
 * address + n within the 16-bit address's reach. */
static int reachable(const omni_esc_boot_info_t* info, uint32_t address, uint32_t n)
{
    const unsigned shift = omni_esc_boot_shift(info);
    return address % (1UL << shift) == 0U && address < (0x10000UL << shift) && n <= (0x10000UL << shift) - address;
}

static int set_offset(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address)
{
    return set_address(hw, (uint16_t)(address >> omni_esc_boot_shift(info)));
}

int omni_esc_boot_read(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address, uint8_t* out,
                       uint32_t n)
{
    if (!hw || !out || !reachable(info, address, n)) return OMNI_E_ARGUMENT;
    uint8_t msg[6];
    uint8_t rx[OMNI_ESC_BOOT_CHUNK + 4];
    uint16_t got;
    while (n != 0U) {
        const uint16_t k = (uint16_t)(n < (uint32_t)OMNI_ESC_BOOT_CHUNK ? n : (uint32_t)OMNI_ESC_BOOT_CHUNK);
        int r = set_offset(hw, info, address);                     /* AM32 forgets it after a read */
        if (r == OMNI_OK) r = exchange(hw, msg, omni_esc_boot_read_message(k, msg), rx, (uint16_t)(k + 4U), &got);
        if (r == OMNI_OK) r = omni_esc_boot_read_reply(rx, got, k, out);
        if (r != OMNI_OK) return r;
        address += k;
        out += k;
        n -= k;
    }
    return OMNI_OK;
}

int omni_esc_boot_erase(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address)
{
    if (!hw || !reachable(info, address, 0)) return OMNI_E_ARGUMENT;
    uint8_t msg[4];
    int r = set_offset(hw, info, address);
    if (r == OMNI_OK) r = command(hw, msg, omni_esc_boot_erase_message(msg), ERASE_US);
    return r;
}

/* Up to 256 bytes into the bootloader's buffer: the set-buffer message (no reply), the bytes in
 * pieces (no reply either: it waits for them, however slowly they come), their CRC (acknowledged). */
static int fill_buffer(const omni_port_hw_t* hw, const uint8_t* data, uint16_t n)
{
    uint8_t msg[6], rx[2];
    uint16_t got = 0;
    int r = omni_hal_onewire_exchange(hw, OMNI_ESC_BOOT_BAUD, msg, omni_esc_boot_buffer_message(n, msg), rx, 1,
                                      QUIET_US, GAP_US, &got);
    if (r == OMNI_OK && got != 0U) r = OMNI_E_RANGE;                 /* refused: an error byte */
    for (uint16_t i = 0; r == OMNI_OK && i < n; i = (uint16_t)(i + PIECE)) {
        const uint16_t k = (uint16_t)((unsigned)(n - i) < PIECE ? (unsigned)(n - i) : PIECE);
        r = omni_hal_onewire_exchange(hw, OMNI_ESC_BOOT_BAUD, data + i, k, rx, 0, 0, 0, &got);
    }
    if (r != OMNI_OK) return r;
    const uint16_t crc = omni_crc16_a001(0, data, n);
    msg[0] = (uint8_t)(crc & 0xFFU);
    msg[1] = (uint8_t)(crc >> 8);
    return command(hw, msg, 2, FIRST_US);
}

int omni_esc_boot_write(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address,
                        const uint8_t* data, uint32_t n)
{
    if (!hw || !data || !reachable(info, address, n)) return OMNI_E_ARGUMENT;
    uint8_t msg[4];
    while (n != 0U) {
        const uint16_t k = (uint16_t)(n < (uint32_t)OMNI_ESC_BOOT_CHUNK ? n : (uint32_t)OMNI_ESC_BOOT_CHUNK);
        int r = set_offset(hw, info, address);                     /* first: it overwrites the count */
        if (r == OMNI_OK) r = fill_buffer(hw, data, k);
        if (r == OMNI_OK) r = command(hw, msg, omni_esc_boot_program_message(msg), PROGRAM_US);
        if (r != OMNI_OK) return r;
        address += k;
        data += k;
        n -= k;
    }
    return OMNI_OK;
}

int omni_esc_boot_verify(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address,
                         const uint8_t* data, uint32_t n)
{
    if (!hw || !data || !reachable(info, address, n)) return OMNI_E_ARGUMENT;
    uint8_t got[OMNI_ESC_BOOT_CHUNK];
    while (n != 0U) {
        const uint16_t k = (uint16_t)(n < (uint32_t)OMNI_ESC_BOOT_CHUNK ? n : (uint32_t)OMNI_ESC_BOOT_CHUNK);
        const int r = omni_esc_boot_read(hw, info, address, got, k);
        if (r != OMNI_OK) return r;
        for (uint16_t i = 0; i < k; i++) {
            if (got[i] != data[i]) return OMNI_E_VERIFY;
        }
        address += k;
        data += k;
        n -= k;
    }
    return OMNI_OK;
}

int omni_esc_boot_flash(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint16_t page, uint32_t address,
                        const uint8_t* data, uint32_t n)
{
    if (page == 0U) page = omni_esc_boot_page(info);
    if (!hw || !data || address % page != 0U || !reachable(info, address, n)) return OMNI_E_ARGUMENT;
    for (uint32_t at = address; at < address + n; at += page) {
        const int r = omni_esc_boot_erase(hw, info, at);
        if (r != OMNI_OK) return r;
    }
    const int r = omni_esc_boot_write(hw, info, address, data, n);
    return r != OMNI_OK ? r : omni_esc_boot_verify(hw, info, address, data, n);
}

/* The restart message is four zero bytes, and so is any run of them: whatever the bootloader was
 * in the middle of (a stray byte can leave it reading a buffer of up to 256 bytes and its CRC), it
 * finishes or refuses that within 260 zeros, and the next four restart it.  Sent 66 at a time, so
 * that no exchange masks interrupts for much more than 30 ms at 19200 baud. */
#define RESTART_ZEROS 264U
#define RESTART_PIECE 66U

int omni_esc_boot_restart(const omni_port_hw_t* hw)
{
    if (!hw) return OMNI_E_ARGUMENT;
    uint8_t zeros[RESTART_PIECE];
    for (unsigned i = 0; i < RESTART_PIECE; i++) zeros[i] = 0;
    uint8_t none;
    for (unsigned sent = 0; sent < RESTART_ZEROS; sent += RESTART_PIECE) {
        uint16_t got = 0;
        const int r = omni_hal_onewire_exchange(hw, OMNI_ESC_BOOT_BAUD, zeros, RESTART_PIECE, &none, 0, 0, 0, &got);
        if (r != OMNI_OK) return r;
    }
    return OMNI_OK;
}
#endif /* OMNI_PORTS */

#endif /* OMNI_ESC_BOOT */
