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
/* The reply's first byte within 50 ms of the message, the rest without gaps of more than 3 ms. */
#define FIRST_US 50000U
#define GAP_US 3000U

static int exchange(const omni_port_hw_t* hw, const uint8_t* msg, uint16_t n, uint8_t* rx, uint16_t max,
                    uint16_t* got)
{
    *got = 0;
    const int r = omni_hal_onewire_exchange(hw, OMNI_ESC_BOOT_BAUD, msg, n, rx, max, FIRST_US, GAP_US, got);
    if (r != OMNI_OK && r != OMNI_E_RANGE) return r;
    if (*got == 0U) return OMNI_E_TIMEOUT;
    return r == OMNI_E_RANGE ? OMNI_E_RANGE : OMNI_OK;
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

int omni_esc_boot_read(const omni_port_hw_t* hw, uint16_t address, uint8_t* out, uint32_t n)
{
    if (!hw || !out || (uint32_t)address + n > 0x10000UL) return OMNI_E_ARGUMENT;
    uint8_t msg[6];
    uint8_t rx[OMNI_ESC_BOOT_CHUNK + 4];
    uint16_t got;
    while (n != 0U) {
        const uint16_t k = (uint16_t)(n < (uint32_t)OMNI_ESC_BOOT_CHUNK ? n : (uint32_t)OMNI_ESC_BOOT_CHUNK);
        int r = exchange(hw, msg, omni_esc_boot_address_message(address, msg), rx, 2, &got);
        if (r == OMNI_OK) r = omni_esc_boot_acknowledged(rx, got);
        if (r == OMNI_OK) r = exchange(hw, msg, omni_esc_boot_read_message(k, msg), rx, (uint16_t)(k + 4U), &got);
        if (r == OMNI_OK) r = omni_esc_boot_read_reply(rx, got, k, out);
        if (r != OMNI_OK) return r;
        address = (uint16_t)(address + k);
        out += k;
        n -= k;
    }
    return OMNI_OK;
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
