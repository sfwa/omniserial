#include "ap_boot.h"

#if OMNI_AP_BOOT

/* ---- Codec --------------------------------------------------------------------------------- */

uint16_t omni_ap_boot_command(uint8_t opcode, uint8_t out[2])
{
    out[0] = opcode;
    out[1] = OMNI_AP_BOOT_EOC;
    return 2;
}

uint16_t omni_ap_boot_get_device(uint8_t param, uint8_t out[3])
{
    out[0] = OMNI_AP_BOOT_GET_DEVICE;
    out[1] = param;
    out[2] = OMNI_AP_BOOT_EOC;
    return 3;
}

uint16_t omni_ap_boot_prog_multi(const uint8_t* data, uint16_t n, uint8_t out[OMNI_AP_BOOT_PROG_MAX + 3U])
{
    if (!data || n == 0U || n > OMNI_AP_BOOT_PROG_MAX || n % 4U != 0U) return 0;
    out[0] = OMNI_AP_BOOT_PROG_MULTI;
    out[1] = (uint8_t)n;
    for (uint16_t i = 0; i < n; i++) out[2U + i] = data[i];
    out[2U + n] = OMNI_AP_BOOT_EOC;
    return (uint16_t)(n + 3U);
}

static void put_word(uint8_t* p, uint32_t v)
{
    for (unsigned i = 0; i < 4U; i++) p[i] = (uint8_t)(v >> (8U * i));
}

uint16_t omni_ap_boot_set_baud(uint32_t baud, uint8_t out[6])
{
    out[0] = OMNI_AP_BOOT_SET_BAUD;
    put_word(out + 1, baud);
    out[5] = OMNI_AP_BOOT_EOC;
    return 6;
}

uint16_t omni_ap_boot_set_boot_delay(uint8_t seconds, uint8_t out[3])
{
    out[0] = OMNI_AP_BOOT_SET_BOOT_DELAY;
    out[1] = seconds;
    out[2] = OMNI_AP_BOOT_EOC;
    return 3;
}

uint32_t omni_ap_boot_word(const uint8_t* p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

int omni_ap_boot_reply(const uint8_t* reply, uint16_t reply_n, uint16_t n, uint8_t* data, uint8_t* status)
{
    if (!reply || (n != 0U && !data)) return OMNI_E_ARGUMENT;
    if (status) *status = 0;
    /* A refusal comes without the data: INSYNC and its status alone. */
    if (reply_n == 2U && n != 0U && reply[0] == OMNI_AP_BOOT_INSYNC) {
        if (status) *status = reply[1];
        return OMNI_E_RANGE;
    }
    if (reply_n != n + 2U || reply[n] != OMNI_AP_BOOT_INSYNC) return OMNI_E_RANGE;
    if (status) *status = reply[n + 1U];
    if (reply[n + 1U] != OMNI_AP_BOOT_OK) return OMNI_E_RANGE;
    for (uint16_t i = 0; i < n; i++) data[i] = reply[i];
    return OMNI_OK;
}

uint32_t omni_ap_boot_crc32(uint32_t crc, const uint8_t* p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (unsigned b = 0; b < 8U; b++) crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320UL : crc >> 1;
    }
    return crc;
}

uint32_t omni_ap_boot_crc_pad(uint32_t crc, uint32_t from, uint32_t fw_size)
{
    static const uint8_t ff = 0xFF;
    for (uint32_t i = from; i < fw_size; i++) crc = omni_ap_boot_crc32(crc, &ff, 1);
    return crc;
}

uint32_t omni_ap_boot_image_crc(const uint8_t* image, uint32_t n, uint32_t fw_size)
{
    return omni_ap_boot_crc_pad(omni_ap_boot_crc32(0, image, n), n, fw_size);
}

/* ---- Sessions ------------------------------------------------------------------------------ */

#if OMNI_PORTS
/* The reply's first byte within the time allowed, the rest without gaps of more than 5 ms. */
#define GAP_US 5000U
#define SYNC_EVERY_MS 50U

static uint32_t baud_or_default(uint32_t baud) { return baud ? baud : OMNI_AP_BOOT_BAUD; }

/* Send msg, and take a reply of n data bytes, INSYNC and OK within ms; *took_us, how long it took. */
static int transact_timed(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* msg, uint16_t len, uint8_t* data,
                          uint16_t n, uint32_t ms, uint32_t* took_us)
{
    uint8_t rx[64];
    if (n + 2U > sizeof rx) return OMNI_E_ARGUMENT;
    uint16_t got = 0;
    const int r = omni_hal_link_exchange(hw, baud_or_default(baud), msg, len, rx, (uint16_t)(n + 2U), ms * 1000U,
                                         GAP_US, &got, took_us);
    if (r != OMNI_OK) return r;
    if (got == 0U) return OMNI_E_TIMEOUT;
    return omni_ap_boot_reply(rx, got, n, data, NULL);
}

static int transact(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* msg, uint16_t len, uint8_t* data,
                    uint16_t n, uint32_t ms)
{
    uint32_t took_us;
    return transact_timed(hw, baud, msg, len, data, n, ms, &took_us);
}

int omni_ap_boot_sync(const omni_port_hw_t* hw, uint32_t baud, uint32_t timeout_ms)
{
    if (!hw) return OMNI_E_ARGUMENT;
    uint8_t msg[2];
    const uint16_t len = omni_ap_boot_command(OMNI_AP_BOOT_GET_SYNC, msg);
    /* By the time each attempt took: silence takes SYNC_EVERY_MS, noise (the application still
     * talking) from next to nothing up to a little more than that. */
    uint32_t ms = 0, us = 0;
    do {
        uint32_t took_us = 0;
        const int r = transact_timed(hw, baud, msg, len, NULL, 0, SYNC_EVERY_MS, &took_us);
        if (r == OMNI_OK) return OMNI_OK;
        if (r != OMNI_E_TIMEOUT && r != OMNI_E_RANGE) return r;   /* noise and silence: again */
        us += took_us + 1U;                                       /* rounded up, so that it does end */
        ms += us / 1000U;
        us %= 1000U;
    } while (ms < timeout_ms);
    return OMNI_E_TIMEOUT;
}

int omni_ap_boot_get_device_word(const omni_port_hw_t* hw, uint32_t baud, uint8_t param, uint32_t* value)
{
    if (!hw || !value) return OMNI_E_ARGUMENT;
    uint8_t msg[3], word[4];
    const int r = transact(hw, baud, msg, omni_ap_boot_get_device(param, msg), word, 4, OMNI_AP_BOOT_REPLY_MS);
    if (r == OMNI_OK) *value = omni_ap_boot_word(word);
    return r;
}

int omni_ap_boot_identify(const omni_port_hw_t* hw, uint32_t baud, omni_ap_boot_info_t* info)
{
    if (!hw || !info) return OMNI_E_ARGUMENT;
    int r = omni_ap_boot_get_device_word(hw, baud, OMNI_AP_BOOT_INFO_BL_REV, &info->bl_rev);
    if (r == OMNI_OK) r = omni_ap_boot_get_device_word(hw, baud, OMNI_AP_BOOT_INFO_BOARD_ID, &info->board_id);
    if (r == OMNI_OK) r = omni_ap_boot_get_device_word(hw, baud, OMNI_AP_BOOT_INFO_BOARD_REV, &info->board_rev);
    if (r == OMNI_OK) r = omni_ap_boot_get_device_word(hw, baud, OMNI_AP_BOOT_INFO_FW_SIZE, &info->fw_size);
    return r;
}

int omni_ap_boot_erase(const omni_port_hw_t* hw, uint32_t baud, bool full)
{
    if (!hw) return OMNI_E_ARGUMENT;
    uint8_t msg[2];
    const uint16_t len =
        omni_ap_boot_command(full ? OMNI_AP_BOOT_CHIP_FULL_ERASE : OMNI_AP_BOOT_CHIP_ERASE, msg);
    return transact(hw, baud, msg, len, NULL, 0, OMNI_AP_BOOT_ERASE_MS);
}

int omni_ap_boot_program(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* data, uint32_t n)
{
    if (!hw || (n != 0U && !data)) return OMNI_E_ARGUMENT;
    uint8_t piece[OMNI_AP_BOOT_PROG_MAX];
    uint8_t msg[OMNI_AP_BOOT_PROG_MAX + 3U];
    while (n != 0U) {
        const uint16_t k = (uint16_t)(n < OMNI_AP_BOOT_PROG_MAX ? n : OMNI_AP_BOOT_PROG_MAX);
        const uint16_t padded = (uint16_t)((k + 3U) & ~3U);
        for (uint16_t i = 0; i < padded; i++) piece[i] = i < k ? data[i] : 0xFFU;
        const int r = transact(hw, baud, msg, omni_ap_boot_prog_multi(piece, padded, msg), NULL, 0,
                               OMNI_AP_BOOT_REPLY_MS);
        if (r != OMNI_OK) return r;
        data += k;
        n -= k;
    }
    return OMNI_OK;
}

int omni_ap_boot_get_crc(const omni_port_hw_t* hw, uint32_t baud, uint32_t* crc)
{
    if (!hw || !crc) return OMNI_E_ARGUMENT;
    uint8_t msg[2], word[4];
    const int r = transact(hw, baud, msg, omni_ap_boot_command(OMNI_AP_BOOT_GET_CRC, msg), word, 4,
                           OMNI_AP_BOOT_CRC_MS);
    if (r == OMNI_OK) *crc = omni_ap_boot_word(word);
    return r;
}

int omni_ap_boot_flash(const omni_port_hw_t* hw, uint32_t baud, const omni_ap_boot_info_t* info,
                       omni_ap_boot_read_fn read, void* ctx, uint32_t n)
{
    if (!hw || !info || !read) return OMNI_E_ARGUMENT;
    if (n > info->fw_size) return OMNI_E_SPACE;
    int r = omni_ap_boot_erase(hw, baud, false);
    uint8_t piece[OMNI_AP_BOOT_PROG_MAX];
    uint32_t crc = 0;
    for (uint32_t at = 0; r == OMNI_OK && at < n;) {
        const uint16_t k = (uint16_t)(n - at < OMNI_AP_BOOT_PROG_MAX ? n - at : OMNI_AP_BOOT_PROG_MAX);
        r = read(ctx, at, piece, k);
        if (r == OMNI_OK) r = omni_ap_boot_program(hw, baud, piece, k);
        crc = omni_ap_boot_crc32(crc, piece, k);
        at += k;
    }
    if (r != OMNI_OK) return r;
    /* As programmed: the last piece padded with 0xFF to a multiple of 4, which the pad covers. */
    crc = omni_ap_boot_crc_pad(crc, n, info->fw_size);
    uint32_t theirs = 0;
    r = omni_ap_boot_get_crc(hw, baud, &theirs);
    if (r != OMNI_OK) return r;
    return theirs == crc ? OMNI_OK : OMNI_E_VERIFY;
}

int omni_ap_boot_boot(const omni_port_hw_t* hw, uint32_t baud)
{
    if (!hw) return OMNI_E_ARGUMENT;
    uint8_t msg[2];
    return transact(hw, baud, msg, omni_ap_boot_command(OMNI_AP_BOOT_BOOT, msg), NULL, 0, OMNI_AP_BOOT_REPLY_MS);
}
#endif /* OMNI_PORTS */

#endif /* OMNI_AP_BOOT */
