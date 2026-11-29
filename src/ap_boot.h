/*
 * The ArduPilot bootloader protocol over a serial port: the protocol of the PX4 bootloader, which
 * ArduPilot's bootloader (flight controllers and AP_Periph devices alike) speaks on its USB and
 * serial ports, and which ArduPilot's uploader and Mission Planner drive to flash firmware.  Full
 * duplex, 8N1, 115200 baud unless the bootloader is told otherwise.
 *
 * A command is its opcode, any arguments, and EOC (0x20).  The bootloader answers each with any
 * data, then INSYNC (0x12) and a status: OK (0x10), FAILED (0x11), INVALID (0x13, a command it does
 * not know or whose arguments it refuses) or BAD_SILICON_REV (0x14).  Words are little-endian.
 *
 * Commands:
 *   GET_SYNC (0x21): nothing, the reply alone; resynchronises after noise or a reset.
 *   GET_DEVICE (0x22, param): a word: bootloader revision (1), board ID (2), board revision (3),
 *     size of the application flash (4), and on ArduPilot's bootloader external flash size (6).
 *   CHIP_ERASE (0x23): erases the application flash and sets the program address to its start;
 *     seconds, tens on large parts.  ArduPilot's skips pages already erased; CHIP_FULL_ERASE (0x40)
 *     erases them all.
 *   PROG_MULTI (0x27, count, bytes): writes count bytes (a multiple of 4, at most 252 here) at the
 *     program address and moves it on.  ArduPilot's bootloader holds back the image's first words
 *     until it boots it, so a part-written image never starts.
 *   GET_CRC (0x29): a word: the CRC-32 (reflected 0xEDB88320, start 0, no final inversion) over the
 *     whole application flash, erased bytes (0xFF) included: omni_ap_boot_image_crc().
 *   GET_SN (0x2B, word address): a word of the MCU's unique ID; GET_CHIP (0x2C): its ID code word;
 *   GET_CHIP_DES (0x2E): a length word, then that many characters naming the MCU.
 *   SET_BOOT_DELAY (0x2D, byte): seconds to wait in the bootloader on later boots.
 *   BOOT (0x30): answers, then starts the application.
 *   SET_BAUD (0x33, word): answers at the old rate, then speaks the new one.
 *
 * The bootloader listens for a few seconds after reset before it starts a valid application (for
 * as long as it likes when there is none), so a session starts by syncing within that window:
 * reset the device (power, or the application's reboot-to-bootloader command), then
 * omni_ap_boot_sync().  Check the board ID against the image's (an .apj file's board_id) before
 * flashing: the bootloader takes any image.
 *
 * The codec builds commands and checks replies without I/O; the sessions (with OMNI_PORTS) send
 * them over the HAL's serial link (omni_hal_link_*, src/omni_hal.h), which blocks for each
 * exchange.
 */
#ifndef OMNI_AP_BOOT_H
#define OMNI_AP_BOOT_H

#include "omni.h"

#define OMNI_AP_BOOT_BAUD 115200U
#define OMNI_AP_BOOT_EOC 0x20U
#define OMNI_AP_BOOT_INSYNC 0x12U
#define OMNI_AP_BOOT_OK 0x10U
#define OMNI_AP_BOOT_FAILED 0x11U
#define OMNI_AP_BOOT_INVALID 0x13U
#define OMNI_AP_BOOT_BAD_SILICON_REV 0x14U

#define OMNI_AP_BOOT_GET_SYNC 0x21U
#define OMNI_AP_BOOT_GET_DEVICE 0x22U
#define OMNI_AP_BOOT_CHIP_ERASE 0x23U
#define OMNI_AP_BOOT_PROG_MULTI 0x27U
#define OMNI_AP_BOOT_GET_CRC 0x29U
#define OMNI_AP_BOOT_GET_SN 0x2BU
#define OMNI_AP_BOOT_GET_CHIP 0x2CU
#define OMNI_AP_BOOT_SET_BOOT_DELAY 0x2DU
#define OMNI_AP_BOOT_GET_CHIP_DES 0x2EU
#define OMNI_AP_BOOT_BOOT 0x30U
#define OMNI_AP_BOOT_SET_BAUD 0x33U
#define OMNI_AP_BOOT_CHIP_FULL_ERASE 0x40U

#define OMNI_AP_BOOT_INFO_BL_REV 1U
#define OMNI_AP_BOOT_INFO_BOARD_ID 2U
#define OMNI_AP_BOOT_INFO_BOARD_REV 3U
#define OMNI_AP_BOOT_INFO_FW_SIZE 4U
#define OMNI_AP_BOOT_INFO_EXTF_SIZE 6U

#define OMNI_AP_BOOT_PROG_MAX 252U         /* bytes per PROG_MULTI: a multiple of 4 under 256 */

typedef struct {
    uint32_t bl_rev;           /* protocol revision: 2 to 5 are the ones the uploaders accept */
    uint32_t board_id;
    uint32_t board_rev;
    uint32_t fw_size;          /* bytes of application flash */
} omni_ap_boot_info_t;

/* ---- Codec --------------------------------------------------------------------------------- */

/* A command with no argument (GET_SYNC, CHIP_ERASE, GET_CRC, GET_CHIP, GET_CHIP_DES, BOOT,
 * CHIP_FULL_ERASE): its two bytes. */
uint16_t omni_ap_boot_command(uint8_t opcode, uint8_t out[2]);
/* GET_DEVICE for param (OMNI_AP_BOOT_INFO_*). */
uint16_t omni_ap_boot_get_device(uint8_t param, uint8_t out[3]);
/* PROG_MULTI with n bytes of data (4 to OMNI_AP_BOOT_PROG_MAX, a multiple of 4); 0 (nothing built)
 * outside that. */
uint16_t omni_ap_boot_prog_multi(const uint8_t* data, uint16_t n, uint8_t out[OMNI_AP_BOOT_PROG_MAX + 3U]);
/* SET_BAUD to baud; SET_BOOT_DELAY to seconds. */
uint16_t omni_ap_boot_set_baud(uint32_t baud, uint8_t out[6]);
uint16_t omni_ap_boot_set_boot_delay(uint8_t seconds, uint8_t out[3]);
/* A reply of n data bytes, INSYNC and the status: the data to data (may be NULL when n is 0).
 * OMNI_E_RANGE for a status other than OK (*status says which, when status is not NULL), a reply
 * of the wrong length, or no INSYNC. */
int omni_ap_boot_reply(const uint8_t* reply, uint16_t reply_n, uint16_t n, uint8_t* data, uint8_t* status);
/* A little-endian word. */
uint32_t omni_ap_boot_word(const uint8_t* p);
/* The CRC GET_CRC answers for an image of n bytes on a part with fw_size bytes of application
 * flash: the image, 0xFF up to a multiple of 4, then 0xFF to fw_size.  Fed in pieces, a running
 * value: omni_ap_boot_crc32(0, ...) over the image, then omni_ap_boot_crc_pad(). */
uint32_t omni_ap_boot_image_crc(const uint8_t* image, uint32_t n, uint32_t fw_size);
uint32_t omni_ap_boot_crc32(uint32_t crc, const uint8_t* p, uint32_t n);
uint32_t omni_ap_boot_crc_pad(uint32_t crc, uint32_t from, uint32_t fw_size);

/* ---- Sessions ------------------------------------------------------------------------------ */

#if OMNI_PORTS
#include "omni_hal.h"

/* Where an image comes from, a piece at a time: n bytes from offset to out.  OMNI_OK, or an error
 * the session returns as it is. */
typedef int (*omni_ap_boot_read_fn)(void* ctx, uint32_t offset, uint8_t* out, uint16_t n);

/* On hw's serial link, attached (omni_hal_link_attach()) with its port stopped, at baud (0:
 * OMNI_AP_BOOT_BAUD); the sessions below use the same baud.  Sends GET_SYNC every 50 ms until the
 * bootloader answers or timeout_ms passes (OMNI_E_TIMEOUT). */
int omni_ap_boot_sync(const omni_port_hw_t* hw, uint32_t baud, uint32_t timeout_ms);
/* Bootloader revision, board ID and revision, application flash size. */
int omni_ap_boot_identify(const omni_port_hw_t* hw, uint32_t baud, omni_ap_boot_info_t* info);
/* One GET_DEVICE word. */
int omni_ap_boot_get_device_word(const omni_port_hw_t* hw, uint32_t baud, uint8_t param, uint32_t* value);
/* CHIP_ERASE (full: CHIP_FULL_ERASE); allows OMNI_AP_BOOT_ERASE_MS. */
int omni_ap_boot_erase(const omni_port_hw_t* hw, uint32_t baud, bool full);
/* Program n bytes at the program address, which moves on: after an erase, an image's pieces in
 * order.  A last piece not a multiple of 4 is padded with 0xFF. */
int omni_ap_boot_program(const omni_port_hw_t* hw, uint32_t baud, const uint8_t* data, uint32_t n);
/* The bootloader's CRC of its application flash. */
int omni_ap_boot_get_crc(const omni_port_hw_t* hw, uint32_t baud, uint32_t* crc);
/* Erase, program an image of n bytes read through read, and compare the bootloader's CRC with the
 * image's: OMNI_E_VERIFY if they differ.  OMNI_E_SPACE for an image larger than info->fw_size.
 * Does not boot it: omni_ap_boot_boot(). */
int omni_ap_boot_flash(const omni_port_hw_t* hw, uint32_t baud, const omni_ap_boot_info_t* info,
                       omni_ap_boot_read_fn read, void* ctx, uint32_t n);
/* Start the application. */
int omni_ap_boot_boot(const omni_port_hw_t* hw, uint32_t baud);
#endif

/* Times allowed for the bootloader's answer. */
#define OMNI_AP_BOOT_REPLY_MS 500U
#define OMNI_AP_BOOT_ERASE_MS 30000U
#define OMNI_AP_BOOT_CRC_MS 10000U

#endif /* OMNI_AP_BOOT_H */
