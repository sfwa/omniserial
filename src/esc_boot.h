/*
 * The BLHeli bootloader on an ESC's signal line: the loader BLHeli_S and Bluejay ESCs (SiLabs EFM8)
 * keep, which BLHeliSuite and ESC Configurator reach through a flight controller's 4-way
 * interface.  BLHeli_32 and AM32 ESCs (ARM: STM32F0/G0/G4/L4, AT32F4, GD32E230 and others) keep
 * bootloaders that speak the same protocol, and flight controllers' 4-way interfaces drive them
 * with the same commands.  It speaks 19200 baud, 8N1, half duplex on the motor signal wire, idle
 * high.  A Bluejay ESC enters it when its signal line has idled high for about 150 ms without DShot (at
 * power-up with the output undriven, or after the flight controller stops sending), and stays
 * there until DShot returns.
 *
 * A message is its bytes and their CRC-16 (polynomial 0xA001 reflected, start 0, low byte first).
 * The connect message is sync bytes, "BLHeli" and the CRC of "BLHeli" alone.  The bootloader
 * answers a command with an acknowledgement byte (0x30), and data with the bytes, their CRC and the
 * acknowledgement.  Its connect reply is "471" and a revision letter, the MCU signature (0xE8B2
 * EFM8BB21, 0xE8B5 EFM8BB51), the bootloader version and page count, and the acknowledgement.
 *
 * Once connected, the bootloader stays in its command loop: DShot frames are bad commands to it,
 * and it no longer returns to the ESC's firmware when they start.  End a session with the restart
 * command, which puts it back where DShot starts the firmware again (as Betaflight's 4-way
 * interface does).
 *
 * Commands (BLHeliBootLoad.inc): set address (0xFF 0 high low), set buffer (0xFE 0 count-high
 * count-low, no reply, then the bytes and their CRC, acknowledged), program (0x01 0x01: the buffer
 * to flash from the address set), erase (0x02 0x01: the flash page holding the address set), read
 * (0x03 count), run (0x00 0x01) and restart (0x00 0x00).  Set address must come before set buffer,
 * whose count it overwrites.  Programming only clears bits, so a page is erased before it is
 * written.  The bootloader refuses to erase or program its own pages (OMNI_ESC_BOOT_ERROR_PROG):
 * from 0x1C00 on 8 KB EFM8BB21 parts, from 0xF000 on EFM8BB51.
 *
 * On ARM ESCs addresses are offsets into flash (from 0x08000000 on STM32).  The connect reply's
 * signature marks an ARM ESC (low byte 0x06) and, in its high byte, a flash size code (AM32: 0x1F
 * 32 KB, 0x35 64 KB, 0x2B 128 KB; 0x15 and 0x16 on NXP parts); AM32 puts its pin code where EFM8
 * has the revision letter, and its protocol version where EFM8 has the page count.  The flash page
 * is the MCU's: 1 KB on STM32F0, AT32F421 and GD32E230, 2 KB on STM32G0, G4 and L4, 256 bytes on
 * CH32V203; the signature does not say which.
 *
 * What AM32's bootloader does differently (its protocol version 3, the reply's pages byte):
 *   - its erase command is acknowledged but erases nothing: it erases a page when a program starts
 *     on that page's first byte, so flash is written in order from a page boundary;
 *   - on 128 KB parts (size codes 0x2B, 0x16) it takes addresses shifted right by 2, which is how
 *     a 16-bit address reaches their settings at 0x1F800 (omni_esc_boot_shift());
 *   - it refuses (0xC1) addresses below 0x400, other than its own magic values, and programs below
 *     the firmware's start (0x1000, or 0x4000 on DroneCAN builds);
 *   - programs are whole 16-bit words on F0 parts, whole 8-byte double words on G0;
 *   - a program starting at the settings replaces their byte 2 (the bootloader's version) with its
 *     own, so that byte is to be written back as read.
 *
 * The ESC's settings (BLHeli_S's and Bluejay's "EEPROM") are a flash page of their own: 0x1A00 on
 * EFM8BB21, 0x3000 for Bluejay on EFM8BB51.  Configuring an ESC is reading that page, changing it
 * and flashing it back whole; reflashing is flashing the firmware's pages, the settings' left
 * alone or rewritten.  The settings' layout is the firmware's, not here.
 *
 * The codec builds messages and checks replies without I/O; the sessions (with OMNI_PORTS) send
 * them over the HAL's one-wire link (omni_hal_onewire_*, src/omni_hal.h), which blocks for each
 * exchange.
 */
#ifndef OMNI_ESC_BOOT_H
#define OMNI_ESC_BOOT_H

#include "omni.h"

#define OMNI_ESC_BOOT_BAUD 19200U
#define OMNI_ESC_BOOT_ACK 0x30U
#define OMNI_ESC_BOOT_ERROR_COMMAND 0xC1U
#define OMNI_ESC_BOOT_ERROR_CRC 0xC2U
#define OMNI_ESC_BOOT_ERROR_PROG 0xC5U     /* erase or program of the bootloader's own pages */
#define OMNI_ESC_BOOT_PAGE 512U            /* EFM8 flash page: what an erase clears */
#define OMNI_ESC_BOOT_PAGE_ARM 1024U       /* what Betaflight takes an ARM ESC's page to be */
#define OMNI_ESC_BOOT_CONNECT_SIZE 17U     /* the connect message */
#define OMNI_ESC_BOOT_INFO_SIZE 9U         /* its reply, acknowledgement included */

typedef struct {
    char revision[5];          /* "471d": interface, MCU family, bootloader revision; terminated */
    uint16_t signature;        /* MCU: 0xE8B2 EFM8BB21, 0xE8B5 EFM8BB51; ARM ones end in 0x06 */
    uint8_t version;
    uint8_t pages;
} omni_esc_boot_info_t;

/* ---- Codec --------------------------------------------------------------------------------- */

/* The connect message; its length. */
uint16_t omni_esc_boot_connect_message(uint8_t out[OMNI_ESC_BOOT_CONNECT_SIZE]);
/* The connect reply.  OMNI_E_RANGE unless it is one, acknowledged. */
int omni_esc_boot_info(const uint8_t* reply, uint16_t n, omni_esc_boot_info_t* out);
/* An ARM ESC (BLHeli_32, AM32): signature 0x0106 to 0x8F06, as Betaflight's 4-way interface has it. */
int omni_esc_boot_is_arm(const omni_esc_boot_info_t* info);
/* The page size omni_esc_boot_flash() steps by for this ESC: OMNI_ESC_BOOT_PAGE_ARM for an ARM ESC,
 * else OMNI_ESC_BOOT_PAGE.  ARM MCUs with 2 KB pages are not told apart by the signature; see
 * omni_esc_boot_flash() for why 1 KB still works on them, and pass 256 for CH32V203. */
uint16_t omni_esc_boot_page(const omni_esc_boot_info_t* info);
/* How far the bootloader shifts the addresses it is sent: 2 for an ARM ESC with size code 0x2B or
 * 0x16 (128 KB), else 0.  The sessions take byte offsets and do the shifting. */
unsigned omni_esc_boot_shift(const omni_esc_boot_info_t* info);
/* Where AM32 keeps its settings for this ESC's size code (0x7C00, 0xF800 or 0x1F800); 0 if not
 * known. */
uint32_t omni_esc_boot_am32_settings(const omni_esc_boot_info_t* info);
/* Set the flash address of the next read; the reply is the acknowledgement alone. */
uint16_t omni_esc_boot_address_message(uint16_t address, uint8_t out[6]);
/* Read n bytes (1 to 256) from the address set; 0 (nothing built) outside that. */
uint16_t omni_esc_boot_read_message(uint16_t n, uint8_t out[4]);
/* Set the buffer to the next n bytes sent (1 to 256); no reply.  0 (nothing built) outside that. */
uint16_t omni_esc_boot_buffer_message(uint16_t n, uint8_t out[6]);
/* Program the buffer to flash from the address set; acknowledged once written. */
uint16_t omni_esc_boot_program_message(uint8_t out[4]);
/* Erase the flash page holding the address set; acknowledged once erased. */
uint16_t omni_esc_boot_erase_message(uint8_t out[4]);
/* Restart the bootloader: command 0 with parameter 0, CRC 0 (four zero bytes); no reply. */
uint16_t omni_esc_boot_restart_message(uint8_t out[4]);
/* OMNI_OK if the reply is the acknowledgement alone. */
int omni_esc_boot_acknowledged(const uint8_t* reply, uint16_t n);
/* A read's reply: n bytes, their CRC, the acknowledgement.  The bytes to data; OMNI_E_RANGE on any
 * other length, a CRC that does not match or no acknowledgement. */
int omni_esc_boot_read_reply(const uint8_t* reply, uint16_t reply_n, uint16_t n, uint8_t* data);

/* ---- Sessions ------------------------------------------------------------------------------ */

#if OMNI_PORTS
#include "omni_hal.h"

/* On hw's signal pin, attached (omni_hal_onewire_attach()) with its port stopped.  OMNI_E_TIMEOUT
 * when nothing answers; OMNI_E_RANGE for an answer that is not the expected one. */
int omni_esc_boot_connect(const omni_port_hw_t* hw, omni_esc_boot_info_t* info);

/* The sessions below come after a connect, and take the info it filled in (NULL: an EFM8 ESC) and
 * addresses as byte offsets into flash.  OMNI_E_ARGUMENT for an address the bootloader cannot be
 * sent (beyond its 16-bit reach, or not a multiple of 4 when it shifts addresses); OMNI_E_RANGE
 * when it refuses one. */

/* n bytes of flash from address, in exchanges of OMNI_ESC_BOOT_CHUNK bytes. */
int omni_esc_boot_read(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address, uint8_t* out,
                       uint32_t n);
/* Erase the flash page holding address (the MCU's page: see above; AM32 erases nothing). */
int omni_esc_boot_erase(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address);
/* Program n bytes to flash from address, in pieces of up to OMNI_ESC_BOOT_CHUNK; the flash there
 * must be erased (programming only clears bits).  Not read back: see omni_esc_boot_verify(). */
int omni_esc_boot_write(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address,
                        const uint8_t* data, uint32_t n);
/* Read n bytes from address and compare them with data: OMNI_E_VERIFY if they differ. */
int omni_esc_boot_verify(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint32_t address,
                         const uint8_t* data, uint32_t n);
/* Replace flash from address with data: an erase every page bytes from address up to the end of
 * the data, then the data written in order, then read back.  page 0 is omni_esc_boot_page(info).
 * Erasing everything before writing anything makes a page smaller than the MCU's harmless (an
 * erase repeats on a page nothing is written to yet), and AM32's erase as it writes needs the data
 * to start on a page; so address must be on a boundary of the MCU's real page, not just of page.
 * Flash in the MCU's last page that data does not reach is left erased (0xFF).  ARM MCUs program 2
 * or 8 bytes at a time: give them n a multiple of 8.  OMNI_E_ARGUMENT for an address off a page
 * boundary. */
int omni_esc_boot_flash(const omni_port_hw_t* hw, const omni_esc_boot_info_t* info, uint16_t page, uint32_t address,
                        const uint8_t* data, uint32_t n);
/* End a session: the bootloader restarts, and DShot frames will start the ESC's firmware again.
 * Sends a run of zero bytes, so that it also restarts a bootloader that stray edges (a line
 * measurement, a glitch) left in the middle of a command. */
int omni_esc_boot_restart(const omni_port_hw_t* hw);
#endif

#endif /* OMNI_ESC_BOOT_H */
