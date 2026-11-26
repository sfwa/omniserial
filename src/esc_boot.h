/*
 * The BLHeli bootloader on an ESC's signal line: the loader BLHeli_S and Bluejay ESCs (SiLabs EFM8)
 * keep, which BLHeliSuite and ESC Configurator reach through a flight controller's 4-way
 * interface.  BLHeli_32 and AM32 ESCs (ARM: STM32F0/G0/G4/L4, AT32F4, GD32E230 and others) keep
 * bootloaders that speak the same protocol; Betaflight's 4-way interface drives them with the same
 * commands (its imARM_BLB mode).  It speaks 19200 baud, 8N1, half duplex on the motor signal wire, idle high.  A
 * Bluejay ESC enters it when its signal line has idled high for about 150 ms without DShot (at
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
 * On ARM ESCs addresses are offsets into flash (0x08000000 on STM32), and the flash page an erase
 * clears is the MCU's: 1 KB on STM32F0, AT32F421 and GD32E230, 2 KB on STM32G0, G4 and L4, 256
 * bytes on CH32V203.  The connect reply's signature marks an ARM ESC (low byte 0x06) and, in its
 * high byte, the flash size (AM32: 0x1F 32 KB, 0x35 64 KB, 0x2B 128 KB), but not the page size.
 * AM32 keeps its bootloader in the first 4 KB (the firmware starts at 0x1000) and also erases a
 * page when a program starts on that page's first byte.  Its settings are 0x7C00 on 32 KB parts,
 * 0xF800 on 64 KB parts; on 128 KB parts they are at 0x1F800, out of reach of 16-bit addresses.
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
/* n bytes of flash from address, in exchanges of OMNI_ESC_BOOT_CHUNK bytes; after a connect. */
int omni_esc_boot_read(const omni_port_hw_t* hw, uint16_t address, uint8_t* out, uint32_t n);
/* Erase the flash page holding address (the MCU's page: see above).  OMNI_E_RANGE when the
 * bootloader refuses (its own pages). */
int omni_esc_boot_erase(const omni_port_hw_t* hw, uint16_t address);
/* Program n bytes to flash from address, in pieces of up to OMNI_ESC_BOOT_CHUNK; the flash there
 * must be erased (programming only clears bits).  Not read back: see omni_esc_boot_verify(). */
int omni_esc_boot_write(const omni_port_hw_t* hw, uint16_t address, const uint8_t* data, uint32_t n);
/* Read n bytes from address and compare them with data: OMNI_E_VERIFY if they differ. */
int omni_esc_boot_verify(const omni_port_hw_t* hw, uint16_t address, const uint8_t* data, uint32_t n);
/* Replace flash from address with data: an erase every page bytes from address up to the end of
 * the data, then the data written, then read back.  page is omni_esc_boot_page() for the ESC
 * connected, or the MCU's page size.  Erasing everything before writing anything makes a page
 * smaller than the MCU's harmless (an erase repeats on a page nothing is written to yet), so
 * address must be on a boundary of the MCU's real page, not just of page; flash in the MCU's last
 * page that data does not reach is left erased (0xFF).  ARM MCUs program 2 or 8 bytes at a time:
 * give them n a multiple of 8.  OMNI_E_ARGUMENT for page 0 or an address off a page boundary. */
int omni_esc_boot_flash(const omni_port_hw_t* hw, uint16_t page, uint16_t address, const uint8_t* data,
                        uint32_t n);
/* End a session: the bootloader restarts, and DShot frames will start the ESC's firmware again.
 * Sends a run of zero bytes, so that it also restarts a bootloader that stray edges (a line
 * measurement, a glitch) left in the middle of a command. */
int omni_esc_boot_restart(const omni_port_hw_t* hw);
#endif

#endif /* OMNI_ESC_BOOT_H */
