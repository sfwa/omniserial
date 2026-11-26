/*
 * The BLHeli bootloader on an ESC's signal line: the loader BLHeli_S and Bluejay ESCs (SiLabs EFM8)
 * keep, which BLHeliSuite and ESC Configurator reach through a flight controller's 4-way
 * interface.  It speaks 19200 baud, 8N1, half duplex on the motor signal wire, idle high.  A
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
 * Only reading is here: connect, set address, read flash, restart.  The codec builds messages and
 * checks replies without I/O; the sessions (with OMNI_PORTS) send them over the HAL's one-wire
 * link (omni_hal_onewire_*, src/omni_hal.h), which may block for each exchange.
 */
#ifndef OMNI_ESC_BOOT_H
#define OMNI_ESC_BOOT_H

#include "omni.h"

#define OMNI_ESC_BOOT_BAUD 19200U
#define OMNI_ESC_BOOT_ACK 0x30U
#define OMNI_ESC_BOOT_ERROR_COMMAND 0xC1U
#define OMNI_ESC_BOOT_ERROR_CRC 0xC2U
#define OMNI_ESC_BOOT_CONNECT_SIZE 17U     /* the connect message */
#define OMNI_ESC_BOOT_INFO_SIZE 9U         /* its reply, acknowledgement included */

typedef struct {
    char revision[5];          /* "471d": interface, MCU family, bootloader revision; terminated */
    uint16_t signature;        /* MCU: 0xE8B2 EFM8BB21, 0xE8B5 EFM8BB51 */
    uint8_t version;
    uint8_t pages;
} omni_esc_boot_info_t;

/* ---- Codec --------------------------------------------------------------------------------- */

/* The connect message; its length. */
uint16_t omni_esc_boot_connect_message(uint8_t out[OMNI_ESC_BOOT_CONNECT_SIZE]);
/* The connect reply.  OMNI_E_RANGE unless it is one, acknowledged. */
int omni_esc_boot_info(const uint8_t* reply, uint16_t n, omni_esc_boot_info_t* out);
/* Set the flash address of the next read; the reply is the acknowledgement alone. */
uint16_t omni_esc_boot_address_message(uint16_t address, uint8_t out[6]);
/* Read n bytes (1 to 256) from the address set; 0 (nothing built) outside that. */
uint16_t omni_esc_boot_read_message(uint16_t n, uint8_t out[4]);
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
/* End a session: the bootloader restarts, and DShot frames will start the ESC's firmware again.
 * Sends a run of zero bytes, so that it also restarts a bootloader that stray edges (a line
 * measurement, a glitch) left in the middle of a command. */
int omni_esc_boot_restart(const omni_port_hw_t* hw);
#endif

#endif /* OMNI_ESC_BOOT_H */
