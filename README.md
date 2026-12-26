# omniserial

PWM and serial protocol decoding and generation for microcontroller-based UAV equipment.

See the [protocol and hardware design](docs/design.md) for the priority 1 and 2
protocol scope, STM32F0 requirements, endpoint roles and automatic detection behavior.

omniserial is freestanding C11 with no allocation and no dependencies.  Each connector is a
*port* with a role; a port either runs a configured protocol or detects one among those allowed,
decodes what arrives into channels and telemetry events, and generates the protocols its role may
send.  The hardware is reached only through a small contract (`src/omni_hal.h`) that the project
implements: as register writes on bare metal, or as calls into an RTOS's drivers.  A bare-metal
implementation for STM32F0, F3, F4 and H7 (the families [µBL](https://github.com/thiemar/mubl)
supports) is in `ports/stm32`, with the TBS Lucid H7 (STM32H743VIH6) as the first board.

Status: everything above the hardware contract is tested on a host simulation (151 tests: codecs
against independent encoders, ports end to end on a simulated wire including detection, SRXL2
against Spektrum's reference device code, the ESC bootloader link against a real ESC's replies
and a model of its bootloader, and build variants).  The STM32 HAL and the Lucid H7 example build for every board and the HAL's
register definitions are checked against ST's CMSIS headers and the H7 DMA request numbers against
ST's HAL.  On hardware so far: plain and bidirectional DShot (with eRPM replies) and the ESC
bootloader link, on a TBS Lucid H7 (in [airside](https://github.com/sfwa/airside)) driving a Bluejay
0.21.1-RC1 4-in-1 ESC (AocodaRC Warrior 3065S, EFM8BB51).  RC input, the other serial protocols and
the F0/F3/F4 HAL have not run on hardware yet.

## Contents

- [Releases](#releases) · [Protocols](#protocols) · [Roles](#roles) · [Detection](#detection)
- [Using it](#using-it) · [DShot pulse widths](#dshot-pulse-widths) · [ESC bootloader link](#esc-bootloader-link) · [ArduPilot bootloader](#ardupilot-bootloader)
- [The hardware contract](#the-hardware-contract) · [STM32](#stm32)
- [Boards](#boards) · [Configuration](#configuration) · [Building and testing](#building-and-testing)
- [Size](#size) · [Limitations](#limitations) · [Licence](#licence)

## Releases

[![Latest release](https://img.shields.io/github/v/release/sfwa/omniserial?include_prereleases&sort=semver)](https://github.com/sfwa/omniserial/releases)

omniserial uses [Semantic Versioning](https://semver.org), sharing the same
release process as [UKF](https://github.com/sfwa/ukf) and
[NMPC](https://github.com/sfwa/nmpc). `main` carries `1.0.0-dev`, the work
towards the first numbered release `1.0.0`. Once there is a release or release
candidate, [pin it by its tag](RELEASING.md#using-a-release).

- [RELEASING.md](RELEASING.md): the compatibility contract (public headers,
  HAL contract, config switches, experimental paths, and non-ABI compiled C11
  rules), wire/timing change policy, and how releases are made.
- [CHANGELOG.md](CHANGELOG.md): what has changed in each release.
- [CONTRIBUTING.md](CONTRIBUTING.md): what a pull request needs.

## Protocols

| Protocol | Decode | Generate | Session |
| --- | --- | --- | --- |
| RC PWM, OneShot125 | pulse width, rate | yes | |
| PPM-sum | up to `OMNI_PPM_MAX_CHANNELS` | | |
| DShot150/300/600 | consumer side | yes | telemetry request bit |
| Bidirectional DShot | eRPM and EDT replies (GCR) | yes (H7) | reply capture after each frame |
| 4PM | command and telemetry frames | yes (H7) | deterministic 18-edge reply capture after each command |
| SBUS, Fast SBUS | 16 + 2 channels, failsafe, frame lost | yes | |
| CRSF (ELRS) | channels, link statistics, battery, GPS, attitude, others | channels and telemetry | |
| FlySky iBUS | 14 or 18 channels | channels | sensor bus: answers discovery, type and value polls |
| Spektrum DSM | 1024 and 2048 resolution, resolved from traffic | channels | |
| Spektrum SRXL2 | channels, RSSI, frame losses | | device: handshake, baud change, telemetry slot, restart |
| KISS / BLHeli_32 ESC telemetry | temperature, voltage, current, consumption, eRPM | | attributed to the ESC that was asked |

## Roles

A port's role decides what it may detect and what it may ever transmit (docs/design.md,
Endpoint roles).

| Role | Detects | Transmits |
| --- | --- | --- |
| `OMNI_ROLE_RC_INPUT` | PWM, OneShot125, PPM, SBUS, CRSF, iBUS, DSM, SRXL2 | only as an SRXL2 device, with `OMNI_SRXL2_DEVICE` |
| `OMNI_ROLE_ACTUATOR` | nothing: PWM, OneShot125, DShot or 4PM is configured | its configured output |
| `OMNI_ROLE_CONSUMER` | as an RC input, DShot and 4PM | nothing it was not configured for |
| `OMNI_ROLE_SENSOR` | iBUS sensor bus, SRXL2 | answers polls once the bus is identified |
| `OMNI_ROLE_OBSERVER` | everything built | never |
| `OMNI_ROLE_SOURCE` | nothing: the protocol is configured | channels (SBUS, CRSF, iBUS, DSM), telemetry, 4PM |

ESC telemetry is configured, never detected, on any role but an actuator.

No detection result ever starts output.  Announcing to an SRXL2 bus needs SRXL2 configured as the
port's protocol; a detected SRXL2 bus is joined only when a master polls this device.

## Detection

A port with no configured protocol listens first to edges, if it has a capture timer: pulse
protocols, DShot and 4PM identify there, and UART traffic shows its bit time and idle level, which
names the baud rate and polarity to try next.  Without edges, or when they name nothing, it scans
UART profiles (115200, SBUS, CRSF, 115200, Fast SBUS, 400000, 125000), dwelling
`OMNI_DETECT_DWELL_MS` on each, longer where evidence is building.  A protocol is identified on
CRC- or structure-checked frames in a row; header-less frames (SBUS, DSM) also need the gap that
shows they were whole.  Protocols with neither checksum nor parity (PWM, OneShot125, PPM, DSM)
report no channels until they are identified, so noise on an open wire is not taken for a stick
position.  An SRXL2 device port starts at 115200 instead, so that it hears a master's start-up
handshakes.  After `link_timeout_ms` without valid frames the link is reported lost; on an
RC input only frames with channels count, so telemetry from a receiver that has lost its
transmitter does not hold the link up.  The identity is kept unless `redetect` is set, and then
detection starts again only once nothing valid is heard at all.

Simulated time to identify (ms), with a capture timer and without:

| SBUS | Fast SBUS | CRSF 420k | iBUS | DSM | PWM 50 Hz | PPM | DShot600 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 71 / 113 | 36 | 21 / 133 | 36 / 22 | 78 | 142 | 113 | 7 |

## Using it

```c
static omni_full_port_t rcin;                       /* the port and its state: any role */
static const omni_port_hw_t rcin_hw = BOARD_RCIN_HW(&rcin.port);

omni_port_config_t cfg = omni_port_defaults(OMNI_ROLE_RC_INPUT);
omni_port_init(&rcin, &rcin_hw, &cfg, now_ms);     /* validates; starts no output */

void USART6_IRQHandler(void) { omni_stm32_uart_irq(6); }
void TIM8_CC_IRQHandler(void) { omni_stm32_timer_irq(8); }

/* in the main loop, 1 kHz or more */
omni_port_poll(&rcin.port, now_ms);
omni_event_t ev;
while (omni_port_event(&rcin.port, &ev)) { /* OMNI_EV_DETECTION, _LINK, _CHANNELS, _CRSF_*, ... */ }
omni_channels_t ch;
omni_port_channels(&rcin.port, &ch, &seq);
```

Every function but the two that set a port up takes the `omni_port_t` inside.  A port that only
sends (an actuator, or a 4PM source) needs no detector or byte ring: declare it
`omni_output_port_t` and set it up with `omni_output_port_init()`, for 596 bytes instead of 1,496.
Other roles are refused there with `OMNI_E_ARGUMENT`.

Interrupt handlers feed the port through single-producer, single-consumer rings
(`omni_port_rx_byte()`, `omni_port_rx_edge()`, `omni_port_tx_done()`); everything else runs in the
thread that calls `omni_port_poll()`, with no locks.  Replies to bus masters (SRXL2, iBUS sensors)
are sent from `omni_port_poll()`, so its period bounds their latency.

`omni_ports_check()` checks a set of ports for shared resources (pins, USARTs, timer channels,
timer time bases at different rates, DMA routes).  Call it once every port is initialised, before
enabling interrupts or sending: a port that is not initialised yet names no resources, so it
always passes.  Outputs:
`omni_port_pulse()`, `omni_port_dshot()`, `omni_port_fourpm()`, `omni_port_fourpm_telem()`,
`omni_port_send_channels()`, `omni_port_send()`, `omni_port_srxl2_telemetry()`,
`omni_port_ibus_sensors()`.

## DShot pulse widths

A DShot bit is a pulse of nominally 37.5 % (0) or 75 % (1) of the bit time, but ESC firmware
decodes the pulse against thresholds of its own, so what works depends on it.  The widths sent are
`omni_port_config_t.dshot_zero` and `dshot_one`, per mille of the bit (0 and 0: the default); the
presets are in `src/dshot.h`:

| Preset (zero, one) | | Suits |
| --- | --- | --- |
| `OMNI_DSHOT_*_DEFAULT` (350, 700) | Betaflight's widths | BLHeli_S and Bluejay (they need it); what most ESC firmware sees under Betaflight |
| `OMNI_DSHOT_*_SPEC` (375, 750) | the DShot description's, ArduPilot's default | BLHeli_32, AM32, KISS under ArduPilot; not BLHeli_S or Bluejay at DShot600 |
| `OMNI_DSHOT_*_ARDUPILOT_S` (364, 727) | ArduPilot's for BLHeli_S ESCs | BLHeli_S |

Why BLHeli_S and Bluejay need the shorter zero: disarmed, they time each pulse in counts of their
24.5 MHz clock and read a 1 from 16 counts at DShot600 (653 ns).  A 625 ns zero is 15.3 counts,
which the count makes 15 or 16 depending on phase, so many zeros read as ones and most frames fail
their checksum: the ESC never arms.  A 583 ns zero (14.3 counts) decodes every time.  At DShot300
the margin doubles and both work.  Verified on Bluejay 0.21.1-RC1 (EFM8BB51): 375/750 never armed
at DShot600, plain or bidirectional; 350/700 arms and reports eRPM.  The other rows are what
Betaflight and ArduPilot choose, not tested here.

## ESC bootloader link

BLHeli_S and Bluejay ESCs keep the BLHeli bootloader, which speaks 19200 baud half duplex on the
motor signal wire, the link BLHeliSuite and ESC Configurator use through a flight controller's
4-way interface.  BLHeli_32 and AM32 ESCs (ARM) keep bootloaders that speak the same protocol.
`src/esc_boot.h` has its codec (CRC-16 0xA001, connect, set address, set buffer, read, program and
erase flash, restart, and their replies) and, over the HAL's one-wire operations, blocking sessions
to read, erase, write, verify and flash pages, enough to configure an ESC or reflash it:

```c
omni_port_stop(&motor1);                            /* the line must be the link's */
omni_hal_onewire_attach(&motor1_hw);                /* pull-up: idle high */
/* a Bluejay ESC enters its bootloader after ~150 ms of idle-high line without DShot */
omni_esc_boot_info_t info;
if (omni_esc_boot_connect(&motor1_hw, &info) == OMNI_OK) {   /* "471d", 0xE8B5 (EFM8BB51), ... */
    uint8_t settings[OMNI_ESC_BOOT_PAGE];
    omni_esc_boot_read(&motor1_hw, &info, 0x3000, settings, sizeof settings);  /* Bluejay on BB51 */
    settings[...] = ...;                                                       /* the firmware's layout */
    omni_esc_boot_flash(&motor1_hw, &info, 0, 0x3000, settings, sizeof settings); /* erase, write, read back */
    omni_esc_boot_restart(&motor1_hw);   /* else the bootloader ignores DShot from now on */
}
omni_hal_onewire_release(&motor1_hw);
```

Once connected, the bootloader stays in its command loop, where DShot frames are only bad
commands: end each session with `omni_esc_boot_restart()`, which puts it back where DShot starts
the ESC's firmware.  The sessions take the connect's info and addresses as byte offsets into
flash.  `omni_esc_boot_flash()` replaces whole pages: it erases every page the data reaches, then
writes the data in order, then reads it back; reflashing is the same over the firmware's pages.
Its page step is `omni_esc_boot_page()` unless given one: 512 bytes on EFM8, 1 KB on ARM ESCs.
The signature does not tell 1 KB parts (STM32F0, AT32F421, GD32E230) from 2 KB ones (STM32G0,
G4, L4); because nothing is written until every erase is done, the 1 KB step works on both, as
long as the data starts on a 2 KB boundary there.  CH32V203 ESCs need 256.  The bootloader
refuses its own pages (from 0x1C00 on EFM8BB21, 0xF000 on EFM8BB51, below the firmware at 0x1000
on AM32).

AM32's bootloader differs in ways the sessions allow for: its erase command erases nothing (it
erases a page when a write starts on it, which the in-order writes provide), and on 128 KB parts
it takes addresses shifted right by 2 (`omni_esc_boot_shift()`), which the sessions do, so its
settings there (0x1F800) are reached; `omni_esc_boot_am32_settings()` gives them per flash size
(0x7C00, 0xF800, 0x1F800).  It writes its own version into byte 2 of the settings, so write that
byte back as read.  BLHeli_32's settings layout is not published.  The sessions are tested
against models of the bootloaders (`tests/host_hal.c`): the EFM8 one written from BLHeli's
bootloader, the AM32 one from how AM32's bootloader behaves; neither contains their code.
`omni_hal_onewire_settling()` times how the line settles when released (pull-up, pull-down,
undriven), a look at what the ESC puts on it.

The STM32 HAL runs the link on the port's USART when the board gives the motor connector one
(`usart` and `tx_pin` on the same pin as the timer channel): single-wire half duplex, by DMA on H7
with the port's DMA route, polled elsewhere, interrupts on throughout, calling
`OMNI_STM32_ONEWIRE_WAIT()` (default: nothing) while it waits so an RTOS can yield.  A pin no
USART TX reaches is bit-banged with interrupts masked for each exchange (up to about 35 ms), for
the bench, not for flight.  On the Lucid H7 only M5 (USART2) is given its USART.

## ArduPilot bootloader

ArduPilot's bootloader, on flight controllers and AP_Periph devices alike, speaks the PX4
bootloader protocol on its USB and serial ports: 115200 baud 8N1, full duplex, each command
answered with its data, INSYNC and a status.  `src/ap_boot.h` has its codec (sync, device
information, chip erase, program, CRC, boot, set baud and boot delay; the CRC the bootloader
reports for an image) and, over the HAL's serial link operations, blocking sessions to sync,
identify, erase, program, check the CRC and boot, and to flash an image read a piece at a time
from wherever it is kept:

```c
omni_port_stop(&telem2);                            /* the UART must be the link's */
omni_hal_link_attach(&telem2_hw);
/* reset the device: power, or its application's reboot-to-bootloader command; then */
omni_ap_boot_info_t info;
if (omni_ap_boot_sync(&telem2_hw, 0, 5000) == OMNI_OK &&
    omni_ap_boot_identify(&telem2_hw, 0, &info) == OMNI_OK && info.board_id == image_board_id) {
    omni_ap_boot_flash(&telem2_hw, 0, &info, read_image, &image, image_size);  /* erase, write, CRC */
    omni_ap_boot_boot(&telem2_hw, 0);                                         /* start it */
}
omni_hal_link_release(&telem2_hw);
```

The bootloader waits a few seconds after a reset before it starts a valid application, so the
sync starts in that window and retries every 50 ms.  It takes any image: check the board ID
against the image's (an `.apj` file's `board_id`; the image is its decompressed `image`) first.
`omni_ap_boot_flash()` erases (up to 30 s allowed), programs 252 bytes an exchange, and compares
the bootloader's CRC of its whole application flash with the image's (`OMNI_E_VERIFY` if they
differ).  ArduPilot's bootloader keeps the image's first words back until it boots it, so a
part-written image never starts.  The sessions are tested against a model of the bootloader
written from the protocol (`tests/host_hal.c`).

The STM32 HAL runs the link on the port's USART, TX and RX pins, full duplex, polled with
interrupts on (receiving by DMA on H7 when the port has a DMA route), calling
`OMNI_STM32_ONEWIRE_WAIT()` while it waits.  Any of a board's UART ports will do.

## The hardware contract

`src/omni_hal.h` documents it in full.  The project names a header with `OMNI_HAL_HEADER`, which
defines each function as a macro, a static inline function or an extern function:

| Function | |
| --- | --- |
| `omni_hal_uart_start(hw, cfg)` / `_stop` | baud, parity, stop bits, inversion, half duplex; RX bytes and idle to the port |
| `omni_hal_uart_send(hw, data, n)` | queue bytes; `omni_port_tx_done()` when the line is free again |
| `omni_hal_capture_start(hw, min_hz, clock)` / `_stop` | timestamp both edges at `min_hz` or faster; edges to the port |
| `omni_hal_pulse_start(hw, period_ns, active_low, clock)`, `omni_hal_pulse_set(hw, ticks)`, `_stop` | PWM output |
| `omni_hal_waveform_start(hw, bit_ns, inverted, clock)`, `_send(hw, compare, n, then_capture)`, `_stop` | DShot: one compare value per bit, then optionally capture the reply |
| `omni_hal_edges_start(hw, idle_high, clock)`, `_send(hw, intervals, n, reply_edges)`, `_stop` | 4PM: free-running Output Compare Toggle DMA edge trains and deterministic reply capture |
| `omni_hal_onewire_attach(hw)`, `_release`, `_exchange(hw, baud, tx, n, rx, max, first_us, gap_us, &got)`, `_settling` | half-duplex serial on one pin, the USART's TX pin or the timer pin (ESC bootloaders); optional, `OMNI_ESC_BOOT 0` without it |
| `omni_hal_link_attach(hw)`, `_release`, `_exchange(hw, baud, tx, n, rx, max, first_us, gap_us, &got, &took_us)` | full-duplex serial on the USART's TX and RX pins, blocking (the ArduPilot bootloader); optional, `OMNI_AP_BOOT 0` without it |

A port's `omni_port_hw_t` names its resources (USART, timer and channel, DMA route, RX, TX and
capture pins with their alternate functions, board inversion) and carries a `user` pointer for the
HAL.  The library never touches the NVIC, clocks it was not given, or any peripheral not named
there.  A HAL that cannot do something returns `OMNI_E_UNSUPPORTED` and the port reports it.

## STM32

`ports/stm32/omni_hal_stm32.c` with `-DOMNI_HAL_HEADER='"omni_hal_stm32.h"' -Iports/stm32`.

|  | USART (RX, TX, half duplex, idle) | inversion | capture, PWM | DShot / 4PM (DMA) | one-wire | serial link |
| --- | --- | --- | --- | --- | --- | --- |
| F0 | yes | yes | yes | not yet | no (no cycle counter) | no (no cycle counter) |
| F3 | yes | yes | yes | not yet | USART (polled) or bit-banged | polled |
| F4 | yes | no (USART v1) | yes | not yet | USART (polled) or bit-banged | polled |
| H7 | yes | yes | yes | yes, and bidirectional | USART by DMA, or bit-banged | receiving by DMA |

The project defines `OMNI_FAMILY` and the USART and timer kernel clocks
(`OMNI_STM32_USART_HZ(bus)`, `OMNI_STM32_TIMER_HZ(bus)`), and for the one-wire and serial links the CPU clock
(`OMNI_STM32_CPU_HZ`), enables the vectors it uses at the
priorities it chooses, and calls `omni_stm32_uart_irq()`, `omni_stm32_timer_irq()` and
`omni_stm32_dma_irq()` from them.  On H7 the DShot, 4PM and bootloader DMA buffers must be in memory
DMA1/DMA2 can reach (`OMNI_STM32_DMA_SECTION`); the data cache is cleaned before each transfer and
invalidated before what a DMA received is read.  There is one 128-byte buffer for each DMA route,
16 by default; `OMNI_STM32_ROUTE_FIRST` and `OMNI_STM32_ROUTE_LAST` keep only the board's own (1 to 6
for six motors on DMA1 streams 0 to 5: 1.3 KB less).

Bidirectional DShot replies are captured by DMA too: after each frame the motor's DMA stream takes
every edge's counter value into a buffer for a reply window of 30 us and 30 bits, and one timer
interrupt at its close hands them to the port.  Several ESCs answer at once, about 15 edges each in
30 us; taken one interrupt per edge they overran on whichever timer's vector waited behind
another's (a third of the replies lost on the Lucid's TIM3), and by DMA every reply arrives.

Send all the bidirectional motors on one timer within one frame of each other (27 us at DShot600),
with no task switch between them.  They share the reply window: a later send ends it for all of
them, loses the replies still arriving, and drives those pins while an ESC may be driving them too.

4PM channels run on a free-running full-width timer (`PSC = 0`, `ARR = 0xFFFF` or `0xFFFFFFFF`),
so multiple motors on one timer transmit and receive replies independently without pausing the
counter.  TX uses `OCxM = Toggle` (`OCxPE = 0`) driven by DMA, holds active push-pull idle HIGH for
at least 200 ns on the final edge, releases the pin to high-Z pull-up, and arms a deterministic
18-edge Input Capture DMA transfer whose TC interrupt delivers the reply immediately.

## Boards

| Board | Family | |
| --- | --- | --- |
| `tbs-lucid-h7` | H7 | RCIN (USART6 + TIM8_CH2), SERIAL1/4/7, ESC telemetry (UART8), motors 1-9 with DMA routes; example firmware in `examples/lucid-h7` |
| `generic-f0`, `generic-f3`, `generic-f4`, `generic-h7` | | family and clocks only, to build the library |

The Lucid example detects RC input, decodes ESC telemetry and drives six bidirectional DShot600
motors at zero throttle, linked at `0x08020000` to sit after µBL.

## Configuration

`OMNI_CONFIG_HEADER` names a header included first by every file.  Protocols can be left out
(`OMNI_PULSE`, `OMNI_DSHOT`, `OMNI_FOURPM`, `OMNI_SBUS`, `OMNI_CRSF`, `OMNI_IBUS`, `OMNI_DSM`,
`OMNI_SRXL2`, `OMNI_ESC_TELEM`), as can the ESC bootloader link (`OMNI_ESC_BOOT`), the ArduPilot
bootloader protocol (`OMNI_AP_BOOT`), the detector (`OMNI_DETECT`) and the port layer (`OMNI_PORTS`,
leaving the codecs alone).  `OMNI_DIAGNOSTICS 0` leaves out the counts of frames and errors each
parser keeps (a port's own `status` stays): 0.9 KB of flash, and 112 bytes of each
`omni_full_port_t`.  Sizes: `OMNI_MAX_CHANNELS` (32), `OMNI_RX_RING` (128 bytes),
`OMNI_EDGE_RING` (64 edges), `OMNI_EVENT_QUEUE` (8), `OMNI_TX_BUFFER` (80), `OMNI_ESC_BOOT_CHUNK`
(64 bytes per bootloader read); timing: `OMNI_DETECT_DWELL_MS` (60), `OMNI_LINK_TIMEOUT_MS` (200).

## Building and testing

```
make test                                   # host tests: Python 3 and a C compiler
make BOARD=tbs-lucid-h7                     # build/<board>/libomniserial.a and example.bin
make all-boards
make regcheck CMSIS=<dir> [HAL_DMA=<stm32h7xx_hal_dma.h>]
make sizes
```

`regcheck` compiles each family's register definitions against ST's CMSIS device headers
(`<dir>/ST/{f0,f3,f4,h7}` and `<dir>/ARM/CMSIS/Core/Include`): addresses, bit positions, instance
lists, enable bits, 32-bit timers, and on H7 the DMA, DMAMUX and cache registers and the timer DMA
request numbers.

The code follows µBL's conventions: C11, freestanding, `-Wall -Wextra -Wshadow -Wundef -Werror`
(and clean with `-Wconversion -Wsign-conversion -pedantic`, which a test checks).

## Size

Arm GCC 14.3, `-Os`, Thumb, everything built in, the library and the HAL together (`make sizes`):

| | F0 | F3 | F4 | H7 |
| --- | --- | --- | --- | --- |
| Flash (bytes) | 26,492 | 27,548 | 27,784 | 32,925 |
| RAM besides the ports | 1,608 | 1,608 | 1,608 | 3,976 |

Each port adds 1,496 bytes of RAM, or 596 for an `omni_output_port_t`, with the default rings.
Leaving out protocols a product does not use saves the most: see [Configuration](#configuration).

## Limitations

- Only DShot and the ESC bootloader link have run on hardware (H7).
- The ESC bootloader's write and erase, and the USART and DMA link, have not run on hardware yet;
  reading has, bit-banged.  Nor has the ArduPilot bootloader protocol or the serial link under it.
- DShot and 4PM output by DMA are H7 only; F0, F3 and F4 report `OMNI_E_UNSUPPORTED`.  TIM4_CH4
  has no capture/compare DMA request, so it cannot carry DShot or 4PM.
- The ESC side of bidirectional DShot (sending eRPM replies) is not wired to the HAL.
- F4's USART cannot invert: SBUS needs the board's inverter (`OMNI_HW_INVERTED`).
- Replies to bus masters are sent from `omni_port_poll()`, not from the interrupt.
- With the default 64-edge ring and a 1 kHz poll, edges of fast UART traffic are dropped while the
  edge window times bits; detection only needs a sample of them.

## Licence

MIT License. See [LICENSE](LICENSE).
