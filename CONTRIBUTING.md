# Contributing to omniserial

Thank you for helping. A contribution needs three things, and the maintainers
do the rest:

1. **A clear explanation** in the pull request: what changes, why, and how it
   was checked (host simulation and/or physical hardware).
2. **Regression coverage** that fits the change. Codecs and port state
   machines are verified against independent Python wire encoders in
   `tests/`; a bug fix should come with a host test that failed before it.
3. **Documentation** for anything a user or HAL author can see: the README,
   [`docs/design.md`](docs/design.md), or header comments, as fits.

The pull request template asks for a one-line changelog entry and what you
think the change does to compatibility. A best guess is fine. The maintainers
classify changes, maintain [CHANGELOG.md](CHANGELOG.md), and cut releases
([RELEASING.md](RELEASING.md)). You do not need to edit the changelog or
choose a version in a normal pull request.

## Build and test

```sh
make test          # host simulation suite (Python 3 + C11 compiler)
make all-boards    # cross-compile all STM32 boards with arm-none-eabi-gcc
make sizes         # report flash/RAM sizes per board
make version-check # verify src/omni_version.h consistency
```

All C code must compile cleanly as freestanding C11 with
`-Wall -Wextra -Wshadow -Wundef -Werror` (and `-Wconversion -Wsign-conversion
-pedantic` in host tests), with zero dynamic allocation and no `<math.h>` or
hosted libc dependency.

If you modify STM32 register definitions or DMA request tables in
`ports/stm32/`, also run `make regcheck CMSIS=<dir> HAL_DMA=<stm32h7xx_hal_dma.h>`.

## Wire and timing changes

If your change can affect wire pulse widths, turnaround timing, baud rates,
checksum/CRC checks, or protocol auto-detection, note it clearly in the pull
request along with which protocols and STM32 families are affected and how it
was verified. The maintainers include this in the release notes.

## Interfaces

The interfaces covered by the
[compatibility contract](RELEASING.md#the-compatibility-contract) cannot change
incompatibly outside a major release. If your change needs to alter
`src/omni_hal.h` or public codec/port APIs incompatibly, open an issue first.
Experimental interfaces listed in `RELEASING.md` may still change in minor
releases.
