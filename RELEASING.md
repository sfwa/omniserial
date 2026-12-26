# Releases and compatibility

omniserial follows [Semantic Versioning](https://semver.org), sharing the same
release process as [UKF](https://github.com/sfwa/ukf/blob/master/RELEASING.md)
and [NMPC](https://github.com/sfwa/nmpc/blob/master/RELEASING.md). This file
says what a version number promises, what is and is not covered by that
promise, and how a release is made. [CONTRIBUTING.md](CONTRIBUTING.md) says
what a contributor needs to do. User-facing changes are listed in
[CHANGELOG.md](CHANGELOG.md).

## The compatibility contract

From `1.0.0`, the maintainers support the interfaces and behaviour listed
here. omniserial is a compiled, freestanding C11 library whose struct sizes
and enabled codecs are selected at compile time (`OMNI_CONFIG_HEADER`,
`OMNI_HAL_HEADER`), so the promise is **source compatibility**: application
code and HAL implementations that compile and behave as documented against one
release of a major version compile and behave as documented against every
later release of that major version, in a supported configuration. There is
**no promise of binary/ABI compatibility** between releases: recompiling the
library's `.c` sources alongside your firmware is required on upgrade, and
struct sizes (such as `omni_port_t` or codec states) may change in minor or
patch releases.

### Covered

- **Core types and results** in [`src/omni.h`](src/omni.h) and
  [`src/omni_defs.h`](src/omni_defs.h): `OMNI_OK` and `OMNI_E_*` status codes,
  `omni_protocol_name`, protocol IDs (`OMNI_PROTO_*`), endpoint roles
  (`OMNI_ROLE_*`), `omni_time_t`, `omni_clock_t`, `omni_edge_t`, and the
  version macros in [`src/omni_version.h`](src/omni_version.h).
- **Port layer and detection** in [`src/port.h`](src/port.h) and
  [`src/detect.h`](src/detect.h): `omni_port_t` lifecycle and its two storage
  types (`omni_full_port_t`, `omni_output_port_t`), role and protocol
  configuration, `omni_port_poll()`, event types (`OMNI_EV_*`), and passive
  auto-detection rules described in [`docs/design.md`](docs/design.md).
- **Protocol codecs**: the public codec headers (`pulse.h`, `dshot.h`,
  `fourpm.h`, `sbus.h`, `crsf.h`, `ibus.h`, `dsm.h`, `srxl2.h`,
  `esc_telem.h`, `esc_boot.h`, `ap_boot.h`) for the documented wire formats
  and validation rules.
- **Hardware abstraction contract** in [`src/omni_hal.h`](src/omni_hal.h): the
  HAL function signatures, callback semantics, and timing invariants between
  portable codecs/ports and a board or RTOS backend.
- **Configuration switches** in [`src/omni_config.h`](src/omni_config.h):
  feature toggles (`OMNI_PULSE`, `OMNI_DSHOT`, `OMNI_FOURPM`, `OMNI_SBUS`,
  `OMNI_CRSF`, `OMNI_IBUS`, `OMNI_DSM`, `OMNI_SRXL2`, `OMNI_ESC_TELEM`,
  `OMNI_ESC_BOOT`, `OMNI_AP_BOOT`, `OMNI_DETECT`, `OMNI_PORTS`,
  `OMNI_DIAGNOSTICS`) and buffer /
  timing defaults (`OMNI_MAX_CHANNELS`, `OMNI_RX_RING`, `OMNI_EDGE_RING`,
  `OMNI_EVENT_QUEUE`, `OMNI_TX_BUFFER`, `OMNI_ESC_BOOT_CHUNK`,
  `OMNI_DETECT_DWELL_MS`, `OMNI_LINK_TIMEOUT_MS`).
- **Freestanding and resource guarantees.** C11 freestanding compilation with
  only `<stdbool.h>`, `<stddef.h>` and `<stdint.h>`, zero dynamic allocation,
  no floating-point requirement in portable codecs, and clean builds under
  `-Wall -Wextra -Wshadow -Wundef -Werror`.
- **Supported configurations**, below.

### Not covered

- Internal helpers in [`src/util.h`](src/util.h) and static/file-local
  functions in `src/*.c`.
- Exact struct sizes, field offsets, or ABI layout across releases.
- Flash size, RAM size per port, interrupt latency, and stack high-water marks
  to the exact byte. They are measured (`make sizes`, `-fstack-usage`) and
  reported, not promised.
- Example board applications under `examples/` and host test shims under
  `tests/`.
- Configurations outside the supported list.

### Experimental interfaces

An interface marked experimental is in a release so that users can try it, but
it may change in a minor release. Experimental interfaces are listed here and
leave this list in a minor release once validated on hardware, after which the
contract covers them.

| Interface | Since | Why it is experimental |
| --- | --- | --- |
| STM32F0, STM32F3 and STM32F4 HAL paths in `ports/stm32/` | 1.0.0 | Compiled and CMSIS-register-checked in CI, but not yet validated on physical F0/F3/F4 hardware (only STM32H7 DShot and ESC bootloader link have run on hardware). |
| `src/fourpm.h` (4PM protocol) and `src/ap_boot.h` (ArduPilot bootloader protocol) | 1.0.0 | Verified in host simulation and STM32H7 builds; wire/HAL details may still adjust during hardware commissioning. |
| ESC bootloader write/erase and USART/DMA paths in `src/esc_boot.h` | 1.0.0 | Bit-banged read has run on hardware; write/erase and USART/DMA have not yet run on physical ESCs. |

### Supported configurations

What CI tests is what is supported. A newer compiler or MCU family is not
supported until CI builds and tests it, and a release notes when one is added.

| | Supported |
| --- | --- |
| Language | Freestanding C11 (`-std=c11 -ffreestanding`) |
| Host test compilers | GCC and Clang on Ubuntu 24.04 (`make test`) |
| Embedded cross-compiler | `arm-none-eabi-gcc` on Ubuntu 24.04 (`make all-boards`) |
| STM32 board builds | `generic-f0`, `generic-f3`, `generic-f4`, `generic-h7`, `tbs-lucid-h7` |

Raising a minimum in this table is a major change; adding a compiler or board
family is a minor change.

## What each part of the version means

| Release | Policy | Example |
| --- | --- | --- |
| **Patch: `1.0.1`** | Compatible bug fixes and timing/parser corrections | Fix an edge case in CRSF CRC validation or DShot GCR decoding; fix an STM32 register mask bug |
| **Minor: `1.1.0`** | Compatible features, new protocols, new board ports, and deprecations | Add a new protocol codec behind a config toggle; add an STM32 family backend; graduate an experimental interface |
| **Major: `2.0.0`** | Changes that need downstream code or HAL adaptation | Change a signature in `src/omni_hal.h`, rename or remove a public API/event, change default pulse timing conventions incompatibly, or raise a supported minimum |

The maintainers classify every change and choose each version.

### Wire and timing changes

Code that still compiles does not prove that a receiver or ESC on the wire
behaves identically. Every change that alters wire waveforms, pulse widths,
turnaround delays, baud rates, CRC/checksum validation, or auto-detection
heuristics gets its own entry under **Wire and timing changes** in the
changelog and release notes, whatever kind of release it is in. The entry
says:

- which protocols, roles, and HAL targets are affected;
- what changes on the wire or in detection behaviour;
- the verification evidence (host simulation tests, CMSIS `regcheck`, or
  hardware captures);
- whether downstream firmware should re-test connected receivers or ESCs.

### Deprecation

1. A replacement arrives in a minor release, with migration notes in the
   changelog.
2. The old interface is documented as deprecated and keeps working.
3. It is removed only in the next major release, and no sooner than six
   months after it was first marked deprecated.

### Support

The latest minor release of the current major version gets fixes. A previous
major version gets fixes only for a maintenance window announced in the
release notes of the major release that replaces it; without such an
announcement there is none.

## Cadence and branches

- A patch release follows when useful fixes are ready. A minor release is cut
  when new features or hardware-validated protocols are ready. A major release
  follows a compatibility change that justifies it, not the calendar.
- `main` holds the next release. Contributions arrive on short-lived branches.
  Between releases, `OMNI_VERSION_PRERELEASE` on `main` is `"dev"` and the
  version is the next one planned, so a build of `main` is never mistaken for
  a release.
- When a fix must ship without what is on `main`, a maintenance branch
  `release/X.Y` is cut from the tag `vX.Y.Z` and the fix is cherry-picked to
  it.
- Incompatible work waits on a branch until the maintainers open the next
  major version; it does not merge into `main` before then.

## Release gates

A release candidate or release is made from a commit on which all of these
have passed:

- the [CI workflow](.github/workflows/ci.yml): host simulation tests (`make test`)
  under GCC and Clang, all STM32 board builds (`make all-boards`), and the
  version-header check (`make version-check`);
- for changes to `ports/stm32/omni_stm32_regs.h` or DMA mappings,
  `make regcheck` against ST's CMSIS and HAL headers;
- flash and RAM size comparison (`make sizes`) against the last release,
  recorded in the release notes when sizes move significantly;
- downstream integration check in `sfwa/airside` against the candidate.

## Making a release

1. Check the gates above on the commit to release.
2. In one pull request:
   - set the version in [`src/omni_version.h`](src/omni_version.h): the
     numbers, `OMNI_VERSION_PRERELEASE` (`"rc.1"` for a candidate, `""` for a
     release) and `OMNI_VERSION_STRING` to match (`make version-check` fails
     if they disagree);
   - rename `## [Unreleased]` in [CHANGELOG.md](CHANGELOG.md) to
     `## [X.Y.Z] - YYYY-MM-DD` (or `X.Y.Z-rc.N`) and start a new empty
     `## [Unreleased]`;
   - check that the README describes this release.
3. After it merges, tag that commit with an annotated tag and push the tag:

   ```sh
   git tag -a vX.Y.Z -m "omniserial X.Y.Z"
   git push origin vX.Y.Z
   ```

   The tag push runs CI again, including verifying that the tag matches
   `OMNI_VERSION_STRING` and that `CHANGELOG.md` has its section.
4. Create a GitHub Release from the tag. Mark a candidate as a pre-release.
   Curate the release notes from the changelog section, adding wire/timing
   changes, board size deltas, known limitations, migration guidance, and
   contributors.
5. On `main`, set the version in [`src/omni_version.h`](src/omni_version.h) to
   the next planned version with `OMNI_VERSION_PRERELEASE "dev"`.

A published tag is never moved, deleted and re-created, or force-pushed. A
mistake in a release is fixed by the next release. The documentation for a
release is the repository as of its tag.

### Release notes template

```markdown
## omniserial X.Y.Z

One paragraph: what this release is for and who should upgrade.

### Changes
(From CHANGELOG.md.)

### Wire and timing changes
(Affected protocols/HALs, wire/detection change, verification evidence, re-test advice. "None" if none.)

### Size impact
(Flash/RAM changes from `make sizes` vs previous release, or "Unchanged".)

### Migration
(What a user or HAL implementation must change, if anything.)

### Known limitations

### Contributors
Thanks to @... for ...
```

## Using a release

omniserial is compiled directly into your firmware alongside your board's
`OMNI_CONFIG_HEADER` and HAL implementation. Pin a release by its git tag
(as a git submodule or with CMake `FetchContent`):

```cmake
include(FetchContent)
FetchContent_Declare(
    omniserial
    GIT_REPOSITORY https://github.com/sfwa/omniserial.git
    GIT_TAG v1.0.0
)
FetchContent_Populate(omniserial)
```

Then compile the required `src/*.c` files (and `ports/stm32/omni_hal_stm32.c`
or your own HAL) with `-I${omniserial_SOURCE_DIR}/src` and your board's
`OMNI_CONFIG_HEADER`.

In code, `OMNI_VERSION` is `MAJOR * 10000 + MINOR * 100 + PATCH`, and
`OMNI_VERSION_STRING` includes any pre-release:

```c
#include "omni.h"
#if OMNI_VERSION < 10100
/* Before 1.1.0. */
#endif
```

## The path to 1.0.0

1. **Hardware validation:** verify RC input protocols and STM32F0/F3/F4/H7 HAL
   paths on physical hardware, or keep unvalidated paths listed under
   [Experimental interfaces](#experimental-interfaces).
2. **`v1.0.0-rc.1`**, tested in `sfwa/airside` and downstream firmware.
   Blockers found are fixed in a further candidate.
3. **`v1.0.0`**, from the last candidate with no blockers.
