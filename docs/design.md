# omniserial protocol and hardware design

Status: proposed design. Date: 17 November 2026.

`omniserial` provides bounded-memory decoding and generation of common UAV receiver, servo and ESC wire protocols. Portable codecs sit above timer and UART backends, with separate state machines for protocols that require handshaking or scheduled replies. STM32F0 is the initial hardware target.

The central detection rule is that an endpoint can usually identify an incoming stream, but cannot infer the capabilities of a silent peer. Automatic recognition of receiver inputs and peripheral command inputs is therefore supported; actuator output protocols and permission to initiate bus discovery are configured explicitly.

## Scope and priorities

P1 denotes mainstream coverage. P2 denotes established compatibility, including substantial legacy installations. These are engineering priorities informed by ecosystem support, not measured market shares. [ArduPilot receiver support] and [Betaflight setup] establish broad interoperability targets.

| Priority | Protocols | Required coverage |
| --- | --- | --- |
| P1 | RC PWM | Pulse capture and generation; configurable endpoints, polarity and period. |
| P1 | DShot150, DShot300, DShot600 | Command decoding and generation, checksum validation and rate recognition. |
| P1 | Bidirectional DShot and extended DShot telemetry (EDT) | Command and reply codecs, direction changes, response scheduling and separate EDT negotiation. |
| P1 | SBUS and Fast SBUS | Channel/status decoding and generation at both baud rates. |
| P1 | Airborne CRSF | Receiver/FC channel and link-statistics handling, standard telemetry framing, encoding and decoding. |
| P2 | OneShot125 | Pulse capture and generation. |
| P2 | PPM-sum / CPPM | Multiplexed channel capture and generation. |
| P2 | FlySky iBUS RC | Common 32-byte channel format; explicit variant handling. |
| P2 | Spektrum DSM satellite serial | Legacy 10-bit and 11-bit channel formats; detection and encoding for integration/testing. |
| P2 | Spektrum SRXL2 | Channel/status handling and the discovery/session behavior needed for an operational endpoint. |
| P2 | Classic iBUS sensor telemetry | Discovery/poll decoding and sensor replies, separate from iBUS RC. |
| P2 | KISS / BLHeli UART ESC telemetry | Telemetry packet decoding and generation; association with an external request scheduler. |

CRSF remains in scope because it is P1, although its normal airborne connection is full-duplex. Its transmitter-module interface is a different transport profile and is not included.

CAN and RS-485 transports are excluded. Other differential serial transports are not initial targets. FPort, FPort2, FBUS, SBUS2 telemetry, SUMD/SUMH, older SRXL, XBUS, GHST, Jeti EX Bus, iBUS2, smart-servo buses and vendor ESC buses are deferred. OneShot42, MultiShot and DShot1200 are also deferred; their possible reuse of existing hardware does not make them initial conformance targets.

RF modulation, RF binding, motor commutation, servo position control and flight-control algorithms are outside this layer. Detection does not choose an actuator's channel assignment, calibration, permissible refresh rate or arming policy. Protocol configuration messages must not cause application actions merely because their framing is recognized.

## Endpoint roles

Role and physical duplex mode are independent configuration properties. In particular, an FC can be a slave on a telemetry bus.

| Role | Receives | Transmits | Discovery policy |
| --- | --- | --- | --- |
| FC receiver input | RC channels, status and receiver discovery traffic | Protocol-defined handshake or telemetry replies where applicable | Passive recognition first; unsolicited discovery requires an enabled protocol-specific policy. |
| FC actuator output | Optional actuator telemetry | Configured PWM, DShot or serial commands | Output family is configured. Confirmation of known peer capabilities may be enabled. |
| Peripheral command consumer | Commands from an FC or receiver | Optional scheduled feedback | Recognize incoming commands; reply only after valid identification and permission from the protocol state. |
| Telemetry sensor | Discovery and polls from a receiver/master | Addressed sensor replies | Listen until a valid request or explicitly configured enumeration procedure permits a reply. |
| Passive observer | One or both directions of an existing connection | Nothing | Never handshake, bind, probe or acknowledge. |

A receiver emulator or telemetry generator is a configured source. An output-only wire supplies no evidence of what a connected consumer accepts.

## Capture hardware groups

All in-scope physical interfaces are single-ended logic signals with a ground reference. Simplex is one-way; half-duplex shares a signal between alternating transmitters; full-duplex uses separate signals. A simplex stream is not half-duplex just because it uses one wire.

| Hardware group | Protocols | Receive mechanism | Transmit mechanism |
| --- | --- | --- | --- |
| Simplex pulse width or interval | PWM, OneShot125, PPM | Timer capture of edges and gaps | Timer PWM or scheduled output compare |
| Simplex pulse-coded digital | DShot | Fast capture, normally DMA buffered | Timer compare/PWM fed by DMA |
| Half-duplex pulse-coded digital | Bidirectional DShot / EDT | Fast capture with a distinct return-data decoder | Waveform output followed by line release and scheduled reception |
| Simplex non-inverted UART | iBUS RC, DSM, ESC telemetry | UART RX, normally 8N1 | UART TX when acting as the source |
| Simplex inverted UART | SBUS / Fast SBUS | UART RX inversion and 8E2 framing | Corresponding UART TX inversion |
| Half-duplex non-inverted UART | SRXL2, iBUS sensor telemetry | Shared-line UART reception | Controllable drive/release and protocol-specific response scheduling |
| Full-duplex non-inverted UART | Airborne CRSF | Separate receive signal | Separate transmit signal |

One USART implements a CRSF endpoint. Passive observation of both CRSF wires normally needs two USART receive paths. Identifying traffic on one wire does not reveal traffic in the opposite direction. [CRSF specification]

## Protocol profiles

These profiles define implementation boundaries. Encoders and conformance fixtures must use the linked wire specifications or reference implementations for exact field layouts, checksum coverage, byte order and command semantics.

### Pulse profiles

| Protocol | Nominal timing | Framing and validity |
| --- | --- | --- |
| RC PWM | Usually 1,000–2,000 microseconds active width, approximately 1,500 microseconds neutral; 50 Hz baseline with device-specific faster rates | One value per signal; no checksum. Validate pulse width and period independently. Measure width rather than duty cycle. |
| OneShot125 | 125–250 microseconds active width | One value per signal; no checksum. The name specifies pulse scaling, not a mandatory update rate. |
| PPM-sum | Normally 1–2 ms between successive same-polarity edges, followed by a longer synchronization gap | Multiple channels per signal. Require consistent complete frames, channel counts and marker structure; support either polarity. |

Pulse endpoints, neutral, synchronization thresholds and acceptable periods belong to an explicit profile. Observed extrema are not automatically adopted as calibration. Plain “OneShot” can refer to loop-synchronous ordinary PWM; use the unambiguous name `OneShot125` for the scaled format. [PWM electrical guidance], [ArduPilot PWM and OneShot], [PPM decoder]

DShot commands have sixteen bits: an eleven-bit command/throttle field, a telemetry-request bit and a four-bit checksum. Value zero is the stop/disarmed command, 1–47 are reserved for special commands and 48–2047 represent throttle. Validate command semantics separately from the checksum. The ordinary telemetry-request bit refers to telemetry on a separate return channel; it must not be treated as the switch enabling bidirectional signaling. [DShot specification]

| Rate | Bit duration | Nominal active width for 0 | Nominal active width for 1 |
| --- | --- | --- | --- |
| DShot150 | 6.667 microseconds | 2.500 microseconds | 5.000 microseconds |
| DShot300 | 3.333 microseconds | 1.250 microseconds | 2.500 microseconds |
| DShot600 | 1.667 microseconds | 0.625 microseconds | 1.250 microseconds |

Bidirectional DShot changes outgoing polarity and checksum convention and uses a different GCR-based return encoding. The backend must release the line, observe the turnaround interval and change capture/generation direction. EDT is a negotiated extension of the return data, not a new physical transport. Track requested bidirectional mode, confirmed peer replies and confirmed EDT support separately. [AM32 DShot implementation], [EDT specification]

### UART profiles

| Protocol | UART settings | Packet validation and coverage |
| --- | --- | --- |
| SBUS / Fast SBUS | Inverted, 100,000 / 200,000 baud, 8E2 | 25 bytes; sixteen packed 11-bit channels, two digital channels, frame-loss and failsafe flags. No packet CRC. Check parity, framing and supported footer variants. |
| iBUS RC | Non-inverted, 115,200 baud, 8N1 | Common 32-byte format with `0x20 0x40`, fourteen 16-bit channel slots and a subtractive checksum. Additional channel packing must be an explicit variant. |
| DSM satellite | Non-inverted, 115,200/125,000 receiver profiles, 8N1 | 16-byte packets with seven channel words and header/status bytes. Channel IDs and 10/11-bit values; no CRC. Channels may span packets. |
| SRXL2 | Non-inverted, 115,200 baud initially; negotiated 400,000 baud; 8N1 | Type/length framing beginning with `0xA6`, CRC16, channel masks, status and discovery packets. Support up to 32 channel slots and bounded packets up to 80 bytes. |
| iBUS sensor telemetry | Non-inverted, 115,200 baud, 8N1 | Length/command/address/checksum framing. Discovery, sensor-type and measurement exchanges. Distinct from the RC packet format. |
| KISS / BLHeli ESC telemetry | Non-inverted, 115,200 baud, 8N1 | Ten bytes covering temperature, voltage, current, consumption and eRPM with CRC8. No fixed packet header; use alignment, checksum and transaction context. |
| Airborne CRSF | Non-inverted, nominal 416,666 baud in the TBS specification; 420,000 common with ExpressLRS; 8N1 | Address/length/type framing, CRC8, bounded packets up to 64 bytes. Standard channel packet has sixteen packed 11-bit channels. Handle link statistics independently of channel freshness. |

Sources: [SBUS format], [iBUS RC decoder], [DSM specification], [SRXL2 library], [iBUS telemetry implementation], [ESC telemetry decoder], [CRSF specification], [ExpressLRS configuration].

For DSM, the manufacturer names 125,000 baud and permits 115,200-baud reception. Treat this as a receiver compatibility requirement to validate with fixtures and hardware, not permission for arbitrary UART baud mismatches. Satellite binding pulses are outside the initial codec scope and must never be emitted by generic discovery. [DSM specification]

Unknown but correctly framed serial message types may be reported as bounded opaque events. They must not be interpreted as channels or executed as configuration commands. A recognizable packet with explicit failsafe status is still evidence of protocol identity.

## STM32F0 backend requirements

### Reference hardware

STM32F072CB/RB are initial reference candidates: 48 MHz operation, 128 KB flash, 16 KB SRAM, four USARTs, seven DMA channels and 32-bit TIM2. Small F030 variants can support restricted configurations; F091 variants offer more serial and DMA resources. The exact package and pin allocation determine the usable combination. The design does not promise a simultaneous channel count until a board configuration is allocated and measured. [ST F072 datasheet], [ST F030 datasheet], [ST F091 datasheet]

Real F0 implementation precedent exists: AM32 supports STM32F051, DShot300/600, bidirectional DShot and KISS telemetry. Its F051 backend uses timer capture and DMA, then changes timer configuration to transmit a reply. This establishes feasibility for an ESC endpoint, not throughput for an arbitrary multiport bridge. [AM32 project], [AM32 F051 backend]

### Timers and DMA

Use hardware timestamps for pulse reception. At an actual timer clock of 48 MHz, the following counts are calculated from the nominal DShot timing:

| Rate | Ticks per bit | Active ticks for 0 | Active ticks for 1 |
| --- | --- | --- | --- |
| 150 | 320 | 120 | 240 |
| 300 | 160 | 60 | 120 |
| 600 | 80 | 30 | 60 |

A 16-bit timer at 48 MHz wraps every 1.365 ms, shorter than an ordinary 2 ms servo pulse. Slow capture therefore needs a prescaler, overflow extension or a 32-bit counter. A 1 MHz count clock gives a 16-bit counter a 65.536 ms span; this is an example configuration, not a mandatory resolution.

Timer channels share a prescaler and period. Ordinary PWM generation at 50 Hz and DShot generation cannot simply occupy different channels of the same timer with unrelated periods. Allocate separate timebases or explicitly implement and validate arbitrary-edge scheduling.

Use DMA for high-rate edge capture and waveform output where available. F0 request routing is constrained and differs by part; a channel cannot service conflicting requests concurrently. F072 TIM14 has capture/compare but no DMA request, while basic timers do not provide external capture channels. Allocate the timer, channel, request route and pin together. [ST F072 datasheet], [ST RM0091]

DMA overrun is a capture discontinuity. Discard partial frames, reset affected timing evidence and report the discontinuity. Timer filtering must preserve the shortest accepted pulse, and a software callback must not assume that DMA completion means the final output pulse has ended.

### USART operation

The USART backend needs configurable baud, word length, parity, stop bits, RX/TX pin inversion, receive/transmit enables and DMA or interrupt buffering. Use pin inversion for SBUS, not data-bit inversion. Eight SBUS data bits plus even parity require the STM32 nine-bit word-length setting with parity enabled. [ST USART driver]

Native single-wire half-duplex uses the USART TX pin. ST specifies alternate-function open-drain operation with an external pull-up for this mode. Select the pull-up and interface circuit against the peer's electrical requirements and bus capacitance. Other implementations may use a separately controlled driver, but must guarantee release of the shared line. Wait for USART transmission-complete (`TC`), not just DMA completion or an empty data register, before a scheduled direction change. [ST RM0360]

Calculated divider errors at a 48 MHz USART clock with 16-times oversampling are:

| Requested baud | Effective divider | Actual baud | Divider error |
| --- | --- | --- | --- |
| 100,000 | 480 | 100,000 | 0% |
| 115,200 | 417 | 115,107.9 | -0.080% |
| 125,000 | 384 | 125,000 | 0% |
| 200,000 | 240 | 200,000 | 0% |
| 400,000 | 120 | 400,000 | 0% |
| 416,666.7 | 115 | 417,391.3 | +0.174% |
| 420,000 | 114 | 421,052.6 | +0.251% |

Oscillator error is additional. Use a crystal or a calibrated clock validated over the intended voltage and temperature range. A PLL multiplies frequency without removing source-frequency error. Hardware auto-baud, where present, is only an aid; it does not identify packet formats or replace frame validation. [ST RM0360], [ST auto-baud modes]

### Electrical interface and pin allocation

Use a 3.3 V logic domain for the reference board. CRSF specifies 3.0–3.3 V signaling and SRXL2 uses 3.3 V signaling. Other equipment can have different signal levels; legacy DSM satellites also require 3.3 V power. Receiver/servo supply ratings do not establish signal voltage. [CRSF specification], [SRXL2 specification], [DSM specification]

Select appropriately rated inputs or external level conversion for higher-voltage signals. Check the exact pin's voltage-tolerance restrictions. Inversion is not voltage translation. Automatic protocol detection cannot establish an unknown source's allowable voltage or supply requirements.

A universal port needs compatible UART and timer alternate functions on its selected pins. The alternate-function matrix is not an arbitrary crossbar. Each board profile must state:

- Connector pins, electrical limits, drive/release circuit and supported directions.
- USART instance and pin functions, including the half-duplex TX path.
- Timer instance/channel, timebase ownership and DMA request mapping.
- Concurrently supported port combinations and exclusive resources.
- Clock sources, DMA priorities, interrupt priorities and buffer capacities.

## Software architecture

The core must use bounded buffers, bounded parsing work and no mandatory heap allocation. Protocols and unused roles must be removable from a build. The implementation language and public API are separate decisions; the following interfaces describe semantics rather than a fixed ABI.

```mermaid
flowchart LR
    Pins[Signal pins] --> Capture[Timer or UART backend]
    Capture --> Evidence[Detection and framing]
    Evidence --> Codec[Protocol codecs]
    Codec --> Session[Endpoint session state]
    Session --> Events[Application events]
    Application[Application commands] --> Session
    Session --> Encode[Encoders and response scheduler]
    Encode --> Output[Timer or UART output]
    Output --> Pins
```

### Capture and encoding interfaces

An edge record carries timestamp and resulting level. A UART input span carries bytes, relevant timing, port configuration and error/discontinuity information. A paired observer preserves separate streams and timestamps for each direction. If a backend cannot associate a UART error with an exact byte, it must conservatively invalidate the affected span rather than present it as clean data.

Timestamp units, clock domain and capture epoch must be explicit. The backend must resolve counter wraps unambiguously and preserve submicrosecond resolution for fast pulse protocols. Convert timestamps to a common monotonic timeline before comparing different streams. A timer-clock or prescaler change starts a new capture epoch and reports a discontinuity; codecs must not compare raw ticks across that boundary.

Codecs consume these records and produce validated frames without touching hardware. Encoders produce bounded byte buffers or waveform descriptions. Session logic controls who may transmit, at which time, and when the next receive window begins. Parsing a valid packet does not itself authorize output.

Do not invoke arbitrary application callbacks in a timing-critical reply path. Prepare telemetry values in advance, use a bounded event queue and keep bus deadlines within the backend/session scheduler. Slow consumers must receive an overrun indication rather than silently stale control data.

### Decoded results

Keep these properties independently observable:

| Property | Meaning |
| --- | --- |
| Protocol and variant | Identified wire format, rate, inversion and relevant subformat. |
| Detection state | Unknown, candidate, identified, ambiguous or lost. |
| Frame integrity | Which framing, parity and checksum checks were available and passed. No checksum is distinct from a passed checksum. |
| Channel values and validity | Raw values and units/encoding for up to 32 channel slots, with separate validity and update/presence masks. A partial packet must not refresh channels it did not carry. |
| Channel freshness | Receive timestamp and per-channel update age where packets update only subsets. |
| Link status | Explicit failsafe, frame-loss indication, timeout and unavailable status represented separately. |
| Telemetry and capabilities | Typed telemetry, link statistics and separately confirmed peer features. |
| Diagnostics | Framing errors, checksum failures, overruns, gaps and detection transitions. |

Do not immediately convert every value to 1,000–2,000 microseconds. DShot commands, packed channel values and physical telemetry have different semantics. Optional normalization belongs above the raw codec and uses a configured mapping.

On an RC input, only packets that carry channels keep the link up. Telemetry and link statistics from a receiver that has lost its transmitter do not.

The application may retain last values for inspection after loss, but they are not fresh commands. A protocol without an explicit failsafe flag reports that flag as unavailable, not false.

### Resource accounting

Validate the complete port configuration before enabling output. Reject pin, timer-timebase and DMA conflicts explicitly. Keep a per-configuration RAM budget covering capture rings, frame assembly, transmit buffers, channel state and event queues. For scale, 256 32-bit timestamps alone consume 1 KB before levels and metadata; duplicating such buffers across ports matters on a 16 KB part.

Do not promise per-byte timestamps from ordinary DMA buffering unless the backend actually measures them. Frame/gap timing may be sufficient for a codec; the capture interface must state the precision supplied.

## Automatic detection

### Passive acquisition

The default detector never transmits. The application supplies allowed protocols, electrical profile, endpoint role and whether the port is allowed to initiate any particular discovery exchange.

1. Start with the line undriven. Capture bounded edge windows and idle intervals.
2. Score pulse-width, PPM and digital-bit candidates. Estimate bit periods from multiple intervals and their integer multiples; the shortest observed interval need not be one bit.
3. Select likely UART configurations and validate complete frames. Candidate configurations include inverted 100/200 kbaud 8E2 and normal 115,200/125,000/400,000 baud 8N1. CRSF adds its configured nearby baud profiles on its receive signal.
4. Accumulate timing and structural evidence. Several codecs may inspect the same byte stream, especially at 115,200 baud. Preserve ambiguity when multiple candidates remain plausible.
5. Identify the protocol, configure its session and expose link state separately. A configured reply policy may allow an immediate response to a strongly validated discovery packet.

UART scanning must not spend long blind intervals away from startup handshakes. A short edge-assisted classifier or a prioritized configured listener should acquire SRXL2 startup traffic promptly. When attaching to an already-running SRXL2 bus, also consider its negotiated 400,000-baud profile. A passive observer may recognize such traffic without being entitled to join the session.

Initial acquisition thresholds are engineering defaults to tune against fixtures and hardware:

| Input | Starting evidence threshold |
| --- | --- |
| PWM / OneShot125 | 3–5 plausible pulses with consistent polarity and period behavior. |
| PPM | 2–3 complete frames with coherent marker widths, synchronization and channel count. |
| DShot | 3–5 timing-consistent, checksum-valid frames; do not rely on the four-bit checksum alone. |
| SBUS | Several complete frames with valid UART framing/parity and packet structure. |
| iBUS / ESC telemetry | Multiple checksum-valid, correctly aligned packets, plus applicable transaction context. |
| DSM | Enough complete packets to resolve channel-ID consistency and 10/11-bit interpretation; remain ambiguous when the observed data does not distinguish them. |
| SRXL2 | A valid typed CRC16-protected discovery packet can provisionally identify the bus for a timely authorized response; later traffic confirms the session. |
| CRSF | Repeated structurally valid CRC-protected frames and coherent packet types. |

Protocols with neither checksum nor parity (PWM, OneShot125, PPM and DSM) pass nothing to the application until they are identified: a stray pulse of plausible width on an open wire is not a command. The first channels therefore arrive with the identification, about 140 ms after a 50 Hz PWM signal starts. The others report each valid packet at once.

Identical repeated commands count as useful evidence; movement or changing channel values must not be required. A valid failsafe packet also counts toward identification. These thresholds are not universal detection-time guarantees. Five PWM pulses at 50 Hz require about 100 ms of observation, while startup, RF availability or polling can delay other protocols indefinitely. ArduPilot provides implementation precedent for competing parsers, serial configuration scanning and multi-frame detection of weaker formats. [ArduPilot autodetection], [DSM format detection]

### Detection by role

| Protocol | Peripheral receiving commands or polls | FC role |
| --- | --- | --- |
| PWM | Recognize pulse timing; do not infer calibration or accepted future rates. | Detect active RC input. Cannot passively identify a silent servo/ESC on an output. |
| OneShot125 | Recognize repeated 125–250 microsecond pulses. | Select output format explicitly; no acknowledgement confirms acceptance. |
| PPM | Recognize complete multiplexed frames; channel assignment remains configured. | Detect active receiver input. A downstream consumer offers no passive capability discovery. |
| DShot | Recognize rate, bit encoding, framing and checksum. | Ordinary output has no universal acknowledgement. |
| Bidirectional DShot / EDT | Recognize requested bidirectional mode; reply according to session state. Enable EDT through its defined exchange. | On a known DShot-capable port, a valid reply confirms the selected mode/rate. EDT needs separate confirmation. Silence is inconclusive. |
| SBUS / Fast SBUS | Recognize the stream as a bus servo or channel decoder. | Detect receiver input; a transmitting FC cannot discover a silent consumer's baud support. |
| iBUS RC | A channel consumer can recognize the framed stream. | Detect the active receiver stream; the receiver is normally the source. |
| DSM | A consumer can classify active satellite data, with weaker framing evidence. | No RF data can mean no serial data. Never send binding pulses merely to identify the receiver. |
| SRXL2 | Recognize an initiating master's handshake; reply only in the correct role/window. | Conditional passive discovery; some receivers need an FC-originated handshake. |
| iBUS sensor telemetry | Recognize discovery and polls, then provide permitted replies. | An FC acting as a sensor behaves the same way. A polling master must initiate discovery of silent sensors. |
| ESC UART telemetry | The ESC is the source on this wire and cannot identify a silent host through it. | Recognize valid telemetry when it arrives; a request on an established command link may be needed first. |
| CRSF | A channel consumer can identify traffic on the incoming wire; a source cannot infer a silent listener's capabilities. | Detect the receiver stream; the operational airborne endpoint retains separate TX/RX wiring. |

### SRXL2 discovery

Some SRXL2 receivers initiate a handshake; others are listen-only until a host initiates communication. In particular, ArduPilot handles AR620-type receivers with an unsolicited bootstrap only when SRXL2 is selected as the sole protocol. Its 250 ms initial wait and 50 ms retry behavior are implementation precedent, not general requirements for every SRXL2 device. [ArduPilot SRXL2 bootstrap]

Provide an explicit `srxl2_discovery` policy with passive and active-endpoint modes. Active mode runs the official discovery/session rules from 115,200 baud, follows any negotiated change and handles session timeout/restart. It does not send trial handshakes on an unrestricted unknown port. The official startup listen interval must not be interpreted as a universal timeout after which every receiver falls back to PWM. [SRXL2 state machine]

### Actuator confirmation and telemetry

An FC actuator source selects its protocol family from configuration. A known DShot-capable port may test a configured rate using disarmed bidirectional frames and validate returned GCR data. A valid reply is positive evidence; no reply may mean startup delay, unsupported mode, a wiring issue or an inactive device. Do not infer ordinary PWM from missing DShot replies, and do not cycle unknown actuator ports through unrelated formats. [ArduPilot DShot guidance]

EDT is identified through its defined enable/version exchange or valid extended data. An ordinary eRPM reply does not establish either EDT support or its absence. [EDT specification]

An ESC telemetry decoder does not create a request by itself. Associate replies with the scheduler that requested them; shared UART telemetry packets contain no universal source identifier. If observation lacks request context, source attribution remains unknown. [ESC telemetry decoder], [ArduPilot ESC telemetry]

### Locking and recovery

Use separate detection and session states. Identification can precede a usable session, and session loss does not erase historical protocol identity immediately.

- Noise or a malformed frame increments diagnostics and invalidates that frame.
- A capture discontinuity resets affected partial frames and acquisition evidence.
- Missing traffic marks link/channel freshness as lost; it does not authorize a different protocol or active probe.
- Reacquisition requires an explicit reset or a configured loss policy, and under that policy waits until nothing valid is heard: a receiver still sending telemetry keeps its identity. An actuator endpoint must not reinterpret an active session as a different protocol after a few bad frames.
- Unknown, silent and ambiguous are valid outcomes. No finite passive timeout proves a device is absent or a protocol unsupported.

No detection transition independently enables motor/servo action. Application arming and channel acceptance remain separate from the decision to decode a stream or participate in a valid bus transaction.

## Validation and implementation sequence

Build portable codecs and recorded fixtures before relying on live MCU timing. Every included format needs known-answer decode and encode fixtures, malformed-frame handling and cross-checks against an independent implementation or capture. Encode/decode round trips alone can conceal matching errors in both directions.

The detection corpus must include static channel values, failsafe frames, silence, partial frames, inverted polarity, incorrect baud, noise, truncated DMA spans and signals plausible under more than one classifier. Include DSM 10/11-bit ambiguity, PWM versus PPM structure, DShot ordinary versus bidirectional checksum conventions, and the two distinct iBUS packet families.

Hardware acceptance must measure capture accuracy, output timing, UART framing, clock tolerance and worst-case response latency. Exercise SRXL2 cold start and attachment to an active bus, listen-only receiver discovery, UART transmission-complete handling, bidirectional DShot turnaround, EDT negotiation and requested ESC telemetry.

For each supported board profile, record maximum simultaneous ports, protocol rates, update rates, RAM use, CPU load, overrun behavior and interrupt latency. Stress all claimed concurrent combinations with the intended application workload. Protocol identity must remain stable under the defined negative corpus, and unsupported/ambiguous inputs must not trigger unintended transmissions.

Implementation order:

1. Define capture records, bounded results, role policies and board resource validation.
2. Implement PWM/OneShot125/PPM and UART packet codecs; enable simplex serial inputs and the full-duplex CRSF endpoint.
3. Implement and measure DShot DMA capture/generation, then bidirectional replies and EDT.
4. Add SRXL2 session handling, iBUS sensor exchanges and ESC telemetry request association.
5. Validate passive discovery, explicit active discovery and recovery under concurrent load.

Before selecting a production MCU/package, resolve required port counts, simultaneous protocol combinations, connector electrical limits and the application's latency budget. API language, build system and exact pin assignments remain implementation decisions; the protocol scope and role distinctions above do not depend on them.

## References

Protocol and hardware references were consulted on 17 November 2026. Repository links may move with upstream branches; pin the revisions used to create conformance fixtures during implementation.

[ArduPilot receiver support]: https://ardupilot.org/plane/docs/common-rc-systems.html
[Betaflight setup]: https://betaflight.com/docs/wiki/getting-started/setup-guide
[PWM electrical guidance]: https://docs.px4.io/main/en/peripherals/pwm_escs_and_servo
[ArduPilot PWM and OneShot]: https://ardupilot.org/copter/docs/common-brushless-escs.html
[PPM decoder]: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RCProtocol/AP_RCProtocol_PPMSum.cpp
[DShot specification]: https://betaflight.com/docs/development/API/Dshot
[AM32 DShot implementation]: https://github.com/am32-firmware/AM32/blob/main/Src/dshot.c
[EDT specification]: https://github.com/bird-sanctuary/extended-dshot-telemetry
[SBUS format]: https://github.com/bolderflight/sbus
[iBUS RC decoder]: https://github.com/betaflight/betaflight/blob/master/src/main/rx/ibus.c
[DSM specification]: https://my.spektrumrc.com/ProdInfo/Files/Remote%20Receiver%20Interfacing%20Rev%20A.pdf
[SRXL2 library]: https://github.com/SpektrumRC/SRXL2
[SRXL2 specification]: https://github.com/SpektrumRC/SRXL2/blob/master/Docs/SRXL2%20Specification.pdf
[iBUS telemetry implementation]: https://github.com/betaflight/betaflight/blob/master/src/main/telemetry/ibus_shared.c
[ESC telemetry decoder]: https://github.com/betaflight/betaflight/blob/master/src/main/sensors/esc_sensor.c
[CRSF specification]: https://github.com/tbs-fpv/tbs-crsf-spec/blob/main/crsf.md
[ExpressLRS configuration]: https://www.expresslrs.org/quick-start/webui/
[ST F072 datasheet]: https://www.st.com/resource/en/datasheet/stm32f072cb.pdf
[ST F030 datasheet]: https://www.st.com/resource/en/datasheet/stm32f030r8.pdf
[ST F091 datasheet]: https://www.st.com/resource/en/datasheet/stm32f091rc.pdf
[ST RM0091]: https://www.st.com/resource/en/reference_manual/dm00031936-stm32f0x1stm32f0x2stm32f0x8-advanced-armbased-32bit-mcus-stmicroelectronics.pdf
[ST RM0360]: https://www.st.com/resource/en/reference_manual/dm00091010.pdf
[ST USART driver]: https://github.com/STMicroelectronics/stm32f0xx-hal-driver/blob/master/Inc/stm32f0xx_ll_usart.h
[ST auto-baud modes]: https://www.st.com/resource/en/user_manual/um1785-description-of-stm32f0-hal-and-lowlayer-drivers-stmicroelectronics.pdf
[AM32 project]: https://github.com/am32-firmware/AM32
[AM32 F051 backend]: https://github.com/am32-firmware/AM32/blob/main/Mcu/f051/Src/IO.c
[ArduPilot autodetection]: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RCProtocol/AP_RCProtocol.cpp
[DSM format detection]: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RCProtocol/AP_RCProtocol_DSM.cpp
[ArduPilot SRXL2 bootstrap]: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RCProtocol/AP_RCProtocol_SRXL2.cpp
[SRXL2 state machine]: https://github.com/SpektrumRC/SRXL2/blob/master/Source/spm_srxl.c
[ArduPilot DShot guidance]: https://ardupilot.org/copter/docs/common-dshot-escs.html
[ArduPilot ESC telemetry]: https://ardupilot.org/copter/docs/common-esc-telemetry.html
