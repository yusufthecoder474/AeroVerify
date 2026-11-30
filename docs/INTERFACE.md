# AeroVerify — Interface Document

AeroVerify is DO-178C-inspired and is not certification evidence.

This document describes the software interfaces of the Tier 1
altitude-hold controller and serial protocol: the C functions a
caller uses, their parameters, units, return values, and the
exact behaviour the implementation guarantees. It is written
from `firmware-c/altitude_hold.h`, `firmware-c/protocol.h`,
`firmware-c/altitude_hold.c`, `firmware-c/protocol.c`, and
`requirements/requirements.csv` (37 requirements: 13 HLRs,
24 LLRs). Where the document states a number, it is the number
in those files.

## 1. Scope: software interfaces, not hardware interfaces

AeroVerify Tier 1 has **software interfaces only**. There is no
hardware interface in this tier, and this document does not
invent one. Specifically, it does not describe:

- sensor hardware, sensor models, or any physical sensor;
- wiring, pins, connectors, voltages, or electrical
  characteristics;
- physical sample rates of any real sensor, or any
  hardware capability of a flight controller, autopilot,
  or radio link.

The controller receives a sensor reading as an ordinary
function argument (`measured_m`, a `float` in metres) and a
timestamp as an ordinary function argument (`timestamp_ms`,
a `uint32_t` in milliseconds). Whoever calls `AltHold_Update()`
is responsible for obtaining those values; how they are
obtained is outside this interface.

Likewise, the protocol receives and produces plain bytes:
`Protocol_Build()` writes a frame into a caller-supplied
buffer, and `Protocol_Feed()` accepts one byte at a time.
There is no UART, SPI, or radio driver in this tier. Moving
bytes between two systems is the caller's responsibility.

## 2. Software block diagram

```mermaid
flowchart TD
    Caller["Caller (owns all state)"]
    AH["AltHold_Update(state, config, setpoint_m, measured_m, timestamp_ms, &output)"]
    Val["ValidateSensor: range, stale, stuck"]
    PID["PidStep: P + I + D, integrator clamp"]
    Anti["Conditional integration + output clamp"]
    Out["*output_norm_out (normalised, float)"]

    Caller --> AH
    AH --> Val
    Val -->|valid| PID
    Val -->|invalid| Out
    PID --> Anti --> Out

    Build["Protocol_Build(seq, type, payload, len, out_buf, out_buf_len)"]
    Bytes["Frame bytes: SOF LEN SEQ TYPE PAYLOAD CRC_HI CRC_LO"]
    Feed["Protocol_Feed(parser, byte, now_ms, &frame)"]
    Frame["ProtocolFrame (seq, type, payload_len, payload)"]

    Caller --> Build --> Bytes --> Feed --> Frame
    Caller --> Feed
```

Two independent parts, sharing no state:

- **Controller** (`firmware-c/altitude_hold.c`): pure computation
  over caller-owned structs. No globals, no `malloc`, no
  recursion, fixed-size state only.
- **Protocol** (`firmware-c/protocol.c`): frame construction
  (`Protocol_Build()`) and a byte-wise parser
  (`Protocol_Feed()`). No globals, no `malloc`, no recursion,
  fixed-size buffers only, no `float` at all.

## 3. Altitude controller interface

### 3.1 Functions

```c
void AltHold_Init(AltHoldState *state);

SensorStatus AltHold_Update(AltHoldState *state,
                            const AltHoldConfig *config,
                            float setpoint_m,
                            float measured_m,
                            uint32_t timestamp_ms,
                            float *output_norm_out);
```

- `AltHold_Init()` resets all state to `ALT_MODE_INIT`. It
  resets mode, integrator, previous error, last sensor
  altitude and timestamp, last received timestamp, stuck
  count, invalid and valid counts, and both
  `has_prev_sensor` / `has_last_received_ms` flags. Call it
  once before the first update, and to deliberately leave
  FAILSAFE (see Section 6). Passing `NULL` does nothing.
- `AltHold_Update()` performs one fixed-dt update and
  returns the sensor status of this sample (see
  Section 3.3). The new mode is in `state->mode`.

### 3.2 State and configuration

```c
typedef struct AltHoldConfig {
    float kp_1_per_m;            /* proportional gain, 1/m */
    float ki_1_per_m_s;          /* integral gain, 1/(m*s) */
    float kd_s_per_m;            /* derivative gain, s/m */
    float integrator_limit_m_s;  /* integrator clamp, m*s */
    float output_min_norm;       /* output clamp, normalised */
    float output_max_norm;       /* output clamp, normalised */
} AltHoldConfig;

typedef struct AltHoldState {
    AltHoldMode mode;
    float integrator_m_s;
    float prev_error_m;
    float last_sensor_m;
    uint32_t last_sensor_ms;
    uint32_t last_received_ms;
    uint32_t stuck_count;
    uint32_t invalid_count;
    uint32_t valid_count;
    bool has_prev_sensor;
    bool has_last_received_ms;
} AltHoldState;
```

The caller owns both structs. There is no global controller
state. One config is shared by every call; state is
per-controller, so the same code can drive more than one
controller instance if the caller supplies separate state
structs.

Two timestamp/altitude pairs are kept apart on purpose:

- `last_sensor_m` / `last_sensor_ms`: the last *accepted*
  altitude and its timestamp. Used only for the stuck-at
  comparison. `last_sensor_ms` is **not** used for the stale
  check.
- `last_received_ms` / `has_last_received_ms`: the timestamp
  of the last sample *received*, whatever its status (valid,
  out-of-range, stale, stuck, FAILSAFE). Used only for the
  stale check. Updated after every received sample.

### 3.3 Sensor status return values

```c
typedef enum SensorStatus {
    SENSOR_OK = 0,
    SENSOR_OUT_OF_RANGE = 1,
    SENSOR_STALE = 2,
    SENSOR_STUCK = 3
} SensorStatus;
```

`AltHold_Update()` returns the status of the sample it was
given: `SENSOR_OK`, or the fault found by validation
(Section 4). In FAILSAFE the sensor is still validated and
its status returned, but no sample leaves FAILSAFE.

## 4. Sensor inputs, units, and validation

### 4.1 Inputs

| Parameter | Type | Unit | Meaning |
|---|---|---|---|
| `setpoint_m` | `float` | metres | Desired altitude |
| `measured_m` | `float` | metres | Sensor altitude reading |
| `timestamp_ms` | `uint32_t` | milliseconds | Sensor timestamp, 32-bit wrapping |

All controller arithmetic is `float` (float32). Every
variable name carries its unit. The caller supplies the
timestamp; the controller never reads a clock.

### 4.2 Validation order

`AltHold_Update()` validates each sample in this order,
and returns at the first failure:

1. **Out of range** (Section 4.3).
2. **Stale** (Section 5).
3. **Stuck-at** (Section 5).

### 4.3 Altitude range: 0–1000 m inclusive

```c
#define ALT_MIN_M (0.0f)
#define ALT_MAX_M (1000.0f)
```

A measurement below 0 m or above 1000 m returns
`SENSOR_OUT_OF_RANGE`. Measurements exactly at 0 m and
exactly at 1000 m pass range validation: the range is
inclusive at both ends.

### 4.4 Fixed sample time: 0.02 seconds

```c
#define ALT_HOLD_DT_S (0.02f)
```

The sample time is fixed at 0.02 s (20 ms, 50 Hz). There is
no variable dt: integration and derivative calculations
always use `ALT_HOLD_DT_S`, and the PID gains are tuned for
this dt. The controller does not measure the time between
calls; the caller is responsible for calling it at the
fixed sample time. The 100 ms stale threshold (Section 5)
is a separate, timestamp-based check and does not change dt.

### 4.5 Invalid arguments

A `NULL` state, config, or output pointer is treated as a
caller error: `AltHold_Update()` returns
`SENSOR_OUT_OF_RANGE` and writes nothing. It never
dereferences a `NULL` pointer. For a non-`NULL` output
pointer, its existing value remains unchanged when another
required argument is `NULL`. (Requirements LLR-021.)

## 5. Stale and stuck detection

### 5.1 Stale: strictly greater than 100 ms

```c
#define ALT_STALE_TIMEOUT_MS (100U)
```

A sample is stale when its timestamp is more than
`ALT_STALE_TIMEOUT_MS` after the timestamp of the last
*received* sample:

```
(timestamp_ms - last_received_ms) > 100
```

The comparison is strictly greater than: a difference of
exactly 100 ms is **not** stale. Subtraction is unsigned
32-bit arithmetic, so the millisecond counter wrapping
(0xFFFFFFFF to 0) is handled. The first sample after
`AltHold_Init()` cannot be stale, because no previous
timestamp exists yet (`has_last_received_ms` is false).

A stale sample is rejected once, but its timestamp is still
recorded, so the next timely sample is not stale: that is
the stale recovery. An out-of-range sample is likewise
recorded, so it cannot cause a false stale on the next
sample.

### 5.2 Stuck: 10 qualifying identical readings

```c
#define ALT_STUCK_COUNT (10U)
```

A sensor stuck at an exactly repeated altitude reading is
detected by run length. The count is the length of the
current run of bit-identical values: the first sample of a
run counts as 1, each further identical sample adds 1, and
a different value resets the count to 1. The 10th
bit-identical sample in a row returns `SENSOR_STUCK`.

Exact equality is deliberate: a real altitude sensor always
has noise, so a bit-identical repeat is treated as a fault,
not a measurement.

Only **qualifying** samples advance the run: a sample that
is in range and timely. An out-of-range or stale sample
neither advances the run nor resets it, because validation
returns before the stuck-run update. The comparison is
against the last *accepted* altitude (`last_sensor_m`).

## 6. Modes: INIT, ACTIVE, DEGRADED, FAILSAFE

```c
typedef enum AltHoldMode {
    ALT_MODE_INIT = 0,
    ALT_MODE_ACTIVE = 1,
    ALT_MODE_DEGRADED = 2,
    ALT_MODE_FAILSAFE = 3
} AltHoldMode;
```

| Transition | Cause |
|---|---|
| INIT → ACTIVE | First sensor sample is valid (`SENSOR_OK`) |
| INIT → INIT | First sensor sample is invalid; output stays 0 |
| ACTIVE → ACTIVE | Sensor sample is valid |
| ACTIVE → DEGRADED | One invalid sensor sample (range / stale / stuck) |
| DEGRADED → ACTIVE | Next sensor sample is valid again |
| DEGRADED → FAILSAFE | Invalid samples persist for `ALT_HOLD_DEGRADED_LIMIT` consecutive updates |
| FAILSAFE → FAILSAFE | Latched; no automatic recovery |

```c
/* Consecutive invalid updates in DEGRADED before FAILSAFE. */
#define ALT_HOLD_DEGRADED_LIMIT (5U)
```

The invalid counter counts consecutive invalid updates: the
first invalid update moves the controller to DEGRADED and
counts as invalid update number 1; after four more
consecutive invalid updates, the fifth total invalid update
moves it to FAILSAFE. A valid update before the fifth resets
the invalid counter (and returns the controller to ACTIVE).

FAILSAFE is latched: it produces zero output and is exited
only through `AltHold_Init()`, a deliberate reset. While in
FAILSAFE, samples are still validated and their status is
still returned, and their timestamps are still recorded,
but no sample leaves FAILSAFE.

Output is 0.0 in INIT and in FAILSAFE. In fact every
`AltHold_Update()` call first writes 0.0 to
`*output_norm_out`; only a valid sample overwrites it with
the PID result.

## 7. PID inputs, outputs, and configuration

### 7.1 Computation

For a valid sample, the error and the three terms are:

```
error_m = setpoint_m - measured_m
integrator_m_s += error_m * ALT_HOLD_DT_S        (then clamped, Section 8)
derivative_m_per_s = (error_m - prev_error_m) / ALT_HOLD_DT_S
p_term = kp_1_per_m * error_m
i_term = ki_1_per_m_s * integrator_m_s
d_term = kd_s_per_m * derivative_m_per_s
output_norm = p_term + i_term + d_term           (then clamped, Section 8)
```

`prev_error_m` is updated to `error_m` on every valid PID
step; it starts at 0.0 after `AltHold_Init()`, so the first
valid sample's derivative term is computed against 0.0.

### 7.2 Configuration

`AltHoldConfig` (Section 3.2) carries the three gains and
the two limits:

| Field | Unit | Meaning |
|---|---|---|
| `kp_1_per_m` | 1/m | Proportional gain |
| `ki_1_per_m_s` | 1/(m·s) | Integral gain |
| `kd_s_per_m` | s/m | Derivative gain |
| `integrator_limit_m_s` | m·s | Integrator clamp, ± (Section 8) |
| `output_min_norm` | normalised | Output lower clamp (Section 8) |
| `output_max_norm` | normalised | Output upper clamp (Section 8) |

### 7.3 Output

`*output_norm_out` is a normalised thrust correction. By
default the configured limits give the range [-1, +1]
(`output_min_norm` / `output_max_norm` in the config); the
actual range is whatever the caller configures. The output
is **not** a throttle percentage and **not** a motor PWM
value; the caller maps it to whatever actuator command it
uses. That mapping is outside this interface.

## 8. Anti-windup and output limitations

Two mechanisms together prevent excessive integral
accumulation:

1. **Integrator clamping.** After each integration step the
   integrator state is clamped to
   `±integrator_limit_m_s` from the config:
   `integrator_m_s` is held inside
   `[-integrator_limit_m_s, +integrator_limit_m_s]`.
2. **Conditional integration.** If the raw PID output exceeds
   an output limit and the error pushes further in that
   same direction (positive error past the upper limit, or
   negative error past the lower limit), the current
   integration step is undone: the integrator is restored
   to its value before this step.

Either mechanism alone would let the integrator grow while
the output is pinned; together they stop it.

**Output clamping.** The final output is clamped to the
configured limits:

```
output_norm = clamp(output_norm, output_min_norm, output_max_norm)
```

The final normalised output therefore never exceeds
`output_min_norm` / `output_max_norm`.

## 9. Serial communication frame structure

### 9.1 Frame layout

Bytes on the wire, in order:

| Field | Size | Value / range |
|---|---|---|
| SOF | 1 byte | `0xA5` |
| LEN | 1 byte | Payload length in bytes, 0–64 |
| SEQ | 1 byte | Sequence number, 0–255, wraps |
| TYPE | 1 byte | Frame type (Section 9.2) |
| PAYLOAD | LEN bytes | 0–64 bytes |
| CRC_HI | 1 byte | CRC high byte |
| CRC_LO | 1 byte | CRC low byte |

Total frame length is `LEN + 6` bytes. The maximum payload
is 64 bytes (`PROTOCOL_MAX_PAYLOAD`), so the longest frame
is 70 bytes.

`LEN` counts payload bytes only, not the header or the CRC.

### 9.2 Frame types

```c
typedef enum ProtocolType {
    PROTOCOL_TYPE_ALTITUDE_CMD = 0x01U, /* setpoint / command */
    PROTOCOL_TYPE_TELEMETRY = 0x02U,    /* altitude + mode report */
    PROTOCOL_TYPE_ACK = 0x03U           /* acknowledgement */
} ProtocolType;
```

### 9.3 CRC16-CCITT parameters and byte order

```c
#define PROTOCOL_CRC_POLY (0x1021U)
#define PROTOCOL_CRC_INIT (0xFFFFU)
```

- Polynomial: `0x1021`.
- Initial value: `0xFFFF`.
- No reflection, no final XOR.
- Covered bytes: `LEN | SEQ | TYPE | PAYLOAD`, in that
  order. SOF and the CRC bytes themselves are **not**
  covered.
- Byte order on the wire: big-endian — CRC high byte first,
  then CRC low byte.

Known vector: CRC16-CCITT of the ASCII bytes `"123456789"`
is `0x29B1`.

### 9.4 Frame construction: `Protocol_Build()`

```c
uint16_t Protocol_Build(uint8_t seq, uint8_t type,
                        const uint8_t *payload, uint8_t payload_len,
                        uint8_t *out_buf, uint16_t out_buf_len);
```

Returns the total frame length in bytes (header + payload +
CRC), or 0 on failure. It returns 0 when the output buffer
is `NULL`, when the output buffer capacity is insufficient
for the complete frame, when `payload_len` is greater than
64, or when the payload pointer is `NULL` while
`payload_len` is nonzero. A `NULL` payload is accepted when
`payload_len` is zero. When validation fails and 0 is
returned, `out_buf` is not modified.

## 10. Parser results, timeout, and sequence handling

### 10.1 Parser state machine

```c
typedef enum ProtocolState {
    PROTOCOL_WAIT_SOF = 0,
    PROTOCOL_READ_LEN = 1,
    PROTOCOL_READ_SEQ = 2,
    PROTOCOL_READ_TYPE = 3,
    PROTOCOL_READ_PAYLOAD = 4,
    PROTOCOL_READ_CRC_HI = 5,
    PROTOCOL_READ_CRC_LO = 6
} ProtocolState;
```

Feed one byte at a time with `Protocol_Feed()`. A frame
with `LEN` 0 skips the `READ_PAYLOAD` state and goes
straight from `READ_TYPE` to `READ_CRC_HI`. On any error
result the partial frame is discarded and the parser
returns to `WAIT_SOF`.

```c
typedef struct ProtocolParser {
    ProtocolState state;
    uint8_t payload_len;
    uint8_t payload_index;
    uint8_t seq;
    uint8_t type;
    uint8_t payload[PROTOCOL_MAX_PAYLOAD];
    uint16_t crc_received;
    uint16_t crc_computed;
    uint8_t expected_seq;
    uint32_t last_byte_ms;
    bool has_expected_seq;
    bool has_last_byte;
} ProtocolParser;

typedef struct ProtocolFrame {
    uint8_t seq;
    uint8_t type;
    uint8_t payload_len;
    uint8_t payload[PROTOCOL_MAX_PAYLOAD];
} ProtocolFrame;
```

The caller owns both structs; `ProtocolFrame` is the
delivered frame (payload copied into it).

### 10.2 Parser results

```c
typedef enum ProtocolResult {
    PROTOCOL_INCOMPLETE = 0, /* byte accepted, frame not finished */
    PROTOCOL_FRAME_OK = 1,   /* complete frame, CRC ok, SEQ as expected */
    PROTOCOL_SEQ_GAP = 2,    /* complete frame, CRC ok, SEQ skipped */
    PROTOCOL_BAD_CRC = 3,    /* CRC mismatch; frame discarded */
    PROTOCOL_BAD_LENGTH = 4, /* LEN > 64; frame discarded */
    PROTOCOL_TIMEOUT = 5     /* gap between bytes too long; partial discarded */
} ProtocolResult;
```

| Result | Meaning |
|---|---|
| `PROTOCOL_INCOMPLETE` | Byte accepted, frame not finished |
| `PROTOCOL_FRAME_OK` | Complete frame, CRC ok, SEQ as expected |
| `PROTOCOL_SEQ_GAP` | Complete frame, CRC ok, SEQ skipped; the frame is still delivered |
| `PROTOCOL_BAD_CRC` | CRC mismatch; frame discarded |
| `PROTOCOL_BAD_LENGTH` | `LEN` > 64, or `Protocol_Feed()` called with a `NULL` parser; frame discarded |
| `PROTOCOL_TIMEOUT` | Inter-byte gap too long; partial frame discarded |

### 10.3 Feeding bytes: `Protocol_Feed()`

```c
ProtocolResult Protocol_Feed(ProtocolParser *parser, uint8_t byte,
                             uint32_t now_ms, ProtocolFrame *frame_out);
```

Returns `PROTOCOL_INCOMPLETE` until a frame finishes, then
one of `PROTOCOL_FRAME_OK` / `PROTOCOL_SEQ_GAP` /
`PROTOCOL_BAD_CRC` / `PROTOCOL_BAD_LENGTH` /
`PROTOCOL_TIMEOUT`. On `FRAME_OK` or `SEQ_GAP` the frame is
written to `*frame_out`. `frame_out` may be `NULL` when the
caller does not need the frame; the result is the same.

`now_ms` is a `uint32_t` millisecond timestamp supplied by
the caller; unsigned subtraction handles the 32-bit wrap.

A `NULL` parser returns `PROTOCOL_BAD_LENGTH` and writes
nothing; it never dereferences a `NULL` parser.

### 10.4 Timeout

```c
/* Longest gap allowed between two bytes of one frame, ms. */
#define PROTOCOL_TIMEOUT_MS (50U)
```

```c
ProtocolResult Protocol_CheckTimeout(ProtocolParser *parser,
                                     uint32_t now_ms);
```

A partial frame times out when the gap between two of its
bytes is **strictly greater than** 50 ms; a gap of exactly
50 ms does not time out. Timeout applies only while a frame
is partly received (the parser is not in `WAIT_SOF` and at
least one byte has arrived).

Timeout is detectable two ways, and both discard the partial
frame and reset the parser to `WAIT_SOF`:

- `Protocol_CheckTimeout()` between bytes: returns
  `PROTOCOL_TIMEOUT` when a partial frame has waited longer
  than 50 ms, otherwise `PROTOCOL_INCOMPLETE`. A `NULL`
  parser returns `PROTOCOL_INCOMPLETE`.
- `Protocol_Feed()`, which checks the gap on each byte: a
  late byte discards the partial frame, returns
  `PROTOCOL_TIMEOUT`, and is itself ignored (it may be the
  middle of the old frame, not a new SOF); the caller feeds
  the next byte.

### 10.5 Sequence handling

The receiver expects the next `SEQ` to be
`(previous SEQ + 1) mod 256`. After a frame is delivered,
the expected sequence becomes `(delivered SEQ + 1)`,
wrapping from 255 to 0.

- If a valid frame (CRC passed) does not contain the
  expected sequence number, it is still delivered, but the
  result is `PROTOCOL_SEQ_GAP` instead of
  `PROTOCOL_FRAME_OK`, so the caller can log the lost
  frame(s).
- The first valid frame after `Protocol_Init()` never
  reports a gap: any `SEQ` is accepted as the starting
  point.

### 10.6 Other protocol functions

```c
void Protocol_Init(ProtocolParser *parser);

uint16_t Protocol_Crc16(const uint8_t *data, uint16_t len);
```

- `Protocol_Init()` resets the parser to `WAIT_SOF`. Call
  it once before the first byte. Passing `NULL` does
  nothing.
- `Protocol_Crc16()` computes CRC16-CCITT over
  `data[0..len-1]` with the parameters in Section 9.3. It is
  exposed so tests (and the sender, in a later tier) can
  compute the same CRC. If `data` is `NULL` it returns
  `PROTOCOL_CRC_INIT` (`0xFFFF`); that defensive behaviour
  is in the code but has no requirement covering it and no
  test targeting it.

## 11. Requirements traceability

| Section | Requirement |
|---|---|
| 3.2 (caller-owned state, no globals, no `malloc`, no recursion) | HLR-001, LLR-001, LLR-002 |
| 4.4 (fixed 0.02 s sample time, float32) | HLR-002, LLR-003, LLR-004 |
| 4.3 (range 0–1000 m) | HLR-003, LLR-005 |
| 5.1 (stale, strictly > 100 ms; recovery) | HLR-004, LLR-006, LLR-007 |
| 5.2 (stuck, 10 qualifying identical readings) | HLR-005, LLR-008, LLR-009 |
| 6 (INIT / ACTIVE / DEGRADED transitions) | HLR-006, LLR-010, LLR-011 |
| 6 (FAILSAFE after 5 consecutive invalid updates; latched) | HLR-007, LLR-012, LLR-013 |
| 7 (PID terms) | HLR-008, LLR-014 |
| 8 (integrator clamp, conditional integration) | HLR-009, LLR-015, LLR-016 |
| 7.3, 8 (output limits) | HLR-010, LLR-017 |
| 9 (frame format, CRC16-CCITT) | HLR-011, LLR-018 |
| 10 (parser, timeout, sequence, zero-length payload) | HLR-012, LLR-019, LLR-020, LLR-024 |
| 4.5, 9.4, 10.3, 10.4 (invalid pointer / buffer arguments) | HLR-013, LLR-021, LLR-022, LLR-023 |

Verification methods in `requirements.csv`: HLR-001–002 and
LLR-001–004 are Inspection; HLR-003–013 are Analysis; and
LLR-005–024 are Test (71 Unity tests). Full traceability,
including which test covers each Test-method LLR, is produced
by `tools/trace.py`.

## 12. Out of scope for this interface

- Hardware: no sensor, actuator, wiring, or electrical
  interface is specified (Section 1).
- Transport: no UART, SPI, radio, MAVLink, or ROS
  interface is specified; the protocol moves bytes in
  caller-supplied buffers only.
- Tuning: no gain values are prescribed here; gains and
  limits are caller configuration (`AltHoldConfig`), not
  part of the interface contract.
- Certification: AeroVerify is DO-178C-inspired and is not certification evidence.
