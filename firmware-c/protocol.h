/* protocol.h
 *
 * Serial frame for AeroVerify (Tier 1, step 1).
 *
 * Frame layout, in byte order on the wire:
 *
 *   SOF | LEN | SEQ | TYPE | PAYLOAD (LEN bytes) | CRC_HI | CRC_LO
 *   0xA5| 1 B | 1 B | 1 B  | 0..64 B             | 1 B    | 1 B
 *
 *   SOF  : 0xA5, start-of-frame marker.
 *   LEN  : payload length in bytes, 0..PROTOCOL_MAX_PAYLOAD (64).
 *          LEN counts payload only, not the header or CRC.
 *   SEQ  : sequence number, 0..255, wraps. The receiver expects
 *          the next SEQ to be (previous SEQ + 1) mod 256.
 *   TYPE : frame type (see ProtocolType below).
 *   CRC  : CRC16-CCITT (poly 0x1021, init 0xFFFF, no reflection,
 *          no final xor), big-endian on the wire, computed over
 *          LEN | SEQ | TYPE | PAYLOAD. SOF and the CRC bytes
 *          themselves are NOT covered.
 *
 * Parser: byte-wise state machine. Feed one byte at a time with
 * Protocol_Feed(). It handles, and reports as distinct results:
 *   - bad CRC: frame discarded, parser returns to WAIT_SOF.
 *   - bad length: LEN > 64, frame discarded at once, no waiting
 *     for the rest of the bytes.
 *   - timeout: no byte for more than PROTOCOL_TIMEOUT_MS while a
 *     frame is partly received; the partial frame is discarded.
 *     Use Protocol_CheckTimeout() between bytes, or rely on
 *     Protocol_Feed(), which also checks the gap on each byte.
 *   - sequence gap: SEQ is not the expected next value. The
 *     frame itself is still valid (CRC passed) and is delivered,
 *     but the result is PROTOCOL_SEQ_GAP instead of
 *     PROTOCOL_FRAME_OK, so the caller can log the lost frame(s).
 *     The first frame after Protocol_Init() never reports a gap:
 *     any SEQ is accepted as the starting point.
 *
 * Rules kept here, as in altitude_hold.h: no globals, no malloc,
 * no recursion, fixed-size buffers, float not used at all.
 * Timestamps are uint32_t milliseconds; unsigned subtraction
 * handles the 32-bit wrap.
 */

#ifndef AEROVERIFY_PROTOCOL_H
#define AEROVERIFY_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTOCOL_SOF (0xA5U)
#define PROTOCOL_MAX_PAYLOAD (64U)

/* Longest gap allowed between two bytes of one frame, ms. */
#define PROTOCOL_TIMEOUT_MS (50U)

/* CRC16-CCITT parameters, for reference in tests. */
#define PROTOCOL_CRC_POLY (0x1021U)
#define PROTOCOL_CRC_INIT (0xFFFFU)

typedef enum ProtocolType {
    PROTOCOL_TYPE_ALTITUDE_CMD = 0x01U, /* setpoint / command */
    PROTOCOL_TYPE_TELEMETRY = 0x02U,    /* altitude + mode report */
    PROTOCOL_TYPE_ACK = 0x03U           /* acknowledgement */
} ProtocolType;

typedef enum ProtocolResult {
    PROTOCOL_INCOMPLETE = 0, /* byte accepted, frame not finished */
    PROTOCOL_FRAME_OK = 1,   /* complete frame, CRC ok, SEQ as expected */
    PROTOCOL_SEQ_GAP = 2,    /* complete frame, CRC ok, SEQ skipped */
    PROTOCOL_BAD_CRC = 3,    /* CRC mismatch; frame discarded */
    PROTOCOL_BAD_LENGTH = 4, /* LEN > 64; frame discarded */
    PROTOCOL_TIMEOUT = 5     /* gap between bytes too long; partial discarded */
} ProtocolResult;

typedef enum ProtocolState {
    PROTOCOL_WAIT_SOF = 0,
    PROTOCOL_READ_LEN = 1,
    PROTOCOL_READ_SEQ = 2,
    PROTOCOL_READ_TYPE = 3,
    PROTOCOL_READ_PAYLOAD = 4,
    PROTOCOL_READ_CRC_HI = 5,
    PROTOCOL_READ_CRC_LO = 6
} ProtocolState;

/* One received frame. The payload is copied here; the caller
 * owns the struct. */
typedef struct ProtocolFrame {
    uint8_t seq;
    uint8_t type;
    uint8_t payload_len;
    uint8_t payload[PROTOCOL_MAX_PAYLOAD];
} ProtocolFrame;

/* All parser state. The caller owns this struct; nothing is
 * stored in a global. */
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

/* Reset the parser to WAIT_SOF. Call once before the first byte. */
void Protocol_Init(ProtocolParser *parser);

/* CRC16-CCITT over data[0..len-1]. Exposed so tests (and the
 * sender, in a later tier) can compute the same CRC. */
uint16_t Protocol_Crc16(const uint8_t *data, uint16_t len);

/* Build a frame into out_buf. Returns the total frame length
 * in bytes (header + payload + CRC), or 0 if out_buf is NULL,
 * out_buf_len is too small, payload_len > 64, or payload is
 * NULL while payload_len is nonzero. A NULL payload is
 * accepted when payload_len is zero. When validation fails
 * and 0 is returned, out_buf is not modified. The frame is
 * exactly the layout documented above. */
uint16_t Protocol_Build(uint8_t seq, uint8_t type,
                        const uint8_t *payload, uint8_t payload_len,
                        uint8_t *out_buf, uint16_t out_buf_len);

/* Feed one byte, stamped with now_ms.
 * Returns PROTOCOL_INCOMPLETE until a frame finishes, then one
 * of PROTOCOL_FRAME_OK / PROTOCOL_SEQ_GAP / PROTOCOL_BAD_CRC /
 * PROTOCOL_BAD_LENGTH / PROTOCOL_TIMEOUT. On FRAME_OK or SEQ_GAP
 * the frame is written to *frame_out (NULL is allowed only when
 * the caller does not need the frame; the result is the same).
 * On any error result the partial frame is discarded and the
 * parser is back in WAIT_SOF. A NULL parser returns
 * PROTOCOL_BAD_LENGTH and writes nothing. */
ProtocolResult Protocol_Feed(ProtocolParser *parser, uint8_t byte,
                             uint32_t now_ms, ProtocolFrame *frame_out);

/* Timeout check between bytes. Returns PROTOCOL_TIMEOUT and
 * resets to WAIT_SOF when a partial frame has waited longer
 * than PROTOCOL_TIMEOUT_MS; otherwise PROTOCOL_INCOMPLETE.
 * A NULL parser returns PROTOCOL_INCOMPLETE. */
ProtocolResult Protocol_CheckTimeout(ProtocolParser *parser,
                                     uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* AEROVERIFY_PROTOCOL_H */
