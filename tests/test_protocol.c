/* test_protocol.c
 *
 * Unity tests for the serial protocol in firmware-c/protocol.c,
 * traced to requirements.csv.
 *
 * Every test function has a REQ comment in the exact form
 * "REQ: LLR-xxx" immediately above it. Helpers and the run
 * function below are not tests and carry no REQ tag.
 *
 * Rules kept here:
 *   - Every test creates its own local ProtocolParser and
 *     local fixed-size buffers. No shared global state.
 *   - Frame bytes are fed 10 ms apart unless a test is
 *     deliberately checking a gap, so no test accidentally
 *     trips the 50 ms timeout rule.
 */

#include "unity.h"

#include "protocol.h"

#include <stdint.h>

/* ---- helpers (not tests) ---- */

/* Feed every byte in `bytes`, 10 ms apart starting at
 * `first_ts_ms`. Returns the result of the last byte fed. */
static ProtocolResult FeedBytes(ProtocolParser *parser,
                                const uint8_t *bytes, uint16_t len,
                                uint32_t first_ts_ms,
                                ProtocolFrame *frame_out)
{
    ProtocolResult result = PROTOCOL_INCOMPLETE;
    uint16_t i;
    for (i = 0; i < len; i++) {
        result = Protocol_Feed(parser, bytes[i],
                               first_ts_ms + (uint32_t)(i * 10), frame_out);
    }
    return result;
}

/* Build a frame into `buf` and feed the whole frame, 10 ms
 * apart starting at `first_ts_ms`. Returns the result of the
 * last byte fed, and the built length in *built_len_out. */
static ProtocolResult BuildAndFeed(ProtocolParser *parser,
                                   uint8_t seq, uint8_t type,
                                   const uint8_t *payload,
                                   uint8_t payload_len,
                                   uint8_t *buf, uint16_t buf_len,
                                   uint32_t first_ts_ms,
                                   uint16_t *built_len_out,
                                   ProtocolFrame *frame_out)
{
    uint16_t built_len = Protocol_Build(seq, type, payload, payload_len,
                                        buf, buf_len);
    *built_len_out = built_len;
    if (built_len == 0U) {
        return PROTOCOL_BAD_LENGTH;
    }
    return FeedBytes(parser, buf, built_len, first_ts_ms, frame_out);
}

static void FillPayload(uint8_t *buf, uint8_t len, uint8_t first_value)
{
    uint8_t i;
    for (i = 0; i < len; i++) {
        buf[i] = (uint8_t)(first_value + i);
    }
}

/* ---- LLR-018: frame construction and CRC ---- */

/* REQ: LLR-018 */
void test_frame_sof_is_0xa5(void)
{
    uint8_t buf[16];
    uint8_t payload[2] = {0xAAU, 0xBBU};
    uint16_t len = Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                                  payload, 2U, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(8U, len);
    TEST_ASSERT_EQUAL_UINT8(0xA5U, buf[0]);
}

/* REQ: LLR-018 */
void test_frame_len_is_payload_length_only(void)
{
    uint8_t buf[16];
    uint8_t payload[3] = {0x10U, 0x20U, 0x30U};
    uint16_t len = Protocol_Build(5U, PROTOCOL_TYPE_ALTITUDE_CMD,
                                  payload, 3U, buf, sizeof(buf));
    /* Total 9 = 3 payload + 6 overhead; LEN itself is 3. */
    TEST_ASSERT_EQUAL_UINT16(9U, len);
    TEST_ASSERT_EQUAL_UINT8(3U, buf[1]);
}

/* REQ: LLR-018 */
void test_frame_field_ordering(void)
{
    uint8_t buf[16];
    uint8_t payload[2] = {0xAAU, 0xBBU};
    uint16_t crc;
    uint8_t crc_data[5] = {2U, 5U, 1U, 0xAAU, 0xBBU};
    uint16_t len;

    len = Protocol_Build(5U, 1U, payload, 2U, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(8U, len);
    TEST_ASSERT_EQUAL_UINT8(0xA5U, buf[0]); /* SOF */
    TEST_ASSERT_EQUAL_UINT8(2U, buf[1]);    /* LEN */
    TEST_ASSERT_EQUAL_UINT8(5U, buf[2]);    /* SEQ */
    TEST_ASSERT_EQUAL_UINT8(1U, buf[3]);    /* TYPE */
    TEST_ASSERT_EQUAL_UINT8(0xAAU, buf[4]); /* PAYLOAD[0] */
    TEST_ASSERT_EQUAL_UINT8(0xBBU, buf[5]); /* PAYLOAD[1] */
    crc = Protocol_Crc16(crc_data, 5U);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(crc >> 8), buf[6]); /* CRC_HI */
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(crc & 0xFFU), buf[7]); /* CRC_LO */
}

/* REQ: LLR-018 */
void test_frame_maximum_payload_64(void)
{
    uint8_t buf[80];
    uint8_t payload[64];
    uint8_t too_long[65];
    uint16_t len;

    FillPayload(payload, 64U, 0U);
    len = Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                         payload, 64U, buf, sizeof(buf));
    /* 64 payload + 6 overhead = 70. */
    TEST_ASSERT_EQUAL_UINT16(70U, len);
    TEST_ASSERT_EQUAL_UINT8(64U, buf[1]);
    FillPayload(too_long, 65U, 0U);
    len = Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                         too_long, 65U, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(0U, len);
}

/* REQ: LLR-018 */
void test_crc_known_vector_123456789(void)
{
    /* CRC-16/CCITT-FALSE check value for ASCII "123456789":
     * poly 0x1021, init 0xFFFF, no reflection, no final XOR
     * gives 0x29B1. Any change to those parameters changes it. */
    static const uint8_t check_data[9] = {'1', '2', '3', '4', '5',
                                          '6', '7', '8', '9'};
    TEST_ASSERT_EQUAL_UINT16(0x29B1U, Protocol_Crc16(check_data, 9U));
}

/* REQ: LLR-018 */
void test_crc_coverage_excludes_sof_and_crc_bytes(void)
{
    uint8_t buf[16];
    uint8_t payload[3] = {0x10U, 0x20U, 0x30U};
    /* Covered bytes: LEN | SEQ | TYPE | PAYLOAD. */
    uint8_t covered[6] = {3U, 7U, 2U, 0x10U, 0x20U, 0x30U};
    /* Same bytes with SOF prepended: a different CRC, so SOF
     * is not covered. */
    uint8_t with_sof[7] = {0xA5U, 3U, 7U, 2U, 0x10U, 0x20U, 0x30U};
    uint16_t expected_crc;
    uint16_t frame_crc;
    uint16_t len;

    len = Protocol_Build(7U, 2U, payload, 3U, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(9U, len);
    expected_crc = Protocol_Crc16(covered, 6U);
    frame_crc = (uint16_t)(((uint16_t)buf[7] << 8) | buf[8]);
    TEST_ASSERT_EQUAL_UINT16(expected_crc, frame_crc);
    TEST_ASSERT_TRUE(Protocol_Crc16(with_sof, 7U) != expected_crc);
}

/* REQ: LLR-018 */
void test_crc_transmitted_high_byte_first(void)
{
    uint8_t buf[16];
    uint8_t payload[3] = {0x10U, 0x20U, 0x30U};
    uint8_t covered[6] = {3U, 7U, 2U, 0x10U, 0x20U, 0x30U};
    uint16_t expected_crc;
    uint16_t len;

    len = Protocol_Build(7U, 2U, payload, 3U, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(9U, len);
    expected_crc = Protocol_Crc16(covered, 6U);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(expected_crc >> 8), buf[7]);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(expected_crc & 0xFFU), buf[8]);
}

/* ---- LLR-019: parser robustness ---- */

/* REQ: LLR-019 */
void test_parser_valid_frame(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[3] = {0x10U, 0x20U, 0x30U};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    result = BuildAndFeed(&parser, 1U, PROTOCOL_TYPE_TELEMETRY,
                          payload, 3U, buf, sizeof(buf), 0U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_UINT16(9U, built_len);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    TEST_ASSERT_EQUAL_UINT8(1U, frame.seq);
    TEST_ASSERT_EQUAL_UINT8(PROTOCOL_TYPE_TELEMETRY, frame.type);
    TEST_ASSERT_EQUAL_UINT8(3U, frame.payload_len);
    TEST_ASSERT_EQUAL_UINT8(0x10U, frame.payload[0]);
    TEST_ASSERT_EQUAL_UINT8(0x20U, frame.payload[1]);
    TEST_ASSERT_EQUAL_UINT8(0x30U, frame.payload[2]);
}

/* REQ: LLR-019 */
void test_parser_bad_crc(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[3] = {0x10U, 0x20U, 0x30U};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    built_len = Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                               payload, 3U, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(9U, built_len);
    /* Corrupt the low CRC byte. */
    buf[8] ^= 0xFFU;
    result = FeedBytes(&parser, buf, built_len, 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_BAD_CRC, result);
    /* Parser has recovered to WAIT_SOF: a valid frame now works. */
    result = BuildAndFeed(&parser, 2U, PROTOCOL_TYPE_TELEMETRY,
                          payload, 3U, buf, sizeof(buf), 200U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
}

/* REQ: LLR-019 */
void test_parser_bad_length_greater_than_64(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t bad_frame[2] = {0xA5U, 65U};
    ProtocolResult result;

    Protocol_Init(&parser);
    result = FeedBytes(&parser, bad_frame, 2U, 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_BAD_LENGTH, result);
    /* Parser has recovered: a valid frame now works. */
    {
        uint8_t buf[16];
        uint8_t payload[1] = {0x55U};
        uint16_t built_len = 0U;
        result = BuildAndFeed(&parser, 1U, PROTOCOL_TYPE_ACK,
                              payload, 1U, buf, sizeof(buf), 100U,
                              &built_len, &frame);
        TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    }
}

/* REQ: LLR-019 */
void test_parser_exactly_50_ms_gap_is_not_timeout(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[2] = {0xAAU, 0xBBU};
    uint16_t built_len;
    ProtocolResult result;
    uint16_t i;

    Protocol_Init(&parser);
    built_len = Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                               payload, 2U, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(8U, built_len);
    /* SOF at 0 ms, every later byte at exactly 50 ms: the gap
     * is exactly 50 ms, and only > 50 ms times out. */
    result = Protocol_Feed(&parser, buf[0], 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
    for (i = 1; i < built_len; i++) {
        result = Protocol_Feed(&parser, buf[i], 50U, &frame);
    }
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
}

/* REQ: LLR-019 */
void test_parser_gap_greater_than_50_ms_via_feed(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[2] = {0xAAU, 0xBBU};
    ProtocolResult result;

    Protocol_Init(&parser);
    TEST_ASSERT_EQUAL_UINT16(8U, Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                                                payload, 2U, buf,
                                                sizeof(buf)));
    result = Protocol_Feed(&parser, buf[0], 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
    /* Next byte 51 ms later: Feed reports the timeout. */
    result = Protocol_Feed(&parser, buf[1], 51U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_TIMEOUT, result);
}

/* REQ: LLR-019 */
void test_parser_gap_greater_than_50_ms_via_check_timeout(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    ProtocolResult result;

    Protocol_Init(&parser);
    result = Protocol_Feed(&parser, 0xA5U, 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
    /* At exactly 50 ms there is no timeout yet. */
    result = Protocol_CheckTimeout(&parser, 50U);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
    /* At 51 ms there is. */
    result = Protocol_CheckTimeout(&parser, 51U);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_TIMEOUT, result);
}

/* REQ: LLR-019 */
void test_parser_partial_discarded_after_check_timeout(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[2] = {0xAAU, 0xBBU};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    result = Protocol_Feed(&parser, 0xA5U, 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
    result = Protocol_Feed(&parser, 2U, 10U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
    result = Protocol_CheckTimeout(&parser, 100U);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_TIMEOUT, result);
    /* The partial frame is gone: a whole valid frame now parses. */
    result = BuildAndFeed(&parser, 1U, PROTOCOL_TYPE_TELEMETRY,
                          payload, 2U, buf, sizeof(buf), 200U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    TEST_ASSERT_EQUAL_UINT8(1U, frame.seq);
}

/* REQ: LLR-019 */
void test_parser_partial_discarded_after_feed_timeout(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[2] = {0xAAU, 0xBBU};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    result = Protocol_Feed(&parser, 0xA5U, 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
    result = Protocol_Feed(&parser, 2U, 10U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
    /* A late byte triggers the timeout in Feed itself. */
    result = Protocol_Feed(&parser, 1U, 100U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_TIMEOUT, result);
    /* The partial frame is gone: a whole valid frame now parses. */
    result = BuildAndFeed(&parser, 1U, PROTOCOL_TYPE_TELEMETRY,
                          payload, 2U, buf, sizeof(buf), 200U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    TEST_ASSERT_EQUAL_UINT8(1U, frame.seq);
}

/* ---- LLR-020: sequence handling ---- */

/* REQ: LLR-020 */
void test_sequence_first_frame_has_no_gap(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[1] = {0x55U};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    /* Any first sequence number is accepted as the start. */
    result = BuildAndFeed(&parser, 42U, PROTOCOL_TYPE_ACK,
                          payload, 1U, buf, sizeof(buf), 0U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    TEST_ASSERT_EQUAL_UINT8(42U, frame.seq);
}

/* REQ: LLR-020 */
void test_sequence_correct_next_returns_frame_ok(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[1] = {0x55U};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    result = BuildAndFeed(&parser, 10U, PROTOCOL_TYPE_ACK,
                          payload, 1U, buf, sizeof(buf), 0U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    result = BuildAndFeed(&parser, 11U, PROTOCOL_TYPE_ACK,
                          payload, 1U, buf, sizeof(buf), 100U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    TEST_ASSERT_EQUAL_UINT8(11U, frame.seq);
}

/* REQ: LLR-020 */
void test_sequence_missing_returns_seq_gap(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[1] = {0x55U};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    result = BuildAndFeed(&parser, 10U, PROTOCOL_TYPE_ACK,
                          payload, 1U, buf, sizeof(buf), 0U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    /* Skip 11: frame 12 is a gap. */
    result = BuildAndFeed(&parser, 12U, PROTOCOL_TYPE_ACK,
                          payload, 1U, buf, sizeof(buf), 100U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_SEQ_GAP, result);
}

/* REQ: LLR-020 */
void test_sequence_gap_frame_is_still_delivered(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[3] = {0x10U, 0x20U, 0x30U};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    result = BuildAndFeed(&parser, 10U, PROTOCOL_TYPE_TELEMETRY,
                          payload, 3U, buf, sizeof(buf), 0U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    /* Skip 11: frame 12 arrives with a gap, but its payload,
     * sequence and type are all delivered intact. */
    result = BuildAndFeed(&parser, 12U, PROTOCOL_TYPE_TELEMETRY,
                          payload, 3U, buf, sizeof(buf), 100U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_SEQ_GAP, result);
    TEST_ASSERT_EQUAL_UINT8(12U, frame.seq);
    TEST_ASSERT_EQUAL_UINT8(PROTOCOL_TYPE_TELEMETRY, frame.type);
    TEST_ASSERT_EQUAL_UINT8(3U, frame.payload_len);
    TEST_ASSERT_EQUAL_UINT8(0x10U, frame.payload[0]);
    TEST_ASSERT_EQUAL_UINT8(0x20U, frame.payload[1]);
    TEST_ASSERT_EQUAL_UINT8(0x30U, frame.payload[2]);
    /* And the next expected sequence is now 13, not 12. */
    result = BuildAndFeed(&parser, 13U, PROTOCOL_TYPE_TELEMETRY,
                          payload, 3U, buf, sizeof(buf), 200U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
}

/* REQ: LLR-020 */
void test_sequence_wraparound_255_to_0(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t payload[1] = {0x55U};
    uint16_t built_len = 0U;
    ProtocolResult result;

    Protocol_Init(&parser);
    result = BuildAndFeed(&parser, 255U, PROTOCOL_TYPE_ACK,
                          payload, 1U, buf, sizeof(buf), 0U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    TEST_ASSERT_EQUAL_UINT8(255U, frame.seq);
    /* Expected sequence wraps from 255 to 0. */
    result = BuildAndFeed(&parser, 0U, PROTOCOL_TYPE_ACK,
                          payload, 1U, buf, sizeof(buf), 100U,
                          &built_len, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    TEST_ASSERT_EQUAL_UINT8(0U, frame.seq);
}

/* ---- LLR-022: Protocol_Build argument validation ---- */

/* REQ: LLR-022 */
void test_protocol_build_null_output_returns_zero(void)
{
    uint8_t payload[2] = {0xAAU, 0xBBU};
    uint16_t len;

    len = Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                         payload, 2U, NULL, 16U);
    TEST_ASSERT_EQUAL_UINT16(0U, len);
}

/* REQ: LLR-022 */
void test_protocol_build_insufficient_buffer_returns_zero(void)
{
    uint8_t arena[24];
    uint8_t payload[3] = {0x10U, 0x20U, 0x30U};
    uint8_t *out_buf = &arena[8];
    uint16_t len;
    int i;

    /* Sentinel bytes fill the whole arena, so the 5-byte
     * output window is surrounded by guards on both sides.
     * The frame needs 9 bytes (3 payload + 6 overhead),
     * so a 5-byte capacity must fail without writing
     * anywhere, inside or outside the window. */
    for (i = 0; i < 24; i++) {
        arena[i] = 0xA5U;
    }
    len = Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                         payload, 3U, out_buf, 5U);
    TEST_ASSERT_EQUAL_UINT16(0U, len);
    for (i = 0; i < 24; i++) {
        TEST_ASSERT_EQUAL_UINT8(0xA5U, arena[i]);
    }
}

/* REQ: LLR-022 */
void test_protocol_build_null_payload_returns_zero(void)
{
    uint8_t buf[16];
    uint16_t len;
    int i;

    for (i = 0; i < 16; i++) {
        buf[i] = 0x5AU;
    }
    len = Protocol_Build(1U, PROTOCOL_TYPE_TELEMETRY,
                         NULL, 2U, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(0U, len);
    for (i = 0; i < 16; i++) {
        TEST_ASSERT_EQUAL_UINT8(0x5AU, buf[i]);
    }
}

/* ---- LLR-023: NULL parser arguments ---- */

/* REQ: LLR-023 */
void test_protocol_feed_null_parser_returns_bad_length(void)
{
    ProtocolFrame frame;
    ProtocolResult result;

    result = Protocol_Feed(NULL, 0xA5U, 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_BAD_LENGTH, result);
}

/* REQ: LLR-023 */
void test_protocol_check_timeout_null_parser_returns_incomplete(void)
{
    ProtocolResult result;

    result = Protocol_CheckTimeout(NULL, 100U);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_INCOMPLETE, result);
}

/* ---- LLR-024: zero-length payload ---- */

/* REQ: LLR-024 */
void test_protocol_zero_payload_frame_is_accepted_and_delivered(void)
{
    ProtocolParser parser;
    ProtocolFrame frame;
    uint8_t buf[16];
    uint8_t crc_data[3] = {0U, 7U, PROTOCOL_TYPE_TELEMETRY};
    uint16_t crc;
    uint16_t len;
    ProtocolResult result;

    /* A NULL payload is accepted when payload_len is zero.
     * Total frame length is 6 bytes: SOF + LEN + SEQ +
     * TYPE + CRC_HI + CRC_LO. */
    len = Protocol_Build(7U, PROTOCOL_TYPE_TELEMETRY, NULL, 0U,
                         buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT16(6U, len);
    TEST_ASSERT_EQUAL_UINT8(0xA5U, buf[0]); /* SOF */
    TEST_ASSERT_EQUAL_UINT8(0U, buf[1]);    /* LEN */
    TEST_ASSERT_EQUAL_UINT8(7U, buf[2]);    /* SEQ */
    TEST_ASSERT_EQUAL_UINT8(PROTOCOL_TYPE_TELEMETRY, buf[3]); /* TYPE */
    /* CRC covers LEN | SEQ | TYPE only, high byte first. */
    crc = Protocol_Crc16(crc_data, 3U);
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(crc >> 8), buf[4]); /* CRC_HI */
    TEST_ASSERT_EQUAL_UINT8((uint8_t)(crc & 0xFFU), buf[5]); /* CRC_LO */

    Protocol_Init(&parser);
    result = FeedBytes(&parser, buf, len, 0U, &frame);
    TEST_ASSERT_EQUAL_INT(PROTOCOL_FRAME_OK, result);
    TEST_ASSERT_EQUAL_UINT8(7U, frame.seq);
    TEST_ASSERT_EQUAL_UINT8(PROTOCOL_TYPE_TELEMETRY, frame.type);
    TEST_ASSERT_EQUAL_UINT8(0U, frame.payload_len);
}

/* ---- run function (not a test) ---- */

void test_protocol_run_tests(void)
{
    RUN_TEST(test_frame_sof_is_0xa5);
    RUN_TEST(test_frame_len_is_payload_length_only);
    RUN_TEST(test_frame_field_ordering);
    RUN_TEST(test_frame_maximum_payload_64);
    RUN_TEST(test_crc_known_vector_123456789);
    RUN_TEST(test_crc_coverage_excludes_sof_and_crc_bytes);
    RUN_TEST(test_crc_transmitted_high_byte_first);
    RUN_TEST(test_parser_valid_frame);
    RUN_TEST(test_parser_bad_crc);
    RUN_TEST(test_parser_bad_length_greater_than_64);
    RUN_TEST(test_parser_exactly_50_ms_gap_is_not_timeout);
    RUN_TEST(test_parser_gap_greater_than_50_ms_via_feed);
    RUN_TEST(test_parser_gap_greater_than_50_ms_via_check_timeout);
    RUN_TEST(test_parser_partial_discarded_after_check_timeout);
    RUN_TEST(test_parser_partial_discarded_after_feed_timeout);
    RUN_TEST(test_sequence_first_frame_has_no_gap);
    RUN_TEST(test_sequence_correct_next_returns_frame_ok);
    RUN_TEST(test_sequence_missing_returns_seq_gap);
    RUN_TEST(test_sequence_gap_frame_is_still_delivered);
    RUN_TEST(test_sequence_wraparound_255_to_0);
    RUN_TEST(test_protocol_build_null_output_returns_zero);
    RUN_TEST(test_protocol_build_insufficient_buffer_returns_zero);
    RUN_TEST(test_protocol_build_null_payload_returns_zero);
    RUN_TEST(test_protocol_feed_null_parser_returns_bad_length);
    RUN_TEST(test_protocol_check_timeout_null_parser_returns_incomplete);
    RUN_TEST(test_protocol_zero_payload_frame_is_accepted_and_delivered);
}
