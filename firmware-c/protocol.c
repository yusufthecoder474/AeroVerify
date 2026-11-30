/* protocol.c
 *
 * Byte-wise parser for the frame in protocol.h, plus the
 * CRC16-CCITT and frame builder used by tests / senders.
 *
 * State machine (one byte per Protocol_Feed call):
 *
 *   WAIT_SOF -> READ_LEN -> READ_SEQ -> READ_TYPE
 *     -> READ_PAYLOAD (LEN bytes, skipped when LEN is 0)
 *     -> READ_CRC_HI -> READ_CRC_LO -> WAIT_SOF (frame done)
 *
 * Any bad length, bad CRC or timeout returns to WAIT_SOF.
 * A byte that is not SOF while in WAIT_SOF is ignored.
 *
 * CRC is updated as each covered byte arrives (LEN, SEQ, TYPE,
 * payload), so no second pass over the payload is needed.
 * The CRC bytes themselves are not fed into the CRC.
 */

#include "protocol.h"

/* ---- helpers ---- */

static void ResetToSof(ProtocolParser *parser)
{
    parser->state = PROTOCOL_WAIT_SOF;
    parser->payload_len = 0U;
    parser->payload_index = 0U;
    parser->crc_received = 0U;
    parser->crc_computed = PROTOCOL_CRC_INIT;
    parser->has_last_byte = false;
}

static bool IsTimedOut(const ProtocolParser *parser, uint32_t now_ms)
{
    bool timed_out = false;
    if (parser->has_last_byte) {
        if (parser->state != PROTOCOL_WAIT_SOF) {
            if ((now_ms - parser->last_byte_ms) > PROTOCOL_TIMEOUT_MS) {
                timed_out = true;
            }
        }
    }
    return timed_out;
}

/* One CRC step: feed a single byte into the running CRC. */
static uint16_t CrcStep(uint16_t crc, uint8_t byte)
{
    uint8_t i;
    crc ^= (uint16_t)((uint16_t)byte << 8);
    for (i = 0U; i < 8U; i++) {
        if ((crc & 0x8000U) != 0U) {
            crc = (uint16_t)((crc << 1) ^ PROTOCOL_CRC_POLY);
        } else {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* Deliver a finished frame: copy it out, check the sequence,
 * and set up the expected SEQ for the next frame. */
static ProtocolResult DeliverFrame(ProtocolParser *parser,
                                   ProtocolFrame *frame_out)
{
    ProtocolResult result = PROTOCOL_FRAME_OK;
    uint8_t i;

    if (!parser->has_expected_seq) {
        parser->has_expected_seq = true;
    } else if (parser->seq != parser->expected_seq) {
        result = PROTOCOL_SEQ_GAP;
    }
    parser->expected_seq = (uint8_t)(parser->seq + 1U);

    if (frame_out != NULL) {
        frame_out->seq = parser->seq;
        frame_out->type = parser->type;
        frame_out->payload_len = parser->payload_len;
        for (i = 0U; i < parser->payload_len; i++) {
            frame_out->payload[i] = parser->payload[i];
        }
    }
    ResetToSof(parser);
    return result;
}

/* ---- public API ---- */

void Protocol_Init(ProtocolParser *parser)
{
    if (parser == NULL) {
        return;
    }
    parser->state = PROTOCOL_WAIT_SOF;
    parser->payload_len = 0U;
    parser->payload_index = 0U;
    parser->seq = 0U;
    parser->type = 0U;
    parser->crc_received = 0U;
    parser->crc_computed = PROTOCOL_CRC_INIT;
    parser->expected_seq = 0U;
    parser->last_byte_ms = 0U;
    parser->has_expected_seq = false;
    parser->has_last_byte = false;
}

uint16_t Protocol_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = PROTOCOL_CRC_INIT;
    uint16_t i;
    if (data == NULL) {
        return crc;
    }
    for (i = 0U; i < len; i++) {
        crc = CrcStep(crc, data[i]);
    }
    return crc;
}

uint16_t Protocol_Build(uint8_t seq, uint8_t type,
                        const uint8_t *payload, uint8_t payload_len,
                        uint8_t *out_buf, uint16_t out_buf_len)
{
    uint16_t total_len;
    uint16_t crc;
    uint8_t i;
    uint8_t crc_data[PROTOCOL_MAX_PAYLOAD + 3U];

    if (out_buf == NULL) {
        return 0U;
    }
    if (payload_len > PROTOCOL_MAX_PAYLOAD) {
        return 0U;
    }
    /* Total: SOF + LEN + SEQ + TYPE + payload + CRC_HI + CRC_LO. */
    total_len = (uint16_t)(payload_len + 6U);
    if (out_buf_len < total_len) {
        return 0U;
    }
    if (payload_len > 0U) {
        if (payload == NULL) {
            return 0U;
        }
    }

    /* CRC input: LEN | SEQ | TYPE | PAYLOAD. */
    crc_data[0] = payload_len;
    crc_data[1] = seq;
    crc_data[2] = type;
    for (i = 0U; i < payload_len; i++) {
        crc_data[3U + i] = payload[i];
    }
    crc = Protocol_Crc16(crc_data, (uint16_t)(payload_len + 3U));

    out_buf[0] = (uint8_t)PROTOCOL_SOF;
    out_buf[1] = payload_len;
    out_buf[2] = seq;
    out_buf[3] = type;
    for (i = 0U; i < payload_len; i++) {
        out_buf[4U + i] = payload[i];
    }
    out_buf[4U + payload_len] = (uint8_t)(crc >> 8);
    out_buf[5U + payload_len] = (uint8_t)(crc & 0xFFU);
    return total_len;
}

ProtocolResult Protocol_Feed(ProtocolParser *parser, uint8_t byte,
                             uint32_t now_ms, ProtocolFrame *frame_out)
{
    ProtocolResult result = PROTOCOL_INCOMPLETE;

    if (parser == NULL) {
        return PROTOCOL_BAD_LENGTH;
    }

    /* Timeout first: a late byte discards the partial frame
     * and is itself ignored (it may be the middle of the old
     * frame, not a new SOF). The caller feeds the next byte. */
    if (IsTimedOut(parser, now_ms)) {
        ResetToSof(parser);
        return PROTOCOL_TIMEOUT;
    }
    parser->last_byte_ms = now_ms;
    parser->has_last_byte = true;

    switch (parser->state) {
    case PROTOCOL_WAIT_SOF:
        if (byte == PROTOCOL_SOF) {
            parser->state = PROTOCOL_READ_LEN;
            parser->crc_computed = PROTOCOL_CRC_INIT;
        }
        break;

    case PROTOCOL_READ_LEN:
        if (byte > PROTOCOL_MAX_PAYLOAD) {
            ResetToSof(parser);
            result = PROTOCOL_BAD_LENGTH;
        } else {
            parser->payload_len = byte;
            parser->payload_index = 0U;
            parser->crc_computed = CrcStep(parser->crc_computed, byte);
            parser->state = PROTOCOL_READ_SEQ;
        }
        break;

    case PROTOCOL_READ_SEQ:
        parser->seq = byte;
        parser->crc_computed = CrcStep(parser->crc_computed, byte);
        parser->state = PROTOCOL_READ_TYPE;
        break;

    case PROTOCOL_READ_TYPE:
        parser->type = byte;
        parser->crc_computed = CrcStep(parser->crc_computed, byte);
        if (parser->payload_len == 0U) {
            parser->state = PROTOCOL_READ_CRC_HI;
        } else {
            parser->state = PROTOCOL_READ_PAYLOAD;
        }
        break;

    case PROTOCOL_READ_PAYLOAD:
        parser->payload[parser->payload_index] = byte;
        parser->payload_index++;
        parser->crc_computed = CrcStep(parser->crc_computed, byte);
        if (parser->payload_index >= parser->payload_len) {
            parser->state = PROTOCOL_READ_CRC_HI;
        }
        break;

    case PROTOCOL_READ_CRC_HI:
        parser->crc_received = (uint16_t)((uint16_t)byte << 8);
        parser->state = PROTOCOL_READ_CRC_LO;
        break;

    case PROTOCOL_READ_CRC_LO:
        parser->crc_received |= byte;
        if (parser->crc_received != parser->crc_computed) {
            ResetToSof(parser);
            result = PROTOCOL_BAD_CRC;
        } else {
            result = DeliverFrame(parser, frame_out);
        }
        break;

    default:
        ResetToSof(parser);
        break;
    }

    return result;
}

ProtocolResult Protocol_CheckTimeout(ProtocolParser *parser,
                                     uint32_t now_ms)
{
    if (parser == NULL) {
        return PROTOCOL_INCOMPLETE;
    }
    if (IsTimedOut(parser, now_ms)) {
        ResetToSof(parser);
        return PROTOCOL_TIMEOUT;
    }
    return PROTOCOL_INCOMPLETE;
}
