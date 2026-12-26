/**
 * protocol.c - frames and CRC for the PC <-> STM32 link. See protocol.h.
 */
#include "protocol.h"

uint8_t proto_crc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = 0x00;
    for (uint32_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++)
        {
            /* shift left; if a 1 falls out at the top, XOR the polynomial */
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

void proto_parser_init(proto_parser_t *p)
{
    p->pos = 0;
    p->crc_errors = 0;
}

static int16_t read_i16(const uint8_t *b)
{
    return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

int proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_state_t *out)
{
    /* Step 1 and 2: wait for the two sync bytes 0xAA 0x55 */
    if (p->pos == 0)
    {
        if (byte == PROTO_SYNC1)
            p->buf[p->pos++] = byte;
        return 0;
    }
    if (p->pos == 1)
    {
        if (byte == PROTO_SYNC2)
            p->buf[p->pos++] = byte;
        else if (byte == PROTO_SYNC1)
            p->pos = 1;               /* 0xAA 0xAA 0x55: the 2nd 0xAA may be the start */
        else
            p->pos = 0;
        return 0;
    }

    /* Step 3: collect the rest of the frame */
    p->buf[p->pos++] = byte;
    if (p->pos < PROTO_STATE_LEN)
        return 0;

    /* Step 4: full frame - check the CRC (over everything after the sync bytes) */
    p->pos = 0;
    if (proto_crc8(&p->buf[2], PROTO_STATE_LEN - 3u) != p->buf[PROTO_STATE_LEN - 1u])
    {
        p->crc_errors++;
        return 0;
    }

    out->seq   = p->buf[2];
    out->theta = (float)read_i16(&p->buf[3]) / PROTO_THETA_SCALE;
    out->omega = (float)read_i16(&p->buf[5]) / PROTO_OMEGA_SCALE;
    return 1;
}

void proto_build_command(uint8_t seq, float u, uint8_t out[PROTO_COMMAND_LEN])
{
    uint8_t status = 0;
    float counts = u * PROTO_U_SCALE;

    /* clip to the int16 range instead of overflowing */
    if (counts > 32767.0f)  { counts = 32767.0f;  status |= PROTO_STATUS_U_CLIPPED; }
    if (counts < -32768.0f) { counts = -32768.0f; status |= PROTO_STATUS_U_CLIPPED; }

    /* round to the nearest integer (a plain cast would always round toward 0) */
    int16_t raw = (int16_t)(counts >= 0.0f ? counts + 0.5f : counts - 0.5f);

    out[0] = PROTO_SYNC1;
    out[1] = PROTO_SYNC2;
    out[2] = seq;
    out[3] = status;
    out[4] = (uint8_t)((uint16_t)raw & 0xFFu);
    out[5] = (uint8_t)((uint16_t)raw >> 8);
    out[6] = proto_crc8(&out[2], PROTO_COMMAND_LEN - 3u);
}
