/**
 * test_protocol.c - runs the STM32 protocol.c on the PC.
 *
 * Build and run (from the repo root):
 *   gcc -Wall -Wextra -Ifirmware/hil_controller/Core/Inc \
 *       tests/test_protocol.c firmware/hil_controller/Core/Src/protocol.c -o /tmp/test_protocol
 *   /tmp/test_protocol
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "protocol.h"

static int failures = 0;

static void check(const char *name, int ok)
{
    printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok)
        failures++;
}

/* Build a state frame by hand, the way the PC (hil.py) does it */
static void make_state_frame(uint8_t seq, int16_t theta, int16_t omega, uint8_t f[8])
{
    f[0] = 0xAA; f[1] = 0x55; f[2] = seq;
    f[3] = (uint8_t)theta; f[4] = (uint8_t)((uint16_t)theta >> 8);
    f[5] = (uint8_t)omega; f[6] = (uint8_t)((uint16_t)omega >> 8);
    f[7] = proto_crc8(&f[2], 5);
}

/* Feed n bytes, return how many complete frames came out (last one in *out) */
static int feed_all(proto_parser_t *p, const uint8_t *bytes, int n, proto_state_t *out)
{
    int frames = 0;
    for (int i = 0; i < n; i++)
        frames += proto_parser_feed(p, bytes[i], out);
    return frames;
}

int main(void)
{
    proto_parser_t p;
    proto_state_t s;
    uint8_t f[8];

    /* CRC-8 with poly 0x07, init 0: the standard check value for "123456789" is 0xF4 */
    check("crc8(\"123456789\") == 0xF4", proto_crc8((const uint8_t *)"123456789", 9) == 0xF4);

    /* a normal frame: theta = 0.0134 rad (134 counts), omega = -0.25 rad/s (-250 counts) */
    proto_parser_init(&p);
    make_state_frame(7, 134, -250, f);
    check("valid frame is accepted", feed_all(&p, f, 8, &s) == 1);
    check("seq decoded", s.seq == 7);
    check("theta decoded", fabsf(s.theta - 0.0134f) < 1e-6f);
    check("omega decoded", fabsf(s.omega + 0.25f) < 1e-6f);

    /* garbage before the frame must be skipped */
    uint8_t stream[20] = {0x12, 0xAA, 0x00, 0x55, 0xAA, 0xAA};
    make_state_frame(8, 1, 2, f);
    memcpy(&stream[6], f, 8);
    proto_parser_init(&p);
    check("garbage + 0xAA 0xAA before frame", feed_all(&p, stream, 14, &s) == 1 && s.seq == 8);

    /* one flipped bit must be caught by the CRC */
    make_state_frame(9, 1000, 2000, f);
    f[4] ^= 0x04;
    proto_parser_init(&p);
    check("flipped bit is rejected", feed_all(&p, f, 8, &s) == 0 && p.crc_errors == 1);

    /* after a bad frame, the next good one still works */
    make_state_frame(10, 5, 6, f);
    check("good frame after bad one", feed_all(&p, f, 8, &s) == 1 && s.seq == 10);

    /* command frame: u = 1.2345 m/s^2 -> 1235 counts (rounded), little-endian */
    uint8_t c[PROTO_COMMAND_LEN];
    proto_build_command(42, 1.2345f, c);
    int16_t raw = (int16_t)(c[4] | (c[5] << 8));
    check("command frame header + seq", c[0] == 0xAA && c[1] == 0x55 && c[2] == 42);
    check("command u rounded to 1235", raw == 1235 && c[3] == 0);
    check("command crc", c[6] == proto_crc8(&c[2], 4));

    proto_build_command(0, -0.0006f, c);
    raw = (int16_t)(c[4] | (c[5] << 8));
    check("negative u rounds away from 0 (-0.6 -> -1)", raw == -1);

    /* too big for int16: clipped, status bit set */
    proto_build_command(0, 100.0f, c);
    raw = (int16_t)(c[4] | (c[5] << 8));
    check("u = 100 clipped to 32767 + status bit", raw == 32767 && (c[3] & PROTO_STATUS_U_CLIPPED));
    proto_build_command(0, -100.0f, c);
    raw = (int16_t)(c[4] | (c[5] << 8));
    check("u = -100 clipped to -32768 + status bit", raw == -32768 && (c[3] & PROTO_STATUS_U_CLIPPED));

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED",
           failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}
