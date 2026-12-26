/**
 * protocol.h - binary UART protocol between the PC (physics) and the STM32 (PID).
 *
 * No HAL in here: the same code is tested on the PC (tests/test_protocol.c).
 *
 * PC -> STM32, "state frame", 8 bytes:
 *   [0xAA][0x55][seq][theta_lo][theta_hi][omega_lo][omega_hi][crc]
 *
 * STM32 -> PC, "command frame", 7 bytes:
 *   [0xAA][0x55][seq][status][u_lo][u_hi][crc]
 *
 *   seq    : counter 0..255, the STM32 echoes it back (detects lost frames)
 *   theta  : int16, unit 0.1 mrad   (rad   * 10000)  range +-3.27 rad
 *   omega  : int16, unit 1 mrad/s   (rad/s * 1000)   range +-32.7 rad/s
 *   u      : int16, unit 1 mm/s^2   (m/s^2 * 1000)   range +-32.7 m/s^2
 *   status : bit 0 = u was clipped to the int16 range
 *   crc    : CRC-8 (poly 0x07, init 0x00) over all bytes after the 0xAA 0x55
 *   all int16 values are little-endian (low byte first), like the Cortex-M4
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define PROTO_SYNC1        0xAAu
#define PROTO_SYNC2        0x55u
#define PROTO_STATE_LEN    8u
#define PROTO_COMMAND_LEN  7u

#define PROTO_THETA_SCALE  10000.0f   /* counts per rad    */
#define PROTO_OMEGA_SCALE  1000.0f    /* counts per rad/s  */
#define PROTO_U_SCALE      1000.0f    /* counts per m/s^2  */

#define PROTO_STATUS_U_CLIPPED  0x01u

/* What the PC sends: the robot's state */
typedef struct
{
    uint8_t seq;
    float   theta;   /* rad   */
    float   omega;   /* rad/s */
} proto_state_t;

/* Receives bytes one by one and finds complete state frames in the stream. */
typedef struct
{
    uint8_t  buf[PROTO_STATE_LEN];
    uint8_t  pos;           /* how many bytes of the current frame we have */
    uint32_t crc_errors;    /* frames thrown away because the CRC was wrong */
} proto_parser_t;

uint8_t proto_crc8(const uint8_t *data, uint32_t len);

void proto_parser_init(proto_parser_t *p);

/* Feed one received byte. Returns 1 when a valid frame is complete
 * (then *out is filled), otherwise 0. Safe to call from an interrupt. */
int proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_state_t *out);

/* Build a command frame for u into out[PROTO_COMMAND_LEN]. */
void proto_build_command(uint8_t seq, float u, uint8_t out[PROTO_COMMAND_LEN]);

#endif /* PROTOCOL_H */
