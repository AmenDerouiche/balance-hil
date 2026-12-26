"""
protocol.py - PC side of the UART protocol.
Must match firmware/hil_controller/Core/Inc/protocol.h (see there for the frame layout).
"""
import struct

SYNC = b"\xAA\x55"
STATE_LEN = 8
COMMAND_LEN = 7
THETA_SCALE = 10000   # counts per rad
OMEGA_SCALE = 1000    # counts per rad/s
U_SCALE = 1000        # counts per m/s^2
STATUS_U_CLIPPED = 0x01


class ProtocolError(IOError):
    """A command frame was missing, cut off or broken."""


def crc8(data):
    """CRC-8, poly 0x07, init 0x00 - same as proto_crc8() in C."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def clamp16(x):
    return max(-32768, min(32767, int(round(x))))


def build_state_frame(seq, theta, omega):
    """8 bytes: AA 55 seq theta(int16) omega(int16) crc"""
    body = struct.pack("<Bhh", seq & 0xFF, clamp16(theta * THETA_SCALE), clamp16(omega * OMEGA_SCALE))
    return SYNC + body + bytes([crc8(body)])


def parse_command_frame(frame, expected_seq):
    """7 bytes: AA 55 seq status u(int16) crc  ->  (u in m/s^2, status)"""
    if len(frame) != COMMAND_LEN:
        raise ProtocolError(f"timeout: got {len(frame)} of {COMMAND_LEN} bytes")
    if frame[:2] != SYNC:
        raise ProtocolError(f"bad sync bytes: {frame.hex(' ')}")
    if crc8(frame[2:6]) != frame[6]:
        raise ProtocolError(f"bad CRC: {frame.hex(' ')}")
    seq, status, u_raw = struct.unpack("<BBh", frame[2:6])
    if seq != expected_seq & 0xFF:
        raise ProtocolError(f"wrong seq: sent {expected_seq & 0xFF}, got {seq}")
    return u_raw / U_SCALE, status
