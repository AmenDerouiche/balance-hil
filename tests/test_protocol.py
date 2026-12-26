"""
test_protocol.py - checks that the Python side (sim/protocol.py) builds and
reads exactly the same bytes as the C side (protocol.c).

The expected bytes below are the same values tests/test_protocol.c uses,
so if both tests pass, PC and STM32 speak the same language.

Run:  python3 tests/test_protocol.py
"""
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))
from protocol import (ProtocolError, STATUS_U_CLIPPED, build_state_frame,  # noqa: E402
                      crc8, parse_command_frame)

failures = 0


def check(name, ok):
    global failures
    print(("PASS " if ok else "FAIL ") + name)
    if not ok:
        failures += 1


def command_frame(seq, status, u_raw):
    """What the STM32 sends back (proto_build_command in C)."""
    body = struct.pack("<BBh", seq, status, u_raw)
    return b"\xAA\x55" + body + bytes([crc8(body)])


def raises(fn):
    try:
        fn()
    except ProtocolError:
        return True
    return False


# same check value as in test_protocol.c
check('crc8(b"123456789") == 0xF4', crc8(b"123456789") == 0xF4)

# theta = 0.0134 rad -> 134, omega = -0.25 rad/s -> -250 (same frame the C test decodes)
check("state frame bytes match C", build_state_frame(7, 0.0134, -0.25).hex(" ") == "aa 55 07 86 00 06 ff e1")
check("theta is clipped to int16", build_state_frame(0, 10.0, 0.0)[3:5] == struct.pack("<h", 32767))
check("seq wraps at 256", build_state_frame(256 + 5, 0.0, 0.0)[2] == 5)

u, status = parse_command_frame(command_frame(42, 0, 1235), 42)
check("command frame decoded", abs(u - 1.235) < 1e-9 and status == 0)
u, status = parse_command_frame(command_frame(0, STATUS_U_CLIPPED, 32767), 256)
check("clipped flag + seq wrap", status & STATUS_U_CLIPPED and abs(u - 32.767) < 1e-9)

good = command_frame(3, 0, 100)
check("short frame (timeout) rejected", raises(lambda: parse_command_frame(good[:5], 3)))
check("wrong sync rejected", raises(lambda: parse_command_frame(b"\xAB" + good[1:], 3)))
check("flipped bit rejected", raises(lambda: parse_command_frame(good[:4] + bytes([good[4] ^ 1]) + good[5:], 3)))
check("wrong seq rejected", raises(lambda: parse_command_frame(good, 4)))

print(f"\n{'FAILED' if failures else 'ALL PASSED'} ({failures} failure{'' if failures == 1 else 's'})")
sys.exit(1 if failures else 0)
