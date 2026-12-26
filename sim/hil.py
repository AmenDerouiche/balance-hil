"""
hil.py - the robot physics runs here on the PC, the PID runs on the STM32.

Same physics and push as fall.py, but instead of calling pid_update()
we send the state over UART and get u back from the board (lockstep:
one frame out, one frame back, then the next 5 ms physics step).

Run:  python3 sim/hil.py            (board on /dev/ttyACM0)
      python3 sim/hil.py /dev/ttyACM1
"""
import math
import struct
import sys
import time

import serial
import matplotlib.pyplot as plt

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
BAUD = 115200

# ---- protocol (must match firmware/.../protocol.h) ----
SYNC = b"\xAA\x55"
THETA_SCALE = 10000   # counts per rad
OMEGA_SCALE = 1000    # counts per rad/s
U_SCALE = 1000        # counts per m/s^2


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
    body = struct.pack("<Bhh", seq, clamp16(theta * THETA_SCALE), clamp16(omega * OMEGA_SCALE))
    return SYNC + body + bytes([crc8(body)])


def parse_command_frame(frame, expected_seq):
    """7 bytes: AA 55 seq status u(int16) crc  ->  u in m/s^2"""
    if len(frame) != 7:
        raise IOError(f"timeout: got {len(frame)} of 7 bytes")
    if frame[:2] != SYNC:
        raise IOError(f"bad sync bytes: {frame.hex(' ')}")
    if crc8(frame[2:6]) != frame[6]:
        raise IOError(f"bad CRC: {frame.hex(' ')}")
    seq, status, u_raw = struct.unpack("<BBh", frame[2:6])
    if seq != expected_seq:
        raise IOError(f"wrong seq: sent {expected_seq}, got {seq}")
    return u_raw / U_SCALE, status


# ---- physics (same as fall.py) ----
g = 9.81
L = 0.3
dt = 0.005
theta = 0.0
omega = 0.0

ser = serial.Serial(PORT, BAUD, timeout=0.1)
time.sleep(0.2)              # give the board a moment after opening the port
ser.reset_input_buffer()

times, angles, round_trips = [], [], []
start = time.perf_counter()

for step in range(2000):     # 2000 steps * 5 ms = 10 seconds of robot time
    t = step * dt
    if abs(theta) > math.radians(45):
        print(f"fell over at t = {t:.2f} s")
        break

    seq = step & 0xFF
    t0 = time.perf_counter()
    ser.write(build_state_frame(seq, theta, omega))
    u, status = parse_command_frame(ser.read(7), seq)
    round_trips.append((time.perf_counter() - t0) * 1000)

    push = 2.0 if t >= 0.5 else 0.0
    alpha = (g / L) * theta - u / L + push
    omega = omega + alpha * dt
    theta = theta + omega * dt

    if step % 100 == 0:      # every 0.5 s
        print(f"t = {t:.2f} s   angle = {math.degrees(theta):.2f} deg")
    times.append(t)
    angles.append(math.degrees(theta))

ser.close()
elapsed = time.perf_counter() - start
round_trips.sort()
print(f"\n{len(round_trips)} frames in {elapsed:.2f} s")
print(f"round trip: median {round_trips[len(round_trips) // 2]:.2f} ms, "
      f"max {round_trips[-1]:.2f} ms")

plt.plot(times, angles)
plt.xlabel("time [s]")
plt.ylabel("tilt angle [deg]")
plt.title("PID on the STM32, physics on the PC")
plt.grid(True)
plt.show()
