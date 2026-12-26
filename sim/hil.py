"""
hil.py - the robot physics runs here on the PC, the PID runs on the STM32.

Same physics and push as fall.py, but instead of calling pid_update()
we send the state over UART and get u back from the board (lockstep:
one frame out, one frame back, then the next physics step).

Real time: each step starts exactly 5 ms after the one before, like on
a real robot. We measure how late each step really starts (jitter) and
how often a step needs more than its 5 ms (deadline miss).

Run:  python3 sim/hil.py                  real time, board on /dev/ttyACM0
      python3 sim/hil.py --fast           as fast as possible (no waiting)
      python3 sim/hil.py --port /dev/ttyACM1
"""
import argparse
import math
import struct
import time

import serial
import matplotlib.pyplot as plt

parser = argparse.ArgumentParser(description="PC physics + STM32 PID over UART")
parser.add_argument("--port", default="/dev/ttyACM0")
parser.add_argument("--fast", action="store_true", help="no real-time pacing")
args = parser.parse_args()

PORT = args.port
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


def wait_until(deadline):
    """Sleep until time.perf_counter() reaches deadline.

    time.sleep() alone can wake up late, so we sleep until ~1 ms before
    the deadline and then spin (check the clock in a loop) for the rest."""
    remaining = deadline - time.perf_counter()
    if remaining > 0.001:
        time.sleep(remaining - 0.001)
    while time.perf_counter() < deadline:
        pass


def percentile(sorted_values, p):
    return sorted_values[min(len(sorted_values) - 1, int(p / 100 * len(sorted_values)))]


# ---- physics (same as fall.py) ----
g = 9.81
L = 0.3
dt = 0.005
theta = 0.0
omega = 0.0

ser = serial.Serial(PORT, BAUD, timeout=0.1)
time.sleep(0.2)              # give the board a moment after opening the port
ser.reset_input_buffer()

times, angles = [], []
round_trips = []             # ms: send frame -> answer received
start_late = []              # ms: how late each step started (jitter)
busy = []                    # ms: time from step start until its work was done
misses = 0                   # steps that needed more than dt

start = time.perf_counter()

for step in range(2000):     # 2000 steps * 5 ms = 10 seconds of robot time
    t = step * dt
    if abs(theta) > math.radians(45):
        print(f"fell over at t = {t:.2f} s")
        break

    # --- real time: wait for this step's start time ---
    planned = start + step * dt
    if not args.fast:
        wait_until(planned)
    step_start = time.perf_counter()
    start_late.append((step_start - planned) * 1000)

    # --- ask the STM32 for u ---
    seq = step & 0xFF
    ser.write(build_state_frame(seq, theta, omega))
    u, status = parse_command_frame(ser.read(7), seq)
    round_trips.append((time.perf_counter() - step_start) * 1000)

    # --- physics step ---
    push = 2.0 if t >= 0.5 else 0.0
    alpha = (g / L) * theta - u / L + push
    omega = omega + alpha * dt
    theta = theta + omega * dt

    # --- did we finish before the next step should start? ---
    done = time.perf_counter()
    busy.append((done - step_start) * 1000)
    if not args.fast and done > planned + dt:
        misses += 1

    if step % 100 == 0:      # every 0.5 s
        print(f"t = {t:.2f} s   angle = {math.degrees(theta):.2f} deg")
    times.append(t)
    angles.append(math.degrees(theta))

ser.close()
elapsed = time.perf_counter() - start
n = len(round_trips)

print(f"\n{n} frames in {elapsed:.2f} s ({'fast' if args.fast else 'real time'})")
rt = sorted(round_trips)
print(f"round trip : median {percentile(rt, 50):.2f} ms   99% {percentile(rt, 99):.2f} ms   "
      f"max {rt[-1]:.2f} ms")
if not args.fast:
    late = sorted(start_late)
    print(f"start late : median {percentile(late, 50):.3f} ms   99% {percentile(late, 99):.3f} ms   "
          f"max {late[-1]:.3f} ms")
    print(f"deadline misses (step took > {dt * 1000:.0f} ms): {misses} of {n} "
          f"({100 * misses / n:.2f} %)")

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 7))
ax1.plot(times, angles)
ax1.set_xlabel("time [s]")
ax1.set_ylabel("tilt angle [deg]")
ax1.set_title("PID on the STM32, physics on the PC")
ax1.grid(True)

ax2.plot(times, busy[:len(times)], linewidth=0.8, label="step work (UART + physics)")
if not args.fast:
    ax2.plot(times, start_late[:len(times)], linewidth=0.8, label="start late (jitter)")
ax2.axhline(dt * 1000, color="red", linestyle="--", label=f"deadline {dt * 1000:.0f} ms")
ax2.set_xlabel("time [s]")
ax2.set_ylabel("ms")
ax2.set_title("Timing of each 5 ms step")
ax2.grid(True)
ax2.legend(loc="upper right")
fig.tight_layout()
plt.show()
