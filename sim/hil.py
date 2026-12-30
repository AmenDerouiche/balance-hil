"""
hil.py - the robot physics runs here on the PC, the PID runs on the STM32.

Same physics and push as fall.py, but instead of calling pid_update()
we send the state over UART and get u back from the board (lockstep:
one frame out, one frame back, then the next physics step).

Real time: each step starts exactly 5 ms after the one before, like on
a real robot. We measure how late each step really starts (jitter) and
how often a step needs more than its 5 ms (deadline miss).

Fault injection: we can break the link on purpose and check that the
system survives. If no valid answer comes back in time, the PC keeps
using the last u ("hold last value"), like a real control unit would.

Run:  python3 sim/hil.py                       real time, board on /dev/ttyACM0
      python3 sim/hil.py --fast                as fast as possible (no waiting)
      python3 sim/hil.py --drop 0.05           lose 5 % of the frames
      python3 sim/hil.py --corrupt 0.05        flip one bit in 5 % of the frames
      python3 sim/hil.py --outage 3.0 0.2      no frames at all from 3.0 s for 0.2 s
      python3 sim/hil.py --live                watch the robot live while it runs
      python3 sim/hil.py --no-plot             for scripts: exit code 0 = PASS, 1 = FAIL
"""
import argparse
import math
import multiprocessing
import random
import time

import serial

from protocol import COMMAND_LEN, ProtocolError, build_state_frame, parse_command_frame

parser = argparse.ArgumentParser(description="PC physics + STM32 PID over UART")
parser.add_argument("--port", default="/dev/ttyACM0")
parser.add_argument("--fast", action="store_true", help="no real-time pacing")
parser.add_argument("--drop", type=float, default=0.0, metavar="P",
                    help="probability that a frame is lost (not sent)")
parser.add_argument("--corrupt", type=float, default=0.0, metavar="P",
                    help="probability that one bit of a frame is flipped")
parser.add_argument("--outage", type=float, nargs=2, default=None, metavar=("START", "LENGTH"),
                    help="send nothing from START for LENGTH seconds")
parser.add_argument("--seed", type=int, default=1, help="random seed, same seed = same faults")
parser.add_argument("--live", action="store_true", help="live plot while running")
parser.add_argument("--save-live", metavar="PNG", help=argparse.SUPPRESS)  # for tests: save + close
parser.add_argument("--csv", metavar="FILE", help="save the run (t, angle, u, held) for demo_gif.py")
parser.add_argument("--no-plot", action="store_true")
args = parser.parse_args()

BAUD = 115200
REPLY_TIMEOUT = 0.004        # s: an answer later than this is treated as missing
PASS_LIMIT_DEG = 0.5         # PASS if the robot did not fall and ends within this angle

rng = random.Random(args.seed)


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


def flip_random_bit(frame):
    b = bytearray(frame)
    i = rng.randrange(len(b) * 8)
    b[i // 8] ^= 1 << (i % 8)
    return bytes(b)


# ---- physics (same as fall.py) ----
g = 9.81
L = 0.3
dt = 0.005
theta = 0.0
omega = 0.0
u = 0.0                      # last valid command; held when an answer is missing

# live plot: its own process, fed through a queue (see liveplot.py)
live_queue = None
if args.live or args.save_live:
    import liveplot
    ctx = multiprocessing.get_context("fork")   # child = copy of this process, runs only the plot
    live_queue = ctx.Queue()
    # daemon: the plot process is killed if this program stops early (e.g. port not found)
    live_proc = ctx.Process(target=liveplot.run, args=(live_queue, args.save_live), daemon=True)
    live_proc.start()
    time.sleep(1.5)          # let the window open before the clock starts

ser = serial.Serial(args.port, BAUD, timeout=REPLY_TIMEOUT)
time.sleep(0.2)              # give the board a moment after opening the port
ser.reset_input_buffer()

times, angles, us, held = [], [], [], []
round_trips = []             # ms: send frame -> answer received (good answers only)
start_late = []              # ms: how late each step started (jitter)
busy = []                    # ms: time from step start until its work was done
misses = 0                   # steps that needed more than dt
injected = {"drop": 0, "corrupt": 0, "outage": 0}
corrupt_answered = 0         # corrupted frames that still got an answer (must stay 0)
no_answer = 0                # steps where u had to be held
longest_hold = 0             # most steps in a row without an answer
hold_run = 0
fell = False

start = time.perf_counter()

for step in range(2000):     # 2000 steps * 5 ms = 10 seconds of robot time
    t = step * dt
    if abs(theta) > math.radians(45):
        print(f"fell over at t = {t:.2f} s")
        fell = True
        break

    # --- real time: wait for this step's start time ---
    planned = start + step * dt
    if not args.fast:
        wait_until(planned)
    step_start = time.perf_counter()
    start_late.append((step_start - planned) * 1000)

    # --- build the frame, maybe break it on purpose ---
    frame = build_state_frame(step, theta, omega)
    corrupted = False
    in_outage = args.outage is not None and args.outage[0] <= t < args.outage[0] + args.outage[1]
    if in_outage:
        frame = None
        injected["outage"] += 1
    elif rng.random() < args.drop:
        frame = None
        injected["drop"] += 1
    elif rng.random() < args.corrupt:
        frame = flip_random_bit(frame)
        corrupted = True
        injected["corrupt"] += 1

    # --- ask the STM32 for u ---
    got_answer = False
    if frame is not None:
        ser.reset_input_buffer()          # throw away late answers from earlier steps
        ser.write(frame)
        try:
            u, status = parse_command_frame(ser.read(COMMAND_LEN), step)
            got_answer = True
            round_trips.append((time.perf_counter() - step_start) * 1000)
        except ProtocolError:
            pass                          # no valid answer: keep the last u
    if corrupted and got_answer:
        corrupt_answered += 1

    if got_answer:
        hold_run = 0
    else:
        no_answer += 1
        hold_run += 1
        longest_hold = max(longest_hold, hold_run)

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
    us.append(u)
    held.append(not got_answer)
    if live_queue is not None:
        live_queue.put_nowait((t, math.degrees(theta), u, not got_answer))

ser.close()
elapsed = time.perf_counter() - start
n = len(times)

print(f"\n{n} steps in {elapsed:.2f} s ({'fast' if args.fast else 'real time'})")
if round_trips:
    rt = sorted(round_trips)
    print(f"round trip : median {percentile(rt, 50):.2f} ms   99% {percentile(rt, 99):.2f} ms   "
          f"max {rt[-1]:.2f} ms")
if not args.fast:
    late = sorted(start_late)
    print(f"start late : median {percentile(late, 50):.3f} ms   99% {percentile(late, 99):.3f} ms   "
          f"max {late[-1]:.3f} ms")
    print(f"deadline misses (step took > {dt * 1000:.0f} ms): {misses} of {n} "
          f"({100 * misses / n:.2f} %)")

if sum(injected.values()):
    print(f"faults injected: {injected['drop']} dropped, {injected['corrupt']} corrupted, "
          f"{injected['outage']} in outage")
print(f"no answer (u held): {no_answer} steps, longest run {longest_hold} steps "
      f"({longest_hold * dt * 1000:.0f} ms)")
if injected["corrupt"]:
    print(f"corrupted frames answered by the STM32: {corrupt_answered} (must be 0)")

peak = max(abs(a) for a in angles) if angles else 0.0
final = abs(angles[-1]) if angles else 0.0
passed = not fell and final < PASS_LIMIT_DEG and corrupt_answered == 0
print(f"peak angle {peak:.2f} deg, final angle {final:.2f} deg")
print(f"RESULT: {'PASS' if passed else 'FAIL'}")

if args.csv:
    with open(args.csv, "w") as f:
        f.write("t_s,angle_deg,u,held\n")
        for row in zip(times, angles, us, held):
            f.write(f"{row[0]:.3f},{row[1]:.5f},{row[2]:.3f},{int(row[3])}\n")

if live_queue is not None:
    live_queue.put(None)     # tell the plot the run is over
    print("(close the live plot window to exit)" if not args.save_live else "")
    live_proc.join()
elif not args.no_plot:
    import matplotlib.pyplot as plt

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 7))
    ax1.plot(times, angles, label="tilt angle")
    held_t = [tt for tt, h in zip(times, held) if h]
    if held_t:
        ax1.plot(held_t, [0] * len(held_t), "|", color="red", markersize=10,
                 label="no answer, u held")
        ax1.legend(loc="upper right")
    ax1.set_xlabel("time [s]")
    ax1.set_ylabel("tilt angle [deg]")
    ax1.set_title("PID on the STM32, physics on the PC")
    ax1.grid(True)

    ax2.plot(times, busy, linewidth=0.8, label="step work (UART + physics)")
    if not args.fast:
        ax2.plot(times, start_late, linewidth=0.8, label="start late (jitter)")
    ax2.axhline(dt * 1000, color="red", linestyle="--", label=f"deadline {dt * 1000:.0f} ms")
    ax2.set_xlabel("time [s]")
    ax2.set_ylabel("ms")
    ax2.set_title("Timing of each 5 ms step")
    ax2.grid(True)
    ax2.legend(loc="upper right")
    fig.tight_layout()
    plt.show()

raise SystemExit(0 if passed else 1)
