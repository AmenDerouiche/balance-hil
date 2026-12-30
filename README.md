# balance-hil

[![CI](https://github.com/AmenDerouiche/balance-hil/actions/workflows/ci.yml/badge.svg)](https://github.com/AmenDerouiche/balance-hil/actions/workflows/ci.yml)

A balancing robot where the **controller runs on real hardware** and the **robot is simulated**.
A PID controller written in C runs on an STM32 (NUCLEO-F446RE). A Python model of the robot runs on the PC.
The two talk over UART every 5 ms, in real time, with a binary protocol protected by a CRC.

This is the way embedded control software is tested in industry. You can check the real controller on the real chip,
with real timing, before any motor or robot exists. You can also break the connection on purpose and watch what happens.

![Demo: the robot is pushed, loses its link to the controller for 1.3 s, and recovers](docs/img/demo.gif)

*Recorded from a real run. At 0.5 s the robot is pushed. From 3.0 s the link to the STM32 is cut for 1.3 s (red):
the robot starts to fall. As soon as the link is back, the controller catches it.*

![Push recovery: tilt angle and timing of every 5 ms step](docs/img/push.png)

*The robot gets a constant push from t = 0.5 s. The PID on the STM32 catches it within about 1.5 s.
Below: every one of the 2000 steps finished well inside its 5 ms deadline.*

## How it works

```mermaid
flowchart LR
    subgraph PC["PC: Python"]
        M["Robot model<br/>θ̈ = (g/L)·θ − u/L + push"]
    end
    subgraph MCU["STM32F446RE: C, 84 MHz"]
        P["PID controller<br/>u = Kp·θ + Ki·∫θ + Kd·ω"]
    end
    M -- "state frame (8 bytes)<br/>θ, ω" --> P
    P -- "command frame (7 bytes)<br/>u" --> M
```

Every 5 ms:

1. The PC sends the robot's state: tilt angle θ and tilt speed ω.
2. The STM32 runs the PID and sends back the motor command u.
3. The PC moves the physics forward by 5 ms using u.

The PC waits for each answer before the next step (lockstep), and each step starts exactly 5 ms after the one before.

### Firmware (STM32)

| Part | What it does |
|---|---|
| [`pid.c`](firmware/hil_controller/Core/Src/pid.c) | PID controller in `float` (uses the M4's hardware FPU). No HAL, so the same file is tested on the PC. |
| [`protocol.c`](firmware/hil_controller/Core/Src/protocol.c) | Frame parser (byte by byte, resyncs after garbage) and frame builder with CRC-8. No HAL either. |
| [`main.c`](firmware/hil_controller/Core/Src/main.c) | UART interrupts and the three FreeRTOS tasks below. |

The firmware runs on **FreeRTOS**. Each job is its own task, and the tasks pass data through queues:

```mermaid
flowchart LR
    ISR["UART RX interrupt<br/>byte by byte into the parser"] -- "stateQueue" --> C["Control task (high)<br/>runs the PID"]
    C -- "cmdQueue" --> T["TX task (medium)<br/>sends u by interrupt"]
    C -. "link up / lost" .-> L["LED task (low)<br/>slow blink: waiting, fast: running"]
```

- **Control never waits for sending.** It has the highest priority and only puts its result into a queue.
- **The link watchdog is the queue timeout.** If no frame arrives for 100 ms, the control task wakes up anyway and clears the integral, so the next run starts clean.
- **Interrupts stay short:** no math and no waiting, they only pass data to a task.

### Protocol

```
PC -> STM32   [AA][55][seq][theta:int16][omega:int16][crc]   8 bytes
STM32 -> PC   [AA][55][seq][status][u:int16][crc]            7 bytes
```

- **Sync bytes** `AA 55` find the start of a frame in the byte stream.
- **seq** is a counter that the STM32 echoes back. A late or lost answer can never be mistaken for the current one.
- **Fixed-point values:** θ in 0.1 mrad, ω in mrad/s, u in mm/s². These are smaller and easier to check than floats.
- **CRC-8** (polynomial 0x07) over everything after the sync bytes. The STM32 ignores any frame with a wrong CRC.
- At 115200 baud, both frames together take about 1.3 ms on the wire.

## Results

Measured with the real board. Each run is 2000 steps (10 s of robot time); the ranges cover several runs.

| | |
|---|---|
| Round trip PC → STM32 → PC | median **1.8–2.4 ms**, max **3.1–3.9 ms** |
| Step start jitter (how late a step starts) | median **0.000 ms**, max **0.02–0.5 ms** |
| Deadline misses (step took > 5 ms) | **0 of 2000** |

The occasional 0.5 ms jitter is Linux briefly giving the CPU to another program. Linux is not a real-time OS:
it is usually on time but guarantees nothing. That is why the worst case is measured, not just the average.
| Angle compared with the pure Python simulation | same to within 0.01° |

### Fault injection

`hil.py` can break the link on purpose. When no valid answer comes back within 4 ms, the PC keeps using the last u
("hold last value"), the way a real control unit would.

| Fault | Result |
|---|---|
| 5 % of frames lost | PASS, peak 0.87° |
| 5 % of frames with one flipped bit | PASS, **0 of 94** broken frames answered by the STM32 |
| 30 % of frames lost | PASS, at most 30 ms without an answer |
| 30 % of frames with one flipped bit | PASS, **0 of 615** broken frames answered |
| Link outage 1.0 s | PASS, peak 1.4° |
| Link outage 1.3 s | PASS, peak 8.2° |
| Link outage 1.6 s | **FAIL**: the robot falls over |

So the system survives outages of up to about 1.3 s. During an outage the robot is uncontrolled and slowly tips over.
After reconnecting it overshoots once, because the watchdog has cleared the integral that was holding the push:

![1 s link outage at t = 3 s](docs/img/outage.png)

## Run it

**Tests (no board needed).** These are the same tests that CI runs on every push:

```bash
make test        # PID + protocol tests in C, protocol test in Python
make arm-check   # compile pid.c and protocol.c for the Cortex-M4 with -Werror
```

The Python test checks that the PC side builds exactly the same bytes as the C side.

**Pure simulation (no board):**

```bash
python3 sim/fall.py
```

**With the board:** flash `firmware/hil_controller` with STM32CubeIDE, then run all fault scenarios
(about 1 minute; stops at the first FAIL):

```bash
make test-board
```

Or run single scenarios:

```bash
cd sim
python3 hil.py                      # real time, plot at the end
python3 hil.py --live               # watch the robot live while it runs
python3 hil.py --drop 0.05          # lose 5 % of the frames
python3 hil.py --corrupt 0.05       # flip one bit in 5 % of the frames
python3 hil.py --outage 3.0 1.0     # no frames from t = 3 s for 1 s
python3 hil.py --no-plot            # for scripts: exit code 0 = PASS, 1 = FAIL
```

Needs Python 3 with `pyserial` and `matplotlib`.

## Project layout

```
sim/fall.py            pure Python simulation (robot + PID), the reference
sim/hil.py             robot model on the PC, PID on the STM32, fault injection
sim/protocol.py        PC side of the protocol
sim/liveplot.py        live plot (own process)
sim/demo_gif.py        makes the GIF above from a recorded run
firmware/hil_controller/
  Core/Src/pid.c       PID controller
  Core/Src/protocol.c  frames + CRC
  Core/Src/main.c      UART interrupts and FreeRTOS tasks
tests/                 C and Python tests (run with make test)
docs/                  project guide (PDF) and plots
```
