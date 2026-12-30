"""
demo_gif.py - turns a recorded run into the animated GIF for the README.

  python3 hil.py --no-plot --outage 3.0 1.3 --csv run.csv     (with the board)
  python3 demo_gif.py run.csv ../docs/img/demo.gif

The robot is drawn with its tilt enlarged (TILT_ZOOM), otherwise the
small angles would be invisible. The curves show the real values.
"""
import csv
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.patches import Circle  # noqa: E402

FPS = 20
T_END = 7.0          # s: after that nothing happens any more
TILT_ZOOM = 5

with open(sys.argv[1]) as f:
    rows = [r for r in csv.DictReader(f) if float(r["t_s"]) <= T_END]
t = [float(r["t_s"]) for r in rows]
angle = [float(r["angle_deg"]) for r in rows]
u = [float(r["u"]) for r in rows]
held = [r["held"] == "1" for r in rows]
outage = [tt for tt, h in zip(t, held) if h]

fig = plt.figure(figsize=(8.4, 4.2), dpi=90)
grid = fig.add_gridspec(2, 2, width_ratios=[1, 1.7])
ax_robot = fig.add_subplot(grid[:, 0])
ax_angle = fig.add_subplot(grid[0, 1])
ax_u = fig.add_subplot(grid[1, 1], sharex=ax_angle)

ax_robot.set_xlim(-1.1, 1.1)
ax_robot.set_ylim(-0.45, 1.75)
ax_robot.set_aspect("equal")
ax_robot.axis("off")
ax_robot.plot([-1.1, 1.1], [0, 0], color="0.4", linewidth=2)
ax_robot.text(0, -0.38, f"tilt drawn {TILT_ZOOM}x larger", ha="center", fontsize=8, color="0.4")
(body,) = ax_robot.plot([], [], color="tab:blue", linewidth=14, solid_capstyle="round")
ax_robot.add_patch(Circle((0, 0.15), 0.15, color="0.2", zorder=3))
state = ax_robot.text(0, 1.55, "", ha="center", fontsize=11, weight="bold")

for ax, data, label in ((ax_angle, angle, "tilt angle [deg]"), (ax_u, u, "command u [m/s²]")):
    margin = 0.1 * (max(data) - min(data))
    ax.set_ylim(min(data) - margin, max(data) + margin)
    ax.set_xlim(0, T_END)
    ax.set_ylabel(label, fontsize=9)
    ax.tick_params(labelsize=8)
    ax.grid(True, alpha=0.4)
    if outage:
        ax.axvspan(outage[0], outage[-1], color="red", alpha=0.12)
ax_u.set_xlabel("time [s]", fontsize=9)
(angle_line,) = ax_angle.plot([], [], color="tab:blue")
(u_line,) = ax_u.plot([], [], color="tab:green")
fig.suptitle("PID on a real STM32, robot simulated on the PC", fontsize=11)
fig.tight_layout()


def draw(frame):
    i = min(len(t) - 1, int(frame / FPS / 0.005))
    a = math.radians(angle[i] * TILT_ZOOM)
    body.set_data([0, 1.05 * math.sin(a)], [0.15, 0.15 + 1.05 * math.cos(a)])
    angle_line.set_data(t[:i + 1], angle[:i + 1])
    u_line.set_data(t[:i + 1], u[:i + 1])
    if held[i]:
        text, color = "LINK LOST", "tab:red"
    elif t[i] >= 0.5 and abs(angle[i]) > 0.1:
        text, color = "recovering", "tab:orange"
    else:
        text, color = "balanced", "tab:green"
    state.set_text(text)
    state.set_color(color)


frames = int(T_END * FPS) + FPS      # one extra second at the end before it loops
FuncAnimation(fig, draw, frames=frames).save(sys.argv[2], writer=PillowWriter(fps=FPS))
print(f"wrote {sys.argv[2]}")
