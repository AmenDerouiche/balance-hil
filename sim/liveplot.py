"""
liveplot.py - live view of the robot while hil.py runs.

Drawing a plot takes a lot of time (tens of ms), far more than one 5 ms
step. So the plot runs in its own process: hil.py only puts numbers into a
queue (fast), and this process draws them about 20 times a second.
That way the 5 ms loop is not slowed down by the drawing.

Started by:  python3 hil.py --live
"""
import queue

DURATION = 10.0      # s of robot time shown on the x axis
REFRESH_MS = 50      # redraw every 50 ms = 20 frames per second


def run(data_queue, save_path=None):
    """Runs in the plot process. Reads (t, angle_deg, u, held) tuples from
    data_queue until it gets None (= run finished)."""
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    times, angles, us = [], [], []
    held_t = []
    finished = [False]

    fig, (ax_angle, ax_u) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    fig.canvas.manager.set_window_title("balance-hil live")

    (angle_line,) = ax_angle.plot([], [], color="tab:blue", label="tilt angle")
    (held_marks,) = ax_angle.plot([], [], "|", color="red", markersize=10, label="no answer, u held")
    ax_angle.set_ylabel("tilt angle [deg]")
    ax_angle.set_ylim(-2, 2)
    ax_angle.grid(True)
    ax_angle.legend(loc="upper right")
    status = ax_angle.set_title("waiting for data ...")

    (u_line,) = ax_u.plot([], [], color="tab:green")
    ax_u.set_ylabel("motor command u [m/s²]")
    ax_u.set_xlabel("time [s]")
    ax_u.set_xlim(0, DURATION)
    ax_u.set_ylim(-1, 2)
    ax_u.grid(True)
    fig.tight_layout()

    def grow(ax, values, margin):
        """Make the y range bigger if a value does not fit (never smaller)."""
        lo, hi = ax.get_ylim()
        vmin, vmax = min(values), max(values)
        if vmin < lo or vmax > hi:
            ax.set_ylim(min(lo, vmin - margin), max(hi, vmax + margin))
            return True
        return False

    def update(_frame):
        # take everything that arrived since the last frame
        got_new = False
        while True:
            try:
                item = data_queue.get_nowait()
            except queue.Empty:
                break
            if item is None:
                finished[0] = True
                break
            t, angle, u, held = item
            times.append(t)
            angles.append(angle)
            us.append(u)
            if held:
                held_t.append(t)
            got_new = True

        if got_new:
            angle_line.set_data(times, angles)
            u_line.set_data(times, us)
            held_marks.set_data(held_t, [0] * len(held_t))
            rescaled = grow(ax_angle, angles[-50:], 0.5) | grow(ax_u, us[-50:], 0.5)
            status.set_text(f"t = {times[-1]:.2f} s    angle = {angles[-1]:+.2f}°    u = {us[-1]:+.3f} m/s²")
            if rescaled:
                fig.canvas.draw_idle()

        if finished[0]:
            status.set_text(status.get_text() + "    (done)")
            anim.event_source.stop()
            fig.canvas.draw_idle()
            if save_path:                 # for automatic runs: save and close
                fig.savefig(save_path, dpi=110)
                plt.close(fig)
        return angle_line, u_line, held_marks, status

    anim = FuncAnimation(fig, update, interval=REFRESH_MS, blit=False, cache_frame_data=False)
    plt.show()
