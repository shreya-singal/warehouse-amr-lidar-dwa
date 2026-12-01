"""Matplotlib visualisation: warehouse, robot, LiDAR rays, hit points, path, person, goal."""
import os

import matplotlib
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))


class Scene:
    def __init__(self, wh, frames):
        import matplotlib.pyplot as plt
        self.plt, self.wh, self.frames = plt, wh, frames
        self.fig, self.ax = plt.subplots(figsize=(10, 5.4), dpi=100)
        ax = self.ax
        ax.set_xlim(-0.5, wh.width + 0.5), ax.set_ylim(-0.5, wh.height + 0.5)
        ax.set_aspect("equal"), ax.grid(alpha=0.2)
        for x0, y0, x1, y1 in wh.shelves:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="#b08d57", ec="#6b5530"))
        for x0, y0, x1, y1 in wh.walls:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc="k"))
        self.rays = LineCollection([], colors="#f4a261", linewidths=0.4, alpha=0.5)
        ax.add_collection(self.rays)
        self.path_ln, = ax.plot([], [], ":", c="gray", lw=1, label="A* route")
        self.trail_ln, = ax.plot([], [], "-", c="tab:blue", lw=1.8, label="trajectory")
        self.pred_ln, = ax.plot([], [], "-", c="tab:green", lw=2, label="DWA best trajectory")
        self.hits = ax.scatter([], [], s=6, c="red", label="LiDAR hits", zorder=5)
        self.goal_pt, = ax.plot([], [], "*", c="gold", mec="k", ms=16, label="goal", zorder=6)
        self.body = Circle((0, 0), 0.30, fc="tab:blue", ec="k", zorder=7)
        ax.add_patch(self.body)
        self.heading, = ax.plot([], [], "-k", lw=2, zorder=8)
        self.person = Circle((-5, -5), 0.3, fc="tab:purple", ec="k", zorder=7)
        ax.add_patch(self.person)
        self.person_lbl = ax.text(-5, -5, "person", fontsize=8, ha="center", color="tab:purple")
        self.txt = ax.text(0.01, 0.97, "", transform=ax.transAxes, fontsize=10, va="top",
                           bbox=dict(fc="white", ec="gray", alpha=0.85))
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.02), ncol=6, fontsize=8)
        ax.set_title("Warehouse AMR  |  simulated LiDAR + A* + DWA (PythonRobotics)")
        self.xs, self.ys = [], []

    def draw(self, i):
        f = self.frames[i]
        x, y, yaw = f["pose"]
        if i == 0 or f["t"] == 0:
            self.xs, self.ys = [], []
        self.xs.append(x), self.ys.append(y)
        segs = [[(x, y), tuple(p)] for p in f["rays"]]
        self.rays.set_segments(segs)
        self.path_ln.set_data(f["path"][:, 0], f["path"][:, 1])
        self.trail_ln.set_data(self.xs, self.ys)
        self.pred_ln.set_data(f["pred"][:, 0], f["pred"][:, 1])
        self.hits.set_offsets(f["points"] if len(f["points"]) else np.empty((0, 2)))
        self.goal_pt.set_data([f["goal"][0]], [f["goal"][1]])
        self.body.center = (x, y)
        self.heading.set_data([x, x + 0.5 * np.cos(yaw)], [y, y + 0.5 * np.sin(yaw)])
        if f["people"]:
            px, py, _ = f["people"][0]
            self.person.center = (px, py)
            self.person_lbl.set_position((px, py + 0.55))
            self.person_lbl.set_text("person (dynamic)")
        else:
            self.person.center = (-5, -5)
            self.person_lbl.set_position((-5, -5))
        status = "SAFETY STOP" if f["stopped"] else "navigating"
        self.txt.set_text(f"t = {f['t']:5.1f} s   leg {f['leg'] + 1}   {status}")
        self.body.set_facecolor("tab:red" if f["stopped"] else "tab:blue")


def play_live(wh, frames):
    import matplotlib.pyplot as plt
    sc = Scene(wh, frames)
    for i in range(0, len(frames), 2):
        sc.draw(i)
        plt.pause(0.001)
    plt.show()


def _first_index(frames, cond):
    for i, f in enumerate(frames):
        if cond(f):
            return i
    return None


def save_all(wh, frames, tag, make_video=True):
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import animation
    sc = Scene(wh, frames)
    shots = os.path.join(HERE, "screenshots")
    os.makedirs(shots, exist_ok=True)

    # Key screenshots: start, person first seen by LiDAR, closest approach, final
    def person_hits(f):
        return any(np.hypot(p[0] - c[0], p[1] - c[1]) < 0.5 for p in f["points"] for c in f["people"])
    marks = {"1_start": 0, "2_person_detected": _first_index(frames, person_hits)}
    if wh.people:
        d = [min([np.hypot(f["pose"][0] - c[0], f["pose"][1] - c[1]) for c in f["people"]] or [99])
             for f in frames]
        marks["3_closest_approach"] = int(np.argmin(d))
    marks["4_final"] = len(frames) - 1
    for name, idx in marks.items():
        if idx is None:
            continue
        sc.xs, sc.ys = [], []
        for j in range(0, idx + 1, 2):       # rebuild trail up to this frame
            sc.draw(j)
        sc.draw(idx)
        sc.fig.savefig(os.path.join(shots, f"{tag}_{name}.png"))
    print("screenshots saved to", shots)

    if make_video:
        sc.xs, sc.ys = [], []
        idxs = list(range(0, len(frames), 2))          # every 0.2 s of sim time
        ani = animation.FuncAnimation(sc.fig, lambda k: sc.draw(idxs[k]), frames=len(idxs))
        out = os.path.join(HERE, "results", f"{tag}_demo")
        try:
            ani.save(out + ".mp4", writer=animation.FFMpegWriter(fps=8, bitrate=1800))
            print("video saved:", out + ".mp4")
        except Exception as e:  # ffmpeg missing -> GIF fallback
            print("ffmpeg unavailable (", e, ") -> saving GIF")
            ani.save(out + ".gif", writer=animation.PillowWriter(fps=8))
            print("gif saved:", out + ".gif")
