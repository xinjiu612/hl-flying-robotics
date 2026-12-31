"""Interactive 3D views. Rendering never feeds back into the simulator."""
from itertools import product

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d import proj3d
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection

from hl_sim import TASKS

INK, MUTED, GRID = "#142a44", "#526982", "#dae4ed"
BLUE, GREEN, RED, TEAL = "#1558e5", "#00885f", "#ea4b29", "#15aaac"


def boxes(ax, rows):
    """Draw the merged voxel surfaces, sampling only the densest foliage."""
    if len(rows) > 2500:
        subset = rows[::max(1, len(rows) // 19000)]
        ax.scatter(*subset[:, :3].T, c=MUTED, s=2, alpha=0.26, linewidths=0,
                   depthshade=False, zorder=2)
        return
    corners = np.array(list(product([-.5, .5], repeat=3)))
    verts = rows[:, None, :3] + rows[:, None, 3:] * corners
    faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4],
             [2, 3, 7, 6], [1, 3, 7, 5], [0, 2, 6, 4]]
    colors = ["#a7b6c8", "#788fa7", "#91a4b9", "#889fb7", "#c1cedc", "#a7b6c8"]
    ax.add_collection3d(Poly3DCollection(verts[:, faces].reshape(-1, 4, 3),
                                        facecolors=colors * len(rows), linewidths=0,
                                        alpha=.69, zorder=2))


def cylinders(positions, height):
    ring = np.linspace(0, 2 * np.pi, 17)
    circle = .4 * np.column_stack((np.cos(ring), np.sin(ring), np.zeros(len(ring))))
    for x, y in positions:
        base = circle + [x, y, 0]
        top = base + [0, 0, height]
        yield top
        for i in range(16):
            yield [base[i], base[i + 1], top[i + 1], top[i]]


def gate_frames(gates):
    for x, y, z, yaw in gates:
        across = np.array([-np.sin(yaw), np.cos(yaw), 0])
        yield [[x, y, z + b] + a * across for a, b in
               [(-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1)]]


class Studio:
    def __init__(self, sim, args, scene):
        self.args = args
        task = args.task
        self.fig = fig = plt.figure(figsize=(11, 7.4), facecolor="white")
        fig.canvas.manager.set_window_title(TASKS[task])
        self.ax = ax = fig.add_axes([0, 0, 1, 1], projection="3d", computed_zorder=False)
        ax.set_axis_off()
        ax.set_proj_type("ortho")
        ax.set_facecolor("none")
        self.cave = scene == "cave"
        if task == 2:
            gates = sim.geometry.reshape(-1, 4)
            points = np.vstack([gates[:, :3], sim.frame[:3]])
            lo, hi = points.min(0) - [5, 5, 1], points.max(0) + [5, 5, 2]
            lo[2] = 0
            self.gates = Line3DCollection(list(gate_frames(gates)), colors=GREEN,
                                          linewidths=2.4, zorder=5)
            ax.add_collection3d(self.gates)
        else:
            dims = sim.frame[16:19]
            lo = -.5 * dims
            lo[2] = 0
            hi = lo + dims
            if self.cave:
                # Cut away the ceiling. Points represent occupied/free boundaries.
                faces = sim.geometry.reshape(-1, 4)
                rock = faces[faces[:, 3] != -3, :3][::3]
                ax.scatter(*rock.T, c=MUTED, s=2.6, alpha=.25, linewidths=0,
                           depthshade=False, zorder=2)
            elif sim.geometry.size:
                boxes(ax, sim.geometry.reshape(-1, 6))
        self.height = hi[2]
        x, y, z = hi - lo
        ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(0, z))
        ax.set_box_aspect((x, y, z * (1.65 if task == 2 else 1)))
        ax.view_init(elev=48 if task == 3 else 33, azim=-78 if task == 2 else -66)
        floor = [[(a, b, 0) for a in (lo[0], hi[0])] for b in np.arange(lo[1], hi[1], 2)]
        floor += [[(a, b, 0) for b in (lo[1], hi[1])] for a in np.arange(lo[0], hi[0], 2)]
        ax.add_collection3d(Line3DCollection(floor, colors=GRID, linewidths=.55, zorder=0))
        # Fit the projected arena into the space between heading and telemetry.
        corners = np.array(list(product(*zip(lo, hi))))
        u, v, _ = proj3d.proj_transform(*corners.T, ax.get_proj())
        side = min(.89 * 11 / np.ptp(u), .69 * 7.4 / np.ptp(v)) * .185
        ax.set_position([.5 - side / 22, .493 - side / 14.8, side / 11, side / 7.4])
        self.text(.05, .927, TASKS[task], 20, INK, "bold")
        policy = args.policy.replace("_", " ").replace("lidar", "LiDAR")
        detail = scene.replace("_", " ") + (" + stress" if getattr(args, "stress", False) else "")
        self.text(.05, .88, f"{detail}    /    {policy}    /    seed {args.seed}", 11, MUTED)
        self.metric = self.text(.95, .925, "", 15, BLUE, "bold", "right")
        self.info = self.text(.95, .88, "", 11, MUTED, align="right")
        self.trail, = ax.plot([], [], [], color=BLUE, lw=2.6, zorder=7)
        self.shadow, = ax.plot([], [], [], color="#a6bfed", lw=1.2, zorder=1)
        self.drone, = ax.plot([], [], [], "o", ms=9, mec="white", mew=1.6, color=BLUE, zorder=9)
        ax.plot(*sim.frame[:3], "o", ms=6, color="white", mec=BLUE, mew=1.6, zorder=8)
        labels = [(BLUE, "Drone")]
        if task in (0, 1):
            labels.append((GREEN, "Goal" if task == 0 else "Evader"))
            self.target, = ax.plot([], [], [], "--", color=GREEN, lw=1.9, zorder=6)
            self.dot, = ax.plot([], [], [], "D", ms=8, mec="white", color=GREEN, zorder=8)
            if task == 0 and sim.frame[19]:
                labels.append((RED, "Movers"))
                self.movers = Poly3DCollection([], facecolors=RED, alpha=.68, zorder=4)
                ax.add_collection(self.movers, autolim=False)
        elif task == 2:
            labels.append((GREEN, "Gates"))
        else:
            labels.append((TEAL, "Explored"))
            self.free, = ax.plot([], [], [], "s", color=TEAL, ms=3.6, mew=0, alpha=.57, zorder=3)
        handles = [Line2D([], [], lw=3, color=c, label=name) for c, name in labels]
        fig.legend(handles=handles, loc="lower left", bbox_to_anchor=(.038, .044),
                   frameon=False, labelcolor=INK, fontsize=10, handlelength=1.4)
        self.speed = self.text(.354, .088, "", 11, INK, "bold", "right")
        self.text(.354, .056, "Speed", 9, MUTED, align="right")
        self.strip = fig.add_axes([.39, .057, .56, .064])
        self.strip.set_axis_off()
        self.profile, = self.strip.plot([], [], color=BLUE, lw=1.3)
        self.strip.axhline(0, color=GRID, lw=1.5)
        if not args.no_gui:
            plt.show(block=False)

    def text(self, x, y, label, size, color, weight="normal", align="left"):
        return self.fig.text(x, y, label, fontsize=size, color=color, weight=weight,
                             va="center", ha=align)

    def open(self):
        return plt.fignum_exists(self.fig.number)

    def update(self, sim, metric, status):
        f, task = sim.frame, self.args.task
        path = np.asarray(sim.frames)
        self.metric.set_text(metric)
        self.info.set_text(f"{status}    /    {f[8]:.2f} s")
        self.trail.set_data_3d(*path[:, :3].T)
        self.shadow.set_data_3d(path[:, 0], path[:, 1], np.zeros(len(path)))
        self.drone.set_data_3d(*path[-1:, :3].T)
        if task in (0, 1):
            self.dot.set_data_3d(*path[-1:, 12:15].T)
            if task == 1:
                self.target.set_data_3d(*path[:, 12:15].T)
            elif f[19]:
                movers = f[20:20 + 4 * int(f[19])].reshape(-1, 4)[:, :2]
                self.movers.set_verts(list(cylinders(movers, self.height)))
        elif task == 3 and sim.voxels:
            points = np.vstack(sim.voxels)
            self.free.set_data_3d(*points[points[:, 2] == 0].T)
        self.speed.set_text(f"{f[7]:.1f} m/s")
        self.profile.set_data(path[:, 8], path[:, 7])
        self.strip.set(xlim=(0, max(.1, f[8])), ylim=(-.05, max(1, path[:, 7].max() * 1.1)))
        if not self.args.no_gui:
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()

    def finish(self):
        if self.args.save:
            self.args.save.parent.mkdir(parents=True, exist_ok=True)
            self.fig.savefig(self.args.save, dpi=160)
        if not self.args.no_gui:
            plt.show()
        plt.close(self.fig)
