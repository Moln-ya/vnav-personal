#!/usr/bin/env python3
"""Draw every figure of the Lab 9 report from results/ into report/figures/.

Runs scripts/process_data.py first, then plots from its tables in results/processed/.
All figures are drawn at the report's text width (160 mm), so LaTeX places them at natural
size and the font sizes below are the printed sizes. One colour per system everywhere.

  d1_spy_marginalization      D1 sparsity patterns
  d6_unaligned, d6_aligned    D6 trajectories (3-D panel drawn with evo's plotting library)
  d6_error_axes, d6_error     D6 per-axis error; error over time, distribution, drift
  d6_kimera_stats             Kimera-VIO front-end feature counts
  d7_sim3, d7_loop_end        D7 comparison and LDSO loop closure
  run_orbslam/kimera/ldso     frames picked from scripts/capture_screens.sh
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
from evo.tools.settings import SETTINGS  # noqa: E402

SETTINGS.plot_backend = "Agg"  # evo would otherwise switch to Qt on import
from evo.tools import plot as evo_plot  # noqa: E402

import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import process_data as data  # noqa: E402

LAB = Path(__file__).resolve().parents[1]
RES = LAB / "results"
FIG = LAB / "report" / "figures"

WIDTH = 160 / 25.4  # in: text width of the report
plt.rcdefaults()    # drop the style evo applied on import
plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["Arial", "Liberation Sans", "DejaVu Sans"],
    "mathtext.fontset": "dejavusans",
    "font.size": 8.5, "axes.titlesize": 9, "axes.labelsize": 8.5,
    "xtick.labelsize": 8, "ytick.labelsize": 8, "legend.fontsize": 8,
    "axes.titlelocation": "left", "axes.spines.top": False, "axes.spines.right": False,
    "axes.linewidth": 0.8, "lines.linewidth": 1.0, "legend.frameon": False,
    "grid.color": "0.9", "grid.linewidth": 0.6, "axes.grid": True, "axes.axisbelow": True,
    "pdf.fonttype": 42, "svg.fonttype": "none",
})
# Okabe-Ito colours (distinct under colour-vision deficiency)
COLOR = {"gt": "#333333", "kimera": "#0072B2", "orbslam": "#D55E00", "ldso": "#009E73",
         "ldso_noloop": "#CC79A7"}
NAME = {k: v[0] for k, v in data.SYSTEMS.items()}
GT_STYLE = dict(color=COLOR["gt"], ls=(0, (4, 2)), lw=1.0, label="Ground truth")


def save(fig, name, suffix=".pdf", **kw):
    fig.savefig(FIG / f"{name}{suffix}", **kw)
    plt.close(fig)


def table(how, key):
    return np.genfromtxt(RES / "processed" / f"errors_{how}_{key}.csv", delimiter=",",
                         names=True)


def titles(axes, texts):
    for i, (ax, text) in enumerate(zip(axes, texts)):
        ax.set_title(f"({'abcdefgh'[i]}) {text}")


def figure_legend(fig, ax, ncol):
    """One shared legend above the panels."""
    h, lab = ax.get_legend_handles_labels()
    fig.legend(h, lab, loc="outside upper center", ncol=ncol)


# --------------------------------------------------------------------------- D1
def d1():
    names, A = data.load_spy()

    def sub(nm):
        i = [names.index(k) for k in nm]
        return A[np.ix_(i, i)]

    cases = [(names, A, None, "Original")]
    for drop, title in ((["l2"], "\u21132 marginalised"),
                        ([f"x{i}" for i in range(1, 8)], "x1 to x7 marginalised")):
        nm, M = data.marginalize(names, A, drop)
        cases.append((nm, M, sub(nm), title))

    fig, axes = plt.subplots(2, 2, figsize=(WIDTH, 5.9), layout="constrained")
    for i, (ax, (nm, M, ref, title)) in enumerate(zip(axes.flat, cases)):
        n = len(nm)
        npos = sum(k.startswith("x") for k in nm)
        img = np.ones((n, n, 3))
        img[M] = (0.30, 0.30, 0.30)
        if ref is not None:
            img[M & ~ref] = (0.835, 0.369, 0.0)  # fill-in
        ax.imshow(img, interpolation="nearest")
        ax.grid(False)
        labels = [k.replace("l", "\u2113") for k in nm]  # script l, not "1"
        ax.set_xticks(range(n))
        ax.set_xticklabels(labels, rotation=90, fontsize=7)
        ax.set_yticks(range(n))
        ax.set_yticklabels(labels, fontsize=7)
        ax.set_xticks(np.arange(-.5, n), minor=True)
        ax.set_yticks(np.arange(-.5, n), minor=True)
        ax.grid(which="minor", color="0.85", lw=0.4)
        ax.tick_params(which="both", length=0)
        ax.axhline(npos - .5, color="k", lw=1)
        ax.axvline(npos - .5, color="k", lw=1)
        ax.set_title(f"({'abc'[i]}) {title}")
    axes[1, 1].remove()  # the free quarter holds the key
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in ("0.30", "#D55E00")]
    fig.legend(handles, ["Non-zero block", "Fill-in (new non-zero)"], loc="center",
               bbox_to_anchor=(0.75, 0.25), fontsize=8.5)
    save(fig, "d1_spy_marginalization")


# --------------------------------------------------------------------------- D6
def evo_3d(fig, spec, trajectories, reference=None):
    """3-D panel drawn by evo's plotting functions (same data as evo_traj --plot)."""
    ax = evo_plot.prepare_axis(fig, evo_plot.PlotMode.xyz, spec)
    if reference is not None:
        evo_plot.traj(ax, evo_plot.PlotMode.xyz, reference, "--", COLOR["gt"], "Ground truth")
    for key, tr in trajectories.items():
        evo_plot.traj(ax, evo_plot.PlotMode.xyz, tr, "-", COLOR[key], NAME[key])
    if ax.get_legend():
        ax.get_legend().remove()
    for axis, lab in zip((ax.xaxis, ax.yaxis, ax.zaxis), "xyz"):
        axis.set_label_text(f"{lab} [m]")
        axis.labelpad = 1 if lab == "y" else -3
        axis.set_major_locator(plt.MaxNLocator(4, integer=True))
        axis.pane.set_facecolor((1, 1, 1, 0))
    ax.tick_params(pad=-3, labelsize=7.5)
    return ax


def top_view(ax, curves, reference=None, start_dots=False):
    if reference is not None:
        ax.plot(*reference.positions_xyz[:, :2].T, **GT_STYLE)
    for key, tr in curves.items():
        p = tr.positions_xyz
        ax.plot(p[:, 0], p[:, 1], color=COLOR[key], label=NAME[key])
        if start_dots:
            ax.plot(*p[0, :2], "o", color=COLOR[key], ms=5, mec="k", mew=0.6)
    ax.set(xlabel="x [m]", ylabel="y [m]")
    ax.set_aspect("equal", adjustable="datalim")


def d6(gt):
    keys = ("kimera", "orbslam")
    raw = {k: data.read(data.SYSTEMS[k][1]) for k in keys}
    ali = {k: data.aligned(gt, data.SYSTEMS[k][1], "se3")[1] for k in keys}
    t0 = gt.timestamps[0]

    # not aligned: each system in its own world frame
    fig = plt.figure(figsize=(WIDTH, 5.0), layout="constrained")
    gs = fig.add_gridspec(2, 2, height_ratios=[1.75, 1])
    a = evo_3d(fig, gs[0, 0], raw)
    b = fig.add_subplot(gs[0, 1])
    top_view(b, raw, start_dots=True)
    c = fig.add_subplot(gs[1, :])
    for k, tr in raw.items():
        c.plot(tr.timestamps - t0, tr.positions_xyz[:, 2], color=COLOR[k], label=NAME[k])
    c.set(xlabel="time [s]", ylabel="height z [m]")
    titles([a, b, c], ["3-D view", "Top view (dots: first pose)", "Height over time"])
    figure_legend(fig, c, 2)
    save(fig, "d6_unaligned")

    # SE(3)-aligned
    fig = plt.figure(figsize=(WIDTH, 3.2), layout="constrained")
    gs = fig.add_gridspec(1, 2)
    a = evo_3d(fig, gs[0, 0], ali, reference=gt)
    b = fig.add_subplot(gs[0, 1])
    top_view(b, ali, reference=gt)
    titles([a, b], ["3-D view", "Top view"])
    figure_legend(fig, b, 3)
    save(fig, "d6_aligned")

    # signed error on each axis
    tabs = {k: table("se3", k) for k in keys}
    fig, axes = plt.subplots(3, 1, figsize=(WIDTH, 4.0), sharex=True, sharey=True,
                             layout="constrained")
    for ax, lab in zip(axes, "xyz"):
        ax.axhline(0, color=COLOR["gt"], lw=0.8)
        for k, tab in tabs.items():
            ax.plot(tab["t_s"], 100 * tab[f"err_{lab}_m"], color=COLOR[k], label=NAME[k])
        ax.set_ylabel(f"{lab} error [cm]")
    axes[-1].set_xlabel("time [s]")
    titles(axes, [f"{lab} axis: estimate minus ground truth" for lab in "xyz"])
    figure_legend(fig, axes[0], 2)
    save(fig, "d6_error_axes")

    # size of the error: over time, distribution, and drift with only the first pose aligned
    fig = plt.figure(figsize=(WIDTH, 4.5), layout="constrained")
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1.1])
    a = fig.add_subplot(gs[0, :])
    b = fig.add_subplot(gs[1, 0])
    c = fig.add_subplot(gs[1, 1])
    for k, tab in tabs.items():
        err = 100 * tab["err_m"]
        a.plot(tab["t_s"], err, color=COLOR[k], label=NAME[k])
        b.step(np.sort(err), 100 * np.arange(1, err.size + 1) / err.size, where="post",
               color=COLOR[k])
        o = table("origin", k)
        c.plot(o["distance_m"], 100 * o["err_m"], color=COLOR[k])
    a.set(xlabel="time [s]", ylabel="error [cm]", ylim=(0, None))
    b.set(xlabel="error [cm]", ylabel="share of poses [%]", xlim=(0, None), ylim=(0, 102))
    c.set(xlabel="distance flown [m]", ylabel="error [cm]", xlim=(0, None), ylim=(0, None))
    titles([a, b, c], ["Error over time, SE(3)-aligned", "Distribution, SE(3)-aligned",
                       "Drift, first pose aligned"])
    figure_legend(fig, a, 2)
    save(fig, "d6_error")


def kimera_stats(gt):
    front = RES / "d6" / "kimera" / "output_frontend_stats.csv"
    f = np.genfromtxt(front, delimiter=",", names=True, dtype=None, encoding=None)
    t = f[f.dtype.names[0]] * 1e-9 - gt.timestamps[0]
    fig, ax = plt.subplots(figsize=(WIDTH, 2.4), layout="constrained")
    ax.plot(t, f["nrTrackerFeatures"], color=COLOR["kimera"], lw=0.9,
            label="Followed from earlier images")
    ax.plot(t, f["nrStereoInliers"], color="#E69F00", lw=0.9,
            label="Kept after the left-right check")
    ax.set(xlabel="time [s]", ylabel="features per keyframe", ylim=(0, None))
    figure_legend(fig, ax, 2)
    save(fig, "d6_kimera_stats")
    print("Kimera medians:", {k: float(np.median(f[k]))
                              for k in ("nrTrackerFeatures", "nrStereoInliers")})


# --------------------------------------------------------------------------- D7
def d7(gt):
    keys = ("kimera", "orbslam", "ldso")
    ali = {k: data.aligned(gt, data.SYSTEMS[k][1], "sim3")[1] for k in keys}
    tabs = {k: table("sim3", k) for k in keys}
    fig = plt.figure(figsize=(WIDTH, 5.0), layout="constrained")
    gs = fig.add_gridspec(2, 2, height_ratios=[1.7, 1])
    a = fig.add_subplot(gs[0, 0])
    evo_plot.traj(a, evo_plot.PlotMode.xy, gt, "--", COLOR["gt"], "Ground truth")
    for k, tr in ali.items():
        evo_plot.traj(a, evo_plot.PlotMode.xy, tr, "-", COLOR[k], NAME[k])
    if a.get_legend():
        a.get_legend().remove()
    a.set(xlabel="x [m]", ylabel="y [m]")
    a.set_aspect("equal", adjustable="datalim")
    b = fig.add_subplot(gs[0, 1])
    c = fig.add_subplot(gs[1, :])
    for k, tab in tabs.items():
        err = 100 * tab["err_m"]
        b.step(np.sort(err), 100 * np.arange(1, err.size + 1) / err.size, where="post",
               color=COLOR[k])
        c.plot(tab["t_s"], err, color=COLOR[k])
    b.set(xlabel="error [cm]", ylabel="share of poses [%]", xlim=(0, None), ylim=(0, 102))
    c.set(xlabel="time [s]", ylabel="error [cm]", ylim=(0, None))
    titles([a, b, c], ["Top view", "Error distribution", "Error over time"])
    figure_legend(fig, a, 4)
    save(fig, "d7_sim3")


def d7_loop(gt):
    """LDSO with and without loop closure: path in the last 40 s, error over the flight."""
    keys = ("ldso", "ldso_noloop")
    tabs = {k: table("sim3", k) for k in keys}
    start = max(t["t_s"][-1] for t in tabs.values()) - 40
    fig, (a, b) = plt.subplots(1, 2, figsize=(WIDTH, 2.8), layout="constrained",
                               gridspec_kw={"width_ratios": [1, 1.6]})
    g = gt.timestamps - gt.timestamps[0] >= start
    a.plot(*gt.positions_xyz[g, :2].T, **GT_STYLE)
    for k, tab in tabs.items():
        end = tab["t_s"] >= start
        a.plot(tab["x_m"][end], tab["y_m"][end], color=COLOR[k], label=NAME[k])
        b.plot(tab["t_s"], 100 * tab["err_m"], color=COLOR[k])
        last = tab["t_s"] >= tab["t_s"][-1] - 20
        print(f"{NAME[k]}: mean error over last 20 s {tab['err_m'][last].mean():.3f} m")
    b.axvspan(start, tabs["ldso"]["t_s"][-1], color="0.93", zorder=0)
    a.set(xlabel="x [m]", ylabel="y [m]")
    a.set_aspect("equal", adjustable="datalim")
    b.set(xlabel="time [s]", ylabel="error [cm]", ylim=(0, None))
    titles([a, b], ["Last 40 s, top view", "Error (shaded: last 40 s)"])
    figure_legend(fig, a, 3)
    save(fig, "d7_loop_end")


# --------------------------------------------------------------------------- run screenshots
# Frames picked from scripts/capture_screens.sh (1920x1200 virtual display). Boxes are
# (x0, y0, x1, y1) in screen pixels, fixed by the window positions set in that script.
STAGES = ("early", "middle", "late")
SCREENS = {
    "orbslam": [("camera image", (1040, 0, 1792, 500)), ("map", (180, 90, 1024, 768))],
    "kimera": [("camera image", (0, 0, 752, 480)), ("3-D view", (880, 0, 1420, 500))],
}


def show(ax, img, title):
    ax.imshow(img, interpolation="antialiased")
    ax.set_xticks([])
    ax.set_yticks([])
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(True)
        s.set_color("0.7")
    ax.set_title(title)


def screens():
    for system, panels in SCREENS.items():
        files = [RES / "screens" / f"{system}_{i}.png" for i in (1, 2, 3)]
        if not all(f.exists() for f in files):
            print(f"results/screens/{system}_*.png missing: run scripts/capture_screens.sh")
            continue
        # column widths proportional to width/height, so both images of a row are equally tall
        w = [(b[2] - b[0]) / (b[3] - b[1]) for _, b in panels]
        row = WIDTH * 0.97 / sum(w) + 0.22  # image height plus its title
        fig, axes = plt.subplots(3, 2, figsize=(WIDTH, 3 * row),
                                 gridspec_kw={"width_ratios": w}, layout="constrained")
        for r, f in enumerate(files):
            img = plt.imread(f)
            for c, (label, (x0, y0, x1, y1)) in enumerate(panels):
                show(axes[r, c], img[y0:y1, x0:x1],
                     f"({'abcdef'[2 * r + c]}) {STAGES[r].capitalize()}: {label}")
        save(fig, f"run_{system}", ".png", dpi=300)

    ldso = [RES / "screens" / f"ldso_{i}.png" for i in (1, 2, 3)]
    if all(f.exists() for f in ldso):
        shots = [plt.imread(f) for f in ldso]
        fig, axes = plt.subplots(2, 2, figsize=(WIDTH, 4.9), layout="constrained")
        # input image (bottom-left panel of the viewer) + three stages of the point cloud
        show(axes[0, 0], shots[1][672:960, 180:564], "(a) Input image (middle stage)")
        for k, (ax, img) in enumerate(zip(axes.flat[1:], shots)):
            show(ax, img[50:650, 480:1280], f"({'bcd'[k]}) {STAGES[k].capitalize()}: point cloud")
        save(fig, "run_ldso", ".png", dpi=300)
    else:
        print("results/screens/ldso_*.png missing: run scripts/capture_screens.sh ldso")


def main():
    FIG.mkdir(parents=True, exist_ok=True)
    data.main()
    gt = data.read(RES / "d6" / "data.tum")
    screens()
    d1()
    d6(gt)
    kimera_stats(gt)
    d7(gt)
    d7_loop(gt)


if __name__ == "__main__":
    main()
