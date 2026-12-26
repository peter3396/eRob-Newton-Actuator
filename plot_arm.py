"""Plot the two command paths and J2 traces from two complete run_arm.py --out files."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

from score_arm import samples


def chart(inputs, out):
    navy, blue, red, dim = "#142e44", "#007c98", "#c64b27", "#465d6c"
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 11,
            "text.color": navy,
            "axes.labelcolor": dim,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": "#bbcad4",
            "ytick.color": dim,
            "xtick.color": dim,
        }
    )
    fig = plt.figure(figsize=(13, 8.0))
    fig.text(0.045, 0.935, "Six-axis eRob arm in Newton", size=22, weight="bold")
    fig.text(0.045, 0.894, "J2 response to simultaneous motion of all six joints", size=12, color=dim)
    fig.legend(
        [Line2D([], [], color=blue, lw=2.3), Line2D([], [], color=red, ls="", marker="o", ms=4.7)],
        ["OEM simulation", "Hardware"],
        ncol=2,
        loc="upper right",
        bbox_to_anchor=(0.966, 0.955),
        frameon=False,
    )
    for idx, (name, fn) in enumerate(zip(("Mecha", "Wave"), inputs, strict=True)):
        folder = Path(__file__).resolve().parent / "examples" / f"pattern_{idx + 1}"
        with np.load(folder / "target.npz") as target, np.load(fn) as sim:
            if int(sim["case"]) != idx + 1:
                raise ValueError("Supply pattern 1 followed by pattern 2")
            _, t, _, pred, obs, ref = next(row for row in samples(folder, sim) if row[0] == 1)
            segment = target["stroke_id"]
            plane = (target["tcp_m"] - target["canvas_center_m"]) @ target["frame"] * 1000.0
            y = 0.51 - idx * 0.397
            fig.text(
                0.045,
                y + 0.312,
                f"{idx + 1}   {name}   /   {target['time_s'][-1]:g} s",
                size=15,
                weight="bold",
            )
            art = fig.add_axes([0.039, y - 0.012, 0.212, 0.300])
            valid = segment >= 0
            run = valid & np.r_[True, np.diff(segment) != 0]
            for sidx in np.flatnonzero(run):
                rest = np.flatnonzero(segment[sidx:] != segment[sidx])
                stop = sidx + int(rest[0]) if len(rest) else len(segment)
                path = plane[sidx:stop]
                art.plot(path[:, 0], path[:, 1], lw=0.9, color=navy)
            art.set_aspect("equal")
            art.axis("off")
            fig.text(0.145, y - 0.043, "Target path", ha="center", color=dim, size=10)
            with np.load(folder / "real_measurement.npz") as obs_file:
                duration = float(obs_file["duration_s"])
            # A repeatable selection rule, independent of the prediction error.
            start = min(max(0.0, np.floor(t[np.argmax(np.abs(obs[:, 2]))] * 2) / 2 - 0.5), duration - 1.5)
            window = (t >= start) & (t <= start + 1.5)
            for col in range(2):
                ax = fig.add_axes([0.322 + 0.356 * col, y + 0.016, 0.302, 0.245])
                if col == 0:
                    p, r = pred[:, 0] - ref, obs[:, 0] - ref
                    title = "Load angle − recorded setpoint (count)"
                else:
                    p, r = pred[:, 2], obs[:, 2]
                    title = "Current (A)"
                ax.set_title(title, fontsize=11, loc="left", pad=9, color=navy, weight="bold")
                ax.plot(t[window], p[window], color=blue, lw=1.85, zorder=2)
                ax.plot(
                    t[window], r[window], color=red, marker="o", linestyle="", ms=3.3, alpha=0.9, zorder=3
                )
                ax.set_xlim(start, start + 1.5)
                ax.set_xticks(np.linspace(start, start + 1.5, 6))
                ax.yaxis.set_major_locator(MaxNLocator(5))
                ax.set_xlabel("Command time (s)", labelpad=4)
                ax.grid(color="#e0e8ee", linewidth=0.75)
    fig.text(
        0.045,
        0.026,
        "Each window includes the largest absolute measured J2 current. Both traces use the recorded sample times.",
        color=dim,
        fontsize=10,
    )
    fig.savefig(out, dpi=170, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("first", type=Path)
    p.add_argument("second", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    chart([args.first, args.second], args.output)
