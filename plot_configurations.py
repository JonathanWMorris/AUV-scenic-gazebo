"""Plot the sampled cable and initial AUV pose for every recorded trial."""

import argparse
import csv
from collections import Counter
from pathlib import Path

from matplotlib.collections import LineCollection
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
import numpy as np


def cable_vertices(row):
    # Reconstruct setup_scene.scenic's 20 half-metre sections in world coordinates.
    along = np.arange(20) / 20
    peak = float(row.get("cablePeakFraction", 0.5))  # Older batches used a centered bend.
    phase = along * (1 - peak) / (along * (1 - peak) + (1 - along) * peak)
    yaw = float(row["cableStartYaw"]) + float(row["cableBend"]) * np.sin(2 * np.pi * phase)
    # Scenic yaw zero points along +Y and positive yaw turns toward -X.
    spans = 0.5 * np.column_stack((-np.sin(yaw), np.cos(yaw)))
    start = [-4.0, float(row["cableStartY"])]
    return start + np.vstack(([0, 0], np.cumsum(spans, axis=0)))


def plot_configurations(csv_path):
    with csv_path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    fig = Figure(figsize=(9, 8))
    ax = fig.subplots()
    fig.subplots_adjust(left=0.10, right=0.97, top=0.83, bottom=0.16)
    fig.suptitle("Cable inspection outcomes by starting layout",
                 x=0.10, y=0.97, ha="left", fontsize=20, fontweight="bold")
    scope = " · partial batch" if csv_path.name == "trials.partial.csv" else ""
    fig.text(0.10, 0.90, f"{len(rows)} recorded trials{scope}\n"
             "Lines trace the cables. Arrows show where each AUV started and which way it faced.")
    ax.set(xlim=(-11, 11), ylim=(-9, 9), aspect="equal", xlabel="World X (m)", ylabel="World Y (m)")
    ax.set_xticks(np.arange(-10, 11, 2))
    ax.set_yticks(np.arange(-8, 9, 2))
    ax.grid(color="#e4e9ec", linewidth=0.7)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    palette = {"pass": "#0072b2", "counterexample": "#c34f0d"}
    counts = Counter(row["verdict"] for row in rows)
    if rows:
        colors = [palette[row["verdict"]] for row in rows]
        ax.add_collection(LineCollection([cable_vertices(row) for row in rows],
                                         colors=colors, linewidths=0.8, alpha=0.23))
        x, y, yaw = np.array([[r["auvX"], r["auvY"], r["auvYaw"]] for r in rows], dtype=float).T
        # Every arrow has the same world-space length. Its direction shows
        # initial heading, its tail marks the spawn, and its color gives the verdict.
        ax.quiver(x, y, -np.sin(yaw), np.cos(yaw), color=colors, angles="xy",
                  scale_units="xy", scale=1.25, width=0.0026, pivot="tail", zorder=3)
    handles = [Line2D([], [], color=palette[key], lw=3, label=f"{label} ({counts[key]})")
               for key, label in (("pass", "Pass · full coverage"), ("counterexample", "Fail · incomplete coverage"))]
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.035),
               ncols=2, frameon=False)
    output = csv_path.with_name("pass-fail-layouts.png")
    fig.savefig(output, dpi=180)
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="combined trials.csv or trials.partial.csv")
    print(plot_configurations(parser.parse_args().csv))
