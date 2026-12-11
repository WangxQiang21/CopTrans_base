#!/usr/bin/env python3
"""Draw the thesis figures from the frozen assembly inputs and experiment archives."""

import argparse
import gzip
import json
from math import cos, sin
from pathlib import Path
from statistics import median

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Polygon
import numpy as np
from PIL import Image


FONT = FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
PALETTE = ("#17658e", "#ba5226", "#22816d")
CASES = ("PARALLEL_WEST", "INDOOR_S3_E", "YARD_S2_E", "C6")
CASE_NAMES = ("室内并排出发", "室内分散出发", "场院异侧绕行", "场院窄口进场")
STRATEGIES = ("full", "hungarian", "lazy")
METHOD_NAMES = ("全候选分配", "静态匈牙利分配", "按需分配")
FOOTPRINT = (.738, .500)


def archive(root, case, strategy):
    rows = []
    for repeat in (1, 2, 3):
        folder = root / "offline" / case / strategy / str(repeat)
        metric = json.loads((folder / "metrics.json").read_text())
        if metric["status"] == "passed":
            rows.append((metric["duration_s"], folder))
    if not rows:
        return None
    _, selected = min(rows, key=lambda item: abs(item[0] - median(value for value, _ in rows)))
    with gzip.open(selected / "assembly.json.gz", "rt") as stream:
        return json.load(stream)


def footprint(ax, pose, shape, color, *, dashed=False):
    x, y, yaw = pose
    length, width = shape
    base = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * (length / 2, width / 2)
    rotation = np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])
    ax.add_patch(Polygon(base @ rotation.T + (x, y), facecolor="none" if dashed else color,
                         edgecolor=color, linestyle="--" if dashed else "-", linewidth=.65, zorder=4))


def centres(track):
    station = np.linspace(0, 1, 36)
    binomial = np.array([1, 5, 10, 10, 5, 1])
    orders = np.arange(6)
    basis = binomial * station[:, None] ** orders * (1 - station[:, None]) ** (5 - orders)
    values = [basis @ np.array(piece)[:2].T for phase in track["plan"]
              if phase["kind"] == "motion" and phase["mode"] != "S" for piece in phase["pieces"]]
    return np.concatenate(values) if values else np.array([track["start"][:2]])


def draw_layouts(root, figures):
    fig, axes = plt.subplots(2, 2, figsize=(7.1, 5.55), layout="constrained")
    for n, (case, label, ax) in enumerate(zip(CASES, CASE_NAMES, axes.flat, strict=True)):
        spec = json.loads((root / "fixtures" / (case + ".json")).read_text())
        scene = root / "maps" / spec["scenario"] / "map.pgm"
        pixels = np.asarray(Image.open(scene))
        ax.imshow(pixels < 88, cmap=matplotlib.colors.ListedColormap(["#faf9f5", "#646d77"]),
                  extent=(0, pixels.shape[1] * .05, 0, pixels.shape[0] * .05), interpolation="none")
        if case == "C6":
            ax.set(xlim=(11.65, 23.15), ylim=(20.9, 32.0))
            ax.annotate("1.05 m", xy=(17.1, 26.25), xytext=(18.55, 26.25), fontsize=8,
                        arrowprops=dict(arrowstyle="-", color="#efefef", lw=.75), color="white")
        x, y, yaw = spec["reference"]
        footprint(ax, (x + .5 * cos(yaw), y + .5 * sin(yaw), yaw), (1.95, 2.70), "#27313a", dashed=True)
        for j, (forward, offset) in enumerate(((0., -1.), (1., 0.), (0., 1.)), 1):
            dock_x = x + forward * cos(yaw) - offset * sin(yaw)
            dock_y = y + forward * sin(yaw) + offset * cos(yaw)
            ax.scatter(dock_x, dock_y, ec="#553c16", fc="#f9d68d", marker="s", s=8, zorder=5, linewidth=.5)
        assembly = archive(root, case, "lazy")
        for i, (pose, color) in enumerate(zip(spec["vehicle_starts"], PALETTE, strict=True), 1):
            x0, y0, yaw0 = pose
            footprint(ax, pose, FOOTPRINT, color)
            ax.annotate(str(i), (x0, y0), xytext=(0, 4 if i == 1 else -9), textcoords="offset points",
                        ha="center", fontsize=8, color=color, weight="bold", zorder=6)
            if assembly:
                xy = centres(assembly["tracks"][str(i)])
                ax.plot(*xy.T, color=color, linewidth=.85, alpha=.93)
        ax.set_title(f"({chr(97+n)}) {label}", fontproperties=FONT, fontsize=10, pad=3)
        ax.set_xlabel("$x$ / m", fontsize=8, labelpad=0)
        ax.set_ylabel("$y$ / m", fontsize=8, labelpad=0)
        ax.tick_params(labelsize=7, length=2, pad=1)
        ax.set_aspect("equal")
    fig.savefig(figures / "assembly-layouts.pdf")
    plt.close(fig)


def draw_timeline(root, figures):
    fig, ax = plt.subplots(figsize=(6.9, 3.15), layout="constrained")
    positions = {"full": [8, 7, 6], "hungarian": [4.6, 3.6, 2.6], "lazy": [2, 1, 0]}
    y_labels = []
    ticks = []
    for strategy, name in zip(STRATEGIES, METHOD_NAMES, strict=True):
        raw = archive(root, "C6", strategy)
        if raw is None:
            at = 4.
            ax.axhline(5.25, color="#d5dce0", linewidth=.65)
            ax.text(.4, at, f"{name}　固定配对 (2, 1, 3)，未获得可执行时序",
                    ha="left", va="center", fontproperties=FONT, fontsize=9, color="#6b4330")
            ax.axhline(2.75, color="#d5dce0", linewidth=.65)
            continue
        for i, y in enumerate(positions[strategy], 1):
            track = raw["tracks"][str(i)]
            delay = track["delay_s"]
            if delay > 0.0:
                ax.barh(y, delay, height=.62, left=0, color="#d9e0e4")
            elapsed = delay
            for index, phase in enumerate(track["plan"]):
                width = phase["duration"]
                if phase["kind"] != "motion":
                    style = dict(color="#f0bd5c")
                else:
                    style = dict(color=PALETTE[i-1], hatch="///" if index == track.get("retimed_phase") else None,
                                 edgecolor="white", linewidth=.35)
                ax.barh(y, width, height=.62, left=elapsed, **style)
                elapsed += width
            ax.text(elapsed + .18, y, f"{elapsed:.2f}", ha="left", va="center", fontsize=8)
            ticks.append(y)
            y_labels.append(f"{name if i == 2 else ''}　车 {i} → 点 {raw['assignment'][str(i)]}")
    ax.set(yticks=ticks, xlim=(0, 43), ylim=(-.57, 8.55))
    ax.set_yticklabels(y_labels, fontproperties=FONT, fontsize=8.5)
    ax.set_xlabel("计划时间 / s", fontproperties=FONT, fontsize=9)
    ax.tick_params(axis="x", labelsize=8)
    ax.tick_params(axis="y", length=0)
    ax.set_axisbelow(True)
    ax.grid(axis="x", color="#dde3e7", linewidth=.6)
    legend = [Patch(color="#d9e0e4", label="放行等待"), Patch(color="#f0bd5c", label="停稳准备"),
              Line2D([0], [0], color=PALETTE[0], linewidth=5, label="运动"),
              Patch(facecolor=PALETTE[0], edgecolor="white", hatch="///", label="调整速度的运动段")]
    ax.legend(handles=legend, loc="upper center", ncol=4, bbox_to_anchor=(.50, 1.15),
              frameon=False, prop=FontProperties(fname=FONT.get_file(), size=8))
    fig.savefig(figures / "assembly-corridor-timing.pdf")
    plt.close(fig)


def draw_camera_panels(root, figures):
    frame_path = root / "gazebo-frames"
    metadata = json.loads((frame_path / "frames.json").read_text())
    fig, axes = plt.subplots(3, 1, figsize=(6.75, 8.25), constrained_layout=True)
    labels = ("并排起步", "装载区近距通行", "三车对位停稳")
    for n, (ax, row, label) in enumerate(zip(axes, metadata["frames"], labels, strict=True)):
        image = np.asarray(Image.open(frame_path / row["image"]))
        h, w = image.shape[:2]
        # The original overhead camera is aligned with the map axes.
        scale = w / (2.0 * 20.6 * np.tan(1.03 / 2.0))
        ax.imshow(image)
        for i, pos in row["poses"].items():
            px, py = w / 2 + (pos[0] - 10.0) * scale, h / 2 - (pos[1] - 19.55) * scale
            ax.annotate(i, (px, py), (11, 0 if n == 0 else (8 if int(i) % 2 else -8)),
                        textcoords="offset points",
                        fontsize=9, ha="left", va="center", weight="bold", color=PALETTE[int(i) - 1],
                        bbox=dict(boxstyle="circle,pad=.19", fc="white", ec="none", alpha=.94),
                        arrowprops=dict(arrowstyle="-", color="white", lw=.8))
        ax.set_xlim(63, 1265)
        ax.set_ylim(557, 54)
        ax.axis("off")
        t = max(0., row["time_s"])
        ax.set_title(f"({chr(97+n)}) {label}  $t={t:.2f}$ s", fontproperties=FONT, fontsize=9.5)
    fig.savefig(figures / "assembly-gazebo-frames.pdf", dpi=200)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", type=Path)
    parser.add_argument("figures", type=Path)
    args = parser.parse_args()
    args.figures.mkdir(parents=True, exist_ok=True)
    draw_timeline(args.experiment, args.figures)
    draw_camera_panels(args.experiment, args.figures)
    draw_layouts(args.experiment, args.figures)


if __name__ == "__main__":
    main()
