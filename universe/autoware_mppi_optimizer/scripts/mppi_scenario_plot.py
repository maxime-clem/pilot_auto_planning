#!/usr/bin/env python3
# Copyright 2026 TIER IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Render the actual plant trace and one optimization horizon without a display."""

import argparse
import csv
import math
from pathlib import Path

from matplotlib.figure import Figure
from matplotlib.patches import Polygon


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--tick", type=int, default=0)
    args = parser.parse_args()
    with (args.directory / "plant.csv").open() as stream:
        plant = list(csv.DictReader(stream))
    with (args.directory / "horizons.csv").open() as stream:
        frame = [row for row in csv.DictReader(stream) if int(row["tick"]) == args.tick]
    if not frame:
        parser.error("No horizon for the selected tick")

    def series(rows, field):
        return [float(row[field]) for row in rows]

    single_frame = len(plant) <= 2
    fig = Figure(figsize=(12, 6 if single_frame else 9), layout="constrained")
    if single_frame:
        xy, speed = fig.subplots(2, height_ratios=[2, 1])
        times = [0.1 * step for step in series(frame, "step")]
        speed.plot(times, series(frame, "ref_v"), "--", label="Reference")
        speed.plot(times, series(frame, "v"), label="Output")
        speed.set(xlabel="Time from ego state (s)", ylabel="Speed (m/s)")
    else:
        xy, errors, motion, steering = fig.subplots(4, height_ratios=[2, 1, 1, 1])
        times = series(plant, "t")
        for axis, field, label in [
            (errors, "lateral_error", "Cross-track (m)"),
            (errors, "heading_error", "Heading error (rad)"),
            (motion, "v", "Speed (m/s)"),
            (motion, "accel", "Acceleration (m/s²)"),
            (steering, "steer", "Tire angle (rad)"),
            (steering, "steer_cmd", "Command (rad)"),
        ]:
            axis.plot(times, series(plant, field), label=label)
        steering.set_xlabel("Time (s)")
    xy.plot(series(frame, "ref_x"), series(frame, "ref_y"), "--", label="Reference")
    xy.plot(series(frame, "x"), series(frame, "y"), label="Output / " + frame[0]["status"])
    xy.plot(
        series(plant, "x"), series(plant, "y"), marker="o" if single_frame else None, label="Executed"
    )
    with (args.directory / "geometry.csv").open() as stream:
        for row in csv.DictReader(stream):
            x, y = float(row["x"]), float(row["y"])
            if row["type"] == "border":
                xy.plot([x, float(row["x1"])], [y, float(row["y1"])], color="0.4")
                continue
            angle = float(row["yaw"])
            c, s = math.cos(angle), math.sin(angle)
            length, width = float(row["length"]), float(row["width"])
            speed = float(row["v"])
            x += args.tick * 0.1 * speed * c
            y += args.tick * 0.1 * speed * s
            corners = [
                (x + c * u * length / 2 - s * v * width / 2, y + s * u * length / 2 + c * v * width / 2)
                for u, v in [(1, 1), (1, -1), (-1, -1), (-1, 1)]
            ]
            xy.add_patch(Polygon(corners, color="tab:red", alpha=0.5))
            horizon = 0.1 * len(frame) * speed
            xy.plot([x, x + horizon * c], [y, y + horizon * s], ":", color="tab:red")
    xy.set(xlabel="Map X (m)", ylabel="Map Y (m)", title=f"MPPI at tick {args.tick}")
    xy.set_aspect("equal", adjustable="datalim")
    extent = series(frame, "ref_x") + series(frame, "x") + series(plant, "x")
    xy.set_xlim(min(extent) - 3, max(extent) + 3)
    for axis in fig.axes:
        axis.legend()
        axis.grid(alpha=0.25)
    fig.savefig(args.directory / "scenario.png", dpi=140)


if __name__ == "__main__":
    main()
