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
from pathlib import Path

from matplotlib.figure import Figure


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

    fig = Figure(figsize=(12, 9), layout="constrained")
    xy, errors, motion, steering = fig.subplots(4, height_ratios=[2, 1, 1, 1])
    xy.plot(series(frame, "ref_x"), series(frame, "ref_y"), "--", label="Reference")
    xy.plot(series(frame, "x"), series(frame, "y"), label="Output / " + frame[0]["status"])
    xy.plot(series(plant, "x"), series(plant, "y"), label="Executed")
    xy.set(xlabel="Map X (m)", ylabel="Map Y (m)", title=f"MPPI at tick {args.tick}")
    xy.axis("equal")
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
    for axis in fig.axes:
        axis.legend()
        axis.grid(alpha=0.25)
    steering.set_xlabel("Time (s)")
    fig.savefig(args.directory / "scenario.png", dpi=140)


if __name__ == "__main__":
    main()
