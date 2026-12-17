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

"""Run independent trials and compare their summaries in one CSV."""

import argparse
import copy
import csv
import itertools
import os
from pathlib import Path
import re
import subprocess

from ament_index_python.packages import get_package_prefix
import yaml


def sweep(value):
    key, _, numbers = value.partition("=")
    if not key or not numbers:
        raise argparse.ArgumentTypeError("Use path.to.field=a,b,c")
    return key.split("."), [yaml.safe_load(n) for n in numbers.split(",")]


def heatmaps(directory, rows, axes, sweeps):
    """One matrix per input and fixed combination of other sweep parameters."""
    from matplotlib.figure import Figure
    from matplotlib.patches import Patch
    from matplotlib.patches import Rectangle

    palette = {
        "passed": "#70ccac",
        "completed": "#a6dba0",
        "yielded_and_passed": "#76b7e5",
        "stopped": "#fdd481",
        "rejected": "#d8b4ef",
        "timeout": "#bdcbd4",
        "collision": "#ff7d78",
        "skipped": "#c5b6a8",
        "invalid": "#fa9e75",
        "mixed": "#e6e7ed",
        "error": "#bbbbbb",
    }
    x, y = axes
    groups = {}
    for row in rows:
        key = tuple((k, row[k]) for k in ["scenario", *sweeps] if k not in axes)
        groups.setdefault(key, {}).setdefault((row[x], row[y]), []).append(row)
    for index, (key, cells) in enumerate(groups.items()):
        xs, ys = sweeps[x], sweeps[y]
        fig = Figure(figsize=(max(8, len(xs) * 1.1), max(4, len(ys) * 0.7 + 2.3)),
                     layout="constrained")
        ax = fig.subplots()
        ax.set(xlim=(0, len(xs)), ylim=(0, len(ys)), xlabel=x, ylabel=y)
        ax.set_xticks([i + 0.5 for i in range(len(xs))], xs)
        ax.set_yticks([j + 0.5 for j in range(len(ys))], ys)
        ax.tick_params(length=0)
        used = set()
        for (a, b), trials in cells.items():
            outcomes = {r.get("outcome", "error") for r in trials}
            outcome = next(iter(outcomes)) if len(outcomes) == 1 else "mixed"
            used.add(outcome)
            i, j = xs.index(a), ys.index(b)
            ax.add_patch(Rectangle((i, j), 1, 1, facecolor=palette[outcome], ec="white", lw=2))
            passed = sum(r["passed"] for r in trials)
            ax.text(i + 0.5, j + 0.5, f"{passed}/{len(trials)}", ha="center", va="center")
        title = "   ·   ".join(f"{k} = {v}" for k, v in key)
        ax.set_title(f"{title}\nChecks passed / trials", pad=14)
        handles = [Patch(color=palette[k], label=k.replace("_", " ")) for k in sorted(used)]
        ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.22),
                  ncol=min(4, len(used)), frameon=False)
        fig.savefig(directory / f"outcomes_{index:03d}.png", dpi=140)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenarios", type=Path, nargs="+")
    parser.add_argument("--sweep", type=sweep, action="append", default=[])
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=1)
    for key in ["params-yaml", "simulator-yaml", "vehicle-info-yaml"]:
        parser.add_argument("--" + key, type=Path)
    parser.add_argument("--heatmap", nargs=2, metavar=("X", "Y"), help="Two swept fields")
    args = parser.parse_args()
    sweeps = {".".join(path): values for path, values in args.sweep}
    if len(sweeps) != len(args.sweep):
        parser.error("Duplicate sweep field")
    if args.heatmap and (len(set(args.heatmap)) != 2 or not set(args.heatmap) <= sweeps.keys()):
        parser.error("--heatmap needs two different --sweep fields")
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    pkg = "autoware_mppi_optimizer"
    command = [Path(get_package_prefix(pkg)) / "lib" / pkg / "mppi_scenario_sim"]
    for key in ["params_yaml", "simulator_yaml", "vehicle_info_yaml"]:
        if getattr(args, key):
            command.extend(["--" + key.replace("_", "-"), getattr(args, key)])

    labels = [source.stem for source in args.scenarios]
    if len(set(labels)) != len(labels):
        paths = [source.absolute() for source in args.scenarios]
        parent = Path(os.path.commonpath([path.parent for path in paths]))
        labels = [path.relative_to(parent).with_suffix("").as_posix() for path in paths]

    rows = []
    for source, label in zip(args.scenarios, labels):
        slug = re.sub(r"[^A-Za-z0-9_-]+", "_", label)
        scenario = yaml.safe_load(source.read_text())
        for settings in itertools.product(*(v for _, v in args.sweep)):
            trial = copy.deepcopy(scenario)
            fields = {}
            for (keys, _), value in zip(args.sweep, settings):
                node = trial
                for key in keys[:-1]:
                    node = node[int(key)] if isinstance(node, list) else node.setdefault(key, {})
                node[int(keys[-1]) if isinstance(node, list) else keys[-1]] = value
                fields[".".join(keys)] = value
            for repeat in range(args.repeat):
                folder = args.out_dir / f"{len(rows):04d}_{slug}"
                folder.mkdir(parents=True, exist_ok=False)
                config = folder / "scenario.yaml"
                config.write_text(yaml.safe_dump(trial))
                with (folder / "run.log").open("w") as log:
                    run = subprocess.run(
                        [*command, "--scenario", config, "--out-dir", folder],
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        check=False,
                    )
                summary = folder / "summary.yaml"
                result = yaml.safe_load(summary.read_text()) if summary.exists() else {}
                passed = run.returncode == 0 and result.get("passed") is True
                print(folder, "PASS" if passed else "FAIL", result.get("outcome", "error"), flush=True)
                for name, distances in result.pop("objects", {}).items():
                    for metric, distance in distances.items():
                        result[f"objects.{name}.{metric}"] = distance
                rows.append(dict(result, **fields, scenario=label, trial=folder.name,
                                 repeat=repeat, passed=passed, exit_code=run.returncode))
    with (args.out_dir / "comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=sorted(set().union(*rows)))
        writer.writeheader()
        writer.writerows(rows)
    if args.heatmap:
        heatmaps(args.out_dir, rows, args.heatmap, sweeps)
    if any(row["exit_code"] not in (0, 1) or "outcome" not in row for row in rows):
        return 2
    return 0 if all(row["passed"] for row in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
