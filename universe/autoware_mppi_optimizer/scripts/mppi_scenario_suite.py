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
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import yaml


def sweep(value):
    key, _, numbers = value.partition("=")
    if not key or not numbers:
        raise argparse.ArgumentTypeError("Use path.to.field=a,b,c")
    return key.split("."), [yaml.safe_load(n) for n in numbers.split(",")]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenarios", type=Path, nargs="+")
    parser.add_argument("--sweep", type=sweep, action="append", default=[])
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--repeat", type=int, default=1)
    for key in ["params-yaml", "simulator-yaml", "vehicle-info-yaml"]:
        parser.add_argument("--" + key, type=Path)
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    pkg = "autoware_mppi_optimizer"
    command = [Path(get_package_prefix(pkg)) / "lib" / pkg / "mppi_scenario_sim"]
    for key in ["params_yaml", "simulator_yaml", "vehicle_info_yaml"]:
        if getattr(args, key):
            command.extend(["--" + key.replace("_", "-"), getattr(args, key)])

    rows = []
    for source in args.scenarios:
        scenario = yaml.safe_load(source.read_text())
        for settings in itertools.product(*(v for _, v in args.sweep)):
            trial = copy.deepcopy(scenario)
            fields = {}
            for (keys, _), value in zip(args.sweep, settings):
                node = trial
                for key in keys[:-1]:
                    node = node[int(key)] if isinstance(node, list) else node.setdefault(key, {})
                node[keys[-1]] = value
                fields[".".join(keys)] = value
            for repeat in range(args.repeat):
                folder = args.out_dir / f"{len(rows):04d}_{source.stem}"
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
                print(folder, "PASS" if passed else "FAIL")
                rows.append(dict(result, **fields, trial=folder.name, repeat=repeat, passed=passed))
    with (args.out_dir / "comparison.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=sorted(set().union(*rows)))
        writer.writeheader()
        writer.writerows(rows)
    return 0 if all(row["passed"] for row in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
