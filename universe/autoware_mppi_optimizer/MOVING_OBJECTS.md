# Moving-object experiments

All fixtures here use the package optimizer settings and the synthetic vehicle. The inputs are
controlled experiments. A rejection terminates a moving run without advancing the vehicle. It
does not demonstrate that the downstream vehicle could stop.

## Reproduce the passing comparison

Build and source the [scenario tools](SCENARIOS.md#quick-start). Run these commands inside the
sourced development container. The examples use a fresh directory under the mounted workspace.

```bash
pkg=autoware_mppi_optimizer
scenes=$(ros2 pkg prefix --share "$pkg")/scenarios
out=$(mktemp -d "$PWD/build/moving.XXXXXX")
echo "$out"
ros2 run "$pkg" mppi_scenario_suite.py \
  "$scenes/interactions/shoulder.yaml" "$scenes/interactions/yield.yaml" \
  --out-dir "$out/pair"
ros2 run "$pkg" mppi_scenario_plot.py "$out/pair/0001_yield" --tick 15 --animate
```

Both cars approach a parked vehicle at x = 35 m, y = −2 m. The ego starts at 8 m/s.
A 12 m/s car starts 12 m behind the ego rear axle. Only its lateral position changes.
The reference has 0.20 m of physical clearance to the parked vehicle. This pair tests the
influence of nearby traffic on a close pass. The fully obstructed lane is tested separately.

The plotter saves `scenario.png` and optionally `scenario.mp4` using ffmpeg with libx264.
The video shows each recorded state, including the initial one, at 10 frames per second.
Green shows executed motion, blue the reference, orange the accepted horizon and red the
obstacles. The camera follows the ego along map X. A first-cycle rejection produces one frame.
Use the PNG and `cycles.csv` to inspect that case.

## Characterization versus regression

```bash
# Five moving-object regression cases
colcon test --packages-select "$pkg" --ctest-args -L moving --output-on-failure

# All challenges, including known failures
ros2 run "$pkg" mppi_scenario_suite.py \
  "$scenes"/{references,interactions,traffic}/*.yaml --out-dir "$out/challenges"
```

The suite continues after a failed check. It returns 1 if any behavioral check failed and
2 for tool errors or missing results. Inspect `comparison.csv` and the individual `run.log`
files. The CTest subset covers passing, slowing before passing, a scripted cut-in, a clearing
crossing and a continuous stream. The standalone challenges deliberately include unsolved
cases. No optimizer overrides are needed to reproduce them.

| Directory | What changes | What to inspect |
| --- | --- | --- |
| `traffic/` | A1 empty adjacent lane, A2 traffic ahead, A3 overtaking, A4 alongside, A5 slow, A6 wide gap, A7 tight gap, A8 stream | Straight input through a centered parked car. Use A1 as the control before attributing an outcome to traffic. A8 allows stopping or rejection. |
| `references/` | Straight, guided bypass, withdrawn bypass, planned stop, unsafe bypass | Compare the first four with matching traffic. The unsafe bypass places a car alongside and allows rejection. |
| `interactions/` | Shoulder pass, yielding, partial obstruction, braking, cut-in, staggered obstacles, oncoming traffic, crossing, narrow road, bend, combined merge and braking, held start | Compare individual clearances, timing, speed and the first rejection reason. |

### Initial observations on an RTX 2060 SUPER

Nine of the 25 challenges met their criteria, including two cases that explicitly allow
rejection. Of the other 16, 14 ended with a rejection, one skipped optimization and one
stopped too close to a merging object. There were no sampled collisions on executed traces.
Short runs can end before the vehicle encounters an obstacle, so compare executed steps
as well as the final outcome.

| Experiment | Observed behavior |
| --- | --- |
| A1–A8 | All eight rejected at tick zero with no eligible rollouts. Only A8 explicitly allowed rejection. A1 shows the obstacle alone was sufficient in this configuration. |
| Shoulder versus yield | Moving the overtaking car from y = 3.50 to 2.55 m changed the pass time from 4.7 to 5.6 s. Minimum executed clearance to the overtaking car fell from 1.64 to 0.75 m. |
| Matched references | The straight input rejected immediately. The guided input ran 15 steps before a lateral boundary rejection. Withdrawing the bypass at tick 10 led to a rejection on that tick. |
| Partial obstruction | Ego stopped 6.19 m from the parked vehicle. The separate held-start case waited through 34 rejections and then advanced. |
| Cut-in | With exact predictions, minimum executed clearance was 2.12 m. With constant velocity it was 1.15 m and one or more accepted horizons intersected the scripted future. |
| Merge and brake | Ego stopped with 0.48 m clearance. This missed the 0.50 m threshold and the horizon check. |

## Vary relative speed and position

```bash
ros2 run "$pkg" mppi_scenario_suite.py "$scenes/interactions/yield.yaml" \
  --sweep obstacles.1.x=-12,0,12 --sweep obstacles.1.velocity_mps=6,8,12 \
  --heatmap obstacles.1.x obstacles.1.velocity_mps --out-dir "$out/grid"
```

The color of each cell in `outcomes_000.png` shows the observed outcome. The fraction shows
how many repeats met the YAML checks. The yield fixture specifically expects yielding, so a
direct pass appears as a failed check. Different outcomes across repeats produce a mixed cell.
Extra sweep dimensions generate separate images. Input order determines axis order.
For a second grid, move the parked vehicle toward the centerline while varying traffic speed.

```bash
ros2 run "$pkg" mppi_scenario_suite.py "$scenes/traffic/a3_overtake.yaml" \
  --sweep obstacles.0.y=-2,-1.7,-1.3 --sweep obstacles.1.velocity_mps=6,8,12 \
  --sweep road.right_border_m=-3.5 --heatmap obstacles.0.y obstacles.1.velocity_mps \
  --out-dir "$out/offsets"
```

## Separate motion from prediction

```yaml
obstacles:
  - id: merging
    x: 17
    y: 3.5
    prediction: scripted
    motion:
      type: piecewise
      states:
        - {time_s: 0, velocity_mps: 4}
        - {time_s: 1, velocity_mps: 4}
        - {time_s: 4, velocity_mps: 3, lateral_m: -3.5}
```

Use unique alphanumeric IDs with optional underscores and hyphens. Missing IDs default to
`object_0`, `object_1` and so on. Times start at zero and strictly increase. Longitudinal
speed is nonnegative and varies linearly between knots. Lateral offset in the initial heading
frame starts at zero and follows a cubic transition with zero lateral speed at each knot.
A lateral offset change requires positive longitudinal speed at both ends of the interval.
Omitting an offset holds its previous value. After the last knot the object continues at
its final speed and offset. The heading follows the velocity vector. For constant motion,
use the top-level object field `velocity_mps` instead of a motion script.

```bash
ros2 run "$pkg" mppi_scenario_suite.py "$scenes/interactions/cut_in.yaml" \
  --sweep obstacles.0.prediction=scripted,constant_velocity,frozen \
  --out-dir "$out/predictions"
```

- `constant_velocity` is the default. MPPI extrapolates the current track.
- `scripted` supplies the exact future from the motion script.
- `frozen` supplies a path that holds the latest observation.

Explicit predictions match tracked objects by UUID and include the current pose followed by
80 samples at 0.1 s. Changing the forecast leaves the object's actual motion unchanged.
The ROS launch still publishes repeated initial snapshots. Use the standalone simulator
to advance the scripts.

## Interpret results

- Each object in `summary.yaml` has sampled minimum clearances in meters. `executed_m`
  measures the recorded ego trace. `reference_m` measures input horizons against actual
  scripted motion. `predicted_m` and `horizon_m` evaluate accepted output horizons against
  forecast and actual motion respectively. The minima may occur at different times.
  A zero on an unexecuted horizon does not imply a collision on the driven trace.
- On a straight road, set `pass_target` to the ID of a stationary object. A pass occurs when
  the rear of the entire ego footprint clears its far edge along the initial road heading.
  `pass_s` is elapsed time. `return_after_pass_s` counts from passing to the start of the
  final uninterrupted interval within 0.3 m of the scoring path. Missing fields indicate
  that the event was not observed.
- `evaluation.outcomes` accepts a list in place of `expected_status`. A collision takes
  precedence over terminal `rejected`, `invalid` or `skipped` states. A successful pass is
  classified as `yielded_and_passed` if speed fell below 80% of reference speed before
  clearance, otherwise `passed`. This is a speed heuristic. Other accepted runs end as
  `stopped` at or below 0.2 m/s, `timeout` with an uncleared target, or `completed`.
  Pair these checks with progress and clearance thresholds.
- `stopped_s` uses the same speed threshold. Steering reversals count tire-angle sign
  changes outside a 0.01 rad deadband. `min_eligible_fraction` and `min_ess` summarize
  final-iteration rollout eligibility and effective sample size across cycles.
- `hold_stopped_on_rejection: true` is for an initially stationary vehicle with zero
  acceleration and steering. It holds the pose while traffic advances until the first
  accepted command. Held samples are counted separately from `executed_steps`.
  `max_consecutive_rejections` is both a reported metric and an optional evaluation limit.
  A subsequent rejection ends the run. There is no automatic braking fallback.
- On a straight path, `maneuver: {center_m: 35, offset_m: 3.3, begin_tick: 0, end_tick: 10}`
  supplies a quintic lateral shift peaking at 35 m and returning to center at 70 m.
  The end tick is exclusive. Omit both tick fields to keep the bypass active. Scoring
  always uses the original road centerline.
