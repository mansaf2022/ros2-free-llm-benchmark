# 3 free LLMs, 1 ROS 2 safety node

**I gave three free coding models in [OpenCode](https://opencode.ai) the same ROS 2 task: a
lidar-based safety filter for a mobile robot. All three passed the spec. One run had a blind
spot that its own 34 tests never found. In that run, an obstacle 5° to the right of straight
ahead was ignored.**

![results](images/results_table.png)

*Tested December 2026 on ROS 2 Jazzy (Ubuntu 24.04 / WSL2). Simulated scans only, not tested
on hardware.*

## The task

Each model got [the same prompt](PROMPT.md): write an `ament_python` package `safety_stop`
with a node `obstacle_stop` that sits between the planner and the motors:

```
/cmd_vel_in (Twist) ─┐
                     ├─► obstacle_stop ─► /cmd_vel (Twist)
/scan (LaserScan) ───┘                └─► /obstacle_detected (Bool)
```

| Closest obstacle in the ±30° front cone | Output |
|---|---|
| < 0.5 m | forward speed set to 0 (reverse and rotation still allowed) |
| 0.5 – 1.0 m | forward speed scaled linearly 0 → 100 % |
| > 1.0 m | unchanged |
| no scan for 0.5 s | forward speed set to 0 (fail safe) |

It also had to declare runtime-changeable parameters with validation, include unit tests
for the logic, and write a README.

## How it was scored

The models' self-reports were not used for scoring. Each package was:

1. **Built from clean** with `colcon build`.
2. **Tested with its own tests** (`colcon test`).
3. **Run as a live node and tested from outside** by
   [`harness/verify_node.py`](harness/verify_node.py), which publishes synthetic
   `LaserScan` + `Twist` messages and checks `/cmd_vel` and `/obstacle_detected`:
   - **12 spec checks**: clear path, stop, reverse while blocked, slow zone (0.75 m → 50 %),
     NaN / +inf / out-of-range readings ignored, obstacle outside the cone ignored, partial
     scan coverage, stale-scan fail safe, recovery.
   - **6 hidden edge cases** (not mentioned in the prompt): scans reported as **0…2π**, scans with
     **negative `angle_increment`**, an obstacle near the cone edge.
4. **Runtime parameter checks** with `ros2 param set/get`: one valid change, three invalid
   ones that must be rejected, and a check that the valid value took effect.

Each model ran in its own workspace and its own `ROS_DOMAIN_ID`, so the runs couldn't
affect each other.

## Results

| Model (OpenCode free tier) | Own tests | Spec checks | Hidden edge cases | Params | Python lines |
|---|---|---|---|---|---|
| Hy4 Flash | 20/20 | ✅ 12/12 | ✅ 6/6 | ✅ 4/4 | 412 |
| Muse Ember 1.1 | 29/29 | ✅ 12/12 | ✅ 6/6 | ✅ 4/4 | 539 |
| DeepSeek V4.1 Flash, run 2 | 55/55 | ✅ 12/12 | ✅ 6/6 | ✅ 4/4 | 1,245 |
| DeepSeek V4.1 Flash, run 1 | 34/34 | 9/9 ¹ | ❌ 5/6 (missed obstacle at 355°) | – | – |

¹ Run 1 was checked with an earlier 9-check version of the harness, then extended for the
hardening below, so it wasn't re-scored on the 12-check spec. "–" = not independently
measured. Raw logs are in [`results/`](results).

### What differed between the models

- **Hy4 Flash**: the shortest and easiest to read, and it stuck closest to the spec. It didn't
  include the standard ament lint tests (flake8 / pep257).
- **Muse Ember 1.1**: clean code with explicit angle wrapping. It ran into a setuptools /
  `setup.cfg` problem on Ubuntu 24.04 and fixed it. It sets `/obstacle_detected = true` when
  the scan goes stale.
- **DeepSeek V4.1 Flash, run 2**: the most defensive. It added node-level tests, a warning
  when the lidar only partly covers the cone, and NaN handling for incoming commands. Its own
  live test caught a real crash (a missing import) before it reported back.
- **DeepSeek V4.1 Flash, run 1**: well structured, but it found the cone beams by clipping
  index ranges, which breaks on 0…2π scans. **[Full explanation →](docs/the-bug.md)**

![lidar bug](images/lidar_bug.png)

## Hardening beyond the spec

The spec said to *ignore* all invalid readings. On a real robot that is unsafe in two cases,
so the run-1 package was extended
([`packages/deepseek-v4.1-flash_run1_hardened`](packages/deepseek-v4.1-flash_run1_hardened))
following [REP-117](https://www.ros.org/reps/rep-0117.html):

| Reading | Spec | Hardened |
|---|---|---|
| `-inf`, or below `range_min` | ignored → drives into an object pressed against the sensor | **stop** (needs ≥ 3 beams, to filter noise) |
| Mostly `NaN` (covered or dirty sensor) | ignored → full speed | **BLIND state: stop** |
| Scan doesn't overlap the cone | pass through | **stop + ERROR log** |
| `+inf` (open space) | ignored | still drives normally |

It also includes the 0…2π fix. 52/52 tests pass, including lint.

## Takeaways

1. **On this task the three free models came out level.** All produced working, tested
   ROS 2 code in one go, so choose on other grounds, such as data terms (see below).
2. **Results vary from run to run.** The same model (DeepSeek) produced the bug in one run and
   not in the other, so one run says little about a model.
3. **Tests written by the model share the model's assumptions.** Run 1's 34 tests passed
   because they used the same scan layout as the code. A separate test with realistic sensor
   data is what caught the bug.
4. **Check how your driver encodes `LaserScan`** (angle range, `inf` / `NaN` / `0.0`) before
   trusting any safety filter, whoever wrote it.

### Data terms (per OpenCode's docs at time of testing)

According to the [OpenCode Zen docs](https://opencode.ai/docs/zen), DeepSeek V4.1 Flash Free
and Hy4 Flash Free are zero-retention and not used for training. Muse Ember 1.1 Free is not
used for training, but data is kept for 30 days and it's only available in some regions.
Free offers and terms change without notice, so check the current docs.

## Reproduce

Requires ROS 2 Jazzy (tested on Ubuntu 24.04 under WSL2).

```bash
git clone https://github.com/mansaf2022/ros2-free-llm-benchmark
cd ros2-free-llm-benchmark
./harness/run_all.sh                                    # scores all packages -> results/
./harness/score.sh packages/hy4-flash/safety_stop 42 --spec --extra   # one package
```

Use a package in your own workspace:

```bash
cp -r packages/hy4-flash/safety_stop ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --packages-select safety_stop && source install/setup.bash
ros2 run safety_stop obstacle_stop
```

Regenerate the images: `python images/make_images.py` (needs matplotlib).

## Limitations

- One task, one run per model (DeepSeek: two). That's a small sample and doesn't rank the
  models.
- Simulated `LaserScan` messages only. Nothing was tested on a real robot or sensor.
- Agent wall-clock time and token use were not measured.
- None of this code is a certified safety function. Don't use it in place of a hardware
  e-stop or a safety-rated scanner.

## How this was made

The packages in `packages/` were written by the models named, running as OpenCode agents
(only maintainer metadata was replaced with placeholders). The test harness, the extra
edge cases, the REP-117 hardening and the 0…2π fix were written with an AI coding
assistant (Claude, running in OpenCode), with me directing the work and reviewing every
result.

## License

[MIT](LICENSE)
