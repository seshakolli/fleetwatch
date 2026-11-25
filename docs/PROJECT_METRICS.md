# Fleetwatch project metrics

Counted on 2026-11-25 from this tree and from commands run that day. `cloc` is not in the Ubuntu 24.04 apt archive, so line counts are `wc -l`. Binary files are counted as files and bytes, not lines. This document is not included in the counts below.

## 1. Codebase size

76 files, 5,255 `wc -l` lines of text, 1,450,109 bytes including images and the model.

| Bucket | Files | Lines (`wc -l`) | Bytes |
| --- | ---: | ---: | ---: |
| Python production (`src/**/*.py`, including 4 `setup.py` stubs, 20 lines) | 25 | 2,724 | 99,937 |
| Test code (`src/**/test/test_*.py`) | 8 | 731 | 24,441 |
| Launch file (`src/fleet_bringup/launch/fleet.launch.py`) | 1 | 209 | 6,944 |
| Message and service definitions (`.msg`, `.srv`) | 8 | 98 | 2,248 |
| Dashboard HTML | 1 | 406 | 14,516 |
| Docs, markdown only (`README.md`, `docs/DESIGN.md`, `docs/EVALUATION.md`) | 3 | 568 | 37,914 |
| Docs, images (4 PNGs) | 4 | 0 | 1,247,259 |
| Docker, CI, Makefile, devcontainer, scripts, pytest, gitignore | 8 | 183 | 5,456 |
| ROS packaging (`package.xml`, `setup.cfg`, `CMakeLists.txt`, resource markers) | 16 | 317 | 8,751 |
| Model artifact (`anomaly.joblib`) | 1 | 0 | 1,826 |
| License | 1 | 19 | 817 |
| **Total** | **76** | **5,255** | **1,450,109** |

Roll-up, same files:

| Kind | Files | Text lines |
| --- | ---: | ---: |
| Production (Python, launch, msg/srv, HTML, packaging, model) | 52 | 3,754 |
| Tests | 8 | 731 |
| Docs (markdown + images) | 7 | 568 |
| Build, CI, license | 9 | 202 |

Test-to-code ratio, test lines divided by production Python lines: 731 / 2,724 = 26.8%. Against all production text lines (3,754): 19.5%.

## 2. Structure

| Item | Count | What was counted |
| --- | ---: | --- |
| ROS 2 packages | 6 | `fleet_interfaces`, `fleet_common`, `fleet_sim`, `fleet_monitor`, `fleet_anomaly`, `fleet_bringup` |
| Node classes | 5 | `RobotNode`, `MonitorNode`, `DashboardNode`, `AnomalyNode`, and the short-lived `fleet_status` node |
| Console scripts | 7 | `robot`, `monitor`, `dashboard`, `fleet_status`, `anomaly`, `train-anomaly`, `evaluate-anomaly` |
| Processes in the default launch | 7 | `robot_count` default 4, plus monitor, anomaly, and dashboard |
| Custom messages | 7 | `Alert`, `AnomalyStatus`, `FleetAnomaly`, `FleetState`, `Heartbeat`, `RobotSnapshot`, `Telemetry` |
| Custom services | 1 | `InjectFault` |
| Topic name patterns | 5 | `/fleet/<id>/telemetry`, `/fleet/<id>/heartbeat`, `/fleet/alerts`, `/fleet/state`, `/fleet/anomaly` |
| Fleet topics on a live 4-robot launch | 11 | `ros2 topic list` on 2026-11-25: 8 per-robot topics plus alerts, state, and anomaly |
| Custom service instances on that launch | 4 | `/fleet/amr_01` through `/fleet/amr_04` `inject_fault` |
| Launch files | 1 | `fleet.launch.py`. Two more Python files are launch tests, not bringup launches |
| Makefile targets | 11 | `build`, `test`, `test-unit`, `test-ros`, `run`, `demo`, `demo-anomaly`, `status`, `train`, `eval`, `clean` |
| Shell scripts | 2 | `scripts/inject_fault.sh`, `docker/entrypoint.sh` |

`robot_count` is clamped to 1–8 in the launch file. The live topic list above was the default of 4.

## 3. Git history

13 commits. Author timestamps are already UTC (`+00:00`).

| | Commits | First timestamp (UTC) | Last timestamp (UTC) | Insertions | Deletions |
| --- | ---: | --- | --- | ---: | ---: |
| Seed (`Initialize project`) | 1 | 2026-11-23 22:25:40 | 2026-11-23 22:25:40 | 3 | 0 |
| v1 slice | 7 | 2026-11-23 22:32:30 | 2026-11-23 22:59:25 | 3,624 | 98 |
| Anomaly milestone | 5 | 2026-11-24 04:45:28 | 2026-11-24 04:45:28 | 1,764 | 38 |
| **All commits** | **13** | **2026-11-23 22:25:40** | **2026-11-24 04:45:28** | **5,391** | **136** |

Insertions and deletions are the sum of `git log --shortstat` for those commits. Git does not count the binary PNG and joblib files in those line totals.

Net tree diffs, which collapse later edits of the same lines:

| Range | `git diff --shortstat` |
| --- | --- |
| Seed `392b269` to end of v1 `c065938` | 56 files changed, 3,528 insertions, 2 deletions |
| End of v1 `c065938` to `HEAD` `fb4ce82` | 46 files changed, 1,764 insertions, 38 deletions |
| Seed to `HEAD` | 76 files changed, 5,254 insertions, 2 deletions |

The five anomaly commits share one timestamp because they were created in one batch.

## 4. Tests

Run on 2026-11-25 after a clean `colcon build --symlink-install` on ROS 2 Jazzy.

`python3 -m pytest --collect-only` collected **30** tests. The same run with pytest-cov 7.1.0: **30 passed in 0.89 s**, exit 0. No failures, no skips (the contract test ran because the workspace was sourced).

| Package | Pytest tests | Result |
| --- | ---: | --- |
| `fleet_common` | 3 | passed |
| `fleet_sim` | 8 | passed |
| `fleet_monitor` | 13 | passed |
| `fleet_anomaly` | 6 | passed |
| **Unit total** | **30** | **passed** |

Launch tests, from the JUnit files written by this run:

| File | Testcases | Result |
| --- | ---: | --- |
| `test_fault_injection.py` | 2 (alert sequence, then exit codes) | passed, 8.83 s |
| `test_anomaly_detection.py` | 2 (slip alert plus a healthy robot, then exit codes) | passed, 16.07 s |

`colcon test` exit 0. Six packages finished in 26.3 s. `colcon test-result --all` printed:

```text
Summary: 36 tests, 0 errors, 0 failures, 0 skipped
```

That 36 is 30 pytest cases + 4 launch-test methods + 2 CTest entries (`Testing/20261125-2303/Test.xml` reports the same two launch files as 2 passed tests). Unique test methods are 34. Unique scenarios are 30 pytest functions and 2 launch files.

Coverage, same pytest-cov run, four packages, 1,575 statements: **619 covered, 39.30%**. The ROS node modules, `qos.py`, and `train.py` / `simulate.py` / `evaluate.py` are 0 of 893 statements because this unit run does not import them. The library modules the tests do import (`features`, `model`, `logic`, `robot`, `table`, `store`, `codes`, `topics`, and the package `__init__` files) are 619 of 682 statements, **90.76%**, summed from that same report. Launch tests were not under coverage.

## 5. System figures

Defaults below are the values declared in source. Rates marked measured are the last window from `ros2 topic hz` on 2026-11-25 during `ros2 launch fleet_bringup fleet.launch.py` (4 robots, localhost discovery).

| Figure | Value |
| --- | --- |
| Robots in the default launch | 4 (`amr_01`–`amr_04`) |
| Integration step | 20 Hz (`create_timer(0.05)`) |
| Telemetry, configured | 10.0 Hz |
| Telemetry, measured `/fleet/amr_01/telemetry` | 10.000 Hz over 96 messages; interval min 0.099 s, max 0.101 s, std dev 0.00019 s |
| Heartbeat, configured | 1.0 Hz |
| Heartbeat, measured `/fleet/amr_01/heartbeat` | 0.968 Hz over 9 messages; interval min 1.000 s, max 1.050 s, std dev 0.02348 s |
| Fleet state, configured | 5.0 Hz |
| Fleet state, measured `/fleet/state` | 5.000 Hz over 33 messages; interval min 0.102 s, max 0.298 s, std dev 0.02421 s |
| Anomaly score topic, measured `/fleet/anomaly` | 1.000 Hz over 6 messages; interval min 1.000 s, max 1.000 s, std dev 0.00024 s |
| Dashboard poll | 500 ms (`setInterval`) |

QoS profiles in `fleet_common.qos`:

| Profile | Reliability | History | Depth | Durability | Used for |
| --- | --- | --- | ---: | --- | --- |
| Telemetry | best effort | keep last | 10 | volatile | per-robot telemetry |
| Heartbeat | best effort | keep last | 5 | volatile | per-robot heartbeat |
| Alert | reliable | keep last | 50 | volatile | `/fleet/alerts` |
| State | reliable | keep last | 1 | transient local | `/fleet/state` and `/fleet/anomaly` |

Alert codes: 9 (`HEARTBEAT_LOST`, `LOW_BATTERY`, `CRITICAL_BATTERY`, `STUCK`, `HEARTBEAT_RESTORED`, `BATTERY_RECOVERED`, `STUCK_CLEARED`, `ANOMALY`, `ANOMALY_CLEARED`).

Rule thresholds, monitor defaults: heartbeat timeout 3.0 s, startup grace 5.0 s, telemetry timeout 3.0 s, low battery 20% clearing at 25%, critical battery 10% clearing at 15%, stuck after 6.0 s inside a 0.15 m radius.

Fault modes: 3 rule-level (`dead_battery`, `lost_heartbeat`, `stuck`) and 3 subtle (`excess_drain` scale 4.5, `wheel_slip` 0.55, `heartbeat_jitter` factors 0.35, 2.4, 0.40, 2.6, 0.50, 2.1 times the 1 s period). `clear` removes a fault.

Anomaly window: 10.0 s. Features: `battery_per_meter`, `battery_drop_per_sec`, `speed_residual`, `heartbeat_jitter_s`. Artifact `anomaly.joblib` version 0.2.0, training seed 7, threshold **5.067341405596**.

## 6. ML results

Quoted from `docs/EVALUATION.md`, which was produced by `make eval` on seeds the trainer does not use. The model is scored on 20 healthy trials and 12 trials of each fault. Rules are scored on the first 8 healthy trials and the first 6 of each fault. Faults start at t = 12 s.

| Detector | Precision | Recall | F1 |
| --- | ---: | ---: | ---: |
| Rules only | 0.000 | 0.000 | 0.000 |
| One-class Gaussian | 1.000 | 1.000 | 1.000 |

| Fault | Detected | Recall | Median latency (s) | Max latency (s) | Rule firings |
| --- | ---: | ---: | ---: | ---: | ---: |
| excess_drain | 12 / 12 | 1.000 | 2.000 | 2.000 | 0 / 6 |
| wheel_slip | 12 / 12 | 1.000 | 3.000 | 4.000 | 0 / 6 |
| heartbeat_jitter | 12 / 12 | 1.000 | 3.000 | 3.000 | 0 / 6 |

Healthy trials with at least one alert: 0 / 20. Trial false-alarm rate 0.000. Window false-alarm rate 0.000 (0 / 640). Max healthy score 0.906.

Isolation forest fit on the same nominal windows, threshold at the worst held-out healthy score, recall on 8 trials each: excess_drain 0.500 (4 / 8), wheel_slip 1.000 (8 / 8), heartbeat_jitter 0.125 (1 / 8). That is why it was not shipped.

## 7. Bugs found and fixed

These were observed while building and running the system, then fixed in the tree.

| What broke | Evidence | Fix |
| --- | --- | --- |
| Fault injection killed the robot process | `KeyError: FaultKind.LOST_HEARTBEAT` in `robot_node.py`; the name map was indexed backwards | Look up `FAULT_NAMES` and catch a bad request so the process stays up |
| `package.xml` rejected the maintainer email | colcon: `Invalid email "fleetwatch@localhost"` | `maintainers@fleetwatch.example` |
| Message generation failed to link | `/usr/bin/c++` was clang: `cannot find -lstdc++` | Makefile exports `CC=gcc` and `CXX=g++` |
| `colcon test` ran zero Python tests | unittest reported `NO TESTS RAN` and exit 5 | `tests_require = pytest` in `setup.cfg`, with `setup()` taking no arguments so colcon reads it |
| Discovery setting warned and overrode itself | rcl: `ROS_LOCALHOST_ONLY` is deprecated and ignores `ROS_AUTOMATIC_DISCOVERY_RANGE` | Set only `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` |
| Alert codes overlapped the message | Dashboard tape showed `CRITICAL_BATTEBattery…` | Grid column widened to 168 px |
| Tape score and chip score disagreed | First edge logged 6.62 while the live chip read about 33 | The tape now shows the latched live score for an open anomaly |
| Isolation forest missed jitter | Held-out recall 0.125 on heartbeat jitter | Shipped model replaced with the one-class Gaussian; the forest numbers stay in the evaluation report |

## Resume bullets

- Built a 6-package ROS 2 Jazzy fleet monitor (2,724 lines of production Python, 7 custom messages, 1 service) whose default launch runs 4 robots; a live run measured telemetry at 10.000 Hz and fleet state at 5.000 Hz.
- Trained a one-class Gaussian anomaly detector (4 window features, 10 s window, threshold 5.067, seed 7) that scored precision, recall, and F1 of 1.000 on 36 held-out subtle-fault trials, against 0.000 for the rule monitor, with 0 false alarms on 20 healthy trials (0 of 640 windows).
- Added 30 pytest cases and 2 launch tests. A run on 2026-11-25 passed all 30 pytest tests in 0.89 s; `colcon test-result` reported 36 tests, 0 failures. pytest-cov measured 39.30% statement coverage of the four Python packages (619/1,575) and 90.76% on the library modules those tests import (619/682).
- Landed the work in 13 commits (1 seed, 7 for the v1 slice at +3,624/−98, 5 for the anomaly milestone at +1,764/−38), from 2026-11-23 22:25:40 UTC to 2026-11-24 04:45:28 UTC.
