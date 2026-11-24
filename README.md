# Fleetwatch

A ROS 2 fleet monitor for simulated mobile robots. Four robot processes patrol a 20 m floor, publish pose, battery, status, and a heartbeat, and a central monitor raises alerts when a heartbeat stops, the battery falls through a threshold, or a robot stays in `MOVING` without actually moving.

This is a vertical slice, not a full stack. Kinematics are a small Python unicycle so the monitor can be tested without Gazebo. Rule alerts (heartbeat, battery, stuck) stay the safety layer. A one-class Gaussian, trained only on healthy patrols, publishes a separate `ANOMALY` score when drain, wheel slip, or heartbeat jitter would not cross those rules. The design notes live in [docs/DESIGN.md](docs/DESIGN.md). The held-out numbers live in [docs/EVALUATION.md](docs/EVALUATION.md).

## What you can run

- `ros2 launch fleet_bringup fleet.launch.py` starts four robots, the monitor, and a dashboard on port 8765.
- `make demo` schedules the rule faults: a lost heartbeat, a stuck robot, and a critical battery.
- `make demo-anomaly` schedules an excess-drain fault the rules do not catch. The anomaly node raises `ANOMALY` once the 10 s window fills.
- `scripts/inject_fault.sh amr_02 lost_heartbeat` injects a fault into a healthy fleet.
- `ros2 run fleet_monitor fleet_status --once` prints the snapshot table.

The dashboard is [http://127.0.0.1:8765](http://127.0.0.1:8765). It polls `/api/state`.

## Run with Docker

No local ROS install:

```bash
docker build -t fleetwatch .
docker run --rm -p 8765:8765 fleetwatch
```

Then open [http://127.0.0.1:8765](http://127.0.0.1:8765). Pass extra launch arguments after the image name:

```bash
docker run --rm -p 8765:8765 fleetwatch ros2 launch fleet_bringup fleet.launch.py demo_profile:=faults
```

The devcontainer in `.devcontainer/` uses the Jazzy base image, mounts this repo, and builds the workspace on create.

## Run on Ubuntu 24.04

Jazzy is Tier 1 on Ubuntu 24.04. Humble would mean a 22.04 container. Setup once:

```bash
# https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
sudo apt update
sudo apt install -y ros-jazzy-ros-base python3-colcon-common-extensions python3-pytest \
  python3-sklearn python3-joblib python3-matplotlib \
  ros-jazzy-launch-testing ros-jazzy-launch-testing-ament-cmake build-essential
```

Message generation links a tiny C++ file. If `c++` on your machine is clang and the link fails looking for `libstdc++`, the Makefile already selects gcc.

Then:

```bash
make build
make run          # healthy fleet, dashboard on :8765
make status       # one table from /fleet/state
make demo         # scheduled rule faults
make demo-anomaly # excess drain, caught by the model
make train        # refit models/anomaly.joblib from seeds 1-16
make eval         # rewrite docs/EVALUATION.md from seeds the trainer does not use
```

`make test` runs the ROS-free unit tests first, then `colcon test` (including the launch test).

## Inject a fault

```bash
scripts/inject_fault.sh amr_02 lost_heartbeat
scripts/inject_fault.sh amr_03 stuck
scripts/inject_fault.sh amr_04 dead_battery
scripts/inject_fault.sh amr_02 clear
scripts/inject_fault.sh amr_02 excess_drain
scripts/inject_fault.sh amr_03 wheel_slip
scripts/inject_fault.sh amr_04 heartbeat_jitter
```

`lost_heartbeat` keeps pose data flowing and drops the 1 Hz beat, so the monitor marks the heartbeat lost while the robot can stay online. `stuck` freezes the pose and leaves status at `MOVING`. `dead_battery` publishes 0% and stops the robot; `clear` restores the pre-fault charge. `excess_drain`, `wheel_slip`, and `heartbeat_jitter` leave the rule thresholds alone and are what the anomaly score is for. `make demo-anomaly` runs the excess-drain case. The card and the tape show the live score; the rules stay quiet:

![Excess drain on amr_02, scored as an anomaly](docs/anomaly_dashboard.png)

## Packages

| Package | Role |
| --- | --- |
| `fleet_interfaces` | `Telemetry`, `Heartbeat`, `Alert`, `FleetState`, `InjectFault` |
| `fleet_common` | Topic names, QoS, shared codes |
| `fleet_sim` | Kinematic robots and fault injection |
| `fleet_monitor` | Rules, SQLite, dashboard, CLI |
| `fleet_anomaly` | Window features, nominal-cloud model, anomaly node |
| `fleet_bringup` | Launch file and launch tests |

Alerts also land in SQLite at `/tmp/fleetwatch/fleet.db` (override with `db_path:=...`).

## Sample run

This is from a real launch on this repo. Before the faults, all four robots were online and moving, and the monitor had nothing open. Then:

```bash
scripts/inject_fault.sh amr_02 lost_heartbeat
scripts/inject_fault.sh amr_04 dead_battery
scripts/inject_fault.sh amr_03 stuck
make status
```

`amr_02` keeps publishing pose (it stays online and `MOVING`) and only the heartbeat stops. `amr_03` stays `MOVING` with no progress. `amr_04` reports 0% and stops. `amr_01` is untouched.

```text
robot    status        batt       x       y     yaw heartbeat      flags
amr_01   MOVING       94.5%   15.86    2.45    1.41 ok 0.4s        -
amr_02   MOVING       86.5%   15.99    9.36    2.11 LOST 15.5s     hb
amr_03   MOVING       72.3%    9.64   14.89    2.85 ok 0.5s        stuck
amr_04   FAULT         0.0%    8.45   16.08   -0.01 ok 0.5s        critical

alert amr_04: battery 0.0% is at or below 10%
alert amr_04: battery 0.0% is at or below 20%
alert amr_02: no heartbeat for 3.1s
alert amr_03: moved 0.04 m in 6.1s while MOVING
```

The same run on the dashboard:

![Fleetwatch after three injected faults](docs/dashboard.png)

The monitor log for those edges is `FLEET_ALERT code=HEARTBEAT_LOST robot=amr_02`, and the matching lines for `CRITICAL_BATTERY`, `LOW_BATTERY`, and `STUCK`.

## Tests and CI

```bash
make test-unit    # pytest, no ROS sourced
make test-ros     # colcon test, needs Jazzy
```

`.github/workflows/ci.yml` runs both inside `ros:jazzy-ros-base`.

## License

Apache-2.0, the usual ROS license.
