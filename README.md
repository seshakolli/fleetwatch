# Fleetwatch

A ROS 2 fleet monitor for simulated mobile robots. Four robot processes patrol a 20 m floor, publish pose, battery, status, and a heartbeat, and a central monitor raises alerts when a heartbeat stops, the battery falls through a threshold, or a robot stays in `MOVING` without actually moving.

This is a vertical slice, not a full stack. Kinematics are a small Python unicycle so the monitor can be tested without Gazebo. The detection rules do not import ROS, which is where a later anomaly model would plug in. The design notes, including why this is Jazzy and not Humble, live in [docs/DESIGN.md](docs/DESIGN.md).

## What you can run

- `ros2 launch fleet_bringup fleet.launch.py` starts four robots, the monitor, and a dashboard on port 8765.
- `make demo` is the same launch with faults scheduled, so the dashboard shows a lost heartbeat, a stuck robot, and a critical battery without extra commands.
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
  ros-jazzy-launch-testing ros-jazzy-launch-testing-ament-cmake
```

Then:

```bash
make build
make run          # healthy fleet, dashboard on :8765
make status       # one table from /fleet/state
make demo         # scheduled faults
```

`make test` runs the ROS-free unit tests first, then `colcon test` (including the launch test).

## Inject a fault

```bash
scripts/inject_fault.sh amr_02 lost_heartbeat
scripts/inject_fault.sh amr_03 stuck
scripts/inject_fault.sh amr_04 dead_battery
scripts/inject_fault.sh amr_02 clear
```

`lost_heartbeat` keeps pose data flowing and drops the 1 Hz beat, so the monitor marks the heartbeat lost while the robot can stay online. `stuck` freezes the pose and leaves status at `MOVING`. `dead_battery` publishes 0% and stops the robot; `clear` restores the pre-fault charge.

## Packages

| Package | Role |
| --- | --- |
| `fleet_interfaces` | `Telemetry`, `Heartbeat`, `Alert`, `FleetState`, `InjectFault` |
| `fleet_common` | Topic names, QoS, shared codes |
| `fleet_sim` | Kinematic robots and fault injection |
| `fleet_monitor` | Rules, SQLite, dashboard, CLI |
| `fleet_bringup` | Launch file and launch test |

Alerts also land in SQLite at `/tmp/fleetwatch/fleet.db` (override with `db_path:=...`).

## Sample run

`make run`, then in another shell:

```bash
scripts/inject_fault.sh amr_02 lost_heartbeat
scripts/inject_fault.sh amr_04 dead_battery
make status
```

The monitor logs one line per transition, for example `FLEET_ALERT code=HEARTBEAT_LOST robot=amr_02`. A captured table and dashboard image from a real run are added with the verification notes.

## Tests and CI

```bash
make test-unit    # pytest, no ROS sourced
make test-ros     # colcon test, needs Jazzy
```

`.github/workflows/ci.yml` runs both inside `ros:jazzy-ros-base`.

## License

Apache-2.0, the usual ROS license.
