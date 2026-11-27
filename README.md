# Fleetwatch

[![CI](https://github.com/seshakolli/fleetwatch/actions/workflows/ci.yml/badge.svg)](https://github.com/seshakolli/fleetwatch/actions/workflows/ci.yml)

A ROS 2 fleet monitor for simulated mobile robots: four robots publish pose, battery, and heartbeats, rule checks stay the safety layer, and a one-class Gaussian flags drain, slip, and heartbeat jitter that those rules miss.

Design notes: [docs/DESIGN.md](docs/DESIGN.md). Held-out numbers: [docs/EVALUATION.md](docs/EVALUATION.md). Measured size and test counts: [docs/PROJECT_METRICS.md](docs/PROJECT_METRICS.md).

## Architecture

Each robot is its own process. A unicycle patrol publishes telemetry at 10 Hz and a heartbeat at 1 Hz. `fleet_monitor` subscribes to a configured robot list, raises edge-triggered rule alerts, and writes them to SQLite. `fleet_anomaly` scores a 10 second window with a Gaussian fit only on healthy patrols and publishes `ANOMALY` on the same alert topic. The dashboard and `fleet_status` subscribe; they do not command the robots.

```mermaid
flowchart LR
  subgraph robots [Robot processes]
    R1[amr_01]
    R2[amr_02]
    RN[amr_0N]
  end
  T["/fleet/id/telemetry"]
  H["/fleet/id/heartbeat"]
  MON[fleet_monitor]
  ANOM[fleet_anomaly]
  DB[(SQLite)]
  UI[Dashboard and fleet_status]

  R1 --> T
  R1 --> H
  R2 --> T
  R2 --> H
  RN --> T
  RN --> H
  T --> MON
  H --> MON
  T --> ANOM
  H --> ANOM
  MON --> A["/fleet/alerts"]
  ANOM --> A
  MON --> S["/fleet/state"]
  ANOM --> AN["/fleet/anomaly"]
  MON --> DB
  S --> UI
  AN --> UI
  A --> UI
```

Telemetry and heartbeats are best effort. Alerts are reliable. Fleet state and the anomaly snapshot are transient local, so a late dashboard still renders.

## Quickstart

Ubuntu 24.04 with ROS 2 Jazzy, plus `python3-sklearn`, `python3-joblib`, and `python3-matplotlib`. Docker does not need a local ROS install.

```bash
make build
make run            # 4 robots, dashboard at http://127.0.0.1:8765
make demo           # lost heartbeat, stuck robot, dead battery
make demo-anomaly   # excess drain the rules do not catch
```

```bash
docker build -t fleetwatch .
docker run --rm -p 8765:8765 fleetwatch
```

`make status` prints one table. `scripts/inject_fault.sh amr_03 wheel_slip` injects a fault into a running fleet. Fault names: `lost_heartbeat`, `stuck`, `dead_battery`, `clear`, `excess_drain`, `wheel_slip`, `heartbeat_jitter`.

![Excess drain on amr_02 scored as an anomaly](docs/anomaly_dashboard.png)

A separate rule-fault run, with heartbeat loss, stuck, and a dead battery at the same time:

![Rule faults on three robots](docs/dashboard.png)

## Tests and CI

[`.github/workflows/ci.yml`](.github/workflows/ci.yml) runs the unit tests and `colcon test` inside `ros:jazzy-ros-base` on every push and pull request.

```bash
make test-unit    # pytest, ROS not required
make test-ros     # colcon test, including both launch tests
make train        # refit the committed anomaly model, seed 7
make eval         # rewrite docs/EVALUATION.md on seeds the trainer does not use
```

On the held-out set the Gaussian scores precision, recall, and F1 of 1.000 across 36 subtle-fault trials. The rule monitor scores 0.000 on that same kind of fault. Healthy false alarms: 0 of 20 trials and 0 of 640 windows. Median detection latency is 2.0 s for excess drain and 3.0 s for slip and jitter.

## Metrics

Counted with `wc -l` on 2026-11-25. Full tables are in [docs/PROJECT_METRICS.md](docs/PROJECT_METRICS.md).

| | |
| --- | ---: |
| ROS 2 packages | 6 |
| Production Python | 2,724 lines |
| Tests | 30 pytest cases, 2 launch files |
| Default robots | 4 |
| Measured telemetry rate | 10.000 Hz |
| Alert codes | 9 |
| Anomaly features | 4 |
| Anomaly threshold | 5.067 |

A fresh run that day passed 30 pytest tests in 0.89 s. `colcon test-result` reported 36 tests, 0 failures. Statement coverage of the four Python packages was 39.30% (619/1,575). The library modules those tests import were 90.76% (619/682).

## Roadmap

1. Scenario files with `use_sim_time`, so fault timelines are data.
2. One Nav2 / Gazebo robot publishing the same `Telemetry` and `Heartbeat`, beside the kinematic robots.
3. Per-robot baselines, then a drift check on the healthy score, before any denser model.
4. Two hosts: a discovery server, and Postgres only once a second writer exists.

## License

Apache-2.0. See [LICENSE](LICENSE).
