# Fleetwatch design

Fleetwatch is a fleet monitor for mobile robots. This repository is the first vertical slice: several simulated robots publish pose, battery, status, and heartbeats; one monitor aggregates that stream, raises rule-based alerts, stores them, and serves a small operator view.

The owner is an ML engineer using this as a portfolio piece. The monitor is therefore split so the detection rules are ordinary Python, with ROS 2 only at the edges. A later anomaly model can sit beside the rules without a rewrite.

The slice runs on ROS 2 Jazzy. It does not require Gazebo, Nav2, or a GPU.

## Architecture

```mermaid
flowchart LR
  subgraph agents [Robot agents]
    R1[amr_01 sim]
    R2[amr_02 sim]
    RN[amr_0N sim]
  end

  subgraph bus [ROS 2 graph]
    T["/fleet/&lt;id&gt;/telemetry<br/>best effort"]
    H["/fleet/&lt;id&gt;/heartbeat<br/>best effort"]
    F["/fleet/&lt;id&gt;/inject_fault"]
    A["/fleet/alerts<br/>reliable"]
    S["/fleet/state<br/>reliable, transient local"]
  end

  MON[Fleet monitor]
  DB[(SQLite)]
  UI[Dashboard and CLI]

  R1 --> T
  R1 --> H
  R2 --> T
  R2 --> H
  RN --> T
  RN --> H
  T --> MON
  H --> MON
  MON --> A
  MON --> S
  MON --> DB
  S --> UI
  A --> UI
  UI -->|operator fault| F
  F --> R1
  F --> R2
  F --> RN
```

Each robot is its own process and its own DDS participant. That is heavier than one process stepping every robot, and it is the right shape: a dead process, a lost heartbeat, and a network partition are different failures, and only separate participants make the first two visible.

The monitor is centralized. It subscribes to a configured set of robot ids, keeps one track per robot, and publishes two fleet-level streams:

- `/fleet/alerts` is an event stream. An alert is emitted when a condition becomes true, and a recovery is emitted when it clears. The same condition does not spam the topic on every tick.
- `/fleet/state` is a snapshot of every track plus the last few alerts, published several times a second. Durability is transient local, so a dashboard that starts late still renders the floor and the recent alert tape without replaying the whole event stream as if those alerts were new.

SQLite is the system of record for alerts and the latest pose of each robot. The dashboard is a subscriber with a short memory; it is not the place that remembers why a robot was flagged an hour ago.

Faults are injected on the robot, not invented inside the monitor. A service sets `dead_battery`, `lost_heartbeat`, or `stuck`. The monitor only sees the resulting telemetry and heartbeats, which is the same interface a real robot would offer.

## Components

| Package | Responsibility | Depends on ROS |
| --- | --- | --- |
| `fleet_interfaces` | Messages and the fault service. The wire contract. | Yes (idl) |
| `fleet_common` | Topic names, QoS profiles, numeric codes shared by sim and monitor. | Only when a QoS profile is built |
| `fleet_sim` | Unicycle kinematics, battery model, one `robot` node per AMR, fault service. | Node yes, `SimRobot` no |
| `fleet_monitor` | `FleetTracker` rules, SQLite store, `monitor` node, dashboard, CLI table. | Nodes yes, tracker and store no |
| `fleet_bringup` | Launch file that starts N robots, the monitor, and the dashboard. Launch test lives here. | Yes |

### Robot agent

`SimRobot` is a pure function of time. `robot_node` only clocks it and publishes.

- Kinematics are a unicycle: yaw rate first, then forward speed along the heading. Waypoints are a loop. A separate dock point is used when the charge policy says to leave the route.
- Battery drains faster while moving than while idle, and charges at the dock up to a resume threshold so the robot does not chatter in and out of the charger.
- While the heading error is large the robot still creeps forward. A pure stop-and-turn would sit inside the stuck radius and trip the monitor on every corner.
- `dead_battery` forces the published charge to 0 and stops the platform. Clearing the fault restores the charge from just before the injection. It is a sensor and motion fault, not a pack swap. A genuinely empty battery stays empty and the robot stays in `FAULT` until something charges it.
- `lost_heartbeat` keeps pose publishing and drops only the heartbeat. That is the interesting split: the robot is still on the network, and the liveness signal is not.
- `stuck` freezes the pose but leaves status at `MOVING`, which is what an operator would see if a caster locked or a nav goal was still active.

Default rates: integration at 20 Hz, telemetry at 10 Hz, heartbeat at 1 Hz.

### Fleet monitor

`FleetTracker` is constructed with the expected robot ids and a clock reading in seconds. The node passes `node.get_clock().now()` in. Tests pass a float. Nothing in the tracker imports `rclpy`.

Rules, all edge-triggered:

| Rule | Raises | Clears |
| --- | --- | --- |
| Heartbeat | No beat for `heartbeat_timeout_sec` (default 3 s), after a startup grace so a slow launch is not a false alarm | Next heartbeat |
| Low battery | Charge at or below 20% | Charge at or above 25% |
| Critical battery | Charge at or below 10% | Charge at or above 15% |
| Stuck | Status is `MOVING` and the robot stays inside a 0.15 m radius for 6 s | Status leaves `MOVING`, or it travels outside that radius |

Battery bands use hysteresis. A robot hovering at 20% must not flap the alert every sample. Critical and low are independent, so a fall from 50% to 0% emits both, and a recovery can leave the critical band while the low-battery warning is still open.

Startup grace applies only when no heartbeat has ever arrived. Once a beat has been seen, the timeout is the only timer. A robot that dies after working is not protected by grace.

`online` means telemetry has arrived inside `telemetry_timeout_sec`. `heartbeat_ok` is a separate flag. Those two bits are how the dashboard tells "process is gone" from "process is up, liveness signal is not."

The node writes each alert as it is published and upserts the latest snapshot. The dashboard and the CLI never read the database; they subscribe. The database is there so a restart of the UI, or a later notebook, can still see the history.

### Operator view

The dashboard is a single-page view served by a node in the standard library `http.server`. It polls `/api/state` twice a second. There is no frontend build and no extra Python dependency, so the ROS base image is enough.

The page shows a floor grid, one card per robot, and the recent alert tape. Empty and disconnected states are explicit.

`fleet_status` prints the same snapshot as a table for terminals and for tests that want text.

## Interfaces

Codes are integers on the wire and `IntEnum` values in Python. The numbers are the contract; `fleet_monitor` tests that the generated messages match the enum when the workspace is built.

### `fleet_interfaces/msg/Telemetry`

| Field | Meaning |
| --- | --- |
| `robot_id` | Stable id, `[A-Za-z_][A-Za-z0-9_]*` |
| `stamp` | Publisher clock |
| `x`, `y`, `yaw` | Meters and radians in the arena frame. Arena for this slice is 0–20 m. |
| `battery_percent` | 0–100 |
| `linear_speed`, `angular_speed` | Meters/s and radians/s |
| `status` | `IDLE=0`, `MOVING=1`, `CHARGING=2`, `FAULT=3`, `OFFLINE=4` |
| `dock_x`, `dock_y` | This robot's charger, so the map can draw it |

Robots do not publish `OFFLINE`. The monitor uses that value when telemetry has gone stale.

### `fleet_interfaces/msg/Heartbeat`

`robot_id`, `stamp`, `sequence`. The sequence is recorded for debugging. Detection uses time, not a gap in the sequence. A reliable transport would fill those gaps by retrying, which would hide the failure mode this signal exists to expose.

### `fleet_interfaces/msg/Alert`

| Field | Values |
| --- | --- |
| `severity` | `INFO=0`, `WARN=1`, `CRITICAL=2` |
| `code` | `HEARTBEAT_LOST=1`, `LOW_BATTERY=2`, `CRITICAL_BATTERY=3`, `STUCK=4`, `HEARTBEAT_RESTORED=5`, `BATTERY_RECOVERED=6`, `STUCK_CLEARED=7` |
| `message` | One sentence a human can read without the code table |

Heartbeat loss and critical battery are `CRITICAL`. Low battery and stuck are `WARN`. Recoveries are `INFO`.

### `fleet_interfaces/msg/RobotSnapshot` and `FleetState`

`FleetState` carries `robot_count`, `online_count`, `active_alert_count`, a `RobotSnapshot[]`, and `recent_alerts` (the same `Alert` type, last 20). Each snapshot is the track: pose, battery, status, heartbeat age, dock, and the three boolean conditions. `seconds_since_heartbeat` is `-1` when no beat has arrived yet. The dashboard reads this one latched topic; `/fleet/alerts` stays the live stream for anything that wants the edge itself.

### `fleet_interfaces/srv/InjectFault`

Request: `fault` (`DEAD_BATTERY=1`, `LOST_HEARTBEAT=2`, `STUCK=3`, `CLEAR=4`) and `duration_sec`. A duration of `0` latches until `CLEAR`. Response: `success` and a short `message`.

Service name: `/fleet/<id>/inject_fault`.

### Topics and QoS

| Topic | Type | Reliability | History | Durability | Default rate |
| --- | --- | --- | --- | --- | --- |
| `/fleet/<id>/telemetry` | `Telemetry` | best effort | keep last 10 | volatile | 10 Hz |
| `/fleet/<id>/heartbeat` | `Heartbeat` | best effort | keep last 5 | volatile | 1 Hz |
| `/fleet/alerts` | `Alert` | reliable | keep last 50 | volatile | on change |
| `/fleet/state` | `FleetState` | reliable | keep last 1 | transient local | 5 Hz |

QoS must match on both ends. The profiles live in `fleet_common.qos` so the sim and the monitor cannot drift.

Publishers and subscribers are created with those profiles explicitly. Nothing here relies on the rclpy default (reliable, keep last 10, volatile), because the default is wrong for both telemetry and the latched snapshot.

## Tradeoffs

### ROS 2 Jazzy, not Humble

The brief allowed Humble or Jazzy. Jazzy is the one that matches this machine and the container.

- Jazzy Jalisco (May 2024) is an LTS release, supported through May 2029, and Ubuntu 24.04 is its Tier 1 platform. The `ros:jazzy-ros-base` image is that platform.
- Humble is also an LTS, but it is Tier 1 on Ubuntu 22.04 and it reaches end of life in May 2027. A new portfolio project started in late 2026 would be on a distro with months left, and it would not install cleanly on this host.
- Lyrical Luth (May 2026, supported through May 2031) is the newer LTS, and it is the right long-term target once the fleet images move to Ubuntu 26.04. It is outside the Humble-or-Jazzy choice, and its Tier 1 platform is not the OS this slice is developed on. Moving later is a distro bump, not an architecture change: the messages and the tracker do not use Jazzy-only APIs.

Python is deliberate. The owner’s daily stack is Python, the future anomaly model will be Python, and this monitor is not a 1 kHz control loop. rclpy is the right binding. A C++ node would only pay for itself if the slice grew into the controller or a high-rate filter.

### A pure-Python 2D sim, not Gazebo or Isaac

Gazebo (and Isaac Sim even more so) is the right tool when the question is contact, sensors, or Nav2. It is the wrong dependency for a monitor slice:

- The image grows by gigabytes, CI becomes a cache problem, and a headless GPU-less VM often cannot show the sim that justified the weight.
- The monitor’s contract is pose, battery, status, and a heartbeat. A unicycle that patrols a 20 m square produces that contract and can freeze, drop heartbeats, or zero the battery on a service call with no timing slop from a physics step.
- The failure we care about is logical (timeouts, thresholds, hysteresis), and a deterministic `step(dt)` is easier to unit test than a Gazebo world.

The cost is realism. There is no scan, no localization error, no other traffic. Milestone M2 keeps these messages and swaps the publisher for a Gazebo or Nav2 robot so the monitor does not change.

### QoS: best effort for sensing, reliable for decisions

Telemetry at 10 Hz is stale the moment the next sample exists. Reliable delivery retries old poses and can block the fresh one behind a retransmit. Best effort, keep-last, is the usual sensor profile and it is what this slice uses.

Heartbeats are best effort for a different reason. The signal is "a beat arrived in time." A reliable writer will retransmit a beat across a bad second and the monitor will conclude the link was fine. Best effort lets a lossy link look lossy. Detection is a timeout on the receiver clock, so a single dropped beat at 1 Hz does not alarm (the timeout is 3 s). A quiet robot does.

Alerts are the opposite. An operator who misses `HEARTBEAT_LOST` has lost the product. Reliable, keep-last 50. Not transient local: a late subscriber should not replay a stale critical from ten minutes ago as if it were new. History lives in SQLite.

Fleet state is a snapshot, so keep-last 1 and transient local. Late joiners render immediately. Reliable, because a missed snapshot is not replaced until the next one and the dashboard polls slowly enough that a gap is visible.

### Discovery at fleet scale

Four participants on one host with `ROS_LOCALHOST_ONLY=1` is an easy graph. The defaults do not carry a building.

- DDS multicast discovery traffic grows with the square of the participant count. Dozens of robots on a shared site network will spend real bandwidth on discovery, and a noisy Wi-Fi segment will drop it.
- Mitigations, in the order I would try them: a Fast DDS discovery server (or Cyclone’s equivalent), unicast peers, one `ROS_DOMAIN_ID` per site, and composition so a robot computer is one participant publishing many topics rather than one process per node.
- This slice still uses one process per robot on purpose, so a killed process is a real heartbeat loss. That choice is for the demo and the launch test. It is not the deployment shape for a hundred robots.

The launch file and the container set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` so a laptop running two fleets, or a shared lab network, does not merge them by accident. Jazzy still honors the older `ROS_LOCALHOST_ONLY`, but when that variable is set it overrides the new one and logs a warning, so this slice does not set it. Multi-host operation means turning localhost discovery off on purpose (milestone M4).

### Central monitor, not one monitor per robot

A per-robot watchdog is better at "my own nav stack locked up" and it survives a partition that cuts the robot off from the operator. A central monitor is better at fleet policy, one alert stream, and one database.

For a handful of robots on one machine the central monitor is the whole design. The failure mode to remember is that the monitor is now a single process: if it dies, alerts stop even though robots are healthy. The dashboard shows "link lost" in that case, which is honest, and it is not a substitute for supervising the monitor itself. A later split is a small on-robot watchdog that publishes the same `Alert` message, with the central node deduplicating by `(robot_id, code)`.

The robot list is a parameter, not a scan of the graph. Wildcard subscriptions are awkward in rclpy, and an implicit "any publisher of this type" will track a replay bag or a second fleet left on the domain. Explicit ids are the right default until there is a registry.

### SQLite, not bags and not Postgres

| Store | Fits | Does not fit |
| --- | --- | --- |
| rosbag2 | Raw telemetry replay, feeding a future model | Operator queries, "why did amr_04 alert at 14:02" |
| SQLite | Alerts and latest state, zero extra services, one file to copy onto a laptop | Concurrent writers, more than one host |
| Postgres | Multi-host monitor, several operators | This slice. It adds a service the demo does not need |

The monitor is the only writer. The dashboard does not open the file, so a reader lock never fights the node. WAL mode is on so a notebook can query the file while the monitor is running.

Bags come back in M1 as an optional recording of the topics, beside the database, not instead of it.

### Dashboard without a frontend stack

A React app would look more like a product and would add a Node toolchain to a ROS image that does not have one. Foxglove is the right long-term operator UI and it speaks ROS natively, but it is another install and it hides the part this slice is meant to show: a node with a contract and a page that renders it.

The standard-library server is enough for four robots and a floor plan. Polling at 2 Hz matches the human at the screen. A websocket is not worth the code until the map is a live point cloud.

## Milestones

**M0 — this repository.** Messages, four kinematic robots, central monitor, heartbeat / battery / stuck rules, SQLite, dashboard, CLI, Docker, unit tests, one launch test, CI. Done when a fault injected on a robot produces an alert without any change to the monitor.

**M1 — scenario harness.** YAML timelines (`at t=5s, amr_02 loses heartbeat for 8s`), a `use_sim_time` clock so runs are replayable, and an optional rosbag2 record of telemetry. The launch test becomes one scenario file instead of parameters buried in Python.

**M2 — one real stack beside the fake ones.** Bring up a single Nav2 / Gazebo robot that publishes the same `Telemetry` and `Heartbeat`. The other robots stay kinematic. The point of the exercise is that the monitor does not gain a Gazebo dependency to supervise a Gazebo robot. Isaac only if a specific sensor story appears; it is a poor default for CI.

**M3 — learned anomalies, rules kept.** This is the milestone that matches the owner’s background. Export features from the bag and the database: battery slope against distance traveled, heartbeat inter-arrival, speed residual against the commanded unicycle. Fit something boring and inspectable first (isolation forest or a one-class model on nominal patrols). Publish a score as another `Alert` code, or a sibling topic, from a node that does not import the rule tracker.

Rules stay. A model that replaces the heartbeat timeout will eventually miss a dead robot on a day the training set did not look like, and it will be harder to explain in an interview than a 3 second timer. The model’s job is the residual the thresholds miss: a battery that drains twice as fast as the distance traveled, a robot that moves but only in a tight jitter inside the stuck radius, a heartbeat that never times out but becomes irregular.

**M4 — two hosts.** Discovery server, monitor and dashboard on an operator machine, robots on another, `ROS_LOCALHOST_ONLY` off, SQLite replaced by Postgres when there is a second writer or a second reader that needs the history. Not before.

**M5 — operational polish.** Ack and shelve, alert reminders if a critical stays open, a process supervisor for the monitor, a Prometheus exporter, Foxglove bridge for people who already live there.

## Testing strategy

### Unit tests

`SimRobot`, `FleetTracker`, and `FleetStore` import neither `rclpy` nor generated messages. Pytest collects them with `PYTHONPATH` pointed at the package sources, including on a machine with no ROS install. That split is the one that matters: the rules can be reviewed and changed without a DDS graph.

Covered behavior:

- Heartbeat loss fires once, not on every tick, and a later beat emits one recovery.
- Startup grace suppresses the loss alert; grace does not apply after the first beat.
- Battery thresholds, both bands, hysteresis, and a jump straight to empty.
- Stuck requires `MOVING` plus no progress; leaving the radius or leaving `MOVING` clears it.
- Unknown robot ids are ignored.
- Kinematics: straight-line step, yaw wrap, dock charging, each fault’s effect on pose, battery, and heartbeat enablement.
- Store: alert insert order, snapshot upsert, parent directory creation.

### ROS integration and launch tests

`fleet_bringup` registers a launch test that starts a monitor and two robots with fast timers. One robot drops heartbeats and then resumes. The other takes a dead-battery fault. The test asserts on the monitor’s log line:

```text
FLEET_ALERT code=HEARTBEAT_LOST robot=amr_02
FLEET_ALERT code=HEARTBEAT_RESTORED robot=amr_02
FLEET_ALERT code=CRITICAL_BATTERY robot=amr_04
```

That is an end-to-end check of publishers, QoS compatibility, the service-free startup fault path, and the tracker. A second test, run when the workspace is sourced, checks that the Python enums and the generated message constants are the same integers.

Launch tests use `ROS_LOCALHOST_ONLY=1` and a fixed domain id so they do not attach to a fleet already running on the machine.

### Simulation scenarios

The same startup-fault parameters and the `InjectFault` service are the scenario tools for this slice.

| Scenario | Injection | Expected alert |
| --- | --- | --- |
| Dead battery | `dead_battery` | `LOW_BATTERY` and `CRITICAL_BATTERY`, status `FAULT`, heartbeat still ok |
| Lost heartbeat | `lost_heartbeat` | `HEARTBEAT_LOST`, telemetry still updates, `online` can stay true |
| Stuck robot | `stuck` | `STUCK` after the radius timeout, status stays `MOVING` |
| Recovery | `clear`, or a finite `duration_sec` | matching `*_RESTORED` / `*_CLEARED` once the condition is actually gone |

`make demo` launches the fault profile so a reviewer can watch the dashboard without typing service calls. `scripts/inject_fault.sh` is the manual path against a healthy fleet.

### CI

GitHub Actions starts `ros:jazzy-ros-base`, installs the colcon and launch-test packages, runs the ROS-free pytest first, then `colcon build` and `colcon test`. The unit-test step failing without the container is a signal that someone imported rclpy into the tracker.

CI does not start the dashboard and does not need a display.

## Out of scope for M0

Localization, maps, multi-floor frames, authentication on the dashboard, HTTPS, alert acknowledgement, dynamic robot join, and any learned model. The dashboard binds to all interfaces on its port and should not be exposed past a laptop or a demo container.

## Layout

```text
src/fleet_interfaces   messages and InjectFault
src/fleet_common       topic names, QoS, codes
src/fleet_sim          SimRobot and the robot node
src/fleet_monitor      tracker, store, monitor, dashboard, CLI
src/fleet_bringup      launch and launch test
docs/DESIGN.md         this document
```
