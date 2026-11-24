"""Sliding-window features from pose, battery, reported speed, and heartbeats.

No ROS imports. A window is ready once it covers `duration_sec` of telemetry
with enough motion to make a drain-per-metre number meaningful. Charging
segments are left out of the drain features so a dock visit is not an anomaly.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from fleet_common.codes import Status

FEATURE_NAMES = (
    "battery_per_meter",
    "battery_drop_per_sec",
    "speed_residual",
    "heartbeat_jitter_s",
)

WINDOW_SEC = 10.0
MIN_DISTANCE_M = 0.5
MIN_MOVING_SEC = 2.0


@dataclass(frozen=True)
class TelemetryPoint:
    t: float
    x: float
    y: float
    battery_percent: float
    reported_speed: float
    status: int


def _pstdev(values: list[float]) -> float:
    if len(values) < 2:
        return 0.0
    mean = sum(values) / len(values)
    variance = sum((value - mean) ** 2 for value in values) / len(values)
    return math.sqrt(variance)


class FeatureWindow:
    def __init__(self, duration_sec: float = WINDOW_SEC):
        if duration_sec <= 0.0:
            raise ValueError("duration_sec must be positive")
        self.duration_sec = float(duration_sec)
        self._samples: deque[TelemetryPoint] = deque()
        self._beats: deque[float] = deque()

    def add_telemetry(self, point: TelemetryPoint) -> None:
        if self._samples and point.t < self._samples[-1].t:
            raise ValueError("telemetry timestamps must not go backwards")
        self._samples.append(point)
        self._trim(point.t)

    def add_heartbeat(self, t: float) -> None:
        if self._beats and t < self._beats[-1]:
            raise ValueError("heartbeat timestamps must not go backwards")
        self._beats.append(t)
        if self._samples:
            self._trim(self._samples[-1].t)

    def ready(self) -> bool:
        if len(self._samples) < 4:
            return False
        return self._samples[-1].t - self._samples[0].t >= self.duration_sec * 0.95

    def features(self) -> dict[str, float] | None:
        if not self.ready():
            return None
        distance = 0.0
        moving_time = 0.0
        battery_drop = 0.0
        residual_weighted = 0.0
        samples = list(self._samples)
        for previous, current in zip(samples, samples[1:]):
            dt = current.t - previous.t
            if dt <= 1e-6:
                continue
            moving = previous.status == int(Status.MOVING) and current.status == int(Status.MOVING)
            if not moving:
                continue
            step = math.hypot(current.x - previous.x, current.y - previous.y)
            observed = step / dt
            distance += step
            moving_time += dt
            battery_drop += max(0.0, previous.battery_percent - current.battery_percent)
            residual_weighted += (current.reported_speed - observed) * dt
        if distance < MIN_DISTANCE_M or moving_time < MIN_MOVING_SEC:
            return None
        intervals = self._heartbeat_intervals()
        jitter = _pstdev(intervals) if len(intervals) >= 3 else 0.0
        return {
            "battery_per_meter": battery_drop / distance,
            "battery_drop_per_sec": battery_drop / moving_time,
            "speed_residual": residual_weighted / moving_time,
            "heartbeat_jitter_s": jitter,
        }

    def vector(self) -> list[float] | None:
        values = self.features()
        if values is None:
            return None
        return [values[name] for name in FEATURE_NAMES]

    def _heartbeat_intervals(self) -> list[float]:
        if not self._samples:
            return []
        start = self._samples[0].t
        beats = [beat for beat in self._beats if beat >= start - 1e-6]
        return [right - left for left, right in zip(beats, beats[1:]) if right > left]

    def _trim(self, latest: float) -> None:
        while len(self._samples) > 2 and latest - self._samples[0].t > self.duration_sec:
            self._samples.popleft()
        while self._beats and latest - self._beats[0] > self.duration_sec + 1.0:
            self._beats.popleft()
