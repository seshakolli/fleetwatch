"""SQLite history for alerts and the latest pose of each robot.

The dashboard does not read this file. It exists so a restarted UI, or a
notebook, can still ask what happened. The monitor is the only writer.
"""

from __future__ import annotations

import os
import sqlite3

from fleet_monitor.logic import AlertEvent, RobotView


class FleetStore:
    def __init__(self, path: str):
        parent = os.path.dirname(path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        self.path = path
        self._conn = sqlite3.connect(path, check_same_thread=False)
        self._conn.execute("PRAGMA journal_mode=WAL")
        self._conn.execute(
            """
            CREATE TABLE IF NOT EXISTS alerts (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                stamp REAL NOT NULL,
                robot_id TEXT NOT NULL,
                severity INTEGER NOT NULL,
                code INTEGER NOT NULL,
                message TEXT NOT NULL
            )
            """
        )
        self._conn.execute(
            """
            CREATE TABLE IF NOT EXISTS robot_state (
                robot_id TEXT PRIMARY KEY,
                stamp REAL NOT NULL,
                x REAL NOT NULL,
                y REAL NOT NULL,
                yaw REAL NOT NULL,
                battery_percent REAL NOT NULL,
                status INTEGER NOT NULL,
                heartbeat_ok INTEGER NOT NULL,
                seconds_since_heartbeat REAL NOT NULL,
                online INTEGER NOT NULL
            )
            """
        )
        self._conn.commit()

    def add_alert(self, stamp: float, event: AlertEvent) -> None:
        self._conn.execute(
            """
            INSERT INTO alerts (stamp, robot_id, severity, code, message)
            VALUES (?, ?, ?, ?, ?)
            """,
            (stamp, event.robot_id, int(event.severity), int(event.code), event.message),
        )
        self._conn.commit()

    def recent_alerts(self, limit: int = 20) -> list[dict]:
        rows = self._conn.execute(
            """
            SELECT stamp, robot_id, severity, code, message
            FROM alerts
            ORDER BY id DESC
            LIMIT ?
            """,
            (limit,),
        ).fetchall()
        return [
            {
                "stamp": row[0],
                "robot_id": row[1],
                "severity": row[2],
                "code": row[3],
                "message": row[4],
            }
            for row in rows
        ]

    def save_robot(self, stamp: float, robot: RobotView) -> None:
        self._conn.execute(
            """
            INSERT INTO robot_state (
                robot_id, stamp, x, y, yaw, battery_percent, status,
                heartbeat_ok, seconds_since_heartbeat, online
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            ON CONFLICT(robot_id) DO UPDATE SET
                stamp = excluded.stamp,
                x = excluded.x,
                y = excluded.y,
                yaw = excluded.yaw,
                battery_percent = excluded.battery_percent,
                status = excluded.status,
                heartbeat_ok = excluded.heartbeat_ok,
                seconds_since_heartbeat = excluded.seconds_since_heartbeat,
                online = excluded.online
            """,
            (
                robot.robot_id,
                stamp,
                robot.x,
                robot.y,
                robot.yaw,
                robot.battery_percent,
                int(robot.status),
                1 if robot.heartbeat_ok else 0,
                robot.seconds_since_heartbeat,
                1 if robot.online else 0,
            ),
        )
        self._conn.commit()

    def load_robots(self) -> list[dict]:
        rows = self._conn.execute(
            """
            SELECT robot_id, stamp, x, y, yaw, battery_percent, status,
                   heartbeat_ok, seconds_since_heartbeat, online
            FROM robot_state
            ORDER BY robot_id
            """
        ).fetchall()
        return [
            {
                "robot_id": row[0],
                "stamp": row[1],
                "x": row[2],
                "y": row[3],
                "yaw": row[4],
                "battery_percent": row[5],
                "status": row[6],
                "heartbeat_ok": bool(row[7]),
                "seconds_since_heartbeat": row[8],
                "online": bool(row[9]),
            }
            for row in rows
        ]

    def close(self) -> None:
        self._conn.close()
