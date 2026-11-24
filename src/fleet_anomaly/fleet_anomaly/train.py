"""Fit an isolation forest on nominal patrols and calibrate the alert threshold.

The forest never sees a fault. A tune set of the three subtle faults is used
only to place the threshold in the gap above held-out healthy windows, when
that gap exists. Evaluation seeds are a different range and are not read here.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from fleet_anomaly.features import WINDOW_SEC
from fleet_anomaly.model import fit_model, save_model
from fleet_anomaly.simulate import collect_windows

FAULTS = ("excess_drain", "wheel_slip", "heartbeat_jitter")
DEFAULT_OUTPUT = Path(__file__).resolve().parent / "models" / "anomaly.joblib"


def build_dataset(seed: int = 7):
    del seed  # route seeds below are the dataset, not a second RNG
    train_rows: list[list[float]] = []
    for route in range(1, 17):
        train_rows.extend(collect_windows(route, duration_sec=46.0, stride_sec=4.0))
    holdout_rows: list[list[float]] = []
    for route in range(17, 25):
        holdout_rows.extend(collect_windows(route, duration_sec=46.0, stride_sec=4.0))
    tune_rows: list[list[float]] = []
    for fault in FAULTS:
        for route in range(400, 406):
            tune_rows.extend(
                collect_windows(
                    route,
                    duration_sec=32.0,
                    fault=fault,
                    fault_at=0.0,
                    stride_sec=5.0,
                )
            )
    return np.asarray(train_rows, dtype=float), np.asarray(holdout_rows, dtype=float), np.asarray(tune_rows, dtype=float)


def calibrate(nominal_scores: np.ndarray, fault_scores: np.ndarray) -> tuple[float, str]:
    nominal_max = float(np.max(nominal_scores))
    fault_min = float(np.min(fault_scores))
    if fault_min > nominal_max:
        threshold = nominal_max + 0.25 * (fault_min - nominal_max)
        rule = "quarter of the way from the worst held-out healthy window to the mildest tune-set fault window"
        return threshold, rule
    threshold = float(np.quantile(nominal_scores, 0.995))
    return threshold, "99.5th percentile of held-out healthy scores, because the tune faults overlapped them"


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Train the Fleetwatch anomaly model.")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args(argv)

    train_rows, holdout_rows, tune_rows = build_dataset(args.seed)
    if len(train_rows) < 20 or len(holdout_rows) < 5 or len(tune_rows) < 5:
        raise SystemExit(
            f"not enough windows (train={len(train_rows)} holdout={len(holdout_rows)} tune={len(tune_rows)})"
        )
    model = fit_model(train_rows, seed=args.seed, threshold=0.0, window_sec=WINDOW_SEC)
    holdout_scores = model.score_matrix(holdout_rows)
    tune_scores = model.score_matrix(tune_rows)
    threshold, rule = calibrate(holdout_scores, tune_scores)
    model.threshold = threshold
    extra = {
        "threshold_rule": rule,
        "train_windows": int(len(train_rows)),
        "holdout_windows": int(len(holdout_rows)),
        "tune_fault_windows": int(len(tune_rows)),
        "holdout_score_max": float(np.max(holdout_scores)),
        "holdout_score_mean": float(np.mean(holdout_scores)),
        "tune_fault_score_min": float(np.min(tune_scores)),
        "tune_fault_score_mean": float(np.mean(tune_scores)),
    }
    save_model(model, args.output, extra)
    print(json.dumps({"output": str(args.output), "threshold": threshold, **extra}, indent=2))


if __name__ == "__main__":
    main()
