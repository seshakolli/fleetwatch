"""One-class Gaussian on nominal patrol windows.

An isolation forest was the first fit. It cannot raise a feature that never
varies in the training set: every healthy heartbeat here is a 1 second timer,
so the forest has an empty range to split and jitter windows score as inliers.
The shipped model is a Mahalanobis distance from the nominal mean, with a
variance floor so a constant healthy feature can still move. Training data
are nominal windows only. The alert threshold is calibrated afterwards.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import joblib
import numpy as np
from sklearn.covariance import EmpiricalCovariance
from sklearn.ensemble import IsolationForest

from fleet_anomaly.features import FEATURE_NAMES

ARTIFACT_VERSION = "0.2.0"
# Floors are in feature units. They sit above numerical noise and below the
# subtle faults, so a healthy cloud stays inside a few stds.
VARIANCE_FLOOR = np.array([0.02, 0.01, 0.02, 0.05], dtype=float)


@dataclass(frozen=True)
class Score:
    value: float
    active: bool
    top_features: str


@dataclass
class AnomalyModel:
    mean: np.ndarray
    precision: np.ndarray
    std: np.ndarray
    threshold: float
    feature_names: tuple[str, ...]
    window_sec: float
    version: str
    seed: int
    covariance: EmpiricalCovariance

    def score(self, vector: list[float] | np.ndarray) -> Score:
        row = np.asarray(vector, dtype=float).reshape(1, -1)
        if row.shape[1] != len(self.feature_names):
            raise ValueError(
                f"expected {len(self.feature_names)} features, got {row.shape[1]}"
            )
        value = float(self.score_matrix(row)[0])
        raw = row.ravel()
        z = (raw - self.mean) / self.std
        order = np.argsort(-np.abs(z))
        parts = []
        for index in order[:2]:
            if abs(z[index]) < 1.5:
                continue
            parts.append(
                f"{self.feature_names[index]}={raw[index]:.3f} (z={z[index]:.1f})"
            )
        return Score(value=value, active=value >= self.threshold, top_features=", ".join(parts))

    def score_matrix(self, rows: np.ndarray) -> np.ndarray:
        diff = np.asarray(rows, dtype=float) - self.mean
        # Squared Mahalanobis, then square root so the score is in std units.
        left = diff @ self.precision
        squared = np.einsum("ij,ij->i", left, diff)
        return np.sqrt(np.maximum(squared, 0.0))


def _precision_from(rows: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, EmpiricalCovariance]:
    estimator = EmpiricalCovariance().fit(rows)
    covariance = np.asarray(estimator.covariance_, dtype=float) + np.diag(VARIANCE_FLOOR ** 2)
    precision = np.linalg.inv(covariance)
    mean = np.asarray(estimator.location_, dtype=float)
    std = np.sqrt(np.diag(covariance))
    estimator.covariance_ = covariance
    estimator.precision_ = precision
    estimator.location_ = mean
    return mean, precision, std, estimator


def fit_model(
    rows: np.ndarray,
    *,
    seed: int,
    threshold: float,
    window_sec: float,
) -> AnomalyModel:
    if rows.ndim != 2 or rows.shape[1] != len(FEATURE_NAMES):
        raise ValueError(f"rows must be (n, {len(FEATURE_NAMES)})")
    if len(rows) < 20:
        raise ValueError("need at least 20 nominal windows to fit the nominal cloud")
    mean, precision, std, estimator = _precision_from(rows)
    return AnomalyModel(
        mean=mean,
        precision=precision,
        std=std,
        threshold=float(threshold),
        feature_names=FEATURE_NAMES,
        window_sec=float(window_sec),
        version=ARTIFACT_VERSION,
        seed=int(seed),
        covariance=estimator,
    )


def fit_isolation_forest(rows: np.ndarray, *, seed: int) -> IsolationForest:
    """Baseline that the evaluation report compares against. Not the shipped model."""
    forest = IsolationForest(
        n_estimators=200,
        contamination=0.01,
        random_state=seed,
        n_jobs=1,
    )
    forest.fit(rows)
    return forest


def forest_anomaly_score(forest: IsolationForest, rows: np.ndarray) -> np.ndarray:
    return -forest.decision_function(rows)


def save_model(model: AnomalyModel, path: str | Path, extra: dict | None = None) -> None:
    destination = Path(path)
    destination.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "version": model.version,
        "seed": model.seed,
        "feature_names": list(model.feature_names),
        "mean": model.mean,
        "precision": model.precision,
        "std": model.std,
        "threshold": model.threshold,
        "window_sec": model.window_sec,
        "covariance": model.covariance,
        "variance_floor": VARIANCE_FLOOR,
        "extra": extra or {},
    }
    joblib.dump(payload, destination)


def load_model(path: str | Path) -> AnomalyModel:
    payload = joblib.load(Path(path))
    names = tuple(payload["feature_names"])
    if names != FEATURE_NAMES:
        raise ValueError(f"artifact features {names} do not match {FEATURE_NAMES}")
    return AnomalyModel(
        mean=np.asarray(payload["mean"], dtype=float),
        precision=np.asarray(payload["precision"], dtype=float),
        std=np.asarray(payload["std"], dtype=float),
        threshold=float(payload["threshold"]),
        feature_names=names,
        window_sec=float(payload["window_sec"]),
        version=str(payload["version"]),
        seed=int(payload["seed"]),
        covariance=payload["covariance"],
    )
