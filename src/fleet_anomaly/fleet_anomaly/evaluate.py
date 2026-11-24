"""Score untouched seeds and compare the forest with the rule monitor.

Seeds 200+ are not used by train.py. Numbers written here are the ones to quote.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from fleet_anomaly.features import FEATURE_NAMES, WINDOW_SEC
from fleet_anomaly.model import fit_isolation_forest, forest_anomaly_score, load_model
from fleet_anomaly.simulate import HEARTBEAT_PERIOD, STEP_DT, TELEMETRY_DT, _route, collect_trace
from fleet_anomaly.train import build_dataset
from fleet_common.codes import AlertCode, Status
from fleet_monitor.logic import FleetTracker, TelemetrySample, TrackerConfig
from fleet_sim.robot import SimRobot

RULE_CODES = {
    AlertCode.HEARTBEAT_LOST,
    AlertCode.LOW_BATTERY,
    AlertCode.CRITICAL_BATTERY,
    AlertCode.STUCK,
}
FAULTS = ("excess_drain", "wheel_slip", "heartbeat_jitter")


def _rules_fired(seed: int, fault: str | None, fault_at: float, duration_sec: float) -> bool:
    config = _route(seed)
    robot = SimRobot(config)
    tracker = FleetTracker([config.robot_id], TrackerConfig(), 0.0)
    ticks = int(round(duration_sec / STEP_DT))
    next_telemetry = 0.0
    for index in range(ticks):
        now = index * STEP_DT
        if fault and robot.fault != fault and now >= fault_at:
            robot.apply_fault(fault, now)
        robot.step(STEP_DT, now)
        events = []
        if robot.consume_heartbeat(now, HEARTBEAT_PERIOD):
            events.extend(tracker.on_heartbeat(config.robot_id, now))
        if now + 1e-9 >= next_telemetry:
            events.extend(
                tracker.on_telemetry(
                    config.robot_id,
                    TelemetrySample(
                        x=robot.x,
                        y=robot.y,
                        yaw=robot.yaw,
                        battery_percent=robot.battery,
                        linear_speed=robot.linear_speed,
                        status=Status(int(robot.status)),
                    ),
                    now,
                )
            )
            next_telemetry += TELEMETRY_DT
        events.extend(tracker.tick(now))
        if any(event.code in RULE_CODES for event in events):
            return True
    return False


def _detect(model, trace, fault_at: float) -> tuple[bool, float | None]:
    for stamp, vector in trace:
        if stamp < fault_at:
            continue
        scored = model.score(vector)
        if scored.active:
            return True, stamp - fault_at
    return False, None


def _prf(tp: int, fp: int, fn: int) -> dict[str, float]:
    precision = tp / (tp + fp) if tp + fp else 0.0
    recall = tp / (tp + fn) if tp + fn else 0.0
    f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
    return {"precision": precision, "recall": recall, "f1": f1}


def run_evaluation(model_path: Path) -> dict:
    model = load_model(model_path)
    nominal_seeds = list(range(200, 220))
    fault_seeds = {fault: list(range(300 + 40 * index, 312 + 40 * index)) for index, fault in enumerate(FAULTS)}
    duration = 42.0
    fault_at = 12.0

    nominal_hit = 0
    nominal_windows = 0
    nominal_window_hits = 0
    nominal_scores: list[float] = []
    for seed in nominal_seeds:
        trace = collect_trace(seed, duration_sec=duration, fault=None, fault_at=duration)
        scores = [model.score(vector).value for _, vector in trace]
        nominal_scores.extend(scores)
        nominal_windows += len(scores)
        hits = sum(score >= model.threshold for score in scores)
        nominal_window_hits += hits
        if hits:
            nominal_hit += 1

    per_fault = {}
    fault_scores: dict[str, list[float]] = {}
    fault_detected = 0
    fault_total = 0
    for fault, seeds in fault_seeds.items():
        latencies = []
        detected = 0
        scores = []
        for seed in seeds:
            trace = collect_trace(seed, duration_sec=duration, fault=fault, fault_at=fault_at)
            hit, latency = _detect(model, trace, fault_at)
            detected += int(hit)
            if latency is not None:
                latencies.append(latency)
            scores.extend(model.score(vector).value for stamp, vector in trace if stamp >= fault_at)
        fault_detected += detected
        fault_total += len(seeds)
        fault_scores[fault] = scores
        per_fault[fault] = {
            "trials": len(seeds),
            "detected": detected,
            "recall": detected / len(seeds) if seeds else 0.0,
            "latency_median_sec": float(np.median(latencies)) if latencies else None,
            "latency_max_sec": float(np.max(latencies)) if latencies else None,
        }

    # Rules on a smaller shared slice of the same scenario definitions.
    rule_nominal = sum(_rules_fired(seed, None, duration, duration) for seed in nominal_seeds[:8])
    rule_fault = {}
    rule_tp = 0
    rule_trials = 0
    for fault, seeds in fault_seeds.items():
        fired = sum(_rules_fired(seed, fault, fault_at, duration) for seed in seeds[:6])
        rule_fault[fault] = {"trials": 6, "fired": fired}
        rule_tp += fired
        rule_trials += 6

    model_prf = _prf(fault_detected, nominal_hit, fault_total - fault_detected)
    rules_prf = _prf(rule_tp, rule_nominal, rule_trials - rule_tp)
    forest = _forest_comparison()
    return {
        "threshold": model.threshold,
        "window_sec": model.window_sec,
        "feature_names": list(FEATURE_NAMES),
        "nominal_trials": len(nominal_seeds),
        "nominal_trials_with_alert": nominal_hit,
        "false_alarm_rate_trials": nominal_hit / len(nominal_seeds),
        "nominal_windows": nominal_windows,
        "nominal_windows_above_threshold": nominal_window_hits,
        "false_alarm_rate_windows": nominal_window_hits / nominal_windows if nominal_windows else 0.0,
        "nominal_score_max": float(np.max(nominal_scores)) if nominal_scores else None,
        "nominal_score_mean": float(np.mean(nominal_scores)) if nominal_scores else None,
        "per_fault": per_fault,
        "fault_scores": {key: [float(value) for value in values] for key, values in fault_scores.items()},
        "nominal_scores": [float(value) for value in nominal_scores],
        "model": model_prf,
        "rules": rules_prf,
        "rules_detail": {"nominal_false_alarms": rule_nominal, "nominal_trials": 8, "per_fault": rule_fault},
        "forest": forest,
    }


def _forest_comparison() -> dict:
    """Refit the isolation forest on the training routes and score the eval seeds.

    This is the negative result that motivated the Gaussian: report it, do not ship it.
    """
    train_rows, holdout_rows, _tune = build_dataset()
    forest = fit_isolation_forest(train_rows, seed=7)
    holdout_scores = forest_anomaly_score(forest, holdout_rows)
    threshold = float(np.max(holdout_scores))
    per_fault = {}
    for fault, seeds in {
        fault: list(range(300 + 40 * index, 308 + 40 * index)) for index, fault in enumerate(FAULTS)
    }.items():
        detected = 0
        for seed in seeds:
            trace = collect_trace(seed, duration_sec=42.0, fault=fault, fault_at=12.0)
            hit = False
            for stamp, vector in trace:
                if stamp < 12.0:
                    continue
                score = float(forest_anomaly_score(forest, np.asarray(vector, dtype=float).reshape(1, -1))[0])
                if score > threshold:
                    hit = True
                    break
            detected += int(hit)
        per_fault[fault] = {"detected": detected, "trials": len(seeds), "recall": detected / len(seeds)}
    return {"threshold": threshold, "per_fault": per_fault}


def _write_plots(result: dict, plot_dir: Path) -> list[str]:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plot_dir.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(8.2, 4.4))
    series = [("nominal", result["nominal_scores"], "#9cba6a")]
    colors = {"excess_drain": "#e2a43a", "wheel_slip": "#79b0c2", "heartbeat_jitter": "#d98b6a"}
    for fault, color in colors.items():
        series.append((fault, result["fault_scores"][fault], color))
    for index, (label, values, color) in enumerate(series):
        jitter = (np.random.default_rng(index).random(len(values)) - 0.5) * 0.28
        ax.scatter(np.full(len(values), index) + jitter, values, s=16, c=color, alpha=0.75, linewidths=0)
    ax.axhline(result["threshold"], color="#e15b3c", linewidth=1.2, label="threshold")
    ax.set_xticks(range(len(series)))
    ax.set_xticklabels([label.replace("_", " ") for label, _, _ in series])
    ax.set_ylabel("anomaly score (higher is worse)")
    ax.set_title("Held-out windows")
    ax.legend(frameon=False)
    fig.tight_layout()
    scores_path = plot_dir / "evaluation_scores.png"
    fig.savefig(scores_path, dpi=140)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(7.2, 4.2))
    labels = ["precision", "recall", "F1"]
    model_vals = [result["model"][key] for key in ("precision", "recall", "f1")]
    rule_vals = [result["rules"][key] for key in ("precision", "recall", "f1")]
    xpos = np.arange(len(labels))
    ax.bar(xpos - 0.18, rule_vals, width=0.36, color="#8d8878", label="rules only")
    ax.bar(xpos + 0.18, model_vals, width=0.36, color="#e2a43a", label="one-class Gaussian")
    ax.set_xticks(xpos)
    ax.set_xticklabels(labels)
    ax.set_ylim(0, 1.05)
    ax.set_ylabel("score")
    ax.set_title("Subtle-fault trials")
    ax.legend(frameon=False)
    fig.tight_layout()
    metrics_path = plot_dir / "evaluation_metrics.png"
    fig.savefig(metrics_path, dpi=140)
    plt.close(fig)
    return [scores_path.name, metrics_path.name]


def _fmt(value: float | None) -> str:
    if value is None:
        return "n/a"
    return f"{value:.3f}"


def write_report(result: dict, report_path: Path, plot_names: list[str]) -> None:
    lines = [
        "# Anomaly evaluation",
        "",
        "One-class Gaussian (Mahalanobis distance from the nominal cloud), trained on healthy patrols only.",
        "The trials below use route seeds that `train.py` does not read.",
        "Subtle faults start at t = 12 s. A trial counts as detected when any later window crosses the stored threshold.",
        "The rule column is the existing heartbeat, battery, and stuck monitor on the same scenarios.",
        "",
        "## Operating point",
        "",
        f"- Window: {result['window_sec']:.0f} s",
        f"- Features: {', '.join(result['feature_names'])}",
        f"- Threshold: {_fmt(result['threshold'])} (higher score is more anomalous)",
        f"- Healthy trials: {result['nominal_trials']}",
        f"- Healthy trials with at least one alert: {result['nominal_trials_with_alert']}",
        f"- Trial false-alarm rate: {_fmt(result['false_alarm_rate_trials'])}",
        f"- Window false-alarm rate: {_fmt(result['false_alarm_rate_windows'])} "
        f"({result['nominal_windows_above_threshold']} / {result['nominal_windows']})",
        f"- Max healthy score: {_fmt(result['nominal_score_max'])}",
        "",
        "## Model versus rules",
        "",
        "Rules are scored on the first 8 healthy trials and the first 6 trials of each fault.",
        "The model is scored on all 20 healthy trials and 12 trials of each fault.",
        "",
        "| Detector | Precision | Recall | F1 |",
        "| --- | --- | --- | --- |",
        f"| Rules only | {_fmt(result['rules']['precision'])} | {_fmt(result['rules']['recall'])} | {_fmt(result['rules']['f1'])} |",
        f"| One-class Gaussian | {_fmt(result['model']['precision'])} | {_fmt(result['model']['recall'])} | {_fmt(result['model']['f1'])} |",
        "",
        "## Per fault",
        "",
        "| Fault | Detected | Recall | Median latency (s) | Max latency (s) | Rule firings |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for fault, stats in result["per_fault"].items():
        rules = result["rules_detail"]["per_fault"][fault]
        lines.append(
            f"| {fault} | {stats['detected']} / {stats['trials']} | {_fmt(stats['recall'])} | "
            f"{_fmt(stats['latency_median_sec'])} | {_fmt(stats['latency_max_sec'])} | "
            f"{rules['fired']} / {rules['trials']} |"
        )
    lines.extend(
        [
            "",
            "Latency is measured from fault onset to the first window whose score crosses the threshold.",
            "That window is still 10 s long, so it still contains healthy samples from before the fault.",
            "These fault sizes pull the mixed window over the threshold in a few seconds, which is why the median is well under the window length.",
            "",
            "## Plots",
            "",
        ]
    )
    for name in plot_names:
        lines.append(f"![{name}]({name})")
        lines.append("")
    lines.extend(
        [
            "## Why this is not an isolation forest",
            "",
            "A forest fit on the same nominal windows, with a threshold at the worst held-out healthy score, "
            "does not treat heartbeat jitter as anomalous. Healthy jitter is exactly zero, so that feature has "
            "no range for the forest to split. Drain and slip still move features that vary a little on healthy patrols, "
            "and the forest can see those.",
            "",
            "| Fault | Isolation forest recall |",
            "| --- | --- |",
        ]
    )
    for fault, stats in result["forest"]["per_fault"].items():
        lines.append(
            f"| {fault} | {_fmt(stats['recall'])} ({stats['detected']} / {stats['trials']}) |"
        )
    lines.extend(
        [
            "",
            "Healthy scores should sit under the threshold line. The three fault clouds should sit above it. "
            "The bar chart is the trial-level comparison of the rules and the Gaussian model.",
            "",
        ]
    )
    lines.append("")
    report_path.write_text("\n".join(lines), encoding="utf-8")


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Evaluate the Fleetwatch anomaly model.")
    parser.add_argument(
        "--model",
        type=Path,
        default=Path(__file__).resolve().parent / "models" / "anomaly.joblib",
    )
    parser.add_argument("--report", type=Path, default=Path("docs/EVALUATION.md"))
    parser.add_argument("--plot-dir", type=Path, default=Path("docs"))
    args = parser.parse_args(argv)
    result = run_evaluation(args.model)
    plot_names = _write_plots(result, args.plot_dir)
    # Plots are referenced by basename next to the report when plot-dir is docs/.
    write_report(result, args.report, plot_names)
    print(
        f"model F1={result['model']['f1']:.3f} recall={result['model']['recall']:.3f} "
        f"FAR={result['false_alarm_rate_trials']:.3f} rules F1={result['rules']['f1']:.3f}"
    )
    print(f"wrote {args.report}")


if __name__ == "__main__":
    main()
