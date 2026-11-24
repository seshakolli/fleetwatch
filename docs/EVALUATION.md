# Anomaly evaluation

One-class Gaussian (Mahalanobis distance from the nominal cloud), trained on healthy patrols only.
The trials below use route seeds that `train.py` does not read.
Subtle faults start at t = 12 s. A trial counts as detected when any later window crosses the stored threshold.
The rule column is the existing heartbeat, battery, and stuck monitor on the same scenarios.

## Operating point

- Window: 10 s
- Features: battery_per_meter, battery_drop_per_sec, speed_residual, heartbeat_jitter_s
- Threshold: 5.067 (higher score is more anomalous)
- Healthy trials: 20
- Healthy trials with at least one alert: 0
- Trial false-alarm rate: 0.000
- Window false-alarm rate: 0.000 (0 / 640)
- Max healthy score: 0.906

## Model versus rules

Rules are scored on the first 8 healthy trials and the first 6 trials of each fault.
The model is scored on all 20 healthy trials and 12 trials of each fault.

| Detector | Precision | Recall | F1 |
| --- | --- | --- | --- |
| Rules only | 0.000 | 0.000 | 0.000 |
| One-class Gaussian | 1.000 | 1.000 | 1.000 |

## Per fault

| Fault | Detected | Recall | Median latency (s) | Max latency (s) | Rule firings |
| --- | --- | --- | --- | --- | --- |
| excess_drain | 12 / 12 | 1.000 | 2.000 | 2.000 | 0 / 6 |
| wheel_slip | 12 / 12 | 1.000 | 3.000 | 4.000 | 0 / 6 |
| heartbeat_jitter | 12 / 12 | 1.000 | 3.000 | 3.000 | 0 / 6 |

Latency is measured from fault onset to the first window whose score crosses the threshold.
That window is still 10 s long, so it still contains healthy samples from before the fault.
These fault sizes pull the mixed window over the threshold in a few seconds, which is why the median is well under the window length.

## Plots

![evaluation_scores.png](evaluation_scores.png)

![evaluation_metrics.png](evaluation_metrics.png)

## Why this is not an isolation forest

A forest fit on the same nominal windows, with a threshold at the worst held-out healthy score, does not treat heartbeat jitter as anomalous. Healthy jitter is exactly zero, so that feature has no range for the forest to split. Drain and slip still move features that vary a little on healthy patrols, and the forest can see those.

| Fault | Isolation forest recall |
| --- | --- |
| excess_drain | 0.500 (4 / 8) |
| wheel_slip | 1.000 (8 / 8) |
| heartbeat_jitter | 0.125 (1 / 8) |

Healthy scores should sit under the threshold line. The three fault clouds should sit above it. The bar chart is the trial-level comparison of the rules and the Gaussian model.

