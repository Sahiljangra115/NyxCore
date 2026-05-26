#!/usr/bin/env python3
"""
Synthetic "real-world-like" evaluation harness for Wraith anomaly logic.

What it tests:
1) Per-topic feature anomaly classification (clean/warn/error) using current
   Mahalanobis models and thresholds.
2) Heartbeat silence detection behavior (> HEARTBEAT_TIMEOUT_US).

This script mirrors the scoring rules implemented in main/anomaly.c and
main/multi_monitor.c.
"""

import math
import random
from dataclasses import dataclass


@dataclass
class Model:
    mean: list
    inv_diag: list
    warn: float
    error: float


MODELS = {
    "cmd_vel": Model([20.0, 1.5, 0.0, 0.0], [1.0, 0.25, 0.01, 100.0], 3.0, 5.0),
    "scan": Model([10.0, 2.0, 0.0, 0.0], [1.0, 0.25, 0.01, 100.0], 3.0, 5.0),
    "odom": Model([50.0, 0.5, 0.0, 0.0], [1.0, 0.25, 0.01, 100.0], 3.0, 5.0),
}

HEARTBEAT_TIMEOUT_US = 3_000_000


def mahalanobis_distance_diag(model: Model, x: list) -> float:
    d2 = 0.0
    for i in range(4):
        diff = x[i] - model.mean[i]
        d2 += model.inv_diag[i] * diff * diff
    return math.sqrt(max(d2, 0.0))


def anomaly_level(model: Model, distance: float) -> int:
    if distance >= model.error:
        return 2
    if distance >= model.warn:
        return 1
    return 0


def run_per_topic_test(samples_per_topic: int = 3000, seed: int = 42):
    random.seed(seed)

    noise_clean = [0.7, 0.2, 3.0, 0.02]
    noise_warn = [0.4, 0.2, 2.0, 0.01]
    noise_error = [0.5, 0.3, 3.0, 0.02]

    all_results = {}

    for topic, model in MODELS.items():
        y_true = []
        y_pred = []

        for _ in range(samples_per_topic):
            r = random.random()
            if r < 0.6:
                cls = 0
            elif r < 0.8:
                cls = 1
            else:
                cls = 2

            x = model.mean[:]

            if cls == 0:
                for i, s in enumerate(noise_clean):
                    x[i] += random.gauss(0, s)
            elif cls == 1:
                mode = random.choice([0, 1, 2, 3])
                target = {0: 3.6, 1: 7.2, 2: 36.0, 3: 0.36}[mode]
                x[mode] += random.choice([-1, 1]) * target
                for i, s in enumerate(noise_warn):
                    x[i] += random.gauss(0, s)
            else:
                mode = random.choice([0, 1, 2, 3])
                target = {0: 6.0, 1: 12.0, 2: 60.0, 3: 0.60}[mode]
                x[mode] += random.choice([-1, 1]) * target
                for i, s in enumerate(noise_error):
                    x[i] += random.gauss(0, s)

            d = mahalanobis_distance_diag(model, x)
            yp = anomaly_level(model, d)

            y_true.append(cls)
            y_pred.append(yp)

        cm = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]
        for a, b in zip(y_true, y_pred):
            cm[a][b] += 1

        n = len(y_true)
        acc = sum(int(a == b) for a, b in zip(y_true, y_pred)) / n

        tp = sum(1 for a, b in zip(y_true, y_pred) if a > 0 and b > 0)
        tn = sum(1 for a, b in zip(y_true, y_pred) if a == 0 and b == 0)
        fp = sum(1 for a, b in zip(y_true, y_pred) if a == 0 and b > 0)
        fn = sum(1 for a, b in zip(y_true, y_pred) if a > 0 and b == 0)

        precision = tp / (tp + fp) if (tp + fp) else 0.0
        recall = tp / (tp + fn) if (tp + fn) else 0.0
        f1 = (2 * precision * recall / (precision + recall)) if (precision + recall) else 0.0

        all_results[topic] = {
            "acc": acc,
            "precision": precision,
            "recall": recall,
            "f1": f1,
            "tp": tp,
            "tn": tn,
            "fp": fp,
            "fn": fn,
            "cm": cm,
        }

    return all_results


def run_heartbeat_silence_test():
    # 30-second scenario, evaluated every 1s, scan topic drops from t=[10..14]s
    monitor_start_us = 0
    last_msg_us = {"cmd_vel": 0, "scan": 0, "odom": 0}
    last_level = {"cmd_vel": 0, "scan": 0, "odom": 0}

    correct = 0
    total = 0
    trace = []

    for t_s in range(31):
        now_us = t_s * 1_000_000
        if monitor_start_us == 0:
            monitor_start_us = now_us

        # cmd_vel + odom always present
        for topic in ["cmd_vel", "odom"]:
            last_msg_us[topic] = now_us
            last_level[topic] = 0

        # scan dropout window
        if not (10 <= t_s <= 14):
            last_msg_us["scan"] = now_us
            last_level["scan"] = 0

        # aggregate level logic (mirrors multi_monitor_compute silence behavior)
        agg_level = 0
        for topic in ["cmd_vel", "scan", "odom"]:
            if last_msg_us[topic] > 0:
                elapsed_us = now_us - last_msg_us[topic]
                topic_level = 2 if elapsed_us > HEARTBEAT_TIMEOUT_US else last_level[topic]
            else:
                waited_us = now_us - monitor_start_us
                topic_level = 2 if waited_us > HEARTBEAT_TIMEOUT_US else last_level[topic]

            agg_level = max(agg_level, topic_level)

        expected_level = 2 if (13 <= t_s <= 14) else 0
        correct += int(agg_level == expected_level)
        total += 1

        trace.append((t_s, last_msg_us["scan"] / 1e6, agg_level, expected_level))

    return {
        "accuracy": correct / total,
        "correct": correct,
        "total": total,
        "trace": trace,
    }


def main():
    per_topic = run_per_topic_test()
    silence = run_heartbeat_silence_test()

    print("=== Synthetic per-topic anomaly test ===")
    for topic, r in per_topic.items():
        print(
            f"{topic:7s} | exact-3class-acc={r['acc']*100:5.2f}% | "
            f"anomaly_F1={r['f1']:.3f} | precision={r['precision']:.3f} recall={r['recall']:.3f} | "
            f"FP={r['fp']} FN={r['fn']}"
        )
        print(f"  CM rows=true(0/1/2), cols=pred(0/1/2): {r['cm']}")

    print("\n=== Heartbeat silence scenario ===")
    for t_s, scan_last_s, agg, exp in silence["trace"]:
        if t_s in [9, 10, 11, 12, 13, 14, 15]:
            print(f"t={t_s:2d}s | scan_last={scan_last_s:4.1f}s | agg_level={agg} | expected={exp}")

    print(
        f"Heartbeat aggregate accuracy: "
        f"{silence['correct']}/{silence['total']} = {silence['accuracy']*100:.2f}%"
    )


if __name__ == "__main__":
    main()
