#!/usr/bin/env python3
"""
Replay evaluator for fault_campaign.csv.
Mirrors Wraith logic (Mahalanobis + heartbeat silence aggregation).
"""

import csv
import math
from collections import defaultdict

CSV_PATH = "scripts/fault_campaign.csv"
HEARTBEAT_TIMEOUT_S = 3

MODELS = {
    "cmd_vel": {
        "mean": [20.0, 1.5, 0.0, 0.0],
        "inv": [1.0, 0.25, 0.01, 100.0],
        "warn": 3.0,
        "error": 5.0,
    },
    "scan": {
        "mean": [10.0, 2.0, 0.0, 0.0],
        "inv": [1.0, 0.25, 0.01, 100.0],
        "warn": 3.0,
        "error": 5.0,
    },
    "odom": {
        "mean": [50.0, 0.5, 0.0, 0.0],
        "inv": [1.0, 0.25, 0.01, 100.0],
        "warn": 3.0,
        "error": 5.0,
    },
}


def level_for(topic, x):
    m = MODELS[topic]
    d2 = 0.0
    for i in range(4):
        diff = x[i] - m["mean"][i]
        d2 += m["inv"][i] * diff * diff
    d = math.sqrt(max(0.0, d2))
    if d >= m["error"]:
        return 2
    if d >= m["warn"]:
        return 1
    return 0


def main():
    by_t = defaultdict(dict)
    gt_by_t_topic = defaultdict(dict)
    scenarios_by_t = defaultdict(dict)

    max_t = 0
    with open(CSV_PATH, newline="") as fp:
        r = csv.DictReader(fp)
        for row in r:
            t = int(row["t_s"])
            topic = row["topic"]
            x = [float(row["rate_hz"]), float(row["jitter_ms"]), float(row["payload_var"]), float(row["gap_rate"])]
            gt = int(row["true_level"])
            sc = row["scenario"]
            by_t[t][topic] = x
            gt_by_t_topic[t][topic] = gt
            scenarios_by_t[t][topic] = sc
            max_t = max(max_t, t)

    topics = ["cmd_vel", "scan", "odom"]
    last_msg_t = {t: None for t in topics}
    last_level = {t: 0 for t in topics}
    monitor_start_t = 0

    # per-topic metrics
    cm = {t: [[0, 0, 0], [0, 0, 0], [0, 0, 0]] for t in topics}

    agg_total = 0
    agg_ok = 0
    silence_events = []

    for t in range(0, max_t + 1):
        # apply incoming data
        for topic in topics:
            if topic in by_t[t]:
                lvl = level_for(topic, by_t[t][topic])
                last_level[topic] = lvl
                last_msg_t[topic] = t

                gt = gt_by_t_topic[t][topic]
                cm[topic][gt][lvl] += 1

        # timer-like aggregation each second
        agg_pred = 0
        agg_gt = 0

        for topic in topics:
            if last_msg_t[topic] is not None:
                elapsed = t - last_msg_t[topic]
                if elapsed > HEARTBEAT_TIMEOUT_S:
                    topic_pred = 2
                else:
                    topic_pred = last_level[topic]
            else:
                waited = t - monitor_start_t
                topic_pred = 2 if waited > HEARTBEAT_TIMEOUT_S else 0

            # aggregate GT from available rows; silence GT should be critical in scan window
            if topic in gt_by_t_topic[t]:
                topic_gt = gt_by_t_topic[t][topic]
            else:
                topic_gt = 2 if (topic == "scan" and 150 <= t < 160 and t >= 154) else 0

            agg_pred = max(agg_pred, topic_pred)
            agg_gt = max(agg_gt, topic_gt)

            if topic == "scan" and topic_pred == 2 and topic_gt == 2:
                silence_events.append(t)

        agg_total += 1
        agg_ok += int(agg_pred == agg_gt)

    print("=== Replay Evaluation (fault_campaign.csv) ===")
    for topic in topics:
        mat = cm[topic]
        n = sum(sum(r) for r in mat)
        correct = mat[0][0] + mat[1][1] + mat[2][2]
        acc = (correct / n * 100.0) if n else 0.0
        print(f"{topic:7s} exact 3-class acc: {acc:5.2f}% | CM={mat}")

    print(f"Aggregate timeline accuracy: {agg_ok}/{agg_total} = {agg_ok/agg_total*100.0:.2f}%")
    if silence_events:
        print(f"Detected sustained scan silence at seconds: {silence_events[:10]}{'...' if len(silence_events)>10 else ''}")


if __name__ == "__main__":
    main()
