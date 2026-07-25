#!/usr/bin/env python3
"""
Replay evaluator for fault_campaign.csv.
Mirrors Wraith logic: per-topic level = max(Mahalanobis, autoencoder), then
worst-case aggregation with heartbeat silence, same as multi_monitor_compute.

Models come from scripts/model_params.json; the silence window comes from
scripts/fault_schedule.py (same definitions the generator uses).

CAVEAT (do not cite these numbers as detector accuracy):
generate_fault_campaign_csv.py derives every `true_level` label by comparing
the injected fault magnitude, in sigma units, against Stage A's own
warn/error thresholds. Ground truth is therefore a function of the detector
being measured. Consequences:

- Per-topic accuracy for Stage A is close to tautological. It measures
  whether added noise pushed a sample across a band edge, nothing more.
- Stage B is penalised by construction. Every second where the autoencoder
  escalates and Mahalanobis does not is scored as an error, even when the
  autoencoder is right, because the label only knows about Stage A.
- The aggregate figure is best read as a Stage-A vs Stage-A+B disagreement
  rate, not as detection performance.

An honest evaluation needs labels fixed by the injection design (which fault
was applied, and how severe it was declared to be) independently of any
threshold the detector uses. That is open work; see PLAN.md.
"""

import csv
from collections import defaultdict
from pathlib import Path

import wraith_common
from wraith_common import HEARTBEAT_TIMEOUT_S
from fault_schedule import (
    CSV_SILENCE_TOPIC,
    CSV_SILENCE_START,
    CSV_SILENCE_END,
    CSV_SILENCE_DETECTABLE_FROM,
)

CSV_PATH = Path(__file__).resolve().parent / "fault_campaign.csv"

MODELS = wraith_common.load_models()
AE = wraith_common.load_ae_params()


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
    last_known_gt = {t: 0 for t in topics}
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
                # Mirror firmware: per-topic level is worst of both stages
                lvl = wraith_common.level_for_dual(MODELS[topic], by_t[t][topic], AE)
                last_level[topic] = lvl
                last_msg_t[topic] = t

                gt = gt_by_t_topic[t][topic]
                cm[topic][gt][lvl] += 1

        # timer-like aggregation each second
        agg_pred = 0
        agg_gt = 0

        for topic in topics:
            topic_pred, timed_out = wraith_common.silence_level(
                last_msg_t[topic], t, monitor_start_t,
                last_level[topic] if last_msg_t[topic] is not None else 0,
                HEARTBEAT_TIMEOUT_S)

            # Aggregate GT from available rows. During a row gap the correct
            # detector behavior is to hold its last level until the heartbeat
            # timeout, so ground truth holds the last known level too instead
            # of snapping to 0 and punishing correct hold-last behavior; once
            # the silence window is detectable, silence GT is critical.
            if topic in gt_by_t_topic[t]:
                topic_gt = gt_by_t_topic[t][topic]
                last_known_gt[topic] = topic_gt
            else:
                in_silence = (topic == CSV_SILENCE_TOPIC
                              and CSV_SILENCE_START <= t < CSV_SILENCE_END
                              and t >= CSV_SILENCE_DETECTABLE_FROM)
                topic_gt = 2 if in_silence else last_known_gt[topic]

            agg_pred = max(agg_pred, topic_pred)
            agg_gt = max(agg_gt, topic_gt)

            if topic == CSV_SILENCE_TOPIC and timed_out and topic_gt == 2:
                silence_events.append(t)

        agg_total += 1
        agg_ok += int(agg_pred == agg_gt)

    print("=== Replay Evaluation (fault_campaign.csv) ===")
    print("NOT detector accuracy: ground-truth labels are derived from Stage A's own")
    print("thresholds, so this measures label agreement, not detection quality.")
    print("See the module docstring before quoting any figure below.\n")
    for topic in topics:
        mat = cm[topic]
        n = sum(sum(r) for r in mat)
        correct = mat[0][0] + mat[1][1] + mat[2][2]
        acc = (correct / n * 100.0) if n else 0.0
        print(f"{topic:7s} exact 3-class acc: {acc:5.2f}% | CM={mat}")

    print(f"Aggregate timeline label agreement: {agg_ok}/{agg_total} = {agg_ok/agg_total*100.0:.2f}%")
    if silence_events:
        print(f"Detected sustained scan silence at seconds: {silence_events[:10]}{'...' if len(silence_events)>10 else ''}")


if __name__ == "__main__":
    main()
