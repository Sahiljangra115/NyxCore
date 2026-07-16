#!/usr/bin/env python3
"""
Generate a replayable multi-topic fault campaign CSV.

The scenario timeline lives in scripts/fault_schedule.py (shared with the
evaluator so ground truth cannot drift).

Output columns:
  t_s,topic,rate_hz,jitter_ms,payload_var,gap_rate,true_level,scenario
"""

import csv
import random

from fault_schedule import csv_scenario_for, csv_drift_progress, CSV_DURATION_S

OUT = "scripts/fault_campaign.csv"
SEED = 7

BASE = {
    "cmd_vel": [20.0, 1.5, 0.0, 0.0],
    "scan": [10.0, 2.0, 0.0, 0.0],
    "odom": [50.0, 0.5, 0.0, 0.0],
}

NOISE = {
    "cmd_vel": [0.6, 0.2, 2.0, 0.01],
    "scan": [0.5, 0.2, 2.5, 0.01],
    "odom": [0.9, 0.2, 2.0, 0.01],
}


def noisy(v, s):
    return v + random.gauss(0, s)


def inject(features, scenario, t_s):
    f = features[:]
    level = 0

    if scenario == "clean":
        return f, level

    if scenario == "jitter_spike":
        f[1] += random.choice([8.0, 12.0])
        level = 1
    elif scenario == "payload_burst":
        f[2] += random.choice([120.0, 250.0, 500.0])
        level = 1
    elif scenario == "gap_spike":
        f[3] += random.choice([0.25, 0.5, 0.8])
        level = 2
    elif scenario == "rate_drop":
        f[0] *= random.choice([0.6, 0.5, 0.3])
        level = 1
    elif scenario == "rate_jump":
        f[0] *= random.choice([1.5, 1.8, 2.2])
        level = 1
    elif scenario == "drift":
        # slow progressive degradation over interval
        progress = csv_drift_progress(t_s)
        f[0] *= (1.0 - 0.5 * progress)
        f[1] += 8.0 * progress
        f[2] += 200.0 * progress
        f[3] += 0.25 * progress
        level = 1 if progress < 0.7 else 2
    return f, level


def main():
    random.seed(SEED)
    rows = []

    for t_s in range(CSV_DURATION_S):
        for topic in ["cmd_vel", "scan", "odom"]:
            scenario = csv_scenario_for(topic, t_s)
            # silence window encoded by skipping rows
            if scenario == "silent":
                continue

            b = BASE[topic]
            n = NOISE[topic]
            f = [noisy(b[i], n[i]) for i in range(4)]
            f, true_level = inject(f, scenario, t_s)

            rows.append([
                t_s,
                topic,
                round(f[0], 4),
                round(f[1], 4),
                round(f[2], 4),
                round(f[3], 5),
                true_level,
                scenario,
            ])

    with open(OUT, "w", newline="") as fp:
        w = csv.writer(fp)
        w.writerow(["t_s", "topic", "rate_hz", "jitter_ms", "payload_var", "gap_rate", "true_level", "scenario"])
        w.writerows(rows)

    print(f"Wrote {len(rows)} rows to {OUT}")


if __name__ == "__main__":
    main()
