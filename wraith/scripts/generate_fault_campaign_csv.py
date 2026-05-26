#!/usr/bin/env python3
"""
Generate a replayable multi-topic fault campaign CSV.

Output columns:
  t_s,topic,rate_hz,jitter_ms,payload_var,gap_rate,true_level,scenario
"""

import csv
import random

OUT = "scripts/fault_campaign.csv"
DURATION_S = 180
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
        progress = min(1.0, max(0.0, (t_s - 120) / 30.0))
        f[0] *= (1.0 - 0.5 * progress)
        f[1] += 8.0 * progress
        f[2] += 200.0 * progress
        f[3] += 0.25 * progress
        level = 1 if progress < 0.7 else 2
    return f, level


def scenario_for(topic, t_s):
    # clean startup
    if t_s < 20:
        return "clean"
    # isolated anomalies
    if 20 <= t_s < 40 and topic == "cmd_vel":
        return "jitter_spike"
    if 40 <= t_s < 60 and topic == "scan":
        return "payload_burst"
    if 60 <= t_s < 80 and topic == "odom":
        return "gap_spike"
    # cross-topic stress
    if 80 <= t_s < 100:
        return "rate_drop" if topic in ["cmd_vel", "scan"] else "clean"
    if 100 <= t_s < 120:
        return "rate_jump" if topic == "odom" else "clean"
    # progressive drift
    if 120 <= t_s < 150 and topic == "scan":
        return "drift"
    # silence window encoded by skipping rows in writer
    if 150 <= t_s < 160 and topic == "scan":
        return "silent"
    return "clean"


def main():
    random.seed(SEED)
    rows = []

    for t_s in range(DURATION_S):
        for topic in ["cmd_vel", "scan", "odom"]:
            scenario = scenario_for(topic, t_s)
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
