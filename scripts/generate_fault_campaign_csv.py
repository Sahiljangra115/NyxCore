#!/usr/bin/env python3
"""
Generate a replayable multi-topic fault campaign CSV.

The scenario timeline lives in scripts/fault_schedule.py (shared with the
evaluator so ground truth cannot drift).

`true_level` is the severity the CAMPAIGN declares for the injected fault,
via fault_schedule.campaign_level_for_sigma() and the fixed design bands
CAMPAIGN_WARN_SIGMA / CAMPAIGN_ERROR_SIGMA. It is deliberately independent
of model_params.json: recalibrating the detector no longer moves the answer
key. Until 2026-07-25 the label was computed against the model's own live
Stage A decision thresholds, so recalibration silently rewrote ground truth
and any accuracy measured against it was partly circular. fault_schedule.py's
self-check now greps this file to make sure that coupling stays gone.

Still true, and not fixable here: the injection MAGNITUDES were chosen so
each fault lands inside its intended band, which is ordinary experiment
design, but the traffic itself is Gaussian noise around the model's own
mean. Real bags remain the only way to test the model against a
distribution it did not define.

Output columns:
  t_s,topic,rate_hz,jitter_ms,payload_var,gap_rate,true_level,scenario
"""

import csv
import math
import random
from pathlib import Path

import wraith_common
from fault_schedule import (
    csv_scenario_for,
    csv_drift_progress,
    campaign_level_for_sigma,
    CSV_DURATION_S,
)

OUT = Path(__file__).resolve().parent / "fault_campaign.csv"
SEED = 7

TOPICS = ["cmd_vel", "scan", "odom"]
MODELS = wraith_common.load_models()

# Healthy baselines come from the model source of truth, so a calibration
# update cannot leave this generator producing stale data.
BASE = {t: MODELS[t]["mean"] for t in TOPICS}

# Marginal std dev per feature from the inverse covariance diagonal.
# ponytail: assumes near-diagonal inv_cov; use the full covariance if
# calibration ever yields strong cross-correlations.
SIGMA = {t: [1.0 / math.sqrt(MODELS[t]["inv_cov"][i][i]) for i in range(4)]
         for t in TOPICS}

NOISE = {
    "cmd_vel": [0.6, 0.2, 2.0, 0.01],
    "scan": [0.5, 0.2, 2.5, 0.01],
    "odom": [0.9, 0.2, 2.0, 0.01],
}

# Fault magnitudes in sigma units, sized so each injected fault sits inside
# its intended campaign band (CAMPAIGN_WARN_SIGMA=3, CAMPAIGN_ERROR_SIGMA=5):
# WARN faults land mid-band, ERROR faults land clearly past the error band.
# Previously magnitudes were raw physical offsets (up to 50 sigma labeled
# WARN, or 2.5 sigma labeled ERROR), so accuracy measured the label mismatch
# instead of detector health.
WARN_SIGMAS = [3.5, 4.5]
ERROR_SIGMAS = [6.0, 8.0, 10.0]
DRIFT_MAX_SIGMA = 8.0


def noisy(v, s):
    return v + random.gauss(0, s)


def inject(topic, features, scenario, t_s):
    f = features[:]
    sig = SIGMA[topic]

    if scenario == "clean":
        return f, 0

    if scenario == "jitter_spike":
        m = random.choice(WARN_SIGMAS)
        f[1] += m * sig[1]
    elif scenario == "payload_burst":
        m = random.choice(WARN_SIGMAS)
        f[2] += m * sig[2]
    elif scenario == "gap_spike":
        m = random.choice(ERROR_SIGMAS)
        f[3] += m * sig[3]
    elif scenario == "rate_drop":
        m = random.choice(WARN_SIGMAS)
        f[0] -= m * sig[0]
    elif scenario == "rate_jump":
        m = random.choice(WARN_SIGMAS)
        f[0] += m * sig[0]
    elif scenario == "drift":
        # Progressive degradation: total designed distance ramps from 0 to
        # DRIFT_MAX_SIGMA, spread evenly across all four features (each gets
        # m/2 sigma; sqrt(4 * (m/2)^2) = m). The label follows the designed
        # distance through the same OK/WARN/ERROR bands the detector uses.
        m = DRIFT_MAX_SIGMA * csv_drift_progress(t_s)
        per_feature = m / 2.0
        f[0] -= per_feature * sig[0]
        f[1] += per_feature * sig[1]
        f[2] += per_feature * sig[2]
        f[3] += per_feature * sig[3]
    else:
        raise ValueError(f"unhandled scenario {scenario!r}; add it to the design bands")
    # Label from the campaign's own design bands, never from the model's
    # thresholds. See the module docstring.
    return f, campaign_level_for_sigma(m)


def main():
    random.seed(SEED)
    rows = []

    for t_s in range(CSV_DURATION_S):
        for topic in TOPICS:
            scenario = csv_scenario_for(topic, t_s)
            # silence window encoded by skipping rows
            if scenario == "silent":
                continue

            b = BASE[topic]
            n = NOISE[topic]
            f = [noisy(b[i], n[i]) for i in range(4)]
            f, true_level = inject(topic, f, scenario, t_s)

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
