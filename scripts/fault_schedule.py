#!/usr/bin/env python3
"""
Single source of truth for both fault-campaign timelines.

LIVE campaign: live_fault_campaign_publisher.py publishes it,
analyze_rosbag_live.py grades recorded bags against it.

CSV campaign: generate_fault_campaign_csv.py writes it,
evaluate_fault_campaign.py replays it.

Previously each script hardcoded its own copy of these schedules and they
were kept in sync by comments; a calibration change updating one but not the
other would silently corrupt the ground truth.
"""

# Single Python-side definition (wraith_common mirrors firmware's
# HEARTBEAT_TIMEOUT_US in multi_monitor.h); do not redefine locally.
from wraith_common import HEARTBEAT_TIMEOUT_S

# ---------------------------------------------------------------------------
# LIVE campaign (140 s demo against real hardware)
# Each entry: (t_start, t_end, topics, scenario)
# ---------------------------------------------------------------------------

LIVE_SCHEDULE = [
    (20, 35, ("cmd_vel",), "jitter_spike"),
    (35, 50, ("scan",), "payload_burst"),
    (50, 65, ("odom",), "gap_spike"),
    (65, 85, ("cmd_vel", "scan"), "rate_drop"),
    (85, 105, ("odom",), "rate_jump"),
    (105, 130, ("scan",), "drift"),
    (130, 140, ("scan",), "silent"),
]

LIVE_DRIFT_START = 105
LIVE_DRIFT_DURATION = 25

# Severity of each scenario when fully applied. Drift is progressive and
# handled separately (WARN early, ERROR once progress passes the cutoff,
# matching the escalation math in the injectors).
SCENARIO_LEVEL = {
    "clean": 0,
    "jitter_spike": 1,
    "payload_burst": 1,
    "gap_spike": 2,
    "rate_drop": 1,
    "rate_jump": 1,
    "silent": 2,
}
DRIFT_ERROR_CUTOFF = 0.7


def live_scenario_for(topic, t_s):
    for start, end, topics, scenario in LIVE_SCHEDULE:
        if start <= t_s < end and topic in topics:
            return scenario
    return "clean"


def live_drift_progress(t_s):
    return min(1.0, max(0.0, (t_s - LIVE_DRIFT_START) / LIVE_DRIFT_DURATION))


def live_expected_level(topic, t_s):
    """Per-second ground-truth severity for the live campaign.

    Unlike the old coarse truth (flat WARN for the whole drift window), drift
    escalates to ERROR once progress passes DRIFT_ERROR_CUTOFF, matching how
    the injection math actually degrades the stream.
    """
    scenario = live_scenario_for(topic, t_s)
    if scenario == "drift":
        return 1 if live_drift_progress(t_s) < DRIFT_ERROR_CUTOFF else 2
    return SCENARIO_LEVEL[scenario]


# ---------------------------------------------------------------------------
# CSV campaign (180 s replay file)
# ---------------------------------------------------------------------------

CSV_DURATION_S = 180
CSV_DRIFT_START = 120
CSV_DRIFT_DURATION = 30
CSV_SILENCE_TOPIC = "scan"
CSV_SILENCE_START = 150
CSV_SILENCE_END = 160
# First second at which a correctly-working detector can flag the CSV
# silence window (heartbeat timeout must elapse first).
CSV_SILENCE_DETECTABLE_FROM = CSV_SILENCE_START + HEARTBEAT_TIMEOUT_S + 1


def csv_scenario_for(topic, t_s):
    if t_s < 20:
        return "clean"
    if 20 <= t_s < 40 and topic == "cmd_vel":
        return "jitter_spike"
    if 40 <= t_s < 60 and topic == "scan":
        return "payload_burst"
    if 60 <= t_s < 80 and topic == "odom":
        return "gap_spike"
    if 80 <= t_s < 100:
        return "rate_drop" if topic in ("cmd_vel", "scan") else "clean"
    if 100 <= t_s < 120:
        return "rate_jump" if topic == "odom" else "clean"
    if CSV_DRIFT_START <= t_s < CSV_SILENCE_START and topic == "scan":
        return "drift"
    if CSV_SILENCE_START <= t_s < CSV_SILENCE_END and topic == CSV_SILENCE_TOPIC:
        return "silent"
    return "clean"


def csv_drift_progress(t_s):
    return min(1.0, max(0.0, (t_s - CSV_DRIFT_START) / CSV_DRIFT_DURATION))


if __name__ == "__main__":
    # Self-check: schedules stay internally consistent.
    assert live_expected_level("scan", 10) == 0
    assert live_expected_level("cmd_vel", 25) == 1
    assert live_expected_level("odom", 55) == 2
    assert live_expected_level("scan", 106) == 1          # drift, early
    assert live_expected_level("scan", 128) == 2          # drift, past cutoff
    assert live_expected_level("scan", 135) == 2          # silent
    assert csv_scenario_for("scan", 155) == "silent"
    assert csv_scenario_for("odom", 155) == "clean"
    assert CSV_SILENCE_DETECTABLE_FROM == 154
    print("fault_schedule self-check OK")
