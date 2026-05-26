#!/usr/bin/env python3
"""
Analyze a recorded ROS2 bag from live fault campaign.

Checks:
1) Internal consistency: does /diagnostics level match what we can recompute
   from recorded feature topics + heartbeat logic?
2) Campaign-ground-truth alignment (coarse): compare diagnostics level against
   expected scenario severity from publisher schedule timeline.
"""

import math
from collections import defaultdict

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAG_URI = "scripts/bags/live_fault_test"
HEARTBEAT_TIMEOUT_US = 3_000_000

TOPIC_TYPES = {
    "/wraith/features/cmd_vel": "std_msgs/msg/Float32MultiArray",
    "/wraith/features/scan": "std_msgs/msg/Float32MultiArray",
    "/wraith/features/odom": "std_msgs/msg/Float32MultiArray",
    "/diagnostics": "diagnostic_msgs/msg/DiagnosticStatus",
}

MODELS = {
    "cmd_vel": {"mean": [20.0, 1.5, 0.0, 0.0], "inv": [1.0, 0.25, 0.01, 100.0], "warn": 3.0, "error": 5.0},
    "scan": {"mean": [10.0, 2.0, 0.0, 0.0], "inv": [1.0, 0.25, 0.01, 100.0], "warn": 3.0, "error": 5.0},
    "odom": {"mean": [50.0, 0.5, 0.0, 0.0], "inv": [1.0, 0.25, 0.01, 100.0], "warn": 3.0, "error": 5.0},
}


def topic_short(name: str) -> str:
    if name.endswith("cmd_vel"):
        return "cmd_vel"
    if name.endswith("scan"):
        return "scan"
    if name.endswith("odom"):
        return "odom"
    raise ValueError(name)


def mah_level(topic: str, x):
    m = MODELS[topic]
    d2 = 0.0
    for i in range(4):
        diff = x[i] - m["mean"][i]
        d2 += m["inv"][i] * diff * diff
    d = math.sqrt(max(d2, 0.0))
    if d >= m["error"]:
        return 2
    if d >= m["warn"]:
        return 1
    return 0


def scenario_level(t_s: int, topic: str) -> int:
    # Mirrors scripts/live_fault_campaign_publisher.py schedule (coarse truth)
    if t_s < 20:
        return 0
    if 20 <= t_s < 35 and topic == "cmd_vel":
        return 1
    if 35 <= t_s < 50 and topic == "scan":
        return 1
    if 50 <= t_s < 65 and topic == "odom":
        return 2
    if 65 <= t_s < 85 and topic in ["cmd_vel", "scan"]:
        return 1
    if 85 <= t_s < 105 and topic == "odom":
        return 1
    if 105 <= t_s < 130 and topic == "scan":
        return 1
    if 130 <= t_s < 140 and topic == "scan":
        return 2
    return 0


def main():
    storage_options = rosbag2_py.StorageOptions(uri=BAG_URI, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topics_meta = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topics_meta}

    msgs = []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in TOPIC_TYPES:
            continue
        msg_type = get_message(type_map[topic])
        msg = deserialize_message(data, msg_type)
        msgs.append((t_ns, topic, msg))

    msgs.sort(key=lambda x: x[0])
    if not msgs:
        print("No messages found.")
        return

    t0 = msgs[0][0]
    first_feature_t = None

    last_msg_us = {"cmd_vel": 0, "scan": 0, "odom": 0}
    last_level = {"cmd_vel": 0, "scan": 0, "odom": 0}
    monitor_start_us = t0 // 1000

    consistency_total = 0
    consistency_ok = 0

    coarse_total = 0
    coarse_ok = 0
    coarse_cm = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]

    for t_ns, topic, msg in msgs:
        now_us = t_ns // 1000

        if topic.startswith('/wraith/features/'):
            short = topic_short(topic)
            if first_feature_t is None:
                first_feature_t = t_ns
            x = list(msg.data)
            if len(x) == 4:
                last_level[short] = mah_level(short, x)
                last_msg_us[short] = now_us

        elif topic == '/diagnostics':
            # recompute expected aggregate level from current state
            agg = 0
            for short in ["cmd_vel", "scan", "odom"]:
                if last_msg_us[short] > 0:
                    elapsed_us = now_us - last_msg_us[short]
                    lvl = 2 if elapsed_us > HEARTBEAT_TIMEOUT_US else last_level[short]
                else:
                    waited_us = now_us - monitor_start_us
                    lvl = 2 if waited_us > HEARTBEAT_TIMEOUT_US else 0
                agg = max(agg, lvl)

            observed = msg.level
            if isinstance(observed, (bytes, bytearray)):
                observed = int(observed[0])
            else:
                observed = int(observed)
            consistency_total += 1
            consistency_ok += int(observed == agg)

            # coarse campaign truth vs observed
            if first_feature_t is not None:
                rel_s = int((t_ns - first_feature_t) / 1e9)
                gt_agg = 0
                for short in ["cmd_vel", "scan", "odom"]:
                    gt_agg = max(gt_agg, scenario_level(rel_s, short))

                coarse_total += 1
                coarse_ok += int(observed == gt_agg)
                coarse_cm[gt_agg][observed] += 1

    print("=== Live Bag Analysis ===")
    print(f"Diagnostics consistency with recomputed logic: {consistency_ok}/{consistency_total} = {100.0*consistency_ok/max(consistency_total,1):.2f}%")
    print(f"Coarse campaign truth vs diagnostics exact match: {coarse_ok}/{coarse_total} = {100.0*coarse_ok/max(coarse_total,1):.2f}%")
    print(f"Coarse confusion matrix rows=true cols=pred: {coarse_cm}")


if __name__ == '__main__':
    main()
