#!/usr/bin/env python3
"""
Analyze a recorded ROS2 bag from live fault campaign.

Checks:
1) Internal consistency: does /diagnostics level match what we can recompute
   from recorded feature topics + heartbeat logic?
2) Campaign-ground-truth alignment: compare diagnostics level against
   per-second expected severity from the shared schedule
   (scripts/fault_schedule.py, same module the publisher uses). Drift
   escalates WARN -> ERROR per the injection math, so over-flagging during
   late drift is no longer counted as a miss.

Models come from scripts/model_params.json.
"""

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

import wraith_common
from wraith_common import HEARTBEAT_TIMEOUT_US
from fault_schedule import live_expected_level

BAG_URI = "scripts/bags/live_fault_test"

TOPIC_TYPES = {
    "/wraith/features/cmd_vel": "std_msgs/msg/Float32MultiArray",
    "/wraith/features/scan": "std_msgs/msg/Float32MultiArray",
    "/wraith/features/odom": "std_msgs/msg/Float32MultiArray",
    "/diagnostics": "diagnostic_msgs/msg/DiagnosticStatus",
}

MODELS = wraith_common.load_models()
AE = wraith_common.load_ae_params()


def topic_short(name: str) -> str:
    if name.endswith("cmd_vel"):
        return "cmd_vel"
    if name.endswith("scan"):
        return "scan"
    if name.endswith("odom"):
        return "odom"
    raise ValueError(name)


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

    truth_total = 0
    truth_ok = 0
    truth_cm = [[0, 0, 0], [0, 0, 0], [0, 0, 0]]

    for t_ns, topic, msg in msgs:
        now_us = t_ns // 1000

        if topic.startswith('/wraith/features/'):
            short = topic_short(topic)
            if first_feature_t is None:
                first_feature_t = t_ns
            x = list(msg.data)
            if len(x) == 4:
                # Mirror firmware: per-topic level is worst of both stages
                last_level[short] = wraith_common.level_for_dual(MODELS[short], x, AE)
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

            # per-second campaign truth vs observed
            if first_feature_t is not None:
                rel_s = int((t_ns - first_feature_t) / 1e9)
                gt_agg = 0
                for short in ["cmd_vel", "scan", "odom"]:
                    gt_agg = max(gt_agg, live_expected_level(short, rel_s))

                truth_total += 1
                truth_ok += int(observed == gt_agg)
                truth_cm[gt_agg][observed] += 1

    print("=== Live Bag Analysis ===")
    print(f"Diagnostics consistency with recomputed logic: {consistency_ok}/{consistency_total} = {100.0*consistency_ok/max(consistency_total,1):.2f}%")
    print(f"Campaign truth vs diagnostics exact match: {truth_ok}/{truth_total} = {100.0*truth_ok/max(truth_total,1):.2f}%")
    print(f"Confusion matrix rows=true cols=pred: {truth_cm}")


if __name__ == '__main__':
    main()
