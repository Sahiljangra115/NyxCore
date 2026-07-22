#!/usr/bin/env python3
"""
ROS2 live fault campaign publisher for demo.
Publishes to:
  /wraith/features/cmd_vel
  /wraith/features/scan
  /wraith/features/odom

The scenario timeline lives in scripts/fault_schedule.py (shared with
analyze_rosbag_live.py so ground truth cannot drift).

Designed for real-time demos against ESP32 Wraith.
"""

import sys
import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

import wraith_common
from fault_schedule import live_scenario_for, live_drift_progress

# Healthy baselines from the model source of truth (model_params.json), so a
# calibration update cannot leave this publisher emitting stale baselines.
MODELS = wraith_common.load_models()


class LiveFaultCampaignPublisher(Node):
    def __init__(self):
        super().__init__('live_fault_campaign_publisher')
        self.p_cmd = self.create_publisher(Float32MultiArray, '/wraith/features/cmd_vel', 10)
        self.p_scan = self.create_publisher(Float32MultiArray, '/wraith/features/scan', 10)
        self.p_odom = self.create_publisher(Float32MultiArray, '/wraith/features/odom', 10)
        self.t = 0
        self.timer = self.create_timer(1.0, self.tick)
        random.seed(9)
        self.get_logger().info('Live fault campaign started (1Hz).')

    def base(self, topic):
        return list(MODELS[topic]["mean"])

    def noisy(self, v, s):
        return v + random.gauss(0, s)

    def inject(self, f, sc, t):
        if sc == 'jitter_spike':
            f[1] += 10.0
        elif sc == 'payload_burst':
            f[2] += 350.0
        elif sc == 'gap_spike':
            f[3] += 0.6
        elif sc == 'rate_drop':
            f[0] *= 0.5
        elif sc == 'rate_jump':
            f[0] *= 1.8
        elif sc == 'drift':
            p = live_drift_progress(t)
            f[0] *= (1.0 - 0.4 * p)
            f[1] += 7.0 * p
            f[2] += 180.0 * p
            f[3] += 0.2 * p
        return f

    def publish_topic(self, topic, pub):
        sc = live_scenario_for(topic, self.t)
        if sc == 'silent':
            return
        base = self.base(topic)
        noise = [0.5, 0.2, 2.0, 0.01]
        f = [self.noisy(base[i], noise[i]) for i in range(4)]
        f = self.inject(f, sc, self.t)

        m = Float32MultiArray()
        m.data = f
        pub.publish(m)

    def tick(self):
        self.publish_topic('cmd_vel', self.p_cmd)
        self.publish_topic('scan', self.p_scan)
        self.publish_topic('odom', self.p_odom)

        if self.t % 5 == 0:
            self.get_logger().info(f'campaign_t={self.t}s')

        self.t += 1


def main(args=None):
    rclpy.init(args=args)
    n = LiveFaultCampaignPublisher()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)
