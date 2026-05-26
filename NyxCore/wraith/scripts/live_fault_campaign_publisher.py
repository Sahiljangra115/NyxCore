#!/usr/bin/env python3
"""
ROS2 live fault campaign publisher for demo.
Publishes to:
  /wraith/features/cmd_vel
  /wraith/features/scan
  /wraith/features/odom

Designed for real-time demos against ESP32 Wraith.
"""

import sys
import random
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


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
        if topic == 'cmd_vel':
            return [20.0, 1.5, 0.0, 0.0]
        if topic == 'scan':
            return [10.0, 2.0, 0.0, 0.0]
        return [50.0, 0.5, 0.0, 0.0]

    def noisy(self, v, s):
        return v + random.gauss(0, s)

    def scenario(self, topic, t):
        if t < 20:
            return 'clean'
        if 20 <= t < 35 and topic == 'cmd_vel':
            return 'jitter_spike'
        if 35 <= t < 50 and topic == 'scan':
            return 'payload_burst'
        if 50 <= t < 65 and topic == 'odom':
            return 'gap_spike'
        if 65 <= t < 85 and topic in ['cmd_vel', 'scan']:
            return 'rate_drop'
        if 85 <= t < 105 and topic == 'odom':
            return 'rate_jump'
        if 105 <= t < 130 and topic == 'scan':
            return 'drift'
        if 130 <= t < 140 and topic == 'scan':
            return 'silent'
        return 'clean'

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
            p = min(1.0, max(0.0, (t - 105) / 25.0))
            f[0] *= (1.0 - 0.4 * p)
            f[1] += 7.0 * p
            f[2] += 180.0 * p
            f[3] += 0.2 * p
        return f

    def publish_topic(self, topic, pub):
        sc = self.scenario(topic, self.t)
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
