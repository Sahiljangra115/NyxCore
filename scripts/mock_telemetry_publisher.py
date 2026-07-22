#!/usr/bin/env python3
import sys
import time
import argparse
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

import wraith_common

# Healthy baselines from the model source of truth (model_params.json), so a
# calibration update cannot leave this publisher emitting stale baselines.
MODELS = wraith_common.load_models()

class MultiTopicTelemetryPublisher(Node):
    def __init__(self, anomaly_topic, silent_topic):
        super().__init__('mock_telemetry_publisher')
        
        # Initialize publishers for 3 topics
        self.pub_cmd_vel = self.create_publisher(Float32MultiArray, '/wraith/features/cmd_vel', 10)
        self.pub_scan = self.create_publisher(Float32MultiArray, '/wraith/features/scan', 10)
        self.pub_odom = self.create_publisher(Float32MultiArray, '/wraith/features/odom', 10)
        
        # Set up a 1Hz timer
        self.timer = self.create_timer(1.0, self.timer_callback)
        
        self.anomaly_topic = anomaly_topic
        self.silent_topic = silent_topic
        
        self.get_logger().info("Multi-Topic Telemetry Publisher started.")
        self.get_logger().info(f"  Anomalous topic configuration: {self.anomaly_topic if self.anomaly_topic else 'None'}")
        self.get_logger().info(f"  Silent topic configuration:    {self.silent_topic if self.silent_topic else 'None'}")
        self.get_logger().info("Publishing to /wraith/features/[cmd_vel, scan, odom] at 1Hz...")

    def timer_callback(self):
        # 1. /wraith/features/cmd_vel (Healthy base: 20Hz, Jitter: 1.5ms)
        if self.silent_topic != 'cmd_vel':
            msg = Float32MultiArray()
            if self.anomaly_topic == 'cmd_vel':
                msg.data = [5.0, 85.4, 2048.0, 0.75]  # Anomalous
            else:
                msg.data = list(MODELS['cmd_vel']["mean"])  # Healthy
            self.pub_cmd_vel.publish(msg)
            self.get_logger().info(f"Published /cmd_vel features: {msg.data}")

        # 2. /wraith/features/scan (Healthy base: 10Hz, Jitter: 2.0ms)
        if self.silent_topic != 'scan':
            msg = Float32MultiArray()
            if self.anomaly_topic == 'scan':
                msg.data = [2.0, 120.0, 500.0, 0.50]  # Anomalous
            else:
                msg.data = list(MODELS['scan']["mean"])  # Healthy
            self.pub_scan.publish(msg)
            self.get_logger().info(f"Published /scan features:    {msg.data}")

        # 3. /wraith/features/odom (Healthy base: 50Hz, Jitter: 0.5ms)
        if self.silent_topic != 'odom':
            msg = Float32MultiArray()
            if self.anomaly_topic == 'odom':
                msg.data = [12.0, 65.0, 1500.0, 0.60] # Anomalous
            else:
                msg.data = list(MODELS['odom']["mean"])  # Healthy
            self.pub_odom.publish(msg)
            self.get_logger().info(f"Published /odom features:    {msg.data}")

def main(args=None):
    parser = argparse.ArgumentParser(description="Multi-Topic Mock Telemetry Publisher for Wraith")
    parser.add_argument('--anomaly-topic', type=str, choices=['cmd_vel', 'scan', 'odom'], help="Simulate anomaly on specific topic")
    parser.add_argument('--silent-topic', type=str, choices=['cmd_vel', 'scan', 'odom'], help="Silence specific topic to test watchdog")
    parsed_args, unknown = parser.parse_known_args(args)

    rclpy.init(args=unknown)
    
    publisher = MultiTopicTelemetryPublisher(
        anomaly_topic=parsed_args.anomaly_topic,
        silent_topic=parsed_args.silent_topic
    )
    try:
        rclpy.spin(publisher)
    except KeyboardInterrupt:
        pass
    finally:
        publisher.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main(sys.argv)
