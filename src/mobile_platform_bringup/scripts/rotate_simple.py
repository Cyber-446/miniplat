#!/usr/bin/env python3
import argparse
import time

import rclpy
from geometry_msgs.msg import TwistStamped


class RotateSimple:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node("rotate_simple")
        self.cmd_pub = self.node.create_publisher(
            TwistStamped, "/mecanum_drive_controller/reference", 10)

    def publish_cmd(self, linear_x, linear_y, angular_z):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = linear_x
        msg.twist.linear.y = linear_y
        msg.twist.angular.z = angular_z
        self.cmd_pub.publish(msg)

    def wait_for_subscriber(self):
        self.node.get_logger().info("Waiting for /mecanum_drive_controller/reference subscriber...")
        while rclpy.ok() and self.cmd_pub.get_subscription_count() == 0:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.get_logger().info(
            f"reference subscribers: {self.cmd_pub.get_subscription_count()}")

    def stop(self):
        for _ in range(10):
            if not rclpy.ok():
                break
            self.publish_cmd(0.0, 0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.02)
            time.sleep(0.02)

    def run(self):
        self.wait_for_subscriber()
        direction = 1.0 if self.args.direction == "left" else -1.0
        wz = direction * abs(self.args.speed)
        self.node.get_logger().info(
            f"Commanding rotation: wz={wz:.3f} rad/s for {self.args.duration:.2f} s")
        start_time = time.monotonic()
        last_log_time = start_time
        loop_period = 1.0 / self.args.rate_hz

        try:
            while rclpy.ok():
                now = time.monotonic()
                elapsed = now - start_time
                if elapsed >= self.args.duration:
                    break

                self.publish_cmd(0.0, 0.0, wz)
                rclpy.spin_once(self.node, timeout_sec=0.0)

                if now - last_log_time >= 1.0:
                    self.node.get_logger().info(
                        f"rotate elapsed={elapsed:.1f}/{self.args.duration:.1f}s")
                    last_log_time = now

                time.sleep(loop_period)

            self.node.get_logger().info("Duration reached, sending stop")
        finally:
            self.stop()
            self.node.destroy_node()


def parse_args():
    parser = argparse.ArgumentParser(description="Send a simple rotation command for a fixed duration")
    parser.add_argument("--speed", type=float, default=0.6, help="Angular speed in rad/s")
    parser.add_argument("--duration", type=float, default=2.6, help="Command duration in seconds")
    parser.add_argument("--rate-hz", type=float, default=20.0, help="Publish rate in Hz")
    parser.add_argument("--direction", choices=["left", "right"], default="left")
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    try:
        RotateSimple(args).run()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
