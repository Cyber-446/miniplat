#!/usr/bin/env python3
import argparse
import math
import time

import rclpy
from std_msgs.msg import Float64MultiArray


class WheelCommandDebug:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node("wheel_command_debug")
        self.pub = self.node.create_publisher(
            Float64MultiArray, "/wheel_velocity_controller/commands", 10)

    def to_rad_s(self, value):
        if self.args.unit == "rad":
            return value
        return value * 2.0 * math.pi / 60.0

    def wait_for_subscriber(self):
        self.node.get_logger().info("Waiting for /wheel_velocity_controller/commands subscriber...")
        while rclpy.ok() and self.pub.get_subscription_count() == 0:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.get_logger().info(
            f"subscribers: {self.pub.get_subscription_count()}")

    def publish(self, fl, fr, rl, rr):
        msg = Float64MultiArray()
        msg.data = [fl, fr, rl, rr]
        self.pub.publish(msg)

    def stop(self):
        for _ in range(10):
            if not rclpy.ok():
                break
            self.publish(0.0, 0.0, 0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.02)
            time.sleep(0.02)

    def run(self):
        fl = self.to_rad_s(self.args.fl)
        fr = self.to_rad_s(self.args.fr)
        rl = self.to_rad_s(self.args.rl)
        rr = self.to_rad_s(self.args.rr)

        self.wait_for_subscriber()
        self.node.get_logger().info(
            f"Publishing wheel velocities ({self.args.unit} input): "
            f"FL={self.args.fl:.3f}, FR={self.args.fr:.3f}, RL={self.args.rl:.3f}, RR={self.args.rr:.3f}")
        self.node.get_logger().info(
            f"Converted to rad/s: FL={fl:.3f}, FR={fr:.3f}, RL={rl:.3f}, RR={rr:.3f}")

        start_time = time.monotonic()
        loop_period = 1.0 / self.args.rate_hz

        try:
            while rclpy.ok():
                elapsed = time.monotonic() - start_time
                if elapsed >= self.args.duration:
                    break
                self.publish(fl, fr, rl, rr)
                rclpy.spin_once(self.node, timeout_sec=0.0)
                time.sleep(loop_period)
        finally:
            self.stop()
            self.node.destroy_node()


def parse_args():
    parser = argparse.ArgumentParser(
        description="Directly command each wheel velocity for hardware debugging")
    parser.add_argument("--fl", type=float, default=0.0, help="Front-left wheel command")
    parser.add_argument("--fr", type=float, default=0.0, help="Front-right wheel command")
    parser.add_argument("--rl", type=float, default=0.0, help="Rear-left wheel command")
    parser.add_argument("--rr", type=float, default=0.0, help="Rear-right wheel command")
    parser.add_argument(
        "--unit",
        choices=["rpm", "rad"],
        default="rpm",
        help="Input unit for wheel commands")
    parser.add_argument("--duration", type=float, default=2.0, help="Command duration in seconds")
    parser.add_argument("--rate-hz", type=float, default=20.0, help="Publish rate in Hz")
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    try:
        WheelCommandDebug(args).run()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
