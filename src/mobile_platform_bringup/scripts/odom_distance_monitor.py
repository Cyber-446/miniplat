#!/usr/bin/env python3
import argparse
import math

import rclpy
from nav_msgs.msg import Odometry


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class OdomDistanceMonitor:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node("odom_distance_monitor")
        self.sub = self.node.create_subscription(Odometry, args.odom_topic, self.odom_callback, 20)
        self.start_x = None
        self.start_y = None
        self.start_yaw = None
        self.last_print_time = 0.0

    def odom_callback(self, msg):
        pose = msg.pose.pose
        x = pose.position.x
        y = pose.position.y
        yaw = yaw_from_quaternion(pose.orientation)

        if self.start_x is None:
            self.start_x = x
            self.start_y = y
            self.start_yaw = yaw
            self.node.get_logger().info(
                f"Zero set: x={x:.4f} m, y={y:.4f} m, yaw={math.degrees(yaw):.2f} deg")
            return

        dx = x - self.start_x
        dy = y - self.start_y
        forward = dx * math.cos(self.start_yaw) + dy * math.sin(self.start_yaw)
        lateral = -dx * math.sin(self.start_yaw) + dy * math.cos(self.start_yaw)
        distance = math.hypot(dx, dy)
        dyaw = normalize_angle(yaw - self.start_yaw)

        now = self.node.get_clock().now().nanoseconds * 1e-9
        if now - self.last_print_time < 1.0 / self.args.rate:
            return
        self.last_print_time = now

        line = (
            f"odom distance: {distance:7.3f} m | "
            f"forward: {forward:7.3f} m | "
            f"lateral: {lateral:7.3f} m | "
            f"yaw: {math.degrees(dyaw):7.2f} deg"
        )
        if self.args.new_lines:
            print(line, flush=True)
        else:
            print(f"\r{line}", end="", flush=True)

    def run(self):
        self.node.get_logger().info(f"Listening to {self.args.odom_topic}")
        self.node.get_logger().info("Drive manually. Press Ctrl+C to stop.")
        try:
            rclpy.spin(self.node)
        finally:
            print()
            self.node.destroy_node()


def parse_args():
    parser = argparse.ArgumentParser(description="Print odometry distance from current pose")
    parser.add_argument(
        "--odom-topic",
        default="/mecanum_drive_controller/odometry",
        help="Odometry topic to monitor")
    parser.add_argument("--rate", type=float, default=5.0, help="Terminal update rate, Hz")
    parser.add_argument(
        "--new-lines",
        action="store_true",
        help="Print every update on a new line instead of rewriting one terminal line")
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    try:
        OdomDistanceMonitor(args).run()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
