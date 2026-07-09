#!/usr/bin/env python3
import argparse
import csv
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState


WHEEL_NAMES = [
    "front_left_wheel_joint",
    "front_right_wheel_joint",
    "rear_left_wheel_joint",
    "rear_right_wheel_joint",
]


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class TurnOdomTest:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node("turn_90deg_test")
        self.cmd_pub = self.node.create_publisher(TwistStamped, "/mecanum_drive_controller/reference", 10)
        self.odom_sub = self.node.create_subscription(
            Odometry, "/mecanum_drive_controller/odometry", self.odom_callback, 10)
        self.joint_sub = self.node.create_subscription(
            JointState, "/joint_states", self.joint_callback, 10)

        self.latest_odom = None
        self.latest_joint = None
        self.start_x = None
        self.start_y = None
        self.start_yaw = None

        self.log_path = self.make_log_path(args.log_dir)
        self.log_file = self.log_path.open("w", newline="")
        self.csv = csv.writer(self.log_file)
        self.csv.writerow([
            "time_s",
            "phase",
            "cmd_linear_x",
            "cmd_angular_z",
            "odom_x",
            "odom_y",
            "odom_yaw",
            "delta_x",
            "delta_y",
            "delta_yaw",
            "target_yaw",
            "fl_pos",
            "fr_pos",
            "rl_pos",
            "rr_pos",
            "fl_vel",
            "fr_vel",
            "rl_vel",
            "rr_vel",
        ])

    def make_log_path(self, log_dir):
        path = Path(log_dir).expanduser()
        path.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        return path / f"turn_90deg_{self.args.direction}_{stamp}.csv"

    def odom_callback(self, msg):
        self.latest_odom = msg

    def joint_callback(self, msg):
        self.latest_joint = msg

    def wait_for_odom(self):
        self.node.get_logger().info("Waiting for /mecanum_drive_controller/odometry...")
        while rclpy.ok() and self.latest_odom is None:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        pose = self.latest_odom.pose.pose
        self.start_x = pose.position.x
        self.start_y = pose.position.y
        self.start_yaw = yaw_from_quaternion(pose.orientation)
        self.node.get_logger().info(
            f"Start odom: x={self.start_x:.3f}, y={self.start_y:.3f}, yaw={self.start_yaw:.3f}")

    def wait_for_cmd_subscriber(self):
        self.node.get_logger().info("Waiting for /mecanum_drive_controller/reference subscriber...")
        while rclpy.ok() and self.cmd_pub.get_subscription_count() == 0:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.get_logger().info(
            f"cmd_vel subscribers: {self.cmd_pub.get_subscription_count()}")

    def odom_delta(self):
        pose = self.latest_odom.pose.pose
        x = pose.position.x
        y = pose.position.y
        yaw = yaw_from_quaternion(pose.orientation)
        return x, y, yaw, x - self.start_x, y - self.start_y, normalize_angle(yaw - self.start_yaw)

    def joint_values(self):
        positions = {name: math.nan for name in WHEEL_NAMES}
        velocities = {name: math.nan for name in WHEEL_NAMES}
        if self.latest_joint is not None:
            for i, name in enumerate(self.latest_joint.name):
                if name in positions:
                    if i < len(self.latest_joint.position):
                        positions[name] = self.latest_joint.position[i]
                    if i < len(self.latest_joint.velocity):
                        velocities[name] = self.latest_joint.velocity[i]
        return positions, velocities

    def publish_cmd(self, linear_x, angular_z):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = linear_x
        msg.twist.angular.z = angular_z
        self.cmd_pub.publish(msg)

    def log_row(self, phase, cmd_linear_x, cmd_angular_z, target_yaw):
        if self.latest_odom is None:
            return
        x, y, yaw, dx, dy, dyaw = self.odom_delta()
        positions, velocities = self.joint_values()
        now = self.node.get_clock().now().nanoseconds * 1e-9
        self.csv.writerow([
            f"{now:.6f}",
            phase,
            f"{cmd_linear_x:.6f}",
            f"{cmd_angular_z:.6f}",
            f"{x:.6f}",
            f"{y:.6f}",
            f"{yaw:.6f}",
            f"{dx:.6f}",
            f"{dy:.6f}",
            f"{dyaw:.6f}",
            f"{target_yaw:.6f}",
            *(f"{positions[name]:.6f}" for name in WHEEL_NAMES),
            *(f"{velocities[name]:.6f}" for name in WHEEL_NAMES),
        ])

    def stop(self):
        for _ in range(10):
            if not rclpy.ok():
                break
            try:
                self.publish_cmd(0.0, 0.0)
            except Exception:
                break
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def run(self):
        self.wait_for_odom()
        self.wait_for_cmd_subscriber()
        loop_period = 1.0 / self.args.rate_hz
        sign = 1.0 if self.args.direction == "left" else -1.0
        target_yaw = sign * math.radians(self.args.angle_deg)
        command_yaw = sign * abs(self.args.angular_speed)
        start_time = time.monotonic()
        last_progress_time = start_time

        duration_target = self.args.duration
        if duration_target <= 0.0:
            duration_target = abs(target_yaw / command_yaw)

        self.node.get_logger().info(
            f"Turning {self.args.direction} at {command_yaw:.3f} rad/s, "
            f"stop_mode={self.args.stop_mode}, target={self.args.angle_deg:.1f} deg, "
            f"duration={duration_target:.2f} s")

        try:
            while rclpy.ok():
                rclpy.spin_once(self.node, timeout_sec=0.0)
                _, _, _, _, _, dyaw = self.odom_delta()
                now = time.monotonic()
                elapsed = now - start_time

                if self.args.stop_mode == "odom" and abs(dyaw) >= abs(target_yaw):
                    self.node.get_logger().info("Odom target angle reached")
                    break
                if self.args.stop_mode == "duration" and elapsed >= duration_target:
                    self.node.get_logger().info("Command duration reached")
                    break
                if elapsed > self.args.timeout:
                    self.node.get_logger().warn("Timeout reached before target angle")
                    break

                self.publish_cmd(0.0, command_yaw)
                self.log_row("turn", 0.0, command_yaw, target_yaw)
                if now - last_progress_time >= 1.0:
                    self.node.get_logger().info(
                        f"turn elapsed={elapsed:.1f}/{duration_target:.1f}s, "
                        f"odom_yaw={math.degrees(dyaw):.2f} deg")
                    last_progress_time = now
                time.sleep(loop_period)

            self.stop()
            for _ in range(int(self.args.settle_time * self.args.rate_hz)):
                rclpy.spin_once(self.node, timeout_sec=0.0)
                self.publish_cmd(0.0, 0.0)
                self.log_row("settle", 0.0, 0.0, target_yaw)
                time.sleep(loop_period)

            x, y, yaw, dx, dy, dyaw = self.odom_delta()
            self.node.get_logger().info(
                f"Final odom delta: yaw={math.degrees(dyaw):.2f} deg, dx={dx:.3f} m, dy={dy:.3f} m")
            self.node.get_logger().info(f"Log written to {self.log_path}")
        finally:
            self.stop()
            self.log_file.close()
            self.node.destroy_node()


def parse_args():
    parser = argparse.ArgumentParser(description="Turn 90 deg and log odometry")
    parser.add_argument("--angle-deg", type=float, default=90.0, help="Target odometry turn angle")
    parser.add_argument(
        "--direction", choices=["left", "right"], default="left", help="Turn direction")
    parser.add_argument("--angular-speed", type=float, default=0.6, help="Commanded angular speed, rad/s")
    parser.add_argument(
        "--stop-mode",
        choices=["duration", "odom"],
        default="duration",
        help="duration logs odometry during an open-loop command; odom stops when odom reaches angle")
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Command duration in seconds. If 0, uses angle / angular-speed")
    parser.add_argument("--timeout", type=float, default=20.0, help="Safety timeout, seconds")
    parser.add_argument("--rate-hz", type=float, default=20.0, help="Command/log rate")
    parser.add_argument("--settle-time", type=float, default=1.0, help="Zero-command logging time after stop")
    parser.add_argument("--log-dir", default="~/miniplat_odom_logs", help="CSV log directory")
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    try:
        TurnOdomTest(args).run()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
