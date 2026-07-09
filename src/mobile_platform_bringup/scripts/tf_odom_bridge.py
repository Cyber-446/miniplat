#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class TfOdomBridge(Node):
    def __init__(self):
        super().__init__("tf_odom_bridge")
        self.publisher = self.create_publisher(TFMessage, "/tf", 10)
        self.subscription = self.create_subscription(
            TFMessage,
            "/mecanum_drive_controller/tf_odometry",
            self.handle_tf_message,
            10,
        )

    def handle_tf_message(self, msg: TFMessage):
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = TfOdomBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
