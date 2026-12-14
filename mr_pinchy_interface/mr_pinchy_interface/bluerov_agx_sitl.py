"""Run the pinned SITL node with Humble launch shutdown handling."""

import rclpy
from bluerov_sitl.sitl_node import BlueRovSitlNode
from rclpy.executors import ExternalShutdownException


def main(args=None):
    rclpy.init(args=args)
    node = BlueRovSitlNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
