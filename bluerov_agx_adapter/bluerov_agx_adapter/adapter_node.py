import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class BlueROVAGXAdapter(Node):
    def __init__(self):
        super().__init__("bluerov_agx_adapter")
        self.declare_parameters(
            namespace="",
            parameters=[
                ("rc_input_topic", "/BlueROV2_Heavy/mavros/rc/in"),
                ("thruster_pwm_topic", "/agx/BlueROV2_Heavy/thruster_pwm"),
                ("pose_input_topic", "/agx/BlueROV2_Heavy/pose"),
                ("twist_input_topic", "/agx/BlueROV2_Heavy/twist"),
                ("odom_output_topic", "/BlueROV2_Heavy/odom_gt"),
                ("publish_tf", False),
            ],
        )
        self.get_logger().info("Scaffold running. Message conversion is not implemented yet.")


def main(args=None):
    rclpy.init(args=args)
    node = BlueROVAGXAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
