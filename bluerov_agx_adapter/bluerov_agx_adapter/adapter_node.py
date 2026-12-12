from time import monotonic

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, TwistWithCovarianceStamped
from mavros_msgs.msg import RCIn
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import UInt16MultiArray
from tf2_ros import TransformBroadcaster


PAIR_TIMEOUT = 0.5
RC_MAX_AGE_NS = 250_000_000
NEUTRAL = [1500] * 8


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
        self.pending = {}
        self.last_stamp = None
        self.last_pair_time = None
        self.pwm_pub = self.create_publisher(UInt16MultiArray, self.topic("thruster_pwm_topic"), 1)
        self.odom_pub = self.create_publisher(Odometry, self.topic("odom_output_topic"), 10)
        self.tf = TransformBroadcaster(self) if self.get_parameter("publish_tf").value else None
        self.create_subscription(RCIn, self.topic("rc_input_topic"), self.on_rc, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, self.topic("pose_input_topic"), self.on_pose, 10
        )
        self.create_subscription(
            TwistWithCovarianceStamped, self.topic("twist_input_topic"), self.on_twist, 10
        )

    def topic(self, name):
        return self.get_parameter(name).value

    def on_rc(self, msg):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ns = self.get_clock().now().nanoseconds - stamp_ns
        channels = list(msg.channels)
        valid = (
            stamp_ns > 0 and 0 <= age_ns <= RC_MAX_AGE_NS
            and len(channels) == 8 and all(1100 <= pwm <= 1900 for pwm in channels)
        )
        self.pwm_pub.publish(UInt16MultiArray(data=channels if valid else NEUTRAL))

    def on_pose(self, msg):
        self.add_state(msg, "pose")

    def on_twist(self, msg):
        self.add_state(msg, "twist")

    def add_state(self, msg, kind):
        now = monotonic()
        if self.last_pair_time is not None and now - self.last_pair_time > PAIR_TIMEOUT:
            self.last_stamp = None
        self.pending = {
            key: sample for key, sample in self.pending.items()
            if now - sample["arrival"] <= PAIR_TIMEOUT
        }
        stamp = msg.header.stamp
        key = (stamp.sec, stamp.nanosec)
        if not msg.header.frame_id or (self.last_stamp is not None and key <= self.last_stamp):
            return
        if key not in self.pending and len(self.pending) >= 60:
            del self.pending[next(iter(self.pending))]
        sample = self.pending.setdefault(key, {"arrival": now})
        sample[kind] = msg
        if "pose" in sample and "twist" in sample:
            self.last_stamp = key
            self.last_pair_time = now
            self.pending = {stamp: value for stamp, value in self.pending.items() if stamp > key}
            self.publish_state(sample["pose"], sample["twist"])

    def publish_state(self, pose, twist):
        odom = Odometry(
            header=pose.header,
            child_frame_id=twist.header.frame_id,
            pose=pose.pose,
            twist=twist.twist,
        )
        self.odom_pub.publish(odom)
        if self.tf is None:
            return
        transform = TransformStamped(header=odom.header, child_frame_id=odom.child_frame_id)
        position = odom.pose.pose.position
        transform.transform.translation.x = position.x
        transform.transform.translation.y = position.y
        transform.transform.translation.z = position.z
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(transform)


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
