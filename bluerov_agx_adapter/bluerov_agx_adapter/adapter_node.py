from time import monotonic

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, TwistWithCovarianceStamped
from mavros_msgs.msg import RCIn
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import UInt16MultiArray
from tf2_ros import TransformBroadcaster


PAIR_TIMEOUT = 0.5
RC_MAX_AGE_NS = 250_000_000
CLOCK_TIMEOUT = 0.25
CLOCK_RECOVERY = 0.60
STATE_MAX_AGE_NS = 250_000_000
STATE_STAMP_MARGIN_NS = 50_000_000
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
                ("supervise_clock", False),
            ],
        )
        self.pending = {}
        self.last_stamp = None
        self.last_pair_time = None
        self.supervise_clock = self.get_parameter("supervise_clock").value
        self.clock_stamp = None
        self.clock_progress = None
        self.clock_ready_at = 0.0
        if self.supervise_clock:
            self.create_subscription(Clock, "/clock", self.on_clock, 1)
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

    def on_clock(self, msg):
        now = monotonic()
        current = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if self.clock_stamp == current:
            return
        rewind = self.clock_stamp is not None and current < self.clock_stamp
        if self.clock_progress is None or rewind or now - self.clock_progress > CLOCK_TIMEOUT:
            self.clock_ready_at = now + CLOCK_RECOVERY
        if rewind:
            self.pending.clear()
            self.last_stamp = None
            self.last_pair_time = None
        self.clock_stamp = current
        self.clock_progress = now

    def on_rc(self, msg):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ns = self.get_clock().now().nanoseconds - stamp_ns
        channels = list(msg.channels)
        valid = (
            stamp_ns > 0 and 0 <= age_ns <= RC_MAX_AGE_NS
            and len(channels) == 8 and all(1100 <= pwm <= 1900 for pwm in channels)
        )
        if self.supervise_clock:
            now = monotonic()
            valid = (valid and self.clock_progress is not None and now >= self.clock_ready_at
                     and now - self.clock_progress <= CLOCK_TIMEOUT)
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
        if self.supervise_clock:
            current = stamp.sec * 1_000_000_000 + stamp.nanosec
            if self.clock_stamp is None or not (
                self.clock_stamp - STATE_MAX_AGE_NS <= current <= self.clock_stamp + STATE_STAMP_MARGIN_NS
            ):
                return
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
