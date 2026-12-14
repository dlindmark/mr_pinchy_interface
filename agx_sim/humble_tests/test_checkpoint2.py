"""Run with Humble pytest while AGX and its standalone bringup are running."""

import math
from time import monotonic

from geometry_msgs.msg import (
    PoseStamped, PoseWithCovarianceStamped, TwistStamped, TwistWithCovarianceStamped,
)
from mavros_msgs.msg import RCIn
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, Joy
from std_msgs.msg import UInt16MultiArray
from tf2_ros import Buffer, TransformListener


VEHICLE = "/BlueROV2_Heavy"
STATE = f"/agx{VEHICLE}"


@pytest.fixture
def node():
    rclpy.init()
    probe = rclpy.create_node("pinchy_checkpoint2_probe")
    try:
        yield probe
    finally:
        probe.destroy_node()
        rclpy.shutdown()


def spin_until(node, predicate, timeout, failure):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if predicate():
            return
    pytest.fail(failure)


def set_flight_mode(node, mode):
    client = node.create_client(SetParameters, "/bluerov_sitl/set_parameters")
    assert client.wait_for_service(timeout_sec=5)
    request = SetParameters.Request(parameters=[Parameter(
        name="flight_mode",
        value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=mode),
    )])
    response = client.call_async(request)
    spin_until(node, response.done, 3, f"SITL did not respond to {mode} request")
    assert response.result().results[0].successful


def test_standalone_manual_and_closed_loop(node):
    samples = {}
    sitl_pwm = set()
    agx_pwm = set()
    subscriptions = [
        node.create_subscription(Odometry, f"{VEHICLE}/odom_gt",
                                 lambda msg: samples.update(odom=msg), 10),
        node.create_subscription(Imu, f"{VEHICLE}/mavros/imu/data_raw",
                                 lambda msg: samples.update(imu=msg), 10),
        node.create_subscription(Clock, "/clock", lambda msg: samples.update(clock=msg), 10),
        node.create_subscription(RCIn, f"{VEHICLE}/mavros/rc/in",
                                 lambda msg: sitl_pwm.add(tuple(msg.channels)), 10),
        node.create_subscription(UInt16MultiArray, f"{STATE}/thruster_pwm",
                                 lambda msg: agx_pwm.add(tuple(msg.data)), 10),
    ]
    command = node.create_publisher(TwistStamped, f"{VEHICLE}/mr_pinchy/cmd_vel", 10)
    joy = node.create_publisher(Joy, "/joy", 10)
    goal_pub = node.create_publisher(PoseStamped, "/bluerov/goal_pose", 10)
    tf = Buffer()
    tf_listener = TransformListener(tf, node)
    spin_until(
        node,
        lambda: len(samples) == 3 and all(publisher.get_subscription_count() for publisher in (
            command, joy, goal_pub,
        )),
        15,
        "Missing simulation state or controller subscriptions",
    )
    odom = samples["odom"]
    assert odom.header.frame_id == "map"
    assert odom.child_frame_id == f"{VEHICLE[1:]}/base_link"
    spin_until(
        node,
        lambda: tf.can_transform("tank_base", odom.child_frame_id, Time()),
        3,
        "Missing TF from the RViz tank to the AGX vehicle",
    )
    imu = samples["imu"]
    assert imu.header.frame_id == odom.child_frame_id
    q = imu.orientation
    assert math.hypot(q.x, q.y, q.z, q.w) == pytest.approx(1.0, abs=1e-6)
    assert imu.linear_acceleration.z > 5.0
    assert samples["clock"].clock.sec > 0 or samples["clock"].clock.nanosec > 0

    set_flight_mode(node, "manual")
    sitl_pwm.clear()
    agx_pwm.clear()
    start = samples["odom"].pose.pose
    heading = start.orientation
    forward_x = 1 - 2 * (heading.y**2 + heading.z**2)
    forward_y = 2 * (heading.x * heading.y + heading.w * heading.z)
    manual = TwistStamped()
    manual.twist.linear.x = 0.2
    manual.twist.linear.y = 0.04
    deadline = monotonic() + 2.0
    next_command = 0.0
    while monotonic() < deadline:
        now = monotonic()
        if now >= next_command:
            joy.publish(Joy(buttons=[0] * 5 + [1]))
            command.publish(manual)
            next_command = now + 0.05
        rclpy.spin_once(node, timeout_sec=0.02)
    end = samples["odom"].pose.pose.position
    moved = (end.x - start.position.x) * forward_x + (end.y - start.position.y) * forward_y
    expected_pwm = (1620, 1580, 1580, 1620, 1500, 1500, 1500, 1500)
    assert expected_pwm in sitl_pwm & agx_pwm, (sorted(sitl_pwm), sorted(agx_pwm))
    assert moved > 0.1, moved
    print(f"Manual surge moved {moved:.3f} m with PWM {expected_pwm}")

    joy.publish(Joy(buttons=[0] * 6))
    command.publish(TwistStamped())
    neutral = (1500,) * 8
    sitl_pwm.clear()
    agx_pwm.clear()

    def horizontal_speed():
        velocity = samples["odom"].twist.twist.linear
        return math.hypot(velocity.x, velocity.y)

    spin_until(
        node, lambda: neutral in sitl_pwm & agx_pwm and horizontal_speed() < 0.05,
        10, "The manual command did not return to neutral and settle",
    )
    set_flight_mode(node, "stabilize")
    pose = samples["odom"].pose.pose.position
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x = pose.x - 0.5
    goal.pose.position.y = pose.y
    goal.pose.position.z = pose.z
    goal.pose.orientation.w = 1.0
    goal_pub.publish(goal)

    def error():
        position = samples["odom"].pose.pose.position
        target = goal.pose.position
        return math.dist((position.x, position.y, position.z), (target.x, target.y, target.z))

    spin_until(node, lambda: error() < 0.15, 20, "Reverse waypoint error did not fall below 0.15 m")
    print(f"Closed-loop waypoint error {error():.3f} m")
    tf_listener.unregister()
    for subscription in subscriptions:
        node.destroy_subscription(subscription)


def test_adapter_pairs_stamps_and_preserves_covariance():
    from bluerov_agx_adapter.adapter_node import BlueROVAGXAdapter

    prefix = "/pinchy_checkpoint2_adapter"
    rclpy.init(args=[
        "--ros-args", "-p", f"pose_input_topic:={prefix}/pose",
        "-p", f"twist_input_topic:={prefix}/twist",
        "-p", f"odom_output_topic:={prefix}/odom",
        "-p", f"rc_input_topic:={prefix}/rc",
        "-p", f"thruster_pwm_topic:={prefix}/pwm",
    ])
    adapter = BlueROVAGXAdapter()
    probe = rclpy.create_node("pinchy_checkpoint2_adapter_probe")
    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    executor.add_node(probe)
    try:
        odometry = []
        commands = []
        pose_pub = probe.create_publisher(PoseWithCovarianceStamped, f"{prefix}/pose", 10)
        twist_pub = probe.create_publisher(TwistWithCovarianceStamped, f"{prefix}/twist", 10)
        rc_pub = probe.create_publisher(RCIn, f"{prefix}/rc", 10)
        probe.create_subscription(Odometry, f"{prefix}/odom", odometry.append, 10)
        probe.create_subscription(UInt16MultiArray, f"{prefix}/pwm", commands.append, 10)

        def wait(predicate, seconds=3):
            deadline = monotonic() + seconds
            while not predicate() and monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            return predicate()

        assert wait(lambda: all(
            publisher.get_subscription_count() for publisher in (pose_pub, twist_pub, rc_pub)
        ))
        pose = PoseWithCovarianceStamped()
        twist = TwistWithCovarianceStamped()
        pose.header.stamp.sec = 1
        twist.header.stamp.sec = 2
        pose.header.frame_id = "map"
        twist.header.frame_id = "base_link"
        pose.pose.covariance[0] = 0.125
        twist.twist.covariance[35] = 0.25
        twist_pub.publish(twist)
        pose_pub.publish(pose)
        assert not wait(lambda: bool(odometry), seconds=0.1)
        twist.header.stamp = pose.header.stamp
        twist_pub.publish(twist)
        assert wait(lambda: len(odometry) == 1)
        assert odometry[0].header == pose.header
        assert odometry[0].child_frame_id == twist.header.frame_id
        assert odometry[0].pose == pose.pose
        assert odometry[0].twist == twist.twist

        pwm = list(range(1510, 1590, 10))
        rc = RCIn(header=pose.header, channels=pwm)
        rc_pub.publish(rc)
        assert wait(lambda: len(commands) == 1)
        assert list(commands[-1].data) == [1500] * 8
        rc.header.stamp = probe.get_clock().now().to_msg()
        rc_pub.publish(rc)
        assert wait(lambda: len(commands) == 2)
        assert list(commands[-1].data) == pwm
        rc.header.stamp = probe.get_clock().now().to_msg()
        rc.channels = pwm[:7]
        rc_pub.publish(rc)
        assert wait(lambda: len(commands) == 3)
        assert list(commands[-1].data) == [1500] * 8
        rc.header.stamp = (probe.get_clock().now() + Duration(seconds=1)).to_msg()
        rc.channels = pwm
        rc_pub.publish(rc)
        assert wait(lambda: len(commands) == 4)
        assert list(commands[-1].data) == [1500] * 8
        rc.header.stamp = probe.get_clock().now().to_msg()
        rc.channels = [1901, *pwm[1:]]
        rc_pub.publish(rc)
        assert wait(lambda: len(commands) == 5)
        assert list(commands[-1].data) == [1500] * 8
    finally:
        executor.shutdown()
        probe.destroy_node()
        adapter.destroy_node()
        rclpy.shutdown()
