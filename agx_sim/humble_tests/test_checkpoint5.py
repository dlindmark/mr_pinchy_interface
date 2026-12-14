"""Exercise the tethered simulator and lifecycle on an isolated DDS domain."""

import math
from time import monotonic

from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import OverrideRCIn, RCIn
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, Joy, PointCloud2
from std_msgs.msg import UInt16MultiArray
from tf2_ros import Buffer, TransformListener

from test_checkpoint2 import STATE, VEHICLE, node, set_flight_mode, spin_until


NEUTRAL = (1500,) * 8


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def xyz(point):
    return point.x, point.y, point.z


def action(name):
    # The host harness performs these actions on the native process it started.
    print(f"AGX_ACTION {name}", flush=True)


def test_tethered_waypoint_hold_and_lifecycle(node):
    samples = {}
    counts = {}
    recovery_pwm = []
    capture_recovery = False
    tf = Buffer()

    def store(key):
        def callback(message):
            if key == "clock" and key in samples and seconds(message.clock) < seconds(samples[key].clock):
                tf.clear()
            samples[key] = message
            counts[key] = counts.get(key, 0) + 1
            if key == "pwm" and capture_recovery:
                recovery_pwm.append(tuple(message.data))
        return callback

    streams = (
        ("clock", Clock, "/clock", 10),
        ("odom", Odometry, f"{VEHICLE}/odom_gt", 10),
        ("imu", Imu, f"{VEHICLE}/mavros/imu/data_raw", 10),
        ("image", Image, f"{VEHICLE}/camera/image_raw", qos_profile_sensor_data),
        ("info", CameraInfo, f"{VEHICLE}/camera/camera_info", qos_profile_sensor_data),
        ("sonar", PointCloud2, f"{VEHICLE}/sonar/point_cloud", 10),
        ("override", OverrideRCIn, f"{VEHICLE}/mavros/rc/override", 10),
        ("sitl", RCIn, f"{VEHICLE}/mavros/rc/in", 10),
        ("pwm", UInt16MultiArray, f"{STATE}/thruster_pwm", 10),
    )
    for key, message, topic, qos in streams:
        node.create_subscription(message, topic, store(key), qos)

    listener = TransformListener(tf, node)
    goal_pub = node.create_publisher(PoseStamped, "/bluerov/goal_pose", 10)
    twist_pub = node.create_publisher(TwistStamped, f"{VEHICLE}/mr_pinchy/cmd_vel", 10)
    joy = node.create_publisher(Joy, "/joy", 10)

    def wait(predicate, failure, timeout=12):
        spin_until(node, predicate, timeout, failure)

    def pump(duration, publish=None):
        until = monotonic() + duration
        next_publish = 0.0
        while monotonic() < until:
            now = monotonic()
            if publish is not None and now >= next_publish:
                publish()
                next_publish = now + 0.05
            rclpy.spin_once(node, timeout_sec=0.01)

    def clock():
        return seconds(samples["clock"].clock)

    def position():
        return xyz(samples["odom"].pose.pose.position)

    def speed():
        return math.hypot(*xyz(samples["odom"].twist.twist.linear))

    def neutral():
        return tuple(samples["pwm"].data) == tuple(samples["sitl"].channels) == NEUTRAL

    def goal_at(x, y, z):
        previous = samples["odom"]
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = previous.header.stamp
        goal.pose.orientation = previous.pose.pose.orientation
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = x, y, z
        goal_pub.publish(goal)

    command = TwistStamped()
    command.twist.linear.x = 0.2

    def drive():
        joy.publish(Joy(buttons=[0] * 5 + [1]))
        twist_pub.publish(command)

    try:
        wait(lambda: len(samples) == len(streams) and goal_pub.get_subscription_count()
             and "/rviz2" in {f"{namespace.rstrip('/')}/{name}"
                               for name, namespace in node.get_node_names_and_namespaces()},
             "Required simulation streams, waypoint subscription or RViz did not start", timeout=25)
        wait(lambda: position()[2] > 2.45 and speed() < 0.04,
             "The tethered vehicle did not settle near the waterline", timeout=26)
        set_flight_mode(node, "stabilize")
        start = position()
        target = (start[0] + 1.45, start[1] + 0.12, start[2])
        goal_at(*target)
        stream_start = counts.copy()
        start_time = clock()
        trajectory = [(0.0, start, math.dist(start, target))]

        def error():
            return math.dist(position(), target)

        def reached_goal():
            elapsed = clock() - start_time
            reached = error() < 0.15
            if reached or elapsed >= trajectory[-1][0] + 1.0:
                trajectory.append((elapsed, position(), error()))
            return reached

        wait(reached_goal, "Waypoint error never entered 0.15 m", timeout=25)
        reached = clock() - start_time
        hold_until = clock() + 4.0
        max_hold = 0.0
        wall_deadline = monotonic() + 10.0
        while clock() < hold_until and monotonic() < wall_deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            max_hold = max(max_hold, error())
        assert clock() >= hold_until and max_hold < 0.25, max_hold
        assert math.dist(position(), start) > 1.2
        assert samples["sonar"].width > 500 and samples["image"].width == 320
        for key in ("image", "info", "sonar", "imu"):
            assert counts[key] > stream_start[key] + 10, key
        assert tf.can_transform("tank_base", samples["sonar"].header.frame_id, Time())
        print("Waypoint trajectory (simulation seconds, map XYZ metres, error metres)")
        for elapsed, point, distance in trajectory:
            print(f"{elapsed:.2f}  ({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f})  {distance:.3f}")
        print(f"Waypoint reached in {reached:.2f} simulation seconds, "
              f"4 s hold peak error {max_hold:.3f} m")

        set_flight_mode(node, "manual")
        pump(0.35, drive)
        assert not neutral(), "Manual command did not reach SITL and native PWM"
        wait(neutral, "Stale Twist did not become neutral in wall time", timeout=0.80)
        pump(0.30, drive)
        assert not neutral()
        invalid = TwistStamped()
        invalid.twist.linear.x = float("nan")
        twist_pub.publish(invalid)
        wait(neutral, "Invalid Twist did not become neutral", timeout=0.35)

        set_flight_mode(node, "stabilize")
        pump(0.40, drive)
        assert not neutral()
        action("pause")
        pump(0.85, drive)
        frozen = clock()
        sitl_count = counts["sitl"]
        pump(0.20, drive)
        assert clock() == frozen and counts["sitl"] > sitl_count + 3
        assert samples["override"].channels[4] > 1500 and neutral()
        # Stop streaming commands while still paused. The velocity watchdog
        # must clear the override even while the simulated clock is frozen.
        pump(0.55)
        assert samples["override"].channels[4] == 1500
        action("step")
        wait(lambda: clock() > frozen, "R did not advance the paused viewer")
        pump(0.25)
        assert math.isclose(clock() - frozen, 1 / 60, abs_tol=1e-8)
        stepped = clock()
        action("resume")
        wait(lambda: clock() > stepped + 0.15, "Simulation time did not resume")
        # Fresh IMU can restart attitude correction while the adapter still
        # holds propulsion neutral during its recovery window.
        assert tuple(samples["pwm"].data) == NEUTRAL
        print("E froze /clock, R advanced one physics step; SITL neutralized stale attitude")

        set_flight_mode(node, "manual")
        joy.publish(Joy(buttons=[0] * 6))
        pump(0.20)
        current = position()
        goal_at(current[0] - 0.9, current[1], current[2])
        wait(lambda: not neutral(), "Reset trial needs a live waypoint command")

        for operation in ("reset", "restart"):
            before = clock()
            assert before > 2.0
            action(operation)
            wait(lambda: clock() < before - 1.0, f"{operation} did not rewind /clock", timeout=20)
            wait(lambda: seconds(samples["odom"].header.stamp) < before - 1.0,
                 f"{operation} did not recover paired odometry")
            assert position()[2] < 2.25
            observed = counts.copy()
            recovery_pwm.clear()
            capture_recovery = True
            pump(0.85)
            capture_recovery = False
            assert neutral() and recovery_pwm and set(recovery_pwm) == {NEUTRAL}, (
                f"{operation} replayed an old goal", set(recovery_pwm),
            )
            for key in ("image", "sonar", "imu"):
                assert counts[key] > observed[key], f"{operation} did not resume {key}"
                assert -0.02 <= clock() - seconds(samples[key].header.stamp) < 0.6
            wait(lambda: tf.can_transform(
                "tank_base", samples["sonar"].header.frame_id,
                Time.from_msg(samples["sonar"].header.stamp),
            ), f"{operation} did not recover sensor TF")
            print(f"{operation.capitalize()} recovered state and sensors with neutral thrust")
            if operation == "reset":
                wait(lambda: clock() > 5.0, "Reset scene did not advance")
                current = position()
                goal_at(current[0] + 0.9, current[1], current[2])
                wait(lambda: not neutral(), "Restart trial needs a live waypoint command")

        previous = position()
        pump(1.0, drive)
        assert not neutral() and position()[0] > previous[0] + 0.12
        wait(neutral, "Fresh post-restart command did not time out", timeout=0.80)
    finally:
        listener.unregister()
