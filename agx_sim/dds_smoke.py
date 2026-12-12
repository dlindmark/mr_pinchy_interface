"""Verify Humble-to-AGX PWM serialization and AGX-to-Humble pose serialization."""

import os
import time


PWM_TOPIC = "/pinchy_dds_smoke/pwm"
POSE_TOPIC = "/pinchy_dds_smoke/pose"
PWM = (1501, 1502, 1503, 1504, 1505, 1506, 1507, 1508)
STAMP = (12, 340_000_000)
FRAME = "map"
TIMEOUT = 25.0


def native():
    import agxROS2

    qos = agxROS2.QOS()
    qos.reliability = agxROS2.QOS_RELIABILITY_RELIABLE
    qos.durability = agxROS2.QOS_DURABILITY_VOLATILE
    qos.history = agxROS2.QOS_HISTORY_KEEP_LAST_HISTORY_QOS
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    qos.historyDepth = 1
    receive_pwm = agxROS2.SubscriberStdMsgsUInt16MultiArray(PWM_TOPIC[1:], qos, domain)
    qos.historyDepth = 10
    publish_pose = agxROS2.PublisherGeometryMsgsPoseWithCovarianceStamped(
        POSE_TOPIC[1:], qos, domain
    )
    pwm = agxROS2.StdMsgsUInt16MultiArray()
    pose = agxROS2.GeometryMsgsPoseWithCovarianceStamped()
    pose.header.stamp.sec, pose.header.stamp.nanosec = STAMP
    pose.header.frame_id = FRAME
    pose.pose.pose.position.x = 2.5
    pose.pose.pose.orientation.w = 1.0
    pose.pose.covariance = (0.125,) + (0.0,) * 35
    deadline = time.monotonic() + TIMEOUT
    received_at = None
    while time.monotonic() < deadline:
        if receive_pwm.receiveMessage(pwm):
            channels = tuple(pwm.data)
            if channels != PWM:
                raise RuntimeError(f"Unexpected PWM payload {channels}")
            if received_at is None:
                received_at = time.monotonic()
                print(f"AGX received ordered PWM {channels}", flush=True)
            publish_pose.sendMessage(pose)
        if received_at is not None and time.monotonic() - received_at > 3.0:
            return
        time.sleep(0.02)
    raise RuntimeError("Timed out waiting for the Humble PWM publisher")


def humble():
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from std_msgs.msg import UInt16MultiArray

    rclpy.init()
    node = rclpy.create_node("pinchy_dds_smoke")
    try:
        publisher = node.create_publisher(UInt16MultiArray, PWM_TOPIC, 1)
        received = []
        subscriber = node.create_subscription(
            PoseWithCovarianceStamped, POSE_TOPIC, received.append, 10
        )
        pwm = UInt16MultiArray(data=list(PWM))
        deadline = time.monotonic() + TIMEOUT
        while time.monotonic() < deadline:
            publisher.publish(pwm)
            rclpy.spin_once(node, timeout_sec=0.1)
            if not received:
                continue
            pose = received[0]
            stamp = pose.header.stamp
            fields = (
                stamp.sec, stamp.nanosec, pose.header.frame_id,
                pose.pose.pose.position.x, pose.pose.pose.orientation.w,
                pose.pose.covariance[0],
            )
            if fields != (*STAMP, FRAME, 2.5, 1.0, 0.125):
                raise RuntimeError(f"Unexpected AGX pose payload {fields}")
            print(f"Humble received AGX pose fields {fields}", flush=True)
            node.destroy_subscription(subscriber)
            return
        raise RuntimeError("Timed out waiting for the native AGX pose response")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("side", choices=("native", "humble"))
    args = parser.parse_args()
    if args.side == "native":
        native()
    else:
        humble()
