"""Verify the live sensor DDS streams in the ROS 2 Humble container."""

from collections import defaultdict
from math import hypot, isfinite
import struct
from statistics import median
from time import monotonic

import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


VEHICLE = "BlueROV2_Heavy"


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def period(messages):
    stamps = sorted(messages)
    return median(b - a for a, b in zip(stamps, stamps[1:]))


def test_sensor_streams_and_static_frames():
    rclpy.init()
    node = rclpy.create_node("agx_sensor_checkpoint")
    tf = Buffer()
    listener = TransformListener(tf, node)
    frames = defaultdict(dict)
    clock = []
    endpoints = {
        "image": (Image, "camera/image_raw"),
        "info": (CameraInfo, "camera/camera_info"),
        "points": (PointCloud2, "sonar/point_cloud"),
        "imu": (Imu, "mavros/imu/data_raw"),
    }

    def store(key):
        return lambda msg: frames[key].update({seconds(msg.header.stamp): msg})

    try:
        for key, (msg_type, suffix) in endpoints.items():
            qos = 10 if key in ("imu", "points") else qos_profile_sensor_data
            node.create_subscription(msg_type, f"/{VEHICLE}/{suffix}", store(key), qos)
        node.create_subscription(Clock, "/clock", lambda msg: clock.append(seconds(msg.clock)), 10)

        deadline = monotonic() + 30.0
        while monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            paired = set(frames["image"]) & set(frames["info"])
            if len(paired) >= 8 and len(frames["points"]) >= 25 and len(frames["imu"]) >= 25 and clock:
                break
        counts = {key: len(samples) for key, samples in frames.items()}
        assert len(paired) >= 8 and len(frames["points"]) >= 25 and len(frames["imu"]) >= 25, counts
        assert clock
        graph = {
            key: node.get_publishers_info_by_topic(f"/{VEHICLE}/{suffix}")
            for key, (_, suffix) in endpoints.items()
        }
        for key, publishers in graph.items():
            assert len(publishers) == 1, (key, publishers)
            assert publishers[0].qos_profile.durability == DurabilityPolicy.VOLATILE
            expected = ReliabilityPolicy.RELIABLE if key in ("imu", "points") else ReliabilityPolicy.BEST_EFFORT
            assert publishers[0].qos_profile.reliability == expected

        capture = sorted(paired)[-2]
        image, info = frames["image"][capture], frames["info"][capture]
        assert image.header == info.header
        assert image.header.frame_id == f"{VEHICLE}/camera_optical_frame"
        assert (image.width, image.height) == (info.width, info.height) == (320, 240)
        assert (image.encoding, image.step, len(image.data)) == ("rgb8", 960, 230400)
        assert max(image.data) - min(image.data) > 20
        assert info.k[0] == pytest.approx(400 / 3)
        assert info.k[4] == pytest.approx(400 / 3)
        assert list(info.d) == [0] * 5
        assert 0 < capture <= max(clock)
        assert set(clock) & set(frames["points"])
        assert set(clock) & set(frames["imu"])

        cloud = next(msg for msg in reversed(list(frames["points"].values())) if msg.width)
        assert cloud.header.frame_id == f"{VEHICLE}/3d_sonar_link"
        assert cloud.height == 1 and not cloud.is_bigendian and cloud.is_dense
        assert cloud.row_step == cloud.width * cloud.point_step == len(cloud.data)
        assert [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields] == [
            (name, i * 4, PointField.FLOAT32, 1)
            for i, name in enumerate(("x", "y", "z"))
        ]
        points = list(struct.iter_unpack("<fff", bytes(cloud.data)))
        assert cloud.point_step == 12 and len(points) == cloud.width > 500
        assert all(isfinite(z) and 0.1 < hypot(x, y) < 12.0 for x, y, z in points)
        assert min(z for x, y, z in points) < -0.3
        assert max(z for x, y, z in points) > 0.3

        imu = frames["imu"][sorted(frames["imu"])[-2]]
        assert imu.header.frame_id == f"{VEHICLE}/base_link"
        q = imu.orientation
        assert q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w == pytest.approx(1.0)
        assert imu.linear_acceleration.z > 5.0

        intervals = (period(paired), period(frames["points"]), period(frames["imu"]))
        assert intervals == pytest.approx((0.1, 0.2, 1/60), abs=0.017)
        for frame, xyz, rotation in (
            (image.header.frame_id, (0.225, 0.0, 0.0655), (-0.5, 0.5, -0.5, 0.5)),
            (cloud.header.frame_id, (0.275, 0.0, 0.11), (0.0, 0.0, 0.0, 1.0)),
        ):
            transform = tf.lookup_transform(f"{VEHICLE}/base_link", frame, Time()).transform
            assert (transform.translation.x, transform.translation.y, transform.translation.z) == pytest.approx(xyz)
            q = transform.rotation
            dot = sum(a * b for a, b in zip((q.x, q.y, q.z, q.w), rotation))
            assert abs(dot) == pytest.approx(1.0)
        tf.lookup_transform("map", image.header.frame_id, Time.from_msg(image.header.stamp))
        print(f"Matched {len(paired)} images, {len(frames['points'])} lidar batches "
              f"and {len(frames['imu'])} IMU samples. Median periods: {intervals} s")
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()
