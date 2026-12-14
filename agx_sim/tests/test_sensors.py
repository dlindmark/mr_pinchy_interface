"""Verify the mapped sensor frames and physical returns in the tank."""

import struct
from math import atan2, degrees, hypot
from statistics import median

import agx
import agxCollide
import agxRender
import agxROS2
import agxSDK
import agxSensor
import pytest

from ros_runtime import FIRST_SENSOR_OUTPUT_ID


def native_sensors(simulation, result):
    scene = result.scene()
    camera = agxSensor.Camera.find(simulation, scene.getObject("camera").getName())
    lidar = agxSensor.Lidar.find(simulation, scene.getObject("lidar").getName())
    assert camera is not None and lidar is not None
    return camera, lidar


def test_sensor_mounts_and_camera_intrinsics(tank):
    simulation, body, _, _, result = tank
    camera, lidar = native_sensors(simulation, result)
    for sensor, xyz in ((camera, (0.225, 0.0, 0.0655)), (lidar, (0.275, 0.0, 0.11))):
        frame = sensor.getFrame()
        assert tuple(body.getFrame().transformPointToLocal(frame.getTranslate())) == pytest.approx(xyz)
        assert tuple(frame.transformVectorToWorld(agx.Vec3.X_AXIS())) == pytest.approx((1, 0, 0))
        assert tuple(frame.transformVectorToWorld(agx.Vec3.Z_AXIS())) == pytest.approx((0, 0, 1))

    color = camera.getOutputHandler().get(FIRST_SENSOR_OUTPUT_ID).asCameraColorOutput()
    assert color.getFramerate() == pytest.approx(10.0)
    calibration = agxROS2.convertCameraInfo(camera.getModel(), 0, "optical")
    assert (calibration.width, calibration.height) == tuple(color.getResolution())
    assert (calibration.width, calibration.height) == (320, 240)
    assert tuple(calibration.k) == pytest.approx((400/3, 0, 160, 0, 400/3, 120, 0, 0, 1))


def test_native_rgb_projection_and_lidar_target(tank, request):
    if not request.config.getoption("--render-sensors"):
        pytest.skip("pass --render-sensors for the host graphics and lidar check")
    assert agxSensor.RtConfig.verifyRaytraceSupported(), "AGX lidar needs host GPU access"
    simulation, body, _, _, result = tank
    body.setMotionControl(agx.RigidBody.STATIC)
    camera, lidar = native_sensors(simulation, result)
    color = camera.getOutputHandler().get(FIRST_SENSOR_OUTPUT_ID).asCameraColorOutput()
    lidar_points = lidar.getOutputHandler().get(FIRST_SENSOR_OUTPUT_ID)
    target_center = agx.Vec3(6.5, 0.38, 1.90)
    lidar_target_center = agx.Vec3(6.5, -0.5, 1.71)

    environment = agxSensor.Environment.getOrCreate(simulation)
    for center, rgb in ((target_center, (1, 0, 0)), (lidar_target_center, (0, 1, 0))):
        box = agxCollide.Geometry(agxCollide.Box(0.10, 0.10, 0.10))
        box.setPosition(center)
        simulation.add(box)
        environment.add(box)
        agxRender.setBaseColor(agxRender.createVisual(box), agx.Vec4f(*rgb, 1))

    images = []
    returns = []
    elevation_spans = []

    class ReadSensors(agxSDK.StepEventListener):
        def post(self, timestamp):
            cloud = agxROS2.convertLidarOutput(lidar_points, timestamp, "lidar", True)
            points = list(struct.iter_unpack("<fff", bytes(cloud.data)))
            returns.extend(points)
            if points:
                angles = [degrees(atan2(z, hypot(x, y))) for x, y, z in points]
                elevation_spans.append((min(angles), max(angles)))
            if color.hasUnreadData():
                capture = agxRender.getCameraSensorCaptureTime(color)
                image = agxROS2.convertCameraOutput(color, capture, "optical")
                images.append((capture, timestamp, image))

    simulation.add(ReadSensors(agxSDK.StepEventListener.POST_STEP))
    app = agxRender.Application()
    assert app.parseArgumentList([
        "pinchy-sensor-test", "--headless", "1", "--width", "640", "--height", "480",
        "--stopAfterStep", "60",
    ])
    app.options().simulation = simulation
    assert app.run()
    assert len(images) >= 5
    captures = [capture for capture, _, _ in images]
    assert [b - a for a, b in zip(captures, captures[1:])] == pytest.approx(
        [0.1] * (len(captures) - 1), abs=simulation.getTimeStep() + 1e-6,
    )
    capture, delivered, image = images[-1]
    assert 0 < capture <= delivered
    assert (image.encoding, image.step, len(image.data)) == ("rgb8", 960, 230400)

    calibration = agxROS2.convertCameraInfo(camera.getModel(), capture, "optical")
    x, y, z = camera.getFrame().transformPointToLocal(target_center)
    expected_u = calibration.k[2] - calibration.k[0] * y / x
    expected_v = calibration.k[5] - calibration.k[4] * z / x
    pixels = bytes(image.data)
    red_pixels = [
        (index % image.width, index // image.width)
        for index, (r, g, b) in enumerate(zip(pixels[::3], pixels[1::3], pixels[2::3]))
        if r > 75 and r > 1.5 * max(g, b)
    ]
    assert len(red_pixels) > 40
    center = tuple(median(axis) for axis in zip(*red_pixels))
    assert center == pytest.approx((expected_u, expected_v), abs=14)
    print(f"RGB target at {center}, pinhole projection ({expected_u:.1f}, {expected_v:.1f})")
    print(f"RGB capture {capture:.3f}s was read at {delivered:.3f}s")

    x, y, _ = lidar.getFrame().transformPointToLocal(lidar_target_center)
    targets = [(px, py) for px, py, pz in returns
               if abs(px - (x - 0.10)) < 0.002 and abs(py - y) < 0.09
               and abs(pz) < 0.002]
    assert len(targets) >= 10
    low, high = elevation_spans[-1]
    assert (low, high) == pytest.approx((-20, 20), abs=0.1)
    print(f"Lidar target face at x={targets[0][0]:.3f}m, {len(targets)} returns")
    print(f"One sonar cloud spans {low:.1f}° to {high:.1f}° elevation")
