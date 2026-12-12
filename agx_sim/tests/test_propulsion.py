import math

import agx
import pytest
from agxPythonModules.openplx.control import PyControlInterface

from ros_runtime import Propulsion


def xyz(vector):
    return vector.x(), vector.y(), vector.z()


def test_each_motor_applies_its_authored_wrench(tank):
    _, body, _, _, result = tank
    propulsion = Propulsion(body, result.scene().getObject("vehicle"))
    diag = 1 / math.sqrt(2)
    positions = [
        (0.14, -0.092, 0), (0.14, 0.092, 0), (-0.14, -0.092, 0), (-0.14, 0.092, 0),
        (0.118, -0.215, 0.064), (0.118, 0.215, 0.064),
        (-0.118, -0.215, 0.064), (-0.118, 0.215, 0.064),
    ]
    axes = [
        (diag, diag, 0), (diag, -diag, 0), (diag, -diag, 0), (diag, diag, 0),
        (0, 0, 1), (0, 0, -1), (0, 0, -1), (0, 0, 1),
    ]
    rotation = agx.Quat(0.35, agx.Vec3.Y_AXIS())
    body.setRotation(rotation)
    center = body.getFrame().transformPointToLocal(body.getCmPosition())
    for motor, (mount, axis) in enumerate(zip(positions, axes, strict=True)):
        for pwm, force_newtons in [(1900, 5.25 * 9.80665), (1100, -4.10 * 9.80665)]:
            body.setForce(agx.Vec3())
            body.setTorque(agx.Vec3())
            command = [1500] * 8
            command[motor] = pwm
            propulsion.accept(command, now=1.0)
            propulsion.apply(now=1.0)
            force = agx.Vec3(*axis) * force_newtons
            torque = (agx.Vec3(*mount) - center).cross(force)
            assert xyz(body.getForce()) == pytest.approx(xyz(rotation * force), abs=1e-8), motor + 1
            assert xyz(body.getTorque()) == pytest.approx(xyz(rotation * torque), abs=1e-8), motor + 1


def test_pwm_deadband_and_failsafe(tank):
    _, body, _, _, result = tank
    propulsion = Propulsion(body, result.scene().getObject("vehicle"))
    assert [propulsion.thrust(pwm) for pwm in (1475, 1500, 1525)] == [0, 0, 0]
    assert propulsion.thrust(1526) > 0
    assert propulsion.thrust(1474) < 0
    propulsion.accept([1900] * 8, now=1.0)
    propulsion.apply(now=1.251)
    assert xyz(body.getForce()) == (0, 0, 0)
    for malformed in ([1900] * 7, [1900] * 7 + [2000]):
        propulsion.accept([1900] * 8, now=2.0)
        propulsion.accept(malformed, now=2.01)
        propulsion.apply(now=2.02)
        assert xyz(body.getForce()) == (0, 0, 0)


def test_openplx_imu_measures_specific_force_and_turn_rate(tank):
    simulation, body, _, _, result = tank
    sensors = PyControlInterface(result, result.scene().getObject("signals"), True)
    body.setMotionControl(agx.RigidBody.KINEMATICS)
    body.setRotation(agx.Quat(math.radians(30), agx.Vec3.X_AXIS()))
    for _ in range(3):
        simulation.stepForward()
    sample = sensors.read_as_memoryview("imu_output").cast("d")
    gravity = -simulation.getUniformGravity().z()
    assert tuple(sample) == pytest.approx((0, gravity * 0.5, gravity * math.sqrt(0.75), 0, 0, 0))

    body.setRotation(agx.Quat())
    body.setAngularVelocity(agx.Vec3(0, 0, 0.3))
    for _ in range(3):
        simulation.stepForward()
    sample = sensors.read_as_memoryview("imu_output").cast("d")
    assert tuple(sample[3:]) == pytest.approx((0, 0, 0.3), abs=1e-6)
