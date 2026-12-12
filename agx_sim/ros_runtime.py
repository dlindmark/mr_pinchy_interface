"""Apply motor-ordered PWM and publish native AGX state over DDS."""

import os
from time import monotonic

import agx
import agxROS2
import agxSDK
from agxPythonModules.openplx.control import PyControlInterface


VEHICLE = "BlueROV2_Heavy"
STATE_PREFIX = f"agx/{VEHICLE}"
WORLD_FRAME = "map"
BODY_FRAME = f"{VEHICLE}/base_link"
COMMAND_TIMEOUT = 0.25


def model_vector(model, field):
    return agx.Vec3(*(model.getNumber(f"{field}.{axis}") for axis in "xyz"))


class Propulsion:
    def __init__(self, vehicle, model):
        self.vehicle = vehicle
        self.mounts = []
        for motor in range(1, 9):
            mount = model.getObject(f"motor_mount_{motor}")
            self.mounts.append((
                model_vector(mount, "position"),
                model_vector(mount, "main_axis").normal(),
            ))
        self.minimum = int(model.getNumber("pwm_min"))
        self.neutral = int(model.getNumber("pwm_neutral"))
        self.maximum = int(model.getNumber("pwm_max"))
        self.deadband = int(model.getNumber("pwm_deadband"))
        self.forward = model.getNumber("thrust_forward")
        self.reverse = model.getNumber("thrust_reverse")
        self.commands = None
        self.command_time = None

    def accept(self, channels, now):
        if len(channels) != len(self.mounts) or any(
            not self.minimum <= pwm <= self.maximum for pwm in channels
        ):
            self.commands = None
            return
        self.commands = tuple(channels)
        self.command_time = now

    def thrust(self, pwm):
        delta = pwm - self.neutral
        if delta > self.deadband:
            return self.forward * (delta - self.deadband) / (
                self.maximum - self.neutral - self.deadband
            )
        if delta < -self.deadband:
            return self.reverse * (delta + self.deadband) / (
                self.neutral - self.minimum - self.deadband
            )
        return 0.0

    def apply(self, now):
        if self.commands is None or now - self.command_time > COMMAND_TIMEOUT:
            return
        frame = self.vehicle.getFrame()
        for pwm, (position, axis) in zip(self.commands, self.mounts, strict=True):
            force = frame.transformVectorToWorld(axis) * self.thrust(pwm)
            self.vehicle.addForceAtLocalPosition(force, position)


def reliable(depth):
    qos = agxROS2.QOS()
    qos.reliability = agxROS2.QOS_RELIABILITY_RELIABLE
    qos.durability = agxROS2.QOS_DURABILITY_VOLATILE
    qos.history = agxROS2.QOS_HISTORY_KEEP_LAST_HISTORY_QOS
    qos.historyDepth = depth
    return qos


def assign_vector(target, vector):
    target.x, target.y, target.z = vector.x(), vector.y(), vector.z()


def assign_orientation(target, rotation):
    assign_vector(target, rotation)
    target.w = rotation.w()


class RosRuntime(agxSDK.StepEventListener):
    def __init__(self, vehicle, result):
        super().__init__(self.PRE_STEP | self.LAST_STEP)
        self.vehicle = vehicle
        self.result = result
        scene = result.scene()
        self.propulsion = Propulsion(vehicle, scene.getObject("vehicle"))
        self.sensors = PyControlInterface(result, scene.getObject("signals"), True)
        self.previous_step_wall_time = None
        self.reported_command = False
        domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
        self.pwm_sub = agxROS2.SubscriberStdMsgsUInt16MultiArray(
            f"{STATE_PREFIX}/thruster_pwm", reliable(1), domain,
        )
        self.pose_pub = agxROS2.PublisherGeometryMsgsPoseWithCovarianceStamped(
            f"{STATE_PREFIX}/pose", reliable(10), domain,
        )
        self.twist_pub = agxROS2.PublisherGeometryMsgsTwistWithCovarianceStamped(
            f"{STATE_PREFIX}/twist", reliable(10), domain,
        )
        self.imu_pub = agxROS2.PublisherSensorMsgsImu(
            f"{VEHICLE}/mavros/imu/data_raw", reliable(10), domain,
        )
        self.clock_pub = agxROS2.PublisherRosgraphMsgsClock("clock", reliable(1), domain)
        self.pwm = agxROS2.StdMsgsUInt16MultiArray()
        self.pose = agxROS2.GeometryMsgsPoseWithCovarianceStamped()
        self.twist = agxROS2.GeometryMsgsTwistWithCovarianceStamped()
        self.imu = agxROS2.SensorMsgsImu()
        self.clock = agxROS2.RosgraphMsgsClock()
        self.pose.header.frame_id = WORLD_FRAME
        self.twist.header.frame_id = BODY_FRAME
        self.imu.header.frame_id = BODY_FRAME

    def pre(self, _timestamp):
        now = monotonic()
        resumed = (
            self.previous_step_wall_time is not None
            and now - self.previous_step_wall_time > COMMAND_TIMEOUT
        )
        self.previous_step_wall_time = now
        received = self.pwm_sub.receiveMessage(self.pwm)
        if resumed:
            # The keep-last sample may date from before or during the pause.
            self.propulsion.commands = None
        elif received:
            channels = tuple(self.pwm.data)
            self.propulsion.accept(channels, now)
            if (
                not self.reported_command and self.propulsion.commands is not None
                and any(self.propulsion.thrust(pwm) for pwm in channels)
            ):
                print(f"Native AGX received active motor PWM {channels}", flush=True)
                self.reported_command = True
        self.propulsion.apply(now)

    def last(self, timestamp):
        sec, nanosec = divmod(round(timestamp * 1_000_000_000), 1_000_000_000)
        self.clock.clock.sec, self.clock.clock.nanosec = sec, nanosec
        self.clock_pub.sendMessage(self.clock)
        for message in (self.pose, self.twist, self.imu):
            message.header.stamp.sec, message.header.stamp.nanosec = sec, nanosec

        body = self.vehicle
        position = body.getPosition()
        rotation = body.getRotation()
        frame = body.getFrame()
        omega = body.getAngularVelocity()
        # Odometry twist belongs at base_link, while AGX stores velocity at the CoM.
        linear = body.getVelocity() + omega.cross(position - body.getCmPosition())
        assign_vector(self.pose.pose.pose.position, position)
        assign_orientation(self.pose.pose.pose.orientation, rotation)
        assign_vector(self.twist.twist.twist.linear, frame.transformVectorToLocal(linear))
        assign_vector(self.twist.twist.twist.angular, frame.transformVectorToLocal(omega))
        self.pose_pub.sendMessage(self.pose)
        self.twist_pub.sendMessage(self.twist)

        sample = self.sensors.read_as_memoryview("imu_output")
        if sample is not None and sample.nbytes == 48:
            ax, ay, az, wx, wy, wz = sample.cast("d")
            assign_orientation(self.imu.orientation, rotation)
            self.imu.linear_acceleration.x = ax
            self.imu.linear_acceleration.y = ay
            self.imu.linear_acceleration.z = az
            self.imu.angular_velocity.x = wx
            self.imu.angular_velocity.y = wy
            self.imu.angular_velocity.z = wz
            self.imu_pub.sendMessage(self.imu)
