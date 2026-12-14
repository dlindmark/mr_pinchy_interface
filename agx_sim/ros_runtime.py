"""Apply motor-ordered PWM and publish native AGX state over DDS."""

import os
from time import monotonic

import agx
import agxRender
import agxROS2
import agxSDK
import agxSensor
from agxPythonModules.openplx.control import PyControlInterface


VEHICLE = "BlueROV2_Heavy"
STATE_PREFIX = f"agx/{VEHICLE}"
WORLD_FRAME = "map"
BODY_FRAME = f"{VEHICLE}/base_link"
CAMERA_FRAME = f"{VEHICLE}/camera_optical_frame"
SONAR_FRAME = f"{VEHICLE}/3d_sonar_link"
COMMAND_TIMEOUT = 0.25
# OpenPlxSensorsMapper.h assigns this ID to each sensor's first authored output.
FIRST_SENSOR_OUTPUT_ID = 0xFFFFFFFFFFFFFFFF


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


def qos_profile(depth, *, best_effort=False):
    qos = agxROS2.QOS()
    qos.reliability = (
        agxROS2.QOS_RELIABILITY_BEST_EFFORT if best_effort else agxROS2.QOS_RELIABILITY_RELIABLE
    )
    qos.durability = agxROS2.QOS_DURABILITY_VOLATILE
    qos.history = agxROS2.QOS_HISTORY_KEEP_LAST_HISTORY_QOS
    qos.historyDepth = depth
    return qos


def assign_vector(target, vector):
    target.x, target.y, target.z = vector.x(), vector.y(), vector.z()


def assign_orientation(target, rotation):
    assign_vector(target, rotation)
    target.w = rotation.w()


def stamp(target, seconds):
    target.sec, target.nanosec = divmod(round(seconds * 1_000_000_000), 1_000_000_000)


class OpticalSensors:
    def __init__(self, simulation, scene, domain):
        camera = agxSensor.Camera.find(simulation, scene.getObject("camera").getName())
        lidar = agxSensor.Lidar.find(simulation, scene.getObject("lidar").getName())
        if camera is None or lidar is None:
            raise RuntimeError("The OpenPLX scene must map a native camera and lidar")
        color = camera.getOutputHandler().get(FIRST_SENSOR_OUTPUT_ID)
        self.color = None if color is None else color.asCameraColorOutput()
        self.points = lidar.getOutputHandler().get(FIRST_SENSOR_OUTPUT_ID)
        if self.color is None or self.points is None:
            raise RuntimeError("The OpenPLX camera and lidar must each provide a native output")

        self.info = agxROS2.convertCameraInfo(camera.getModel(), 0.0, CAMERA_FRAME)
        resolution = self.color.getResolution()
        if (self.info.width, self.info.height) != (resolution.x(), resolution.y()):
            raise RuntimeError("Camera calibration and color output need matching resolutions")
        if not self.info.distortion_model:
            self.info.distortion_model = "plumb_bob"
            self.info.d = (0.0,) * 5

        qos = qos_profile(5, best_effort=True)
        self.image_pub = agxROS2.PublisherSensorMsgsImage(f"{VEHICLE}/camera/image_raw", qos, domain)
        self.info_pub = agxROS2.PublisherSensorMsgsCameraInfo(f"{VEHICLE}/camera/camera_info", qos, domain)
        self.cloud_pub = agxROS2.PublisherSensorMsgsPointCloud2(
            f"{VEHICLE}/sonar/point_cloud", qos_profile(5), domain,
        )
        self.cloud_period = 1.0 / scene.getObject("lidar").getNumber("cloud_rate")
        self.previous_step = None
        self.next_cloud_time = 0.0
        self.raytracing = agxSensor.RtConfig.verifyRaytraceSupported()

    def publish(self, timestamp):
        if self.color.hasUnreadData():
            capture_time = agxRender.getCameraSensorCaptureTime(self.color)
            if capture_time >= 0.0:
                image = agxROS2.convertCameraOutput(self.color, capture_time, CAMERA_FRAME)
                stamp(image.header.stamp, capture_time)
                stamp(self.info.header.stamp, capture_time)
                self.image_pub.sendMessage(image)
                self.info_pub.sendMessage(self.info)

        if self.previous_step is not None and timestamp < self.previous_step:
            self.next_cloud_time = timestamp
        self.previous_step = timestamp
        if self.raytracing and timestamp + 1e-9 >= self.next_cloud_time:
            cloud = agxROS2.convertLidarOutput(self.points, timestamp, SONAR_FRAME, True)
            # AGX 2.50 sets row_step to a point count. ROS requires bytes per row.
            cloud.row_step = cloud.width * cloud.point_step
            stamp(cloud.header.stamp, timestamp)
            self.cloud_pub.sendMessage(cloud)
            self.next_cloud_time = timestamp + self.cloud_period


class RosRuntime(agxSDK.StepEventListener):
    def __init__(self, simulation, vehicle, result):
        super().__init__(self.PRE_STEP | self.POST_STEP | self.LAST_STEP)
        self.vehicle = vehicle
        self.result = result
        scene = result.scene()
        self.propulsion = Propulsion(vehicle, scene.getObject("vehicle"))
        self.sensors = PyControlInterface(result, scene.getObject("signals"), True)
        self.previous_step_wall_time = None
        self.reported_command = False
        domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
        self.optical = OpticalSensors(simulation, scene, domain)
        self.pwm_sub = agxROS2.SubscriberStdMsgsUInt16MultiArray(
            f"{STATE_PREFIX}/thruster_pwm", qos_profile(1), domain,
        )
        self.pose_pub = agxROS2.PublisherGeometryMsgsPoseWithCovarianceStamped(
            f"{STATE_PREFIX}/pose", qos_profile(10), domain,
        )
        self.twist_pub = agxROS2.PublisherGeometryMsgsTwistWithCovarianceStamped(
            f"{STATE_PREFIX}/twist", qos_profile(10), domain,
        )
        self.imu_pub = agxROS2.PublisherSensorMsgsImu(
            f"{VEHICLE}/mavros/imu/data_raw", qos_profile(10), domain,
        )
        self.clock_pub = agxROS2.PublisherRosgraphMsgsClock("clock", qos_profile(1), domain)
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

    def post(self, timestamp):
        self.optical.publish(timestamp)

    def last(self, timestamp):
        stamp(self.clock.clock, timestamp)
        self.clock_pub.sendMessage(self.clock)
        for message in (self.pose, self.twist, self.imu):
            stamp(message.header.stamp, timestamp)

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
