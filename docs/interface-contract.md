# BlueROV2 Heavy AGX interface contract

This contract covers the AGX command, state, sensor and clock paths.

## Thruster commands

| Interface | Topic | ROS type |
| --- | --- | --- |
| Existing SITL output and adapter input | `/BlueROV2_Heavy/mavros/rc/in` | `mavros_msgs/msg/RCIn` |
| Adapter output and AGX input | `/agx/BlueROV2_Heavy/thruster_pwm` | `std_msgs/msg/UInt16MultiArray` |

The existing SITL node runs the controller and thruster mixer. Its `RCIn`
output stores per-motor PWM commands in motor order. The adapter copies
exactly eight channels into `data` as-is. Index `i` corresponds to motor
`i+1`. Values remain pulse widths in microseconds. The adapter performs
no reordering, normalization, gains, mixing or force conversion.
The existing `/BlueROV2_Heavy/mavros/rc/override` carries pilot/control
inputs into the mixer. Consume the mixer output on `/mavros/rc/in` under
the vehicle namespace.

`UInt16MultiArray` carries the eight pulse widths. The adapter checks the
`RCIn` stamp against its ROS clock, expecting a nonzero, nonfuture stamp
with age no greater than 250 ms. A bad stamp, channel count or pulse
width outside 1100–1900 µs yields eight neutral values. The native process
independently rejects bad counts or pulse widths, and stops applying thrust
250 ms after the last accepted sample on its monotonic clock. It drops the
queued command on the first step after a wall-time gap greater than 250 ms.
This headerless DDS transport cannot detect a delayed sample's age beyond
the adapter's source-stamp check and the native receipt timeout.

The standalone AGX launch also enables the adapter's `supervise_clock`
parameter. With no advancing `/clock` for 250 ms, the adapter forwards
neutral PWM while SITL continues running. After startup, resume from a
clock gap, or rewind, it waits 600 ms of wall time before forwarding
active PWM again. The adapter's separate launch leaves clock supervision
off so it can also work with bench publishers.

OpenPLX defines the eight mounts, signed force axes and T200 calibration
parameters. The force axes encode the pinned SITL configuration's wiring
directions for motors 1, 2, 5 and 8. The runtime applies each electrical
PWM directly to its corresponding motor.

The static thrust model is zero from 1475 through 1525 µs. It interpolates
linearly to +51.485 N at 1900 µs and −40.207 N at 1100 µs, based on the
manufacturer's 16 V bollard endpoints. The interpolation and instantaneous
response are modeling assumptions. [Blue Robotics T200 technical reference](https://bluerobotics.com/learn/technical-reference/)

## Vehicle state

| Interface | Topic | ROS type |
| --- | --- | --- |
| AGX output and adapter input | `/agx/BlueROV2_Heavy/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` |
| AGX output and adapter input | `/agx/BlueROV2_Heavy/twist` | `geometry_msgs/msg/TwistWithCovarianceStamped` |
| Existing ROS topic and adapter output | `/BlueROV2_Heavy/odom_gt` | `nav_msgs/msg/Odometry` |

Pair pose and twist using identical simulation timestamps. Emit odometry
only for matched samples and preserve their shared timestamp and both
covariance arrays. Pose is expressed in its `header.frame_id` parent
frame, which becomes `Odometry.header.frame_id`. Twist is expressed in
its `header.frame_id` body frame, which becomes
`Odometry.child_frame_id`.

The AGX world maps to `map` in metres with z up. Body axes in
`BlueROV2_Heavy/base_link` are forward, left, up. The pose describes the
body origin in the world. The native runtime shifts linear velocity from
the center of mass to the body origin and expresses linear velocity
(m/s) and angular velocity (rad/s) in body axes. Native pose and twist
use zero covariance for simulated ground truth. The adapter forwards
both covariance arrays. It keeps up to 60 incomplete matches for 0.5 s
of wall time and rejects timestamps older than or equal to the last
matched pair while state is flowing.

The standalone AGX bringup enables the adapter as the sole publisher of
`map → BlueROV2_Heavy/base_link`. Its static publisher provides an identity
`map → tank_base` transform for the existing RViz tank model. The adapter's
separate launch defaults to TF off.

## Direct publishing from AGX

The native application publishes the sensors and clock directly over DDS.

| Topic | ROS type | Rate in simulation time |
| --- | --- | --- |
| `/BlueROV2_Heavy/mavros/imu/data_raw` | `sensor_msgs/msg/Imu` | 60 Hz |
| `/BlueROV2_Heavy/camera/image_raw` | `sensor_msgs/msg/Image` | 10 Hz |
| `/BlueROV2_Heavy/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | One per image |
| `/BlueROV2_Heavy/sonar/point_cloud` | `sensor_msgs/msg/PointCloud2` | 5 Hz full clouds |
| `/clock` | `rosgraph_msgs/msg/Clock` | 60 Hz |

The IMU uses the OpenPLX accelerometer and gyro mounted at the body origin
with body-aligned axes and zero configured noise. Acceleration is specific
force in m/s², so a supported level vehicle reports +g vertically. Angular
velocity is in rad/s. The quaternion is the native body attitude in the
world frame, reported as ideal ground truth for SITL. The native state,
IMU and clock publish on AGX's last-step callback with the updated
simulation stamp, nominally at 60 Hz. SITL converts its IMU input from
ENU/FLU to NED/FRD.

The agxRender camera delivers 320×240 packed `rgb8` with the intrinsics
from the mapped 3 mm lens and 7.2×5.4 mm CMOS sensor. Its rectilinear
projection uses zero lens distortion. Both messages use
`BlueROV2_Heavy/camera_optical_frame` (right, down, forward) and the original
simulation capture timestamp from agxRender. Asynchronous GPU readback
can deliver an image several physics steps after that timestamp.

The sonar approximation uses native lidar with a 90° horizontal × 40°
vertical field of view and 5 Hz output, matching the Sonar 3D-15
low-frequency mode's coverage and output rate. The idealized grid uses
121 horizontal samples and 21 elevation samples. AGX traces the full grid
within one 1/60 s physics step, and each published cloud uses that step's
POST_STEP timestamp. [Water Linked field of view](https://docs.waterlinked.com/sonar-3d/sonar-3d-15-mechanical/)

The topic matches the existing simulated sonar display. The cloud
contains valid returns as packed little-endian FLOAT32 `x`, `y`, `z` in
metres, with `height=1`, 12 bytes per point, and row length in bytes.
This matches the XYZ record layout read by the hardware sonar filter.
The simulated frame is `BlueROV2_Heavy/3d_sonar_link` (forward, left, up).
The lidar-based approximation models straight-line geometric returns
from an assumed forward-facing mount. It omits acoustic propagation,
backscatter, calibrated intensity and hardware range limits. The optical
sensors omit underwater refraction, turbidity and absorption.

The standalone Humble bringup owns the two fixed transforms from
`BlueROV2_Heavy/base_link` on `/tf_static`. The camera translation is
(0.225, 0, 0.0655) m with quaternion (−0.5, 0.5, −0.5, 0.5) in x/y/z/w
order. The simulated sonar translation is (0.275, 0, 0.11) m with identity rotation.
The fixed transforms mirror the OpenPLX mounts. The body-aligned IMU uses
`base_link` directly.

## Upstream QoS verified in source

| Endpoint | Reliability | Durability | History |
| --- | --- | --- | --- |
| SITL `RCIn` publisher | Reliable | Volatile | Keep last 10 |
| SITL `OverrideRCIn` subscriber and interface velocity controller's override publisher | Reliable | Volatile | Keep last 10 |
| SITL raw IMU subscriber | Reliable | Volatile | Keep last 10 |
| Interface simulation waypoint controller's `odom_gt` subscriber | Reliable | Volatile | Keep last 10 |

These policies come from the integer depth of 10 passed to the Humble
`rclpy` APIs or the equivalent explicit reliable profile. The SITL source
is [`sitl_node.py` at the pinned revision](https://github.com/PinchyFamily/bluerov_sitl/blob/1b76d9e58ee566d8e30d229441a6e71add26e205/bluerov_sitl/bluerov_sitl/sitl_node.py).
[`Topics.msg` at the pinned smarc2 revision](https://github.com/ignaciotb/smarc2/blob/e69a11042fe493a6a6ff76e9d43db740ca061600/messages/brov_msgs/msg/Topics.msg)
defines the SITL topic names. The interface publishes overrides in
[`bluerov2_vel_rc.py`](../mr_pinchy_interface/mr_pinchy_interface/bluerov2_vel_rc.py)
and reads odometry in
[`bluerov2_wp_ctrl.py`](../mr_pinchy_interface/mr_pinchy_interface/bluerov2_wp_ctrl.py),
with topic overrides supplied by the
[simulation launch](../mr_pinchy_interface/launch/bluerov2_sim_bringup.launch.py).
The Unity-side publisher QoS is unverified.

The SITL IMU subscription requires a reliable publisher. A best-effort
IMU publisher cannot satisfy that requested reliability.

## AGX-side QoS

| AGX endpoint | Reliability | Durability | History |
| --- | --- | --- | --- |
| Thruster PWM subscriber | Reliable | Volatile | Keep last 1 |
| Pose and twist publishers | Reliable | Volatile | Keep last 10 on each |
| Raw IMU publisher | Reliable | Volatile | Keep last 10 |
| Clock publisher | Reliable | Volatile | Keep last 1 |
| Camera image and camera info | Best effort | Volatile | Keep last 5 on each |
| Simulated sonar cloud | Reliable | Volatile | Keep last 5 |

The adapter uses reliable, volatile, keep last 10 for the SITL PWM
subscription and ROS odometry publisher. State and PWM use the listed
AGX-facing policies on both sides.

## Simulation time

The AGX bringup runs SITL, the adapter and the velocity backend on wall
time. The velocity backend expires absent commands after 400 ms even
during a pause. A non-finite Twist clears the current input. The
waypoint controller and RViz use the native `/clock`. SITL's monotonic
attitude deadline still runs during a pause and STABILIZE outputs
neutral PWM after 500 ms without fresh IMU.
The AGX launch defaults to manual mode. Switching to STABILIZE after the
first IMU samples lets the pinned SITL latch the measured heading. At
startup in STABILIZE, it latches its initial zero NED heading before
receiving data, which can cause a turn when the IMU comes online.
The native publisher's `/clock` advances only when AGX steps. A reset
reloads the entire scene and rebuilds native DDS endpoints. When the
adapter observes a clock rewind, it discards pending and last-matched
state. Clock supervision accepts only state within 250 ms behind or
50 ms ahead of the latest clock sample to account for DDS topic
ordering. The standalone waypoint controller discards its goal,
odometry and teleop ownership on a rewind. Publish a new goal for the
reset vehicle.
