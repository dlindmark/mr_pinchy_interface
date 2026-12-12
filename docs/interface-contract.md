# BlueROV2 Heavy AGX interface contract

**Draft for the intended implementation.** The stage-1 adapter only
declares parameters and logs startup. The mappings below are future work.

## Thruster commands

| Interface | Topic | ROS type |
| --- | --- | --- |
| Existing SITL output and adapter input | `/BlueROV2_Heavy/mavros/rc/in` | `mavros_msgs/msg/RCIn` |
| Proposed adapter output and AGX input | `/agx/BlueROV2_Heavy/thruster_pwm` | `std_msgs/msg/UInt16MultiArray` |

The existing SITL node runs the controller and thruster mixer. Its `RCIn`
output stores per-motor PWM commands in motor order. The adapter will copy
exactly eight channels into `data` as-is. Index `i` corresponds to motor
`i+1`. Values remain pulse widths in microseconds. The adapter performs
no reordering, normalization, gains, mixing or force conversion.
The existing `/BlueROV2_Heavy/mavros/rc/override` carries pilot/control
inputs into the mixer. Consume the mixer output on `/mavros/rc/in` under
the vehicle namespace.

`UInt16MultiArray` is a pragmatic compatibility transport. It has no
timestamp header and carries neither the `RCIn` header nor RSSI. Specify
freshness handling, malformed channel counts and command timeout behavior
before connecting the functional simulator. The future AGX application owns
PWM-to-thrust conversion and motor response.

## Vehicle state

| Interface | Topic | ROS type |
| --- | --- | --- |
| Proposed AGX output and adapter input | `/agx/BlueROV2_Heavy/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` |
| Proposed AGX output and adapter input | `/agx/BlueROV2_Heavy/twist` | `geometry_msgs/msg/TwistWithCovarianceStamped` |
| Existing ROS topic and future adapter output | `/BlueROV2_Heavy/odom_gt` | `nav_msgs/msg/Odometry` |

Pair pose and twist using identical simulation timestamps. Emit odometry
only for matched samples and preserve their shared timestamp and both
covariance arrays. Pose is expressed in its `header.frame_id` parent
frame, which becomes `Odometry.header.frame_id`. Twist is expressed in
its `header.frame_id` body frame, which becomes
`Odometry.child_frame_id`.

The existing simulation body frame is `BlueROV2_Heavy/base_link`.
Use frame IDs without a leading slash. The ROS body convention is x
forward, y left and z up. Verify the AGX tank/world alignment before
sending real state. Transform the underlying state coordinates explicitly
when changing their reference frame, since a frame name carries only the
identity of that frame.

Dynamic TF publishing is disabled in the scaffold. Assign TF ownership
explicitly before enabling it, including which process publishes the
vehicle's parent-to-body transform.

## Direct publishing from AGX

Publish these directly from the future AGX application where the installed
AGX ROS interface supports the types. These streams can bypass the adapter.

| Topic | ROS type |
| --- | --- |
| Existing `/BlueROV2_Heavy/mavros/imu/data_raw` | `sensor_msgs/msg/Imu` |
| Standard `/clock` | `rosgraph_msgs/msg/Clock` |
| Future camera topics, names pending | `sensor_msgs/msg/Image` and `sensor_msgs/msg/CameraInfo` |

Verify each selected type and the QoS controls against the installed
AGX Dynamics 2.50 API when implementing the native application.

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

## Proposed AGX-side QoS

All rows are pending a native agxROS2 to container Fast DDS
interoperability test.

| AGX endpoint | Proposed reliability | Proposed durability | Proposed history |
| --- | --- | --- | --- |
| Thruster PWM subscriber | Reliable | Volatile | Keep last 1 |
| Pose and twist publishers | Reliable | Volatile | Keep last 10 on each |
| Raw IMU publisher | Reliable | Volatile | Keep last 10 |
| Clock publisher | Reliable | Volatile | Keep last 1 |
| Future camera publishers | Best effort | Volatile | Keep last 5 |

The proposed adapter-side QoS uses reliable, volatile, keep last 10 for
the SITL PWM subscription and ROS odometry publisher. Use the proposed
AGX-facing profiles on both sides of the PWM, pose and twist topics.
Verify compatible clock and camera consumers and decide how long the
adapter can retain unmatched state samples.

## Simulation time

SITL calls `time.monotonic()` for controller elapsed time, RC override
timing and attitude freshness. Setting `use_sim_time` alone does not
switch those paths to simulation time. Pause, reset, clock jumps and
controller freshness behavior need explicit integration work. The
standalone scaffold starts with `use_sim_time=false`.
