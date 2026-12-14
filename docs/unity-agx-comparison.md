# BlueROV2 Heavy in Unity and AGX

Unity uses buoyancy points and switches between air and water damping. AGX
computes buoyancy and drag from the submerged parts of the vehicle. Both
use the BlueROV SITL mixer, with different PWM-to-force models and ROS 2
connections. This comparison covers Unity’s KTH Tank scene at `0998ab2`
with SMARCAssets at `c498ccf`, and the AGX Dynamics 2.50 tank in this repository.
[Unity scene](https://github.com/ignaciotb/SMARCUnity/blob/0998ab21a6da140e7b22fdcb4e0f18f57c091a52/Assets/Scenes/KTHTank.unity) · [AGX scene](../agx_sim/models/Scenes/KTHTank.openplx)

## Dynamics and geometry

| | Unity | AGX |
| --- | --- | --- |
| **Buoyancy** | Six force points apply upward forces using assigned volumes at the four corners and mesh-derived volumes at the two tubes. The force ramps up over the first 3 cm below the queried surface. Water density is 997 kg/m³. | Native hydrodynamics uses the submerged volume and center of buoyancy of the physical shapes in 1,000 kg/m³ freshwater. Full submergence displaces about 11.51 L in the recorded test. |
| **Drag** | If any force point is underwater, the body’s linear and angular damping both switch from 0.05 to 2. The damping acts on overall body motion. | Pressure and viscous drag depend on the wetted shape, its orientation and its motion relative to the water. As the vehicle moves or rotates, the forces on individual surfaces change. |
| **Mass and inertia** | The root articulation body is 12 kg with a manually set diagonal inertia of (1, 1, 1) kg·m². | One rigid body is 11.50 kg with the full modeled ballast. Its center of mass is 11 mm above the body origin. The diagonal inertia of (0.26, 0.23, 0.37) kg·m² comes from the earlier Gazebo model. |
| **Geometry** | Three box colliders cover the vehicle body and wings. The tank uses mesh and box colliders. Vehicle rendering uses separate meshes. | Enclosure cylinders, foam boxes, closed frame panels, thruster ducts and motor cylinders provide contact and water displacement. Frame gaps and duct bores can flood. The rendered vehicle mesh is separate. Tank walls and floor use boxes, with a visual gravel mesh over the flat floor. |

AGX sums pressure and viscous drag over the wetted triangles of the
vehicle's 25 physical shapes. In a still-water test at 0.7 m/s, two boxes
on the same rigid body each produced 15.68 N of drag, both in tandem and
side by side. The forward box provided no wake shielding in that test.
Combining the same triangles into one mesh would preserve this behavior.
[AGX hydrodynamics manual](https://www.algoryx.se/documentation/complete/agx/html/doc/UserManual/source/hydro__and_aerodynamics.html)

The AGX default restores the 200 g ballast used in the published 11.50 kg
Heavy configuration. The earlier 11.30 kg setup rose faster than desired.
At full submergence in the modeled freshwater, the recorded 11.507 L of
displacement gives the new default a nominal positive buoyancy margin
equivalent to about 7 g before tether loads, down from about 207 g.
[AGX vehicle model](../agx_sim/models/Assets/Base.openplx) · [Displacement test](implementation-plan.md#checkpoint-1-vehicle-tank-and-hydrodynamics)

Unity’s tank prefab has HDRP water script interactions disabled. The water
query ignores the projection’s failure flag and uses the returned default
height of y = 0 in that configuration. AGX uses a still water volume and
includes a fixed-length AGX Wire tether with fluid loads and floor contact.
The AGX trim and drag results are simulation measurements. Hardware mass
distribution and hydrodynamic coefficients remain unverified.
[Unity tank prefab](https://github.com/smarc-project/SMARCAssets/blob/c498ccfcd78d79f68a06a40e9661b07da607de1d/Runtime/Prefabs/Environment/KTH%20Tank/KTHTank%20World.prefab) · [Unity force point](https://github.com/smarc-project/SMARCAssets/blob/c498ccfcd78d79f68a06a40e9661b07da607de1d/Runtime/Scripts/Force/ForcePoint.cs) · [Unity vehicle prefab](https://github.com/smarc-project/SMARCAssets/blob/c498ccfcd78d79f68a06a40e9661b07da607de1d/Runtime/Prefabs/BlueROV2_Heavy.prefab) · [AGX vehicle model](../agx_sim/models/Assets/Base.openplx) · [AGX validation](implementation-plan.md#checkpoint-1-vehicle-tank-and-hydrodynamics)

## Sensors

| Sensor | Unity | AGX |
| --- | --- | --- |
| **Forward-looking sonar** | The tank scene disables `3DSonar_Navigation`. When enabled, the prefab casts collider rays at 5 Hz with a 90° × 40° field of view and 3 m range. It publishes world-frame XYZ plus heuristic intensity based on range, incidence angle, material and beam profile. | Native lidar traces the full 90° × 40° field on a 121 × 21 grid per scan. At 5 Hz it publishes valid XYZ points in the sonar frame. Coverage and rate follow the Sonar 3D-15 low-frequency mode. Both implementations approximate returns with straight rays. |
| **IMU** | At 10 Hz, the script differences body-local velocity samples and adds local gravity. Gyro and attitude come from the simulated articulation body. | At 60 Hz, OpenPLX accelerometer and gyro report specific force and angular rate in body axes. A supported, level vehicle reads about +g on body z. SITL receives ideal attitude from the simulated body. |
| **Camera** | The tilting Unity camera publishes 640 × 480 RGB at a configured 30 Hz using a render texture. The vehicle prefab publishes images on `camera/image_raw`. | The fixed bow camera uses a modeled 3 mm lens and 7.2 × 5.4 mm CMOS sensor. It publishes 320 × 240 RGB and matching `CameraInfo` at 10 Hz with the same capture timestamp and optical frame. The current projection uses zero lens distortion. |
| **Depth pressure** | A separate 10 Hz sensor derives pressure from depth below the queried water level. | Ground-truth pose and the fixed water level can be used to derive depth. The scene publishes pose and twist. |

[Unity sensor scripts](https://github.com/smarc-project/SMARCAssets/tree/c498ccfcd78d79f68a06a40e9661b07da607de1d/Runtime/Scripts/VehicleComponents/Sensors) · [Unity sensor publishers](https://github.com/smarc-project/SMARCAssets/tree/c498ccfcd78d79f68a06a40e9661b07da607de1d/Runtime/Scripts/ROS/Publishers/Sensors) · [AGX sensor settings and topics](interface-contract.md#direct-publishing-from-agx)

### Matching the real sensors

- **Sonar.** AGX’s sensor-frame scans support mount and field-of-view tests.
  Add measured range limits, beam response, return strength and dropout to
  model the actual device. Unity can enable the scene sonar, fit its
  existing intensity model to tank recordings and publish points in the
  sonar frame. Acoustic effects such as multipath and backscatter require
  additional modeling in both.
- **IMU.** In AGX, set the measured mount pose and add bias, drift,
  saturation and timing from hardware logs. In Unity, compute acceleration
  by differencing world-frame velocity, subtract gravity, then rotate into
  the IMU frame. Apply the same measured errors and check both models at
  rest, under tilt and during a known-rate turn.
- **Camera.** In AGX, replace the assumed mount and intrinsics with a
  submerged calibration. In Unity, use the measured projection, publish
  matching `CameraInfo`, and tune HDRP underwater lighting against tank
  footage. Both can use those recordings to fit port distortion,
  attenuation and backscatter.

## ROS 2 communication

```mermaid
flowchart LR
    Cmd["Velocity command or waypoint"] --> Control["ROS 2 velocity controller"]
    Control -->|RC override| SITL["BlueROV SITL mixer"]

    SITL -->|RCIn motor PWM| TCP["ROS-TCP-Endpoint"]
    TCP -->|TCP via ROS-TCP-Connector| Unity["Unity"]
    Unity -->|TCP via ROS-TCP-Connector| TCP
    TCP -->|Odometry, TF, sensors, clock| ROS["ROS 2 consumers"]

    SITL -->|RCIn motor PWM| Adapter["AGX adapter in Humble container"]
    Adapter -->|DDS thruster_pwm| AGX["Native AGX on host"]
    AGX -->|DDS pose and twist| Adapter
    Adapter -->|Odometry and body TF| ROS
    AGX -->|DDS sensors and clock| ROS
```

In both setups, the IMU stream also feeds SITL. The AGX adapter preserves
motor order and PWM values and pairs pose and twist by timestamp for
`odom_gt`. The host and Humble container use the same DDS domain.
[Unity launch](../mr_pinchy_interface/launch/bluerov2_sim_bringup.launch.py) · [AGX launch](../mr_pinchy_interface/launch/bluerov2_agx_bringup.launch.py) · [AGX interface contract](interface-contract.md)

## From PWM to thrust

| | Unity | AGX |
| --- | --- | --- |
| **Conversion** | The subscriber maps 1100–1900 µs to −500 to +500 commanded RPM. Each propeller multiplies that value by the tank scene’s gain of 0.01 N/RPM, yielding symmetric endpoints of ±5 N and zero at 1500 µs. | The runtime maps PWM directly to thrust. The 1475–1525 µs deadband produces zero force. Outside it, thrust varies linearly to −40.21 N at 1100 µs and +51.48 N at 1900 µs, using T200 static thrust endpoints at 16 V. |
| **Force on the vehicle** | Each propeller applies force at its articulation link, using the configured axis and direction. | AGX applies each force at its OpenPLX mount on the rigid body. The signed axes account for motor wiring direction, and the offset from the center of mass produces torque. |

Both models apply thrust immediately. At the same PWM, their different
thrust, mass, inertia and water forces produce different motion. The
Unity subscriber also reads index 14 for camera tilt. The pinned SITL
publishes eight motor values, so that lookup is out of bounds after the
propeller commands have been set.
[Unity PWM subscriber](https://github.com/smarc-project/SMARCAssets/blob/c498ccfcd78d79f68a06a40e9661b07da607de1d/Runtime/Scripts/ROS/BlueROV2_Heavy_Mavros/BROV2MavrosRCIn_Sub.cs) · [Unity propeller](https://github.com/smarc-project/SMARCAssets/blob/c498ccfcd78d79f68a06a40e9661b07da607de1d/Runtime/Scripts/VehicleComponents/Actuators/Propeller.cs) · [SITL mixer output](https://github.com/PinchyFamily/bluerov_sitl/blob/1b76d9e58ee566d8e30d229441a6e71add26e205/bluerov_sitl/bluerov_sitl/sitl_node.py) · [AGX propulsion](../agx_sim/ros_runtime.py)
