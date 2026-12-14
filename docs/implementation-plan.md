# BlueROV2 Heavy AGX implementation plan

The Ubuntu 24.04 host runs AGX Dynamics 2.50, SDK-compatible Python managed by
uv, OpenPLX and agxRender. The Ubuntu 22.04 development container runs ROS 2
Humble, the adapter, SITL, controller and RViz. They communicate through
native agxROS2 over DDS. Keep `agx_sim/COLCON_IGNORE`, preserve the dependency
pins and use standalone AGX entry points alongside hardware and Unity.

Use the installed SDK examples and API documentation before implementing
each subsystem. Record the SDK build, concrete examples, binding checks, test
commands and observed results in the [reference map](agx-reference-map.md)
or the checkpoint notes linked here.

## Status and acceptance

| Checkpoint | Status | Evidence required for review |
| --- | --- | --- |
| 0. Native and DDS startup | Passed | AGX 2.50 and Python 3.12 identity, successful OpenPLX load and step, agxRender session with a rendered frame and clean shutdown, and matching payloads across the host and Humble container in both DDS directions. |
| 1. Vehicle and tank | Accepted at `9d1441a` | OpenPLX vehicle, tank and water with sources for geometry, mass, inertia and placement. Verify component displacement and centers of mass and buoyancy. Show partial submergence, stable float equilibrium and native opposing drag relative to a dry control trial. Check tank contact, verify host/container DDS in pytest and inspect the scene in agxRender. |
| 2. Propulsion and state | Accepted | Verify all eight authored mount transforms and single-motor force and torque signs. Trace distinguishable motor-ordered PWM from SITL without remixing. Validate manual control and closed-loop/RViz motion, including reliable IMU attitude and odometry timestamp/covariance handling. |
| 3. Sensors | Accepted | Validate authored camera, IMU and lidar in the loaded model. Check image target projection and matching Image/CameraInfo, stationary and known-rate IMU readings, and lidar returns from a target at known position. Verify ROS types, frames, rates, units, QoS and capture stamps at consumers. |
| 4. Tether | Accepted | Verify native Wire attachments, length, slack, configured radius/material, contact and submerged loads. A tension trial must alter the vehicle response relative to the slack or detached control. |
| 5. Combined run | `ready_for_review` | Run the standalone controller and RViz waypoint/hold scenario with sensors and tether. Record trajectory and hold error with explicit tolerances. Exercise invalid commands, timeout, pause/resume, reset and restart through the SITL wall-time path. |

Checkpoint 0 is internal. For each of 1–5, record runnable commands,
expected observations, results and limitations. Mark it `ready_for_review`
and stop until the user explicitly accepts that checkpoint. Record the
decision before starting the next one.

Use pytest for automated checks in this and later checkpoints. Run native
physics tests on the AGX host. Run the opt-in DDS integration test with
the local Humble Docker image and retain the standalone DDS probe and
interactive viewer for diagnosis and review.

## Implementation requirements

- Author the body, tank, water and component configuration in OpenPLX.
  Keep the existing visual assets distinct from contact and hydrodynamic
  shapes. Use nonoverlapping physical volumes for sealed components and
  flooded solids. Treat flooded voids as water-filled. Compute buoyancy and
  drag with the native AGX controller and record any dimensional or mass
  assumptions and their consequences.
- Resolve eight authored motor mounts in Python. Use signed, documented
  PWM-to-thrust conversion at each mount. SITL `mavros/rc/in` index i
  represents motor i+1. Cover bad length/range, neutral PWM and lost input.
- Define camera, IMU and lidar in OpenPLX. Publish native measurements.
  Establish the IMU attitude needed by SITL in checkpoint 2, with explicit
  source, frame, gravity and noise assumptions.
- Model the tether as native AGX Wire coupled to the vehicle at the authored
  hardpoint. Exercise slack, contact, native water interaction and tension.
- Verify the [draft interface](interface-contract.md) against the pinned
  consumers and the native Python binding. Define TF ownership, frames,
  units, rates, simulation timestamps and clock behavior. Match pose/twist
  by timestamp and preserve both covariance arrays in odometry. Address
  SITL monotonic wall-time freshness when simulation pauses or resets.

## Checkpoint 0. Native startup and DDS

The host loaded AGX 2.50.0.0 build `bf354c7974` and OpenPLX 0.35.5 with
uv-managed system CPython 3.12.3. The simulation loaded the repository
OpenPLX bundle, advanced 0.033 s in two headless steps, and opened and
exited an agxRender desktop session. The renderer reported unavailable
SDL audio during startup and still rendered and exited successfully.

The [DDS probe](../agx_sim/README.md#host-and-container-dds-check) ran
against the local `pinchy-ros:humble-dev` image over host networking and
IPC, using domain 36 and `rmw_fastrtps_cpp`. Native AGX received eight
ordered uint16s (1501–1508) with reliable, volatile keep-last 1.
Humble received the native pose with stamp (12, 340000000), frame `map`,
position x = 2.5 m, quaternion w = 1.0 and first covariance term 0.125
with reliable, volatile keep-last 10. The probe verifies the types,
profiles and two traffic directions used in the test. The complete
simulation's other endpoints and lifecycle still need their own checks.

## Checkpoint 1. Vehicle, tank and hydrodynamics

Run the [native launcher and verifier](../agx_sim/README.md) from the
repository root. The [OpenPLX scene](../agx_sim/models/Scenes/KTHTank.openplx)
authors all dimensions, transforms, fresh water density and physical
geometry. Python registers the mapped water volume with the native
controller and sets renderer blending from authored material alpha.

### Sources and modeling decisions

- The [ROS description](../mr_pinchy_interface/urdf/bluerov2_heavy.urdf.xacro)
  supplies the visual placement of the repository BlueROV2 Heavy OBJ
  at scale 0.025 and +90° roll. Body axes are forward, left, up.
  The origins and dimensions of the physical geometry are in those axes.
- The [tank mesh](../mr_pinchy_interface/urdf/watertank_description/mesh/watertank.dae)
  and [tank Xacro](../mr_pinchy_interface/urdf/watertank_description/urdf/watertank.urdf.xacro)
  provide the outer dimensions of 9 × 5 × 3 m, center x = 4.5 m and
  0.10 m wall thickness. The floor is modeled 0.10 m thick. The profile
  assumes a 2.55 m fresh water depth above the floor, up to z = 2.65 m.
  The tank frame alignment with the controller and RViz will be verified
  during integration.
- The sealed volumes use an electronics cylinder (113 mm diameter,
  336 mm axial extent) and a battery cylinder (90 mm diameter, 235 mm
  axial extent) fitted to the enclosure bounds in the CAD. The radii
  and lengths approximate the outer endcap profiles. Four outer and
  two Heavy center foam blocks use CAD-fitted, volume-equivalent boxes.
  Their fairings and nearby components omit fine surface detail.
- The flooded frame uses nine closed CAD panels from visual material
  `53_53_53_001`. The extracted solids use the same metre conversion
  as the ROS visuals, vertices welded in 10 μm coordinate bins and
  sub-millimetre seam clearances. The frame voids and thruster bores
  remain flooded. Each thruster uses a closed 24-sided annular duct
  and a separate central motor cylinder. The outer duct radius is
  46 mm, the bore radius is 38 mm and the duct length is 48 mm. The
  SDF and CAD provide the thruster locations and unsigned axes. These
  physical envelopes precede the commanded motor mounts and direction
  checks in checkpoint 2.
- Simulated mass is 11.30 kg, using the published 11.5 kg ballasted
  Heavy vehicle and removing one 200 g centerline ballast weight for a
  freshwater trim. The prior [Gazebo SDF](../mr_pinchy_interface/urdf/bluerov2_heavy/model.sdf)
  uses 13.0 kg and a 13.14 L buoyancy box. The baseline CoM and
  diagonal inertia (0.26, 0.23, 0.37 kg·m²) come from that model.
  Assuming the removed weight sits at body z = −0.10 m gives a
  modeled CoM at z = +0.01296 m. The inertia remains a prior estimate.
  The actual Pinchy payload, ballast and inertia require measurement.
  [Blue Robotics Heavy specifications](https://bluerobotics.com/store/rov/bluerov2-accessories/brov2-heavy-kit/)
- Vehicle visual mesh geometry has collisions disabled. The enclosures,
  foam, CAD frame panels and duct/motor solids provide the native contact
  and hydrodynamics. The water registration disables solid water contact
  while preserving fluid interaction. No added-mass, drag or flow
  coefficients have been fitted to tank tests.

### Validation results

The locked uv environment uses pytest 9.2.0 on host Python 3.12.3.
Run the following from the repository root.

```bash
uv sync --project agx_sim --no-cache --locked --python /usr/bin/python3.12
agx_sim/run.sh -m pytest -ra -s
agx_sim/run.sh -m pytest --dds -ra -s
```

The default run passed five native tests and skipped the opt-in DDS test.
The run with `--dds` passed all six tests in 19.31 s. It exercised the
standalone probe in two subprocesses, one on the AGX host and one in the
temporary Humble container, and checked both payloads and exit statuses.
The native cases reproduced the measured physics results below.

| Check | Observed |
| --- | --- |
| Native components and displacement | 25 physical geometries plus separate visual meshes. The detached-shape overlap check detected the identical-box control and found no pair penetrations above 0.05 mm in the vehicle. Closed frame shells have disjoint bounding boxes. Fully submerged displacement was 11.507 L, agreeing with the shape volume sum. |
| Centers and static buoyancy | CoM (0, 0, 12.96) mm and CoB (−0.28, +0.49, +43.81) mm in body coordinates level. Weight 110.815 N and full buoyancy 112.845 N. |
| Surface equilibrium | After 30 simulated seconds from a submerged 12° roll start, body z = 2.536 m, speed = 0.0012 m/s and tilt = 0.77°. Native submerged volume was 11.288 L and buoyancy 110.695 N. |
| Native drag | At +0.7 m/s surge, pressure drag was −34.646 N and viscous drag was −26.635 N. After 0.5 s, the wet trial measured 0.140 m/s and the dry control measured 0.700 m/s. |
| Tank contact and renderer | The dry drop settled on the floor at body z = 0.212 m. The capture command rendered four frames and exited successfully. PNG inspection showed the actual vehicle mesh through the translucent tank and water surface. |

Checkpoint 1 uses still freshwater with the native geometry-based force
model and estimated vehicle trim. Its drag results establish force direction
and response in this model. Hardware drag and equilibrium remain unmeasured.
The user accepted checkpoint 1 after committing it and asked to continue.

## Checkpoint 2. Propulsion, state and control

The [AGX bringup commands](../agx_sim/README.md#drive-with-sitl-and-rviz)
start native agxRender and the standalone Humble stack on the same DDS
domain. They include the native and Humble pytest commands, expected RViz
behavior and the mode switch after the IMU starts. The
[interface contract](interface-contract.md) records the topics, QoS,
frames, calibration and freshness behavior.

The OpenPLX mount locations come from the SDF. Positive electrical
force axes account for the pinned SITL wiring configuration. At runtime,
the adapter and native application preserve the mixer output's ordering.

| Motor | Mount (m, body FLU) | Positive PWM force axis (body FLU) |
| --- | --- | --- |
| 1 | (0.140, −0.092, 0) | (+x, +y) at 45° |
| 2 | (0.140, +0.092, 0) | (+x, −y) at 45° |
| 3 | (−0.140, −0.092, 0) | (+x, −y) at 45° |
| 4 | (−0.140, +0.092, 0) | (+x, +y) at 45° |
| 5 | (+0.118, −0.215, +0.064) | +z |
| 6 | (+0.118, +0.215, +0.064) | −z |
| 7 | (−0.118, −0.215, +0.064) | −z |
| 8 | (−0.118, +0.215, +0.064) | +z |

The calibration uses a static interpolation between the T200 deadband
and 16 V bollard endpoints. Thrust response time, propeller reaction
torque, voltage sag and inflow are outside this model. The IMU is
body-aligned at the origin with ideal simulated attitude and no added
measurement noise. Model calibration to the physical vehicle and
pause/reset/restart verification remain open.

Run the host tests from the checkout.

```bash
agx_sim/run.sh -m pytest --dds -ra -s
```

In the sourced Humble container, with the live AGX standalone bringup
running with `waypoint:=true rviz:=true`, run:

```bash
python3 -m pytest -q -s /ws/src/mr_pinchy_interface/agx_sim/humble_tests/test_checkpoint2.py
```

The native suite exercises both PWM polarities at every mount, PWM
deadband and failsafe behavior, and measured IMU specific force at 30°
roll and gyro response at 0.3 rad/s. The Humble suite verifies manual
movement and ordered PWM across SITL, the adapter and the native body.
It then lets the body settle and publishes a reverse waypoint in
STABILIZE, with a 0.15 m position-error threshold. The separate adapter
case checks timestamp matching, both covariance arrays, channel order
and neutral handling for stale or malformed input.

The full host suite passed all nine tests in 17.83 s with the DDS
integration case enabled. The two Humble tests passed in 8.38 s with live native agxRender and
Humble RViz on domain 38. Both ROS packages built in the container.
The same PWM tuple `(1620, 1580, 1580, 1620, 1500, 1500, 1500, 1500)`
appeared at SITL, the adapter and the native subscriber. The manual
command moved the vehicle 0.839 m along its initial forward axis.
After releasing manual control and settling below 0.05 m/s horizontal
speed, the STABILIZE loop brought the vehicle within 0.148 m of a
reverse waypoint 0.5 m away. Pytest published the RViz tool's goal
message while RViz initialized the waypoint plugin and the test
resolved `tank_base → BlueROV2_Heavy/base_link`. The test container
used the host UID for DDS and reported an RViz config directory warning
under its temporary user environment. The existing URDFs also emitted
the KDL root-link inertia warning.

The initial STABILIZE trial turned toward zero NED heading because the
pinned controller entered the mode before the first IMU. The standalone
AGX launch now starts in manual and the test switches to STABILIZE after
live attitude is available. The pinned controller and other bringup
launches retain their existing defaults.

The user explicitly accepted checkpoint 2 (`9d6ebe2`) on 2026-12-13.

## Checkpoint 3. Camera, IMU and lidar

The [OpenPLX scene](../agx_sim/models/Scenes/KTHTank.openplx) defines both optical
sensors and retains the body-aligned IMU needed by SITL. The camera uses
an approximate front electronics tube mount. The centerline lidar
mount and sweep represent a simulated payload. Mounts and intrinsics
remain assumptions pending physical measurements. The water-volume
geometry participates in native hydrodynamics and is excluded from
lidar ray intersections. The sensors have no calibrated noise, and the
optical outputs omit underwater refraction, turbidity and absorption.
The lidar requires a supported GPU for returns. The camera requires
agxRender, including when rendering off-screen.

Use the [standalone launch and test commands](../agx_sim/README.md#camera-imu-and-lidar)
to see the RGB bow view, lidar returns from the tank and the reliable IMU
on the ROS graph. The [interface contract](interface-contract.md#direct-publishing-from-agx)
records types, frame ownership, rates, units, QoS and capture stamps.

```bash
agx_sim/run.sh -m pytest --dds --render-sensors -ra -s
```

The full native suite passed all 11 tests in 22.50 s with the renderer,
the RTX 3060 Laptop GPU and the Humble DDS container. Its unrendered
variant passed nine tests and skipped the two opt-in cases. The native
camera test observed the RGB target at pixel (130, 101), versus a
calibrated pinhole projection of (131.5, 102.4). The captured image at
0.733 s became readable at 0.933 s. The lidar measured the target face
1.625 m forward of the sensor and produced 110 hits on it in one
simulated second. The IMU tests retained the measured specific force
under a 30° roll and the 0.3 rad/s measured turn rate.

With the standard Rocker shell on domain 41, both ROS packages built and
the AGX bringup ran with `waypoint:=true rviz:=true`. In a second sourced
Humble shell, run:

```bash
python3 -m pytest -q -s /ws/src/mr_pinchy_interface/agx_sim/humble_tests/test_checkpoint3.py
```

The sensor test matched eight Image/CameraInfo pairs, 46 lidar batches
and 46 IMU samples. The median simulation periods were 0.100 s for
camera and 0.0167 s for lidar and IMU. It verified DDS QoS, image
calibration, the PointCloud2 layout, /clock alignment and TF at the
camera capture timestamp. The sensor check and both checkpoint 2
regressions passed together in 7.39 s. RViz initialized the waypoint
plugin. The same ordered motor PWM reached AGX, manual surge moved
0.916 m, and the closed loop reached 0.147 m position error.

On SIGINT, the existing SITL and two interface controllers exited with
an already-shutdown ROS context error. The native agxRender process
required SIGTERM after Ctrl+C. Shutdown behavior remains part of the
checkpoint 5 lifecycle work.

### Review update. Sonar-compatible cloud

The review replaced the single-plane lidar output with an idealized
3D sonar cloud. Native lidar traces the full 90° × 40° field of view
per capture. AGX publishes the resulting packed XYZ metres at 5 Hz on
`/BlueROV2_Heavy/sonar/point_cloud`, using the existing simulated sonar
topic and the hardware sonar filter's XYZ record layout. Elevation
coverage and output rate follow the low-frequency Sonar 3D-15 mode.
Sampling density, straight-line returns and sensor pose remain
approximate. The scene uses the existing forward-facing simulation mount.
[Sonar 3D-15 specifications](https://docs.waterlinked.com/sonar-3d/sonar-3d-15-mechanical/)

The updated native test measured the target face at 1.625 m and verified
−20° to +20° coverage in one cloud. On domain 47 the isolated Humble
sensor check passed in 5.51 s with 25 clouds, 49 matched camera pairs
and 291 IMU samples. It verified the packed 12-byte XYZ point layout,
both positive and negative elevations in a single cloud, reliable QoS,
the existing sonar frame name, and a median cloud period of 0.200 s.
The full host suite passed all 11 tests in 22.93 s with both opt-in
checks enabled.
Use Reliable and FlatColor or AxisColor for the RViz PointCloud2 display.

The user explicitly accepted checkpoint 3 (`fcbb1ad`) on 2026-12-14.

## Checkpoint 4. Native Wire tether

The OpenPLX route attaches the wire to the tank at (0.24, 0, 3.12) m in
tank coordinates and to the upper aft hardpoint at (−0.12, 0, 0.17) m
in body FLU. The tank endpoint represents the position of a fixed
fairlead. Two free route nodes give an initial rest length
of 6.292 m and 1.937 m beyond the straight-line endpoint distance. The
route has a fixed payout with no winch. Both mounts and the starting
payout are simulation assumptions.

The native wire has a 3.8 mm radius, a target density of 12 wire elements
per metre, an effective material density of 1050 kg/m³, and a total mass
of 0.300 kg. The effective stretch modulus is 200 MPa and the bend modulus
is 30 MPa. Native stretch/bend attenuation is 3 and 6. The water pressure
drag coefficient is 1.2, and the same native hydrodynamics controller
used by the vehicle handles the wire. The floor uses AGX dynamic wire
contacts. Other solid geometry uses the SDK's default wire contacts.
Material, contact and fluid coefficients await calibration against a
physical tether.

```bash
agx_sim/run.sh simulate.py
agx_sim/run.sh -m pytest -q -s tests/test_tether.py
agx_sim/run.sh -m pytest --dds --render-sensors -ra -s
```

In agxRender, the yellow wire curves from the near wall to the ROV and
moves with it. An off-screen 60-step capture confirmed both ends and the
submerged cable. The unrendered suite passed 14 cases with the two
opt-in checks skipped. The full suite passed all 16 cases in 44.50 s
with the AGX ray-tracing GPU and Humble DDS container. The checkpoint 1 equilibrium, drag and dry
contact regressions run with the wire detached to isolate the vehicle.

| Native test | Observation |
| --- | --- |
| Water participation | Initial buoyancy was +2.549 N vertically and dropped to 0 N when the wire–water pair was disabled. The loaded run measured up to 2.43 N of opposing pressure drag at the sampled times. |
| Load transfer | With the same 35 N surge force for 6 s, the vehicle moved 2.165 m with the tether and 3.187 m in the detached control. Raw vehicle-end tension rose from below 0.5 N at startup to 36.04 N. |
| Floor contact | During a kinematic descent, the wire's lowest point stayed at 0.103 m on the 0.100 m-high floor and the observed normal load peaked at 0.015 N. With only the wire–floor pair disabled, the route crossed the floor to 0.025 m and the force stayed zero. The vehicle itself stayed above the floor. |

The user accepted checkpoint 4 (`8225b7d`) and asked to continue.

## Checkpoint 5. Combined run and lifecycle

The [combined pytest commands](../agx_sim/README.md#combined-waypoint-hold-and-lifecycle-checks)
use the native AGX viewer, the built Humble overlay in Rocker and a
separate DDS domain. The test drives the same goal topic as the RViz
waypoint plugin. It checks a 1.45 m forward and 0.12 m lateral waypoint
with the tether attached. Arrival must be within 0.15 m. The following
four simulated seconds must stay within 0.25 m, with camera, sonar and
IMU publishing throughout.

The AGX adapter gates motor commands while `/clock` is stalled and
during a 600 ms wall-time recovery window. The velocity backend keeps
its 400 ms wall-time command timeout. The waypoint controller uses
simulation time and clears the active goal and TF history when the
clock rewinds. The application registers the tank as scene 1 and
agxViewer owns stepping. Pytest uses the same keys as an interactive
operator. **E** pauses or resumes, **R** advances one step, **1** reloads
the scene and DDS endpoints in the same PID, and **Escape** closes the
viewer. Relaunching starts a different native PID while ROS and RViz
stay running.

The recorded trajectory below is in `map` for the goal
(5.891, 0.145, 2.546) m.

| Simulated seconds | Position (m) | Position error (m) |
| --- | --- | --- |
| 0.00 | (4.441, 0.025, 2.546) | 1.455 |
| 1.00 | (4.622, 0.184, 2.517) | 1.270 |
| 2.00 | (5.003, 0.189, 2.487) | 0.891 |
| 3.00 | (5.376, 0.053, 2.529) | 0.523 |
| 4.00 | (5.752, 0.254, 2.540) | 0.176 |
| 4.08 | (5.792, 0.251, 2.540) | 0.145 |

The maximum error over the four-second hold was 0.145 m. The test
verified camera, camera calibration, sonar and IMU activity during the
waypoint and hold. It resolved tank-to-sonar TF in both the original run
and at a live sonar timestamp after each rewind.

| Lifecycle trial | Observed behavior |
| --- | --- |
| Malformed and stale commands | A stale Twist and a Twist containing NaN both returned the motor stream to neutral. The separate adapter case paired pose/twist with both covariance arrays and verified neutral for old and future stamps, a short PWM array and out-of-range PWM. The native suite also exercises command expiry without incoming DDS messages. |
| Pause, step and resume | **E** froze `/clock`. SITL continued publishing on wall time and neutralized on IMU expiry even while a forward override was live. **R** advanced `/clock` by exactly one 1/60 s step. The override went neutral when Twist updates stopped, and the adapter kept propulsion neutral during resumption. |
| Reset and process restart | Both operations rewound `/clock`, restored odometry, camera, sonar, IMU and TF, and held neutral throughout the monitored recovery window with a live waypoint before each interruption. A fresh manual command moved the reloaded vehicle and then timed out to neutral. |
| Shutdown | The native process ended cleanly on request. The Humble launch log reported clean exits for the adapter, pinned SITL node, velocity and waypoint controllers, TF publishers and RViz. The pinned checkout remains unchanged. |

Both Humble pytest cases passed in 49.61 s on domain 49 in the Rocker
container, with RViz's waypoint plugin connected. The full host suite
passed all 17 tests in 98.47 s, including the combined scenario,
host/container DDS probe and GPU sensor cases. The separate desktop
agxRender launch captured the tethered tank and exited at its four-step
limit. SDK version was AGX 2.50.0.0 build `bf354c7974` with OpenPLX 0.35.5.
The installed vehicle remains a model with estimated mass placement,
hydrodynamic coefficients, sensor mounts and tether properties. Sensor
rates and waypoint errors here are simulation results.

The three workspace source repositories remain clean at the manifest
pins, the Unity submodules remain uninitialized, and `agx_sim` remains
excluded from colcon.

Checkpoint 5 awaits explicit acceptance before the overall goal closes.
