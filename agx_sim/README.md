# Native AGX simulator

Run this application on the Ubuntu 24.04 host with AGX Dynamics 2.50 and
system CPython 3.12. Set `PINCHY_AGX_ROOT` if the installation is outside
`/opt/Algoryx/AGX-2.50.0.0`. The launcher sources the SDK and runs the
selected script through uv. ROS 2 Humble runs in the separate development
container, and `COLCON_IGNORE` keeps this directory out of its build.

From the repository root, create the environment once and open the tank.

```bash
uv sync --project agx_sim --no-cache --locked --python /usr/bin/python3.12
agx_sim/run.sh simulate.py
```

agxRender opens underwater, looking across the gravel floor toward the
workspace windows. Press **V** to cycle through the underwater, above-rim,
workspace, and exterior views. The exterior view frames the glass roof
under the daylight sky. Press **L** without Shift to toggle the four rover
lamps, including while paused. Start with the lamps on by passing
`--rover-lights` to `simulate.py`. Reloading the tank restores the initial
view and lamp setting.

From its submerged start the BlueROV2 Heavy rises slowly, rights itself
and floats almost entirely submerged. The freshwater trim uses one
200 g ballast weight removed. A thin yellow tether runs from the near end
of the tank to a red connector on the aft face of the vehicle.

Run the headless pytest suite and an optional short render from the same
directory.

```bash
agx_sim/run.sh simulate.py --steps 2
agx_sim/run.sh -m pytest -ra -s
agx_sim/run.sh simulate.py --headless 1 --stopAfterStep 4 --captureImage 1 \
  --captureFiletype png --captureDirectory /tmp/pinchy-basin-lamps-off
agx_sim/run.sh simulate.py --headless 1 --stopAfterStep 4 --captureImage 1 \
  --captureFiletype png --captureDirectory /tmp/pinchy-basin-lamps-on --rover-lights
```

The hydrodynamics tests print displacement, centers of mass and buoyancy,
surface equilibrium, wet and dry surge decay, and floor contact. Pytest
skips the DDS test by default. The capture commands write numbered PNGs
from the underwater preset. For other views, cycle with **V** in the
viewer and use **F12** to start or stop image capture. A cold graphics
driver shader cache can delay the first render. The gravel material uses
the SDK's `data/resources/gravel_ground_01_1k.zip` and agxRender's texture
cache. Set `AGXRENDER_CACHE_DIR` to a writable directory if needed. The
gravel bed is a textured heightfield mesh over the flat collision floor.
Regenerate it with
`python3 agx_sim/models/generate_gravel_bed.py`.

## Drive with SITL and RViz

On the host from the checkout, start agxRender with the native ROS
endpoints. Use the same DDS domain in the host and container shells.

```bash
export ROS_DOMAIN_ID=38
agx_sim/run.sh simulate.py --ros
```

In the Humble container, source the workspace and start the standalone
ROS stack. If the packages have already been built, rebuild
`bluerov_agx_adapter` and `mr_pinchy_interface` to install this launch.

```bash
export ROS_DOMAIN_ID=38
source /opt/ros/humble/setup.bash
cd /ws
colcon build --symlink-install --packages-select bluerov_agx_adapter mr_pinchy_interface
source install/setup.bash
ros2 launch mr_pinchy_interface bluerov2_agx_bringup.launch.py waypoint:=true rviz:=true
```

RViz should show the vehicle in the tank. The waypoint tool publishes
to `/bluerov/goal_pose`. Place a nearby goal in `map` at the vehicle's
current z to test horizontal motion. The AGX bringup defaults to SITL
manual mode so STABILIZE can latch a measured heading. Once the IMU is
publishing, switch modes in another sourced Humble shell.

```bash
ros2 param set /bluerov_sitl flight_mode stabilize
```

For manual driving, start the bringup with `waypoint:=false` and publish
stamped twists to `/BlueROV2_Heavy/mr_pinchy/cmd_vel`.

The automated checkpoint 2 run requires AGX and the live bringup with
`waypoint:=true` in the same domain. It switches SITL modes, drives a
short manual path, and publishes a waypoint. Run in a second sourced
Humble shell while the vehicle is available for that scenario.

```bash
export ROS_DOMAIN_ID=38
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
python3 -m pytest -q -s /ws/src/mr_pinchy_interface/agx_sim/humble_tests/test_checkpoint2.py
```

Use `agx_sim/run.sh simulate.py --ros --steps 4200` for a corresponding
host trial without a viewer. This physics-only mode has no camera frames.
The [interface contract](../docs/interface-contract.md) records motor
calibration, frames, QoS and timeout behavior.

## Camera, IMU and lidar

Start the host and Humble bringup as above. Use the full agxRender app for
camera output and an AGX ray-tracing-capable GPU for lidar. A display-free
agxRender session with a graphics context is available via
`agx_sim/run.sh simulate.py --ros --headless 1`.

In the sourced Humble shell, the following verifies the sensor streams and
their TF frames from the live ROS graph.

```bash
python3 -m pytest -q -s /ws/src/mr_pinchy_interface/agx_sim/humble_tests/test_checkpoint3.py
```

In RViz, add an Image display on `/BlueROV2_Heavy/camera/image_raw`.
Expand **Topic** and set **Reliability Policy** to **Best Effort**.
For PointCloud2, use `/BlueROV2_Heavy/sonar/point_cloud`, set **Reliability
Policy** to **Reliable**, and choose **FlatColor** or **AxisColor**. Each
cloud contains the full sensor field of view, so **Decay Time** can stay
at 0. Expect an RGB view from the bow and a band of points on the tank
interior above and below the sensor's forward axis.
The existing IMU stream supplies body-aligned specific force and gyro
data, plus native attitude for SITL.

On the host, run the graphics and lidar pytest case with access to the
display and GPU. The test renders a colored target, checks its image
position, and verifies the range and elevation coverage of the sonar
cloud using native lidar.

```bash
agx_sim/run.sh -m pytest --render-sensors -ra -s
```

## Host and container DDS check

To run the full suite, including DDS, use the built
`pinchy-ros:humble-dev` image and run on the host from the repository root.

```bash
agx_sim/run.sh -m pytest --dds -ra -s
```

The test starts the native process and a temporary Humble container,
checks both payloads and exit statuses, and uses domain 36 by default.
Set `PINCHY_DDS_TEST_DOMAIN` to an unoccupied DDS domain if needed.
Set `PINCHY_ROS_IMAGE` if the development image uses a different tag.
The container uses host networking and IPC. Only the container process
imports `rclpy`.

To troubleshoot with the standalone probe, begin the host and Humble
commands within 25 seconds of each other and use the same domain for both.
In one host terminal from the repository root, run:

```bash
ROS_DOMAIN_ID=36 agx_sim/run.sh dds_smoke.py native
```

In a second host terminal from the same directory, use the built
`pinchy-ros:humble-dev` image. The temporary container uses the same host
network and IPC setup as the project's Rocker shell.

```bash
docker run --rm --network host --ipc host --user "$(id -u):$(id -g)" \
  --env ROS_LOG_DIR=/tmp/pinchy-dds-ros --env ROS_DOMAIN_ID=36 \
  --env RMW_IMPLEMENTATION=rmw_fastrtps_cpp --volume "$PWD:/repo:ro" \
  pinchy-ros:humble-dev /bin/bash -c \
  'source /opt/ros/humble/setup.bash && python3 /repo/agx_sim/dds_smoke.py humble'
```

Expect native AGX to print PWM values 1501 through 1508 in order, and
Humble to print the pose fields
`(12, 340000000, 'map', 2.5, 1.0, 0.125)`. The pose and its covariance
serve as payload sentinels. Both processes should exit successfully.

See the [checkpoint notes](../docs/implementation-plan.md) for model
sources and measured results, the [AGX reference map](../docs/agx-reference-map.md)
for installed examples, and the [interface contract](../docs/interface-contract.md)
for the simulation topics.

## Tether checks

The tank scene includes a 6.29 m fixed-length native AGX Wire. It starts
with about 1.97 m of length beyond the straight-line endpoint distance.
The vehicle can move freely within that slack before pulling the wire taut.
The route, material and attachments are defined in OpenPLX.

```bash
agx_sim/run.sh -m pytest -q -s tests/test_tether.py
```

The tests report the endpoint spacing, buoyancy, drag, endpoint tension,
connected and detached surge, and wire contact with the tank floor.

## Combined waypoint, hold and lifecycle checks

Open the Humble container with `./tools/ros_shell.sh` and rebuild the
adapter and interface as shown above. Leave the Rocker shell running.
From the host checkout run:

```bash
agx_sim/run.sh -m pytest --combined --dds --render-sensors -ra -s
```

The combined case opens the AGX viewer with the tether, starts the
standalone ROS bringup and RViz in Rocker, and runs an automated waypoint
through the same goal topic used by the RViz tool. It records the
trajectory and checks a four-second hold while the three sensors stream.
Then pytest uses the viewer's keyboard shortcuts to verify pause,
single-step, reload, and restart. The test needs an X11 or XWayland
desktop with XTEST and `xprop` and briefly focuses the viewer to send
its keys.
It uses DDS domain 49 by default. Use `PINCHY_COMBINED_TEST_DOMAIN` for
another free domain, and `PINCHY_ROS_CONTAINER` if Rocker uses another name.

For Codex approval rules, this prefix covers the combined pytest command
with optional trailing flags. It allows running the checkout's test code
with host graphics and Docker access.

```python
prefix_rule(pattern=["agx_sim/run.sh", "-m", "pytest", "--combined"], decision="allow")
```

In agxViewer, press **E** to pause or resume, **R** to advance a physics
step, **1** to reload the tank, or **Escape** to close the viewer. Reload
rebuilds the native DDS endpoints and returns simulation time to zero.
The ROS bringup can stay open. After the new odometry and IMU appear,
publish a fresh goal or manual command.
