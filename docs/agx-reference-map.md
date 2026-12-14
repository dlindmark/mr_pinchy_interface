# AGX reference map

Verified on the Ubuntu 24.04.5 x86-64 host on 2026-12-12 for the
`agx-sim` checkout. The [draft interface contract](interface-contract.md)
defines the ROS boundary. Keep ROS 2 Humble and the adapter in the container
and run the native simulator on the host. SDK references below are relative
to the selected installation unless marked as repository files.

## Native environment

| Item | Verified value |
| --- | --- |
| SDK root | `/opt/Algoryx/AGX-2.50.0.0` |
| AGX runtime | `AGX-2.50.0.0-bf354c7974`, RELEASE, built Dec 4 2026 at 20:49:54 as reported by `agx`. The version header is `include/agx/agx_version.h`. |
| OpenPLX | Core **0.35.5** from `openplx.getOpenPlxCoreVersion()`. Standard bundles are `openplxbundles/Physics.plxz`, `Physics3D.plxz`, `Sensors.plxz`, `Simulation.plxz`, `Visuals.plxz` and their sibling archives. The AGX-specific source bundle starts at `data/openplx/agxBundle/config.openplx`. Tutorial and model bundles supply their own `config.openplx` files. Python stubs under `bin/agxpy/openplx/` describe the bundled model types. |
| Native Python | `/usr/bin/python3.12`, CPython **3.12.3**, matching `agx.agxGetPythonVersion()` and the `cpython-312-x86_64-linux-gnu` extension suffix in `bin/agxpy`. |
| uv environments | The initial probe used the existing uv environment at `$HOME/Projects/Algoryx/.venv`. The [native application](../agx_sim/README.md) now uses its own uv project and `/usr/bin/python3.12`. Its launcher sources the SDK for the bindings. |
| Modules | Imported `agx`, `agxPython`, `agxSDK`, `agxOpenPLX`, `openplx`, `agxRender`, `agxRenderOpenPLX`, `agxModel` (hydrodynamics), `agxSensor`, `agxWire` and `agxROS2` from this SDK. `AGX_build_settings.txt` enables Python, OpenPLX, agxRender, agxSensor and ROS2. The agxROS2 extension resolves the SDK's own `libagxROS2.so.2.50.0.0` and bundled DDS libraries, including `libfastrtps.so.2.14` and `libddsc.so.0`. |
| Documentation | Installed [manual index](/opt/Algoryx/AGX-2.50.0.0/doc/main/index.html), `doc/UserManual/AGX_UserManual.pdf`, `doc/html/index.html` (C++ API), native headers, Python wrappers and matching examples. The map uses only references from the installed SDK and the project workspace. |

`PINCHY_AGX_ROOT` was unset at discovery. The host's shell configuration
selects the newest installed AGX under `/opt/Algoryx` via `LATEST_AGX_DIR`.
Older 2.41 and 2.42 installations and AGX development builds also exist.
The older `~/agxcave_workspace.sh` points at 2.41.3.0. Start a fresh shell
and source the selected 2.50 setup explicitly to keep the runtime,
bindings, resources and examples on the same build.

The following setup was used for the checks. Set `PINCHY_AGX_ROOT` to the SDK
root in the table when the project variable is unset. The vendor
`setup_env.bash` derives `AGX_DIR` from its own location and sets
`AGX_DATA_DIR`, resource and plugin paths, renderer shader path, and
`PYTHONPATH` for `bin/agxpy` and `data/python/modules`.

```bash
export PINCHY_AGX_ROOT
source "${PINCHY_AGX_ROOT:?Set PINCHY_AGX_ROOT to the SDK root above}/setup_env.bash"
source "$HOME/Projects/Algoryx/.venv/bin/activate"
export PYTHONDONTWRITEBYTECODE=1
cd /tmp
```

With the same setup, `uv run --active --no-cache --no-sync -- python`
uses this activated environment. During the check uv reported that
`--no-sync` had no effect outside a project. The system interpreter
`/usr/bin/python3.12` also imported the SDK after sourcing the setup.

## Feature-to-reference map

The examples in the table were inspected. The [smoke checks](#smoke-checks)
identify the portions that actually ran. For Python examples, `python` means
the activated host interpreter above. GUI examples need a working graphics
backend and display for interactive use. OpenPLX scene loaders resolve the
tutorial-local configs and asset paths.

| Feature | Installed reference and what to reuse | Entry point or verification |
| --- | --- | --- |
| Vehicle and tank composition | [LinksAndAxles.openplx](/opt/Algoryx/AGX-2.50.0.0/data/openplx/tutorials/t02-introduction-to-automatic-assembly/LinksAndAxles.openplx) and its sibling `README.md` cover instances, connector alignment and assembly. [GroundPlane.openplx](/opt/Algoryx/AGX-2.50.0.0/data/openplx/models/BoxTruck/Assets/Components/GroundPlane.openplx) provides a ground primitive. [Chassis.openplx](/opt/Algoryx/AGX-2.50.0.0/data/openplx/models/BoxTruck/Assets/Components/Chassis.openplx) and `data/openplx/models/KomatsuWA475/Assets/Properties/Mass.openplx` show model-level mass definitions and overrides. In `Physics3D.plxz`, inspect `Bodies/RigidBody.openplx`, `Bodies/RigidBodyKinematics.openplx`, `Bodies/Inertia.openplx` and `Interactions/MateConnector.openplx` for `local_cm_transform`, `inertia.mass`, `symmetric_tensor` and authored local mounting frames. | Read a bundle member with `unzip -p "$AGX_DIR/openplxbundles/Physics3D.plxz" Bodies/Inertia.openplx`. The signal tutorial loaded a composed truck and ground. |
| Signals and model-to-native lookup | [Signal tutorial Scene.openplx](/opt/Algoryx/AGX-2.50.0.0/data/openplx/tutorials/t04-signal-interface/Scene.openplx), sibling `config.openplx` and `run.py` show trait composition, named inputs and outputs, and Python control. [openplx.py](/opt/Algoryx/AGX-2.50.0.0/data/python/modules/agxPythonModules/agxRender/openplx.py) wraps loading, visual creation and result lifetime. [control.py](/opt/Algoryx/AGX-2.50.0.0/data/python/modules/agxPythonModules/openplx/control.py) implements `PyControlInterface` writes, JSON reads and binary reads. `data/openplx/models/pytest/test_dl300.py` uses OpenPLX names to resolve native bodies. | `python "$AGX_DATA_DIR/openplx/tutorials/t04-signal-interface/run.py"`. Loaded scene and resolved native objects in separate probes. The interactive tutorial was inspected. |
| agxRender application | [template_agxrender.py](/opt/Algoryx/AGX-2.50.0.0/data/python_agxrender/template_agxrender.py) shows `ScriptSceneLoader`, scene selection, viewport camera and `Application.run()`. [tutorial_explicit_stepping.py](/opt/Algoryx/AGX-2.50.0.0/data/python_agxrender/tutorial_explicit_stepping.py) shows `beginSession()`, `stepSimulation()`, `stepFrame()` and `endSession()`. [User manual](/opt/Algoryx/AGX-2.50.0.0/doc/UserManual/source/agxRender.html) covers camera capture timing and renderer options. | Explicit example attempted headlessly. It stepped and eventually rendered one frame with software rendering before the timeout. |
| Water and vehicle hydrodynamics | [submarine_ocean.py](/opt/Algoryx/AGX-2.50.0.0/data/python_agxrender/submarine_ocean.py), especially `create_water()` and `Submarine`, uses tank-volume geometry, a `WindAndWaterController` and per-shape drag parameters. [Hydrodynamics manual](/opt/Algoryx/AGX-2.50.0.0/doc/UserManual/source/hydro__and_aerodynamics.html) and [controller API](/opt/Algoryx/AGX-2.50.0.0/doc/html/classagxModel_1_1WindAndWaterController.html) explain water overlap, fluid forces, added mass, and volume and buoyancy diagnostics. `tutorials/agxOSG/tutorial_hydrodynamics.cpp` and `tutorial_centerOfBuoyancy.cpp` give C++ shape/mesh and diagnostic examples. | `python "$AGX_DATA_DIR/python_agxrender/submarine_ocean.py"` needs the shipped model and renderer resources. The demo was inspected and a separate Python water/geometry probe ran successfully. |
| Eight thrusters | [ROVScene.py](/opt/Algoryx/AGX-2.50.0.0/data/python/rov/ROVScene.py), `ROV.Propeller.apply_force()`, transforms a body-local direction into a world force and uses `addForceAtLocalPosition`. Its sibling `ROVController.py` applies controls in step callbacks. In `submarine_ocean.py` see the world-space stern thrust via `addForceAtPosition`. Use the OpenPLX connector references for the eight mounting positions and axes. | Python force/transform entry points inspected. The legacy ROV uses OSG and a different propulsion layout. Its launcher is `"$AGX_BINARY_DIR/agxOSGViewer" "$AGX_DATA_DIR/python/rov/underwater_rov.agxPy"`. No thruster trial was run. |
| Native ROS2 | [inverted_pendulum_ros2.agxPy](/opt/Algoryx/AGX-2.50.0.0/data/python/ROS2/inverted_pendulum_ros2.agxPy) shows native Python `receiveMessage` in PRE and `sendMessage` in POST. [agxROS2.py](/opt/Algoryx/AGX-2.50.0.0/bin/agxpy/agxROS2.py) is the Python type and QoS inventory. [ROS2Util.cpp](/opt/Algoryx/AGX-2.50.0.0/agxROS2/src/agxROS2/ROS2Util.cpp) shows timestamp and sensor conversions. `agxROS2/src/agxROS2/ROS2ClockPublisher.cpp` is the native clock helper. `tutorials/agxOSG/tutorial_ros2.cpp` demonstrates typed DDS endpoints and custom QoS. | [Checkpoint 0](implementation-plan.md#checkpoint-0-native-startup-and-dds) verified PWM and pose payloads across the host and Humble container. The installed legacy demo supplies additional ROS usage examples. |
| Camera | [BasicCamera.openplx](/opt/Algoryx/AGX-2.50.0.0/data/openplx/models/VehicleWithSteering/Assets/BasicCamera.openplx), sibling bundle `Variants/Camera.openplx` and [vehicle_controller.py](/opt/Algoryx/AGX-2.50.0.0/data/openplx/tutorials/t09-camera-based-steering/vehicle_controller.py) define and consume a connector-mounted color stream. [tutorial_camera.py](/opt/Algoryx/AGX-2.50.0.0/data/python_agxrender/tutorial_camera.py) shows the native camera model and typed image buffers. `data/openplx/examples/fisheye_camera_example.openplx` and its Python script give a second color/depth signal example. | `python "$AGX_DATA_DIR/openplx/tutorials/t09-camera-based-steering/run.py"` needs NumPy and rendering. Native camera lookup and calibration succeeded. Image capture was inspected. |
| IMU | [IMU Scene.openplx](/opt/Algoryx/AGX-2.50.0.0/data/openplx/tutorials/t07-imu/Scene.openplx) and [run.py](/opt/Algoryx/AGX-2.50.0.0/data/openplx/tutorials/t07-imu/run.py) show connector-mounted `Sensors.IMULogic`, six-field output, native sensor lookup and integration of measurements. In `Sensors.plxz`, see `IMULogic.openplx`, `AccelerometerLogic.openplx` and `GyroscopeLogic.openplx`. [Sensor manual](/opt/Algoryx/AGX-2.50.0.0/doc/UserManual/source/agxsensor.html) documents native output handlers and units. | `python "$AGX_DATA_DIR/openplx/tutorials/t07-imu/run.py"` needs NumPy for the interactive demo. The scene and six-value output were exercised with plain simulation steps. |
| Lidar | [Lidar2D.openplx](/opt/Algoryx/AGX-2.50.0.0/data/openplx/models/BoxTruck/Assets/Components/Lidar2D.openplx), `data/openplx/models/BoxTruck/Variants/Lidar.openplx`, and [autobrake run.py](/opt/Algoryx/AGX-2.50.0.0/data/openplx/tutorials/t05-lidar-autobrake/run.py) show attachment and scan signal. [tutorial_lidar.py](/opt/Algoryx/AGX-2.50.0.0/data/python_agxrender/tutorial_lidar.py) shows GPU validation, sensor environment registration, typed XYZ/intensity output and POST reads. `tutorials/agxOSG/tutorial_pointcloud_over_ros2.cpp` shows native PointCloud2 conversion and publication. | `python "$AGX_DATA_DIR/python_agxrender/tutorial_lidar.py"` needs supported ray tracing for returns. The OpenPLX scene loaded and found a native lidar; its output was empty in this session. |
| Tether | [AGX.Wire.Base](/opt/Algoryx/AGX-2.50.0.0/data/openplx/agxBundle/Wire/Base.openplx), sibling `Kinematics.openplx`, `Route.openplx`, `EyeNode.openplx` and `Winch/Base.openplx` describe native wire authoring. [tutorial_wire1_forces.py](/opt/Algoryx/AGX-2.50.0.0/data/python_agxrender/tutorial_wire1_forces.py) shows routing through a winch, eye and body-fixed end. [hydrodynamic_wires.py](/opt/Algoryx/AGX-2.50.0.0/data/python_agxrender/hydrodynamic_wires.py) shows submerged wire on a moving body. `tutorial_wire_contactForces.py`, [wire manual](/opt/Algoryx/AGX-2.50.0.0/doc/UserManual/source/agxwire__simulating_wires.html) and `tutorials/agxOSG/tutorial_wireWindAndWater.cpp` cover contact callbacks, routing, and per-wire fluid parameters. `ROVScene.py` shows a vehicle/tether-management-system connection. | `python "$AGX_DATA_DIR/python_agxrender/hydrodynamic_wires.py"`. Python fixed-end routing and wire buoyancy ran in a separate probe. OpenPLX wire mapping, tank contacts and payout are pending. |

## Integration findings

### Indoor basin rendering

The visual upgrade uses AGX 2.50.0.0 build `bf354c7974` and OpenPLX 0.35.5.
The [tank scene](../agx_sim/models/Scenes/KTHTank.openplx) places separate
OpenPLX models for the BlueROV2 Heavy, the basin lining, the bounded water
volume and the exterior. The four spotlights
follow the centers and outward axes of the existing BlueROV2 CAD lamp
covers (`239_239_239_001`). agxRender alpha-blends those covers and
makes the CAD reflectors (`229_234_237_001`) emissive when the lamps
are on.

The original collision wall spans the window openings. The tether's
vehicle attachment uses the rear face of the protruding red connector
in the CAD mesh. The approach node retains the 6.29 m payout.

The [viewer setup](../agx_sim/tank_view.py) uses these installed SDK references.

- `data/python_agxrender/light_show.py` for rectangular and spot lights and emissive lenses.
- `data/python_agxrender/submarine_ocean.py` for updating body-mounted spotlights as the vehicle moves.
- `data/python_agxrender/fog.py` and `include/agxRender/EnvironmentEffectsAPI.h` for height-dependent distance fog.
- `data/openplx/tutorials/t02-introduction-to-automatic-assembly/LinksAndAxles.openplx` for a visual OBJ mesh alongside a separate collider.
- `doc/UserManual/source/agxRender.html` for PBR texture synthesis, alpha blending, shadow maps and fixed exposure.
- `data/resources/gravel_ground_01_1k.zip` for the gravel color, normal and surface maps. Texture extraction and synthesis were verified with a writable `AGXRENDER_CACHE_DIR`.

The floor mesh is a textured heightfield over the flat collision floor.
The bounded water surface uses alpha blending and a tangent-space ripple
normal map. Fog density follows world height and approximates underwater
haze. The exterior, workspace shell and roof use
[SMARCAssets meshes](../agx_sim/models/Assets/Meshes/KTHTank/SOURCE.md).
The split follows `data/openplx/models/BoxTruck/Assets/Base.openplx`
and `Scenes/BoxTruckOnPlaneGround.openplx`, with scene-owned placement
as in `KomatsuWA475/Scenarios/Scenes/SceneWheelloader.openplx`.
The SDK's `submarine_ocean.py`, `weather_effects.py` and renderer
manual describe the realistic sky and its directional sun. The glazing
uses the same blend-mode approach as the basin windows. See the
[native simulator README](../agx_sim/README.md) for the viewer presets
and capture commands.

The split scene and imported visuals loaded on AGX **2.50.0.0-bf354c7974**
with OpenPLX **0.35.5**. The native pytest suite reported 14 passes and
3 opt-in skips. Mesh checks confirmed a clear sightline through each
observation window, and the native geometries for the cladding and
glazing had collisions disabled. The preview selected the llvmpipe
software renderer and did not complete. Visual review is pending.

### Checkpoint 5 application lifecycle

- The installed `template_agxrender.py` and the agxRender manual's
  keyboard and custom scene loader sections show `Application.run()`,
  `setSceneLoader()` and `setSceneFiles()`. The application registers
  the tank as scene 1. Its Python `SceneLoader` builds a new simulation
  and native DDS listeners each time AGX loads the scene. The viewer
  owns the step loop and the pause, single-step, reload and quit keys.
  The combined test sends those keys through X11 XTEST.

### Checkpoint 3 sensor bindings

- On AGX 2.50.0.0 build `bf354c7974` and OpenPLX 0.35.5, the
  `Sensors.plxz` models `CameraLogic`, `Signals/CameraColorOutput`,
  `PulsedLidarLogic`, `Optics/HorizontalSweepRaySource` and
  `Signals/LidarOutputField` define the mounted sensors and binary
  outputs. The Camera and Lidar rows above list the installed working
  OpenPLX examples inspected for composition.
- `include/agxOpenPLX/OpenPlxSensorsMapper.h` provides the first mapped
  output ID. Both mapped outputs were resolved with the corresponding
  `agxSensor` lookup and output handler. Camera conversion uses
  `ICameraOutput.asCameraColorOutput()` before calling
  `agxROS2.convertCameraOutput()`. Read `hasUnreadData()` and retrieve the
  original time with `agxRender.getCameraSensorCaptureTime()`.
  The installed `data/python/modules/agxPythonModules/agxRender/rerun_recorder.py`
  and agxRender manual demonstrate capture-time stamping with asynchronous
  output. A probe measured an image captured at 0.133 s arriving at 0.350 s.
- `tutorial_lidar.py` and `include/agxSensor/LidarModel.h` establish the
  +x ray axis and POST_STEP reads. `Environment.remove(geometry)`
  excludes the fluid-volume box from ray tracing while leaving native
  hydrodynamics active. `RtConfig.verifyRaytraceSupported()` succeeded on
  the RTX 3060 Laptop GPU on the host. The managed sandbox lacks access
  to the GPU devices.
- The installed `Sensors.plxz` member
  `Library/LIDARs/Velodyne/VLP16.openplx` shows a nonzero vertical field
  on the same `HorizontalSweepRaySource`. The sonar approximation sets
  21 elevation samples and fits a scan in one 1/60 s step. The native
  target test measured a single cloud spanning −20° to +20°.
- `agxROS2/src/agxROS2/ROS2Util.cpp` confirms the CameraInfo intrinsics
  and the native ROS image/cloud conversions. In this build
  `convertLidarOutput()` fills `row_step` with a point count. The runtime
  sets it to width × point step so consumers receive the ROS byte layout.

### Authored model and native objects

- Use the repository's [vehicle description](../mr_pinchy_interface/urdf/bluerov2_heavy.urdf.xacro),
  [vehicle assets and notes](../mr_pinchy_interface/urdf/bluerov2_heavy/BlueROV2Heavy.md),
  [SDF](../mr_pinchy_interface/urdf/bluerov2_heavy/model.sdf) and
  [tank description](../mr_pinchy_interface/urdf/watertank_description/urdf/watertank.urdf.xacro)
  as project inputs for the actual BlueROV2 Heavy and tank. Author the
  tank boundaries, free surface reference, components, mass/CoM/inertia,
  sensor frames, eight thruster frames and tether hardpoint in OpenPLX.
  Check source asset scales and world alignment against the tank RViz
  launch. Keep visuals and physical geometries explicit in the model.
- Use `agxPythonModules.agxRender.openplx.load_openplx(sim, path)` for the
  application. It registers the camera backend before mapping sensors,
  adds the assembly and visuals, and retains the `LoadResult` on the
  simulation. With direct `agxOpenPLX.load_from_file`, inspect
  `result.errors()`, add the returned assembly and keep the result alive
  while using the compiled signal dispatch. The wrapper's implementation
  calls out that signal writes can silently stop when the result is released.
- `result.scene().getObject("relative.path")` retrieves an **OpenPLX**
  object. Use its fully qualified `getName()` with
  `sim.getRigidBody(name)` or the class-specific
  `agxSensor.IMU.find(sim, name)`, `Camera.find` or `Lidar.find`.
  Bundle prefixes appear in real names. C++ exposes richer maps through
  `include/agxOpenPLX/AgxObjectMap.h` and `OpenPlxSensorsMapper.h`.
  The Python wrapper exposes opaque SWIG pointer types for some map
  accessors. Use the verified name lookup and signal routes.
- With explicit stepping, keep the simulation alive for the session and
  choose where to receive and apply commands relative to the physics
  step. Read state and fresh sensor output at their defined step phases.
  Pump rendering with `stepFrame()`. Close the session with
  `endSession()` and clean up the simulation as the OpenPLX tutorial
  entry points do in `finally` blocks.

### Water, propulsion and tether

- Checkpoint 4 used AGX 2.50.0.0 build `bf354c7974` and OpenPLX 0.35.5.
  The AGX bundle's `Wire/{Base,Kinematics,Route}.openplx` and the
  `Physics3D.plxz` member `Bodies/Flexible/Curve/Node.openplx` establish
  the route. System-owned nodes initialize the slack shape. Nodes
  owned by the tank and vehicle map to native body-fixed endpoints.
  `Wire.find(simulation, name)` resolves the mapped Wire. The Python
  bindings expose its rest length, radius, material, endpoints and raw
  node tension.
- The installed `tutorials/agxOSG/tutorial_wireWindAndWater.cpp` uses
  the wire–water collision filter as the fluid participation switch.
  The production pair stays enabled so the native water controller
  computes segment buoyancy and drag. Disabling only that pair in the
  test reduced the measured wire buoyancy to zero.
- `tutorial_wire_contactForces.py` and the wire manual's dynamic
  contact section show how to read normal forces from the space.
  `WireController.instance().setEnableDynamicWireContacts(floor, True)`
  enables those contacts on the floor geometry. The test compares
  the same route with the floor pair enabled and disabled.
- `hydrodynamic_wires.py` and `wire_renderer.py` use
  `agxRender.createVisual(wire, color)`. The tank overview capture
  shows the yellow wire running from the near wall to the vehicle.
  Probes of the mapped `WireMaterial` verified the authored moduli
  and attenuation values. Very low trial attenuation led to unstable
  cable motion. The revised values map to native stretch/bend
  attenuation of 3 and 6.

- Register a water-volume geometry and density material with
  `WindAndWaterController.addWater()` and add the controller to the
  simulation. The submarine example keeps its rendered ocean separate
  from the physical water volume. Supply meaningful AGX physical shapes
  for sealed displacement and wet surfaces such as the pressure hull,
  buoyancy blocks and other solid components. Use the tank boundaries
  as contact geometry. Pair filtering against the water controls
  participation, as the legacy ROV's `disable_hydrodynamics` shows.
  Audit overlapping shapes, flooded voids, visual meshes and contact-only
  detail. The SDK explicitly sums overlapping geometry volumes twice.
  Prefer component-level primitives or suitable closed meshes and check
  full and partial submergence, displaced volume, center of buoyancy,
  net force and drag. The manual describes pressure drag, viscous drag,
  lift and separately configured added mass. A water authoring route
  through a stock OpenPLX hydrodynamics construct was not established.
  The verified path configures the native controller in Python against
  the mapped, authored geometry.
- For each motor, resolve its authored local axis and mount. On the
  physics step, transform the direction to world space and apply signed
  thrust at the mount. The off-center force contributes the associated
  torque. Compare motor order and sign to the pinned SITL mixer and the
  project model, including each single-motor force and torque direction.
  The eight PWM values remain motor-ordered microseconds across DDS.
  PWM-to-thrust mapping, deadband, reversal, response and timeout are
  application decisions. The supplied force examples do not establish
  those values for Pinchy.
- A `BodyFixedNode(body, local_point)` gives the tether a mechanical
  connection through the wire solver. Route an opposite end to the
  tank-side anchor or a winch, with intermediate `FreeNode` or sliding
  `EyeNode` where appropriate. Set radius, resolution, density and
  stretch/bend properties and validate length, slack and tension with
  `Wire.getTension()`. Inspect default versus dynamic contact in the
  wire manual and select contact pairs for tank boundaries and vehicle.
  Configure wire-specific drag via
  `getOrCreateHydrodynamicsParameters(wire)`. Submerged segments receive
  buoyancy and drag and transmit loads through the fixed attachment.
  The manual excludes wire added mass and lift. Confirm authored route
  endpoints map correctly to native Wire and test a tension response,
  contact, and drag in the actual tank.

### Sensors and SITL attitude

- **Camera.** OpenPLX `Sensors.CameraLogic` defines the lens, detector,
  mount and `Sensors.Signals.CameraColorOutput`. Read it through
  `PyControlInterface.read_as_memoryview("video_stream")` and the model's
  resolution/channel metadata. For native output handling, find the
  `agxSensor.Camera`, get the output handler and inspect
  `hasUnreadData` and `view3U8().buffer()` as in the camera tutorial.
  agxRender exposes `getCameraSensorCaptureTime(output)` and
  `setCameraSensorSynchronous(camera, True)`. Continuous readback can
  lag the capture. Stamp the paired Image and CameraInfo with the
  capture time and the same optical frame. Verify optical axes (x right,
  y down, z forward), row order, RGB encoding, stride and projection
  with a known target. `convertCameraOutput` uses the output resolution.
  `convertCameraInfo(camera.getModel(), ...)` uses the **detector**
  resolution and supported lens/distortion model. The checked example
  returned 2133 × 1200 calibration for a 320 × 240, 5 Hz RGB stream.
  Match detector and output dimensions or validate the actual crop and
  resampling and derive matching intrinsics before publishing.
- **Lidar.** The autobrake model configures a 200-ray, one-row horizontal
  sweep at 14.5 Hz. Its configured signal contains float32 distance
  and intensity, read as the JSON `window`. The native tutorial assembles
  local XYZ and intensity with `RtOutputVec4f`, reads `view()` in POST,
  and adds observed geometry to `agxSensor.Environment`. Enable
  `sim.setPreIntegratePositions(True)` when the sensor must see the
  integrated state in the same step. The installed Python
  `convertLidarOutput(output, time, frame_id, is_dense)` symbol mirrors
  the C++ example. The example uses a `map` label, while the manual
  defines native XYZ as local. Label local coordinates with the sensor
  frame or transform the actual points into the named world frame.
  Gate publication on fresh returns and verify scan-window completeness,
  per-ray timing if required, misses, and near/far range for a moving
  vehicle. The converter accepts a caller-supplied timestamp and uses
  the handler's remove-ray-misses setting to choose density. Select
  PointCloud2 or LaserScan with the intended consumer. A distance/intensity
  window alone does not establish a complete LaserScan or an underwater
  optical propagation model.
- **IMU.** The OpenPLX tutorial outputs six float64 values in this
  order: accelerometer x/y/z, then gyro x/y/z. The accelerometer
  reports specific force in m/s² and the gyro reports rad/s in the
  attached sensor axes. The tutorial rotates acceleration to world
  and adds world gravity when integrating motion. A stationary,
  level z-up sample should read roughly +g on z and near-zero gyro
  without noise. Verify the mounting transform and signs with
  static and known-rate tests. Keep accelerometer and gyro from the
  same simulation sample. If publishing body-frame IMU data, rotate
  the sensor measurements and covariance accordingly.
- **SITL quaternion.** The pinned SITL `sitl_node.py` reads
  `orientation` and `angular_velocity` in `_on_imu`. Its default
  `imu_frame=ros` assumes ENU/FLU and converts to ArduPilot NED/FRD.
  It also tracks freshness with `time.monotonic()`. The six-axis
  inertial output supplies no absolute orientation. AGX's
  `convertImuOutput` only attempts an attitude estimate with all
  accelerometer and magnetometer axes and marks orientation unavailable
  otherwise. Its gravity/magnetic estimate is distinct from a
  fused estimator and can be affected by vehicle acceleration.
  For initial stabilization, use the native body/frame quaternion
  (`getRotation()` or `IMU.getFrame().getRotate()`) as explicitly
  labeled simulation ground truth while using the native IMU rates and
  acceleration. Align the represented frame with the vectors and SITL's
  expected body frame, write the normalized quaternion to ROS x/y/z/w
  fields and test known roll, pitch and yaw end to end. A future
  estimator may supply the attitude with its own validity and covariance.
  An unavailable quaternion is insufficient for the current callback.

### ROS types, QoS and time

The installed `agxROS2` Python bindings export message, publisher and
subscriber classes for all of the AGX-facing types in the draft.

| Draft use | Python type stem for message, `Publisher…` and `Subscriber…` |
| --- | --- |
| PWM input | `StdMsgsUInt16MultiArray` |
| Pose and twist | `GeometryMsgsPoseWithCovarianceStamped`, `GeometryMsgsTwistWithCovarianceStamped` |
| Raw IMU and clock | `SensorMsgsImu`, `RosgraphMsgsClock` |
| Camera and candidate lidar outputs | `SensorMsgsImage`, `SensorMsgsCameraInfo`, `SensorMsgsPointCloud2`, `SensorMsgsLaserScan` |

`NavMsgsOdometry` and its typed endpoints were absent in Python. The
draft uses the Humble adapter for Odometry conversion and the MAVROS-facing
RCIn endpoint. `agxROS2` also exposes generic message APIs, which were
outside the smoke checks.

Set `QOS.reliability`, `durability`, `history` and `historyDepth`
explicitly for the draft, using `QOS_RELIABILITY_RELIABLE`,
`QOS_DURABILITY_VOLATILE` and `QOS_HISTORY_KEEP_LAST_HISTORY_QOS`
where applicable. The checked `createSensorDataQOS()` returns best effort,
volatile, keep last 5. This fits the proposed camera profile and cannot
satisfy the SITL reliable IMU subscriber. `createClockQOS()` returned
best effort, volatile, keep last 1. The native `ROS2ClockPublisher`
uses that preset in PRE, while the draft specifies reliable clock. Use
`PublisherRosgraphMsgsClock` with explicit QoS if keeping the draft
profile. The API accepts a DDS domain ID. Verify communication with
the container's domain 0 and `rmw_fastrtps_cpp`, including endpoint
matching and payloads.

Use one simulation time sample for both state messages and convert once
to a shared `BuiltinInterfacesTime.sec` and `nanosec`. The sensor
conversion helpers accept simulation time as double seconds and populate
the header. Define an explicit relationship between PRE clock, POST state,
sensor capture time, reset and pause. The pose/twist frame IDs express
different frames per the draft. Transform the underlying values before
publishing and keep the pose and twist stamps identical. The headerless
PWM input still needs freshness handling, an exact eight-channel check
and a timeout.

## Checkpoint 0–1 implementation references

The application and tank validation ran with AGX **2.50.0.0-bf354c7974**,
OpenPLX **0.35.5** and uv-managed CPython **3.12.3**.

| Area | SDK files and binding checks |
| --- | --- |
| Model structure | The LinksAndAxles and BoxTruck examples above provided nested body/geometry placement and OBJ import syntax. `Physics3D.plxz` members `Bodies/RigidBodyKinematics.openplx`, `Bodies/Inertia.openplx`, `Geometries/ExternalTriMeshGeometry.openplx` and `Geometries/Cylinder.openplx` supplied local transforms, the inertia tensor, mesh paths and the cylinder's +y axis. `Physics.plxz:Geometries/Material.openplx` and `data/openplx/models/BoxTruck/Properties/Materials.openplx` supplied material density and constant material declarations. |
| Geometry and hydrodynamics | Used the water registration in `data/python_agxrender/submarine_ocean.py`. Checked in `bin/agxpy/agxModel.py` and exercised against the loaded scene `addWater`, `setEnableCenterOfBuoyancy`, `calculateDynamicsData`, `getSubmergedVolume` and force-component diagnostics. `bin/agxpy/agxCollide.py` exposes the detached-shape `GeometryCollider.calculateContacts` used for the overlap check. |
| Renderer | Used `data/python_agxrender/template_agxrender.py` for the camera, `data/python/modules/agxPythonModules/agxRender/openplx.py` for loading and lifetime, and the renderer manual for the capture CLI. `data/python_agxrender/tools/collision_shape_inspector.py` shows why opacity needs an explicit blend mode. Verified that the OpenPLX mapper retained authored alpha and left the visual blend mode opaque. Applied `setBlendMode` to the tank and water visuals with authored alpha below one. |
| DDS | The installed manual `doc/UserManual/source/robotics.html` describes Humble and Fast DDS interoperability. The examples use AGX topic arguments without a leading slash. In the runtime probe, this mapped to absolute Humble topic names. AGX 2.50's stamped pose binding accepts replacement of the full covariance tuple. |

## Checkpoint 2 implementation references

The propulsion, state and IMU checks run on AGX **2.50.0.0-bf354c7974**,
OpenPLX **0.35.5** and host CPython **3.12.3**.

| Area | SDK files and binding checks |
| --- | --- |
| Actuation | Inspected `data/python/rov/ROVScene.py` and `ROVController.py` for pre-step forces, and `Physics3D.plxz:Interactions/MateConnector.openplx` for body-local positions and directed axes. Verified `openplx.Object.getNumber`, `agx.Frame.transformVectorToWorld` and `agx.RigidBody.addForceAtLocalPosition` using the composed OpenPLX scene. The native test checks the forces and torques reported by the body for both PWM polarities on all eight motors. |
| State and clock | Inspected `include/agx/RigidBody.h` for model pose and CoM velocities, `bin/agxpy/agxSDK.py` for PRE and updated LAST timestamps, and `agxROS2/src/agxROS2/ROS2ClockPublisher.cpp` for the clock message. The runtime publishes reliable clock and two covariance-stamped state messages on the same updated stamp. |
| IMU | Used `data/openplx/tutorials/t07-imu/Scene.openplx` and its `run.py` for the connector-mounted accelerometer, gyro, explicit ranges and six-value F64 signal. Exercised `PyControlInterface.read_as_memoryview` with a known static roll and known turn rate. The native body quaternion supplies ideal attitude for the pinned SITL callback, which converts ENU/FLU to NED/FRD. |

## Initial smoke checks

Run in the sourced shell above. The scripts use SDK resources and do
not require a ROS rebuild. The rendering check was run from `/tmp`.

### Runtime identity and Python binding inventory

```bash
/usr/bin/python3.12 - <<'PY'
import importlib
import sys

print(sys.executable, sys.version)
for name in "agx agxPython agxSDK agxOpenPLX openplx agxRender agxRenderOpenPLX agxROS2 agxModel agxSensor agxWire".split():
    print(name, importlib.import_module(name).__file__)
import agx
import openplx
for name in "agxGetVersion agxGetBuildDate agxGetBuildTime agxGetBuildType agxGetPythonVersion".split():
    print(name, getattr(agx, name)())
print(openplx.getOpenPlxCoreVersion())
PY
uv run --active --no-cache --no-sync -- python -c 'import sys, agx, numpy; print(sys.executable, sys.version.split()[0], agx.agxGetVersion(), numpy.__version__)'
ldd "$AGX_PYTHON_MODULES_DIR"/_agxROS2.cpython-312-x86_64-linux-gnu.so

/usr/bin/python3.12 - <<'PY'
import agxROS2 as ros

for qos in (ros.QOS(), ros.createClockQOS(), ros.createSensorDataQOS()):
    print(qos.reliability, qos.durability, qos.history, qos.historyDepth)
types = """
StdMsgsUInt16MultiArray GeometryMsgsPoseWithCovarianceStamped
GeometryMsgsTwistWithCovarianceStamped SensorMsgsImu RosgraphMsgsClock
SensorMsgsImage SensorMsgsCameraInfo SensorMsgsPointCloud2 SensorMsgsLaserScan
NavMsgsOdometry
"""
for stem in types.split():
    print(stem, [hasattr(ros, prefix + stem) for prefix in ("", "Publisher", "Subscriber")])
print("lidar converter", hasattr(ros, "convertLidarOutput"))
PY
```

All module paths were in the selected SDK. The version and uv results
are in the environment table. Native linkage resolved within the SDK.
QoS field tuples were `(0, 0, 0, 10)` (default policy values),
`(1, 1, 1, 1)` (clock) and `(1, 1, 1, 5)` (sensor data).
All nine AGX-facing type stems returned three true values. Odometry
returned three false values. The lidar conversion symbol was present.

### OpenPLX load, native lookup and outputs

```bash
python -u - <<'PY'
import os
import struct
import agxRender
import agxROS2
import agxSDK
import agxSensor
from agxPythonModules.agxRender.openplx import load_openplx
from agxPythonModules.openplx.control import PyControlInterface

print("ray tracing", agxSensor.RtConfig.verifyRaytraceSupported())
for tutorial in ("t04-signal-interface", "t07-imu", "t05-lidar-autobrake", "t09-camera-based-steering"):
    sim = agxSDK.Simulation()
    try:
        result = load_openplx(sim, f"{os.environ['AGX_DATA_DIR']}/openplx/tutorials/{tutorial}/Scene.openplx")
        scene = result.scene()
        print(tutorial, scene.getName(), len(sim.getRigidBodies()))
        if tutorial == "t07-imu":
            logic = scene.getObject("excavator.imu0.imu_logic")
            sensor = agxSensor.IMU.find(sim, logic.getName())
            body = sim.getRigidBody(scene.getObject("excavator.Stick").getName())
            assert sensor and body
            control = PyControlInterface(result, scene.getObject("excavator.signal_interface"), True)
            for _ in range(3):
                sim.stepForward()
            print(body.getName(), logic.getName(), sim.getTimeStamp(),
                  struct.unpack("=6d", control.read_as_memoryview("imu0_output")))
        elif tutorial == "t05-lidar-autobrake":
            logic = scene.getObject("box_truck.lidar.logic")
            print(logic.getName(), bool(agxSensor.Lidar.find(sim, logic.getName())))
            control = PyControlInterface(result, scene.getObject("box_truck.signal_interface"), True)
            sim.stepForward()
            print("lidar window", control.read("lidar_output"))
        elif tutorial == "t09-camera-based-steering":
            logic = scene.getObject("vehicle.camera.logic")
            sensor = agxSensor.Camera.find(sim, logic.getName())
            assert sensor
            info = agxROS2.convertCameraInfo(sensor.getModel(), sim.getTimeStamp(), "camera_optical")
            print("camera info", info.width, info.height, list(info.k))
    finally:
        sim.cleanup(agxSDK.Simulation.CLEANUP_ALL)
PY
```

The combined block was rerun during verification. The signal tutorial
loaded six rigid bodies. The IMU tutorial
loaded 59, found `Scene.excavator.Stick` and
`Scene.excavator.imu0.imu_logic`, and at 0.05 s read six float64
values (approximately `[-5.570, -7.911, -0.00742, 0.0000546,
0.0000665, -0.01370]`). This was the mounted excavator sensor,
with no prescribed pose or angular rate for the probe.

The lidar and camera tutorials loaded ten and sixteen bodies respectively.
Native lookup succeeded for `lidar-autobrake.Scene.box_truck.lidar.logic`
and `camera-based-steering.Scene.vehicle.camera.logic`. Ray-tracing
verification returned false and lidar read `{'window': []}`.
The camera calibration conversion returned 2133 × 1200 with
`fx=744.07`, `fy=720`, `cx=1066.5`, `cy=600`. No image was captured.

### Water, immersed geometry and native wire

```bash
python -u - <<'PY'
import agx, agxCollide, agxModel, agxSDK, agxWire

sim = agxSDK.Simulation()
water = agxCollide.Geometry(agxCollide.Box(5, 5, 2))
water.setPosition(0, 0, -2)
material = agx.Material("water")
material.getBulkMaterial().setDensity(1000)
water.setMaterial(material)
controller = agxModel.WindAndWaterController()
sim.add(water)
assert controller.addWater(water)
sim.add(controller)

body = agx.RigidBody("vehicle")
geom = agxCollide.Geometry(agxCollide.Box(0.2, 0.2, 0.2))
body.add(geom)
body.setPosition(0, 0, -1.5)
body.setVelocity(1, 0, 0)
sim.add(body)
controller.setEnableCenterOfBuoyancy(geom, True)

anchor = agx.RigidBody("anchor")
anchor.setMotionControl(agx.RigidBody.STATIC)
anchor.setPosition(0, 0, 0.5)
sim.add(anchor)
wire = agxWire.Wire(0.01, 4)
wire.setName("tether")
wire.add(agxWire.BodyFixedNode(anchor, agx.Vec3()))
wire.add(agxWire.FreeNode(agx.Vec3(0.1, 0, -0.5)))
wire.add(agxWire.BodyFixedNode(body, agx.Vec3(0, 0, 0.2)))
sim.add(wire)
assert agxWire.Wire.find(sim, "tether")
controller.getOrCreateHydrodynamicsParameters(wire).setCoefficient(
    agxModel.WindAndWaterParameters.PRESSURE_DRAG, 1.5)

for _ in range(3):
    sim.stepForward()
center = agx.Vec3()
print("CoB", controller.getCenterOfBuoyancy(geom, center), center)
for args in ((geom,), (geom, 0.0)):
    try:
        print("volume", controller.getSubmergedVolume(*args))
    except TypeError as error:
        print("volume", len(args), str(error).splitlines()[0])
print("body buoyancy", controller.getForceComponent(geom, agxModel.WindAndWaterForceType_BUOYANCY))
print("body pressure drag", controller.getForceComponent(geom, agxModel.WindAndWaterForceType_PRESSURE_DRAG))
print("wire buoyancy", controller.getForceComponent(wire, agxModel.WindAndWaterForceType_BUOYANCY))
sim.cleanup(agxSDK.Simulation.CLEANUP_ALL)
PY
```

The center-of-buoyancy call succeeded and returned approximately
`(0.0313, 0, -1.5035)` m. The SWIG
`getSubmergedVolume(geom, 0.0)` overload returned `[True, 0.064]`
m³, the full box volume. The single-argument call raised `TypeError`.
The native force diagnostics returned +627.63 N z buoyancy on the
box, −81.72 N x pressure drag on the moving box, and +4.03 N z
buoyancy on the wire. This exercised two body-fixed endpoints,
an initial route node and native fluid loading. Tether tension,
payout and wall contacts were outside this check.

### Headless agxRender

```bash
timeout 35s python "$AGX_DATA_DIR/python_agxrender/tutorial_explicit_stepping.py" --headless 1 --stopAfterStep 3
timeout 60s python -u "$AGX_DATA_DIR/python_agxrender/tutorial_explicit_stepping.py" --headless 1 --stopAfterStep 3
```

Both commands exited 124. SDL reported no audio device. The renderer
selected Mesa llvmpipe with no `/dev/dri` or `/dev/nvidia*` devices
visible to the session. The first run reported 0 render frames and
0.0167 s of simulation. The second showed the box fall, reported one
render frame and 0.0333 s of simulation, and still timed out. The
renderer reported pending shader pipelines after 30 seconds in both
runs. These results establish renderer startup and a frame on the
software backend. A clean completion, camera pixel capture and
hardware-accelerated rendering remain unverified.

## Open implementation questions

- Validate the authored tank and BlueROV2 Heavy dimensions, waterline,
  origins, mass and inertia, per-component fluid participation and
  single-thruster wrench signs. Measure the settled buoyancy and drag
  of the vehicle with and without tether.
- Validate `AGX.Wire` OpenPLX route mapping, endpoint loading, contact
  filtering and required tether payout. The native wire probe covered
  fluid forces and route construction.
- Use a session with supported ray-tracing hardware to check nonempty
  lidar returns, scan timing and ROS output. Run camera capture with a
  known target to validate encoding, optical transform, timing and
  calibration at the published resolution.
- Provide the SITL quaternion and verify the ROS-to-ArduPilot
  transform and freshness through stabilization. Record whether the
  application uses ground-truth or estimated orientation.
- Exercise native agxROS2 and the Humble adapter together over DDS.
  Confirm the draft message contents, QoS, frame/stamp matching and
  ownership of `/clock` and dynamic TF. Resolve reset, pause and
  timeouts with SITL's monotonic clock behavior.
