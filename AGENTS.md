# Pinchy ROS and AGX development

- Run ROS 2 Humble, RViz and the adapter in the Ubuntu 22.04 development
  container. Keep the future uv-managed AGX Dynamics 2.50 application and SDK
  on the Ubuntu 24.04 host. Use DDS between the two environments.
- From this checkout, build with `./tools/build_ros_image.sh` and enter with
  `./tools/ros_shell.sh`. Rocker mounts the host ROS workspace at `/ws`.
  Source `/opt/ros/humble/setup.bash`, build the selected packages, then
  source `/ws/install/setup.bash`.
- Follow [development setup](docs/development.md) and check the
  [pinned source manifest](manifests/ros2.repos). Keep existing source
  modifications intact and avoid initializing smarc2 submodules for this build.
- Use the [draft interface contract](docs/interface-contract.md) for later
  adapter and AGX work. The [native application placeholder](agx_sim/README.md)
  is excluded from colcon discovery.
- Use standalone smoke tests. The existing Unity simulation launch requires
  ROS-TCP-Endpoint.

## Required references for OpenPLX and native AGX development

The installed AGX SDK's examples, OpenPLX bundles, and documentation
are the primary implementation references for this project.

Before creating or substantially changing an OpenPLX model or the
native agxRender simulation application:

1. Resolve the actual AGX installation directory on the Ubuntu host.
   Use PINCHY_AGX_ROOT when configured, otherwise inspect the existing
   native AGX environment. Verify that the runtime, Python bindings,
   examples, and documentation belong to the intended AGX 2.50 build.

2. Read docs/agx-reference-map.md and inspect the installed examples
   relevant to the affected feature before implementing it.

3. For OpenPLX work, inspect examples of model composition, geometry,
   attachments, signals, and the relevant native components.

4. For application and rendering work, inspect the installed
   data/python_agxrender examples for application initialization,
   OpenPLX loading, scene setup, simulation stepping, rendering,
   sensor integration, and shutdown.

5. For hydrodynamics, sensors, tether, and ROS integration, inspect
   the corresponding installed examples and API documentation.
   Confirm that APIs used by the application are exposed through
   the installed Python bindings.

6. Record the specific example files used and the applicable SDK
   version in the reference map or checkpoint validation notes.
   Validate the resulting model and application in the designated
   native host Python environment.

Use agxRender for this project's visualization application.
Older agxOSG examples may be consulted for relevant physics APIs,
but retain the project's agxRender application architecture.

Keep model definitions and component configuration in OpenPLX.
Use Python for application setup, execution, control, and ROS
integration as specified by the implementation plan.

Installed examples establish supported syntax and API usage.
The project requirements determine which physical model and behavior
to implement, including native geometry-based AGX Hydrodynamics,
the eight thrusters, camera, IMU, lidar, and AGX Wire tether.

If a reference path is missing, locate its equivalent in the verified
installation and update the reference map. Report any remaining
access or compatibility blocker explicitly.

## Unity development environment

- Unity Editor version: 6000.3.8f1
- Unity project directory: simulation/SMARCUnity
- The official Unity CLI is installed and available as `unity`.
- The official Unity agent skills are installed.
- The Unity Pipeline package is installed in the project.

### Working with Unity

- Use the installed Unity skills when working with Unity.
- Prefer Unity Pipeline when interacting with a running Editor.
- Use `unity pipeline editors` to discover running Editors.
- Use batch mode for automated compilation and testing
  when appropriate.
- Do not launch batch mode if the project is already open.
- Check Unity compilation errors after modifying C# scripts.
- Do not upgrade the Unity Editor or project dependencies
  without explicit permission.
