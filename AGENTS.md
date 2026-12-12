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
