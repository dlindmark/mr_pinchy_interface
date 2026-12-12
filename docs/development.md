# ROS development

The Ubuntu 24.04 host runs Docker, Rocker and, in a later milestone, the native
AGX Dynamics 2.50 Python application. ROS 2 Humble, the adapter and RViz run in
the Ubuntu 22.04 container. The future AGX process and the container
communicate over DDS using host networking. AGX and its license stay on the
host. The stage-1 image and workspace build require neither Unity nor
ROS-TCP-Endpoint.

## Build the image and start Rocker

Run on the host from the Git checkout. The standard checkout path is
`~/colcon_workspaces/smarc_ws/src/mr_pinchy_interface`. The current development
checkout is under `~/Projects/colcon_workspaces/smarc_ws/src/mr_pinchy_interface`.

```bash
./tools/build_ros_image.sh > /tmp/pinchy-ros-image-build.log 2>&1
./tools/ros_shell.sh
```

The launcher uses the workspace two directories above the checkout and mounts
it at `/ws`. Set `PINCHY_WS` to an absolute path to override it.
`PINCHY_ROS_IMAGE` overrides `pinchy-ros:humble-dev`. Rocker runs Bash with the
host user's UID and GID, NVIDIA and X11 access, host networking and IPC,
`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=0` and
`QT_QPA_PLATFORM=xcb`. Keep that shell open. To start another container shell
from the host, use `docker exec -it -w /ws pinchy-ros bash`.

In each container shell, source the ROS underlay. Source the workspace overlay
after a successful build.

```bash
source /opt/ros/humble/setup.bash
cd /ws
# After the build:
source /ws/install/setup.bash
```

## Source dependencies

For a fresh workspace, place this fork at `src/mr_pinchy_interface`, start
the container, then import the [pinned manifest](../manifests/ros2.repos)
using the vcstool installed in the image.

```bash
cd /ws
vcs import src < src/mr_pinchy_interface/manifests/ros2.repos
```

For an existing workspace, check revisions and local changes before importing.

```bash
cd /ws
for repo in bluerov_sitl bluerov_waypoint_rviz_plugin smarc2; do
  printf '\n%s\n' "$repo"
  git -C "src/$repo" rev-parse --show-toplevel
  git -C "src/$repo" rev-parse HEAD
  git -C "src/$repo" status --short --branch
done
```

Compare HEADs to the manifest. In a partially populated workspace, run
`vcs import --skip-existing src < src/mr_pinchy_interface/manifests/ros2.repos`
to fill in missing repositories and recheck the revisions. Preserve work in
existing checkouts. Leave smarc2 submodules uninitialized for this workflow.

## Build and check the workspace

Run inside the container as the regular user.

```bash
source /opt/ros/humble/setup.bash
cd /ws
colcon build --symlink-install --packages-select \
  brov_msgs watertank_utils bluerov_sitl bluerov_waypoint_rviz_plugin \
  mr_pinchy_interface bluerov_agx_adapter > /tmp/pinchy-ros-colcon.log 2>&1
source /ws/install/setup.bash

/usr/bin/python3 - <<'PY'
import sys
import cvxpy, numpy, osqp, scipy, transforms3d

print(sys.executable, sys.version)
for module in (numpy, scipy, cvxpy, osqp, transforms3d):
    print(module.__name__, module.__version__, module.__file__)
from transforms3d.euler import euler2quat
assert euler2quat(0, 0, 0)[0] == 1
PY
```

The selected smarc2 packages are `messages/brov_msgs` and
`external_equipment/tank/watertank_utils`. The Dockerfile installs the
simulation build dependencies directly. A whole-tree rosdep install would
pull in dependencies for unrelated hardware. The existing
`bluerov2_sim_bringup.launch.py` starts the Unity bridge unconditionally.
Use the standalone checks for this milestone.

Start the installed adapter in a sourced container shell.

```bash
ros2 launch bluerov_agx_adapter adapter.launch.py
```

In another container shell, inspect the node and its defaults.

```bash
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 param dump /bluerov_agx_adapter
```

Expect the scaffold log, the six configured adapter parameters and
`use_sim_time: false`. Use Ctrl+C in the launch terminal to stop it.
See the [draft interface contract](interface-contract.md) for the planned
data flow.

With X11 or XWayland access through Rocker, open RViz in a container shell.

```bash
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
rviz2
# Or open the tank configuration and waypoint plugin:
ros2 launch mr_pinchy_interface bluerov2_tank_rviz.launch.py
```

## Reproducibility

External sources use commit pins. The image pins the ROS base digest and
uv version. The Python lock records exact versions and hashes for x86-64
Jammy with distro Python 3.10. uv installs the wheels system-wide alongside
the ROS/apt packages using `/usr/bin/python3`. The pip-installed
`transforms3d>=0.4` must take precedence over Jammy's 0.3.1, which uses
NumPy's removed `np.float` alias. See the [pinned upstream simulation guide](https://github.com/PinchyFamily/.github/blob/5f1fa9d2522c9afd4eb1dd77285f381cd32d23c5/profile/README.md).

The lock retains Jammy's setuptools 59.6.0. OSQP pulls setuptools in as a
dependency, and the Humble image's colcon uses the legacy `develop --editable`
command for Python symlink installs. [Setuptools release history](https://setuptools.pypa.io/en/latest/history.html#v80-0-0)

The apt repositories are mutable. Each image build records the installed
apt package names and versions in `/usr/local/share/pinchy-ros/apt-versions.tsv`.
To save a copy on the host:

```bash
docker run --rm --entrypoint cat pinchy-ros:humble-dev \
  /usr/local/share/pinchy-ros/apt-versions.tsv > /tmp/pinchy-ros-apt-versions.tsv
```

When intentionally changing the Python requirements, regenerate the lock
with uv 0.11.7 from the `docker/` directory in an x86-64 Jammy environment
with uv and `/usr/bin/python3` available, then rebuild the image.

```bash
uv pip compile --no-cache --python /usr/bin/python3 \
  --python-platform x86_64-manylinux_2_35 --only-binary=:all: \
  --generate-hashes --output-file requirements.lock requirements.in
```
