# Development status

## Milestone 1 – ROS development environment

- The checkout started clean on `agx-sim` at
  `a9651fbdadbf620bf84c8629271b0e7b819bc2b7`. Compared with
  `707372c64fcdc870b9d9573900df3b0391cd4bef`, the committed differences are
  a Rocker launcher and README instructions. The nested ROS package,
  including the simulation and RViz launch files, matches the reviewed revision.
- The populated workspace is `~/Projects/colcon_workspaces/smarc_ws`.
  The expected `~/colcon_workspaces/smarc_ws` was empty at inspection.
  The launcher defaults to the workspace containing the checkout.
- Existing source repositories were clean and already pinned. No import or
  checkout change was needed.

| Repository | HEAD |
| --- | --- |
| `bluerov_sitl` | `1b76d9e58ee566d8e30d229441a6e71add26e205` |
| `bluerov_waypoint_rviz_plugin` | `bf42038f86ace1424ef80ac965c3eb174f566c13` |
| `smarc2` | `e69a11042fe493a6a6ff76e9d43db740ca061600` |

The smarc2 ROS-TCP-Endpoint, SMARCUnity and SMARCAssets submodules were
uninitialized. The dependency list came from the
[pinned upstream simulation guide](https://github.com/PinchyFamily/.github/blob/5f1fa9d2522c9afd4eb1dd77285f381cd32d23c5/profile/README.md).

The image built successfully from `osrf/ros:humble-desktop` at
`sha256:fb07245b32187d74350be25323d8ad2f8ca5c25c325759911a1eff2267a49c1e`
using uv 0.11.7. Apt versions are recorded inside the image. UID 1000
imported all five requirements using `/usr/bin/python3` 3.10.12.
`transforms3d` 0.4.2 loaded from
`/usr/local/lib/python3.10/dist-packages/transforms3d/__init__.py`, and an
Euler-to-quaternion call succeeded. All five existing packages built with
symlink installs. The external checkouts stayed clean.

### Verified commands

- `git diff --stat 707372c64fcdc870b9d9573900df3b0391cd4bef HEAD` and
  `git diff 707372c64fcdc870b9d9573900df3b0391cd4bef HEAD -- mr_pinchy_interface`.
- `git -C "../$repo" rev-parse HEAD` and
  `git -C "../$repo" status --short --branch` for each repository in the table.
- `git -C ../smarc2 submodule status -- external_packages/ROS-TCP-Endpoint simulation/SMARCUnity simulation/SMARCAssets`.
- `bash -n tools/build_ros_image.sh tools/ros_shell.sh` and `git diff --check`.
- Ran the following with uv 0.11.7 from the mounted `docker/` directory in
  the pinned Jammy base image. This resolved and hashed 14 packages.

```bash
uv pip compile --no-cache --python /usr/bin/python3 \
  --python-platform x86_64-manylinux_2_35 --only-binary=:all: \
  --generate-hashes --output-file requirements.lock requirements.in
```

The image build log is `/tmp/pinchy-ros-image-final.log` on the host.

```bash
./tools/build_ros_image.sh > /tmp/pinchy-ros-image-final.log 2>&1
```

In the image with the workspace mounted at `/ws` and UID/GID 1000:

```bash
source /opt/ros/humble/setup.bash
cd /ws
/usr/bin/python3 -c 'import numpy, scipy, cvxpy, osqp, transforms3d'
colcon build --symlink-install --packages-select \
  brov_msgs watertank_utils bluerov_sitl bluerov_waypoint_rviz_plugin \
  mr_pinchy_interface
```

The regular-user verification and colcon output are in
`/tmp/pinchy-ros-colcon-stage1.log` on the host.
The installed apt package inventory was exported to
`/tmp/pinchy-ros-apt-versions.tsv` and checked against the Dockerfile's
26 named packages.

```bash
docker run --rm --entrypoint cat pinchy-ros:humble-dev \
  /usr/local/share/pinchy-ros/apt-versions.tsv > /tmp/pinchy-ros-apt-versions.tsv
```

### Open issues

- The default Rocker command reached Docker startup. A pre-existing running
  container already owns the name `pinchy-ros`. The desktop check used a
  temporary launcher copy with the name `pinchy-ros-milestone-check` and
  left the pre-existing container alone.
- The optional `vcs validate` command raised `UnboundLocalError` on the
  hash pins with vcstool 0.3.0-1. Git verified the existing revisions and
  `vcs import --skip-existing` skipped the three existing repositories.
  A fresh network import was unnecessary.

### Rocker desktop verification

As the Rocker user, UID 1000, all five Python imports passed again and
`nvidia-smi` listed the RTX 3060 Laptop GPU. The tank RViz launch opened
its main window on the host X11 display, reported OpenGL 4.6 and connected
on the waypoint plugin namespace. RViz and the state publishers exited
cleanly after SIGINT. The existing URDFs emitted KDL root-link inertia
warnings, and RViz logged AMD DRM warnings during graphics startup.

```bash
# In the Rocker container:
nvidia-smi --query-gpu=name --format=csv,noheader
/usr/bin/python3 -c 'import numpy, scipy, cvxpy, osqp, transforms3d'
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
timeout --signal=INT 12s ros2 launch mr_pinchy_interface bluerov2_tank_rviz.launch.py
# Concurrently on the host:
xwininfo -root -tree
```

See `/tmp/pinchy-ros-rocker-runtime.log`,
`/tmp/pinchy-ros-rviz-window-check.log` and `/tmp/pinchy-ros-rviz-main.log`
on the host. Milestone 2 covers the scaffold and draft interface.

## Milestone 2 – Adapter scaffold and interface draft

- Added the optional `bluerov_agx_adapter` ROS package, installed YAML
  and launch file, [draft interface contract](interface-contract.md), and
  [native AGX application placeholder](../agx_sim/README.md).
  The new package uses `UNLICENSED` metadata pending a project license
  decision.
- Colcon discovered the adapter and excluded `agx_sim`. All six selected
  packages built in the same workspace with UID/GID 1000.
- The standalone launch passed the installed YAML to the process. The
  adapter logged that it is a scaffold, exposed all six expected parameter
  defaults, and exited cleanly on SIGINT. The launch defaulted
  `use_sim_time` to false and accepted the true override. Node inspection
  confirmed the absence of conversion endpoints and dynamic TF publishing.
- The existing launch files matched the starting checkout. The three
  neighboring source repositories stayed clean.

### Verified commands

Run inside the development image with the workspace mounted at `/ws`.

```bash
source /opt/ros/humble/setup.bash
cd /ws
colcon list
colcon build --symlink-install --packages-select \
  brov_msgs watertank_utils bluerov_sitl bluerov_waypoint_rviz_plugin \
  mr_pinchy_interface bluerov_agx_adapter
source /ws/install/setup.bash
ros2 pkg executables bluerov_agx_adapter
ros2 launch bluerov_agx_adapter adapter.launch.py --show-args
ros2 launch bluerov_agx_adapter adapter.launch.py
# In a second sourced shell while the node is running:
ros2 param dump /bluerov_agx_adapter
ros2 node info /bluerov_agx_adapter
# In the launch terminal, after Ctrl+C:
ros2 launch bluerov_agx_adapter adapter.launch.py use_sim_time:=true
# In a second sourced shell, check the override before stopping the launch:
ros2 param dump /bluerov_agx_adapter
vcs import --skip-existing src < src/mr_pinchy_interface/manifests/ros2.repos
```

The launch smoke test sent SIGINT after inspecting each process. The vcstool
command skipped all three existing repositories. The host log is
`/tmp/pinchy-ros-stage2.log`.

### Remaining work

The draft contract records the outstanding command freshness and timeout
behavior, state matching and frame alignment, TF ownership, clock and
pause/reset behavior, and native AGX type and QoS interoperability. The
adapter conversions, vehicle simulation, and native application follow
in later milestones.
