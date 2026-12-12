# Basics
Once the vehicle is on, you can access Blueos here http://192.168.32.110/
Then start cockpit and you're good to drive.

# Mavros interface for uplink control
Steps to setup the control of MrPinchy from ROS2.
Launch mavros and set the GCS to ROS:
```
ros2 launch mavros apm.launch fcu_url:=udp-b://0.0.0.0:14550@14550
ros2 param set /mavros/param SYSID_MYGCS 1
```
If you want to drive again from the joystick, set it to 255.
Arm the vehicle:
```
ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool "{value: true}"
```
Run one of the interfaces in mr_pinchy_interface to map a controller output to mavros RC commands. I.e:
```
ros2 run mr_pinchy_interface bluerov2_keyboard_teleop
```

# Video
## To stream the onboard USB cam into ROS2 in your uplink PC, run:
```
ros2 run gscam gscam_node \
  --ros-args \
  -p gscam_config:="udpsrc port=5600 ! application/x-rtp,payload=96 ! rtph264depay ! avdec_h264 ! videoconvert" \
  -p frame_id:=camera \
  -r __ns:=/mr_pinchy/main
```
## To stream the HD payload camera, run in Pinchy:
```
./mavlink-camera-manager-aarch64 --mavlink=udpout:0.0.0.0:14000 --verbose
```
You can then check the stream and camera controls in http://192.168.32.116:6020/

# MR Pinchy Twist Control Suite

ROS 2 Humble nodes for BlueROV velocity control, waypoint tracking, state
estimation, sonar filtering, and RViz visualization.

## Requirements

- ROS 2 Humble with MAVROS, `joy`, `teleop_twist_joy`, and
  `robot_state_publisher`
- `nucleus_driver_ros2` and `waterlinked_sonar_3d15` in the same workspace
- Python 3 packages: NumPy, SciPy, CVXPY, and OSQP

From the workspace root:

```bash
source /opt/ros/humble/setup.zsh
rosdep install --from-paths src --ignore-src -r -y \
  --skip-keys="python3-cvxpy python3-osqp"
python -m pip install cvxpy osqp
colcon build --symlink-install --packages-select mr_pinchy_interface
source install/setup.zsh
```

## Run

Start the hardware interfaces:

```bash
ros2 launch mr_pinchy_interface brov_bringup.launch.py
```

In another terminal, start the EKF, velocity controller, sonar, joystick
teleoperation, and RViz:

```bash
source install/setup.zsh
ros2 launch mr_pinchy_interface start_ctrl.launch.py
```

The launch file above already starts the EKF and velocity controller. To use
keyboard control, keep it running and load the helper in another terminal from
the workspace root:

```bash
source src/mr_pinchy/setup_env.sh
vel_ctrl_keyboard
```

For waypoint control, replace the keyboard command with:

```bash
ros2 run mr_pinchy_interface bluerov2_wp_ctrl
```

Remember to comment out the joystick or keyboard command in the launch file if you want to use waypoint control.

Then send `/goal_pose` from RViz. Use only one command source at a time.

## Conventions

Frame IDs do not use a leading `/`.

| Frame | Convention and use |
| --- | --- |
| `map` | Fixed world frame used by RViz goals and sonar filtering. |
| `mocap` | EKF world/odometry frame; the EKF publishes `mocap -> mr_pinchy/base_link_ekf`. |
| `mr_pinchy/base_link_ekf` | Vehicle body frame in FRD convention: x forward, y right, z down. Odometry twist and low-level control use this frame. |
| `mr_pinchy/base_link_ekf_flu` | ROS body frame in FLU convention: x forward, y left, z up. Keyboard, joystick, and waypoint velocity commands use this frame. |

The EKF publishes a static 180-degree rotation about x between the FRD and FLU
body frames. If `map` and `mocap` are distinct, another node must provide the
`map -> mocap` transform.

## Main topics

| Topic | Purpose |
| --- | --- |
| `/mr_pinchy/cmd_vel` | Stamped velocity command |
| `/mocap/mr_pinchy/odom_ekf` | Filtered odometry |
| `/mavros/manual_control/send` | ArduSub manual-control output |
| `/goal_pose` | Waypoint goal |
| `/sonar_filter/point_cloud` | Filtered sonar cloud |

The controller publishes neutral output when commands or odometry time out, or
when the estimated position leaves its configured tank bounds. Verify frames,
bounds, and gains before arming the vehicle.


## ROS 2 development environment with Docker and Rocker

Use `tools/ros_shell.sh` to start a ROS 2 Humble development container with
access to the host workspace, NVIDIA GPU, and desktop display.

The container is named `pinchy-ros`. The host workspace is mounted at `/ws`.
See [development setup](docs/development.md) for the pinned image and
selected simulation workspace build.

### 1. Host prerequisites

This setup assumes a Linux desktop with:

- [Docker Engine](https://docs.docker.com/engine/install/ubuntu/), configured
  so your user can run Docker commands
  [without `sudo`](https://docs.docker.com/engine/install/linux-postinstall/).
- A working NVIDIA driver.
- The [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html),
  installed and configured for Docker.
- An X11 or XWayland display available to the terminal running Rocker.

Check Docker and GPU access on the **host**:

```bash
docker run --rm hello-world
nvidia-smi
docker run --rm --gpus all ubuntu:22.04 nvidia-smi
```

The Docker test should print its success message. Both `nvidia-smi`
commands should display the GPU information.

### 2. Install Rocker on the host

Choose one installation method.

#### Option A: Install from the ROS apt repository

If the ROS apt repository is already configured on the host:

```bash
sudo apt update
sudo apt install -y python3-rocker xauth
rocker --help
```

#### Option B: Install in a Python virtual environment

Use this option if `python3-rocker` is unavailable through apt. It does
not require a host ROS installation.

```bash
sudo apt update
sudo apt install -y python3-venv xauth

python3 -m venv "$HOME/.venvs/rocker"
source "$HOME/.venvs/rocker/bin/activate"

python -m pip install rocker
rocker --help
```

When using this method, activate the environment in each new host terminal
before running `tools/ros_shell.sh`:

```bash
source "$HOME/.venvs/rocker/bin/activate"
```

The `docker exec` commands below do not require this virtual environment.

### 3. Start the container

Run the following on the **host**, from the repository directory containing
`tools/ros_shell.sh`:

```bash
./tools/build_ros_image.sh
./tools/ros_shell.sh
```

The script uses these defaults:

| Setting | Default |
| --- | --- |
| Host workspace, `PINCHY_WS` | Two directories above this checkout |
| ROS image, `PINCHY_ROS_IMAGE` | `pinchy-ros:humble-dev` |
| Workspace inside the container | `/ws` |
| Container name | `pinchy-ros` |
| ROS domain ID | `0` |
| ROS middleware | `rmw_fastrtps_cpp` |

To explicitly select the workspace for a run:

```bash
PINCHY_WS="$HOME/Projects/colcon_workspaces/smarc_ws" ./tools/ros_shell.sh
```

Adjust that path if your workspace is elsewhere. An existing `PINCHY_WS`
environment variable overrides the default in the script.

The first run may download images and build Rocker's support layers.
Once startup finishes, the terminal is an interactive shell inside the
container.

Enter the mounted workspace:

```bash
cd /ws
```

Keep this original terminal open while using the container.

### 4. Open another shell using the ROS entrypoint

Once `pinchy-ros` is running, open a new **host terminal** and run:

```bash
docker exec -it pinchy-ros /ros_entrypoint.sh bash
```

This opens another shell in the existing container with the base ROS
environment configured.

To start that shell directly in the workspace:

```bash
docker exec -it -w /ws pinchy-ros /ros_entrypoint.sh bash
```

Include the final `bash`. Running `/ros_entrypoint.sh` without a command
does not leave an interactive shell open.

Use this method for additional terminals. Running `tools/ros_shell.sh`
again while `pinchy-ros` is already running will attempt to create another
container with the same name.

You can also run a ROS command directly from the host through the entrypoint:

```bash
docker exec -it pinchy-ros /ros_entrypoint.sh ros2 topic list
```

These commands require an existing, running container. Start it with
`tools/ros_shell.sh` first.

### 5. Test the environment

#### Check ROS, the workspace, and GPU access

Run **inside the container**:

```bash
echo "$ROS_DISTRO"
ros2 --help

cd /ws
ls src/mr_pinchy_interface

nvidia-smi
```

Expected results:

- `ROS_DISTRO` is `humble`.
- `ros2 --help` displays the ROS 2 command-line help.
- The directory listing shows the project files.
- `nvidia-smi` displays the GPU information.

#### Test ROS 2 communication

In a **container shell**, start a talker:

```bash
ros2 run demo_nodes_cpp talker
```

Leave it running. In a second **host terminal**, start a listener in the
same container:

```bash
docker exec -it pinchy-ros \
  /ros_entrypoint.sh ros2 run demo_nodes_py listener
```

The talker should print `Publishing` messages, and the listener should
print matching `I heard` messages.

Press `Ctrl+C` in both terminals to stop the demo nodes.

#### Test the desktop display

Run **inside a container shell**:

```bash
rviz2
```

An RViz window should open on the host desktop. Close the window after
checking it.

This checks the GUI setup separately from the GPU information reported
by `nvidia-smi`.

### 6. Use packages from the workspace

The standard `/ros_entrypoint.sh` configures the base ROS installation.
It does not automatically source the workspace overlay.

After the workspace has been successfully built for ROS 2 Humble in this
environment, run the following **inside each container shell** before
using its packages:

```bash
source /ws/install/setup.bash
```

### 7. Stop and restart the container

To leave a shell:

```bash
exit
```

Exiting an additional shell opened with `docker exec` closes only that
shell.

Exiting the original shell started by `tools/ros_shell.sh` stops the
container. The container is automatically removed on exit, so start a
new one by running:

```bash
./tools/ros_shell.sh
```

Files written under `/ws` remain in the host workspace. Changes made only
inside the container, such as manually installed packages outside `/ws`,
are not retained when the container is removed.

### Troubleshooting

#### The project is missing from `/ws`

Check the host workspace selected by `PINCHY_WS`. For the default layout,
the project should be located at:

```text
$HOME/Projects/colcon_workspaces/smarc_ws/src/mr_pinchy_interface
```

The entire `smarc_ws` directory must be mounted at `/ws`. Make sure the
host path includes `Projects/` if that is where the workspace is stored.

#### `groups: cannot find name for group ID ...`

NVIDIA's container setup can pass host device group IDs into the container
without corresponding group names. This can produce a cosmetic warning
during shell startup.

If the GPU and GUI checks work, no change is needed for this warning.
See the [NVIDIA troubleshooting documentation](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/troubleshooting.html).

#### `No such container` or `container is not running`

Start the container using:

```bash
./tools/ros_shell.sh
```

Then open additional shells using:

```bash
docker exec -it -w /ws pinchy-ros /ros_entrypoint.sh bash
```
