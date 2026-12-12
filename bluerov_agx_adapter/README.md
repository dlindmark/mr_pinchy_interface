# BlueROV2 Heavy AGX adapter

This optional ROS 2 Humble package connects motor PWM and ground-truth
odometry between the native AGX process and the controller. It copies
valid motor-ordered `RCIn` values to the native command topic and
publishes odometry from timestamp-matched pose and twist messages.

After building and sourcing the ROS workspace in the container:

```bash
ros2 launch bluerov_agx_adapter adapter.launch.py
```

The standalone adapter defaults to wall time and leaves dynamic TF off.
The [AGX bringup commands](../agx_sim/README.md#drive-with-sitl-and-rviz)
start the adapter with vehicle TF, SITL and the velocity backend.
See the [interface contract](../docs/interface-contract.md) for topic,
state pairing and command freshness rules.
