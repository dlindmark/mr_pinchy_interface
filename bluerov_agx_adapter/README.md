# BlueROV2 Heavy AGX adapter

This optional ROS 2 Humble package starts a standalone `rclpy` node,
loads the installed `config/adapter.yaml` and declares the proposed
adapter parameters. Message conversion is a later milestone.

After building and sourcing the ROS workspace in the container:

```bash
ros2 launch bluerov_agx_adapter adapter.launch.py
```

In another sourced shell, run `ros2 param dump /bluerov_agx_adapter` to see
the parameters. Press Ctrl+C in the launch terminal to stop the node.
`use_sim_time` defaults to `false`. Dynamic TF is disabled.

Add `mavros_msgs`, `std_msgs`, `geometry_msgs`, `nav_msgs` and `tf2_ros`
to the package manifest as the implementation starts using them. See the
[draft interface contract](../docs/interface-contract.md) and
[development setup](../docs/development.md).
