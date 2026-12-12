# Native AGX simulator

This directory is reserved for a separate uv-managed host Python application.
The future application will use the natively installed AGX Dynamics 2.50 SDK,
load an OpenPLX model and communicate through native agxROS2. Select its
Python interpreter after checking the requirements of the installed AGX build.

`COLCON_IGNORE` keeps this directory outside ROS workspace discovery. See the
[environment setup](../docs/development.md) and
[draft ROS interface contract](../docs/interface-contract.md). The
[AGX reference map](../docs/agx-reference-map.md) records the verified host
SDK, Python setup, implementation references and smoke checks.

## Vehicle model

**The BlueROV2 Heavy simulation model will be authored directly in OpenPLX.**
Follow the installed OpenPLX examples in the [AGX reference map](../docs/agx-reference-map.md)
for model composition, physical and visual geometry, mass properties, and
attachments. Reuse the repository's existing meshes for the vehicle visuals.

Define component geometry for native AGX buoyancy and drag, tank contact
geometry, mass properties, eight thruster
mounts, camera/IMU/lidar mounts, and the wire tether attachment. Check mesh
scales and transforms against the ROS description, and verify thruster
positions and axes against the Gazebo SDF and motor order against the pinned
SITL mixer. Use the SDF buoyancy box as a reference for the previous model's
intended displacement. [ROS Xacro](../mr_pinchy_interface/urdf/bluerov2_heavy.urdf.xacro)
and [Gazebo SDF](../mr_pinchy_interface/urdf/bluerov2_heavy/model.sdf).

OpenPLX can also import an expanded URDF and extend it in memory. This can
speed up a visual prototype and reuse an existing articulated model's
links, joints, and inertia. Pinchy's Xacro has one link with visuals,
collision, and inertia. Importing it would require resolving its
`package://` mesh paths on the AGX host and still leave the underwater
geometry, thrusters, sensors, and tether to author. Direct authoring
requires checking shared dimensions and frames as the ROS and AGX
descriptions evolve. The installed SDK shows the import workflow in
`data/openplx/tutorials/t03-urdf-robot-modeling/README.md`.
