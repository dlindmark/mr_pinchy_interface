# Native AGX simulator

This directory is reserved for a separate uv-managed host Python application.
The future application will use the natively installed AGX Dynamics 2.50 SDK,
load an OpenPLX model and communicate through native agxROS2. Select its
Python interpreter after checking the requirements of the installed AGX build.

`COLCON_IGNORE` keeps this directory outside ROS workspace discovery. See the
[environment setup](../docs/development.md) and
[draft ROS interface contract](../docs/interface-contract.md).
