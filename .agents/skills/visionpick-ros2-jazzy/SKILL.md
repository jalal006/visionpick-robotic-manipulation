---
name: visionpick-ros2-jazzy
description: Diagnose VisionPick workspace setup, package discovery, ROS domain isolation, and live Jazzy interfaces in WSL.
---

# ROS 2 Jazzy in VisionPick

Use the WSL checkout and shell setup in the root `AGENTS.md`. `scripts/common.sh` sources `/opt/ros/jazzy/setup.bash` and sets defaults for `ROS_DOMAIN_ID=73` and `GZ_PARTITION=visionpick_m1`. Check for inherited overrides in each terminal if one client cannot see the other's stack.

Run `bash scripts/check_environment.sh` to audit installed binaries, ROS packages and the selected domain. For a GUI launch with RViz, use `bash scripts/check_ros_interfaces.sh` to inspect controller and MoveIt interfaces. On a server-only launch, use `ros2 control list_controllers -c /controller_manager` and `ros2 action list -t`. The full audit also queries the GUI-only RViz node. Trace package resolution with `ros2 pkg prefix ur_simulation_gz` or `ros2 pkg prefix ur_moveit_config`. Preserve the system binary installation and the existing project launch wrappers. Consult `docs/ENVIRONMENT.md` for WSLg and shutdown limitations.
