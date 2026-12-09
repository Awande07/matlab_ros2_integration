# MATLAB ↔ ROS 2 Integration — Six-Axis Robot Arm

A bridge project connecting **MATLAB** (IK/trajectory planning) with **ROS 2 MoveIt 2** (planning/visualization), driving a simulated six-axis robotic arm via `/joint_states`.

This project **composes** two existing projects:

- [`matlab_6axis_robot_arm`](https://github.com/Awande07/matlab_6axis_robot_arm) — DH model, FK, numerical IK, quintic trajectory planning, pick-and-place
- [`ros2-6axis-robot-arm`](https://github.com/Awande07/ros2-6axis-robot-arm) — ROS 2 Humble / MoveIt 2 simulation of the six-axis arm (`ros2_advanced` package)

## Status

🚧 **Phase 2 in progress** — building the MATLAB bridge scripts.

| Phase | Description | Status |
|---|---|---|
| 1 | MATLAB ↔ ROS 2 connection (publish `/joint_states`, move_group adopts) | ✅ Complete |
| 2 | Bridge scripts (`connectROS2`, `sendJointGoal`, `sendTrajectory`, `pickAndPlaceROS2`) | 🚧 In progress |
| 3 | Full pick-and-place demo streaming from MATLAB to ROS 2 | ⏳ Planned |

## Repository Structure
matlab_ros2_integration/
├── matlab/ # MATLAB bridge scripts
│ ├── connectROS2.m
│ ├── sendJointGoal.m
│ ├── sendTrajectory.m
│ └── pickAndPlaceROS2.m
├── ros2/ # Fast DDS profile (UDP-only, for host↔container interop)
│ └── fastdds_udp.xml
├── launch/ # (optional integration-specific launch files)
├── docs/images/ # Screenshots for this README
├── README.md
├── .gitignore
└── LICENSE

## Critical Fix — Fast DDS Shared Memory

Phase 1 discovered that **Fast DDS shared memory (SHM) transport is isolated between the host and the Docker container** (container runs with `IpcMode=private`). Discovery works over UDP, but data delivery silently fails. The fix is a UDP-only Fast DDS profile applied on **both** sides via `FASTRTPS_DEFAULT_PROFILES_FILE`:

- **Container:** `export FASTRTPS_DEFAULT_PROFILES_FILE=/workspaces/ros2_ws/fastdds_udp.xml` before launching ROS 2
- **MATLAB:** `setenv('FASTRTPS_DEFAULT_PROFILES_FILE', '/home/awande/ros2_ws/fastdds_udp.xml')` **before** creating `ros2node`

See `ros2/fastdds_udp.xml` for the profile.

## Prerequisites

- ROS 2 Humble (in Docker container) with the `ros2_advanced` package built
- MATLAB R2026a with ROS Toolbox
- The two dependency projects cloned locally:
  - `matlab_6axis_robot_arm` at `~/Documents/matlab_6axis_robot_arm`
  - `ros2-6axis-robot-arm` at `~/ros2_ws`

## Author

Awande Lindani Gcabashé — [@Awande07](https://github.com/Awande07)
