# MATLAB <-> ROS 2 Integration — Six-Axis Robot Arm

![MATLAB](https://img.shields.io/badge/MATLAB-R2026a-blue)
![ROS 2](https://img.shields.io/badge/ROS_2-Humble-blue)
![Toolbox](https://img.shields.io/badge/Toolbox-ROS_System-blue)
![License](https://img.shields.io/badge/License-MIT-green)
![Platform](https://img.shields.io/badge/Platform-Linux-lightgrey)
![Status](https://img.shields.io/badge/Status-Complete-brightgreen)

A bridge project connecting a **MATLAB six-axis inverse kinematics and trajectory planner** with a **ROS 2 Humble / MoveIt 2** simulation. MATLAB computes full joint trajectories and streams them to the simulated arm via `/joint_states`.

> **Part of a 3-project portfolio:** this integration composes
> [matlab_6axis_robot_arm](https://github.com/Awande07/matlab_6axis_robot_arm) (IK & planning)
> and [ros2-6axis-robot-arm](https://github.com/Awande07/ros2-6axis-robot-arm) (ROS 2 / MoveIt 2).

## Project Showcase

| MATLAB Trajectory Stream | ROS 2 State Verification |
| :---: | :---: |
| ![Pick and place summary](docs/images/pickAndPlaceROS2-stream.png) | ![ROS 2 terminal verification](docs/images/container_pickAndplaceROS2.png) |
| *MATLAB streams a 241-point (8s) pick-and-place trajectory* | *`move_group` confirms adoption of the final state* |

## Architecture
┌───────────────────────────┐      /joint_states      ┌───────────────────────────┐
│   MATLAB (Host)           │  ─────────────────────▶ │   ROS 2 Humble (Docker)   │
│                           │      Fast DDS (UDP)     │                           │
│  • DH parameters          │                         │  • move_group (MoveIt 2)  │
│  • Inverse kinematics     │                         │  • robot_state_publisher  │
│  • Quintic trajectories   │                         │  • OMPL planning pipeline │
│  • 241-point pick & place │                         │  • six_axis_arm URDF      │
└───────────────────────────┘                         └───────────────────────────┘
                                                                │
                                                                ▼
                                                      Simulated 6-axis arm


## Project Overview

| Feature | Status | Description |
| :--- | :--- | :--- |
| **Connection** | Complete | MATLAB node <-> ROS 2 `/joint_states` via Fast DDS UDP profile |
| **Single Goal** | Complete | Send one joint target and verify adoption |
| **Trajectory** | Complete | Stream N×6 trajectory at configurable rate with timing checks |
| **Pick & Place** | Complete | Full 241-point, 8-second pick-and-place sequence |
| **Verification** | Complete | Two-sided: MATLAB `finalPosition` + `move_group` state |
| **Visualization** | Coming Soon | Local MATLAB animation alongside ROS 2 stream |

##  Critical Fix: Fast DDS Shared Memory Isolation

**The hardest part of this integration was not the code, it was the transport.**

MATLAB (host) and ROS 2 (Docker container with `--network=host` but `IpcMode=private`) shared DDS discovery over UDP, but **data delivery silently failed**. Fast DDS defaults to shared memory (SHM) for same-host transport, and the container's `/dev/shm` is isolated from the host's `/dev/shm`. Discovery succeeds, data is dropped, and no error is logged anywhere.

**The fix:** a UDP-only Fast DDS profile applied on **both sides** via `FASTRTPS_DEFAULT_PROFILES_FILE`. See `ros2/fastdds_udp.xml`.

bash
## Container, before launching ROS 2:
export FASTRTPS_DEFAULT_PROFILES_FILE=/workspaces/ros2_ws/fastdds_udp.xml

matlab

% MATLAB, before creating any ROS 2 node:

setenv('FASTRTPS_DEFAULT_PROFILES_FILE', '/home/awande/ros2_ws/fastdds_udp.xml');

This is the single most important configuration detail in the project. Without it, /joint_states looks alive (Publisher count: 1) but move_group never receives anything.

## Quick Start
Prerequisites

    ROS 2 Humble in a Docker container (osrf/ros:humble-desktop-full)

    ros2_advanced package built (ros2-6axis-robot-arm)

    MATLAB R2026a with ROS Toolbox

    The old MATLAB project cloned at ~/Documents/matlab_6axis_robot_arm

## 1. Launch ROS 2 in the container

bash

sudo docker start ros2

sudo docker exec -it ros2 bash

source /opt/ros/humble/setup.bash

source /workspaces/ros2_ws/install/setup.bash

export FASTRTPS_DEFAULT_PROFILES_FILE=/workspaces/ros2_ws/fastdds_udp.xml

ros2 launch ros2_advanced six_axis_moveit.launch.py

Wait for You can start planning now!.

## 2. Connect from MATLAB

matlab

cd('/home/awande/Documents/matlab_ros2_integration/matlab')

ros = connectROS2();

## 3. Send a single joint goal

matlab

ok = sendJointGoal(ros, [0.5, 0.2, 0.1, 0.0, 0.0, 0.0], 'NumSends', 80);

## 4. Stream a full trajectory

matlab

traj = [0 0 0 0 0 0; 0.5 0.2 0.1 0 0 0; 1.0 0.4 0.2 0 0 0];

result = sendTrajectory(ros, traj, 'RateHz', 50);

## 5. Run the full pick-and-place demo

matlab

result = pickAndPlaceROS2(ros, 'Mode', 'stream');

Expected: 241 messages streamed in ~5.5 seconds, success: true.

## 6. Verify adoption in the container

bash

ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene \
  "{components: {components: 2}}" | grep -o "position=\[[^]]*\]"

Expected: position= [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] (or float-epsilon equivalent).

## Repository Structure

matlab_ros2_integration/

├── matlab/

│   ├── connectROS2.m        # Node + publisher + Fast DDS profile setup

│   ├── sendJointGoal.m      # Stream one target with timing verification

│   ├── sendTrajectory.m     # Stream N×6 trajectory at configurable rate

│   └── pickAndPlaceROS2.m   # Full 9-waypoint pick-and-place demo

├── ros2/

│   └── fastdds_udp.xml      # Critical: UDP-only Fast DDS profile

├── docs/images/             # Screenshots (see Gallery below)

├── README.md

├── .gitignore

└── LICENSE

## Gallery

Additional screenshots of each milestone (click to view full size):

Connection	Topic Info	sendJointGoal	sendTrajectory

| Connection | Topic Info | sendJointGoal | sendTrajectory |
| :---: | :---: | :---: | :---: |
| ![connect](docs/images/Screenshot%20from%202026-12-09%2017-54-55.png) | ![topic](docs/images/Screenshot%20from%202026-12-09%2017-59-12.png) | ![goal](docs/images/Screenshot%20from%202026-12-10%2010-09-03.png) | ![traj](docs/images/Screenshot%20from%202026-12-10%2010-35-19.png) |

##  Known Limitations

- **MATLAB cannot read MoveIt state.** ROS Toolbox does not ship `moveit_msgs`, so `/get_planning_scene` must be queried from the container CLI. A future enhancement could add a ROS 2 Python bridge that republishes MoveIt state on a standard message type MATLAB can read.
- **`sequence size exceeds remaining buffer`** appears frequently in the Fast DDS UDP log. This is a known cosmetic warning, not a failure — the messages are still delivered and adopted by `move_group`.

##  Skills Demonstrated

This project bridges the gap between high-level mathematical planning and low-level robotic execution. It demonstrates the following industry-relevant skills:

| Skill Category | Specific Skills Demonstrated |
| :--- | :--- |
| **Middleware & DDS** | **Fast DDS Architecture:** Diagnosed and resolved a silent data-drop caused by Shared Memory (SHM) isolation between a host and a Docker container. Configured custom XML profiles (UDP-only transport) to force inter-process communication. |
| **Robotics Integration** | **Cross-Platform Bridging:** Connected MATLAB's Robotics System Toolbox to ROS 2 Humble. Demonstrated deep understanding of ROS 2 QoS, topic discovery, and the `move_group` state monitor. |
| **Software Engineering** | **Defensive Programming:** Engineered robust MATLAB wrappers (`sendTrajectory`, `sendJointGoal`) with timing-verification guardrails to prevent silent `send()` failures over the network. |
| **DevOps & Environment** | **Containerized Development:** Managed ROS 2 inside Docker, handling network topology (`--network=host`), X11 display constraints, and cross-OS filesystem permissions. |
| **Control Systems** | **Trajectory Execution:** Streamed a 241-point, 8-second kinematic trajectory at a stable 50 Hz, verifying end-to-end state adoption by the ROS 2 motion planner. |
| **Mathematical Modeling** | **Kinematics to Execution:** Bridged MATLAB's Denavit-Hartenberg (DH) parameterized inverse kinematics and quintic trajectory generation directly to ROS 2 joint state messages. |
| **Debugging & Diagnostics** | **Systematic Troubleshooting:** Utilized ROS 2 CLI tools and Python `rclpy` scripts to isolate data transport failures, proving that "discovery" does not equal "data delivery" in DDS. |

## License

MIT — see LICENSE.

 ##  Author

**Awande Lindani Gcabashé** — [@Awande07](https://github.com/Awande07) | awandelindani07@gmail.com

[![GitHub](https://img.shields.io/badge/GitHub-Awande07-181717?style=for-the-badge&logo=github)](https://github.com/Awande07)
[![LinkedIn](https://img.shields.io/badge/LinkedIn-Awande%20Gcabash%C3%A9-0A66C2?style=for-the-badge&logo=linkedin)](https://www.linkedin.com/in/awande-gcabash%C3%A9)

- BSc Applied Mathematics & Computer Science student (independent robotics & data science portfolio)
- Robotics Technician (1 year experience)
- Python & MATLAB developer
- Data Science & Robotics dual-track

**About this project:** Built entirely from scratch — no tutors, no lab equipment, no physical robot — using university-provided MATLAB licenses. Demonstrates that mastering complex, industry-standard robotic architectures (ROS 2, MoveIt 2, DDS) is possible through self-directed learning.

## Acknowledgments

    University of South Africa - Applied Mathematics and Computer Science

    MathWorks - MATLAB and Robotics System Toolbox

    ROS 2 Community - Open-source robotics framework

    GitHub - Version control and collaboration
