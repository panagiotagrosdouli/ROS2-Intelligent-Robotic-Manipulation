# ROS 2 Intelligent Robotic Manipulation

An incremental research and engineering workspace for vision-guided manipulation with a six-axis arm, RGB-D perception, MoveIt 2, Gazebo Harmonic and ROS 2 control.

> **Project status:** CI built all ten ROS packages and ran a headless Gazebo smoke test. The arm spawned, all three controllers activated, all eight joint states and `world -> tool0` TF were observed, and a controller trajectory measured 0.098666 rad joint displacement with 0.001334 rad final error. MoveIt startup and OMPL planning are verified; the first generated trajectory was rejected by the arm controller. The goal rejection is being diagnosed in [CI](https://github.com/panagiotagrosdouli/ROS2-Intelligent-Robotic-Manipulation/actions). Autonomous object detection and pick-and-place are not implemented. No successful grasp, benchmark, screenshot or video is claimed. See [implementation status](docs/IMPLEMENTATION_STATUS.md) for run links and verified commands.

## What is implemented now

- A newly designed, primitive-geometry six-revolute-axis arm and two-jaw gripper in Xacro. It has joint bounds, inertial and collision geometry, and matching SRDF groups.
- `ros2_control` position interfaces and joint state, arm trajectory and gripper trajectory controller configuration.
- A Gazebo Harmonic world with a table and physically simulated box. CI verified Gazebo startup, model insertion, three active controllers, all eight joint states, simulation clock, a TF lookup and measured arm trajectory execution.
- MoveIt 2 configuration for the same joint names, KDL kinematics and OMPL planner profiles for RRTConnect, RRTstar and PRM.
- C++17/Eigen and NumPy reference implementations for FK, the geometric Jacobian, finite-difference comparison, a conservative 1.03 m reach upper bound, singularity diagnostics and rotation-matrix-to-quaternion conversion.
- A custom `Manipulate` action definition and a benchmark CSV summarizer that refuses missing columns and reports only supplied trial rows.
- Offline tests and GitHub Actions configured for a ROS 2 Docker build, package tests and a headless Gazebo/MoveIt runtime smoke. Runtime verifies Gazebo, controllers, clock, TF, controller trajectory execution, MoveIt startup and OMPL planning. MoveIt trajectory execution remains blocked by a rejected controller goal.

The main branch of the reference repository was an initialization README. Its `feature/complete-intelligent-arm-framework` branch contains a tested four-DOF mathematical core. This repository is independently structured and adapts the focus to a six-DOF ROS 2 arm; no code has been added to the reference repository.

## Not implemented yet

RGB-D camera drivers/calibration, point-cloud segmentation and pose estimation, a grasp candidate generator, MoveIt planning-scene integration, Cartesian approach/retreat, a MoveIt Task Constructor task, the C++ manipulation action server, grasp verification/recovery, learned or uncertainty-aware ranking, experiment execution and generated results are later milestones. Package names and interfaces exist where useful, but they are not evidence of those features being complete.

The box in the SDF is a real Gazebo rigid body. There is no artificial object attachment or claim that the current project grasps it.

## Workspace layout

```text
ros2_ws/src/
├── intelligent_arm_description       # URDF/Xacro, SRDF, RViz
├── intelligent_arm_bringup           # controller config and display launch
├── intelligent_arm_gazebo             # world and simulation launch
├── intelligent_arm_moveit_config      # MoveIt, KDL, OMPL configuration
├── intelligent_arm_interfaces         # Manipulate action and perception messages
├── intelligent_arm_perception         # planned RGB-D pipeline
├── intelligent_arm_grasp_planner      # C++17/Eigen + Python kinematics; grasp ranking planned
├── intelligent_arm_task_constructor  # planned MTC stages
├── intelligent_arm_controller        # planned C++ manipulation action server
└── intelligent_arm_benchmark          # measured-run CSV report utility
```

## Requirements

- Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic
- `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-ros2-controllers`
- MoveIt 2 Jazzy packages and `ros-jazzy-moveit-task-constructor-core` for later milestones
- `python3-numpy`, `python3-pytest`, `colcon`

Install ROS dependencies with `rosdep` after sourcing Jazzy:

```bash
sudo apt update
sudo apt install python3-rosdep python3-colcon-common-extensions
sudo rosdep init  # only on a fresh machine
rosdep update
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --symlink-install
source install/setup.bash
```

## Run the initial simulation baseline

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch intelligent_arm_gazebo simulation.launch.py
```

The headless CI runtime has verified Gazebo Harmonic startup, robot insertion, active joint-state/trajectory controllers, `/clock`, and a measured arm trajectory. For an interactive run, inspect controllers and state with:

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
```

The MoveIt launch is configured to start `move_group` and RViz but assumes simulation controllers are already available:

```bash
ros2 launch intelligent_arm_moveit_config move_group.launch.py
```

## Offline reference checks

```bash
python3 -m pip install numpy pytest
python3 -m pytest -q
```

The FK and Jacobian are tied to the six joint axes and joint-origin offsets in the Xacro. The conservative reach bound is an upper bound, not a reachable-set characterization. The singularity threshold is a diagnostic convention, not a safety certification. KDL in MoveIt is the configured runtime kinematics solver; the NumPy reference should be compared against KDL once ROS 2 is available.

## Experiments and reporting

No benchmark data is included. To report actual recorded runs, create a CSV with `trial_id,pick_success,grasp_success,planning_latency_sec,execution_time_sec,collision,recovery_success,position_error_m`, then run:

```bash
python3 ros2_ws/src/intelligent_arm_benchmark/scripts/summarize_trials.py measured_trials.csv --output report.json
```

The summary uses only CSV rows. Reproducible randomization, per-planner comparisons, confidence intervals, pose uncertainty experiments and plot generation are pending until trial execution is implemented.

## Development roadmap

See [docs/IMPLEMENTATION_STATUS.md](docs/IMPLEMENTATION_STATUS.md) for phase gates and unverified items. The intended order is simulation/controller validation, model/math validation against KDL, geometric perception, MoveIt collision-scene tests, pick-and-place execution, failure recovery, then uncertainty-aware research and measured experiments.

## Licensing

The project-authored model and software are licensed under BSD-3-Clause. The robot uses primitive geometry authored in this repository; it does not redistribute vendor CAD or meshes. See [LICENSE](LICENSE).
