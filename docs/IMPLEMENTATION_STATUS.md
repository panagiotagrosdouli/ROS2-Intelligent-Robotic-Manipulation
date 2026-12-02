# Engineering audit and implementation status

This audit reflects source at commit `080eb4d` plus the perception test-discovery fix and audit updates now awaiting CI. It separates source-level implementation from execution evidence. A package directory, message definition or launch file is not counted as a working feature unless its behavior was exercised.

## 1. Fully implemented components

“Fully implemented” here means the component’s stated, bounded function exists in source; it does not imply ROS runtime validation.

- Python six-axis forward kinematics, geometric Jacobian, finite-difference Jacobian, reach upper bound, spatial-Jacobian condition diagnostic and rotation-matrix-to-quaternion conversion in `intelligent_arm_grasp_planner`.
- C++17/Eigen implementation of the same FK/Jacobian/diagnostic core and three GTest cases. It compiled at `211528c`; all three GTest cases passed in the ROS Docker run at `0a74bb5` after fixing a dangling Eigen expression in the test.
- CSV summarizer that validates required columns and reports only rows present in the input; it does not synthesize trials or metrics.
- Offline model-invariant checks for controller joint membership, URDF/Python position-limit agreement, inward gripper motion, SRDF open/closed state values, and identical SRDF copies.
- ROS interface definitions: `Manipulate.action`, `DetectedObject.msg`, and `ResetScene.srv`. These define types only; they do not create running servers or publishers.
- Source-level model files, planning/controller configuration and launch descriptions are authored. Their integrated behavior is listed as partial or unverified below.

## 2. Successfully tested components

Verified in the current local working tree and latest offline CI at `080eb4d`:

- `python3 -m unittest discover -s tests -v`: **14 tests passed**, including checks that all ten requested package manifests/build files exist and that MoveIt installs its referenced robot description.
- `python3 scripts/validate_workspace.py`: package XML, Xacro/SRDF/SDF XML syntax and ROS YAML parse checks passed.
- `python3 -m compileall -q ros2_ws/src scripts tests`: Python syntax compilation passed.
- `bash -n scripts/smoke_gazebo.sh`: shell syntax passed.
- GitHub Actions offline job at `080eb4d`: `unittest`, `pytest` (15 tests, including the perception import smoke test), and XML/YAML validation all passed.

Verified remotely:

- GitHub Actions offline job, including `unittest`, `pytest`, and XML/YAML validation, passed at commit `84662be`.
- The ROS Docker job at `84662be` found a GTest macro compile error, fixed at `eb20458`. At `211528c`, `colcon build` compiled all ten packages. Its `colcon test` then failed: one C++ test held an Eigen expression referring to a temporary matrix, and the perception scaffold registered no tests. At `0a74bb5`, after fixing the Eigen expression, the C++ GTest binary passed all three cases. The package test still was not discovered because it was in `test/`; the import smoke test now follows the `ament_python` `tests/` layout and declares pytest test dependencies. At `0a74bb5`, offline pytest also found a missing source path; that path is inserted explicitly and the offline job at `080eb4d` passed. The newest test-layout fix awaits `colcon test`. CI streams CTest output. No full ROS test-suite or simulator smoke success is claimed.

Not yet verified: complete `colcon test` suite after correcting perception test discovery, Xacro expansion, MoveIt configuration launch, complete Docker image build, Gazebo startup, controller activation, `/joint_states` smoke test, or the `/get_planning_scene` smoke check. `colcon build` for all ten packages passed at `211528c`.

## 3. Partially implemented components

| Component/package | Source actually present | Missing behavior or validation |
|---|---|---|
| `intelligent_arm_description` | Primitive-geometry six-axis URDF/Xacro, joint and gripper limits, inertials, collisions, SRDF groups/states | Xacro expansion and URDF/SRDF model loading have not yet passed the ROS build job; geometry is not calibrated to a commercial arm |
| `intelligent_arm_bringup` | Controller parameters and a display launch | GUI launch untested; no hardware bringup or safety layer |
| `intelligent_arm_gazebo` | SDF table and falling/gravity-enabled box; launch starts Gazebo, robot_state_publisher, entity spawn, controller spawners; headless mode added | Gazebo startup, model insertion, controller readiness and simulated `/joint_states` await the Docker smoke run; no RGB-D camera sensor is present |
| `intelligent_arm_moveit_config` | ROS package manifest/build rules, installed shared URDF, SRDF, KDL plugin selection, OMPL profiles, controller mapping and MoveGroup/RViz launch | MoveIt configuration loading and launch remain unverified; no planning-scene object synchronization, no MoveIt plan/execute run, no collision rejection test, no verified trajectory execution |
| `intelligent_arm_grasp_planner` | Kinematics reference only | No grasp candidate generation/ranking, IK solver, uncertainty model, feasibility scoring, or ROS node |
| `intelligent_arm_interfaces` | Action/message/service definitions | No node implements `Manipulate`, publishes `DetectedObject`, or serves `ResetScene` |
| `intelligent_arm_benchmark` | Scenario YAML and CSV summary script | No runner, data logger, planner comparison harness, plots, or measured experiment results |
| Docker and GitHub Actions | Dockerfile builds workspace/tests and CI includes a headless Gazebo smoke script | The corrected Docker image and smoke script have not yet completed successfully; base image and apt dependencies are not version-pinned for bit-for-bit reproducibility |

## 4. Unverified components and runtime graph audit

The local environment has no `colcon`, `ros2`, `gz`, `docker`, `xacro`, `pytest`, or `/opt/ros` installation. It has a C++ compiler, but no Eigen headers. Therefore the ROS/Gazebo/C++ paths cannot be executed locally.

### Packages

All ten requested package names exist. Several are metadata-only at present:

- `intelligent_arm_controller`: empty CMake package; no C++ source or action server.
- `intelligent_arm_task_constructor`: empty CMake package; no MTC stages.
- `intelligent_arm_perception`: Python package marker and import smoke test only; no node implementation.
- `intelligent_arm_grasp_planner`: FK/Jacobian library only; despite the package name, no grasp planner exists.

### Topics, services, actions, and TF

- Intended simulator/runtime topics: `/robot_description`, `/joint_states`, `/tf`, and `/tf_static`.
- The three ros2_control controllers are configured to provide `joint_state_broadcaster`, `arm_controller`, and `gripper_controller`. If activated, trajectory actions are expected at `/arm_controller/follow_joint_trajectory` and `/gripper_controller/follow_joint_trajectory`.
- `robot_state_publisher` is configured in the simulation launch. The fixed `world_to_base` joint and movable links should produce the model TF tree. This topic/frame behavior is not yet verified in Gazebo.
- The `Manipulate` action type exists, but there is no `/manipulate` action server. `ResetScene` has no service server. `DetectedObject` has no publisher or subscriber. The MoveIt launch uses `moveit_ros_move_group` and has a `use_rviz` switch.
- No RGB, depth, camera-info, point-cloud, object-pose, collision-object, planning-scene, cancellation, or grasp-verification topics/services/actions are implemented.
- Model frames authored: `world`, `base_link`, six arm links, `tool0`, `gripper_base`, and two finger links. There is no `camera_link`, camera optical frame, object TF frame, or perception-to-world TF path.

### Launch files

- `intelligent_arm_bringup/display.launch.py`: starts robot_state_publisher, joint_state_publisher GUI, RViz. Unverified.
- `intelligent_arm_gazebo/simulation.launch.py`: starts Gazebo, robot_state_publisher, spawns the robot, then spawns the state and trajectory controllers; can disable RViz and request headless Gazebo. The smoke script checks controller activity, all eight joint names in `/joint_states`, then starts MoveIt without RViz and checks for `/get_planning_scene`. Unverified until the job passes.
- `intelligent_arm_moveit_config/move_group.launch.py`: starts move_group and, by default, RViz. It expects the simulation, robot TF, joint states, and controller action servers to be running in another launch. The headless smoke path disables RViz. A ROS manifest, build file and installed robot-description path were added in commit `211528c`. No MoveIt plan or execution has been verified.

## 5. Remaining technical limitations

- Acceptance criterion “autonomously detect, approach, grasp, transport, and place” is **not met**. There is no sensor or pick-and-place behavior.
- Position-only object detection and full six-DOF pose estimation are both absent; their distinction is represented only by an interface flag.
- The planning scene is not populated with the SDF table, target, or obstacles. Collision-aware planning has not been demonstrated.
- Custom inverse kinematics is absent. MoveIt is configured for KDL, but it has not been loaded or compared to the reference math.
- Gripper object contact, grasp success, artificial attachment semantics and failure recovery are not implemented or tested.
- No uncertainty-aware grasp ranking, clutter/occlusion/sorting trials, sequential request handling, or planner benchmark exists. No numerical experiment results are in the repository.
- The primitive arm dimensions and inertias are authored research estimates. They are not manufacturer data and are not suitable for hardware control without validation and safety engineering.
- Docker uses a moving ROS image tag and unpinned apt packages. A successful image build establishes that the recipe worked at that time, not bit-for-bit reproducibility.

## 6. Exact reproduction commands

### Offline checks (Python 3.12)

```bash
python3 -m pip install -r requirements-dev.txt
python3 -m unittest discover -s tests -v
python3 -m pytest -q
python3 scripts/validate_workspace.py
python3 -m compileall -q ros2_ws/src scripts tests
PYTHONPATH=ros2_ws/src/intelligent_arm_perception python3 -m pytest -q ros2_ws/src/intelligent_arm_perception/tests
bash -n scripts/smoke_gazebo.sh
```

### ROS 2 Jazzy colcon build and package tests

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y --rosdistro jazzy
colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install
source ros2_ws/install/setup.bash
colcon test --event-handlers console_direct+ --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install
colcon test-result --test-result-base ros2_ws/build --verbose
```

### Docker build and Gazebo controller/joint-state smoke test

```bash
docker build --tag intelligent-arm-audit .
docker run --rm intelligent-arm-audit bash -lc 'scripts/smoke_gazebo.sh'
```

The Docker build runs `colcon build`, `colcon test` with direct test output, Xacro expansion, both launch-file `--show-args` checks, and static validation. It now discovers all ten ROS packages, including the newly packaged MoveIt configuration. The smoke script launches headless Gazebo and waits for all three controllers plus all eight names on `/joint_states`, then launches MoveIt and waits for `/get_planning_scene`. These steps are not yet verified successfully.

### Interactive simulation and MoveIt launches

Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch intelligent_arm_gazebo simulation.launch.py
```

Terminal 2, after simulation/controller startup:

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch intelligent_arm_moveit_config move_group.launch.py
```

### Report only actual benchmark CSV rows

```bash
python3 ros2_ws/src/intelligent_arm_benchmark/scripts/summarize_trials.py measured_trials.csv --output report.json
```

No valid measured-trials CSV is currently checked in, so this command has not produced a project benchmark result.
