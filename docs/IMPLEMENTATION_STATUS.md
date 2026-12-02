# Implementation status and phase gates

This ledger distinguishes repository scaffolding from behavior verified by runtime experiments. It is updated as implementation advances.

| Phase | Current state | Evidence / next gate |
|---|---|---|
| 1. Robot model and control | Model, SRDF, Gazebo world, controller YAML and launch files authored | Run `colcon build`; start Gazebo; verify all eight actuated joints publish and both trajectory controllers activate; check limit consistency |
| 2. Robot mathematics | C++17/Eigen and NumPy FK, geometric Jacobian, finite-difference validation, quaternion conversion, reach bound and condition diagnostic implemented | Offline unit tests; then compare against KDL/MoveIt at deterministic joint samples |
| 3. Vision and perception | Package and output message scaffold only | Add calibrated RGB-D driver, plane/object segmentation, covariance and explicit position-only/full-pose semantics |
| 4. Motion planning | MoveIt configuration authored for KDL and OMPL; runtime scene and planning unverified | Launch move_group with simulator, add a world collision object and demonstrate collision rejection plus execution |
| 5. Autonomous pick/place | Action schema only; no action server or grasp task implementation | Implement MTC stages and C++ action server after Phase 1/4 gates pass |
| 6. Research extension | No candidate ranking or uncertainty model yet | Establish geometric baseline, then compare uncertainty-aware ranking on recorded trials |
| 7. Failure handling | Not implemented | Add cancellation, object motion/grasp checks, retry limits and safe recovery |
| 8. Experiments | Scenario definition and CSV summarizer only; no runs or plots | Execute seeded trials, archive raw results/configuration, report confidence intervals and planner comparisons |

## Explicitly unverified

- ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, RViz2 and controller launch behavior
- Joint limit equivalence across Xacro, ros2_control, MoveIt and generated SDF
- Physical contact, stable grasp, placement and collision outcomes
- IK solution quality and planner performance in the simulator
- Any experimental success rate, latency or perception error

The authored robot geometry is a simple original research model with primitive shapes, not a manufacturer-calibrated arm. Its inertial values are plausible rigid-body estimates and require tuning against a target robot before hardware use. This repository makes no hardware safety claim.
