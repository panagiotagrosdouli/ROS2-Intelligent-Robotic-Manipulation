# Architecture

```mermaid
flowchart TD
  desc["Xacro and SRDF model"] --> sim["Gazebo Harmonic"]
  desc --> moveit["MoveIt 2 model"]
  sim --> control["ros2_control controllers"]
  control --> moveit
  camera["RGB-D perception (planned)"] --> scene["MoveIt planning scene (planned)"]
  scene --> task["MTC pick/place (planned)"]
  task --> action["Manipulate action server (planned)"]
  trials["Recorded trial CSV"] --> report["Benchmark summarizer"]
```

The SDF table is centered at x=0.45 m with its top at z=0.40 m so it extends under the arm base at x=0. The URDF is the intended source of truth for names, origins and physical limits. SRDF and MoveIt configuration must refer to the same links and joints. The authored Gazebo model uses the `gz_ros2_control` system plugin, while the MoveIt configuration maps FollowJointTrajectory goals to the two controllers; confirm this wiring in the CI smoke job before relying on it. The `Manipulate` action is only an interface definition at this stage; the action-server block is planned work.

## Frame conventions

- `world`: simulator/world-fixed frame.
- `base_link`: arm base, spawned with its origin at the table surface.
- `tool0`: wrist tool frame used by the SRDF manipulator group.
- Object poses are intended to carry an explicit `header.frame_id` and covariance. Until perception is implemented, there is no camera frame or transform chain in the repository.
