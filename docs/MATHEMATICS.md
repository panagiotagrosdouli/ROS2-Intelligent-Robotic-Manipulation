# Kinematics reference

The project-authored arm chain has six revolute joints with local axes Z-Y-Y-X-Y-X. Joint-origin translations in the parent link frames are `(0,0,0.16)`, `(0.30,0,0)`, `(0.27,0,0)`, `(0.12,0,0)`, `(0.10,0,0)`, and `(0.08,0,0)` metres. With zero joint values, the tool origin is `(0.87, 0, 0.16)` metres in `base_link`.

For each joint, the reference implementation applies the URDF joint-origin translation, transforms the local unit axis into the base frame, then applies the joint rotation. For revolute joint `i`, the geometric Jacobian columns are

`J_v[:,i] = z_i × (p_tool - p_i)` and `J_ω[:,i] = z_i`.

The implemented finite-difference check validates only the translational rows against the same authored transform chain. A future validation gate must load the URDF into KDL/MoveIt and compare transforms and Jacobians at fixed configurations. Passing the internal finite-difference test does not independently prove that the authored chain matches the ROS model.

A conservative maximum-reach upper bound is the sum of joint-origin translation norms (1.03 m, including the 0.16 m base-height offset); it is not an exact reachable radius. Joint limits, collision geometry and singularities make the true workspace smaller and non-spherical. The condition number uses all six singular values of the spatial Jacobian; an infinite value indicates numerical rank deficiency. Thresholds should be tied to a task and unit scaling before they are used for ranking.

Quaternions are returned in `[x, y, z, w]` order. Position-only estimates must not be presented as complete object poses; the message includes an `orientation_observed` field for that distinction.
