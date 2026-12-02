#pragma once

#include <Eigen/Core>
#include <array>

namespace intelligent_arm_grasp_planner {

struct WorkspaceEstimate {
  double max_reach_m;
  double min_reach_m;
};

/** FK and geometric Jacobian for the project Xacro chain (Z-Y-Y-X-Y-X).
 * This reference is not MoveIt's runtime kinematics solver or a safety function.
 */
class SixDofKinematics {
 public:
  using JointVector = Eigen::Matrix<double, 6, 1>;
  using Pose = Eigen::Matrix4d;
  using Jacobian = Eigen::Matrix<double, 6, 6>;

  static const std::array<double, 6>& lowerLimits();
  static const std::array<double, 6>& upperLimits();
  Pose forward(const JointVector& q) const;
  Jacobian jacobian(const JointVector& q) const;
  double singularityCondition(const JointVector& q) const;
  bool isSingular(const JointVector& q, double condition_limit = 1e4) const;
  WorkspaceEstimate workspaceEstimate() const;

 private:
  static const std::array<Eigen::Vector3d, 6>& offsets();
  static const std::array<Eigen::Vector3d, 6>& axes();
};

}  // namespace intelligent_arm_grasp_planner
