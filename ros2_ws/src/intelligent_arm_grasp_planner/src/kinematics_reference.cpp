#include "intelligent_arm_grasp_planner/kinematics_reference.hpp"

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <limits>

namespace intelligent_arm_grasp_planner {
namespace {
constexpr double kPi = 3.14159265358979323846;
}

const std::array<double, 6>& SixDofKinematics::lowerLimits() {
  static const std::array<double, 6> values{-kPi, -2.7, -2.8, -kPi, -2.8, -kPi};
  return values;
}
const std::array<double, 6>& SixDofKinematics::upperLimits() {
  static const std::array<double, 6> values{kPi, 2.7, 2.8, kPi, 2.8, kPi};
  return values;
}
const std::array<Eigen::Vector3d, 6>& SixDofKinematics::offsets() {
  static const std::array<Eigen::Vector3d, 6> values{
      Eigen::Vector3d(0, 0, 0.16), Eigen::Vector3d(0.30, 0, 0),
      Eigen::Vector3d(0.27, 0, 0), Eigen::Vector3d(0.12, 0, 0),
      Eigen::Vector3d(0.10, 0, 0), Eigen::Vector3d(0.08, 0, 0)};
  return values;
}
const std::array<Eigen::Vector3d, 6>& SixDofKinematics::axes() {
  static const std::array<Eigen::Vector3d, 6> values{
      Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitY(),
      Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitX()};
  return values;
}

SixDofKinematics::Pose SixDofKinematics::forward(const JointVector& q) const {
  Pose transform = Pose::Identity();
  for (std::size_t i = 0; i < 6; ++i) {
    transform.block<3, 1>(0, 3) += transform.block<3, 3>(0, 0) * offsets()[i];
    const Eigen::AngleAxisd rotation(q[static_cast<Eigen::Index>(i)], axes()[i]);
    transform.block<3, 3>(0, 0) *= rotation.toRotationMatrix();
  }
  return transform;
}

SixDofKinematics::Jacobian SixDofKinematics::jacobian(const JointVector& q) const {
  Pose transform = Pose::Identity();
  std::array<Eigen::Vector3d, 6> origins;
  std::array<Eigen::Vector3d, 6> world_axes;
  for (std::size_t i = 0; i < 6; ++i) {
    transform.block<3, 1>(0, 3) += transform.block<3, 3>(0, 0) * offsets()[i];
    origins[i] = transform.block<3, 1>(0, 3);
    world_axes[i] = transform.block<3, 3>(0, 0) * axes()[i];
    transform.block<3, 3>(0, 0) *= Eigen::AngleAxisd(q[static_cast<Eigen::Index>(i)], axes()[i]).toRotationMatrix();
  }
  const Eigen::Vector3d end = transform.block<3, 1>(0, 3);
  Jacobian result;
  for (std::size_t i = 0; i < 6; ++i) {
    result.block<3, 1>(0, static_cast<Eigen::Index>(i)) = world_axes[i].cross(end - origins[i]);
    result.block<3, 1>(3, static_cast<Eigen::Index>(i)) = world_axes[i];
  }
  return result;
}

double SixDofKinematics::singularityCondition(const JointVector& q) const {
  const Eigen::JacobiSVD<Jacobian> svd(jacobian(q));
  const auto singular_values = svd.singularValues();
  if (singular_values[5] <= 1e-12) return std::numeric_limits<double>::infinity();
  return singular_values[0] / singular_values[5];
}

bool SixDofKinematics::isSingular(const JointVector& q, double condition_limit) const {
  return singularityCondition(q) >= condition_limit;
}

WorkspaceEstimate SixDofKinematics::workspaceEstimate() const {
  double reach = 0.0;
  for (const auto& offset : offsets()) reach += offset.norm();
  return WorkspaceEstimate{reach, 0.0};
}

}  // namespace intelligent_arm_grasp_planner
