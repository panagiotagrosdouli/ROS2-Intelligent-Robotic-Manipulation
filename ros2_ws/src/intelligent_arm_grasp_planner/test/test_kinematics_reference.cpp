#include "intelligent_arm_grasp_planner/kinematics_reference.hpp"

#include <gtest/gtest.h>
#include <Eigen/Core>
#include <cmath>
#include <limits>

using intelligent_arm_grasp_planner::SixDofKinematics;

TEST(SixDofKinematics, ZeroConfigurationMatchesUrdfOrigins) {
  const SixDofKinematics model;
  const SixDofKinematics::JointVector q = SixDofKinematics::JointVector::Zero();
  const auto pose = model.forward(q);
  EXPECT_TRUE((pose.block<3, 1>(0, 3).isApprox(Eigen::Vector3d(0.87, 0.0, 0.16), 1e-12)));
  EXPECT_TRUE((pose.block<3, 3>(0, 0).isApprox(Eigen::Matrix3d::Identity(), 1e-12)));
}

TEST(SixDofKinematics, PositionJacobianMatchesFiniteDifferences) {
  const SixDofKinematics model;
  SixDofKinematics::JointVector q;
  q << 0.2, -0.4, 0.5, -0.2, 0.3, 0.1;
  const Eigen::Matrix<double, 3, 6> analytical = model.jacobian(q).topRows<3>();
  Eigen::Matrix<double, 3, 6> numerical;
  constexpr double epsilon = 1e-7;
  for (Eigen::Index i = 0; i < 6; ++i) {
    auto perturbed = q;
    perturbed[i] += epsilon;
    numerical.col(i) = (model.forward(perturbed).block<3, 1>(0, 3) - model.forward(q).block<3, 1>(0, 3)) / epsilon;
  }
  EXPECT_TRUE(analytical.isApprox(numerical, 2e-6));
}

TEST(SixDofKinematics, SingularConfigurationIsReported) {
  const SixDofKinematics model;
  const SixDofKinematics::JointVector q = SixDofKinematics::JointVector::Zero();
  EXPECT_TRUE(model.isSingular(q));
  EXPECT_TRUE(std::isinf(model.singularityCondition(q)));
}
