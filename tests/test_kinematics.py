import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1] / 'ros2_ws/src/intelligent_arm_grasp_planner'))
from intelligent_arm_grasp_planner.kinematics import SixDofKinematics, rotation_matrix_to_quaternion


class KinematicsTests(unittest.TestCase):
    def test_zero_configuration_matches_urdf_link_offsets(self):
        pose = SixDofKinematics().fk(np.zeros(6))
        np.testing.assert_allclose(pose[:3, 3], [0.87, 0.0, 0.16], atol=1e-10)
        np.testing.assert_allclose(pose[:3, :3], np.eye(3), atol=1e-10)

    def test_geometric_jacobian_matches_finite_difference(self):
        model = SixDofKinematics()
        q = np.array([0.2, -0.4, 0.5, -0.2, 0.3, 0.1])
        np.testing.assert_allclose(model.jacobian(q)[:3], model.numerical_position_jacobian(q), atol=2e-6)

    def test_rotation_quaternion_is_normalized_and_reconstructs_rotation(self):
        angle = 0.73
        r = np.array([[math.cos(angle), -math.sin(angle), 0], [math.sin(angle), math.cos(angle), 0], [0, 0, 1]])
        x, y, z, w = rotation_matrix_to_quaternion(r)
        reconstructed = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        self.assertAlmostEqual(np.linalg.norm([x, y, z, w]), 1.0, places=12)
        np.testing.assert_allclose(reconstructed, r, atol=1e-12)

    def test_workspace_bound_and_zero_pose_singularity(self):
        model = SixDofKinematics()
        self.assertAlmostEqual(model.workspace_estimate().max_reach_m, 1.03, places=12)
        self.assertTrue(model.is_singular(np.zeros(6)))
        self.assertEqual(model.singularity_condition(np.zeros(6)), math.inf)


if __name__ == '__main__':
    unittest.main()
