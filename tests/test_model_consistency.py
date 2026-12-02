import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
import sys

ROOT = Path(__file__).parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/intelligent_arm_grasp_planner'))
from intelligent_arm_grasp_planner.kinematics import SixDofKinematics
XACRO = ROOT / 'ros2_ws/src/intelligent_arm_description/urdf/intelligent_arm.urdf.xacro'
SRDF = ROOT / 'ros2_ws/src/intelligent_arm_description/urdf/intelligent_arm.srdf'
CONTROLLERS = ROOT / 'ros2_ws/src/intelligent_arm_bringup/config/ros2_controllers.yaml'
MOVEIT_LIMITS = ROOT / 'ros2_ws/src/intelligent_arm_moveit_config/config/joint_limits.yaml'


class ModelConsistencyTests(unittest.TestCase):
    def test_every_requested_ros_package_has_manifest_and_build_file(self):
        expected = {
            'intelligent_arm_description', 'intelligent_arm_bringup', 'intelligent_arm_gazebo',
            'intelligent_arm_moveit_config', 'intelligent_arm_interfaces', 'intelligent_arm_perception',
            'intelligent_arm_grasp_planner', 'intelligent_arm_task_constructor',
            'intelligent_arm_controller', 'intelligent_arm_benchmark',
        }
        source = ROOT / 'ros2_ws/src'
        found = set()
        for manifest in source.glob('*/package.xml'):
            package = ET.parse(manifest).getroot().findtext('name')
            found.add(package)
            self.assertTrue((manifest.parent / 'CMakeLists.txt').is_file() or (manifest.parent / 'setup.py').is_file(), package)
        self.assertEqual(found, expected)

    def test_moveit_package_installs_the_referenced_robot_description(self):
        package = ROOT / 'ros2_ws/src/intelligent_arm_moveit_config'
        manifest = ET.parse(package / 'package.xml').getroot()
        self.assertEqual(manifest.findtext('name'), 'intelligent_arm_moveit_config')
        cmake = (package / 'CMakeLists.txt').read_text(encoding='utf-8')
        self.assertIn('../intelligent_arm_description/urdf', cmake)
        launch = (package / 'launch/move_group.launch.py').read_text(encoding='utf-8')
        self.assertIn("robot_description(file_path='urdf/intelligent_arm.urdf.xacro')", launch)

    def test_moveit_ompl_adapter_parameters_are_string_arrays(self):
        path = ROOT / 'ros2_ws/src/intelligent_arm_moveit_config/config/ompl_planning.yaml'
        with path.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        self.assertIsInstance(config['request_adapters'], list)
        self.assertTrue(config['request_adapters'])
        self.assertIsInstance(config['response_adapters'], list)
        self.assertIn('default_planning_response_adapters/AddTimeOptimalParameterization', config['response_adapters'])
        self.assertIsInstance(config['planning_plugins'], list)
        self.assertIn('ompl_interface/OMPLPlanner', config['planning_plugins'])

    def test_control_macro_is_outside_ros2_control_block(self):
        robot = ET.parse(XACRO).getroot()
        control = robot.find('ros2_control')
        self.assertIsNotNone(control)
        self.assertEqual(control.findall('{http://www.ros.org/wiki/xacro}macro'), [])

    def test_controlled_joints_match_controller_lists(self):
        robot = ET.parse(XACRO).getroot()
        urdf_joints = {j.attrib['name']: j for j in robot.findall('joint') if j.attrib.get('type') in {'revolute', 'prismatic'}}
        expected_arm = [f'joint_{i}' for i in range(1, 7)]
        expected_gripper = ['left_finger_joint', 'right_finger_joint']
        with CONTROLLERS.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        self.assertEqual(config['arm_controller']['ros__parameters']['joints'], expected_arm)
        self.assertEqual(config['gripper_controller']['ros__parameters']['joints'], expected_gripper)
        self.assertEqual(set(expected_arm + expected_gripper), set(urdf_joints))

    def test_parallel_jaw_axes_move_toward_center(self):
        robot = ET.parse(XACRO).getroot()
        for name in ('left_finger_joint', 'right_finger_joint'):
            joint = next(j for j in robot.findall('joint') if j.attrib.get('name') == name)
            origin_y = float(joint.find('origin').attrib['xyz'].split()[1])
            axis_y = float(joint.find('axis').attrib['xyz'].split()[1])
            self.assertLess(origin_y * axis_y, 0.0, f'{name} positive displacement must point toward the center')
            self.assertEqual(float(joint.find('limit').attrib['lower']), 0.0)
            self.assertAlmostEqual(float(joint.find('limit').attrib['upper']), 0.035)

    def test_gripper_mount_clears_the_wrist_collision_geometry(self):
        robot = ET.parse(XACRO).getroot()
        mount = next(joint for joint in robot.findall('joint') if joint.attrib.get('name') == 'tool0_to_gripper')
        mount_x = float(mount.find('origin').attrib['xyz'].split()[0])
        gripper_box = robot.find("link[@name='gripper_base']/collision/geometry/box")
        half_box_x = float(gripper_box.attrib['size'].split()[0]) / 2.0
        self.assertGreater(mount_x - half_box_x, 0.0, 'gripper base must start beyond the tool0 mounting plane')

    def test_srdf_open_and_closed_states_match_joint_axes(self):
        srdf = ET.parse(SRDF).getroot()
        states = {state.attrib['name']: state for state in srdf.findall('group_state') if state.attrib.get('group') == 'gripper'}
        self.assertEqual(set(states), {'open', 'closed'})
        for joint in ('left_finger_joint', 'right_finger_joint'):
            self.assertEqual(float(next(j for j in states['open'].findall('joint') if j.attrib['name'] == joint).attrib['value']), 0.0)
            self.assertAlmostEqual(float(next(j for j in states['closed'].findall('joint') if j.attrib['name'] == joint).attrib['value']), 0.035)


    def test_arm_position_limits_match_python_reference(self):
        robot = ET.parse(XACRO).getroot()
        pi = math.pi
        model = SixDofKinematics()
        joints = {j.attrib['name']: j for j in robot.findall('joint') if j.attrib.get('name', '').startswith('joint_')}
        with MOVEIT_LIMITS.open(encoding='utf-8') as stream:
            moveit_limits = yaml.safe_load(stream)['joint_limits']
        for index in range(6):
            joint = joints[f'joint_{index + 1}']
            lower = joint.find('limit').attrib['lower'].replace('${pi}', str(pi))
            upper = joint.find('limit').attrib['upper'].replace('${pi}', str(pi))
            self.assertAlmostEqual(float(lower), model.lower[index])
            self.assertAlmostEqual(float(upper), model.upper[index])
            self.assertIn(f'joint_{index + 1}', moveit_limits)

    def test_base_and_finger_inertias_match_their_primitive_geometry(self):
        robot = ET.parse(XACRO).getroot()
        links = {link.attrib['name']: link for link in robot.findall('link')}
        expected = {
            'base_link': (4.0, 'cylinder', (0.12, 0.16)),
            'left_finger': (0.12, 'box', (0.07, 0.012, 0.055)),
            'right_finger': (0.12, 'box', (0.07, 0.012, 0.055)),
        }
        for name, (mass, geometry, dimensions) in expected.items():
            inertia = links[name].find('inertial/inertia').attrib
            measured = [float(inertia[key]) for key in ('ixx', 'iyy', 'izz')]
            if geometry == 'cylinder':
                radius, length = dimensions
                transverse = mass * (3.0 * radius**2 + length**2) / 12.0
                axial = mass * radius**2 / 2.0
                reference = [transverse, transverse, axial]
            else:
                x, y, z = dimensions
                reference = [
                    mass * (y**2 + z**2) / 12.0,
                    mass * (x**2 + z**2) / 12.0,
                    mass * (x**2 + y**2) / 12.0,
                ]
            for value, expected_value in zip(measured, reference):
                self.assertAlmostEqual(value, expected_value, places=9, msg=name)
            self.assertGreater(measured[0] + measured[1], measured[2], name)
            self.assertGreater(measured[0] + measured[2], measured[1], name)
            self.assertGreater(measured[1] + measured[2], measured[0], name)

    def test_srdf_and_moveit_copy_are_identical(self):
        srdf = Path('ros2_ws/src/intelligent_arm_description/urdf/intelligent_arm.srdf').read_bytes()
        moveit_srdf = Path('ros2_ws/src/intelligent_arm_moveit_config/config/intelligent_arm.srdf').read_bytes()
        self.assertEqual(srdf, moveit_srdf)


if __name__ == '__main__':
    unittest.main()
