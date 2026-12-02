from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    use_rviz = LaunchConfiguration('use_rviz')
    moveit_config = (
        MoveItConfigsBuilder('intelligent_arm', package_name='intelligent_arm_moveit_config')
        .robot_description(file_path='urdf/intelligent_arm.urdf.xacro')
        .robot_description_semantic(file_path='config/intelligent_arm.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', parameters=[moveit_config.to_dict(), {'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', PathJoinSubstitution([FindPackageShare('intelligent_arm_moveit_config'), 'config', 'moveit.rviz'])], output='screen', parameters=[moveit_config.to_dict(), {'use_sim_time': True}], condition=IfCondition(use_rviz)),
    ])
