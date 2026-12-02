from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro = PathJoinSubstitution([FindPackageShare('intelligent_arm_description'), 'urdf', 'intelligent_arm.urdf.xacro'])
    description = Command(['xacro ', xacro, ' use_gazebo:=false'])
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': description}], output='screen'),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui', output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', PathJoinSubstitution([FindPackageShare('intelligent_arm_description'), 'rviz', 'view_robot.rviz'])], output='screen'),
    ])
