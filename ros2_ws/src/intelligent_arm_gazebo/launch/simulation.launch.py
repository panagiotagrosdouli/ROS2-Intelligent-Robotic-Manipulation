from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    description_share = FindPackageShare('intelligent_arm_description')
    gazebo_share = FindPackageShare('ros_gz_sim')
    controllers = PathJoinSubstitution([FindPackageShare('intelligent_arm_bringup'), 'config', 'ros2_controllers.yaml'])
    robot_xacro = PathJoinSubstitution([description_share, 'urdf', 'intelligent_arm.urdf.xacro'])
    robot_description = Command(['xacro ', robot_xacro, ' use_gazebo:=true controllers_file:=', controllers])
    gz_args = PythonExpression(["'-s -r -v 3 ' if '", headless, "' == 'true' else '-r -v 3 '"])
    gz = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([gazebo_share, 'launch', 'gz_sim.launch.py'])), launch_arguments={'gz_args': [gz_args, world]}.items())
    clock_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen')
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}], output='screen')
    spawn = Node(package='ros_gz_sim', executable='create', arguments=['-name', 'intelligent_arm', '-topic', 'robot_description', '-z', '0.40'], output='screen')
    jsb = Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'], output='screen')
    arm = Node(package='controller_manager', executable='spawner', arguments=['arm_controller', '--controller-manager', '/controller_manager'], output='screen')
    gripper = Node(package='controller_manager', executable='spawner', arguments=['gripper_controller', '--controller-manager', '/controller_manager'], output='screen')
    spawn_jsb = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb]))
    spawn_arm = RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm]))
    spawn_gripper = RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[gripper]))
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', PathJoinSubstitution([description_share, 'rviz', 'view_robot.rviz'])], parameters=[{'use_sim_time': use_sim_time}], condition=IfCondition(use_rviz), output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution([FindPackageShare('intelligent_arm_gazebo'), 'worlds', 'manipulation_world.sdf'])),
        gz, clock_bridge, rsp, spawn, spawn_jsb, spawn_arm, spawn_gripper, rviz,
    ])
