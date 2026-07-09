from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions.unless_condition import IfCondition
from launch.event_handlers.on_process_exit import OnProcessExit
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    description_pkg = FindPackageShare('mobile_platform_sim_description')
    use_rviz = LaunchConfiguration('use_rviz')
    gazebo_pkg = FindPackageShare('mobile_platform_gazebo')

    robot_xacro = PathJoinSubstitution([description_pkg, 'urdf', 'miniplat.xacro'])
    robot_description_content = Command(['xacro ', robot_xacro, ' use_sim_time:=', use_sim_time])
    robot_description = ParameterValue(robot_description_content, value_type=str)

    rviz_config = PathJoinSubstitution([
        description_pkg,
        'config',
        'rviz.rviz',
    ])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
        output='screen'
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'mobile_platform', '-topic', 'robot_description'],
        output='screen'
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    mecanum_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['mecanum_drive_controller', '--controller-manager', '/controller_manager'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    delay_mecanum_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=[mecanum_drive_controller_spawner],
        )
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        robot_state_publisher,
        spawn_entity,
        joint_state_spawner,
        mecanum_drive_controller_spawner,
        rviz_node,
    ])