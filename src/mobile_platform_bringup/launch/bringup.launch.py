from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_rviz = LaunchConfiguration('use_rviz')

    description_pkg = FindPackageShare('mobile_platform_description')
    robot_description_content = Command([
        'xacro ',
        PathJoinSubstitution([
            description_pkg,
            'urdf',
            'mobile_platform.urdf.xacro',
        ]),
    ])

    robot_description = {'robot_description': robot_description_content}
    controllers_file = PathJoinSubstitution([
        description_pkg,
        'config',
        'controllers.yaml',
    ])
    rviz_config = PathJoinSubstitution([
        description_pkg,
        'config',
        'rviz.rviz',
    ])

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[robot_description, controllers_file],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    mecanum_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['mecanum_drive_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    tf_odom_bridge = Node(
        package='mobile_platform_bringup',
        executable='tf_odom_bridge.py',
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Run rviz2 with the mobile platform config',
        ),
        robot_state_publisher,
        control_node,
        joint_state_broadcaster_spawner,
        mecanum_drive_controller_spawner,
        #tf_odom_bridge,
        rviz_node,
    ])
