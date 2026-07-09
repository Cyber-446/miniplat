from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, PathJoinSubstitution
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_joint_gui = LaunchConfiguration('use_joint_gui')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = PathJoinSubstitution([
        FindPackageShare('mobile_platform_description'),
        'config',
        'rviz.rviz',
    ])

    robot_description = Command([
        'xacro ',
        PathJoinSubstitution([
            FindPackageShare('mobile_platform_description'),
            'urdf',
            'mobile_platform.urdf.xacro',
        ]),
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_joint_gui',
            default_value='true',
            description='Run joint_state_publisher_gui if installed',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Run rviz2',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen',
            condition=IfCondition(use_joint_gui),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(use_rviz),
        ),
    ])
