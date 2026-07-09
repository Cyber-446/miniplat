from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    joy_dev = LaunchConfiguration('joy_dev')

    bringup_share = FindPackageShare('mobile_platform_bringup')
    joy_config = PathJoinSubstitution([bringup_share, 'config', 'joy.yaml'])
    teleop_config = PathJoinSubstitution([bringup_share, 'config', 'teleop_twist_joy.yaml'])

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[
            joy_config,
            {'dev': joy_dev},
        ],
    )

    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        parameters=[teleop_config],
        remappings=[
            ('cmd_vel', '/diff_drive_controller/cmd_vel_unstamped'),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'joy_dev',
            default_value='/dev/input/js0',
            description='Joystick device path',
        ),
        joy_node,
        teleop_node,
    ])
