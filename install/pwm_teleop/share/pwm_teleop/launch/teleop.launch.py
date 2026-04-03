from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[{
                'dev': '/dev/input/js0',
                'deadzone': 0.05,
                'autorepeat_rate': 20.0
            }]
        ),
        Node(
            package='pwm_teleop',
            executable='pwm_teleop_node',
            name='pwm_teleop_node',
            output='screen',
            parameters=[{
                'port': '/dev/ttyUSB0',
                'baud': 115200,
                'deadzone': 0.10,
                'koef_pwm': 60.0,
                'mode_char': 'v'
            }]
        ),
    ])
