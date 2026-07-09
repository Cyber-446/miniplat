import os
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription, ExecuteProcess, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node

def generate_launch_description():
    
    pkg_mobile_gazebo = get_package_share_directory('mobile_platform_gazebo')
    pkg_mobile_desc = FindPackageShare('mobile_platform_description')

    world_path = os.path.join(pkg_mobile_gazebo, 'worlds', 'warehouse.world')
    

    start_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ]),
        launch_arguments={
            'gz_args': [world_path, ' -r']
        }.items()
    )

    # Запуск спавна робота
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_mobile_gazebo, 'launch', 'spawn_robot.launch.py'])
        )
    )

    clock_bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    output='screen'
)

    return LaunchDescription([
        SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value='/home/ilya/gazebo_worlds/models'
        ),

        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            '/home/ilya/miniplat_ws/src/'
        ),
        start_gazebo,
        clock_bridge,
        spawn_robot,
    ])