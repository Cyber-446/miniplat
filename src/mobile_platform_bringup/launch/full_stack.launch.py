from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, LifecycleTransition, Node
from launch_ros.substitutions import FindPackageShare

from lifecycle_msgs.msg import Transition

def generate_launch_description():
    joy_dev = LaunchConfiguration('joy_dev')
    use_teleop = LaunchConfiguration('use_teleop')
    use_lio_rviz = LaunchConfiguration('use_lio_rviz')

    bringup_launch = PathJoinSubstitution([
        FindPackageShare('mobile_platform_bringup'),
        'launch',
        'bringup.launch.py',
    ])
    teleop_launch = PathJoinSubstitution([
        FindPackageShare('mobile_platform_bringup'),
        'launch',
        'teleop.launch.py',
    ])
    lidar_launch = PathJoinSubstitution([
        FindPackageShare('mini_lidar'),
        'launch',
        'lidar.launch.py',
    ])
    imu_launch = PathJoinSubstitution([
        FindPackageShare('bluespace_ai_xsens_mti_driver'),
        'launch',
        'xsens_mti_node.launch.py',
    ])
    lio_params = PathJoinSubstitution([
        FindPackageShare('lio_sam'),
        'config',
        'params.yaml',
    ])
    lio_rviz = PathJoinSubstitution([
        FindPackageShare('lio_sam'),
        'config',
        'rviz2.rviz',
    ])
    tf_odom_bridge = Node(
        package='mobile_platform_bringup',
        executable='tf_odom_bridge.py',
        output='screen',
    )
    slam_params = PathJoinSubstitution([
        FindPackageShare('mobile_platform_bringup'),
        'config',
        'slam.yaml'
    ])
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params]
    )
    configure = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2',
                    'lifecycle',
                    'set',
                    '/slam_toolbox',
                    'configure'
                ]
            )
        ]
    )

    activate = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2',
                    'lifecycle',
                    'set',
                    '/slam_toolbox',
                    'activate'
                ]
            )
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'joy_dev',
            default_value='/dev/input/js0',
            description='Joystick device path',
        ),
        DeclareLaunchArgument(
            'use_teleop',
            default_value='false',
            description='Launch joystick teleop together with the base',
        ),
        DeclareLaunchArgument(
            'use_lio_rviz',
            default_value='true',
            description='Launch RViz with the LIO-SAM configuration',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch),
            launch_arguments={'use_rviz': 'false'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(teleop_launch),
            launch_arguments={'joy_dev': joy_dev}.items(),
            condition=IfCondition(use_teleop),
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(imu_launch)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(lidar_launch)),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
            output='screen',
        ),
        #tf_odom_bridge,
        Node(
            package='lio_sam',
            executable='lio_sam_imuPreintegration',
            name='lio_sam_imuPreintegration',
            parameters=[lio_params],
            output='screen',
        ),
        Node(
            package='lio_sam',
            executable='lio_sam_imageProjection',
            name='lio_sam_imageProjection',
            parameters=[lio_params],
            output='screen',
        ),
        Node(
            package='lio_sam',
            executable='lio_sam_featureExtraction',
            name='lio_sam_featureExtraction',
            parameters=[lio_params],
            output='screen',
        ),
        Node(
            package='lio_sam',
            executable='lio_sam_mapOptimization',
            name='lio_sam_mapOptimization',
            parameters=[lio_params],
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='lio_sam_rviz',
            arguments=['-d', lio_rviz],
            output='screen',
            condition=IfCondition(use_lio_rviz),
        ),
        # slam_toolbox,
        # configure,
        # activate,
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            parameters=[{
                'use_intra_process_comms': True,
                'target_frame': 'base_link',  # или 'odom'
                'transform_tolerance': 0.1,
                'min_height': -0.5,    # отсеките пол/потолок
                'max_height': 0.5,
                'angle_min': -3.14,
                'angle_max': 3.14,
                'angle_increment': 0.0087,
                'scan_time': 0.1,
                'range_min': 0.1,
                'range_max': 100.0,
            }],
            remappings=[
                ('cloud_in', '/lio_sam/mapping/cloud_registered'),
                #('cloud_in', '/velodyne_points'),
                ('scan', '/scan_velodyne'),
            ],
        )
    ])
