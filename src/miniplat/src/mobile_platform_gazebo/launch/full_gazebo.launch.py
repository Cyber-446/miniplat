import os
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node

def generate_launch_description():
    
    pkg_mobile_gazebo = get_package_share_directory('mobile_platform_gazebo')
    pkg_mobile_desc = FindPackageShare('mobile_platform_description')

    joy_dev = LaunchConfiguration('joy_dev')
    use_teleop = LaunchConfiguration('use_teleop')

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

    clock_bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               #'/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
               '/velodyne_points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked'
               ],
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
        SetEnvironmentVariable(
            name='__GLX_VENDOR_LIBRARY_NAME',
            value='nvidia'
        ),

        SetEnvironmentVariable(
            name='__EGL_VENDOR_LIBRARY_FILENAMES',
            value='/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
        ),
        
        start_gazebo,
        spawn_robot,
        clock_bridge,
        #IncludeLaunchDescription(PythonLaunchDescriptionSource(lidar_launch)),
        #IncludeLaunchDescription(PythonLaunchDescriptionSource(imu_launch)),
        # Node(
        #     package='tf2_ros',
        #     executable='static_transform_publisher',
        #     arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        #     output='screen',
        # ),
        # Node(
        #     package='lio_sam',
        #     executable='lio_sam_imuPreintegration',
        #     name='lio_sam_imuPreintegration',
        #     parameters=[lio_params],
        #     output='screen',
        # ),
        # Node(
        #     package='lio_sam',
        #     executable='lio_sam_imageProjection',
        #     name='lio_sam_imageProjection',
        #     parameters=[lio_params],
        #     output='screen',
        # ),
        # Node(
        #     package='lio_sam',
        #     executable='lio_sam_featureExtraction',
        #     name='lio_sam_featureExtraction',
        #     parameters=[lio_params],
        #     output='screen',
        # ),
        # Node(
        #     package='lio_sam',
        #     executable='lio_sam_mapOptimization',
        #     name='lio_sam_mapOptimization',
        #     parameters=[lio_params],
        #     output='screen',
        # ),
    ])