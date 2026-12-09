import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('ranger_nav2')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    default_map = os.path.expanduser('~/maps/map.yaml')
    default_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')

    map_arg = DeclareLaunchArgument('map', default_value=default_map, description='2D map yaml path')
    params_arg = DeclareLaunchArgument('params_file', default_value=default_params, description='Nav2 params yaml')
    cloud_topic_arg = DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered_body',
                                            description='3D PointCloud2 topic to convert to 2D /scan')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true',
                                         description='Launch Nav2 RViz2 GUI')

    # 静态 TF: base_link -> livox_frame（实车上按实际雷达安装位置微调 x/y/z）
    static_tf_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_livox_tf',
        arguments=['0.25', '0.0', '0.35', '0.0', '0.0', '0.0', 'base_link', 'livox_frame'],
    )

    # 3D 点云实时切片为 2D LaserScan (/scan_raw -> /scan RELIABLE)，供 Nav2 局部/全局避障、AMCL 与 RViz2 使用
    pc2scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        remappings=[
            ('cloud_in', LaunchConfiguration('cloud_topic')),
            ('scan', '/scan_raw'),
        ],
        parameters=[{
            'target_frame': 'base_link',
            'transform_tolerance': 0.1,
            'min_height': 0.15,
            'max_height': 1.50,
            'angle_min': -3.14159,
            'angle_max': 3.14159,
            'angle_increment': 0.0087,
            'scan_time': 0.1,
            'range_min': 0.3,
            'range_max': 15.0,
            'use_inf': True,
        }],
    )

    scan_relay = Node(
        package='ranger_nav2',
        executable='scan_qos_relay.py',
        name='scan_qos_relay',
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'false',
            'params_file': LaunchConfiguration('params_file'),
        }.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'rviz_launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        launch_arguments={
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        map_arg,
        params_arg,
        cloud_topic_arg,
        use_rviz_arg,
        static_tf_lidar,
        pc2scan,
        scan_relay,
        nav2,
        rviz,
    ])
