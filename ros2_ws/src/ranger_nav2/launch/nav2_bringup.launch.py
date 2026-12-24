import atexit
import os
from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition, LaunchConfigurationEquals, LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def recorded_path_view(nav2_bringup_dir):
    """Extend Humble's installed RViz view without modifying system files."""
    original = Path(nav2_bringup_dir) / 'rviz/nav2_default_view.rviz'
    config = yaml.safe_load(original.read_text(encoding='utf-8'))
    config['Visualization Manager']['Displays'].append({
        'Class': 'rviz_default_plugins/Path', 'Enabled': True, 'Value': True,
        'Name': 'Recorded Path', 'Color': '144; 61; 236', 'Alpha': 1,
        'Line Style': 'Billboards', 'Line Width': 0.055, 'Pose Style': 'None',
        'Buffer Length': 1, 'Offset': {'X': 0, 'Y': 0, 'Z': 0.035},
        'Topic': {'Value': '/recorded_path', 'Reliability Policy': 'Reliable',
                  'Durability Policy': 'Volatile', 'Depth': 1},
    })
    work = tempfile.TemporaryDirectory(prefix='ranger-rviz-')
    atexit.register(work.cleanup)
    path = Path(work.name) / 'ranger_navigation.rviz'
    path.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
    return str(path)


def driving_params(context, config):
    """Keep recovery and every default goal forward-only, including RViz and routes."""
    source = Path(LaunchConfiguration('params_file').perform(context))
    cfg = yaml.safe_load(source.read_text(encoding='utf-8'))
    nav = cfg['bt_navigator']['ros__parameters']
    nav['default_nav_to_pose_bt_xml'] = str(config / 'forward.xml')
    nav['default_nav_through_poses_bt_xml'] = str(config / 'through.xml')
    ctl = cfg['controller_server']['ros__parameters']
    forward = ctl['FollowPath']
    forward.update(min_vel_x=0.0)
    forward['GoalAlign.reverse'] = False
    # Clone after applying map zones / fine positioning. Controller selection
    # belongs to each FollowPath action, never a persistent global mode.
    reverse = dict(forward, max_vel_x=0.0, min_vel_x=-0.12, max_speed_xy=0.12)
    reverse['GoalAlign.reverse'] = True
    reverse['critics'] = [c for c in forward['critics'] if c != 'PathAlign']
    ctl.update(controller_plugins=['FollowPath', 'ReversePath'], ReversePath=reverse)
    work = tempfile.TemporaryDirectory(prefix='ranger-controllers-')
    atexit.register(work.cleanup)
    params = Path(work.name) / 'nav2.yaml'
    params.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding='utf-8')
    return [SetLaunchConfiguration('driving_params_file', str(params))]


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
    pause_arg = DeclareLaunchArgument('localization_auto_pause', default_value='true',
                                      choices=['true', 'false'], description='Cancel goals on localization loss')

    session_arg = DeclareLaunchArgument('primary_session', default_value='amcl',
                                        description='AMCL or a unique 3D tracking session ID')
    session = LaunchConfiguration('primary_session')
    recheck_arg = DeclareLaunchArgument('primary_recheck', default_value='false',
                                        choices=['true', 'false'], description='Hold 3D goals during brief rechecks')
    auto_arg = DeclareLaunchArgument('primary_auto_locate', default_value='false',
                                     choices=['true', 'false'], description='Allow verified stationary 3D localization')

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

    guard = Node(
        package='ranger_nav2',
        executable='localization_guard.py',
        name='ranger_localization_guard',
        parameters=[LaunchConfiguration('driving_params_file'),
                    {'localization_auto_pause': LaunchConfiguration('localization_auto_pause'),
                     'primary_session': session, 'primary_recheck': LaunchConfiguration('primary_recheck'),
                     'primary_auto_locate': LaunchConfiguration('primary_auto_locate')}],
        output='screen',
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')
        ),
        condition=LaunchConfigurationEquals('primary_session', 'amcl'),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'false',
            'params_file': LaunchConfiguration('driving_params_file'),
        }.items(),
    )

    # Load map and navigation separately so AMCL never competes for map -> odom.
    def primary_only():
        return LaunchConfigurationNotEquals('primary_session', 'amcl')

    map_server = Node(
        condition=primary_only(), package='nav2_map_server', executable='map_server',
        name='map_server', output='screen',
        parameters=[LaunchConfiguration('driving_params_file'), {'yaml_filename': LaunchConfiguration('map')}])
    manager = Node(
        condition=primary_only(), package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{'autostart': True, 'node_names': ['map_server']}])
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        condition=primary_only(),
        launch_arguments={'use_sim_time': 'false', 'use_composition': 'False', 'autostart': 'true',
                          'params_file': LaunchConfiguration('driving_params_file')}.items())

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'rviz_launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        launch_arguments={
            'rviz_config': recorded_path_view(nav2_bringup_dir),
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        map_arg,
        params_arg,
        cloud_topic_arg,
        use_rviz_arg,
        pause_arg,
        session_arg,
        recheck_arg,
        auto_arg,
        OpaqueFunction(function=driving_params, args=[Path(pkg_dir) / 'config']),
        static_tf_lidar,
        pc2scan,
        scan_relay,
        guard,
        nav2,
        map_server,
        manager,
        navigation,
        rviz,
    ])
