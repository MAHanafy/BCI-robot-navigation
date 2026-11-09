import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('tiago_bci_experiment')

    default_mask_yaml = os.path.join(pkg_dir, 'config', 'keepout_masks', 'maze_keepout_mask.yaml')
    default_filter_info_yaml = os.path.join(pkg_dir, 'config', 'keepout_masks', 'keepout_filter_info.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    mask_yaml_file = LaunchConfiguration('mask_yaml_file')
    filter_info_yaml_file = LaunchConfiguration('filter_info_yaml_file')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    declare_mask_yaml_file = DeclareLaunchArgument(
        'mask_yaml_file',
        default_value=default_mask_yaml,
        description='Full path to the keepout mask YAML file'
    )

    declare_filter_info_yaml_file = DeclareLaunchArgument(
        'filter_info_yaml_file',
        default_value=default_filter_info_yaml,
        description='Full path to the costmap filter info YAML file'
    )

    # 1. Costmap Filter Info Server (publishes metadata on /costmap_filter_info)
    costmap_filter_info_server_node = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='costmap_filter_info_server',
        output='screen',
        parameters=[
            filter_info_yaml_file,
            {'use_sim_time': use_sim_time}
        ]
    )

    # 2. Filter Mask Server (Map server instance publishing occupancy grid on /keepout_filter_mask)
    filter_mask_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='filter_mask_server',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'yaml_filename': mask_yaml_file,
                'topic_name': '/keepout_filter_mask'
            }
        ],
        remappings=[
            ('map', '/keepout_filter_mask'),
            ('/map', '/keepout_filter_mask')
        ]
    )

    # 3. Lifecycle Manager to configure and activate both servers
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_costmap_filters',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['costmap_filter_info_server', 'filter_mask_server']
            }
        ]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_mask_yaml_file,
        declare_filter_info_yaml_file,
        costmap_filter_info_server_node,
        filter_mask_server_node,
        lifecycle_manager_node
    ])
