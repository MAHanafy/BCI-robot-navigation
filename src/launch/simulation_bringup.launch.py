import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    Simulation Bringup helper launch script.
    In the PAL ROS 2 Humble environment, standard simulation launch files are provided by PAL packages:
    - tiago_gazebo / tiago_2dnav_gazebo
    - pal_gazebo_worlds
    - nav2_bringup
    """
    use_sim_time = LaunchConfiguration('use_sim_time')
    world_name = LaunchConfiguration('world_name')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_world_name = DeclareLaunchArgument('world_name', default_value='pal_office')

    # Note: Depending on whether the PAL tiago_gazebo package is installed in the container,
    # the user can launch:
    # ros2 launch tiago_gazebo tiago_gazebo.launch.py is_public_sim:=True world_name:=pal_office
    # followed by Nav2 navigation bringup.

    return LaunchDescription([
        declare_use_sim_time,
        declare_world_name
    ])
