# Copyright (c) 2025 PAL Robotics S.L. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from dataclasses import dataclass

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_pal.include_utils import include_scoped_launch_py_description
from launch_pal.arg_utils import LaunchArgumentsBase
from launch_pal.robot_arguments import CommonArgs


@dataclass(frozen=True)
class LaunchArguments(LaunchArgumentsBase):
    world_name: DeclareLaunchArgument = CommonArgs.world_name
    navigation: DeclareLaunchArgument = CommonArgs.navigation
    advanced_navigation: DeclareLaunchArgument = CommonArgs.advanced_navigation
    slam: DeclareLaunchArgument = CommonArgs.slam
    is_public_sim: DeclareLaunchArgument = CommonArgs.is_public_sim


def declare_actions(launch_description: LaunchDescription, launch_args: LaunchArguments):

    tiago_gazebo = include_scoped_launch_py_description(
        pkg_name="tiago_gazebo", paths=["launch", "tiago_gazebo.launch.py"],
        launch_arguments={
            "base_type": "pmb2",
            "arm_type": "tiago-arm",
            "wrist_model": "wrist-2017",
            "end_effector": "pal-hey5",
            "ft_sensor": "schunk-ft",
            "laser_model": "sick-561",
            "camera_model": "orbbec-astra",
            "has_screen": "False",
            "navigation": launch_args.navigation,
            "advanced_navigation": launch_args.advanced_navigation,
            "slam": launch_args.slam,
            "world_name":  launch_args.world_name,
            "is_public_sim": launch_args.is_public_sim,
        }
    )

    launch_description.add_action(tiago_gazebo)

    return


def generate_launch_description():

    # Create the launch description
    ld = LaunchDescription()

    launch_arguments = LaunchArguments()

    launch_arguments.add_to_launch_description(ld)

    declare_actions(ld, launch_arguments)

    return ld