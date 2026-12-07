# Copyright 2024 US DEVCOM Army Research Laboratory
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

import os
from os import environ
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_path = os.path.join(
        get_package_share_directory("gps_tf_parent"))
    rviz_config_path = os.path.join(
        pkg_path, "config", "rviz.rviz"
    )

    config = os.path.join(
        pkg_path, "config", "params.yaml")

    return LaunchDescription([
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=['-d', rviz_config_path]
        ),
        Node(
            package='gps_tf_parent',
            executable='gps_tf_parent',
            output='screen',
            emulate_tty=True,
            parameters=[
                config
            ]
        )
    ])
