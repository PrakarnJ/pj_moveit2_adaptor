# Copyright 2026 Prakarn Jaroonsorn <prakarn.jrs@gmail.com>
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
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration, Command

def generate_launch_description():

    # Static TF 
    globe_valve = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["1.0", "0.1", "0.6", "0.0", "0.0", "0.0", "base_footprint", "ar_frame_25"],
    )
    # Static TF 
    ball_valve = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["1.05", "-0.1", "0.65", "-0.4", "0.0", "1.5708", "base_footprint", "ar_frame_12"],
    )
    # Static TF 
    button = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["1.0", "0.1", "0.6", "0.0", "0.0", "0.0", "base_footprint", "ar_frame_50"],
    )

    ld = LaunchDescription()

    # ld.add_action(globe_valve)
    ld.add_action(ball_valve)
    # ld.add_action(button)

    return ld