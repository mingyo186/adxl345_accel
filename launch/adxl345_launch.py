# Copyright 2025 The adxl345_accel Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""Launch file for adxl345_accel package."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate a launch description for the ADXL345 accelerometer node."""
    pkg_dir = get_package_share_directory('adxl345_accel')
    default_params = os.path.join(pkg_dir, 'config', 'adxl345_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to the parameter YAML file',
        ),

        Node(
            package='adxl345_accel',
            executable='adxl345_node.py',
            name='adxl345_accel_node',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
