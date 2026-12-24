# Copyright 2026 Dhrgam AL Kafaf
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

"""
Replay a scenario into the monitor (brief section 6.7, milestone 6).

ros2 launch confidence_monitor demo.launch.py scenario:=noise_ramp
ros2 topic echo /monitor/state
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    """Start replay_node and monitor_node with the committed config files."""
    share = get_package_share_directory('confidence_monitor')
    config = os.path.join(share, 'config')

    scenario = LaunchConfiguration('scenario')
    thresholds = LaunchConfiguration('thresholds')
    replay_dir = LaunchConfiguration('replay_dir')

    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='noise_ramp',
            description='Scenario name: a file config/scenarios/<name>.yaml'),
        DeclareLaunchArgument(
            'thresholds',
            default_value=os.path.join(config, 'baseline_provisional.yaml'),
            description='Signal thresholds file (provisional until milestone 7)'),
        DeclareLaunchArgument(
            'replay_dir', default_value=os.path.join(share, 'replay'),
            description='Folder with the exported replay CSVs'),
        Node(
            package='confidence_monitor',
            executable='monitor_node',
            name='monitor_node',
            output='screen',
            parameters=[
                os.path.join(config, 'monitor.yaml'),
                {'thresholds_file': thresholds},
            ],
        ),
        Node(
            package='confidence_monitor',
            executable='replay_node',
            name='replay_node',
            output='screen',
            parameters=[
                os.path.join(config, 'replay.yaml'),
                {
                    'scenario_file': PathJoinSubstitution(
                        [config, 'scenarios', [scenario, '.yaml']]),
                    'replay_dir': replay_dir,
                },
            ],
        ),
    ])
