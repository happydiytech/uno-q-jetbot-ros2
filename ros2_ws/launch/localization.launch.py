#!/usr/bin/env python3
"""map_server + AMCL + lifecycle manager, for localizing against a saved
map (config/nav2_params.yaml -> map_server.yaml_filename) instead of
running live SLAM.

Mutually exclusive with slam.launch.py: both publish the map->odom TF and
both would fight over ownership of the /map topic. Stop slam.launch.py
before running this. Run bringup.launch.py first either way.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

CONFIG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config')

LIFECYCLE_NODES = ['map_server', 'amcl']


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key='',
        param_rewrites={},
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(CONFIG_DIR, 'nav2_params.yaml'),
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        Node(
            package='nav2_map_server', executable='map_server',
            name='map_server', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_amcl', executable='amcl',
            name='amcl', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': LIFECYCLE_NODES,
                # Same reasoning as navigation.launch.py: this board's CPU
                # jitter under load trips the default bond heartbeat and
                # causes spurious full-stack resets.
                'bond_timeout': 0.0,
            }],
        ),
    ])
