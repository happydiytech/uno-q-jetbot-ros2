#!/usr/bin/env python3
"""Core Nav2 stack (planner, controller, behaviors, bt_navigator,
waypoint_follower, velocity_smoother) + lifecycle manager.

Deliberately hand-rolled instead of including nav2_bringup's
navigation_launch.py: that file also lifecycle-manages route_server,
collision_monitor and docking_server, none of which are configured for
this robot (no route graph, no dock) and would block bringup waiting to
activate. Run bringup.launch.py and slam.launch.py (or a map_server +
amcl localization launch) first so /scan, TF and /map are available.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

CONFIG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config')
SCRIPTS_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'scripts')

LIFECYCLE_NODES = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'behavior_server',
    'velocity_smoother',
    'bt_navigator',
    'waypoint_follower',
]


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
            package='nav2_controller', executable='controller_server',
            name='controller_server', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', 'cmd_vel_nav'), ('odom', '/wheel/odometry')],
        ),
        Node(
            package='nav2_smoother', executable='smoother_server',
            name='smoother_server', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_planner', executable='planner_server',
            name='planner_server', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_behaviors', executable='behavior_server',
            name='behavior_server', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_velocity_smoother', executable='velocity_smoother',
            name='velocity_smoother', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
            remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')],
        ),
        Node(
            package='nav2_bt_navigator', executable='bt_navigator',
            name='bt_navigator', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_waypoint_follower', executable='waypoint_follower',
            name='waypoint_follower', output='screen',
            parameters=[configured_params, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': LIFECYCLE_NODES,
                # Board is CPU/RAM constrained; under load, node heartbeats
                # can lag past the default bond_timeout, causing spurious
                # full-stack resets that abort in-flight goals. Disable
                # bond monitoring (0.0) rather than chase a timeout value.
                'bond_timeout': 0.0,
            }],
        ),
        # Not a ROS package (no colcon rebuild needed to edit it) -- plain
        # rclpy script relaying RViz's /goal_pose onto navigate_to_pose,
        # since bt_navigator only exposes that as an action, not a topic.
        ExecuteProcess(
            cmd=['python3', os.path.join(SCRIPTS_DIR, 'goal_pose_relay.py')],
            output='screen',
        ),
    ])
