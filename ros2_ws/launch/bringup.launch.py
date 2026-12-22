#!/usr/bin/env python3
"""Bring up the jetbot base (motors+odom+IMU), the RPLidar, and the
static base_link -> laser transform. Run this first, before slam.launch.py
or navigation.launch.py.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Wheel-odometry yaw calibrated against the IMU by spinning in place ~2
# rotations and comparing accumulated heading. Uncorrected, odometry
# under-reported rotation by ~15% (read ~604 deg for ~707 deg real), and that
# heading error compounds every turn until SLAM scan matching diverges
# (ghosted walls, scan/map misalignment that persists at rest).
#
# The firmware does NOT apply this as a plain multiplier -- measured
# odom/imu ratio was 0.855 at c=1.00 and 1.163 at c=1.17, i.e. roughly
# ratio proportional to c^2. Both a linear fit and a quadratic fit over
# those two points land on c ~= 1.08 for a 1.0 ratio. Re-derive empirically
# (do not assume linearity) if the drivetrain or firmware changes.
_WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EKF_CONFIG = os.path.join(_WS, 'config', 'ekf.yaml')
SCRIPTS_DIR = os.path.join(_WS, 'scripts')

# Left at the driver default. Heading no longer comes from wheel odometry at
# all (the EKF takes it from the IMU), so this factor is not load-bearing --
# and the value that would actually correct it is not representable anyway,
# see config/ekf.yaml for the measurements.
ANGULAR_CORRECTION = 1.0
# NOT yet measured -- 1.0 is the driver default, i.e. "uncalibrated".
# Verify with a straight-line drive over a measured distance before trusting
# translation scale.
LINEAR_CORRECTION = 1.0


def generate_launch_description():
    angular_correction = LaunchConfiguration('angular_correction')
    linear_correction = LaunchConfiguration('linear_correction')

    return LaunchDescription([
        DeclareLaunchArgument(
            'angular_correction', default_value=str(ANGULAR_CORRECTION),
            description='Scale factor for wheel-odometry yaw (see comment above).',
        ),
        DeclareLaunchArgument(
            'linear_correction', default_value=str(LINEAR_CORRECTION),
            description='Scale factor for wheel-odometry translation (unmeasured).',
        ),
        Node(
            package='jetbot_pro_ros2',
            executable='jetbot',
            name='jetbot',
            output='screen',
            parameters=[{
                # value_type=float is required: launch substitutions resolve
                # to strings, but the node declares these as doubles.
                'angular_correction': ParameterValue(angular_correction, value_type=float),
                'linear_correction': ParameterValue(linear_correction, value_type=float),
                # The EKF (see config/ekf.yaml) owns odom -> base_link now,
                # because this driver's odometry yaw is unusably inaccurate.
                # Two publishers of the same transform is undefined behaviour,
                # so the driver must not broadcast it.
                'publish_odom_transform': False,
            }],
        ),
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': '/dev/ttyACM1',
                'serial_baudrate': 115200,
                'frame_id': 'laser',
                'inverted': False,
                'angle_compensate': True,
            }],
        ),
        # Lidar is mounted centered on top of the chassis, but rotated 180
        # degrees relative to the chassis forward direction: verified by
        # measuring a known obstacle physically in front of the robot and
        # finding it at the scan's 180 deg bearing, not 0 deg.
        #
        # Without the yaw=pi below, the entire point cloud is mirrored
        # front-to-back. Odometry then says "moved forward" while the scan
        # implies "moved backward", so slam_toolbox's matcher fights dead
        # reckoning on every translation -- measured as a -0.52 m map->odom
        # correction against a +0.97 m odometry move, saturating at the
        # correlation search limit. Ghosted walls follow, since each pass
        # records the same wall at a contradictory pose.
        #
        # z is still an ESTIMATE (0.1 m); it was never measured.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_laser',
            arguments=['--x', '0', '--y', '0', '--z', '0.1',
                       '--yaw', '3.14159265', '--pitch', '0', '--roll', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'laser'],
        ),
        # The driver stamps IMU messages with frame_id "base_imu_link" but
        # never publishes a transform for it. Without this, robot_localization
        # silently drops every IMU message and the fused heading never works.
        # Identity offset: the IMU is on the controller board, close enough to
        # the base origin that the lever arm does not matter for yaw fusion.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_imu',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_imu_link'],
        ),
        # Corrects two measured defects in the driver's raw output before the
        # EKF sees them: the gyro's yaw-rate bias (~4.5 deg/min of invented
        # rotation at rest) and wheel odometry's ~24% short translation.
        ExecuteProcess(
            cmd=['python3', os.path.join(SCRIPTS_DIR, 'sensor_conditioning.py')],
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[EKF_CONFIG],
        ),
    ])
