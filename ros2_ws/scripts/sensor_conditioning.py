#!/usr/bin/env python3
"""Condition the controller board's raw sensor output before it reaches the
EKF. Two independent, separately-measured defects are corrected here.

1. GYRO YAW-RATE BIAS
   The gyro reads a non-zero yaw rate while the robot is motionless
   (measured +0.00131 rad/s ~= +4.5 deg/min, and it moves with temperature:
   a later run measured +0.00082). Fused as-is that becomes invented
   rotation -- heading creeps counter-clockwise while parked, corrupting
   SLAM. Wheel odometry reports exactly zero rotation at rest, so it gates
   a continuous re-estimate: whenever the base is still, the current gyro
   reading IS the bias. Continuous estimation (rather than a baked-in
   constant) is what tracks the thermal drift.

2. WHEEL TRANSLATION SCALE
   Wheel odometry under-reports distance by ~24% (measured 0.761 m over a
   1.0 m drive), so the estimated pose lags reality. The scan then renders
   behind the robot when driving forward and ahead of it when reversing,
   and repeated passes lay the same wall down at different offsets --
   the "parallel ghost walls" symptom.

   The firmware's own linear_correction parameter quantizes to 0.1 steps
   (established while calibrating angular_correction), so the correction is
   applied here in full float precision instead.

Both corrections are republished on new topics; nothing mutates the
driver's original output. See config/ekf.yaml for what is fused.
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

# 1.0 m driven / 0.761 m reported.
LINEAR_SCALE = 1.314

# The driver declares angular_velocity_covariance = 1e6 on ALL axes, including
# yaw rate -- i.e. "this measurement is worthless". robot_localization honours
# that and almost entirely ignores the channel, so fusing yaw rate with the
# driver's covariance loses ~80% of every turn (measured: 18.6 deg registered
# for a 91 deg rotation). The driver's own orientation covariance says yaw is
# trusted (0.05), so the 1e6 on the rate is a defect, not a real assessment.
#
# After bias correction the rate is genuinely good, so declare an honest
# variance. 1e-3 rad^2/s^2 ~= 0.03 rad/s std -- conservative for this MEMS
# gyro, without being so tight the filter refuses to accept anything else.
YAW_RATE_VARIANCE = 1e-3

# Wheel odometry reads exactly 0.0 at rest, so these only reject noise.
STATIONARY_LIN = 0.01   # m/s
STATIONARY_ANG = 0.01   # rad/s
# Samples of stillness before the first bias estimate is trusted.
WARMUP_SAMPLES = 50
# EMA weight for ongoing refinement. Deliberately small: bias moves on a
# thermal timescale, and a fast filter would chase gyro noise instead.
ALPHA = 0.001


class SensorConditioning(Node):
    def __init__(self):
        super().__init__('sensor_conditioning')
        self.stationary = False
        self.bias = None
        self.warmup = []

        self.imu_pub = self.create_publisher(Imu, '/imu/data_corrected', 20)
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odometry_scaled', 20)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_retimed', 10)
        self.create_subscription(Imu, '/imu/data', self._imu, 20)
        self.create_subscription(Odometry, '/wheel/odometry', self._odom, 20)
        self.create_subscription(LaserScan, '/scan', self._scan, 10)
        self.create_timer(10.0, self._log)
        self.get_logger().info(f'linear scale={LINEAR_SCALE}, estimating gyro bias')

    def _odom(self, m):
        t = m.twist.twist
        self.stationary = (abs(t.linear.x) < STATIONARY_LIN
                           and abs(t.linear.y) < STATIONARY_LIN
                           and abs(t.angular.z) < STATIONARY_ANG)

        # Scale velocity (what the EKF fuses) and pose (kept consistent for
        # anything that inspects this topic directly).
        m.twist.twist.linear.x *= LINEAR_SCALE
        m.twist.twist.linear.y *= LINEAR_SCALE
        m.pose.pose.position.x *= LINEAR_SCALE
        m.pose.pose.position.y *= LINEAR_SCALE
        self.odom_pub.publish(m)

    def _imu(self, m):
        gz = m.angular_velocity.z

        if self.stationary:
            if self.bias is None:
                self.warmup.append(gz)
                if len(self.warmup) >= WARMUP_SAMPLES:
                    self.bias = sum(self.warmup) / len(self.warmup)
                    self.get_logger().info(
                        f'initial gyro_z bias = {self.bias:+.6f} rad/s')
            else:
                self.bias = (1.0 - ALPHA) * self.bias + ALPHA * gz

        # Until an estimate exists, pass through uncorrected rather than
        # guessing -- a wrong bias is worse than a known-biased signal.
        m.angular_velocity.z = gz - (self.bias if self.bias is not None else 0.0)

        # Replace the driver's bogus 1e6 yaw-rate variance (see above), leaving
        # roll/pitch rate marked untrusted since they are genuinely unused.
        cov = list(m.angular_velocity_covariance)
        cov[8] = YAW_RATE_VARIANCE
        m.angular_velocity_covariance = cov

        self.imu_pub.publish(m)

    def _scan(self, m):
        """Re-stamp each scan at the midpoint of its sweep.

        rplidar_node stamps a scan at the START of the sweep (confirmed:
        scans arrive ~145ms old against a ~127ms sweep). Consumers -- both
        slam_toolbox and the Nav2 costmaps -- treat a scan as instantaneous
        at its timestamp, so every point in a 127ms sweep gets placed at the
        pose from the sweep's beginning.

        While translating that is a systematic backward displacement of
        velocity * (sweep/2): ~3cm at teleop's default 0.5 m/s, reversing
        when driving backwards. Stamping the midpoint instead centres the
        error, roughly halving it.

        This does NOT deskew the sweep -- points really are collected at
        different times and slam_toolbox has no motion compensation, so
        residual smear remains and is worst when driving fast. Driving
        slowly is still the effective mitigation.
        """
        half = m.scan_time * 0.5
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 + half
        m.header.stamp.sec = int(t)
        m.header.stamp.nanosec = int(round((t - int(t)) * 1e9))
        self.scan_pub.publish(m)

    def _log(self):
        if self.bias is None:
            self.get_logger().info('waiting for the base to be stationary to estimate gyro bias...')
        else:
            self.get_logger().info(
                f'gyro_z bias={self.bias:+.6f} rad/s  stationary={self.stationary}')


def main():
    rclpy.init()
    n = SensorConditioning()
    try:
        rclpy.spin(n)
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
