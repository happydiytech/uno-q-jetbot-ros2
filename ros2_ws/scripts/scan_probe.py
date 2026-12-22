#!/usr/bin/env python3
"""Print what the lidar sees in the robot's PHYSICAL front sector.

Diagnostic aid: confirms whether a given obstacle actually produces returns
before blaming Nav2 tuning for hitting it. Some obstacles are genuinely
invisible to a 2D lidar -- transparent (glass/clear plastic), below the scan
plane, or too narrow to reliably hit between sweeps.

Note the bearing conversion: this robot's lidar is mounted 180 deg rotated
(see bringup.launch.py), so the scan's 180 deg bearing is straight ahead.
"""
import math
import sys
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

SECTOR_DEG = 25.0
MOUNT_OFFSET_DEG = 180.0


class ScanProbe(Node):
    def __init__(self):
        super().__init__('scan_probe')
        self.done = False
        self.create_subscription(LaserScan, '/scan', self.cb, 10)

    def cb(self, m):
        if self.done:
            return
        self.done = True
        pts = []
        for i, r in enumerate(m.ranges):
            if not math.isfinite(r):
                continue
            rel = math.degrees(m.angle_min + i * m.angle_increment) - MOUNT_OFFSET_DEG
            rel = (rel + 180.0) % 360.0 - 180.0
            if abs(rel) <= SECTOR_DEG:
                pts.append((rel, r))
        if not pts:
            print('NO returns in the front sector at all.')
            return
        pts.sort(key=lambda t: t[1])
        print(f'front sector +/-{SECTOR_DEG:.0f} deg, {len(pts)} returns')
        print(f'  nearest: {pts[0][1]:.3f} m at {pts[0][0]:+.1f} deg')
        # Histogram by range band, to make a discrete near object obvious
        # against the smooth background of a wall.
        for lo, hi in ((0.0, 0.4), (0.4, 0.6), (0.6, 0.8), (0.8, 1.0), (1.0, 1.5)):
            n = sum(1 for _, r in pts if lo <= r < hi)
            bar = '#' * min(n, 60)
            print(f'  {lo:.1f}-{hi:.1f} m : {n:4d} {bar}')


def main():
    rclpy.init()
    n = ScanProbe()
    end = time.time() + 10
    while time.time() < end and not n.done:
        rclpy.spin_once(n, timeout_sec=0.5)
    n.destroy_node()
    rclpy.shutdown()
    if not n.done:
        print('no scan received', file=sys.stderr)


if __name__ == '__main__':
    main()
