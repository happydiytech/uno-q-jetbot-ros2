#!/usr/bin/env python3
"""Relay RViz's "2D Nav Goal" tool (published on /goal_pose) into a
navigate_to_pose action goal. bt_navigator only exposes navigate_to_pose
as an action, not a topic subscription -- without this relay, clicking
RViz's goal tool silently does nothing.
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class GoalPoseRelay(Node):
    def __init__(self):
        super().__init__('goal_pose_relay')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._goal_handle = None
        self.create_subscription(PoseStamped, 'goal_pose', self._on_goal_pose, 10)
        self.get_logger().info('goal_pose_relay ready: /goal_pose -> navigate_to_pose')

    def _on_goal_pose(self, msg: PoseStamped):
        if self._goal_handle is not None and self._goal_handle.status in (
            GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
        ):
            self._goal_handle.cancel_goal_async()

        if not self._client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('navigate_to_pose action server not available')
            return

        goal = NavigateToPose.Goal()
        goal.pose = msg
        self.get_logger().info(
            f'Relaying /goal_pose ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) '
            f'in frame "{msg.header.frame_id}" to navigate_to_pose'
        )
        send_future = self._client.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('navigate_to_pose goal rejected')
            return
        self._goal_handle = handle
        self.get_logger().info('navigate_to_pose goal accepted')


def main():
    rclpy.init()
    node = GoalPoseRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
