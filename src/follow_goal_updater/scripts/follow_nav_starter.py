#!/usr/bin/env python3
"""Starts Nav2's follow task: NavigateToPose with the follow-point tree on the first goal_update, and again on the next
goal_update after Nav2 ends the task (it aborts on a stale goal during holds). Sends goals only, never velocities.
Topics are relative: run it in the same namespace as follow_goal_updater and Nav2 (/follow in live.launch.py).
Parameter bt_xml: the behaviour tree (default Nav2's follow_point.xml).
"""
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class Starter(Node):
    def __init__(self):
        super().__init__('follow_nav_starter')
        self.bt = self.declare_parameter('bt_xml', '/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/follow_point.xml').value
        self.active = False
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(PoseStamped, 'goal_update', self.on_goal, 10)

    def on_goal(self, m):
        if self.active or not self.nav.server_is_ready(): return
        g = NavigateToPose.Goal(); g.pose = m; g.behavior_tree = self.bt
        self.active = True
        self.get_logger().info('starting the follow task')
        self.nav.send_goal_async(g).add_done_callback(self.on_accept)

    def on_accept(self, f):
        h = f.result()
        if not h.accepted:
            self.get_logger().warn('follow task rejected'); self.active = False; return
        h.get_result_async().add_done_callback(self.on_done)

    def on_done(self, f):
        self.get_logger().info(f'follow task ended (status {f.result().status}); restarts on the next goal')
        self.active = False


def main():
    rclpy.init(); n = Starter()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
