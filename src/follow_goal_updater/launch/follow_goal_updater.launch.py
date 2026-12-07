# Replay only. cmd_vel_in / cmd_vel_gated are relative names: remap cmd_vel_in to the controller output of a
# replay Nav2 (e.g. /mppi_test/cmd_vel); cmd_vel_gated goes nowhere unless something in simulation listens.
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('follow_goal_updater'), 'config', 'follow_goal_updater.yaml')
    return LaunchDescription([Node(package='follow_goal_updater', executable='follow_goal_updater_node',
                                   name='follow_goal_updater', namespace='follow', parameters=[cfg], output='screen')])
