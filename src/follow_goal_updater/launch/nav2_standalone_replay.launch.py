"""Replay only: standalone following inside Nav2 (follow_goal_updater mode standalone + Nav2 follow-point tree).

Runs the front/back depth nodes with their obstacle clouds, follow_goal_updater (namespace /follow) and Nav2
(controller, planner, bt_navigator). The controller output goes to /follow/cmd_vel_in, the gate's input; the gated
command /follow/cmd_vel_gated goes nowhere. The operator tracker topics and odom -> base_link come from the caller
(eval/m4_nav2_driver.py). Use a private ROS_DOMAIN_ID with ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (eval/m4_nav2.sh).
"""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    s = {'use_sim_time': True}
    nav = RewrittenYaml(source_file=os.path.join(share('follow_goal_updater'), 'config', 'nav2_standalone.yaml'), convert_types=True,
                        param_rewrites={'obstacle_min_range': LaunchConfiguration('lidar_min_range')})
    fgu = os.path.join(share('follow_goal_updater'), 'config', 'follow_goal_updater.yaml')
    depth = [Node(package='depth_person_detector', executable='depth_person_detector_node', name=n, output='log',
                  parameters=[os.path.join(share('depth_person_detector'), 'config', n + '.yaml'), s, {'obstacles.enabled': True}])
             for n in ('front_depth', 'back_depth')]
    return LaunchDescription([DeclareLaunchArgument('lidar_min_range', default_value='1.3',
                                                    description='lidar obstacle min range: 1.3 m hides the flag of the 2026-09 bags (pole and fabric)')] + depth + [
        Node(package='follow_goal_updater', executable='follow_goal_updater_node', name='follow_goal_updater',
             namespace='follow', output='screen', parameters=[fgu, {'mode': 'standalone'}],
             remappings=[('goal_update', '/goal_update'), ('speed_limit', '/follow/speed_limit')]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server', output='log',
             parameters=[nav], remappings=[('cmd_vel', '/follow/cmd_vel_in'), ('/trajectories', '/follow/trajectories')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='log', parameters=[nav]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='log', parameters=[nav]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_follow', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 0.0,
                          'node_names': ['controller_server', 'planner_server', 'bt_navigator']}]),
    ])
