"""Bag replay demo: detector + tracker + RViz. Bag topics only; nothing here sends motion commands."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as C
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as V

def generate_launch_description():
    s = {'use_sim_time': True}; z = ['x_min', 'x_max', 'y_min', 'y_max']; dz = ['1.5', '3.0', '-1.0', '1.0']
    t = share('operator_tracker')
    return LaunchDescription([DeclareLaunchArgument('zone_' + a, default_value=d) for a, d in zip(z, dz)] + [
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--x', '0.03', '--y', '0.029', '--z', '0.6',
             '--frame-id', 'base_link', '--child-frame-id', 'velodyne']),
        Node(package='reflective_cluster_detector', executable='reflective_cluster_detector_node', name='reflective_cluster_detector',
             parameters=[os.path.join(share('reflective_cluster_detector'), 'config', 'reflective_cluster_detector.yaml'), s]),
        Node(package='hivis_color_detector', executable='hivis_color_detector_node', name='hivis_color_detector',
             parameters=[os.path.join(share('hivis_color_detector'), 'config', 'hivis_color_detector.yaml'), s]),
        *[Node(package='depth_person_detector', executable='depth_person_detector_node', name=n,
               parameters=[os.path.join(share('depth_person_detector'), 'config', n + '.yaml'), s]) for n in ('front_depth', 'back_depth')],
        Node(package='operator_tracker', executable='operator_tracker_node', name='operator_tracker', output='screen',
             parameters=[os.path.join(t, 'config', 'operator_tracker.yaml'), s,
                         {'zone.' + a: V(C('zone_' + a), value_type=float) for a in z}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(t, 'rviz', 'demo.rviz')], parameters=[s],
             condition=IfCondition(C('rviz')))])
