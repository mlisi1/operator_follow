from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('reflective_cluster_detector'), 'config',
                       'reflective_cluster_detector.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='reflective_cluster_detector', executable='reflective_cluster_detector_node',
             name='reflective_cluster_detector', output='screen',
             parameters=[cfg, {'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
