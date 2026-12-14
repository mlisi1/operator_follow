"""Live operator following on the robot (lab / field tests). DRY RUN BY DESIGN: the only velocity output is
/follow/cmd_vel_gated, which nothing on the robot listens to. Wiring it to the base is a manual step of the humans
running a supervised test, never done here.

Runs: reflective_cluster_detector, hivis_color_detector, front/back depth_person_detector (with obstacle clouds),
operator_tracker, follow_goal_updater, and (nav2:=true) a Nav2 of its own in namespace /follow (controller with MPPI,
planner, bt_navigator with the follow-point tree), so it cannot clash with the robot's own Nav2.

Lock-on: ros2 service call /operator_tracker/lock std_srvs/srv/Trigger (operator alone in the handshake zone).
Release:  ros2 service call /operator_tracker/release std_srvs/srv/Trigger
The Nav2 follow task is started by follow_nav_starter on the first goal (after the lock), and again after Nav2 ends it.
Every topic is a launch argument (defaults: the names in the 2026-09 bags). Required from the robot stack:
  /velodyne_points (calibrated reflectivity in the intensity field), TF base_link -> velodyne and odom -> base_link,
  GLIM odometry, colour as raw sensor_msgs/Image (or CompressedImage with color_format:=compressed), aligned depth
  (raw 16UC1 Image, or the bags' zstd topic), /odometry/filtered for the Nav2 controller.
"""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as C, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue as V
from nav2_common.launch import RewrittenYaml

ARGS = [  # name, default, meaning
    ('use_sim_time', 'false', 'true only when replaying a bag with --clock'),
    ('nav2', 'true', 'start our own Nav2 in /follow (false: goals only, for another Nav2)'),
    ('mode', 'standalone', 'follow_goal_updater mode: standalone | corridor'),
    ('operator_behind', '', 'turn | hold; empty = the mode default (standalone turn, corridor hold)'),
    ('speed_max', '0.5', 'absolute speed cap of the goal updater and MPPI vx_max [m/s] (replays used 1.0)'),
    ('lidar_topic', '/velodyne_points', 'VLP-16 cloud with intensity'),
    ('profile', 'new_stack', 'robot geometry overrides: new_stack (URDF of 2026-11) | sept (the 2026-09 bags)'),
    ('footprint', "[[0.49, 0.40], [0.49, -0.40], [-0.62, -0.40], [-0.62, 0.40]]",
     'Nav2 footprint in base_link: track roller edges plus the 38 mm belt (jo_description, jo-zotac 2026-12-09)'),
    ('lidar_min_range', '0.0', 'Nav2 lidar obstacle min range [m]: 1.3 if the flag is on the robot (else it blocks turning); '
                               'the lidar then misses obstacles within ~0.9 m of the front edge (front depth covers from ~0.55 m)'),
    ('odom_topic', '/glim_ros/odometry/local', 'GLIM odometry, robot motion for the tracker (2026-09 bags: /glim_ros/odom)'),
    ('wheel_odom_topic', '/odometry/filtered', 'odometry with velocity, for the Nav2 controller (new stack: the local EKF /odometry/filtered; /odometry/local was not published at Crosslab 2026-12-11)'),
    ('color_format', 'raw', 'raw: sensor_msgs/Image (the robot publishes only raw colour, Crosslab 2026-12-11); compressed: CompressedImage (bags)'),
    ('front_color', '/front_camera/camera/color/image_raw', 'front colour (type per color_format)'),
    ('back_color', '/back_camera/camera/color/image_raw', 'back colour (type per color_format)'),
    ('depth_format', 'raw', 'raw: sensor_msgs/Image 16UC1; bag_gzip: the 2026-09 bags\' .../image_raw/zstd'),
    ('front_depth', '/front_camera/camera/aligned_depth_to_color/image_raw', 'front aligned depth'),
    ('back_depth', '/back_camera/camera/aligned_depth_to_color/image_raw', 'back aligned depth'),
    ('zone_x_min', '1.5', 'handshake zone in base_link [m]'), ('zone_x_max', '3.0', ''),
    ('zone_y_min', '-1.0', ''), ('zone_y_max', '1.0', ''),
    ('cmd_vel_out', 'cmd_vel_gated', 'gated velocity output, relative to /follow (default /follow/cmd_vel_gated, a dry run); '
                                      'a base topic (e.g. /cmd_vel) only when the humans running the test decide the robot drives'),
    ('cmd_vel_out_stamped', 'true', 'type of cmd_vel_out: true TwistStamped, false Twist (Jo\'s base takes Twist)'),
    ('rc_lock', 'false', 'true: flipping an RC switch away from its rest position (up) calls the lock service once; back to rest re-arms; needs bunker_msgs (Jo). '
                         'Any RC change also confirms the RC for the base safe mode'),
    ('rc_switch', 'swd', 'RC switch for rc_lock: swa | swc | swd (never swb: CAN/RC driving)'),
    ('rc_topic', '/bunker_rc_state', 'bunker_msgs/BunkerRCState'),
    ('rc_status_topic', '/bunker_status', 'bunker_msgs/BunkerStatus (RC signal loss bit)'),
]


def generate_launch_description():
    sim = {'use_sim_time': V(C('use_sim_time'), value_type=bool)}
    cfg = lambda pkg, f: os.path.join(share(pkg), 'config', f)
    prof = PathJoinSubstitution([share('operator_tracker'), 'config', ['live_', C('profile'), '.yaml']])  # loaded last
    depth = [Node(package='depth_person_detector', executable='depth_person_detector_node', name=n, output='screen',
                  parameters=[cfg('depth_person_detector', n + '.yaml'), sim,
                              {'obstacles.enabled': True, 'depth_format': C('depth_format'), 'color_format': C('color_format'),
                               'depth_topic': C(n), 'color_topic': C(n.replace('_depth', '_color'))}, prof])
             for n in ('front_depth', 'back_depth')]
    nav = RewrittenYaml(source_file=cfg('follow_goal_updater', 'nav2_standalone.yaml'), root_key='follow', convert_types=True,
                        param_rewrites={'use_sim_time': C('use_sim_time'), 'vx_max': C('speed_max'),
                                        'speed_limit_topic': 'speed_limit', 'goal_updater_topic': 'goal_update',
                                        'odom_topic': C('wheel_odom_topic'), 'footprint': C('footprint'),
                                        'obstacle_min_range': C('lidar_min_range')})
    nav2 = GroupAction(condition=IfCondition(C('nav2')), actions=[
        PushRosNamespace('follow'),
        Node(package='nav2_controller', executable='controller_server', name='controller_server', output='screen',
             parameters=[nav], remappings=[('cmd_vel', 'cmd_vel_in'), ('/trajectories', 'trajectories')]),   # -> /follow/cmd_vel_in, the gate's input; MPPI's absolute /trajectories -> /follow/trajectories
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen', parameters=[nav]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen', parameters=[nav]),
        Node(package='follow_goal_updater', executable='follow_nav_starter.py', name='follow_nav_starter', output='screen',
             parameters=[sim]),   # starts / restarts the follow task on goal_update (goals only)
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_follow', output='screen',
             parameters=[sim, {'autostart': True, 'bond_timeout': 0.0,
                               'node_names': ['controller_server', 'planner_server', 'bt_navigator']}]),
    ])
    z = ['x_min', 'x_max', 'y_min', 'y_max']
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=m) for n, d, m in ARGS] + [
        Node(package='reflective_cluster_detector', executable='reflective_cluster_detector_node',
             name='reflective_cluster_detector', output='screen',
             parameters=[cfg('reflective_cluster_detector', 'reflective_cluster_detector.yaml'), sim,
                         {'input_topic': C('lidar_topic')}, prof]),
        Node(package='hivis_color_detector', executable='hivis_color_detector_node', name='hivis_color_detector',
             output='screen', parameters=[cfg('hivis_color_detector', 'hivis_color_detector.yaml'), sim,
                                          {'front.topic': C('front_color'), 'back.topic': C('back_color'),
                                           'color_format': C('color_format')}, prof]),
        *depth,
        Node(package='operator_tracker', executable='operator_tracker_node', name='operator_tracker', output='screen',
             parameters=[cfg('operator_tracker', 'operator_tracker.yaml'), sim, {'odom_topic': C('odom_topic')},
                         {'zone.' + a: V(C('zone_' + a), value_type=float) for a in z}, prof]),
        Node(package='follow_goal_updater', executable='follow_goal_updater_node', name='follow_goal_updater',
             namespace='follow', output='screen',
             parameters=[cfg('follow_goal_updater', 'follow_goal_updater.yaml'), sim,
                         {'mode': C('mode'), 'operator_behind': C('operator_behind'),
                          'speed.max': V(C('speed_max'), value_type=float),
                          'costmap_topic': '/follow/global_costmap/costmap',
                          'cmd_vel_out_stamped': V(C('cmd_vel_out_stamped'), value_type=bool)}],
             remappings=[('speed_limit', '/follow/speed_limit'), ('cmd_vel_gated', C('cmd_vel_out'))]),
        Node(package='operator_tracker', executable='rc_lock_trigger_node', name='rc_lock_trigger', output='screen',
             condition=IfCondition(C('rc_lock')),
             parameters=[sim, {'switch': C('rc_switch'), 'rc_topic': C('rc_topic'), 'status_topic': C('rc_status_topic')}]),
        nav2,
    ])
