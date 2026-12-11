#!/usr/bin/env bash
# Smoke test of live.launch.py on the strada bag (sim time, Sept profile), domain 64, nothing to the base.
# usage: eval/live_smoke.sh   (defaults: lock at 184 s, zone x 5-8 y 2-5, as run_demo.sh 1). Output: eval/out/live_smoke/
# --start-offset skips the bag's /tf_static, so base_link -> velodyne is published here (on the robot: robot_state_publisher).
set -u
OUT=$(cd "$(dirname "$0")" && pwd)/out/live_smoke; rm -rf $OUT; mkdir -p $OUT
export ROS_DOMAIN_ID=64 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RCUTILS_LOGGING_BUFFERED_STREAM=0
set +u; source /opt/ros/jazzy/setup.bash; source /home/elechim/curb_test/install/setup.bash; source "$(cd "$(dirname "$0")/.." && pwd)/install/setup.bash"; set -u
B=/home/elechim/curb_test/bags/prato-strada_2026-09-24_essential
setsid ros2 launch operator_tracker live.launch.py use_sim_time:=true profile:=sept depth_format:=bag_gzip odom_topic:=/glim_ros/odom \
  color_format:=compressed front_color:=/front_camera/camera/color/image_raw/compressed back_color:=/back_camera/camera/color/image_raw/compressed wheel_odom_topic:=/odometry/local \
  front_depth:=/front_camera/camera/aligned_depth_to_color/image_raw/zstd back_depth:=/back_camera/camera/aligned_depth_to_color/image_raw/zstd \
  zone_x_min:=${ZX0:-5.0} zone_x_max:=${ZX1:-8.0} zone_y_min:=${ZY0:-2.0} zone_y_max:=${ZY1:-5.0} > $OUT/launch.log 2>&1 & LP=$!
setsid ros2 run tf2_ros static_transform_publisher --x 0.03 --y 0.0286 --z 0.6 --frame-id base_link --child-frame-id velodyne > /dev/null 2>&1 & ST=$!
sleep 6
setsid ros2 topic echo /operator_tracker/state --field state > $OUT/state.txt 2>&1 & E1=$!
setsid ros2 topic echo /follow/cmd_vel_gated --field twist.linear.x > $OUT/gated.txt 2>&1 & E2=$!
setsid ros2 topic echo /follow/cmd_vel_in --field twist.linear.x > $OUT/cmdin.txt 2>&1 & E3=$!
setsid ros2 bag play $B --clock 100 --start-offset ${OFF:-178} --playback-duration ${DUR:-40} --disable-keyboard-controls \
  --topics /velodyne_points ${TFT:-/tf} /tf_static /glim_ros/odom /odometry/local \
  /front_camera/camera/color/image_raw/compressed /back_camera/camera/color/image_raw/compressed \
  /front_camera/camera/aligned_depth_to_color/image_raw/zstd /back_camera/camera/aligned_depth_to_color/image_raw/zstd > $OUT/play.log 2>&1 & BP=$!
sleep ${LK:-6}; ros2 service call /operator_tracker/lock std_srvs/srv/Trigger > $OUT/lock.txt 2>&1
wait $BP; sleep 2
for p in $E1 $E2 $E3 $LP $ST; do kill -INT -- -$p 2>/dev/null; done; sleep 4; for p in $E1 $E2 $E3 $LP $ST; do kill -KILL -- -$p 2>/dev/null; done
echo done
