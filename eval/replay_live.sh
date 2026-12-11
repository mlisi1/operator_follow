#!/usr/bin/env bash
# Replay a new-stack bag through live.launch.py (sim time, profile new_stack, raw depth), domain 64, nothing to the base.
# Our own recorded outputs are NOT played (the replay republishes them); the replay's outputs are recorded to $OUT/out_bag.
# usage: eval/replay_live.sh <bag_dir> <out_name> [lock times in bag seconds, e.g. "55 111 125"]
# env: RATE (default 1.0), extra launch args in LAUNCH_ARGS.
#      RAW_COLOR=1: republish the bag's JPEG colour as raw sensor_msgs/Image, as the robot publishes it (live default);
#      otherwise the nodes read the bag's CompressedImage directly.
set -u
BAG=$1; NAME=$2; LOCKS=${3:-}
OUT=$(cd "$(dirname "$0")" && pwd)/out/replay_live/$NAME; rm -rf $OUT; mkdir -p $OUT
export ROS_DOMAIN_ID=64 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RCUTILS_LOGGING_BUFFERED_STREAM=0
set +u; source /opt/ros/jazzy/setup.bash; source /home/elechim/curb_test/install/setup.bash; source "$(cd "$(dirname "$0")/.." && pwd)/install/setup.bash"; set -u
RATE=${RATE:-1.0}
CA="color_format:=compressed front_color:=/front_camera/camera/color/image_raw/compressed back_color:=/back_camera/camera/color/image_raw/compressed"
RPS=""
if [ "${RAW_COLOR:-0}" = 1 ]; then
  CA=""
  for c in front back; do
    setsid ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw -p use_sim_time:=true \
      -r in/compressed:=/${c}_camera/camera/color/image_raw/compressed -r out:=/${c}_camera/camera/color/image_raw > $OUT/republish_$c.log 2>&1 &
    RPS="$RPS $!"
  done
fi
setsid ros2 launch operator_tracker live.launch.py use_sim_time:=true $CA ${LAUNCH_ARGS:-} > $OUT/launch.log 2>&1 & LP=$!
sleep 8
setsid ros2 bag record -o $OUT/out_bag -s mcap --use-sim-time \
  /operator_tracker/state /operator_tracker/people /operator_tracker/markers /operator_tracker/operator_pose \
  /reflective_cluster_detector/candidates /front_depth/candidates /back_depth/candidates \
  /hivis_color_detector/colors /front_depth/colors /back_depth/colors \
  /follow/follow_goal_updater/status /follow/goal_update /follow/cmd_vel_in /follow/cmd_vel_gated /rosout > $OUT/record.log 2>&1 & RP=$!
sleep 3
setsid ros2 bag play $BAG --clock 100 --rate $RATE --disable-keyboard-controls \
  --topics /velodyne_points /tf /tf_static /glim_ros/odometry/local /glim_ros/odom /odometry/filtered /odometry/local \
  /front_camera/camera/color/image_raw/compressed /back_camera/camera/color/image_raw/compressed \
  /front_camera/camera/aligned_depth_to_color/image_raw /back_camera/camera/aligned_depth_to_color/image_raw \
  /front_camera/camera/color/camera_info /back_camera/camera/color/camera_info \
  /front_camera/camera/aligned_depth_to_color/camera_info /back_camera/camera/aligned_depth_to_color/camera_info \
  > $OUT/play.log 2>&1 & BP=$!
T0=$(date +%s.%N)
for L in $LOCKS; do
  W=$(python3 -c "import time;print(max(0,$T0+$L/$RATE-time.time()))"); sleep $W
  echo "== lock at bag ${L}s" >> $OUT/lock.txt; ros2 service call /operator_tracker/lock std_srvs/srv/Trigger >> $OUT/lock.txt 2>&1
done
wait $BP; sleep 3
kill -TERM -- -$RP 2>/dev/null; for i in $(seq 30); do kill -0 $RP 2>/dev/null || break; sleep 0.5; done   # let the recorder close the mcap
kill -TERM -- -$LP 2>/dev/null; for p in $RPS; do kill -TERM -- -$p 2>/dev/null; done; sleep 5
for p in $RP $LP $RPS; do kill -KILL -- -$p 2>/dev/null; done
echo done $OUT
