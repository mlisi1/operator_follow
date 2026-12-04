#!/usr/bin/env bash
# RViz demo on a bag (no robot). usage: run_demo.sh [1|2|3] [rviz=true] [rate=1.0]
# 3: vest behind the robot in curva 11:38, 50-85 s.
# 1: vest passes the robot, 184-212 s.  2: vest beside the robot, 245-264 s.  Close RViz or Ctrl-C to stop.
HERE=$(cd "$(dirname "$0")/.." && pwd); source /opt/ros/jazzy/setup.bash; source "$HERE/install/setup.bash"
export ROS_DOMAIN_ID=62 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
BAG=prato-strada
case ${1:-1} in
  1) OFF=178; DUR=40; LOCK=6; Z="zone_x_min:=5.0 zone_x_max:=8.0 zone_y_min:=2.0 zone_y_max:=5.0";;
  2) OFF=240; DUR=24; LOCK=5; Z="zone_x_min:=-3.0 zone_x_max:=-1.0 zone_y_min:=1.0 zone_y_max:=3.0";;
  3) BAG=prato-curva-1138; OFF=44; DUR=44; LOCK=6; Z="zone_x_min:=-6.0 zone_x_max:=-1.5 zone_y_min:=-3.0 zone_y_max:=3.0";;
esac
RATE=${3:-1.0}
setsid ros2 launch operator_tracker demo.launch.py rviz:=${2:-true} $Z & LP=$!
trap 'kill -INT -- -$LP 2>/dev/null; kill $BP 2>/dev/null; sleep 2; kill -TERM -- -$LP 2>/dev/null' EXIT
sleep 6
ros2 bag play /home/elechim/curb_test/bags/${BAG}_2026-09-24_essential --clock 100 -r $RATE \
  --start-offset $OFF --playback-duration $DUR --disable-keyboard-controls --topics /velodyne_points /glim_ros/odom \
  /front_camera/camera/color/image_raw/compressed /back_camera/camera/color/image_raw/compressed \
  /front_camera/camera/aligned_depth_to_color/image_raw/zstd /back_camera/camera/aligned_depth_to_color/image_raw/zstd > /dev/null 2>&1 & BP=$!
sleep "$(python3 -c "print($LOCK/$RATE)")"
ros2 service call /operator_tracker/lock std_srvs/srv/Trigger
wait $BP
if [ "${2:-true}" = true ]; then echo "Replay finished. Close RViz to end."; while pgrep -s $LP rviz2 >/dev/null; do sleep 1; done; fi
