#!/usr/bin/env bash
# M4 inside Nav2 on a bag replay, STANDALONE mode (test only; nothing drives a robot).
# usage: eval/m4_nav2.sh <bag_name> <tracker_in.txt> <mission.states> <out_dir> [start_offset=0] [duration=all] [domain=63] [rate=1.0]
# e.g.   eval/m4_nav2.sh prato-strada eval/out/depth/prato-strada/in_front_back.txt eval/out/m4/strada.states eval/out/m4_nav2/strada
# Private ROS domain, LOCALHOST discovery. The bag is played without /cmd_vel*, its costmaps and its /tf (remapped to
# /tf_bag: the driver gives odom -> base_link from the tracker's GLIM poses). The controller output goes to
# /follow/cmd_vel_in, the gate's output to /follow/cmd_vel_gated: nothing listens to either. Domains 73-76: curb_test.
set -u
HERE=$(cd "$(dirname "$0")/.." && pwd)
BAG=/home/elechim/curb_test/bags/${1}_2026-09-24_essential; TIN=$(realpath "$2"); ST=$(realpath "$3"); OUT=$(realpath -m "$4")
OFF=${5:-0}; DUR=${6:-}; export ROS_DOMAIN_ID=${7:-63} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RCUTILS_LOGGING_BUFFERED_STREAM=0
RATE=${8:-1.0}
case $ROS_DOMAIN_ID in 73|74|75|76) echo "domain $ROS_DOMAIN_ID belongs to curb_test"; exit 1;; esac
mkdir -p "$OUT"
set +u; source /opt/ros/jazzy/setup.bash; source /home/elechim/curb_test/install/setup.bash; source "$HERE/install/setup.bash"; set -u
T0=$(python3 -c "from rosbag2_py import Info; print(Info().read_metadata('$BAG','mcap').starting_time.nanoseconds/1e9)")
PIDS=()
bg() { local l=$1; shift; setsid "$@" > "$OUT/$l.log" 2>&1 & PIDS+=($!); }
bg driver python3 "$HERE/eval/m4_nav2_driver.py" "$TIN" "$ST" "$T0" "$OUT/nav2.npz"
sleep 2
# the bag first: Nav2's costmaps need odom -> base_link (from the driver, on /clock) to come up. Nav2 is up ~10 s later,
# so start the replay that much before the part of interest.
A=(--clock 100 -r "$RATE" --remap /tf:=/tf_bag --disable-keyboard-controls --start-offset "$OFF")
[ -n "$DUR" ] && A+=(--playback-duration "$DUR")
setsid ros2 bag play "$BAG" "${A[@]}" --topics /velodyne_points /tf_static /odometry/local \
  /front_camera/camera/color/image_raw/compressed /back_camera/camera/color/image_raw/compressed \
  /front_camera/camera/aligned_depth_to_color/image_raw/zstd /back_camera/camera/aligned_depth_to_color/image_raw/zstd \
  > "$OUT/play.log" 2>&1 & BP=$!
sleep 1
bg launch ros2 launch follow_goal_updater nav2_standalone_replay.launch.py ${NAV2_ARGS:-}
wait $BP
sleep 2
kill -INT -- -${PIDS[0]} 2>/dev/null; for i in $(seq 20); do grep -q saved "$OUT/driver.log" && break; sleep 0.5; done
for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null; done; sleep 3
for p in "${PIDS[@]}"; do kill -KILL -- -$p 2>/dev/null; done
grep saved "$OUT/driver.log"; echo "$OUT"
