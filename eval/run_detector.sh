#!/usr/bin/env bash
# Replay a bag through reflective_cluster_detector, hivis_color_detector and depth_person_detector (front + back);
# record their output.
# usage: eval/run_detector.sh <bag_dir> <out_dir> [rate=1.0] [domain_id=61] [-- extra ros-args...]
# Uses its own ROS_DOMAIN_ID (localhost only) so it does not mix with other replays.
set -eo pipefail
BAG=$(realpath "$1"); OUT=$2; RATE=${3:-1.0}; DOM=${4:-61}
shift $(( $# < 4 ? $# : 4 )); [ "${1:-}" = "--" ] && shift
EXTRA=("$@")
HERE=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/jazzy/setup.bash
source "$HERE/install/setup.bash"
export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RCUTILS_LOGGING_BUFFERED_STREAM=0
mkdir -p "$OUT"; rm -rf "$OUT/candidates"
"$HERE/install/reflective_cluster_detector/lib/reflective_cluster_detector/reflective_cluster_detector_node" --ros-args -r __node:=reflective_cluster_detector \
  --params-file "$HERE/src/reflective_cluster_detector/config/reflective_cluster_detector.yaml" \
  -p use_sim_time:=true "${EXTRA[@]}" > "$OUT/node.log" 2>&1 &
NODE=$!
"$HERE/install/hivis_color_detector/lib/hivis_color_detector/hivis_color_detector_node" --ros-args -r __node:=hivis_color_detector \
  --params-file "$HERE/src/hivis_color_detector/config/hivis_color_detector.yaml" > "$OUT/color.log" 2>&1 &
COL=$!
DEPTH=()
for n in front_depth back_depth; do
  "$HERE/install/depth_person_detector/lib/depth_person_detector/depth_person_detector_node" --ros-args -r __node:=$n \
    --params-file "$HERE/src/depth_person_detector/config/$n.yaml" > "$OUT/$n.log" 2>&1 &
  DEPTH+=($!)
done
ros2 bag record -s mcap -o "$OUT/candidates" /reflective_cluster_detector/candidates /hivis_color_detector/colors \
  /front_depth/candidates /front_depth/colors /back_depth/candidates /back_depth/colors > "$OUT/record.log" 2>&1 &
REC=$!
sleep 3
ros2 bag play "$BAG" --clock 100 -r "$RATE" --topics /velodyne_points /tf /tf_static \
  /front_camera/camera/color/image_raw/compressed /back_camera/camera/color/image_raw/compressed \
  /front_camera/camera/aligned_depth_to_color/image_raw/zstd /back_camera/camera/aligned_depth_to_color/image_raw/zstd > "$OUT/play.log" 2>&1
sleep 2
# background jobs of a script ignore SIGINT, so use SIGTERM (rosbag2 closes the file on it)
for p in $REC $NODE $COL ${DEPTH[@]}; do kill -TERM $p 2>/dev/null || true; done
for i in $(seq 20); do kill -0 $REC 2>/dev/null || break; sleep 0.5; done
kill -KILL $NODE $REC $COL ${DEPTH[@]} 2>/dev/null || true
wait || true
[ -f "$OUT/candidates/metadata.yaml" ] && echo "done: $OUT/candidates" || { echo "recording not closed properly"; exit 1; }
