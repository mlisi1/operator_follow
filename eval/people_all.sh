#!/usr/bin/env bash
# People tracking on every bag with detections, same code and parameters for all (no per-bag settings).
# usage: eval/people_all.sh <tag> [extra tracker_offline options]   Output: eval/out/people_all/<tag>/<bag>.txt
set -u; cd "$(dirname "$0")"; TAG=$1; shift; O=out/people_all/$TAG; mkdir -p $O
set +u; source /opt/ros/jazzy/setup.bash; source ../install/setup.bash; set -u
L=labels
python3 people_eval.py out/depth/prato-strada/in_front_back.txt out/labels/prato-strada_cache.npz $L/prato-strada.clean.csv $L/prato-strada-2.clean.csv "$@" > $O/prato-strada.txt 2>&1 &
python3 people_eval.py out/depth/prato-curva-1219/in_front_back.txt out/labels/prato-curva-1219_cache.npz $L/prato-curva-1219.csv "$@" > $O/prato-curva-1219.txt 2>&1 &
for b in prato-curva prato-curva-1138 crosslab-1130; do
  ../install/operator_tracker/lib/operator_tracker/tracker_offline people "$@" < out/depth/$b/in_front_back.txt > $O/$b.raw &
done
wait
for b in prato-curva prato-curva-1138 crosslab-1130; do
  python3 - $O/$b.raw > $O/$b.txt <<'PY'
import sys, numpy as np
R = np.loadtxt(sys.argv[1]); C = R[(R[:, 2] == 2) & (R[:, 8] <= .5)]
print('confirmed tracks', len(np.unique(C[:, 1])), '| person-seconds', round(len(C) * .1, 1), '| unsure-only tracks', len(set(R[R[:, 2] == 1, 1]) - set(C[:, 1])))
PY
done
head -n 40 $O/*.txt
