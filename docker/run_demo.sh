#!/bin/bash
# Headless LiDARTag demo (see the Dockerfile header for usage).
#  1. Synthetic positive control: simulated VLP-32C scans of a 1.22 m tag at
#     the Table I distances (face-on and 45 deg); detection rate, decoded ID,
#     pose error and per-scan time.
#  2. False-positive test (paper Table V) on a Google Cartographer Deutsches
#     Museum bag, if $BAG exists: both VLP-16 lasers with the authors'
#     cartographer.launch parameters; any detection is a false positive.
set -u
source /opt/catkin_ws/devel/setup.bash
OUT=${LIDARTAG_OUT:-$(mktemp -d)}
BAG=${BAG:-/data/b3-2016-04-05-15-51-36.bag}
RATE=${RATE:-0.5}
LAUNCH=/opt/catkin_ws/src/LiDARTag/docker/launch
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
status=0

echo "[demo] outputs in $OUT"
mkdir -p "$OUT/synth"
tot=0; det=0; cid=0; extra=0
if [ "${RUN_SYNTH:-1}" = 1 ]; then
  LIDARTAG_OUT="$OUT/synth" roslaunch "$LAUNCH/synth_headless.launch" 2>&1 \
    | grep -v -E "Writing CSV|Begining|Remaining Cluster|Computation:"
  read -r tot det cid extra < "$OUT/synth/synth_summary.txt"
fi
# positive control: tag found in >= 25% of scans, >= 90% of them with the right ID
synth_ok=$(python -c "print(int($det >= 0.25*$tot and $cid >= 0.9*max($det,1) and $tot > 0))")
echo "[demo] synthetic control: $det/$tot scans detected, $cid with correct ID, $extra extra detections"
[ "$synth_ok" = 1 ] || status=1

fp_txt="not run (no bag at $BAG)"
if [ -f "$BAG" ]; then
  fp_txt=""
  for laser in horizontal_laser_3d vertical_laser_3d; do
    mkdir -p "$OUT/$laser"
    roscore -p 11311 > "$OUT/$laser/roscore.log" 2>&1 &
    core=$!
    sleep 3
    roslaunch "$LAUNCH/cartographer_headless.launch" topic:=/$laser \
      outputs_path:="$OUT/$laser" > "$OUT/$laser/node.log" 2>&1 &
    node=$!
    sleep 8
    echo "[demo] playing $BAG ($laser) at rate $RATE"
    rosbag play -q -r "$RATE" "$BAG" > "$OUT/$laser/play.log" 2>&1
    sleep 10
    kill -INT $node; wait $node
    kill -INT $core; wait $core
    if python /opt/catkin_ws/src/LiDARTag/docker/eval_logs.py "$OUT/$laser" "$laser"; then
      fp_txt="$fp_txt $laser: 0 FP;"
    else
      fp_txt="$fp_txt $laser: FP or no scans;"
      status=1
    fi
  done
fi

if [ $status -eq 0 ]; then res=PASS; else res=FAIL; fi
echo "[demo] RESULT: $res (synthetic: $det/$tot detected, $cid correct ID; Cartographer:$fp_txt)"
exit $status
