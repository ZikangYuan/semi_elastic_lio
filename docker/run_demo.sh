#!/usr/bin/env bash
# Give complete sequences to the Semi-Elastic-LIO node, one after the other, and score the poses.
set -eo pipefail
DATA_DIR=${DATA_DIR:-/data}
OUT_DIR=${OUT_DIR:-/out}
SEQUENCES=${SEQUENCES:-utbm_3}  # also: nclt_16 utbm_2 urban08
BETA=${BETA:-}
MOTION=${MOTION:-}
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
ROS_HOME=$(mktemp -d)
# Ceres starts the 16 threads of the config; they must not spin while they wait.
export ROS_HOME ROSCONSOLE_STDOUT_LINE_BUFFERED=1 OMP_WAIT_POLICY=passive
LAUNCH=
trap '[[ -z $LAUNCH ]] || kill "$LAUNCH" 2>/dev/null || true; wait' EXIT

run_sequence() {
  local name=$1 out=$OUT_DIR/$1 config utbm=false
  case $name in
    nclt*) config=nclt.yaml ;;
    utbm*) config=utbm.yaml utbm=true ;;
    *) config=kaist/$name.yaml ;;
  esac
  mkdir -p "$out"
  rm -f "${out:?}"/{pose,scans}.txt "${out:?}"/node.log
  echo "[demo] $name: $config, load average $(cut -d' ' -f1-3 /proc/loadavg)"
  roslaunch "$HERE/headless.launch" config:="$config" output_path:="$out" utbm:="$utbm" \
    beta:="$BETA" motion:="$MOTION" > "$out/node.log" 2>&1 &
  LAUNCH=$!
  until timeout 20 rosnode list 2>/dev/null | grep -q '^/lio_optimization$'; do
    kill -0 "$LAUNCH" || { cat "$out/node.log"; return 1; }
    sleep 1
  done
  sleep 3
  python "$HERE/play.py" "$DATA_DIR" "$name" "$out/scans.txt" || true
  if ! kill -0 "$LAUNCH" 2>/dev/null; then
    echo "[demo] $name: the node stopped before the end"
    tail -n 5 "$out/node.log"
  fi
  kill "$LAUNCH" 2>/dev/null || true
  wait "$LAUNCH" 2>/dev/null || true
  LAUNCH=
  echo "[demo] $name: finished, load average $(cut -d' ' -f1-3 /proc/loadavg)"
}

# shellcheck disable=SC2086
if ! python3 "$HERE/evaluate.py" --check "$DATA_DIR" $SEQUENCES; then
  echo "[demo] data missing: run docker/fetch_data.py <data> on the host first"
  echo "[demo] RESULT: FAIL"
  exit 1
fi
for name in $SEQUENCES; do
  run_sequence "$name"
done
# shellcheck disable=SC2086
python3 "$HERE/evaluate.py" "$DATA_DIR" "$OUT_DIR" $SEQUENCES | tee "$OUT_DIR/result.txt"
grep -q "RESULT: PASS" "$OUT_DIR/result.txt"
