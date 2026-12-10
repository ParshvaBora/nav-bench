#!/bin/bash
# Record showcase videos: the styled warehouse, people and robot shell, filmed by a camera
# that follows the robot, with an overview of the whole warehouse inset. One MP4 per scenario.
#   CONTROLLER=arc WORLD=dynamic FIRST=0 N=3 scripts/record_showcase.sh
# Output: $OUTDIR/<controller>_<world>_<scenario>.mp4 (default docs/showcase/).
# These runs are for looking at, never for the benchmark numbers (their CSV goes to /tmp).
set -u
CONTROLLER=${CONTROLLER:-arc}
WORLD=${WORLD:-dynamic}
FIRST=${FIRST:-0}
N=${N:-1}
SEED=${SEED:-42}
OUTDIR=${OUTDIR:-/ws/docs/showcase}
LOG=${LOG:-/tmp/showcase_launch.log}
mkdir -p "$OUTDIR"

set +u  # ROS setup scripts read unset variables
source /opt/ros/lyrical/setup.bash
source /ws/install/setup.bash
set -u

cleanup() {
  [ -n "${LAUNCH_PID:-}" ] && kill -INT -- -"$LAUNCH_PID" 2>/dev/null
  sleep 5   # lets the recorder close its last MP4
  "$(dirname "$0")/stop_sim.sh"
}
trap 'cleanup; exit 130' INT TERM

echo "showcase: controller=$CONTROLLER world=$WORLD scenarios $FIRST..$((FIRST + N - 1)) -> $OUTDIR"
# Nav2 bringup occasionally aborts (see run_benchmark.sh); the runner then exits with code 3
# before driving anything, so relaunching is safe.
for attempt in 1 2 3; do
  setsid ros2 launch nav_bench bench.launch.py controller:="$CONTROLLER" world:="$WORLD" \
    record:=true out_dir:="$OUTDIR" first_scenario:="$FIRST" > "$LOG" 2>&1 &
  LAUNCH_PID=$!
  rm -f /tmp/showcase.csv
  ros2 run nav_bench scenario_runner --ros-args \
    -p use_sim_time:=true -p controller:="$CONTROLLER" -p world:="$WORLD" \
    -p num_scenarios:="$N" -p first_scenario:="$FIRST" -p seed:="$SEED" \
    -p output_csv:=/tmp/showcase.csv -p timeout_s:=150.0 -p ready_timeout_s:=120.0 \
    2>&1 | grep --line-buffered -E "scenario [0-9]+:|ready|waiting|ERROR"
  rc=${PIPESTATUS[0]}
  sleep 4   # the recorder keeps a short tail after the last goal
  cleanup
  [ "$rc" -eq 3 ] || break
  echo "bringup failed (attempt $attempt), relaunching"
done
grep -h "wrote .*mp4" "$LOG" || echo "no video written, see $LOG"
ls -la "$OUTDIR"
