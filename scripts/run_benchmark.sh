#!/bin/bash
# Run the controller benchmark inside the container.
#   CONTROLLERS="dwb rpp mppi arc" WORLDS="static dynamic" N=30 SEED=42 scripts/run_benchmark.sh
# Each (world, controller) gets a fresh simulator + Nav2 so runs never share state.
# Re-running is safe: scenarios already in $OUT are skipped (resume, never duplicate).
set -u
CONTROLLERS=${CONTROLLERS:-"dwb rpp mppi arc"}
WORLDS=${WORLDS:-"static dynamic"}
N=${N:-30}
SEED=${SEED:-42}
FIRST=${FIRST:-0}
OUT=${OUT:-/ws/results/raw/results.csv}
TRACES=${TRACES:-/ws/results/traces}
TIMEOUT=${TIMEOUT:-150.0}
READY_TIMEOUT=${READY_TIMEOUT:-240.0}
LOGDIR=${LOGDIR:-/ws/results/logs}
mkdir -p "$(dirname "$OUT")" "$LOGDIR"

set +u  # ROS setup scripts read unset variables
source /opt/ros/lyrical/setup.bash
source /ws/install/setup.bash
set -u

cleanup() {
  [ -n "${LAUNCH_PID:-}" ] && kill -INT -- -"$LAUNCH_PID" 2>/dev/null
  sleep 3
  "$(dirname "$0")/stop_sim.sh"
  LAUNCH_PID=""
}
trap 'cleanup; exit 130' INT TERM

for world in $WORLDS; do
  for ctrl in $CONTROLLERS; do
    echo "=== $world / $ctrl : $N scenarios (seed $SEED) ==="
    # Nav2 bringup occasionally aborts (first AMCL pose later than the costmap's TF
    # timeout). The runner then exits with code 3 before running any scenario, so a
    # relaunch cannot duplicate rows.
    for attempt in 1 2 3; do
      setsid ros2 launch nav_bench bench.launch.py controller:="$ctrl" world:="$world" \
        > "$LOGDIR/launch_${ctrl}_${world}.log" 2>&1 &
      LAUNCH_PID=$!
      ros2 run nav_bench scenario_runner --ros-args \
        -p use_sim_time:=true -p controller:="$ctrl" -p world:="$world" \
        -p num_scenarios:="$N" -p first_scenario:="$FIRST" -p seed:="$SEED" \
        -p output_csv:="$OUT" -p trace_dir:="$TRACES" -p timeout_s:="$TIMEOUT" \
        -p ready_timeout_s:="$READY_TIMEOUT" \
        -p robot_name:=turtlebot3_waffle -p lidar_x:=-0.064 \
        2>&1 | tee -a "$LOGDIR/runner_${ctrl}_${world}.log" | grep --line-buffered -E "scenario [0-9]+:|ready|waiting|ERROR|Traceback"
      rc=${PIPESTATUS[0]}
      cleanup
      [ "$rc" -eq 3 ] || break
      echo "bringup failed (attempt $attempt), relaunching"
    done
  done
done
echo "done -> $OUT"
