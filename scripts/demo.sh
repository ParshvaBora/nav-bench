#!/bin/bash
# Live demo: bring up the warehouse + Nav2 with one controller and drive the benchmark's
# seeded scenarios one after another, on a loop (Ctrl-C to stop).
#   CONTROLLER=arc WORLD=dynamic GUI=true scripts/demo.sh
#   GUI=true      -> Gazebo 3D window + RViz (map, plan, costmap, laser) on your display
#   FOXGLOVE=true -> foxglove_bridge on ws://localhost:8765 instead/as well
#   SHOWCASE=true -> styled warehouse, people and robot shell (same geometry; demo only)
set -u
CONTROLLER=${CONTROLLER:-arc}
WORLD=${WORLD:-dynamic}
GUI=${GUI:-false}
FOXGLOVE=${FOXGLOVE:-false}
SHOWCASE=${SHOWCASE:-false}
N=${N:-30}
FIRST=${FIRST:-0}
LOG=${LOG:-/tmp/demo_launch.log}

set +u  # ROS setup scripts read unset variables
source /opt/ros/lyrical/setup.bash
source /ws/install/setup.bash
set -u

stop() {
  echo "stopping demo"
  kill -INT -- -"$LAUNCH_PID" 2>/dev/null
  sleep 3
  "$(dirname "$0")/stop_sim.sh"
  exit 0
}
trap stop INT TERM

echo "demo: controller=$CONTROLLER world=$WORLD gui=$GUI showcase=$SHOWCASE foxglove=$FOXGLOVE (launch log: $LOG)"
setsid ros2 launch nav_bench bench.launch.py controller:="$CONTROLLER" world:="$WORLD" \
  gui:="$GUI" showcase:="$SHOWCASE" foxglove:="$FOXGLOVE" > "$LOG" 2>&1 &
LAUNCH_PID=$!

while true; do
  rm -f /tmp/demo.csv   # the demo never writes to results/
  ros2 run nav_bench scenario_runner --ros-args \
    -p use_sim_time:=true -p controller:="$CONTROLLER" -p world:="$WORLD" \
    -p num_scenarios:="$N" -p first_scenario:="$FIRST" -p output_csv:=/tmp/demo.csv \
    -p timeout_s:=150.0 -p ready_timeout_s:=300.0 \
    2>&1 | grep --line-buffered -E "scenario [0-9]+:|ready|waiting|ERROR"
  kill -0 "$LAUNCH_PID" 2>/dev/null || { echo "simulator exited, see $LOG"; exit 1; }
done
