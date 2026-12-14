#!/bin/bash
# Headless run of the README Quick Start: exploration_sim.launch (unchanged upstream launch file:
# random-forest scene, quadrotor simulator, drifting odometry, CUDA depth renderer, mock loop
# closure, exploration planner), triggered by the exploration_start service; monitor.py reports
# exploration time/distance, loop closures, pose errors and the map error w.r.t. ground truth.
set -u
source /catkin_ws/devel/setup.bash
DEMO_OUT="${DEMO_OUT:-$(mktemp -d)}"
export DEMO_OUT
mkdir -p "$DEMO_OUT"
export ROS_LOG_DIR="$DEMO_OUT/ros_log"
export ROS_HOME="$DEMO_OUT/ros_home"
export ROS_MASTER_URI="http://localhost:$((11311 + ${ROS_DOMAIN_ID:-0}))"
echo "[demo] output directory: $DEMO_OUT (ROS_MASTER_URI=$ROS_MASTER_URI)"

# REINTEGRATION=0: ablation without map re-integration. Writes copies of the two upstream launch
# files with the loop-result remap switched to the upstream commented alternative /loop_fusion/NONE.
LAUNCH=(exploration_manager exploration_sim.launch)
if [ "${REINTEGRATION:-1}" = "0" ]; then
    SRC="$(rospack find exploration_manager)/launch"
    mkdir -p "$DEMO_OUT/launch"
    sed 's|to = "/loop_fusion/path_optimization_trigger"|to = "/loop_fusion/NONE"|' \
        "$SRC/algorithm_sim.xml" > "$DEMO_OUT/launch/algorithm_sim.xml"
    sed "s|\$(find exploration_manager)/launch/algorithm_sim.xml|$DEMO_OUT/launch/algorithm_sim.xml|" \
        "$SRC/exploration_sim.launch" > "$DEMO_OUT/launch/exploration_sim.launch"
    grep -n "loop_result" "$DEMO_OUT/launch/algorithm_sim.xml" | grep -v "<!--"
    LAUNCH=("$DEMO_OUT/launch/exploration_sim.launch")
    echo "[demo] ablation: map re-integration on loop closure disabled"
fi

stdbuf -oL roslaunch -p "${ROS_MASTER_URI##*:}" "${LAUNCH[@]}" \
    > "$DEMO_OUT/roslaunch.log" 2>&1 &
LAUNCH_PID=$!

python /opt/demo/monitor.py
RC=$?

kill -INT "$LAUNCH_PID" 2>/dev/null
for _ in $(seq 1 20); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 1; done
kill -9 "$LAUNCH_PID" 2>/dev/null
grep -E "to FINISH|exploration tast is triggered" "$DEMO_OUT/roslaunch.log" | head -5
exit $RC
