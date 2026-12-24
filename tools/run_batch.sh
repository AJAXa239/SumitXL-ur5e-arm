#!/bin/bash
# usage: run_batch.sh N   (default 1)
N=${1:-1}
BATCH=~/mission_logs/batch_$(date +%Y%m%d_%H%M)
mkdir -p "$BATCH"
echo "run,result,wall_s,pre_grasp_attempts,descent_failures,missed_grasps,place_failures,nav_timeouts" > "$BATCH/results.csv"
source ~/ros2_ws/install/setup.bash
PATTERN="gz sim|move_group|nav2|bt_runner|pick_cube|cube_detector|rviz"
STACK_PID=""

cleanup() {
  if [ -n "$STACK_PID" ]; then kill -TERM -- "-$STACK_PID" 2>/dev/null; fi
  sleep 2
  pkill -f "$PATTERN" 2>/dev/null
  sleep 5
  pkill -9 -f "$PATTERN" 2>/dev/null
  STACK_PID=""
}
trap 'echo "interrupted"; cleanup; exit 1' INT TERM

for i in $(seq 1 "$N"); do
  echo "=== run $i of $N ==="
  cleanup
  rm -f /tmp/bt.log /tmp/pick.log /tmp/nav2.log /tmp/moveit.log /tmp/sim.log /tmp/detector.log /tmp/stack.out
  setsid ~/mission_tools/start_stack.sh > /tmp/stack.out 2>&1 &
  STACK_PID=$!
  if ! timeout 300 bash -c 'until grep -q "sim, nav2 and moveit started" /tmp/stack.out 2>/dev/null; do sleep 3; done'; then
    echo "$i,STACK_FAILED,0,0,0,0,0,0" >> "$BATCH/results.csv"
    continue
  fi
  ros2 run mobile_manip_description cube_detector.py --ros-args -p use_sim_time:=true -p color:=red > /tmp/detector.log 2>&1 &
  ros2 run mobile_manip_description pick_cube.py --ros-args -p use_sim_time:=true -p mode:=serve > /tmp/pick.log 2>&1 &
  timeout 120 bash -c 'until grep -q "serving /skill/detect" /tmp/pick.log 2>/dev/null; do sleep 2; done'
  T0=$(date +%s)
  timeout 1500 ros2 run mobile_manip_bt bt_runner --ros-args -p use_sim_time:=true -p tree_file:=/home/ajay/ros2_ws/src/mobile_manip_bt/trees/fetch_to_table_a.xml > /tmp/bt.log 2>&1
  T1=$(date +%s)
  if grep -q "mission SUCCESS" /tmp/bt.log; then R=SUCCESS; elif grep -q "mission FAILURE" /tmp/bt.log; then R=FAILURE; else R=TIMEOUT; fi
  PG=$(grep -c "pre-grasp (attempt" /tmp/pick.log)
  DF=$(grep -c "descent attempt .* failed" /tmp/pick.log)
  MG=$(grep -c "cube still on the table" /tmp/pick.log)
  PF=$(grep -c "skill place_a FAILED" /tmp/pick.log)
  NT=$(grep -c "NavigateToPose. timed out" /tmp/bt.log)
  echo "$i,$R,$((T1-T0)),$PG,$DF,$MG,$PF,$NT" >> "$BATCH/results.csv"
  mkdir -p "$BATCH/run_$i" && cp /tmp/{bt,pick,nav2,moveit,sim,detector}.log "$BATCH/run_$i"/ 2>/dev/null
  echo "run $i: $R in $((T1-T0)) s"
done
cleanup
echo
column -s, -t "$BATCH/results.csv"
echo "logs: $BATCH"
