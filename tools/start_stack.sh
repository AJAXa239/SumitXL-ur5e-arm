#!/bin/bash
source ~/ros2_ws/install/setup.bash
trap 'trap - INT TERM EXIT; kill 0' INT TERM EXIT
ros2 launch mobile_manip_description sim.launch.py > /tmp/sim.log 2>&1 &
timeout 180 bash -c 'until ros2 control list_controllers 2>/dev/null | grep -q "gripper_controller.*active"; do sleep 2; done'
ros2 launch mobile_manip_description nav2.launch.py > /tmp/nav2.log 2>&1 &
sleep 15
ros2 launch mobile_manip_moveit_config sim_move_group.launch.py > /tmp/moveit.log 2>&1 &
echo "sim, nav2 and moveit started. Logs: /tmp/sim.log /tmp/nav2.log /tmp/moveit.log. Ctrl+C stops all three."
wait
