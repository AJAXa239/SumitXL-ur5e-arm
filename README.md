# SumitXL-ur5e-arm

Mobile pick and place in simulation. A Robotnik Summit XL base carrying a UR5e arm and a Robotiq 2F-85 gripper finds a cube with its wrist camera, picks it up, drives to another table and places it. Built with ROS 2 Jazzy, Gazebo Harmonic, Nav2, MoveIt 2 and BehaviorTree.CPP.

![Robot in the Gazebo lab world](792b6255-ac15-479b-9729-8e974973fdc7.gif)

## Mission
1. Detect the cube with the wrist camera (HSV colour and depth).
2. Creep forward until the cube is within reach.
3. Pick it (pre-grasp, straight-line descent, close, lift) and check that it left the table.
4. Stow the arm and navigate to the destination table.
5. Turn to face the table, place the cube and stow.

## Navigation
AMCL on a map built with SLAM Toolbox, the Smac 2D planner and the Regulated Pure Pursuit controller. A custom recovery tree clears the costmap, backs up and spins when no path is found.

![Nav2 map, costmaps and planned path in RViz](97b0dece-8b68-42b9-9ad6-3c37833dc897.gif)

## Manipulation
MoveIt 2 plans the UR5e motions. The gripper's mimic joints require the bullet-featherstone physics engine in Gazebo.

![MoveIt 2 motion planning in RViz](bff05300-3240-4045-8d45-77e1b1349816.gif)

## Packages
| Folder | Contents |
|---|---|
| `mobile_manip_description` | Robot model, worlds, maps, Nav2 config, cube detector, pick and place node |
| `mobile_manip_moveit_config` | MoveIt 2 configuration and launch |
| `mobile_manip_bt` | BehaviorTree.CPP runner and mission trees |
| `tools` | Stack launcher, batch runner and log analysis scripts |

## Setup
Requires Ubuntu 24.04 (or a derivative) with ROS 2 Jazzy and Gazebo Harmonic.

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/AJAXa239/SumitXL-ur5e-arm.git
vcs import . < SumitXL-ur5e-arm/dependencies.repos
cd ~/ros2_ws
rosdep install --from-paths src -i -y
colcon build
source install/setup.bash
```

## Run
Use one terminal per command, in this order. Source `~/ros2_ws/install/setup.bash` in each.

```bash
ros2 launch mobile_manip_description sim.launch.py
ros2 launch mobile_manip_description nav2.launch.py
ros2 launch mobile_manip_moveit_config sim_move_group.launch.py
ros2 run mobile_manip_description cube_detector.py --ros-args -p use_sim_time:=true -p color:=red
ros2 run mobile_manip_description pick_cube.py --ros-args -p use_sim_time:=true -p mode:=serve
ros2 run mobile_manip_bt bt_runner --ros-args -p use_sim_time:=true -p tree_file:=$HOME/ros2_ws/src/SumitXL-ur5e-arm/mobile_manip_bt/trees/fetch_to_table_a.xml
```

Restart the whole stack between runs.

## Results

**Problem:** pick motion planning (pre-grasp plan plus straight-line descent) often failed.

**What I did:** ran a plan-only benchmark with 100 trials per configuration, then changed goal tolerance, planning time and retry count.

| Configuration | First try | Within 3 tries | Within 6 tries |
|---|---|---|---|
| Baseline (5 mm, 0.05 rad, 5 s) | 29% | 69% | not measured |
| Improved (20 mm, 0.15 rad, 10 s) | 44% | 86% | not measured |
| Fast (20 mm, 0.15 rad, 1 s) | 50% | 85% | 99% |

**Result:** first-try success rose from 29% to 50%, and success within 3 tries from 69% to 85%. With 6 tries the fast configuration reached 99%. It is the one used in the mission.

## Limitations
- Simulation only.
- End-to-end mission success rate has not been measured.
- The benchmark measures planning only, not grasp execution.
- The simulation runs well below real time on the development laptop.
