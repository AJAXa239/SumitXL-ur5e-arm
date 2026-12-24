# SumitXL-ur5e-arm

Mobile pick and place in Gazebo Harmonic (ROS 2 Jazzy): Robotnik Summit XL, UR5e and Robotiq 2F-85, using Nav2, MoveIt 2 and BehaviorTree.CPP.

## Problem
Pick motion planning (pre-grasp plan plus straight-line descent) often failed on the first try.

## What I did
Benchmarked it with 100 plan-only trials per configuration and tuned goal tolerance, planning time and retry count.

## Result
| Config | First try | Within 3 tries | Within 6 tries |
|---|---|---|---|
| Baseline (5 mm, 0.05 rad, 5 s) | 29% | 69% | - |
| Improved (20 mm, 0.15 rad, 10 s) | 44% | 86% | - |
| Fast (20 mm, 0.15 rad, 1 s) | 50% | 85% | 99% |

## Limitations
Simulation only. End-to-end mission success rate has not been measured.

## Setup
    mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
    git clone https://github.com/AJAXa239/SumitXL-ur5e-arm.git
    vcs import . < SumitXL-ur5e-arm/dependencies.repos
    cd ~/ros2_ws && rosdep install --from-paths src -i -y
    colcon build && source install/setup.bash
