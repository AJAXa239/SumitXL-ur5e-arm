# Mobile Manipulation with Behavior Tree Recovery (Gazebo Harmonic)

## 1. Problem
Fetch-and-place in a cluttered scene fails because navigation, grasping, and motion planning each fail independently, and a fixed pipeline has no way to recover.

## 2. What I did
- Differential-drive base + 6-DOF arm + 2-finger gripper, controlled through ros2_control
- Nav2 for navigation, MoveIt 2 for manipulation
- BehaviorTree.CPP to sequence navigate -> pick -> navigate -> place
- Failure recovery: re-grasp, re-plan, re-navigate

## 3. Result
| Version | Runs | Task success | Mean time (s) |
|---|---|---|---|
| Baseline (no recovery) | 100 | TBD % | TBD |
| With recovery | 100 | TBD % | TBD |

Improvement: TBD percentage points

Demo video: TBD

## 4. What failed and why
TBD

## Run it
TBD (Docker one-command setup)
