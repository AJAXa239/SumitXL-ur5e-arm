#!/usr/bin/env python3
"""Build config/nav2_params.yaml for the Summit XL + UR5e robot.

Starts from the Nav2 defaults installed with nav2_bringup (so every node keeps the
parameters its installed version expects) and applies the robot-specific changes.
Usage: make_nav2_params.py <nav2_default_params.yaml> <output.yaml>
"""
import sys
import yaml

src, dst = sys.argv[1], sys.argv[2]
p = yaml.safe_load(open(src))

BASE = 'base_footprint'
# Summit XL chassis plus wheels, in base_footprint axes (x forward, y left), meters
FOOTPRINT = '[[0.35, 0.31], [0.35, -0.31], [-0.38, -0.31], [-0.38, 0.31]]'
CMD_VEL_TO_ROBOT = '/diff_drive_controller/cmd_vel'   # TwistStamped in Jazzy

# --- Localization: the robot spawns at the map origin facing +x -------------------
# Odometry comes from Gazebo (exact), so motion noise is kept small to avoid pose jitter.
a = p['amcl']['ros__parameters']
a.update(
    base_frame_id=BASE,
    odom_frame_id='odom',
    scan_topic='scan',
    laser_min_range=0.2,
    laser_max_range=10.0,
    min_particles=300,
    max_particles=1000,
    alpha1=0.05,
    alpha2=0.05,
    alpha3=0.05,
    alpha4=0.05,
    update_min_d=0.1,
    update_min_a=0.1,
    set_initial_pose=True,
    always_reset_initial_pose=False,
)
a['initial_pose'] = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}

# --- Behavior tree navigator --------------------------------------------------------
b = p['bt_navigator']['ros__parameters']
b['default_nav_to_pose_bt_xml'] = '/home/ajay/ros2_ws/src/mobile_manip_description/behavior_trees/nav_backup_recovery.xml'
b.update(robot_base_frame=BASE, odom_topic='/odom')

# --- Global planner: Smac 2D with path smoothing ------------------------------------
# The default behavior tree replans once per second; raw grid paths from NavFn change
# shape every time and make the controller steer left and right. Smoothed paths do not.
pl = p['planner_server']['ros__parameters']
pl['expected_planner_frequency'] = 1.0
pl['GridBased'] = {
    'plugin': 'nav2_smac_planner::SmacPlanner2D',
    'tolerance': 0.25,
    'downsample_costmap': False,
    'downsampling_factor': 1,
    'allow_unknown': True,
    'max_iterations': 1000000,
    'max_on_approach_iterations': 1000,
    'max_planning_time': 2.0,
    'cost_travel_multiplier': 6.0,
    'use_final_approach_orientation': False,
    'smoother': {
        'max_iterations': 1000,
        'w_smooth': 0.3,
        'w_data': 0.2,
        'tolerance': 1.0e-10,
    },
}

# --- Controller: regulated pure pursuit (light on CPU, stops cleanly at goals) ------
c = p['controller_server']['ros__parameters']
c['enable_stamped_cmd_vel'] = True
c['odom_topic'] = '/odom'
c['controller_frequency'] = 10.0
c['failure_tolerance'] = 1.0
c['progress_checker'].update(required_movement_radius=0.25, movement_time_allowance=15.0)
c['general_goal_checker'].update(xy_goal_tolerance=0.25, yaw_goal_tolerance=3.14)
c['FollowPath'] = {
    'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
    'desired_linear_vel': 0.35,
    'lookahead_dist': 0.5,
    'min_lookahead_dist': 0.35,
    'max_lookahead_dist': 0.8,
    'lookahead_time': 1.5,
    'rotate_to_heading_angular_vel': 0.4,
    'transform_tolerance': 0.1,
    'use_velocity_scaled_lookahead_dist': False,
    'min_approach_linear_velocity': 0.10,
    'approach_velocity_scaling_dist': 1.0,
    'use_collision_detection': True,
    'max_allowed_time_to_collision_up_to_carrot': 1.0,
    'use_regulated_linear_velocity_scaling': True,
    'use_cost_regulated_linear_velocity_scaling': False,
    'regulated_linear_scaling_min_radius': 0.9,
    'regulated_linear_scaling_min_speed': 0.20,
    'use_rotate_to_heading': True,
    'allow_reversing': False,
    'rotate_to_heading_min_angle': 1.0,
    'max_angular_accel': 2.0,
    'max_robot_pose_search_dist': 10.0,
}

# --- Costmaps ---------------------------------------------------------------------
# Local costmap (controller): exact rectangular footprint.
loc = p['local_costmap']['local_costmap']['ros__parameters']
loc['robot_base_frame'] = BASE
loc.pop('robot_radius', None)
loc['footprint'] = FOOTPRINT
loc['inflation_layer'].update(inflation_radius=0.55, cost_scaling_factor=3.0)

# Global costmap (planner): the planner only checks the robot center, so a long rectangular
# robot can clip an obstacle while turning around it. Planning with a circle that covers the
# whole footprint (circumscribed radius 0.49 m) keeps every planned path far enough away.
glo = p['global_costmap']['global_costmap']['ros__parameters']
glo['robot_base_frame'] = BASE
glo.pop('footprint', None)
glo['robot_radius'] = 0.60
glo['inflation_layer'].update(inflation_radius=1.2, cost_scaling_factor=1.5)

# --- Recovery behaviors ------------------------------------------------------------
bh = p['behavior_server']['ros__parameters']
bh.update(robot_base_frame=BASE, enable_stamped_cmd_vel=True, max_rotational_vel=0.8, simulate_ahead_time=0.6)

# --- Velocity chain: controller -> smoother -> collision monitor -> robot ----------
vs = p['velocity_smoother']['ros__parameters']
vs.update(
    enable_stamped_cmd_vel=True,
    stamp_smoothed_velocity_with_smoothing_time=True,
    odom_topic='/odom',
    max_velocity=[0.5, 0.0, 1.0],
    min_velocity=[-0.5, 0.0, -1.0],
    max_accel=[1.0, 0.0, 2.0],
    max_decel=[-1.0, 0.0, -2.0],
)
cmon = p['collision_monitor']['ros__parameters']
cmon.update(
    enable_stamped_cmd_vel=True,
    base_frame_id=BASE,
    odom_frame_id='odom',
    cmd_vel_out_topic=CMD_VEL_TO_ROBOT,
)
cmon['FootprintApproach']['time_before_collision'] = 0.8

# --- Docking server is unused here, keep it consistent -----------------------------
if 'docking_server' in p:
    d = p['docking_server']['ros__parameters']
    d.update(base_frame=BASE, enable_stamped_cmd_vel=True)

# --- Tight-space tuning: real footprint + thinner inflation in the global costmap ---
g = p['global_costmap']['global_costmap']['ros__parameters']
g.pop('robot_radius', None)
g['footprint'] = '[[0.35, 0.31], [0.35, -0.31], [-0.38, -0.31], [-0.38, 0.31]]'
g['inflation_layer']['inflation_radius'] = 0.65
g['inflation_layer']['cost_scaling_factor'] = 3.0

with open(dst, 'w') as f:
    f.write('# Generated by scripts/make_nav2_params.py from the installed Nav2 defaults.\n')
    yaml.safe_dump(p, f, sort_keys=False, default_flow_style=False)
print('wrote', dst)
