#!/usr/bin/env python3
"""Pick and place a cube with MoveIt 2 (move_group must be running).

mode:=serve  skill server for the behavior tree (std_srvs/Trigger services):
             /skill/detect, check_reach, pick, place, stow, check_reach_a, place_a
mode:=<skill name>  run one skill once and exit, e.g. mode:=pick

detect       gripper open, arm -> look pose, read /cube_pose, save the cube position
             in the map frame, arm -> home
check_reach  fails unless the saved cube is within ready_reach of the arm base
pick         pre-grasp -> descend -> close gripper -> lift
place        drop point on the first table (place_x, place_y)
check_reach_a / place_a   same for destination table A (place_a_x, place_a_y, place_a_z)
stow         arm -> home

ros2 run mobile_manip_description pick_cube.py --ros-args -p use_sim_time:=true -p mode:=serve
"""
import json
import os
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import ParallelGripperCommand
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import GetCartesianPath
from nav2_msgs.action import Spin
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

ARM_JOINTS = ['ur_shoulder_pan_joint', 'ur_shoulder_lift_joint', 'ur_elbow_joint',
              'ur_wrist_1_joint', 'ur_wrist_2_joint', 'ur_wrist_3_joint']
HOME = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
TOP_DOWN = (1.0, 0.0, 0.0, 0.0)  # (x, y, z, w): gripper_tcp z axis points straight down
ARM_BASE_X = 0.12                # the UR arm base sits 0.12 m behind base_link


def quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class PickCube(Node):
    def __init__(self):
        super().__init__('pick_cube')
        self.declare_parameter('mode', 'serve')
        self.declare_parameter('group', 'ur_manipulator')
        self.declare_parameter('tcp_link', 'gripper_tcp')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('look_pose', [0.0, -1.0, 1.6, -2.95, -1.57, 0.0])
        self.declare_parameter('plan_time', 1.0)
        self.declare_parameter('pose_tries', 6)
        self.declare_parameter('pick_tries', 3)
        self.declare_parameter('verify_lift', True)
        self.declare_parameter('pregrasp_height', 0.12)   # tcp above cube centre before descending
        self.declare_parameter('grasp_height', -0.03)     # tcp above cube centre when grasping
        self.declare_parameter('lift_height', 0.15)
        self.declare_parameter('gripper_joint', 'robotiq_85_left_knuckle_joint')
        self.declare_parameter('gripper_open', 0.0)
        self.declare_parameter('gripper_close', 0.45)
        self.declare_parameter('grip_miss_position', 9.0)
        self.declare_parameter('vel_scale', 0.3)
        self.declare_parameter('cube_file', os.path.expanduser('~/ros2_ws/cube_map_pose.json'))
        self.declare_parameter('place_x', 1.0)            # drop point on the first table, map frame
        self.declare_parameter('place_y', -0.25)
        self.declare_parameter('place_a_x', -1.422)          # drop point on table A, map frame
        self.declare_parameter('place_a_y', 2.016)
        self.declare_parameter('place_a_z', 0.327)        # cube centre height on the table
        self.declare_parameter('ready_reach_place', 0.74)
        self.declare_parameter('approach_yaw_a', 1.971)      # map yaw that squares the robot front to crate_1's south face
        self.declare_parameter('use_surface', True)          # stop descents with a virtual slab at table height
        self.declare_parameter('surface_gap_pick', 0.004)    # fingers stop this far above the table when grasping
        self.declare_parameter('surface_gap_place', 0.008)   # fingers stop this far above the table when placing
        self.declare_parameter('place_clearance', 0.02)   # cube bottom above the surface at release
        self.declare_parameter('ready_reach', 0.64)       # max horizontal reach to start a pick/place

        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.samples = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, '/cube_pose', self.on_cube, 10, callback_group=cb)
        self.move_cli = ActionClient(self, MoveGroup, 'move_action', callback_group=cb)
        self.exec_cli = ActionClient(self, ExecuteTrajectory, 'execute_trajectory',
                                     callback_group=cb)
        self.grip_cli = ActionClient(self, ParallelGripperCommand,
                                     '/gripper_controller/gripper_cmd', callback_group=cb)
        self.spin_cli = ActionClient(self, Spin, 'spin', callback_group=cb)
        self.scene_pub = self.create_publisher(PlanningScene, '/planning_scene', 10)
        self.cart_cli = self.create_client(GetCartesianPath, 'compute_cartesian_path',
                                           callback_group=cb)

        self.skills = {
            'detect': self.run_detect,
            'check_reach': self.run_check_reach,
            'pick': self.run_pick,
            'place': self.run_place,
            'stow': self.run_stow,
            'check_reach_a': self.run_check_reach_a,
            'place_a': self.run_place_a,
            'face_a': self.run_face_a,
        }
        for name, fn in self.skills.items():
            self.create_service(Trigger, f'/skill/{name}', self.make_handler(name, fn),
                                callback_group=cb)

    # ---------------------------------------------------------------- helpers
    def p(self, name):
        return self.get_parameter(name).value

    def info(self, msg):
        self.get_logger().info(msg)

    def wait(self, future, timeout):
        t0 = time.time()
        while rclpy.ok() and not future.done():
            if time.time() - t0 > timeout:
                raise TimeoutError('timed out waiting for a MoveIt/controller response')
            time.sleep(0.02)
        return future.result()

    def send_goal(self, client, goal, timeout):
        handle = self.wait(client.send_goal_async(goal), 10.0)
        if not handle.accepted:
            raise RuntimeError('goal was rejected')
        return self.wait(handle.get_result_async(), timeout).result

    def on_cube(self, msg):
        with self.lock:
            self.samples.append([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
            del self.samples[:-60]

    def wait_cube(self, n=15, timeout=15.0):
        with self.lock:
            self.samples.clear()
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                if len(self.samples) >= n:
                    return np.median(np.array(self.samples), axis=0)
            time.sleep(0.05)
        raise RuntimeError('no /cube_pose received: is cube_detector running and the cube in view?')

    def transform_point(self, point, target, source):
        deadline = time.time() + 10.0
        while True:
            try:
                tf = self.tf_buffer.lookup_transform(target, source, Time())
                break
            except Exception:  # noqa: BLE001
                if time.time() > deadline:
                    raise
                time.sleep(0.2)
        t = tf.transform.translation
        return quat_to_mat(tf.transform.rotation) @ np.asarray(point) + np.array([t.x, t.y, t.z])

    def load_cube(self):
        with open(self.p('cube_file')) as f:
            return json.load(f)

    def drop_point_a(self):
        return [self.p('place_a_x'), self.p('place_a_y'), self.p('place_a_z')]

    # ---------------------------------------------------------------- motion
    def plan_and_move(self, constraints, plan_time=10.0):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = self.p('group')
        req.num_planning_attempts = 5
        req.allowed_planning_time = float(plan_time)
        req.max_velocity_scaling_factor = self.p('vel_scale')
        req.max_acceleration_scaling_factor = self.p('vel_scale')
        req.start_state.is_diff = True
        req.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        result = self.send_goal(self.move_cli, goal, 120.0)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveGroup failed, error code {result.error_code.val}')

    def move_joints(self, values):
        c = Constraints()
        for name, value in zip(ARM_JOINTS, values):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(value)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        last = None
        for attempt in range(3):
            try:
                self.plan_and_move(c)
                return
            except RuntimeError as e:
                last = e
                self.get_logger().warn(f'joint goal attempt {attempt + 1}/3 failed: {e}')
                time.sleep(0.5)
        raise last

    def move_pose(self, x, y, z, quat):
        frame, link = self.p('base_frame'), self.p('tcp_link')
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.SPHERE
        prim.dimensions = [0.02]
        pc = PositionConstraint()
        pc.header.frame_id = frame
        pc.link_name = link
        pc.constraint_region.primitives.append(prim)
        pc.constraint_region.primitive_poses.append(pose)
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = frame
        oc.link_name = link
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = 0.15
        oc.absolute_y_axis_tolerance = 0.15
        oc.absolute_z_axis_tolerance = 0.15
        oc.weight = 1.0
        c = Constraints()
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        last = None
        tries = int(self.p('pose_tries'))
        for attempt in range(tries):
            try:
                self.plan_and_move(c, plan_time=self.p('plan_time'))
                return
            except RuntimeError as e:
                last = e
                self.get_logger().warn(f'pose goal attempt {attempt + 1}/{tries} failed: {e}')
                time.sleep(0.2)
        raise last

    def cartesian(self, x, y, z, quat, accept_partial=False):
        req = GetCartesianPath.Request()
        req.header.frame_id = self.p('base_frame')
        req.start_state.is_diff = True
        req.group_name = self.p('group')
        req.link_name = self.p('tcp_link')
        wp = Pose()
        wp.position.x, wp.position.y, wp.position.z = float(x), float(y), float(z)
        wp.orientation.x, wp.orientation.y, wp.orientation.z, wp.orientation.w = quat
        req.waypoints = [wp]
        req.max_step = 0.002 if accept_partial else 0.01
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = 0.1
        req.max_acceleration_scaling_factor = 0.1
        resp = self.wait(self.cart_cli.call_async(req), 20.0)
        min_fraction = 0.5 if accept_partial else 0.95
        if resp.fraction < min_fraction:
            raise RuntimeError(f'Cartesian path only {resp.fraction * 100:.0f}% feasible')
        if accept_partial and resp.fraction < 0.99:
            self.info(f'descent stopped at {resp.fraction * 100:.0f}% of the way (fingers at the surface clearance)')
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = resp.solution
        result = self.send_goal(self.exec_cli, goal, 60.0)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'ExecuteTrajectory failed, error code {result.error_code.val}')

    def gripper(self, position, timeout=20.0):
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self.p('gripper_joint')]
        goal.command.position = [float(position)]
        result = self.send_goal(self.grip_cli, goal, timeout)
        pos = None
        state = getattr(result, 'state', None)
        if state is not None and len(state.position) > 0:
            pos = float(state.position[0])
        self.info(f'gripper -> {position}: reached_goal={result.reached_goal}, '
                  f'stalled={result.stalled}, final={pos}')
        return pos

    # ---------------------------------------------------------------- support surface
    def publish_scene_object(self, obj):
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(obj)
        t0 = time.time()
        while self.scene_pub.get_subscription_count() == 0 and time.time() - t0 < 5.0:
            time.sleep(0.1)
        self.scene_pub.publish(scene)
        time.sleep(0.5)

    def set_surface(self, x, y, z_table, gap):
        """Put a thin slab at table height + gap into MoveIt's scene, so the descent stops before
        the fingers touch the table. It exists only in MoveIt, not in Gazebo."""
        if not self.p('use_surface'):
            return
        obj = CollisionObject()
        obj.header.frame_id = self.p('base_frame')
        obj.id = 'support_surface'
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [0.16, 0.20, 0.04]
        pose = Pose()
        pose.position.x, pose.position.y = float(x), float(y)
        pose.position.z = float(z_table + gap - 0.02)
        pose.orientation.w = 1.0
        obj.primitives.append(prim)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD
        self.publish_scene_object(obj)

    def clear_surface(self):
        if not self.p('use_surface'):
            return
        obj = CollisionObject()
        obj.header.frame_id = self.p('base_frame')
        obj.id = 'support_surface'
        obj.operation = CollisionObject.REMOVE
        self.publish_scene_object(obj)

    # ---------------------------------------------------------------- reach / place helpers
    def check_reach_point(self, label, point, frame, limit_param='ready_reach'):
        x, y, _ = self.transform_point(point, self.p('base_frame'), frame)
        reach = float(np.hypot(x + ARM_BASE_X, y))
        limit = self.p(limit_param)
        self.info(f'check_reach: {label} at horizontal reach {reach:.2f} m (limit {limit:.2f} m)')
        if reach > limit:
            raise RuntimeError(f'{label} out of reach ({reach:.2f} m)')

    def place_at(self, point_map):
        x, y, z = self.transform_point(point_map, self.p('base_frame'), self.p('map_frame'))
        reach = float(np.hypot(x + ARM_BASE_X, y))
        self.info(f'drop point in base_link: x={x:.3f} y={y:.3f} z={z:.3f} (horizontal reach {reach:.2f} m)')
        if reach > 0.80:
            raise RuntimeError('drop point is too far from the arm base; drive closer first')
        self.info('pre-place')
        self.move_pose(x, y, z + self.p('pregrasp_height'), TOP_DOWN)
        self.info('lower')
        extra = 0.0 if self.p('use_surface') else self.p('place_clearance')
        self.set_surface(x, y, z - 0.02, self.p('surface_gap_place'))
        try:
            self.cartesian(x, y, z + self.p('grasp_height') + extra, TOP_DOWN,
                           accept_partial=self.p('use_surface'))
        finally:
            self.clear_surface()
        self.info('release')
        self.gripper(self.p('gripper_open'))
        time.sleep(1.0)
        self.info('retreat')
        try:
            self.cartesian(x, y, z + self.p('lift_height'), TOP_DOWN, accept_partial=True)
        except RuntimeError as e:
            self.get_logger().warn(f'retreat incomplete ({e}); the cube is already released, the stow that follows clears the arm')
        self.info('done')

    # ---------------------------------------------------------------- skills
    def run_detect(self):
        self.gripper(self.p('gripper_open'))
        self.info('moving to look pose')
        self.move_joints(self.p('look_pose'))
        time.sleep(1.0)
        cube = self.wait_cube()
        in_map = self.transform_point(cube, self.p('map_frame'), self.p('base_frame'))
        with open(self.p('cube_file'), 'w') as f:
            json.dump({'frame': self.p('map_frame'), 'xyz': [float(v) for v in in_map]}, f)
        self.info(f'cube in base_link {np.round(cube, 3)}, in map {np.round(in_map, 3)}; saved')
        self.info('stowing arm')
        self.move_joints(HOME)

    def run_check_reach(self):
        data = self.load_cube()
        self.check_reach_point('cube', data['xyz'], data['frame'])

    def run_check_reach_a(self):
        self.check_reach_point('table A drop point', self.drop_point_a(), self.p('map_frame'),
                               'ready_reach_place')

    def run_pick(self):
        time.sleep(1.0)  # let the base settle after driving
        data = self.load_cube()
        x, y, z = self.transform_point(data['xyz'], self.p('base_frame'), data['frame'])
        reach = float(np.hypot(x + ARM_BASE_X, y))
        self.info(f'cube in base_link: x={x:.3f} y={y:.3f} z={z:.3f} (horizontal reach {reach:.2f} m)')
        if reach > 0.80:
            raise RuntimeError('cube is too far from the arm base; drive closer first')
        self.gripper(self.p('gripper_open'))
        tries = int(self.p('pick_tries'))
        for attempt in range(tries):
            self.info(f'pre-grasp (attempt {attempt + 1}/{tries})')
            self.move_pose(x, y, z + self.p('pregrasp_height'), TOP_DOWN)
            self.info('descend')
            self.set_surface(x, y, z - 0.02, self.p('surface_gap_pick'))
            try:
                self.cartesian(x, y, z + self.p('grasp_height'), TOP_DOWN,
                               accept_partial=self.p('use_surface'))
                break
            except Exception as e:
                self.get_logger().warn(f'descent attempt {attempt + 1}/{tries} failed: {e}')
                if attempt == tries - 1:
                    raise
            finally:
                self.clear_surface()
            self.info('re-planning: stow, then a new pre-grasp')
            self.run_stow()
        self.info('close gripper')
        miss = float(self.p('grip_miss_position'))
        pos = self.gripper(self.p('gripper_close'), timeout=60.0)
        if pos is not None and pos > miss:
            self.gripper(self.p('gripper_open'))
            raise RuntimeError(f'gripper closed on nothing (finger position {pos:.2f})')
        time.sleep(1.0)
        self.info('lift')
        self.cartesian(x, y, z + self.p('lift_height'), TOP_DOWN)
        if self.p('verify_lift'):
            try:
                seen = self.wait_cube(n=5, timeout=4.0)
            except RuntimeError:
                seen = None
            if seen is not None and np.linalg.norm(np.asarray(seen) - np.array([x, y, z])) < 0.03:
                raise RuntimeError('cube still on the table after the lift (grasp missed)')
        self.info('done')

    def run_place(self):
        data = self.load_cube()
        self.place_at([self.p('place_x'), self.p('place_y'), data['xyz'][2]])

    def run_place_a(self):
        time.sleep(1.0)  # let the base settle after driving
        self.place_at(self.drop_point_a())

    def run_face_a(self):
        x, y, _ = self.transform_point(self.drop_point_a(), self.p('base_frame'),
                                       self.p('map_frame'))
        p0 = self.transform_point([0.0, 0.0, 0.0], self.p('map_frame'), self.p('base_frame'))
        p1 = self.transform_point([1.0, 0.0, 0.0], self.p('map_frame'), self.p('base_frame'))
        yaw_now = float(np.arctan2(p1[1] - p0[1], p1[0] - p0[0]))
        err = self.p('approach_yaw_a') - yaw_now
        bearing = float(np.arctan2(np.sin(err), np.cos(err)))
        self.info(f'face_a: robot is {np.degrees(bearing):.0f} deg off the direction square to the crate face')
        if abs(bearing) < 0.05:
            return
        if not self.spin_cli.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Nav2 spin action is not available')
        goal = Spin.Goal()
        goal.target_yaw = bearing
        goal.time_allowance.sec = 40
        result = self.send_goal(self.spin_cli, goal, 80.0)
        if result.error_code != 0:
            raise RuntimeError(f'spin failed: {result.error_msg or result.error_code}')

    def run_stow(self):
        self.move_joints(HOME)

    def make_handler(self, name, fn):
        def handler(request, response):
            try:
                self.info(f'skill {name}: start')
                fn()
                response.success = True
                response.message = f'{name} done'
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'skill {name} FAILED: {e}')
                response.success = False
                response.message = str(e)
            return response
        return handler

    def run(self):
        for cli, name in ((self.move_cli, 'move_action'), (self.exec_cli, 'execute_trajectory'),
                          (self.grip_cli, 'gripper_cmd')):
            if not cli.wait_for_server(timeout_sec=10.0):
                raise RuntimeError(f'action server {name} not available (is move_group running?)')
        if not self.cart_cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('compute_cartesian_path not available (is move_group running?)')
        mode = self.p('mode')
        if mode == 'serve':
            self.info('serving ' + ', '.join(f'/skill/{n}' for n in self.skills))
            try:
                while rclpy.ok():
                    time.sleep(0.5)
            except KeyboardInterrupt:
                pass
        elif mode in self.skills:
            self.skills[mode]()
        else:
            raise RuntimeError(f'unknown mode {mode}')


def main():
    rclpy.init()
    node = PickCube()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    code = 0
    try:
        node.run()
    except Exception as e:  # noqa: BLE001
        node.get_logger().error(f'FAILED: {e}')
        code = 1
    rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
