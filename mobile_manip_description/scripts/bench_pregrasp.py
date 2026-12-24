#!/usr/bin/env python3
"""Planning benchmark for the pick: pre-grasp plan + straight-line descent, plan only (the arm
does not move). Needs the sim and move_group (sim_move_group.launch.py).

  python3 bench_pregrasp.py --ros-args -p label:=improved -p n:=100 -p pos_tol:=0.02 \
      -p ori_tol:=0.15 -p plan_time:=10.0 -p tries:=3
  python3 bench_pregrasp.py --ros-args -p summary:=true

Every trial plans from the stowed pose to a pre-grasp pose above a randomly placed cube (the
same targets for every label: same seed) and then checks that the descent is feasible (>= 50
percent of the path, as in the real pick). A trial is "first try OK" if plan and descent work on
the first try, and "OK within tries" if any of up to `tries` tries works.
Rows go to results/bench_pregrasp.csv.
"""
import csv
import os
import random
import statistics
import time
from collections import defaultdict

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene, PositionConstraint)
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

ARM_JOINTS = ['ur_shoulder_pan_joint', 'ur_shoulder_lift_joint', 'ur_elbow_joint',
              'ur_wrist_1_joint', 'ur_wrist_2_joint', 'ur_wrist_3_joint']
HOME = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]
TOP_DOWN = (1.0, 0.0, 0.0, 0.0)
GROUP, TCP, BASE = 'ur_manipulator', 'gripper_tcp', 'base_link'
CUBE_Z = 0.21            # cube centre height in base_link, as measured in the real runs
PREGRASP_H = 0.12
GRASP_H = -0.03
DEFAULT_CSV = os.path.expanduser(
    '~/ros2_ws/src/mobile_manip_description/results/bench_pregrasp.csv')
HEADER = ['label', 'trial', 'x', 'y', 'first_ok', 'first_code', 'first_fraction',
          'final_ok', 'tries_used', 'first_plan_s']


def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 0.0
    p = k / n
    d = 1 + z * z / n
    c = p + z * z / (2 * n)
    m = z * ((p * (1 - p) / n + z * z / (4 * n * n)) ** 0.5)
    return (c - m) / d, (c + m) / d


def pct(k, n):
    lo, hi = wilson(k, n)
    return f'{100 * k / n:5.1f}% [{100 * lo:4.1f}-{100 * hi:4.1f}]'


def summarize(path):
    if not os.path.exists(path):
        print('no results yet:', path)
        return
    rows = defaultdict(list)
    with open(path) as f:
        for r in csv.DictReader(f):
            rows[r['label']].append(r)
    print(f"{'label':10s} {'n':>4s}  {'first try OK (95% CI)':>24s}  "
          f"{'OK within tries (95% CI)':>26s}  {'median 1st plan':>15s}")
    for label, rs in rows.items():
        n = len(rs)
        k1 = sum(r['first_ok'] == '1' for r in rs)
        k2 = sum(r['final_ok'] == '1' for r in rs)
        med = statistics.median(float(r['first_plan_s']) for r in rs)
        print(f'{label:10s} {n:4d}  {pct(k1, n):>24s}  {pct(k2, n):>26s}  {med:13.2f} s')
        plan_fail = sum(1 for r in rs if int(r['first_code']) != 1)
        desc_fail = sum(1 for r in rs
                        if int(r['first_code']) == 1 and float(r['first_fraction']) < 0.5)
        print(f'{"":10s}      first-try failures: {plan_fail} plan, {desc_fail} descent blocked')


class Bench(Node):
    def __init__(self):
        super().__init__('bench_pregrasp')
        self.declare_parameter('label', 'run')
        self.declare_parameter('n', 100)
        self.declare_parameter('tries', 3)
        self.declare_parameter('pos_tol', 0.02)
        self.declare_parameter('ori_tol', 0.15)
        self.declare_parameter('plan_time', 10.0)
        self.declare_parameter('gap', 0.004)
        self.declare_parameter('seed', 1)
        self.declare_parameter('summary', False)
        self.declare_parameter('csv', DEFAULT_CSV)
        self.move_cli = ActionClient(self, MoveGroup, 'move_action')
        self.cart_cli = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.scene_pub = self.create_publisher(PlanningScene, '/planning_scene', 10)

    def p(self, name):
        return self.get_parameter(name).value

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('no answer in time')
        return future.result()

    def plan(self, x, y):
        pose = Pose()
        pose.position.x, pose.position.y = float(x), float(y)
        pose.position.z = CUBE_Z + PREGRASP_H
        (pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w) = TOP_DOWN
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.SPHERE
        prim.dimensions = [float(self.p('pos_tol'))]
        pc = PositionConstraint()
        pc.header.frame_id = BASE
        pc.link_name = TCP
        pc.constraint_region.primitives.append(prim)
        pc.constraint_region.primitive_poses.append(pose)
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = BASE
        oc.link_name = TCP
        oc.orientation = pose.orientation
        tol = float(self.p('ori_tol'))
        oc.absolute_x_axis_tolerance = tol
        oc.absolute_y_axis_tolerance = tol
        oc.absolute_z_axis_tolerance = tol
        oc.weight = 1.0
        c = Constraints()
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = GROUP
        req.num_planning_attempts = 5
        req.allowed_planning_time = float(self.p('plan_time'))
        req.max_velocity_scaling_factor = 0.3
        req.max_acceleration_scaling_factor = 0.3
        req.start_state.is_diff = True
        req.start_state.joint_state.name = list(ARM_JOINTS)
        req.start_state.joint_state.position = list(HOME)
        req.goal_constraints = [c]
        goal.planning_options.plan_only = True
        t0 = time.time()
        handle = self.wait(self.move_cli.send_goal_async(goal), 15.0)
        if not handle.accepted:
            raise RuntimeError('goal rejected')
        result = self.wait(handle.get_result_async(), 120.0).result
        return (result.error_code.val, time.time() - t0,
                result.planned_trajectory.joint_trajectory)

    def surface(self, add, x=0.0, y=0.0):
        obj = CollisionObject()
        obj.header.frame_id = BASE
        obj.id = 'support_surface'
        if add:
            obj.operation = CollisionObject.ADD
            prim = SolidPrimitive()
            prim.type = SolidPrimitive.BOX
            prim.dimensions = [0.16, 0.20, 0.04]
            pose = Pose()
            pose.position.x, pose.position.y = float(x), float(y)
            pose.position.z = float(CUBE_Z - 0.02 + self.p('gap') - 0.02)
            pose.orientation.w = 1.0
            obj.primitives.append(prim)
            obj.primitive_poses.append(pose)
        else:
            obj.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(obj)
        self.scene_pub.publish(scene)
        time.sleep(0.4)

    def descent(self, x, y, traj):
        self.surface(True, x, y)
        try:
            req = GetCartesianPath.Request()
            req.header.frame_id = BASE
            req.start_state.is_diff = True
            req.start_state.joint_state.name = list(traj.joint_names)
            req.start_state.joint_state.position = list(traj.points[-1].positions)
            req.group_name = GROUP
            req.link_name = TCP
            wp = Pose()
            wp.position.x, wp.position.y = float(x), float(y)
            wp.position.z = CUBE_Z + GRASP_H
            (wp.orientation.x, wp.orientation.y,
             wp.orientation.z, wp.orientation.w) = TOP_DOWN
            req.waypoints = [wp]
            req.max_step = 0.002
            req.jump_threshold = 0.0
            req.avoid_collisions = True
            resp = self.wait(self.cart_cli.call_async(req), 30.0)
            return resp.fraction
        finally:
            self.surface(False)

    def run(self):
        if not self.move_cli.wait_for_server(timeout_sec=15.0):
            raise RuntimeError('move_action not available: is move_group running?')
        if not self.cart_cli.wait_for_service(timeout_sec=15.0):
            raise RuntimeError('compute_cartesian_path not available')
        t0 = time.time()
        while self.scene_pub.get_subscription_count() == 0 and time.time() - t0 < 10.0:
            time.sleep(0.1)
        label, n, tries = self.p('label'), int(self.p('n')), int(self.p('tries'))
        rng = random.Random(int(self.p('seed')))
        path = self.p('csv')
        os.makedirs(os.path.dirname(path), exist_ok=True)
        new = not os.path.exists(path)
        with open(path, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(HEADER)
            for i in range(n):
                x = rng.uniform(0.49, 0.56)
                y = rng.uniform(0.00, 0.08)
                first, final_ok, used = None, False, 0
                for t in range(tries):
                    used += 1
                    try:
                        code, dt, traj = self.plan(x, y)
                        ok_plan = code == MoveItErrorCodes.SUCCESS and len(traj.points) > 0
                        frac = self.descent(x, y, traj) if ok_plan else 0.0
                    except Exception as e:  # noqa: BLE001
                        self.get_logger().warn(f'trial {i} try {t + 1}: {e}')
                        code, dt, frac = -999, 0.0, 0.0
                    ok = code == MoveItErrorCodes.SUCCESS and frac >= 0.5
                    if t == 0:
                        first = (ok, code, frac, dt)
                    if ok:
                        final_ok = True
                        break
                w.writerow([label, i, f'{x:.3f}', f'{y:.3f}', int(first[0]), first[1],
                            f'{first[2]:.2f}', int(final_ok), used, f'{first[3]:.2f}'])
                f.flush()
                self.get_logger().info(
                    f'[{label}] trial {i + 1}/{n}: first try {"OK" if first[0] else "FAIL"}, '
                    f'within {tries}: {"OK" if final_ok else "FAIL"}')
        summarize(path)


def main():
    rclpy.init()
    node = Bench()
    try:
        if node.p('summary'):
            summarize(node.p('csv'))
        else:
            node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
