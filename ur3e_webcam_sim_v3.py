#!/usr/bin/env python3
"""SIMULATION ONLY. Pixel-relative XY tracking on a standard UR3e.
Requires course ur3e_traj_tools, MoveIt, Gazebo, OpenCV and ROS 2.
Do not connect a real robot or run a real hardware driver.
"""
import argparse
import copy
import os
import time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import PositionConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException
from ur3e_traj_tools.ur3e import fk, match_joints, check

MIN_Z = 0.20       # m above base (simulation only)
XY_RANGE = 0.05    # m each direction relative to anchor
Z_TOL = 0.005      # m
MAX_STEP = 0.005   # m per requested motion
MAX_SPEED = 0.15   # rad/s; check sampled trajectory, not hardware safety
PIXEL_GAIN = 0.00025  # m/pixel; arbitrary demo mapping, not calibration
LOSS_TIMEOUT = 0.50
REACQUIRE_FRAMES = 3
FILTER_ALPHA = 0.35
RETRY_DELAY = 0.35
MIN_STEP = 0.0015


def xyz(p):
    return np.array([p.position.x, p.position.y, p.position.z])


def sec(d):
    return d.sec + d.nanosec * 1e-9


def stretch_and_check(traj, anchor, actual_q):
    jt = traj.joint_trajectory
    idx = match_joints(jt.joint_names)
    if idx is None or len(jt.points) < 2:
        return False, 'No usable six-joint trajectory'
    q = np.array([[p.positions[i] for i in idx] for p in jt.points])
    t = np.array([sec(p.time_from_start) for p in jt.points])
    if not np.isfinite(q).all() or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        return False, 'Invalid trajectory'
    if np.max(np.abs(q[0] - actual_q)) > 0.035:
        return False, 'Start state mismatch'
    if np.max(np.abs(np.diff(q, axis=0))) > 0.10:
        return False, 'Large joint jump'
    # Check densely interpolated joint positions as well as planner samples.
    samples = [actual_q]
    for a, b in zip(np.vstack([actual_q, q[:-1]]), q):
        samples.extend(np.linspace(a, b, 11))
    for row in samples:
        p = fk(row)[:3, 3]
        if p[2] < MIN_Z or abs(p[2] - anchor[2]) > Z_TOL:
            return False, 'Tool height constraint violated'
        if np.any(np.abs(p[:2] - anchor[:2]) > XY_RANGE + 0.002):
            return False, 'XY constraint violated'
    max_v = float(np.max(np.abs(np.diff(q, axis=0) / np.diff(t)[:, None])))
    for p in jt.points:
        if p.velocities:
            max_v = max(max_v, max(abs(v) for v in p.velocities))
    scale = max(1.0, max_v / (MAX_SPEED * 0.9), 0.6 / max(t[-1], 1e-6))
    for p, ti in zip(jt.points, t):
        ns = round(float(ti * scale) * 1e9)
        p.time_from_start.sec = ns // 1000000000
        p.time_from_start.nanosec = ns % 1000000000
        p.velocities = [v / scale for v in p.velocities]
        p.accelerations = [a / scale**2 for a in p.accelerations]
    problems = check(t * scale, q, MAX_SPEED, MIN_Z)
    return not problems, '; '.join(problems)


class Tracker(Node):
    def __init__(self):
        super().__init__('webcam_xy_sim', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.plan = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.q = None
        self.js_at = -1e9
        self.clock_at = -1e9
        self.clock_ns = -1
        self.pose_issue = "Waiting for robot feedback"
        self.sub = self.create_subscription(JointState, '/joint_states', self.joints, qos_profile_sensor_data)
        self.clk = self.create_subscription(Clock, '/clock', self.on_sim_clock, qos_profile_sensor_data)

    def joints(self, msg):
        idx = match_joints(msg.name)
        if idx is not None and len(msg.position) >= len(msg.name):
            self.q = np.array([msg.position[i] for i in idx])
            self.js_at = time.monotonic()

    def on_sim_clock(self, msg):
        ns = msg.clock.sec * 10**9 + msg.clock.nanosec
        if ns != self.clock_ns:
            self.clock_ns = ns
            self.clock_at = time.monotonic()

    def pose(self):
        now = time.monotonic()
        if self.q is None or now - self.js_at > 0.8:
            self.pose_issue = 'No fresh six-joint feedback'
            return None
        if now - self.clock_at > 0.8:
            self.pose_issue = 'No advancing /clock; check Gazebo play and clock bridge'
            return None
        try:
            tr = self.buf.lookup_transform('base', 'tool0', Time())
        except TransformException as exc:
            self.pose_issue = f'TF unavailable: {exc}'
            return None
        p = Pose()
        p.position.x = tr.transform.translation.x
        p.position.y = tr.transform.translation.y
        p.position.z = tr.transform.translation.z
        p.orientation = tr.transform.rotation
        # Same nominal kinematics/frame must agree with live simulation TF.
        err = np.linalg.norm(fk(self.q)[:3, 3] - xyz(p))
        if not np.isfinite(err) or err > 0.008:
            self.pose_issue = f'FK/TF mismatch: {err*1000:.2f} mm'
            return None
        self.pose_issue = 'Robot feedback ready'
        return p

    def request(self, pose, anchor):
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base'
        req.group_name = 'ur_manipulator'
        req.link_name = 'tool0'
        req.start_state.is_diff = True
        req.waypoints = [pose]
        req.max_step = 0.002
        req.jump_threshold = 2.0
        req.avoid_collisions = True
        if hasattr(req, 'max_velocity_scaling_factor'):
            req.max_velocity_scaling_factor = 0.05
            req.max_acceleration_scaling_factor = 0.05
        constraint = PositionConstraint()
        constraint.header.frame_id = 'base'
        constraint.link_name = 'tool0'
        constraint.weight = 1.0
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2*XY_RANGE+0.004, 2*XY_RANGE+0.004, 2*Z_TOL])
        center = Pose()
        center.position.x, center.position.y, center.position.z = map(float, anchor)
        center.orientation.w = 1.0
        constraint.constraint_region = BoundingVolume(primitives=[box], primitive_poses=[center])
        req.path_constraints.position_constraints = [constraint]
        return self.plan.call_async(req)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--family', default='DICT_APRILTAG_36h11')
    parser.add_argument('--id', type=int, default=1)
    parser.add_argument('--sim-only', action='store_true', required=True)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '79' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Set ROS_DOMAIN_ID=79 and ROS_LOCALHOST_ONLY=1 in BOTH simulation terminals.')
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, args.family))
    modern = hasattr(aruco, 'ArucoDetector')
    if modern:
        params = aruco.DetectorParameters()
        detector = aruco.ArucoDetector(dictionary, params)
    else:
        params = aruco.DetectorParameters_create()
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise SystemExit('Cannot open webcam; try --camera 1 or 2')
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    rclpy.init(args=[])
    node = Tracker()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    enabled = False
    anchor = reference = orientation = None
    last_seen = -1e9
    visible_frames = 0
    filtered = None
    plan_visible = False
    retry_at = 0.0
    step_limit = MAX_STEP
    plan_f = send_f = result_f = handle = None
    plan_at = 0.0
    cancel_requested = False
    status = 'Press T to enable simulation tracking'
    print('SIM ONLY: T = start, S = stop, Q = quit. Hold marker still before pressing T.')
    print(f'Tracking marker {args.family}, ID {args.id}')
    last_status = None
    try:
        while rclpy.ok():
            # Drain ready callbacks without starving the camera UI. Keep one
            # executor attached instead of adding/removing the node every frame.
            until = time.monotonic() + 0.025
            for _ in range(100):
                executor.spin_once(timeout_sec=0.0)
                if time.monotonic() >= until:
                    break
            ok, frame = cap.read()
            if not ok:
                break
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = detector.detectMarkers(gray) if modern else aruco.detectMarkers(gray, dictionary, parameters=params)
            center = None
            previous_seen = last_seen
            if ids is not None:
                aruco.drawDetectedMarkers(frame, corners, ids)
                for c, i in zip(corners, ids.flatten()):
                    if int(i) == args.id:
                        center = c.reshape(4,2).mean(axis=0)
                        last_seen = time.monotonic()
                        break
            now = time.monotonic()
            if center is None:
                visible_frames = 0
                filtered = None
                plan_visible = False  # discard any pending plan based on old marker
            else:
                visible_frames += 1
                filtered = (center.copy() if filtered is None else
                            FILTER_ALPHA * center + (1.0-FILTER_ALPHA) * filtered)
            stable = center is not None and visible_frames >= REACQUIRE_FRAMES
            current = node.pose()
            if enabled and current is None:
                enabled = False
                status = 'Tracking stopped: ' + node.pose_issue
            elif enabled and (now-previous_seen > LOSS_TIMEOUT):
                enabled = False
                status = 'Tracking stopped: tag lost > 0.5 s; press T'
            elif enabled:
                cur = xyz(current)
                if (cur[2] < MIN_Z or abs(cur[2]-anchor[2]) > Z_TOL or
                        np.any(np.abs(cur[:2]-anchor[:2]) > XY_RANGE+0.002)):
                    enabled = False
                    status = 'Tracking stopped: current tool outside restriction'
            if not enabled and handle is not None and not cancel_requested:
                handle.cancel_goal_async()
                cancel_requested = True
            if plan_f is not None and plan_f.done():
                try:
                    res = plan_f.result()
                    if enabled and current is not None and stable and plan_visible:
                        if res.error_code.val != 1 or res.fraction < 0.999:
                            # Never execute a partial path. Hold and retry a smaller step.
                            step_limit = max(MIN_STEP, step_limit * 0.5)
                            retry_at = now + RETRY_DELAY
                            status = f'Path rejected ({res.fraction:.3f}, code {res.error_code.val}); holding'
                        else:
                            valid, why = stretch_and_check(res.solution, anchor, node.q)
                            if not valid:
                                enabled = False
                                status = why
                            else:
                                goal = ExecuteTrajectory.Goal(trajectory=res.solution)
                                send_f = node.execute.send_goal_async(goal)
                                step_limit = min(MAX_STEP, step_limit * 1.5)
                                status = 'Executing a small checked XY step'
                except Exception as e:
                    enabled = False
                    status = f'Planning error: {e}'
                plan_f = None
            elif plan_f is not None and now - plan_at > 3.0:
                enabled = False
                status = 'Planning timed out; waiting for service response'
            if send_f is not None and send_f.done():
                try:
                    handle = send_f.result()
                    cancel_requested = False
                    if handle.accepted:
                        result_f = handle.get_result_async()
                        if not enabled:
                            handle.cancel_goal_async()
                            cancel_requested = True
                    else:
                        enabled = False
                        status = 'Execution rejected'
                        handle = None
                except Exception as e:
                    enabled = False
                    status = f'Execution error: {e}'
                    handle = None
                send_f = None
            if result_f is not None and result_f.done():
                try:
                    code = result_f.result().result.error_code.val
                    if code != 1:
                        enabled = False
                        status = f'Motion stopped or failed ({code}); press T to re-anchor'
                    else:
                        status = 'Motion completed'
                except Exception:
                    enabled = False
                result_f = handle = None
                cancel_requested = False
            idle = all(v is None for v in (plan_f, send_f, result_f, handle))
            if enabled and not stable:
                status = 'Marker temporarily missing / reacquiring; no new motion'
            if enabled and idle and stable and current is not None and now >= retry_at:
                desired = anchor.copy()
                delta = (filtered-reference) * PIXEL_GAIN * np.array([1., -1.])
                desired[:2] += np.clip(delta, -XY_RANGE, XY_RANGE)
                cur = xyz(current)
                if cur[2] < MIN_Z or abs(cur[2]-anchor[2]) > Z_TOL or np.any(np.abs(cur[:2]-anchor[:2]) > XY_RANGE+0.002):
                    enabled = False
                    status = 'Current tool outside restriction'
                else:
                    d = desired-cur
                    distance = np.linalg.norm(d)
                    if distance > 0.002:
                        target = cur + d * min(1., step_limit/distance)
                        p = Pose()
                        p.position.x, p.position.y, p.position.z = map(float, target)
                        p.orientation = copy.deepcopy(orientation)
                        if node.plan.service_is_ready() and node.execute.server_is_ready():
                            plan_f = node.request(p, anchor)
                            plan_at = now
                            plan_visible = True
                            status = 'Checking Cartesian path'
                        else:
                            enabled = False
                            status = 'MoveIt service or execution action unavailable'
                    else:
                        status = 'Holding target position'
            if status != last_status:
                print(status, flush=True)
                last_status = status
            cv2.putText(frame, 'SIM ONLY | T: start | S: stop | Q: quit', (8,24), cv2.FONT_HERSHEY_SIMPLEX, .55, (0,255,255), 2)
            mode = ('TRACKING' if stable else 'REACQUIRING') if enabled else 'STOPPED'
            color = (0,255,0) if enabled and stable else ((0,255,255) if enabled else (0,0,255))
            cv2.putText(frame, mode, (8,50), cv2.FONT_HERSHEY_SIMPLEX, .65, color, 2)
            if current is not None:
                p = xyz(current)
                cv2.putText(frame, f'X {p[0]:.3f} Y {p[1]:.3f} Z {p[2]:.3f} m', (8,76), cv2.FONT_HERSHEY_SIMPLEX, .55, (255,255,255), 2)
            cv2.putText(frame, status[:85], (8,frame.shape[0]-12), cv2.FONT_HERSHEY_SIMPLEX,.42,(0,255,255),1)
            cv2.imshow('UR3e restricted webcam tracking - SIM ONLY',frame)
            key = cv2.waitKey(1) & 255
            if key in (ord('q'), ord('Q')):
                break
            if key in (ord('s'), ord('S')):
                enabled = False
                plan_visible = False
                status = 'Stopped by user'
            if key in (ord('t'), ord('T')) and not enabled:
                print('T pressed; detected IDs:', ids, '|', node.pose_issue, flush=True)
                move_groups = sum(name == 'move_group' and ns == '/' for name, ns in node.get_node_names_and_namespaces())
                if move_groups != 1:
                    status = f'Cannot enable: expected one /move_group, found {move_groups}'
                    print(status, flush=True)
                elif idle and stable and current is not None and xyz(current)[2] > MIN_Z+0.02:
                    anchor = xyz(current)
                    reference = filtered.copy()
                    step_limit = MAX_STEP
                    retry_at = 0.0
                    orientation = copy.deepcopy(current.orientation)
                    enabled = True
                    status = 'Tracking enabled'
                    print('Anchor XYZ (m):', anchor, flush=True)
                else:
                    if not stable:
                        status = f'Need stable marker ID {args.id}'
                    elif current is None:
                        status = node.pose_issue
                    elif not idle:
                        status = 'Previous motion still pending'
                    else:
                        status = f'Initial tool Z {xyz(current)[2]:.3f} m must exceed 0.22 m'
                    print('Cannot enable:', status, flush=True)
    finally:
        # A goal request may have been sent but not yet acknowledged.
        if send_f is not None and rclpy.ok():
            try:
                executor.spin_until_future_complete(send_f, timeout_sec=1.0)
                if send_f.done():
                    handle = send_f.result()
            except Exception:
                pass
        if handle is not None and handle.accepted:
            try:
                f = handle.cancel_goal_async()
                executor.spin_until_future_complete(f, timeout_sec=1.0)
            except Exception:
                pass
        cap.release()
        cv2.destroyAllWindows()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
