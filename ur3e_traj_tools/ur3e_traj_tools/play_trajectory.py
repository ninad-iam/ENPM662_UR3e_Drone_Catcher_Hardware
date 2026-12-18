#!/usr/bin/env python3
"""Play a CSV trajectory on the UR3e: in Gazebo or on the real robot.

Steps:
    1. Read the CSV and check it (joint limits, joint speeds, tool height). A failed check:
       nothing is sent.
    2. Read where the arm is now (/joint_states) and plan a slow move to the first row.
    3. Print a summary and wait for Enter.
    4. Send everything as ONE joint trajectory to the trajectory controller, and wait.

Run:
    ros2 run ur3e_traj_tools play_trajectory --ros-args -p file:=alice.csv -p use_sim_time:=true   # Gazebo
    ros2 run ur3e_traj_tools play_trajectory --ros-args -p file:=alice.csv -p speed:=0.5           # real robot
"""

import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, get_action_names_and_types
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ur3e_traj_tools.ur3e import check, match_joints, read_csv, summary

ACTION_TYPE = 'control_msgs/action/FollowJointTrajectory'


def point(q, t):
    """One trajectory point: joint angles q, to be reached t seconds after the start."""
    return JointTrajectoryPoint(positions=[float(a) for a in q],
                                time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9)))


def current_state(node, timeout=10.0):
    """Wait for /joint_states with the 6 arm joints. Returns (the robot's joint names, angles) or None."""
    got = {}

    def on_msg(msg):
        idx = match_joints(list(msg.name))
        if idx is not None:
            got['state'] = ([msg.name[i] for i in idx], np.array([msg.position[i] for i in idx]))

    sub = node.create_subscription(JointState, '/joint_states', on_msg, 10)
    end = time.monotonic() + timeout          # wall-clock time: works with and without sim time
    while 'state' not in got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    return got.get('state')


def find_controller(node, wanted, timeout=10.0):
    """The FollowJointTrajectory action to use: `wanted` if given, else found automatically."""
    if wanted:
        return wanted
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
        found = [n for n, types in get_action_names_and_types(node) if ACTION_TYPE in types]
        scaled = [n for n in found if 'scaled_joint_trajectory_controller' in n]
        if scaled:
            return scaled[0]                  # the UR driver's default controller
        if len(found) == 1:
            return found[0]
        if len(found) > 1:
            raise ValueError(f'several trajectory controllers: {found}. Choose one with -p controller:=...')
    raise ValueError('no trajectory controller found: is the robot (or simulation) running?')


def main():
    rclpy.init()
    node = Node('play_trajectory')
    log = node.get_logger()
    file = node.declare_parameter('file', 'trajectory.csv').value
    speed = node.declare_parameter('speed', 1.0).value                 # 0.5 = half speed
    max_speed = node.declare_parameter('max_joint_speed', 1.0).value   # rad/s, any joint
    min_z = node.declare_parameter('min_tool_z', 0.05).value           # m, tool height in base
    approach_speed = node.declare_parameter('approach_speed', 0.3).value  # rad/s, to the 1st row
    confirm = node.declare_parameter('confirm', True).value            # wait for Enter
    controller = node.declare_parameter('controller', '').value        # '' = find it

    def stop(msg):
        log.error(msg)
        rclpy.shutdown()
        return 1

    # 1. Read and check. speed 0.5 makes every time twice as long.
    times, q = read_csv(file)
    times = (times - times[0]) / speed
    problems = check(times, q, max_speed, min_z)
    if problems:
        for p in problems:
            log.error(p)
        return stop('Not sent.')

    # 2. Where is the arm now, and what does this robot call its joints?
    state = current_state(node)
    if state is None:
        return stop('No /joint_states with the 6 UR arm joints: is the robot (or simulation) running? '
                    'If you just restarted Gazebo, the old one may still be closing: '
                    'stop the simulation, wait a minute and try again.')
    names, now = state
    try:
        controller = find_controller(node, controller)
    except ValueError as e:
        return stop(str(e))
    approach = max(3.0, np.abs(q[0] - now).max() / approach_speed)    # at least 3 s

    # 3. Summary, then wait for the user.
    log.info(f'{file} at speed {speed:g}: {summary(times, q)}')
    log.info(f'Controller: {controller}')
    log.info(f'First: move to the first row in {approach:.1f} s '
             f'(largest joint change {np.abs(q[0] - now).max():.2f} rad)')
    if confirm:
        try:
            input('Press Enter to move the robot, Ctrl+C to cancel: ')
        except (KeyboardInterrupt, EOFError):
            return stop('Cancelled.')

    # 4. One trajectory: the first row after `approach` s, then every row at its own time.
    traj = JointTrajectory(joint_names=names)
    for qi, ti in zip(q, times):
        traj.points.append(point(qi, approach + ti))

    client = ActionClient(node, FollowJointTrajectory, controller)
    client.wait_for_server()
    log.info('Sending trajectory...')
    goal = client.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj))
    rclpy.spin_until_future_complete(node, goal)
    if not goal.result().accepted:
        return stop('The controller rejected the trajectory.')
    result = goal.result().get_result_async()
    rclpy.spin_until_future_complete(node, result)
    code = result.result().result.error_code
    log.info(f'Done, error code {code} (0 = OK)')
    rclpy.shutdown()
    return 0 if code == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
