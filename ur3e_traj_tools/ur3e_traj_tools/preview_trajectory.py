#!/usr/bin/env python3
"""Show a CSV trajectory in RViz: the UR3e model moves, and the tool path is drawn as a line.

Nothing is sent to any robot or controller: this node only publishes /joint_states (what the
joints "are"), and robot_state_publisher turns that into the robot's frames for RViz.
Start it with the launch file (it also starts robot_state_publisher and RViz):
    ros2 launch ur3e_traj_tools preview.launch.py csv:=alice.csv
Stop your simulation first: it publishes /joint_states too.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker

from ur3e_traj_tools.ur3e import JOINTS, fk, read_csv, summary


def main():
    rclpy.init()
    node = Node('preview_trajectory')
    file = node.declare_parameter('file', 'trajectory.csv').value
    speed = node.declare_parameter('speed', 1.0).value        # 0.5 = half speed
    loop = node.declare_parameter('loop', True).value          # start again at the end

    times, q = read_csv(file)
    times = (times - times[0]) / speed
    node.get_logger().info(f'{file}: {summary(times, q)}')

    js_pub = node.create_publisher(JointState, '/joint_states', 10)
    # "Transient local": RViz gets the path even if it starts after this node.
    path_pub = node.create_publisher(Marker, '/trajectory_preview/tool_path',
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # The whole tool path, computed once with forward kinematics, in the `base` frame.
    path = Marker(type=Marker.LINE_STRIP, action=Marker.ADD, ns='tool_path', id=0)
    path.header.frame_id = 'base'
    path.scale.x = 0.003                                       # line width [m]
    path.color.r, path.color.g, path.color.b, path.color.a = 1.0, 0.3, 0.0, 1.0
    path.pose.orientation.w = 1.0
    path.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
                   for p in (fk(qi)[:3, 3] for qi in q)]
    path_pub.publish(path)

    start = [node.get_clock().now()]
    pause = 1.0                                                # seconds at the end before looping

    def tick():
        """50 times per second: publish the joint angles for the current time (interpolated)."""
        t = (node.get_clock().now() - start[0]).nanoseconds * 1e-9
        if t > times[-1] + pause:
            if loop:
                start[0] = node.get_clock().now()
                t = 0.0
            else:
                t = times[-1]
        angles = [float(np.interp(t, times, q[:, j])) for j in range(6)]
        msg = JointState(name=JOINTS, position=angles)
        msg.header.stamp = node.get_clock().now().to_msg()
        js_pub.publish(msg)

    node.create_timer(0.02, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
