#!/usr/bin/env python3
"""Drive the simulated robot along a fixed list of waypoints, using the
ground-truth pose, so that every recorded bag follows the same path.

The path covers straight runs along both tag columns, 90 degree turns, a
stop of STOP_SECONDS and the corridor north of the origin.

Usage (inside the container, with Gazebo running and use_sim_time):
    python3 drive_test_trajectory.py
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter

LIN_SPEED = 0.4     # m/s
ANG_SPEED = 0.6     # rad/s
POS_TOL = 0.05      # m
YAW_TOL = 0.02      # rad
START_DELAY = 8.0   # s of standstill before moving: time to send /initialpose
STOP_SECONDS = 10.0

# (x, y) waypoints in the map/world frame, or ('stop', seconds)
WAYPOINTS = [
    (1.5, 0.0),
    (1.5, -6.0),
    ('stop', STOP_SECONDS),
    (-3.5, -6.0),
    (-3.5, -0.5),
    (0.9, -0.5),
    (0.9, 5.0),
    ('stop', 3.0),
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Driver(Node):
    def __init__(self):
        super().__init__('test_trajectory_driver',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/p3d_ground_truth', self.on_truth, 10)
        self.pose = None
        self.idx = 0
        self.phase = 'wait'
        self.phase_start = None
        self.timer = self.create_timer(0.02, self.step)

    def on_truth(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, v, w):
        t = Twist()
        t.linear.x = v
        t.angular.z = w
        self.pub.publish(t)

    def step(self):
        if self.pose is None or self.now_s() == 0.0:
            return
        if self.phase_start is None:
            self.phase_start = self.now_s()
        if self.phase == 'wait':
            self.send(0.0, 0.0)
            if self.now_s() - self.phase_start > START_DELAY:
                self.phase = 'next'
            return
        if self.idx >= len(WAYPOINTS):
            self.send(0.0, 0.0)
            self.get_logger().info('Trajectory finished')
            raise SystemExit
        wp = WAYPOINTS[self.idx]
        if wp[0] == 'stop':
            if self.phase != 'stop':
                self.phase = 'stop'
                self.phase_start = self.now_s()
            self.send(0.0, 0.0)
            if self.now_s() - self.phase_start > wp[1]:
                self.idx += 1
                self.phase = 'next'
            return
        x, y, yaw = self.pose
        dx, dy = wp[0] - x, wp[1] - y
        dist = math.hypot(dx, dy)
        heading = math.atan2(dy, dx)
        err = wrap(heading - yaw)
        if dist < POS_TOL:
            self.send(0.0, 0.0)
            self.idx += 1
            self.phase = 'next'
            return
        if self.phase != 'drive' and abs(err) > YAW_TOL:
            self.phase = 'turn'
            self.send(0.0, max(-ANG_SPEED, min(ANG_SPEED, 2.0 * err)))
            return
        self.phase = 'drive'
        v = min(LIN_SPEED, 0.8 * dist + 0.05)
        self.send(v, max(-ANG_SPEED, min(ANG_SPEED, 2.0 * err)))


def main():
    rclpy.init()
    node = Driver()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.send(0.0, 0.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
