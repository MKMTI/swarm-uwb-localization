#!/usr/bin/env python3
"""
Robot Motion Simulator
Simulates differential-drive robots responding to cmd_vel.
Publishes ground-truth /robot_N/odom.
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class SingleRobotSim:
    """State machine for one simulated robot."""

    def __init__(self, robot_id: int, x0: float, y0: float, theta0: float = 0.0):
        self.rid   = robot_id
        self.x     = x0
        self.y     = y0
        self.theta = theta0
        self.vx    = 0.0
        self.wz    = 0.0


class RobotMotionSimulator(Node):

    def __init__(self):
        super().__init__('robot_motion_simulator')

        self.declare_parameter('num_robots', 4)
        self.declare_parameter('layout_size', 1.0)
        self.declare_parameter('sim_rate_hz', 50.0)

        self.num_robots = self.get_parameter('num_robots').value
        layout          = self.get_parameter('layout_size').value
        self.sim_rate   = self.get_parameter('sim_rate_hz').value
        self.dt         = 1.0 / self.sim_rate

        # Ancora estatica no centro (0,0) - robots nos 4 cantos
        h = layout / 2.0
        init = {
            1: (-h, -h,  0.0),
            2: ( h, -h,  0.0),
            3: ( h,  h,  math.pi),
            4: (-h,  h,  math.pi),
        }

        self.robots: dict[int, SingleRobotSim] = {}
        self.odom_pubs: dict[int, rclpy.publisher.Publisher] = {}
        self.tf_broadcaster = TransformBroadcaster(self)

        for i in range(1, self.num_robots + 1):
            x0, y0, th0 = init.get(i, (0.0, 0.0, 0.0))
            self._register_robot(i, x0, y0, th0)

        self.timer = self.create_timer(self.dt, self.step)
        self.get_logger().info("Robot Motion Simulator ready")

    # ------------------------------------------------------------------
    def _register_robot(self, robot_id: int, x0=0.0, y0=0.0, theta0=0.0):
        ns = f'robot_{robot_id}'
        robot = SingleRobotSim(robot_id, x0, y0, theta0)
        self.robots[robot_id] = robot

        self.create_subscription(
            Twist, f'/{ns}/cmd_vel',
            lambda msg, r=robot: self._cmd_cb(msg, r), 10
        )
        self.odom_pubs[robot_id] = self.create_publisher(
            Odometry, f'/{ns}/odom', 10
        )

    def add_robot(self, robot_id: int, x0: float, y0: float, theta0: float = 0.0):
        if robot_id in self.robots:
            return
        self._register_robot(robot_id, x0, y0, theta0)

    # ------------------------------------------------------------------
    def _cmd_cb(self, msg: Twist, robot: SingleRobotSim):
        robot.vx = msg.linear.x
        robot.wz = msg.angular.z

    # ------------------------------------------------------------------
    def step(self):
        stamp = self.get_clock().now().to_msg()
        for rid, robot in self.robots.items():
            # Integrate motion
            robot.x     += robot.vx * math.cos(robot.theta) * self.dt
            robot.y     += robot.vx * math.sin(robot.theta) * self.dt
            robot.theta += robot.wz * self.dt
            robot.theta  = (robot.theta + math.pi) % (2 * math.pi) - math.pi

            # Publish odom
            odom = Odometry()
            odom.header.stamp    = stamp
            odom.header.frame_id = 'world'
            odom.child_frame_id  = f'robot_{rid}/base_link'
            odom.pose.pose.position.x = robot.x
            odom.pose.pose.position.y = robot.y
            odom.pose.pose.position.z = 0.0
            cy = math.cos(robot.theta / 2)
            sy = math.sin(robot.theta / 2)
            odom.pose.pose.orientation.w = cy
            odom.pose.pose.orientation.z = sy
            odom.twist.twist.linear.x  = robot.vx
            odom.twist.twist.angular.z = robot.wz
            self.odom_pubs[rid].publish(odom)

            # Ground-truth TF
            tf = TransformStamped()
            tf.header.stamp            = stamp
            tf.header.frame_id         = 'world'
            tf.child_frame_id          = f'robot_{rid}/base_link'
            tf.transform.translation.x = robot.x
            tf.transform.translation.y = robot.y
            tf.transform.translation.z = 0.0
            tf.transform.rotation      = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = RobotMotionSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
