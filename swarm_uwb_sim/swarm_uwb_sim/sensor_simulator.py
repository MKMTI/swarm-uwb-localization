#!/usr/bin/env python3
"""
IMU + Wheel Encoder Simulator
Reads ground-truth odometry and produces realistic noisy IMU and encoder data.
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Vector3Stamped


class SensorSimulator(Node):
    """One instance handles all robots."""

    def __init__(self):
        super().__init__('sensor_simulator')

        self.declare_parameter('num_robots', 4)
        self.declare_parameter('imu_rate_hz', 50.0)
        self.declare_parameter('encoder_rate_hz', 20.0)
        self.declare_parameter('wheel_base', 0.20)       # metres  (robot width ~20 cm)
        self.declare_parameter('wheel_radius', 0.033)    # metres
        self.declare_parameter('gyro_noise_std', 0.01)   # rad/s
        self.declare_parameter('accel_noise_std', 0.05)  # m/s²
        self.declare_parameter('encoder_noise_std', 0.002)  # m/tick-equiv

        self.num_robots      = self.get_parameter('num_robots').value
        self.imu_rate        = self.get_parameter('imu_rate_hz').value
        self.enc_rate        = self.get_parameter('encoder_rate_hz').value
        self.wheel_base      = self.get_parameter('wheel_base').value
        self.wheel_radius    = self.get_parameter('wheel_radius').value
        self.gyro_noise      = self.get_parameter('gyro_noise_std').value
        self.accel_noise     = self.get_parameter('accel_noise_std').value
        self.enc_noise       = self.get_parameter('encoder_noise_std').value

        # State per robot: {id: {'odom': Odometry, 'prev_odom': Odometry}}
        self.robot_state: dict[int, dict] = {}

        self.imu_pubs: dict[int, rclpy.publisher.Publisher] = {}
        self.enc_pubs: dict[int, rclpy.publisher.Publisher] = {}

        for i in range(1, self.num_robots + 1):
            self._register_robot(i)

        self.imu_timer = self.create_timer(1.0 / self.imu_rate, self.publish_imu)
        self.enc_timer = self.create_timer(1.0 / self.enc_rate, self.publish_encoders)
        self.get_logger().info("Sensor Simulator ready")

    # ------------------------------------------------------------------
    def _register_robot(self, robot_id: int):
        ns = f'robot_{robot_id}'
        self.robot_state[robot_id] = {'odom': None, 'prev_odom': None}

        self.create_subscription(
            Odometry,
            f'/{ns}/odom',
            lambda msg, rid=robot_id: self._odom_cb(msg, rid),
            10,
        )

        self.imu_pubs[robot_id] = self.create_publisher(
            Imu, f'/{ns}/imu/data', 10
        )
        self.enc_pubs[robot_id] = self.create_publisher(
            Float64MultiArray, f'/{ns}/wheel_encoders', 10
        )

    def add_robot(self, robot_id: int):
        if robot_id in self.robot_state:
            return
        self._register_robot(robot_id)

    # ------------------------------------------------------------------
    def _odom_cb(self, msg: Odometry, robot_id: int):
        self.robot_state[robot_id]['prev_odom'] = self.robot_state[robot_id]['odom']
        self.robot_state[robot_id]['odom']      = msg

    # ------------------------------------------------------------------
    def publish_imu(self):
        stamp = self.get_clock().now().to_msg()
        for rid, state in self.robot_state.items():
            odom = state['odom']
            if odom is None:
                continue

            msg = Imu()
            msg.header.stamp    = stamp
            msg.header.frame_id = f'robot_{rid}/imu_link'

            # Angular velocity (yaw rate) + noise
            w_z = odom.twist.twist.angular.z
            msg.angular_velocity.x = np.random.normal(0, self.gyro_noise)
            msg.angular_velocity.y = np.random.normal(0, self.gyro_noise)
            msg.angular_velocity.z = w_z + np.random.normal(0, self.gyro_noise)

            # Linear acceleration (approximate from velocity)
            vx = odom.twist.twist.linear.x
            msg.linear_acceleration.x = vx + np.random.normal(0, self.accel_noise)
            msg.linear_acceleration.y = np.random.normal(0, self.accel_noise)
            msg.linear_acceleration.z = 9.81 + np.random.normal(0, self.accel_noise * 0.1)

            # Orientation from odom
            msg.orientation = odom.pose.pose.orientation

            # Covariances (diagonal)
            # Covariances (diagonal) - must be exactly 9 floats
            an = float(self.accel_noise**2)
            gn = float(self.gyro_noise**2)
            msg.linear_acceleration_covariance  = [an, 0.0, 0.0,  0.0, an, 0.0,  0.0, 0.0, an]
            msg.angular_velocity_covariance     = [gn, 0.0, 0.0,  0.0, gn, 0.0,  0.0, 0.0, gn]
            msg.orientation_covariance          = [0.01, 0.0, 0.0,  0.0, 0.01, 0.0,  0.0, 0.0, 0.01]

            self.imu_pubs[rid].publish(msg)

    # ------------------------------------------------------------------
    def publish_encoders(self):
        stamp = self.get_clock().now().to_msg()
        for rid, state in self.robot_state.items():
            odom = state['odom']
            if odom is None:
                continue

            vx = odom.twist.twist.linear.x
            wz = odom.twist.twist.angular.z
            dt = 1.0 / self.enc_rate

            msg = Float64MultiArray()

            # Se parado, encoders dão zero sem ruído
            if abs(vx) < 0.005 and abs(wz) < 0.005:
                msg.data = [0.0, 0.0, dt]
                self.enc_pubs[rid].publish(msg)
                continue

            # Differential drive kinematics
            v_left  = vx - (wz * self.wheel_base / 2.0)
            v_right = vx + (wz * self.wheel_base / 2.0)

            # Convert to wheel angular velocity (rad/s) + noise (só quando em movimento)
            omega_l = (v_left  / self.wheel_radius) + np.random.normal(0, self.enc_noise)
            omega_r = (v_right / self.wheel_radius) + np.random.normal(0, self.enc_noise)

            msg.data = [omega_l, omega_r, dt]
            self.enc_pubs[rid].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
