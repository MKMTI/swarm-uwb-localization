#!/usr/bin/env python3
"""
Swap Positions Script
======================
Robot 1 → posição do Robot 2
Robot 2 → posição do Robot 3
Robot 3 → posição do Robot 4
Robot 4 → posição do Robot 1

Lê as posições actuais de /swarm/poses, depois envia os goals.
Monitoriza o progresso até todos chegarem.

Uso:
  ros2 run swarm_uwb_sim swap_positions

Ou directamente:
  python3 swap_positions.py
"""

import rclpy
from rclpy.node import Node
import math
import time

from geometry_msgs.msg import Point
from std_msgs.msg import String
from swarm_uwb_interfaces.msg import SwarmPoseArray, SwarmPose


class SwapPositions(Node):

    def __init__(self):
        super().__init__('swap_positions')

        self.declare_parameter('tolerance', 0.08)   # metros — chegou ao destino
        self.tol = self.get_parameter('tolerance').value

        # Estado
        self.poses: dict[int, SwarmPose] = {}
        self.goals: dict[int, tuple] = {}       # {robot_id: (goal_x, goal_y)}
        self.arrived: dict[int, bool] = {}
        self.goals_sent = False

        # Subscrição
        self.create_subscription(
            SwarmPoseArray, '/swarm/poses', self._poses_cb, 10)

        # Publishers de goals (um por robot)
        self.goal_pubs = {}
        for i in range(1, 5):
            self.goal_pubs[i] = self.create_publisher(
                Point, f'/robot_{i}/set_goal', 10)

        # Timer para monitorizar
        self.create_timer(0.5, self._monitor)

        self.get_logger().info("Swap Positions — a aguardar poses dos 4 robots...")

    def _poses_cb(self, msg: SwarmPoseArray):
        for sp in msg.poses:
            self.poses[sp.robot_id] = sp

        # Quando tiver os 4, enviar goals uma vez
        if not self.goals_sent and len(self.poses) >= 4:
            self._send_goals()

    def _send_goals(self):
        # Ler posições actuais
        p1 = (self.poses[1].x, self.poses[1].y)
        p2 = (self.poses[2].x, self.poses[2].y)
        p3 = (self.poses[3].x, self.poses[3].y)
        p4 = (self.poses[4].x, self.poses[4].y)

        # Definir swap: 1→2, 2→3, 3→4, 4→1
        self.goals = {
            1: p2,   # robot 1 vai para onde está o robot 2
            2: p3,   # robot 2 vai para onde está o robot 3
            3: p4,   # robot 3 vai para onde está o robot 4
            4: p1,   # robot 4 vai para onde está o robot 1
        }

        self.arrived = {1: False, 2: False, 3: False, 4: False}

        self.get_logger().info("="*50)
        self.get_logger().info("SWAP POSITIONS — Goals enviados:")
        for rid, (gx, gy) in self.goals.items():
            pos = self.poses[rid]
            self.get_logger().info(
                f"  Robot {rid}: ({pos.x:.2f},{pos.y:.2f}) → ({gx:.2f},{gy:.2f})")

            msg = Point()
            msg.x = gx
            msg.y = gy
            msg.z = 0.0
            self.goal_pubs[rid].publish(msg)
        self.get_logger().info("="*50)

        self.goals_sent = True

    def _monitor(self):
        if not self.goals_sent:
            return

        all_done = True
        for rid, (gx, gy) in self.goals.items():
            if rid not in self.poses:
                all_done = False
                continue

            sp = self.poses[rid]
            dist = math.sqrt((sp.x - gx)**2 + (sp.y - gy)**2)

            if dist < self.tol and not self.arrived[rid]:
                self.arrived[rid] = True
                self.get_logger().info(
                    f"  ✓ Robot {rid} CHEGOU ao destino "
                    f"({gx:.2f},{gy:.2f}) — erro: {dist:.3f}m")

            if not self.arrived[rid]:
                all_done = False
                self.get_logger().info(
                    f"  Robot {rid}: dist={dist:.3f}m "
                    f"pos=({sp.x:.2f},{sp.y:.2f}) → goal=({gx:.2f},{gy:.2f})")

        if all_done:
            self.get_logger().info("="*50)
            self.get_logger().info("TODOS OS ROBOTS CHEGARAM AO DESTINO!")
            self.get_logger().info("="*50)
            raise SystemExit(0)


def main(args=None):
    rclpy.init(args=args)
    node = SwapPositions()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()