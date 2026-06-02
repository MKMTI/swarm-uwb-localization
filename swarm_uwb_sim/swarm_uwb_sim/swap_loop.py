#!/usr/bin/env python3
"""
Swap Loop — Rotação contínua em quadrado
==========================================
Os 4 robots rodam continuamente de posição:
  Ronda 1: R1→pos2, R2→pos3, R3→pos4, R4→pos1
  Ronda 2: R1→pos3, R2→pos4, R3→pos1, R4→pos2
  Ronda 3: R1→pos4, R2→pos1, R3→pos2, R4→pos3
  Ronda 4: R1→pos1, R2→pos2, R3→pos3, R4→pos4  (voltam ao início)
  ... repete ...

Uso:
  # Terminal 1
  ros2 launch swarm_uwb_sim swarm_goto.launch.py layout_size:=1.0

  # Terminal 2
  ros2 run swarm_uwb_sim swap_loop

  # Parar: Ctrl+C
"""

import rclpy
from rclpy.node import Node
import math
import time

from geometry_msgs.msg import Point
from swarm_uwb_interfaces.msg import SwarmPoseArray, SwarmPose


class SwapLoop(Node):

    def __init__(self):
        super().__init__('swap_loop')

        self.declare_parameter('tolerance', 0.08)
        self.declare_parameter('layout_size', 1.0)
        self.declare_parameter('pause_seconds', 2.0)

        self.tol   = self.get_parameter('tolerance').value
        h          = self.get_parameter('layout_size').value / 2.0
        self.pause = self.get_parameter('pause_seconds').value

        # As 4 posições fixas do quadrado (sentido horário)
        self.square_positions = [
            (-h, -h),   # pos 0: canto inferior esquerdo
            ( h, -h),   # pos 1: canto inferior direito
            ( h,  h),   # pos 2: canto superior direito
            (-h,  h),   # pos 3: canto superior esquerdo
        ]

        # Estado
        self.poses: dict[int, SwarmPose] = {}
        self.round       = 0           # ronda actual
        self.goals_sent  = False
        self.all_arrived = False
        self.waiting     = False
        self.wait_start  = 0.0
        self.current_goals: dict[int, tuple] = {}
        self.arrived: dict[int, bool] = {}

        # Subscrição
        self.create_subscription(
            SwarmPoseArray, '/swarm/poses', self._poses_cb, 10)

        # Publishers de goals
        self.goal_pubs = {}
        for i in range(1, 5):
            self.goal_pubs[i] = self.create_publisher(
                Point, f'/robot_{i}/set_goal', 10)

        # Timer
        self.create_timer(0.5, self._loop)

        self.get_logger().info("Swap Loop — rotação contínua em quadrado")
        self.get_logger().info(f"Posições: {self.square_positions}")
        self.get_logger().info(f"Pausa entre rondas: {self.pause}s")
        self.get_logger().info("A aguardar poses dos 4 robots...")

    def _poses_cb(self, msg: SwarmPoseArray):
        for sp in msg.poses:
            self.poses[sp.robot_id] = sp

    def _send_round(self):
        """
        Ronda N: cada robot avança N posições no quadrado.
        Robot 1 começa na pos 0, Robot 2 na pos 1, etc.
        A cada ronda, avançam todos 1 posição no sentido horário.
        """
        shift = (self.round + 1) % 4   # quantas posições avançar

        self.current_goals = {}
        self.arrived = {1: False, 2: False, 3: False, 4: False}

        self.get_logger().info("=" * 50)
        self.get_logger().info(f"RONDA {self.round + 1} — shift +{shift}")

        for robot_id in range(1, 5):
            # Robot_i começa na posição (i-1), avança shift posições
            target_idx = (robot_id - 1 + shift) % 4
            gx, gy = self.square_positions[target_idx]
            self.current_goals[robot_id] = (gx, gy)

            sp = self.poses[robot_id]
            self.get_logger().info(
                f"  Robot {robot_id}: ({sp.x:.2f},{sp.y:.2f}) → "
                f"({gx:.2f},{gy:.2f})  [pos {target_idx}]")

            msg = Point()
            msg.x = gx
            msg.y = gy
            msg.z = 0.0
            self.goal_pubs[robot_id].publish(msg)

        self.get_logger().info("=" * 50)
        self.goals_sent  = True
        self.all_arrived = False

    def _check_arrived(self):
        """Verifica se todos chegaram ao destino."""
        all_done = True
        for rid, (gx, gy) in self.current_goals.items():
            if rid not in self.poses:
                all_done = False
                continue

            sp = self.poses[rid]
            dist = math.sqrt((sp.x - gx)**2 + (sp.y - gy)**2)

            if dist < self.tol and not self.arrived[rid]:
                self.arrived[rid] = True
                self.get_logger().info(
                    f"  ✓ Robot {rid} CHEGOU — erro: {dist:.3f}m")

            if not self.arrived[rid]:
                all_done = False

        return all_done

    def _loop(self):
        # Esperar pelos 4 robots
        if len(self.poses) < 4:
            return

        # Estado: a esperar entre rondas
        if self.waiting:
            elapsed = time.time() - self.wait_start
            if elapsed >= self.pause:
                self.waiting = False
                self.round += 1
                self.goals_sent = False
            return

        # Enviar goals da ronda actual
        if not self.goals_sent:
            self._send_round()
            return

        # Verificar se todos chegaram
        if not self.all_arrived:
            self.all_arrived = self._check_arrived()
            if self.all_arrived:
                self.get_logger().info(
                    f"RONDA {self.round + 1} COMPLETA! "
                    f"Pausa {self.pause}s antes da próxima...")
                self.waiting = True
                self.wait_start = time.time()


def main(args=None):
    rclpy.init(args=args)
    node = SwapLoop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Swap Loop terminado pelo utilizador")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()