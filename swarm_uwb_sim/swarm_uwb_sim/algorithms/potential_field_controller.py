#!/usr/bin/env python3
"""
Artificial Potential Field (APF) Controller
=============================================
Navegação por campos de potencial:

  Força atractiva  – puxa o robot para o goal
  Força repulsiva  – empurra para longe de outros robots (obstáculos)

O robot segue o gradiente negativo do potencial total.

Parâmetros ROS2:
  goal_x, goal_y        – posição do alvo (frame âncora estática)
  goal_tolerance        – raio de chegada ao goal (m)
  k_att                 – ganho da força atractiva
  k_rep                 – ganho da força repulsiva
  obstacle_radius       – raio de influência de cada obstáculo (m)
  safe_dist             – distância de segurança mínima (m)
  use_conic_att         – True = potencial cónico (evita mínimos locais)
  att_switch_dist       – distância a partir da qual muda para parabolóide
"""

import rclpy
import numpy as np
import math

from swarm_uwb_interfaces.msg import SwarmPose
from .base_controller import SwarmControllerBase


class PotentialFieldController(SwarmControllerBase):

    def __init__(self):
        super().__init__('potential_field_controller')

        self.declare_parameter('goal_x',          0.0)
        self.declare_parameter('goal_y',          0.0)
        self.declare_parameter('goal_tolerance',  0.08)
        self.declare_parameter('k_att',           1.2)
        self.declare_parameter('k_rep',           0.4)
        self.declare_parameter('obstacle_radius', 0.50)
        self.declare_parameter('safe_dist',       0.20)
        self.declare_parameter('use_conic_att',   True)
        self.declare_parameter('att_switch_dist', 0.30)

        self._goal_reached = False

    def _control_step(self, me: SwarmPose) -> tuple[float, float]:
        goal   = np.array([self.get_parameter('goal_x').value,
                            self.get_parameter('goal_y').value])
        k_att  = self.get_parameter('k_att').value
        k_rep  = self.get_parameter('k_rep').value
        obs_r  = self.get_parameter('obstacle_radius').value
        safe_d = self.get_parameter('safe_dist').value
        tol    = self.get_parameter('goal_tolerance').value
        conic  = self.get_parameter('use_conic_att').value
        sw     = self.get_parameter('att_switch_dist').value

        pos_me = np.array([me.x, me.y])

        # ── Verificar chegada ─────────────────────────────────────────────────
        to_goal = goal - pos_me
        dist_goal = float(np.linalg.norm(to_goal)) + 1e-6

        if dist_goal < tol:
            if not self._goal_reached:
                self.get_logger().info(
                    f"robot_{self.rid} chegou ao goal ({goal[0]:.2f},{goal[1]:.2f})")
                self._goal_reached = True
            return 0.0, 0.0
        self._goal_reached = False

        # ── Força atractiva ───────────────────────────────────────────────────
        if conic and dist_goal > sw:
            # Potencial cónico: força constante em direcção ao goal
            f_att = k_att * to_goal / dist_goal
        else:
            # Potencial parabolóide: força proporcional à distância
            f_att = k_att * to_goal

        # ── Força repulsiva ───────────────────────────────────────────────────
        f_rep = np.zeros(2)
        for rid, other in self.swarm_poses.items():
            if rid == self.rid:
                continue
            pos_other = np.array([other.x, other.y])
            diff  = pos_me - pos_other        # apontar para longe do obstáculo
            dist  = float(np.linalg.norm(diff)) + 1e-6

            if dist > obs_r:
                continue

            # Gradiente do potencial repulsivo de Khatib
            magnitude = k_rep * (1.0/dist - 1.0/obs_r) / (dist**2)
            f_rep    += magnitude * (diff / dist)

        # ── Força total ───────────────────────────────────────────────────────
        force = f_att + f_rep

        return self.heading_to_cmd(me, force, speed_scale=0.3)


def main(args=None):
    rclpy.init(args=args)
    node = PotentialFieldController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
