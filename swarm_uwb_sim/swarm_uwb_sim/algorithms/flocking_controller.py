#!/usr/bin/env python3
"""
Flocking Controller — Boids (Reynolds 1987)
============================================
Três forças emergentes calculadas a partir de /swarm/poses:

  Separação  – afasta de vizinhos muito próximos
  Alinhamento – alinha heading com vizinhos
  Coesão     – move em direcção ao centro do grupo

Parâmetros ROS2:
  separation_dist   – raio de separação (m)
  neighbour_radius  – raio de vizinhança (m)
  w_separation      – peso da separação
  w_alignment       – peso do alinhamento
  w_cohesion        – peso da coesão
  goal_x, goal_y    – alvo global opcional (0,0 = sem alvo)
  w_goal            – peso do alvo global
"""

import rclpy
import numpy as np
import math

from swarm_uwb_interfaces.msg import SwarmPose
from .base_controller import SwarmControllerBase


class FlockingController(SwarmControllerBase):

    def __init__(self):
        super().__init__('flocking_controller')

        self.declare_parameter('separation_dist',  0.30)
        self.declare_parameter('neighbour_radius', 1.50)
        self.declare_parameter('w_separation',     2.0)
        self.declare_parameter('w_alignment',      1.0)
        self.declare_parameter('w_cohesion',       1.0)
        self.declare_parameter('goal_x',           0.0)
        self.declare_parameter('goal_y',           0.0)
        self.declare_parameter('w_goal',           0.5)

    def _control_step(self, me: SwarmPose) -> tuple[float, float]:
        sep_dist  = self.get_parameter('separation_dist').value
        nb_radius = self.get_parameter('neighbour_radius').value
        w_sep     = self.get_parameter('w_separation').value
        w_ali     = self.get_parameter('w_alignment').value
        w_coh     = self.get_parameter('w_cohesion').value
        goal      = np.array([self.get_parameter('goal_x').value,
                               self.get_parameter('goal_y').value])
        w_goal    = self.get_parameter('w_goal').value

        pos_me = np.array([me.x, me.y])

        f_sep = np.zeros(2)
        f_ali = np.zeros(2)
        f_coh = np.zeros(2)
        n_neighbours = 0

        for rid, other in self.swarm_poses.items():
            if rid == self.rid:
                continue
            pos_other = np.array([other.x, other.y])
            diff = pos_other - pos_me
            dist = float(np.linalg.norm(diff)) + 1e-6

            if dist > nb_radius:
                continue

            n_neighbours += 1

            # Separação – repulsão inversa ao quadrado da distância
            if dist < sep_dist:
                f_sep -= (diff / dist) * (sep_dist - dist) / sep_dist

            # Alinhamento – heading médio dos vizinhos
            f_ali += np.array([math.cos(other.theta),
                                math.sin(other.theta)])

            # Coesão – vector para o centróide
            f_coh += diff

        if n_neighbours == 0:
            # Sem vizinhos: vai para o goal se definido
            to_goal = goal - pos_me
            return self.heading_to_cmd(me, to_goal, speed_scale=0.2)

        f_sep /= n_neighbours
        f_ali /= n_neighbours
        f_coh /= n_neighbours

        # Força total
        force = (w_sep * f_sep +
                 w_ali * f_ali +
                 w_coh * f_coh)

        # Adicionar atracção ao goal global
        to_goal = goal - pos_me
        if np.linalg.norm(to_goal) > 0.05:
            force += w_goal * to_goal / (np.linalg.norm(to_goal) + 1e-6)

        return self.heading_to_cmd(me, force, speed_scale=0.25)


def main(args=None):
    rclpy.init(args=args)
    node = FlockingController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
