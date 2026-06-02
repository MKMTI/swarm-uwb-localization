#!/usr/bin/env python3
"""
Formation Controller — Leader-Follower + Consensus
====================================================
Dois modos seleccionáveis via parâmetro 'mode':

  'leader_follower'
      Robot com leader_id navega para o goal.
      Todos os outros mantêm um offset fixo em relação ao leader,
      rotacionado pelo heading do leader.

  'consensus'
      Todos os robots calculam a posição de formação desejada
      com base no centróide do swarm + offset individual.
      Sem leader único — comportamento distribuído.

Parâmetros ROS2:
  mode              – 'leader_follower' | 'consensus'
  leader_id         – ID do leader (só em leader_follower)
  formation_offsets – lista plana [x1,y1, x2,y2, ...] indexada por robot_id-1
  goal_x, goal_y    – destino do leader (ou do centróide em consensus)
  goal_tolerance    – raio de chegada (m)
  k_formation       – ganho de controlo de formação
  k_goal            – ganho de atracção ao goal (só leader / consensus)
"""

import rclpy
import numpy as np
import math
from typing import List

from swarm_uwb_interfaces.msg import SwarmPose
from .base_controller import SwarmControllerBase


# Offsets de formação padrão (quadrado centrado em 0,0)
# índice = robot_id - 1
DEFAULT_OFFSETS = [
    -0.4, -0.4,   # robot_1: canto inferior esquerdo
     0.4, -0.4,   # robot_2: canto inferior direito
     0.4,  0.4,   # robot_3: canto superior direito
    -0.4,  0.4,   # robot_4: canto superior esquerdo
]


class FormationController(SwarmControllerBase):

    def __init__(self):
        super().__init__('formation_controller')

        self.declare_parameter('mode',             'leader_follower')
        self.declare_parameter('leader_id',        1)
        self.declare_parameter('formation_offsets', DEFAULT_OFFSETS)
        self.declare_parameter('goal_x',           0.0)
        self.declare_parameter('goal_y',           0.0)
        self.declare_parameter('goal_tolerance',   0.08)
        self.declare_parameter('k_formation',      2.0)
        self.declare_parameter('k_goal',           1.2)

    # ── Utilitário: offset deste robot na formação ─────────────────────────────
    def _my_offset(self) -> np.ndarray:
        offsets = self.get_parameter('formation_offsets').value
        idx     = (self.rid - 1) * 2
        if idx + 1 < len(offsets):
            return np.array([offsets[idx], offsets[idx + 1]])
        return np.zeros(2)

    @staticmethod
    def _rotate_offset(offset: np.ndarray, theta: float) -> np.ndarray:
        c, s = math.cos(theta), math.sin(theta)
        return np.array([c*offset[0] - s*offset[1],
                         s*offset[0] + c*offset[1]])

    # ── Controlo principal ────────────────────────────────────────────────────
    def _control_step(self, me: SwarmPose) -> tuple[float, float]:
        mode = self.get_parameter('mode').value
        if mode == 'leader_follower':
            return self._leader_follower(me)
        else:
            return self._consensus(me)

    # ── Modo 1: Leader-Follower ───────────────────────────────────────────────
    def _leader_follower(self, me: SwarmPose) -> tuple[float, float]:
        leader_id  = self.get_parameter('leader_id').value
        goal       = np.array([self.get_parameter('goal_x').value,
                                self.get_parameter('goal_y').value])
        tol        = self.get_parameter('goal_tolerance').value
        k_form     = self.get_parameter('k_formation').value
        k_goal     = self.get_parameter('k_goal').value

        pos_me = np.array([me.x, me.y])

        # Leader navega para o goal
        if self.rid == leader_id:
            to_goal = goal - pos_me
            if float(np.linalg.norm(to_goal)) < tol:
                return 0.0, 0.0
            force = k_goal * to_goal / (np.linalg.norm(to_goal) + 1e-6)
            return self.heading_to_cmd(me, force, speed_scale=0.3)

        # Followers mantêm offset em relação ao leader
        leader = self.swarm_poses.get(leader_id)
        if leader is None:
            return 0.0, 0.0

        offset    = self._my_offset()
        rot_off   = self._rotate_offset(offset, leader.theta)
        desired   = np.array([leader.x + rot_off[0],
                               leader.y + rot_off[1]])
        error     = desired - pos_me
        force     = k_form * error

        # Adicionar componente de heading do leader
        leader_dir = np.array([math.cos(leader.theta),
                                math.sin(leader.theta)])
        force += 0.3 * leader_dir

        return self.heading_to_cmd(me, force, speed_scale=0.3)

    # ── Modo 2: Consensus distribuído ────────────────────────────────────────
    def _consensus(self, me: SwarmPose) -> tuple[float, float]:
        goal   = np.array([self.get_parameter('goal_x').value,
                            self.get_parameter('goal_y').value])
        tol    = self.get_parameter('goal_tolerance').value
        k_form = self.get_parameter('k_formation').value
        k_goal = self.get_parameter('k_goal').value

        pos_me = np.array([me.x, me.y])

        if len(self.swarm_poses) == 0:
            return 0.0, 0.0

        # Centróide do swarm
        all_pos   = np.array([[sp.x, sp.y]
                               for sp in self.swarm_poses.values()])
        centroid  = all_pos.mean(axis=0)

        # Heading médio do swarm
        all_theta = [sp.theta for sp in self.swarm_poses.values()]
        mean_cos  = np.mean([math.cos(t) for t in all_theta])
        mean_sin  = np.mean([math.sin(t) for t in all_theta])
        mean_theta = math.atan2(mean_sin, mean_cos)

        # Posição desejada = centróide + offset rotacionado pelo heading médio
        offset  = self._my_offset()
        rot_off = self._rotate_offset(offset, mean_theta)
        desired = centroid + rot_off

        # Atracção ao goal (move centróide para o goal)
        to_goal = goal - centroid
        if float(np.linalg.norm(to_goal)) < tol:
            # Só ajustar formação
            force = k_form * (desired - pos_me)
        else:
            force = (k_form * (desired - pos_me) +
                     k_goal * to_goal / (np.linalg.norm(to_goal) + 1e-6))

        return self.heading_to_cmd(me, force, speed_scale=0.3)


def main(args=None):
    rclpy.init(args=args)
    node = FormationController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
