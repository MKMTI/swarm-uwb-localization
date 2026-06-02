#!/usr/bin/env python3
"""
Base Swarm Controller
=====================
Classe base partilhada por todos os algoritmos de navegação.
Subscreve /swarm/poses e /robot_N/estimated_pose.
Publica /robot_N/cmd_vel.
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from geometry_msgs.msg import Twist
from swarm_uwb_interfaces.msg import SwarmPoseArray, SwarmPose


class SwarmControllerBase(Node):
    """
    Herda daqui para implementar um algoritmo de navegação swarm.
    Obrigatório: implementar _control_step(me: SwarmPose) -> (v, omega)
    """

    def __init__(self, node_name: str):
        super().__init__(node_name)

        # Parâmetros comuns a todos os algoritmos
        self.declare_parameter('robot_id',   1)
        self.declare_parameter('max_speed',  0.25)    # m/s
        self.declare_parameter('max_omega',  1.5)     # rad/s
        self.declare_parameter('rate_hz',    10.0)
        self.declare_parameter('active',     True)    # pode ser desligado dinamicamente

        self.rid       = self.get_parameter('robot_id').value
        self.max_v     = self.get_parameter('max_speed').value
        self.max_w     = self.get_parameter('max_omega').value
        self.rate_hz   = self.get_parameter('rate_hz').value

        # Estado partilhado do swarm {robot_id: SwarmPose}
        self.swarm_poses: dict[int, SwarmPose] = {}

        # Subscricões
        self.create_subscription(
            SwarmPoseArray, '/swarm/poses',
            self._poses_cb, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(
            Twist, f'/robot_{self.rid}/cmd_vel', 10)

        # Timer de controlo
        self.timer = self.create_timer(
            1.0 / self.rate_hz, self._loop)

        self.get_logger().info(
            f"[{node_name}] robot_{self.rid} pronto")

    # ── Callbacks ─────────────────────────────────────────────────────────────
    def _poses_cb(self, msg: SwarmPoseArray):
        for sp in msg.poses:
            self.swarm_poses[sp.robot_id] = sp

    # ── Loop principal ─────────────────────────────────────────────────────────
    def _loop(self):
        if not self.get_parameter('active').value:
            self._publish(0.0, 0.0)
            return

        me = self.swarm_poses.get(self.rid)
        if me is None:
            return

        v, omega = self._control_step(me)
        self._publish(v, omega)

    # ── Publicar cmd_vel ───────────────────────────────────────────────────────
    def _publish(self, v: float, omega: float):
        v     = float(np.clip(v,     -self.max_v, self.max_v))
        omega = float(np.clip(omega, -self.max_w, self.max_w))
        msg   = Twist()
        msg.linear.x  = v
        msg.angular.z = omega
        self.cmd_pub.publish(msg)

    # ── Utilitários ────────────────────────────────────────────────────────────
    @staticmethod
    def wrap_angle(a: float) -> float:
        return (a + math.pi) % (2 * math.pi) - math.pi

    def heading_to_cmd(self, me: SwarmPose, force: np.ndarray,
                       speed_scale: float = 0.3) -> tuple[float, float]:
        """
        Converte um vector de força 2D em (v, omega) para robot diferencial.
        """
        mag = float(np.linalg.norm(force))
        if mag < 1e-4:
            return 0.0, 0.0

        desired_heading = math.atan2(force[1], force[0])
        heading_error   = self.wrap_angle(desired_heading - me.theta)

        # Só avança se estiver a apontar aproximadamente na direção certa
        forward_gain = max(0.0, math.cos(heading_error))
        v     = min(mag * speed_scale, self.max_v) * forward_gain
        omega = heading_error * 2.5

        return v, omega

    def _control_step(self, me: SwarmPose) -> tuple[float, float]:
        """Implementar na subclasse. Retorna (v m/s, omega rad/s)."""
        raise NotImplementedError
