#!/usr/bin/env python3
"""
Point-to-Point Controller com Collision Avoidance
==================================================
Envia cada robot para uma coordenada (x, y) de forma controlada.

Comportamento:
  1. Roda no lugar até apontar para o goal (< 15°)
  2. Avança em linha recta com velocidade proporcional à distância
  3. Se outro robot estiver muito próximo → abranda / desvia
  4. Para quando chega ao goal (tolerância configurável)

Tópicos subscritos:
  /swarm/poses                    – poses estimadas de todos os robots
  /robot_N/set_goal  (Point)      – define novo goal para robot N

Tópicos publicados:
  /robot_N/cmd_vel                – velocidade de controlo
  /robot_N/goal_status (String)   – "moving" | "arrived" | "waiting"

Serviço:
  Usa parâmetros ROS2 para goal inicial.
  Goal também pode ser definido via tópico /robot_N/set_goal

Uso rápido (sem recompilar):
  # Definir goal do robot_1 para (1.5, 1.0)
  ros2 topic pub --once /robot_1/set_goal geometry_msgs/msg/Point \
    "{x: 1.5, y: 1.0, z: 0.0}"
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from geometry_msgs.msg import Twist, Point
from std_msgs.msg import String
from swarm_uwb_interfaces.msg import SwarmPoseArray, SwarmPose


class PointToPointController(Node):

    # Estados internos
    STATE_ROTATING = 'rotating'
    STATE_MOVING   = 'moving'
    STATE_ARRIVED  = 'arrived'

    def __init__(self):
        super().__init__('point_to_point_controller')

        # ── Parâmetros ────────────────────────────────────────────────────────
        self.declare_parameter('robot_id',          1)
        self.declare_parameter('goal_x',            0.0)
        self.declare_parameter('goal_y',            0.0)
        self.declare_parameter('goal_tolerance',    0.05)   # metros – raio de chegada
        self.declare_parameter('max_speed',         0.20)   # m/s
        self.declare_parameter('max_omega',         1.0)    # rad/s
        self.declare_parameter('heading_tol',       0.20)   # rad (~12°) antes de avançar
        self.declare_parameter('safe_dist',         0.30)   # metros – distância de segurança
        self.declare_parameter('slowdown_dist',     0.50)   # metros – começa a abrandar
        self.declare_parameter('k_omega',           2.5)    # ganho rotação
        self.declare_parameter('k_speed',           0.8)    # ganho velocidade linear
        self.declare_parameter('rate_hz',           20.0)

        self.rid         = self.get_parameter('robot_id').value

        self.goal     = None
        self.has_goal = False

        self.tol         = self.get_parameter('goal_tolerance').value
        self.max_v       = self.get_parameter('max_speed').value
        self.max_w       = self.get_parameter('max_omega').value
        self.heading_tol = self.get_parameter('heading_tol').value
        self.safe_dist   = self.get_parameter('safe_dist').value
        self.slow_dist   = self.get_parameter('slowdown_dist').value
        self.k_omega     = self.get_parameter('k_omega').value
        self.k_speed     = self.get_parameter('k_speed').value
        self.rate_hz     = self.get_parameter('rate_hz').value

        # Estado
        self.state        = self.STATE_ARRIVED   # começa parado
        self.swarm_poses: dict[int, SwarmPose] = {}
        self.me: SwarmPose | None = None

        # ── Subscricões ───────────────────────────────────────────────────────
        self.create_subscription(
            SwarmPoseArray, '/swarm/poses',
            self._poses_cb, 10)

        self.create_subscription(
            Point, f'/robot_{self.rid}/set_goal',
            self._goal_cb, 10)

        # ── Publishers ────────────────────────────────────────────────────────
        self.cmd_pub    = self.create_publisher(
            Twist, f'/robot_{self.rid}/cmd_vel', 10)
        self.status_pub = self.create_publisher(
            String, f'/robot_{self.rid}/goal_status', 10)

        # ── Timer ─────────────────────────────────────────────────────────────
        self.create_timer(1.0 / self.rate_hz, self._control_loop)

        self.get_logger().info(
                    f"robot_{self.rid} PTP controller pronto | a aguardar goal")

    # ── Callbacks ─────────────────────────────────────────────────────────────
    def _poses_cb(self, msg: SwarmPoseArray):
        for sp in msg.poses:
            self.swarm_poses[sp.robot_id] = sp
            if sp.robot_id == self.rid:
                self.me = sp

    def _goal_cb(self, msg: Point):
        self.goal     = np.array([msg.x, msg.y])
        self.has_goal = True
        self.state    = self.STATE_ROTATING
        self.get_logger().info(
            f"robot_{self.rid} novo goal: ({msg.x:.2f}, {msg.y:.2f})")

    # ── Utilitários ───────────────────────────────────────────────────────────
    @staticmethod
    def _wrap(a: float) -> float:
        return (a + math.pi) % (2 * math.pi) - math.pi

    def _publish(self, v: float, omega: float):
        msg = Twist()
        msg.linear.x  = float(np.clip(v,     -self.max_v, self.max_v))
        msg.angular.z = float(np.clip(omega, -self.max_w, self.max_w))
        self.cmd_pub.publish(msg)

    def _publish_status(self, text: str):
        msg = String()
        msg.data = f"robot_{self.rid} | {text} | goal=({self.goal[0]:.2f},{self.goal[1]:.2f})"
        self.status_pub.publish(msg)

    # ── Obstacle avoidance – força repulsiva lateral ──────────────────────────
    def _avoidance_omega(self, me: SwarmPose) -> float:
        """
        Calcula omega adicional para evitar outros robots.
        Se robot à esquerda → vira à direita, e vice-versa.
        """
        pos_me = np.array([me.x, me.y])
        omega_avoid = 0.0

        for rid, other in self.swarm_poses.items():
            if rid == self.rid:
                continue
            pos_other = np.array([other.x, other.y])
            diff  = pos_other - pos_me
            dist  = float(np.linalg.norm(diff)) + 1e-6

            if dist > self.safe_dist * 2.0:
                continue

            # Ângulo do obstáculo em relação ao heading do robot
            angle_to_obs = math.atan2(diff[1], diff[0])
            rel_angle    = self._wrap(angle_to_obs - me.theta)

            # Só repele se o obstáculo está à frente (±90°)
            if abs(rel_angle) > math.pi / 2:
                continue

            # Intensidade inversamente proporcional à distância
            strength = max(0.0, (self.safe_dist * 2.0 - dist) / self.safe_dist)

            # Vira na direcção oposta ao obstáculo
            if rel_angle > 0:
                omega_avoid -= strength * self.max_w * 0.6   # obstáculo à esq → vira direita
            else:
                omega_avoid += strength * self.max_w * 0.6   # obstáculo à dir → vira esquerda

        return omega_avoid

    # ── Slowdown se robot à frente ────────────────────────────────────────────
    def _speed_factor(self, me: SwarmPose) -> float:
        """Retorna factor 0-1 para abrandar se há robot à frente."""
        pos_me = np.array([me.x, me.y])
        factor = 1.0

        for rid, other in self.swarm_poses.items():
            if rid == self.rid:
                continue
            pos_other = np.array([other.x, other.y])
            diff  = pos_other - pos_me
            dist  = float(np.linalg.norm(diff)) + 1e-6

            if dist > self.slow_dist:
                continue

            angle_to_obs = math.atan2(diff[1], diff[0])
            rel_angle    = self._wrap(angle_to_obs - me.theta)

            # Só abranda para obstáculos à frente (±60°)
            if abs(rel_angle) < math.pi / 3:
                f = (dist - self.safe_dist) / (self.slow_dist - self.safe_dist + 1e-6)
                factor = min(factor, max(0.0, f))

        return factor

    # ── Loop principal ─────────────────────────────────────────────────────────
    def _control_loop(self):
        me = self.me
        if me is None or not self.has_goal:
            self._publish(0.0, 0.0)
            return

        pos_me  = np.array([me.x, me.y])
        to_goal = self.goal - pos_me
        dist    = float(np.linalg.norm(to_goal))

        # ── Chegou ao goal ────────────────────────────────────────────────────
        if dist < self.tol:
            if self.state != self.STATE_ARRIVED:
                self.get_logger().info(
                    f"robot_{self.rid} CHEGOU ao goal "
                    f"({self.goal[0]:.2f},{self.goal[1]:.2f})")
                self.state = self.STATE_ARRIVED
            self._publish(0.0, 0.0)
            self._publish_status("arrived")
            return

        # ── Calcular erro de heading ──────────────────────────────────────────
        desired_heading = math.atan2(to_goal[1], to_goal[0])
        heading_error   = self._wrap(desired_heading - me.theta)

        # ── Estado: ROTATING ─────────────────────────────────────────────────
        if abs(heading_error) > self.heading_tol:
            self.state = self.STATE_ROTATING
            omega = self.k_omega * heading_error
            self._publish(0.0, omega)
            self._publish_status(
                f"rotating | Δθ={math.degrees(heading_error):.1f}°")
            return

        # ── Estado: MOVING ────────────────────────────────────────────────────
        self.state = self.STATE_MOVING

        # Velocidade proporcional à distância, limitada
        speed = min(self.k_speed * dist, self.max_v)

        # Abrandar se robot à frente
        speed *= self._speed_factor(me)

        # Correcção de heading durante o movimento
        omega = self.k_omega * heading_error

        # Repulsão lateral para evitar colisões
        omega += self._avoidance_omega(me)

        self._publish(speed, omega)
        self._publish_status(
            f"moving | dist={dist:.3f}m | v={speed:.2f} ω={omega:.2f}")


def main(args=None):
    rclpy.init(args=args)
    node = PointToPointController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
