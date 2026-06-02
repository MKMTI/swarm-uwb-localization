#!/usr/bin/env python3
"""
Swarm Manager
=============
Nó central que:
  1. Monitoriza o estado de todos os robots via /swarm/poses
  2. Publica métricas do swarm (/swarm/metrics)
  3. Expõe serviços para mudar o algoritmo em runtime e definir goals
  4. Detecta colisões iminentes e publica avisos

Serviços:
  /swarm/set_goal       – define goal global para todos os algoritmos
  /swarm/set_algorithm  – muda algoritmo em runtime (parâmetro ROS2)
  /swarm/emergency_stop – para todos os robots

Tópicos publicados:
  /swarm/metrics        – Float64MultiArray com métricas do swarm
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from std_msgs.msg import Float64MultiArray, String
from geometry_msgs.msg import Twist, Point
from visualization_msgs.msg import Marker, MarkerArray

from swarm_uwb_interfaces.msg import SwarmPoseArray, SwarmPose
from swarm_uwb_interfaces.srv import SpawnRobot


class SwarmManager(Node):

    def __init__(self):
        super().__init__('swarm_manager')

        self.declare_parameter('num_robots',       4)
        self.declare_parameter('collision_radius', 0.25)
        self.declare_parameter('monitor_rate_hz',  5.0)

        self.num_robots      = self.get_parameter('num_robots').value
        self.collision_r     = self.get_parameter('collision_radius').value
        self.rate            = self.get_parameter('monitor_rate_hz').value

        self.swarm_poses: dict[int, SwarmPose] = {}
        self.active_algorithm = 'flocking'
        self.current_goal     = np.array([0.0, 0.0])
        self.emergency        = False

        # Subscricão
        self.create_subscription(
            SwarmPoseArray, '/swarm/poses', self._poses_cb, 10)

        # Publishers
        self.metrics_pub = self.create_publisher(
            Float64MultiArray, '/swarm/metrics', 10)
        self.status_pub  = self.create_publisher(
            String, '/swarm/status', 10)
        self.marker_pub  = self.create_publisher(
            MarkerArray, '/swarm/manager_markers', 10)

        # Emergency stop publishers (um por robot)
        self.estop_pubs: dict[int, rclpy.publisher.Publisher] = {}
        for i in range(1, self.num_robots + 1):
            self.estop_pubs[i] = self.create_publisher(
                Twist, f'/robot_{i}/cmd_vel', 10)

        # Timer
        self.create_timer(1.0 / self.rate, self._monitor_loop)

        self.get_logger().info("Swarm Manager pronto")

    # ── Callbacks ─────────────────────────────────────────────────────────────
    def _poses_cb(self, msg: SwarmPoseArray):
        for sp in msg.poses:
            self.swarm_poses[sp.robot_id] = sp

    # ── Loop de monitorização ─────────────────────────────────────────────────
    def _monitor_loop(self):
        if len(self.swarm_poses) < 2:
            return

        poses  = list(self.swarm_poses.values())
        n      = len(poses)

        # Centróide
        centroid = np.array([np.mean([p.x for p in poses]),
                              np.mean([p.y for p in poses])])

        # Distância média entre robots
        dists = []
        collisions = []
        for i in range(n):
            for j in range(i+1, n):
                d = math.sqrt((poses[i].x-poses[j].x)**2 +
                              (poses[i].y-poses[j].y)**2)
                dists.append(d)
                if d < self.collision_r:
                    collisions.append((poses[i].robot_id, poses[j].robot_id, d))

        mean_dist = float(np.mean(dists)) if dists else 0.0
        min_dist  = float(np.min(dists))  if dists else 0.0

        # Spread (std das posições)
        spread_x = float(np.std([p.x for p in poses]))
        spread_y = float(np.std([p.y for p in poses]))

        # Coerência de heading
        headings = [p.theta for p in poses]
        mean_cos = np.mean([math.cos(t) for t in headings])
        mean_sin = np.mean([math.sin(t) for t in headings])
        heading_coherence = float(math.sqrt(mean_cos**2 + mean_sin**2))  # 0-1

        # Incerteza média (covariância EKF)
        mean_cov = float(np.mean([math.sqrt(p.cov_xx + p.cov_yy)
                                   for p in poses]))

        # Publicar métricas
        # [centroid_x, centroid_y, mean_dist, min_dist,
        #  spread_x, spread_y, heading_coherence, mean_uncertainty, n_collisions]
        m = Float64MultiArray()
        m.data = [centroid[0], centroid[1], mean_dist, min_dist,
                  spread_x, spread_y, heading_coherence, mean_cov,
                  float(len(collisions))]
        self.metrics_pub.publish(m)

        # Avisos de colisão
        for rid_a, rid_b, d in collisions:
            self.get_logger().warn(
                f"COLISÃO IMINENTE: robot_{rid_a} ↔ robot_{rid_b} "
                f"dist={d:.3f}m < {self.collision_r}m")

        # Emergency stop se pedido
        if self.emergency:
            for pub in self.estop_pubs.values():
                pub.publish(Twist())

        # Status string
        status = String()
        status.data = (
            f"algo={self.active_algorithm} | "
            f"n={n} | centroid=({centroid[0]:.2f},{centroid[1]:.2f}) | "
            f"mean_dist={mean_dist:.3f}m | coherence={heading_coherence:.2f} | "
            f"σ_ekf={mean_cov:.3f}m"
        )
        self.status_pub.publish(status)
        self.get_logger().info(status.data)

        # Markers de métricas
        self._publish_metric_markers(centroid, mean_dist, heading_coherence)

    def _publish_metric_markers(self, centroid, mean_dist, coherence):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        # Círculo centróide
        m = Marker()
        m.header.stamp    = stamp
        m.header.frame_id = 'static_anchor'
        m.ns, m.id        = 'centroid', 0
        m.type            = Marker.SPHERE
        m.action          = Marker.ADD
        m.pose.position.x = centroid[0]
        m.pose.position.y = centroid[1]
        m.pose.position.z = 0.05
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.06
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 0.0, 0.9
        arr.markers.append(m)

        # Label métricas
        t = Marker()
        t.header = m.header
        t.ns, t.id = 'metric_label', 0
        t.type     = Marker.TEXT_VIEW_FACING
        t.action   = Marker.ADD
        t.pose.position.x = centroid[0]
        t.pose.position.y = centroid[1]
        t.pose.position.z = 0.40
        t.pose.orientation.w = 1.0
        t.scale.z = 0.06
        t.color.r = t.color.g = t.color.b = t.color.a = 1.0
        t.text    = (f"d̄={mean_dist:.2f}m\n"
                     f"coh={coherence:.2f}\n"
                     f"algo={self.active_algorithm}")
        arr.markers.append(t)

        self.marker_pub.publish(arr)

    def emergency_stop(self):
        self.emergency = True
        self.get_logger().error("EMERGENCY STOP activado!")
        for pub in self.estop_pubs.values():
            pub.publish(Twist())

    def resume(self):
        self.emergency = False
        self.get_logger().info("Retomando operação normal")


def main(args=None):
    rclpy.init(args=args)
    node = SwarmManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
