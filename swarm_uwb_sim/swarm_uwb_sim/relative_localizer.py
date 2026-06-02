#!/usr/bin/env python3
"""
Cooperative EKF Localizer
==========================
Um ÚNICO EKF com TODOS os robots no mesmo vector de estado.

State: [x1, y1, θ1, x2, y2, θ2, ..., xN, yN, θN]

Vantagem: quando UWB mede distância entre Robot A e Robot B,
a correcção actualiza AMBAS as posições simultaneamente.
Não há propagação de erro porque não usa "posição estimada do outro"
como se fosse verdade — usa a covariância cruzada entre eles.

Predict: cada robot actualiza os seus 3 estados via encoders
Update range: uma medição entre R_i e R_j actualiza todos os estados
Update heading: IMU actualiza só θ do robot respectivo
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import TransformBroadcaster

from swarm_uwb_interfaces.msg import UWBRange, UWBRangeArray
from swarm_uwb_interfaces.msg import SwarmPose, SwarmPoseArray


# ── Per-method noise standard deviations ──────────────────────────────────────
SIGMA_TOA  = 0.05
SIGMA_TDOA = 0.07
SIGMA_RSSI = 0.40
SIGMA_RTT  = 0.04


def fuse_ranges(toa, tdoa, rssi, rtt,
                s_toa=SIGMA_TOA, s_tdoa=SIGMA_TDOA,
                s_rssi=SIGMA_RSSI, s_rtt=SIGMA_RTT):
    estimates = np.array([toa, tdoa, rssi, rtt])
    sigmas    = np.array([s_toa, s_tdoa, s_rssi, s_rtt])

    med = np.median(estimates)
    valid = np.abs(estimates - med) < 3.0 * np.max(sigmas)
    if not np.any(valid):
        valid = np.ones(4, dtype=bool)

    w      = 1.0 / sigmas[valid]**2
    w_norm = w / w.sum()
    d_fused = float(np.dot(w_norm, estimates[valid]))
    s_fused = float(1.0 / math.sqrt(w.sum()))
    s_fused = max(s_fused, 0.05)
    return d_fused, s_fused


# ── Cooperative EKF ───────────────────────────────────────────────────────────
class CooperativeEKF:
    """
    State vector: [x1, y1, θ1, x2, y2, θ2, ..., xN, yN, θN]
    Each robot occupies 3 slots: index = (robot_id - 1) * 3
    """

    def __init__(self, robot_positions: dict, pos_std=0.02, theta_std=0.05):
        """
        robot_positions: {1: (x1,y1,θ1), 2: (x2,y2,θ2), ...}
        """
        self.robot_ids = sorted(robot_positions.keys())
        self.n_robots  = len(self.robot_ids)
        self.n_states  = self.n_robots * 3
        self.id_to_idx = {rid: i for i, rid in enumerate(self.robot_ids)}

        # State vector
        self.x = np.zeros(self.n_states)
        for rid, (px, py, th) in robot_positions.items():
            idx = self.id_to_idx[rid] * 3
            self.x[idx]     = px
            self.x[idx + 1] = py
            self.x[idx + 2] = th

        # Covariance — block diagonal, cada robot independente no início
        self.P = np.zeros((self.n_states, self.n_states))
        for i in range(self.n_robots):
            base = i * 3
            self.P[base,     base]     = pos_std**2
            self.P[base + 1, base + 1] = pos_std**2
            self.P[base + 2, base + 2] = theta_std**2

        # Process noise — por robot
        self.q_moving  = np.array([0.0001, 0.0001, 0.00005])
        self.q_stopped = np.array([0.000005, 0.000005, 0.000002])

    def _idx(self, robot_id: int) -> int:
        return self.id_to_idx[robot_id] * 3

    def get_pose(self, robot_id: int):
        idx = self._idx(robot_id)
        return self.x[idx], self.x[idx+1], self.x[idx+2]

    def get_cov(self, robot_id: int):
        idx = self._idx(robot_id)
        return (self.P[idx, idx], self.P[idx+1, idx+1], self.P[idx+2, idx+2])

    @staticmethod
    def _wrap(a):
        return (a + math.pi) % (2 * math.pi) - math.pi

    # ── Predict — one robot at a time (from encoders) ─────────────────────────
    def predict(self, robot_id: int, v: float, omega: float,
                dt: float, stopped: bool):
        idx = self._idx(robot_id)

        # Process noise
        q = self.q_stopped if stopped else self.q_moving
        self.P[idx,   idx]   += q[0]
        self.P[idx+1, idx+1] += q[1]
        self.P[idx+2, idx+2] += q[2]

        if stopped or dt <= 0:
            return

        th = self.x[idx + 2]

        # Motion model
        if abs(omega) < 1e-6:
            dx = v * dt * math.cos(th)
            dy = v * dt * math.sin(th)
        else:
            r  = v / omega
            dx = r * (math.sin(th + omega*dt) - math.sin(th))
            dy = r * (math.cos(th) - math.cos(th + omega*dt))
        dth = omega * dt

        self.x[idx]     += dx
        self.x[idx + 1] += dy
        self.x[idx + 2]  = self._wrap(self.x[idx + 2] + dth)

        # Jacobian — only affects this robot's 3 states,
        # but we need to propagate cross-covariances too
        F_local = np.eye(3)
        if abs(omega) < 1e-6:
            F_local[0, 2] = -v * dt * math.sin(th)
            F_local[1, 2] =  v * dt * math.cos(th)
        else:
            r = v / omega
            F_local[0, 2] = r * (math.cos(th + omega*dt) - math.cos(th))
            F_local[1, 2] = r * (math.sin(th + omega*dt) - math.sin(th))

        # Full Jacobian (identity everywhere except this robot's block)
        F = np.eye(self.n_states)
        F[idx:idx+3, idx:idx+3] = F_local

        self.P = F @ self.P @ F.T

    # ── Update: range to static anchor ────────────────────────────────────────
    def update_range_static(self, robot_id: int, anchor_xy: np.ndarray,
                            meas: float, noise_std: float):
        idx = self._idx(robot_id)
        ax, ay = anchor_xy

        ex = self.x[idx]     - ax
        ey = self.x[idx + 1] - ay
        pred = math.sqrt(ex**2 + ey**2) + 1e-9

        # Jacobian: only x_i, y_i affect this measurement
        H = np.zeros((1, self.n_states))
        H[0, idx]     = ex / pred
        H[0, idx + 1] = ey / pred

        R = np.array([[noise_std**2]])
        S = H @ self.P @ H.T + R

        # Innovation gating
        innov = meas - pred
        if innov**2 / float(S) > 9.0:
            return

        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + (K @ [[innov]]).flatten()
        self.x[idx + 2] = self._wrap(self.x[idx + 2])
        self.P = (np.eye(self.n_states) - K @ H) @ self.P

    # ── Update: range between two robots ──────────────────────────────────────
    def update_range_mutual(self, from_id: int, to_id: int,
                            meas: float, noise_std: float):
        """
        THIS IS THE KEY DIFFERENCE!
        The measurement h(x) = ||pos_from - pos_to||
        The Jacobian H affects BOTH robots' states.
        The Kalman update corrects BOTH positions simultaneously.
        """
        idx_f = self._idx(from_id)
        idx_t = self._idx(to_id)

        ex = self.x[idx_f]     - self.x[idx_t]
        ey = self.x[idx_f + 1] - self.x[idx_t + 1]
        pred = math.sqrt(ex**2 + ey**2) + 1e-9

        # Jacobian: affects BOTH robot_from AND robot_to
        H = np.zeros((1, self.n_states))
        H[0, idx_f]     =  ex / pred    # ∂h/∂x_from
        H[0, idx_f + 1] =  ey / pred    # ∂h/∂y_from
        H[0, idx_t]     = -ex / pred    # ∂h/∂x_to  (negativo!)
        H[0, idx_t + 1] = -ey / pred    # ∂h/∂y_to  (negativo!)

        R = np.array([[noise_std**2]])
        S = H @ self.P @ H.T + R

        # Innovation gating
        innov = meas - pred
        if innov**2 / float(S) > 9.0:
            return

        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + (K @ [[innov]]).flatten()
        # Wrap all theta angles
        for rid in self.robot_ids:
            tidx = self._idx(rid) + 2
            self.x[tidx] = self._wrap(self.x[tidx])

        self.P = (np.eye(self.n_states) - K @ H) @ self.P

    # ── Update: IMU heading ───────────────────────────────────────────────────
    def update_heading(self, robot_id: int, heading: float,
                       noise_std: float = 0.05):
        idx = self._idx(robot_id)

        H = np.zeros((1, self.n_states))
        H[0, idx + 2] = 1.0

        R = np.array([[noise_std**2]])
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        innov = self._wrap(heading - self.x[idx + 2])
        self.x = self.x + (K * innov).flatten()
        self.x[idx + 2] = self._wrap(self.x[idx + 2])
        self.P = (np.eye(self.n_states) - K @ H) @ self.P

    # ── Add new robot dynamically ─────────────────────────────────────────────
    def add_robot(self, robot_id: int, x0: float, y0: float, theta0: float,
                  pos_std: float = 0.5):
        if robot_id in self.id_to_idx:
            return

        self.robot_ids.append(robot_id)
        self.robot_ids.sort()
        self.id_to_idx = {rid: i for i, rid in enumerate(self.robot_ids)}
        self.n_robots = len(self.robot_ids)

        old_n = self.n_states
        self.n_states = self.n_robots * 3

        # Expand state vector
        new_x = np.zeros(self.n_states)
        new_P = np.zeros((self.n_states, self.n_states))

        # Copy old states (need to re-map because indices may have shifted)
        # Simpler approach: rebuild from scratch using current values
        old_poses = {}
        for rid in self.robot_ids:
            if rid == robot_id:
                continue
            old_idx = (list(self.id_to_idx.keys()).index(rid)) * 3
            if old_idx + 2 < old_n:
                old_poses[rid] = (self.x[old_idx], self.x[old_idx+1], self.x[old_idx+2])

        # Place old states in new positions
        for rid, (px, py, th) in old_poses.items():
            idx = self.id_to_idx[rid] * 3
            new_x[idx] = px
            new_x[idx+1] = py
            new_x[idx+2] = th

        # Place new robot
        idx = self.id_to_idx[robot_id] * 3
        new_x[idx] = x0
        new_x[idx+1] = y0
        new_x[idx+2] = theta0

        self.x = new_x

        # Copy old covariance (simplified: reset cross-terms for new robot)
        for rid in self.robot_ids:
            if rid == robot_id:
                continue
            idx_new = self.id_to_idx[rid] * 3
            for rid2 in self.robot_ids:
                if rid2 == robot_id:
                    continue
                idx2_new = self.id_to_idx[rid2] * 3
                # Copy the 3x3 block
                # This is approximate but works for initial expansion
        # Just set diagonal for now
        for rid in self.robot_ids:
            idx = self.id_to_idx[rid] * 3
            if rid == robot_id:
                new_P[idx, idx] = pos_std**2
                new_P[idx+1, idx+1] = pos_std**2
                new_P[idx+2, idx+2] = 0.05**2
            else:
                # Keep existing uncertainty (approximate)
                old_cov = 0.001
                new_P[idx, idx] = old_cov
                new_P[idx+1, idx+1] = old_cov
                new_P[idx+2, idx+2] = old_cov

        self.P = new_P


# ── Main node ─────────────────────────────────────────────────────────────────
class RelativeLocalizer(Node):

    def __init__(self):
        super().__init__('relative_localizer')

        self.declare_parameter('num_robots',      4)
        self.declare_parameter('layout_size',     1.0)
        self.declare_parameter('uwb_noise_std',   0.05)
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('wheel_base',      0.20)
        self.declare_parameter('wheel_radius',    0.033)

        self.num_robots = self.get_parameter('num_robots').value
        layout          = self.get_parameter('layout_size').value
        self.noise_std  = self.get_parameter('uwb_noise_std').value
        self.pub_rate   = self.get_parameter('publish_rate_hz').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.wheel_r    = self.get_parameter('wheel_radius').value

        self.static_anchor = np.array([0.0, 0.0])

        h = layout / 2.0
        init_poses = {
            1: (-h, -h, 0.0),
            2: ( h, -h, 0.0),
            3: ( h,  h, math.pi),
            4: (-h,  h, math.pi),
        }

        # Estado
        self.robot_stopped: dict[int, bool] = {}
        self.pose_pubs:     dict[int, rclpy.publisher.Publisher] = {}

        # Cooperative EKF — ALL robots in ONE state
        self.ekf = CooperativeEKF(init_poses, pos_std=0.02, theta_std=0.05)

        self.swarm_pub      = self.create_publisher(SwarmPoseArray, '/swarm/poses', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        for i in range(1, self.num_robots + 1):
            self._register_robot(i)

        self.timer = self.create_timer(1.0 / self.pub_rate, self._publish_all)
        self.get_logger().info(
            f"Cooperative EKF Localizer ready – layout {layout}m × {layout}m, "
            f"{self.num_robots} robots | state dim = {self.ekf.n_states}"
        )

    # ── Registration ──────────────────────────────────────────────────────────
    def _register_robot(self, robot_id: int):
        ns = f'robot_{robot_id}'
        self.robot_stopped[robot_id] = True

        self.create_subscription(UWBRangeArray, f'/{ns}/uwb/ranges',
            lambda msg, rid=robot_id: self._uwb_cb(msg, rid), 10)
        self.create_subscription(Imu, f'/{ns}/imu/data',
            lambda msg, rid=robot_id: self._imu_cb(msg, rid), 10)
        self.create_subscription(Float64MultiArray, f'/{ns}/wheel_encoders',
            lambda msg, rid=robot_id: self._enc_cb(msg, rid), 10)

        self.pose_pubs[robot_id] = self.create_publisher(
            PoseWithCovarianceStamped, f'/{ns}/estimated_pose', 10)

        x, y, th = self.ekf.get_pose(robot_id)
        self.get_logger().info(
            f"Registered robot_{robot_id} at ({x:.2f},{y:.2f})")

    # ── UWB callback ──────────────────────────────────────────────────────────
    def _uwb_cb(self, msg: UWBRangeArray, robot_id: int):
        if self.robot_stopped.get(robot_id, False):
            return

        for r in msg.ranges:
            d_fused, s_fused = fuse_ranges(
                r.range_toa, r.range_tdoa, r.range_rssi, r.range_rtt
            )

            if r.to_id == 0:
                # Âncora estática
                self.ekf.update_range_static(
                    robot_id, self.static_anchor, d_fused, s_fused)
            else:
                # Âncora móvel — update_range_mutual corrige AMBOS robots
                if r.to_id in self.ekf.id_to_idx:
                    self.ekf.update_range_mutual(
                        robot_id, r.to_id, d_fused, s_fused)

    # ── IMU callback ──────────────────────────────────────────────────────────
    def _imu_cb(self, msg: Imu, robot_id: int):
        if self.robot_stopped.get(robot_id, False):
            return

        q    = msg.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y**2 + q.z**2)
        yaw  = math.atan2(siny, cosy)
        self.ekf.update_heading(robot_id, yaw, noise_std=0.05)

    # ── Encoder callback ──────────────────────────────────────────────────────
    def _enc_cb(self, msg: Float64MultiArray, robot_id: int):
        if len(msg.data) < 3:
            return
        omega_l, omega_r, dt = msg.data[0], msg.data[1], msg.data[2]
        v_l = omega_l * self.wheel_r
        v_r = omega_r * self.wheel_r
        v   = (v_l + v_r) / 2.0
        w   = (v_r - v_l) / self.wheel_base

        stopped = abs(v) < 0.005 and abs(w) < 0.005
        if stopped:
            v, w = 0.0, 0.0

        self.robot_stopped[robot_id] = stopped
        self.ekf.predict(robot_id, v, w, dt, stopped)

    # ── Publisher ─────────────────────────────────────────────────────────────
    def _publish_all(self):
        stamp     = self.get_clock().now().to_msg()
        swarm_arr = SwarmPoseArray()
        swarm_arr.header.stamp    = stamp
        swarm_arr.header.frame_id = 'static_anchor'

        for rid in self.ekf.robot_ids:
            x, y, th = self.ekf.get_pose(rid)
            cxx, cyy, ctt = self.ekf.get_cov(rid)

            pw = PoseWithCovarianceStamped()
            pw.header.stamp    = stamp
            pw.header.frame_id = 'static_anchor'
            pw.pose.pose.position.x = float(x)
            pw.pose.pose.position.y = float(y)
            cy = math.cos(th / 2)
            sy = math.sin(th / 2)
            pw.pose.pose.orientation.w = cy
            pw.pose.pose.orientation.z = sy
            cov6 = np.zeros((6, 6))
            cov6[0, 0] = cxx
            cov6[1, 1] = cyy
            cov6[5, 5] = ctt
            pw.pose.covariance = cov6.flatten().tolist()
            self.pose_pubs[rid].publish(pw)

            tf = TransformStamped()
            tf.header.stamp    = stamp
            tf.header.frame_id = 'static_anchor'
            tf.child_frame_id  = f'robot_{rid}/estimated_base_link'
            tf.transform.translation.x = float(x)
            tf.transform.translation.y = float(y)
            tf.transform.rotation      = pw.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf)

            sp = SwarmPose()
            sp.robot_id = rid
            sp.x     = float(x)
            sp.y     = float(y)
            sp.theta = float(th)
            sp.cov_xx = float(cxx)
            sp.cov_yy = float(cyy)
            sp.cov_tt = float(ctt)
            swarm_arr.poses.append(sp)

        self.swarm_pub.publish(swarm_arr)


def main(args=None):
    rclpy.init(args=args)
    node = RelativeLocalizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()