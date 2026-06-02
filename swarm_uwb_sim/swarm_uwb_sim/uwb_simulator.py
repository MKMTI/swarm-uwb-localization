#!/usr/bin/env python3
"""
UWB Simulator — ToA / TDoA / RSSI / RTT + DW1000 Antenna Delay Model
======================================================================
Simulates four UWB ranging methods with realistic error models based on
the Qorvo/DecaWave DW1000 datasheet (APS014).

Error model per measurement:
  d_measured = d_real
             + gaussian(0, σ_method)         ← random noise per measurement
             + antenna_bias_TX × 0.44        ← fixed bias per module (TX side)
             + antenna_bias_RX × 0.56        ← fixed bias per module (RX side)
             + 2 × 0.00215 × ΔT             ← thermal drift (2.15 mm/°C/device)
             + nlos_bias                     ← occasional obstruction

Calibration:
  calibrated=True  → antenna delay σ ≈ 1.5 cm  (4.5 cm 3-sigma, post-calibration)
  calibrated=False → antenna delay σ ≈ 10  cm  (30  cm 3-sigma, no calibration)

Static anchor at (0,0,0) is node id=0.
"""

import rclpy
from rclpy.node import Node
import numpy as np
import math

from nav_msgs.msg import Odometry
from swarm_uwb_interfaces.msg import UWBRange, UWBRangeArray

# ── Physical constants ────────────────────────────────────────────────────────
C = 3e8                     # speed of light (m/s)

# ── RSSI path-loss model parameters ──────────────────────────────────────────
RSSI_P0_DBM  = -41.3        # received power at d0=1m (dBm), typical UWB
RSSI_D0      = 1.0          # reference distance (m)
RSSI_N_LOS   = 2.0          # path-loss exponent, free space / LOS
RSSI_N_NLOS  = 3.5          # path-loss exponent, indoor / NLOS

# ── RTT processing delay ─────────────────────────────────────────────────────
RTT_PROC_DELAY = 1e-9       # 1 ns device processing delay

# ── DW1000 antenna delay parameters (from APS014 datasheet) ──────────────────
#   Typical aggregate delay: ~514.5 ns ≈ 77.175 m equivalent
#   3-sigma variation without calibration: 30 cm → σ ≈ 10 cm
#   3-sigma variation with calibration:    4.5 cm → σ ≈ 1.5 cm
#   TX/RX split: TX = 44%, RX = 56%
#   Temperature drift: 2.15 mm/°C per device (7.17 ps/°C)
ANTENNA_DELAY_STD_CALIBRATED   = 0.015   # metres (4.5 cm / 3)
ANTENNA_DELAY_STD_UNCALIBRATED = 0.100   # metres (30 cm / 3)
TX_DELAY_FRACTION = 0.44
RX_DELAY_FRACTION = 0.56
TEMP_DRIFT_M_PER_C = 0.00215             # metres per °C per device


class UWBSimulator(Node):

    def __init__(self):
        super().__init__('uwb_simulator')

        # ── Parameter declarations ────────────────────────────────────────────
        self.declare_parameter('num_robots',         4)
        self.declare_parameter('uwb_noise_std',      0.05)
        self.declare_parameter('uwb_rate_hz',        10.0)
        self.declare_parameter('static_anchor_x',    0.0)
        self.declare_parameter('static_anchor_y',    0.0)
        self.declare_parameter('static_anchor_z',    0.0)
        self.declare_parameter('nlos_prob',          0.15)
        self.declare_parameter('rssi_n_los',         RSSI_N_LOS)
        self.declare_parameter('rssi_n_nlos',        RSSI_N_NLOS)
        self.declare_parameter('calibrated',         True)
        self.declare_parameter('temperature_c',      25.0)
        self.declare_parameter('cal_temperature_c',  25.0)

        # ── Read all parameters ───────────────────────────────────────────────
        self.num_robots  = self.get_parameter('num_robots').value
        self.noise_std   = self.get_parameter('uwb_noise_std').value
        self.rate_hz     = self.get_parameter('uwb_rate_hz').value
        self.nlos_prob   = self.get_parameter('nlos_prob').value
        self.rssi_n_los  = self.get_parameter('rssi_n_los').value
        self.rssi_n_nlos = self.get_parameter('rssi_n_nlos').value
        self.calibrated  = self.get_parameter('calibrated').value
        self.temp_c      = self.get_parameter('temperature_c').value
        self.cal_temp_c  = self.get_parameter('cal_temperature_c').value

        sa = [self.get_parameter('static_anchor_x').value,
              self.get_parameter('static_anchor_y').value,
              self.get_parameter('static_anchor_z').value]
        self.static_anchor = np.array(sa)

        # ── State ─────────────────────────────────────────────────────────────
        self.robot_positions: dict[int, np.ndarray] = {}
        self.range_pubs: dict[int, rclpy.publisher.Publisher] = {}
        self.antenna_delay_bias: dict[int, float] = {}

        # Static anchor also gets its own antenna delay bias (id=0)
        delay_std = ANTENNA_DELAY_STD_CALIBRATED if self.calibrated \
                    else ANTENNA_DELAY_STD_UNCALIBRATED
        self.antenna_delay_bias[0] = np.random.normal(0.0, delay_std)

        # ── Register robots (self.calibrated is set, safe to call) ────────────
        for i in range(1, self.num_robots + 1):
            self._register_robot(i)

        # ── Timer ─────────────────────────────────────────────────────────────
        self.timer = self.create_timer(1.0 / self.rate_hz, self._publish_ranges)

        cal_str = "CALIBRATED" if self.calibrated else "UNCALIBRATED"
        self.get_logger().info(
            f"UWB Simulator ready – {self.num_robots} robots | "
            f"σ={self.noise_std*100:.1f} cm | rate={self.rate_hz} Hz | "
            f"NLOS p={self.nlos_prob:.0%} | {cal_str} | "
            f"temp={self.temp_c}°C (cal@{self.cal_temp_c}°C)"
        )

    # ── Registration ──────────────────────────────────────────────────────────
    def _register_robot(self, robot_id: int):
        ns = f'robot_{robot_id}'
        self.robot_positions[robot_id] = np.zeros(3)

        # Antenna delay bias for this robot's UWB module
        delay_std = ANTENNA_DELAY_STD_CALIBRATED if self.calibrated \
                    else ANTENNA_DELAY_STD_UNCALIBRATED
        self.antenna_delay_bias[robot_id] = np.random.normal(0.0, delay_std)

        self.create_subscription(
            Odometry, f'/{ns}/odom',
            lambda msg, rid=robot_id: self._odom_cb(msg, rid), 10)
        self.range_pubs[robot_id] = self.create_publisher(
            UWBRangeArray, f'/{ns}/uwb/ranges', 10)

        self.get_logger().info(
            f"Registered robot_{robot_id} | antenna_bias="
            f"{self.antenna_delay_bias[robot_id]*100:.2f} cm")

    def add_robot(self, robot_id: int):
        if robot_id not in self.robot_positions:
            self._register_robot(robot_id)

    def _odom_cb(self, msg: Odometry, robot_id: int):
        p = msg.pose.pose.position
        self.robot_positions[robot_id] = np.array([p.x, p.y, p.z])

    # ── Common helpers ────────────────────────────────────────────────────────
    def _true_distance(self, a: np.ndarray, b: np.ndarray) -> float:
        return float(np.linalg.norm(a - b))

    def _is_nlos(self) -> bool:
        return np.random.random() < self.nlos_prob

    def _antenna_bias(self, from_id: int, to_id: int) -> float:
        """
        DW1000 aggregate antenna delay error for a TWR measurement.
        TX = 44% of total delay, RX = 56% (from APS014 Table 4).
        """
        tx_bias = self.antenna_delay_bias.get(from_id, 0.0) * TX_DELAY_FRACTION
        rx_bias = self.antenna_delay_bias.get(to_id,   0.0) * RX_DELAY_FRACTION
        return tx_bias + rx_bias

    def _temp_drift(self) -> float:
        """
        Temperature drift: 2.15 mm/°C per device.
        Two devices in a ranging pair → 2× drift.
        """
        delta_t = self.temp_c - self.cal_temp_c
        return 2.0 * TEMP_DRIFT_M_PER_C * delta_t

    # ── Ranging methods ───────────────────────────────────────────────────────

    def _range_toa(self, true_d: float, nlos: bool,
                   from_id: int, to_id: int) -> float:
        """
        Time of Arrival: d = (t1 - t0) × c
        Errors: Gaussian noise + antenna delay bias + temp drift + NLOS bias.
        """
        noise      = np.random.normal(0.0, self.noise_std)
        nlos_bias  = np.random.uniform(0.1, 0.5) if nlos else 0.0
        ant_bias   = self._antenna_bias(from_id, to_id)
        t_drift    = self._temp_drift()
        return max(0.0, true_d + noise + nlos_bias + ant_bias + t_drift)

    def _range_tdoa(self, true_d: float, true_d_ref: float, nlos: bool,
                    from_id: int, to_id: int) -> float:
        """
        Time Difference of Arrival: Δd = d_i - d_ref
        Noise is √2 × σ (two independent ToA measurements).
        Returns recovered range estimate.
        """
        noise_i    = np.random.normal(0.0, self.noise_std)
        noise_ref  = np.random.normal(0.0, self.noise_std)
        nlos_bias  = np.random.uniform(0.05, 0.3) if nlos else 0.0
        ant_bias   = self._antenna_bias(from_id, to_id)
        t_drift    = self._temp_drift()
        delta_d    = (true_d + noise_i + nlos_bias) - (true_d_ref + noise_ref)
        return max(0.0, true_d_ref + delta_d + ant_bias + t_drift)

    def _range_rssi(self, true_d: float, nlos: bool,
                    from_id: int, to_id: int) -> float:
        """
        RSSI path-loss model:
          P(d) = P(d0) - 10·n·log10(d/d0)
          d = d0 · 10^((P(d0)-P(d)) / (10·n))
        Shadow fading adds log-normal noise (3-6 dB σ).
        Antenna delay has minimal effect on RSSI (power-based, not time-based).
        """
        n = self.rssi_n_nlos if nlos else self.rssi_n_los
        shadow_std_db = 6.0 if nlos else 3.0
        d_safe = max(true_d, 0.01)

        p_rx_dbm   = RSSI_P0_DBM - 10.0 * n * math.log10(d_safe / RSSI_D0)
        p_rx_noisy = p_rx_dbm + np.random.normal(0.0, shadow_std_db)

        exp   = (RSSI_P0_DBM - p_rx_noisy) / (10.0 * n)
        d_est = RSSI_D0 * (10.0 ** exp)
        return max(0.0, d_est)

    def _range_rtt(self, true_d: float, nlos: bool,
                   from_id: int, to_id: int) -> float:
        """
        Round-Trip Time: d = c/2 × (t_RTT - t_D - e_NLOS)
        RTT measures round-trip → aggregate antenna delay appears in full.
        Timing noise ~100 ps (typical DW1000).
        """
        timing_noise = np.random.normal(0.0, 100e-12)   # 100 ps σ
        nlos_excess  = np.random.uniform(1e-9, 5e-9) if nlos else 0.0

        # Aggregate antenna delay (both sides of the round trip)
        aggregate_bias = (self.antenna_delay_bias.get(from_id, 0.0) +
                          self.antenna_delay_bias.get(to_id, 0.0))
        t_drift = self._temp_drift()

        t_rtt = (2.0 * true_d / C) + RTT_PROC_DELAY + nlos_excess + timing_noise
        # Recover distance: remove known processing delay, but antenna bias remains
        d_est = (C / 2.0) * (t_rtt - RTT_PROC_DELAY - nlos_excess * 0.5)
        d_est += aggregate_bias + t_drift
        return max(0.0, d_est)

    # ── Publisher ─────────────────────────────────────────────────────────────
    def _publish_ranges(self):
        stamp = self.get_clock().now().to_msg()

        # Reference distances for TDoA: each robot to static anchor
        ref_distances = {
            rid: self._true_distance(pos, self.static_anchor)
            for rid, pos in self.robot_positions.items()
        }

        for rid, pos in self.robot_positions.items():
            arr = UWBRangeArray()
            arr.header.stamp    = stamp
            arr.header.frame_id = f'robot_{rid}/base_link'
            arr.robot_id        = rid

            # ── Range to static anchor (id=0) ─────────────────────────────
            td   = self._true_distance(pos, self.static_anchor)
            nlos = self._is_nlos()

            r0 = UWBRange()
            r0.from_id    = rid
            r0.to_id      = 0
            r0.is_anchor  = True
            r0.true_range = td
            r0.range_toa  = self._range_toa(td, nlos, rid, 0)
            r0.range_tdoa = self._range_tdoa(td, max(td, 0.01), nlos, rid, 0)
            r0.range_rssi = self._range_rssi(td, nlos, rid, 0)
            r0.range_rtt  = self._range_rtt(td, nlos, rid, 0)
            r0.nlos       = nlos
            arr.ranges.append(r0)

            # ── Ranges to other robots (mobile anchors) ────────────────────
            for other_id, other_pos in self.robot_positions.items():
                if other_id == rid:
                    continue
                td_other = self._true_distance(pos, other_pos)
                td_ref   = ref_distances[rid]
                nlos_m   = self._is_nlos()

                r = UWBRange()
                r.from_id    = rid
                r.to_id      = other_id
                r.is_anchor  = False
                r.true_range = td_other
                r.range_toa  = self._range_toa(td_other, nlos_m, rid, other_id)
                r.range_tdoa = self._range_tdoa(td_other, max(td_ref, 0.01),
                                                 nlos_m, rid, other_id)
                r.range_rssi = self._range_rssi(td_other, nlos_m, rid, other_id)
                r.range_rtt  = self._range_rtt(td_other, nlos_m, rid, other_id)
                r.nlos       = nlos_m
                arr.ranges.append(r)

            self.range_pubs[rid].publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = UWBSimulator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()