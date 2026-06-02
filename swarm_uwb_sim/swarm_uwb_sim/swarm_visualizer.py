#!/usr/bin/env python3
"""
Swarm Visualizer
Publishes RViz2 MarkerArray showing:
  • Static anchor (red cube)
  • Estimated robot positions (colored cylinders)
  • UWB range rings (circles)
  • Ground-truth vs estimated error lines
"""

import rclpy
from rclpy.node import Node
import math

from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA

from swarm_uwb_interfaces.msg import SwarmPoseArray


ROBOT_COLORS = [
    (0.2, 0.6, 1.0),   # blue
    (0.2, 1.0, 0.4),   # green
    (1.0, 0.6, 0.1),   # orange
    (1.0, 0.2, 0.8),   # magenta
    (0.8, 1.0, 0.2),   # yellow-green
    (0.2, 1.0, 1.0),   # cyan
]


class SwarmVisualizer(Node):

    def __init__(self):
        super().__init__('swarm_visualizer')

        self.declare_parameter('layout_size', 1.0)
        self.layout = self.get_parameter('layout_size').value

        self.marker_pub = self.create_publisher(MarkerArray, '/swarm/markers', 10)

        self.create_subscription(
            SwarmPoseArray, '/swarm/poses', self._poses_cb, 10
        )

        # Publish static anchor marker once on a timer
        self.timer = self.create_timer(1.0, self._publish_static_anchor)
        self.get_logger().info("Swarm Visualizer ready")

    # ------------------------------------------------------------------
    def _color(self, r, g, b, a=1.0) -> ColorRGBA:
        c = ColorRGBA()
        c.r, c.g, c.b, c.a = r, g, b, a
        return c

    def _publish_static_anchor(self):
        arr = MarkerArray()

        # Static anchor cube at origin
        m = Marker()
        m.header.stamp    = self.get_clock().now().to_msg()
        m.header.frame_id = 'static_anchor'
        m.ns, m.id        = 'static_anchor', 0
        m.type            = Marker.CUBE
        m.action          = Marker.ADD
        m.pose.position.x = 0.0
        m.pose.position.y = 0.0
        m.pose.position.z = 0.05
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.08
        m.color   = self._color(1.0, 0.1, 0.1)
        arr.markers.append(m)

        # Label
        t = Marker()
        t.header = m.header
        t.ns, t.id = 'labels', 0
        t.type   = Marker.TEXT_VIEW_FACING
        t.action = Marker.ADD
        t.pose.position.x = 0.0
        t.pose.position.y = 0.0
        t.pose.position.z = 0.20
        t.pose.orientation.w = 1.0
        t.scale.z = 0.08
        t.color   = self._color(1.0, 1.0, 1.0)
        t.text    = "Static Anchor\n(0,0)"
        arr.markers.append(t)

        # Layout boundary lines
        corners = [
            (0.0,         0.0        ),
            (self.layout, 0.0        ),
            (self.layout, self.layout),
            (0.0,         self.layout),
            (0.0,         0.0        ),
        ]
        line = Marker()
        line.header = m.header
        line.ns, line.id = 'layout', 0
        line.type   = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.01
        line.color   = self._color(0.5, 0.5, 0.5, 0.5)
        line.pose.orientation.w = 1.0
        for cx, cy in corners:
            p = Point()
            p.x, p.y, p.z = cx, cy, 0.0
            line.points.append(p)
        arr.markers.append(line)

        self.marker_pub.publish(arr)

    # ------------------------------------------------------------------
    def _poses_cb(self, msg: SwarmPoseArray):
        arr = MarkerArray()
        stamp = msg.header.stamp

        for sp in msg.poses:
            rid = sp.robot_id
            col = ROBOT_COLORS[(rid - 1) % len(ROBOT_COLORS)]

            # Cylinder body
            cyl = Marker()
            cyl.header.stamp    = stamp
            cyl.header.frame_id = 'static_anchor'
            cyl.ns, cyl.id      = 'robots', rid
            cyl.type            = Marker.CYLINDER
            cyl.action          = Marker.ADD
            cyl.pose.position.x = sp.x
            cyl.pose.position.y = sp.y
            cyl.pose.position.z = 0.115   # half robot height
            cy = math.cos(sp.theta / 2)
            sy = math.sin(sp.theta / 2)
            cyl.pose.orientation.w = cy
            cyl.pose.orientation.z = sy
            cyl.scale.x = 0.20   # robot footprint ~20 cm
            cyl.scale.y = 0.23
            cyl.scale.z = 0.15
            cyl.color   = self._color(*col, 0.85)
            arr.markers.append(cyl)

            # Direction arrow
            arr_m = Marker()
            arr_m.header = cyl.header
            arr_m.ns, arr_m.id = 'arrows', rid
            arr_m.type   = Marker.ARROW
            arr_m.action = Marker.ADD
            arr_m.pose   = cyl.pose
            arr_m.scale.x = 0.25
            arr_m.scale.y = 0.04
            arr_m.scale.z = 0.04
            arr_m.color   = self._color(1.0, 1.0, 1.0, 0.9)
            arr.markers.append(arr_m)

            # Label
            lbl = Marker()
            lbl.header = cyl.header
            lbl.ns, lbl.id = 'labels', rid
            lbl.type   = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = sp.x
            lbl.pose.position.y = sp.y
            lbl.pose.position.z = 0.35
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.07
            lbl.color   = self._color(1.0, 1.0, 1.0)
            lbl.text    = (
                f"R{rid}\n"
                f"({sp.x:.2f},{sp.y:.2f})\n"
                f"σ={math.sqrt(sp.cov_xx):.3f}m"
            )
            arr.markers.append(lbl)

            # UWB line to static anchor
            line = Marker()
            line.header = cyl.header
            line.ns, line.id = 'uwb_lines', rid
            line.type   = Marker.LINE_LIST
            line.action = Marker.ADD
            line.scale.x = 0.005
            line.color   = self._color(*col, 0.3)
            line.pose.orientation.w = 1.0
            p0 = Point(); p0.x, p0.y, p0.z = 0.0, 0.0, 0.1
            p1 = Point(); p1.x, p1.y, p1.z = sp.x, sp.y, 0.23
            line.points = [p0, p1]
            arr.markers.append(line)

        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmVisualizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
