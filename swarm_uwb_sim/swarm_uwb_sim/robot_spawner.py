#!/usr/bin/env python3
"""
Dynamic Robot Spawner
Allows adding a new robot at runtime via a ROS2 service call.
The new robot immediately participates as a UWB mobile anchor.

Usage:
  ros2 service call /spawn_robot swarm_uwb_interfaces/srv/SpawnRobot \
      "{robot_id: 5, x: 0.5, y: 0.5, theta: 0.0}"
"""

import rclpy
from rclpy.node import Node

from swarm_uwb_interfaces.srv import SpawnRobot


class RobotSpawner(Node):

    def __init__(self):
        super().__init__('robot_spawner')

        # We look up the other nodes via their guard conditions / composable nodes.
        # In a multi-process setup we use a service to notify each simulator.
        # Here we collect references when composed into the same executor.
        self.motion_sim  = None
        self.uwb_sim     = None
        self.sensor_sim  = None
        self.localizer   = None

        self.srv = self.create_service(
            SpawnRobot, '/spawn_robot', self._spawn_cb
        )
        self.get_logger().info("Robot Spawner service ready at /spawn_robot")

    def register_nodes(self, motion_sim, uwb_sim, sensor_sim, localizer):
        self.motion_sim = motion_sim
        self.uwb_sim    = uwb_sim
        self.sensor_sim = sensor_sim
        self.localizer  = localizer

    def _spawn_cb(self, request, response):
        rid   = request.robot_id
        x0    = request.x
        y0    = request.y
        theta = request.theta

        self.get_logger().info(
            f"Spawning robot_{rid} at ({x0:.2f}, {y0:.2f}, θ={theta:.2f})"
        )

        try:
            if self.motion_sim:
                self.motion_sim.add_robot(rid, x0, y0, theta)
            if self.uwb_sim:
                self.uwb_sim.add_robot(rid)
            if self.sensor_sim:
                self.sensor_sim.add_robot(rid)
            if self.localizer:
                self.localizer.add_robot(rid, x0, y0, theta)
            response.success = True
            response.message = f"robot_{rid} spawned at ({x0:.2f}, {y0:.2f})"
        except Exception as e:
            response.success = False
            response.message = str(e)
            self.get_logger().error(f"Spawn failed: {e}")

        return response


def main(args=None):
    rclpy.init(args=args)
    node = RobotSpawner()
    # In standalone mode no other nodes are wired; use the launch file
    # to compose all nodes together.
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
