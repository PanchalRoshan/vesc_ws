#!/usr/bin/env python3
"""goal_keeper (2026-12-13): RViz goal -> wall check -> Nav2.

    RViz "2D Goal Pose" --/goal_pose--> goal_keeper --/goal_pose_checked--> bt_navigator

Why: a goal clicked too close to a wall made Nav2 fail or get stuck (robot 13 Dec 16:06: goal touching the wall ->
"no valid path" + back-up; 16:12: goal 8 cm from the wall + robot parked 13 cm from the wall -> wrong-way spin, stuck).
What: same arrow direction; if the robot could not turn on the spot at the clicked place, the goal is moved to the
NEAREST place (<= search m) where it can (rotation centre >= 0.581 m + spin_margin from any wall on /clean_map),
else to the nearest place with need_outline clearance around the robot outline, else to the clearest place found.
Uses only the fixed map (walls), not people/boxes: those stay Nav2's job.  enabled:=false -> goals pass unchanged.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from sabby_nav.goal_core import ClearanceMap, adjust_goal


class GoalKeeper(Node):
    def __init__(self):
        super().__init__('goal_keeper')
        self.declare_parameter('input_topic', '/goal_pose')
        self.declare_parameter('output_topic', '/goal_pose_checked')
        self.declare_parameter('map_topic', '/clean_map')
        self.declare_parameter('enabled', True)
        self.declare_parameter('spin_margin', 0.10)     # [m] beyond the 0.581 m turning circle (AMCL was 10-20 cm off 13 Dec)
        self.declare_parameter('need_outline', 0.25)    # [m] fallback: outline-to-wall gap (0.28 passed in all sims)
        self.declare_parameter('search', 1.0)           # [m] never move a goal further than this
        self.declare_parameter('step', 0.05)            # [m] search grid (= map cell)
        self._map = None
        self._frame = 'map'
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, self.get_parameter('map_topic').value, self._on_map, latched)
        self.create_subscription(PoseStamped, self.get_parameter('input_topic').value, self._on_goal, 10)
        self._pub = self.create_publisher(PoseStamped, self.get_parameter('output_topic').value, 10)
        self.get_logger().info(f"goal_keeper: {self.get_parameter('input_topic').value} -> "
                               f"{self.get_parameter('output_topic').value}, walls from "
                               f"{self.get_parameter('map_topic').value}")

    def _on_map(self, msg: OccupancyGrid):
        i = msg.info
        self._map = ClearanceMap(msg.data, i.width, i.height, i.resolution,
                                 i.origin.position.x, i.origin.position.y)
        self._frame = msg.header.frame_id or 'map'
        self.get_logger().info(f'map received: {i.width} x {i.height} cells, {i.resolution:.3f} m')

    def _on_goal(self, msg: PoseStamped):
        p, q = msg.pose.position, msg.pose.orientation
        if not self.get_parameter('enabled').value:
            self._pub.publish(msg)
            return
        if self._map is None or (msg.header.frame_id and msg.header.frame_id != self._frame):
            self.get_logger().warn(f'goal NOT checked (no map yet, or frame {msg.header.frame_id!r} != '
                                   f'{self._frame!r}) - passed on unchanged')
            self._pub.publish(msg)
            return
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        r = adjust_goal(self._map, p.x, p.y, yaw,
                        spin_margin=float(self.get_parameter('spin_margin').value),
                        need_outline=float(self.get_parameter('need_outline').value),
                        search=float(self.get_parameter('search').value),
                        step=float(self.get_parameter('step').value))
        out = PoseStamped()
        out.header = msg.header
        out.pose.orientation = q                          # arrow direction unchanged
        out.pose.position.x, out.pose.position.y, out.pose.position.z = r['x'], r['y'], p.z
        what = {1: 'robot can turn on the spot there', 2: 'cannot turn on the spot within reach, '
                'but the outline is clear', 3: 'NO clear place within reach - clearest one taken'}[r['tier']]
        if r['moved'] > 0.0:
            self.get_logger().warn(
                f"goal ({p.x:.2f}, {p.y:.2f}) too close to a wall (outline {r['clear_before']:.2f} m, centre "
                f"{r['centre_before']:.2f} m) -> moved {r['moved']:.2f} m to ({r['x']:.2f}, {r['y']:.2f}), "
                f"outline {r['clear_after']:.2f} m: {what}")
        else:
            self.get_logger().info(f"goal ({p.x:.2f}, {p.y:.2f}) ok (outline {r['clear_before']:.2f} m, "
                                   f"{what}) - unchanged")
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GoalKeeper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
