#!/usr/bin/env python3
"""Area planner (ground): splits the field into sweep lanes, one strip per drone.

  subscribes  /mission/boundary  (PolygonStamped, world frame, transient local)
  publishes   /<id>/lanes        (nav_msgs/Path, transient local) sweep waypoints in order;
                                 every pose carries the lane heading and the drone's altitude
Parameters:
  drones      ['uav1', 'uav2']    strips are handed out in this order, from the pad outwards
  altitudes   [10.0, 14.0]        flight altitude of each drone (sets its lane spacing)
  hfov_deg    80.0                camera horizontal field of view
  overlap     0.2                 sideways overlap between neighbouring lanes
  margin      5.0                 keep lanes this far inside the boundary (geofence)
The plan is only redone while no mission is running (the boundary is loaded before start).
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PolygonStamped, PoseStamped
from nav_msgs.msg import Path
from nidar_interfaces.msg import MissionStatus
from nidar_swarm import planning, geo


class AreaPlanner(Node):
    def __init__(self):
        super().__init__('area_planner')
        self.declare_parameter('drones', ['uav1', 'uav2'])
        self.declare_parameter('altitudes', [10.0, 14.0])
        self.declare_parameter('hfov_deg', 80.0)
        self.declare_parameter('overlap', 0.2)
        self.declare_parameter('margin', 5.0)
        self.ids = list(self.get_parameter('drones').value)
        self.alts = [float(a) for a in self.get_parameter('altitudes').value]
        if len(self.alts) != len(self.ids):
            raise ValueError('altitudes needs one value per drone')
        self.hfov = float(self.get_parameter('hfov_deg').value)
        self.overlap = float(self.get_parameter('overlap').value)
        self.margin = float(self.get_parameter('margin').value)
        self.mission_state = 'WAITING'

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pubs = {i: self.create_publisher(Path, f'/{i}/lanes', latched) for i in self.ids}
        self.create_subscription(PolygonStamped, '/mission/boundary', self.on_boundary, latched)
        self.create_subscription(MissionStatus, '/mission/status', self.on_mission, 10)
        self.get_logger().info('waiting for /mission/boundary')

    def on_mission(self, msg):
        self.mission_state = msg.state

    def on_boundary(self, msg):
        if self.mission_state in ('RUNNING', 'RETURNING'):
            self.get_logger().warn('boundary changed during the mission: plan kept')
            return
        poly = [(p.x, p.y) for p in msg.polygon.points]
        try:
            plan = planning.plan(poly, list(zip(self.ids, self.alts)), self.hfov,
                                 self.overlap, self.margin)
        except ValueError as e:
            self.get_logger().error(f'cannot plan: {e}')
            return
        for i in self.ids:
            p = plan[i]
            path = Path()
            path.header.stamp = self.get_clock().now().to_msg()
            path.header.frame_id = 'world'
            q = geo.quat_from_yaw(math.radians(90.0 - p['yaw_deg']))
            for x, y in p['waypoints']:
                ps = PoseStamped()
                ps.header.frame_id = 'world'
                ps.pose.position.x = float(x)
                ps.pose.position.y = float(y)
                ps.pose.position.z = float(p['altitude'])
                ps.pose.orientation.x, ps.pose.orientation.y = float(q[0]), float(q[1])
                ps.pose.orientation.z, ps.pose.orientation.w = float(q[2]), float(q[3])
                path.poses.append(ps)
            self.pubs[i].publish(path)
            length = planning.path_length(p['waypoints'], (0.0, 0.0))
            self.get_logger().info(
                f'{i}: {p["lanes"]} lanes, spacing {p["spacing"]:.1f} m at {p["altitude"]:.0f} m, '
                f'{len(p["waypoints"])} waypoints, {length / 1000:.2f} km, '
                f'heading {p["yaw_deg"]:.0f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = AreaPlanner()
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
