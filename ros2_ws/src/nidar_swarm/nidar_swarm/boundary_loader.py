#!/usr/bin/env python3
"""Load the organisers' KML boundary and publish it once as a polygon in local metres.

  publishes  /mission/boundary  (geometry_msgs/PolygonStamped)
             frame 'world': x = east, y = north, origin = launch pad
Parameters:
  kml_path       path to the .kml or .kmz file
  ref_lat/lon    launch pad position; if both are 0, wait for uav1's first GPS fix
  ref_offset_east/north  where uav1 stands relative to the pad centre (its spawn point),
                 subtracted from its GPS fix to get the pad position
  polygon_name   pick the polygon whose name contains this text (default: the largest)
  subscribes /mission/load_kml (std_msgs/String): path of a new KML/KMZ to load
                 (the operator display sends this when a file is uploaded)
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       qos_profile_sensor_data)
from geometry_msgs.msg import PolygonStamped, Point32
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from nidar_swarm import kml_utils


class BoundaryLoader(Node):
    def __init__(self):
        super().__init__('boundary_loader')
        self.declare_parameter('kml_path', '')
        self.declare_parameter('ref_lat', 0.0)
        self.declare_parameter('ref_lon', 0.0)
        self.declare_parameter('ref_offset_east', 0.0)
        self.declare_parameter('ref_offset_north', 0.0)
        self.declare_parameter('polygon_name', '')
        self.ok = True
        self.points = None
        self.ref = None
        self.sub = None
        self.off_e = float(self.get_parameter('ref_offset_east').value)
        self.off_n = float(self.get_parameter('ref_offset_north').value)

        # Transient-local: a node that starts later still receives the last message
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PolygonStamped, '/mission/boundary', qos)
        self.create_subscription(String, '/mission/load_kml', self.on_load, 10)

        ref_lat = float(self.get_parameter('ref_lat').value)
        ref_lon = float(self.get_parameter('ref_lon').value)
        if ref_lat != 0.0 or ref_lon != 0.0:
            self.ref = (ref_lat, ref_lon)
        else:
            self.get_logger().info('waiting for a GPS fix from uav1 (launch pad position)')
            self.sub = self.create_subscription(
                NavSatFix, '/uav1/mavros/global_position/global',
                self.on_fix, qos_profile_sensor_data)

        path = self.get_parameter('kml_path').value
        if path:
            self.load(path)
        else:
            self.get_logger().info('no kml_path: waiting for a file on /mission/load_kml')

    def on_load(self, msg):
        self.load(msg.data)

    def load(self, path):
        try:
            polys = kml_utils.parse_polygons(path)
        except Exception as e:                       # bad file, bad XML, ...
            self.get_logger().error(f'could not read {path}: {e}')
            return
        if not polys:
            self.get_logger().error(f'no polygons found in {path}')
            return

        for name, pts in polys:
            self.get_logger().info(
                f'found polygon "{name}": {len(pts)} corners, '
                f'{kml_utils.area_of_lonlat(pts):.0f} m2')

        wanted = self.get_parameter('polygon_name').value.lower()
        if wanted:
            match = [p for p in polys if wanted in p[0].lower()]
            if not match:
                self.get_logger().error(f'no polygon with a name containing "{wanted}"')
                return
            self.name, self.points = match[0]
        else:
            self.name, self.points = max(
                polys, key=lambda p: kml_utils.area_of_lonlat(p[1]))
        self.get_logger().info(f'loaded {path}')
        if self.ref is not None:
            self.publish_boundary(*self.ref)

    def on_fix(self, msg):
        if msg.status.status < 0:
            return
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        if msg.latitude == 0.0 and msg.longitude == 0.0:
            return
        self.destroy_subscription(self.sub)
        self.sub = None
        # uav1 stands at (ref_offset_east, ref_offset_north) from the pad centre
        lat = msg.latitude - self.off_n / kml_utils.M_PER_DEG
        lon = msg.longitude - self.off_e / (kml_utils.M_PER_DEG * math.cos(math.radians(lat)))
        self.ref = (lat, lon)
        if self.points is not None:
            self.publish_boundary(lat, lon)

    def publish_boundary(self, ref_lat, ref_lon):
        xy = kml_utils.to_local(self.points, ref_lat, ref_lon)
        msg = PolygonStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.polygon.points = [Point32(x=float(e), y=float(n), z=0.0) for e, n in xy]
        self.pub.publish(msg)

        area = kml_utils.polygon_area(xy)
        es = [p[0] for p in xy]
        ns = [p[1] for p in xy]
        self.get_logger().info(
            f'published "{self.name}": {len(xy)} corners, {area:.0f} m2 ({area / 1e4:.2f} ha), '
            f'east {min(es):.0f}..{max(es):.0f} m, north {min(ns):.0f}..{max(ns):.0f} m '
            f'from pad ({ref_lat:.6f}, {ref_lon:.6f})')
        if area > 105000.0:
            self.get_logger().warn('area is larger than 10 ha, check the file')


def main(args=None):
    rclpy.init(args=args)
    node = BoundaryLoader()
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
