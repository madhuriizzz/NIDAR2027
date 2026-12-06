#!/usr/bin/env python3
"""Geotagger (per drone): pixel blobs + drone pose + camera model -> ground positions.

Run inside the drone's namespace. Names are relative.
  subscribes  detector/blobs       (Blobs)
              agent/world_pose     (PoseStamped, world frame, with orientation)
              camera/camera_info   (sensor_msgs/CameraInfo, best effort) for fx, fy, cx, cy
  publishes   detections           (Detection) one per blob, ground position in the world frame
Parameters:
  hfov_deg      80.0   used until camera_info arrives
  rotation_deg  0.0    camera mounting correction (see geo.py)
  mirror        false
  min_alt       2.0    ignore blobs seen below this altitude (take-off, landing)
  max_tilt_deg  10.0   ignore images taken while the drone leans more than this
  max_rate_dps  20.0   ignore images taken while it rotates faster than this (deg/s);
                       a picture that arrives late then shows a different view than the
                       pose says, so the geotag would be metres off
  latency_s     0.0    camera delay: the image was taken this long before it arrived
  cam_offset_z  -0.06  camera position below the drone centre, metres
Flat ground at z = 0 is assumed (obstacles are not taken into account).
"""
import collections
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo
from nidar_interfaces.msg import Blobs, Detection
from nidar_swarm import geo


class Geotagger(Node):
    def __init__(self):
        super().__init__('geotagger')
        self.declare_parameter('hfov_deg', 80.0)
        self.declare_parameter('rotation_deg', 0.0)
        self.declare_parameter('mirror', False)
        self.declare_parameter('min_alt', 2.0)
        self.declare_parameter('max_tilt_deg', 10.0)
        self.declare_parameter('max_rate_dps', 20.0)
        self.declare_parameter('latency_s', 0.0)
        self.declare_parameter('cam_offset_z', -0.06)
        self.declare_parameter('drone_id', '')
        self.hfov = float(self.get_parameter('hfov_deg').value)
        self.rot = float(self.get_parameter('rotation_deg').value)
        self.mirror = bool(self.get_parameter('mirror').value)
        self.min_alt = float(self.get_parameter('min_alt').value)
        self.max_tilt = float(self.get_parameter('max_tilt_deg').value)
        self.max_rate = float(self.get_parameter('max_rate_dps').value)
        self.latency = float(self.get_parameter('latency_s').value)
        self.rejected = 0
        self.cam_dz = float(self.get_parameter('cam_offset_z').value)
        self.id = self.get_parameter('drone_id').value or self.get_namespace().strip('/') or 'uav'

        self.cam = None
        self.cam_from_info = False
        self.history = collections.deque(maxlen=100)     # (t, pos, q), about 3-10 s
        self.count = 0

        self.create_subscription(PoseStamped, 'agent/world_pose', self.on_pose, 10)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Blobs, 'detector/blobs', self.on_blobs, 10)
        self.pub = self.create_publisher(Detection, 'detections', 10)
        self.create_timer(10.0, self.report)
        self.get_logger().info(f'geotagger for {self.id} ready')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        p, o = msg.pose.position, msg.pose.orientation
        self.history.append((self.now(), (p.x, p.y, p.z + self.cam_dz), (o.x, o.y, o.z, o.w)))

    def on_info(self, msg):
        if msg.k[0] > 0 and msg.k[4] > 0:
            cam = {'fx': msg.k[0], 'fy': msg.k[4], 'cx': msg.k[2], 'cy': msg.k[5]}
            if not self.cam_from_info:
                self.get_logger().info(
                    f'camera_info: fx {cam["fx"]:.1f} cx {cam["cx"]:.1f} cy {cam["cy"]:.1f}')
            self.cam = cam
            self.cam_from_info = True

    def on_blobs(self, msg):
        if not msg.u:
            return
        if self.cam is None or not self.cam_from_info:
            self.cam = geo.intrinsics_from_fov(msg.width, msg.height, self.hfov)
        cam = dict(self.cam, rotation_deg=self.rot, mirror=self.mirror)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - self.latency
        hist = list(self.history)
        pose = geo.interpolate_pose(hist, t)
        if pose is None:
            return
        pos, q = pose
        if pos[2] < self.min_alt:
            return
        if geo.tilt_deg(q) > self.max_tilt or geo.rotation_rate_dps(hist, t) > self.max_rate:
            self.rejected += len(msg.u)
            return
        for u, v, a in zip(msg.u, msg.v, msg.area):
            g = geo.pixel_to_ground(u, v, cam, pos, q)
            if g is None:
                continue
            d = Detection()
            d.header.stamp = msg.header.stamp
            d.header.frame_id = 'world'
            d.drone_id = self.id
            d.position.x = float(g[0])
            d.position.y = float(g[1])
            d.position.z = 0.0
            d.pixel_u = float(u)
            d.pixel_v = float(v)
            d.area_px = float(a)
            d.altitude = float(pos[2])
            self.pub.publish(d)
            self.count += 1

    def report(self):
        if self.count or self.rejected:
            self.get_logger().info(f'{self.count} detections geotagged in 10 s, '
                                   f'{self.rejected} skipped (drone tilting or turning)')
        self.count = 0
        self.rejected = 0


def main(args=None):
    rclpy.init(args=args)
    node = Geotagger()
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
