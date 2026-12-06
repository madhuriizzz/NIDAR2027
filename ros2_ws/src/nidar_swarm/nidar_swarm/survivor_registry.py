#!/usr/bin/env python3
"""Survivor registry (ground): merges every drone's detections into one survivor list.

  subscribes  /<id>/detections   (Detection) for each id in 'drones'
              /survivors/update  (SurvivorUpdate) status changes from mission_manager
  publishes   /survivors         (SurvivorArray, transient local) on change and every second
Parameters:
  merge_radius       4.0   sightings closer than this belong to the same survivor (m)
  confirm_sightings  3     sightings needed before a survivor is CONFIRMED
  image_width/height 640 480 used to weight sightings near the image edge less
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nidar_interfaces.msg import Detection, Survivor, SurvivorArray, SurvivorUpdate
from nidar_swarm.registry import Registry, sighting_weight


class SurvivorRegistry(Node):
    def __init__(self):
        super().__init__('survivor_registry')
        self.declare_parameter('drones', ['uav1', 'uav2'])
        self.declare_parameter('merge_radius', 4.0)
        self.declare_parameter('confirm_sightings', 3)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.ids = list(self.get_parameter('drones').value)
        self.reg = Registry(float(self.get_parameter('merge_radius').value),
                            int(self.get_parameter('confirm_sightings').value))
        self.w = int(self.get_parameter('image_width').value)
        self.h = int(self.get_parameter('image_height').value)
        self.dirty = True

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(SurvivorArray, '/survivors', latched)
        for i in self.ids:
            self.create_subscription(Detection, f'/{i}/detections', self.on_detection, 50)
        self.create_subscription(SurvivorUpdate, '/survivors/update', self.on_update, 10)
        self.create_timer(1.0, self.publish)
        self.create_timer(0.2, self.publish_if_dirty)
        self.get_logger().info(f'survivor registry listening to {self.ids}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_detection(self, d):
        w = sighting_weight(d.altitude, d.pixel_u, d.pixel_v, self.w, self.h)
        s, ev = self.reg.add(d.position.x, d.position.y, w, d.drone_id, self.now())
        if ev == 'new':
            self.get_logger().info(
                f'survivor #{s.id} seen by {d.drone_id} at ({s.x:.1f}, {s.y:.1f})')
        elif ev == 'confirmed':
            self.get_logger().info(
                f'survivor #{s.id} CONFIRMED at ({s.x:.1f}, {s.y:.1f}), '
                f'{s.n} sightings, spread {s.std:.2f} m')
        elif ev == 'full':
            self.get_logger().warn('survivor list full, sighting ignored',
                                   throttle_duration_sec=10.0)
        self.dirty = True

    def on_update(self, u):
        drop = (u.drop_position.x, u.drop_position.y) if u.status == 'DELIVERED' else None
        if self.reg.update(u.id, u.status, u.drone_id, drop):
            self.get_logger().info(f'survivor #{u.id}: {u.status} {u.drone_id}')
            self.dirty = True
        else:
            self.get_logger().warn(f'bad update for survivor #{u.id}: {u.status}')

    def publish_if_dirty(self):
        if self.dirty:
            self.publish()

    def publish(self):
        self.dirty = False
        arr = SurvivorArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = 'world'
        for s in sorted(self.reg.survivors.values(), key=lambda s: s.id):
            m = Survivor()
            m.id = int(s.id)
            m.position.x = float(s.x)
            m.position.y = float(s.y)
            m.position_std = float(s.std)
            m.sightings = int(s.n)
            m.confirmed = s.status != 'DETECTED'
            m.status = s.status
            m.assigned_to = s.assigned_to
            if s.drop is not None:
                m.drop_position.x = float(s.drop[0])
                m.drop_position.y = float(s.drop[1])
            arr.survivors.append(m)
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SurvivorRegistry()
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
