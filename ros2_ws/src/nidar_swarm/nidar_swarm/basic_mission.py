#!/usr/bin/env python3
"""Basic mission: take off both drones, fly each to its own point, hold, return.

Parameters:
  drones       list of namespaces, e.g. ['uav1', 'uav2']
  targets      flat list [east1, north1, east2, north2, ...] in the shared world frame
  arrive_tol   metres
  hold_seconds time to hold at the target before returning
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger


class BasicMission(Node):
    def __init__(self):
        super().__init__('basic_mission')
        self.declare_parameter('drones', ['uav1', 'uav2'])
        self.declare_parameter('targets', [20.0, 0.0, 20.0, 10.0])
        self.declare_parameter('arrive_tol', 1.5)
        self.declare_parameter('hold_seconds', 5.0)

        names = list(self.get_parameter('drones').value)
        targets = list(self.get_parameter('targets').value)
        self.tol = float(self.get_parameter('arrive_tol').value)
        self.hold = float(self.get_parameter('hold_seconds').value)

        self.drones = {}
        for i, n in enumerate(names):
            d = {
                'target': (float(targets[2 * i]), float(targets[2 * i + 1])),
                'phase': '?',
                'pos': None,
                'takeoff': self.create_client(Trigger, f'/{n}/agent/takeoff'),
                'rtl': self.create_client(Trigger, f'/{n}/agent/rtl'),
                'goto': self.create_publisher(PoseStamped, f'/{n}/agent/goto', 10),
            }
            self.create_subscription(
                String, f'/{n}/agent/phase',
                lambda msg, n=n: self.drones[n].__setitem__('phase', msg.data), 10)
            self.create_subscription(
                PoseStamped, f'/{n}/agent/world_pose',
                lambda msg, n=n: self.drones[n].__setitem__(
                    'pos', (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)), 10)
            self.drones[n] = d

        self.step = 'WAIT_SERVICES'
        self.arrive_time = 0.0
        self.create_timer(0.5, self.tick)
        self.get_logger().info(f'mission ready for {names}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def dist_to_target(self, d):
        if d['pos'] is None:
            return float('inf')
        return math.hypot(d['pos'][0] - d['target'][0], d['pos'][1] - d['target'][1])

    def tick(self):
        ds = list(self.drones.values())

        if self.step == 'WAIT_SERVICES':
            if all(d['takeoff'].service_is_ready() for d in ds):
                self.get_logger().info('requesting takeoff')
                for d in ds:
                    d['takeoff'].call_async(Trigger.Request())
                self.step = 'WAIT_TAKEOFF'

        elif self.step == 'WAIT_TAKEOFF':
            self.get_logger().info(
                f"phases: {[d['phase'] for d in ds]}", throttle_duration_sec=5.0)
            if all(d['phase'] == 'HOLD' for d in ds):
                self.get_logger().info('all airborne, flying to targets')
                for d in ds:
                    m = PoseStamped()
                    m.header.frame_id = 'world'
                    m.pose.position.x = d['target'][0]
                    m.pose.position.y = d['target'][1]
                    m.pose.orientation.w = 1.0
                    d['goto'].publish(m)
                self.step = 'WAIT_ARRIVE'

        elif self.step == 'WAIT_ARRIVE':
            self.get_logger().info(
                f"distance to target (m): {[round(self.dist_to_target(d), 1) for d in ds]}",
                throttle_duration_sec=5.0)
            if all(self.dist_to_target(d) < self.tol for d in ds):
                self.get_logger().info(f'all at target, holding {self.hold} s')
                self.arrive_time = self.now()
                self.step = 'HOLD_AT_TARGET'

        elif self.step == 'HOLD_AT_TARGET':
            if self.now() - self.arrive_time >= self.hold:
                self.get_logger().info('returning to launch')
                for d in ds:
                    d['rtl'].call_async(Trigger.Request())
                self.step = 'DONE'

        elif self.step == 'DONE':
            self.get_logger().info('mission commands finished, drones are returning',
                                   throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    node = BasicMission()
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
