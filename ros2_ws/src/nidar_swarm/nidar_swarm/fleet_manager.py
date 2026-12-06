#!/usr/bin/env python3
"""Fleet manager (ground): one view of all drones, the ground heartbeat, and abort.

  subscribes  /<id>/agent/status    (DroneStatus) for each id in 'drones'
  publishes   /fleet/status         (FleetStatus, ~2 Hz)
              /ground/heartbeat     (std_msgs/Header, 'heartbeat_hz')
              /mission/aborted      (std_msgs/Bool, transient local) True after an abort
  service     /mission/abort        (Trigger) every drone returns to launch (RTL)
A drone with no status for 'status_timeout' seconds is listed in FleetStatus.lost.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Header, Bool
from std_srvs.srv import Trigger
from nidar_interfaces.msg import DroneStatus, FleetStatus


class FleetManager(Node):
    def __init__(self):
        super().__init__('fleet_manager')
        self.declare_parameter('drones', ['uav1', 'uav2'])
        self.declare_parameter('status_timeout', 3.0)
        self.declare_parameter('heartbeat_hz', 1.0)
        self.ids = list(self.get_parameter('drones').value)
        self.timeout = float(self.get_parameter('status_timeout').value)
        hz = float(self.get_parameter('heartbeat_hz').value)

        self.status = {}          # id -> (DroneStatus, receive time)
        self.was_lost = set(self.ids)
        self.rtl = {}
        for i in self.ids:
            self.create_subscription(DroneStatus, f'/{i}/agent/status',
                                     lambda m, i=i: self.on_status(i, m), 10)
            self.rtl[i] = self.create_client(Trigger, f'/{i}/agent/rtl')

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.fleet_pub = self.create_publisher(FleetStatus, '/fleet/status', 10)
        self.hb_pub = self.create_publisher(Header, '/ground/heartbeat', 10)
        self.abort_pub = self.create_publisher(Bool, '/mission/aborted', latched)
        self.abort_pub.publish(Bool(data=False))
        self.create_service(Trigger, '/mission/abort', self.srv_abort)
        self.create_timer(0.5, self.publish_fleet)
        self.create_timer(1.0 / max(hz, 0.1), self.publish_heartbeat)
        self.get_logger().info(f'fleet manager for {self.ids}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, i, msg):
        self.status[i] = (msg, self.now())

    def publish_heartbeat(self):
        h = Header()
        h.stamp = self.get_clock().now().to_msg()
        h.frame_id = 'ground'
        self.hb_pub.publish(h)

    def publish_fleet(self):
        t = self.now()
        f = FleetStatus()
        f.header.stamp = self.get_clock().now().to_msg()
        lost = []
        for i in self.ids:
            st = self.status.get(i)
            if st is None or t - st[1] > self.timeout:
                lost.append(i)
            if st is not None:
                f.drones.append(st[0])
        f.lost = lost
        for i in self.ids:
            if i in lost and i not in self.was_lost:
                self.get_logger().error(f'{i} LOST (no status for {self.timeout:.0f} s)')
            elif i not in lost and i in self.was_lost:
                self.get_logger().info(f'{i} online')
        self.was_lost = set(lost)
        self.fleet_pub.publish(f)

    def srv_abort(self, request, response):
        self.get_logger().error('ABORT: all drones return to launch')
        self.abort_pub.publish(Bool(data=True))
        for i, cli in self.rtl.items():
            if cli.service_is_ready():
                cli.call_async(Trigger.Request())
            else:
                self.get_logger().error(f'{i}: rtl service not available')
        response.success = True
        response.message = 'abort sent to ' + ', '.join(self.ids)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FleetManager()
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
