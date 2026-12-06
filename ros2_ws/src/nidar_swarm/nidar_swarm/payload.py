#!/usr/bin/env python3
"""Payload (per drone): counts kits and releases one on request.

Run inside the drone's namespace. Names are relative.
  service    payload/release    (Trigger) release one kit here and now
  publishes  payload/kits_left  (std_msgs/Int32, transient local)
             payload/drop       (geometry_msgs/PointStamped, world frame) where a kit fell
  uses       mavros/cmd/command (MAV_CMD_DO_SET_SERVO) when use_servo is true
             agent/world_pose   for the drop position

In simulation nothing physical falls: the drop point is taken as the point straight
below the drone. On the real drone set servo_channel and the PWM values for the release
mechanism (and make sure that SERVOn_FUNCTION is 0 so ArduPilot accepts the command).
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, PointStamped
from std_msgs.msg import Int32
from std_srvs.srv import Trigger
from mavros_msgs.srv import CommandLong

MAV_CMD_DO_SET_SERVO = 183


class Payload(Node):
    def __init__(self):
        super().__init__('payload')
        self.declare_parameter('kits', 5)
        self.declare_parameter('use_servo', True)
        self.declare_parameter('servo_channel', 9)
        self.declare_parameter('pwm_hold', 1100)
        self.declare_parameter('pwm_release', 1900)
        self.declare_parameter('release_time', 1.0)     # s the servo stays at pwm_release
        self.kits = int(self.get_parameter('kits').value)
        self.use_servo = bool(self.get_parameter('use_servo').value)
        self.ch = int(self.get_parameter('servo_channel').value)
        self.pwm_hold = int(self.get_parameter('pwm_hold').value)
        self.pwm_release = int(self.get_parameter('pwm_release').value)
        self.release_time = float(self.get_parameter('release_time').value)

        self.pose = None
        self.reset_at = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.kits_pub = self.create_publisher(Int32, 'payload/kits_left', latched)
        self.drop_pub = self.create_publisher(PointStamped, 'payload/drop', 10)
        self.create_subscription(PoseStamped, 'agent/world_pose', self.on_pose, 10)
        self.cmd_cli = self.create_client(CommandLong, 'mavros/cmd/command')
        self.create_service(Trigger, 'payload/release', self.srv_release)
        self.create_timer(0.1, self.tick)
        self.kits_pub.publish(Int32(data=self.kits))
        self.get_logger().info(f'payload ready: {self.kits} kits, servo {self.ch}'
                               f'{"" if self.use_servo else " (servo disabled)"}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, msg):
        self.pose = msg

    def servo(self, pwm):
        if not self.use_servo:
            return
        if not self.cmd_cli.service_is_ready():
            self.get_logger().warn('mavros/cmd/command not available', throttle_duration_sec=10.0)
            return
        req = CommandLong.Request()
        req.command = MAV_CMD_DO_SET_SERVO
        req.param1 = float(self.ch)
        req.param2 = float(pwm)
        self.cmd_cli.call_async(req)

    def srv_release(self, request, response):
        if self.kits <= 0:
            response.success = False
            response.message = 'no kits left'
            return response
        self.servo(self.pwm_release)
        self.reset_at = self.now() + self.release_time
        self.kits -= 1
        self.kits_pub.publish(Int32(data=self.kits))
        if self.pose is not None:
            d = PointStamped()
            d.header.stamp = self.get_clock().now().to_msg()
            d.header.frame_id = 'world'
            d.point.x = self.pose.pose.position.x
            d.point.y = self.pose.pose.position.y
            d.point.z = 0.0
            self.drop_pub.publish(d)
            where = f' at ({d.point.x:.1f}, {d.point.y:.1f})'
        else:
            where = ''
        self.get_logger().info(f'kit released{where}, {self.kits} left')
        response.success = True
        response.message = f'released, {self.kits} left'
        return response

    def tick(self):
        if self.reset_at is not None and self.now() >= self.reset_at:
            self.servo(self.pwm_hold)
            self.reset_at = None


def main(args=None):
    rclpy.init(args=args)
    node = Payload()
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
