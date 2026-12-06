#!/usr/bin/env python3
"""Per-drone agent: the only node that talks to the autopilot (through MAVROS).

Run one per drone, inside its namespace (uav1, uav2, ...). Names are relative.

  service agent/takeoff    (Trigger)      GUIDED, arm, climb to 'alt'
  service agent/rtl        (Trigger)      ArduPilot RTL (abort / failsafe path)
  service agent/land       (Trigger)      ArduPilot LAND straight down where it is
  topic   agent/goto       (PoseStamped)  fly to x east, y north (world frame).
                                          z > 0: fly at that altitude, else at 'alt'.
                                          A non-zero orientation sets the heading,
                                          an all-zero orientation keeps the current one.
  topic   agent/status     (DroneStatus)  ~2 Hz, everything the ground needs
  topic   agent/phase      (String)       for older tools (basic_mission)
  topic   agent/world_pose (PoseStamped)  position and orientation in the world frame

Ground link watchdog: once /ground/heartbeat has been heard, losing it for
'ground_timeout' seconds while airborne makes the drone return to launch (RTL).
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import (qos_profile_sensor_data, QoSProfile, ReliabilityPolicy,
                       DurabilityPolicy)
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String, Header, Int32
from std_srvs.srv import Trigger
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, CommandBool, CommandTOL
from nidar_interfaces.msg import DroneStatus
from nidar_swarm import geo

AIRBORNE = ('CLIMBING', 'HOLD', 'FLYING')


class DroneAgent(Node):
    def __init__(self):
        super().__init__('drone_agent')
        self.declare_parameter('alt', 10.0)            # default flight altitude (m)
        self.declare_parameter('spawn_east', 0.0)      # where this drone starts, world frame
        self.declare_parameter('spawn_north', 0.0)
        self.declare_parameter('alt_tol', 1.0)
        self.declare_parameter('ground_timeout', 10.0)  # s, 0 disables the watchdog
        self.declare_parameter('drone_id', '')

        self.alt = float(self.get_parameter('alt').value)
        self.spawn_e = float(self.get_parameter('spawn_east').value)
        self.spawn_n = float(self.get_parameter('spawn_north').value)
        self.alt_tol = float(self.get_parameter('alt_tol').value)
        self.ground_timeout = float(self.get_parameter('ground_timeout').value)
        self.id = self.get_parameter('drone_id').value or self.get_namespace().strip('/') or 'uav'

        self.state = State()
        self.pose = None
        self.target = None            # (x, y, z, q) in this drone's own local frame
        self.phase = 'IDLE'
        self.last_call = 0.0
        self.takeoff_time = 0.0
        self.battery = -1.0
        self.kits = -1
        self.last_ground_hb = None    # time we last heard the ground station

        # MAVROS side
        self.create_subscription(State, 'mavros/state', self.on_state, 10)
        self.create_subscription(PoseStamped, 'mavros/local_position/pose',
                                 self.on_pose, qos_profile_sensor_data)
        self.create_subscription(BatteryState, 'mavros/battery', self.on_battery,
                                 qos_profile_sensor_data)
        self.sp_pub = self.create_publisher(PoseStamped, 'mavros/setpoint_position/local', 10)
        self.mode_cli = self.create_client(SetMode, 'mavros/set_mode')
        self.arm_cli = self.create_client(CommandBool, 'mavros/cmd/arming')
        self.takeoff_cli = self.create_client(CommandTOL, 'mavros/cmd/takeoff')

        # Agent interface
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, 'agent/goto', self.on_goto, 10)
        self.create_subscription(Header, '/ground/heartbeat', self.on_ground_hb, 10)
        self.create_subscription(Int32, 'payload/kits_left', self.on_kits, latched)
        self.phase_pub = self.create_publisher(String, 'agent/phase', 10)
        self.world_pub = self.create_publisher(PoseStamped, 'agent/world_pose', 10)
        self.status_pub = self.create_publisher(DroneStatus, 'agent/status', 10)
        self.create_service(Trigger, 'agent/takeoff', self.srv_takeoff)
        self.create_service(Trigger, 'agent/rtl', self.srv_rtl)
        self.create_service(Trigger, 'agent/land', self.srv_land)

        self.create_timer(0.2, self.tick)
        self.create_timer(0.1, self.publish_setpoint)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(
            f'agent {self.id} ready: alt={self.alt} m, spawn=({self.spawn_e}, {self.spawn_n})')

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_phase(self, phase):
        if phase != self.phase:
            self.get_logger().info(f'{self.phase} -> {phase}')
            self.phase = phase

    def call_mode(self, mode):
        req = SetMode.Request()
        req.custom_mode = mode
        self.mode_cli.call_async(req)

    def current_q(self):
        if self.pose is None:
            return (0.0, 0.0, 0.0, 1.0)
        o = self.pose.pose.orientation
        return (o.x, o.y, o.z, o.w)

    def ground_ok(self):
        if self.last_ground_hb is None:
            return False
        return self.now() - self.last_ground_hb < max(self.ground_timeout, 3.0)

    # ---------- callbacks ----------
    def on_state(self, msg):
        prev = self.state
        self.state = msg
        # react to mode changes made outside the agent (ArduPilot failsafe, QGC)
        if self.phase in AIRBORNE and prev.mode != msg.mode:
            if msg.mode == 'RTL':
                self.get_logger().warn('autopilot switched to RTL')
                self.target = None
                self.set_phase('RETURNING')
            elif msg.mode == 'LAND':
                self.get_logger().warn('autopilot switched to LAND')
                self.target = None
                self.set_phase('LANDING')
        if prev.armed and not msg.armed and self.phase in AIRBORNE + ('RETURNING', 'LANDING'):
            self.target = None
            self.set_phase('LANDED')

    def on_pose(self, msg):
        self.pose = msg
        w = PoseStamped()
        w.header.stamp = msg.header.stamp
        w.header.frame_id = 'world'
        w.pose.position.x = msg.pose.position.x + self.spawn_e
        w.pose.position.y = msg.pose.position.y + self.spawn_n
        w.pose.position.z = msg.pose.position.z
        w.pose.orientation = msg.pose.orientation
        self.world_pub.publish(w)

    def on_battery(self, msg):
        p = msg.percentage
        if math.isfinite(p) and p >= 0.0:
            self.battery = p * 100.0 if p <= 1.0 else p

    def on_kits(self, msg):
        self.kits = msg.data

    def on_ground_hb(self, msg):
        if self.last_ground_hb is None:
            self.get_logger().info('ground station heard')
        self.last_ground_hb = self.now()

    def on_goto(self, msg):
        if self.phase not in ('HOLD', 'FLYING'):
            self.get_logger().warn(f'goto ignored in phase {self.phase}',
                                   throttle_duration_sec=5.0)
            return
        p, o = msg.pose.position, msg.pose.orientation
        z = p.z if p.z > 0.0 else self.alt
        if abs(o.x) + abs(o.y) + abs(o.z) + abs(o.w) < 1e-6:
            q = self.target[3] if self.target else geo.quat_from_yaw(geo.yaw_enu(self.current_q()))
        else:
            q = geo.quat_from_yaw(geo.yaw_enu((o.x, o.y, o.z, o.w)))
        self.target = (p.x - self.spawn_e, p.y - self.spawn_n, z, q)
        self.set_phase('FLYING')

    def srv_takeoff(self, request, response):
        if self.phase in ('IDLE', 'LANDED'):
            self.set_phase('TAKEOFF_REQ')
            response.success = True
            response.message = 'takeoff requested'
        else:
            response.success = False
            response.message = f'busy: {self.phase}'
        return response

    def srv_rtl(self, request, response):
        if self.phase in ('IDLE', 'LANDED', 'RTL_REQ', 'RETURNING'):
            response.success = False
            response.message = f'nothing to do in phase {self.phase}'
        else:
            self.set_phase('RTL_REQ')
            response.success = True
            response.message = 'rtl requested'
        return response

    def srv_land(self, request, response):
        if self.phase in AIRBORNE:
            self.set_phase('LAND_REQ')
            response.success = True
            response.message = 'land requested'
        else:
            response.success = False
            response.message = f'cannot land in phase {self.phase}'
        return response

    # ---------- periodic ----------
    def publish_status(self):
        self.phase_pub.publish(String(data=self.phase))
        s = DroneStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = 'world'
        s.drone_id = self.id
        s.phase = self.phase
        s.mode = self.state.mode
        s.connected = bool(self.state.connected)
        s.armed = bool(self.state.armed)
        if self.pose is not None:
            p = self.pose.pose.position
            s.position.x = p.x + self.spawn_e
            s.position.y = p.y + self.spawn_n
            s.position.z = p.z
            s.yaw_deg = float(geo.heading_deg(self.current_q()))
        s.battery_percent = float(self.battery)
        s.kits_left = int(self.kits)
        s.ground_link_ok = self.ground_ok()
        self.status_pub.publish(s)

    def publish_setpoint(self):
        if self.phase in ('HOLD', 'FLYING') and self.target is not None:
            m = PoseStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'map'
            m.pose.position.x = float(self.target[0])
            m.pose.position.y = float(self.target[1])
            m.pose.position.z = float(self.target[2])
            q = self.target[3]
            m.pose.orientation.x = float(q[0])
            m.pose.orientation.y = float(q[1])
            m.pose.orientation.z = float(q[2])
            m.pose.orientation.w = float(q[3])
            self.sp_pub.publish(m)

    def tick(self):
        t = self.now()

        # ground link watchdog (only after the ground was heard at least once)
        if (self.ground_timeout > 0.0 and self.last_ground_hb is not None
                and self.phase in AIRBORNE and t - self.last_ground_hb > self.ground_timeout):
            self.get_logger().error(
                f'no ground heartbeat for {t - self.last_ground_hb:.0f} s: returning to launch')
            self.set_phase('RTL_REQ')

        if self.phase == 'TAKEOFF_REQ':
            if not self.state.connected:
                return
            if self.state.mode != 'GUIDED':
                if t - self.last_call > 2.0:
                    self.call_mode('GUIDED')
                    self.last_call = t
                return
            if not self.state.armed:
                if t - self.last_call > 2.0:        # retries until pre-arm checks pass
                    self.get_logger().info('arming...', throttle_duration_sec=10.0)
                    req = CommandBool.Request()
                    req.value = True
                    self.arm_cli.call_async(req)
                    self.last_call = t
                return
            req = CommandTOL.Request()
            req.altitude = float(self.alt)
            self.takeoff_cli.call_async(req)
            self.takeoff_time = t
            self.set_phase('CLIMBING')

        elif self.phase == 'CLIMBING':
            if self.pose is None:
                return
            z = self.pose.pose.position.z
            if z >= self.alt - self.alt_tol:
                p = self.pose.pose.position
                self.target = (p.x, p.y, self.alt,
                               geo.quat_from_yaw(geo.yaw_enu(self.current_q())))
                self.set_phase('HOLD')
            elif z < 1.0 and not self.state.armed:
                self.get_logger().warn('disarmed before climbing: trying again')
                self.set_phase('TAKEOFF_REQ')
            elif z < 1.0 and t - self.takeoff_time > 6.0:
                req = CommandTOL.Request()           # takeoff did not start: resend
                req.altitude = float(self.alt)
                self.takeoff_cli.call_async(req)
                self.takeoff_time = t

        elif self.phase == 'RTL_REQ':
            if self.state.mode != 'RTL':
                if t - self.last_call > 1.0:
                    self.call_mode('RTL')
                    self.last_call = t
            else:
                self.target = None
                self.set_phase('RETURNING')

        elif self.phase == 'LAND_REQ':
            if self.state.mode != 'LAND':
                if t - self.last_call > 1.0:
                    self.call_mode('LAND')
                    self.last_call = t
            else:
                self.target = None
                self.set_phase('LANDING')

        elif self.phase in ('RETURNING', 'LANDING'):
            if not self.state.armed:
                self.set_phase('LANDED')


def main(args=None):
    rclpy.init(args=args)
    node = DroneAgent()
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
