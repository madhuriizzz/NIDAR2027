#!/usr/bin/env python3
"""Mission manager (ground): runs the whole RescueSwarm mission.

Each drone: take off -> sweep its lanes -> (interrupted whenever it is given a survivor:
fly over it, descend, settle, release a kit, climb, resume the sweep) -> when nothing
is left, fly over its own spawn point -> land (one drone at a time).

  subscribes  /fleet/status, /survivors, /<id>/lanes, /mission/aborted
  publishes   /<id>/agent/goto, /survivors/update, /mission/status (~2 Hz)
  calls       /<id>/agent/takeoff, /<id>/agent/land, /<id>/payload/release
  service     /mission/start (Trigger) the operator's start command
Allocation is central: a CONFIRMED survivor goes to the nearest drone that is sweeping
or waiting in the air, has a kit, and is not already delivering.
Rules: recall everyone at 'time_limit_s'; a drone below 'low_battery' percent goes home.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from nidar_interfaces.msg import FleetStatus, SurvivorArray, SurvivorUpdate, MissionStatus

WORKING = ('SWEEP', 'WAIT_AIR')
DELIVERING = ('DELIVER_GOTO', 'DELIVER_DESCEND', 'DELIVER_SETTLE', 'DELIVER_RELEASE',
              'DELIVER_CLIMB')
AIRBORNE_TASKS = WORKING + DELIVERING + ('RETURN',)


class Drone:
    def __init__(self, did, home):
        self.id = did
        self.home = home                 # (x, y) spawn point in the world frame
        self.lanes = []                  # [(x, y)]
        self.lane_q = (0.0, 0.0, 0.0, 0.0)
        self.alt = 10.0
        self.wp = 0
        self.task = 'WAIT'
        self.task_t = 0.0
        self.status = None               # latest DroneStatus
        self.lost = False
        self.survivor = None             # survivor id being delivered
        self.assign_t = 0.0
        self.last_goto = 0.0
        self.goto_target = None
        self.release_future = None
        self.land_called = 0.0
        self.takeoff_called = 0.0
        self.delivered = 0
        self.settle_t = 0.0

    @property
    def pos(self):
        if self.status is None:
            return None
        p = self.status.position
        return (p.x, p.y, p.z)

    @property
    def phase(self):
        return self.status.phase if self.status else '?'

    @property
    def kits(self):
        return self.status.kits_left if self.status else -1


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.declare_parameter('drones', ['uav1', 'uav2'])
        self.declare_parameter('homes', [-0.9, 0.0, 0.9, 0.0])   # east, north per drone
        self.declare_parameter('auto_start', False)
        self.declare_parameter('drop_alt', 4.0)
        self.declare_parameter('sweep_tol', 3.0)
        self.declare_parameter('arrive_tol', 1.5)
        self.declare_parameter('drop_tol', 0.6)
        self.declare_parameter('settle_s', 3.0)
        self.declare_parameter('deliver_timeout_s', 120.0)
        self.declare_parameter('separation_m', 12.0)
        self.declare_parameter('time_limit_s', 1500.0)     # recall at 25 min (limit 30)
        self.declare_parameter('bonus_time_s', 900.0)      # 15 min bonus mark
        self.declare_parameter('low_battery', 25.0)
        self.declare_parameter('wait_for_others', True)    # finished drones wait in the air
        self.declare_parameter('fleet_timeout', 3.0)       # no /fleet/status this long: all lost

        def g(name):
            return self.get_parameter(name).value
        ids = list(g('drones'))
        homes = [float(v) for v in g('homes')]
        if len(homes) != 2 * len(ids):
            raise ValueError('homes needs east, north for every drone')
        self.auto_start = bool(g('auto_start'))
        self.drop_alt = float(g('drop_alt'))
        self.sweep_tol = float(g('sweep_tol'))
        self.arrive_tol = float(g('arrive_tol'))
        self.drop_tol = float(g('drop_tol'))
        self.settle_s = float(g('settle_s'))
        self.deliver_timeout = float(g('deliver_timeout_s'))
        self.sep = float(g('separation_m'))
        self.time_limit = float(g('time_limit_s'))
        self.bonus_time = float(g('bonus_time_s'))
        self.low_battery = float(g('low_battery'))
        self.wait_for_others = bool(g('wait_for_others'))
        self.fleet_timeout = float(g('fleet_timeout'))
        self.fleet_t = None
        self.fleet_stale = False

        self.drones = {}
        for k, did in enumerate(ids):
            self.drones[did] = Drone(did, (homes[2 * k], homes[2 * k + 1]))
        self.state = 'WAITING'
        self.t0 = None
        self.t_end = None
        self.survivors = {}              # id -> Survivor msg (latest from the registry)
        self.done = set()                # survivors delivered or given up
        self.message = ''
        self.recalled = False
        self.bonus_logged = False

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goto_pub, self.takeoff_cli, self.land_cli, self.release_cli = {}, {}, {}, {}
        for did in ids:
            self.goto_pub[did] = self.create_publisher(PoseStamped, f'/{did}/agent/goto', 10)
            self.takeoff_cli[did] = self.create_client(Trigger, f'/{did}/agent/takeoff')
            self.land_cli[did] = self.create_client(Trigger, f'/{did}/agent/land')
            self.release_cli[did] = self.create_client(Trigger, f'/{did}/payload/release')
            self.create_subscription(Path, f'/{did}/lanes',
                                     lambda m, d=did: self.on_lanes(d, m), latched)
        self.create_subscription(FleetStatus, '/fleet/status', self.on_fleet, 10)
        self.create_subscription(SurvivorArray, '/survivors', self.on_survivors, latched)
        self.create_subscription(Bool, '/mission/aborted', self.on_aborted, latched)
        self.update_pub = self.create_publisher(SurvivorUpdate, '/survivors/update', 10)
        self.status_pub = self.create_publisher(MissionStatus, '/mission/status', 10)
        self.create_service(Trigger, '/mission/start', self.srv_start)
        self.create_timer(0.2, self.tick)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(f'mission manager for {ids}, waiting for lanes and drones')

    # ------------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        if self.t0 is None:
            return 0.0
        return (self.t_end or self.now()) - self.t0

    def log(self, text, level='info'):
        stamp = f'[{self.elapsed():6.1f} s] ' if self.t0 is not None else ''
        getattr(self.get_logger(), level)(stamp + text)

    def set_task(self, d, task):
        if d.task != task:
            self.log(f'{d.id}: {d.task} -> {task}')
            d.task = task
            d.task_t = self.now()
            d.goto_target = None

    def goto(self, d, x, y, z=0.0, q=(0.0, 0.0, 0.0, 0.0), every=2.0):
        """Send a goto, again if the target changed or 'every' seconds passed."""
        tgt = (round(x, 2), round(y, 2), round(z, 2), q)
        t = self.now()
        if tgt == d.goto_target and t - d.last_goto < every:
            return
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.x, m.pose.orientation.y = float(q[0]), float(q[1])
        m.pose.orientation.z, m.pose.orientation.w = float(q[2]), float(q[3])
        self.goto_pub[d.id].publish(m)
        d.goto_target = tgt
        d.last_goto = t

    @staticmethod
    def dist_xy(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def send_update(self, sid, status, drone='', drop=None):
        u = SurvivorUpdate()
        u.id = int(sid)
        u.status = status
        u.drone_id = drone
        if drop is not None:
            u.drop_position.x = float(drop[0])
            u.drop_position.y = float(drop[1])
        self.update_pub.publish(u)

    def survivor_xy(self, sid):
        s = self.survivors.get(sid)
        return None if s is None else (s.position.x, s.position.y)

    def release_assignment(self, d, status='CONFIRMED'):
        if d.survivor is not None:
            self.log(f'{d.id}: gives up survivor #{d.survivor} ({status})', 'warn')
            self.send_update(d.survivor, status)
            if status == 'FAILED':
                self.done.add(d.survivor)
            d.survivor = None
            d.release_future = None

    # ------------------------------------------------------------------ inputs
    def on_lanes(self, did, msg):
        d = self.drones[did]
        if self.state not in ('WAITING', 'READY'):
            return
        d.lanes = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if msg.poses:
            o = msg.poses[0].pose.orientation
            d.lane_q = (o.x, o.y, o.z, o.w)
            d.alt = msg.poses[0].pose.position.z
        self.get_logger().info(f'{did}: {len(d.lanes)} sweep waypoints at {d.alt:.0f} m')

    def on_fleet(self, msg):
        self.fleet_t = self.now()
        if self.fleet_stale:
            self.fleet_stale = False
            self.log('fleet status is back')
        for s in msg.drones:
            if s.drone_id in self.drones:
                self.drones[s.drone_id].status = s
        for did, d in self.drones.items():
            # no status, or its agent has lost the autopilot: it cannot be commanded
            d.lost = did in msg.lost or (d.status is not None and not d.status.connected)

    def on_survivors(self, msg):
        for s in msg.survivors:
            self.survivors[s.id] = s

    def on_aborted(self, msg):
        if msg.data and self.state != 'ABORTED':
            self.state = 'ABORTED'
            self.t_end = self.now() if self.t0 is not None else None
            self.message = 'aborted by the operator'
            self.log('MISSION ABORTED: drones are returning to launch', 'error')

    def srv_start(self, request, response):
        if self.state == 'READY':
            self.start()
            response.success = True
            response.message = 'mission started'
        else:
            response.success = False
            response.message = f'not ready ({self.state}): {self.message}'
        return response

    # ------------------------------------------------------------------ main loop
    def readiness(self):
        missing = []
        for d in self.drones.values():
            if not d.lanes:
                missing.append(f'{d.id} has no lanes (boundary loaded?)')
            elif d.status is None:
                missing.append(f'{d.id} not reporting')
            elif not d.status.connected:
                missing.append(f'{d.id} autopilot not connected')
            elif d.lost:
                missing.append(f'{d.id} not reporting')
            elif d.phase not in ('IDLE', 'LANDED'):
                missing.append(f'{d.id} is {d.phase}')
        return missing

    def start(self):
        self.t0 = self.now()
        self.state = 'RUNNING'
        self.message = 'mission running'
        self.log('MISSION START')
        for d in self.drones.values():
            d.takeoff_called = self.now()
            self.takeoff_cli[d.id].call_async(Trigger.Request())
            self.set_task(d, 'TAKEOFF')

    def check_fleet(self):
        """Without /fleet/status (fleet_manager down) nobody's state is known: all lost."""
        if self.fleet_t is None:
            return
        if self.now() - self.fleet_t > self.fleet_timeout:
            if not self.fleet_stale:
                self.fleet_stale = True
                self.log('no /fleet/status: every drone counts as lost '
                         '(drones return by themselves when the ground heartbeat stops)', 'error')
            for d in self.drones.values():
                d.lost = True

    def tick(self):
        self.check_fleet()
        if self.state == 'WAITING':
            missing = self.readiness()
            self.message = '; '.join(missing) if missing else 'ready'
            if not missing:
                self.state = 'READY'
                self.log('READY: call /mission/start (or press Start on the display)')
            return
        if self.state == 'READY':
            missing = self.readiness()
            if missing:
                self.state = 'WAITING'
                self.message = '; '.join(missing)
                return
            if self.auto_start:
                self.start()
            return
        if self.state not in ('RUNNING', 'RETURNING'):
            return

        t = self.elapsed()
        if not self.bonus_logged and t > self.bonus_time:
            self.bonus_logged = True
            self.log('15-minute bonus mark passed', 'warn')
        if not self.recalled and t > self.time_limit:
            self.recalled = True
            self.state = 'RETURNING'
            self.message = 'time limit: everyone returns'
            self.log('TIME LIMIT: recalling all drones', 'warn')
            for d in self.drones.values():
                if d.task in AIRBORNE_TASKS and d.task != 'RETURN':
                    self.release_assignment(d)
                    self.set_task(d, 'RETURN')

        self.assign()
        for d in self.drones.values():
            self.step(d)

        if all(d.task == 'LOST' for d in self.drones.values()):
            self.message = 'no drone reporting'
        elif all(d.task in ('LANDED', 'LOST') for d in self.drones.values()):
            self.state = 'COMPLETE'
            self.t_end = self.now()
            delivered = sum(d.delivered for d in self.drones.values())
            lost = [d.id for d in self.drones.values() if d.task == 'LOST']
            self.message = f'complete: {delivered} kits delivered' + (
                f', LOST: {", ".join(lost)}' if lost else '')
            self.log(f'MISSION COMPLETE in {self.elapsed():.0f} s '
                     f'({self.elapsed() / 60:.1f} min), {delivered} kits delivered, '
                     f'{len(self.confirmed())} survivors confirmed')
        elif self.state == 'RUNNING' and all(
                d.task in ('RETURN', 'LANDING', 'LANDED', 'LOST', 'EXTERNAL')
                for d in self.drones.values()):
            self.state = 'RETURNING'
            self.message = 'returning to the pad'

    def confirmed(self):
        return [s for s in self.survivors.values() if s.status != 'DETECTED']

    def waiting_survivors(self):
        """Confirmed survivors nobody is delivering to yet."""
        busy = {d.survivor for d in self.drones.values() if d.survivor is not None}
        return [s for s in sorted(self.survivors.values(), key=lambda s: s.id)
                if s.status in ('CONFIRMED', 'ASSIGNED') and s.id not in busy
                and s.id not in self.done]

    def assign(self):
        if self.state != 'RUNNING':
            return
        for s in self.waiting_survivors():
            best, bd = None, float('inf')
            for d in self.drones.values():
                if d.task not in WORKING or d.survivor is not None or d.lost:
                    continue
                if d.kits == 0 or d.pos is None:
                    continue
                dist = self.dist_xy(d.pos, (s.position.x, s.position.y))
                if dist < bd:
                    best, bd = d, dist
            if best is None:
                return
            best.survivor = s.id
            best.assign_t = self.now()
            self.send_update(s.id, 'ASSIGNED', best.id)
            self.log(f'survivor #{s.id} -> {best.id} ({bd:.0f} m away)')

    def blocking_drone(self, d, xy):
        """Another airborne drone within separation_m of xy, flying in the height band this
        drone would descend through (drop_alt .. its altitude). Lower drones go first, so two
        drones can never wait for each other."""
        lo, hi = self.drop_alt - 1.0, (d.pos[2] if d.pos else d.alt) + 1.0
        for o in self.drones.values():
            if o is d or o.pos is None or o.task in ('LANDED', 'LOST', 'WAIT', 'TAKEOFF'):
                continue
            if self.dist_xy(o.pos, xy) < self.sep and lo <= o.pos[2] <= hi:
                if abs(o.pos[2] - (d.pos[2] if d.pos else d.alt)) < 0.5 and o.id > d.id:
                    continue             # same height: the first drone in the list goes first
                return o
        return None

    def step(self, d):
        t = self.now()
        # things that override the plan
        if d.task not in ('LANDED', 'LOST') and d.lost:
            self.release_assignment(d)
            self.set_task(d, 'LOST')
            self.log(f'{d.id} lost: ArduPilot/agent failsafe takes over', 'error')
            return
        if d.task == 'LOST':
            if not d.lost and d.phase == 'LANDED':
                self.set_task(d, 'LANDED')
            return
        if d.task in AIRBORNE_TASKS + ('LANDING',) and d.phase in ('RETURNING', 'RTL_REQ'):
            self.release_assignment(d)
            self.set_task(d, 'EXTERNAL')          # RTL by failsafe, watchdog or QGC
        if d.task == 'EXTERNAL':
            if d.phase == 'LANDED':
                self.set_task(d, 'LANDED')
            return
        if (d.task in WORKING + ('DELIVER_GOTO',) and d.status is not None
                and 0.0 <= d.status.battery_percent < self.low_battery):
            self.log(f'{d.id}: battery {d.status.battery_percent:.0f}% -> home', 'warn')
            self.release_assignment(d)
            self.set_task(d, 'RETURN')
        if d.survivor is not None and d.task in DELIVERING and d.task != 'DELIVER_RELEASE' \
                and t - d.assign_t > self.deliver_timeout:
            self.release_assignment(d, 'FAILED')
            self.set_task(d, 'DELIVER_CLIMB')

        pos = d.pos
        if d.task == 'TAKEOFF':
            if d.phase == 'HOLD':
                self.set_task(d, 'SWEEP')
            elif d.phase in ('IDLE', 'LANDED') and t - d.takeoff_called > 15.0:
                d.takeoff_called = t
                self.takeoff_cli[d.id].call_async(Trigger.Request())
            return

        if d.task == 'SWEEP':
            if d.survivor is not None:
                self.set_task(d, 'DELIVER_GOTO')
                return
            while (d.wp < len(d.lanes) and pos
                   and self.dist_xy(pos, d.lanes[d.wp]) < self.sweep_tol):
                d.wp += 1
            if d.wp >= len(d.lanes):
                self.log(f'{d.id}: sweep finished')
                self.set_task(d, 'WAIT_AIR')
                return
            x, y = d.lanes[d.wp]
            self.goto(d, x, y, d.alt, d.lane_q)
            return

        if d.task == 'WAIT_AIR':
            if d.survivor is not None:
                self.set_task(d, 'DELIVER_GOTO')
                return
            pending = self.waiting_survivors()
            others_sweeping = any(o.task in ('TAKEOFF', 'SWEEP') or o.task in DELIVERING
                                  for o in self.drones.values() if o is not d)
            can_help = d.kits != 0
            if not can_help or (not pending and not (self.wait_for_others and others_sweeping)):
                self.set_task(d, 'RETURN')
            elif pos and d.goto_target is None:
                self.goto(d, pos[0], pos[1], d.alt)          # hover where the sweep ended
            return

        if d.task in DELIVERING and d.task != 'DELIVER_CLIMB':
            xy = self.survivor_xy(d.survivor)
            if xy is None:
                self.release_assignment(d)
                self.set_task(d, 'DELIVER_CLIMB')
                return

        if d.task == 'DELIVER_GOTO':
            self.goto(d, xy[0], xy[1], d.alt, every=1.0)
            if pos and self.dist_xy(pos, xy) < self.arrive_tol:
                o = self.blocking_drone(d, xy)
                if o is not None:
                    self.get_logger().warn(
                        f'{d.id}: waiting to descend, {o.id} is within {self.sep:.0f} m below it',
                        throttle_duration_sec=5.0)
                    return
                self.set_task(d, 'DELIVER_DESCEND')
            return

        if d.task == 'DELIVER_DESCEND':
            self.goto(d, xy[0], xy[1], self.drop_alt, every=1.0)
            if pos and abs(pos[2] - self.drop_alt) < 0.5 and self.dist_xy(pos, xy) < 1.0:
                self.set_task(d, 'DELIVER_SETTLE')
            return

        if d.task == 'DELIVER_SETTLE':
            self.goto(d, xy[0], xy[1], self.drop_alt, every=1.0)   # follows refinements
            waited = t - d.task_t
            close = pos and self.dist_xy(pos, xy) < self.drop_tol
            if waited >= self.settle_s and (close or waited > 4 * self.settle_s):
                if not close:
                    self.log(f'{d.id}: releasing {self.dist_xy(pos, xy):.1f} m off target', 'warn')
                if not self.release_cli[d.id].service_is_ready():
                    self.log(f'{d.id}: payload/release not available', 'error')
                    self.release_assignment(d, 'FAILED')
                    self.set_task(d, 'DELIVER_CLIMB')
                    return
                d.release_future = self.release_cli[d.id].call_async(Trigger.Request())
                self.set_task(d, 'DELIVER_RELEASE')
            return

        if d.task == 'DELIVER_RELEASE':
            f = d.release_future
            if f is None:
                self.set_task(d, 'DELIVER_CLIMB')
                return
            if not f.done():
                if t - d.task_t > 5.0:
                    self.release_assignment(d, 'FAILED')
                    self.set_task(d, 'DELIVER_CLIMB')
                return
            res = f.result()
            d.release_future = None
            if res is not None and res.success:
                drop = (pos[0], pos[1]) if pos else xy
                err = self.dist_xy(drop, xy)
                self.send_update(d.survivor, 'DELIVERED', d.id, drop)
                self.done.add(d.survivor)
                d.delivered += 1
                self.log(f'{d.id}: kit delivered to survivor #{d.survivor} '
                         f'({err:.2f} m from the estimate)')
                d.survivor = None
            else:
                self.log(f'{d.id}: release failed: {res.message if res else "no reply"}', 'error')
                self.release_assignment(d)
            self.set_task(d, 'DELIVER_CLIMB')
            return

        if d.task == 'DELIVER_CLIMB':
            if pos:
                if d.goto_target is None:
                    self.goto(d, pos[0], pos[1], d.alt)      # straight up
                if pos[2] > d.alt - 1.0:
                    if self.recalled:
                        self.set_task(d, 'RETURN')
                    else:
                        self.set_task(d, 'SWEEP' if d.wp < len(d.lanes) else 'WAIT_AIR')
            return

        if d.task == 'RETURN':
            hx, hy = d.home
            self.goto(d, hx, hy, d.alt)
            if pos and self.dist_xy(pos, d.home) < self.arrive_tol:
                if any(o.task == 'LANDING' for o in self.drones.values() if o is not d):
                    return                                 # one drone lands at a time
                d.land_called = t
                self.land_cli[d.id].call_async(Trigger.Request())
                self.set_task(d, 'LANDING')
            return

        if d.task == 'LANDING':
            if d.phase == 'LANDED':
                self.set_task(d, 'LANDED')
            elif d.phase in ('HOLD', 'FLYING') and t - d.land_called > 5.0:
                d.land_called = t
                self.land_cli[d.id].call_async(Trigger.Request())
            return

    # ------------------------------------------------------------------ output
    def task_text(self, d):
        if d.task == 'SWEEP':
            return f'SWEEP {d.wp}/{len(d.lanes)}'
        if d.task in DELIVERING:
            return f'{d.task.replace("DELIVER_", "DELIVER ")} #{d.survivor}' \
                if d.survivor is not None else d.task.replace('_', ' ')
        return d.task.replace('_', ' ')

    def publish_status(self):
        m = MissionStatus()
        m.header.stamp = self.get_clock().now().to_msg()
        m.state = self.state
        m.elapsed_s = float(self.elapsed())
        total = sum(len(d.lanes) for d in self.drones.values())
        done = sum(min(d.wp, len(d.lanes)) for d in self.drones.values())
        m.coverage_percent = float(100.0 * done / total) if total else 0.0
        m.survivors_found = len(self.survivors)
        m.survivors_confirmed = len(self.confirmed())
        m.kits_delivered = sum(d.delivered for d in self.drones.values())
        m.kits_left = sum(max(d.kits, 0) for d in self.drones.values())
        m.drone_ids = list(self.drones)
        m.drone_tasks = [self.task_text(d) for d in self.drones.values()]
        m.drone_progress = [float(d.wp / len(d.lanes)) if d.lanes else 0.0
                            for d in self.drones.values()]
        m.message = self.message
        self.status_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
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
