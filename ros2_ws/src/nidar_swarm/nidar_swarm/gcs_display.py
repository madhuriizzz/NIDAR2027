#!/usr/bin/env python3
"""GCS display (ground): the supplementary operator screen, as a local web page.

Open http://localhost:8080 in a browser on the ground station. Works fully offline (no
map tiles, no internet). QGroundControl stays the central GCS; this page adds the
mission view. The operator can only: load the KML file, Start, Abort.

  subscribes  /fleet/status, /mission/status, /survivors, /mission/boundary, /<id>/lanes,
              /<id>/detector/annotated and /<id>/camera/image_compressed (video)
  publishes   /mission/load_kml (std_msgs/String) path of an uploaded file
  calls       /mission/start, /mission/abort
Parameters: drones, port (8080), data_dir (where uploaded KML files are saved)
"""
import json
import os
import threading
import time
import collections
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       qos_profile_sensor_data)
from geometry_msgs.msg import PolygonStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nidar_interfaces.msg import FleetStatus, MissionStatus, SurvivorArray
from nidar_swarm.gcs_page import PAGE


class Frame:
    def __init__(self):
        self.data = None
        self.count = 0
        self.t = 0.0
        self.cond = threading.Condition()


class GcsDisplay(Node):
    def __init__(self):
        super().__init__('gcs_display')
        self.declare_parameter('drones', ['uav1', 'uav2'])
        self.declare_parameter('port', 8080)
        self.declare_parameter('data_dir', os.path.expanduser('~/NIDAR2027/data'))
        self.ids = list(self.get_parameter('drones').value)
        self.port = int(self.get_parameter('port').value)
        self.data_dir = self.get_parameter('data_dir').value

        self.lock = threading.Lock()
        self.fleet = None
        self.fleet_t = 0.0
        self.mission = None
        self.survivors = []
        self.boundary = []
        self.lanes = {}
        self.trails = {i: collections.deque(maxlen=600) for i in self.ids}
        self.events = collections.deque(maxlen=40)
        self.last_action = ''
        self.prev_state = None
        self.prev_surv = {}
        self.prev_lost = set()
        self.actions = collections.deque()
        self.frames = {i: Frame() for i in self.ids}

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(FleetStatus, '/fleet/status', self.on_fleet, 10)
        self.create_subscription(MissionStatus, '/mission/status', self.on_mission, 10)
        self.create_subscription(SurvivorArray, '/survivors', self.on_survivors, latched)
        self.create_subscription(PolygonStamped, '/mission/boundary', self.on_boundary, latched)
        for i in self.ids:
            self.create_subscription(Path, f'/{i}/lanes', lambda m, i=i: self.on_lanes(i, m),
                                     latched)
            self.create_subscription(CompressedImage, f'/{i}/detector/annotated',
                                     lambda m, i=i: self.on_image(i, m, True),
                                     qos_profile_sensor_data)
            self.create_subscription(CompressedImage, f'/{i}/camera/image_compressed',
                                     lambda m, i=i: self.on_image(i, m, False),
                                     qos_profile_sensor_data)
        self.kml_pub = self.create_publisher(String, '/mission/load_kml', 10)
        self.start_cli = self.create_client(Trigger, '/mission/start')
        self.abort_cli = self.create_client(Trigger, '/mission/abort')
        self.create_timer(0.1, self.process_actions)
        self.annotated_t = {i: 0.0 for i in self.ids}

        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send(self, code, body, ctype='application/json'):
                if isinstance(body, str):
                    body = body.encode()
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    self.send(200, PAGE, 'text/html; charset=utf-8')
                elif self.path.startswith('/state'):
                    self.send(200, json.dumps(node.snapshot()))
                elif self.path == '/favicon.ico':
                    self.send(204, b'', 'image/x-icon')
                elif self.path.startswith('/video/'):
                    node.stream(self, self.path.split('/')[2].split('.')[0])
                else:
                    self.send(404, '{"error": "not found"}')

            def do_POST(self):
                n = int(self.headers.get('Content-Length') or 0)
                body = self.rfile.read(n) if n else b''
                if self.path == '/api/start':
                    node.actions.append(('start', None))
                    self.send(200, '{"ok": true, "message": "start sent"}')
                elif self.path == '/api/abort':
                    node.actions.append(('abort', None))
                    self.send(200, '{"ok": true, "message": "abort sent"}')
                elif self.path == '/api/kml':
                    ok, msg = node.save_kml(self.headers.get('X-Filename', 'boundary.kml'), body)
                    self.send(200 if ok else 400, json.dumps({'ok': ok, 'message': msg}))
                else:
                    self.send(404, '{"error": "not found"}')

        self.server = ThreadingHTTPServer(('0.0.0.0', self.port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'operator display on http://localhost:{self.port}')

    # ------------------------------------------------------------------ ROS side
    def now(self):
        return time.time()

    def event(self, text):
        self.events.appendleft(f'{time.strftime("%H:%M:%S")}  {text}')

    def on_fleet(self, msg):
        with self.lock:
            self.fleet = msg
            self.fleet_t = self.now()
            for s in msg.drones:
                tr = self.trails.get(s.drone_id)
                if tr is not None and s.position.z > 0.5:
                    p = (round(s.position.x, 1), round(s.position.y, 1))
                    if not tr or abs(tr[-1][0] - p[0]) + abs(tr[-1][1] - p[1]) > 1.0:
                        tr.append(p)
            lost = set(msg.lost)
            for i in lost - self.prev_lost:
                self.event(f'{i} LOST')
            for i in self.prev_lost - lost:
                self.event(f'{i} online')
            self.prev_lost = lost

    def on_mission(self, msg):
        with self.lock:
            self.mission = msg
            if msg.state != self.prev_state:
                self.event(f'mission {msg.state}')
                self.prev_state = msg.state

    def on_survivors(self, msg):
        with self.lock:
            self.survivors = list(msg.survivors)
            for s in msg.survivors:
                if self.prev_surv.get(s.id) != s.status:
                    extra = f' by {s.assigned_to}' if s.assigned_to else ''
                    self.event(f'survivor #{s.id} {s.status}{extra}')
                    self.prev_surv[s.id] = s.status

    def on_boundary(self, msg):
        with self.lock:
            self.boundary = [(p.x, p.y) for p in msg.polygon.points]
            self.event(f'boundary loaded, {len(self.boundary)} corners')

    def on_lanes(self, i, msg):
        with self.lock:
            self.lanes[i] = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_image(self, i, msg, annotated):
        t = self.now()
        if annotated:
            self.annotated_t[i] = t
        elif t - self.annotated_t[i] < 2.0:
            return                     # prefer the annotated stream while it is coming
        f = self.frames[i]
        with f.cond:
            f.data = bytes(msg.data)
            f.count += 1
            f.t = t
            f.cond.notify_all()

    def process_actions(self):
        while self.actions:
            what, arg = self.actions.popleft()
            cli = self.start_cli if what == 'start' else self.abort_cli
            if not cli.service_is_ready():
                with self.lock:
                    self.last_action = f'{what}: service not available'
                    self.event(self.last_action)
                continue
            fut = cli.call_async(Trigger.Request())
            fut.add_done_callback(lambda f, w=what: self.on_action_done(w, f))
            with self.lock:
                self.event(f'operator: {what.upper()}')

    def on_action_done(self, what, fut):
        r = fut.result()
        with self.lock:
            self.last_action = f'{what}: {r.message if r else "no reply"}'
            self.event(self.last_action)

    def save_kml(self, name, body):
        name = os.path.basename(name)
        if not name.lower().endswith(('.kml', '.kmz')) or not body:
            return False, 'choose a .kml or .kmz file'
        os.makedirs(self.data_dir, exist_ok=True)
        path = os.path.join(self.data_dir, time.strftime('uploaded_%Y%m%d_%H%M%S_') + name)
        with open(path, 'wb') as f:
            f.write(body)
        self.kml_pub.publish(String(data=path))
        with self.lock:
            self.event(f'operator: loaded {name}')
        return True, f'saved as {path}'

    # ------------------------------------------------------------------ HTTP side
    def snapshot(self):
        with self.lock:
            now = self.now()
            drones = []
            st = {s.drone_id: s for s in (self.fleet.drones if self.fleet else [])}
            lost = set(self.fleet.lost) if self.fleet else set(self.ids)
            for i in self.ids:
                s = st.get(i)
                d = {'id': i, 'lost': i in lost, 'trail': list(self.trails[i])}
                if s is not None:
                    d.update(phase=s.phase, mode=s.mode, connected=s.connected, armed=s.armed,
                             x=s.position.x, y=s.position.y, z=s.position.z, yaw=s.yaw_deg,
                             battery=s.battery_percent, kits=s.kits_left,
                             link=s.ground_link_ok)
                f = self.frames[i]
                d['video_age'] = round(now - f.t, 1) if f.data else None
                drones.append(d)
            m = self.mission
            mission = None
            if m is not None:
                mission = dict(state=m.state, elapsed=m.elapsed_s, coverage=m.coverage_percent,
                               found=m.survivors_found, confirmed=m.survivors_confirmed,
                               delivered=m.kits_delivered, kits_left=m.kits_left,
                               message=m.message,
                               tasks=dict(zip(m.drone_ids, m.drone_tasks)),
                               progress=dict(zip(m.drone_ids,
                                                 [float(p) for p in m.drone_progress])))
            surv = [dict(id=s.id, x=s.position.x, y=s.position.y, std=s.position_std,
                         n=s.sightings, status=s.status, assigned=s.assigned_to,
                         drop=[s.drop_position.x, s.drop_position.y]
                         if s.status == 'DELIVERED' else None)
                    for s in self.survivors]
            return dict(time=now, fleet_age=round(now - self.fleet_t, 1) if self.fleet else None,
                        mission=mission, drones=drones, survivors=surv,
                        boundary=self.boundary, lanes=self.lanes,
                        events=list(self.events), last_action=self.last_action)

    def stream(self, handler, i):
        f = self.frames.get(i)
        if f is None:
            handler.send(404, '{"error": "no such drone"}')
            return
        handler.send_response(200)
        handler.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        handler.send_header('Cache-Control', 'no-store')
        handler.end_headers()
        last = -1
        try:
            while rclpy.ok():
                with f.cond:
                    if f.count == last:
                        f.cond.wait(timeout=2.0)
                    if f.data is None or f.count == last:
                        continue
                    data, last = f.data, f.count
                handler.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                    + str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
        except (BrokenPipeError, ConnectionResetError):
            pass

    def shutdown(self):
        self.server.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = GcsDisplay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
