#!/usr/bin/env python3
"""Scorer (simulation only): scores the mission against gazebo/survivors_truth.json.

Uses the rulebook points: geotag 25 each, kit within 1/2/3 m 20/14/8 each,
completion within 15 min 50. A survivor counts as correctly geotagged if a registry
survivor lies within 'geotag_tol' metres (the real tolerance is not published yet).
  subscribes  /survivors, /mission/status
  writes      a table to the log every 'report_every' s, and when the mission ends
              a JSON file to 'log_dir'
"""
import json
import math
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nidar_interfaces.msg import SurvivorArray, MissionStatus


def score(truth, survivors, geotag_tol, elapsed=None, complete=False):
    """truth: [(id, x, y)], survivors: [dict id x y status drop]. Returns a result dict."""
    pairs = []
    for t in truth:
        for s in survivors:
            pairs.append((math.hypot(t[1] - s['x'], t[2] - s['y']), t[0], s['id']))
    pairs.sort()
    used_t, used_s, match = set(), set(), {}
    for d, tid, sid in pairs:
        if d > geotag_tol or tid in used_t or sid in used_s:
            continue
        used_t.add(tid)
        used_s.add(sid)
        match[tid] = (sid, d)
    by_id = {s['id']: s for s in survivors}
    rows, geo_pts, kit_pts = [], 0, 0
    for tid, tx, ty in truth:
        row = dict(truth_id=tid, east=tx, north=ty, registry_id=None, geotag_err=None,
                   kit_err=None, points=0)
        if tid in match:
            sid, d = match[tid]
            row.update(registry_id=sid, geotag_err=round(d, 2))
            row['points'] += 25
            geo_pts += 25
            s = by_id[sid]
            if s.get('drop') is not None:
                k = math.hypot(s['drop'][0] - tx, s['drop'][1] - ty)
                row['kit_err'] = round(k, 2)
                p = 20 if k <= 1.0 else 14 if k <= 2.0 else 8 if k <= 3.0 else 0
                row['points'] += p
                kit_pts += p
        rows.append(row)
    false_pos = [s['id'] for s in survivors if s['id'] not in used_s and s['status'] != 'DETECTED']
    time_pts = 50 if complete and elapsed is not None and elapsed <= 900.0 else 0
    return dict(rows=rows, geotag_points=geo_pts, kit_points=kit_pts, time_points=time_pts,
                total=geo_pts + kit_pts + time_pts, false_positives=false_pos,
                found=len(match), elapsed=elapsed, complete=complete)


class Scorer(Node):
    def __init__(self):
        super().__init__('scorer')
        self.declare_parameter('truth_path',
                               os.path.expanduser('~/NIDAR2027/gazebo/survivors_truth.json'))
        self.declare_parameter('geotag_tol', 5.0)
        self.declare_parameter('report_every', 30.0)
        self.declare_parameter('log_dir', os.path.expanduser('~/NIDAR2027/logs'))
        path = self.get_parameter('truth_path').value
        self.tol = float(self.get_parameter('geotag_tol').value)
        self.log_dir = self.get_parameter('log_dir').value
        with open(path) as f:
            t = json.load(f)
        self.truth = [(s['id'], float(s['east']), float(s['north'])) for s in t['survivors']]
        self.survivors = []
        self.mission = None
        self.written = False
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(SurvivorArray, '/survivors', self.on_survivors, latched)
        self.create_subscription(MissionStatus, '/mission/status', self.on_mission, 10)
        self.create_timer(float(self.get_parameter('report_every').value), self.report)
        self.get_logger().info(f'scoring against {len(self.truth)} survivors from {path}')

    def on_survivors(self, msg):
        self.survivors = [dict(id=s.id, x=s.position.x, y=s.position.y, status=s.status,
                               drop=[s.drop_position.x, s.drop_position.y]
                               if s.status == 'DELIVERED' else None)
                          for s in msg.survivors]

    def on_mission(self, msg):
        self.mission = msg
        if msg.state in ('COMPLETE', 'ABORTED') and not self.written:
            self.written = True
            self.report(final=True)

    def result(self):
        m = self.mission
        return score(self.truth, self.survivors, self.tol,
                     m.elapsed_s if m else None, bool(m and m.state == 'COMPLETE'))

    def report(self, final=False):
        r = self.result()
        lines = ['truth  east  north | reg  geotag_err  kit_err | pts']
        for row in r['rows']:
            ge = '-' if row['geotag_err'] is None else '%.2f' % row['geotag_err']
            ke = '-' if row['kit_err'] is None else '%.2f' % row['kit_err']
            lines.append(f"{row['truth_id']:5d} {row['east']:5.0f} {row['north']:6.0f} | "
                         f"{str(row['registry_id'] or '-'):>3}  {ge:>10}  {ke:>7} | "
                         f"{row['points']:3d}")
        lines.append(f"found {r['found']}/{len(self.truth)}, geotag {r['geotag_points']}, "
                     f"kits {r['kit_points']}, time {r['time_points']}, "
                     f"TOTAL {r['total']} of 500, false positives {r['false_positives']}")
        self.get_logger().info(('FINAL SCORE\n' if final else 'score so far\n') + '\n'.join(lines))
        if final:
            os.makedirs(self.log_dir, exist_ok=True)
            path = os.path.join(self.log_dir, time.strftime('score_%Y%m%d_%H%M%S.json'))
            with open(path, 'w') as f:
                json.dump(r, f, indent=2)
            self.get_logger().info(f'score written to {path}')


def main(args=None):
    rclpy.init(args=args)
    node = Scorer()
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
