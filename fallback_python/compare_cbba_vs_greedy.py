"""
2-drone mission simulation: CBBA vs greedy (detector keeps the job) assignment.
Both share the same flight/search model, only the allocation differs.

Run: python3 compare_cbba_vs_greedy.py
"""
import math, random, statistics
from cbba import CBBAAgent, exchange

AREA_W, AREA_H, N, SURV = 400, 250, 2, 10
DET_R, SPEED, SWATH, KITS, SERVICE, TMAX = 15, 5.0, 20, 5, 8, 1800


def dist(a, b): return math.hypot(a[0] - b[0], a[1] - b[1])


def lawnmower(x0, x1, y0, y1):
    n = math.ceil((y1 - y0) / SWATH)          # passes needed
    gap = (y1 - y0) / n                       # even spacing, covers both edges
    path = []
    for k in range(n):
        y = y0 + gap * (k + 0.5)
        path += [(x0, y), (x1, y)] if k % 2 == 0 else [(x1, y), (x0, y)]
    return path


class Drone:
    def __init__(self, i, path):
        self.id, self.path, self.idx = i, path, 0
        self.pos, self.kits, self.queue = path[0], KITS, []
        self.serving, self.left, self.flown = None, 0, 0.0
        self.resume = None            # where we left the search path

    def move(self, tgt):
        d = dist(self.pos, tgt)
        step = min(SPEED, d)
        if d > 0:
            self.pos = (self.pos[0] + (tgt[0]-self.pos[0]) / d * step,
                        self.pos[1] + (tgt[1]-self.pos[1]) / d * step)
        self.flown += step


def run(method, surv, seed, drop=0.0):
    rng = random.Random(seed)
    w = AREA_W / N
    drones = [Drone(i, lawnmower(i*w, (i+1)*w, 0, AREA_H)) for i in range(N)]
    agents = [CBBAAgent(i, N, KITS) for i in range(N)] if method == "cbba" else None
    found, delivered, pending, wasted = set(), set(), [], 0
    for t in range(TMAX):
        for d in drones:                                   # detection
            for sid, sp in surv.items():
                if sid not in found and dist(d.pos, sp) <= DET_R:
                    found.add(sid)
                    if agents: agents[d.id].add_task(sid, sp)
                    else: pending.append((sid, d.id))
        if method == "greedy":                             # greedy allocation
            for sid, det in list(pending):
                spare = [x for x in drones if x.kits - len(x.queue) > 0]
                if not spare: continue
                pick = drones[det] if drones[det] in spare else min(
                    spare, key=lambda x: dist(x.pos, surv[sid]))
                pick.queue.append(sid); pending.remove((sid, det))
        else:                                              # CBBA allocation
            for a, d in zip(agents, drones):
                a.pos, a.max_tasks = d.pos, d.kits
            exchange(agents, float(t), drop, rng)
            for a, d in zip(agents, drones):
                d.queue = [x for x in a.path if x not in delivered]
        for d in drones:                                   # execution
            if d.serving is not None:
                d.left -= 1
                if d.left <= 0:
                    sid, d.serving = d.serving, None
                    if sid in delivered: wasted += 1
                    else:
                        delivered.add(sid); d.kits -= 1
                        for a in (agents or []): a.remove_task(sid)
                    for x in drones: x.queue = [q for q in x.queue if q not in delivered]
                continue
            d.queue = [q for q in d.queue if q not in delivered]
            if d.queue:
                if d.resume is None:
                    d.resume = d.pos                    # remember where we left the path
                tgt = surv[d.queue[0]]
                if dist(d.pos, tgt) <= 1.0: d.serving, d.left = d.queue[0], SERVICE
                else: d.move(tgt)
            elif d.resume is not None:                  # go BACK to the exact departure point
                d.move(d.resume)
                if dist(d.pos, d.resume) < 0.5: d.resume = None
            elif d.idx < len(d.path):
                d.move(d.path[d.idx])
                if dist(d.pos, d.path[d.idx]) < 0.5: d.idx += 1
        if len(delivered) == SURV:
            return t + 1, sum(d.flown for d in drones), wasted, len(delivered)
    return TMAX, sum(d.flown for d in drones), wasted, len(delivered)


def make(kind, rng):
    xmax = AREA_W if kind == "uniform" else AREA_W / 2   # clustered: left half only
    return {i: (rng.uniform(0, xmax), rng.uniform(0, AREA_H)) for i in range(SURV)}


if __name__ == "__main__":
    RUNS = 100
    cases = [("uniform survivors", "uniform", "greedy", 0.0),
             ("uniform survivors", "uniform", "cbba", 0.0),
             ("all survivors in one drone's half", "cluster", "greedy", 0.0),
             ("all survivors in one drone's half", "cluster", "cbba", 0.0),
             ("uniform, 30% message loss", "uniform", "cbba", 0.3)]
    print(f"{'scenario':38s}{'method':8s}{'time(s) mean':>13s}{'worst':>8s}{'delivered':>10s}{'wasted trips':>13s}{'dist(m)':>9s}{'<=900s':>8s}")
    for label, kind, method, drop in cases:
        res = []
        for seed in range(RUNS):
            surv = make(kind, random.Random(1000 + seed))
            res.append(run(method, surv, seed, drop))
        print(f"{label:38s}{method:8s}{statistics.mean(r[0] for r in res):13.0f}"
              f"{max(r[0] for r in res):8.0f}{statistics.mean(r[3] for r in res):10.1f}"
              f"{statistics.mean(r[2] for r in res):13.2f}{statistics.mean(r[1] for r in res):9.0f}"
              f"{100*sum(r[0] <= 900 for r in res)/len(res):7.0f}%")
