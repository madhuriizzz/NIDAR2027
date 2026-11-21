"""
CBBA (Consensus-Based Bundle Algorithm) for NIDAR M1 delivery assignment.
Based on Choi, Brunet & How (2009). Pure Python, no dependencies.

Agents = drones. Tasks = survivors needing one 200 g kit each.
Score = time-discounted reward, which satisfies CBBA's diminishing-marginal-gain
requirement, so faster delivery scores higher.

Per-drone use:
    agent.add_task(tid, (x, y))        # when YOUR camera finds a survivor
    agent.pos, agent.max_tasks = ...   # update every cycle (position, kits left)
    msg = agent.message()              # broadcast this (small dict)
    agent.receive(msg_from_other, now) # on every message you get
    agent.build_bundle()               # after receiving
    agent.path                         # ordered survivor ids this drone owns
    agent.remove_task(tid)             # when ANY drone confirms that delivery
"""
import math
import random


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class CBBAAgent:
    def __init__(self, agent_id, n_agents, max_tasks,
                 speed=5.0, service_time=8.0, reward=100.0, lam=0.003):
        self.id = agent_id
        self.n = n_agents
        self.max_tasks = max_tasks      # kits remaining = bundle size cap
        self.speed = speed
        self.service = service_time
        self.R = reward
        self.lam = lam
        self.pos = (0.0, 0.0)
        self.tasks = {}                 # tid -> (x, y)
        self.done = set()               # delivered tasks, ignored forever
        self.y = {}                     # tid -> highest known bid
        self.z = {}                     # tid -> believed winner (agent id or None)
        self.s = {k: 0.0 for k in range(n_agents)}   # last-heard timestamps
        self.bundle = []                # tasks in the order they were added
        self.path = []                  # same tasks in best delivery order

    # ---------------- task bookkeeping ----------------
    def add_task(self, tid, xy):
        if tid in self.done or tid in self.tasks:
            return
        self.tasks[tid] = tuple(xy)
        self.y[tid] = 0.0
        self.z[tid] = None

    def remove_task(self, tid):
        self.done.add(tid)
        self.tasks.pop(tid, None)
        self.y.pop(tid, None)
        self.z.pop(tid, None)
        if tid in self.bundle:
            self.bundle.remove(tid)
        if tid in self.path:
            self.path.remove(tid)

    # ---------------- scoring ----------------
    def _score(self, path):
        t, p, total = 0.0, self.pos, 0.0
        for tid in path:
            q = self.tasks[tid]
            t += _dist(p, q) / self.speed
            total += self.R * math.exp(-self.lam * t)
            t += self.service
            p = q
        return total

    # ---------------- phase 1: build bundle ----------------
    def build_bundle(self):
        while len(self.bundle) < self.max_tasks:
            base = self._score(self.path)
            best = None
            for tid in self.tasks:
                if tid in self.bundle:
                    continue
                gain, idx = -1.0, 0
                for i in range(len(self.path) + 1):
                    g = self._score(self.path[:i] + [tid] + self.path[i:]) - base
                    if g > gain:
                        gain, idx = g, i
                yj, zj = self.y[tid], self.z[tid]
                wins = gain > yj + 1e-9 or (
                    abs(gain - yj) <= 1e-9 and (zj is None or self.id < zj))
                if wins and (best is None or gain > best[0]):
                    best = (gain, tid, idx)
            if best is None:
                break
            gain, tid, idx = best
            self.bundle.append(tid)
            self.path.insert(idx, tid)
            self.y[tid], self.z[tid] = gain, self.id

    # ---------------- messages ----------------
    def message(self):
        return {"id": self.id,
                "tasks": {t: xy for t, xy in self.tasks.items()},
                "y": dict(self.y), "z": dict(self.z), "s": dict(self.s)}

    def receive(self, msg, now):
        k = msg["id"]
        for tid, xy in msg["tasks"].items():
            self.add_task(tid, xy)
        for tid in list(self.tasks):
            self._resolve(k, tid, msg)
        self.s[k] = now
        for m in range(self.n):
            if m not in (self.id, k):
                self.s[m] = max(self.s[m], msg["s"][m])
        # release any task we lost, plus everything added after it
        for n, tid in enumerate(self.bundle):
            if self.z.get(tid) != self.id:
                for t2 in self.bundle[n:]:
                    if self.z.get(t2) == self.id:
                        self.z[t2], self.y[t2] = None, 0.0
                self.bundle = self.bundle[:n]
                self.path = [t for t in self.path if t in self.bundle]
                break

    def _resolve(self, k, tid, msg):
        """Conflict-resolution table from the CBBA paper."""
        i = self.id
        yk, zk = msg["y"].get(tid, 0.0), msg["z"].get(tid)
        yi, zi = self.y[tid], self.z[tid]
        sk, si = msg["s"], self.s

        def upd(): self.y[tid], self.z[tid] = yk, zk
        def rst(): self.y[tid], self.z[tid] = 0.0, None

        if zk == k:
            if zi == i:
                if yk > yi or (yk == yi and k < i): upd()
            elif zi == k or zi is None: upd()
            else:
                if sk[zi] > si[zi] or yk > yi: upd()
        elif zk == i:
            if zi == k: rst()
            elif zi not in (i, None):
                if sk[zi] > si[zi]: rst()
        elif zk is None:
            if zi == k: upd()
            elif zi not in (i, None):
                if sk[zi] > si[zi]: upd()
        else:                                   # sender names a third agent m
            m = zk
            if zi == i:
                if sk[m] > si[m] and yk > yi: upd()
            elif zi == k:
                if sk[m] > si[m]: upd()
                else: rst()
            elif zi == m or zi is None:
                if sk[m] > si[m]: upd()
            else:
                n = zi
                if sk[m] > si[m] and sk[n] > si[n]: upd()
                elif sk[m] > si[m] and yk > yi: upd()
                elif sk[n] > si[n] and si[m] > sk[m]: rst()


def exchange(agents, now, drop_prob=0.0, rng=random):
    """One synchronous communication round (all agents hear all, minus drops)."""
    msgs = [a.message() for a in agents]
    for a in agents:
        for m in msgs:
            if m["id"] != a.id and rng.random() >= drop_prob:
                a.receive(m, now)
    for a in agents:
        a.build_bundle()


if __name__ == "__main__":
    # sanity check: 2 drones, 6 survivors, everyone should agree, no task owned twice
    rng = random.Random(1)
    agents = [CBBAAgent(0, 2, 5), CBBAAgent(1, 2, 5)]
    agents[0].pos, agents[1].pos = (0, 0), (300, 0)
    pts = {f"S{i}": (rng.uniform(0, 400), rng.uniform(0, 250)) for i in range(6)}
    for tid, xy in pts.items():
        for a in agents:
            a.add_task(tid, xy)
    for r in range(6):
        exchange(agents, float(r))
    print("drone 0 path:", agents[0].path)
    print("drone 1 path:", agents[1].path)
    owned = agents[0].path + agents[1].path
    print("each task owned exactly once:", sorted(owned) == sorted(pts))
