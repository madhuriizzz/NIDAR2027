import math, time
from swarm_basic import Drone, PORTS

# Where each drone starts in the shared world frame, (north, east) in metres.
# Drone 2 spawns 2 m north of drone 1 in your Gazebo world.
SPAWN = [(0.0, 0.0), (2.0, 0.0)]
ALTS  = [10, 14]            # a different altitude per drone for safety
MIN_SEP = 3.0               # warn if two drones get closer than this (m)

# Area to survey, in the shared frame
AREA = dict(north0=10, east0=10, length=40, width=40, lane_spacing=10)

class SwarmDrone(Drone):
    def __init__(self, name, port, spawn, alt):
        super().__init__(name, port)
        self.spawn, self.alt = spawn, alt

    def goto_world(self, n, e):
        """Go to a point in the shared frame at this drone's own altitude."""
        self.goto(n - self.spawn[0], e - self.spawn[1], self.alt)

    def world_pos(self):
        p = self.position()
        if p is None:
            return None
        return (p[0] + self.spawn[0], p[1] + self.spawn[1], p[2])

def check_separation(drones):
    pos = [d.world_pos() for d in drones]
    for i in range(len(drones)):
        for j in range(i + 1, len(drones)):
            if pos[i] and pos[j] and math.dist(pos[i], pos[j]) < MIN_SEP:
                print(f"WARNING: {drones[i].name} and {drones[j].name} are "
                      f"{math.dist(pos[i], pos[j]):.1f} m apart")

def wait_all(drones, targets, tol=1.5, timeout=90):
    """targets: one (north, east) per drone, shared frame."""
    start = time.time()
    while time.time() - start < timeout:
        done = True
        for d, (n, e) in zip(drones, targets):
            p = d.world_pos()
            if p is None or math.hypot(p[0]-n, p[1]-e) > tol or abs(p[2]-d.alt) > tol:
                done = False
        check_separation(drones)
        if done:
            return True
    print("Timed out waiting for drones")
    return False

def fly_to(drones, targets):
    for d, (n, e) in zip(drones, targets):
        d.goto_world(n, e)
    return wait_all(drones, targets)

def formation(center, offsets):
    """Target for each drone = centre point + that drone's offset."""
    return [(center[0] + o[0], center[1] + o[1]) for o in offsets]

def lawnmower(area, n_drones):
    """Split the area into one strip per drone; each sweeps its strip in lanes."""
    strip_w = area['width'] / n_drones
    lanes = int(strip_w // area['lane_spacing'])
    plans = []
    for i in range(n_drones):
        east_start = area['east0'] + i * strip_w
        wps = []
        for k in range(lanes):
            e = east_start + area['lane_spacing'] * (k + 0.5)
            n_a, n_b = area['north0'], area['north0'] + area['length']
            wps += [(n_a, e), (n_b, e)] if k % 2 == 0 else [(n_b, e), (n_a, e)]
        plans.append(wps)
    return plans

if __name__ == '__main__':
    drones = [SwarmDrone(f"uav{i+1}", p, SPAWN[i], ALTS[i])
              for i, p in enumerate(PORTS)]

    print("Arm and take off")
    for d in drones:
        d.arm()
        d.takeoff(d.alt)
    wait_all(drones, [d.spawn for d in drones])

    print("Move to formation (side by side) at the start of the area")
    start = (AREA['north0'], AREA['east0'])
    fly_to(drones, formation(start, [(0, 0), (0, 5)]))

    print("Area sweep, one strip per drone")
    plans = lawnmower(AREA, len(drones))
    for step in range(len(plans[0])):
        targets = [plan[step] for plan in plans]
        print(f"Waypoint {step + 1}/{len(plans[0])}: {targets}")
        fly_to(drones, targets)

    print("Hold 5 s")
    time.sleep(5)

    print("Return to launch")
    for d in drones:
        d.mode('RTL')
    print("Done")
