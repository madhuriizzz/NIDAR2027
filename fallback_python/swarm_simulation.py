"""
NIDAR M1 RescueSwarm - Swarm Coordination Simulation
======================================================
Simulates 3 drones searching a 10-hectare area, detecting survivors,
and autonomously coordinating payload drops through a central GCS logic layer.

This is a SOFTWARE VALIDATION TOOL - it lets you test coordination logic
(area division, detection dedup, task assignment, state machines) before
touching real hardware. The assignment/state-machine logic here is designed
to port directly onto real companion computers later.

Run: python3 swarm_simulation.py
Outputs: swarm_simulation_result.png, and a printed mission summary.
"""

import math
import random
from dataclasses import dataclass, field
from enum import Enum, auto

random.seed(42)  # reproducible for testing/demo purposes

# ---------------------------------------------------------------------------
# CONFIGURATION - matches NIDAR M1 rulebook parameters
# ---------------------------------------------------------------------------
AREA_WIDTH_M = 400          # search area width (m) -- 400 x 250 = 10 hectares
AREA_HEIGHT_M = 250         # search area height (m)
NUM_DRONES = 3
NUM_SURVIVORS = 10
DETECTION_RADIUS_M = 15     # camera effective detection radius from flight altitude
DEDUP_THRESHOLD_M = 3       # merge detections within this distance as same survivor
DRONE_SPEED_MPS = 5.0       # cruise speed during search
SWATH_WIDTH_M = 20          # spacing between lawnmower passes (camera ground swath)
PAYLOAD_CAPACITY_PER_DRONE = 4   # kits carried per drone (see design doc rationale)
BATTERY_RESERVE_THRESHOLD = 0.20  # reserve 20% battery for RTH, no new drop tasks below this
DT = 1.0                    # simulation timestep (seconds)
MAX_MISSION_TIME_S = 30 * 60  # 30 minute hard cap per rulebook


class DroneState(Enum):
    SEARCH = auto()
    APPROACH = auto()
    DROP = auto()
    RESUME = auto()
    RETURN_HOME = auto()
    LANDED = auto()


@dataclass
class Survivor:
    id: str
    pos: tuple
    detected: bool = False
    assigned_drone: int = None
    delivered: bool = False
    delivered_by: int = None
    delivery_pos: tuple = None


@dataclass
class Drone:
    id: int
    sector_bounds: tuple  # (x_min, x_max, y_min, y_max)
    path: list = field(default_factory=list)
    path_index: int = 0
    pos: tuple = (0, 0)
    state: DroneState = DroneState.SEARCH
    battery: float = 1.0  # 1.0 = 100%
    payload_remaining: int = PAYLOAD_CAPACITY_PER_DRONE
    target_survivor: str = None
    resume_pos: tuple = None   # where we left the search path
    log: list = field(default_factory=list)

    def battery_drain_per_step(self):
        # rough model: full mission (~20 min) drains ~90% battery at cruise
        return 0.9 / (20 * 60 / DT)


# ---------------------------------------------------------------------------
# PHASE 1: AREA DIVISION (equal-width strips + boustrophedon coverage)
# ---------------------------------------------------------------------------
def divide_area(width, height, n_drones):
    strip_width = width / n_drones
    sectors = []
    for i in range(n_drones):
        x_min = i * strip_width
        x_max = (i + 1) * strip_width
        sectors.append((x_min, x_max, 0, height))
    return sectors


def generate_boustrophedon_path(sector_bounds, swath_width):
    x_min, x_max, y_min, y_max = sector_bounds
    n = math.ceil((y_max - y_min) / swath_width)   # passes needed
    gap = (y_max - y_min) / n                      # even spacing covers both edges
    path = []
    for k in range(n):
        y = y_min + gap * (k + 0.5)
        if k % 2 == 0:
            path += [(x_min, y), (x_max, y)]
        else:
            path += [(x_max, y), (x_min, y)]
    return path


# ---------------------------------------------------------------------------
# PHASE 2 & 3: CENTRAL COORDINATOR (detection dedup + task assignment)
# ---------------------------------------------------------------------------
class Coordinator:
    def __init__(self, drones):
        self.drones = drones
        self.survivor_registry = []  # confirmed survivors (GCS's view, not ground truth)
        self.event_log = []

    def distance(self, p1, p2):
        return math.hypot(p1[0] - p2[0], p1[1] - p2[1])

    def report_detection(self, drone_id, est_pos, sim_time):
        """Drone reports a detection. GCS deduplicates and registers."""
        for s in self.survivor_registry:
            if self.distance(s.pos, est_pos) < DEDUP_THRESHOLD_M:
                return s  # already known, merged - no new registry entry
        new_id = f"S{len(self.survivor_registry) + 1}"
        survivor = Survivor(id=new_id, pos=est_pos, detected=True)
        self.survivor_registry.append(survivor)
        self.event_log.append(
            f"[{sim_time:.0f}s] Drone {drone_id} DETECTED {new_id} at {est_pos}"
        )
        return survivor

    def assign_task(self, survivor, detecting_drone, sim_time):
        """Default: self-assign to detecting drone if it can service it.
        Otherwise, greedy-nearest reassignment among available drones.
        Sets target_survivor on whichever drone actually gets the job so it
        transitions to APPROACH on its next check, regardless of which drone
        originally spotted the survivor."""
        if (detecting_drone.payload_remaining > 0
                and detecting_drone.battery > BATTERY_RESERVE_THRESHOLD):
            survivor.assigned_drone = detecting_drone.id
            detecting_drone.target_survivor = survivor.id
            self.event_log.append(
                f"[{sim_time:.0f}s] {survivor.id} SELF-ASSIGNED to Drone {detecting_drone.id}"
            )
            return detecting_drone

        candidates = [
            d for d in self.drones
            if d.payload_remaining > 0 and d.battery > BATTERY_RESERVE_THRESHOLD
            and d.state == DroneState.SEARCH and d.target_survivor is None
            and d.id != detecting_drone.id
        ]
        if not candidates:
            self.event_log.append(
                f"[{sim_time:.0f}s] {survivor.id} NO AVAILABLE DRONE - queued for retry"
            )
            return None

        nearest = min(candidates, key=lambda d: self.distance(d.pos, survivor.pos))
        survivor.assigned_drone = nearest.id
        nearest.target_survivor = survivor.id
        self.event_log.append(
            f"[{sim_time:.0f}s] {survivor.id} REASSIGNED to Drone {nearest.id} "
            f"(Drone {detecting_drone.id} unavailable)"
        )
        return nearest

    def retry_unassigned(self, sim_time):
        """Called periodically: any confirmed, undelivered survivor without a
        currently-capable assigned drone gets re-attempted. Handles the case
        where no drone was available at detection time but one frees up later."""
        for survivor in self.survivor_registry:
            if survivor.delivered:
                continue
            current = next((d for d in self.drones if d.id == survivor.assigned_drone), None)
            still_capable = (current is not None
                             and current.payload_remaining > 0
                             and current.battery > BATTERY_RESERVE_THRESHOLD)
            if still_capable:
                continue
            candidates = [
                d for d in self.drones
                if d.payload_remaining > 0 and d.battery > BATTERY_RESERVE_THRESHOLD
                and d.state == DroneState.SEARCH and d.target_survivor is None
            ]
            if not candidates:
                continue
            nearest = min(candidates, key=lambda d: self.distance(d.pos, survivor.pos))
            survivor.assigned_drone = nearest.id
            nearest.target_survivor = survivor.id
            self.event_log.append(
                f"[{sim_time:.0f}s] {survivor.id} RETRY-ASSIGNED to Drone {nearest.id}"
            )


# ---------------------------------------------------------------------------
# SIMULATION LOOP
# ---------------------------------------------------------------------------
def move_towards(pos, target, speed, dt):
    dx = target[0] - pos[0]
    dy = target[1] - pos[1]
    dist = math.hypot(dx, dy)
    if dist < speed * dt:
        return target, dist
    ratio = (speed * dt) / dist
    return (pos[0] + dx * ratio, pos[1] + dy * ratio), dist


def run_simulation():
    # Setup
    sectors = divide_area(AREA_WIDTH_M, AREA_HEIGHT_M, NUM_DRONES)
    drones = []
    for i, sector in enumerate(sectors):
        path = generate_boustrophedon_path(sector, SWATH_WIDTH_M)
        d = Drone(id=i + 1, sector_bounds=sector, path=path,
                   pos=path[0] if path else (0, 0))
        drones.append(d)

    coordinator = Coordinator(drones)

    # Ground truth survivors, randomly placed
    ground_truth_survivors = [
        (random.uniform(0, AREA_WIDTH_M), random.uniform(0, AREA_HEIGHT_M))
        for _ in range(NUM_SURVIVORS)
    ]
    gt_found_flags = [False] * NUM_SURVIVORS

    sim_time = 0.0
    max_steps = int(MAX_MISSION_TIME_S / DT)

    for step in range(max_steps):
        sim_time = step * DT
        all_done = True

        if step % 5 == 0:  # retry queued/orphaned tasks every 5s
            coordinator.retry_unassigned(sim_time)

        for drone in drones:
            if drone.state == DroneState.LANDED:
                continue
            all_done = False

            # battery drain
            drone.battery = max(0.0, drone.battery - drone.battery_drain_per_step())

            # pick up any task that was assigned to us externally (reassignment/retry)
            if drone.state == DroneState.SEARCH and drone.target_survivor is not None:
                drone.resume_pos = drone.pos
                drone.state = DroneState.APPROACH

            if drone.state == DroneState.SEARCH:
                # check detections against ground truth survivors within range
                for idx, gt_pos in enumerate(ground_truth_survivors):
                    if gt_found_flags[idx]:
                        continue
                    if coordinator.distance(drone.pos, gt_pos) <= DETECTION_RADIUS_M:
                        gt_found_flags[idx] = True
                        survivor = coordinator.report_detection(drone.id, gt_pos, sim_time)
                        assigned_drone = coordinator.assign_task(survivor, drone, sim_time)
                        if assigned_drone is drone:
                            drone.resume_pos = drone.pos
                            drone.state = DroneState.APPROACH
                            drone.target_survivor = survivor.id
                        elif assigned_drone is not None:
                            assigned_drone.target_survivor = survivor.id
                            # if the assigned (different) drone is currently searching,
                            # it will pick up this task on its next decision check
                        break

                if drone.state == DroneState.SEARCH:
                    # continue along boustrophedon path
                    if drone.path_index < len(drone.path):
                        target = drone.path[drone.path_index]
                        new_pos, dist = move_towards(drone.pos, target, DRONE_SPEED_MPS, DT)
                        drone.pos = new_pos
                        if dist < DRONE_SPEED_MPS * DT:
                            drone.path_index += 1
                    else:
                        # sector fully covered
                        if drone.battery > 0.15:
                            drone.state = DroneState.RETURN_HOME
                        else:
                            drone.state = DroneState.RETURN_HOME

            elif drone.state == DroneState.APPROACH:
                survivor = next(s for s in coordinator.survivor_registry
                                 if s.id == drone.target_survivor)
                new_pos, dist = move_towards(drone.pos, survivor.pos, DRONE_SPEED_MPS, DT)
                drone.pos = new_pos
                if dist < DRONE_SPEED_MPS * DT:
                    drone.state = DroneState.DROP

            elif drone.state == DroneState.DROP:
                survivor = next(s for s in coordinator.survivor_registry
                                 if s.id == drone.target_survivor)
                # simulate small drop-accuracy error (representing real-world hover error)
                error = (random.uniform(-1.5, 1.5), random.uniform(-1.5, 1.5))
                drop_pos = (survivor.pos[0] + error[0], survivor.pos[1] + error[1])
                survivor.delivered = True
                survivor.delivered_by = drone.id
                survivor.delivery_pos = drop_pos
                drone.payload_remaining -= 1
                coordinator.event_log.append(
                    f"[{sim_time:.0f}s] Drone {drone.id} DELIVERED to {survivor.id} "
                    f"at offset {math.hypot(*error):.2f}m from target"
                )
                drone.target_survivor = None
                drone.state = DroneState.RESUME if drone.resume_pos else DroneState.SEARCH

            elif drone.state == DroneState.RESUME:
                # fly back to the exact point we left so no ground is skipped
                new_pos, dist = move_towards(drone.pos, drone.resume_pos, DRONE_SPEED_MPS, DT)
                drone.pos = new_pos
                if dist < DRONE_SPEED_MPS * DT:
                    drone.resume_pos = None
                    drone.state = DroneState.SEARCH

            elif drone.state == DroneState.RETURN_HOME:
                drone.state = DroneState.LANDED
                coordinator.event_log.append(f"[{sim_time:.0f}s] Drone {drone.id} LANDED (RTH)")

        if all_done or all(gt_found_flags) and all(
            d.state in (DroneState.LANDED,) or d.payload_remaining == 0 for d in drones
        ):
            pass  # keep running until drones actually land / time cap, for realism

        if all(d.state == DroneState.LANDED for d in drones):
            break

    return drones, coordinator, ground_truth_survivors, gt_found_flags, sim_time


if __name__ == "__main__":
    drones, coordinator, gt_survivors, gt_found, final_time = run_simulation()

    print("=" * 60)
    print("MISSION SUMMARY")
    print("=" * 60)
    print(f"Mission duration: {final_time:.0f}s ({final_time/60:.1f} min) of {MAX_MISSION_TIME_S/60:.0f} min max")
    print(f"Survivors detected: {sum(gt_found)}/{NUM_SURVIVORS}")
    delivered = sum(1 for s in coordinator.survivor_registry if s.delivered)
    print(f"Survivors delivered: {delivered}/{len(coordinator.survivor_registry)} confirmed")
    print()
    print("Per-drone summary:")
    for d in drones:
        print(f"  Drone {d.id}: final battery {d.battery*100:.0f}%, "
              f"payloads used {PAYLOAD_CAPACITY_PER_DRONE - d.payload_remaining}/{PAYLOAD_CAPACITY_PER_DRONE}, "
              f"final state {d.state.name}")
    print()
    print("Event log (first 25 events):")
    for event in coordinator.event_log[:25]:
        print(" ", event)
    print(f"  ... ({len(coordinator.event_log)} total events)")

    # -----------------------------------------------------------------
    # VISUALIZATION
    # -----------------------------------------------------------------
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(12, 8))
    colors = ['#e74c3c', '#3498db', '#2ecc71']

    # sector boundaries
    for i, d in enumerate(drones):
        x_min, x_max, y_min, y_max = d.sector_bounds
        ax.axvline(x_min, color='gray', linestyle='--', linewidth=0.5)
    ax.axvline(AREA_WIDTH_M, color='gray', linestyle='--', linewidth=0.5)

    # search paths
    for i, d in enumerate(drones):
        path_x = [p[0] for p in d.path]
        path_y = [p[1] for p in d.path]
        ax.plot(path_x, path_y, color=colors[i], alpha=0.25, linewidth=1,
                label=f'Drone {d.id} search path')

    # ground truth survivors
    gt_x = [s[0] for s in gt_survivors]
    gt_y = [s[1] for s in gt_survivors]
    ax.scatter(gt_x, gt_y, marker='x', color='black', s=80, label='Survivor (ground truth)', zorder=5)

    # delivery points
    for s in coordinator.survivor_registry:
        if s.delivered and s.delivery_pos:
            c = colors[(s.delivered_by - 1) % len(colors)]
            ax.scatter(*s.delivery_pos, marker='o', facecolors='none',
                       edgecolors=c, s=150, linewidth=2, zorder=6)
            circle = plt.Circle(s.pos, 1.0, fill=False, color='green', linestyle=':', linewidth=1)
            ax.add_patch(circle)

    ax.set_xlim(0, AREA_WIDTH_M)
    ax.set_ylim(0, AREA_HEIGHT_M)
    ax.set_xlabel('meters')
    ax.set_ylabel('meters')
    ax.set_title(f'NIDAR M1 Swarm Simulation — {sum(gt_found)}/{NUM_SURVIVORS} found, '
                 f'{sum(1 for s in coordinator.survivor_registry if s.delivered)}/{len(coordinator.survivor_registry)} delivered '
                 f'in {final_time:.0f}s')
    ax.legend(loc='upper right', fontsize=8)
    ax.set_aspect('equal')
    plt.tight_layout()
    plt.savefig('swarm_simulation_result.png', dpi=150)
    print("\nSaved visualization to swarm_simulation_result.png")
