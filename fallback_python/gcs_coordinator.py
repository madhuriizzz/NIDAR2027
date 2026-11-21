"""
NIDAR M1 RescueSwarm - GCS Coordinator Service (LIVE, runs as a real process)
===============================================================================
This is your central coordinator - the "single Ground Control Station"
required by Rule 8.13. It runs as one long-lived process, listens on a UDP
port for messages from drone agents, and implements the exact same
detection-dedup / task-assignment / retry logic validated in
swarm_simulation.py - just now driven by real network messages instead
of a simulated loop.

RUN THIS FIRST, then start your drone_agent.py processes (each in its own
terminal or, later, on its own Pi/companion computer).

Usage:
    python3 gcs_coordinator.py
"""

import time
import threading
from dataclasses import dataclass, field
from protocol import (
    make_udp_socket, send_json, distance, divide_area,
    GCS_PORT, DRONE_PORT_BASE, NUM_DRONES, AREA_WIDTH_M, AREA_HEIGHT_M,
    BATTERY_RESERVE_THRESHOLD,
    MSG_REGISTER, MSG_SECTOR_ASSIGN, MSG_HEARTBEAT,
    MSG_DETECTION_REPORT, MSG_TASK_ASSIGN, MSG_DELIVERY_CONFIRM,
)
from protocol import DEDUP_THRESHOLD_M


@dataclass
class DroneRecord:
    id: int
    addr: tuple
    pos: tuple = (0, 0)
    battery: float = 1.0
    state: str = "UNKNOWN"
    payload_remaining: int = 4
    target_survivor: str = None
    last_seen: float = field(default_factory=time.time)


@dataclass
class SurvivorRecord:
    id: str
    pos: tuple
    assigned_drone: int = None
    delivered: bool = False
    delivered_by: int = None


class GCSCoordinator:
    def __init__(self):
        self.sock = make_udp_socket(GCS_PORT)
        self.drones = {}       # drone_id -> DroneRecord
        self.survivors = []    # list of SurvivorRecord
        self.lock = threading.Lock()
        self.running = True

    # -----------------------------------------------------------------
    # Message handlers
    # -----------------------------------------------------------------
    def handle_register(self, msg, addr):
        drone_id = msg["drone_id"]
        with self.lock:
            self.drones[drone_id] = DroneRecord(id=drone_id, addr=addr)
            sectors = divide_area(AREA_WIDTH_M, AREA_HEIGHT_M, NUM_DRONES)
            sector = sectors[(drone_id - 1) % NUM_DRONES]
        print(f"[GCS] Drone {drone_id} registered from {addr}. Assigning sector {sector}")
        send_json(self.sock, {
            "type": MSG_SECTOR_ASSIGN,
            "sector": sector,
        }, addr)

    def handle_heartbeat(self, msg):
        drone_id = msg["drone_id"]
        with self.lock:
            if drone_id in self.drones:
                d = self.drones[drone_id]
                d.pos = tuple(msg["pos"])
                d.battery = msg["battery"]
                d.state = msg["state"]
                d.payload_remaining = msg["payload_remaining"]
                d.last_seen = time.time()

    def handle_detection(self, msg):
        drone_id = msg["drone_id"]
        pos = tuple(msg["pos"])
        with self.lock:
            # dedup against existing confirmed survivors
            for s in self.survivors:
                if distance(s.pos, pos) < DEDUP_THRESHOLD_M:
                    print(f"[GCS] Detection from Drone {drone_id} at {pos} "
                          f"merged into existing {s.id}")
                    return
            new_id = f"S{len(self.survivors) + 1}"
            survivor = SurvivorRecord(id=new_id, pos=pos)
            self.survivors.append(survivor)
            print(f"[GCS] NEW survivor {new_id} confirmed at {pos} "
                  f"(detected by Drone {drone_id})")
            self.try_assign(survivor, preferred_drone_id=drone_id)

    def handle_delivery_confirm(self, msg):
        survivor_id = msg["survivor_id"]
        drone_id = msg["drone_id"]
        with self.lock:
            for s in self.survivors:
                if s.id == survivor_id:
                    s.delivered = True
                    s.delivered_by = drone_id
                    print(f"[GCS] CONFIRMED delivery: {survivor_id} by Drone {drone_id}")
                    return

    # -----------------------------------------------------------------
    # Assignment logic (same algorithm as swarm_simulation.py Coordinator)
    # -----------------------------------------------------------------
    def try_assign(self, survivor, preferred_drone_id=None):
        """Must be called with self.lock held."""
        candidates_ids = [
            d.id for d in self.drones.values()
            if d.payload_remaining > 0 and d.battery > BATTERY_RESERVE_THRESHOLD
            and d.state in ("SEARCH",) and d.target_survivor is None
        ]
        if not candidates_ids:
            print(f"[GCS] {survivor.id}: no available drone right now, will retry")
            return

        chosen_id = None
        if preferred_drone_id in candidates_ids:
            chosen_id = preferred_drone_id
        else:
            chosen_id = min(
                candidates_ids,
                key=lambda did: distance(self.drones[did].pos, survivor.pos)
            )

        survivor.assigned_drone = chosen_id
        self.drones[chosen_id].target_survivor = survivor.id
        drone = self.drones[chosen_id]
        print(f"[GCS] {survivor.id} ASSIGNED to Drone {chosen_id}")
        send_json(self.sock, {
            "type": MSG_TASK_ASSIGN,
            "survivor_id": survivor.id,
            "target": list(survivor.pos),
        }, drone.addr)

    def retry_loop(self):
        while self.running:
            time.sleep(5)
            with self.lock:
                for s in self.survivors:
                    if s.delivered:
                        continue
                    assigned = self.drones.get(s.assigned_drone) if s.assigned_drone else None
                    still_capable = (
                        assigned is not None
                        and assigned.payload_remaining > 0
                        and assigned.battery > BATTERY_RESERVE_THRESHOLD
                    )
                    if not still_capable:
                        self.try_assign(s, preferred_drone_id=None)

    def status_loop(self):
        while self.running:
            time.sleep(10)
            with self.lock:
                delivered = sum(1 for s in self.survivors if s.delivered)
                print("\n" + "=" * 50)
                print(f"[GCS STATUS] {len(self.drones)} drones connected | "
                      f"{len(self.survivors)} survivors confirmed | "
                      f"{delivered} delivered")
                for d in self.drones.values():
                    print(f"   Drone {d.id}: state={d.state} pos={d.pos} "
                          f"battery={d.battery*100:.0f}% payload={d.payload_remaining}")
                print("=" * 50 + "\n")

    def listen_loop(self):
        print(f"[GCS] Listening on UDP port {GCS_PORT}...")
        while self.running:
            try:
                data, addr = self.sock.recvfrom(4096)
            except OSError:
                continue
            try:
                import json
                msg = json.loads(data.decode('utf-8'))
            except Exception:
                continue

            mtype = msg.get("type")
            if mtype == MSG_REGISTER:
                self.handle_register(msg, addr)
            elif mtype == MSG_HEARTBEAT:
                self.handle_heartbeat(msg)
            elif mtype == MSG_DETECTION_REPORT:
                self.handle_detection(msg)
            elif mtype == MSG_DELIVERY_CONFIRM:
                self.handle_delivery_confirm(msg)

    def run(self):
        threading.Thread(target=self.retry_loop, daemon=True).start()
        threading.Thread(target=self.status_loop, daemon=True).start()
        self.listen_loop()


if __name__ == "__main__":
    gcs = GCSCoordinator()
    try:
        gcs.run()
    except KeyboardInterrupt:
        print("\n[GCS] Shutting down.")
        gcs.running = False
