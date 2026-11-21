"""
NIDAR M1 RescueSwarm - Drone Agent (LIVE, runs as a real process)
====================================================================
This represents the onboard logic that will eventually run on each drone's
companion computer (your Pi, then later a Jetson on the actual airframe).

It registers with the GCS, receives its search sector, executes a
boustrophedon search pattern (simulated 2D position for now - swap this
for real flight-controller telemetry later), and lets you MANUALLY trigger
a "survivor detected" event by typing a command - standing in for your
real detection model until that's integrated.

Run the GCS first (gcs_coordinator.py), then run one of these per drone,
e.g. in 3 separate terminals on the same Pi for now:

    python3 drone_agent.py --id 1
    python3 drone_agent.py --id 2
    python3 drone_agent.py --id 3

Once running, type at any drone's prompt:
    detect            -> simulate detecting a survivor at current position
    detect 120 80      -> simulate detecting a survivor at position (120, 80)
    status             -> print local state
    quit               -> stop this drone agent

This lets your whole team test the REAL network protocol and REAL
coordination behavior (self-assignment, reassignment, dedup) today,
using only your Pi(s) - no drone, no camera, no radio hardware required yet.
"""

import argparse
import json
import threading
import time

from protocol import (
    make_udp_socket, send_json, generate_boustrophedon_path,
    GCS_PORT, DRONE_PORT_BASE, PAYLOAD_CAPACITY_PER_DRONE, DRONE_SPEED_MPS,
    MSG_REGISTER, MSG_SECTOR_ASSIGN, MSG_HEARTBEAT,
    MSG_DETECTION_REPORT, MSG_TASK_ASSIGN, MSG_DELIVERY_CONFIRM,
)


class DroneAgent:
    def __init__(self, drone_id, gcs_host):
        self.id = drone_id
        self.gcs_addr = (gcs_host, GCS_PORT)
        self.my_port = DRONE_PORT_BASE + drone_id
        self.sock = make_udp_socket(self.my_port, timeout=1.0)

        self.state = "INIT"
        self.pos = [0.0, 0.0]
        self.battery = 1.0
        self.payload_remaining = PAYLOAD_CAPACITY_PER_DRONE
        self.path = []
        self.path_index = 0
        self.target_survivor = None
        self.target_pos = None
        self.resume_pos = None   # where we left the search path
        self.running = True

    def register(self):
        print(f"[Drone {self.id}] Registering with GCS at {self.gcs_addr}...")
        send_json(self.sock, {"type": MSG_REGISTER, "drone_id": self.id}, self.gcs_addr)
        # wait for sector assignment
        while self.state == "INIT":
            try:
                data, addr = self.sock.recvfrom(4096)
                msg = json.loads(data.decode('utf-8'))
                if msg.get("type") == MSG_SECTOR_ASSIGN:
                    sector = tuple(msg["sector"])
                    self.path = generate_boustrophedon_path(sector, 20)
                    self.pos = list(self.path[0]) if self.path else [0, 0]
                    self.state = "SEARCH"
                    print(f"[Drone {self.id}] Sector assigned: {sector}. "
                          f"Path has {len(self.path)} waypoints. State -> SEARCH")
            except Exception:
                print(f"[Drone {self.id}] Waiting for GCS response...")
                send_json(self.sock, {"type": MSG_REGISTER, "drone_id": self.id}, self.gcs_addr)

    def send_heartbeat(self):
        send_json(self.sock, {
            "type": MSG_HEARTBEAT,
            "drone_id": self.id,
            "pos": self.pos,
            "battery": self.battery,
            "state": self.state,
            "payload_remaining": self.payload_remaining,
        }, self.gcs_addr)

    def send_detection(self, pos):
        print(f"[Drone {self.id}] Reporting detection at {pos}")
        send_json(self.sock, {
            "type": MSG_DETECTION_REPORT,
            "drone_id": self.id,
            "pos": pos,
        }, self.gcs_addr)

    def send_delivery_confirm(self, survivor_id):
        send_json(self.sock, {
            "type": MSG_DELIVERY_CONFIRM,
            "drone_id": self.id,
            "survivor_id": survivor_id,
        }, self.gcs_addr)

    def listen_for_tasks(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(4096)
                msg = json.loads(data.decode('utf-8'))
                if msg.get("type") == MSG_TASK_ASSIGN:
                    if self.state == "SEARCH" and self.resume_pos is None:
                        self.resume_pos = list(self.pos)   # remember departure point
                    self.target_survivor = msg["survivor_id"]
                    self.target_pos = msg["target"]
                    self.state = "APPROACH"
                    print(f"[Drone {self.id}] TASK ASSIGNED: go deliver to "
                          f"{self.target_survivor} at {self.target_pos}")
            except Exception:
                continue

    def flight_loop(self):
        """Simulated 2D position update - replace this function's internals
        with real flight-controller telemetry (e.g. MAVLink position stream)
        once you're on real hardware. Everything else in this class stays
        the same."""
        while self.running:
            time.sleep(1.0)
            self.battery = max(0.0, self.battery - 0.0008)  # slow drain for live testing

            if self.state == "SEARCH":
                if self.path_index < len(self.path):
                    target = self.path[self.path_index]
                    self._move_towards(target)
                    if self._close_to(target):
                        self.path_index += 1
                else:
                    self.state = "RETURN_HOME"
                    print(f"[Drone {self.id}] Sector fully covered -> RETURN_HOME")

            elif self.state == "APPROACH":
                self._move_towards(self.target_pos)
                if self._close_to(self.target_pos):
                    self.state = "DROP"

            elif self.state == "DROP":
                self.payload_remaining -= 1
                print(f"[Drone {self.id}] DROP executed for {self.target_survivor} "
                      f"at {self.pos} ({self.payload_remaining} payloads left)")
                self.send_delivery_confirm(self.target_survivor)
                self.target_survivor = None
                self.target_pos = None
                self.state = "RESUME" if self.resume_pos else "SEARCH"

            elif self.state == "RESUME":
                # fly back to the exact point we left, so no ground is skipped
                self._move_towards(self.resume_pos)
                if self._close_to(self.resume_pos):
                    self.resume_pos = None
                    self.state = "SEARCH"

            elif self.state == "RETURN_HOME":
                self.state = "LANDED"
                print(f"[Drone {self.id}] LANDED.")

            self.send_heartbeat()

    def _move_towards(self, target):
        dx = target[0] - self.pos[0]
        dy = target[1] - self.pos[1]
        dist = (dx ** 2 + dy ** 2) ** 0.5
        step = DRONE_SPEED_MPS  # per 1s tick in this live-test loop
        if dist < step or dist == 0:
            self.pos = [target[0], target[1]]
        else:
            self.pos = [self.pos[0] + dx / dist * step, self.pos[1] + dy / dist * step]

    def _close_to(self, target, tol=1.0):
        dx = target[0] - self.pos[0]
        dy = target[1] - self.pos[1]
        return (dx ** 2 + dy ** 2) ** 0.5 < tol

    def command_loop(self):
        print(f"[Drone {self.id}] Type 'detect', 'detect X Y', 'status', or 'quit'")
        while self.running:
            try:
                cmd = input().strip()
            except EOFError:
                break
            if cmd == "quit":
                self.running = False
            elif cmd == "status":
                print(f"[Drone {self.id}] state={self.state} pos={self.pos} "
                      f"battery={self.battery*100:.0f}% payload={self.payload_remaining}")
            elif cmd.startswith("detect"):
                parts = cmd.split()
                if len(parts) == 3:
                    pos = [float(parts[1]), float(parts[2])]
                else:
                    pos = list(self.pos)
                self.send_detection(pos)

    def run(self):
        self.register()
        threading.Thread(target=self.listen_for_tasks, daemon=True).start()
        threading.Thread(target=self.flight_loop, daemon=True).start()
        self.command_loop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--id", type=int, required=True, help="Drone ID (1, 2, 3...)")
    parser.add_argument("--gcs-host", type=str, default="127.0.0.1",
                         help="IP of the machine running gcs_coordinator.py "
                              "(use 127.0.0.1 if running on same Pi for now)")
    args = parser.parse_args()

    agent = DroneAgent(args.id, args.gcs_host)
    agent.run()
