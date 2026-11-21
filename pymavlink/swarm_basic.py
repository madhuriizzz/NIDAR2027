from pymavlink import mavutil
import time

PORTS = [14551, 14561]          # one per drone, add more when you add drones
TAKEOFF_ALT = 10                # metres

class Drone:
    def __init__(self, name, port):
        self.name = name
        self.m = mavutil.mavlink_connection(f'udpin:0.0.0.0:{port}')
        if self.m.wait_heartbeat(timeout=15) is None:
            raise SystemExit(f"{name}: no heartbeat on {port}")
        # make sure position telemetry is streaming
        self.m.mav.request_data_stream_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 4, 1)
        print(f"{name}: connected (system {self.m.target_system})")

    def mode(self, mode):
        self.m.set_mode_apm(mode)

    def arm(self):
        self.mode('GUIDED')
        self.m.arducopter_arm()
        self.m.motors_armed_wait()
        print(f"{self.name}: armed")

    def takeoff(self, alt=TAKEOFF_ALT):
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)

    def goto(self, north, east, alt):
        """Position in metres relative to THIS drone's home point."""
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000,            # use position only
            north, east, -alt, 0, 0, 0, 0, 0, 0, 0, 0)

    def position(self):
        msg = self.m.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=2)
        return (msg.x, msg.y, -msg.z) if msg else None

    def reached(self, north, east, alt, tol=1.0):
        p = self.position()
        if p is None:
            return False
        return abs(p[0]-north) < tol and abs(p[1]-east) < tol and abs(p[2]-alt) < tol

def wait_all(drones, targets, timeout=60):
    start = time.time()
    while time.time() - start < timeout:
        if all(d.reached(*t) for d, t in zip(drones, targets)):
            return True
    print("Timed out waiting for all drones")
    return False

if __name__ == '__main__':
    drones = [Drone(f"uav{i+1}", p) for i, p in enumerate(PORTS)]

    print("Arm + takeoff")
    for d in drones:
        d.arm()
        d.takeoff()
    wait_all(drones, [(0, 0, TAKEOFF_ALT)] * len(drones))

    print("Fly to survey points")
    targets = [(20, 0, TAKEOFF_ALT), (20, 20, TAKEOFF_ALT)]   # (north, east, alt) each
    for d, t in zip(drones, targets):
        d.goto(*t)
    wait_all(drones, targets)

    print("Holding for 5 s")
    time.sleep(5)

    print("Return to launch")
    for d in drones:
        d.mode('RTL')
    time.sleep(1)
    print("Done, drones are returning and will land themselves")
