from pymavlink import mavutil
import time

def connect(port):
    print(f"Waiting for heartbeat on {port}...")
    m = mavutil.mavlink_connection(f'udpin:0.0.0.0:{port}')
    if m.wait_heartbeat(timeout=15) is None:
        raise SystemExit(f"No heartbeat on {port}. Is the SITL instance running with --out for this port?")
    print(f"Connected on {port}, system {m.target_system}")
    return m

d1, d2 = connect(14551), connect(14561)

for i, d in enumerate((d1, d2), start=1):
    print(f"Drone {i}: GUIDED, arming...")
    d.set_mode_apm('GUIDED')
    d.arducopter_arm()
    d.motors_armed_wait()
    print(f"Drone {i}: armed, taking off")
    d.mav.command_long_send(d.target_system, d.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 10)
    time.sleep(1)
print("Done")
