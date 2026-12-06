# Published by fleet_manager on /fleet/status, about 2 Hz.
std_msgs/Header header
DroneStatus[] drones
string[] lost                # drones with no status for longer than status_timeout
