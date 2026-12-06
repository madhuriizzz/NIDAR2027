# Published by each drone_agent on <id>/agent/status, about 2 Hz.
std_msgs/Header header
string drone_id
string phase                 # IDLE TAKEOFF_REQ CLIMBING HOLD FLYING RTL_REQ RETURNING LAND_REQ LANDING LANDED
string mode                  # ArduPilot flight mode (GUIDED, RTL, ...)
bool connected               # MAVROS <-> autopilot link
bool armed
geometry_msgs/Point position # world frame: x east, y north, z up, metres, origin = launch pad
float32 yaw_deg              # heading, degrees clockwise from north
float32 battery_percent      # 0..100, -1 if unknown
int32 kits_left              # -1 if unknown
bool ground_link_ok          # this drone currently hears /ground/heartbeat
