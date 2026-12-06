int32 id
geometry_msgs/Point position        # best estimate, world frame
float32 position_std                # spread of the sightings, metres
int32 sightings
bool confirmed
string status                       # DETECTED CONFIRMED ASSIGNED DELIVERED FAILED
string assigned_to                  # drone id, empty if none
geometry_msgs/Point drop_position   # where the kit was released (valid if DELIVERED)
