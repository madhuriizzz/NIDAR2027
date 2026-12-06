# Published by mission_manager on /mission/status, about 2 Hz.
std_msgs/Header header
string state                 # WAITING READY RUNNING RETURNING COMPLETE ABORTED
float32 elapsed_s            # mission clock since start
float32 coverage_percent     # sweep waypoints done / total
int32 survivors_found
int32 survivors_confirmed
int32 kits_delivered
int32 kits_left
string[] drone_ids
string[] drone_tasks         # e.g. "SWEEP 12/40", "DELIVER #3", "RETURN"
float32[] drone_progress     # 0..1 share of own lanes done
string message
