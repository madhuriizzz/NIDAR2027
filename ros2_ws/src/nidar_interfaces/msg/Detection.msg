# Published by geotagger on <id>/detections: one geotagged sighting.
std_msgs/Header header
string drone_id
geometry_msgs/Point position # ground position, world frame (x east, y north), metres
float32 pixel_u
float32 pixel_v
float32 area_px
float32 altitude             # drone height above the launch pad when seen, metres
