# Running the full RescueSwarm mission in simulation

This is the first complete version of the mission loop: lane sweep, colour detection,
geotagging, survivor registry, simulated kit drop, return to the pad, the operator display
and a scorer. Every step below has an **Expected** result. If a step does not match,
stop there; the step number tells us where the problem is.

## What runs where

```
GROUND (one laptop)                                   EACH DRONE (namespace uav1, uav2)
  fleet_manager      fleet view, heartbeat, abort        drone_agent  the only node talking to MAVROS
  boundary_loader    KML -> /mission/boundary            payload      kit count, release (servo)
  area_planner       boundary -> /<id>/lanes             detector     orange blobs in the camera image
  survivor_registry  detections -> /survivors            geotagger    blob + pose -> ground position
  mission_manager    sweep, assign, deliver, return      camera_relay JPEG for the link (sim_camera)
  gcs_display        http://localhost:8080
  scorer             simulation only: points vs truth
```

The ROS idea behind the split: each node owns one job and talks only through topics and
services. That is why the mission can be tested piece by piece, and why the real drone only
needs a different camera source and a serial MAVROS connection.

## 1. Build

```bash
cd ~/NIDAR2027/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 pkg executables nidar_swarm | wc -l
ros2 interface list | grep nidar_interfaces | wc -l
```
**Expected:** both packages build (`Summary: 2 packages finished`), then `14` and `8`.
If `nidar_interfaces` fails to build, run
`sudo apt install ros-jazzy-rosidl-default-generators` and build again.

Packages the nodes need (install once if missing):
```bash
sudo apt install ros-jazzy-ros-gz-bridge python3-opencv python3-numpy
```

## 2. Arena with a solid ground, and the boundary file

```bash
python3 ~/NIDAR2027/gazebo/tools/make_arena_world.py
```
**Expected:** four lines `model :`, `world :`, `truth :`, `kml :` and
`field 100000 m2 = 10.0 ha, 10 survivors, 6 obstacles`. The KML is written to
`~/NIDAR2027/data/arena_boundary.kml` for ArduPilot's default SITL location (CMAC).

## 3. Start the simulation

```bash
~/NIDAR2027/start_sim.sh
```
Wait about 2 minutes (GPS and EKF), then:
```bash
~/NIDAR2027/check_sim.sh
```
**Expected:** every line `OK`, including `standing on the ground (z ... about 0)` for both
drones and the four camera lines.

* Camera lines FAIL: check that Gazebo itself has the camera, in a terminal **without**
  ROS sourced: `/usr/bin/gz topic -l | grep camera`. Nothing listed means the drone models
  have no camera yet: `python3 ~/NIDAR2027/gazebo/tools/add_camera.py`, then restart (step 3).
* A drone not on the ground (z far below 0): the arena ground is missing; redo step 2.

## 4. (Optional) speed

The sweep is about 3.4 km per drone. At 8 m/s the mission takes about 11-12 minutes, at
5 m/s about 17 (the 15-minute bonus is lost). GUIDED flights use `WPNAV_SPEED` (cm/s).
In each SITL window (type at the `MAV>` / `STABILIZE>` prompt):
```
param show WPNAV_SPEED
param set WPNAV_SPEED 800
```

## 5. Start the mission nodes

```bash
source ~/NIDAR2027/ros2_ws/install/setup.bash
ros2 launch nidar_swarm sim_mission.launch.py
```
**Expected, within about 10 s:**
```
[boundary_loader] published "mission boundary": 4 corners, 100000 m2 (10.00 ha), east -200..200 m, north -13..237 m ...
[area_planner] uav1: 8 lanes, spacing 12.5 m at 10 m, 16 waypoints, 3.40 km, heading 90 deg
[area_planner] uav2: 8 lanes, spacing 17.5 m at 14 m, 16 waypoints, 3.46 km, heading 90 deg
[mission_manager] READY: call /mission/start (or press Start on the display)
```
If `east`/`north` are thousands of metres instead of -200..200, the KML was made for a
different location than your SITL starts at: run step 2 with your location
(`make_arena_world.py LAT LON`, the numbers from `sim_vehicle.py -L` or QGC).

In a second terminal: `~/NIDAR2027/check_sim.sh mission`. **Expected:** all `OK` and
`mission_manager: state READY`.

## 6. Operator display and start

Open **http://localhost:8080**. **Expected:** the field with the red boundary, dashed lanes in
blue (uav1) and purple (uav2), both drones on the green pad, state `READY`.
Press **Start** (or `ros2 service call /mission/start std_srvs/srv/Trigger`).

**Expected:** both drones take off (`TAKEOFF -> SWEEP` in the log), sweep their lanes, and
for every survivor: `seen` -> `CONFIRMED` -> `-> uav..` -> `DELIVER ...` -> `kit delivered`.
At the end: `MISSION COMPLETE in ... s` and the scorer prints the table.

Instead of pressing Start, `auto_start:=true` starts by itself when ready.

## 7. The score

The scorer compares with `gazebo/survivors_truth.json` and writes
`~/NIDAR2027/logs/score_<time>.json`. Columns: `geotag_err` (m) and `kit_err` (m) per
survivor. On the test bench this was 10/10 found, every kit within 0.3 m.

* All geotags off by a similar large amount, or mirrored (east/west swapped): the camera
  mounting differs from the assumption (image top = drone nose). Set the geotagger
  parameters `rotation_deg` (90, 180, 270) or `mirror:=true`.
* Nothing detected: fly over a survivor and run
  `ros2 run nidar_swarm colour_probe --ros-args -r __ns:=/uav1`; it prints the hue range of
  the orange pixels. Put those into the detector parameters `h_lo`/`h_hi`/`s_min`/`v_min`.
  The display shows the detector's view (circles around blobs) in the video tiles.

## Failsafe tests

| Test | How | Expected |
|---|---|---|
| Abort | Abort button, or `ros2 service call /mission/abort std_srvs/srv/Trigger` | both drones RTL and land, state `ABORTED` |
| Ground station dies | while flying: `pkill -f lib/nidar_swarm/fleet_manager` | after 10 s every agent logs `no ground heartbeat ... returning to launch` and RTLs |
| Drone lost | while flying: `pkill -f "mavros_node.*__ns:=/uav2"` | `uav2 ... lost`, its survivor goes to uav1. uav2 itself keeps its last GUIDED target in SITL: take it home with RTL in QGC |
| Time limit | `-p time_limit_s:=120` on mission_manager | everyone returns at 2 min |

ArduPilot's own failsafes (battery, GCS link, geofence) are still to be set in the autopilot
parameters; they must work even if ROS dies.

## What is simulated, and what changes on the real drones

* **Kit drop:** in simulation nothing falls; the drop point is the point below the drone at
  release. `payload` already sends `MAV_CMD_DO_SET_SERVO` (channel 9, 1100/1900 PWM), so on
  the real drone only the channel and PWM parameters change.
* **Detector:** colour thresholding only finds the orange simulated survivors. A trained
  person detector replaces `vision.find_blobs`; the topics stay the same.
* **Camera delay:** the geotagger ignores images taken while the drone tilts more than 10
  degrees or rotates faster than 20 deg/s, so a late image cannot geotag metres off. If
  geotags trail behind along the lanes, set `latency_s` (try 0.1).

## Main parameters

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| launch file | `DRONES` list | uav1 10 m, uav2 14 m, 5 kits each | altitude separation, kits |
| area_planner | `margin` | 5.0 | lanes stay this far inside the boundary (m) |
| area_planner | `overlap` | 0.2 | sideways overlap of camera footprints |
| mission_manager | `drop_alt` | 4.0 | release height (m) |
| mission_manager | `settle_s` | 3.0 | hover before release (s) |
| mission_manager | `separation_m` | 12.0 | no descent with another drone this close below |
| mission_manager | `time_limit_s` | 1500 | recall everyone (25 min of the 30) |
| mission_manager | `low_battery` | 25 | a drone below this % goes home |
| survivor_registry | `merge_radius` / `confirm_sightings` | 4.0 / 3 | one survivor / confirmed |
| drone_agent | `ground_timeout` | 10.0 | RTL after this long without the ground heartbeat |
| geotagger | `max_tilt_deg` / `max_rate_dps` | 10 / 20 | skip images while tilting or turning |
