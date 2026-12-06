#!/bin/bash
# Start: Gazebo (arena) -> 2 ArduPilot SITL -> 2 MAVROS -> camera bridge and relays.
# Each part opens in its own window. Afterwards run check_sim.sh, then the mission.
ROS="source /opt/ros/jazzy/setup.bash"
WS="source $HOME/NIDAR2027/ros2_ws/install/setup.bash"

"$HOME/NIDAR2027/stop_sim.sh"
sleep 2

win() { gnome-terminal --title="$1" -- bash -ic "$2; exec bash"; }

echo "1/5 Gazebo"
win "gazebo" "$HOME/NIDAR2027/gazebo/tools/start_gazebo.sh"
echo "    waiting for the world to load..."
sleep 25

echo "2/5 drone 1 (ArduPilot SITL)"
win "sitl-1" "cd $HOME/ardupilot && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I0 --sysid 1 --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14551 --console"
sleep 5
echo "3/5 drone 2 (ArduPilot SITL)"
win "sitl-2" "cd $HOME/ardupilot && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I1 --sysid 2 --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14561"
sleep 15

echo "4/5 MAVROS"
win "mavros-uav1" "$ROS; ros2 launch mavros apm.launch fcu_url:=udp://:14551@ tgt_system:=1 namespace:=uav1"
sleep 3
win "mavros-uav2" "$ROS; ros2 launch mavros apm.launch fcu_url:=udp://:14561@ tgt_system:=2 namespace:=uav2"
sleep 8

echo "5/5 camera bridge and relays"
win "cameras" "$ROS; $WS; ros2 launch nidar_swarm sim_camera.launch.py"

echo
echo "Started. Open QGroundControl, wait about 2 minutes for GPS/EKF, then run:"
echo "  ~/NIDAR2027/check_sim.sh"
