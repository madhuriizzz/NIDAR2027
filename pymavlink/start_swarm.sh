#!/bin/bash
pkill -f sim_vehicle; pkill -f arducopter; pkill -f mavproxy; pkill -f "gz sim"
sleep 2
gnome-terminal -- bash -c "gz sim -v4 -r ~/ardupilot_gazebo/worlds/iris_runway_2.sdf; exec bash"
sleep 8
gnome-terminal -- bash -c "cd ~/ardupilot && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I0 --sysid 1 --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14551 --console; exec bash"
gnome-terminal -- bash -c "cd ~/ardupilot && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON -I1 --sysid 2 --out=udp:127.0.0.1:14550 --out=udp:127.0.0.1:14561; exec bash"
