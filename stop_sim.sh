#!/bin/bash
# Stop everything the simulation and the mission start.
pkill -f sim_vehicle; pkill -x arducopter; pkill -f mavproxy
pkill -f "gz sim"; pkill -f mavros_node
pkill -f parameter_bridge; pkill -f camera_relay; pkill -f drone_agent; pkill -f basic_mission
for n in fleet_manager boundary_loader area_planner survivor_registry mission_manager \
         gcs_display scorer payload detector geotagger; do
  pkill -f "lib/nidar_swarm/$n"
done
sleep 1
echo "stopped"
