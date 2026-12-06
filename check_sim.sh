#!/bin/bash
# Check each layer of the simulation, in the order data flows through it.
# Usage: check_sim.sh          simulation layers only
#        check_sim.sh mission  also the mission nodes (after sim_mission.launch.py)
source /opt/ros/jazzy/setup.bash
source "$HOME/NIDAR2027/ros2_ws/install/setup.bash" 2>/dev/null
chk() { if [ "$2" = "1" ]; then echo "  OK    $1"; else echo "  FAIL  $1"; fi; }
yes_if() { if eval "$1"; then echo 1; else echo 0; fi; }
# first line of a topic field, without ros2's "WARNING: topic ... not published yet" text
field() { timeout "${3:-6}" ros2 topic echo --once --field "$2" "$1" 2>/dev/null | grep -v WARNING | head -1; }

echo "Processes"
chk "gz sim running" "$(yes_if 'pgrep -f "gz sim" > /dev/null')"
n=$(pgrep -x arducopter | wc -l)
chk "2 arducopter processes (found $n)" "$(yes_if "[ $n -ge 2 ]")"
for d in uav1 uav2; do
  m=$(pgrep -f "mavros_node.*__ns:=/$d" | wc -l)
  chk "$d: exactly one mavros_node (found $m)" "$(yes_if "[ $m -eq 1 ]")"
done

echo "Drones"
for d in uav1 uav2; do
  c=$(field /$d/mavros/state connected)
  chk "$d: MAVROS connected (${c:-no data})" "$(yes_if "[ '${c,,}' = 'true' ]")"
done
for d in uav1 uav2; do
  g=$(field /$d/mavros/global_position/global status.status)
  chk "$d: GPS fix (status ${g:-no data}, 0 or more = fix)" "$(yes_if "[ -n '$g' ] && [ '$g' -ge 0 ] 2>/dev/null")"
done
for d in uav1 uav2; do
  z=$(field /$d/mavros/local_position/pose pose.position.z)
  chk "$d: standing on the ground (z ${z:-no data}, expect about 0)" \
      "$(yes_if "[ -n '$z' ] && python3 -c 'import sys; sys.exit(0 if abs(float(\"$z\")) < 2 else 1)'")"
done

echo "Cameras"
for d in uav1 uav2; do
  w=$(field /$d/camera/image_raw width 8)
  chk "$d: image received (width ${w:-none})" "$(yes_if "[ -n '$w' ]")"
  j=$(field /$d/camera/image_compressed format 8)
  chk "$d: compressed image received (${j:-none})" "$(yes_if "[ -n '$j' ]")"
done

if [ "$1" = "mission" ]; then
  echo "Mission nodes"
  for d in uav1 uav2; do
    p=$(field /$d/agent/status phase)
    chk "$d: drone_agent status (phase ${p:-none})" "$(yes_if "[ -n '$p' ]")"
    k=$(field /$d/payload/kits_left data)
    chk "$d: payload (kits ${k:-none})" "$(yes_if "[ -n '$k' ]")"
  done
  l=$(field /fleet/status lost)
  chk "fleet_manager: /fleet/status (lost: ${l:-no data})" "$(yes_if "[ -n '$l' ] && [ '$l' = '[]' ]")"
  b=$(timeout 6 ros2 topic echo --once /mission/boundary 2>/dev/null | grep -c "x:")
  chk "boundary loaded ($b corners)" "$(yes_if "[ $b -ge 3 ]")"
  for d in uav1 uav2; do
    np=$(timeout 6 ros2 topic echo --once /$d/lanes 2>/dev/null | grep -c "position:")
    chk "$d: sweep lanes ($np waypoints)" "$(yes_if "[ $np -ge 2 ]")"
  done
  s=$(field /mission/status state)
  chk "mission_manager: state ${s:-no data} (READY means press Start)" "$(yes_if "[ -n '$s' ]")"
  h=$(curl -s -o /dev/null -w "%{http_code}" http://localhost:8080/state)
  chk "operator display http://localhost:8080 (HTTP $h)" "$(yes_if "[ '$h' = '200' ]")"
else
  echo "Mission nodes: run 'check_sim.sh mission' after starting sim_mission.launch.py"
fi
