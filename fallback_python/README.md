# NIDAR M1 RescueSwarm — Python fallback

Plain-Python version of the swarm system. Tag this in git as `v0-python-fallback`.
No ROS needed. Python 3.9+; `pip install -r requirements.txt` (only the simulation
and KML tool use matplotlib/shapely; the live GCS and drone agents use the standard library).

## Files
| File | What it does |
|---|---|
| `protocol.py` | Shared message types, area split, search-path generator, constants |
| `gcs_coordinator.py` | Ground station: registers drones, removes duplicate detections, assigns drops, retries |
| `drone_agent.py` | One per drone: search, detour to deliver, fly back to resume point, heartbeat |
| `cbba.py` | Decentralised task allocation (CBBA), pure Python, no dependencies |
| `compare_cbba_vs_greedy.py` | 2-drone Monte Carlo comparison of CBBA vs greedy assignment |
| `swarm_simulation.py` | Algorithm-only simulation, writes `swarm_simulation_result.png` |
| `kml_area_divider.py` + `sample_mission_area.kml` | Split a KML boundary into per-drone sectors and paths |
| `COORDINATION_DESIGN.md` | Design notes and message list |

## Run it
Live system on one machine (UDP on localhost), one terminal each:

    export NIDAR_NUM_DRONES=2        # default is 3
    python3 gcs_coordinator.py
    python3 drone_agent.py --id 1
    python3 drone_agent.py --id 2

In a drone terminal: `detect`, `detect X Y`, `status`, `quit`.

Simulation and comparison:

    python3 swarm_simulation.py
    python3 compare_cbba_vs_greedy.py
    python3 cbba.py                      # built-in sanity check
    python3 kml_area_divider.py sample_mission_area.kml --drones 2

## Known limitations
- Drone motion is simulated 2D. `flight_loop()` in `drone_agent.py` is where real flight-controller
  control (pymavlink) goes. There is no detection model or camera code here.
- Transport is UDP. Real radios or Wi-Fi replace `send_json` / `make_udp_socket` in `protocol.py`.
- `gcs_coordinator.py` uses greedy assignment. `cbba.py` is not wired into the live agents yet.
- No search-strip reassignment: if a drone fails, its unsearched area is not covered by the other.
- Detection only runs while searching in the simulation; live agents detect only on the `detect` command.
- Survivor duplicates are matched by a 3 m distance threshold at the GCS.
- No geofence, battery failsafe or comm-loss logic in this code. Those belong in the autopilot.
