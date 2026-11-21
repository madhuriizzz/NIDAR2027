# NIDAR M1 RescueSwarm — Swarm Coordination Algorithm Design

## 1. Design Goals

This algorithm must satisfy the jury's pass/fail criterion for **Multi-Drone Collaborative Mission Execution (50 pts)**:
> "Two or more drones operate as one coordinated mission system with shared mission execution, common mission logic, and no independent manual control."

Translation for us: the drones must **share a mission plan, avoid redundant search, hand off tasks intelligently, and report through one interface** — without a human touching anything mid-mission.

We're designing for **3 drones** (per our roadmap decision) searching a **10-hectare area** with **up to 10 survivors**.

---

## 2. Overall Architecture

```mermaid
graph TD
    A[Ground Control Station<br/>Central Coordinator] -->|Sector Assignment| D1[Drone 1]
    A -->|Sector Assignment| D2[Drone 2]
    A -->|Sector Assignment| D3[Drone 3]
    D1 -->|Detection Reports, Telemetry| A
    D2 -->|Detection Reports, Telemetry| A
    D3 -->|Detection Reports, Telemetry| A
    A -->|Task Assignment: Drop| D1
    A -->|Task Assignment: Drop| D2
    A -->|Task Assignment: Drop| D3
    A -->|Unified Display| OP[Single Operator]
```

**Key design decision: centralized coordination, decentralized execution.**
- The GCS is the single source of truth (satisfies the "single GCS" 50-pt requirement automatically as a side effect of this architecture).
- Each drone executes its own flight autonomously once given a sector/task — it doesn't wait on the GCS for every decision, only for area assignment (once, at mission start) and drop-task assignment/reassignment (event-driven, rare).
- This keeps the system resilient: if the radio link to one drone briefly drops, that drone continues its last known search pattern rather than freezing.

---

## 3. Phase 1: Area Division (Mission Start, One-Time)

### Algorithm: Equal-Width Strip Decomposition + Boustrophedon Coverage

1. GCS receives/knows the mission area boundary (rectangle, or bounding-box of an irregular polygon).
2. Divide the area into **3 equal-area vertical strips** (width = total_width / 3), one per drone.
   - Rationale: simplest to guarantee zero overlap, easiest to verify visually for the jury, and trivially scales if you ever add/lose a drone.
3. Within each strip, generate a **boustrophedon ("lawnmower") path**: parallel horizontal passes spaced by your camera's effective ground swath width (computed from camera FOV × flight altitude), turning at each strip edge.
4. Each drone receives its strip boundary + generated waypoint list **before takeoff** — this is "common mission logic," not manual control, since it's generated once by shared algorithm, not adjusted live by a human.

**Why not a fancier algorithm (e.g., Voronoi/auction-based partitioning)?**
Because for a rectangular-ish known area, strip decomposition gives *provably* zero overlap and 100% coverage with far less software risk. Save algorithmic sophistication for where it actually earns points (detection accuracy, drop precision) — coordination logic just needs to be **demonstrably correct and collision-free**, not clever.

---

## 4. Phase 2: Detection & Reporting (During Search)

1. As each drone flies its boustrophedon path, its onboard companion computer runs the detection model continuously.
2. On a detection with confidence above threshold, the drone sends a **DETECTION_REPORT** message to the GCS containing: drone ID, estimated survivor GPS coordinates, confidence score, timestamp.
3. **Deduplication at the GCS**: if a new detection report's coordinates are within a threshold distance (e.g., 3m) of an already-confirmed survivor, it's merged as a re-detection, not a new survivor. This matters because your camera may re-see the same person from an adjacent strip pass, or another drone's strip edge may overlap slightly with detection range even if search paths don't overlap.
4. GCS maintains a **Survivor Registry**:

| Survivor ID | Position | Status | Assigned Drone | Delivery Status |
|---|---|---|---|---|
| S1 | (lat, lon) | Confirmed | Drone 2 | Pending |
| S2 | (lat, lon) | Confirmed | Drone 2 | Delivered |

---

## 5. Phase 3: Task Assignment (Drop Logic)

### Default rule: self-assignment
The drone that detects a survivor is almost always the best-positioned drone to deliver to it (it's already nearby). **Default behavior: the detecting drone autonomously breaks from its search pattern, delivers, then resumes its own path from where it left off.**

### Exception handling: reassignment triggers
The GCS reassigns a drop task to a *different* drone only if the detecting drone cannot service it:
- It has already used its onboard payload capacity (if you equip each drone with only 1 kit — see note below)
- It is below a battery threshold reserved for RTH
- It is currently mid-delivery to a different, closer survivor

**Reassignment algorithm (simple greedy nearest-available-agent):**
```
For each unassigned confirmed survivor:
    candidates = [drones that are idle/searching AND have payload capacity AND battery above reserve threshold]
    if candidates is empty:
        leave survivor in queue, retry next cycle
    else:
        assign to argmin(distance(candidate.position, survivor.position))
```

### Payload capacity design choice — recommend **carrying 3-4 kits per drone**, not just 1
With up to 10 survivors and 3 drones, if each drone only carries one kit, you're forced into complex re-supply logistics (return to base, reload, relaunch) which burns your 30-minute mission window and adds huge risk. Carrying multiple kits per drone (weight budget permitting) means each drone can independently service several survivors in its own sector without ever needing reassignment in the common case — reassignment becomes a rare edge case, not the backbone of your logic. This is a mechanical/weight trade-off to discuss with your payload engineer early.

---

## 6. Phase 4: Per-Drone State Machine

```mermaid
stateDiagram-v2
    [*] --> Takeoff
    Takeoff --> Search
    Search --> Detect: survivor found
    Detect --> ReportToGCS
    ReportToGCS --> Search: not assigned to self
    ReportToGCS --> Approach: assigned to self
    Approach --> Drop
    Drop --> ConfirmDelivery
    ConfirmDelivery --> Search: resume path
    Search --> MissionComplete: sector fully covered + all own survivors delivered
    MissionComplete --> ReturnToHome
    ReturnToHome --> Land
    Land --> [*]

    Search --> FailsafeRTH: low battery / comm loss / geofence breach
    Approach --> FailsafeRTH: low battery / comm loss
    FailsafeRTH --> Land
```

**Important**: the fail-safe transitions (bottom of diagram) are *automatic and drone-local* — they must trigger without needing GCS confirmation, since comm loss is one of the triggers. This satisfies Rule 8.19's fail-safe requirements without adding manual intervention risk.

---

## 7. Communication Protocol (Local Radio Only — No GSM/LTE/Internet)

Simple message types over your telemetry radio link (900MHz/433MHz or local WiFi mesh, no internet uplink):

| Message | Direction | Payload |
|---|---|---|
| `HEARTBEAT` | Drone → GCS | drone_id, position, battery %, state, timestamp |
| `DETECTION_REPORT` | Drone → GCS | drone_id, estimated survivor position, confidence, timestamp |
| `TASK_ASSIGN` | GCS → Drone | survivor_id, target position |
| `DELIVERY_CONFIRM` | Drone → GCS | survivor_id, drone_id, actual drop position, timestamp |
| `SECTOR_ASSIGN` | GCS → Drone | sector boundary + waypoint list (sent once, pre-mission) |
| `ABORT` | GCS → Drone | emergency stop (manual override — logged as intervention if used) |

Suggestion: implement this over MAVLink custom messages if you're building on ArduPilot/PX4 (cleanest integration path), or a lightweight JSON-over-serial/radio protocol if building a simpler custom link. Either way, keep the schema this simple — don't over-engineer the protocol; the judges care about *behavior*, not protocol elegance.

---

## 8. What Counts as "Manual Intervention" — Design To Avoid It

Per Rule 8.16, treat these as manual intervention (each -50 pts if used during the timed mission):
- Manually editing a waypoint or flight path
- Manually triggering a payload release
- Manually tagging a survivor location
- Manually replanning the mission

**Design implication**: your `TASK_ASSIGN` and `SECTOR_ASSIGN` messages must be generated by the coordination algorithm automatically, not typed/clicked by the operator during the mission. The operator's role during the timed run should be limited to **monitoring the dashboard and being ready to hit ABORT only in a genuine safety emergency** (which is allowed and not itself a manual-intervention penalty — it's a safety failsafe, not mission control).

---

## 9. Testing Strategy Before Real Hardware

Simulate first (see `swarm_simulation.py` alongside this doc):
1. Validate area division produces zero overlap and full coverage
2. Validate detection deduplication logic doesn't create false-duplicate survivors or miss re-detections
3. Validate task assignment handles the "payload full" and "battery low" edge cases correctly
4. Only once simulation logic is solid, port the exact same assignment/state-machine logic onto real companion computers talking over real radios

This lets your software team validate coordination logic for weeks before a single real flight test — cheap iteration before expensive/risky field iteration.
