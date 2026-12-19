# Monograph 05: Climbing Construction Rover Hardware & Tabletop Proof-of-Concept MVP

> **Series:** Colonize Research Monographs · **Focus:** Physical robot–brick co-design for ground climbing rovers, deriving a buildable ~$190 tabletop COTS MVP grounded in TERMES, SRoCS, and CorelliaLab's prior hardware designs, plus a scaling map to lunar ISRU flight hardware.

---

## 1. The Cardinal Rule of Collective Construction Hardware: Co-Design Robot and Brick

The single most important hardware finding across two decades of collective robotic construction (Petersen et al., 2011; Jenett & Cheung, 2017; Allwright et al., 2019; Smith et al., 2025) is that **you should never design the robot and the building material independently**:

- Trying to pick up arbitrary, slippery bricks on uneven terrain forces a 6-DOF manipulator, stereo depth SLAM, force-torque wrists, and `>$10,000` per unit — destroying swarm scalability.
- Conversely, transferring **geometric alignment** and **local registration** into passive features on the brick (chamfered interlocking bosses, magnetic detents, printed fiducials) lets a **3-actuator, sub-$200 rover** operate with zero cumulative localization drift!

This mirrors the exact philosophy in [CorelliaLab/slugbot_gemini](https://github.com/CorelliaLab/slugbot_gemini) (`$164` decentralized ESP32-S3 node with tactile ring + 12-LED state halo) and [CorelliaLab/swarm_intelligence/hardware/DESIGN.md](https://github.com/CorelliaLab/swarm_intelligence) (`$360` local-sensing drone kit).

---

## 2. Comparing Ground-Climbing Morphologies

| Morphology | Reference System | Actuators | Step-Climb Ratio (step / body length) | Loose Regolith Traction | Brick Manipulation | MVP Cost & Complexity |
|---|---|---:|---:|---|---|---|
| **1. 3-Spoke Whegs (Wheel-Legs)** | Harvard **TERMES** (Petersen et al., RSS 2011) | **2 drive + 1–2 arm** (`3–4` total) | **~0.26–0.32** (`45 mm` step on `175 mm` body!) | Good with wide grouser tips | Front pivoting arm carries brick over chassis | **Lowest (~$185)**; trivial kinematics, easy 3D printing |
| **2. Articulated Flipper Tracks** | Mini PackBot / Lunar Crawler | 2 track + 2 flipper + 2 arm (`6` total) | ~0.35–0.45 | **Best** on deep powdery regolith | Front fork or dorsal gantry | Moderate-High (`$450–$900`); belt slip & tensioning headaches |
| **3. Relative Lattice Inchworm** | MIT CBA **BILL-E / MILAbot** (Jenett & Cheung, 2017; Smith et al., 2025) | 5–6 bus servos (`5–6` total) | **1.00** (climbs vertical walls!) | **Poor** (requires structured lattice floor) | Dual-purpose gripper feet | Moderate (`$300–$550`); restricted to open truss lattices |
| **4. Forklift Wheeled Rover (Non-Climbing)** | IRIDIA **BuilderBot** (Allwright et al., *HardwareX* 2019) | 2 diff-drive + 1 Z-lift stepper + gripper (`4` total) | **0** (builds 3 tiers high from ground only) | Good on flat lab arena | Vertical Z-mast + magnetic end effector | Moderate (`$400+`); structure height capped by robot mast height |

### Selected MVP Morphology: **TERMES-Class Wheg Rover (`Colonize-M1`)**
For our ground-climbing single-object demo (and real tabletop buildability), **synchronized 3-spoke whegs + front 2-DOF lifting gripper** is the clear optimum:
- Climbs discrete `45 mm` brick steps cleanly without active suspension;
- Drives over both the flat lunar/lab arena floor and on top of placed bricks;
- Requires only **4 low-cost actuators** total (2 drive gearmotors + 2 arm/gripper servos), keeping both the physics rig in Rapier3D and the physical hardware simple, fast, and debuggable.

---

## 3. Co-Designed Passive Interlocking Corbel Brick

To build our **Corbelled Lunar Vault** (Monograph 03) both in Rapier3D physics and on a real tabletop:

### 3.1 Tabletop MVP Brick (`160 × 160 × 45 mm`, `~135 g`)
- **Geometry:** Square prism with **4 tapered pyramidal alignment bosses** on the top face (`6 mm` tall, `45°` chamfer) and matching recessed sockets on the bottom face. This passive mechanical funnel corrects up to **`±8 mm` lateral** and **`±5°` yaw** placement error automatically as gravity seats the brick!
- **Corbel Shear Lock & Passive Stability:**
  - Standard interlocking bricks sit at integer `(x, z)` grid slots or half-step (`0.5` brick) staggered corbel offsets (adding secondary half-step alignment recesses on the underside lets a corbelled brick lock cleanly at a `0.35–0.5` brick inward overhang once its outer counterweight brick sits behind it!).
  - Four small `6 × 3 mm` N52 neodymium magnets (embedded flush inside the top/bottom boss centers, alternating polarity or freely rotating spherical magnets as in SRoCS — Allwright et al., 2019) provide tactile snap-seating without requiring active fasteners, while remaining weak enough that an **unsupported corbel still tips under gravity** if the counterweight rule is violated!
- **Local Registration Fiducial (Zero-Drift Sensing):**
  - High-contrast matte vinyl sticker on the top face carrying a **36h11 / 16h5 AprilTag** (or high-contrast radial bar pattern like TERMES) encoding brick orientation and local alignment center, plus distinct border color strips indicating `FOUNDATION` / `BUTTRESS` / `CORBEL` / `RAMP_TEMP` / `KEYSTONE` (mirroring SRoCS's visual cues using passive stickers instead of `$40` electronic bricks!).
- **Fabrication:** Hollow 3D-printed PLA shell (`~1.8 mm` walls, `10%` gyroid infill, `~135 g`, `~$1.90` filament + magnets per brick) or CNC-routed high-density EVA/XPS foam (`~120 g`, matching TERMES's `165–210 g` foam bricks).

```mermaid
flowchart LR
    subgraph Brick["Passive Interlocking Corbel Brick (160 x 160 x 45 mm)"]
        B1["Top 4x Chamfered Bosses (+/-8mm Passive Funnel)"]
        B2["Top AprilTag 16h5 Fiducial (Zero-Drift Pose Reset)"]
        B3["Bottom Dual-Grid Recesses (Full & Corbel Half-Step Offset)"]
        B4["Flush Spherical Magnet Detents (Snap Seat, Still Tips Without Counterweight)"]
    end
    subgraph Rover["Colonize-M1 Wheg Rover (145 x 115 x 95 mm, ~620 g)"]
        R1["ESP32-S3 MCU + 12-LED WS2812B Status Ring"]
        R2["2x N20/GA25 Gearmotors + 4x Synchronized 3-Spoke Whegs"]
        R3["2-DOF Front Arm + Compliant Parallel Gripper (2x Metal Servos)"]
        R4["Forward VL53L5CX 8x8 ToF Matrix (Step, Cliff, Brick, Teammate)"]
        R5["Downward Optical/IR Registration + 6-Axis IMU (Tilt/Climb)"]
    end
    B1 -. "Mechanical Self-Alignment" .-> R3
    B2 -. "Per-Step Zero-Drift Registration" .-> R5
    B3 -. "1-Step Climb Geometry (45mm)" .-> R2
```

---

## 4. `Colonize-M1` Tabletop PoC Rover Architecture & BOM

Designed as a direct hardware evolution of `slugbot_gemini` (same `ESP32-S3`, `2S LiPo`, `WS2812B` state ring, `ArUco/AprilTag` overhead logging compatibility) specialized for 3D climbing and brick handling:

### 4.1 Mechanical & Kinematic Envelope
- **Footprint:** `145 mm (L) × 115 mm (W) × 95 mm (H)` — slightly narrower than the `160 mm` brick width so a rover cleanly fits on a single brick lane and turns `90°` in place on top of one brick!
- **Mass:** `~620 g` (giving a `4.6:1` robot-to-brick mass ratio; center of mass sits low between axles so climbing a `45 mm` step while carrying a `135 g` brick centered over the chassis stays well inside the static stability triangle).
- **Whegs:** Four `68 mm` diameter 3-spoke wheel-legs (front & rear pairs mechanically phased via timing belt or geared side-plates so left/right sides act as skid-steer differential drive while climbing straight over `45 mm` vertical steps).
- **2-DOF Brick Arm:** Parallel four-bar front lift arm keeps the carried brick level through a `135°` arc — from ground/front-brick pickup (`z = 0`) up over the rover's center of mass during transit/climbing, then forward to seat a brick cleanly at `(+1, 0)` ahead (or `(+1, +1)` one step up on the next course!).

### 4.2 Local Sensor Suite (Zero Global Positioning Required)
1. **Forward `VL53L5CX` 8×8 Multizone Time-of-Flight (ToF) Array (`$12`):** Replaces TERMES's 5 ultrasonic transducers with a single tiny I²C sensor outputting a 64-zone depth map at `15 Hz` — simultaneously detects (a) a brick directly ahead to climb/align, (b) a drop-off cliff ($\Delta z \ge 2$) ahead, (c) a teammate rover blocking the ramp, and (d) whether a slot ahead is empty or filled!
2. **Downward `ESP32-S3` Micro-Camera / 4× `TCRT5000` IR Array (`$8`):** Reads the brick's top fiducial pattern after each step to zero out lateral & yaw drift before executing the next turn or placement.
3. **6-Axis IMU (`ICM-42688-P` or `MPU-6050`, `$4`):** Measures chassis pitch (`> 18°` confirms active step climb; `< 3°` confirms level seating on top of the new brick; sudden pitch spike detects slip/tipping!).
4. **12-LED `WS2812B` Halo Ring + Optional `ESP-NOW` Short-Range Beacon (`$3`):** Broadcasts FSM state visually (and optionally transmits 1-byte contact-gossip payloads like `KEYSTONE_LOCKED` at ultra-low TX power mimicking local range-and-bearing!).

### 4.3 Concrete Tabletop MVP Bill of Materials (Per Rover, 1-Off Pricing)

| Subsystem | Component | Qty | Est. Unit Cost (USD) | Subtotal |
|---|---|---:|---:|---:|
| **Compute & Radio** | ESP32-S3 Dev Board (with camera header / PSRAM) | 1 | $11.00 | $11.00 |
| **Drive Motors** | GA25-370 12V/6V Metal Gearmotor w/ Hall Encoders (100 RPM) | 2 | $12.50 | $25.00 |
| **Motor Driver** | Dual H-Bridge (`TB6612FNG` or `DRV8833` breakout) | 1 | $4.50 | $4.50 |
| **Arm & Gripper Servos** | High-torque metal-gear servos (`DS3218` lift + `MG90S` gripper) | 2 | $14.00 / $5.00 | $19.00 |
| **3D Depth / Step Sensor** | `VL53L5CX` 8×8 Multizone ToF Breakout (I²C) | 1 | $14.00 | $14.00 |
| **Downward Registration** | `OV2640` micro-cam module + white LED ring (or 4× `TCRT5000` IR) | 1 | $9.00 | $9.00 |
| **IMU** | `MPU-6050` / `BMI270` 6-axis IMU breakout | 1 | $4.00 | $4.00 |
| **Visual State Ring** | 12-LED `WS2812B` NeoPixel Ring (37 mm) | 1 | $3.50 | $3.50 |
| **Power & Regulation** | Protected 2S 1500 mAh LiPo + `5V 3A` Buck + BMS/Switch | 1 | $22.00 | $22.00 |
| **Mechanics & Chassis** | 3D-printed PETG chassis, 4× TPU-tipped whegs, 4-bar arm, bearings, fasteners | 1 | $38.00 | $38.00 |
| **Wiring & Misc** | Custom protoboard/PCB, JST connectors, silicone wire | 1 | $18.00 | $18.00 |
| **Total per Rover** | **Complete Decentralized Tabletop Builder** | — | — | **~$168** |
| **Arena Brick Set** | 80× 3D-printed PLA/foam interlocking corbel bricks + magnets + AprilTags | 80 | ~$1.90 | **~$152** |

A complete **4-rover + 80-brick physical tabletop swarm** costs **`~$825` total** — well within an independent lab/hobbyist budget and directly aligned with the `$164` Slugbot hardware ethos!

---

## 5. Scaling Path: Tabletop MVP → Lunar Flight Architecture

| Subsystem | Tabletop PoC MVP (`Colonize-M1`) | Lunar Surface Flight Equivalent (ESA `STACK` / NASA ISRU) |
|---|---|---|
| **Gravity & Payload** | Earth `9.81 m/s²`, `135 g` PLA bricks (`4.6:1` robot/brick mass) | Lunar `1.62 m/s²` (`1/6 g`!), `15–25 kg` sintered basalt bricks (`2.5–4 kg` lunar weight!) |
| **Interlocking Geometry** | Chamfered bosses + spherical magnets | **Osteomorphic / topological interlocking** dry-stacked sintered regolith bricks (ASCE 2024; ESA `STACK`) — zero magnets or mortar needed! |
| **Local Registration** | Printed AprilTag 16h5 + downward micro-cam | Molded high-relief geometric fiducial / retroreflective notch scanned by structured-light/ToF (immune to lunar dust coating!) |
| **Locomotion** | 3-spoke TPU-tipped whegs | Titanium spring-mesh whegs / grousered articulated rockers (dust-tolerant sealed brushless hubs) |
| **Power & Recharge** | 2S LiPo manual swap (~35 min runtime) | Inductive docking pad at Lander/Solar depot; automatic response-threshold `RECHARGE` return at 25% SoC |
| **Brick Supply** | Pre-stacked depot tray on lab bench | Regolith scoop + solar/microwave sinter kiln feeding sintered bricks onto an automated depot conveyor |

---

## 6. Verified References

1. Petersen, K., Nagpal, R., & Werfel, J. (2011). TERMES: An autonomous robotic system for three-dimensional collective construction. *RSS VII*. URL: [rss07/p35.pdf](https://www.roboticsproceedings.org/rss07/p35.pdf).
2. Jenett, B., & Cheung, K. (2017). BILL-E: Robotic platform for locomotion and manipulation of lightweight space structures. *AIAA SciTech*. URL: [MIT CBA PDF](https://cba.mit.edu/docs/papers/17.06.scitech.bille.pdf).
3. Allwright, M., Bhalla, N., Pinciroli, C., & Dorigo, M. (2019). An open-source multi-robot construction system (BuilderBot & Stigmergic Blocks). *HardwareX*, 5, e00050. URL: [ResearchGate Fulltext](https://www.researchgate.net/publication/329516600_An_open-source_multi-robot_construction_system).
4. NASA JPL. *Open Source Rover (OSR)* — open-hardware 6-wheel planetary rocker-bogie reference design. GitHub: [nasa-jpl/open-source-rover](https://github.com/nasa-jpl/open-source-rover).
5. Olson, E. / AprilRobotics. *AprilTag Visual Fiducial System*. GitHub: [AprilRobotics/apriltag](https://github.com/AprilRobotics/apriltag).
6. ASCE Earth & Space (2024). *Topological Interlocking Bricks for Habitat Construction in Lunar Gravity*. DOI: [10.1061/9780784485736.076](https://ascelibrary.org/doi/10.1061/9780784485736.076).
7. Smith, M. M. et al. (2025). Hierarchical discrete lattice assembly (MILAbot digital twin & realignment recovery). *ACM SCF '25*. URL: [arXiv:2510.13686](https://arxiv.org/html/2510.13686v1).
8. CorelliaLab (2026). *Slugbot v5: $164 Decentralized Node* & *Hive Hardware Design*. GitHub: [CorelliaLab/slugbot_gemini](https://github.com/CorelliaLab/slugbot_gemini), [CorelliaLab/swarm_intelligence](https://github.com/CorelliaLab/swarm_intelligence).
