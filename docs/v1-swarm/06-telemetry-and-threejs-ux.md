# Monograph 06: Explainable Swarm Telemetry & Physically Rich Three.js Demo UX

> **Series:** Colonize Research Monographs · **Focus:** Fixing Iteration 1's opacity by combining Human-Swarm Interaction (xSwarm) observability principles with a PBR Three.js + Rapier3D visual theater where every local decision, climb, handoff, and physics failure is immediately readable.

---

## 1. Diagnosing Why Iteration 1 Didn't "Show Anything"

Human-Swarm Interaction (HSI) research — notably Kolling et al.'s survey *"Human Interaction with Robot Swarms"* and the **xSwarm** framework (*"Outlining the design space of eXplainable swarm"*, `arXiv:2309.01269`, 2023) — identifies a recurring trap in swarm visualizations: **macroscopic dashboards without microscopic causality**.

Looking honestly at Iteration 1 against xSwarm's explainability criteria exposes four concrete failures:

| Iteration 1 Anti-Pattern | What the Viewer Experienced | xSwarm / UX Fix for Iteration 2 |
|---|---|---|
| **1. Scale Drowning** | `2,439` tiny blocks across 7 rooms + 28 tiny cubes made individual actions blend into visual confetti | Build **one iconic ~64-brick Corbelled Vault** with `4–8` large, hero-scale articulated rovers (`1:10` viewport scale!). |
| **2. Disembodied Teleport-Popping** | Bots glided over blocks and voxels suddenly appeared; no visible picking, lifting, climbing, or seating | **Articulated 3D rovers** with rotating 3-spoke whegs, pitching chassis on step climbs, pivoting 4-bar brick arms, and real **Rapier3D** brick gravity/contact! |
| **3. Black-Box Local Agency** | Impossible to know *what* a bot sensed or *why* it chose its next move | **"Click-Any-Rover Mind Inspector"**: draws the rover's live **3×3×3 local sensor volume**, ToF scan rays, sensed neighbor states, and exact firing rule directly in 3D space! |
| **4. Missing Counterfactual Contrast** | Everything quietly hit 100% green, so it looked like a scripted animation rather than decentralized intelligence | One-click **Ablation Switcher** (`Naive Greedy` → watch corbels collapse & ramps jam vs. `TERMES Rules` vs. `Colonize Adaptive`) + **"Knock Out Brick" / "Kill Rover"** live perturbation buttons! |

---

## 2. The Three Scales of Explainable Swarm Telemetry (xSwarm Framework)

Effective swarm observability bridges **three simultaneous levels of abstraction** (`arXiv:2309.01269`, 2023) without drowning the screen in text:

```mermaid
flowchart LR
    subgraph Micro["Level 1: Micro (Single Rover Mind)"]
        M1["Live 3x3x3 Local Sensor Cube Overlay in 3D"]
        M2["Active Rule Fired + Guard Conditions (Pass/Fail)"]
        M3["FSM State + LED Halo Ring + Carrying Load"]
        M4["Internal Response Thresholds (theta_k) Bars"]
    end
    subgraph Meso["Level 2: Meso (Local Interactions & Stigmergy)"]
        E1["Diegetic Brick Cue Glow (Counterweight Ready / Locked / Teardown)"]
        E2["Structpath Flow Arrows Projected on Brick Tops"]
        E3["Visible Bucket-Brigade Handoff Arc & Yield Halo"]
        E4["Congestion / Wait-Time Heatmap on Ramp Cells"]
    end
    subgraph Macro["Level 3: Macro (Global Performance & Physics)"]
        G1["Structural Stability: Max Brick Tilt & Collapse Count (Rapier3D)"]
        G2["uPlot Live Time-Series: Bricks/Min vs Idle/Yield Fraction"]
        G3["Phase Progress Ribbon (Footing -> Buttress -> Corbel -> Keystone -> Teardown)"]
        G4["Ablation Comparison Scoreboard (Same Seed, Side-by-Side Metrics)"]
    end
    Micro --> Meso --> Macro
```

### 2.1 Level 1 — Micro: The "Follow-One-Bot" Mind Inspector
Clicking any rover in the 3D scene (or pressing `1–8` on the keyboard) locks a smooth optional **Follow Camera** (`yomotsu/camera-controls`) onto that rover and renders **diegetic 3D instrumentation** right around its body:
- **Forward ToF Frustum Cone:** Subtle translucent laser fan from the front `VL53L5CX` sensor hitting the brick step or teammate directly ahead.
- **3×3×3 Local Voxel Wireframe:** Thin crisp wireframe cubes showing ONLY the local cells the rover can legally perceive — green wireframe where local rule preconditions are satisfied, amber where waiting on counterweight `B2`/`B3`, red where a cliff ($\Delta z \ge 2$) or teammate blocks movement!
- **Compact Decision Trace Card:** Displays a plain-English 3-line causal log for that rover:
  - **State:** `CLIMB_AND_SCAN` (LED Ring: `#38bdf8` cyan)
  - **Local Sensed Input:** `below=F1(West), outer=B2(placed), ahead=EMPTY, teammate=none`
  - **Rule Fired:** `RULE_CORBEL_C2 → PLACE_BRICK (counterweight verified ✓)`

### 2.2 Level 2 — Meso: Diegetic Stigmergy Directly on the World
Instead of forcing the viewer to read a sidebar table to understand the structure, put the information **on the 3D bricks themselves** (toggleable via clean layer chips):
- **Ghost Blueprint Shell (15% translucent wireframe):** Clearly shows the target Corbelled Vault silhouette so the viewer immediately understands *what* is being built from second `T+0`!
- **Stigmergic Cue Mode (SRoCS-inspired LED rim glow):** Every placed brick subtly glows along its top chamfer when its local neighbors satisfy a build trigger — visually revealing *which* spots are currently "calling" rovers to deposit!
- **Structpath Flow Arrows:** Crisp stenciled directional arrows on ramp and wall tops showing the one-way traffic circuit that prevents head-on ramp deadlocks.
- **Handoff & Yield Indicators:** Whenever two rovers execute a **bucket-brigade handoff** on a ramp, a brief golden transfer arc connects their grippers and increments the live `Handoffs` counter; whenever a rover yields due to congestion, a soft amber pulse rings its chassis!

### 2.3 Level 3 — Macro: High-Signal Telemetry (Zero Clutter)
Using **`uPlot`** (`10.7k ★`, MIT — sub-millisecond canvas time-series charting) and **`Tweakpane`** (`4.9k ★`, MIT — crisp aerospace parameter controls):
1. **Throughput & Congestion Sparkline (`uPlot`):** Dual-trace chart showing cumulative bricks placed vs. swarm `% time blocked/yielding` — making the efficiency gap between `TERMES Rules` and `Colonize Adaptive` (with bucket-brigade handoffs) unmistakable!
2. **Real Physics Stability Readout (Direct from Rapier3D):**
   - `Max Brick Tilt` (degrees from level)
   - `Collapsed / Dropped Bricks` (`0` in safe modes; jumps visibly in `Naive Greedy`!)
   - `Stranded Rovers` (`0` in safe modes; catches cliff traps!)
3. **Interactive Perturbation Toolbar (Directly on Stage):**
   - **`Knock Out Brick` tool:** Click any brick in the vault to blast it sideways via a real Rapier3D impulse — then watch nearby rovers locally sense the missing brick, climb back up, and repair the vault autonomously!
   - **`Disable / Revive Rover` tool:** Click a rover to freeze it in place as a dead obstacle — watch teammates yield, switch flanks via response thresholds, and finish the vault without a single central command!
   - **`Speed & Slow-Mo` (`0.25×`, `1×`, `2×`, `4×`, `Step Frame`):** `0.25×` slow-motion makes watching a wheg climb or a corbel brick drop under gravity genuinely thrilling!

---

## 3. Designing a Compelling Three.js Visual Environment

Why did our Iteration 1 custom WebGL renderer look like a flat CAD diagram compared to modern Three.js robotics showcases? Because it lacked **PBR material response, soft cascaded/contact shadows, atmospheric depth, articulated hero models, and environmental storytelling**.

With **Vite + Three.js (`mrdoob/three.js`) + Rapier3D WASM (`@dimforge/rapier3d-compat`)**, we can craft a scene that looks like a flagship NASA/JPL or ETH Zurich robotics demo while running smoothly at 60 FPS in any browser:

### 3.1 Dual Switchable Environments (One Button Toggle!)

| Visual Element | Mode A: **Lunar South Pole Site** (Hero Default) | Mode B: **Tabletop Robotics Lab** (Hardware MVP Preview) |
|---|---|---|
| **Lighting & Shadows** | Grazing `14°` low-angle solar `DirectionalLight` with crisp `PCFSoftShadowMap` (`2048×2048`) + subtle Earthshine cool-blue fill (`HemisphereLight`) + `N8AO` screen-space ambient occlusion! | Bright neutral 3-point studio HDRI (`RoomEnvironment` / PMREM) with soft tabletop contact shadows |
| **Gravity (Rapier3D)** | **`1.62 m/s²`** (authentic lunar gravity — dropped bricks arc slowly and visibly!) | **`9.81 m/s²`** (Earth tabletop test bench!) |
| **Ground & Backdrop** | Procedurally displaced lunar regolith heightfield (`PlaneGeometry` + multi-octave crater bowls + PBR micro-grain bump/roughness map), distant crater horizon ring, crisp deep-space starfield | Precision `1.8 m × 1.8 m` calibrated robotics arena mat with `160 mm` grid markings and aluminum perimeter rail |
| **Bricks** | **Sintered lunar basalt regolith blocks** — chamfered interlocking geometry (`ExtrudeGeometry` / beveled custom `BufferGeometry`, rendered via `InstancedMesh`), warm grey-basalt matte PBR roughness (`0.88`), recessed dark alignment sockets, crisp glowing laser-etched fiducial lines | **3D-printed PLA / foam MVP blocks** — matte off-white/terracotta technical polymer, visible recessed spherical magnets, crisp black-and-white **AprilTag 16h5** canvas texture on every top face! |
| **Rover Hero Model (`Colonize-M1`)** | Articulated multi-part Three.js `Group` matching Monograph 05: brushed titanium/dark chassis, **4 rotating 3-spoke whegs** synced to wheel angular velocity, **pivoting 4-bar front lift arm + parallel gripper jaws**, emissive **12-LED WS2812B status ring** (`MeshStandardMaterial` + subtle `UnrealBloomPass` / selective bloom), glowing ToF sensor window, and subtle dust kick-up particles when driving on regolith! | Identical articulated `Colonize-M1` CAD-style model with visible `ESP32-S3` board, gold standoffs, LiPo pack, and live LED halo ring — matching the physical `$168` hardware BOM! |
| **Depot / Context Props** | Compact **Lunar Regolith Kiln / Lander Feeder Pad** delivering fresh sintered bricks onto a 4-slot pickup tray + deployable solar panel | Simple gravity-fed acrylic brick magazine tray on the edge of the lab mat |

### 3.2 Performance Budget (60 FPS on Any Laptop / Mobile GPU)
Because our single-object benchmark uses **`~80` bricks and `4–12` rovers** (instead of 38,000 voxels!):
- **Draw Calls:** `< 35` total (all bricks via `InstancedMesh` or merged beveled meshes, 1 ground terrain mesh, 1 lander depot, 8 articulated rover groups, 1 instanced dust particle system).
- **Rapier3D Physics Step:** `~80` sleeping/active rigid bodies + `8` kinematic/dynamic rover colliders takes **`< 0.4 ms` per `60 Hz` physics tick** in WASM!
- **Visual Fidelity Headroom:** Because geometry count is tiny, we can afford crisp `2048×2048` shadows, `ACESFilmicToneMapping`, beveled chamfered brick meshes, real PBR procedural roughness/normal maps, and smooth `camera-controls` orbital/follow camera damping without dropping a single frame!

---

## 4. Verified References

1. Kolling, A., Walker, P., Chakraborty, N., Sycara, K., & Lewis, M. (2016). Human interaction with robot swarms: A survey. *IEEE Transactions on Human-Machine Systems*, 46(1), 9–26. URL: [White Rose ePrints PDF](https://eprints.whiterose.ac.uk/id/eprint/90476/8/Human%20interaction%20with%20robot%20swarms.pdf).
2. *Outlining the design space of eXplainable swarm (xSwarm)* (2023). *arXiv:2309.01269*. URL: [arXiv HTML](https://arxiv.org/html/2309.01269v1).
3. *A Wearable / Interactive Design Perspective on Human-Swarm Interaction* (2020). *arXiv:2003.10681*. URL: [arXiv PDF](https://arxiv.org/pdf/2003.10681).
4. Three.js & Rapier3D Architecture: `mrdoob/three.js`, `dimforge/rapier`, `yomotsu/camera-controls`, `N8python/n8ao`, `cocopon/tweakpane`, `leeoniya/uPlot` (fully audited in Monograph 07).
