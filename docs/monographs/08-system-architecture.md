# Monograph 08: Colonize v2 System Architecture — Synthesis & Implementation Blueprint

> **Series:** Colonize Research Monographs · **Status:** Target Architecture Specification · **Synthesizes:** Monographs `01` through `07`.

---

## 1. Architectural Vision

Iteration 1 proved we could verify a 7-room underground moonbase in software, but failed the **human-legibility test**: 28 dots editing 2,439 voxels hid *how* local swarm intelligence actually worked.

**Colonize v2** resets around one crystalline goal: **make decentralized 3D collective construction physically authentic, visually unforgettable, and scientifically falsifiable** — by having `4–12` articulated ground-climbing rovers autonomously build a single **Self-Supporting Corbelled Lunar Vault (~64 permanent + ~16 temporary ramp bricks)** inside a real **Rapier3D WASM** gravity simulation rendered in **Three.js PBR**, complete with a **Click-Any-Rover xSwarm Mind Inspector** and **one-click counterfactual ablations**.

---

## 2. Core Architectural Decision Records (ADRs)

| ID | Decision | Grounded In | Rationale |
|---|---|---|---|
| **ADR-1** | **Hero Target:** Self-Supporting **Corbelled Lunar Regolith Vault** (`~64` permanent + `~16` temporary ramp bricks, 4 tiers, open drive-through shelter) + `TERMES Pyramid` (30 bricks) sanity preset | [Monograph 03](03-target-object-benchmark.md) | Compact enough to track every brick visually; forces 1-step climbing, temporary ramp build/teardown, two-sided convergence, and **real gravity counterweight equilibrium** (breaks dramatically when rules are ablated!). |
| **ADR-2** | **Robot & Brick Co-Design:** Articulated **`Colonize-M1` 3-spoke wheg rover** + passive chamfered interlocking corbel bricks with AprilTag top registration | [Monographs 02](02-robotics-swarm-construction.md), [05](05-robot-hardware-mvp.md) | Only 4 actuators per rover, climbs 1 brick step cleanly, maps 1:1 to a buildable `~$168` ESP32-S3 tabletop hardware MVP and scales to ESA `STACK` sintered regolith masonry. |
| **ADR-3** | **Two-Layer Decentralized Control:** Offline **Structural Compiler** (precedence + counterweight DAG + one-way `structpath` + ramp lifecycle) + online **Response Thresholds & Bucket-Brigade Handoffs** | [Monographs 01](01-biology-hive-construction.md), [04](04-construction-algorithms.md) | Combines TERMES's provable deadlock/collapse freedom with biological adaptive division of labor and relay handoffs that break the $O(R)$ climbing throughput bottleneck. |
| **ADR-4** | **Browser Stack:** **Vanilla TypeScript + Vite + Three.js + `@dimforge/rapier3d-compat` + `camera-controls` + `three-mesh-bvh` + `tweakpane` + `uPlot` + `simplex-noise`** deployed statically to GitHub Pages | [Monographs 06](06-telemetry-and-threejs-ux.md), [07](07-oss-repos-and-resources.md) | Zero local install for the user; avoids React reconciler overhead in 60 Hz Rapier3D physics loops; borrows 85% of solved 3D/physics/UI boilerplate from 7 audited MIT/Apache-2.0 libraries. |
| **ADR-5** | **Strict ARGoS3-Style Headless Decoupling:** `compiler`, `physics`, `sensors`, and `controllers` have **zero Three.js/DOM imports** | [Monographs 02](02-robotics-swarm-construction.md), [07](07-oss-repos-and-resources.md) | Guarantees the **exact same Rapier3D physics & local sensor loop** runs headless in Node/Vitest for 5-seed ablation benchmarks and future `Hive` sep-CMA-ES evolution! |

---

## 3. High-Level System Architecture

```mermaid
flowchart TD
    subgraph Offline["1. Offline Blueprint Compiler (src/compiler/)"]
        BP["Target Structure Spec (Corbelled Vault / TERMES Pyramid)"] --> DAG["Precedence & Counterweight DAG + One-Way Structpath"]
    end

    subgraph Core["2. Deterministic Headless Simulation Core (Zero DOM / Zero Three.js)"]
        WORLD["WorldState (Discrete Grid + Active Brick Registry + Depot)"]
        PHYS["Rapier3D WASM Engine (src/physics/) — Gravity, Friction, Tilt, Knock-Out Impulses"]
        SENS["Strict Local Sensor Emulator (src/sensors/) — 3x3x3 Neighborhood, 8x8 ToF, Fiducial Pose, Contact Gossip"]
        CTRL["Pluggable RoverController (src/controllers/) — NaiveGreedy | TermesRules | ColonizeAdaptive | HiveEvolved"]
        METRICS["Telemetry & Verification Collector (Makespan, Tilt, Collapses, Handoffs, Congestion)"]

        DAG --> CTRL
        WORLD <--> PHYS
        WORLD --> SENS
        PHYS --> SENS
        SENS -- "LocalObservation ONLY (No Global Cheating!)" --> CTRL
        CTRL -- "RoverAction + DecisionTrace" --> WORLD
        WORLD --> METRICS
        PHYS --> METRICS
    end

    subgraph Presentation["3. Browser Visual Theater & xSwarm UI (Zero-Install GitHub Pages)"]
        R3D["Three.js PBR Renderer (src/renderer/) — Lunar / Tabletop Lab, Articulated Wheg Rovers, Instanced Bricks"]
        XSWARM["xSwarm 3D Mind Inspector — 3x3x3 Wireframe Bubble, ToF Fan, Structpath Arrows, Handoff Arcs"]
        UI["Minimalist HUD (src/ui/) — Tweakpane Controls, uPlot Time-Series, Single-Rover Trace Card, Perturbation Tools"]

        WORLD --> R3D
        PHYS -- "Rigid-Body Poses" --> R3D
        SENS --> XSWARM
        CTRL -- "DecisionTrace" --> XSWARM
        METRICS --> UI
        CTRL -- "DecisionTrace" --> UI
        UI -- "Preset / Perturb / Inspect" --> Core
    end

    subgraph Harness["4. Headless Verification & Evolution (scripts/ & tests/)"]
        VITEST["Vitest Multi-Seed Ablation Suite (Naive vs TERMES vs Adaptive)"]
        HIVE["Phase 2: Hive sep-CMA-ES Optimizer (from CorelliaLab/swarm_intelligence)"]
        Core --> VITEST
        Core <--> HIVE
    end
```

---

## 4. Module Boundaries & Exact TypeScript Data Contracts

Keeping interfaces tiny and strictly typed prevents spaghetti coupling and lets future implementation turns edit one module at a time without loading the whole codebase.

### 4.1 Directory Layout (Proposed `v2/` or `src/` Migration Plan)

```text
src/
  compiler/
    blueprints.ts        # Parametric generators: CorbelledVault (64+16), TermesPyramid (30), DualVault
    structpath.ts        # Compiles target slots -> counterweight DAG, one-way lanes, ramp lifecycle flags
  physics/
    rapierWorld.ts       # Rapier3D WASM init, gravity presets (1.62 Lunar / 9.81 Earth), brick colliders,
                         # equilibrium tilt checks, and user "Knock Out Brick" impulse API
  sensors/
    localSensor.ts       # Enforces strict locality: builds LocalObservation from 3x3x3 grid + ToF rays + IMU
                         # + contact-range neighbor gossip (zero access to global queues!)
  controllers/
    types.ts             # Shared RoverController interface + DecisionTrace schema
    naiveGreedy.ts       # Ablation 1: ignores counterweights & one-way lanes (visibly collapses/jams!)
    termesRules.ts       # Ablation 2: compiled 3x3x3 local preconditions + one-way structpath
    colonizeAdaptive.ts  # Full Method: TERMES safety + Bonabeau response thresholds + bucket-brigade handoff + gossip
    hiveEvolved.ts       # Phase 2: parameterized policy driven by CorelliaLab/swarm_intelligence Hive sep-CMA-ES
  sim/
    simulation.ts        # Fixed-timestep (60 Hz) orchestrator: step(), perturbBrick(), toggleRover(), metrics log
    verifier.ts          # Automated pass/fail: Rapier3D max tilt < 3 deg, 0 collapses, drive-through shelter test
  renderer/
    sceneManager.ts      # Three.js WebGLRenderer, ACES tone mapping, Lunar & Tabletop Lab environments, camera-controls
    brickRenderer.ts     # Chamfered interlocking brick geometry + InstancedMesh + procedural AprilTag/basalt textures
    roverMesh.ts         # Articulated Colonize-M1 Group (4x rotating 3-spoke whegs, 2-DOF lifting arm, 12-LED ring)
    xswarmOverlay.ts     # Diegetic 3D Mind Inspector: 3x3x3 wireframe, ToF cone, structpath arrows, handoff arcs
  ui/
    hud.ts               # Tweakpane controls + uPlot live throughput/congestion charts + Single-Rover Trace Card
    perturbation.ts      # Raycast pointer picking: click rover to inspect/kill, click brick to knock out
  main.ts                # Thin Vite entrypoint wiring Simulation <-> SceneManager <-> HUD
```

### 4.2 Core Data Contracts

```ts
export type BrickRole = 'FOUNDATION' | 'BUTTRESS' | 'CORBEL' | 'KEYSTONE' | 'RAMP_TEMP';

export interface BrickSlot {
  id: string;
  gx: number; gy: number; gz: number;  // Discrete half-grid coordinates (supports 0.5 corbel offset!)
  role: BrickRole;
  /** Local relative offsets (dx, dy, dz) that MUST be occupied before placing here (support + counterweight!) */
  prereqOffsets: ReadonlyArray<readonly [number, number, number]>;
  /** One-way structpath exit vector compiled for deadlock-free traversal */
  exitDir: readonly [number, number];
}

export interface LocalObservation {
  roverId: number;
  /** Registered local grid coordinate from downward fiducial (undefined while on open ground) */
  localCell: { gx: number; gy: number; gz: number; heading: 0 | 1 | 2 | 3 } | null;
  /** Strictly local 3x3x3 neighborhood occupancy & brick roles around rover */
  neighborhood: Uint8Array;            // 27 entries; never global world!
  /** Simulated VL53L5CX forward distance/step summary */
  frontScan: { stepDeltaY: number; blockedByRoverId: number | null; frontSlotEmpty: boolean };
  /** 1-bit contact-gossip signals received from teammates within 1.4 brick lengths */
  gossip: { keystoneLocked: boolean; teammateCarrying: boolean; teammateWaitingTicks: number };
  carrying: boolean;
  imuPitchDeg: number;
  waitTicks: number;
}

export interface DecisionTrace {
  tick: number;
  roverId: number;
  fsmState: string;
  ledColorHex: number;
  matchedRuleId: string;               // e.g., "RULE_CORBEL_C2_SAFE" or "RULE_HANDOFF_UP"
  guardChecks: Array<{ label: string; passed: boolean }>;
  summary: string;                     // Plain-English 1-liner for the Mind Inspector HUD
}
```

Notice how **`LocalObservation`** structurally enforces decentralized honesty at the TypeScript type level: **a controller literally cannot read the global brick array or global task list** — it only ever receives its own `LocalObservation`! And every single decision returns a structured **`DecisionTrace`** so the UI never has to reverse-engineer why a bot moved!

---

## 5. Physics-Coupled Locomotion & Placement Strategy (Avoiding Common Rapier3D Pitfalls)

Running full torque-driven 3-spoke wheg wheel-to-brick contact physics for 8 rovers simultaneously can introduce flaky jitter if tuned poorly. The literature (Allwright et al., 2019; Smith et al., 2025) uses a clean **hybrid kinematic-rover / dynamic-brick physics split** that gives **100% real masonry gravity & collapse physics** with **rock-solid, deterministic rover climbing**:

1. **Bricks Are True Dynamic Rigid Bodies in Rapier3D (`RigidBodyType.Dynamic`):**
   - Each brick has realistic mass (`0.135 kg` tabletop / `18 kg` lunar), friction (`μ = 0.72` sintered basalt / `0.55` PLA), and a **compound collider** (main body + chamfered boss/socket approximations).
   - Once seated cleanly inside an interlocking socket with its counterweight/support intact, a brick sleeps cleanly (`canSleep: true`) at zero CPU cost — **until** an adjacent brick is knocked out or an unsupported corbel tips it, which instantaneously wakes the rigid body and simulates real tumbling, bouncing, and sliding!
   - Crucially, in **`Naive Greedy`** mode, placing a `CORBEL` brick without its outer `BUTTRESS` counterweight leaves its center of mass outside the supporting ledge: Rapier3D naturally computes the overturning torque and sends the brick crashing onto the shelter floor!
2. **Rovers Are Kinematic-Character Controllers (`RigidBodyType.KinematicPositionBased`) With Articulated Visual Kinematics:**
   - Rover locomotion executes smooth, physically paced trajectories (`0.35 m/s` cruise, `1.4 s` pitched wheg step-climb, `1.2 s` 4-bar arm lift/seat cycle) constrained by Rapier3D collision sweeps and local ToF rays.
   - Carrying a brick transitions that brick's Rapier3D body to `KinematicPositionBased` locked to the rover's gripper socket; releasing it restores `Dynamic` immediately at the target socket so gravity & contact forces validate the placement in real time!

---

## 6. Verification, Ablation & Testing Protocol

Every commit to Colonize v2 must pass a fast (`< 5 s`) headless `vitest` suite running the real Rapier3D WASM solver across 5 random seeds:

| Test Case | Policy Mode | Expected Verified Assertion |
|---|---|---|
| **T1. Physics Falsifiability Check** | `Naive Greedy` | Must produce `>= 2` real Rapier3D brick collapses (tilt `> 25°` or fall to ground) OR terminal deadlock — proving gravity & ordering constraints are genuinely enforced! |
| **T2. TERMES Baseline Correctness** | `TERMES Rules` | `100%` vault completion, `0` collapsed bricks, max brick tilt `< 3.0°`, `0` stranded rovers, autonomous drive-through shelter test **PASS** |
| **T3. Adaptive Swarm Speedup** | `Colonize Adaptive` vs. `TERMES Rules` ($N = 8$) | `100%` completion, `0` collapses, **`>= 20%` faster makespan** and lower rover congestion `%` driven by measurable `bucketBrigadeHandoffs > 0` |
| **T4. Mid-Build Damage Recovery** | `Colonize Adaptive` + `knockOutBrick()` at 60% progress | Swarm locally senses the knocked-out brick via stigmergy, re-delivers replacement, and reaches `100%` verified vault completion |
| **T5. Hardware Fault Tolerance** | `Colonize Adaptive` + `disableRover()` on 2 of 6 bots | Remaining 4 rovers route around immobilized obstacles and complete the vault cleanly |
| **T6. Tabletop vs. Lunar Gravity Parity** | `g = 9.81 m/s²` & `g = 1.62 m/s²` | Vault achieves static equilibrium (`maxTilt < 3.0°`) under both Earth tabletop and Lunar gravity |

---

## 7. Phased Implementation Roadmap (From Single-Object MVP → Full Planetary Base)

| Phase | Scope | Concrete Deliverable | Exit Gate |
|---|---|---|---|
| **Phase 2A: Articulated Vertical Slice** | Vite + Three.js + Rapier3D scaffold; Lunar & Tabletop studio lighting; 1 articulated `Colonize-M1` rover picking, climbing a 2-tier ramp, placing a corbel brick with & without counterweight; Click-to-Inspect Mind HUD | Live browser demo showing real wheg climbing + real Rapier3D corbel collapse vs. counterweight stability | Visual review in browser + `T1` passing in Vitest |
| **Phase 2B: Full Corbelled Vault Swarm & Ablations** | Full `64+16` brick Corbelled Lunar Vault + `TERMES Pyramid` preset; `Naive Greedy`, `TERMES Rules`, and `Colonize Adaptive` (thresholds + bucket-brigade handoffs + ramp teardown); `uPlot` telemetry; `Knock Out Brick` & `Disable Rover` interactive tools | Deployed GitHub Pages demo where anyone can compare all 3 policies, inspect any rover's local brain, and perturb the build live | `T1–T6` all GREEN across 5 seeds; user sign-off on visual clarity |
| **Phase 2C: Hive Evolution & Hardware Bridge** | Integrate `Hive` sep-CMA-ES from `CorelliaLab/swarm_intelligence` on disjoint train/val/test seeds; generate printable AprilTag brick STLs + ESP32-S3 state-machine firmware template for the `$168` `Colonize-M1` MVP | Quantitative ablation report (Evolved vs. Hand-Tuned vs. TERMES) + buildable hardware package | Evolved policy beats hand-tuned baseline on held-out seeds |
| **Phase 3: Multi-Vault Planetary Base** | Compose 5 Corbelled Vaults (Habitat+Bathrooms, Kitchen, Storage, Mechanics, Science Lab) around a pressurized Lobby & Airlock using the exact verified rover swarm primitives + subsurface excavation + WarpCraft GPU export | Full planetary outpost built by physically grounded climbing rovers rather than abstract voxel edits | Complete end-to-end lunar outpost verified under Rapier3D physics |
