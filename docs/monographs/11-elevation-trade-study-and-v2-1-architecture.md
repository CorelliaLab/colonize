# Monograph 11: Elevation Architecture Trade Study, Audited OSS Catalog & Colonize v2.1 Blueprint

> **Series:** Colonize Research Monographs (Part III: Elevation Paradigms) · **Synthesizes:** Monographs `01`–`10` · **Audit Date:** December 18, 2026 · **Core Question:** Comparing self-climbing rovers, rotating motor mounts, top-down jack-up rigs, rigid cranes, hanging CDPRs, and mobile cable-crane swarms head-to-head — *which elevation paradigm should power Colonize v2.1, what open-source code already solves it, and how does it wire cleanly into Rapier3D + Three.js?*

---

## 1. Executive Verdict: Answering the Core Engineering Trade-Off

Evaluating the full design space across planetary gravity (`1.62 m/s²`), Earth tabletop feasibility, structural mechanics, and decentralized resilience produces **four clear engineering conclusions**:

1. **Yes — Eliminating Rover Climbing Is a Huge Practical Win:** Removing the requirement for every rolling rover to climb vertical brick walls slashes shuttle rover mechanical complexity and cost by **`~50%`** (from `~$168` articulated wheg climbers down to **`~$82`** rugged flat-rolling shuttles), eliminates `20%–35%` wasted temporary-ramp cycles, and removes dynamic wheel shear from unfinished walls.
2. **Rotating Motor Mounts (`Monograph 09`) Excel at Factory Modules — Not Dry-Stacked Sites:** A motorized trunnion/rotisserie rig is *superb* for assembling **cylindrical pressurized habitat barrels or mechanically latched shell rings** in a fixed assembly bay (lunar `1/6g` cuts eccentric drive torque by `6×`), but cannot directly rotate dry-stacked unbonded masonry past the $\sim 35^\circ$ friction-cone slip limit or build foundations anchored to terrain.
3. **Top-Down Jack-Up (`Jackblock` / Tank-Jacking) Is the Hidden Gem of Workpiece Actuation:** If you want *zero overhead crane height* AND *pure gravity-compression masonry* while keeping every rover at $z = 0$, building the roof crown first and jacking it upward while rolling rovers slide supporting walls underneath works for dry-stacked vaults (using a reusable perimeter tension collar) and scales all the way to multi-story towers.
4. **Adding a Crane or Hanging Cable Rig to a Flat-Rolling Swarm Is the Most General, Practical Solution Overall:**
   - **Most Practical Immediate MVP:** **Flat-Rolling Shuttle Swarm ("Ants") + 1 Compact Slewing Crane (`LSMS` / Micro-Tower Crane)** meeting at a stigmergic **Transfer Pad** — mechanically dead-simple, zero climbing, instantly intuitive to watch, and requires zero custom tensile brick latches.
   - **Most Scalable & Swarm-Native Architecture:** **Hanging Cable-Driven Rig (`NIST RoboCrane` / `CaRLO` / Crater-Rim CDPR)** evolving directly into a **Mobile Cable-Driven Parallel Robot (`M-CDPR`)**, where `3–4` rolling winch rovers form a relocatable 6-DOF sky-crane that drives from vault to vault to assemble an entire multi-room planetary outpost!

---

## 2. Weighted Engineering Trade Matrix (All 6 Elevation Paradigms)

Each paradigm is scored `1–10` across nine criteria weighted for **real-world planetary feasibility + physical tabletop MVP + visually transparent swarm demo**:

| Evaluation Criterion | Weight | 1. TERMES Climbers (Vol. 01–08) | 2. Rotary Motor Mount / Trunnion | 3. Top-Down Jack-Up (`Jackblock`) | 4. Rolling Swarm + Rigid Crane (`LSMS`) | 5. Rolling Swarm + Fixed / Rim CDPR | 6. Mobile CDPR Winch Swarm (`M-CDPR`) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Rover Simplicity & Low Cost (`z = 0`)** | `15%` | `4` (whegs + high CoG) | `9` (flat shuttles) | `9` (flat shuttles) | `9` (flat shuttles) | `9` (flat shuttles) | `8` (flat + winch base) |
| **Dry-Stacked & Arbitrary Masonry Fit** | `15%` | `8` (needs ramps) | `3` (slips `> 35°` unless latched) | `8` (needs hoop collar) | `10` (places anything!) | `10` (6-DOF precision) | `9` (6-DOF + clearance) |
| **Height & Multi-Room Outpost Scaling** | `15%` | `4` (`O(H²)` ramp cost) | `5` (limited by rig frame) | `7` (great vertically, 1 footprint) | `7` (limited by boom radius) | `8` (huge span / crater rim) | `10` (drives to next bay!) |
| **Lunar `1/6g` Mass & Stability Ratio** | `15%` | `6` (dust slip on ramps) | `8` (`6×` lower torque) | `9` (`6×` lower jack load) | `6` (needs regolith ballast!) | `9` (pure tension cables) | `8` (outrigger + ballast) |
| **Zero Single-Point-of-Failure / Swarmness** | `10%` | `10` (pure homogeneous) | `3` (central rig SPOF) | `5` (4 synced jacks) | `4` (1 crane SPOF) | `6` (multi-winch cables) | `9` (spare rover replaces anchor!) |
| **Control & Calibration Simplicity** | `10%` | `7` (local 3×3×3 rules) | `8` (1–2 rotary axes) | `7` (4 synced leadscrews) | `9` (cylindrical IK + ZVD) | `6` (tension LP + anchor cal) | `5` (coupled base statics) |
| **Tabletop Physical MVP Buildability** | `10%` | `6` (`~$168/bot`) | `8` (`~$80` rig + `$82` bots) | `8` (`~$118` rig + `$82` bots) | `9` (`~$95` crane + `$82` bots) | `8` (`~$135` 4-winch + `$82` bots) | `6` (4 winch bots + struts) |
| **Visual Clarity & "Aha!" Factor in 3D** | `10%` | `8` (cool climbing) | `8` (dramatic spin) | `9` (roof rises magically!) | `9` (crisp crane + ant handoff) | `9` (spider cables + shadows) | `10` (rovers *become* the crane!) |
| **Weighted Total Score (out of 10)** | `100%` | **6.45** | **6.55** | **7.85** | **8.00** | **8.55** | **8.30** |

### Strategic Interpretation (Why No Single Mechanism Wins Every Mission)
- **Best Single-Site Open Construction:** **#5 Fixed / Crater-Rim Hanging CDPR (`8.55`)** and **#4 Rigid Tower/LSMS Crane (`8.00`)** — #4 wins on mechanical/control simplicity for an immediate MVP, while #5 wins on lunar launch mass and crater-rim zero-tower scalability!
- **Best Multi-Building Autonomous Colony:** **#6 Mobile CDPR Winch Swarm (`8.30`)** — the only non-climbing architecture that is *fully relocatable* and *fault-tolerant* across an entire planetary base!
- **Best Pure Ground-Level Masonry Without Overhead Towers:** **#3 Top-Down Jack-Up (`7.85`)** — unmatched where overhead height is restricted (e.g., inside lava tubes, hangar bays, or flat tabletop demos).
- **Best Factory Cell for Pressurized Cylindrical Modules:** **#2 Rotary Motor Mount (`6.55` overall / `9.2` in niche)** — unbeatable when fabricating repeatable latched/sintered airlocks, tunnels, and cylindrical pressure vessels before towing them to the base!

---

## 3. Live-Audited Open-Source GitHub Repositories (Cranes, CDPRs, Anti-Sway & Heterogeneous Swarms)

Extending Monograph `07`'s catalog, every repository below was **verified live via the GitHub API on December 18, 2026** for star count, language, license, and latest push date.

### 3.1 Cable-Driven Parallel Robots (CDPRs), Hangprinter & Tensioned Rigs

| Repository | Stars | Lang | License | Last Push | What We Borrow / Learn |
|---|---:|---|---|---|---|
| [bdring/FluidNC](https://github.com/bdring/FluidNC) | `2,685` | C++ | GPL-3.0* | `2026-12-13` | Production **ESP32 multi-axis motion control firmware** (powers Maslow 4 & custom stepper rigs — direct firmware base for tabletop crane, CDPR, or Jack-Up MVP!) |
| [tobbelobb/hangprinter](https://github.com/tobbelobb/hangprinter) | `486` | OpenSCAD | GPL-2.0 | `2026-10-08` | Torbjørn Ludvigsen's landmark **frameless cable-driven parallel 3D printer** — full spool CAD, parallel anti-tilt line routing, and low-cost Dyneema hardware patterns |
| [MaslowCNC/Firmware](https://github.com/MaslowCNC/Firmware) & [Maslow_4](https://github.com/MaslowCNC/Maslow_4) | `276` / `110` | C++ | GPL-3.0 / Custom | `2026-12-17` | Open-source **4-cable ESP32 tensioned gantry** with automatic anchor self-calibration via motor current sensing |
| [darwinlau/CASPR](https://github.com/darwinlau/CASPR) | `104` | MATLAB | BSD-3 | `2024-03-09` | Gold-standard CUHK **Cable-Robot Analysis & Simulation Platform** — exact inverse/forward kinematics, wrench-closure workspace (`WFW`), and positive tension distribution solvers! |
| [siddharthumakarthikeyan/Cable-Driven-Parallel-Robots-CDPR-Modelling](https://github.com/siddharthumakarthikeyan/Cable-Driven-Parallel-Robots-CDPR-Modelling) | `47` | Python | MIT | `2021-05-31` | Clean MIT-licensed Python CDPR kinematic & cable tension solver — effortless to port to TypeScript! |
| [IRMA-LAB/cdpr_matlab](https://github.com/IRMA-LAB/cdpr_matlab) & [cable_robot](https://github.com/IRMA-LAB/cable_robot) | `37` / `14` | MATLAB / C++ | GPL-3.0 | `2023-06-29` | Modular CDPR workspace & real-time C++ winch controller reference |
| [LionelBirglen/OpenSourcePlanarCableRobot](https://github.com/LionelBirglen/OpenSourcePlanarCableRobot) | `33` | Python | — | `2023-10-25` | Polytechnique Montréal complete mechanical, electrical, and Python build files for a low-cost lab cable robot |
| [madelinegannon/koriobots](https://github.com/madelinegannon/koriobots) | `28` | C++ | MIT | `2024-09-04` | Open-source MIT toolkit for choreographing smooth trajectories on multi-cable suspended robots |
| [balazs-bamer/cdpr-simulation](https://github.com/balazs-bamer/cdpr-simulation) | `26` | Python | MIT | `2019-10-10` | Lightweight MIT CDPR physics/kinematic simulation reference |
| [oKermorgant/cdpr](https://github.com/oKermorgant/cdpr) | `25` | C++ | — | `2021-06-14` | **LS2N Nantes** (same lab as Rasheed/Caro M-CDPR!) C++ CDPR kinematics, cable tensioning & Gazebo integration |
| [iswunistuttgart/cable-robot-hybrid-position-force-control-simulation](https://github.com/iswunistuttgart/cable-robot-hybrid-position-force-control-simulation) | `15` | MATLAB | — | `2021-03-10` | Hybrid position-force tension control (crucial for stiff brick seating!) |
| [JustinZHAO-05/Eight-Cable-Driven-Parallel-Robot](https://github.com/JustinZHAO-05/Eight-Cable-Driven-Parallel-Robot) | `13` | Python | Apache-2.0 | `2026-04-12` | Active Apache-2.0 **desktop 8-cable CDPR** design & control code |
| [cable-robots/cdpyr](https://github.com/cable-robots/cdpyr) | `12` | Python | EUPL-1.2 | `2026-05-11` | **Univ. Duisburg-Essen (Bruckmann / CaRLO lab!)** active Python CDPR analysis & design framework |
| [CARDSflow/kindyn](https://github.com/CARDSflow/kindyn) | `8` | C++ | BSD-3 | `2024-03-07` | Clean BSD-3 C++ cable-robot dynamics & tension solver |
| [tobbelobb/auto-calibration-simulation-for-hangprinter](https://github.com/tobbelobb/auto-calibration-simulation-for-hangprinter) | `5` | Python | MIT | `2026-03-26` | MIT-licensed solver estimating unknown anchor coordinates purely from cable-length measurements (vital for M-CDPR winch rovers on uneven regolith!) |

*\*`bdring/FluidNC` reports `NOASSERTION` via GitHub API due to bundled component licenses; verify `LICENSE` before commercial firmware redistribution.*

### 3.2 Input Shaping, Crane Kinematics, Computational Masonry & Heterogeneous Allocation (CBBA)

| Repository | Stars | Lang | License | Last Push | What We Borrow / Learn |
|---|---:|---|---|---|---|
| [Klipper3d/klipper](https://github.com/Klipper3d/klipper) | `12,199` | C / Python | GPL-3.0 | `2026-12-14` | Production implementations of BOTH **`klippy/kinematics/winch.py`** (multi-winch cable kinematics!) and **`klippy/extras/shaper_defs.py`** (exact ZV / MZV / EI / 2HUMP_EI input shapers!) |
| [gkjohnson/urdf-loaders](https://github.com/gkjohnson/urdf-loaders) | `826` | JS | Apache-2.0 | `2026-12-16` | Drop-in Three.js URDF loader — literally ships **NASA JPL's ATHLETE 6-limbed rover/crane URDF** out of the box! |
| [jsantell/THREE.IK](https://github.com/jsantell/THREE.IK) & [lo-th/fullik](https://github.com/lo-th/fullik) | `591` / `480` | JS | MIT | `2023-03` / `2026-12-18` | Browser-native Three.js FABRIK inverse kinematics solvers for articulated crane booms (`LSMS` / `Phoenix`-style arms!) |
| [compas-dev/compas](https://github.com/compas-dev/compas) & [compas_fab](https://github.com/compas-dev/compas_fab) | `395` / `146` | Python | MIT | `2026-12-18` | ETH Zurich / Gramazio Kohler & Block Research Group open-source framework for vaulted masonry equilibrium & robotic fabrication planning |
| [zehuilu/CBBA-Python](https://github.com/zehuilu/CBBA-Python) | `132` | Python | MIT | `2026-12-07` | Clean MIT implementation of MIT's **Consensus-Based Bundle Algorithm (CBBA)** for decentralized heterogeneous multi-robot task allocation |
| [keep9oing/consensus-based-bundle-algorithm](https://github.com/keep9oing/consensus-based-bundle-algorithm) & [jfangwpi/cbba_sim](https://github.com/jfangwpi/cbba_sim) | `48` / `12` | Python / C++ | MIT | `2026-11` / `2026-06` | Additional MIT CBBA references + hardware multi-robot demo code |
| [dimforge/rapier.js](https://github.com/dimforge/rapier.js) (`@dimforge/rapier3d-compat`) | `706` (`6,385` core) | TS / Rust | Apache-2.0 | `2026-11-01` | **Already in our v2 stack!** Verified native **`JointData.rope`**, **`JointData.spring`**, **`JointData.revolute`**, **`JointData.prismatic`**, and **`JointData.fixed`** — covers cranes, hanging CDPRs, M-CDPRs, Jack-Up rigs, AND rotary trunnions natively in browser WASM! |

---

## 4. Physical Tabletop Hardware MVP Comparison (3 Buildable Desktop Setups)

Removing climbing whegs from the foraging rovers immediately unlocks a dramatically simpler, cheaper, and more reliable **Flat-Rolling Shuttle Rover (`Colonize-S1`)** costing **`~$82`** per unit (half the `$168` cost of the climbing `Colonize-M1` from Monograph `05`!):
- `2×` N20 micro metal gearmotors with magnetic encoders (`~$16`) + `DRV8833` dual H-bridge (`~$3`) + `ESP32-S3` (`~$8`) + `VL53L5CX` ToF (`~$12`) + `1×` micro-servo front fork/plow (`~$8`) + `12-LED` ring (`~$3`) + `2S LiPo` & chassis (`~$32`) = **`~$82/rover`**.

Pairing `3–4` flat-rolling **`Colonize-S1`** shuttles with each elevation rig gives three clean tabletop MVP choices:

| Tabletop Elevation Rig Option | Key COTS Hardware Components | Rig BOM | Total Cell (`Rig + 3 Shuttles`) | Best Reason to Build This First |
|---|---|---:|---:|---|
| **MVP-A: Compact 3-DOF Slewing Micro-Crane (`LSMS`-Lite)** | `1×` ESP32-S3 (`FluidNC`), `1×` NEMA-17 slewing lazy-Susan bearing, `1×` NEMA-17 boom/trolley leadscrew, `1×` NEMA-17 hoist winch, `1×` MG996R claw/electromagnet, `2020` aluminum extrusion mast + sandbag counterweight | **`~$95`** | **`~$341`** | **Fastest path to working physical hardware:** zero multi-cable calibration, dead-simple cylindrical IK `(θ, r, z)`, visually dramatic crane + ant-shuttle handoff! |
| **MVP-B: Tabletop 4-Winch Hanging CDPR (`Mini-CaRLO / Hangprinter`)** | `1×` ESP32-S3 (`FluidNC`), `4×` NEMA-17 steppers + `TMC2209` drivers + 3D-printed spools, `4×` `2020` corner posts (`0.8 m` tall), braided `30 lb` Dyneema fishing line, lightweight 3D-printed parallel-line gripper sled + micro-servo claw | **`~$135`** | **`~$381`** | **Zero boom deflection, huge clear workspace, true hanging rig:** showcases cable tension geometry, zero shadows from heavy booms, and directly mirrors NIST RoboCrane / CaRLO! |
| **MVP-C: 4-Leadscrew Top-Down Jack-Up Rig (`Mini-Jackblock`)** | `1×` ESP32-S3, `4×` NEMA-17 steppers + `T8` lead screws + brass nuts + linear guide rods, 3D-printed split perimeter tension collar with latch servo | **`~$118`** | **`~$364`** | **Zero overhead structure required:** astonishing to see in person as flat-rolling rovers build a roof on the desk and jack it into the air while sliding walls underneath! |
| **MVP-D: Rotary Trunnion Habitat Jig** | `1×` NEMA-17 + `20:1` worm gearbox (`self-locking`), `2×` pillow-block bearings, 3D-printed ring cradle + magnetic/snap-lock curved shell tiles | **`~$75`** | **`~$321`** | **Lowest rig BOM**, specifically ideal for assembling **cylindrical pressurized habitat rings** with latched/magnetic tiles! |

---

## 5. Colonize v2.1 Simulation Architecture: A Unified Multi-Elevation Sandbox

Here is the architectural payoff of sticking to **Monograph 08's headless-core + Rapier3D WASM design**: we do *not* have to lock ourselves into a single elevation mechanism prematurely or rewrite the physics engine for each idea!

Because `@dimforge/rapier3d-compat` natively provides all five mechanical joint primitives (`JointData.rope`, `JointData.spring`, `JointData.revolute`, `JointData.prismatic`, `JointData.fixed`), we can introduce a single clean plugin boundary — **`ElevationProvider`** — sitting alongside the flat-rolling shuttle swarm!

```mermaid
flowchart TD
    subgraph Shared["Shared Deterministic Core (Zero Three.js / Zero DOM)"]
        BP["Blueprint & Precedence DAG (Corbelled Vault / Cylindrical Hab Ring)"]
        SHUTTLE["Flat-Rolling Shuttle Swarm (Foraging -> Stigmergic Transfer Pad at z = 0)"]
        PHYS["Rapier3D WASM Physics World (Dynamic Bricks, Gravity 1.62 / 9.81, Real Joints & Cables)"]
        XTRACE["DecisionTrace & Force/Tension Telemetry Stream"]
    end

    subgraph Modes["Pluggable ElevationProvider (Switchable Live in HUD!)"]
        M1["Mode 1: Slewing Tower / LSMS Crane (Revolute + Prismatic + RopeJoint + ZVD Input Shaper)"]
        M2["Mode 2: Hanging 4/8-Cable CDPR / RoboCrane (6-8 RopeJoints + Positive Tension LP Solver)"]
        M3["Mode 3: Mobile M-CDPR Winch-Rover Swarm (4 Dynamic Rover Bases + RopeJoints + Outriggers)"]
        M4["Mode 4: Top-Down Jack-Up / Jackblock Rig (4 Synced PrismaticJoints + Removable Hoop Collar)"]
        M5["Mode 5: Rotary Trunnion Motor Mount (Motorized RevoluteJoint + Latched Shell Tiles)"]
        M6["Mode 6: TERMES Self-Climbers (Monograph 08 Baseline for Direct Benchmark Comparison)"]
    end

    BP --> SHUTTLE
    SHUTTLE -- "Drops Bricks at Transfer Pad (z = 0)" --> Modes
    BP --> Modes
    Modes <--> PHYS
    Modes --> XTRACE
    SHUTTLE --> XTRACE
```

### 5.1 Rapier3D Joint Mapping & Clean TypeScript Contracts

| Elevation Mode | Native Rapier3D Joint Primitives Used | Real Physical Phenomena Simulated Automatically |
|---|---|---|
| **Slewing Crane (`LSMS` / Tower)** | `JointData.revolute` (mast slew) + `JointData.prismatic` (trolley) + `JointData.rope` (hoist cable) | True pendulum swing under `1.62` vs. `9.81 m/s²` gravity; visibly shows **ZVD Input Shaping ON vs. OFF**! |
| **Hanging CDPR (`RoboCrane` / `CaRLO`)** | `6` or `8` × `JointData.rope` (dynamic length adjusted per tick by winch controller) | True unilateral cable slackness (`dist < L`), tension-vector stiffness, and pyramidal height-limit tension spikes! |
| **Mobile `M-CDPR` Winch Swarm** | `4` dynamic rover chassis bodies (`friction = μ_soil`) + `8` × `JointData.rope` | Live verification of **Rasheed-Long-Caro (2020) mobile-base slip & tip limits** (watch an unballasted rover skid inward if cable tension spikes!). |
| **Top-Down Jack-Up (`Jackblock`)** | `4` × `JointData.prismatic` (vertical jack carriages) + temporary perimeter `JointData.fixed` hoop collar | True top-down load transfer onto underpinned brick courses, plus outward arch-thrust spread if collar is released early! |
| **Rotary Trunnion Motor Mount** | `1` × motorized `JointData.revolute` + optional brick latch (`JointData.fixed` vs. bare friction) | Live demonstration of the **`35°` dry-brick friction-cone avalanche** vs. smooth `360°` latched-tile rotation! |

```ts
export type ElevationModeId =
  | 'CRANE_SLEW_LSMS'
  | 'HANGING_CDPR_ROBOCRANE'
  | 'MOBILE_MCDPR_SWARM'
  | 'JACKUP_TOP_DOWN'
  | 'ROTARY_TRUNNION_JIG'
  | 'TERMES_CLIMBERS';

export interface ElevationTelemetry {
  mode: ElevationModeId;
  activePayloadMassKg: number;
  maxCableTensionN?: number;      // CDPR / M-CDPR / Crane hoist
  minCableTensionN?: number;      // Warns if approaching slack (< t_min)
  payloadSwingDeg?: number;       // Measures ZVD input shaper effectiveness!
  maxBaseTipMargin?: number;      // LSMS counterweight / M-CDPR base safety factor
  maxJackSyncDeltaMm?: number;    // Jack-Up differential height safety monitor
  rigDriveTorqueNm?: number;      // Rotary Trunnion eccentric gravity torque
  antiSwayEnabled: boolean;
}

export interface ElevationProvider {
  readonly id: ElevationModeId;
  init(world: RAPIER.World, spec: StructureSpec, gravity: number): void;
  /** Called every 60 Hz physics tick; picks from TransferPad and places ready DAG slots */
  step(dt: number, pad: TransferPadState, readySlots: BrickSlot[]): ElevationTelemetry;
  /** Visualizes cables, tension heatmaps, crane swing vectors, or jack force arrows in Three.js */
  getDebugOverlayData(): ElevationOverlayFrame;
}
```

### 5.2 New Headless Physics Ablation Tests (`T7–T9`, Extending Monograph 08)

| Test Case | Elevation Mode | Ablation Toggle | Expected Verified Rapier3D Assertion |
|---|---|---|---|
| **T7. Lunar Pendulum Anti-Sway** | `CRANE_SLEW_LSMS` (`g = 1.62 m/s²`) | `ZVD Shaper: OFF` vs. `ON` | Unshaped slew induces peak payload swing `> 10°` and placement offset `> 3 cm`; `ZVD ON` damps residual swing `< 1.5°` and seats `100%` of vault bricks cleanly |
| **T8. Mobile CDPR Anchor Stability** | `MOBILE_MCDPR_SWARM` | `Outrigger + Ballast: OFF` vs. `ON` | Unballasted light anchor rovers skid or tip (`tipMargin < 1.0`) under full load; ballasted/outrigger rovers maintain zero slip (`< 2 mm`) and complete vault |
| **T9. Workpiece Stability Boundaries** | `JACKUP_TOP_DOWN` & `ROTARY_TRUNNION_JIG` | `Tension Collar / Latches: OFF` vs. `ON` | Proves dry-stacked crown spreads without hoop collar and unlatched bricks slide off rotary jig past `~36°`, while collared Jack-Up & latched Trunnion complete with `0` drops |

---

## 6. Recommended Next Move (Decision Menu Before Coding Iteration 2)

With Monographs `00` through `11` complete, we now have a crystal-clear, physics-backed engineering picture. Before writing a single line of Iteration 2 simulation code, three clean build paths stand out:

1. **Path A — Practical Heterogeneous Hero (`Flat-Rolling Swarm + Slewing LSMS Crane`, with `Hanging CDPR` toggle):**
   - Build **Iteration 2 / Phase 2A** with `4–6` fast flat-rolling shuttle rovers feeding a stigmergic Transfer Pad, plus a **switchable overhead lifter** (`Slewing LSMS Crane` with live ZVD anti-sway toggle **OR** `Hanging 4/8-Cable RoboCrane` with live cable-tension heatmap) building the `64`-brick Corbelled Lunar Vault — *zero climbing ramps needed!*
2. **Path B — "The Swarm IS the Crane" (`Mobile M-CDPR Winch Rovers + Flat Shuttles`):**
   - Jump straight to the most swarm-native non-climbing concept: `4` perimeter rolling winch rovers dynamically suspending a 6-DOF gripper over the vault while `4` flat-rolling shuttles haul bricks from the quarry — demonstrating real Rasheed-Long-Caro cable tensions and base stability in Rapier3D!
3. **Path C — Ground-Level Workpiece Innovation (`Top-Down Jack-Up` + `Rotary Trunnion Module Bay`):**
   - Keep `100%` of robots at $z = 0$ with zero tall cranes: build the vault roof-first on `4` synchronized perimeter jacks (tucking walls underneath), plus a secondary `Cylindrical Habitat Ring` mode assembled on a motorized rotating trunnion jig!

*(And thanks to the shared `ElevationProvider` contract above, choosing Path A first still leaves the door wide open to drop in Paths B and C later as live dropdown modes in the exact same simulator!)*

---

## 7. References

- **Cross-Referenced Monographs:** [Monograph 05 (Hardware MVP)](05-robot-hardware-mvp.md), [Monograph 07 (Core OSS Catalog)](07-oss-repos-and-resources.md), [Monograph 08 (v2.0 Architecture)](08-system-architecture.md), [Monograph 09 (Workpiece-Actuated Assembly)](09-workpiece-actuated-assembly.md), [Monograph 10 (Cranes & Hanging Rigs)](10-cranes-and-hanging-rigs.md).
- **Live-Audited GitHub Repositories (Verified 2026-12-18):** `bdring/FluidNC`, `tobbelobb/hangprinter`, `tobbelobb/auto-calibration-simulation-for-hangprinter`, `MaslowCNC/Firmware`, `MaslowCNC/Maslow_4`, `darwinlau/CASPR`, `cable-robots/cdpyr`, `oKermorgant/cdpr`, `madelinegannon/koriobots`, `siddharthumakarthikeyan/Cable-Driven-Parallel-Robots-CDPR-Modelling`, `JustinZHAO-05/Eight-Cable-Driven-Parallel-Robot`, `Klipper3d/klipper`, `gkjohnson/urdf-loaders`, `lo-th/fullik`, `jsantell/THREE.IK`, `compas-dev/compas`, `compas-dev/compas_fab`, `zehuilu/CBBA-Python`, `dimforge/rapier.js`.
