# Colonize Research Monograph Series — Master Index

> **Repository:** [CorelliaLab/colonize](https://github.com/CorelliaLab/colonize) · **Compiled:** December 18, 2026
>
> **Purpose:** Establish a rigorous biological, robotic, algorithmic, hardware, UX, and open-source foundation for **Colonize v2** — shifting from Iteration 1's opaque multi-room voxel demo to a **physically grounded, visually transparent single-object collective construction benchmark** powered by ground climbing rovers, Three.js PBR, and Rapier3D WASM physics.

---

## Reading Map

| # | Monograph | Core Question Answered | Key Output / Decision |
|---|---|---|---|
| **01** | [Hive Intelligences & Collective Building in Biology](01-biology-hive-construction.md) | How do termites, paper wasps, ants, and beavers coordinate 3D structures without blueprints or bosses? | Stigmergy taxonomy (quantitative vs. qualitative, sematectonic vs. sign-based), body-scale templates, reinforced response thresholds. |
| **02** | [Swarm Intelligence in Collective Robotic Construction](02-robotics-swarm-construction.md) | How do ground-climbing construction robots avoid localization drift, cliffs, deadlocks, and collapse? | Deep dive on Harvard **TERMES**, IRIDIA **SRoCS / BuilderBot**, MIT CBA **BILL-E / MILAbot**, amorphous ramp builders, and 5 failure modes we must simulate explicitly. |
| **03** | [Target Object Trade Study](03-target-object-benchmark.md) | What single structure from the literature best demonstrates decentralized 3D construction cleanly? | Selects the **Self-Supporting Corbelled Lunar Vault (`~64` permanent + `~16` temporary ramp bricks)** — forces climbing, ramp teardown, and real counterweight gravity physics, with `TERMES Pyramid` as secondary sanity preset. |
| **04** | [Construction Algorithms & Control Methods](04-construction-algorithms.md) | How should local rules, thresholds, and handoffs combine — and how do we prove they work? | Two-layer architecture (compiled local counterweight/structpath rules + response-threshold bucket-brigade ramp handoffs) + **4 counterfactual ablation presets** (`Naive Greedy`, `TERMES Rules`, `Colonize Adaptive`, `Hive CMA-ES`). |
| **05** | [Climbing Rover Hardware & Tabletop MVP](05-robot-hardware-mvp.md) | How do you actually build a climbing construction robot and simplify it for a physical proof-of-concept? | Co-designed **`Colonize-M1`** 3-spoke wheg rover (`~$168` COTS ESP32-S3 + `VL53L5CX` 8×8 ToF + 12-LED ring) + passive chamfered interlocking corbel bricks (`~$1.90` each), plus Lunar flight scaling map. |
| **06** | [Explainable Swarm Telemetry & Three.js UX](06-telemetry-and-threejs-ux.md) | How do we make every rover's local perception, firing rule, and physical constraints immediately legible? | **xSwarm Click-Any-Rover Mind Inspector** (3×3×3 local sensor wireframe, ToF cone, decision trace), interactive **Knock Out Brick / Disable Rover** perturbations, and dual **Lunar South Pole / Tabletop Lab** PBR Three.js environments. |
| **07** | [Verified OSS GitHub Repos & Resource Catalog](07-oss-repos-and-resources.md) | Which existing repos/libraries eliminate boilerplate and token waste? | Live-audited catalog of **40+ verified GitHub repositories** (stars, licenses, activity), converging on a lean **7-package MIT/Apache-2.0 Vite stack** (`three`, `@dimforge/rapier3d-compat`, `camera-controls`, `three-mesh-bvh`, `tweakpane`, `uplot`, `simplex-noise`) plus direct reuse of `CorelliaLab/swarm_intelligence` & `slugbot_gemini`. |
| **08** | [Colonize v2 System Architecture](08-system-architecture.md) | How do all pieces fit together cleanly into code, physics, telemetry, and tests? | Concrete ADRs, ARGoS3-style headless-core architecture diagram, strict TypeScript `LocalObservation` / `DecisionTrace` contracts, 6-test Rapier3D Vitest ablation suite, and phased roadmap back to a multi-vault planetary base. |

---

## Core Design Shift: Iteration 1 → Iteration 2

```mermaid
flowchart LR
    V1["Iteration 1: 2,439 Voxels, 7 Underground Rooms, 28 Abstract Boxes, No Real Gravity"] -->|"Too dense to see WHY agents act"| RESET["Monograph Research Synthesis (01–08)"]
    RESET --> V2["Iteration 2 MVP: 1 Corbelled Lunar Vault (~64+16 Bricks), 4–8 Articulated Wheg Rovers, Real Rapier3D Gravity, xSwarm Mind Inspector & Live Ablations"]
    V2 -->|"Proven & Legible Primitive"| V3["Phase 3: Multi-Vault Pressurized Planetary Base + Physical $168 Colonize-M1 Hardware"]
```

## Core Glossary
- **Stigmergy (Grassé, 1959):** Indirect coordination in which an agent's modification of the physical environment guides subsequent actions by itself and teammates.
- **Qualitative vs. Quantitative Stigmergy:** Discrete local 3D geometric configurations triggering specific actions (*Polistes* wasps, TERMES) vs. continuous scalar gradients/intensities (*Macrotermes* pheromone plumes, foraging trails).
- **Relative Robot (Jenett & Cheung, 2017):** A robot whose chassis/sensors mechanically or optically register to the periodic structure it traverses on every step, resetting localization drift to zero.
- **Structpath (Werfel et al., 2014):** A compiled directed acyclic traffic flow overlaid on a discrete structure guaranteeing climbability ($\Delta z \le 1$) and deadlock-free entry/exit.
- **Corbel Counterweight Invariant:** In dry-stacked masonry arches, placing an outer backing brick (`B2`/`B3`) prior to an inward-overhanging corbel (`C2`/`C3`) so the combined center of mass stays inside the supporting footing under gravity.
- **Bucket-Brigade Handoff:** Local ramp-level brick transfer from an ascending loaded rover to an upper unloaded rover, breaking the $O(R)$ traversal throughput bottleneck of large structures.
