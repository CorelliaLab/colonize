# Colonize — Stigmergic Autonomous Lunar Base Swarm

- **Live 3D Simulator (Colonize v2.1 — Three.js PBR + Rapier3D WASM):** https://corellialab.github.io/colonize/
- **Research Monographs (12-Volume GitHub Pages Reader):** https://corellialab.github.io/colonize/monographs.html
- **Iteration 1 Archive (Underground Voxel Base):** https://corellialab.github.io/colonize/legacy.html

**Colonize v2.1** implements the most feasible planetary collective construction architecture identified across our 12-volume research monograph series: **zero-climbing flat-rolling shuttle rovers (`Colonize-S1`)** stocking a **Stigmergic Ground Transfer Pad** via Bonabeau response thresholds, paired with switchable overhead lifters (**NASA LSMS Slewing Crane** with regolith ballast + **Singer-Seering ZVD Anti-Sway Input Shaping**, or **Hanging 8-Cable CDPR / NIST RoboCrane** with live `W(x)t + f_ext = 0` tension heatmap) assembling a **64-brick Self-Supporting Corbelled Lunar Vault** inside real **Rapier3D WASM** gravity physics.

### Key v2.1 Interactive Capabilities
- **Real Counterweight Physics Ablation:** Toggle between `Safe DAG` (`0` collapses, `< 1°` tilt, autonomous drive-through shelter verification) and `Naive Greedy` (omits outer buttresses so real Rapier3D gravity visibly tips corbel bricks into the vault tunnel).
- **Real Lunar Anti-Sway Ablation:** Toggle `ZVD Anti-Sway ON` (`~0.2°` residual sway) vs `OFF` (`> 25°` uncompensated lunar-vacuum pendulum oscillation).
- **Explainable `xSwarm` Mind Inspector & Perturbations:** Click any rover, crane/CDPR, or placed brick to inspect live local guard checks, ToF sensor fan, and tension/tilt metrics—or interactively **Knock Out Brick** (triggers autonomous repair!) and **Toggle Rover Fault**.

## Research Monographs (Foundations for Iteration 2)

Rendered online with KaTeX mathematics, Mermaid architecture diagrams, and dark/paper themes at [monographs.html](https://corellialab.github.io/colonize/monographs.html) from [`docs/monographs/`](./docs/monographs/00-index.md):

0. [Master Index, Reading Map & Glossary](./docs/monographs/00-index.md)
1. [Hive Intelligences & Collective Building in Biology](./docs/monographs/01-biology-hive-construction.md)
2. [Swarm Intelligence in Collective Robotic Construction](./docs/monographs/02-robotics-swarm-construction.md)
3. [Target Object Trade Study: Corbelled Lunar Vault](./docs/monographs/03-target-object-benchmark.md)
4. [Algorithms & Control Methods for Decentralized Object Construction](./docs/monographs/04-construction-algorithms.md)
5. [Climbing Construction Rover Hardware & Tabletop MVP (`Colonize-M1`)](./docs/monographs/05-robot-hardware-mvp.md)
6. [Explainable Swarm Telemetry & Physically Rich Three.js Demo UX](./docs/monographs/06-telemetry-and-threejs-ux.md)
7. [Verified Open-Source GitHub Repositories & Reusable Resource Catalog](./docs/monographs/07-oss-repos-and-resources.md)
8. [Colonize v2 System Architecture — Synthesis & Implementation Blueprint](./docs/monographs/08-system-architecture.md)
9. [Workpiece-Actuated & Ground-Level Assembly: Rotating Rigs, Jack-Up Builds, Tilt-Up & Caisson Pits](./docs/monographs/09-workpiece-actuated-assembly.md)
10. [Cranes, Hanging Rigs & Mobile Cable-Driven Swarms](./docs/monographs/10-cranes-and-hanging-rigs.md)
11. [Elevation Architecture Trade Study, Audited OSS Catalog & Colonize v2.1 Blueprint](./docs/monographs/11-elevation-trade-study-and-v2-1-architecture.md)

## What the Swarm Builds & Verifies

Every completed run is checked by 3D voxel physics solvers ([`src/systems.js`](src/systems.js)):

- **Underground Layout (under 5 layers of lunar regolith overburden):**
  - Stepped **Entry Ramp** descending from the surface **Lunar Lander** to `Y = 3`
  - **Main Airlock** (outer airtight airlock door + inner bulkhead door + air scrubber + light)
  - **Central Lobby** radiating to **5 structurally isolated units** (each separated by solid regolith & its own sealed bulkhead door):
    1. **Habitat + Bathrooms** (living bunks + partitioned wet-wall bathrooms with toilets/sinks)
    2. **Kitchen** (galley stove, prep, and plumbed sink)
    3. **Storage** (cargo racks; activates mid-build as an underground ISRU dropoff depot)
    4. **Mechanics** (dual redundant RTG/micro-reactor **Generators**, **Waste Disposal / Water Recycler**, and workbenches)
    5. **Science Lab** (cleanroom analyzer benches + plumbed lab drain)
- **Simulated Subsystems:**
  - **Airtightness & Pressurization:** 3D flood-fill from exterior lunar vacuum confirms `0` leaks across all 7 zones; bulkhead-closed isolation test confirms each module is an independent pressurized compartment; powered **Air Scrubbers** ramp room O₂ to 100% and maintain safe CO₂.
  - **Electrical Grid:** 6-connected 3D voxel continuity from Dual Generators + Surface Solar Array through ceiling **Conduits** (`Y = 5`) and vertical risers (`Y = 4`) to all 35 powered devices with positive net kW surplus.
  - **Waste Disposal & Plumbing:** 6-connected sub-floor **Pipe** network (`Y = 2`) routing Habitat Bathrooms, Kitchen Sink, and Science Lab Drain through the Lobby trench directly into the Mechanics Waste Recycler.
  - **3D Voxel Lighting:** 3D BFS light propagation from skylight and powered ceiling **Lights** illuminates 100% of interior rooms.
- **Stigmergic Behavior Switching:**
  - Homogeneous agents carry dynamic response thresholds $\theta_k$ over `{forage, excavate, sinter, plumb, wire, outfit}` with $P_k = s_k^n / (s_k^n + \theta_k^n)$ and mild task reinforcement, smoothly transitioning across mission waves without a central scheduler.
  - Builds directly on prior work in [CorelliaLab/swarm_intelligence](https://github.com/CorelliaLab/swarm_intelligence) and [CorelliaLab/slugbot_gemini](https://github.com/CorelliaLab/slugbot_gemini).

## Quick Start

No external npm runtime dependencies are required (Node ≥ 18):

```bash
# Run multi-seed verification suite (5 independent lunar terrains) + WarpCraft export
npm run verify

# Export a specific seed to WarpCraft Z-up JSON, ASCII slices, and Python loader
node scripts/export_warpcraft.mjs 42

# Launch local static viewer server
npm run serve
```

## WarpCraft Engine Interoperability

Snapshots exported under `exports/` follow [Astera-org/warpcraft-engine](https://github.com/Astera-org/warpcraft-engine)'s Z-up `SourceWorld` voxel convention (`[X, Y_horiz, Z_up]`), `MaterialTables` metadata, `SpawnPose`, and `RenderActors` agent poses, accompanied by `exports/load_in_warpcraft.py`.
