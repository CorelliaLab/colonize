# Monograph 02: Swarm Intelligence in Collective Robotic Construction

> **Series:** Colonize Research Monographs · **Focus:** Peer-reviewed ground climbing/carrying robot swarms, control theory, localization, deadlock avoidance, and the physics of decentralized 3D assembly.

---

## 1. Landscape of Collective Robotic Construction (CRC)

In their foundational *Science Robotics* review, Petersen, Napp, Stuart-Smith, Rus, and Kovac (2019) define **Collective Robotic Construction (CRC)** as teams of autonomous mobile robots that build structures much larger than themselves through physical modification of their shared environment. Unlike factory gantry 3D printers or single industrial manipulators — whose build envelope is bounded by the machine's own frame — CRC decouples structure size from robot size by allowing robots to **traverse, climb, and locally reference the growing structure itself**.

Because our target archetype for **Colonize** is **ground climbing/carrying rovers** (TERMES-style wheeled/tracked/legged bots that transport bricks and climb what they build), we categorize the robotics literature across four ground-based paradigms:

| Paradigm | Flagship Systems | Building Material | Coordination & Localization | Key Strength | Core Bottleneck |
|---|---|---|---|---|---|
| **Passive-Block Climbing Rovers** | Harvard **TERMES** (Petersen et al., 2011; Werfel et al., 2014) | Passive interlocking foam bricks (`21.5 × 21.5 × 4.5 cm`) with visual/tactile cues | Compiled local traffic rules (`structpath`), purely local IR/sonar/accelerometer sensing; zero global comms | Extreme hardware simplicity, arbitrary swarm scaling, provable deadlock freedom | Requires compiler pre-pass; limited to step-climbable shapes without overhangs unless modified |
| **Smart-Block / Extended Stigmergy** | IRIDIA **SRoCS / BuilderBot** (Allwright et al., 2019, 2021); Werfel & Nagpal (2006) | **Stigmergic Blocks** (MCU + RGB LEDs + NFC + spherical magnets) | Intelligence shifted into blocks; robots read LED color codes via onboard camera and write state via NFC | Eliminates global coordinate drift; supports arbitrary branching 3D rules cleanly | Active electronic blocks are expensive and unsuitable for bulk planetary regolith (great for tabletop MVP research!) |
| **Relative Lattice Crawlers** | MIT CBA **BILL-E** (Jenett & Cheung, 2017); **MILAbot** (Smith et al., 2025); Abdel-Rahman et al. (2022) | Ultra-light discrete cellular lattice voxels (octahedral/cubic trusses) | Inchworm bipeds mechanically register to lattice nodes on every step → **zero cumulative drift** | High strength-to-weight, arbitrary overhangs/cantilevers, recursive hierarchical assembly | Requires precision prefabricated truss voxels rather than raw masonry/regolith |
| **Amorphous & Found-Material Rovers** | Harvard/Cornell **Amorphous Ramp Builders** (Napp & Nagpal, 2014); **Stone-Stacking / Found Material** (Saboia & Napp, 2019, 2020) | Expanding foam, compliant sandbags, irregular found stones | Local slope/inclinometer sensing + physics-based stable-pose filtering | Works on unstructured planetary rubble/regolith with zero pre-fab parts | Hard to build exact geometric shelters/voids; high contact/friction uncertainty |

---

## 2. Deep Dive: Harvard TERMES (The Canonical Ground-Climbing Benchmark)

No paper better anchors our design than Harvard's **TERMES** system (Petersen, Nagpal & Werfel, RSS 2011; Werfel, Petersen & Nagpal, *Science* 2014). Its central architectural insight is **hardware–material–algorithm co-design**: instead of trying to give a small robot industrial-grade SLAM and millimeter-accurate manipulation, TERMES simplifies the environment *just enough* via passive brick geometry so ultra-simple autonomous rovers succeed reliably.

### 2.1 How TERMES Works End-to-End

```mermaid
flowchart LR
    A["User Target 3D Heightmap (e.g. Castle, Pyramid, Staircase)"] --> B["Offline Compiler (Werfel et al. 2014)"]
    B --> C["Structpath: Directed Acyclic Traffic Graph + Local Height Rules"]
    C --> D["Identical Firmware Loaded on N Autonomous Rovers"]
    D --> E["Rover Picks Brick at Seed/Depot"]
    E --> F["Climbs Onto Structure Following Local Brick Markings (IR) & 1-Step Whegs"]
    F --> G{"Local Rule Check (Current Cell Height + Neighbors)"}
    G -- "Valid & Safe" --> H["Deposit Brick Ahead -> Continue Exit Path"]
    G -- "Not Yet Ready" --> F
    H --> I["Descend Structure -> Loop Back to Depot"]
```

### 2.2 The Three Hard Engineering Problems TERMES Solved

1. **Zero-Drift Local Navigation Without GPS or Motion Capture:**
   Global dead reckoning on wheels fails within meters on uneven terrain. TERMES bricks carry high-contrast black-and-white fiducial patterns on their top faces plus physical edge grooves, and each brick aligns passively to the bricks below it via tapered indents/protrusions and embedded magnets. Every time a robot steps onto a brick, its 7 downward-facing IR sensors re-center its pose against the brick's pattern. **Localization error resets to zero on every brick step** — the exact principle MIT CBA later generalized as *"relative robotics"* (Jenett & Cheung, 2017).

2. **Deadlock and Reachability Under Gravity:**
   In 3D construction with climbing rovers, robots can only ascend or descend **one brick step at a time** ($\Delta z \le 1$). If two robots blindly place bricks in arbitrary order, they inevitably create **cliffs** ($\Delta z \ge 2$) that trap robots on top of towers, seal off interior courtyards before they are finished, or block the sole exit path!
   Werfel et al. (2011, 2014) solved this by compiling the target heightmap into a **structpath** — a directed acyclic flow of one-way traffic lanes over the structure footprint — combined with local **build-order constraints**:
   - A site $(x, y)$ may only be raised to height $h$ after its downstream exit path has sufficient height for the builder to step off safely and without creating an unclimbable cliff;
   - Every robot enters at a seed brick, follows the one-way structpath while carrying a brick, deposits at the first valid site along its branch, and exits without ever turning head-on into oncoming traffic.

3. **Fault Tolerance & Arbitrary Swarm Size:**
   Because robots never communicate directly, never assume how many teammates exist, and never rely on a shared clock, you can **drop 1 robot or 100 robots into the arena, remove half mid-build, or knock a brick off the structure**, and the surviving swarm automatically converges to the exact target structure (proven mathematically in Werfel et al., 2014).

### 2.3 Where TERMES Stops (And Where Our Research Advances)
TERMES's original algorithm has three classic limitations noted in the literature (Petersen et al., 2019; Rameš & Surynek, 2024; Lam et al., 2020):
- **No Overhangs / Roofed Voids:** A pure heightmap $H(x, y)$ cannot represent an arch, tunnel, or enclosed shelter roof because every brick must sit directly on top of a solid column!
- **Temporary Ramps Are Not Easily Dismantled in Pure Heightmap Mode:** Building a tall narrow tower or arch requires **temporary scaffolding/ramps** that must later be removed once the upper tier is complete (addressed in later Multi-Agent Collective Construction / MACC planners such as Lam et al., 2020, and Rameš & Surynek, 2024).
- **Single Seed Entry Bottleneck:** Funneling all robots through one seed brick creates traffic queues as $N$ scales; multi-entry or perimeter-foraging swarms parallelize dramatically better.

---

## 3. Beyond TERMES: Four Critical Extensions in Robotics Literature

### 3.1 Extended Stigmergy & Smart Material (SRoCS — Allwright et al., 2019, 2021)
At IRIDIA (ULB, Marco Dorigo's lab), Michael Allwright, Navneet Bhalla, Carlo Pinciroli, and Marco Dorigo created the **Swarm Robotics Construction System (SRoCS)** — the first completely open-source hardware + ARGoS3 simulation platform for multi-robot construction (*HardwareX* 2019; *Swarm Construction Coordinated Through the Building Material*, 2021).
- **Key Idea:** Move the coordination state *out* of the robot's memory and *into* the blocks themselves (**Stigmergic Blocks**, containing an ATmega328P MCU, NFC coils on each face, RGB LEDs, and spherical self-aligning magnets).
- **Why It Matters:** When a `BuilderBot` places a block, it flashes the block's color via NFC; the block propagates local graph rules to neighboring blocks and updates its LED color to tell the *next* passing robot (which only needs a forward camera) whether to attach another block to its left, right, or top!
- **Takeaway for Colonize:** Even if lunar bricks are passive regolith, **visualizing each placed brick's local "stigmergic cue state"** in our 3D simulation (as subtle glowing face markings / rule slots) gives the exact same human legibility as SRoCS's LED blocks!

### 3.2 Hierarchical & Relative Lattice Assembly (MIT CBA — BILL-E & MILAbot, 2017–2025)
Benjamin Jenett, Kenneth Cheung, Amira Abdel-Rahman, and Miana Smith at MIT's Center for Bits and Atoms (CBA) pushed discrete climbing construction into **true 3D overhangs, bridges, and load-bearing aerospace trusses** (Jenett & Cheung, 2017; Abdel-Rahman et al., 2022; Smith et al., SCF 2025):
- **Relative Robot Principle:** Just like TERMES, `BILL-E` and `MILAbot` register mechanically onto periodic voxel nodes on every step so errors never accumulate.
- **Digital Twin + Realignment Recovery:** Smith et al. (2025) run a web-based 3D voxel simulator synchronized via WebSocket to physical inchworm bots; whenever a pose deviation is detected, the bot retreats one voxel and re-approaches rather than replanning globally.
- **Throughput Scaling Law:** They identify the **traversal bottleneck** of all ground-climbing swarms: as structure radius $R$ grows, round-trip ferry time scales as $O(R)$, eventually saturating throughput unless robots form **bucket-brigade relay chains** (directly connecting to your `Ansible` / `Caretaker` work in `CorelliaLab/swarm_intelligence`!) or hierarchical sub-assemblies!

### 3.3 Amorphous & Unstructured Planetary Construction (Napp & Nagpal, 2014; Saboia & Napp, 2020)
What if the terrain is NOT a flat laboratory table, and the building material is uneven lunar regolith or rubble?
- **Napp & Nagpal (*Robotica*, 2014; ICRA 2014):** Showed that simple ground robots measuring only local slope (tilt) can deposit amorphous material (foam/sandbags) using a tiny local rule (*"if local slope exceeds climbable threshold $\alpha_{\max}$, deposit a wedge at the base of the step"*) to autonomously build navigable ramps over arbitrary jagged obstacles!
- **Saboia & Napp (2019, 2020):** Demonstrated autonomous robotic dry-stacking of irregular stones using **physics-simulation stability filtering** — sampling candidate poses in a rigid-body physics engine to guarantee static equilibrium before committing a placement.
- **Takeaway for Colonize:** Running a real rigid-body physics engine (**Rapier3D WASM**) inside our Three.js demo lets us enforce *genuine* gravity, friction, tipping, and arch compression — not fake floating voxel arrays!

### 3.4 Multi-Agent Collective Construction (MACC) Planning & Learning (2020–2025)
Recent robotics and AI venues formalize TERMES-style climbing construction as the **Multi-Agent Collective Construction (MACC)** problem:
- **Exact & Hierarchical Solvers:** Lam et al. (2020) and Rameš & Surynek (2024, *"Reaching New Heights in Multi-Agent Collective Construction"*) formulate MACC with **temporary ramp construction and deconstruction**, proving exact and near-optimal makespans for structures that require building and tearing down scaffolding to reach tall peaks or arches.
- **3D Decomposition & General Modular Structures:** Singh et al. (2024) and Kostitsyna et al. (2025) decompose complex 3D targets into conflict-free sub-regions so multiple climbing teams work in parallel without livelock.
- **MARL & GNN Policies:** Recent Construction MDP (CMDP) and physics-informed attention/GNN MARL papers (2024) learn decentralized congestion-avoidance and task-selection policies from local ray/neighbor observations, confirming that **local graph observations + physics-aware rewards** transfer across changing swarm sizes ($N$).

---

## 4. Key Control & Mechanics Failure Modes We Must Simulate Explicitly

A great swarm simulation doesn't hide failure modes — it **makes them visible** so the user sees *why* good swarm rules beat naive ones! Across the CRC literature, five failure modes dominate ground climbing-rover construction:

1. **Cliff / Stranding Deadlock:** A robot places a block that leaves a $\ge 2$-step drop around itself or blocks the sole ramp back down.
2. **Head-On Corridor Livelock:** Two loaded rovers meet nose-to-nose on a 1-brick-wide ramp or wall crest with no passing lane or yield rule.
3. **Structural Collapse / Tipping (Overhang Failure):** Placing a cantilevered or arch brick without counterweight/support causes bricks (or the climbing rover itself!) to topple under gravity.
4. **Localization Drift Accumulation:** Without periodic local registration to placed blocks (AprilTag/IR/mechanical detent), placement offsets compound until bricks miss interlock pins.
5. **Depot Starvation / Traversal Bottleneck:** As the structure grows taller, robots spend 85%+ of their time walking up and down ramps instead of placing — directly motivating **relay handoffs / local staging depots**.

---

## 5. Verified References

1. Werfel, J., & Nagpal, R. (2006). Extended stigmergy in collective construction. *IEEE Intelligent Systems*, 21(2), 20–28. URL: [Princeton Collaborate](https://collaborate.princeton.edu/en/publications/extended-stigmergy-in-collective-construction/).
2. Petersen, K., Nagpal, R., & Werfel, J. (2011). TERMES: An autonomous robotic system for three-dimensional collective construction. *Proceedings of Robotics: Science and Systems (RSS VII)*. URL: [rss07/p35.pdf](https://www.roboticsproceedings.org/rss07/p35.pdf).
3. Werfel, J., Petersen, K., & Nagpal, R. (2011). Distributed multi-robot algorithms for the TERMES 3D collective construction system. *IROS Workshop / Harvard SEAS*. URL: [Harvard DASH](https://dash.harvard.edu/bitstreams/7312037c-fd93-6bd4-e053-0100007fdf3b/download).
4. Werfel, J., Petersen, K., & Nagpal, R. (2014). Designing collective behavior in a termite-inspired robot construction team. *Science*, 343(6172), 754–758. DOI: [10.1126/science.1245842](https://pubmed.ncbi.nlm.nih.gov/24531967/).
5. Napp, N., & Nagpal, R. (2014). Distributed amorphous ramp construction in unstructured environments. *Robotica*, 32(2), 279–290. URL: [Cambridge Core](https://www.cambridge.org/core/journals/robotica/article/distributed-amorphous-ramp-construction-in-unstructured-environments/9C5E8469641BF3A6C65EF308D2873DC7).
6. Jenett, B., & Cheung, K. (2017). BILL-E: Robotic platform for locomotion and manipulation of lightweight space structures. *AIAA SciTech 2017*. URL: [MIT CBA PDF](https://cba.mit.edu/docs/papers/17.06.scitech.bille.pdf).
7. Petersen, K. H., Napp, N., Stuart-Smith, R., Rus, D., & Kovac, M. (2019). A review of collective robotic construction. *Science Robotics*, 4(28), eaau8479. DOI: [10.1126/scirobotics.aau8479](https://pubmed.ncbi.nlm.nih.gov/33137745/).
8. Allwright, M., Bhalla, N., Pinciroli, C., & Dorigo, M. (2019). An open-source multi-robot construction system (BuilderBot & Stigmergic Blocks). *HardwareX*, 5, e00050. URL: [ResearchGate Fulltext](https://www.researchgate.net/publication/329516600_An_open-source_multi-robot_construction_system).
9. Saboia, M., Thangavelu, V., & Napp, N. (2019–2020). Autonomous modification of unstructured environments with found material / Planning for robotic dry stacking with irregular stones. *ICRA / RSS*. URL: [ResearchGate](https://www.researchgate.net/publication/339848687_Autonomous_Modification_of_Unstructured_Environments_with_Found_Material).
10. Allwright, M., Zhu, W., & Dorigo, M. / Zheng, Y. et al. (2021). Swarm construction coordinated through the building material. *IRIDIA / Frontiers*. URL: [ResearchGate](https://www.researchgate.net/publication/351695206_Swarm_Construction_Coordinated_Through_the_Building_Material).
11. Rameš, V., & Surynek, P. (2024). Reaching new heights in multi-agent collective construction. *arXiv:2408.13615*. URL: [arXiv HTML](https://arxiv.org/html/2408.13615).
12. Smith, M. M. et al. (2025). Hierarchical discrete lattice assembly: An approach for the digital fabrication of large-scale structures (MILAbot). *ACM Symposium on Computational Fabrication (SCF '25)*. URL: [arXiv:2510.13686](https://arxiv.org/html/2510.13686v1).
