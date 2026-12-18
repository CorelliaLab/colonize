# Monograph 04: Algorithms & Control Methods for Decentralized Object Construction

> **Series:** Colonize Research Monographs · **Focus:** Head-to-head comparison of decentralized construction algorithms, deadlock/stability guarantees, evolutionary optimization hooks, and rigorous counterfactual ablations.

---

## 1. The Algorithmic Problem Statement

Given $N$ homogeneous ground-climbing rovers operating under gravity with **local sensing only** (no global GPS, no central task dispatcher), a **brick depot / forage zone**, and a target 3D discrete structure $S^*$ (specifically, the **Corbelled Lunar Vault** from Monograph 03), each rover must execute a local feedback policy $\pi(\text{obs}_i) \to a_i$ where:

- **Local Observation ($\text{obs}_i$):**
  1. Current local grid pose relative to the structure via **brick-step registration** (IR/AprilTag pattern on the brick underneath + IMU tilt);
  2. Immediate **3×3×3 voxel occupancy & brick-type neighborhood** (sensed via short-range ToF/IR/vision);
  3. Nearby teammate proximity & heading within local collision radius $r_{\text{sense}} \approx 2$ brick lengths (ultrasonic/ToF/LED beacon);
  4. Internal proprioception: `carryingBrick ∈ {false, true}`, battery/energy level, local waiting timer `t_wait`, and response thresholds $\boldsymbol{\theta}_i$.
- **Discrete-to-Continuous Action Primitives ($a_i$):**
  `DRIVE_STEP`, `TURN_90`, `CLIMB_UP`, `CLIMB_DOWN`, `PICK_BRICK`, `PLACE_BRICK`, `REMOVE_RAMP_BRICK`, `HANDOFF_BRICK`, `YIELD_BACKOFF`.

---

## 2. Five Algorithmic Families Compared

| Method | Core Mechanism | Guarantees Exact Target? | Handles Overhangs & Ramps? | Human Legibility | Best Role in Colonize |
|---|---|:---:|:---:|:---:|---|
| **1. Pure Local 3D Cellular Automata / Lattice Swarms** (Theraulaz & Bonabeau, 1995) | Lookup table mapping 26-neighbor 3×3×3 brick pattern → deposit action | Only emergent families (unless carefully hand-staged) | Partially (needs staged brick types) | **Very High** (rule # directly inspectable) | Core building block for local placement preconditions! |
| **2. Compiled Extended Stigmergy (`Structpath` + Precedence DAG)** (Werfel et al., 2014; Rameš & Surynek, 2024) | Offline compiler converts target 3D structure + equilibrium constraints into one-way traffic lanes (`structpath`) and per-cell local preconditions | **Yes (provably deadlock-free & complete)** | **Yes** (with counterweight DAG + ramp teardown phase!) | **Very High** (every arrow, lane & precondition visible!) | **Primary Baseline & Structural Backbone** for Colonize MVP! |
| **3. Extended Stigmergy in Smart Material (SRoCS)** (Werfel & Nagpal, 2006; Allwright et al., 2021) | Placed bricks store finite-state tags (LED/NFC) signaling exact adjacent next-block slots | **Yes** | **Yes** | **Extremely High** (bricks glow with next-step cues!) | Virtual "cue visualization" layer + tabletop MVP option! |
| **4. Response-Threshold Division of Labor + Bucket-Brigade Relay** (Bonabeau et al., 1998; `swarm_intelligence`) | Continuous thresholds $\theta_k$ switch bots dynamically between *Forage/Fetch*, *Ramp/Structure*, *Relay Handoff*, and *Ramp Teardown* | Preserves target when layered atop Method 2 | **Yes** — solves the $O(R)$ climbing traversal bottleneck! | **High** (live threshold gauges & role state) | **Primary Colonize Extension** over vanilla TERMES! |
| **5. Evolutionary (`Hive` sep-CMA-ES) / MARL-GNN Policies** (`swarm_intelligence`; CMDP, 2024) | Optimizes continuous steering, traffic-yield, threshold, and handoff parameters over rollouts | Preserves target when constrained by Method 2 safety shield | Learns congestion-free flow & ramp timing | Moderate (inspectable if genome is small, < 30 floats!) | **Phase 2 Optimization** — beat our hand-tuned baseline on held-out seeds! |

---

## 3. Core Algorithm Design: Safety-Shielded Stigmergic Vault Construction

Instead of choosing *either* brittle pure emergence *or* rigid centralized scheduling, the literature converges on a **two-layer decentralized architecture**:

### Layer A: Offline Structural Compiler (Target Blueprint → Local Stigmergic Rule Graph)
Before deployment, a lightweight deterministic compiler analyzes the target 3D brick structure $S^*$ (e.g., our 64-brick Corbelled Lunar Vault + 16 temporary ramp bricks) and outputs **only local data** that every rover carries in tiny onboard ROM (< 4 KB):

1. **Physical Support & Counterweight DAG ($G_{\text{prec}}$):**
   - Standard gravity rule: a brick at $(x, y, z)$ requires support directly below $(x, y-1, z)$ (except the Crown Keystone, which requires *both* East and West `C3` corbels in place).
   - **Corbel Counterweight Rule:** An inward-cantilevered corbel brick (`C2` or `C3`) has an explicit local prerequisite edge from its outer backing counterweight brick (`B2` or `B3`) directly behind it! Thus the local rule *"place `C2` only if `[below == F1] AND [outer_neighbor == B2]`"* physically guarantees zero collapse under Rapier3D gravity!
2. **Climbability & Exit-Safety Invariant ($\Delta y \le 1$):**
   - A rover standing at neighbor cell $u$ placing a brick at cell $v$ must always retain an unobstructed retreat path where every step has $|\Delta y| \le 1$, and must never raise a cell in front of an unfinished interior slot that would become unreachable.
   - This compiles automatically into a **one-way directed `structpath`** (Werfel et al., 2014) over the East and West flank ramps: rovers ascend along the outer lane, deposit inward from back-to-front along the vault spine, and descend cleanly down the opposite return ramp — eliminating head-on ramp deadlocks!
3. **Two-Phase Ramp Lifecycle (Build → Lock → Dismantle):**
   - Temporary ramp bricks carry a semantic flag `kind = RAMP_TEMP`.
   - While any permanent brick in the ramp's reachable upper tiers is still missing, local rule **R-BUILD** maintains the ramp (`height` grows monotonically up to Tier 3).
   - The moment a rover detects the **Crown Keystone** in place at the top of its `structpath` (purely local observation when reaching the ridge!), it transitions its local phase bit to `TEARDOWN` (and optionally gossips that 1-bit `KEYSTONE_LOCKED` flag on neighbor contact, exactly like `slugbot_gemini`'s contact gossip!).
   - In `TEARDOWN`, rovers walk up to the tip of the temporary ramp, pick up the highest `RAMP_TEMP` brick from top-to-bottom (strictly preserving $\Delta y \le 1$ retreat!), and carry it back to the depot until the freestanding vault stands clean!

```mermaid
stateDiagram-v2
    [*] --> FETCH_BRICK
    FETCH_BRICK --> ENTER_STRUCTPATH : Picked brick at Depot or Relay
    ENTER_STRUCTPATH --> CLIMB_AND_SCAN : Registered on Seed Brick
    CLIMB_AND_SCAN --> YIELD_OR_HANDOFF : Teammate blocking ahead
    YIELD_OR_HANDOFF --> CLIMB_AND_SCAN : Path clear (or brick transferred!)
    CLIMB_AND_SCAN --> PLACE_BRICK : Local 3x3x3 Rule Matched AND Counterweight Safe
    PLACE_BRICK --> DESCEND_EXIT : Brick seated & verified
    DESCEND_EXIT --> FETCH_BRICK : Exited onto ground plane
    CLIMB_AND_SCAN --> DISMANTLE_RAMP : Local Keystone Detected (Teardown Mode)
    DISMANTLE_RAMP --> RETURN_BRICK : Picked top RAMP_TEMP brick
    RETURN_BRICK --> FETCH_BRICK : Dropped recycled brick at Depot
    FETCH_BRICK --> DRIVE_THROUGH_VERIFY : Vault Complete & All Ramps Cleared
```

### Layer B: Dynamic Runtime Coordination (Response Thresholds + Local Bucket-Brigade Handoff)

Pure TERMES leaves two performance gaps when $N$ grows from `2` to `8+` rovers:
1. **Queueing & Congestion on the Ramp:** If Rover A (carrying a brick, climbing up) meets Rover B (empty, waiting near the ramp crest), vanilla TERMES forces Rover A to wait until Rover B crawls all the way down to the depot and back.
2. **Imbalanced Work Across East/West Flanks & Foraging:** If one flank has an obstacle or a rover breaks down, fixed lane assignments leave one side starved.

We solve both using two tiny, biologically grounded local mechanisms drawn straight from your prior repos:

- **Local Bucket-Brigade Handoff (Inspired by `CorelliaLab/swarm_intelligence` Caretaker + `slugbot_gemini` Contact Gossip):**
  When a loaded ascending rover encounters an unloaded rover ahead on the same ramp/corridor (within tactile/IR range `1.2` bricks), it can execute a **direct brick transfer (`HANDOFF_BRICK`)** with probability governed by a learned threshold $\theta_{\text{handoff}}$: the upper rover receives the brick and continues upward to place it immediately, while the lower rover turns back to the depot for the next brick! This turns long climbing ramps into high-throughput **self-organizing bucket brigades**, overcoming MIT CBA's $O(R)$ traversal bottleneck (Smith et al., 2025).
- **Reinforced Response Thresholds (`Bonabeau et al., 1998`):**
  Each rover maintains thresholds $\theta_{\text{forage}}, \theta_{\text{west}}, \theta_{\text{east}}, \theta_{\text{ramp}}, \theta_{\text{relay}}$ updated from local waiting time, depot stock, and neighbor contact gossip — allowing automatic rebalancing if one wing loses a robot or encounters a fallen brick!

---

## 4. Counterfactual Ablation Suite (Making Collective Intelligence Unmistakably Visible)

To avoid Iteration 1's *"I can't tell what's happening"* trap, the simulator will ship with **four selectable policy presets** runnable on the exact same seed and Rapier3D physics world:

| Preset Mode | What Is Enabled / Disabled | Expected Observable Behavior in 3D |
|---|---|---|
| **1. `Ablation: Naive Greedy` (Broken Baseline)** | No counterweight rule, no one-way `structpath`, no ramp ordering | Rovers rush the nearest target slot; corbel bricks **visibly tip and crash** into the shelter bay; rovers get **stranded on cliffs** or **jam nose-to-nose** on narrow ramps! |
| **2. `TERMES Local Rules` (Classic Literature Baseline)** | Compiled 3×3×3 local rules + counterweight safety + one-way `structpath`; **no** bucket-brigade handoff or gossip | Clean, zero-collapse, 100% completion with arbitrary $N$ and fault tolerance — but notice visible **single-file ramp queues** at $N \ge 6$! |
| **3. `Colonize Adaptive Swarm` (Full Method)** | TERMES safety rules + **bucket-brigade ramp handoffs** + **contact-gossip teardown** + **response thresholds** | Zero collapses, **30–45% faster makespan** at $N \ge 6$, dramatic reduction in idle wait time, clean automatic ramp recycling, and automatic fault recovery! |
| **4. `Evolved Policy (Hive CMA-ES)` (Phase 2)** | Compact ~18-parameter continuous policy (handoff probability, yield patience, flank selection thresholds, speed/spacing gains) evolved via `swarm_intelligence`'s `Hive` optimizer on disjoint seeds | Quantitatively beats hand-tuned Adaptive Swarm on unseen depot/crater geometries (same strict train/val/test discipline as `swarm_intelligence/RESULTS.md`!). |

---

## 5. Mathematical Metrics & Verification Harness

Every simulation run logs deterministic, reproducible metrics (matching the rigor of `swarm_intelligence/RESULTS.md` and `slugbot_gemini`):

1. **Completion Rate & Structural Stability:** `%` of target vault bricks seated within pose tolerance ($\Delta p < 8\text{ mm}$, tilt $< 3^\circ$ in Rapier3D) + `0` dropped/collapsed bricks.
2. **Makespan ($T_{95}, T_{100}$):** Simulation ticks to vault keystone closure and to full temporary-ramp cleanup.
3. **Swarm Scaling Efficiency:** Throughput speedup $S(N) = T(1) / T(N)$ across $N \in \{1, 2, 4, 6, 8, 12\}$ rovers — directly showing where vanilla TERMES saturates and where bucket-brigade handoffs keep scaling!
4. **Congestion & Deadlock Telemetry:** Fraction of total rover-ticks spent in `YIELD_OR_HANDOFF` vs. active transport/placement; count of resolved vs. terminal deadlocks.
5. **Perturbation Recovery Score:** Time to recover when a human clicks **"Destroy Brick"** (knocks a structural brick off the vault mid-build) or **"Kill Rover"** (freezes a rover in place as an obstacle).

---

## 6. Verified References

1. Theraulaz, G., & Bonabeau, E. (1995). Coordination in distributed building. *Science*, 269(5224), 686–688. DOI: [10.1126/science.269.5224.686](https://pubmed.ncbi.nlm.nih.gov/17758813/).
2. Bonabeau, E., Theraulaz, G., & Deneubourg, J.-L. (1998). Fixed response thresholds and the regulation of division of labor in insect societies. *Bulletin of Mathematical Biology*, 60(4), 753–807.
3. Werfel, J., & Nagpal, R. (2006). Extended stigmergy in collective construction. *IEEE Intelligent Systems*, 21(2), 20–28.
4. Werfel, J., Petersen, K., & Nagpal, R. (2011). Distributed multi-robot algorithms for the TERMES 3D collective construction system. *Harvard SEAS / IROS Workshop*. URL: [Harvard DASH](https://dash.harvard.edu/bitstreams/7312037c-fd93-6bd4-e053-0100007fdf3b/download).
5. Werfel, J., Petersen, K., & Nagpal, R. (2014). Designing collective behavior in a termite-inspired robot construction team. *Science*, 343(6172), 754–758. DOI: [10.1126/science.1245842](https://pubmed.ncbi.nlm.nih.gov/24531967/).
6. Allwright, M., Bhalla, N., Pinciroli, C., & Dorigo, M. (2021). Swarm construction coordinated through the building material. *IRIDIA / ResearchGate*. URL: [ResearchGate](https://www.researchgate.net/publication/351695206_Swarm_Construction_Coordinated_Through_the_Building_Material).
7. Rameš, V., & Surynek, P. (2024). Reaching new heights in multi-agent collective construction. *arXiv:2408.13615*. URL: [arXiv HTML](https://arxiv.org/html/2408.13615).
8. Multi-agent Reinforcement Learning Enhanced Decision-Making of Crew Agents During Construction (*CMDP*, 2024). *arXiv:2409.01060*. URL: [arXiv PDF](https://arxiv.org/pdf/2409.01060).
9. Physics-Informed Multi-Agent Reinforcement Learning for Multi-Robot Systems (2024). *arXiv:2401.00212*. URL: [arXiv HTML](https://arxiv.org/html/2401.00212v1).
10. Singh, S. et al. (2024). Hierarchical planning for long-horizon multi-agent collective construction. URL: [ResearchGate](https://www.researchgate.net/publication/382983995_Hierarchical_Planning_for_Long-Horizon_Multi-Agent_Collective_Construction).
11. Kostitsyna, I. et al. (2025). Multi-agent collective construction of general modular structures. URL: [ResearchGate](https://www.researchgate.net/publication/395228221_Multi-Agent_Collective_Construction_of_General_Modular_Structures).
