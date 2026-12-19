# Monograph 03: Target Object Trade Study — Selecting a Legible Single-Structure Benchmark

> **Series:** Colonize Research Monographs · **Focus:** Choosing one iconic, physically nontrivial, literature-grounded structure to replace Iteration 1's opaque multi-room base with a crystal-clear proof of collective intelligence.

---

## 1. Why Iteration 1 Was Opaque — And What a Good Target Must Prove

Iteration 1 attempted to build a 7-room underground moonbase spanning `2,439` voxels across 4 vertical layers with 28 tiny bots. Even though all 6 physics verifiers passed across 5 seeds, a human watching the viewport could not answer three basic questions at a glance:

1. **Why did Rover #4 just put *that* brick *there*?**
2. **What physical or geometric constraint forced the swarm to build in this order?**
3. **What visibly goes wrong if we turn off the swarm's coordination algorithm?**

In experimental swarm robotics (Werfel et al., 2014; Petersen et al., 2019; Allwright et al., 2021), a benchmark target object succeeds only when it satisfies **five legibility criteria**:

- **Compact Brick Count (`40–90` discrete blocks):** Small enough that a viewer can track every individual brick from pickup to placement in 30–90 seconds, yet large enough to require multi-robot parallelism and multi-tier climbing.
- **Physical Necessity of Build Order:** Violating construction order must cause an *immediately visible physical failure* under real gravity — e.g., **structural collapse/tipping**, **rover stranding on an unclimbable cliff ($\Delta z \ge 2$)**, or **corridor deadlock**.
- **Genuine 3D Climbing & Scaffolding:** Ground rovers must physically climb the structure they are building (one brick step at a time) and construct — then optionally dismantle — temporary access ramps.
- **Unmistakable Macro-Function:** Even a non-specialist immediately recognizes what the finished artifact is and can test whether it *works* (e.g., an intact hollow vault a rover can drive through, or a load-bearing bridge).
- **Direct Architectural Lineage to Planetary Base Building:** The single object should be a genuine structural primitive of a future Moon/Mars base — not a dead-end toy shape.

---

## 2. Five Candidate Targets from the Research Literature

### Candidate A: TERMES Stepped Castle / Pyramid (`Werfel, Petersen & Nagpal, Science 2014`)
- **Literature Basis:** The original Harvard TERMES physical demonstration built a 3-tier staircase, a 4-tier pyramid, and a miniature castle out of passive interlocking foam bricks (`21.5 × 21.5 × 4.5 cm`).
- **Mechanics Tested:** 1-step climbability ($\Delta z \le 1$), one-way `structpath` traffic flow, fault tolerance under robot loss or brick disturbance.
- **Strengths:** Provably deadlock-free baseline; ideal sanity check and onboarding preset.
- **Limitations:** Purely solid heightmap $H(x, y)$ — **no interior hollow void, no overhangs, no structural tipping physics**, and no temporary-ramp teardown. Visually reads like a solid ziggurat rather than a shelter.

### Candidate B: Self-Supporting Corbelled Lunar Regolith Vault ("Arch Shelter")
- **Literature Basis:**
  - **Space Architecture & Lunar ISRU:** Foster + Partners & ESA (2013) catenary/cellular regolith habitat vaults; ESA **STACK** (*Sintered, Topologically interlocked, Rover-Assembled* masonry); ASCE *Earth & Space 2024* (*Topological Interlocking Bricks for Habitat Construction in Lunar Gravity*); and *A Pyramidal ISRU Lunar Habitat Design Based on Topological Interlocking* (`arXiv:2610.01770`, 2026).
  - **Collective Robotics & Biology:** Bridges *Macrotermes* two-pillar arch convergence (Grassé, 1959; Camazine et al., 2001) with roofed-shelter construction (Werfel et al., 2014; Ardiny et al., 2016) and MACC temporary ramp assembly/disassembly (Rameš & Surynek, 2024).
- **Geometry:** A freestanding, mortar-less **corbelled barrel vault** (`~64–76` interlocking bricks, 4 tiers tall, enclosing a `3 × 4 × 3` brick hollow interior bay open at both ends so a rover can drive straight through the finished shelter!).
- **Mechanics Tested (ALL FIVE AT ONCE!):**
  1. **True Gravity & Overhang Physics (Counterweight Invariant):** Each inward-stepped corbel brick protrudes over the empty interior bay by $\approx 0.35$ brick lengths. Under Rapier3D rigid-body physics, placing an inward corbel brick *before* its outer backing/counterweight brick causes it to **tip inward and crash onto the shelter floor**!
  2. **Two-Sided Convergence & Keystone Closure:** Two parallel buttress walls rise symmetrically on East and West flanks and step inward until the final **Keystone** ridge bridges the hollow span.
  3. **Climbing + Temporary Ramp Lifecycle:** Rovers can only climb $\Delta z = 1$ brick per step. To deliver bricks to Tiers 3 and 4, the swarm builds temporary stepped access ramps along the vault's outer flanks — and once the keystone locks, **dismantles and returns the ramp bricks to the depot**, revealing the clean freestanding shelter!
  4. **Direct Path to the Planetary Base:** A sintered regolith barrel vault is literally the load-bearing radiation shield of a lunar habitat module. Connecting 5 vaults around a central hub scales straight back to the full Moonbase!

### Candidate C: Gap-Spanning Cantilever Bridge (`Reid et al., PNAS 2015`; `Napp & Nagpal, Robotica 2014`)
- **Literature Basis:** Army ant dynamic living bridges across terrain gaps; amorphous ramp builders bridging rubble steps.
- **Strengths:** Dramatic functional payoff — after bridging a lunar rille/trench, rovers drive across it to harvest an isolated ice deposit.
- **Limitations:** Horizontal mid-air spans longer than 2 bricks cannot be dry-stacked from passive masonry without tensile fasteners/truss pins or sacrificial fill. Better suited to MIT CBA lattice crawlers (`BILL-E`) than masonry bricks.

### Candidate D: Termite-Inspired Ventilated Chimney Tower (`Ocko et al., JEB 2017`; `Theraulaz & Bonabeau, Science 1995`)
- **Literature Basis:** Fluted convective *Macrotermes* / *Odontotermes* mounds and 3×3×3 wasp lattice swarms.
- **Strengths:** Iconic showcase of purely emergent morphogenesis without an explicit target blueprint.
- **Limitations:** Convective wind/thermal ventilation is physically meaningless in lunar vacuum (better for a Mars/Earth biomimetic demo), and hollow vertical towers lack obvious functional pass/fail verification compared to a shelter or bridge.

### Candidate E: Aerospace Cellular Lattice Truss (`Jenett & Cheung, 2017`; `Smith et al., SCF 2025`)
- **Literature Basis:** MIT CBA `BILL-E` and `MILAbot` hierarchical discrete voxel trusses.
- **Strengths:** Ultra-high stiffness-to-weight, arbitrary 3D overhangs, clean mechanical self-registration.
- **Limitations:** Requires precision prefabricated octahedron truss voxels and 5-DOF inchworm grippers — diverges from wheeled/wheg ground rovers and ISRU lunar bricks.

---

## 3. Quantitative Trade-Study Matrix

Scored `1` (weak) to `5` (outstanding) against our MVP legibility and lunar-relevance goals:

| Criterion (Weight) | A. TERMES Pyramid | **B. Corbelled Lunar Vault** | C. Gap Bridge | D. Ventilated Tower | E. Lattice Truss |
|---|:---:|:---:|:---:|:---:|:---:|
| **Visual Legibility of Local Rules** (25%) | 4 | **5** | 4 | 3 | 4 |
| **Real Gravity / Stability Physics Drama** (20%) | 2 | **5** | 4 | 3 | 3 |
| **Climbing & Ramp Lifecycle Visibility** (20%) | 4 | **5** | 3 | 4 | 3 |
| **Counterfactual Ablation Contrast** (15%) | 4 | **5** | 4 | 3 | 3 |
| **Relevance to Lunar Base + Tabletop MVP** (20%) | 3 | **5** | 3 | 2 | 4 |
| **Weighted Total (out of 5.0)** | **3.45** | **5.00** | **3.60** | **3.05** | **3.45** |

---

## 4. Detailed Specification of the Winning Benchmark: The Corbelled Lunar Vault

### 4.1 Cross-Section Geometry (Gravity-Stable Dry-Stacked Masonry)

Looking along the vault axis (Z-axis, 4 bays deep), every cross-section slice obeys **classical corbel equilibrium** (center of mass of every cantilevered sub-stack stays strictly inside its supporting base polygon!):

```text
Tier 4 (Crown):          [   KEYSTONE   ]           (Bridges 1.0-brick gap; rests 0.5 on E + 0.5 on W!)
Tier 3 (Corbel 2):    [B3][ C3 ]  [ C3 ][B3]        (Counterweight B3 MUST precede inner corbel C3!)
Tier 2 (Corbel 1):  [B2][ C2 ]      [ C2 ][B2]      (Counterweight B2 MUST precede inner corbel C2!)
Tier 1 (Foundation):[F1][ F1 ]      [ F1 ][F1]      (Solid footing; 3-brick wide hollow interior bay!)
                     ^^^              ^^^
               West Buttress    East Buttress
                 <--- 3-brick drive-through bay --->
```

```mermaid
flowchart TD
    S0["Phase 0: Seed Marker + Brick Depot Placed on Lunar Regolith"] --> S1["Phase 1: Foundation Footings (Tier 1 East & West Walls)"]
    S1 --> S2["Phase 2: Flank Access Ramps + Outer Counterweight Buttresses (B2)"]
    S2 --> S3["Phase 3: Inner Corbel Course 1 (C2) — Safe Only After B2 Lock"]
    S3 --> S4["Phase 4: Ramp Extension + Outer Counterweight Buttresses (B3)"]
    S4 --> S5["Phase 5: Inner Corbel Course 2 (C3) — Safe Only After B3 Lock"]
    S5 --> S6["Phase 6: Crown Keystone Span (Tier 4) Closing the Vault"]
    S6 --> S7["Phase 7: Ramp Deconstruction (Scaffolding Recycled to Depot)"]
    S7 --> S8["Verification: Static Equilibrium + Rover Drive-Through Shelter Test"]
```

### 4.2 Why This Exact Cross-Section Is So Pedagogically Powerful

- **~64 Permanent Vault Bricks + ~16 Temporary Ramp Bricks (`~80` total placements):** With `4–8` rovers, a full build completes in **45–75 seconds of real-time 3D viewing** — slow enough that you can follow Rover #2 climbing the west ramp, stopping to check its local 3×3×3 sensors, laying Counterweight `B2`, and descending while Rover #5 immediately detects `B2` in place and advances to lay Corbel `C2`!
- **Real Physics Payoff in Rapier3D:**
  - If you switch the UI toggle from **`Stigmergic Rules (Safe)`** to **`Ablation: Naive Greedy`**, a rover attempts to place `C2` or `C3` *before* its counterweight `B2`/`B3` is in place — and in real Rapier3D physics, the cantilevered brick **literally tilts, slides off the ledge, and tumbles into the shelter bay!**
  - You don't have to trust a text badge saying *"failed"*; **gravity itself demonstrates why qualitative stigmergic preconditions exist!**
- **Clear Objective Verification Metrics:**
  1. **Structural Integrity (Rapier3D Equilibrium):** Zero collapsed/dropped bricks; maximum brick tilt angle $< 3^\circ$ under lunar gravity ($1.62\text{ m/s}^2$) and Earth gravity ($9.81\text{ m/s}^2$ tabletop mode!).
  2. **Shelter Clearance Test (Functional Proof):** Upon completion and ramp removal, an autonomous rover drives cleanly through the hollow interior tunnel from south portal to north portal without collision.
  3. **Makespan & Efficiency:** Total wall-clock ticks to vault closure, bricks placed per rover-minute, temporary ramp brick recycling rate (100%), and deadlock/yield event counts.
  4. **Resilience Perturbation Test:** Clicking **"Knock Out Brick"** or **"Disable Rover"** mid-build triggers automatic local repair/re-routing without global replanning!

### 4.3 Secondary Built-In Presets (Same Engine, Zero Extra Code)
By parametrizing the compiled target graph cleanly, the exact same simulator can also run:
1. **`TERMES Pyramid` (30 bricks):** Classic solid 3-tier benchmark (Werfel et al., 2014) for comparing directly with published literature.
2. **`Corbelled Lunar Vault` (64 permanent + 16 ramp bricks — Default Hero Demo):** Our signature self-supporting lunar regolith shelter with counterweight physics and ramp dismantling.
3. **`Dual-Vault Outpost` (130 bricks — Stretch Preset):** Two connected vaults sharing a vestibule, proving direct scalability back toward the full lunar base!

---

## 5. Verified References

1. Foster + Partners & European Space Agency (2013). *Building a lunar base with 3D printing* (catenary cellular regolith dome/vault). URL: [ESA Article](https://www.esa.int/articles/building-a-lunar-base-with-3d-printing).
2. Werfel, J., Petersen, K., & Nagpal, R. (2014). Designing collective behavior in a termite-inspired robot construction team. *Science*, 343(6172), 754–758. DOI: [10.1126/science.1245842](https://pubmed.ncbi.nlm.nih.gov/24531967/).
3. Ardiny, H., Witwicki, S., & Mondada, F. (2016). Autonomous construction of separated artifacts by mobile robots using SLAM and stigmergy. *International Journal of Advanced Robotic Systems*. URL: [Semantic Scholar](https://www.semanticscholar.org/paper/Autonomous-Construction-of-Separated-Artifacts-by-Ardiny-Witwicki/665d45bb0340d1376b4e2454909d312b6ff024ea).
4. ASCE Earth and Space Conference (2024). *Topological Interlocking Bricks for Habitat Construction in Lunar Gravity*. DOI: [10.1061/9780784485736.076](https://ascelibrary.org/doi/10.1061/9780784485736.076).
5. Rameš, V., & Surynek, P. (2024). Reaching new heights in multi-agent collective construction (temporary ramp assembly & disassembly). *arXiv:2408.13615*. URL: [arXiv HTML](https://arxiv.org/html/2408.13615).
6. *A Pyramidal ISRU Lunar Habitat Design Based on Topological Interlocking* (2026). *arXiv:2610.01770*. URL: [arXiv HTML](https://arxiv.org/html/2610.01770v1).
7. European Space Agency OSIP. *STACK — Sintered, Topologically Interlocked, Rover-Assembled Lunar Infrastructure*. URL: [ESA Ideas](https://ideas.esa.int/core/servlet/hype/IMT?userAction=Browse&discussionFieldId=aea59575cc39975cd90620d839225c12&templateName=&sidebarPanelId=8bad1096957c5ae08a2e6eb05e911ffb&documentId=4bb517046fd361b55318cd8da92515ee&activityStreamContext=MmM5MjQ1NWExOGE5ZGYwOTAzY2ZiYjlkNmNhYWI4MjUjZDZkNjFhZTNhM2ZlZDBmOTJmZjBkN2UyNjEzOGRlODUjTEFURVNUX0FDVElWSVRJRVMjNmM3MjlhNDgxMGVjNjQwYjNmZTQyM2ExOGJmMzY2ZmM%3D).
