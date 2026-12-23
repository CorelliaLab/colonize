# Colonize v2 Research Monograph Series — Industrialized Robotic Construction Collective

> **Repository:** [CorelliaLab/colonize](https://github.com/CorelliaLab/colonize) · **Version 2 (Series II)** · **Compiled:** December 19, 2026
>
> **Mission:** Abandon over-mathematized bio-inspired brick-stacking swarms in favor of a **realistic, heterogeneous robotic construction collective** orchestrated by a deterministic **Site Operating System (`SiteOS`)** — synthesized directly from real-world construction sites, automotive/port/shipyard logistics, and NewSpace aerospace engineering — and proven across **5 dynamic-range benchmark builds**.

---

## Version 1 → Version 2: Why We Rebooted

Version 1 (now cleanly preserved in the **Version 1 Archive** — both [Series I Monographs Vol. 00–11](#v1/00-index) and the live [v1.1 Corbelled Vault](./v1/vault.html) & [v1.0 Voxel Base](./v1/voxel.html) simulators) proved out termite stigmergy, Bonabeau thresholds, corbelled counterweight theorems, and ZVD crane anti-sway.

Yet building real habitats — on a remote terrestrial lot or on the Moon and Mars — is **not a homogeneous brick-stacking problem**. Real buildings are dominated by **multi-trade MEP integration, messy continuum/granular physics (concrete, soil, hydraulics), millimeter tolerances on doors/windows/fixtures, active workholding, material kitting, and inspection gates**. Coordination on a local 50 m job site was effectively solved conceptually decades ago by **industrial dispatch systems (and StarCraft SCV tech trees!)**: explicit dependency DAGs, resource kitting, zone locking, and specialized heterogeneous units.

```mermaid
flowchart LR
    V1["Version 1 Archive (Series I)<br/>Bio-Inspired Stigmergic Swarm<br/>(64 Uniform Bricks, Pheromone Thresholds)"] -->|"Too much math for a pillow fort"| PIVOT["Cross-Domain Industrial Research<br/>(Construction + Ports/Auto + NewSpace)"]
    PIVOT --> V2["Version 2 (Series II — Active)<br/>Heterogeneous Collective + SiteOS<br/>(5 Chassis + EOAT + 5 Dynamic-Range Builds)"]
```

---

## Series II Reading Map

| # | Monograph | Core Domain & Question Answered | Key Engineering Outputs |
|---|---|---|---|
| **01** | [Real-World Construction: Trades, Techniques & Challenges](01-construction-industry-and-job-sites.md) | How does an actual job site coordinate 12+ trades, messy concrete, tolerances, and inspections? | Complete 4-tier job-site taxonomy, **Least-Flexible-First** MEP sequencing, Two-Pass Rough-In/Trim-Out, ACI 117 / IPC / NEC tolerance budgets, Last Planner System, wrench-time analysis (`25–35%` vs. `60%`), and 2025–2026 field robotics (Dusty, Hilti Jaibot, Canvas, Built). |
| **02** | [Heavy Manufacturing, Ports, Shipyards & Logistics](02-manufacturing-ports-and-logistics.md) | How do car factories, steel mills, sea/rail ports, and shipyards achieve millimeter precision and massive throughput? | Body-in-White NAAMS 3-2-1 datum pins, ISO 9409-1 **EOAT quick-changers**, JIS shadow-board kitting, the **Marriage Station**, ISO 1161 container twist-locks, Rotterdam Maasvlakte II automated terminal (ARMGs + Lift-AGVs), and **Shipbuilding On-Unit / On-Block pre-outfitting**. |
| **03** | [Aerospace & NewSpace Manufacturing and Construction](03-aerospace-and-newspace-construction.md) | How do SpaceX, Relativity Space, Rocket Lab, and aviation lines build complex, pressurized, zero-defect structures? | SpaceX Starbase Gigabay (`380 ft`, `420 t` bridge crane) & Raptor test-before-integrate modularity; Relativity Terran R's **hybrid realism** (additive engines + rolled aluminum barrels); Rocket Lab AFP; 3D laser trackers (`±50 µm`); and the **Boeing 777X FAUB over-automation postmortem**. |
| **04** | [Cross-Domain Alignment & Automated Collective Architecture](04-cross-domain-alignment-and-collective-architecture.md) | Where do all three domains align, where do the analogies break down, and how do we fuse them? | Master Cross-Domain Alignment Matrix, analysis of the **4 Critical Gaps** (mobile base on uneven ground, messy media, as-built retrofits, 4-order-of-magnitude payload span), why deterministic `SiteOS` beats bio-swarms, and the **Six Pipeline Laws** of Colonize v2. |
| **05** | [System Design, Formal Specifications & 2026 Engine Stack](05-system-design-and-specifications.md) | What are the exact robot specs, software contracts, benchmark builds, and 3D simulation architecture? | 5-archetype heterogeneous fleet spec (`ATLAS-CRANE`, `TERRA-CIV`, `FRAME-MAC`, `DEX-MEP`, `SURVEY-KIT`), balanced DFAA interface spec, `SiteOS` TypeScript DAG contracts, **5 Dynamic-Range Benchmark Builds**, and a live-audited 2026 Web 3D engine trade study (`Three.js r187` + `N8AO` + `postprocessing` + `CSM` + `Rapier3D`). |
| **06** | [Bimanual 7-DOF Flat-Pack Cabinet Demo — Findings & Scaling Limits](06-bimanual-flatpack-cabinet-demo.md) | When we implement a physics-exact, zero-clipping bimanual cell under gravity, what invariants make autonomy work — and what breaks at room scale? | Analytical 7-DOF SRS IK (`< 0.05 mm`) + 21-angle swivel optimizer, flush CNC DFAA `POCKET_RIB` grasps (`11/11`, `0` air-pinches), waist toolbelt + `190 mm` bay `90°` corner-driver clearance gate, strict `60 Hz` Rapier3D determinism, multi-view seam & torque-angle fault recovery, `6`-regime live disturbance recovery (`T0–T6`), and the scaling bridge into [Series III](#v3/00-index). |

---

## Core Glossary (Version 2)

- **Collective (vs. Swarm):** A purposefully heterogeneous fleet of specialized machines (`5` chassis archetypes + swappable EOAT) coordinated via deterministic local networking and shared state rather than homogeneous local emergence.
- **SiteOS:** Deterministic site-level operating system combining a BIM-to-DAG work-package compiler, Last Planner constraint gating, Yard Management System (YMS), exclusive spatial zone locking, live as-built metrology registration, and automated QA hold points.
- **EOAT (End-of-Arm Tooling) Quick-Changer:** Standardized mechanical/pneumatic/electrical wrist coupler (ISO 9409-1) allowing a single robot chassis to swap trades (clamp → nailer → masonry drill → PEX crimper → torque driver) in seconds.
- **DFAA (Design for Automated Assembly):** Pragmatic engineering of interfaces (lead-in chamfers, Wago lever terminals, push-fit manifolds, ISO lift lugs, AprilTag fiducials) so robots handle commodity construction stock without brittle human-ergonomic improvisation.
- **Least-Flexible-First Rule:** Fundamental MEP rough-in ordering: Gravity DWV Plumbing → Rigid HVAC Ducts → Pressurized Supply Pipe → Rigid Conduit → Flexible Wiring.
- **Factory-to-Field Marriage:** Building and functionally testing high-trade-density modules (e.g., a Prefab Wet-Wall or flat-pack cabinet) in a clean jigged bay, then craning and docking them into field foundations via standardized mechanical and utility quick-connects.
- **Wrench Time:** Percentage of operational shift spent on direct value-adding assembly (typically `25–35%` on disorganized sites vs. `55–75%+` under JIS kitting and YMS orchestration).
