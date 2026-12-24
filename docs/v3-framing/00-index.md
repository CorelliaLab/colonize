# Colonize Series III Monograph Series — Cooperative Coarse-Fine Robotic Wall Framing & Room Assembly

> **Repository:** [CorelliaLab/colonize](https://github.com/CorelliaLab/colonize) · **Version 3 (Series III)** · **Compiled:** December 23, 2026
>
> **Mission:** Scale the physics-exact, zero-clipping bimanual manipulation breakthroughs of the **Flat-Pack Cabinet Cell** ([Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)) up by an order of magnitude in span and `30–50×` in per-piece payload — uniting **one Coarse heavy manipulator** and **one Fine bimanual 7-DOF manipulator** to collaboratively assemble, tilt-up, slab-anchor, tie together, and structurally proof-test a **4-wall freestanding room frame (with window & door openings) on a concrete slab**.

---

## Series II → Series III: Bridging Benchtop Precision to Full-Scale Structure

Series II ([Vol. 01–05](../v2-collective/00-index.md)) proved the architectural case for a heterogeneous construction collective, and [Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md) validated real `-9.81 m/s²` Rapier3D physics, exact analytical 7-DOF SRS kinematics, flush DFAA grasp features, geometric tool-access gating, strict `60 Hz` solver determinism, and live closed-loop disturbance recovery on a `10.6 kg` benchtop cabinet.

Moving from a **`560 mm` cabinet** to a **`3.66 m × 3.05 m × 2.44 m` (`12 ft × 10 ft × 8 ft`) freestanding room frame** introduces five genuinely new physical and coordination challenges that cannot be solved by simply scaling up one robot arm:
1. **The `30–50×` Mass & Inertia Jump:** Finished `2×4` wall assemblies weigh **`64–89 kg`** each (`~315 kg` total room frame) with `> 100×` greater tipping moment during a `90°` lift-and-set onto a concrete slab.
2. **Real Slab Packing & Erection Geometry:** Building `2.44 m`-tall walls flat on a `3.66 × 3.05 m` slab creates spatial collisions once the first walls stand — requiring real framing sequencing (adjacent flat assembly apron / LIFO stacking, through-wall vs. butt-wall geometry, and the continuous bottom-plate door trick).
3. **Concrete-to-Wood Interface & Open-Frame Racking Physics:** Anchoring wood sill plates to cured concrete slabs (`IRC R403.1.6`) and stiffening an *unsheathed* raw stud frame (`IRC R602.10.4 Method LIB` diagonal bracing, 3-stud California corners, and overlapping double top plates per `IRC R602.3.2`) so it genuinely resists lateral disturbance proof loads.
4. **Minute Crew Collaboration Primitives:** Real human framing crews solve hold-and-fasten, shared lifting, force-transfer handoffs, and plumb-and-line micro-alignment via subtle tactile/haptic and verbal protocols that translate directly into **Coarse-Fine cooperative impedance control**.
5. **Dual-Robot Zero-Clipping & Structural Proof-Testing:** Continuous 3D collision avoidance across two distinct mobile robots operating in the same workspace, culminating in an autonomous **Coarse-robot lateral push-pull disturbance test** certifying real structural solidity.

```mermaid
flowchart LR
    S1["Series I (v1 Archive)<br/>Bio-Swarm & Tilt-Up/Crane Physics<br/>(Vol. 00–11)"] -->|"Pivoted to industrial reality"| S2["Series II (v2 Collective)<br/>SiteOS + 5 Benchmarks +<br/>Bimanual 7-DOF Flat-Pack Cell (Vol. 01–06)"]
    S2 -->|"Scale up 50× payload &<br/>split Coarse + Fine crew"| S3["Series III (v3 Framing)<br/>2-Robot Coarse + Fine<br/>Freestanding Room Frame (Vol. 01–05)"]
    S3 -->|"Add HV hazard, 3-station yard &<br/>dedicated sparky specialist"| S4["Series IV (v4 Substation — Active)<br/>3-Robot HV Substation Transformer<br/>& Microgrid Energization (Vol. 01–05)"]
```

---

## Series III Reading Map

| # | Monograph | Core Domain & Question Answered | Key Engineering Outputs |
|---|---|---|---|
| **01** | [Wall Framing Anatomy, Ground Assembly & Tilt-Up Erection](01-wall-framing-anatomy-and-slab-erection.md) | How do real framing crews lay out, assemble flat on concrete slabs, and lift walls (including window & door frames) into vertical position? | Wood `2×4` vs. LGS steel trade-off, complete solid/window/door wall anatomy (headers, kings, jacks, sills, cripples), **continuous bottom-plate door trick**, **small-slab spatial packing trap** (LIFO stacking vs. flat assembly apron), through-wall vs. butt-wall order, and tilt-up kick-out physics $\mu_{\text{req}}(\theta)$. |
| **02** | [Fastening, Concrete Anchoring, Wall Tie-In & Framing QA](02-fastening-anchoring-and-structural-qa.md) | How are framed walls bolted to concrete slabs, tied together at corners and top plates, braced open without sheathing, and verified as structurally solid? | **2024 IRC Table R602.3(1)** vs. **IAPMO UES ER-192 `SDWS` structural screws**, **IRC R403.1.6** anchor bolt trade-off (cast-in J-bolts vs. post-installed `Titen HD` vs. DFAA flush deck inserts), **3-stud California corners** + **2024 IRC R602.3.2** overlapping double top plates, UFGS/NAHB/ASTM C840 tolerances, stringline "plumb & line", **IRC R602.10.4 Method LIB** open bracing, and lateral proof-load sizing. |
| **03** | [Framing Crew Collaboration & Coarse-Fine Manipulation Mechanics](03-crew-collaboration-and-coarse-fine-mechanics.md) | What minute teamwork habits make human framing crews fast and accurate — and how do they translate into Coarse-Fine robotic control? | Ethnographic breakdown of Larry Haun crew choreography + ETH Zurich *Spatial Timber Assemblies*: gang-plating, tactile "thumb-across-the-joint" flush alignment, **4-Phase Zero-Drop Force-Transfer Handoff**, shared-object internal-force decoupling ($F = F_E + F_I$), the **"Persuader & Shooter" plumb-and-line micro-servo**, and dynamic fastener-cone / fall-zone exclusion. |
| **04** | [Proposed System Design & Implementation Plan: Dual-Robot Room Frame Demo](04-system-design-and-demo-plan.md) | How do we synthesize Series I–III into a concrete, verifiable 2-robot Rapier3D simulation building a 4-wall room frame with door & window? | Exact `3.66 × 3.05 × 2.44 m` 4-wall room BOM (`~370 kg` total), `ATLAS-FRAME` (Coarse heavy manipulator) + `DEX-FRAME` (Mobile-base bimanual 7-DOF Fine torso w/ vertical mast & expanded toolbelt), 8-phase cooperative state machine, compliant Rapier3D joint & proof-load physics model, 5 interactive ablation/recovery modes, `T0–T7` Vitest acceptance matrix, and open design review questions. |
| **05** | [Dual-Robot Room Frame Demo: Experimental Findings, Failure Modes & Scaling Limits](05-dual-robot-room-frame-demo-findings.md) | What did building and headlessly verifying the `framing.html` simulator actually teach us — and where does its architecture break when scaling to high-voltage electrical infrastructure? | Empirical `T0–T7` verification results (`75` members, `137` fasteners, `13` slab anchors, `287.6 kg` bare frame), COM-balanced spreader & doorway-egress lessons, hardware-GPU HDR sky/PMREM PostFX fix (`04b5b72`), FP32 narration pipeline (`5c28e0a`), candid accounting of capsule-vs-mesh limitations & hybrid racking physics, and the five scaling gaps motivating Series IV. |

---

## Core Glossary (Series III)

- **Through-Wall vs. Butt-Wall:** In rectangular box framing, two opposing walls (**through-walls**) span the full exterior slab length ($L_x$), while the perpendicular **butt-walls** are cut shorter by $2 \times t_{\text{wall}}$ ($178\text{ mm}$ for `2×4` framing) to nest tightly inside between them.
- **King Stud, Jack (Trimmer) Stud & Cripple Stud:** Framing triad defining a door or window rough opening (RO): full-height **king studs** flank the opening and carry lateral bending; **jack studs** sit immediately inside the kings to bear the **header** load directly down to the bottom plate; short **cripple studs** maintain `16"` (`406 mm`) on-center spacing above the header and below a window rough sill.
- **Continuous Bottom-Plate Door Trick:** Framing a doorway wall with an unbroken single bottom plate across the threshold during ground assembly and wall lifting (preserving in-plane rigidity and preventing twist), then removing the threshold segment *after* the wall is bolted to the slab on both sides.
- **3-Stud California Corner (`APA DT-AF-2`):** Two perpendicular corner studs forming an exterior `L` with one stud rotated flat (`90°`) to provide interior drywall/sheathing backing and an open insulatable cavity, tied continuously along the vertical corner seam.
- **Double Top Plate Lap (`2024 IRC R602.3.2`):** A second upper horizontal plate running across the top of all walls, cut back by one wall thickness on through-walls and extended over butt-walls so every `90°` corner forms an interlocking structural lap joint (with inline splices offset `≥ 24"` / `610 mm`).
- **Method LIB (Let-In Bracing, `2024 IRC R602.10.4`):** Diagonal `1×4` wood or galvanized steel T-brace/strap installed flush at `45°–60°` across stud bays, providing permanent in-plane racking stiffness while keeping the structural frame raw, open, and visually transparent.
- **Plumbing & Lining:** Two-step geometric truing of standing walls: setting corners vertical (`≤ 3.2 mm / 2.44 m`) with a plumb laser/level, then pulling a dry reference stringline across `19 mm` (`3/4"`) corner gauge blocks and nudging intermediate studs/plates until a third `19 mm` block kisses the string everywhere.
- **4-Phase Zero-Drop Force-Transfer Handoff:** Explicit cooperative control sequence (`ACTIVE_SUPPORT → COMPLIANT_ENGAGE → GRADUAL_TRANSFER_TEST → VERIFIED_RELEASE`) guaranteeing that a Coarse holding robot never releases a vertical wall until anchor bolts or kicker braces demonstrably carry gravitational and overturning loads without drift.
- **Lateral Proof-Load Disturbance Test:** Controlled horizontal force (`500–800 N`) applied by the Coarse robot to the completed room's top plate along orthogonal axes (`+X`, `+Z`) to verify elastic racking drift stays below serviceability limits (`< H/600 ≈ 4 mm`) with `< 0.5 mm` residual set and zero joint separation.
