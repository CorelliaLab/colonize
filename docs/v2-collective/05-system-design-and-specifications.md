# Monograph 05: Colonize v2 System Design, Formal Specifications & 2026 Simulation Engine Architecture

> **Series II · Volume 05** · **Domain:** Full-Stack Systems Engineering, Fleet Specifications, SiteOS Software Architecture, 5 Dynamic-Range Benchmarks & Verified 2026 Web 3D Engine Stack
>
> **Core Question:** How do we translate Monographs 01–04 into concrete robot hardware specifications, SiteOS data contracts, DFAA interface tolerances, five verifiable multi-scale benchmark builds, and a high-fidelity GitHub Pages 3D simulation engine?

---

## 1. System Architecture Overview

**Colonize v2** replaces Version 1's bio-inspired homogeneous swarm with an **Industrialized Heterogeneous Construction Collective** orchestrated by a deterministic **Site Operating System (`SiteOS`)**.

```mermaid
flowchart TB
    subgraph PLAN["Planning & Digital Twin Layer"]
        BIM["Build Specification<br/>(Geometry + Tolerance + Material BOM)"]
        COMP["Work-Package Compiler<br/>(Precedence DAG + Least-Flexible-First)"]
        BIM --> COMP
    end

    subgraph SITEOS["SiteOS Deterministic Core (Edge Server / Local Site Net)"]
        DISP["Task Dispatcher &<br/>Constraint Checker (LPS)"]
        YMS["Yard & Kitting Manager<br/>(Laydown Zones + JIS Kits)"]
        ZONES["Spatial Zone Lock Table<br/>(Anti-Collision & Anti-Trade-Stacking)"]
        METRO["Live As-Built Metrology<br/>Coordinate Server"]
        QA["Automated QA Gate &<br/>Exception Escalation Engine"]
        COMP --> DISP
        YMS <--> DISP
        ZONES <--> DISP
        METRO <--> DISP
        DISP <--> QA
    end

    subgraph FLEET["Heterogeneous Robot Collective (5 Chassis + Quick-Change EOAT)"]
        R1["ATLAS-CRANE<br/>Heavy Rigging & Marriage"]
        R2["TERRA-CIV<br/>Earthwork & Concrete"]
        R3["FRAME-MAC<br/>Macro Framing & Holding"]
        R4["DEX-MEP<br/>Bimanual Fine MEP & Millwork"]
        R5["SURVEY-KIT<br/>LiDAR Metrology, QA & JIS Shuttle"]
    end

    SITEOS <--> FLEET
```

---

## 2. Heterogeneous Collective Fleet Specification ("The Crew")

Rather than inventing 15 single-task robots or chasing an impossible universal humanoid, Colonize v2 consolidates all construction, factory, and logistics capabilities into **5 standardized mobile archetypes** coupled with an **ISO 9409-1 quick-change EOAT tool rack**:

| Unit Callsign | Chassis Archetype | Payload & Reach | Positioning Accuracy | Swappable EOAT / Attachments | Primary Construction Trades Owned |
|---|---|---|---|---|---|
| **`ATLAS-CRANE`** | Heavy Telehandler / Slewing Gantry Carrier w/ Hydraulic Outriggers | `3,000 kg` max · `10.0 m` boom reach | `±5 mm` (laser-guided hook/spreader) | ISO Twist-Lock Spreader, Vacuum Lifting Frame, Heavy Rigging Hook, Pallet Forks | Crane Operator, Rigger, Heavy Marriage Station, Material Unloading |
| **`TERRA-CIV`** | Tracked Civil & Messy-Media Platform | `1,200 kg` bucket / `1.5 m³` chute · `4.5 m` arm | `±12 mm` (laser-grade bucket & screed) | Trenching Bucket, Vibratory Concrete Chute, Laser-Guided Vibratory Screed Bar, Plate Compactor | Excavator, Earthwork, Concrete Finisher, Gravel Bedding |
| **`FRAME-MAC`** | Outrigger-Stabilized Macro Manipulator (`6-DOF` Heavy Arm) | `85 kg` payload · `3.4 m` arm reach | `±1.5 mm` (outriggers locked + beacon fix) | Pneumatic Timber/Steel Clamp, Structural Screw/Nail Gun, Masonry Hammer Drill, Conduit Bender | Rough Carpenter, Steel Framer, Active Workholder ("Second Carpenter"), Masonry Anchor Tech |
| **`DEX-MEP`** | Compact Agile Dual-Arm (`2 × 6-DOF`) Precision Platform | `2 × 12 kg` payload · `1.35 m` dual reach | `±0.25 mm` repeatability + `6-axis` wrist F/T | Tactile Parallel Fingers, Servo Torque Driver, PEX Crimp/Push Jaw, PVC Coupler, Wire Capstan + Wago Actuator, Shim Inserter | Plumber, Electrician, Finish Carpenter / Door & Window Installer, Cabinet Assembler |
| **`SURVEY-KIT`** | Fast Omnidirectional Metrology, QA & JIS Kitting AMR | `250 kg` flatbed tray · `360°` LiDAR mast | `±0.8 mm` 3D optical/LiDAR registration | Robotic Total-Station Prism, Floor Layout Projector (Dusty-style), Hydrostatic Pressure & Electrical Continuity Probe, JIS Kit Rack | Surveyor, Layout Tech, Site Logistics / Material Handler, QA/QC Inspector |

---

## 3. Balanced DFAA Material & Interface Specification

Honoring the lessons of Relativity Space (hybrid fabrication) and Boeing FAUB (don't automate hostile legacy fasteners), Colonize v2 specifies a **pragmatic balance**:

1. **Commodity Bulk Stock Retained:** Standard poured Portland concrete (`30 MPa`), dimensional `2×4` framing lumber (`38 × 89 mm`) / galvanized steel studs, Schedule-40 PVC (`Ø50–100 mm`) DWV pipe, `1/2"` color-coded PEX supply tubing, `3/4"` galvanized EMT conduit, precast concrete tanks, porcelain fixtures, and flat-pack laminated wood panels.
2. **Targeted Robot-Friendly DFAA Interfaces:**
   - **Mechanical Lifting & Datum:** Every heavy module (`> 100 kg`: generator skid, septic tank, prefab wet-wall) incorporates standardized **ISO-style corner pick points** and **NAAMS chamfered locating pins (`20°` lead-in)** for passive self-centering during marriage.
   - **Electrical Termination:** Replaced manual wire-nut twisting inside cramped boxes with **Wago 221 lever-actuated splice blocks** and keyed quick-disconnect bulkhead plugs on prefabricated modules; standard `12 AWG` THHN conductors pulled through EMT with low-friction pull heads.
   - **Plumbing Joints:** Standardized push-fit / crimp **PEX manifold ports** and beveled chamfered **gasketed/solvent PVC hubs** verifiable via inline pressure drop tests.
   - **Visual & Spatial Fiducials:** Every kitting pallet, prefab module, and structural datum carries an **AprilTag 36h11** fiducial plate enabling sub-millimeter local eye-in-hand registration without fragile global dead reckoning.

---

## 4. `SiteOS` Software & Data Contract Specification

Every build in Colonize v2 executes deterministically from a declarative `BuildBlueprint` compiled into an explicit Directed Acyclic Graph (DAG):

```ts
export interface WorkOrder {
  id: string;
  phase: 'METROLOGY' | 'CIVIL' | 'FRAMING' | 'PREFAB' | 'PLUMBING' | 'ELECTRICAL' | 'MILLWORK' | 'MARRIAGE' | 'QA_GATE';
  label: string;
  requires: string[];                 // Hard physical precedence edges (DAG)
  primaryRole: RobotRole;             // e.g., 'FRAME_MAC' | 'DEX_MEP' | 'ATLAS_CRANE' | 'TERRA_CIV' | 'SURVEY_KIT'
  helperRole?: RobotRole;             // Active workholding partner (e.g., FRAME_MAC holds while DEX_MEP shims/fastens)
  eoatTool: EoatToolId;               // Quick-change tool required before execution
  zoneId: string;                     // Exclusive spatial lock preventing trade stacking
  targetIds: string[];                // Physical assemblies / pipes / wires / terrain regions acted upon
  physicsMode: 'RIGID' | 'CONCRETE_POUR' | 'EARTHWORK' | 'CABLE_PULL' | 'HYDRAULIC_TEST' | 'ELECTRICAL_TEST' | 'SWING_TEST';
  toleranceSpec: string;              // Human-readable engineering spec (e.g. "IPC >= 2.08% slope")
  durationSec: number;                // Nominal execution duration at 1x real-time
}
```

### Mandatory Verification & Failure-Injection Invariants
Unlike visual-only animations, `SiteOS` runs **live functional verification gates** at the end of every phase and supports **interactive engineering fault / ablation testing**:
- **Concrete Pour & Screed Gate:** Tracks wet slump heightfield distribution + screed rail passes → certifies **ACI 117 Flatness (`±3 mm`)** before stripping forms or unlocking framing.
- **Plumbing DWV Gravity Gate:** Computes actual pipe centerline slope $\Delta z / \Delta s$ along every run and simulates gravity tracer particles → **PASS** iff slope $\ge 1.5\%$ everywhere with zero leaks; injecting a **Grade Fault (`0.0%` flat belly)** visibly triggers tracer pooling & clogs!
- **Electrical Continuity & GFCI Gate:** Traces graph continuity from generator / supply source → breaker panel → conduit → boxes → loads → energizes real Three.js spotlights/status LEDs and logs live voltage/load telemetry.
- **Millwork Plumb & Articulation Gate:** Evaluates jamb squareness and cycles the pre-hung door (`0° → 85° → 0°`) and cabinet hinges/drawers → injecting an **Unshimmed Door Fault** visibly binds the door at `18°` and triggers an automated shimming rework cycle!

---

## 5. The Five Dynamic-Range Benchmark Scenarios

To prove genuine engineering range — not one oversized repetitive showcase — Colonize v2 implements **5 distinct benchmark builds** spanning four orders of magnitude in payload, single-trade vs. peak multi-trade complexity, clean bench assembly vs. messy continuum physics, and factory vs. field execution:

| Benchmark | Dynamic Range Axis Proven | Scale & Payload | Physics Regime | Collective Roles Active | Live Functional Verification |
|---|---|---|---|---|---|
| **1. Flat-Pack Vanity & Cabinet** | Micro-dexterity, single-discipline precision, flat-pack logistics | `0.01–18 kg` · `±0.5 mm` | Clean rigid panels, dowels, cam-locks, articulated hinges | `DEX-MEP` (bimanual) + `SURVEY-KIT` (JIS pallet & QA) | Squareness check, articulated drawer slide & door hinge swing cycle |
| **2. Isolated Free-Standing Bathroom (Exposed Skeletal Studs)** | **Peak multi-trade density + messy wet concrete**; raw transparent visibility (no opaque drywall hiding guts!) | `0.5–800 kg` · `±1.5–6 mm` | **Wet concrete pour & vibratory screeding** + skeletal wood framing + sloped DWV + PEX + GFCI wiring + door/window shimming | All 5 archetypes (`TERRA-CIV`, `FRAME-MAC`, `DEX-MEP`, `ATLAS-CRANE`, `SURVEY-KIT`) | Slab ACI flatness, DWV animated water flow, GFCI live light/fan energization, door swing & latch test |
| **3. Prefabricated Wet-Wall & Mechanical Core** | **Factory-to-Field Marriage** (Automotive + Shipbuilding + Aerospace fusion) | `1–950 kg` · `±1 mm` jig → `±3 mm` field dock | Clean factory jig assembly + bench pressure/continuity QA → crane lift & ISO twist-lock field docking | `DEX-MEP` + `FRAME-MAC` (clean bay) → `ATLAS-CRANE` + `SURVEY-KIT` (marriage) | Bench hydro/electrical pass *before* lift → post-marriage live utility umbilical activation |
| **4. Remote Power Drop (Generator + Conduit to Existing Shell)** | **Heavy rigging + as-built scan retrofit + fine electrical** | `0.05–2,400 kg` · `±2 mm` anchor fit | Heavy crane pad rigging + LiDAR scan of weathered concrete shell + masonry anchoring + EMT bends + live wire pulling | `SURVEY-KIT` (scan) + `ATLAS-CRANE` (generator) + `FRAME-MAC` (conduit/anchors) + `DEX-MEP` (wire pull/lugs) | As-built alignment delta, mechanical anchor lock, animated wire pull, live breaker throw lighting concrete shell |
| **5. Off-Grid Sewage & Water Utility System** | **Messy granular earthwork + unforgiving gravity hydraulics** | `2–2,800 kg` · strict `2.08%` slope | **Deformable terrain pit/trench excavation + spoil piles** + gravel bedding + underground tank rigging + gravity fluid flow | `TERRA-CIV` (excavate/bed) + `ATLAS-CRANE` (septic tank) + `DEX-MEP` (sloped PVC/valves/pump) + `SURVEY-KIT` (laser grade) | Laser-grade `2.08%` verification + live animated effluent flow from shell drain → tank → pump discharge (with Grade-Fault clog ablation!) |

---

## 6. 2026 Web 3D Simulation Engine Trade Study (Live GitHub Audit)

To deliver genuinely sharp, game-engine-grade 3D visuals directly on static **GitHub Pages** without sacrificing deterministic simulation speed or universal browser compatibility, we audited the leading open-source JavaScript/TypeScript 3D graphics, physics, and robotics libraries live on GitHub (December 2026):

| Candidate Repository | GitHub Stars (Dec 2026) | Last Active | License | Evaluation for Colonize v2 (GitHub Pages) | Decision |
|---|---|---|---|---|---|
| [`mrdoob/three.js`](https://github.com/mrdoob/three.js) (`r187`) | `121,698 ★` | Dec 19, 2026 | MIT | Gold-standard modular renderer; ships built-in `CSM` (Cascaded Shadow Maps), `Sky`, `RoomEnvironment`, `RoundedBoxGeometry`, `InstancedMesh`, and WebGL2 universal fallback. | **ADOPT (Core Renderer)** |
| [`pmndrs/postprocessing`](https://github.com/pmndrs/postprocessing) (`v6.39.6`) | `3,115 ★` | Dec 18, 2026 | Zlib | Merges multiple screen-space effects (`BloomEffect`, `ToneMappingEffect` ACES Filmic, `SMAAEffect`, `VignetteEffect`) into minimal full-screen passes with zero redundant render-target blits. | **ADOPT (Post-FX Pipeline)** |
| [`N8python/n8ao`](https://github.com/N8python/n8ao) (`v2.1.2`) | `533 ★` | Dec 17, 2026 | CC0-1.0 | Best-in-class temporally stable half-resolution SSAO pass for Three.js; adds crisp contact shadows inside stud corners, formwork crevices, pipe joints, and robot arm linkages. | **ADOPT (Contact AO)** |
| [`dimforge/rapier`](https://github.com/dimforge/rapier) (`@dimforge/rapier3d-compat`) | `6,398 ★` | Nov 01, 2026 | Apache-2.0 | Deterministic Rust/WASM rigid-body engine already proven in v1.1; handles real gravity stability checks, dynamic payloads, and collision verification. | **ADOPT (Rigid-Body Physics)** |
| [`playcanvas/engine`](https://github.com/playcanvas/engine) | `17,536 ★` | Dec 18, 2026 | MIT | Exceptional WebGPU/WebGL2 game engine, but heavier migration cost from existing Three.js + Rapier3D codebase and less modular procedural CAD/BIM geometry ecosystem. | *Benchmark reference* |
| [`BabylonJS/Babylon.js`](https://github.com/BabylonJS/Babylon.js) | `26,712 ★` | Dec 19, 2026 | Apache-2.0 | Feature-complete enterprise engine with WebGPU support, but significantly larger bundle footprint (`> 3 MB` gzipped) for static Pages delivery. | *Benchmark reference* |
| [`gkjohnson/three-mesh-bvh`](https://github.com/gkjohnson/three-mesh-bvh) & [`three-bvh-csg`](https://github.com/gkjohnson/three-bvh-csg) | `3,665 ★` / `973 ★` | Dec 16, 2026 | MIT | Industry-standard BVH spatial acceleration & boolean CSG for Three.js; ideal for future complex IFC/BIM mesh slicing. | *Phase 3 expansion* |
| [`ThatOpen/engine_components`](https://github.com/ThatOpen/engine_components) | `785 ★` | Dec 18, 2026 | MIT | Open-source IFC/BIM loader & spatial viewer built on Three.js; direct future import bridge for real architectural `.ifc` files. | *Phase 3 BIM import* |
| [`jrouwe/JoltPhysics.js`](https://github.com/jrouwe/JoltPhysics.js) | `610 ★` | Nov 21, 2026 | MIT | Fast Emscripten WASM port of Jolt; strong alternative to Rapier, though Rapier's TypeScript ergonomics and existing repo integration win here. | *Alternative physics* |

### Selected Visual & Physics Rendering Stack
1. **Lighting & Atmosphere:** Physically based Preetham **`Sky`** dome + `PMREMGenerator` environment lighting (`RoomEnvironment` / outdoor sky IBL) + **`CSM` (3-cascade Cascaded Shadow Maps, `2048²` per cascade)** so both `3 mm` dowel pins and `18 m` crane booms cast razor-sharp grounded shadows.
2. **Post-Processing:** `pmndrs/postprocessing` `EffectComposer` running **`N8AOPostPass`** (crisp crevice occlusion inside open stud framing & mechanical cores) + selective **`BloomEffect`** (laser-tracker beams, welding sparks, energized GFCI indicators, work lamps) + **`ToneMappingEffect (ACES_FILMIC)`** + **`SMAAEffect`**, with an automatic graceful fallback to raw WebGL2 if a device lacks MSAA float targets.
3. **High-Detail Procedural PBR Assets:** Beveled `RoundedBoxGeometry` lumber/steel/robot chassis, high-resolution procedural Canvas PBR maps (kiln-dried Douglas fir grain + knots, wet/cured concrete aggregate + trowel marks, brushed anodized robot aluminum, galvanized steel, diamond-plate treads, safety chevron decals, AprilTag fiducials, red/blue PEX, white PVC, copper stub-outs, glossy porcelain).
4. **Articulated Robotics & Messy Media:** Real analytical **2-link + shoulder-yaw + wrist inverse kinematics (IK)** driving every robot arm (`FRAME-MAC`, dual-arm `DEX-MEP`, `TERRA-CIV` excavator boom, `ATLAS-CRANE` slewing telescoping jib + trolley hoist) so viewers watch grippers physically pick parts from the Laydown Yard / JIS cart and carry them into place; live **deformable terrain heightfield + particle spoil piles** (Build 5); **viscous concrete pour blobs + dynamic rising/screeded slab mesh** (Build 2); **animated spline wire-pulling & gravity hydraulic flow particles** (Builds 2, 4, 5).

---

## 7. Verification Plan & Acceptance Criteria

Before deployment to GitHub Pages, the complete system must pass:
1. **Headless TypeScript Simulation & Invariant Test Suite (`vitest`):**
   - All 6 archived Version 1.1 Rapier3D ablation tests continue passing (`tests/v2_ablations.test.ts`).
   - New Version 2 Collective test suite (`tests/collective_builds.test.ts`) verifying all **5 dynamic-range builds** run from `0% → 100%` completion with zero DAG deadlocks, zero spatial zone collisions, strictly positive wrench-time utilization, and passing functional QA gates — plus verifying fault-injection ablations (Grade Fault triggers hydraulic clog; Door Shim Fault triggers binding + rework!).
2. **Production Multi-Page Build (`npm run build`):** Zero TypeScript errors; compiles `index.html` (v2 Collective), `monographs.html` (Series II + Series I reader), `v1/vault.html` (v1.1 archive), and `v1/voxel.html` (v1.0 archive).
3. **Live Headless Browser Visual Verification:** Inspecting all 5 builds and the dual-series monograph reader in the real browser subagent to confirm zero console errors, crisp lighting/AO/framing visibility, articulated robots actively building, and clean HUD ergonomics.
