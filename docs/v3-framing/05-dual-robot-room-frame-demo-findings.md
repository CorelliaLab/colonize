# Monograph 05: Dual-Robot Freestanding Room Frame Demo — Experimental Findings, Failure Modes & Scaling Limits

> **Series III · Volume 05** · **Domain:** Empirical Dual-Robot Construction Results, Cooperative Coarse-Fine Manipulation, Structural Racking Physics, Rendering Calibration & Transition to High-Voltage Infrastructure
>
> **Core Question:** After implementing and headlessly verifying the **Dual-Robot Freestanding Room Frame Demo** (`src/framing/`, live at `framing.html`) designed in [Vol. 04](04-system-design-and-demo-plan.md), what engineering invariants held up under real gravity and `600 N` lateral proof-loading, what genuine limitations surfaced in physics, geometry, and rendering, and which architectural bottlenecks force a major evolution when scaling to a **high-voltage electrical substation build** in Series IV?

---

## 1. Motivation: From Benchtop Joinery to Full-Scale Structural Framing

Series II ([Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)) proved that a stationary bimanual 7-DOF manipulator can assemble a `10.6 kg` flat-pack birch cabinet under `-9.81 m/s²` Rapier3D gravity with waist-docked quick-change tools and closed-loop fault recovery. Series III escalated that baseline across three simultaneous axes:

1. **Workspace & Mass Escalation (`27×` total mass, `46×` per-subassembly mass):** From `1.5–1.9 kg` laminated boards on a `2.32 m` table up to **`53.3–88.7 kg` framed walls (`287.6 kg` total bare structural frame)** erected across an **`11.6 m × 7.6 m` monolithic concrete workpad**.
2. **True Two-Robot Heterogeneity:** Splitting heavy rigging (`ATLAS-FRAME`, 6-DOF mobile articulated crane-manipulator, `300 kg SWL`) from precision fastening and layout (`DEX-FRAME`, holonomic mobile base + `1.10 m` vertical mast + dual 7-DOF SRS arms), synchronized through explicit cooperative handoff protocols ([Vol. 03](03-crew-collaboration-and-coarse-fine-mechanics.md)).
3. **Full-Detail Structural Constructability:** Placing and fastening **every individual stud, plate, header, sill, cripple, Method LIB steel strap, concrete slab anchor, California corner, and double top-plate lap** — with a real `1.07 × 1.12 m` West window rough opening and `0.97 × 2.09 m` South doorway through which `DEX-FRAME` physically drives during build closure.

---

## 2. Implemented System Summary & Quantitative BOM

The implemented simulator (`src/framing/`) realizes the concrete slab, adjacent flat assembly apron, and 4-wall room architecture defined in [Vol. 01](01-wall-framing-anatomy-and-slab-erection.md)–[Vol. 04](04-system-design-and-demo-plan.md) (`roomSpec.ts`, `simulation.ts`, `physics.ts`, `collision.ts`):

| Parameter | Implemented Specification (`src/framing/roomSpec.ts`) |
|---|---|
| **Monolithic Concrete Workpad** | `11.60 m × 7.60 m × 0.16 m` (`SLAB_Y = 0.160 m`); West Room Footprint (`3.66 × 3.05 m`), East Flat Assembly Apron (`4.00 × 2.80 m`, `1.14 m` clear corridor), North-East JIS Timber Bunk (`3.90 × 0.68 m`) |
| **Standing Room Envelope** | `3.660 m` (`12 ft`) × `3.050 m` (`10 ft`) × `2.440 m` (`8 ft`) bare `2×4` framing (`89 × 38 mm` kiln-dried SPF + pressure-treated sill plates + `6 mm` foam sill sealer) |
| **Total Discretized Members** | **`75` discrete structural & temporary components** (`W1_NORTH`: `74.1 kg`, `W2_WEST` window: `71.5 kg`, `W3_SOUTH` door: `88.7 kg`, `W4_EAST`: `53.3 kg`; **`287.6 kg`** permanent structural frame) |
| **Total Discretized Fasteners** | **`137` structural fasteners** (`SDWS` framing screws across field studs, headers/jacks/cripples, Method LIB diagonal straps, 4 California corners, 8 overlapping double top-plate laps, removable steel threshold tie-bar bolts) + **`13` `1/2" × 4"` concrete slab anchors** |
| **Coarse Manipulator (`ATLAS-FRAME`)** | 6-DOF mobile articulated crane (`turret = 1.24 m`, `L_boom = 2.75 m`, `L_stick = 2.25–3.70 m` telescopic, `L_wrist_drop = 0.26 m`), 4 hydraulic outriggers, 3 quick-change EOATs (`BEAM_GRAPPLE`, `WALL_SPREADER`, `PROOF_LOAD_RAM`) |
| **Fine Manipulator (`DEX-FRAME`)** | Holonomic mobile base (`0.68 × 0.78 × 0.28 m`, `> 145 mm` per-side doorway margin), telescoping vertical mast (`shoulder_y ∈ [0.94, 2.04] m`), dual 7-DOF SRS arms (`L_upper = 0.68 m`, `L_fore = 0.64 m`, `L_wrist = 0.08 m`), 4 waist EOATs (`PARALLEL_GRIPPER`, `SDWS_FRAMING_DRIVER`, `ANGLE_STUD_DRIVER`, `ANCHOR_DRILL_DRIVER`) |
| **Deterministic Solver Rate** | Strict `60 Hz` fixed-timestep accumulator (`FIXED_DT = 1/60 s`, Rapier3D `-9.81 m/s²`, `14` velocity iterations, `2` internal PGS iterations) |

```mermaid
flowchart LR
    subgraph SITE["11.6 m × 7.6 m Monolithic Concrete Workpad"]
        BUNK["JIS Timber Kitting Bunk<br/>(75 Discrete Members)"] -->|"Coarse Plates/Headers<br/>Fine Field/Cripple Studs"| APRON["East Flat Assembly Apron<br/>(4.0 m × 2.8 m Open Jig)"]
        APRON -->|"ATLAS-FRAME 2-Point Spreader<br/>COM-Balanced 90° Tilt-Up"| ROOM["West Room Footprint<br/>(3.66 m × 3.05 m × 2.44 m)"]
    end

    subgraph PROTOCOLS["Verified Cooperative Invariants"]
        HO["4-Phase Zero-Drop Handoff<br/>(Hold → Bolt + Kicker → Ease-Off → Release)"]
        TIE["Interior Tie-In & Transit<br/>(DEX Exits via 0.97 m South Doorway)"]
        PROOF["600 N Orthogonal Proof-Load<br/>(+X / +Z Elastic Drift ≤ 4.0 mm)"]
    end

    ROOM --> HO --> TIE --> PROOF
```

---

## 3. Empirical Verification Matrix (`tests/framing_cell.test.ts`)

All eight automated headless tests (`T0–T7`) execute deterministically inside the repository's `30/30` Vitest suite without graphics or human intervention:

| Test ID | Scenario / Ablation Mode | Verified Physical & Algorithmic Outcome |
|---|---|---|
| **`T0`** | Analytical FK/IK Round-Trip | Both `ATLAS-FRAME` (6-DOF telescopic boom) and `DEX-FRAME` (mobile-mast 7-DOF SRS dual arms) achieve **`< 0.1 mm`** translation error and **`< 0.001 rad`** orientation error across apron, wall-set, top-plate, and proof-load poses. |
| **`T1`** | `NOMINAL` Full Build | Builds all 4 walls stud-by-stud (`75` members, `137` fasteners), match-drills and torques `13/13` slab anchors (`55 N·m`), ties `4/4` California corners + `8/8` double top-plate laps, removes temporary kickers and the South doorway steel threshold tie bar, and passes the `600 N` proof-load with `0` invalid grasps and `0` monitored capsule-OBB collisions. |
| **`T2`** | `FULL_RECOVERY` Fault Injection | Autonomously catches and recovers `≥ 3` injected field faults without halting: (1) `W1` anchor slip during ease-off transfer (triggering `RE_ENGAGE_FAULT` and re-torque), (2) `NW` corner gap closed via `ATLAS` Persuader micro-nudge while `DEX` drives the corner screws, and (3) popped `W3` framing screw falling under live Rapier3D gravity onto the slab followed by cassette reload and re-drive. |
| **`T3`** | `600 N` Orthogonal Proof-Load Certification | Elastic lateral racking drift stays strictly within **`1.0–4.0 mm`** (observed `2.2–2.9 mm`, well under the `H/600 = 4.07 mm` serviceability limit), residual permanent set **`≤ 0.5 mm`** (`< 0.25 mm`), and corner seam opening **`≤ 0.5 mm`** (`< 0.25 mm`). |
| **`T4`** | `UNBRACED_RACKING` Ablation | Omitting `IRC R602.10.4` Method LIB galvanized diagonal steel straps causes the completed open stud box to rack sideways **`> 18 mm`** (observed `38–44 mm`, visibly skewing the frame) and halt with `RACKING_FAIL`. |
| **`T5`** | `UNTIED_CORNERS` Ablation | Skipping Phase 5 California corner ties and double top-plate laps allows the pushed wall to deflect independently, tearing open the corner seams **`> 15 mm`** (observed `24–32 mm`) and halting with `CORNER_SEPARATION_FAIL`. |
| **`T6`** | `EARLY_RELEASE_COLLAPSE` Ablation | Releasing `W1_NORTH` (`74.1 kg`) upright before slab anchors and kicker braces engage causes a genuine Rapier3D rigid-body overturn onto the concrete slab (`GRAVITY_COLLAPSE`). |
| **`T7`** | `60 Hz` Jitter Determinism | Stepping `update(dt, 2)` with synthetic `12–48 ms` frame-drop jitter completes bit-identically with `proofLoadPassed = true` and `0` monitored violations. |

---

## 4. Five Key Engineering Findings From Building & Running Series III

### 4.1 Adjacent Flat Apron + COM-Balanced Spreader Eliminated the Small-Slab Packing Trap
Directly implementing the spatial analysis from [Vol. 01 §4](01-wall-framing-anatomy-and-slab-erection.md) confirmed that building flat walls inside a `3.66 × 3.05 m` footprint becomes geometrically impossible after the first two perpendicular walls stand. Dedicating an adjacent `4.00 × 2.80 m` concrete assembly apron (`1.14 m` clear corridor east of `W4_EAST`) decoupled horizontal nailing/screwing from vertical erection and allowed `ATLAS-FRAME` to operate exclusively around the outer perimeter without ever driving inside the room footprint.

Furthermore, computing true wall-specific center-of-mass spreader clamp locations (`spreaderClampU`) proved indispensable for `W3_SOUTH` (the `88.7 kg` door wall): because the `0.97 m` doorway sits off-center (`u ∈ [-0.235, +0.735] m`), shifting `comLocalU = -0.18 m` and clamping directly over a full-height field stud (`u = -1.02 m`) and the right door king stud (`u = +0.79 m`) prevented unbalanced pendular swing during the `90°` tilt-up arc.

### 4.2 Compact Base Geometry & Mast Retraction Enabled True Interior Egress Through the Framed Doorway
Because `W4_EAST` closes the four-wall box while `DEX-FRAME` works inside to anchor walls and tie interior corners, `DEX-FRAME` cannot stay trapped inside the room. Sizing the holonomic mobile chassis to **`0.68 m × 0.78 m`** with mast retraction down to **`0.94 m` shoulder height** allowed `DEX-FRAME` to unbolt the removable steel threshold tie bar on `W3_SOUTH` (`0.97 m × 2.09 m` rough opening) and exit cleanly through the finished doorway with `> 145 mm` horizontal clearance per side before `ATLAS-FRAME` executes the exterior `600 N` proof-load test.

### 4.3 The 4-Phase Zero-Drop Handoff Prevented Premature Unclamping Under Fault Conditions
Coupling `ATLAS-FRAME`'s release gate to live tilt telemetry during `GRADUAL_TRANSFER` (`HandoffStage`, [Vol. 03 §4](03-crew-collaboration-and-coarse-fine-mechanics.md)) transformed wall-setting from brittle open-loop choreography into verifiable physics. In `EARLY_RELEASE_COLLAPSE` (`T6`), bypassing the transfer check immediately drops `W1_NORTH` flat onto the slab; in `FULL_RECOVERY` (`T2`), an injected anchor slip during ease-off triggers `RE_ENGAGE_FAULT`, causing `ATLAS-FRAME` to clamp back on, arrest wall lean, and hold plumb while `DEX-FRAME` re-torques the loose `Titen HD` concrete anchor to `55 N·m`.

### 4.4 Hardware-GPU HDR Sky + PMREM + Bloom Calibration Lesson (Commit `04b5b72`)
An unexpected cross-platform visualization bug surfaced only when viewing the outdoor sunlit framing yard on hardware GPUs (while looking benign in software WebGL during automated checks):
- Using `three/addons/objects/Sky.js` (whose physical Preetham sun-sky shader outputs unclamped HDR radiance `≫ 1.0`) both as a skybox and as the source scene for `THREE.PMREMGenerator` injected massive high-radiance energy into both PBR diffuse/specular IBL reflections and the `postprocessing` mipmap `BloomEffect` pass, washing the spruce lumber, steel hardware, and robot paint out to chalky near-white.
- **Verified Architectural Fix:** Replacing the physical HDR sky with a **radiance-capped LDR architectural daylight dome (`col = min(col, vec3(0.92))`)**, switching IBL to a calibrated `RoomEnvironment` (`environmentIntensity = 0.56`), using linear distance fog starting strictly beyond the active workpad (`26–76 m`, `0%` haze on the robots or structure), and raising `BloomEffect` `luminanceThreshold` to `1.25` restored saturated wood grain, crisp directional shadows, and true dark-steel contrast across every hardware GPU. This exact outdoor lighting stack becomes the mandatory rendering baseline for Series IV's outdoor substation yard.

### 4.5 Clean Neural Narration & Technical Media Pipeline (Commit `5c28e0a`)
Recording the narrated 1080p walkthrough (`public/dual_robot_framing_demo.mp4`) exposed a subtle audio-synthesis pitfall: running an `INT8`-quantized neural vocoder (`kokoro-v1.0.int8.onnx`) followed by aggressive nonlinear dynamic EQ / two-pass loudness normalization introduced audible metallic "fan-blade" phase modulation. Switching to full unquantized **`FP32` synthesis** (`kokoro-v1.0.onnx`) with simple linear RMS leveling and SoX `48 kHz` resampling eliminated the artifact completely.

---

## 5. Candid Limitations & Honest Accounting of Simulation Simplifications

To maintain engineering rigor — and avoid misleading claims when communicating with robotics researchers or structural engineers — four real limitations of the Series III simulator must be documented explicitly:

1. **Analytical Capsule Guard vs. Visual Mesh Interpenetration:** `evaluateDualRobotCollisions()` (`src/framing/collision.ts`) verifies `0` violations across simplified robot-link capsules (`atlas_*`, `dex_*`) and timber OBBs, while necessarily exempting active EOAT tip capsules (`_grip_jaws`, `_sdws_bit`, `_angle_head`, `_drill_shroud`) against the working wall. Consequently, **visual sub-mesh clipping still occurs in several tight transitional configurations** (e.g., detailed tool housings, cable/wrist silhouettes, or sweeping limbs brushing adjacent studs/plates during fast corner drives or apron transitions). Reporting "zero clipping" globally would be inaccurate; strictly, only the coarse capsule-OBB collision monitor reports zero violations under its active tip exemptions. Future demos (especially Series IV, where brushing a `15 kV` porcelain bushing or energized bus is catastrophic!) must tighten visual-to-collider envelopes, eliminate broad wall-level exemptions, and enforce explicit approach/retreat standoff corridors.
2. **Hybrid Structural Physics (Dynamic Rigid Wall vs. Modal Box Racking):** Individual standing walls execute as true Rapier3D dynamic rigid bodies under `-9.81 m/s²` gravity (proving authentic tipping collapse in `T6` and bouncing dropped screws in `T2`). However, modeling `137` individual non-linear timber-screw shear connections in a `60 Hz` browser WASM sequential-impulse solver leads to numerical compliance jitter. Therefore, once the 4-wall box is closed, Phase 6 lateral proof-load deformation (`FramingPhysicsWorld`, `physics.ts`) couples external force to a **stiffness-calibrated modal spring-damper model** (`2.2–2.9 mm` braced vs. `38–44 mm` unbraced vs. `24–32 mm` untied corner peel) rather than emergent finite-element fastener pull-out.
3. **Kinematic Ground Assembly & Idealized Fastener Engagement:** On the flat apron, lumber placement follows smooth analytical IK trajectories with snap-to-datum registration rather than frictional sliding/wedging contact physics during board insertion, and screw rundown models torque-angle curves analytically rather than thread-cutting contact mechanics.
4. **Purely Mechanical World (Zero Hazardous Energy):** Wood framing has no stored electrical, thermal, chemical, or pressurized energy. A robot touching a finished stud cannot be arc-flashed, electrocuted, or cause a downstream system fault.

---

## 6. Scaling Limits: Why Series III Cannot Simply Be Re-Skinned for a High-Voltage Substation

When we escalate from framing a `288 kg` wooden room to **building and energizing a `1,500 kVA` (`13.8 kV → 480Y/277 V`) electrical substation transformer connecting a remote generator to an operational facility** (Series IV), five structural invariants of Series III break down completely:

| Dimension | Series III (`framing.html`) | Series IV (`v4-substation` — Target) | Architectural Consequence |
|---|---|---|---|
| **Hero Workpiece Mass & Fragility** | `53–89 kg` resilient wood frames (`288 kg` room) | `~3,600 kg` stripped tank (pad-set) + `140 kg` finned oil radiators + `115 kg` conservator + brittle **`15 kV` glazed porcelain bushings** | Zero-cantilever vertical hoisting required for porcelain bushings; vacuum (`< 1 Torr`) + dielectric mineral oil fill + gasket cross-torquing. |
| **Primary Joining Physics** | `SDWS` wood screws & `Titen HD` concrete anchors | **Exothermic Cadweld (`IEEE 837`)** grounding, **hydraulic hex-die compression lugs**, calibrated **`Belleville` spring-washer busbar bolting** (`NEC 110.14(D)`) — *solder explicitly prohibited on power conductors!* | New grounding/buswork EOATs; electrical contact resistance (`µΩ`) and thermal hotspot physics replace wood-screw torque alone. |
| **Invisible Lethal Hazard** | Gravity only (visible geometry = complete hazard state) | **`13.8 kV` Medium Voltage + `480 V` High-Fault-Current Backfeed** (`IEEE 1584` Arc-Flash Boundary `1.8–3.5 m`) | Strict **OSHA 1910.269 / NFPA 70E LOTO**, **Live-Dead-Live** verification, and **`ASTM F855` Personal Protective Grounds** before mechanical work begins! |
| **Crew Composition** | 2 Robots (`ATLAS-FRAME` Coarse + `DEX-FRAME` Fine) | **3 Trade-Specialized Robots:** `ATLAS-SUB` (Crane/Rigger) + `DEX-MECH` (Mechanical Assembler) + **`VOLT-TECH`** (Insulated HV Electrician / NETA Commissioning Specialist) | Conductive aluminum `DEX-FRAME` lacks dielectric clearance (`ASTM F711` fiberglass hot-stick boom) and NETA diagnostic test gear (`2,500 V` Megger, `TTR`, `DLRO`, oil dielectric cell). |
| **Site Topology & Visual Attention** | Single `11.6 × 7.6 m` contiguous slab | **3-Station Linear Microgrid Yard** (West `13.8 kV` Prime Generator ↔ Center Concrete Containment Slab ↔ East `480Y/277 V` Operations & Pump Facility) | Requires **active dynamic camera focus choreography** shifting cleanly between West Generator LOTO/Start, Center Transformer Build/Testing, and East Facility Energization. |

These five breaks define the research agenda of **Series IV (`docs/v4-substation/`)**, beginning with [Series IV Vol. 01: Real-World Power Triplets & Substation Architecture](../v4-substation/01-power-triplets-and-substation-architecture.md).

---

## References & Codebase Artifacts

1. CorelliaLab, `src/framing/roomSpec.ts`, `src/framing/physics.ts`, `src/framing/collision.ts`, `src/framing/simulation.ts`, and `tests/framing_cell.test.ts` (Colonize repository, commits `fd68c96`, `04b5b72`, `9c6d99a`, `5c28e0a`, Dec. 2026).
2. Colonize Series II Vol. 06, *Bimanual 7-DOF Flat-Pack Cabinet Assembly Cell — Experimental Findings, Fault Recovery & Scaling Limits* ([`06-bimanual-flatpack-cabinet-demo.md`](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)).
3. Colonize Series III Vol. 01–04, *Cooperative Coarse-Fine Robotic Wall Framing & Room Assembly* ([`00-index.md`](00-index.md)).
4. International Code Council (ICC), *2024 International Residential Code (IRC)*, Sections `R403.1.6` (Foundation Anchorage), `R602.3(1)` (Fastening Schedule), `R602.3.2` (Top Plate Laps), and `R602.10.4` (Method LIB Bracing).
5. IEEE Std C57.93-2019, *IEEE Guide for Installation and Maintenance of Liquid-Immersed Power Transformers*, and NFPA 70E-2024, *Standard for Electrical Safety in the Workplace* (motivating the transition to Series IV).
