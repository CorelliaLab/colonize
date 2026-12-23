# Monograph 04: Proposed System Design & Implementation Plan — Dual-Robot Freestanding Room Frame Demo

> **Series III · Volume 04** · **Domain:** Full-Stack Robotic Architecture, Coarse + Fine Hardware & Kinematic Specification, Collaborative State Machine, Rapier3D Compliant Structural Physics & Verification Plan
>
> **Core Question:** Synthesizing our entire body of research ([Series I Vol. 09–10](../v1-swarm/09-workpiece-actuated-assembly.md), [Series II Vol. 01–06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md), and [Series III Vol. 01–03](01-wall-framing-anatomy-and-slab-erection.md)), what is the concrete, physics-verified system architecture and phased implementation plan for our next-generation **2-Robot (Coarse + Fine) Freestanding Room Frame Demo**?

---

## 1. Executive System Architecture

Our next-generation demo advances Colonize from a **single stationary benchtop robot assembling a `10.6 kg` cabinet** ([Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)) to a **heterogeneous 2-robot crew (1 Coarse Heavy Manipulator + 1 Mobile Bimanual 7-DOF Fine Manipulator)** collaboratively framing, erecting, bolting down, tying together, and structurally proof-testing a **raw, exposed 4-wall freestanding room frame (including 1 framed window wall and 1 framed door wall) on a cured concrete slab**.

```mermaid
flowchart TB
    subgraph ORCH["SiteOS Framing Coordinator (Deterministic 60 Hz Core)"]
        DAG["8-Phase Collaborative DAG<br/>(Apron Build → Tilt-Up → Bolt → Tie-In → Proof Test)"]
        HAND["4-Phase Zero-Drop Handoff &<br/>Persuader-Shooter Servo Controller"]
        DATUM["Shared Slab & Wall Datum Server<br/>(transformByLiveDatum + AprilTags)"]
        COL["Unified Dual-Robot Zero-Clipping Guard<br/>(ATLAS × DEX × Timber × Slab Capsules/OBBs)"]
        QA["Metrology & Proof-Load QA Gates<br/>(Diagonals, Plumb, RO, 600 N Drift)"]
    end

    subgraph CREW["2-Robot Heterogeneous Framing Crew"]
        COARSE["ATLAS-FRAME (Coarse Heavy Manipulator)<br/>Mobile Outrigger Base + 6-DOF Heavy Boom (300 kg SWL)<br/>EOAT: Beam Grapple ↔ 2-Pt Wall Spreader ↔ Proof-Load Ram"]
        FINE["DEX-FRAME (Fine Bimanual Manipulator)<br/>Holonomic Outrigger Base + 1.05 m Vertical Mast + Dual 7-DOF SRS Arms<br/>Toolbelt: Grippers, SDWS Driver, 90° Stud Driver, Concrete Anchor Drill/Driver"]
    end

    subgraph PHYS["Rapier3D WASM Structural Physics (-9.81 m/s², Fixed 60 Hz)"]
        SLAB["Cured Concrete Workpad<br/>(Room Slab + Adjacent Flat Assembly Apron)"]
        FRAME["4 Framed 2×4 Walls (~315 kg Total)<br/>(Solid N + Window W + Door S + Solid E + Method LIB Braces)"]
        JOINTS["Dynamic Structural Joints<br/>(SDWS Screws, 1/2&quot; Slab Anchors, Corner/Top-Plate Ties, Kicker Braces)"]
    end

    ORCH <--> CREW
    CREW <--> PHYS
    PHYS --> QA
```

---

## 2. Site Layout & Target Room Frame Specification

### 2.1 Concrete Workpad & Adjacent Flat Assembly Apron
Directly solving the **small-slab spatial packing trap** identified in [Vol. 01](01-wall-framing-anatomy-and-slab-erection.md) (§3.2), the workspace is a cured monolithic concrete workpad (`8.60 m × 5.40 m`, top surface at `SLAB_Y = 0.160 m` above compacted gravel grade) divided cleanly into three functional zones:

| Site Zone | Dimensions & Center | Purpose & Integrated Infrastructure |
|---|---|---|
| **Room Footprint Zone** | `3.660 m × 3.050 m` (`12 ft × 10 ft`) centered at `(-1.65, 0.16, 0.00) m` | Dusty-style 1:1 printed BIM layout grid (outer/inner plate lines, `16"` OC stud ticks, `11` slab anchor targets, door threshold cutout zone) + fixed corner optical datum monuments |
| **Flat Assembly Apron ("Framing Bed")** | `4.000 m × 2.800 m` centered at `(+2.35, 0.16, 0.00) m` | Unobstructed flat ground assembly bed equipped with retractable **`3-2-1` NAAMS flush datum edge pins** (`25 mm` pop-up stops during flat assembly; flush-retracted during lift) |
| **JIS Timber Kitting Bunk** | `4.000 m × 1.100 m` along north apron edge (`z = -2.05 m`) | Pre-cut, color-indexed, AprilTag-labeled `2×4` stud/plate/header bundles organized by wall (`KIT-W1` through `KIT-W4`) plus diagonal `LIB` straps & temporary kicker braces |

### 2.2 Four-Wall Room Frame Geometry & Bill of Materials
Constructed in commodity **`2×4` kiln-dried Douglas fir (`38 × 89 mm`, $\rho \approx 550\text{ kg/m}^3$)** with **pressure-treated bottom sill plates (`IRC R317.1`)**, `6 mm` closed-cell foam sill sealer, doubled **`2×8` structural headers (`76 × 184 mm` + `13 mm` spacer)**, **3-stud California corners (`APA DT-AF-2`)**, **overlapping double top plates (`2024 IRC R602.3.2`)**, and flush galvanized steel **`Method LIB` diagonal straps (`2024 IRC R602.10.4`)**. Finished framing height is **`H = 2.440 m` (`8 ft`)** (`6 mm` sill sealer + `38 mm` bottom plate + `2,320 mm` precut studs + `2 × 38 mm` double top plate):

| Wall ID | Orientation & Role | Length × Height | Opening & Framing Anatomy | Est. Wall Mass | Slab Anchors (`1/2"`) | Primary Fasteners (`SDWS` / Strap) |
|---|---|---:|---|---:|---:|---:|
| **`W1_NORTH`** | North Solid **Through-Wall** (`z = -1.481 m`) | `3.660 × 2.440 m` | `10` studs at `16"` OC + `2` flat California corner backing studs (NW/NE), `89 mm` upper-plate end pockets, `1×` `45°` `LIB` steel strap | `~78 kg` | `3` bolts | `28` stud/plate + `12` corner-post + `14` `LIB` |
| **`W2_WEST`** | West **Window Butt-Wall** (`x = -3.436 m`) | `2.872 × 2.440 m` (upper cap `3.050 m`) | **`1.07 × 1.12 m` (`42"×44"`) Window RO** (`y = 0.98–2.10 m`): `2` kings, `2` jacks, doubled `2×8` header (`1.15 m`), doubled rough sill, `2` upper & `2` lower cripples, `4` field/end studs, cantilevered double top plate, `1×` `LIB` strap | `~84 kg` | `2` bolts | `34` stud/opening/header + `14` `LIB` |
| **`W3_SOUTH`** | South **Door Through-Wall** (`z = +1.481 m`) | `3.660 × 2.440 m` | **`0.97 × 2.09 m` (`38"×82.5"`) Door RO** (offset `+0.25 m` East): `2` kings, `2` jacks, doubled `2×8` header (`1.05 m`), `2` upper cripples, `7` field + `2` California flat corner studs, **bolted removable steel-cleated threshold tie-bar** across door base, `1×` `LIB` strap | `~89 kg` | `4` bolts (`2` left + `2` right of door!) | `32` stud/opening/header + `4` tie-bar + `14` `LIB` |
| **`W4_EAST`** | East Solid **Butt-Wall** (`x = +0.136 m`) | `2.872 × 2.440 m` (upper cap `3.050 m`) | `8` full-height studs at `16"` OC, cantilevered double top plate (`3.050 m` lapping NE & SE), `1×` `45°` `LIB` steel strap | `~64 kg` | `2` bolts | `22` stud/plate + `14` `LIB` |
| **Inter-Wall Tie-In** | All `4` Corners (`NW`, `SW`, `SE`, `NE`) | — | `4 ×` California vertical corner seams (`6 × SDWS` each) + `4 ×` double top plate corner laps (`4 × SDWS` + `3"×6"` steel corner strap each) | Included | — | `24` vertical corner + `16` top-plate lap |
| **TOTAL** | **Closed 4-Wall Freestanding Box** | **`3.66 × 3.05 × 2.44 m`** | **1 Window Wall + 1 Door Wall + 2 Solid Walls (100% Exposed Raw Framing)** | **`~315 kg`** | **`11` anchors** | **`~216` verified structural joints** |

*(Note: For real-time browser demo pacing while keeping exact structural mechanics, individual field stud fastening cycles can execute smoothly at `1×–4×` playback speed with representative per-stud and full opening/corner/anchor screw cycles — every single structural member and joint represented physically in Rapier3D!)*

### 2.3 Balanced DFAA Framing Details (Preserving Commodity Stock)
Honoring the **Law of Balanced DFAA** ([Series II Vol. 04](../v2-collective/04-cross-domain-alignment-and-collective-architecture.md)), `> 95%` of the frame remains standard commodity lumber, upgraded with four targeted robot-friendly features:
1. **Flush CNC Edge-Grasp Notches & AprilTags:** Heavy headers, plates, and end studs carry laser-etched **AprilTag 36h11** IDs plus `12 mm` flush recessed grasp pockets (extending `POCKET_RIB` from [Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)) so both robots execute `100%` verified bilateral grasps with `0` air-pinching.
2. **Code-Listed T25 Structural Framing Screws (`SDWS`, `IAPMO UES ER-192`):** Replaces ballistic pneumatic nails with closed-loop torque-angle verified structural wood screws (`12–20 N·m`, reversible for automated rework).
3. **Pre-Indexed `3"×3"` Steel Sill-Plate Washer Plates:** Embedded flush along the pressure-treated sole plates at the `11` code-compliant `IRC R403.1.6` anchor stations, guiding the Fine robot's dust-extracted concrete hammer-drill & `1/2"` screw-anchor driver with zero slip or wood splitting.
4. **Bolted Removable Door Threshold Tie-Bar:** Implements the real framers' **continuous bottom-plate door trick** ([Vol. 01](01-wall-framing-anatomy-and-slab-erection.md)) via a rigid `1.05 m` galvanized channel splice bolted across the doorway during ground assembly and tilt-up, cleanly unbolted after Phase 5 with zero sawing FOD!

---

## 3. Dual-Robot Crew Hardware & Kinematic Specification

### 3.1 Coarse Robot — `ATLAS-FRAME` (Heavy Material Handling, Tilt-Up & Proof-Load Unit)
Designed to own the **`20–300 kg` macro payload regime** that overwhelms dexterous manipulators:
- **Mobile Base:** `2.10 × 1.55 m` heavy wheeled/tracked chassis (`1,850 kg` mass, low CG) with **4 deployable hydraulic leveling outriggers** expanding the stability polygon to `2.80 × 2.80 m` whenever lifting `> 40 kg` (`> 3.5×` overturning safety factor at `4.2 m` reach).
- **Kinematic Chain (`6-DOF` Heavy Boom):**
  - `q0`: Continuous `360°` turret slew yaw,
  - `q1`: Main luffing boom pitch (`L_1 = 2.35 m`),
  - `q2`: Stick / jib pitch (`L_2 = 1.85 m`),
  - `q3`: Telescopic stick extension (`ΔL ∈ [0, 0.75 m]`, max radial reach `4.60 m`),
  - `q4`, `q5`: Actuated wrist yaw + **`90°` heavy tilt trunnion** keeping spreader beams level during flat pick and rotating full walls smoothly from `0°` (horizontal) to `90°` (vertical plumb).
- **ISO Quick-Change Coarse EOAT Dock (3 Tools):**
  1. **`BEAM_GRAPPLE`:** Twin-clamp hydraulic timber/header gripper (`0–220 mm` jaw span, `120 kg` SWL) for feeding plates, double `2×8` headers, and corner posts onto the flat apron and applying `50 N` axial seating preloads.
  2. **`WALL_SPREADER`:** Telescoping `1.80–2.40 m` 2-point balanced wall-lifting spreader beam with motorized clamp-slide carriage matching each wall's exact `COM_x` (straddling door and window openings over full-height king/field studs so zero bending hits headers!).
  3. **`PROOF_LOAD_RAM`:** High-friction neoprene-faced compliant push-pull actuator with live **`6-axis` F/T load cell (`0–1,500 N`)** used both as the admittance **"Persuader"** during corner alignment (`≤ 250 N`) and for the final **`600 N` orthogonal lateral proof-load test**.

### 3.2 Fine Robot — `DEX-FRAME` (Mobile Bimanual 7-DOF Precision Assembler)
A direct, backwards-compatible architectural scale-up of our verified **Bimanual 7-DOF SRS Torso** from [Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md):
- **Mobile Base + Vertical Mast:** `1.05 × 0.85 m` holonomic omnidirectional chassis with **4 retractable screw outriggers** (locking stiffness to `±0.5 mm` at every work station) carrying a **`1.05 m`-stroke precision vertical telescoping mast** (`shoulder_y ∈ [1.10 m, 2.15 m]`). This lets the exact same proven `1.20 m`-reach bimanual 7-DOF SRS arms (`L_upper = 0.62 m`, `L_fore = 0.58 m`, `L_wrist = 0.08 m`) comfortably bolt **`1/2"` slab anchors at `y = 0.16 m`** AND fasten **overlapping double top plates at `y = 2.60 m`** without ladders or scaffolding!
- **Kinematics & Perception Inherited Directly from Series II Vol. 06:**
  - Exact analytical 7-DOF SRS IK (`< 0.05 mm` / `< 0.001 rad`) + 21-angle elbow swivel $\psi$ collision optimizer (`solveCollisionFreeIK`),
  - Stereo Head Camera + Dual-Axis Laser Plumb/Line Projector (`HEAD_CAM`) + Dual Wrist RGB-D Cameras (`EDGE_ON_WRIST_CAM` for grazing `≤ 1.0 mm` flush seam checks and AprilTag locking).
- **Upgraded 6-Slot Waist/Chest Toolbelt:**

| Slot | EOAT Tool | Reach / Head Envelope | Torque / Force Spec | Target Framing Operations |
|---|---|---|---|---|
| **1 & 6** | **`L/R PARALLEL_GRIPPER`** | TCP `+135 mm`, `0–100 mm` stroke | `180 N` grip (`12 kg`/arm) | Picking studs/cripples/sills, bilateral DFAA notch grasps, active workholding, temporary kicker brace latching |
| **2** | **`SDWS_FRAMING_DRIVER`** | Inline barrel `Ø56 × 195 mm`, TCP `+275 mm` | `25 N·m` brushless DC, T25 bit | Fast axial plate-to-stud, header, double top plate, and exterior corner `SDWS` screwdriving |
| **3** | **`ANGLE_STUD_DRIVER`** | `90°` compact bevel head (`88 mm` height!) | `20 N·m`, T25 stubby bit | Tight `368 mm` (`14.5"`) stud bays, under-sill cripple joints, inside California corners (geometric clearance gate!) |
| **4** | **`ANCHOR_DRILL_DRIVER`** | Dust-extracted rotary hammer + `1/2"` impact socket | `65 N·m`, `12.7 mm` masonry bit | Match-drilling concrete slab & torquing `11 × 1/2"` `Titen HD`-class concrete screw anchors |
| **5** | **`FASTENER_CASSETTES`** | Collated T25 `SDWS` (`3"`/`3-1/2"`) + `1/2"` anchor clip | Auto-feed reload dock | Autonomous spare fastener reloading after any cam-out or screw pop-out fault |

---

## 4. Eight-Phase Collaborative Assembly Choreography

The workflow maps 1-to-1 onto the user's operational vision while embedding every real-world framing safety invariant discovered in [Vol. 01–03](01-wall-framing-anatomy-and-slab-erection.md):

```mermaid
flowchart TD
    P0["Phase 0: Site Datum & BIM Slab Print<br/>(3.66 × 3.05 m Room Grid + Flat Assembly Apron)"]
    P0 --> LOOP

    subgraph LOOP["Phases 1–4: Sequential Per-Wall Build → Lift → Bolt (W1 North → W2 West Window → W3 South Door → W4 East)"]
        direction TB
        A["Step A — Collaborative Flat Assembly on Apron:<br/>ATLAS feeds heavy plates/headers & applies 50 N preload;<br/>DEX places studs/openings, checks seams edge-on, drives SDWS & LIB strap"]
        B["Step B — Pre-Lift Squareness & RO QA Gate:<br/>Verify |D1 − D2| ≤ 3.0 mm & Window/Door RO ± 2.5 mm"]
        C["Step C — Coarse 90° Tilt-Up & Slab Placement:<br/>DEX clears 3.04 m Fall Zone; ATLAS lifts via COM-balanced 2-pt Spreader,<br/>tilts 90° upright, sets bottom plate on printed slab line (≤ 2.0 mm)"]
        D["Step D — Fine Slab Bolting & 4-Phase Zero-Drop Handoff:<br/>While ATLAS holds plumb, DEX match-drills & torques 1/2&quot; slab anchors (55 N·m)<br/>+ locks 2× 45° kicker braces; ATLAS runs 100%→25%→0% transfer check (Δθ ≤ 0.25°)"]
        A --> B --> C --> D
    end

    LOOP -->|"All 4 Walls Standing & Anchored"| P5["Phase 5: 4-Wall Tie-In & Threshold Unbolting<br/>DEX fastens 4 California Corners (24 SDWS) + Double Top Plate Laps (16 SDWS + straps)<br/>w/ ATLAS Persuader micro-nudges; removes kicker braces & door threshold tie-bar"]
    P5 --> P6["Phase 6: Whole-Room Metrology QA Gate<br/>Plumb ≤ 3.0 mm/2.44 m · Room Diagonals ≤ 4.0 mm · RO Square ≤ 2.5 mm"]
    P6 --> P7["Phase 7: Coarse Robot Lateral Disturbance Proof-Load Test<br/>ATLAS swaps to Proof-Load Ram → 600 N push (+X, then +Z) at top corner<br/>Verify δ_peak ≤ 4.0 mm (< H/600), δ_res ≤ 0.5 mm, Δ_corner ≤ 0.5 mm → CERTIFIED!"]
```

### Detailed Role Split Across the Four Walls
- **Wall 1 (`W1_NORTH`, Solid Through-Wall):** Establishes the baseline room datum along `z = -1.481 m`; validates end-to-end flat apron assembly, `LIB` diagonal bracing, 2-point tilt-up, `3` concrete slab anchors, and 4-phase zero-drop handoff with `2×` temporary kicker braces.
- **Wall 2 (`W2_WEST`, Window Butt-Wall):** Showcases **opening framing** — `ATLAS-FRAME` lifts & holds the heavy doubled `2×8` window header atop the jack studs with `50 N` compliant seating preload while `DEX-FRAME` checks flushness edge-on, fastens kings/jacks/sill/cripples (using the `90°` `ANGLE_STUD_DRIVER` inside the tight lower cripple bays!), and bolts `2` concrete slab anchors on the west line.
- **Wall 3 (`W3_SOUTH`, Door Through-Wall):** Showcases the **continuous threshold tie-bar trick** + **asymmetric `COM_x` spreader balance** (because the `0.97 m` doorway is offset `+0.25 m` East, `ATLAS-FRAME`'s spreader clamps shift automatically to match the true center of mass!) + **`4` concrete slab anchors (`2` on each side of the door RO per IRC R403.1.6)**.
- **Wall 4 (`W4_EAST`, Solid Butt-Wall):** Closes the perimeter rectangle on the concrete slab (impossible without the adjacent Flat Assembly Apron!), triggering Phase 5's perimeter lockup, kicker-brace removal, door threshold unbolting, whole-room metrology QA, and Phase 7's `600 N` orthogonal proof-load certification!

---

## 5. Physics, Collision & Verification Engineering Architecture

### 5.1 Compliant Structural Physics in Rapier3D (`FIXED_DT = 1/60 s`)
Directly carrying over the strict **`60 Hz` fixed-timestep accumulator** (`14` solver iterations, `2` internal PGS iterations) proven in [Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md), we add **one critical structural upgrade** for Series III:
- **Stiffness-Calibrated Structural Joints:** Rather than making every single wood nail/screw an infinitely rigid weld (which would hide the real racking mechanics of an unsheathed stud frame!), each wall assembly is modeled in Rapier3D with physically calibrated joint compliance:
  - *Stud-to-plate end joints:* Moderate rotational stiffness ($k_\theta \approx 2.5\text{ kN·m/rad}$) so an **unbraced** stud wall genuinely shears like a parallelogram under a `600 N` horizontal load (`δ > 35 mm`, failing `H/240`)!
  - *`Method LIB` diagonal steel straps:* High axial tension/compression truss constraint tying top plate to bottom plate across corners → drops `600 N` proof-load drift to realistic **`1.8–3.2 mm`** (`< H/600 = 4.1 mm`)!
  - *Concrete slab anchors (`1/2"`):* High shear + uplift capacity (`Fixed` base contact with calibrated slip/tilt trigger if omitted or under-torqued).
  - *California corner & double-top-plate tie joints:* Rigid shear + tension coupling transferring lateral loads cleanly across perpendicular shear walls (`Δ_corner ≤ 0.5 mm` when fastened; `> 25 mm` separation when omitted!).

### 5.2 Unified Dual-Robot Zero-Clipping Monitor
Extending `src/flatpack/collision.ts` (`capsuleObbClearance` with 8-step golden-section refinement to `< 0.1 mm` + `capsuleCapsuleClearance`):
- Every tick evaluates:
  1. `ATLAS-FRAME` capsules (chassis, turret, main boom, stick, spreader/ram EOAT) vs. all timber members, slab, and bunk obstacles,
  2. `DEX-FRAME` capsules (mobile base, vertical mast, torso, left/right 7-DOF arms, active EOAT) vs. all timber members, slab, and bunk obstacles,
  3. **`ATLAS-FRAME` capsules × `DEX-FRAME` capsules** (continuous inter-robot separation) + dynamic **Fall-Zone** and **Fastener Exit-Cone** guards!
- **Hard Acceptance Gate:** **`0` illegal clipping violations (`clearance < -2.0 mm`)** across every nominal and recovery test run.

### 5.3 Five Interactive Engineering Modes & Live Disturbance Controls
Mirroring the clear ablation pedagogy of the Flat-Pack Cell, the proposed demo ships with **5 selectable engineering modes** plus **live interactive disturbance triggers**:

| Mode | Purpose & Fault / Ablation Tested | Expected Physical Outcome |
|---|---|---|
| **1. `FULL_RECOVERY` (Default)** | Full 4-wall build with **3 realistic field faults**: (a) `1/2"` slab anchor slip caught during `W1` `25%` gradual transfer test → Coarse catches wall & Fine re-torques; (b) `4 mm` corner gap at `NW` corner closed via `ATLAS` Persuader admittance nudge; (c) `SDWS` screw cam-out/pop-out reload on `W3` door header + full **`600 N` proof-load PASS** | `4/4` walls solid, `11/11` anchors, `0` dropped walls, `0` clipping, `δ_peak ≤ 4.0 mm` |
| **2. `NOMINAL`** | Clean uninterrupted end-to-end collaborative build + `600 N` proof-load certification | Fast baseline reference, `0` faults, `0` clipping, `δ_peak ≤ 4.0 mm` |
| **3. `UNBRACED_RACKING` (Ablation)** | Omits `Method LIB` flush diagonal straps on all 4 walls; runs `600 N` proof-load test | Visually unmistakable **parallelogram racking drift `> 30 mm`** (`> H/240 = 10.2 mm`) → **STRUCTURAL QA FAIL** |
| **4. `UNTIED_CORNERS` (Ablation)** | Stands & slab-bolts all 4 walls, skips Phase 5 corner & double-top-plate tie-in; runs `600 N` proof-load test | Corner seam visibly **rips open `> 20 mm`** as walls deflect independently → **STRUCTURAL QA FAIL** |
| **5. `EARLY_RELEASE_COLLAPSE` (Ablation)** | Disables the 4-Phase Zero-Drop Handoff — Coarse releases `W1_NORTH` before anchors & kicker braces lock | `78 kg` framed wall genuinely **topples onto the concrete slab** under `-9.81 m/s²` gravity (`GRAVITY COLLAPSE`) |

**Live Interactive Controls (Extending Series II Vol. 06):**
- **`Push Frame (600 N)`:** Trigger an on-demand lateral push from `ATLAS-FRAME` (or direct 3D `Shift+Click` structural poke) on any completed wall to watch live elastic deflection & rebound telemetry.
- **`Nudge Apron Stud`:** Displace an unfastened stud on the flat assembly apron → `DEX-FRAME` re-localizes via AprilTag & edge-on wrist cam and re-seats flush before driving.
- **`Trigger Anchor / Screw Fault`:** Inject a live concrete anchor slip or `SDWS` screw pop-out mid-cycle to watch real-time closed-loop recovery.

---

## 6. Headless Acceptance Verification Matrix (`tests/framing_cell.test.ts`)

Before merging or deploying the upcoming implementation, a headless Vitest suite will enforce eight deterministic invariants:

| Test ID | Invariant Verified | Quantitative Acceptance Threshold |
|---|---|---|
| **`T0`** | Dual kinematics (`DEX-FRAME` 7-DOF SRS + vertical mast; `ATLAS-FRAME` 6-DOF boom + tilt trunnion) | FK/IK round-trip `< 0.1 mm` & `< 0.001 rad` |
| **`T1`** | `NOMINAL` 4-wall build completes end-to-end (`W1–W4`, window + door, slab anchors, corners, top plate, threshold removal) | `11/11` anchors, `4/4` corners tied, `0` air-pinches, **`0` clipping violations** |
| **`T2`** | `FULL_RECOVERY` catches & recovers anchor transfer slip, `4 mm` Persuader corner closure, & `SDWS` screw fault | `≥ 3` faults recovered, `0` walls dropped, all final seams `≤ 1.5 mm`, **`0` clipping** |
| **`T3`** | `600 N` orthogonal (`+X` & `+Z`) lateral disturbance proof-load test on completed nominal frame | Peak drift `δ_peak ≤ 4.0 mm` (`< H/600`), residual `δ_res ≤ 0.5 mm`, corner opening `≤ 0.5 mm` |
| **`T4`** | `UNBRACED_RACKING` ablation proves real open-frame shear physics | `600 N` push produces drift `> 18 mm` (`> H/240`) and triggers `RACKING_FAIL` |
| **`T5`** | `UNTIED_CORNERS` ablation proves necessity of Phase 5 corner & double-top-plate lockup | `600 N` push opens corner gap `> 15 mm` and triggers `CORNER_SEPARATION_FAIL` |
| **`T6`** | `EARLY_RELEASE_COLLAPSE` ablation proves real `-9.81 m/s²` tipping physics without Zero-Drop Handoff | Wall tilt exceeds `25°` and triggers `GRAVITY_COLLAPSE` |
| **`T7`** | Strict `60 Hz` fixed-timestep determinism under harsh `12–48 ms` browser rAF jitter at `2×` speed | Identical `FULL_RECOVERY` completion & `δ_peak ≤ 4.0 mm`, `0` clipping |

---

## 7. Phased Implementation Plan & Locked Design Decisions

All core architectural and UX choices for the upcoming `src/framing/` build and `open_perspective` landing page are locked below into five concrete implementation milestones:

### Phased Build Roadmap
1. **Milestone 1 — Spec, Geometry & Dual Kinematics Core (`src/framing/roomSpec.ts`, `coarseKinematics.ts`, `fineKinematics.ts`):** Exact `3.66 × 3.05 × 2.44 m` 4-wall BOM with every individual stud, king, jack, header, sill, cripple, threshold tie-bar, `Method LIB` strap, and temporary `45°` kicker brace; `ATLAS-FRAME` 6-DOF boom/spreader IK; `DEX-FRAME` mobile + vertical-mast + 7-DOF SRS IK (`T0`).
2. **Milestone 2 — Compliant Rapier3D Structural World & Dual-Robot Collision Monitor (`physics.ts`, `collision.ts`):** Strict `60 Hz` fixed-timestep Rapier3D world with stiffness-calibrated stud/brace/anchor/corner joints, dynamic dropped fasteners, and unified `ATLAS × DEX × Timber × Slab` capsule-OBB zero-clipping engine.
3. **Milestone 3 — Member-by-Member 8-Phase Planner, 4-Phase Handoff & Proof-Load Controller (`simulation.ts`):** Every stud individually placed & screwed on the flat apron, `COM_x`-matched tilt-up, visible dust-shrouded match-drilling + `1/2"` `Titen HD` concrete anchor bolting + temporary `45°` kicker bracing, Persuader-Shooter corner/top-plate tie-in, kicker & threshold tie-bar removal, `600 N` lateral proof-load test, all 5 modes & `T1–T7` headless Vitest pass.
4. **Milestone 4 — High-Fidelity Three.js PBR Scene & Engineering HUD (`renderer/*`, `ui/hud.ts`):** `Three.js r187` + `N8AO` + `CSM` (`2048²`) + procedural Douglas fir/PT lumber/concrete workpad/Dusty floor print/galvanized hardware PBR visuals, live **Force-vs-Drift Proof-Load Hysteresis Plot**, torque-angle chart, laser plumb rays, fall-zone overlay, `1× / 2× / 4× / 8×` speed selector, and interactive disturbance controls.
5. **Milestone 5 — `open_perspective`-Adapted Landing Page (`index.html`), Route Refactor & Visual QA:** Build a warm archival linen/charcoal landing page at `index.html` (adapted from `CorelliaLab/curious_tpush`'s `open_perspective` design system) featuring: (1) top narrated video showcase (`bimanual_flatpack_autonomy_demo.mp4`, swappable once the framing walkthrough is recorded), (2) thin, scannable demo callout strip (`framing.html`, `flatpack.html`, `collective.html`, `v1/*`), (3) thin monographs callout strip (`Series III`, `Series II`, `Series I`), and (4) an engaging, light, plain-language overview/abstract underneath — followed by live headless browser visual QA across all pages.

### Locked Design Decisions (Confirmed for Implementation)
1. **Member-by-Member Flat Assembly (Zero Shortcuts):** Every single stud, king, jack, header, rough sill, and cripple on all 4 walls is individually picked, positioned, checked, and screwed on the flat apron — backed by smooth `1× / 2× / 4× / 8×` playback controls so viewers can watch full realism at real-time or accelerated cadence.
2. **Post-Installed Concrete Screw Anchors (Field Realism):** `DEX-FRAME` executes visible dust-shrouded rotary hammer match-drilling straight through pre-indexed flush `3"×3"` sill-plate washer plates into the cured slab, followed by `55 N·m` impact torquing of `1/2"` `Titen HD`-class concrete screw anchors (`11` total across all 4 walls).
3. **Dual Bracing Realism (Temporary + Permanent):** Visible `45°` temporary **kicker braces** anchor each standing wall to the concrete slab during Phases 1–4 (and are cleanly unbolted and removed in Phase 5 once the 4 corners lock), paired with permanent flush galvanized steel **`Method LIB` (`2024 IRC R602.10.4`) diagonal straps** so the raw exposed frame feels unmistakable, practical, and genuinely solid under the `600 N` lateral proof-load test.
4. **Site Architecture & Landing Page (`open_perspective` Style):**
   - `index.html` — Plain-language, breezy `open_perspective`-styled landing page (video at top → thin demo callouts → thin monograph callouts → light, engaging overview/abstract).
   - `framing.html` — Dual-Robot Coarse + Fine Freestanding Room Frame Demo (new flagship simulator).
   - `flatpack.html` — Bimanual 7-DOF Flat-Pack Cabinet Assembly Cell (preserved intact from prior `index.html`).
   - `collective.html` — v2.0 Site Overview (5 Dynamic-Range Construction Collective Builds).
   - `monographs.html` — Series III / II / I Academic Monograph Reader (`#v3/00-index`, `#v2/00-index`, `#v1/00-index`).
   - `v1/vault.html` & `v1/voxel.html` — Preserved Version 1 Bio-Swarm Archive.

---

## References
1. Colonize [Series III Vol. 01](01-wall-framing-anatomy-and-slab-erection.md), [Vol. 02](02-fastening-anchoring-and-structural-qa.md) & [Vol. 03](03-crew-collaboration-and-coarse-fine-mechanics.md).
2. Colonize [Series II Vol. 01–06](../v2-collective/00-index.md) (especially [Vol. 05](../v2-collective/05-system-design-and-specifications.md) & [Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)).
3. Colonize [Series I Vol. 09](../v1-swarm/09-workpiece-actuated-assembly.md) (Tilt-Up Mechanics) & [Vol. 10](../v1-swarm/10-cranes-and-hanging-rigs.md) (Crane/Boom Manipulation & Anti-Sway).
4. International Code Council (2024). *2024 IRC §R317.1, §R403.1.6, Table R602.3(1), §R602.3.2, §R602.7, §R602.10.4.*
5. Thoma, A., Adel, A., Gramazio, F., & Kohler, M. (2018). *Robotic Fabrication of Bespoke Timber Frame Modules* (ETH Zurich / DFAB HOUSE).
6. CorelliaLab (2026). *Open Perspective Landing Page Template* (`CorelliaLab/curious_tpush`, `OPEN_PERSPECTIVE_TEMPLATE.md`).
