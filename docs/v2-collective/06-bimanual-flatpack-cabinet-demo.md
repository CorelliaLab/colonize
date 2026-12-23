# Monograph 06: Bimanual 7-DOF Flat-Pack Cabinet Assembly Cell — Experimental Findings, Fault Recovery & Scaling Limits

> **Series II · Volume 06** · **Domain:** High-Fidelity Benchtop Manipulation, Analytical 7-DOF Kinematics, Rapier3D Rigid-Body Contact Physics, DFAA Workholding & Closed-Loop Disturbance Recovery
>
> **Core Question:** When we zoom in from the high-level `SiteOS` multi-trade collective ([Vol. 05](05-system-design-and-specifications.md)) to a physics-exact, zero-clipping bimanual assembly cell building a real flat-pack cabinet under gravity, what engineering invariants actually make autonomous assembly work — and which mechanisms break when we scale up to full room-sized structural framing?

---

## 1. Motivation: Proving True Contact-Rich Autonomy at Benchtop Scale

Monographs `01–05` established the **Colonize v2** thesis: heterogeneous specialization, deterministic orchestration (`SiteOS`), quick-change EOAT, and balanced DFAA outperform homogeneous bio-inspired swarms. Yet the initial 5-build site simulator (`collective.html`) validated high-level sequencing and choreography with simplified kinematic placement rather than full rigid-body contact dynamics, millimeter-accurate collision hulls, or closed-loop fastener mechanics.

To stress-test the **Fine Manipulation** end of our dynamic range (`DEX-MEP`, [Vol. 05](05-system-design-and-specifications.md)) without hiding behind visual shortcuts, we built and headlessly verified the **Bimanual 7-DOF Flat-Pack Cabinet Assembly Cell** (`src/flatpack/`, live at `index.html`). Every shortcut common in toy robotics demos was explicitly outlawed:

1. **No teleporting or air-pinching:** Parallel jaws must make verified bilateral mechanical contact with real machined features on every single grasp (`0` invalid grasps).
2. **No gravity cheating:** Every panel is a live Rapier3D dynamic rigid body under `-9.81 m/s²` gravity; unfastened vertical panels genuinely topple unless actively held or structurally joined by real `Rapier Fixed ImpulseJoint` fasteners.
3. **No clipping or phantom tools:** Continuous 3D capsule-vs-OBB and inter-arm capsule-vs-capsule checks run every physics tick; tools physically live on a waist toolbelt and must pass geometric clearance checks before approaching any screw.
4. **No open-loop fragility:** External physical disturbances (scrambled panels, bumped held parts, shoved carcasses, knocked screws) and scripted process faults (cam-out, screw pop-out, `8 mm` proud seams) must be detected via onboard sensors and recovered autonomously without halting.

---

## 2. Cell Architecture, Kinematics & Workspace Geometry

### 2.1 Target Artifact & Datum Platen Design
The target workpiece is a **6-panel, 16-screw birch flat-pack cabinet** (`560 × 440 × 300 mm` outer envelope; `20 mm` structural panels; `16 mm` rear shear board; `0.3 mm` nominal joinery clearance per side; total assembled mass `10.6 kg`, individual panels `1.5–1.9 kg`), staged flat across left and right kitting zones on a `2.32 × 0.88 m` workbench (`BENCH_Y = 0.850 m`).

A critical mechanical insight emerged immediately during tool-clearance geometry layout:
- **Overhanging Raised Datum Platen:** Mounting the cabinet on a **`40 mm`-tall CNC-anodized center platen (`440 × 280 mm`, `ASSEMBLY_Y = 0.890 m`)** — deliberately `120 mm` narrower than the `560 mm` cabinet width — allows both vertical gables (`side_l`, `side_r`) to overhang cleanly by `60 mm` per side. Consequently, the `Ø50 mm` brushless inline nutrunner clears the steel workbench by `> 24 mm` when driving horizontal bottom-edge screws (`S03`, `S04`) without colliding with the table.
- **Retractable Pneumatic Datum Clamps:** Modeled as a live `Rapier Fixed ImpulseJoint` coupling the datum platen to the active base panel (`top` during inverted Subassembly B build; `base` during Subassembly A and final carcass assembly), preventing workpiece slip during horizontal subassembly marriage and rear-panel seating — then retracting completely in Phase 8 so the finished cabinet stands 100% free under gravity.

### 2.2 Bimanual 7-DOF SRS Analytical Kinematics & Null-Space Swivel Optimization
The cell is driven by a single fixed-pedestal **bimanual 7-DOF Spherical-Revolute-Spherical (SRS) industrial torso** (`TORSO_BASE_POS = (0, 0, -0.68 m)`, shoulder span `520 mm` at `y = 1.44 m`, `600 mm` workspace corridor behind the cabinet) with UR10e-class link geometry:

$$L_{\text{upper}} = 0.62\text{ m}, \qquad L_{\text{fore}} = 0.58\text{ m}, \qquad L_{\text{wrist}} = 0.08\text{ m}$$

Instead of an iterative Jacobian pseudo-inverse solver that drifts or stalls near joint limits, `kinematics.ts` implements an **exact closed-form analytical 7-DOF SRS inverse kinematics solver** parameterized by the redundant **elbow swivel angle** $\psi$:

$$R_{\text{upper}} = R_y(q_0) R_x(q_1) R_z(q_2), \qquad R_{\text{fore}} = R_{\text{upper}} R_x(q_3) R_z(q_4), \qquad R_{\text{flange}} = R_{\text{fore}} R_x(q_5) R_z(q_6)$$

Both spherical wrist branches ($+q_5$ and $-q_5$) are evaluated and matched continuously to the prior joint state $q_{\text{prev}}$ (`wrapAngleNear`), yielding exact kinematic round-trip accuracy (`FK(IK(pose, ψ))`) verified headlessly (`T0`) to **`< 0.05 mm` translation error** and **`< 0.001 rad` orientation error**.

To exploit the 7th degree of freedom for zero-clipping manipulation inside confined cabinet bays, `solveCollisionFreeIK()` runs a **fast-path + 21-angle null-space swivel sweep** ($\psi \in [-0.85, +1.65]\text{ rad}$) maximizing a composite clearance/smoothness objective:

$$J(\psi) = P_{\text{clear}}\!\left(d_{\min}(\psi)\right) - 18\,|\psi - \psi_{\text{prev}}| - 6\,|\psi - 0.55|$$

where $P_{\text{clear}}(d) = -10000 + 100 d$ for $d < 0\text{ mm}$ and $4 \min(d, 45)$ for $d \ge 0\text{ mm}$. When the prior swivel already maintains `≥ 24 mm` clearance, only a 3-point local refinement (`±0.07 rad`) executes; near panels or inside the lower shelf bay, the full 21-angle sweep automatically swings the elbow away from obstacles and the opposite arm.

```mermaid
flowchart LR
    subgraph SENS["Live Perception & Physics State (60 Hz)"]
        RAP["Rapier3D WASM World<br/>(-9.81 m/s², 14 Iters, Fixed Joints)"]
        CAM["Wrist RGB-D + Head Stereo<br/>(AprilTag & Edge-On Seam Metrology)"]
        FT["Spindle Torque-Angle &<br/>Axial Force Telemetry"]
    end

    subgraph CTRL["Closed-Loop Cell Planner & Safety Guards"]
        DATUM["transformByLiveDatum()<br/>Dynamic Re-Registration"]
        IK["Analytical 7-DOF SRS IK<br/>+ 21-Angle Swivel ψ Optimizer"]
        COL["Continuous Capsule-OBB &<br/>Inter-Arm Collision Monitor"]
        DFAA["validateDfaaGrasp()<br/>Zero Air-Pinch Proof"]
        ACC["checkToolAccessibilityForScrew()<br/>Inline vs. 90° Clearance Gate"]
    end

    RAP --> DATUM
    CAM --> DATUM
    DATUM --> IK
    IK --> COL
    IK --> DFAA
    ACC --> IK
    FT -->|"Cam-Out / Pop-Out"| CTRL
    COL -->|"0 Violations (≥ -2.0 mm)"| RAP
```

---

## 3. Six Validated Engineering Findings

### 3.1 DFAA Constructability Grasp Features Eliminate "Air-Pinching"
A notorious failure mode in both simulated and physical flat-pack manipulation is attempting to pick flat laminated boards from a stacked pile using a standard 2-finger parallel gripper: fingers cannot wrap around edges that are buried flush inside a stack, and pinching a flat face with friction alone fails under torque.

Following the **Law of Balanced DFAA** ([Vol. 04](04-cross-domain-alignment-and-collective-architecture.md)), every panel incorporates one of two standardized mechanical grasp features (`cabinetSpec.ts`):
1. **`POCKET_RIB` (Flush Recessed Twin-Pocket Bridge Rib):** A `16 mm`-wide steel-lined central grasp rib (`42 mm` long) flanked by two `31 mm`-wide, `13 mm`-deep CNC-milled finger pockets (`78 mm` total cutout span). Because nothing protrudes above the panel face, **panels stack 100% flat in shipping cartons** while presenting deterministic bilateral shear-locking jaws geometry to a standard parallel gripper (`11–13 mm` insertion depth).
2. **`EDGE_STRADDLE` (`20 mm` Gable Edge Zone):** Explicit top/inverted-top gable edge grasp zones (`26 mm` insertion depth) used during vertical hold-and-fasten subassembly mating.

Every single grasp is audited mathematically at clamp engagement by `validateDfaaGrasp()` (`collision.ts`), enforcing four hard invariants simultaneously:
- TCP position residual `≤ 2.5 mm` relative to the recessed crest-minus-insertion target,
- Approach normal alignment error `≤ 3.5°`,
- Parallel jaw closure axis alignment error `≤ 3.5°` against `localPinchAxis`,
- Physical jaw gap match `|jawGapM - ribWidthM| ≤ 1.0 mm` (`16 mm` rib vs. `20 mm` edge vs. `48 mm` open).

**Result:** Across all verified runs (`T1`, `T2`, `T5`, `T6`), the cell executed **`11/11` verified bilateral grasps** with **`0` invalid grasps**.

### 3.2 Waist Toolbelt Quick-Changers & Geometric Tool-Access Verification
Rather than giving the robot magic omnipotent hands, three physically modeled EOAT tools and an auto-feed M5 screw cassette dock directly on a **5-slot waist toolbelt** (`y = 0.96–0.99 m`, `z = -0.26 m`):

| EOAT Tool | TCP Offset (Flange Frame) | Working Axis | Physical Envelope | Primary Role |
|---|---|---|---|---|
| **`PARALLEL_GRIPPER`** | `(0, 0, +125) mm` | `+Z` | Body `Ø64 × 53 mm` + jaws | Picking panels via DFAA pockets/edges, active workholding, Sub-B `180°` flip |
| **`INLINE_DRIVER`** | `(0, 0, +235) mm` | `+Z` | Brushless barrel `Ø50 × 165 mm` + `70 mm` bit | High-speed exterior horizontal (`S01–S10`) & rear (`S13–S16`) rundown |
| **`RIGHT_ANGLE_DRIVER`** | `(0, -56, +165) mm` | `-Y` (90° bevel) | `Ø42 × 165 mm` barrel + `Ø22 mm` head (`76 mm` total height) | Confined interior corner brackets (`S11–S12`) inside the `190 mm` lower bay |

In Phase 6 (`STEP_CORNER`), screws `S11` and `S12` drive vertically downward (`-Y`) through two interior steel corner brackets beneath the mid-shelf — where clear bay height is only **`190 mm`**. Before approaching, `checkToolAccessibilityForScrew()` tests candidate tools at both pre-engage (`-22 mm`) and seated (`-2 mm`) offsets:
- Testing the `235 mm`-long **`INLINE_DRIVER`** returns `feasible = false` with negative clearance blocked directly by **`shelf`** (proven independently in the **`INLINE_BLOCKED`** ablation mode, `T4`, where forcing inline-only halts cleanly with `0` clipping violations instead of phasing through wood!).
- Swapping automatically at the waist holster to the **`76 mm`-tall `RIGHT_ANGLE_DRIVER`** clears `shelf` with generous positive margin and seats `S11–S12` cleanly via wrist-camera lock (since overhead cameras are completely occluded by `shelf`!).

### 3.3 Subassembly Decomposition & Gravity-Aware Sequencing
Why not stand all panels up on the platen and screw them together? The **`NAIVE_COLLAPSE`** ablation (`T3`) proves the answer in Rapier3D: releasing the vertical `1.7 kg` `side_l` gable unfastened on `base` with a realistic release micro-perturbation causes it to **genuinely tip over under `-9.81 m/s²` gravity** (`tilt > 22°`, tripping `GRAVITY COLLAPSE`).

Instead, the nominal planner applies **shipyard/automotive subassembly decomposition** ([Vol. 02](02-manufacturing-ports-and-logistics.md)):
1. **Phase 1 — Build Rigid Subassembly B (`top` + `side_r`) Inverted:** `top` is clamped flat on the datum platen, `side_r` is held vertically by Arm L while Arm R drives `S01–S02` (`4.2 N·m`), creating a rigid L-bracket (`2` Rapier Fixed joints).
2. **Phase 2 — Rotate-to-Inspect & Park Sub-B:** Arm R grips Sub-B's outer DFAA pocket (`side_r_rib_outer`), presents the mating seam to the **Head Stereo Camera** (`ROTATE_TO_HEAD_CAM`), and parks the self-standing rigid L-subassembly on the right staging pad.
3. **Phases 3–4 — Build Subassembly A (`base` + `side_l` + `shelf`):** Clamped on the platen, Arm L/R alternate hold-and-fasten for `S03–S06` (`4.0–4.2 N·m`), verifying the `shelf ↔ side_l` seam via grazing `EDGE_ON_WRIST_CAM`.
4. **Phase 5 — Subassembly Marriage:** Arm R picks rigid Sub-B, executes a smooth `180°` X-axis wrist flip in open air, and slides it `-X` directly onto clamped Sub-A, locking the closed carcass with `S07–S10`.
5. **Phase 6 — Confined Interior Corners (`S11–S12`):** `90°` corner driver threads into the `190 mm` bay and bolts `side_r`'s steel corner brackets down into `base`.
6. **Phase 7 — Rear Shear Panel (`S13–S16`) & Phase 8 — Unclamp Certification:** `back` closes the torsion box; pneumatic clamps retract (`platenClampsEngaged = false`); the 6-panel, 16-joint cabinet holds static equilibrium under gravity for `0.85 s` with `≤ 1.5 mm` gap across every single seam.

### 3.4 Strict 60 Hz Fixed-Timestep Determinism Across Browser Jitter
An instructive simulation engineering lesson surfaced during browser verification (commit `63cea0d`): passing raw variable `requestAnimationFrame` deltas (e.g., `144 Hz` at `2×` speed or heavy frame-drop spikes of `12–48 ms`) directly into `Rapier3D` alters sequential-impulse solver convergence, introducing subtle millimeter drift on constrained corner brackets (`S11–S12`).

Wrapping `FlatpackAssemblySimulation.step(dt)` in a **strict `FIXED_DT = 1/60 s` accumulator** (with `14` velocity solver iterations and `2` internal PGS iterations, capped at `16` substeps per tick) eliminated all frame-rate sensitivity. Test `T5` injects harsh synthetic `12–48 ms` jitter at `2×` playback and verifies bit-stable completion (`16/16` screws, `maxSeatedSeamGapMm ≤ 1.0 mm`, `S11/S12 ≤ 0.5 mm`, `0` violations).

### 3.5 Multi-View Seam Metrology & Torque-Angle Fastener Fault Recovery
In **`FULL_RECOVERY`** mode (`T2`), three realistic manufacturing faults are injected and closed-loop recovered:
1. **Cam-Out / Bit Slip (`S05`):** Mid-rundown, spindle torque plunges from `1.2 → 0.32 N·m` with axial force dropping to `5.5 N`. Arm R detects the signature, backs off, executes a compliant spiral re-seat with increased axial thrust (`26 → 34 N` rundown, `35 → 42 N` clamp), and seats `S05` cleanly to `4.00 N·m`.
2. **Screw Pop-Out (`S09`):** Fastener pops off the magnetic bit mid-engagement, spawning a **real dynamic steel capsule rigid body (`7850 kg/m³`)** in Rapier3D that visibly tumbles and bounces onto the workbench (`y ≈ 0.855 m`). Arm R detects torque/force loss, retreats to `SLOT_SCREW_MAG` on the waist toolbelt to load a fresh M5 screw, re-acquires the hole via wrist camera, and completes `S09`.
3. **Proud-Seam Pre-Fasten Interlock (`back`, `8 mm` gap):** Before driving `S13–S14`, Arm R positions its wrist camera at a grazing **edge-on** vantage looking straight down the `back ↔ side_r` interface (`EDGE_ON_WRIST_CAM`). Measuring `8.0 mm > 1.5 mm` aborts fastening *before* permanently locking a crooked joint; Arm L drives the held rear panel `+8 mm` flush against the carcass, re-verifies `≤ 1.5 mm`, and only then unlocks rundown.

### 3.6 Live External Disturbance Injection & Closed-Loop Adaptation (`T6`)
Commit `ebf8ccb` pushed the cell beyond scripted faults by exposing **interactive live disturbance controls** (`B` = Bump Workpiece, `S` = Scramble Panel, `K` = Knock Screw, plus direct `Shift+Click` 3D panel shoving) across five distinct physical regimes:

| Disturbance Kind | Physical Impulse / Effect | Closed-Loop Perception & Control Response | Verified Result (`T6`) |
|---|---|---|---|
| **`STAGED_SCRAMBLE`** | Displaces & yaws an upcoming staged panel (or parked Sub-B) on the workbench | Live AprilTag / pose query updates grasp trajectory dynamically right under the descending gripper | Zero grasp misses, `0` invalid grasps |
| **`HELD_IMPEDANCE`** | `28 N` external impact on an arm-held panel mid-carry or mid-fastening | 2nd-order damped Cartesian impedance recoil ($\omega_n = 11.5\text{ rad/s}$, $\zeta = 0.58$, clamped to `32 mm` / `0.14 rad` with collision-aware soft safety stop); auto-pops active screw if struck mid-rundown | Smooth damped recovery back to datum; `0` clipping |
| **`CARCASS_SHOVE`** | `36 N` lateral + yaw shock breaks platen clamp hold (`> 3 mm` real shift on platen) | Releases clamp during slide, triggers **Head Stereo Cam** re-localization, re-clamps at live pose, and invokes `transformByLiveDatum()` so *every* downstream panel placement, edge-on camera pose, and screw vector adapts in the live shifted frame | Carcass shifted `> 3.0 mm`, yet completed `16/16` flush joints (`≤ 1.5 mm`) |
| **`SCREW_KNOCK`** | `18 N` knock-off mid-rundown in nominal build | Ejects dynamic steel screw onto bench; triggers full magazine reload & re-drive retry | Clean reload & seating to spec torque |
| **`FINISHED_CABINET_SHOVE`** | `34 N` lateral + yaw impulse on the **100% unclamped** finished cabinet | Pure Rapier3D physics integrity proof (zero robot intervention) | Cabinet slid `> 10.0 mm` intact with `0` joint separation, upright stability, and all `16` seams `≤ 1.5 mm` |

---

## 4. Quantitative Verification & Ablation Summary (`tests/flatpack_cell.test.ts`)

Every claim above is enforced headlessly via deterministic Vitest regression tests (`npm run verify:v2`):

| Test ID | Mode / Scenario | Screws Seated | Rapier Joints | Verified Grasps / Invalid | Worst Final Seam Gap | Clipping Violations | Key Proven Invariant |
|---|---|---:|---:|---:|---:|---:|---|
| **`T0`** | Analytical 7-DOF SRS IK/FK | — | — | — | — | — | `< 0.05 mm` pos & `< 0.001 rad` rot error on both arms |
| **`T1`** | `NOMINAL` Clean Build | `16/16` | `16` | `11 / 0` | `≤ 1.5 mm` | **`0`** | `≥ 7` tool swaps, `≥ 3` seam verifications, free-standing stable |
| **`T2`** | `FULL_RECOVERY` Scripted Faults | `16/16` | `16` | `11 / 0` | `≤ 1.5 mm` | **`0`** | Recovers Cam-Out + Pop-Out (bounced screw at `y ∈ (0.82, 0.90) m`) + `8 mm` proud back seam |
| **`T3`** | `NAIVE_COLLAPSE` Ablation | `0` | `0` | `≥ 2 / 0` | — | — | Unfastened vertical gable genuinely tips under `-9.81 m/s²` gravity (`GRAVITY COLLAPSE`) |
| **`T4`** | `INLINE_BLOCKED` Ablation | `< 16` | `< 16` | `0` invalid | — | **`0`** | Proves `235 mm` inline driver blocked by `shelf` in `190 mm` bay; halts safely |
| **`T5`** | `FULL_RECOVERY` rAF Jitter (`2×`) | `16/16` | `16` | `0` invalid | `≤ 1.0 mm` (`S11/S12 ≤ 0.5 mm`) | **`0`** | Fixed `60 Hz` accumulator invariant to `12–48 ms` jitter |
| **`T6`** | Live Interactive Disturbances | `16/16` | `16` | `0` invalid | `≤ 1.5 mm` (post-shove!) | **`0`** | `≥ 6` live disturbances recovered + unclamped cabinet survives `34 N` shove sliding `> 10 mm` intact |

---

## 5. Lessons Learned: What Transfers vs. What Breaks at Room-Frame Scale

The Flat-Pack Cabinet Cell was an extraordinary proving ground — and it exposes with razor clarity **what carries forward directly** into full-scale room framing (**Series III**) versus **what breaks and demands a new dual-robot architecture**:

| Dimension | Proven in Flat-Pack Cell (Series II Vol. 06) | What Breaks at Full-Scale Room Framing (`3.66 × 3.05 × 2.44 m`) | Required Architectural Evolution (Series III) |
|---|---|---|---|
| **Workspace & Mobility** | Fixed torso base (`1.20 m` reach) covers `560 mm` cabinet on a bench | A `3.66 m`-long, `2.44 m`-tall wall exceeds fixed arm reach by `> 3×` horizontally and `2×` vertically | Mount the bimanual 7-DOF Fine torso on an **omnidirectional mobile base + leveling outriggers + vertical telescoping mast** (`z = 0.05–2.55 m`) |
| **Payload & Inertia** | `1.5–1.9 kg` birch panels handled effortlessly by one 7-DOF arm (`12 kg` class) | Assembled `2×4` stud walls weigh **`64–89 kg`** (`~315 kg` total room, `30–50×` per-piece mass) with `> 100×` rotational moment of inertia during a `90°` tilt-up! | Introduce a dedicated **Coarse Heavy Manipulator** (`300 kg` SWL, `4.6 m` reach, balanced 2-point spreader beam) paired cooperatively with the Fine robot |
| **Foundation & Datum** | CNC-anodized platen (`±0.1 mm`) with pneumatic base clamps | Cured concrete slab (`±6–10 mm` ACI 117 tolerance), permanent masonry/concrete anchor bolting, no platen clamps | **Concrete slab layout grid** (Dusty-style printed lines), post-installed concrete screw anchors / DFAA flush slab inserts, and temporary diagonal kicker braces |
| **Structural Mechanics** | Rigid solid wood panels act as shear plates automatically once corners screw | Open unsheathed stud walls act like **pin-jointed parallelogram mechanisms** that rack under lateral load unless braced! | Code-compliant **IRC R602.10.4 Method LIB** flush diagonal steel straps, 3-stud California corners, and overlapping double top plates (`IRC R602.3.2`) |
| **Fastening & Tools** | `M5` cabinet screws (`3.4–4.2 N·m`), inline + `90°` corner driver | Structural `SDWS` framing screws (`12–22 N·m`), `1/2"` concrete slab anchor bolts (`45–65 N·m`), tight `368 mm` (`14.5"`) stud-bay clearances | Upgraded waist/chest toolbelt: `SDWS` structural framing driver, `90°` stud-bay driver, high-torque anchor impact nutrunner + auto-feed cassettes |
| **Collaborative Workholding** | Internal bimanual coordination (Arm L holds, Arm R drives) inside one controller | **Inter-robot physical coupling** across two distinct chassis (Coarse lifts & holds heavy wall while Fine bolts slab/corners) | Explicit **4-Phase Zero-Drop Force-Transfer Handoff**, shared-object impedance decoupling, and dual-robot capsule-OBB collision exclusion |
| **Final Stability Proof** | `34 N` shove on unclamped `10.6 kg` cabinet (`FINISHED_CABINET_SHOVE`) | Full freestanding room must prove box-level lateral/racking rigidity across all 4 walls, corners, and slab anchors | **Coarse Robot Lateral Disturbance Proof-Load Test (`600 N` push/release along $+X$ and $+Z$)** verifying `< 4 mm` elastic drift (`< H/600`) and `< 0.5 mm` residual! |

> **Bridge to Series III:** The Flat-Pack Cell proved that *real gravity, analytical 7-DOF swivel-optimized IK, DFAA grasp verification, tool-access clearance gating, 60 Hz deterministic physics, edge-on seam metrology, and live disturbance recovery* work together seamlessly in browser-runnable TypeScript + Rapier3D. Series III scales that exact rigor from a single stationary benchtop robot to a **cooperative Coarse + Fine two-robot crew building a full freestanding room frame on a concrete slab**.

---

## References
1. Colonize Repository Implementation (Dec 2026): `src/flatpack/cabinetSpec.ts`, `kinematics.ts`, `collision.ts`, `physics.ts`, `simulation.ts`, and `tests/flatpack_cell.test.ts` (Commits `8425577`, `faf6b32`, `63cea0d`, `ebf8ccb`).
2. Series II Monographs [Vol. 02](02-manufacturing-ports-and-logistics.md) (NAAMS Fixtures, EOAT Quick-Changers & Marriage Stations), [Vol. 04](04-cross-domain-alignment-and-collective-architecture.md) (Six Pipeline Laws), and [Vol. 05](05-system-design-and-specifications.md) (`DEX-MEP` Specification & Three.js + Rapier3D Stack).
3. Kreutz-Delgado, K., Long, M., & Seraji, H. (1992). *Kinematic Analysis of 7-DOF Manipulators.* International Journal of Robotics Research, 11(5), 469–481 (Elbow swivel angle $\psi$ parameterization for SRS manipulators).
4. Hogan, N. (1985). *Impedance Control: An Approach to Manipulation.* ASME Journal of Dynamic Systems, Measurement, and Control, 107(1), 1–24.
5. Dimforge (2026). *Rapier3D Physics Engine Documentation — Sequential Impulse Constraint Solver & Fixed-Timestep Integration.*
