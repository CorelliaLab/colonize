# Monograph 03: Minute Details of Framing Crew Collaboration & Coarse-Fine Robotic Manipulation Mechanics

> **Series III · Volume 03** · **Domain:** Ethnography of Production Framing Crews, Multi-Agent Physical Coordination Primitives, Shared-Object Impedance Control & Dual-Robot Safety Protocols
>
> **Core Question:** When two or three skilled carpenters frame, raise, anchor, and plumb walls together almost wordlessly, what *minute* physical, sensory, and protocol-level micro-behaviors actually eliminate error — and what deep control architectures do they reveal for a Coarse + Fine robotic team?

---

## 1. Why Minute Crew Teamwork Matters More Than Raw Actuator Speed

Watch an amateur crew frame a wall versus a seasoned 2-to-3-person production crew (exemplified by master framer **Larry Haun's** classic *The Very Efficient Carpenter* workflow and modern panelized framing crews). The speed difference (`3–5×`) does **not** come from swinging hammers faster — it comes from eliminating **fight, hesitation, tolerance drift, and unsafe handoffs** through six tightly choreographed micro-behaviors.

Strikingly, every single one of those micro-behaviors exposes a classic failure mode in naive multi-robot simulations — and points straight to a concrete, mathematically crisp control primitive for our **Coarse (`ATLAS-FRAME`) + Fine (`DEX-FRAME`)** duo!

---

## 2. Six Micro-Behaviors of Real Framing Crews → Robotic Control Primitives

### 2.1 Asymmetric Role Specialization ("Feeder / Holder" vs. "Detailer / Shooter")
On a high-efficiency framing crew, workers never duplicate identical motions side-by-side in the same cramped footprint:
- **Role A (Heavy Mover / Holder / "Cut & Feed"):** Moves long `3.66 m` plates, heavy `25 kg` double `2×8` headers, and `100 kg` finished wall frames; holds components against reference stops; operates wall jacks / telehandler forks; pushes/pulls top plates during plumbing.
- **Role B (Layout / Alignment / "Shooter"):** Owns precision marks, tactile flush registration, structural screw/nail guns, rotary hammer-drill/anchor bolts, level/laser verification, and corner detail tie-ins.

**Robotic Insight:** This matches the natural mechanical asymmetry of **Coarse-Fine (Macro-Micro) robotics** — and also highlights the lesson from **ETH Zurich's *Spatial Timber Assemblies*** (*Thoma, Adel, Gramazio & Kohler, ROB|ARCH 2018 / DFAB HOUSE*): when two robots share a spatial timber build, assigning one robot heavy spatial positioning / holding and the other precision local joining/machining eliminates external scaffolding *only* when both share a continuously updated kinematic collision map and live workpiece state! (Notably, ETH's 2018 DFAB HOUSE still required **human workers to manually bolt the robot-positioned beams together** because fine bimanual bolting inside tight timber nodes remained unsolved — our Series III pairing of `ATLAS-FRAME` + a Flat-Pack-proven `DEX-FRAME` bimanual 7-DOF robot directly attacks that exact missing link!)

### 2.2 Gang-Plating & Cumulative Datum Layout (Zero Chain Drift)
Before assembling a wall flat on the ground, two carpenters clamp the bottom plate and lower top plate **side-by-side with ends flush** ("plating") and pull **one continuous tape** from the master corner (`0`, `16"`, `32"`, `48"`, ..., `144"`), squaring lines simultaneously across *both* boards (`X` = field stud, `K` = king, `J` = jack, `C` = cripple).
- **Why it works:** Even if a stud has slight thickness variance, both plates share the **exact same cumulative coordinate origin**, guaranteeing every stud stands dead parallel rather than fanning out like an accordion!
- **Robotic Translation:** Never position Stud $i$ relative to Stud $i-1$ (chain dimensioning). Both Coarse and Fine reference a **single shared wall datum frame** $\mathbf{T}_{\text{wall}}^{\text{world}}$ anchored to the flat apron's AprilTag/optical control monuments (extending `transformByLiveDatum()` from [Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md))!

### 2.3 Tactile "Thumb-Across-the-Joint" Flush Alignment & Compliant Axial Pre-Load
Watch a carpenter's non-dominant hand during flat wall assembly:
1. They never try to clamp a stud with 100% rigid force in all 6 axes while their partner shoots nails.
2. Instead, the holder's foot or palm pushes the stud **axially** tight into the plate (`~40–60 N` seating preload along the stud axis to close end-grain gaps), while **resting a thumb or fingertips directly across the exterior edge seam** between plate and stud — sensing face coplanarity to **`< 0.5 mm`** by pure touch!
3. The instant the holder feels zero step across the seam, they call *"Flush!"* (or simply freeze), and the shooter drives the two fasteners through the plate into the stud end.

**Why Naive Position-Controlled Robots Fail Here:** If Coarse holds a heavy `25 kg` double header in stiff 6-DOF position control while Fine pushes it flush against a king stud and drives a `SDWS` framing screw, a **`2 mm` calibration mismatch between the two robot bases** builds up **`> 800 N` of internal fighting force** — stripping threads, bending the frame, or faulting both robots' torque limits!

**Robotic Control Primitive — Orthogonal Hybrid Force/Impedance Partitioning:**
Decompose the `6-DOF` task frame at the mating joint into orthogonal **Coarse-controlled** and **Fine-controlled** subspaces using a diagonal selection matrix $\mathbf{S}$:
- Along the **seating normal** ($\hat{n}_{\text{seat}}$): Coarse applies a gentle **force-controlled seating preload** ($F_{\text{pre}} = 50\text{ N}$) pushing the stud/header snugly into the plate.
- Along **in-plane flush & orientation axes** ($\hat{t}_1, \hat{t}_2, \theta$): Coarse drops into **soft Cartesian compliance** ($K_{\text{trans}} = 120\text{ N/m}$, $K_{\text{rot}} = 25\text{ N·m/rad}$) so Fine's bimanual gripper + grazing **`EDGE_ON_WRIST_CAM`** can micro-adjust the joint to **`≤ 1.0 mm` flush** without fighting Coarse's actuators!
- Once Fine's edge-on camera locks `gap ≤ 1.0 mm`, Fine sends `LOCK_HOLD` → Coarse stiffens damping to resist screwdriving torque reaction → Fine drives the structural screws!

### 2.4 Shared-Object Lifting & Internal-Force Decoupling ($F = F_E + F_I$)
When two workers carry a heavy header or lift an assembled wall together, any mismatch in lift velocity or angle twists the frame into a corkscrew, popping fresh fasteners before the wall even reaches vertical.

In dual-manipulator cooperative control (*Ren, Liu et al., Robotics and Autonomous Systems 2016*; *NIST Multi-Robot Assembly Metrics*), forces applied at grasp points decompose cleanly via the **grasp matrix** $\mathbf{G} \in \mathbb{R}^{6 \times 12}$ into **external object-accelerating wrench** $\mathbf{F}_E$ and **internal squeeze/racking forces** $\mathbf{F}_I$ lying in the null space of $\mathbf{G}$:

$$\mathbf{F} = \mathbf{F}_E + \mathbf{F}_I, \qquad \mathbf{G}\,\mathbf{F}_I = \mathbf{0}$$

- During **collaborative ground placement of long plates/headers**, Coarse acts as the **trajectory leader** carrying `80–90%` of gravitational mass while Fine acts as a **compliant follower** regulating zero unwanted internal bending torque ($\mathbf{F}_I \to \mathbf{0}$ except a controlled clamping compression) and performing the final `±1 mm` end-seat alignment!
- During **whole-wall `0° → 90°` tilt-up erection**, rather than forcing the lightweight Fine robot (`2 × 12 kg` arms) to share a `100 kg` lift, **Coarse assumes 100% single-owner lift authority** via its balanced 2-point spreader beam while Fine stays completely clear of the `2.44 m` **Fall Zone** — directly honoring real OSHA/carpentry wall-raising safety discipline!

### 2.5 The 4-Phase "Zero-Drop" Force-Transfer Handoff Protocol
Watch the single most safety-critical moment in framing: **standing Wall 1 up on the concrete slab and letting go.** Human crews NEVER release a standing wall on a blind countdown! Listen to their real-time dialogue:
- *"On the line? Check bottom!"* → Spotter verifies sole plate kisses the chalk line (`≤ 2 mm`).
- *"Hold steady — shooting anchors & brace on!"* → Shooter drives concrete anchor bolts and locks the `45°` temporary kicker brace.
- *"Brace is on — ease off slow... you good?"* → Holders gradually relax push force while watching the plumb level for creep.
- *"Solid — clear!"* → Holders step back completely only after zero drift is confirmed!

Translating this human safety ritual into a formal **4-Phase Deterministic Robotic State Machine** guarantees zero dropped walls in Rapier3D physics:

```mermaid
flowchart TD
    S0(["Tilt-Up Seated on Printed Chalk Line"]) --> S1["1. ACTIVE_SUPPORT · ATLAS holds 100% load (plumb <= 0.2 deg)"]
    S1 -->|"DEX verifies base line <= 2 mm"| S2["2. COMPLIANT_ENGAGE · DEX drills 1/2 in slab anchors (55 N·m) + locks 2x kickers"]
    S2 -->|"All anchors seated & kickers locked"| S3["3. GRADUAL_TRANSFER · ATLAS ramps hold 100% -> 25% -> 0% over 0.6 s"]
    S3 -->|"Laser plumb drift <= 0.25 deg"| S4(["4. VERIFIED_RELEASE · ATLAS unclamps spreader & retreats clear"])
    S3 -->|"Drift > 0.25 deg or anchor slip!"| F1["RE_ENGAGE_FAULT · ATLAS snaps back to 100% hold immediately"]
    F1 -->|"DEX diagnoses & re-torques loose anchor"| S2
```

**Why Stage 3 (`GRADUAL_TRANSFER` / "Test Release") Is Genius:** If a slab anchor bolt failed to engage concrete or a temporary kicker brace latch didn't seat (an explicit **Fault Injection Ablation** we will build into our Series III demo!), Coarse detects the `> 0.25°` micro-tilt *while still holding the wall inside its grapple* at `25%` load — immediately re-clamping to `100%` before the `100 kg` wall can ever tip over!

### 2.6 The "Persuader & Shooter" Plumb-and-Line Micro-Servo
When tying all four standing walls together at the California corners and double top plates, real framing rarely drops together with zero gap — one wall top plate might lean `4 mm` outward or bow `3 mm` off the stringline.

Human crews execute a classic asymmetric micro-loop:
1. Carpenter A places a **level / stringline gauge block** on the corner and calls *"Give me a quarter-inch in!"*
2. Carpenter B applies steady force with a **push-pull turnbuckle pipe brace** (or sledge tap on a scrap `2×4` "persuader" block) until Carpenter A calls *"Right there — HOLD!"*
3. Carpenter A immediately drives the corner & double-top-plate structural screws while Carpenter B holds zero-velocity lock.

**Robotic Translation:** During Phase 6 (4-Wall Corner & Double-Top-Plate Tie-In), if Fine's stereo/laser metrology measures a corner gap `> 1.5 mm` or out-of-plumb error `> 2.5 mm`, **Coarse engages its compliant push/pull pad at the top plate as a closed-loop velocity/admittance "Persuader"**:
$$v_{\text{coarse}} = K_p \, e_{\text{plumb}} - K_d \, \dot{e}_{\text{plumb}}, \qquad |F_{\text{push}}| \le 250\text{ N}$$
closing the corner seam smoothly to **`≤ 1.0 mm`** and locking hold while Fine's bimanual 7-DOF arms verify the seam edge-on and drive the `6` vertical corner screws and `4` double-top-plate lap screws!

---

## 3. Dual-Robot Workspace Deconfliction & Line-of-Fire Safety

Operating two multi-DOF robots around the same `3.66 × 3.05 m` room frame introduces three spatial safety invariants beyond our single-robot flat-pack cell ([Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)):

1. **Swept Fall-Zone Exclusion (`R = H + 0.6 m = 3.04 m`):** During any `0° → 90°` wall lift or transit maneuver by `ATLAS-FRAME`, `DEX-FRAME` must park outside the swept footprint/fall arc of the suspended `100 kg` wall.
2. **Fastener Exit-Cone Safety Cylinder:** Whenever `DEX-FRAME` drives a `3-1/2"` (`89 mm`) structural framing screw or `6"` concrete anchor bolt, a `Ø120 mm × 250 mm` exclusion cone along the fastener exit axis is locked in the shared collision scene so neither `ATLAS-FRAME`'s grapple pads nor `DEX-FRAME`'s holding hand can cross the line of fire.
3. **Continuous Inter-Robot Capsule-vs-Capsule & Boom-vs-Frame Monitoring:** Extending `collision.ts` from Series II Vol. 06 to evaluate **every link of `ATLAS-FRAME` (base, slewing turret, main boom, stick boom, spreader beam) × every link of `DEX-FRAME` (mobile base, vertical mast, torso, left/right 7-DOF arms, active EOAT) × every timber member & slab obstacle** at `60 Hz`, maintaining strictly **`0` illegal clipping violations (`clearance ≥ -2.0 mm`)** across the entire multi-robot build!

---

## 4. Summary Synthesis: Human Crew → Coarse-Fine Robotic Protocol Table

| Human Framing Crew Micro-Behavior | Hidden Engineering Problem Solved | Coarse (`ATLAS-FRAME`) Ownership | Fine (`DEX-FRAME`) Ownership | Shared Protocol / Sensor Trigger |
|---|---|---|---|---|
| **Gang-Plating & Cumulative Tape** | Eliminates compounding stud spacing drift | Delivers full-length plates to apron datum stops | Registers plate AprilTags & locks shared $\mathbf{T}_{\text{wall}}$ | Shared live datum transform (`transformByLiveDatum`) |
| **Thumb-Across-Joint Hold & Shoot** | Eliminates `> 1 mm` face steps without fighting partner | Applies `50 N` axial preload + soft lateral compliance | Edge-on wrist-cam checks `≤ 1.0 mm` flush; drives `SDWS` screws | `SEAM_FLUSH_LOCK → DRIVE_COMPLETE` |
| **Balanced Wall Lift + Spotter** | Prevents slab kick-out ($\mu > 0.354$) & fall-zone accidents | 2-point balanced spreader lift (`COM_x`-matched) & `90°` tilt | Stays strictly clear of `3.04 m` swept fall zone | `FALL_ZONE_CLEAR → WALL_SEATED_PLUMB` |
| **Brace-On / Gradual Let-Go** | Prevents wall topple if anchor/brace fails | Ramps hold force `100% → 25% → 0%` with tilt watchdog | Drills & torques `1/2"` slab anchors + locks `2×` kicker braces | 4-Phase Zero-Drop Handoff (`Δθ ≤ 0.25°`) |
| **Persuader & Shooter Plumb-Line** | Closes real `3–6 mm` framing gaps at corners | Admittance micro-nudges top plate (`≤ 250 N`) | Stereo/laser plumb check + vertical corner & top-plate screws | Closed-loop visual-force servo (`gap ≤ 1.0 mm`) |
| **Foreman Push / Shake Check** | Confirms closed box rigidity before roof/MEP | `600 N` lateral proof-load push along `+X` & `+Z` | Records live optical drift, corner seam, & anchor slip | `δ_peak ≤ 4.0 mm` & `δ_res ≤ 0.5 mm` → **CERTIFIED** |

---

## References
1. Haun, L. (1998). *The Very Efficient Carpenter: Basic Framing for Residential Construction* (Taunton Press).
2. Thoma, A., Adel, A., Helmreich, M., Wehrle, T., Gramazio, F., & Kohler, M. (2018). *Robotic Fabrication of Bespoke Timber Frame Modules.* In *Robotic Fabrication in Architecture, Art and Design (ROB|ARCH 2018)*, ETH Zurich NCCR Digital Fabrication / DFAB HOUSE.
3. Adel, A. (2020). *Computational Design for Cooperative Robotic Assembly of Nonstandard Timber Frame Buildings.* PhD Thesis, ETH Zurich.
4. Ren, Y., Liu, Y., Jin, M., & Liu, H. (2016). *Biomimetic Object Impedance Control for Dual-Arm Cooperative 7-DOF Manipulators.* Robotics and Autonomous Systems, 75, 273–287.
5. Marvel, J. A., & Bostelman, R. (NIST). *Multi-Robot Assembly Strategies and Metrics.* NIST Publication `919247`.
6. Colonize [Series II Vol. 04](../v2-collective/04-cross-domain-alignment-and-collective-architecture.md) & [Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md).
