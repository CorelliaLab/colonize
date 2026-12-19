# Monograph 10: Cranes, Hanging Rigs & Mobile Cable-Driven Swarms

> **Series:** Colonize Research Monographs (Part III: Elevation Paradigms) · **Core Question:** Instead of moving the building or forcing ground rovers to climb walls, how do we pair flat-rolling transport rovers with **robotic cranes, cable-suspended hanging rigs, or collaborative winch-rover cranes** — and what control & stability laws govern them?

---

## 1. Heterogeneous Division of Labor: Decoupling Transport From Elevation

In biological colonies (e.g., *Atta* leafcutter ants, *Pheidole* soldier/minor castes) and every human construction site on Earth, **horizontal material transport** and **vertical structural placement** are almost never performed by the exact same body morphology:

- **Horizontal Transport ("Ant" Shuttle Rovers):** Needs speed, low center of gravity, rugged flat-ground wheels, long range, and low unit cost so many units operate in parallel across rough regolith.
- **Vertical Elevation ("Crane" / "Spider" Lifters):** Needs tall vertical reach, static anti-tipping stiffness, millimeter placement precision, and high payload-to-actuator-mass ratio — none of which benefit from driving kilometers across a quarry.

When you decouple these two jobs into a **heterogeneous swarm**, every flat-rolling rover stays simple, low-slung, and fast, while vertical elevation is handled by one of four proven robotic families:

```mermaid
flowchart TD
    HET["Heterogeneous Ground + Elevation Swarm"] --> R["1. Rigid Robotic Cranes & Booms (NASA LSMS, Tower Crane, Hadrian X, ICON Phoenix)"]
    HET --> C["2. Fixed / Rim-Anchored Hanging CDPRs (NIST RoboCrane, CaRLO Masonry, CoGiRo, Hangprinter)"]
    HET --> M["3. Mobile Cable-Driven Swarms — M-CDPRs (Rolling Winch Rovers Forming a Relocatable Sky-Crane)"]
    HET --> O["4. Compact Hybrid Lifters (Scissor-Mast Rovers, Guyed Gin-Poles, NASA ATHLETE, Tandem Lifts)"]
```

---

## 2. Family 1: Rigid Robotic Cranes & Articulated Surface Manipulators

### 2.1 NASA LSMS (Lightweight Surface Manipulation System) & LANDO
The single most extensively studied space-surface crane is NASA Langley Research Center's **Lightweight Surface Manipulation System (LSMS)** — originally designed for the Constellation lunar outpost (`2007`) and actively modernized under NASA STMD's **LANDO** (*LSMS AutoNomy capabilities Development for surface Operations and construction*, `2022–2026`) and Virginia Tech's FASER Lab (`Martin, Bisio, Chapin & Komendera, AIAA 2022-4370`):

- **Architecture:** A slender, cable-stayed lightweight composite truss arm modeled directly after terrestrial cranes. Tension tendons run over a kingpost mast to take bending moments in pure tension, slashing arm structural mass compared to serial hydraulic or harmonic-drive arms like Canadarm2.
- **Scalability:** Proven across multiple payload classes — from the CLPS-sized **`LSMS-L35`** (`35 kg` wrist lift capacity on the lunar surface) up to the full-scale FASER Lab COTS prototype (`400 kg` manipulator mass lifting `200 kg` at a **`7 m` horizontal reach**!).
- **Quick-Change Tooling:** Demonstrated lifting mini-habitats at the elbow, scooping regolith, forklifting pallets, and guiding precision welding end-effectors.

### 2.2 The Lunar Counterweight & Dynamic Tipping Trap
Rigid cranes expose a subtle, often-overlooked planetary physics trap highlighted directly by both Virginia Tech's FASER Lab LSMS study (`AIAA 2022-4370`) and NASA JSC/JPL's 90-ton habitat offloading trade study (`Howard & Howe, AIAA ASCEND 2023`):

1. **Static Base-Mass Penalty:** In the FASER Lab testbed, preventing the `400 kg` LSMS from tipping while holding `200 kg` at a `7 m` moment arm required a **`1,490 kg` steel "starbase"** (`3.7×` heavier than the crane itself!).
2. **Low-Gravity Inertial Amplification:** On the Moon ($g_M = 1.62\text{ m/s}^2 = 0.165 \, g_E$), the static overturning torque of a hanging brick drops $6\times$, **and the crane base's stabilizing gravity torque also drops $6\times$** — *but horizontal inertial slewing and braking forces ($F_{\text{inert}} = m_{\text{load}} a$) do NOT shrink at all!* The tipping safety condition for a crane of base mass $M_b$ and outrigger half-span $r_{\text{out}}$ slewing/braking payload $m_p$ at height $h$ and reach $R$ is:

$$M_b \, g \, r_{\text{out}} \;>\; m_p \, g \, R \;+\; m_p \, a_{\text{horiz}} \, h$$

Because the left-hand stabilizing term scales with $g$ while the inertial term $m_p a_{\text{horiz}} h$ is independent of $g$, **a crane accelerating at the same speed tips over $6\times$ more easily on the Moon than on Earth!**

**Space-Proven Mitigations:**
- **In-Situ Regolith Ballast Counterweights:** Do not launch dead counterweight mass from Earth! Launch a lightweight fabric/frame counterweight hopper and have flat-rolling excavation rovers fill it with local lunar regolith before lifting begins (exactly as proposed in Howard & Howe, `2023`, where a rover fills a Starship fairing nosecone with regolith to ballast dual jib cranes).
- **Slew-Rate & Input-Shaped Acceleration Limits:** Cap boom horizontal acceleration $a_{\text{horiz}} \le 0.05 \, g_M$ and apply anti-sway command shaping (Section 6.1).
- **Helical Ground Anchors / Guy-Lines:** Anchor crane outriggers directly into regolith or tie back to perimeter anchor rovers.

### 2.3 Terrestrial Robotic Boom Cranes: FBR Hadrian X & ICON Phoenix
Two flagship commercial construction machines validate the rigid-boom crane paradigm for real masonry and domes:

| System | Organization | Reach & Height | Payload / Rate | Key Enabling Control Technology |
|---|---|---|---|---|
| **Hadrian X** (Next-Gen) | FBR Limited (Australia) | **`32 m` telescopic boom** (3-story walls straight from street) | Up to `45 kg` blocks (`600×400×300 mm`), **`300–500 blocks/hr`** (`~70–120 m²/hr`), adhesive bonded | **Dynamic Stabilization Technology (DST):** High-rate real-time optical + inertial active tip servoing cancels wind, boom flex, and chassis vibration down to millimeter block placement |
| **Phoenix** (2024) | ICON (Austin, TX) | **`70 ft` (`~21 m`) crane mast** printing enclosed domes up to **`27 ft` (`8.2 m`) tall** | Continuous low-carbon cementitious extrusion (`Lavacrete`) | **Gyro-stabilized printing nozzle** hung from a demountable articulated crane arm — explicitly replaced ICON's ground-bound Vulcan gantry to unlock multi-story roofs & domes |

**Key Lesson for Colonize:** On a single compact build site, **1 lightweight slewing tower/boom crane + 4–6 flat-rolling shuttle rovers** is extraordinarily practical, mechanically intuitive, and requires *zero* climbing ramps — every shuttle rover simply drops bricks onto a fixed **Crane Pickup Pad** within the crane's inner radius!

---

## 3. Family 2: Hanging Rigs & Cable-Driven Parallel Robots (CDPRs)

Why build a massive rigid steel boom that fights bending moments along its entire length when **tension cables carry enormous loads at a tiny fraction of the mass**?

A **Cable-Driven Parallel Robot (CDPR)** suspends a lightweight end-effector platform (a brick gripper or extrusion head) from `4` to `8` motorized cable winches positioned around the upper perimeter of the workspace. Because all motors sit stationary on the anchors or ground, the moving carriage weighs only a few kilograms — enabling huge workspaces, rapid motion, and exceptional payload-to-structure mass ratios.

### 3.1 Landmark Systems From the Literature

1. **NIST RoboCrane (Albus, Bostelman & Dagalakis, *J. Robotic Systems* 1993; Bostelman et al. 1994, 1996):**
   - The foundational 6-cable, **6-DOF inverted Stewart-platform crane** (`662+` citations). Built in `2 m` and `6 m` prototypes — with the `2 m` tripod-mounted version explicitly exhibited at the **`1992` Lunar Rover Expo** as a lightweight lunar construction manipulator!
   - **Why 6 angled cables beat a 1-cable crane:** A single vertical hoist rope cannot resist horizontal forces or twisting torques (the payload swings and spins freely). In RoboCrane, **6 cables arranged in 3 triangular pairs** constrain all 6 degrees of freedom ($x, y, z, \text{roll}, \text{pitch}, \text{yaw}$) under gravity tension, providing high lateral stiffness to push, torque, and seat interlocking masonry blocks precisely!
2. **CaRLO — Cable-Driven Automated Masonry Robot (Bruckmann & Boumann, Univ. Duisburg-Essen, 2021–2026):**
   - Purpose-built **8-cable suspended CDPR** mounted on modular aluminum trusses specifically for **on-site robotic bricklaying**!
   - **Verified Specs:** Workspace of **`9 m × 6 m × 3 m`**, lifting **`100 kg` bricks** across the entire workspace (and up to **`350 kg`** in the central core), placing sand-lime blocks with automated thin-bed mortar to millimeter accuracy using direct position tracking (`ASCE J. Computing in Civil Eng.`, `MDPI Buildings 2026`).
3. **CoGiRo & CAROCA (Gouttefarde, Caro et al., LIRMM / Tecnalia / IRT Jules Verne):**
   - **`CoGiRo`:** Large-scale `8`-cable industrial suspended CDPR spanning **`15 m × 11 m × 6 m`** using a **crossed-cable geometry** that dramatically boosts rotational stiffness and workspace volume.
   - **`CAROCA`:** Reconfigurable CDPR (`400 kg` payload) whose cable exit pulleys relocate dynamically to avoid cable-to-structure collisions in cluttered build zones.
4. **Hangprinter & Maslow 4 (Open-Source Frameless Cable Robots):**
   - **Hangprinter** (Torbjørn Ludvigsen, `tobbelobb/hangprinter`, GPL-2.0): Proves a room-scale cable robot requires **zero rigid gantry frame** — using `4` motorized winch axes (`A, B, C` floor anchors + `D` overhead anchor with doubled parallel lines to lock platform orientation) and braided Dyneema line costing under `$300` total! Supported directly in `Klipper3d/klipper` (`klippy/kinematics/winch.py`) and RepRapFirmware.
   - **Maslow 4** (`MaslowCNC/Maslow_4`, FluidNC on ESP32): `4`-belt tensioned cable CNC that self-calibrates anchor geometry automatically via stepper current / tension sensing.
5. **Crater-Rim Hanging Rig (Zero-Tower Lunar Topography!):**
   - Inspired by NASA JPL's **Lunar Crater Radio Telescope (LCRT)** (`Bandyopadhyay et al., 2021`; `Culbertson & Bandyopadhyay, IEEE Aerospace 2022`) — where tethered **DuAxel** rovers anchor on a crater rim to suspend a `1 km` parabolic dish — and DLR's `2022` Mt. Etna lunar-analog field campaign (`150 m × 30 m` Cisternazza crater):
   - Instead of hauling tall metal crane towers to the Moon, drive `3–4` compact winch-anchor rovers onto the **natural raised rim of a small `10–25 m` lunar crater or excavated pit**. String `6–8` Dyneema/Vectran cables across the crater rim to a central RoboCrane gripper! The natural lunar topography provides the overhead elevation **at zero launch mass!**

### 3.2 Cable-Robot Statics: The Wrench-Closure & Positive-Tension Law
Unlike rigid links, **cables can only pull, never push ($t_i > 0$)**. For a hanging platform at pose $\mathbf{x} \in SE(3)$ suspended by $m$ cables with unit direction vectors $\mathbf{u}_i$ (pointing from platform attachment point $\mathbf{b}_i$ toward anchor $\mathbf{a}_i$) and cable tensions $\mathbf{t} = [t_1, \dots, t_m]^T$, static equilibrium requires:

$$\mathbf{W}(\mathbf{x}) \, \mathbf{t} + \mathbf{f}_{\text{ext}} = \mathbf{0}, \qquad \mathbf{W}(\mathbf{x}) = \begin{bmatrix} \mathbf{u}_1 & \cdots & \mathbf{u}_m \\ \mathbf{b}_1 \times \mathbf{u}_1 & \cdots & \mathbf{b}_m \times \mathbf{u}_m \end{bmatrix} \in \mathbb{R}^{6 \times m}$$

subject to strictly positive bounded tensions:

$$0 < t_{\min} \le t_i \le t_{\max} \quad \forall i \in \{1, \dots, m\}$$

**Three Direct Design Consequences:**
1. **Gravity as the Virtual 7th Cable:** In a *suspended* CDPR (all anchors above the platform), gravity pulls downward ($f_z = -m g$), allowing `6` cables (`RoboCrane`) or `8` cables (`CaRLO` / `CoGiRo`) to maintain full 6-DOF tension without lower ground tie-down wires getting tangled in the growing walls!
2. **Stiffness Scaling on the Moon:** Because suspended CDPR restoring stiffness is proportional to cable tension $t_i \propto m g$, lunar $1/6g$ reduces passive gravity tension by $6\times$. *Design fix:* Use an **8-cable crossed layout (`CoGiRo` / `CaRLO` topology)** or add a lightweight **4-corner pre-tensioned guide frame** so internal opposing cable tensions remain high even in `1/6g`!
3. **Top-Clearance Cones (The "Pyramidal Ceiling"):** As the gripper rises close to anchor height $H_{\text{anchor}}$, cable elevation angles $\beta_i$ become shallow, causing horizontal tensions to spike as $T \propto \frac{mg}{\sin\beta_i}$. Rule of thumb: place overhead anchors at least **$1.6\times$ to $2.0\times$ the finished building height** (`H_anchor >= 1.8 H_vault`).

---

## 4. Family 3: Mobile Cable-Driven Parallel Robots (M-CDPRs) — *"The Swarm IS the Crane!"*

What happens if you combine **ground-rolling rovers** with **hanging cable-driven parallel robots** — removing the fixed gantry tower altogether?

You get a **Mobile Cable-Driven Parallel Robot (M-CDPR)**, rigorously formalized by **Tahir Rasheed, Philip Long & Stéphane Caro (*ASME Journal of Mechanisms and Robotics*, 12(3), 2020, LS2N Nantes)**:

> **`p = 3` or `4` ground-rolling winch rovers** drive into formation around the target build site, erect compact lightweight mast poles (or park on raised crater rims/berms), brake their wheels, and collaboratively operate `m = 6–8` winched cables attached to a shared hanging brick-gripper carriage!

```mermaid
flowchart LR
    subgraph Perimeter["Perimeter Winch Rovers (3-4 Rolling Bases)"]
        W1["Winch Rover 1 (North-West Anchor + Mast)"]
        W2["Winch Rover 2 (North-East Anchor + Mast)"]
        W3["Winch Rover 3 (South-East Anchor + Mast)"]
        W4["Winch Rover 4 (South-West Anchor + Mast)"]
    end

    subgraph Sky["Suspended 6-DOF End-Effector"]
        EE["Lightweight Cable-Suspended Brick Gripper (Zero Boom Mass!)"]
    end

    subgraph Ground["Flat-Rolling Shuttle Swarm (z = 0)"]
        S1["Shuttle Rover A (Forage -> Transfer Pad)"]
        S2["Shuttle Rover B (Forage -> Transfer Pad)"]
        S3["Shuttle Rover C (Forage -> Transfer Pad)"]
        PAD["Stigmergic Brick Transfer Pad (z = 0)"]
    end

    W1 & W2 & W3 & W4 -- "6-8 Tension Cables (Rapier RopeJoint)" --> EE
    S1 & S2 & S3 --> PAD
    PAD -- "Pickup & 6-DOF Placement Over Vault" --> EE
```

### 4.1 Why M-CDPRs Are a Breakthrough for Autonomous Planetary Swarms
1. **Zero Fixed Infrastructure to Leave Behind:** Once Vault #1 is finished, the `4` winch rovers lower the gripper onto a flatbed rover, stow their masts, and roll `30 m` away to build Vault #2 — scaling from a single vault to an entire multi-room lunar base with the exact same hardware!
2. **Dynamic Cable-Collision Avoidance:** In a fixed CDPR, tall walls eventually snag taut cables. In an M-CDPR, winch rovers can reposition laterally around the perimeter between tiers to keep every cable clear of completed masonry!
3. **True Swarm Fault Tolerance:** Unlike a single tower crane (a catastrophic single point of failure), if one winch rover fails, a spare rolling rover drives to the anchor point, autonomously couples the tether (validated in the field by DLR's `2022–2024` Mt. Etna multi-rover winch hooking campaign!), and continues construction.
4. **Pure Flat-Ground Locomotion for EVERY Robot:** Neither the perimeter winch rovers nor the foraging shuttle rovers *ever* climb a brick or mount a ramp!

### 4.2 The Coupled Mobile-Base Equilibrium Law (Rasheed, Long & Caro, 2020)
Rasheed, Long & Caro proved the defining theoretical difference between a fixed CDPR and an M-CDPR: **the Wrench-Feasible Workspace (WFW) depends not only on cable tension bounds $[t_{\min}, t_{\max}]$, but simultaneously on the static no-slip and no-tip equilibrium of every mobile rover base!**

For mobile anchor rover $k$ (mass $m_k$, wheelbase $b_k$, mast pulley height $h_k$, ground friction $\mu_{\text{soil}}$) experiencing net cable tension components $(T_{k,\parallel}, T_{k,\perp})$ pulling inward and upward:

1. **No-Sliding (Traction) Condition:**
   $$T_{k,\parallel} \;\le\; \mu_{\text{soil}} \left( m_k g - T_{k,\perp} \right)$$
2. **No-Tipping (Overturning) Condition:**
   $$T_{k,\parallel} \, h_k \;+\; T_{k,\perp} \, \frac{b_k}{2} \;\le\; m_k g \, \frac{b_k}{2}$$

**Practical Mechanical Design Rule (Solving Both Equations Simultaneously):**
- Notice that any upward pull $T_{k,\perp} > 0$ *reduces* normal wheel force! Because the anchor mast pulley is *higher* than the suspended gripper, the cable actually pulls **downward** on the mast pulley ($T_{k,\perp} < 0$, *increasing* wheel normal force and traction!!).
- The main risk is **inward tipping torque $T_{k,\parallel} \, h_k$**. Placing a single lightweight telescoping **forward diagonal strut (outrigger foot)** aimed directly toward the build center cancels the overturning moment almost completely, letting a `15 kg` rover (or `1.5 kg` tabletop rover!) stably anchor `2×–4×` its own payload rating!

---

## 5. Family 4: Other Compelling Swarm Elevation Concepts

Beyond rigid cranes, fixed CDPRs, and M-CDPRs, three additional mechanisms from robotics and civil engineering deserve inclusion in the Colonize design space:

| Mechanism | Reference / Precedent | How It Works | Sweet Spot & Limit |
|---|---|---|---|
| **Scissor-Lift / Telescopic-Mast Rover** | Commercial `WLTR` mobile masonry robot; Missouri S&T scissor-lift surveying platform (*Cambridge Construction Robots*, Ch. 2) | A flat-rolling rover carries an integrated vertical scissor-lift or linear rail mast that elevates its own gripper straight up to height $H$ | Clean, zero-cable, fully decentralized (`N` robots work anywhere simultaneously); best up to `2–4×` chassis width (`~0.5–2.5 m`) before tip-over requires outriggers |
| **NASA JPL ATHLETE (Wheel-on-Limb)** | Wilcox et al. (*IEEE Aerospace 2008*); `gkjohnson/urdf-loaders` open URDF | `6` articulated `6-DOF` legs with wheels at the feet: rolls fast on flat ground, walks over boulders, and lifts limbs as built-in cranes/jacks | Ultimate versatility (`~25%` lighter than an extreme-terrain wheeled base), but `36` actuators make tabletop/swarm replication costly |
| **Rover-Guyed Gin-Pole (Self-Erecting Mast)** | Classical rigging + multi-rover tethering | One ultra-light vertical aluminum/carbon tube (`< 2%` of crane mass) stands near the vault center, held upright solely by `3` guy cables anchored to `3` flat-rolling rovers; a simple 1-DOF pulley trolley + rotating jib lifts bricks straight up the pole | Eliminates massive base counterweights (`< 10%` of LSMS starbase mass!) while staying simpler to control than a 6-cable CDPR |
| **Cooperative Tandem-Lift Rovers** | Multi-robot compliant beam transport literature | Two rolling rovers synchronously hold opposite ends of a long lintel, truss beam, or pre-fab arch rib and elevate it together | Ideal for long roof beams/trusses that exceed a single rover's footprint; requires tight inter-rover force/velocity compliance |

---

## 6. Control & Swarm Coordination Essentials for Cranes & Hanging Rigs

### 6.1 Eliminating Pendulum Sway: Singer-Seering Input Shaping (ZV / ZVD)
Any single-cable tower crane or lightly tensioned hanging rig behaves like a lightly damped pendulum with natural frequency:

$$\omega_n = \sqrt{\frac{g}{L}}, \qquad T_{\text{swing}} = 2\pi \sqrt{\frac{L}{g}}$$

**The Lunar Vacuum Sway Surprise:** For a `4.0 m` hoist cable, swing period is `4.0 s` on Earth — but **`9.9 s` on the Moon** (`2.46×` slower!), and in hard lunar vacuum there is **zero air drag** to damp out residual swing! Left uncompensated, a suspended basalt brick swings back and forth for minutes, making precision seating impossible.

**The Cleanest Solution in Control Theory — Input Shaping (`Singer & Seering, 1990`; `Singhose, 2009`):**
Instead of relying on fragile swing-angle cameras, **Input Shaping** convolves every crane slew/trolley acceleration command with a tiny sequence of timed impulses so the oscillation induced by impulse #2 destructively cancels impulse #1:

- **Zero-Vibration (ZV) Shaper** (2 impulses, delay $= 0.5 \, T_{\text{swing}}$):
  $$A_1 = \frac{1}{1 + K}, \quad A_2 = \frac{K}{1 + K}, \quad t_1 = 0, \quad t_2 = \frac{\pi}{\omega_d}, \quad K = \exp\!\left(\frac{-\zeta \pi}{\sqrt{1 - \zeta^2}}\right)$$
- **Zero-Vibration-Derivative (ZVD) Shaper** (3 impulses, delay $= 1.0 \, T_{\text{swing}}$, robust to $\pm 20\%$ cable-length / hoisting error!):
  $$A_1 = \frac{1}{(1+K)^2}, \quad A_2 = \frac{2K}{(1+K)^2}, \quad A_3 = \frac{K^2}{(1+K)^2}, \quad t = \left[0,\; \frac{\pi}{\omega_d},\; \frac{2\pi}{\omega_d}\right]$$

**Why We Love This for Colonize:** Input shaping cuts residual crane sway by **`> 95%`** in open-loop with **zero extra sensors**, takes `< 30` lines of TypeScript (matching `Klipper3d/klipper/klippy/extras/shaper_defs.py`), and makes an *incredible* one-click **Ablation Toggle** in our Three.js + Rapier3D simulator (`Anti-Sway: OFF` visibly swings bricks wildly and knocks over walls; `Anti-Sway: ZVD` parks the suspended brick dead-still right into its interlocking socket!).

### 6.2 Coordinating Flat-Rolling Rovers With Cranes / CDPRs
How does a decentralized swarm coordinate with a crane or hanging rig without turning the whole project into a brittle centralized factory script?

1. **Tier 1 — Pure Stigmergic Buffer Pad (Zero Radio Needed!):**
   - Place a physical **Transfer Pad** (`2–4` brick slots) inside the crane/CDPR's pickup zone.
   - Flat-rolling "Ant" rovers use our exact biological **Response-Threshold Foraging** (Monograph `01` & `04`): empty slots on the Transfer Pad emit a strong local demand stimulus (visible AprilTag / optical flag / short-range beacon), pulling idle rovers to haul bricks from the quarry and drop them on the pad.
   - The crane/CDPR simply watches the Transfer Pad: whenever a brick sits on the pad, the crane picks it up and places it at the next structurally ready slot in the precedence DAG!
   - **Zero central dispatcher required** — add or disable shuttle rovers mid-build and the buffer absorbs rate mismatches automatically!
2. **Tier 2 — Decentralized Heterogeneous Auctions (MIT CBBA — Choi, Brunet & How, *IEEE Trans. Robotics* 2009):**
   - When multiple cranes, M-CDPR winch teams, and rolling shuttles must dynamically divide roles across a larger multi-vault base, MIT's **Consensus-Based Bundle Algorithm (CBBA)** runs a two-phase decentralized loop (*Bundle Construction* + *Local Neighbor Consensus*). Each heterogeneous robot bids on tasks matching its physical capability mask (`CAN_ROLL`, `CAN_WINCH`, `CAN_LIFT`), converging in polynomial time with provable conflict-free guarantees even under intermittent local gossip links!

---

## 7. References

1. **Albus, J. S., Bostelman, R. V., & Dagalakis, N. G. (1993).** *The NIST ROBOCRANE.* Journal of Robotic Systems (J. Field Robotics), 10(5), 709–724 (`662+` citations); and Bostelman et al. (1994, 1996), *Applications of the NIST RoboCrane* / *A Stewart Platform Lunar Rover*.
2. **Martin, J. R., Bisio, D. R., Chapin, W. D., & Komendera, E. E. (2022).** *Development of a Commercialized Lightweight Surface Manipulation System (LSMS) for Autonomous Operations.* AIAA ASCEND / `DOI: 10.2514/6.2022-4370` (FASER Lab Virginia Tech & NASA Langley LSMS heritage, plus NASA STMD **LANDO** `LSMS-L35` autonomy framework).
3. **Rasheed, T., Long, P., & Caro, S. (2020).** *Wrench-Feasible Workspace of Mobile Cable-Driven Parallel Robots.* ASME Journal of Mechanisms and Robotics, 12(3), 031009 (LS2N Nantes — formalizes M-CDPR coupled platform + mobile-base static equilibrium).
4. **Bruckmann, T., & Boumann, R. (2021).** *Simulation and Optimization of Automated Masonry Construction Using Cable Robots.* Advanced Engineering Informatics (Univ. Duisburg-Essen **CaRLO** `9 m × 6 m × 3 m`, `100–350 kg` masonry CDPR; updated quality-control analysis in *MDPI Buildings*, 16(22), 2026).
5. **Gouttefarde, M., Lamaury, J., Reichert, C., & Bruckmann, T. (2015–2018).** *CoGiRo* (`15 m × 11 m × 6 m`) and *CAROCA* (`400 kg`) Suspended & Reconfigurable Cable-Driven Parallel Robots (LIRMM / Tecnalia / IRT Jules Verne).
6. **Wilcox, B. H., Litwin, T., Biesiadecki, J., et al. (2007–2008).** *ATHLETE: A Cargo Handling and Manipulation Robot for the Moon.* Journal of Field Robotics / IEEE Aerospace Conference (NASA JPL).
7. **Howard, R. L., Jr., & Howe, A. S. (2023).** *Options for Offloading a 90-Ton Common Habitat from its Lander on the Surface of Mars.* AIAA ASCEND 2023 / NASA NTRS `20220010430` (in-situ regolith counterweight ballasting for planetary cranes).
8. **Bandyopadhyay, S., et al. (2021–2022) & Culbertson, P., & Bandyopadhyay, S. (2022).** *Conceptual Design & Multi-Robot Assembly Scheduling for the Lunar Crater Radio Telescope (LCRT).* IEEE Aerospace Conference (NASA JPL / Stanford — crater-rim anchored tethered DuAxel rovers) & DLR Mt. Etna tethered crater-exploration campaign (`2024`, `elib.dlr.de/204330`).
9. **Singer, N. C., & Seering, W. P. (1990).** *Preshaping Command Inputs to Reduce System Vibration.* ASME Journal of Dynamic Systems, Measurement, and Control, 112(1), 76–82; and **Singhose, W. (2009).** *Command Shaping for Flexible Systems: A Review of the First 50 Years.* Int. J. Precision Engineering and Manufacturing.
10. **Choi, H.-L., Brunet, L., & How, J. P. (2009).** *Consensus-Based Decentralized Auctions for Robust Task Allocation (CBBA).* IEEE Transactions on Robotics, 25(4), 912–926 (MIT Aerospace Controls Lab).
11. **Ludvigsen, T. (2017–2026).** *The Hangprinter Project* (`github.com/tobbelobb/hangprinter`, frameless open-source cable-driven parallel 3D printer) & **FBR Hadrian X / ICON Phoenix (`2024`)** commercial robotic boom/crane construction platforms.
