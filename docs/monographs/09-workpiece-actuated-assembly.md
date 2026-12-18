# Monograph 09: Workpiece-Actuated & Ground-Level Assembly — Rotating Rigs, Jack-Up Builds, Tilt-Up & Caisson Pits

> **Series:** Colonize Research Monographs (Part III: Elevation Paradigms) · **Core Question:** If ground-rolling rovers are the most practical locomotion choice on planetary surfaces, how do we assemble the upper courses and roof of a structure *without forcing rovers to climb the building*?

---

## 1. The Climbing Bottleneck & Kinematic Inversion

Monographs `01` through `08` established the state of the art in **TERMES-style self-climbing construction swarms**, where wheeled/whegged rovers ascend temporary brick ramps to deposit upper layers. While scientifically elegant for small laboratory demos, forcing construction robots to climb an unfinished masonry structure introduces five severe real-world engineering penalties:

1. **Structural Imposed Loads:** Every climbing rover injects dynamic wheel shear, vibration, and eccentric vertical point loads into partially built, unbonded walls — requiring heavier temporary buttressing than the finished structure itself needs.
2. **Temporary Ramp Overhead:** As quantified in Monograph `03`, maintaining climbable $\Delta z \le 1$ ramps consumes `20%–35%` of all brick-placement cycles (both building and tearing down scaffolding) and scales poorly as height $H$ grows (ramp volume scales as $O(H^2)$).
3. **Center-of-Gravity & Tipping Risk:** Carrying a payload at the front of a narrow chassis while pitching up a $30^\circ\text{–}45^\circ$ brick step shifts the combined center of mass toward the rear tipping edge — a failure mode amplified on low-friction, abrasive lunar regolith dust.
4. **Actuator & Mass Penalty on Every Agent:** Equipping *all* $N$ robots with specialized climbing legs, whegs, or vertical grippers duplicates heavy mechanical complexity across the entire swarm instead of keeping shuttle rovers cheap, flat, and fast.
5. **Ceiling on Structure Height:** Even with interlocking blocks, self-climbing swarms hit diminishing throughput as traversal distance up and down ramps grows linearly with height ($O(H)$ round-trip cost per brick).

### The Key Insight: Invert the Frame of Reference

In terrestrial manufacturing — automotive assembly plants, commercial aircraft fuselage lines, and industrial tank erection — engineers almost never ask floor robots to climb up onto the product. Instead, they apply **kinematic inversion**:

> **Keep every rolling robot permanently on flat ground ($z = 0$), and move, rotate, lift, or lower the *workpiece* (the building or building module) so the active assembly zone always stays at rover reach height.**

```mermaid
flowchart LR
    PROB["Core Problem: Flat-Rolling Rovers Cannot Reach Upper Courses (z > h_arm)"] --> INV["Kinematic Inversion: Move the Building, Keep Rovers at z = 0"]
    INV --> A["A. Rotary Motor Mount / Trunnion Rig (Rotate Module About Horizontal Axis)"]
    INV --> B["B. Top-Down Jack-Up / Jackblock (Build Roof First at z = 0, Lift & Underpin)"]
    INV --> C["C. Tilt-Up / Fold-Flat Barn-Raising (Assemble Flat at z = 0, Winch Upright)"]
    INV --> D["D. Sinking Caisson Pit (Build Ring at z = 0, Lower Into Underground Shaft)"]
```

Each of these four **workpiece-actuated assembly paradigms** has decades of proven industrial civil or aerospace heritage — and each exhibits crisp physical trade-offs under Earth ($1g = 9.81\text{ m/s}^2$) versus Lunar ($1/6g = 1.62\text{ m/s}^2$) gravity.

---

## 2. Paradigm A: Motorized Rotary Jigs, Trunnion Mounts & Fuselage Rotisseries

### 2.1 Industrial & Aerospace Heritage
Putting a building module onto a motorized rotating rig is a direct adaptation of three mature manufacturing architectures:
- **Automotive Body-in-White Trunnion Carriers:** Workpiece carriers equipped with integrated motorized horizontal trunnions (e.g., Fori Automation modular front-end and chassis decking lines) rotate heavy assemblies to present every weld and fastener face downward or waist-high to floor-mounted robots and AGVs, eliminating overhead reach infrastructure.
- **Aerospace Fuselage Barrel Rotators & Turning Rolls:** Commercial aircraft fuselage sections (Boeing/Airbus barrel fixtures) and cylindrical rocket propellant tanks (NASA SLS / SpaceX Starship ring turning rolls) rest on motorized circumferential roller beds or headstock/tailstock trunnions. Floor-level robotic drilling/riveting cells stay stationary at $z = 0$ while the barrel rotates $360^\circ$ past them.
- **Spacecraft Turnover & Integration Stands:** Two-axis (pitch + roll) motorized gimbals allow technicians and ground robots to attach solar panels, radiators, and thermal shields on all six faces of a bus without ladders or cranes.

### 2.2 Torque, Inertia & Gravity Scaling (Earth vs. Moon)
Suppose rolling ground rovers assemble a cylindrical lunar habitat shell or segmented barrel-vault module mounted inside a motorized **rotary ring jig** (either on two trunnion hubs at the ends or riding on circumferential drive rollers like a kiln/tank rotator).

The required drive torque $\tau_{\text{req}}$ to index the partially built structure by angle $\Delta \theta$ is governed by:

$$\tau_{\text{req}} = I_{\text{axis}} \alpha + m_{\text{built}} \, g \, r_{\text{ecc}} \sin\theta + \tau_{\text{bearing}}$$

where:
- $I_{\text{axis}}$ is the rotational moment of inertia about the rig's spin axis,
- $\alpha$ is angular acceleration (kept small, e.g., $0.05\text{–}0.2\text{ rad/s}^2$, for quasi-static indexing),
- $m_{\text{built}}$ is the mass of bricks/panels currently mounted on the rig,
- $r_{\text{ecc}}$ is the center-of-mass eccentricity caused by asymmetric build progress (the dominant static load!).

**Worked Quantitative Comparison:**

| Scale | Shell Mass $m_{\text{built}}$ | Radius $R$ | Worst-Case CoM Eccentricity $r_{\text{ecc}}$ | Earth ($1g$) Gravity Torque | Lunar ($1/6g$) Gravity Torque | Practical Drive Actuator |
|---|---:|---:|---:|---:|---:|---|
| **Tabletop MVP Rig** (`1:12` scale) | `3.5 kg` | `0.22 m` | `0.05 m` | `1.72 N·m` | `0.28 N·m` | 1× NEMA-17 stepper (`0.45 N·m`) + `20:1` worm gear (`~7 N·m` self-locking, `~$22`) |
| **Small Lunar Module** (`1/2` vault ring) | `1,200 kg` | `2.0 m` | `0.25 m` | `2,943 N·m` | `486 N·m` | 2× brushless motors + planetary/worm ring gear (`< 150 W` at `0.5 RPM`) |
| **Full Pressurized Core** (`4 m × 6 m` shell) | `6,000 kg` | `2.0 m` | `0.20 m` | `11,772 N·m` | `1,944 N·m` | Dual circumferential roller-bed drives with harmonic/worm reduction |

**Critical Lunar Advantage:** Because lunar gravity is $6\times$ weaker, the worst-case eccentric gravity torque drops by **$83\%$**, making motorized turning rolls surprisingly lightweight for planetary field-factory cells. Furthermore, using a **self-locking worm gearbox** guarantees zero holding power when the rig pauses for rovers to seat bricks.

### 2.3 The Friction-Cone Slip Limit (Why Unbonded Bricks Fall Off!)
Here lies the single most important physics constraint of a rotating rig — one that immediately separates **bonded/latched modular shells** from **dry-stacked masonry**:

If a brick rests only under gravity and dry static friction ($\mu_s \approx 0.72$ for rough sintered basalt; $\mu_s \approx 0.55$ for PLA plastic), it begins sliding or tumbling off the rig the instant its local support plane tilts past the **static friction angle**:

$$\theta_{\max} = \arctan(\mu_s) \approx 35.8^\circ \text{ (basalt)} \quad \text{or} \quad 28.8^\circ \text{ (PLA)}$$

Rotating a dry-stacked corbelled vault by $90^\circ$ or $180^\circ$ on a bare motor mount causes an immediate catastrophic avalanche!

**Three Engineering Ways to Make a Rotating Rig Work Cleanly:**
1. **Mechanically Latched / Interlocking Tensile Tiles (Best for Modular Shells):** Replace gravity-only bricks with chamfered **dovetail, quarter-turn bayonet, or captive-pin shell panels** (or magnetized tiles in a tabletop MVP). Once a ground rover pushes a tile into its slot at bottom dead center ($\theta = 0^\circ$), the latch carries full tensile and shear loads through $360^\circ$ of rotation.
2. **In-Situ Bonded / Sintered Continuous Rings:** Rovers deliver regolith blocks or feedstock to the bottom cradle while a stationary ground-level sintering head or adhesive applicator bonds each tile to its neighbors. Once cured/fused, the rig rotates $\Delta\theta = 15^\circ$ so the active build surface stays forever horizontal at $\theta = 0^\circ$.
3. **Clamped External Formwork Cradle (True Compression Arch Assembly):** Two removable semicircular tension bands clamp dry-stacked wedge voussoirs radially against a rotating drum until the final keystone locks the entire $360^\circ$ cylinder or $180^\circ$ barrel vault under hoop compression. Once locked, the clamps release and ground rovers slide the finished arch off the mandrel onto its foundation!

### 2.4 Best Fit & Structural Limits of Rotary Jigs
- **Where it excels:** High-precision fabrication of **repeatable cylindrical habitats, airlock tunnels, storage drums, and segmented arch ribs** inside a dedicated "assembly factory bay." Every robot works ergonomically at waist/ground height, zero cranes or ramps are needed, and every weld/seam faces straight down with gravity assisting seating.
- **Hard limitations:**
  1. **Foundation Decoupling:** You cannot rotate a building bolted to bedrock; rotary rigs build *modules* that must subsequently be rolled, skidded, or towed from the rig onto the final site.
  2. **Rig Size Scales With Module Diameter:** A motor mount/roller bed must physically cradle the full width and weight of the module, creating a hard upper bound on structure span.
  3. **Incompatibility With Loose Dry-Stack Masonry:** Requires mechanical latches, adhesive/sintering, or clamping bands to survive inversion.

---

## 3. Paradigm B: Top-Down / Jack-Up Construction (Jackblock, Lift-Slab & Tank Jacking)

What if we keep the brilliance of workpiece actuation — **rovers never leave flat ground ($z = 0$)** — *without ever tilting the structure*, so gravity remains purely vertical and compressive at all times?

That is **Top-Down / Jack-Up Construction**: build the **roof first** on the ground, jack it upward by one course height $\Delta z = H_b$, and have flat-rolling rovers slide the supporting walls underneath at ground level!

### 3.1 Proven Full-Scale Civil Engineering Precedents

| Method | Historical Milestone & Reference | How It Works | Key Takeaway for Swarm Robotics |
|---|---|---|---|
| **Youtz-Slick Lift-Slab** | Philip Youtz & Thomas Slick (1950; US Patent 1955); hundreds of multi-story buildings & garages | Cast every floor slab and the roof slab stacked flat at ground level (`z = 0`) using bond-breakers; hydraulic jacks atop vertical columns haul the roof up first, then each floor below | Eliminates 100% of elevated formwork & scaffolding; all high-precision work happens flat on the ground |
| **Costain "Jackblock" Method** | **Alpha House, Barras Heath, Coventry, UK (1962)** — Felix Adler / Richard Costain Ltd. (*Proc. Inst. Civil Engineers*, Vol. 27, 1964) | Built a **17-storey, 7,500-ton residential tower literally from the roof down!** `40` synchronized hydraulic jacks beneath the central core lifted the finished roof and upper floors at **`0.5 m/hr` (`1 m` per `2 hrs`)**, while crews continuously underpinned precast concrete core blocks at ground level | Proves **discrete masonry/block underpinning from the bottom up while jacking** works even for a 7,500-ton skyscraper! Included horizontal "wind-locking" lateral jacks to prevent drift/twist during lifting |
| **Industrial Tank & Silo Jacking** | Standard global erection for API-650 / API-620 steel storage tanks (`> 5,000` tanks built by Irizar Heavy Industries et al.) | Assemble the conical/domed roof and top shell ring at ground level; `8–24` perimeter hydraulic climbing jacks raise the roof + top shell by one ring height (`1.5–2.5 m`); crews weld the next shell ring underneath at waist height; repeat until full height | Requires **zero overhead cranes** even for `40 m`-diameter, `20 m`-tall cylindrical domes! Every weld and inspection occurs at $z = 0$ |

### 3.2 How a Jack-Up Swarm Builds a Corbelled Vault or Dome at Ground Level

Consider applying the **Jackblock / Tank-Jacking** sequence to our Colonize vault or cylindrical shelter using `4–8` simple flat-rolling ground rovers and `4` synchronized perimeter **Jacking Towers** (each a compact lead-screw or ratchet-climbing post):

```mermaid
sequenceDiagram
    participant R as Flat-Rolling Rovers (z = 0)
    participant J as 4x Synchronized Perimeter Jacks
    participant S as Vault / Dome Structure

    Note over R,S: Phase 1 — Build Roof Crown at Ground Level (z = 0)
    R->>S: Assemble Keystone + Top Corbel Ring inside temporary tension collar at z = 0
    J->>S: Engage lifting lugs under tension collar
    J->>S: Synchronized vertical lift +1 brick height (dz = H_b)

    Note over R,S: Phase 2 — Underpinning Loop (Repeated for Tiers N-1 down to 1)
    R->>S: Drive flat on ground, insert supporting lower wall/buttress ring underneath
    J->>S: Lower 2 mm to seat upper assembly onto new ring (load transferred!)
    J->>S: Release upper lugs, retract, engage new bottom ring pockets
    J->>S: Lift entire upper assembly +H_b for next course

    Note over R,S: Phase 3 — Grounding & Collar Release
    R->>S: Place final foundation ring directly on regolith pad
    J->>S: Park structure onto foundation, release tension collar, jacks retract & relocate
```

### 3.3 Why Jack-Up Works for Compression Masonry (With One Subtle Structural Catch!)
Unlike a rotating rig, a jack-up rig keeps gravity strictly along $-z$. Every brick rests flat on the course beneath it — zero friction-cone slip!

**The Subtle Structural Catch (Horizontal Arch Thrust):** A finished corbelled arch or masonry dome pushes *outward* at its base (horizontal thrust $H_{\text{thrust}}$). When sitting on permanent buttresses, friction and counterweight bricks resist that outward thrust. While suspended mid-air on `4` perimeter jacks during construction, an unbonded dome crown would spread outward and collapse unless restrained by a **reusable perimeter tension ring (hoop collar)** — the exact same principle as Alpha House's horizontal pre-stressing "wind-locking" frame (*Adler, 1964*). Once the final foundation ring seats on the ground and outer buttresses are placed, the tension ring unlatches and is reused on the next shelter!

### 3.4 Failure Modes & Physics Sizing
- **Lift Force Scaling:** Total lift force increases linearly with completed tiers:
  $$F_{\text{total}}(k) = g \sum_{j=1}^{k} m_j$$
  - *Tabletop MVP (`64` bricks × `0.135 kg` = `8.64 kg` total):* Peak load across `4` lead-screw jacks on Earth is `84.8 N` (`21.2 N` per jack — effortlessly lifted by four `T8` trapezoidal lead screws driven by `NEMA-17` steppers, costing `~$95` total!).
  - *Lunar Vault (`64` sintered basalt bricks × `18 kg` = `1,152 kg` total):* On the Moon ($1.62\text{ m/s}^2$), the ENTIRE completed vault weighs only **`1,866 N`** (`467 N` per jack — less than lifting a `48 kg` barbell per jack on Earth!).
- **Differential Tilt / Racking Instability:** If one jack stalls while three keep lifting, the elevated structure tilts, wedging bricks or toppling the rig. *Mitigation:* Closed-loop encoder feedback (or stepper stall-detection) clamping max height delta $\lvert \Delta z_i - \Delta z_j \rvert < 0.5\text{ mm}$, plus rigid vertical guide posts absorbing any lateral shear (identical to Alpha House's lateral guide frame).
- **Clearance Access:** Perimeter jacks occupy `4` narrow vertical columns around the footprint; rolling rovers approach between the posts to slide bricks radially inward onto the foundation pad.

---

## 4. Paradigm C: Tilt-Up & Fold-Flat Assembly ("Robotic Barn-Raising")

In **Tilt-Up construction** — pioneered circa `1907` by **Robert Aiken** at Camp Perry, Ohio (*American Concrete Institute Century of Progress*) and today the dominant method for large industrial buildings — entire multi-story wall panels are built **completely flat on the ground slab**, cured/fastened horizontally, and then pivoted $90^\circ$ upright into vertical alignment.

### 4.1 Adaptation for Ground-Rolling Swarms
1. **Flat-Bed Panel Assembly ($z = 0$):** Simple rolling rovers arrange interlocking blocks, composite struts, or regolith-filled bags into flat wall panels or **two mirror-image half-arch ribs** directly on the leveled ground pad. Tension rods, sinter seams, or snap-latches tie each flat panel into a rigid plate.
2. **Hinge-Pinned Erection:** The base edge of each flat panel engages simple ground hinge pins. Ground-based **winch rovers** (anchored behind deadman stakes or regolith-ballasted sleds) pull lifting cables routed over a lightweight hinged **A-frame gin-pole** to tilt the panel upright.
3. **Three-Hinged Arch Lockup:** When two opposing curved wall/roof panels tilt upright simultaneously from opposite sides, their top ridges kiss at the apex, forming a self-supporting **three-hinged arch** (used extensively in Quonset huts, precast culvert arches, and NASA deployable truss shelters).

### 4.2 Liftoff Winch Force Physics
Raising a rigid panel of mass $m$ and length $L$ hinged at one end from flat ($\phi = 0^\circ$) to vertical ($\phi = 90^\circ$) via a cable attached at its top edge over a gin-pole of height $h_{\text{gin}}$ creates a peak cable tension right at liftoff ($\phi = 0^\circ$):

$$T_{\max} = \frac{m \, g \, L}{2 \, h_{\text{gin}} \sin\alpha_0}$$

Without a gin-pole ($\alpha_0 \to 0$), horizontal pulling produces infinite initial tension and simply drags the panel horizontally instead of lifting it! Adding even a compact hinged A-frame lever ($h_{\text{gin}} = 0.4 L$) keeps initial lift angle $\alpha_0 \ge 22^\circ$ and cuts peak rover winch tension below $1.3 \, m g$ — which on the Moon ($1/6g$) is just `~22%` of Earth weight!

### 4.3 Pros & Cons
- **Pros:** Zero permanent tower or gantry; rovers work exclusively on a flat 2D surface; fast assembly of large flat walls, radiation blast walls, and modular vaulted ribs; scales effortlessly to wide buildings.
- **Cons:** Panels must resist **bending tension during the tilt maneuver** (unreinforced dry-stacked bricks cannot tilt-up unless post-tensioned with internal cables or bonded into precast monoliths); requires high peak anchoring traction from winch rovers during initial breakaway.

---

## 5. Paradigm D: Sinking-Shaft / Caisson Pit Assembly (Surface Horizon for Underground Bases!)

There is a fourth kinematic inversion that connects directly to the original **Colonize underground lunar base** concept: **instead of pushing the building *up* into space, sink it *down* into an excavated pit or crater trench!**

### 5.1 Civil Engineering & Space Heritage
- **Open Caisson / Sinking-Shaft Construction:** Standard geotechnical method for underground pump stations, subway shafts, and bridge piers: crews build concrete liner rings safely at ground level ($z = 0$), excavate soil beneath the cutting edge, and let gravity + controlled perimeter jacks/winches sink the ring downward so the working edge remains permanently flush with the surface.
- **NASA Buried Common Habitat Concept:** As analyzed by Howard & Howe (*AIAA ASCEND 2023*, NASA JSC/JPL), placing pressurized planetary habitats inside excavated trenches aligns docking ports with surface rovers while providing meters of natural regolith shielding against Galactic Cosmic Rays (GCR), Solar Particle Events (SPE), and micrometeoroids.

### 5.2 How It Works With Flat-Rolling Rovers
1. **Excavate Cylindrical Pit / Trench:** Autonomous blade/auger rovers (e.g., NASA IPEx / CASPER-class excavators, *Aerospace* 2025) dig a flat-bottomed trench or vertical shaft matching the habitat footprint.
2. **Rim-Suspended Build Platen:** `3–4` compact rim winches suspend a horizontal build floor flush with ground level ($z = 0$).
3. **Top-Surface Assembly & Step-Down:** Flat-rolling rovers assemble the habitat floor, internal plumbing/electrical conduits, and first wall ring at $z = 0$. The winches pay out cable, **lowering the assembly by one course height $-\Delta z = -H_b$** into the pit!
4. **Repeat Until Roof Closure:** Rovers lay each successive wall course at comfortable ground grade ($z = 0$). When the final vaulted roof cap is installed flush with the lunar surface, the rim winches disconnect — leaving a **fully subterranean, radiation-shielded multi-story facility built without a single rover ever climbing a wall or needing a tall crane!**

### 5.3 Pros & Cons
- **Pros:** Solves elevation AND underground radiation shielding simultaneously; gravity works *with* the winches (controlled lowering uses regenerative braking rather than heavy lifting power!); dry-stacked or interlocked rings stay purely in vertical compression; minimal exposed surface hardware during micrometeoroid/thermal extremes.
- **Cons:** Requires substantial upfront **excavation volume** before assembly begins (high energy/wear on lunar regolith diggers if digging in dense compacted regolith or shallow bedrock); harder to demonstrate on a flat tabletop without a raised table cutout / pit box.

---

## 6. Head-to-Head Comparison of Workpiece-Actuated Paradigms

| Dimension | A. Rotary Motor Mount / Trunnion | B. Top-Down Jack-Up / Jackblock | C. Tilt-Up / Barn-Raising | D. Sinking Caisson Pit |
|---|---|---|---|---|
| **Rover Locomotion Needed** | Flat rolling only ($z = 0$) | Flat rolling only ($z = 0$) | Flat rolling + perimeter winching | Flat rolling ($z = 0$) + excavation |
| **Works With Dry-Stacked Bricks?** | **No** (slips past $\theta \approx 35^\circ$ unless latched/clamped) | **Yes** (pure vertical compression + temporary tension collar) | **No** (requires bonded or post-tensioned panels) | **Yes** (pure vertical compression) |
| **Best Structural Geometry** | Cylindrical habitats, airlocks, dome segments | Multi-tier vaults, towers, silos, domed shelters | Flat walls, radiation berms, hinged arch ribs | Deep underground multi-level bunkers & shafts |
| **Lunar $1/6g$ Advantage** | **$6\times$ lower eccentric torque** | **$6\times$ lower jack lift force** | **$6\times$ lower breakaway tension** | **$6\times$ lower suspension load** (but excavation still abrasive) |
| **Built In-Place on Foundation?** | **No** (factory rig; must move finished module) | **Yes** (parks straight onto permanent footings!) | **Yes** (hinges anchored on permanent slab) | **Yes** (sinks directly into final subsurface bay) |
| **Single-Point Rig Dependency** | High (rig holds whole module) | Medium (4 synchronized perimeter jacks) | Low (distributed winch rovers + simple gin-pole) | Medium (rim winches + pit wall stability) |
| **Tabletop MVP Cost (Rig Only)** | `~$60–$95` (NEMA-17 + worm gear + ring cradle) | `~$95–$140` (4× NEMA-17 + T8 lead screws + ESP32) | `~$40–$70` (hinge pins + micro-winch on rovers + A-frame) | `~$85–$120` (elevated pit table + 3× winch steppers) |
| **Visual Clarity in Three.js** | Very high — dramatic spinning module assembly! | **Extraordinary** — watching a roof rise as rovers tuck walls underneath is unforgettable | High — dramatic synchronized barn-raising fold-up | Medium-high (requires cutaway pit camera view) |

---

## 7. Key Takeaways for Colonize

1. **The user's rotating motor-mount intuition is mechanically sound — with one vital boundary condition:** Rotary trunnion rigs are **outstanding** for cylindrical or latched modular components (habitat barrels, pre-stressed shell segments, tabletop magnetic/snap-lock modules), where lunar $1/6g$ slashes eccentric drive torque by $6\times$. However, for *unbonded dry-stacked masonry*, tilting past $\sim 35^\circ$ causes bricks to tumble unless clamped or latched.
2. **If you want zero climbing AND pure gravity-compression masonry, Top-Down Jack-Up (`Jackblock` / Tank Jacking) is the hidden gem of workpiece actuation:** It achieves the exact same goal — keeping every rolling rover permanently flat on the ground — while preserving pure vertical gravity stability and building directly in place over the permanent foundation.
3. **For underground bases specifically, Sinking Caisson Pit assembly turns the Moon's harsh surface into an asset:** Lowering rings down an excavated shaft uses gravity as a helper and delivers full regolith radiation shielding the moment the roof closes.
4. **The remaining limitation of all workpiece-actuated rigs:** Every rig above couples the lifting hardware to a *single structure's footprint or geometry*. To discover how rolling swarms can build **arbitrary multi-room layouts, open spans, and uneven sites** with general-purpose vertical reach, we turn next to **[Monograph 10: Cranes, Hanging Rigs & Mobile Cable-Driven Swarms](10-cranes-and-hanging-rigs.md)**.

---

## 8. References

1. **Adler, F. (1964).** *Jig for the Construction of a 17-Storey Block of Flats at Barras Heath, Coventry (The Jackblock Method).* Proceedings of the Institution of Civil Engineers, Vol. 27, Issue 3, pp. 433–463.
2. **Youtz, P. N., & Slick, T. B. (1955).** *Lift-Slab Building Construction Method.* US Patent / Youtz-Slick Lift-Slab System (see structural overview in ACI & *Wikipedia: Lift slab construction*).
3. **American Concrete Institute (2004).** *ACI: A Century of Progress* — historical record of Robert Aiken's `1907` site-cast tilt-up wall construction at Camp Perry, OH.
4. **Howard, R. L., Jr., Howe, A. S., Kivijarv, J., & Yao, J. (2023).** *Options for Offloading a 90-Ton Common Habitat from its Lander on the Surface of Mars.* AIAA ASCEND 2023 / NASA NTRS `20220010430` (includes vertical-to-horizontal rotation & buried trench emplacement analyses).
5. **Irizar Heavy Industries / API-650 Tank Jacking Engineering Practices.** *Top-Down Hydraulic Tank Jacking Equipment & Inverted Shell Erection* (`> 5,000` API-620/650 tanks assembled ground-level top-down).
6. **Fori Automation (2019–2021).** *Modular Automotive Workpiece Carriers with Integrated Trunnions & AGV Assembly Systems* — industrial documentation on rotating workpiece fixtures eliminating overhead reach infrastructure.
7. **MDPI Aerospace (2025).** *Lunar Robotic Construction System Using Raw Regolith.* *Aerospace*, 12(11), 947 (comparative excavation & regolith handling rates for IPEx / CASPER-class lunar rovers).
