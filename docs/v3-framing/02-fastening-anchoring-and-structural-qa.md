# Monograph 02: Fastening Schedules, Concrete Anchoring, Wall-to-Wall Tie-In & Structural Verification QA

> **Series III · Volume 02** · **Domain:** Code-Compliant Structural Fastening, Concrete-to-Timber Anchorage, Corner & Top-Plate Continuity, Dimensional Metrology & Open-Frame Racking Mechanics
>
> **Core Question:** How do real crews bolt framed walls to concrete slabs, lock all four walls into a rigid structural box, verify squareness/plumbness/alignment to code tolerances, and prove that an *unsheathed* freestanding room frame is genuinely solid under lateral loads?

---

## 1. Structural Fastening: Nails vs. Code-Listed Framing Screws (DFAA Breakthrough)

Every framing joint in a residential wood structure is governed by **2024 IRC Table R602.3(1)** (or engineered alternatives under **Table R602.3(2)** and **IAPMO UES / ICC-ES** evaluation reports). Traditional human crews use pneumatic `16d` framing nailers for sheer speed, yet pneumatic nailing is notoriously hostile to autonomous robotics: high ballistic recoil (`80–120 J`) destabilizes mobile bases, smooth-shank nails fail to pull bowed boards flush, misfires leave no force/torque signature, and fixing a `3 mm` misaligned stud requires destructive pry-bar demolition.

A major real-world industry innovation resolves this cleanly: **code-listed structural framing screws** — specifically **Simpson Strong-Drive `SDWS` Framing Screws** (`0.160"` / `4.06 mm` shank × `3"` or `3-1/2"` length, **T25 6-lobe drive**, SawTooth Type-17 self-starting point, **IAPMO UES ER-192** listed as direct structural replacements for `16d`, `10d`, and `8d` nails across 2018/2021/2024 IRC & IBC).

### 1.1 Verified IRC Wall Framing Fastening Schedule & Robotic Equivalent

| Connection Joint | 2024 IRC Table R602.3(1) Nail Spec | Robotic DFAA Structural Screw Equivalent (`IAPMO UES ER-192`) | Target Seating Torque & Verification Signature |
|---|---|---|---|
| **Bottom / Top Plate → Stud (End-Fastened)** | `2 × 16d` common (`3-1/2" × 0.162"`) end-nailed (or `3 × 3" × 0.131"` nails; `4 × 8d` if toe-nailed) | `2 × SDWS` `0.160" × 3-1/2"` T25 structural framing screws driven coaxially through plate into stud end-grain | `12–16 N·m` · `2,160°` rundown · `0 mm` plate-to-stud seam gap |
| **Built-Up King → Jack Stud & Corner Studs** | `16d` common at `24"` (`610 mm`) o.c. face-nailed (`16"` / `406 mm` o.c. at corners & braced wall panels) | `SDWS` `0.160" × 3"` T25 at `406 mm` (`16"`) o.c. (staggered 2-row pattern along `2.32 m` height = `6` screws/corner) | `14–18 N·m` · pulls bowed corner studs flush (`≤ 1.0 mm`) |
| **Built-Up 2-Ply Header (`2×8` + `1/2"` spacer)** | `16d` common at `16"` (`406 mm`) o.c. along both top & bottom edges | `SDWS` `0.160" × 3-1/2"` T25 in two rows at `406 mm` o.c. (`2"` from top/bottom edges) | `16–20 N·m` · monolithic composite header beam |
| **Lower Top Plate → Upper Double Top Plate** | `16d` common at `16"` (`406 mm`) o.c. face-nailed | `SDWS` `0.160" × 3"` T25 at `406 mm` o.c. downward | `14–18 N·m` · continuous chord shear transfer |
| **Double Top Plate Laps at Corners & Splices** | `2 × 16d` common (or `3 × 3" × 0.131"`) at corners; `8 × 16d` each side of inline splice (`≥ 24"` / `610 mm` offset per **IRC R602.3.2**) | `4 × SDWS` `0.160" × 3"` T25 per corner lap + galvanized steel `3" × 6" × 0.036"` corner tie strap (`IRC Table R602.3.2`) | `16–20 N·m` · zero corner top-plate pull-apart |
| **Diagonal Let-In Bracing (`Method LIB`)** | `2 × 8d` common (`2-1/2" × 0.131"`) to each stud and top/bottom plate (`IRC R602.10.4`) | `2 × #10 × 1-1/2"` structural connector screws (`SD9112`) per stud + `4` per plate into galvanized steel T-brace/strap | `8–11 N·m` · positive truss triangulation |

> **Direct Transfer from Series II Vol. 06:** Using T25 6-lobe structural framing screws lets the Fine robot's brushless DC nutrunner reuse the **exact closed-loop torque-angle (`T-θ`) + axial-thrust (`F_z`) fault detector** validated in [Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md) — catching cam-out, void/knot strikes (missing stud!), screw pop-out, and proud seams before moving on, while permitting non-destructive `1.2 s` reverse-out rework if an inspection gate fails!

---

## 2. Anchoring Framed Walls to the Concrete Slab (`2024 IRC R403.1.6`)

Bolting a vertical framed wall down onto a cured concrete slab is one of the highest-friction interfaces in construction because it couples **concrete tolerance (`±19 mm` ACI 117)** with **framing tolerance (`±3 mm`)** ([Series II Vol. 01](../v2-collective/01-construction-industry-and-job-sites.md)).

### 2.1 Governing Code Requirements (`2024 IRC R403.1.6` & `R317.1`)
- **Material Protection (`R317.1`):** Bottom sole plate resting on concrete must be preservative pressure-treated (or naturally decay-resistant) lumber separated from slab moisture by a closed-cell foam sill sealer.
- **Bolt Size & Embedment:** Minimum **`1/2"` (`12.7 mm`) diameter** anchor bolts embedded at least **`7"` (`178 mm`)** into concrete (for prescriptive cast-in J-bolts), or approved code-listed post-installed mechanical/adhesive anchors achieving equivalent tension/shear capacity under **ACI 318 Chapter 17**.
- **Spacing & Edge Rules:**
  - Maximum **`6 ft` (`1,829 mm`)** on-center spacing,
  - Minimum **`2` anchor bolts per continuous plate section** (crucial on a **Door Wall**: once the doorway threshold is cut/removed, *each* flanking sill-plate segment left and right of the door must independently carry `≥ 2` bolts unless `≤ 24"` long!),
  - End bolts positioned **`≤ 12"` (`305 mm`)** and **`≥ 7d = 3.5"` (`89 mm`)** from each plate end or splice, centered in the **middle third** of plate width (`29–60 mm` from edges),
  - Fitted with nut and washer (`3" × 3" × 0.229"` heavy plate washers required along braced wall lines in Seismic Design Categories `D0–D2` per **IRC R403.1.6.1** to prevent sill-plate cross-grain splitting).

### 2.2 Robotic Trade Study: Three Slab-Anchoring Strategies

| Strategy | Field Installation Workflow | Concrete/Framing Fit Tolerance | Robotic Pros & Cons | Recommendation |
|---|---|---|---|---|
| **A. Cast-In-Place Hooked J-Bolts (`SSTB`)** | Embedded in wet slab during concrete pour; framers measure crooked bolts, drill matching holes in sole plate, lift entire `100 kg` wall vertically up & over threaded shafts | Severe (`±19 mm` ACI 117 bolt wander causes multi-pin binding & plate splitting) | High mechanical pullout strength, but **terrible for robotic erection**: protruding bolts prevent sliding/flat assembly and jam multi-bolt drop-on lifts | *Avoid for autonomous tilt-up unless large slotted steel shoes are used* |
| **B. Post-Installed Heavy-Duty Concrete Screw Anchors (`Simpson Titen HD` `1/2" × 6"` / `Hilti KH-EZ`)** | Slab is poured 100% flush; wall is lifted cleanly onto printed layout line; rotary hammer drills `1/2"` hole straight through pre-drilled sole plate into concrete; impact nutrunner drives self-threading screw anchor + washer to `45–65 N·m` | **Zero mismatch!** Hole is match-drilled *in situ* through the aligned wall plate! | Clean flat slab for assembly; match-drilling eliminates ACI 117 bolt wander; proven in commercial robotics (**Hilti Jaibot**, [Series II Vol. 01](../v2-collective/01-construction-industry-and-job-sites.md)); requires dust-extracted hammer-drill EOAT + `100 mm` rebar avoidance | **PRIMARY FIELD STANDARD** (Realistic real-world construction baseline) |
| **C. DFAA Flush Cast-In Threaded Concrete Inserts + Precision Plate Bushings** | Flush stainless internal-thread deck inserts set via Dusty/total-station jig during slab finish; Fine robot aligns wall over AprilTag/laser datum and drives `1/2"-13` structural hex bolts + `3"×3"` plate washers | Tight (`±3 mm` with `Ø16 mm` slotted sill plate holes + beveled `3"×3"` plate washer) | Zero concrete dust, zero hammer vibration, pure nutrunner torque-angle verification (`55 N·m`), instant reversibility | **HIGH-GRADE DFAA OPTION** (Ideal for repeatable clean/planetary slabs; compatible with B in simulation!) |

> **Engineering Decision:** In our Series III simulation and hardware spec, the Fine robot (`DEX-FRAME`) executes the **Post-Installed Heavy-Duty Concrete Anchor Sequence (Strategy B)** — match-drilling through pre-indexed countersunk steel `3"×3"` washer-plates in the sole plate (with integrated vacuum dust shroud) and torquing `1/2"` `Titen HD`-class concrete screw anchors to `55 N·m` (`3` anchors per `3.66 m` through-wall, `4` on the `3.66 m` door wall = `2` on each side of the door RO, `2` per `2.87 m` butt-wall → **`11` concrete slab anchor bolts total**), while noting Strategy C as a zero-dust lunar/prefab variant!

---

## 3. Wall-to-Wall Tie-In: Turning Four Independent Panels into a Rigid Box

Standing four walls bolted only to the slab does **not** make a solid room — each wall is still an independent `89 mm`-thin cantilever plate! Locking the four walls together into a unified 3D shear box requires **two orthogonal structural continuity paths**:

### 3.1 Vertical Corner Seam: The 3-Stud California Corner (`APA DT-AF-2`)
At every `90°` room corner, the end of each **Through-Wall (North/South)** is pre-framed on the ground with a **2-stud L-post** (one regular exterior end stud + one flat-rotated interior backing stud set flush with the exterior face, leaving the corner cavity open for insulation and inspection). When the **Butt-Wall (West/East)** is lifted snugly against that exterior face:
- Its own end stud nests cleanly into the L-channel, completing a **3-stud California Corner**.
- The Fine robot drives **`6 × SDWS` `3-1/2"` structural screws** (`406 mm` / `16"` o.c. vertically, alternating bias) straight through the butt-wall end stud into the through-wall corner post — pulling the vertical corner seam completely tight (`≤ 1.0 mm` gap) and coupling out-of-plane wall bending into the perpendicular wall's stiff **in-plane shear plane**!

### 3.2 Horizontal Perimeter Ring Beam: Overlapping Double Top Plates (`2024 IRC R602.3.2`)
The vertical corner screws prevent wall separation along the corner height, while the **upper layer of the double top plate** creates a continuous closed **tension/compression ring diaphragm** around the top of the room:
- On the **Through-Walls (North/South)**, the upper top plate is held short by exactly `89 mm` (`3.5"`) at both ends, creating a `89 × 89 mm` lap pocket atop each corner.
- On the **Butt-Walls (West/East)**, the upper top plate cantilevers `89 mm` past the butt-wall's end stud (or is laid on top as a dedicated cap plate after all four walls stand!) so it drops directly into the through-wall's corner pocket, overlapping the perpendicular wall's lower top plate.
- The Fine robot drives **`4 × SDWS` `3"` vertical screws** down through each corner lap (plus a **`3" × 6" × 0.036"` galvanized corner tie strap** per **IRC Table R602.3.2**) — locking all four top plates into a closed rectangular frame!

---

## 4. How Real Crews Know Framing Is Done Correctly: Inspection & Metrology QA

Veteran superintendents and AHJ framing inspectors verify structural quality across **five explicit quantitative gates** — never by "eyeballing" alone:

| QA Inspection Gate | Real-World Crew Tool & Method | Governing Tolerance Standard | Pass/Fail Criterion for Robotic QA |
|---|---|---|---|
| **1. Pre-Lift Wall Squareness (Flat on Apron)** | Measure both corner-to-corner diagonals $D_1, D_2$ with steel tape; rack corners with persuasion bar until $D_1 = D_2$, then lock diagonal brace | Industry craftsmanship standard (`≤ 1/8"`–`1/4"` across `3.66 × 2.44 m` wall) | $\lvert D_1 - D_2 \rvert \le 3.0\text{ mm}$ before Coarse robot lifts wall |
| **2. Slab Layout Positioning** | Bottom plate edge aligned flush to snapped chalk line / Dusty printed line along full run | **UFGS / Handbook of Construction Tolerances:** `±1/4"` (`±6.4 mm`); Dusty floor layout `±1.5 mm` | Base plate lateral offset `≤ 2.0 mm` from printed slab datum |
| **3. Vertical Plumbness** | `8 ft` box level, plumb bob, or rotary vertical laser on all 4 corners and flanking door/window king studs | **NAHB warranty floor:** `3/8"` in `32"`; **UFGS drywall:** `1/4"` in `8 ft` (`6.4 mm`); **UFGS tile / Pro Framer:** `1/8"` in `8 ft` (`3.2 mm`) | Top-to-bottom plumb deviation `≤ 3.0 mm` over `2.44 m` (`≤ 0.07°`) on every corner & jamb |
| **4. Straightness ("Plumb & Line")** | Stretch dry stringline across **`3/4"` (`19 mm`) corner gauge blocks** along upper top plate; slide third `19 mm` block along wall length to spot bows | **UFGS:** `≤ 1/4"` in `8 ft` (`6.4 mm`); **ASTM C840 / GA-216:** `≤ 1/8"` (`3.2 mm`) step between adjacent studs | Max mid-span plate bow `≤ 2.5 mm`; adjacent stud face step `≤ 1.5 mm` |
| **5. Rough Openings (Window & Door) + Fastener Audit** | Check RO width, height, sill levelness, diagonal squareness, header bearing on jack studs, anchor bolt count/washers, double top plate lap | Window/Door RO `±3 mm`, diagonals `≤ 3 mm`; `100%` of IRC R602.3(1) & R403.1.6 fasteners seated to spec torque | Zero missing/under-torqued fasteners; RO squareness `≤ 2.5 mm`; all mating seams `≤ 1.5 mm` |

---

## 5. Physics of Unsheathed Open-Frame Stiffness & The Lateral Disturbance Proof-Load Test

Here lies one of the most important structural mechanics discoveries of our research — one that directly governs **how the Coarse robot's final disturbance test behaves in real physics**:

### 5.1 Why an Unsheathed Stud Wall Is a Kinematic Mechanism
In our Flat-Pack Cabinet demo ([Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)), solid birch panels automatically formed a rigid torsion box once `back` was screwed on. By contrast, our Series III target is a **raw exposed room frame with ZERO opaque plywood/OSB sheathing or drywall**.

Consider a bare `3.66 m × 2.44 m` stud wall connected only by two end-screws per stud end:
- Because the two fasteners at each stud end are spaced only `~40 mm` apart within a `38 × 89 mm` cross-section, each stud-to-plate joint provides very low rotational moment stiffness ($k_\theta \approx 1.5\text{–}3.5\text{ kN·m/rad}$).
- Under a horizontal lateral push $F_{\text{lat}}$ applied at the top plate, the entire wall deforms as a **4-bar parallelogram linkage (racking mechanism)**:

$$\delta_{\text{unbraced}} \approx \frac{F_{\text{lat}} \, H^2}{N_{\text{studs}} \, (2 k_\theta)}$$

For $N_{\text{studs}} = 9$, $H = 2.44\text{ m}$, $k_\theta = 2.5\text{ kN·m/rad}$, and a modest lateral test push $F_{\text{lat}} = 600\text{ N}$ (`~135 lbf` — about one strong human shove or light wind gust):

$$\delta_{\text{unbraced}} \approx \frac{600 \times 2.44^2}{9 \times 5000} \approx 79\text{ mm} \quad \left(\frac{H}{31} \gg \text{serviceability limit } \frac{H}{240} = 10.2\text{ mm!}\right)$$

**That is a massive physical finding!** Without in-plane diagonal triangulation, even a *perfectly* screwed and slab-bolted raw stud frame will sway dramatically like a parallelogram under a `600 N` lateral push!

### 5.2 Permanent Transparent Bracing: `2024 IRC R602.10.4` Method `LIB`
Real framing codes solved open-frame racking a century ago without requiring opaque sheathing: **2024 IRC Section R602.10.4 Method `LIB` (Let-In Bracing)** — installing a diagonal `1×4` wood strut or **galvanized steel `T-Brace` / `WB` diagonal strap** at `45°–60°` from top plate to bottom plate across stud bays (`2 × 8d` nails or `#10` structural screws per stud intersection + `4` at each plate).

Adding even one diagonal steel strap/brace ($A_b = 75\text{ mm}^2$, $E = 200\text{ GPa}$, length $L_b = 3.45\text{ m}$ at $\alpha = 45^\circ$) per wall bay transforms the parallelogram mechanism into a **statically determinate triangulated truss**, boosting in-plane racking stiffness by **`> 40×`**:

$$K_{\text{brace}} = \frac{E A_b}{L_b} \cos^2\alpha \approx \frac{200 \times 10^9 \times 75 \times 10^{-6}}{3.45} \times 0.5 \approx 2.17\text{ kN/mm}$$

Accounting for real fastener slip compliance ($K_{\text{eff,wall}} \approx 0.25\text{–}0.40\text{ kN/mm}$ per braced open wall, two parallel walls sharing lateral load via the double top plate ring beam → $K_{\text{box}} \approx 0.50\text{–}0.80\text{ kN/mm}$), the exact same **`600 N` lateral proof-load test** now produces:

$$\delta_{\text{braced}} = \frac{600\text{ N}}{500\text{–}800\text{ N/mm}} \approx 0.75\text{–}1.2\text{ mm} \quad \text{(with realistic joint micro-compliance: } 1.5\text{–}3.2\text{ mm} < H/600 = 4.1\text{ mm!)}$$

And best of all, the galvanized diagonal `LIB` straps sit **100% flush** on the stud faces — keeping the entire room frame **completely open, raw, and transparent** from every camera angle!

### 5.3 Engineering Specification for the Coarse Robot Lateral Disturbance Proof-Load Test
The Coarse robot's final structural certification test is therefore not a decorative animation — it is a **quantitative non-destructive structural stiffness & hysteresis proof test**:
1. **Load Application:** Coarse robot swaps to its compliant rubber-faced **Push-Pull Proof-Load Ram** (with `6-axis` F/T load cell) and presses smoothly against the upper double top plate near the NE corner along **`+X`** (`600 N` ramp over `1.0 s`, `0.5 s` dwell, smooth release) and then **`+Z`** (`600 N` orthogonal axis test, probing both wall pairs and all 4 corners!).
2. **Real-Time Telemetry & Acceptance Thresholds:**
   - **Peak Elastic Drift:** $\delta_{\text{peak}} \le 4.0\text{ mm}$ (`< H/600`, well below the `H/240 = 10.2 mm` framing limit),
   - **Residual Permanent Set (After Release):** $\delta_{\text{res}} \le 0.5\text{ mm}$ (proves zero slab-anchor slip and zero corner-joint yield),
   - **Corner Seam Opening Under Load:** $\Delta_{\text{corner}} \le 0.5\text{ mm}$ (proves 3-stud California corners & double top plate laps transfer diaphragm shear cleanly),
   - **Ablation Contrast:** Turning off corner tie-ins, slab anchor bolts, or `Method LIB` diagonal bracing visibly blows past the `10.2 mm` failure threshold (`> 25–75 mm` racking/separation/sliding) in real Rapier3D physics!

```mermaid
flowchart LR
    PUSH["Coarse Robot Proof-Load Ram<br/>600 N Lateral Ramp (+X, then +Z)<br/>at Upper Double Top Plate"] --> PHYS["Rapier3D Compliant Frame<br/>(Slab Anchors + 4 Corners +<br/>Double Top Plate + Method LIB Braces)"]
    PHYS --> MEAS["Laser Plumb & Corner<br/>Seam Metrology Telemetry"]
    MEAS -->|"δ_peak ≤ 4.0 mm &<br/>δ_res ≤ 0.5 mm &<br/>Δ_corner ≤ 0.5 mm"| PASS["STRUCTURAL SOLIDITY<br/>CERTIFIED (PASS)"]
    MEAS -->|"δ_peak > 10.2 mm or<br/>Corner/Slab Slip"| FAIL["STRUCTURAL FAULT DETECTED<br/>(Pinpoints Loose Corner /<br/>Unbolted Sill / Missing Brace)"]
```

---

## References
1. International Code Council (2024). *2024 International Residential Code (IRC): §R403.1.6 Foundation Anchorage, Table R602.3(1) Fastening Schedule, §R602.3.2 Top Plates, §R602.10.4 Wall Bracing Method LIB.*
2. Simpson Strong-Tie (2024–2026). *Strong-Drive SDWS Framing Screws (IAPMO UES ER-192) & Titen HD Heavy-Duty Concrete Screw Anchors (ICC-ES ESR-2713 / ACI 318 Ch. 17).*
3. WoodWorks / NAHB / UFGS / ASTM C840 & GA-216. *Construction Tolerances for Light Wood-Frame Projects (Plumbness, Straightness, Coplanarity & Positional Limits).*
4. APA — The Engineered Wood Association. *Typical Details DT-AF-2 (Insulated Three-Stud California Corner) & DT-AF-4 (Intersecting Wall Top-Plate Splice Connections).*
5. American Wood Council (AWC). *FAQ: Requirements for Anchorage of Wood Sill Plates and Wall Sole Plates in the IRC* & *Special Design Provisions for Wind and Seismic (SDPWS) Wall Bracing Stiffness Principles.*
6. Colonize [Series II Vol. 01](../v2-collective/01-construction-industry-and-job-sites.md) & [Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md).
