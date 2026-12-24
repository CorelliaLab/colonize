# Monograph 05: Proposed System Design & Implementation Plan — 3-Robot Substation Transformer Build & Microgrid Energization Demo

> **Series IV · Volume 05** · **Domain:** Multi-Robot Substation System Architecture, 3-Station Yard Coordinates, Coupled Mechanical + 3-Phase Electrical Physics, Dynamic Camera Focus Director, Interactive Failure Ablations & `T0–T8` Verification Plan
>
> **Core Question:** Synthesizing our verified manipulation & framing foundations ([Series II Vol. 06](../v2-collective/06-bimanual-flatpack-cabinet-demo.md), [Series III Vol. 01–05](../v3-framing/00-index.md)) with real utility engineering ([Series IV Vol. 01–04](00-index.md)), **how should we architect, stage, simulate, and headlessly verify the Colonize Series IV Substation Demo** (`substation.html` / `src/substation/`) before writing a single line of simulator code?

---

## 1. Executive Architecture: Carrying Forward Proven Invariants & Solving Series III's Five Scaling Gaps

Series IV directly inherits the engineering backbone that made Series II (`flatpack.html`) and Series III (`framing.html`) credible:
- **Deterministic `SiteOS` multi-agent choreography** ([Series II Vol. 05](../v2-collective/05-system-design-and-specifications.md)) extended with **hard electrical safety interlocks** (`ESWC` lock-table and `IEEE 1584` Arc-Flash exclusion gates).
- **Exact closed-form kinematics** (`< 0.1 mm` / `< 0.001 rad` FK/IK round-trip) and **strict `60 Hz` fixed-timestep Rapier3D physics** (`-9.81 m/s²`, `14` solver iterations).
- **The 4-Phase Zero-Drop Force-Transfer Handoff** ([Series III Vol. 03](../v3-framing/03-crew-collaboration-and-coarse-fine-mechanics.md)) repurposed for hoisting `140 kg` finned oil radiators, the `115 kg` conservator, and brittle glazed porcelain `15 kV` condenser bushings.
- **Calibrated LDR architectural daylight rendering** (`< 0.92` sky cap, `RoomEnvironment` IBL `0.56`, far-horizon linear fog, bloom threshold `1.25`) proven in [Series III Vol. 05 §4.4](../v3-framing/05-dual-robot-room-frame-demo-findings.md) — plus crisp emissive `277 V` floodlights, illuminated cabin windows, and subtle `Cadweld` / arc-flash light cues that pop cleanly against the daylight concrete and crushed-rock yard!

Simultaneously, Series IV resolves all five scaling gaps identified in [Series III Vol. 05 §6](../v3-framing/05-dual-robot-room-frame-demo-findings.md):
1. **3-Robot Trade-Specialized Crew:** `ATLAS-SUB` (Heavy Crane/Rigger) + `DEX-MECH` (Mechanical Dress-Out & Dead-Wiring Assembler) + **`VOLT-TECH`** (Insulated HV Switching & `ANSI/NETA` Commissioning Specialist, [Vol. 04](04-substation-crews-and-the-hv-specialist-robot.md)).
2. **Real Coupled Electrical, Dielectric & Thermal Physics Engine:** Modeling live circuit topology, `13.8 kV → 480Y/277 V` (`Dyn1`) transformation, `6–10×` magnetizing inrush, `ASTM D877` oil breakdown vs. `< 1 Torr` vacuum, `IEEE 80` ground touch-voltage, `I²R` bolted-joint Joule heating (viewable on a live FLIR thermal HUD inset!), and 3-phase `A-B-C` induction motor rotation.
3. **3-Station Linear Substation Yard + Dynamic Focus Camera Director:** Smoothly shifting visual focus across the **West `13.8 kV` Prime Generator**, **Center Concrete Oil-Containment Transformer Pad**, and **East `480Y/277 V` Operations & Dewatering Pump Station**.
4. **Tighter Collision & Porcelain Fragility Guards:** Eliminating Series III's broad wall-level EOAT exemptions in favor of component-level standoff corridors (`≥ 150 mm` around glazed porcelain bushings) and zero-cantilever tilt monitoring (`≤ 2.0°` while seating).
5. **Authentic Safety & Commissioning Ablations:** Proving *why* LOTO, `< 1 Torr` vacuum oil fill, `IEEE 80` Cadweld grounding, and `A-B-C` phase-rotation checks are non-negotiable by letting the user break each one live!

---

## 2. Three-Station Substation Yard Layout & Exact World Coordinates

The site occupies a **`28.0 m × 14.0 m`** graded insulating **`#57` crushed-granite substation yard** (`y = 0.00 m`, enclosed by perimeter chain-link utility security fencing with high-voltage danger placards on the north/west/east backdrops, keeping the south camera corridor wide open).

| Zone / Asset | World Center `(X, Y, Z)` | Footprint / Dimensions | Surface & Visual Anchoring |
|---|---|---|---|
| **West Station: `1,500 kW / 13.8 kV` Prime Diesel Power Module** | `(-9.50, 0.00, 0.00) m` | `6.10 m (Z) × 2.44 m (X) × 2.59 m (Y)` ISO container + roof takeoff portal (`y = 4.50 m`) | Rests directly on compacted crushed stone (`y = 0.0 m`). East face houses the `15 kV` draw-out vacuum breaker cabinet, physical red/yellow LOTO hasp, and illuminated `EMCP` digital engine/voltage panel (`0 → 1,800 RPM`, `13.80 kV`). |
| **Center Hero Pad: Concrete Oil-Containment Slab** | `(0.00, 0.00, 0.00) m` | `6.40 m (X) × 5.20 m (Z)` curbed basin (`y_curb = 0.26 m`), central concrete pedestal `3.60 × 2.60 m` (`y_ped = 0.22 m`) | Crisp architectural light-gray concrete basin contrasting sharply against darker crushed stone; perimeter galvanized drainage grating & sump lid; visually signals *"this is the hero unit being built."* |
| **Hero Transformer Tank (`1,500 kVA`, `13.8 kV Δ → 480Y/277 V`)** | `(0.00, 0.22, 0.00) m` | Main steel tank `2.10 m (X) × 1.50 m (Z) × 2.15 m (Y)`; dressed envelope `3.20 × 2.60 × 3.45 m` | Pre-set stripped tank anchored to concrete pedestal under `+2.5 psig` dry N₂; ANSI 70 substation gray powder-coat with `DN80` butterfly flanges, turret covers, nameplate, and diagonal ground pads. |
| **HV Takeoff Gantry & `15 kV GOAB` Switch** | `(-2.25, 0.22, 0.00) m` | Galvanized H-frame steel columns (`Z = ±1.45 m`, `H = 4.50 m`), crossarm carrying 3 porcelain strain insulators + 3-pole `GOAB` disconnect | Spans west edge of concrete pad; receives the `7.5 m` overhead `1/0 AWG ACSR` 3-phase catenary spans (`750 mm` spacing, `15.7 cm` sag) from the West Generator roof portal. |
| **North Component Kitting Skid & Vacuum-Oil Trailer** | `(0.00, 0.00, -4.40) m` | `5.60 m × 1.80 m` steel shipping skid + compact mobile vacuum-degasification & mineral-oil bowser | Stages all field-dressed components neatly in assembly order (4 radiators, conservator, Buchholz, 3 HV + 4 LV bushings in padded wooden cradles, 3 arresters, H-frame gantry steel, copper busbar shunts). |
| **LV `2,000 A` Copper Busway Bridge** | `(+1.65 → +5.45, 1.65, 0.00) m` | Elevated `3.80 m` weatherproof ventilated bus duct on 2 steel piers with open bolted inspection throat at `X = +1.55 m` | Visibly showcases massive dual-stacked solid copper bars (`A, B, C, N`) bolted with `Belleville` spring-washer hardware (`28.75×` higher current than the slender `1/0 ACSR` HV overhead lines!). |
| **East Station: `480Y/277 V` Operations & Dewatering Pump Compound** | `(+9.50, 0.00, 0.00) m` | `NEMA 3R 2,000 A` Switchboard at `(+5.85, 0.0, 0.0)` + Prefab Operations Cabin (`+9.6, 0.0, -1.7`, `4.2 × 3.0 × 2.9 m`, large glazed windows + `2×` `6 m` `277 V` floodlights) + 3-Phase Dewatering Pump & Axial Cooling-Fan Skid (`+9.6, 0.0, +2.0`, `3.6 × 2.2 × 2.1 m`) | Switchboard mounts the East LOTO `480 V` Main Breaker, Feeder `F1` (Lights) & `F2` (Pump) handles, and an elevated legible **Power-Quality Marquee** (`13.80 kV → 480.0Y/277.1 V | 60.00 Hz | 640 kW | PHASE A-B-C`). |
| **Arc-Flash Retreat Park Zone** | `(±2.60, 0.00, -5.80) m` | Outside `3.5 m` radial Arc-Flash Boundary of all switching nodes | Mandatory staging zone where conductive `ATLAS-SUB` and `DEX-MECH` retreat prior to Phase 8–10 live energization. |

---

## 3. Complete Discretized Bill of Materials (BOM)

Every visible subsystem assembled by the robotic crew corresponds to a physical rigid-body / electrical node in `substationSpec.ts`:

| Subsystem | Qty | Component Specification | Unit Mass | Primary Handler(s) | Mechanical / Electrical QA Target |
|---|---|---|---|---|---|
| **Grounding Grid (`IEEE 80`)** | `4` rods + `1` loop + `6` welds | `Ø16 mm × 2.44 m` Cu-clad rods, `#4/0 AWG` bare Cu loop, `IEEE 837` `Cadweld` molds (4 corners + 2 diagonal tank pads) | `28 kg` total | `DEX-MECH` | Molecular copper fusion flash; **`R_g ≤ 5.0 Ω`** (`NETA Gate 1`) |
| **Finned Oil Radiators** | `4` banks (`64` M16 bolts) | Pressed-steel `18`-fin vertical oil coolers w/ `DN80` upper/lower flanges & Viton gaskets | **`140 kg`** each (`560 kg`) | `ATLAS-SUB` (hoist) + `DEX-MECH` (gaskets & star-torque) | `65 N·m` M16 cross-torque; zero vacuum/oil leak |
| **Conservator & Buchholz** | `1` tank + `2` brackets + `1` relay + `1` MOG + `1` breather | `Ø0.56 × 1.65 m` expansion cylinder, `5°`-sloped Buchholz gas relay (arrow → conservator), MOG gauge, orange silica-gel breather | **`115 kg`** tank (`148 kg` total) | `ATLAS-SUB` (tank) + `DEX-MECH` (plumbing & control wire) | Strict **`+5.0°` upward slope** & arrow orientation; trip circuit verified |
| **`15 kV` HV Porcelain Bushings** | `3` (`H1, H2, H3`) | `110 kV BIL` glazed porcelain hollow-stem condenser bushings w/ braided copper draw-leads & brass caps | **`45 kg`** each (`135 kg`) | `ATLAS-SUB` (zero-cantilever vertical crane) + `DEX-MECH` (draw-lead pull & `6× M12` torque) | Hoist tilt **`≤ 2.0°`** (brittle porcelain guard!); `35 N·m` flange, `45 N·m` cap |
| **`600 V` LV Copper Bushings** | `4` (`X1, X2, X3, X0`) | `2,000 A` heavy tin-plated copper stud bushings (`NEMA 4-hole` spade pads) | `18 kg` each (`72 kg`) | `DEX-MECH` (bimanual set + flange torque) | `35 N·m` flange; `X0` neutral bond strap (`NEC 250.30`) |
| **Surge Arresters** | `3` (`12 kV MCOV`) | Station-class `15 kV` duty-cycle MOV arresters + `#2 AWG` Cu ground tails | `14 kg` each (`42 kg`) | `DEX-MECH` | Lifted during Phase 7 `Megger`, restored before Phase 8! |
| **HV H-Frame Gantry & `GOAB`** | `2` columns + `1` crossarm + `1` `GOAB` + `6` insulators | `4.50 m` galvanized wide-flange steel H-frame + 3-pole `15 kV` gang-operated air-break switch + porcelain suspension/post insulators | `310 kg` total | `ATLAS-SUB` (steel erection) + `DEX-MECH` (base anchors & insulators) | `≥ 4.30 m` wire height, `750 mm` Ph-Ph, `420 mm` Ph-G (`RUS 1724E-300`) |
| **`13.8 kV` Overhead Spans & Droppers** | `3` spans + `3` droppers | `1/0 AWG ACSR` (`7.5 m` spans, `15.7 cm` sag) + helical dead-ends + `12-ton` hydraulic hex-die compression lugs w/ oxide inhibitor | `19 kg` total | `ATLAS-SUB` (elevating pull-line assist) + `DEX-MECH` (`12-ton` crimper) | `700 bar` hex-die crimp verification; **`≤ 40 µΩ`** lug contact |
| **`480Y/277 V` Copper Busway Throat** | `4` laminated shunts (`16` `Belleville` bolts) | Flexible C11000 tin-plated copper expansion braids mating `X1–X3, X0` to `2,000 A` busway (`1/2"-13` bolts + `Belleville` conical washers) | `46 kg` total | `DEX-MECH` (calibrated torque wrench) | **`54 N·m`** (`Belleville` just-to-flat); **`≤ 50 µΩ`** `DLRO`; **`ΔT ≤ 10 °C`** FLIR |
| **Vacuum Pull & Mineral Oil Fill** | `1` manifold + `1,350 L` oil | Portable vacuum-oil hose coupling, `< 1.0 Torr` hold, bottom-up `ASTM D3487` Type II oil fill + turret/Buchholz air bleed | `1,180 kg` oil | `DEX-MECH` | **`P_vac ≤ 1.0 Torr`** (rise `≤ 0.5 Torr`), **`BDV ≥ 30 kV`** (`ASTM D877`) |

*(Total dressed transformer mass on central pedestal: `~3,600 kg` stripped tank + `1,150 kg` field-dressed hardware + `1,180 kg` mineral oil ≈ **`5,930 kg`** — matching real `1,500 kVA` liquid-immersed utility specifications!)*

---

## 4. Three-Robot Fleet Architecture (`ATLAS-SUB`, `DEX-MECH`, `VOLT-TECH`)

| Robot | Physical Role & Visual Identity | Kinematic Chain | Specialized Toolbelt / Payloads | Electrical Boundary Privilege |
|---|---|---|---|---|
| **`ATLAS-SUB`** *(Coarse Heavy Rigger)* | Evolved `ATLAS-FRAME` (`500 kg SWL` substation mobile crane, industrial safety yellow/dark slate, 4 heavy outrigger pads) | 6-DOF articulated telescopic boom (`turret = 1.35 m`, `L_boom = 3.20 m`, `L_stick = 2.40–4.40 m` to reach the `4.50 m` HV gantry!) + 2-axis stabilized vertical hoist hook | `RADIATOR_SPREADER_BAR`, `BUSHING_VERTICAL_SLING` (strict `≤ 1.0°` self-leveling porcelain cradle), `GANTRY_CLAMP` | **Conductive — Cold Zone Only.** Must hold `≥ 3.05 m` (`OSHA 1926.1408`) from live HV and retreat `> 3.5 m` outside `AFB` during switching! |
| **`DEX-MECH`** *(Mechanical Dress-Out & Dead-Wiring)* | Evolved `DEX-FRAME` (compact all-terrain mobile base + `1.35 m` vertical mast + dual 7-DOF SRS arms reaching `0.2–3.1 m` height, cobalt/graphite chassis) | Mobile holonomic/tracked chassis + telescoping mast (`shoulder_y ∈ [0.95, 2.30] m`) + dual 7-DOF analytical SRS arms (`L_upper = 0.70 m`, `L_fore = 0.66 m`, `L_wrist = 0.08 m`) | 6-slot waist toolbelt: `PARALLEL_GRIPPER`, `M16_TORQUE_WRENCH` (`35–65 N·m` star pattern), `CADWELD_MOLD_IGNITER`, `HYDRAULIC_12T_CRIMPER`, `BELLEVILLE_DRIVER` (`54 N·m`), `VACUUM_OIL_COUPLER` | **Conductive — ESWC Only.** Interlocked by `SiteOS`: cannot cross concrete pad curb until `VOLT-TECH` certifies `ESWC = TRUE`, and retreats `> 3.5 m` outside `AFB` before energization! |
| **`VOLT-TECH`** *(HV Switching Electrician & `NETA` Specialist)* | **New 3rd Robot** ([Vol. 04](04-substation-crews-and-the-hv-specialist-robot.md)): arc-flash-hardened fiberglass/Nomex substation rover (`0.96 × 0.74 × 0.62 m`, safety amber/white + **bright dielectric-orange FRP boom**) | High-clearance crushed-rock rover (`1.8 m/s`) + **4-DOF `ASTM F711` Telescoping Insulated FRP Hot-Stick Boom (`1.15–2.65 m`)** + **6-DOF FRP-jacketed LOTO/Breaker Arm** + Elevating FLIR/Acoustic Mast | `LOTO_PADLOCK_CARRIER` (West & East keys), `LIVE_DEAD_LIVE_15KV_PROBE`, `GOAB_SWITCH_HOOK`, `ASTM_F855_PPG_CLUSTER`, `NETA_DIAGNOSTIC_PACK` (`2,500 V` Megger, `TTR`, `DLRO`, `ASTM D877` Oil Cell, Ground Tester, Phase Rotation Meter), `LWIR_FLIR_CAMERA` | **HV-Qualified & Dielectric-Isolated.** Sole LOTO custodian; legally authorized to operate inside `13.8 kV` & `480 V` switching zones via insulated hot-stick standoff! |

---

## 5. Dynamic Visual Focus Choreography ("Station Focus Director")

The user explicitly asked that **visual focus track whichever unit is actively being operated on** — centering attention on the **West Generator** during LOTO/start, the **Center Concrete Transformer Pad** during assembly/testing/no-load soak, and the **East Facility** during downstream LOTO and staged light/pump energization.

We design a first-class **`StationFocusDirector`** integrated cleanly with `CameraControls` (always allowing instant user orbit override or manual station-button selection!):

1. **Auto-Follow Station Camera Curves (`followFocus = true` default):**
   - Uses smooth minimum-jerk cubic/quintic damped look-at interpolation (`1.4–2.0 s` glide) between curated framing shots whenever the active phase transitions stations:
     - **`FOCUS_WEST_GEN`:** Frames West `13.8 kV` Prime Generator East switchgear panel, `EMCP` screen, LOTO hasp, roof takeoff bushings, and `VOLT-TECH` approaching.
     - **`FOCUS_CENTER_PAD`:** Hero 3/4 view of the curbed concrete containment pad, transformer dress-out, `ATLAS-SUB` + `DEX-MECH` cooperative rigging, and `4.5 m` H-frame gantry.
     - **`FOCUS_CENTER_CLOSE`:** Tighter architectural elevation during delicate `15 kV` porcelain bushing draw-lead seating, `Cadweld` ground flashes, and `Belleville` LV copper busbar bolting.
     - **`FOCUS_CENTER_NETA`:** Frames `VOLT-TECH` clipped into `H1–H3 / X0–X3` executing the 6-gate `ANSI/NETA` suite with live telemetry plots.
     - **`FOCUS_EAST_FACILITY`:** Frames the East `NEMA 3R` Switchboard, Power-Quality Marquee, Operations Cabin glazed windows, `277 V` floodlight towers, and spinning `480 V` Dewatering Pump & Cooling-Fan Skid.
     - **`FOCUS_YARD_WIDE`:** Establishing wide view showing all three stations, overhead `1/0 ACSR` catenary spans, live glowing flow lines (when toggled), and the entire `13.8 kV → 480Y/277 V` conversion arc at once!
2. **Diegetic Station Focus Cues (Subtle, Non-Gimmicky):**
   - A clean **3-Station Progress Ribbon** at the top of the viewport (`[1 · WEST: 13.8 kV GENERATOR]` → `[2 · CENTER: 1,500 kVA TRANSFORMER]` → `[3 · EAST: 480Y/277 V FACILITY]`) highlighting the active station in amber/emerald with live voltage/status readouts (`LOCKED OUT`, `ESWC / PPG GROUNDED`, `ENERGIZED 13.80 kV`, `ONLINE 640 kW`).
   - Crisp ground-level **Station Perimeter Indicator Strip** (subtle recessed architectural LED/beacon status on each station's equipment panel: Red = Energized / Live, Blue = LOTO Locked Out, Green = Grounded Safe / Online Nominal) so viewers instantaneously read electrical state even without reading HUD text!

---

## 6. Ten-Phase Cooperative Mission State Machine

```mermaid
flowchart TD
    P1["Phase 1 · Dual-End LOTO & PPG Grounding<br/>Focus: WEST GEN → EAST SWBD → CENTER GANTRY<br/>VOLT-TECH locks both ends, Live-Dead-Live, hangs ASTM F855 PPGs (Ground-First!)"] --> P2
    P2["Phase 2 · IEEE 80 Ground Grid & Cadweld<br/>Focus: CENTER CONCRETE PAD<br/>DEX-MECH drives 4 rods, bonds #4/0 Cu loop & 6 exothermic Cadweld joints"] --> P3
    P3["Phase 3 · Radiators, Conservator & 5° Buchholz<br/>Focus: CENTER CONCRETE PAD<br/>ATLAS-SUB hoists 4×140 kg radiators & 115 kg conservator; DEX-MECH gaskets, M16 (65 N·m) & Buchholz"] --> P4
    P4["Phase 4 · Porcelain 15 kV Bushings, Draw-Leads & Arresters<br/>Focus: CENTER PAD (CLOSE)<br/>ATLAS-SUB zero-cantilever vertical hoist (≤2°); DEX-MECH pulls draw-leads, sets LV bushings & arresters"] --> P5
    P5["Phase 5 · H-Frame Gantry, 13.8 kV Overhead & 480 V Busway<br/>Focus: CENTER ↔ WEST & EAST INTERFACES<br/>ATLAS-SUB erects 4.5 m gantry; DEX-MECH strings 1/0 ACSR spans (12-ton crimp) & bolts Belleville LV busbars"] --> P6
    P6["Phase 6 · Vacuum Pull (< 1 Torr) & ASTM D3487 Oil Fill<br/>Focus: CENTER CONCRETE PAD<br/>DEX-MECH couples vacuum rig, holds leak check, bottom-fills 1,350 L oil & bleeds turrets/Buchholz"] --> P7
    P7["Phase 7 · 6-Gate ANSI/NETA ATS-2025 Commissioning<br/>Focus: CENTER PAD (NETA)<br/>VOLT-TECH lifts arresters/PPGs briefly, passes R_g, 2.5 kV Megger/PI, DLRO, TTR, Oil D877 & 87T/Buchholz trips"] --> P8
    P8["Phase 8 · Perimeter Clear, PPG Removal & West Gen Start<br/>Focus: CENTER → WEST GENERATOR<br/>ATLAS & DEX retreat > 3.5 m AFB; VOLT-TECH pulls PPGs (Line-First!), unlocks West Gen & cranks to 13.80 kV"] --> P9
    P9["Phase 9 · Primary No-Load Energization, Inrush & Soak<br/>Focus: WEST → CENTER TRANSFORMER<br/>VOLT-TECH closes GOAB & 15 kV breaker (East still locked!); 6–10× inrush settles; verify 480Y/277 V & A-B-C"] --> P10
    P10["Phase 10 · East Facility Staged Pick-Up & FLIR Sign-Off<br/>Focus: EAST OPERATIONS & PUMP FACILITY<br/>VOLT-TECH unlocks East Main → F1 277 V Lights/Floods ON → F2 480 V Pump 0→1,800 RPM (640 kW) → FLIR ΔT ≤ 10 °C"]
```

---

## 7. Coupled Multi-Physics Simulation Engine (`Rapier3D` + Electrical/Thermal Solver)

To maintain the rigorous physical integrity established in Series II & III without pretending electrical behavior is mere animation, `src/substation/` pairs two synchronized `60 Hz` deterministic engines:

### 7.1 Mechanical & Rigid-Body Physics (`src/substation/physics.ts` — `Rapier3D`)
- Runs at strict **`FIXED_DT = 1/60 s`** under `-9.81 m/s²` gravity.
- Real dynamic rigid bodies for hoisted radiators, conservator, brittle `15 kV` porcelain bushings (continuous tilt-angle & lateral-impulse fracture monitor: tilt `> 2.5°` during turret contact triggers genuine **`PORCELAIN_FRACTURE`**!), dropped M16 bolts/lugs bouncing on the concrete pad, and overhead `1/0 ACSR` sag geometry.
- **Tightened Collision Monitor (`src/substation/collision.ts`):** Upgrades [Series III Vol. 05 §5](../v3-framing/05-dual-robot-room-frame-demo-findings.md) by replacing wall-wide exemptions with **strict per-fastener/per-flange exemptions**, mandatory `≥ 150 mm` standoff corridors around installed glazed porcelain bushings, and a live **`checkElectricalBoundaries()`** guard that instantaneously halts conductive robots if any capsule violates `13.8 kV MAD` (`0.66 m`) or `AFB` (`3.5 m` during live switching).

### 7.2 Quasi-Static 3-Phase Electrical, Dielectric & Thermal Engine (`src/substation/electricalPhysics.ts`)
Computes real physical electrical quantities every `60 Hz` tick directly from the physical mechanical assembly state (not scripted booleans!):

1. **Circuit Connectivity & Energization Graph:** Traces live node potentials (`V_gen`, `V_goab`, `V_H1..H3`, `V_X1..X3`, `V_swbd`, `V_lights`, `V_pump`) through real mechanical switch states (`genRunning`, `westBreakerClosed`, `goabClosed`, `ppgInstalled`, `eastMainClosed`, `f1Closed`, `f2Closed`), plus physical conductor/lug completion and `X0` neutral grounding.
2. **Magnetizing Inrush & Steady-State Power Flow:**
   - Upon primary energization, generates the physical `6–10×` FLA decaying inrush waveform ($i_{\text{inrush}}(t)$ with 2nd-harmonic ratio displayed on an interactive HUD oscillograph!) and verifies `87T` harmonic restraint holds while dead-short faults (e.g., forgetting to remove PPGs!) trip instantaneously (`< 50 ms`) with `31 kA` fault clearing!
   - Under East facility load, computes exact primary/secondary currents ($I_{\text{LV}} = S / (\sqrt{3}\,V_{\text{LV}})$, $I_{\text{HV}} = I_{\text{LV}} / 28.75$), voltage drop across the `5.75%` transformer impedance (`V_LV` sagging slightly from `480.0 V` no-load to `~475.8 V` at `640 kW`), and generator governor frequency dip/recovery (`60.00 → 59.65 → 60.00 Hz`) on pump start!
3. **Dielectric, Insulation & Ground-Grid Model:**
   - Oil `ASTM D877` breakdown voltage $V_{\text{BDV}}$ and `IEEE 43` Polarization Index `PI` derive directly from whether Phase 6 achieved **`P_vac ≤ 1.0 Torr`** and turret air bleed (`BDV = 42 kV, PI = 2.65` when vacuum-filled vs. `BDV = 16 kV, PI = 1.15` when poured at atmospheric pressure!).
   - Ground resistance $R_g$ derives directly from the number of completed `Cadweld` rod/tank bonds (`R_g = 2.8 Ω` with `6/6` Cadwelds vs. `68 Ω` if skipped → lethal touch-voltage calculation!).
4. **Contact-Resistance Thermal Model (Feeding Live FLIR View):**
   - Each bolted `Belleville` busbar joint and `1/0 ACSR` lug tracks its actual seated torque $\tau_i \to$ contact resistance $R_c(\tau_i) \in [15\text{ µΩ}, 2{,}500\text{ µΩ}] \to$ first-order thermal rise:
   $$\frac{dT_i}{dt} = \frac{I^2\,R_c(\tau_i) - hA\,(T_i - T_{\text{amb}})}{C_{\text{th}}}$$
   A properly torqued `54 N·m` joint stabilizes at `T ≈ 31 °C` (`ΔT = +6 °C`); an under-torqued `12 N·m` bolt glows crimson-white at `T > 135 °C` on `VOLT-TECH`'s FLIR scan!
5. **3-Phase Phase-Sequence Induction Motor Model:**
   - Computes the phase-sequence sign $s_{\text{seq}} = \text{sign}\!\left(\text{phase}(X_2 - X_1)\right) \in \{+1\text{ (A-B-C)}, -1\text{ (C-B-A)}\}$ directly from actual physical LV lead wiring; drives the East Dewatering Pump & Axial Fan rotor angular velocity $\omega_{\text{pump}}$ forward or backward — tripping the reverse-phase protection relay if `X1/X2` are transposed!

---

## 8. Interactive Simulation Modes & Live Fault Injection

Continuing Colonize's philosophy *"built to be poked at"* (interactive ablations that prove physical invariants by letting the user break them), the simulator provides **6 modes** plus live mid-run fault-injection triggers:

| Mode | Purpose & Triggered Physical Behavior |
|---|---|
| **`FULL_RECOVERY`** *(Default)* | Complete 10-phase build with **3 realistic autonomous field fault recoveries**: (1) `H2` porcelain bushing slight alignment excursion caught by verticality guard & smoothly re-centered before seating, (2) Phase-B `480 V` `Belleville` busbar bolt under-torqued (`2,400 µΩ`) caught by `VOLT-TECH` `DLRO` in Gate 3 & re-torqued by `DEX-MECH` to `54 N·m`, and (3) `DETC` tap off by `+2.5%` caught by `TTR` Gate 4 & re-indexed to `Nom` before energization! |
| **`NOMINAL`** | Clean, fault-free 10-phase execution from Dual-End LOTO through `640 kW` East Facility energization and FLIR sign-off. |
| **`LOTO_VIOLATION_ARC`** *(Ablation 1)* | Deliberately skips Phase 1 LOTO & Live-Dead-Live; conductive `DEX-MECH` approaches the live `13.8 kV` takeoff → triggers immediate **`ARC_FLASH_BOUNDARY_FAULT`** (`OSHA 1910.269 / IEEE 1584` interlock halt with arc-flash blast telemetry), proving why LOTO & `VOLT-TECH` are mandatory. |
| **`SKIPPED_VACUUM_OIL_FAIL`** *(Ablation 2)* | Pours mineral oil atmospherically without `< 1 Torr` vacuum → entrained air collapses `ASTM D877` breakdown to `16 kV` (`< 30 kV`) & `PI = 1.15` (`< 2.0`), failing **NETA Gate 5 (`OIL_DIELECTRIC_FAIL`)** and blocking energization! |
| **`MISSING_GROUND_GRID`** *(Ablation 3)* | Omits `IEEE 80` `Cadweld` ground grid → `R_g = 68 Ω > 5.0 Ω` fails **NETA Gate 1 (`GROUND_GRID_FAIL`)** with computed lethal pad touch voltage (`> 480 V`). |
| **`SWAPPED_PHASE_ROTATION`** *(Ablation 4)* | Transposes `X1 / X2` LV bus leads (bypassing pre-load phase meter) → East `480 V` Dewatering Pump visibly spins **in reverse (`C–B–A`)** and trips `REVERSE_PHASE_FAULT`, demonstrating why three-phase rotation commissioning is critical! |

---

## 9. Headless Verification Matrix (`tests/substation_cell.test.ts` — `T0–T8`)

Before browser visual polish or video capture, nine deterministic headless Vitest suites must pass `100%` without WebGL:

| Test | Verification Assertion |
|---|---|
| **`T0`** | Exact analytical FK/IK round-trip **`< 0.1 mm`** & **`< 0.001 rad`** across `ATLAS-SUB` (6-DOF crane), `DEX-MECH` (mobile-mast 7-DOF dual arms), and `VOLT-TECH` (4-DOF FRP hot-stick boom + 6-DOF LOTO arm). |
| **`T1`** | **`NOMINAL`** completes all 10 phases: dual-end LOTO, `6/6` Cadwelds (`R_g ≤ 5 Ω`), `4/4` radiators, conservator + `5°` Buchholz, `3/3` HV (`≤ 2°` tilt) + `4/4` LV bushings, `4.5 m` gantry + `1/0 ACSR` spans + `Belleville` LV busbars, `< 1 Torr` vacuum + oil fill, `6/6` NETA gates PASS, primary inrush & soak, and East Facility online at **`~640 kW` (`480.0Y/277.1 V`, `A-B-C`, FLIR `ΔT ≤ 10 °C`)** with `0` collision violations and `0` boundary violations. |
| **`T2`** | **`FULL_RECOVERY`** autonomously detects and resolves all 3 injected faults (bushing re-center, loose Phase-B `Belleville` bolt via `DLRO`, wrong `DETC` tap via `TTR`) and completes online with `0` unrecovered faults. |
| **`T3`** | **Safety Interlock Proof:** Asserts strict ordering invariant across the full trace: `PPG` install strictly **ground-end before line-end**, `PPG` removal strictly **line-end before ground-end**, `ATLAS/DEX` strictly outside `3.5 m` `AFB` whenever `busEnergized = true`, and East `480 V` Main Breaker strictly `OPEN` during primary no-load energization! |
| **`T4`** | **`LOTO_VIOLATION_ARC`** halts cleanly on `ARC_FLASH_BOUNDARY_FAULT` before mechanical contact with energized `13.8 kV` bus. |
| **`T5`** | **`SKIPPED_VACUUM_OIL_FAIL`** yields `ASTM D877 < 30 kV`, `PI < 2.0`, and halts at `OIL_DIELECTRIC_FAIL` without energizing the transformer. |
| **`T6`** | **`MISSING_GROUND_GRID`** yields `R_g > 25 Ω` and halts at `GROUND_GRID_FAIL`. |
| **`T7`** | **`SWAPPED_PHASE_ROTATION`** drives negative rotor velocity ($\omega_{\text{pump}} < 0$) and trips `REVERSE_PHASE_FAULT`. |
| **`T8`** | **`60 Hz` Jitter Determinism:** Synthetic `12–48 ms` frame deltas at `2×` speed produce bit-identical final power (`640 kW`), `6/6` NETA passes, and `0` violations. |

---

## 10. Proposed Modular Codebase Layout (`src/substation/`)

Following the clean modular split of `src/framing/`, the planned implementation adds a standalone entry point `substation.html` and zero coupling to earlier demos:

- `src/substation/types.ts` — Strongly typed state snapshots for all 3 robots, electrical nodes, NETA telemetry, thermal map, and station focus cues.
- `src/substation/substationSpec.ts` — Exact coordinates, component BOM, mass/torque/clearance specs, overhead catenary tables, and curated station camera presets.
- `src/substation/kinematics.ts` — Analytical FK/IK modules for `ATLAS-SUB`, `DEX-MECH` (reusing verified 7-DOF SRS math), and **`VOLT-TECH`** (4-DOF FRP hot-stick + 6-DOF LOTO arm).
- `src/substation/electricalPhysics.ts` — Live 3-phase circuit graph, `Dyn1` step-down solver, magnetizing inrush waveform, `ASTM D877` oil/vacuum model, `IEEE 80` grounding, `I²R` FLIR thermal rise, and `A-B-C` motor dynamics.
- `src/substation/physics.ts` & `src/substation/collision.ts` — `60 Hz` Rapier3D rigid-body world (hoist pendulum, porcelain fracture guard, dropped hardware) + strict per-component collision & `NFPA 70E / IEEE 1584` boundary monitor.
- `src/substation/simulation.ts` — Deterministic 10-phase `SiteOS` mission state machine + 6 modes + live fault injection.
- `src/substation/renderer/` — Calibrated LDR architectural daylight substation scene (`scene.ts`, `materials.ts`, `robotVisuals.ts`, `substationVisuals.ts` with glowing `277 V` cabin windows, floodlight beams, spinning pump/fans, live canvas Power-Quality Marquee, subtle Cadweld flashes, and FLIR inset).
- `src/substation/ui/hud.ts` — Clean 3-Station Focus Ribbon, compact NETA 6-gate checklist, live electrical/inrush telemetry oscillograph, FLIR joint thermometer, and interactive mode/fault controls.
- `tests/substation_cell.test.ts` — Headless `T0–T8` Vitest suite.

---

## 11. Open Design Questions for Review Before Implementation

Before writing any Series IV simulator code, we should align on four targeted design choices:

1. **Confirm the 3rd Robot (`VOLT-TECH`) Visual & Operational Role:** Our research strongly justifies adding `VOLT-TECH` (fiberglass-insulated HV switching & `ANSI/NETA` rover with `2.4 m` orange FRP hot-stick) so conductive `DEX-MECH` never breaks `OSHA 1910.269 / IEEE 1584` rules. Are you happy with this 3-robot crew (`ATLAS-SUB` + `DEX-MECH` + `VOLT-TECH`)?
2. **Confirm the Target East Facility (`Operations Cabin + 277 V Floodlights + 480 V 3-Phase Dewatering Pump Skid`):** This keeps the instant *"lights snapping ON inside a small building"* payoff (via genuine commercial `277 V` lighting!) while adding a visibly spinning `480 V` 3-phase pump/fan skid that justifies `1,500 kVA` and demonstrates `A-B-C` phase rotation. Does that hit the exact visual weight you envisioned, or would you prefer tweaking the East facility appearance (e.g., adding a water discharge pipe/basin or radar/comms dish)?
3. **Depth of Visual Dress-Out on the Concrete Slab:** Do you want to see every major sub-assembly placed step-by-step — **4 finned radiators (with M16 star-pattern bolting), top conservator + `5°` Buchholz relay, 3 tall porcelain `15 kV` HV bushings (with visible copper draw-lead pull!), 4 LV bushings, 3 surge arresters, 4.5 m H-frame gantry + overhead `1/0 ACSR` wire spans, Cadweld ground flashes, vacuum/oil hose fill, and bolted copper LV busbars** — at crisp watchable demo pacing (~`2.5–3.5 min` at `1×` real time)?
4. **Live Focus Camera Behavior:** Defaulting to **"Auto-Follow Active Station"** (gliding smoothly West Generator → Center Concrete Pad → East Operations Facility as each task executes, while instantly yielding whenever the user drags the mouse or clicks a station button) directly addresses your staging request. Should we also include an optional **FLIR Thermal Overlay toggle** during Phase 10 so viewers can inspect the live heat map on every bolted busbar and bushing cap?

---

## References

1. Colonize Series IV Vol. 01–04: [Power Triplets & Architecture](01-power-triplets-and-substation-architecture.md), [Transformer Dress-Out & Joining](02-transformer-dressout-buswork-and-joining.md), [LOTO, NETA QA & Energization](03-loto-energization-and-commissioning-qa.md), and [Substation Crews & `VOLT-TECH`](04-substation-crews-and-the-hv-specialist-robot.md).
2. Colonize Series III Vol. 01–05, especially [Vol. 05: Dual-Robot Room Frame Demo Retrospective](../v3-framing/05-dual-robot-room-frame-demo-findings.md).
3. Colonize Series II Vol. 05 ([`05-system-design-and-specifications.md`](../v2-collective/05-system-design-and-specifications.md)) and Vol. 06 ([`06-bimanual-flatpack-cabinet-demo.md`](../v2-collective/06-bimanual-flatpack-cabinet-demo.md)).
4. IEEE Std C57.93-2019, ANSI/NETA ATS-2025, NFPA 70E-2024, OSHA `29 CFR 1910.269`, IEEE Std 80-2013, IEEE Std 1584-2018, and NFPA 70-2023 (*NEC*).
