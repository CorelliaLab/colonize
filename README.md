# Colonize — Dual-Robot Construction Framing, Flat-Pack Assembly & Robotics Monographs

- **Project Overview & Landing Page:** https://corellialab.github.io/colonize/
- **Series III Flagship Demo — Dual-Robot (Coarse + Fine) Freestanding Room Frame Cell (`ATLAS-FRAME` + `DEX-FRAME` · Rapier3D):** https://corellialab.github.io/colonize/framing.html
  - Two collaborating robots build a `3.66 m × 3.05 m × 2.44 m` (`12' × 10' × 8'`) freestanding raw-stud `2×4` room frame (including 1 window wall & 1 door wall) on a cured concrete slab
  - Every single stud placed & SDWS-screwed individually on the flat assembly apron, tilted up by `ATLAS-FRAME`'s balanced 2-point spreader, match-drilled & bolted with `13 × 1/2"` `Titen HD` concrete slab anchors, braced with temporary `68°` steel kickers + flush `Method LIB` galvanized diagonal straps, tied across all 4 California corners + overlapping double top plates, and certified under an orthogonal `600 N` lateral proof-load test
  - 5 interactive engineering modes: **Full Build + Fault Recovery**, **Clean Nominal**, **No Method LIB (Racking Ablation)**, **Untied Corners (Seam Tear-Open)**, and **Early Release (Rapier3D Gravity Collapse)**
  - Continuous `60 Hz` dual-robot zero-clipping collision verification (`0` violations verified headlessly by Vitest `T0–T7`)
- **Series II Precision Demo — Bimanual 7-DOF Flat-Pack Cabinet Cell (Rapier3D + Toolbelt + Zero-Clipping):** https://corellialab.github.io/colonize/flatpack.html
- **Series II Site Overview (5 Dynamic-Range Construction Collective Builds):** https://corellialab.github.io/colonize/collective.html
- **Research Monographs (Series III Framing + Series II Collective + Series I v1 Archive):** https://corellialab.github.io/colonize/monographs.html
- **Version 1 Archive (Bio-Inspired Stigmergic Swarm Era):**
  - **v1.1 Corbelled Lunar Vault Swarm:** https://corellialab.github.io/colonize/v1/vault.html
  - **v1.0 Underground Voxel Moonbase:** https://corellialab.github.io/colonize/v1/voxel.html
  - **Series I Monographs (Vol. 00–11):** https://corellialab.github.io/colonize/monographs.html#v1/00-index

---

## Why Version 2 Pivoted Away from "Swarm Math"

Real habitats — whether on an off-grid terrestrial lot or on the Moon and Mars — are not uniform brick-stacking problems. Structure is ~20% of a building; the remaining 80% is **multi-trade MEP integration, messy continuum/granular physics (wet concrete, soil excavation, gravity hydraulics), millimeter tolerances on doors/windows/fixtures, active workholding, material kitting, and inspection gates**.

**Colonize v2** synthesizes real-world **Construction Sites**, **Automotive / Intermodal Port / Shipbuilding Logistics**, and **Aerospace / NewSpace Manufacturing** into a deterministic **Site Operating System (`SiteOS`)** commanding a **5-archetype heterogeneous robot collective** (`ATLAS-CRANE`, `TERRA-CIV`, `FRAME-MAC`, `DEX-MEP`, `SURVEY-KIT`) equipped with standardized **ISO 9409-1 quick-change EOAT tool racks** and balanced **DFAA interfaces**.

## Five Dynamic-Range Benchmark Builds

Every build keeps structural framing **raw and exposed** (zero opaque drywall hiding the work) and physically transports parts from the staged Laydown Yard / Kitting Bay with articulated IK arms and live functional QA gates:

| # | Benchmark Build | Dynamic-Range Axis Proven | Payload & Tolerance | Messy / Functional Physics |
|---|---|---|---|---|
| **01** | **Flat-Pack Vanity & Cabinet** | Micro-dexterity, single-discipline benchtop cell | `12 g` dowels – `18.5 kg` basin · `±0.25 mm` | Bimanual dowel insertion, `4.2 N·m` cam-locks, articulated hinge swing QA + *Hinge Bind Fault* |
| **02** | **Isolated Free-Standing Bathroom (Exposed Studs)** | Peak multi-trade density in a `3.0 × 2.4 m` footprint | `0.6 kg` boxes – `1,150 kg` slab · `±1.5 mm` / `2.1%` | **Wet concrete pour + vibratory screeding** (`±18 → 2.1 mm`), Dusty BIM floor print, raw `2×4` framing w/ door & window frames, sloped DWV + PEX + `20 A` GFCI live power + *Grade & Shim Faults* |
| **03** | **Prefabricated Wet-Wall & Mechanical Core** | **Factory-to-Field Marriage** (Auto BIW + Shipyard On-Unit) | `4.5 kg` manifolds – `950 kg` module · `±0.5 → ±2 mm` | Clean factory NAAMS jig + bench hydrostatic QA → heavy crane marriage lift onto outdoor NAAMS pins & quick-connect umbilical |
| **04** | **Remote Power Drop (150 kW Generator Retrofit)** | Heavy rigging + as-built LiDAR scan retrofit + fine electrical | `50 g` lugs – `2,400 kg` generator · `±1.5 mm` scan | LiDAR point-cloud scan of weathered concrete shelter, masonry anchoring, bent EMT conduit, THHN wire pulling & live shelter lighting |
| **05** | **Off-Grid Sewage & Water Utility System** | Messy earthwork + unforgiving gravity hydraulics | `8.5 kg` valves – `2,800 kg` tank · `2.08%` slope | **Deformable terrain pit/trench excavation + spoil berm**, crushed gravel bed, `2.08%` laser grade plane, live hydraulic flush & pump cycle + *Zero-Slope Belly Clog Fault* |

---

## Series III Research Monographs (`docs/v3-framing/` — Active)

Rendered online with KaTeX, Mermaid diagrams, dark/paper themes, and a **v3 / v2 / v1 Series Switcher** at [monographs.html](https://corellialab.github.io/colonize/monographs.html):

- **INDEX:** [Series III Master Index, Scope & Glossary](./docs/v3-framing/00-index.md)
- **VOL. 01:** [Wall Framing Anatomy, Ground Assembly & Tilt-Up Erection on a Concrete Slab](./docs/v3-framing/01-wall-framing-anatomy-and-slab-erection.md)
- **VOL. 02:** [Fastening Schedules, Concrete Anchoring, Wall-to-Wall Tie-In & Structural Verification QA](./docs/v3-framing/02-fastening-anchoring-and-structural-qa.md)
- **VOL. 03:** [Minute Details of Framing Crew Collaboration & Coarse-Fine Robotic Manipulation Mechanics](./docs/v3-framing/03-crew-collaboration-and-coarse-fine-mechanics.md)
- **VOL. 04:** [Proposed System Design & Implementation Plan — Dual-Robot Freestanding Room Frame Demo](./docs/v3-framing/04-system-design-and-demo-plan.md)

## Series II Research Monographs (`docs/v2-collective/`)

- **INDEX:** [Series II Master Index, v1 → v2 Pivot & Glossary](./docs/v2-collective/00-index.md)
- **VOL. 01:** [Real-World Construction — Job-Site Roles, Techniques, Tolerances & Field Robotics](./docs/v2-collective/01-construction-industry-and-job-sites.md)
- **VOL. 02:** [Heavy Manufacturing, Steel Mills, Intermodal Ports, Shipyards & Material Logistics](./docs/v2-collective/02-manufacturing-ports-and-logistics.md)
- **VOL. 03:** [Aerospace & NewSpace Manufacturing and Construction (SpaceX, Relativity, Rocket Lab, FAUB)](./docs/v2-collective/03-aerospace-and-newspace-construction.md)
- **VOL. 04:** [Cross-Domain Alignment, Missing Links & The Automated Collective Pipeline](./docs/v2-collective/04-cross-domain-alignment-and-collective-architecture.md)
- **VOL. 05:** [System Design, Formal Specifications, Fleet Taxonomy & 2026 3D Engine Trade Study](./docs/v2-collective/05-system-design-and-specifications.md)
- **VOL. 06:** [Bimanual 7-DOF Flat-Pack Cabinet Assembly Cell — Experimental Findings, Fault Recovery & Scaling Limits](./docs/v2-collective/06-bimanual-flatpack-cabinet-demo.md)

*Archived Series I Monographs (Version 1 Bio-Swarm Era, Vol. 00–11) live cleanly under [`docs/v1-swarm/`](./docs/v1-swarm/00-index.md).*

---

## Quick Start & Verification

```bash
# Install dependencies
npm ci

# Run headless test suites (v2 Collective 5-build + fault ablations AND v1.1 Rapier3D ablations)
npm run verify:v2

# Build complete multi-page GitHub Pages site into dist_site/
npm run build

# Launch local dev server
npm run dev
```
