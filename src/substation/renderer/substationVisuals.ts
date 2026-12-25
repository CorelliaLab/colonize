import * as THREE from 'three';
import {
  ARC_FLASH_BOUNDARY_M,
  COMPONENT_MAP,
  EAST_CABIN_CENTER,
  EAST_F1_BREAKER_POS,
  EAST_F2_BREAKER_POS,
  EAST_MAIN_BREAKER_POS,
  EAST_PUMP_CENTER,
  EAST_SWBD_CENTER,
  evaluateAcsrCatenaryPoint,
  evaluateHvDropperPoint,
  GANTRY_CROSSARM_Y,
  GANTRY_X,
  HV_PHASE_Z,
  KITTING_D,
  KITTING_DECK_Y,
  KITTING_SKID_CENTER,
  KITTING_W,
  PAD_CURB_Y,
  PAD_D,
  PAD_FLOOR_Y,
  PAD_PEDESTAL_D,
  PAD_PEDESTAL_W,
  PAD_PEDESTAL_Y,
  PAD_W,
  PPG_GROUND_STUD_POS,
  PPG_LINE_CLAMP_POSITIONS,
  SUBSTATION_COMPONENTS,
  TANK_GROUND_PADS,
  TX_COIL_X,
  TX_HV_BUSHING_X,
  TX_HV_BUSHING_Z,
  TX_HV_CAP_Y,
  TX_LV_BUSHING_Z,
  TX_LV_THROAT_Y,
  TX_ROOF_Y,
  TX_SKID_TOP_Y,
  TX_TANK_D,
  TX_TANK_H,
  TX_TANK_W,
  TX_TURRET_TOP_Y,
  VACUUM_RIG_POS,
  WEST_GEN_BREAKER_POS,
  WEST_GEN_CENTER,
  WEST_PORTAL_X,
  YARD_D,
  YARD_W,
} from '../substationSpec.ts';
import type { SubstationSnapshot, Vec3 } from '../types.ts';
import { SubstationMaterials, tempToFlirColor } from './materials.ts';

function buildPorcelainShedGroup(height: number, baseR: number, sheds: number, mats: SubstationMaterials): THREE.Group {
  const g = new THREE.Group();
  // Core insulator column
  const core = new THREE.Mesh(new THREE.CylinderGeometry(baseR * 0.55, baseR * 0.68, height, 14), mats.porcelainBrown);
  core.castShadow = true;
  g.add(core);
  // Glazed ceramic weather sheds
  for (let i = 0; i < sheds; i++) {
    const t = (i + 0.5) / sheds;
    const r = baseR * (1.0 - t * 0.25);
    const shed = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.68, r, height / (sheds * 1.6), 16), mats.porcelainBrown);
    shed.position.y = -height * 0.44 + t * height * 0.84;
    shed.castShadow = true;
    g.add(shed);
  }
  // Base flange & brass top terminal cap
  const flange = new THREE.Mesh(new THREE.CylinderGeometry(baseR * 1.12, baseR * 1.12, 0.045, 16), mats.galvanizedSteel);
  flange.position.y = -height * 0.5 + 0.022;
  g.add(flange);
  const cap = new THREE.Mesh(new THREE.CylinderGeometry(baseR * 0.5, baseR * 0.5, 0.1, 14), mats.brass);
  cap.position.y = height * 0.5 + 0.04;
  g.add(cap);
  return g;
}

function makeTubeFromPoints(pts: Vec3[], radius: number, mat: THREE.Material, tubularSegs = 22): THREE.Mesh {
  const curve = new THREE.CatmullRomCurve3(pts.map((p) => new THREE.Vector3(p.x, p.y, p.z)));
  const geo = new THREE.TubeGeometry(curve, tubularSegs, radius, 8, false);
  const m = new THREE.Mesh(geo, mat);
  m.castShadow = true;
  return m;
}

/**
 * Complete Grounded 3-Station Substation World Visuals:
 * - Zero floating geometry: every generator, pier, gantry, busway, cabin, floodlight mast & pump skid sits on concrete footings!
 * - Animated power-transfer components: GOAB 3-pole knife blades, West & East LOTO padlocks & breaker handles,
 *   radiator DN80 butterfly valves, MOG oil-level needle, DETC tap wheel, rising HV copper draw-leads,
 *   ASTM F855 PPG ground jumpers, power-flow pulse beads, glowing 277 V windows/floods, spinning 480 V pumps/fans/water weir,
 *   and FLIR thermal hotspot color overlay!
 */
export class SubstationWorldVisual {
  public readonly root = new THREE.Group();
  private mats: SubstationMaterials;

  // Dynamic Component Meshes keyed by SubstationComponentSpec.id
  private compMeshes = new Map<string, THREE.Object3D>();
  private drawLeadMeshes = new Map<string, THREE.Mesh>();
  private jointThermalSpheres = new Map<string, { mesh: THREE.Mesh; mat: THREE.MeshStandardMaterial }>();

  // Moving Power-Transfer Parts
  private genFanRotor!: THREE.Group;
  private westVcbCarriage!: THREE.Mesh;
  private westLotoLock!: THREE.Group;
  private eastLotoLock!: THREE.Group;
  private eastMainHandle!: THREE.Mesh;
  private eastF1Handle!: THREE.Mesh;
  private eastF2Handle!: THREE.Mesh;
  private goabBlades: THREE.Group[] = [];
  private goabHandle!: THREE.Mesh;
  private radiatorValveHandles: THREE.Mesh[] = [];
  private mogNeedle!: THREE.Mesh;
  private detcWheel!: THREE.Group;
  private x0NeutralStrap!: THREE.Mesh;
  private tankGroundRisers: THREE.Mesh[] = [];
  private ppgJumpers: THREE.Mesh[] = [];
  private ppgGroundClamp!: THREE.Mesh;
  private vacuumHose!: THREE.Mesh;
  private afbRing!: THREE.Mesh;
  private afbMat!: THREE.MeshBasicMaterial;
  private coreHumRing!: THREE.Mesh;
  private arcFlashLight!: THREE.PointLight;
  private arcFlashSphere!: THREE.Mesh;

  // East Facility Live Loads (277 V Lights + 480 V Pump Skid)
  private cabinInteriorLight!: THREE.PointLight;
  private floodLights: THREE.PointLight[] = [];
  private pumpFlywheels: THREE.Group[] = [];
  private pumpCoolingFans: THREE.Group[] = [];
  private pressureNeedle!: THREE.Mesh;
  private waterWaterfall!: THREE.Mesh;
  private waterPoolMat!: THREE.MeshStandardMaterial;

  // Live Power-Flow Pulse Beads (Amber 13.8 kV HV + Emerald 480Y/277 V LV)
  private hvPulseBeads: { mesh: THREE.Mesh; phase: 0 | 1 | 2; offset: number }[] = [];
  private lvPulseBeads: { mesh: THREE.Mesh; phase: 0 | 1 | 2; offset: number }[] = [];

  // Dropped dynamic bolts
  private droppedMeshes = new Map<string, THREE.Mesh>();
  private droppedGroup = new THREE.Group();

  // Real Rapier3D Dynamic Construction Barricades
  private obstacleMeshes = new Map<string, THREE.Group>();
  private obstacleGroup = new THREE.Group();

  // Live Online A* Planned Path Ribbons (DEX cyan, VOLT amber)
  private dexPathLine!: THREE.Line;
  private voltPathLine!: THREE.Line;
  private dexPathDots = new THREE.Group();
  private voltPathDots = new THREE.Group();

  // Wind Gust Aerodynamic Streak Lines
  private windGroup = new THREE.Group();
  private windStreaks: THREE.Mesh[] = [];

  // Thermal FLIR visual mode flag
  private flirOverlay = false;
  private flirTintTargets: { mesh: THREE.Mesh; origMat: THREE.Material; flirMat: THREE.MeshStandardMaterial }[] = [];
  private pumpAngleRad = 0;

  constructor(mats: SubstationMaterials) {
    this.mats = mats;
    this.buildYardAndConcretePad();
    this.buildWestGeneratorStation();
    this.buildCenterTransformerBase();
    this.buildEastBuswayAndFacility();
    this.buildDynamicComponents();
    this.buildPowerFlowPulsesAndOverlays();
    this.buildInteractivePhysicsOverlays();
    this.root.add(this.droppedGroup);
    this.root.add(this.obstacleGroup);
  }

  public setFlirOverlay(enabled: boolean): void {
    this.flirOverlay = enabled;
    for (const item of this.flirTintTargets) {
      item.mesh.material = enabled ? item.flirMat : item.origMat;
    }
    for (const jt of this.jointThermalSpheres.values()) {
      jt.mesh.visible = enabled;
    }
  }

  private registerFlirMesh(mesh: THREE.Mesh): void {
    const origMat = mesh.material as THREE.Material;
    const flirMat = new THREE.MeshStandardMaterial({
      color: '#1e3a8a',
      emissive: '#1e3a8a',
      emissiveIntensity: 0.35,
      roughness: 0.55,
    });
    this.flirTintTargets.push({ mesh, origMat, flirMat });
  }

  private buildYardAndConcretePad(): void {
    // Broad outer terrain apron + graded #57 crushed-granite substation yard
    const outer = new THREE.Mesh(
      new THREE.PlaneGeometry(140, 140),
      new THREE.MeshStandardMaterial({ color: '#78756e', roughness: 0.96 }),
    );
    outer.rotation.x = -Math.PI / 2;
    outer.position.y = -0.02;
    outer.receiveShadow = true;
    this.root.add(outer);

    const yard = new THREE.Mesh(new THREE.BoxGeometry(YARD_W, 0.06, YARD_D), this.mats.crushedStone);
    yard.position.set(0, -0.03, 0);
    yard.receiveShadow = true;
    this.root.add(yard);

    // Subtle perimeter steel fence posts on North edge (keeps South camera open!)
    const postGeo = new THREE.CylinderGeometry(0.035, 0.035, 2.2, 8);
    for (let x = -13.5; x <= 13.5; x += 3.0) {
      const p = new THREE.Mesh(postGeo, this.mats.galvanizedSteel);
      p.position.set(x, 1.1, -7.65);
      this.root.add(p);
    }
    const topRail = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 27.0, 8), this.mats.galvanizedSteel);
    topRail.rotation.z = Math.PI / 2;
    topRail.position.set(0, 2.15, -7.65);
    this.root.add(topRail);

    // CENTER CONCRETE OIL-CONTAINMENT SLAB (NEC 450.27 / IEEE 980)
    const basinFloor = new THREE.Mesh(new THREE.BoxGeometry(PAD_W, PAD_FLOOR_Y, PAD_D), this.mats.concrete);
    basinFloor.position.set(0, PAD_FLOOR_Y / 2, 0);
    basinFloor.receiveShadow = true;
    this.root.add(basinFloor);

    // 4 concrete oil-containment curb walls
    const curbT = 0.2;
    const nCurb = new THREE.Mesh(new THREE.BoxGeometry(PAD_W, PAD_CURB_Y, curbT), this.mats.concrete);
    nCurb.position.set(0, PAD_CURB_Y / 2, -PAD_D / 2 + curbT / 2);
    nCurb.castShadow = true;
    nCurb.receiveShadow = true;
    const sCurb = nCurb.clone();
    sCurb.position.z = PAD_D / 2 - curbT / 2;
    const wCurb = new THREE.Mesh(new THREE.BoxGeometry(curbT, PAD_CURB_Y, PAD_D - curbT * 2), this.mats.concrete);
    wCurb.position.set(-PAD_W / 2 + curbT / 2, PAD_CURB_Y / 2, 0);
    wCurb.castShadow = true;
    wCurb.receiveShadow = true;
    const eCurb = wCurb.clone();
    eCurb.position.x = PAD_W / 2 - curbT / 2;
    this.root.add(nCurb, sCurb, wCurb, eCurb);

    // Galvanized steel oil-containment drainage grating strips around pedestal
    const grate = new THREE.Mesh(new THREE.BoxGeometry(PAD_W - 0.5, 0.025, PAD_D - 0.5), this.mats.galvanizedSteel);
    grate.position.set(0, 0.14, 0);
    grate.receiveShadow = true;
    this.root.add(grate);

    // Raised Reinforced Concrete Transformer Pedestal
    const ped = new THREE.Mesh(new THREE.BoxGeometry(PAD_PEDESTAL_W, PAD_PEDESTAL_Y, PAD_PEDESTAL_D), this.mats.concrete);
    ped.position.set(0, PAD_PEDESTAL_Y / 2, 0);
    ped.castShadow = true;
    ped.receiveShadow = true;
    this.root.add(ped);

    // Two Concrete Gantry Column Anchor Piers on West Curb
    for (const gz of [-1.45, 1.45]) {
      const pier = new THREE.Mesh(new THREE.BoxGeometry(0.46, PAD_CURB_Y + 0.04, 0.46), this.mats.concreteDark);
      pier.position.set(GANTRY_X, (PAD_CURB_Y + 0.04) / 2, gz);
      pier.castShadow = true;
      pier.receiveShadow = true;
      this.root.add(pier);
    }

    // North Modular Laydown & Kitting Deck resting solidly on yard gravel
    const skid = new THREE.Mesh(new THREE.BoxGeometry(KITTING_W, KITTING_DECK_Y, KITTING_D), this.mats.darkSteel);
    skid.position.set(KITTING_SKID_CENTER.x, KITTING_DECK_Y / 2, KITTING_SKID_CENTER.z);
    skid.castShadow = true;
    skid.receiveShadow = true;
    this.root.add(skid);

    // Vertical Tank-Panel Transport Stillage Guide Posts on Rear-Left Laydown Bay (supports 5 upright steel panels!)
    for (const sx of [-2.82, -0.62]) {
      const baseRail = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.06, 1.56), this.mats.safetyYellow);
      baseRail.position.set(sx, KITTING_DECK_Y + 0.03, -6.24);
      this.root.add(baseRail);
      for (const sz of [-5.52, -5.8, -6.08, -6.36, -6.64, -6.96]) {
        const peg = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.92, 0.05), this.mats.safetyYellow);
        peg.position.set(sx, KITTING_DECK_Y + 0.46, sz);
        this.root.add(peg);
      }
    }

    // Mobile Vacuum-Degasification & Oil Bowser Trailer at NE apron (grounded wheels + tank!)
    const vacGrp = new THREE.Group();
    vacGrp.position.set(VACUUM_RIG_POS.x, 0, VACUUM_RIG_POS.z);
    const vacFrame = new THREE.Mesh(new THREE.BoxGeometry(1.35, 0.18, 2.0), this.mats.darkSteel);
    vacFrame.position.y = 0.34;
    vacGrp.add(vacFrame);
    const oilDrum = new THREE.Mesh(new THREE.CylinderGeometry(0.46, 0.46, 1.25, 18), this.mats.valveBlue);
    oilDrum.rotation.x = Math.PI / 2;
    oilDrum.position.set(0, 0.92, -0.2);
    oilDrum.castShadow = true;
    vacGrp.add(oilDrum);
    const vacPump = new THREE.Mesh(new THREE.BoxGeometry(0.72, 0.56, 0.54), this.mats.safetyYellow);
    vacPump.position.set(0, 0.72, 0.65);
    vacPump.castShadow = true;
    vacGrp.add(vacPump);
    const wGeo = new THREE.CylinderGeometry(0.24, 0.24, 0.14, 14);
    wGeo.rotateZ(Math.PI / 2);
    for (const sx of [-0.68, 0.68]) {
      for (const sz of [-0.55, 0.55]) {
        const w = new THREE.Mesh(wGeo, this.mats.darkSteel);
        w.position.set(sx, 0.24, sz);
        vacGrp.add(w);
      }
    }
    this.root.add(vacGrp);

    // Dynamic Vacuum/Oil Fill Flexible Hose (visible during Phase 6)
    this.vacuumHose = makeTubeFromPoints(
      [
        { x: VACUUM_RIG_POS.x - 0.55, y: 0.72, z: VACUUM_RIG_POS.z + 0.65 },
        { x: 2.35, y: 0.35, z: -2.4 },
        { x: 1.05, y: 0.72, z: -0.58 },
      ],
      0.042,
      this.mats.safetyYellow,
      20,
    );
    this.vacuumHose.visible = false;
    this.root.add(this.vacuumHose);
  }

  private buildWestGeneratorStation(): void {
    const g = new THREE.Group();
    // 3 Reinforced concrete strip footings resting on gravel (ZERO floating!)
    for (const fz of [-2.4, 0, 2.4]) {
      const foot = new THREE.Mesh(new THREE.BoxGeometry(2.75, 0.16, 0.65), this.mats.concrete);
      foot.position.set(WEST_GEN_CENTER.x, 0.08, fz);
      foot.receiveShadow = true;
      g.add(foot);
    }

    // 1,500 kW / 13.8 kV Prime Diesel ISO Power Module Container
    const body = new THREE.Mesh(new THREE.BoxGeometry(2.44, 2.59, 6.1), this.mats.genBody);
    body.position.set(WEST_GEN_CENTER.x, 0.16 + 1.295, WEST_GEN_CENTER.z);
    body.castShadow = true;
    body.receiveShadow = true;
    g.add(body);

    // Yellow industrial Caterpillar/Cummins prime-module stripes
    const stripe = new THREE.Mesh(new THREE.BoxGeometry(2.48, 0.34, 6.12), this.mats.genAccentYellow);
    stripe.position.set(WEST_GEN_CENTER.x, 0.65, WEST_GEN_CENTER.z);
    g.add(stripe);

    // Exhaust silencer stack on roof
    const muffler = new THREE.Mesh(new THREE.CylinderGeometry(0.28, 0.28, 1.9, 16), this.mats.darkSteel);
    muffler.rotation.x = Math.PI / 2;
    muffler.position.set(WEST_GEN_CENTER.x - 0.45, 3.08, -1.65);
    muffler.castShadow = true;
    g.add(muffler);
    const stack = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.14, 0.75, 14), this.mats.darkSteel);
    stack.position.set(WEST_GEN_CENTER.x - 0.45, 3.52, -2.35);
    g.add(stack);

    // Spinning Diesel Radiator Cooling Fan recessed cleanly on South/East louver housing
    const fanHousing = new THREE.Mesh(new THREE.CylinderGeometry(0.66, 0.66, 0.14, 20), this.mats.darkSteel);
    fanHousing.rotation.x = Math.PI / 2;
    fanHousing.position.set(WEST_GEN_CENTER.x, 1.68, 3.07);
    g.add(fanHousing);
    this.genFanRotor = new THREE.Group();
    this.genFanRotor.position.set(WEST_GEN_CENTER.x, 1.68, 3.12);
    for (let i = 0; i < 6; i++) {
      const blade = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.56, 0.03), this.mats.safetyYellow);
      blade.rotation.z = (i * Math.PI) / 3;
      blade.position.set(Math.cos((i * Math.PI) / 3 + Math.PI / 2) * 0.26, Math.sin((i * Math.PI) / 3 + Math.PI / 2) * 0.26, 0);
      this.genFanRotor.add(blade);
    }
    g.add(this.genFanRotor);

    // Bolted Galvanized Steel Roof 15 kV Takeoff Portal (supported on ISO corner castings!)
    const colGeo = new THREE.BoxGeometry(0.14, 1.78, 0.14);
    for (const pz of [-1.15, 1.15]) {
      const col = new THREE.Mesh(colGeo, this.mats.galvanizedSteel);
      col.position.set(WEST_PORTAL_X, 2.75 + 0.89, pz);
      col.castShadow = true;
      g.add(col);
    }
    const cross = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.16, 2.65), this.mats.galvanizedSteel);
    cross.position.set(WEST_PORTAL_X, GANTRY_CROSSARM_Y, 0);
    cross.castShadow = true;
    g.add(cross);

    // 3 Glazed Porcelain Roof Takeoff Insulators + Insulated HV Riser Cables from Container Roof Potheads!
    for (const pz of HV_PHASE_Z) {
      const ins = buildPorcelainShedGroup(0.46, 0.08, 4, this.mats);
      ins.rotation.z = -Math.PI / 2;
      ins.position.set(WEST_PORTAL_X + 0.18, GANTRY_CROSSARM_Y + 0.08, pz);
      g.add(ins);
      const riser = makeTubeFromPoints(
        [
          { x: WEST_PORTAL_X - 0.18, y: 2.75, z: pz },
          { x: WEST_PORTAL_X - 0.1, y: 3.7, z: pz },
          { x: WEST_PORTAL_X + 0.2, y: GANTRY_CROSSARM_Y + 0.08, z: pz },
        ],
        0.022,
        this.mats.darkSteel,
        14,
      );
      g.add(riser);
    }

    // East-Face 15 kV Draw-Out Vacuum Circuit Breaker Cabinet + LOTO Hasp + Live EMCP Screen
    const vcbDoor = new THREE.Mesh(new THREE.BoxGeometry(0.12, 1.25, 0.92), this.mats.ansi70Gray);
    vcbDoor.position.set(-8.26, 1.38, 1.35);
    g.add(vcbDoor);
    this.westVcbCarriage = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.42, 0.48), this.mats.darkSteel);
    this.westVcbCarriage.position.set(WEST_GEN_BREAKER_POS.x + 0.04, WEST_GEN_BREAKER_POS.y, WEST_GEN_BREAKER_POS.z);
    g.add(this.westVcbCarriage);

    // Physical Red LOTO Padlock + Danger Tag on West 15 kV Breaker!
    this.westLotoLock = this.makeLotoPadlock();
    this.westLotoLock.position.set(WEST_GEN_BREAKER_POS.x + 0.16, WEST_GEN_BREAKER_POS.y - 0.04, WEST_GEN_BREAKER_POS.z);
    this.westLotoLock.visible = false;
    g.add(this.westLotoLock);

    // Live EMCP Digital Display facing East/South-East
    const emcpFrame = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.62, 1.05), this.mats.darkSteel);
    emcpFrame.position.set(-8.24, 1.55, 0.15);
    g.add(emcpFrame);
    const emcpScreen = new THREE.Mesh(new THREE.PlaneGeometry(0.96, 0.52), this.mats.emcpMat);
    emcpScreen.rotation.y = Math.PI / 2;
    emcpScreen.position.set(-8.19, 1.55, 0.15);
    g.add(emcpScreen);

    this.root.add(g);
  }

  private makeLotoPadlock(): THREE.Group {
    const grp = new THREE.Group();
    const shackle = new THREE.Mesh(new THREE.TorusGeometry(0.045, 0.012, 8, 16, Math.PI), this.mats.galvanizedSteel);
    shackle.position.y = 0.055;
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.095, 0.11, 0.045), this.mats.lotoRed);
    const tag = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.16, 0.012), this.mats.safetyYellow);
    tag.position.set(0, -0.14, 0.01);
    grp.add(shackle, body, tag);
    return grp;
  }

  private buildCenterTransformerBase(): void {
    const g = new THREE.Group();

    // BARE CONCRETE SLAB AT t = 0!
    // Crisp high-visibility painted layout lines on the bare concrete transformer pedestal
    // showing the exact footprint where ATLAS-SUB & DEX-MECH will assemble the modular transformer.
    const chalkMat = new THREE.MeshBasicMaterial({ color: '#eab308' });
    const lineY = PAD_PEDESTAL_Y + 0.004;
    const nLine = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W + 0.2, 0.004, 0.032), chalkMat);
    nLine.position.set(0, lineY, -TX_TANK_D / 2 - 0.04);
    const sLine = nLine.clone();
    sLine.position.z = TX_TANK_D / 2 + 0.04;
    const wLine = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.004, TX_TANK_D + 0.12), chalkMat);
    wLine.position.set(-TX_TANK_W / 2 - 0.08, lineY, 0);
    const eLine = wLine.clone();
    eLine.position.x = TX_TANK_W / 2 + 0.08;
    g.add(nLine, sLine, wLine, eLine);

    // 4 Embedded Steel Seismic Anchor Bolt Pockets flush in the bare concrete pedestal
    for (const ax of [-1.06, 1.06]) {
      for (const az of [-0.54, 0.54]) {
        const pocket = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.012, 0.18), this.mats.darkSteel);
        pocket.position.set(ax, PAD_PEDESTAL_Y + 0.005, az);
        const stud = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.07, 8), this.mats.galvanizedSteel);
        stud.position.set(ax, PAD_PEDESTAL_Y + 0.035, az);
        g.add(pocket, stud);
      }
    }

    // Removable X0 Neutral Copper Grounding Strap (appears when DEX bonds X0 -> tank ground pad)
    this.x0NeutralStrap = makeTubeFromPoints(
      [
        { x: 1.28, y: TX_LV_THROAT_Y, z: TX_LV_BUSHING_Z[3] },
        { x: 1.18, y: 0.95, z: 0.56 },
        { x: TANK_GROUND_PADS[1].x, y: TANK_GROUND_PADS[1].y, z: TANK_GROUND_PADS[1].z },
      ],
      0.018,
      this.mats.copper,
      12,
    );
    this.x0NeutralStrap.visible = false;
    g.add(this.x0NeutralStrap);

    this.root.add(g);
  }

  private buildEastBuswayAndFacility(): void {
    const g = new THREE.Group();

    // =========================================================================
    // 1. ELEVATED 2,000 A 480Y/277 V COPPER BUSWAY BRIDGE (Supported on 2 Steel Piers!)
    // =========================================================================
    for (const px of [2.65, 4.55]) {
      const foot = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.14, 1.35), this.mats.concrete);
      foot.position.set(px, 0.07, 0);
      foot.receiveShadow = true;
      g.add(foot);
      for (const pz of [-0.46, 0.46]) {
        const post = new THREE.Mesh(new THREE.BoxGeometry(0.1, 1.48, 0.1), this.mats.galvanizedSteel);
        post.position.set(px, 0.14 + 0.74, pz);
        post.castShadow = true;
        g.add(post);
      }
      const beam = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.12, 1.12), this.mats.galvanizedSteel);
      beam.position.set(px, 1.56, 0);
      g.add(beam);
    }

    // Open-top ventilated aluminum bus duct housing (exposing the massive stacked solid copper bars!)
    const ductBottom = new THREE.Mesh(new THREE.BoxGeometry(4.02, 0.06, 1.12), this.mats.galvanizedSteel);
    ductBottom.position.set(3.64, TX_LV_THROAT_Y - 0.11, 0);
    ductBottom.castShadow = true;
    g.add(ductBottom);
    for (const sz of [-0.55, 0.55]) {
      const side = new THREE.Mesh(new THREE.BoxGeometry(4.02, 0.24, 0.04), this.mats.galvanizedSteel);
      side.position.set(3.64, TX_LV_THROAT_Y, sz);
      g.add(side);
    }

    // Four Dual-Stacked Solid Copper Busbars (Phase A, B, C, N) running continuously X=+1.62 -> +5.65!
    for (const bz of TX_LV_BUSHING_Z) {
      const bar = new THREE.Mesh(new THREE.BoxGeometry(4.02, 0.08, 0.07), this.mats.tinCopper);
      bar.position.set(3.64, TX_LV_THROAT_Y, bz);
      bar.castShadow = true;
      this.registerFlirMesh(bar);
      g.add(bar);
    }

    // =========================================================================
    // 2. EAST NEMA 3R 2,000 A SWITCHBOARD + BREAKER HANDLES + LIVE MARQUEE
    // =========================================================================
    const swPlinth = new THREE.Mesh(new THREE.BoxGeometry(1.3, 0.16, 2.7), this.mats.concrete);
    swPlinth.position.set(EAST_SWBD_CENTER.x, 0.08, EAST_SWBD_CENTER.z);
    swPlinth.receiveShadow = true;
    g.add(swPlinth);

    const swBox = new THREE.Mesh(new THREE.BoxGeometry(1.0, 2.15, 2.4), this.mats.ansi70Gray);
    swBox.position.set(EAST_SWBD_CENTER.x, 0.16 + 1.075, EAST_SWBD_CENTER.z);
    swBox.castShadow = true;
    swBox.receiveShadow = true;
    g.add(swBox);

    // Three Physically Pivoting Rotary/Throw Breaker Handles facing West!
    const makeHandle = (pos: Vec3, mat: THREE.Material) => {
      const plate = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.34, 0.3), this.mats.darkSteel);
      plate.position.set(pos.x + 0.04, pos.y, pos.z);
      g.add(plate);
      const h = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.06, 0.22), mat);
      h.position.set(pos.x, pos.y, pos.z);
      g.add(h);
      return h;
    };
    this.eastMainHandle = makeHandle(EAST_MAIN_BREAKER_POS, this.mats.lotoRed);
    this.eastF1Handle = makeHandle(EAST_F1_BREAKER_POS, this.mats.safetyYellow);
    this.eastF2Handle = makeHandle(EAST_F2_BREAKER_POS, this.mats.valveBlue);

    // Physical Red LOTO Padlock on East 480 V Main Breaker!
    this.eastLotoLock = this.makeLotoPadlock();
    this.eastLotoLock.position.set(EAST_MAIN_BREAKER_POS.x - 0.1, EAST_MAIN_BREAKER_POS.y - 0.06, EAST_MAIN_BREAKER_POS.z);
    this.eastLotoLock.visible = false;
    g.add(this.eastLotoLock);

    // Elevated Architectural LED Power-Quality Marquee bolted on twin uprights atop Switchboard (facing SOUTH toward viewer!)
    for (const mx of [-0.92, 0.92]) {
      const leg = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.44, 0.08), this.mats.darkSteel);
      leg.position.set(EAST_SWBD_CENTER.x + mx * 0.45, 2.48, 0);
      g.add(leg);
    }
    const mqCase = new THREE.Mesh(new THREE.BoxGeometry(2.85, 0.96, 0.18), this.mats.darkSteel);
    mqCase.position.set(EAST_SWBD_CENTER.x, 3.06, 0);
    mqCase.castShadow = true;
    g.add(mqCase);
    const mqFaceS = new THREE.Mesh(new THREE.PlaneGeometry(2.74, 0.86), this.mats.marqueeMat);
    mqFaceS.position.set(EAST_SWBD_CENTER.x, 3.06, 0.095);
    g.add(mqFaceS);
    const mqFaceN = new THREE.Mesh(new THREE.PlaneGeometry(2.74, 0.86), this.mats.marqueeMat);
    mqFaceN.rotation.y = Math.PI;
    mqFaceN.position.set(EAST_SWBD_CENTER.x, 3.06, -0.095);
    g.add(mqFaceN);

    // Rigid Galvanized Steel Conduits (RGS) physically connecting Switchboard -> Cabin & Pump Skid!
    g.add(
      makeTubeFromPoints(
        [
          { x: 6.65, y: 2.15, z: -0.75 },
          { x: 7.45, y: 2.35, z: -1.45 },
          { x: 8.12, y: 2.35, z: -2.1 },
        ],
        0.045,
        this.mats.galvanizedSteel,
        14,
      ),
      makeTubeFromPoints(
        [
          { x: 6.65, y: 0.55, z: 0.75 },
          { x: 7.45, y: 0.45, z: 1.55 },
          { x: 8.35, y: 0.55, z: 2.05 },
        ],
        0.055,
        this.mats.galvanizedSteel,
        14,
      ),
    );

    // =========================================================================
    // 3. EAST FIELD OPERATIONS CABIN (Glowing 277 V Windows + Twin 6 m Floodlight Masts!)
    // =========================================================================
    const cabPad = new THREE.Mesh(new THREE.BoxGeometry(4.5, 0.16, 3.3), this.mats.concrete);
    cabPad.position.set(EAST_CABIN_CENTER.x, 0.08, EAST_CABIN_CENTER.z);
    cabPad.receiveShadow = true;
    g.add(cabPad);

    const cabBody = new THREE.Mesh(new THREE.BoxGeometry(4.2, 2.8, 3.0), this.mats.cabinWall);
    cabBody.position.set(EAST_CABIN_CENTER.x, 0.16 + 1.4, EAST_CABIN_CENTER.z);
    cabBody.castShadow = true;
    cabBody.receiveShadow = true;
    g.add(cabBody);

    const cabRoof = new THREE.Mesh(new THREE.BoxGeometry(4.45, 0.18, 3.25), this.mats.cabinRoof);
    cabRoof.position.set(EAST_CABIN_CENTER.x, 0.16 + 2.86, EAST_CABIN_CENTER.z);
    cabRoof.castShadow = true;
    g.add(cabRoof);

    // Large Glazed Panoramic Windows on South & West Walls (snap bright warm white at 277 V!)
    for (const wx of [EAST_CABIN_CENTER.x - 1.05, EAST_CABIN_CENTER.x + 0.85]) {
      const frame = new THREE.Mesh(new THREE.BoxGeometry(1.42, 1.12, 0.08), this.mats.darkSteel);
      frame.position.set(wx, 1.72, EAST_CABIN_CENTER.z + 1.5);
      const pane = new THREE.Mesh(new THREE.PlaneGeometry(1.3, 1.0), this.mats.cabinWindowMat);
      pane.position.set(wx, 1.72, EAST_CABIN_CENTER.z + 1.55);
      g.add(frame, pane);
    }
    const westWin = new THREE.Mesh(new THREE.PlaneGeometry(1.5, 1.0), this.mats.cabinWindowMat);
    westWin.rotation.y = -Math.PI / 2;
    westWin.position.set(EAST_CABIN_CENTER.x - 2.12, 1.72, EAST_CABIN_CENTER.z);
    g.add(westWin);

    this.cabinInteriorLight = new THREE.PointLight('#ffdf9e', 0, 10, 1.6);
    this.cabinInteriorLight.position.set(EAST_CABIN_CENTER.x, 1.9, EAST_CABIN_CENTER.z + 2.1);
    g.add(this.cabinInteriorLight);

    // Twin 6.0 m Galvanized Yard Floodlight Masts on Concrete Pedestals
    const mastPositions: Vec3[] = [
      { x: 7.7, y: 0, z: -4.1 },
      { x: 12.6, y: 0, z: 0.1 },
    ];
    for (const mp of mastPositions) {
      const base = new THREE.Mesh(new THREE.CylinderGeometry(0.28, 0.34, 0.36, 12), this.mats.concreteDark);
      base.position.set(mp.x, 0.18, mp.z);
      const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.09, 5.7, 12), this.mats.galvanizedSteel);
      pole.position.set(mp.x, 0.36 + 2.85, mp.z);
      pole.castShadow = true;
      const head = new THREE.Mesh(new THREE.BoxGeometry(0.68, 0.24, 0.38), this.mats.darkSteel);
      head.position.set(mp.x, 6.05, mp.z);
      const lens = new THREE.Mesh(new THREE.PlaneGeometry(0.6, 0.28), this.mats.floodLensMat);
      lens.rotation.x = Math.PI / 2;
      lens.position.set(mp.x, 5.92, mp.z);
      const pl = new THREE.PointLight('#fff3d1', 0, 18, 1.5);
      pl.position.set(mp.x, 5.65, mp.z);
      this.floodLights.push(pl);
      g.add(base, pole, head, lens, pl);
    }

    // =========================================================================
    // 4. EAST 480 V 3-PHASE DEWATERING PUMP & AXIAL COOLING-FAN SKID
    // =========================================================================
    const pumpPad = new THREE.Mesh(new THREE.BoxGeometry(4.1, 0.16, 2.5), this.mats.concrete);
    pumpPad.position.set(EAST_PUMP_CENTER.x, 0.08, EAST_PUMP_CENTER.z);
    pumpPad.receiveShadow = true;
    g.add(pumpPad);

    const skidFrame = new THREE.Mesh(new THREE.BoxGeometry(3.8, 0.18, 2.2), this.mats.darkSteel);
    skidFrame.position.set(EAST_PUMP_CENTER.x, 0.25, EAST_PUMP_CENTER.z);
    skidFrame.castShadow = true;
    g.add(skidFrame);

    // Dual 250 HP TEFC Induction Motors + Exposed Coupled Flywheels with Directional Chevrons (CW=A-B-C, CCW=C-B-A!)
    for (const mz of [EAST_PUMP_CENTER.z - 0.52, EAST_PUMP_CENTER.z + 0.52]) {
      const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.36, 0.36, 1.15, 20), this.mats.pumpBlue);
      motor.rotation.z = Math.PI / 2;
      motor.position.set(EAST_PUMP_CENTER.x - 0.95, 0.72, mz);
      motor.castShadow = true;
      g.add(motor);

      const pumpVolute = new THREE.Mesh(new THREE.CylinderGeometry(0.38, 0.38, 0.32, 18), this.mats.pumpBlue);
      pumpVolute.rotation.x = Math.PI / 2;
      pumpVolute.position.set(EAST_PUMP_CENTER.x + 0.22, 0.72, mz);
      pumpVolute.castShadow = true;
      g.add(pumpVolute);

      // Rotating coupled flywheel + high-contrast radial chevron paddles (unmistakable CW vs CCW!)
      const flyGrp = new THREE.Group();
      flyGrp.position.set(EAST_PUMP_CENTER.x - 0.16, 0.72, mz);
      const disc = new THREE.Mesh(new THREE.CylinderGeometry(0.28, 0.28, 0.12, 18), this.mats.darkSteel);
      disc.rotation.z = Math.PI / 2;
      flyGrp.add(disc);
      for (let b = 0; b < 4; b++) {
        const stripe = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.52, 0.055), b === 0 ? this.mats.lotoRed : this.mats.safetyYellow);
        stripe.rotation.x = (b * Math.PI) / 4;
        flyGrp.add(stripe);
      }
      this.pumpFlywheels.push(flyGrp);
      g.add(flyGrp);
    }

    // Twin Overhead Axial Cooling-Tower Fan Shrouds bolted on Steel Frame
    const towerFrame = new THREE.Mesh(new THREE.BoxGeometry(1.65, 1.15, 1.85), this.mats.galvanizedSteel);
    towerFrame.position.set(EAST_PUMP_CENTER.x - 0.85, 1.55, EAST_PUMP_CENTER.z);
    towerFrame.castShadow = true;
    g.add(towerFrame);

    for (const fz of [EAST_PUMP_CENTER.z - 0.45, EAST_PUMP_CENTER.z + 0.45]) {
      const shroud = new THREE.Mesh(new THREE.CylinderGeometry(0.38, 0.42, 0.26, 20, 1, true), this.mats.darkSteel);
      shroud.position.set(EAST_PUMP_CENTER.x - 0.85, 2.25, fz);
      g.add(shroud);
      const fanGrp = new THREE.Group();
      fanGrp.position.set(EAST_PUMP_CENTER.x - 0.85, 2.26, fz);
      const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.08, 0.08, 12), this.mats.darkSteel);
      fanGrp.add(hub);
      for (let b = 0; b < 5; b++) {
        const bl = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.025, 0.34), this.mats.safetyYellow);
        const ang = (b * Math.PI * 2) / 5;
        bl.position.set(Math.sin(ang) * 0.19, 0, Math.cos(ang) * 0.19);
        bl.rotation.y = ang;
        bl.rotation.z = 0.25;
        fanGrp.add(bl);
      }
      this.pumpCoolingFans.push(fanGrp);
      g.add(fanGrp);
    }

    // Steel Discharge Manifold Pipe + Pressure Gauge Dial + Recirculation Weir Tank (Live Water Flow!)
    const dischargePipe = makeTubeFromPoints(
      [
        { x: EAST_PUMP_CENTER.x + 0.22, y: 0.95, z: EAST_PUMP_CENTER.z },
        { x: EAST_PUMP_CENTER.x + 0.35, y: 1.85, z: EAST_PUMP_CENTER.z },
        { x: EAST_PUMP_CENTER.x + 1.18, y: 1.85, z: EAST_PUMP_CENTER.z },
        { x: EAST_PUMP_CENTER.x + 1.25, y: 1.55, z: EAST_PUMP_CENTER.z },
      ],
      0.09,
      this.mats.galvanizedSteel,
      18,
    );
    g.add(dischargePipe);

    // Discharge Pressure Gauge Dial (0 -> 85 psi)
    const gaugeFace = new THREE.Mesh(new THREE.CylinderGeometry(0.18, 0.18, 0.05, 18), this.mats.voltShellWhite);
    gaugeFace.rotation.x = Math.PI / 2;
    gaugeFace.position.set(EAST_PUMP_CENTER.x + 0.65, 1.98, EAST_PUMP_CENTER.z + 0.12);
    g.add(gaugeFace);
    this.pressureNeedle = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.14, 0.02), this.mats.lotoRed);
    this.pressureNeedle.position.set(EAST_PUMP_CENTER.x + 0.65, 1.98, EAST_PUMP_CENTER.z + 0.16);
    g.add(this.pressureNeedle);

    // Bolted Steel Recirculation Weir Tank + Animated Translucent Water Waterfall!
    const weirTank = new THREE.Mesh(new THREE.BoxGeometry(1.15, 0.92, 1.65), this.mats.darkSteel);
    weirTank.position.set(EAST_PUMP_CENTER.x + 1.22, 0.8, EAST_PUMP_CENTER.z);
    weirTank.castShadow = true;
    g.add(weirTank);

    this.waterPoolMat = this.mats.waterStream.clone();
    const waterPool = new THREE.Mesh(new THREE.BoxGeometry(1.04, 0.12, 1.54), this.waterPoolMat);
    waterPool.position.set(EAST_PUMP_CENTER.x + 1.22, 1.21, EAST_PUMP_CENTER.z);
    g.add(waterPool);

    this.waterWaterfall = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.11, 0.45, 12), this.mats.waterStream);
    this.waterWaterfall.position.set(EAST_PUMP_CENTER.x + 1.25, 1.38, EAST_PUMP_CENTER.z);
    this.waterWaterfall.visible = false;
    g.add(this.waterWaterfall);

    this.root.add(g);
  }

  private buildDynamicComponents(): void {
    for (const spec of SUBSTATION_COMPONENTS) {
      let obj: THREE.Object3D;

      if (spec.role === 'GROUND_ROD') {
        const grp = new THREE.Group();
        const rod = new THREE.Mesh(new THREE.CylinderGeometry(0.024, 0.024, 0.48, 10), this.mats.copper);
        const well = new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.1, 0.08, 12), this.mats.concreteDark);
        well.position.y = -0.06;
        grp.add(rod, well);
        obj = grp;
      } else if (spec.role === 'GROUND_LOOP') {
        const loopPts: Vec3[] = [
          { x: -3.35, y: 0.04, z: -2.75 },
          { x: 3.35, y: 0.04, z: -2.75 },
          { x: 3.35, y: 0.04, z: 2.75 },
          { x: -3.35, y: 0.04, z: 2.75 },
          { x: -3.35, y: 0.04, z: -2.75 },
        ];
        const grp = new THREE.Group();
        grp.add(makeTubeFromPoints(loopPts, 0.022, this.mats.copper, 40));
        // Diagonal copper risers bonding the transformer tank base skid (shown only once base skid is seated & Cadwelded!)
        const riser1 = makeTubeFromPoints(
          [
            { x: -3.35, y: 0.05, z: -2.75 },
            { x: -1.65, y: 0.25, z: -1.15 },
            TANK_GROUND_PADS[0],
          ],
          0.018,
          this.mats.copper,
          12,
        );
        const riser2 = makeTubeFromPoints(
          [
            { x: 3.35, y: 0.05, z: 2.75 },
            { x: 1.65, y: 0.25, z: 1.15 },
            TANK_GROUND_PADS[1],
          ],
          0.018,
          this.mats.copper,
          12,
        );
        riser1.visible = false;
        riser2.visible = false;
        this.tankGroundRisers.push(riser1, riser2);
        grp.add(riser1, riser2);
        obj = grp;
      } else if (spec.role === 'TX_BASE_SKID') {
        const grp = new THREE.Group();
        // Twin heavy structural steel I-beam skid rails resting squarely on concrete pedestal (local y: -0.08..+0.02)
        for (const sz of [-0.54, 0.54]) {
          const skidRail = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W + 0.24, 0.1, 0.18), this.mats.darkSteel);
          skidRail.position.set(0, -0.03, sz);
          skidRail.castShadow = true;
          skidRail.receiveShadow = true;
          grp.add(skidRail);
        }
        // Welded oil-tight steel tank floor plate (local y: +0.02..+0.08 -> world y = 0.32..0.38!)
        const plate = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W + 0.12, 0.06, TX_TANK_D + 0.12), this.mats.darkSteel);
        plate.position.y = 0.05;
        plate.castShadow = true;
        plate.receiveShadow = true;
        grp.add(plate);
        // Authentic IEEE white-epoxy interior floor lining
        const liner = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W - 0.08, 0.01, TX_TANK_D - 0.08), this.mats.interiorWhiteEpoxy);
        liner.position.y = 0.082;
        liner.receiveShadow = true;
        grp.add(liner);
        // Black Viton perimeter base flange gasket strip
        const gN = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W + 0.02, 0.012, 0.05), this.mats.vitonGasket);
        gN.position.set(0, 0.084, -TX_TANK_D / 2 + 0.02);
        const gS = gN.clone();
        gS.position.z = TX_TANK_D / 2 - 0.02;
        const gW = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.012, TX_TANK_D + 0.02), this.mats.vitonGasket);
        gW.position.set(-TX_TANK_W / 2 + 0.02, 0.084, 0);
        const gE = gW.clone();
        gE.position.x = TX_TANK_W / 2 - 0.02;
        grp.add(gN, gS, gW, gE);
        // 4 Seismic Hold-Down Cleats + 2 Copper-Faced Diagonal NEMA 4-Hole Grounding Pads!
        for (const ax of [-1.06, 1.06]) {
          for (const az of [-0.54, 0.54]) {
            const cleat = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.04, 0.14), this.mats.galvanizedSteel);
            cleat.position.set(ax, -0.06, az);
            grp.add(cleat);
          }
        }
        for (const padPt of TANK_GROUND_PADS) {
          const pad = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.08, 0.14), this.mats.copper);
          pad.position.set(padPt.x, 0.04, padPt.z);
          grp.add(pad);
        }
        obj = grp;
      } else if (spec.role === 'TX_CORE_YOKE') {
        const grp = new THREE.Group();
        const isTop = spec.id === 'tx_core_top_yoke';
        // Step-lap CRGO grain-oriented silicon steel yoke beam
        const yoke = new THREE.Mesh(new THREE.BoxGeometry(1.56, 0.2, 0.22), this.mats.siliconSteelLaminated);
        yoke.castShadow = true;
        yoke.receiveShadow = true;
        grp.add(yoke);
        // Twin structural dark-steel core-clamping C-channels + tie bolts
        for (const cz of [-0.145, 0.145]) {
          const beam = new THREE.Mesh(new THREE.BoxGeometry(1.64, 0.18, 0.055), this.mats.darkSteel);
          beam.position.z = cz;
          beam.castShadow = true;
          grp.add(beam);
        }
        for (const bx of [-0.74, -0.28, 0.28, 0.74]) {
          const bolt = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.36, 8), this.mats.brass);
          bolt.rotation.x = Math.PI / 2;
          bolt.position.x = bx;
          grp.add(bolt);
        }
        if (!isTop) {
          // Bottom yoke insulating Kraft pressboard feet resting squarely on tank floor
          for (const fx of [-0.62, 0.0, 0.62]) {
            const foot = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.06, 0.34), this.mats.kraftPressboard);
            foot.position.set(fx, -0.1, 0);
            grp.add(foot);
          }
        } else {
          // Top yoke Kraft axial press-rings & tie-rod bosses locking the 3 coil stacks!
          for (const cx of TX_COIL_X) {
            const ring = new THREE.Mesh(new THREE.CylinderGeometry(0.215, 0.215, 0.04, 18), this.mats.kraftPressboard);
            ring.position.set(cx, -0.1, 0);
            grp.add(ring);
          }
          for (const tx of [-0.78, 0.78]) {
            const lug = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.08, 0.34), this.mats.galvanizedSteel);
            lug.position.set(tx, 0.1, 0);
            grp.add(lug);
          }
        }
        obj = grp;
      } else if (spec.role === 'TX_CORE_COIL') {
        const grp = new THREE.Group();
        // 1. Stepped Vertical CRGO Laminated Silicon-Steel Core Limb
        const limb = new THREE.Mesh(new THREE.BoxGeometry(0.16, 1.2, 0.16), this.mats.siliconSteelLaminated);
        limb.castShadow = true;
        grp.add(limb);
        // 2. Inner Concentric 480 V Helical/Foil Copper LV Winding
        const lvCoil = new THREE.Mesh(new THREE.CylinderGeometry(0.128, 0.128, 1.06, 20), this.mats.tinCopper);
        grp.add(lvCoil);
        // 3. Tan Kraft Pressboard High-Voltage Barrier Cylinder + Top/Bottom Radial Clamping Blocks
        const barrier = new THREE.Mesh(new THREE.CylinderGeometry(0.152, 0.152, 1.12, 20), this.mats.kraftPressboard);
        grp.add(barrier);
        for (const by of [-0.56, 0.56]) {
          const collar = new THREE.Mesh(new THREE.CylinderGeometry(0.22, 0.22, 0.055, 20), this.mats.kraftPressboard);
          collar.position.y = by;
          grp.add(collar);
        }
        // 4. Outer 13.8 kV Stacked Copper Disc HV Winding (10 crisp gleaming discs separated by oil cooling ducts!)
        for (let d = 0; d < 10; d++) {
          const dy = -0.45 + d * 0.1;
          const disc = new THREE.Mesh(new THREE.CylinderGeometry(0.21, 0.21, 0.072, 22), this.mats.copper);
          disc.position.y = dy;
          disc.castShadow = true;
          this.registerFlirMesh(disc);
          grp.add(disc);
        }
        // Vertical Kraft oil-duct spacer ribs around outside of disc stack
        for (let s = 0; s < 6; s++) {
          const ang = (s * Math.PI) / 3;
          const rib = new THREE.Mesh(new THREE.BoxGeometry(0.022, 1.08, 0.022), this.mats.kraftPressboard);
          rib.position.set(Math.cos(ang) * 0.215, 0, Math.sin(ang) * 0.215);
          grp.add(rib);
        }
        // Top copper winding riser tails ready for internal Delta/Wye bus connection
        const hvTail = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 0.18, 8), this.mats.copper);
        hvTail.position.set(-0.08, 0.62, -0.14);
        const lvTail = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.18, 0.02), this.mats.tinCopper);
        lvTail.position.set(0.08, 0.62, 0.14);
        grp.add(hvTail, lvTail);
        obj = grp;
      } else if (spec.role === 'TX_INTERNAL_BUS') {
        const grp = new THREE.Group();
        // West 13.8 kV Delta (Δ) Copper Jumper Rail + 3 Upward Flexible Draw-Lead Loops
        const hvRail = new THREE.Mesh(new THREE.BoxGeometry(1.36, 0.035, 0.045), this.mats.copper);
        hvRail.position.set(0, 0.02, -0.14);
        grp.add(hvRail);
        for (const cx of TX_COIL_X) {
          const tap = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.16, 8), this.mats.copper);
          tap.position.set(cx, 0.08, -0.14);
          grp.add(tap);
        }
        // Horizontal 5-Position De-Energized Tap Changer (DETC) Insulating Bar + Brass Contacts
        const detcTube = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.032, 1.44, 12), this.mats.kraftPressboard);
        detcTube.rotation.z = Math.PI / 2;
        detcTube.position.set(-0.04, 0.06, -0.02);
        grp.add(detcTube);
        for (let k = -2; k <= 2; k++) {
          const contact = new THREE.Mesh(new THREE.CylinderGeometry(0.044, 0.044, 0.032, 12), this.mats.brass);
          contact.rotation.z = Math.PI / 2;
          contact.position.set(k * 0.24, 0.06, -0.02);
          grp.add(contact);
        }
        // East 480Y/277 V Wye Neutral (X0) Star-Point Bar + 4 Heavy Flat Copper Exit Leads!
        const wyeBar = new THREE.Mesh(new THREE.BoxGeometry(1.38, 0.05, 0.032), this.mats.tinCopper);
        wyeBar.position.set(0.04, 0.02, 0.16);
        grp.add(wyeBar);
        for (const lz of [-0.18, -0.06, 0.06, 0.18]) {
          const lead = new THREE.Mesh(new THREE.BoxGeometry(0.46, 0.038, 0.028), this.mats.tinCopper);
          lead.position.set(0.55, 0.03, lz);
          grp.add(lead);
        }
        obj = grp;
      } else if (spec.role === 'TX_TANK_PANEL') {
        const grp = new THREE.Group();
        const isNS = spec.id === 'tx_panel_north' || spec.id === 'tx_panel_south';
        if (isNS) {
          const signZ = spec.id === 'tx_panel_north' ? -1 : 1;
          // Outer ANSI 70 sky-gray structural steel plate + inner white-epoxy liner + Viton flange border
          const ext = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W, TX_TANK_H, 0.055), this.mats.ansi70Gray);
          ext.position.z = signZ * 0.015;
          ext.castShadow = true;
          ext.receiveShadow = true;
          this.registerFlirMesh(ext);
          const intr = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W - 0.1, TX_TANK_H - 0.08, 0.025), this.mats.interiorWhiteEpoxy);
          intr.position.z = -signZ * 0.025;
          // Vertical stiffening ribs on outside
          for (const rx of [-0.94, 0.0, 0.94]) {
            const rib = new THREE.Mesh(new THREE.BoxGeometry(0.06, TX_TANK_H - 0.06, 0.045), this.mats.ansi70Gray);
            rib.position.set(rx, 0, signZ * 0.05);
            grp.add(rib);
          }
          // Perimeter Viton gasket & steel bolt flange frame
          const flTop = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W + 0.04, 0.06, 0.09), this.mats.darkSteel);
          flTop.position.y = TX_TANK_H * 0.5 - 0.03;
          const flBot = flTop.clone();
          flBot.position.y = -TX_TANK_H * 0.5 + 0.03;
          grp.add(ext, intr, flTop, flBot);

          // 4 Welded DN80 Radiator Pipe Necks & Animated Blue Butterfly Isolation Valve Handles!
          for (const rx of [-0.48, 0.48]) {
            for (const worldRy of [0.66, 1.98]) {
              const localY = worldRy - (TX_SKID_TOP_Y + TX_TANK_H * 0.5);
              const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.18, 12), this.mats.darkSteel);
              neck.rotation.x = Math.PI / 2;
              neck.position.set(rx, localY, signZ * 0.1);
              grp.add(neck);
              const handle = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.032, 0.032), this.mats.valveBlue);
              handle.position.set(rx + 0.09, localY, signZ * 0.11);
              grp.add(handle);
              this.radiatorValveHandles.push(handle);
            }
          }
        } else {
          const signX = spec.id === 'tx_panel_west' ? -1 : 1;
          const ext = new THREE.Mesh(new THREE.BoxGeometry(0.055, TX_TANK_H, TX_TANK_D), this.mats.ansi70Gray);
          ext.position.x = signX * 0.015;
          ext.castShadow = true;
          ext.receiveShadow = true;
          this.registerFlirMesh(ext);
          const intr = new THREE.Mesh(new THREE.BoxGeometry(0.025, TX_TANK_H - 0.08, TX_TANK_D - 0.1), this.mats.interiorWhiteEpoxy);
          intr.position.x = -signX * 0.025;
          const flTop = new THREE.Mesh(new THREE.BoxGeometry(0.09, 0.06, TX_TANK_D + 0.04), this.mats.darkSteel);
          flTop.position.y = TX_TANK_H * 0.5 - 0.03;
          const flBot = flTop.clone();
          flBot.position.y = -TX_TANK_H * 0.5 + 0.03;
          grp.add(ext, intr, flTop, flBot);

          if (spec.id === 'tx_panel_west') {
            // 3 Cantilevered Galvanized Surge-Arrester Mounting Brackets welded directly to West wall!
            const panelCenterY = TX_SKID_TOP_Y + TX_TANK_H * 0.5;
            for (const bz of TX_HV_BUSHING_Z) {
              const arm = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.06, 0.14), this.mats.galvanizedSteel);
              arm.position.set(-0.17, 2.26 - panelCenterY, bz);
              grp.add(arm);
            }
            // Side Marshalling / Relay Control Cabinet & DETC Off-Circuit Tap-Changer Handwheel
            const marshBox = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.92, 0.58), this.mats.ansi70Gray);
            marshBox.position.set(-0.17, 1.25 - panelCenterY, 0.0);
            marshBox.castShadow = true;
            grp.add(marshBox);

            this.detcWheel = new THREE.Group();
            this.detcWheel.position.set(-0.13, 1.88 - panelCenterY, 0.45);
            const rim = new THREE.Mesh(new THREE.TorusGeometry(0.12, 0.022, 8, 18), this.mats.safetyYellow);
            rim.rotation.y = Math.PI / 2;
            const spoke = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.24, 0.03), this.mats.safetyYellow);
            this.detcWheel.add(rim, spoke);
            grp.add(this.detcWheel);
          } else {
            // East LV 2,000 A Throat Box Flange welded to East wall!
            const panelCenterY = TX_SKID_TOP_Y + TX_TANK_H * 0.5;
            const lvFlange = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.52, 1.22), this.mats.darkSteel);
            lvFlange.position.set(0.08, TX_LV_THROAT_Y - panelCenterY, 0);
            grp.add(lvFlange);
          }
        }
        obj = grp;
      } else if (spec.role === 'TX_TOP_COVER') {
        const grp = new THREE.Group();
        // Bolted Top Tank Cover Plate + Underside Viton Gasket Rim
        const lid = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W + 0.12, 0.08, TX_TANK_D + 0.12), this.mats.darkSteel);
        lid.castShadow = true;
        lid.receiveShadow = true;
        this.registerFlirMesh(lid);
        const topDeck = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W + 0.04, 0.02, TX_TANK_D + 0.04), this.mats.ansi70Gray);
        topDeck.position.y = 0.045;
        const gasket = new THREE.Mesh(new THREE.BoxGeometry(TX_TANK_W + 0.06, 0.015, TX_TANK_D + 0.06), this.mats.vitonGasket);
        gasket.position.y = -0.045;
        // Inspection manhole cover
        const manhole = new THREE.Mesh(new THREE.CylinderGeometry(0.24, 0.24, 0.05, 16), this.mats.darkSteel);
        manhole.position.set(0.12, 0.07, -0.35);
        grp.add(lid, topDeck, gasket, manhole);

        // 3 Raised Cylindrical Steel HV Bushing Turrets (H1, H2, H3 -> top at world y = 2.54 m!)
        for (const bz of TX_HV_BUSHING_Z) {
          const turret = new THREE.Mesh(new THREE.CylinderGeometry(0.13, 0.15, 0.22, 16), this.mats.ansi70Gray);
          turret.position.set(TX_HV_BUSHING_X, 0.11, bz);
          turret.castShadow = true;
          grp.add(turret);
        }

        // Twin Structural Steel A-Frame Conservator Brackets welded to Top Cover (supporting Conservator at world y = 3.12!)
        for (const az of [-0.52, 0.52]) {
          const legA = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.68, 0.07), this.mats.ansi70Gray);
          legA.position.set(0.34, 0.34, az);
          legA.rotation.z = -0.22;
          const legB = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.68, 0.07), this.mats.ansi70Gray);
          legB.position.set(0.7, 0.34, az);
          legB.rotation.z = 0.22;
          grp.add(legA, legB);
        }
        obj = grp;
      } else if (spec.role === 'RADIATOR_BANK') {
        const grp = new THREE.Group();
        // Top & bottom oil headers + 10 pressed-steel cooling fins
        for (const hy of [-0.66, 0.66]) {
          const hdr = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.055, 0.78, 10), this.mats.ansi70Gray);
          hdr.rotation.z = Math.PI / 2;
          hdr.position.y = hy;
          grp.add(hdr);
        }
        for (let f = 0; f < 9; f++) {
          const fin = new THREE.Mesh(new THREE.BoxGeometry(0.025, 1.56, 0.3), this.mats.ansi70Gray);
          fin.position.x = -0.34 + f * 0.085;
          fin.castShadow = true;
          this.registerFlirMesh(fin);
          grp.add(fin);
        }
        obj = grp;
      } else if (spec.role === 'CONSERVATOR_TANK') {
        const grp = new THREE.Group();
        const cyl = new THREE.Mesh(new THREE.CylinderGeometry(0.27, 0.27, 1.48, 20), this.mats.ansi70Gray);
        cyl.rotation.x = Math.PI / 2;
        cyl.castShadow = true;
        grp.add(cyl);
        // Magnetic Oil Level Gauge (MOG) Dial on South End Cap with Physically Sweeping Needle!
        const dial = new THREE.Mesh(new THREE.CylinderGeometry(0.15, 0.15, 0.04, 18), this.mats.voltShellWhite);
        dial.rotation.x = Math.PI / 2;
        dial.position.set(0, 0, 0.76);
        grp.add(dial);
        this.mogNeedle = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.12, 0.02), this.mats.lotoRed);
        this.mogNeedle.position.set(0, 0, 0.79);
        grp.add(this.mogNeedle);
        obj = grp;
      } else if (spec.role === 'BUCHHOLZ_RELAY') {
        const grp = new THREE.Group();
        const pipe = new THREE.Mesh(new THREE.CylinderGeometry(0.045, 0.045, 0.64, 12), this.mats.darkSteel);
        pipe.rotation.z = Math.PI / 2;
        const body = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.22, 0.18), this.mats.valveBlue);
        const arrow = new THREE.Mesh(new THREE.ConeGeometry(0.045, 0.11, 8), this.mats.safetyYellow);
        arrow.rotation.z = -Math.PI / 2;
        arrow.position.set(0.02, 0.15, 0);
        grp.add(pipe, body, arrow);
        obj = grp;
      } else if (spec.role === 'SILICA_BREATHER') {
        const grp = new THREE.Group();
        const ventPipe = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 1.25, 8), this.mats.galvanizedSteel);
        ventPipe.position.y = 0.6;
        const jar = new THREE.Mesh(new THREE.CylinderGeometry(0.068, 0.068, 0.28, 14), this.mats.silicaOrange);
        grp.add(ventPipe, jar);
        obj = grp;
      } else if (spec.role === 'HV_BUSHING') {
        const grp = buildPorcelainShedGroup(spec.size.y, 0.115, 9, this.mats);
        // Visible flexible braided copper internal draw-lead pulling up through hollow stem!
        const lead = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.42, 10), this.mats.copper);
        lead.position.y = spec.size.y * 0.5 + 0.18;
        lead.visible = false;
        grp.add(lead);
        this.drawLeadMeshes.set(spec.id, lead);
        obj = grp;
      } else if (spec.role === 'LV_BUSHING') {
        const grp = new THREE.Group();
        const ins = buildPorcelainShedGroup(0.26, 0.065, 3, this.mats);
        ins.rotation.z = -Math.PI / 2;
        const spade = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.09, 0.04), this.mats.tinCopper);
        spade.position.x = 0.16;
        grp.add(ins, spade);
        obj = grp;
      } else if (spec.role === 'SURGE_ARRESTER') {
        const grp = new THREE.Group();
        const body = buildPorcelainShedGroup(0.64, 0.068, 6, this.mats);
        body.children.forEach((ch) => {
          if (ch instanceof THREE.Mesh && ch.material === this.mats.porcelainBrown) ch.material = this.mats.arresterPolymer;
        });
        const topLead = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.72, 8), this.mats.copper);
        topLead.rotation.z = -0.68;
        topLead.position.set(0.32, 0.52, 0);
        grp.add(body, topLead);
        obj = grp;
      } else if (spec.role === 'GANTRY_COLUMN') {
        const col = new THREE.Mesh(new THREE.BoxGeometry(0.2, 4.34, 0.2), this.mats.galvanizedSteel);
        col.castShadow = true;
        obj = col;
      } else if (spec.role === 'GOAB_SWITCH') {
        const grp = new THREE.Group();
        // Galvanized H-frame steel crossarm
        const arm = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.22, 3.24), this.mats.galvanizedSteel);
        arm.castShadow = true;
        grp.add(arm);

        // 3-Pole 15 kV GOAB Disconnect Switch with PHYSICALLY PIVOTING COPPER KNIFE BLADES!
        for (const pz of HV_PHASE_Z) {
          // West strain dead-end insulator string
          const strain = buildPorcelainShedGroup(0.46, 0.075, 4, this.mats);
          strain.rotation.z = Math.PI / 2;
          strain.position.set(-0.28, 0.06, pz);
          grp.add(strain);

          // Twin vertical post insulators carrying the GOAB jaws & hinge
          const postW = buildPorcelainShedGroup(0.32, 0.06, 3, this.mats);
          postW.position.set(-0.14, 0.26, pz);
          const postE = buildPorcelainShedGroup(0.32, 0.06, 3, this.mats);
          postE.position.set(0.24, 0.26, pz);
          grp.add(postW, postE);

          // Pivoting Copper Knife Blade Group (rotates 60° OPEN <-> 0° CLOSED!)
          const bladePivot = new THREE.Group();
          bladePivot.position.set(0.24, 0.44, pz);
          const blade = new THREE.Mesh(new THREE.BoxGeometry(0.42, 0.036, 0.045), this.mats.copper);
          blade.position.x = -0.2;
          bladePivot.add(blade);
          grp.add(bladePivot);
          this.goabBlades.push(bladePivot);
        }

        // Common Interphase Shaft + Vertical Galvanized Operating Pipe + Padlockable Handle
        const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.024, 0.024, 3.1, 10), this.mats.galvanizedSteel);
        shaft.rotation.x = Math.PI / 2;
        shaft.position.set(0.24, 0.14, 0);
        grp.add(shaft);
        const opPipe = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 3.2, 8), this.mats.galvanizedSteel);
        opPipe.position.set(0.08, -1.65, 1.54);
        grp.add(opPipe);
        this.goabHandle = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.05, 0.05), this.mats.safetyYellow);
        this.goabHandle.position.set(0.08, -3.15, 1.58);
        grp.add(this.goabHandle);
        obj = grp;
      } else if (spec.role === 'HV_ACSR_SPAN') {
        const pIdx = (spec.phaseIndex ?? 0) as 0 | 1 | 2;
        const pts: Vec3[] = [];
        for (let k = 0; k <= 14; k++) pts.push(evaluateAcsrCatenaryPoint(pIdx, k / 14));
        // Store in world coords centered around installedPose so pose sync aligns cleanly!
        const origin = spec.installedPose.pos;
        const rel = pts.map((p) => ({ x: p.x - origin.x, y: p.y - origin.y, z: p.z - origin.z }));
        obj = makeTubeFromPoints(rel, 0.016, this.mats.acsrAluminum, 22);
      } else if (spec.role === 'HV_DROPPER') {
        const pIdx = (spec.phaseIndex ?? 0) as 0 | 1 | 2;
        const pts: Vec3[] = [];
        for (let k = 0; k <= 12; k++) pts.push(evaluateHvDropperPoint(pIdx, k / 12));
        const origin = spec.installedPose.pos;
        const rel = pts.map((p) => ({ x: p.x - origin.x, y: p.y - origin.y, z: p.z - origin.z }));
        obj = makeTubeFromPoints(rel, 0.015, this.mats.copper, 16);
      } else {
        // LV_BUS_SHUNT: Flexible laminated C11000 copper expansion braid + Belleville bolt block!
        const grp = new THREE.Group();
        const braid = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.085, 0.085), this.mats.copper);
        braid.castShadow = true;
        this.registerFlirMesh(braid);
        const bolt = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.13, 8), this.mats.brass);
        grp.add(braid, bolt);
        obj = grp;
      }

      obj.position.set(spec.stagedPose.pos.x, spec.stagedPose.pos.y, spec.stagedPose.pos.z);
      obj.quaternion.set(spec.stagedPose.quat.x, spec.stagedPose.quat.y, spec.stagedPose.quat.z, spec.stagedPose.quat.w);
      this.compMeshes.set(spec.id, obj);
      this.root.add(obj);
    }

    // ASTM F855 Personal Protective Grounds (PPGs): Ground Stud Clamp + 3 Yellow-Jacketed Overhead Jumpers
    this.ppgGroundClamp = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.14, 0.14), this.mats.brass);
    this.ppgGroundClamp.position.set(PPG_GROUND_STUD_POS.x, PPG_GROUND_STUD_POS.y, PPG_GROUND_STUD_POS.z);
    this.ppgGroundClamp.visible = false;
    this.root.add(this.ppgGroundClamp);

    for (let i = 0; i < 3; i++) {
      const topPt = PPG_LINE_CLAMP_POSITIONS[i];
      const midPt: Vec3 = {
        x: (PPG_GROUND_STUD_POS.x + topPt.x) * 0.5 - 0.35,
        y: (PPG_GROUND_STUD_POS.y + topPt.y) * 0.45,
        z: (PPG_GROUND_STUD_POS.z + topPt.z) * 0.5,
      };
      const jumper = makeTubeFromPoints([PPG_GROUND_STUD_POS, midPt, topPt], 0.022, this.mats.ppgJacketYellow, 18);
      jumper.visible = false;
      this.ppgJumpers.push(jumper);
      this.root.add(jumper);
    }

    // FLIR Thermal Joint Inspection Spheres (visible when FLIR Overlay is toggled ON!)
    for (const ph of ['a', 'b', 'c', 'n'] as const) {
      const idx = ['a', 'b', 'c', 'n'].indexOf(ph);
      const mat = new THREE.MeshStandardMaterial({
        color: '#38bdf8',
        emissive: '#38bdf8',
        emissiveIntensity: 0.9,
        transparent: true,
        opacity: 0.88,
      });
      const m = new THREE.Mesh(new THREE.SphereGeometry(0.14, 14, 12), mat);
      m.position.set(1.48, TX_LV_THROAT_Y, TX_LV_BUSHING_Z[idx]);
      m.visible = false;
      this.jointThermalSpheres.set(`belleville_lv_${ph}`, { mesh: m, mat });
      this.root.add(m);
    }
    for (let i = 0; i < 3; i++) {
      const ph = (['a', 'b', 'c'] as const)[i];
      const mat = new THREE.MeshStandardMaterial({
        color: '#38bdf8',
        emissive: '#38bdf8',
        emissiveIntensity: 0.9,
        transparent: true,
        opacity: 0.88,
      });
      const m = new THREE.Mesh(new THREE.SphereGeometry(0.13, 14, 12), mat);
      m.position.set(TX_HV_BUSHING_X, TX_HV_CAP_Y + 0.04, TX_HV_BUSHING_Z[i]);
      m.visible = false;
      this.jointThermalSpheres.set(`hv_crimp_lug_${ph}`, { mesh: m, mat });
      this.root.add(m);
    }
  }

  private buildPowerFlowPulsesAndOverlays(): void {
    // 13.8 kV Amber-Gold Overhead Energy Pulse Beads (3 phases × 4 beads)
    const hvBeadMat = new THREE.MeshBasicMaterial({ color: '#fbbf24' });
    const lvBeadMat = new THREE.MeshBasicMaterial({ color: '#34d399' });
    for (const ph of [0, 1, 2] as const) {
      for (let k = 0; k < 4; k++) {
        const m = new THREE.Mesh(new THREE.SphereGeometry(0.055, 10, 8), hvBeadMat);
        m.visible = false;
        this.hvPulseBeads.push({ mesh: m, phase: ph, offset: k / 4 });
        this.root.add(m);

        const lm = new THREE.Mesh(new THREE.SphereGeometry(0.06, 10, 8), lvBeadMat);
        lm.visible = false;
        this.lvPulseBeads.push({ mesh: lm, phase: ph, offset: k / 4 });
        this.root.add(lm);
      }
    }

    // 3.5 m IEEE 1584 Arc-Flash Boundary Perimeter Ring on Yard Floor
    this.afbMat = new THREE.MeshBasicMaterial({
      color: '#ef4444',
      transparent: true,
      opacity: 0.22,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.afbRing = new THREE.Mesh(new THREE.RingGeometry(ARC_FLASH_BOUNDARY_M - 0.08, ARC_FLASH_BOUNDARY_M, 64), this.afbMat);
    this.afbRing.rotation.x = -Math.PI / 2;
    this.afbRing.position.set(0, 0.04, 0);
    this.afbRing.visible = false;
    this.root.add(this.afbRing);

    // Subtle Transformer Acoustic Core-Hum Ripple Ring
    this.coreHumRing = new THREE.Mesh(
      new THREE.RingGeometry(1.4, 1.54, 48),
      new THREE.MeshBasicMaterial({ color: '#f59e0b', transparent: true, opacity: 0.35, side: THREE.DoubleSide, depthWrite: false }),
    );
    this.coreHumRing.rotation.x = -Math.PI / 2;
    this.coreHumRing.position.set(0, 0.36, 0);
    this.coreHumRing.visible = false;
    this.root.add(this.coreHumRing);

    // Dramatic Arc-Flash Blast Sphere & Light (only fires in LOTO_VIOLATION_ARC!)
    this.arcFlashLight = new THREE.PointLight('#bae6fd', 0, 22, 1.4);
    this.arcFlashSphere = new THREE.Mesh(
      new THREE.SphereGeometry(0.75, 18, 14),
      new THREE.MeshBasicMaterial({ color: '#e0f2fe', transparent: true, opacity: 0.88 }),
    );
    this.arcFlashSphere.visible = false;
    this.root.add(this.arcFlashLight, this.arcFlashSphere);
  }

  private buildInteractivePhysicsOverlays(): void {
    // Live Online A* Planned Path Polylines on Yard Gravel (DEX cyan, VOLT amber)
    const dexGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
    this.dexPathLine = new THREE.Line(
      dexGeo,
      new THREE.LineBasicMaterial({ color: '#38bdf8', transparent: true, opacity: 0.9 }),
    );
    this.dexPathLine.visible = false;
    this.dexPathLine.frustumCulled = false;

    const voltGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
    this.voltPathLine = new THREE.Line(
      voltGeo,
      new THREE.LineBasicMaterial({ color: '#fb923c', transparent: true, opacity: 0.9 }),
    );
    this.voltPathLine.visible = false;
    this.voltPathLine.frustumCulled = false;

    this.root.add(this.dexPathLine, this.dexPathDots, this.voltPathLine, this.voltPathDots);

    // Aerodynamic Wind Gust Streak Lines (visible when wind impulse hits ATLAS suspended load)
    const streakMat = new THREE.MeshBasicMaterial({
      color: '#e0f2fe',
      transparent: true,
      opacity: 0.65,
      depthWrite: false,
    });
    const streakGeo = new THREE.CylinderGeometry(0.014, 0.014, 1.65, 6);
    streakGeo.rotateZ(Math.PI / 2);
    for (let i = 0; i < 6; i++) {
      const m = new THREE.Mesh(streakGeo, streakMat);
      m.position.set(0, ((i % 3) - 1) * 0.42, (Math.floor(i / 3) - 0.5) * 0.72);
      this.windStreaks.push(m);
      this.windGroup.add(m);
    }
    this.windGroup.visible = false;
    this.root.add(this.windGroup);
  }

  private makeBarricadeMesh(size: Vec3): THREE.Group {
    const grp = new THREE.Group();
    const w = size.x;
    const h = size.y;
    const d = size.z;

    // Weighted dark rubber jersey base
    const base = new THREE.Mesh(
      new THREE.BoxGeometry(w, h * 0.24, d),
      this.mats.darkSteel,
    );
    base.position.y = -h * 0.38;
    base.castShadow = true;
    base.receiveShadow = true;
    grp.add(base);

    // High-visibility safety-orange barricade body
    const orangeMat = new THREE.MeshStandardMaterial({
      color: '#f97316',
      roughness: 0.45,
      metalness: 0.08,
    });
    const body = new THREE.Mesh(new THREE.BoxGeometry(w * 0.94, h * 0.68, d * 0.72), orangeMat);
    body.position.y = h * 0.08;
    body.castShadow = true;
    body.receiveShadow = true;
    grp.add(body);

    // Reflective white OSHA barricade stripes on front & back faces
    const stripeMat = new THREE.MeshStandardMaterial({
      color: '#f8fafc',
      emissive: '#e2e8f0',
      emissiveIntensity: 0.22,
      roughness: 0.3,
    });
    for (const sy of [-0.04, 0.24]) {
      const stripe = new THREE.Mesh(new THREE.BoxGeometry(w * 0.96, 0.11, d * 0.75), stripeMat);
      stripe.position.y = sy;
      grp.add(stripe);
    }

    // Flashing amber hazard warning beacon on top
    const beacon = new THREE.Mesh(
      new THREE.CylinderGeometry(0.065, 0.075, 0.12, 12),
      new THREE.MeshStandardMaterial({
        color: '#f59e0b',
        emissive: '#f59e0b',
        emissiveIntensity: 1.6,
        roughness: 0.25,
      }),
    );
    beacon.position.y = h * 0.48;
    grp.add(beacon);

    return grp;
  }

  private syncPlannedPathVisual(
    line: THREE.Line,
    dotsGroup: THREE.Group,
    path: Vec3[],
    dotColor: string,
  ): void {
    if (path.length < 2) {
      line.visible = false;
      dotsGroup.visible = false;
      return;
    }
    let totalLen = 0;
    for (let i = 1; i < path.length; i++) {
      totalLen += Math.hypot(path[i].x - path[i - 1].x, path[i].z - path[i - 1].z);
    }
    if (totalLen < 0.35) {
      line.visible = false;
      dotsGroup.visible = false;
      return;
    }

    const pts = path.map((p) => new THREE.Vector3(p.x, 0.06, p.z));
    line.geometry.dispose();
    line.geometry = new THREE.BufferGeometry().setFromPoints(pts);
    line.visible = true;

    // Render crisp waypoint node discs for turns/goal along the live A* route
    while (dotsGroup.children.length > 0) {
      dotsGroup.remove(dotsGroup.children[0]);
    }
    const dotGeo = new THREE.CylinderGeometry(0.07, 0.07, 0.02, 10);
    const dotMat = new THREE.MeshBasicMaterial({ color: dotColor });
    for (let i = 1; i < path.length; i++) {
      const m = new THREE.Mesh(dotGeo, dotMat);
      m.position.set(path[i].x, 0.065, path[i].z);
      dotsGroup.add(m);
    }
    dotsGroup.visible = true;
  }

  public update(snap: SubstationSnapshot, dt: number, animTime: number): void {
    const sw = snap.switchgear;
    const el = snap.electrical;

    // 1. Sync every discretized component mesh & HV draw-lead pull progress
    for (const [id, st] of Object.entries(snap.components)) {
      const mesh = this.compMeshes.get(id);
      if (!mesh) continue;
      // Hide un-strung wire spans/droppers/ground loop until staged/installed!
      const spec = COMPONENT_MAP[id];
      const isWire = spec.role === 'HV_ACSR_SPAN' || spec.role === 'HV_DROPPER' || spec.role === 'GROUND_LOOP';
      mesh.visible = !isWire || st.status !== 'STAGED';
      mesh.position.set(st.pose.pos.x, st.pose.pos.y, st.pose.pos.z);
      mesh.quaternion.set(st.pose.quat.x, st.pose.quat.y, st.pose.quat.z, st.pose.quat.w);

      const lead = this.drawLeadMeshes.get(id);
      if (lead) {
        lead.visible = st.drawLeadProgress > 0.05 && st.status !== 'TORQUED';
        lead.scale.y = Math.max(0.15, st.drawLeadProgress);
      }
    }

    // 2. Animate Moving Power-Transfer Hardware!
    this.genFanRotor.rotation.z += (sw.genRpm / 60) * dt * 0.45;
    this.westVcbCarriage.position.x = WEST_GEN_BREAKER_POS.x + (sw.westBreakerRackedIn ? 0.02 : 0.14);
    this.westLotoLock.visible = sw.westLotoLocked;
    this.eastLotoLock.visible = sw.eastMainLotoLocked;

    // Switchboard breaker handles physically rotate 42° OPEN vs CLOSED!
    this.eastMainHandle.rotation.x = sw.eastMainBreakerClosed ? -0.65 : 0.65;
    this.eastF1Handle.rotation.x = sw.feederF1LightsClosed ? -0.65 : 0.65;
    this.eastF2Handle.rotation.x = sw.feederF2PumpClosed ? -0.65 : 0.65;

    // 3-Pole 15 kV GOAB Copper Knife Blades pivot 62° OPEN <-> 0° CLOSED in unison!
    const bladeAngle = (1 - sw.goabBladeClosedFrac) * 1.1;
    for (const b of this.goabBlades) b.rotation.z = -bladeAngle;
    this.goabHandle.rotation.z = sw.goabBladeClosedFrac * 1.1;

    // Radiator DN80 Butterfly Valve Handles rotate 90° OPEN!
    for (const vh of this.radiatorValveHandles) {
      vh.rotation.y = sw.radiatorValvesOpenFrac * (Math.PI / 2);
    }
    // Conservator MOG Oil-Level Needle sweeps -65° (EMPTY) -> +25° (25°C NORMAL)
    this.mogNeedle.rotation.z = 1.15 - sw.oilFillFrac * 1.55;
    this.detcWheel.rotation.x = (sw.detcTapIndex - 2) * 0.7;
    this.x0NeutralStrap.visible = sw.x0NeutralBonded;
    if (this.tankGroundRisers[0]) this.tankGroundRisers[0].visible = Boolean(snap.joints['cadweld_tank_1']?.seated);
    if (this.tankGroundRisers[1]) this.tankGroundRisers[1].visible = Boolean(snap.joints['cadweld_tank_2']?.seated);

    // ASTM F855 PPG Ground Stud & Phase Jumpers
    this.ppgGroundClamp.visible = sw.ppgGroundClampAttached;
    for (let i = 0; i < 3; i++) {
      this.ppgJumpers[i].visible = sw.ppgPhaseClampsAttached[i];
    }
    this.vacuumHose.visible = snap.phase === 'PHASE_6_VACUUM_OIL_FILL';

    // 3. Live Canvas Screens (West EMCP + East Power-Quality Marquee)
    this.mats.updateWestEmcp({
      running: sw.genEngineRunning,
      lotoLocked: sw.westLotoLocked,
      breakerClosed: sw.westBreakerClosed,
      rpm: sw.genRpm,
      hz: sw.genFrequencyHz,
      vHvKv: el.vHvKv,
      iHv: el.iHvAmps,
    });
    this.mats.updateEastMarquee({
      online: el.eastBusEnergized,
      lotoLocked: sw.eastMainLotoLocked,
      vHvKv: el.vHvKv,
      vLvLL: el.vLvLLVolts,
      vLvLN: el.vLvLNVolts,
      kw: el.activePowerKw,
      iLv: el.iLvAmps,
      pf: el.powerFactor,
      phaseSeq: el.phaseSequence,
      pumpRpm: el.pumpRpm,
    });

    // 4. East Facility Live Loads: 277 V Cabin Windows & Floodlights + 480 V Dewatering Pump & Water Flow!
    const lf = el.lightsIntensityFrac;
    this.mats.cabinWindowMat.emissiveIntensity = lf * 2.15;
    this.mats.floodLensMat.emissiveIntensity = lf * 2.55;
    this.cabinInteriorLight.intensity = lf * 7.5;
    for (const fl of this.floodLights) fl.intensity = lf * 14.0;

    // Dewatering pump flywheels & top cooling fans spin CW (+RPM A-B-C) or CCW (-RPM C-B-A!)
    const omegaVis = (el.pumpRpm / 1800) * 14.0; // crisp watchable spin rate!
    this.pumpAngleRad += omegaVis * dt;
    for (const fw of this.pumpFlywheels) fw.rotation.x = this.pumpAngleRad;
    for (const cf of this.pumpCoolingFans) cf.rotation.y = -this.pumpAngleRad * 1.15;
    this.pressureNeedle.rotation.z = 1.2 - (el.pumpPressurePsi / 90) * 2.4;
    const waterOn = el.pumpPressurePsi > 8;
    this.waterWaterfall.visible = waterOn;
    if (waterOn) {
      const pulse = 0.92 + 0.12 * Math.sin(animTime * 24);
      this.waterWaterfall.scale.set(pulse, 1, pulse);
      this.waterPoolMat.opacity = 0.68 + 0.16 * Math.sin(animTime * 10);
    }

    // 5. Live Power-Transfer Pulse Beads (Amber 13.8 kV Overhead + Emerald 480 V Copper Busway)
    const hvFlowOn = el.txPrimaryEnergized;
    const lvFlowOn = el.eastBusEnergized && el.activePowerKw > 5;
    const hvSpeed = 0.55 + (el.iHvAmps / 65) * 1.4;
    const lvSpeed = 0.65 + (el.iLvAmps / 950) * 1.8;
    for (const b of this.hvPulseBeads) {
      b.mesh.visible = hvFlowOn;
      if (hvFlowOn) {
        const u = (animTime * hvSpeed + b.offset) % 1;
        const pt = u < 0.72 ? evaluateAcsrCatenaryPoint(b.phase, u / 0.72) : evaluateHvDropperPoint(b.phase, (u - 0.72) / 0.28);
        b.mesh.position.set(pt.x, pt.y, pt.z);
      }
    }
    for (const b of this.lvPulseBeads) {
      b.mesh.visible = lvFlowOn;
      if (lvFlowOn) {
        const u = (animTime * lvSpeed + b.offset) % 1;
        b.mesh.position.set(1.48 + u * 4.15, TX_LV_THROAT_Y + 0.08, TX_LV_BUSHING_Z[b.phase]);
      }
    }

    // 6. Arc-Flash Ring, Core Hum Ring & Arc-Flash Blast Visual
    const liveSwitch = el.hvBusEnergized || el.txPrimaryEnergized || snap.phase === 'PHASE_8_CLEAR_PPG_GEN_START';
    this.afbRing.visible = liveSwitch;
    if (liveSwitch) {
      this.afbMat.opacity = 0.18 + 0.1 * Math.sin(animTime * 5);
    }
    this.coreHumRing.visible = el.txCoreHumIntensity > 0.05;
    if (this.coreHumRing.visible) {
      const k = (animTime * 1.6) % 1;
      this.coreHumRing.scale.setScalar(0.85 + k * 0.9);
      (this.coreHumRing.material as THREE.MeshBasicMaterial).opacity = (1 - k) * 0.35 * el.txCoreHumIntensity;
    }

    if (el.arcFlashActive) {
      const flk = 0.65 + 0.35 * Math.sin(animTime * 55);
      this.arcFlashSphere.visible = true;
      this.arcFlashSphere.position.set(el.arcFlashPos.x, el.arcFlashPos.y, el.arcFlashPos.z);
      this.arcFlashSphere.scale.setScalar(0.8 + 0.45 * flk);
      this.arcFlashLight.position.copy(this.arcFlashSphere.position);
      this.arcFlashLight.intensity = 22 * flk;
    } else {
      this.arcFlashSphere.visible = false;
      this.arcFlashLight.intensity = 0;
    }

    // 7. FLIR Thermal Mode Coloring (Blue 24°C -> Cyan 35°C -> Blazing White-Red 140°C Hotspot!)
    if (this.flirOverlay) {
      const cTmp = new THREE.Color();
      const baseTankTemp = 26 + el.loadPct * 0.45;
      for (const item of this.flirTintTargets) {
        tempToFlirColor(baseTankTemp, cTmp);
        item.flirMat.color.copy(cTmp);
        item.flirMat.emissive.copy(cTmp);
      }
      for (const [jId, jt] of this.jointThermalSpheres) {
        const jState = snap.joints[jId];
        if (!jState) continue;
        tempToFlirColor(jState.tempC, cTmp);
        jt.mat.color.copy(cTmp);
        jt.mat.emissive.copy(cTmp);
        jt.mat.emissiveIntensity = jState.hotspotFault ? 2.4 : 0.75;
        jt.mesh.scale.setScalar(jState.hotspotFault ? 1.35 + 0.18 * Math.sin(animTime * 10) : 0.85);
      }
    }

    // 8. Sync Real Rapier3D Dropped Steel Bolts
    for (const d of snap.droppedHardware) {
      let m = this.droppedMeshes.get(d.id);
      if (!m) {
        m = new THREE.Mesh(new THREE.CylinderGeometry(d.radiusM * 1.5, d.radiusM * 1.5, d.lengthM, 8), this.mats.brass);
        m.castShadow = true;
        this.droppedMeshes.set(d.id, m);
        this.droppedGroup.add(m);
      }
      m.position.set(d.pos.x, d.pos.y, d.pos.z);
      m.quaternion.set(d.quat.x, d.quat.y, d.quat.z, d.quat.w);
    }

    // 9. Sync Real 85 kg Rapier3D Dynamic Construction Barricades
    const liveObsIds = new Set<string>();
    for (const o of snap.dynamicObstacles) {
      liveObsIds.add(o.id);
      let grp = this.obstacleMeshes.get(o.id);
      if (!grp) {
        grp = this.makeBarricadeMesh(o.size);
        this.obstacleMeshes.set(o.id, grp);
        this.obstacleGroup.add(grp);
      }
      grp.position.set(o.pos.x, o.pos.y, o.pos.z);
      grp.quaternion.set(o.quat.x, o.quat.y, o.quat.z, o.quat.w);
    }
    for (const [id, grp] of this.obstacleMeshes) {
      if (!liveObsIds.has(id)) {
        this.obstacleGroup.remove(grp);
        this.obstacleMeshes.delete(id);
      }
    }

    // 10. Sync Live Online A* Planned Navigation Ribbons
    this.syncPlannedPathVisual(this.dexPathLine, this.dexPathDots, snap.dex.plannedPath, '#38bdf8');
    this.syncPlannedPathVisual(this.voltPathLine, this.voltPathDots, snap.volt.plannedPath, '#fb923c');

    // 11. Animate Aerodynamic Wind Gust Streaks when lateral impulse hits hoisted load
    const pt = snap.physicsTelemetry;
    this.windGroup.visible = pt.windGustActive;
    if (pt.windGustActive) {
      this.windGroup.position.set(pt.windGustPos.x, pt.windGustPos.y, pt.windGustPos.z);
      this.windGroup.rotation.y = Math.atan2(-pt.windGustDir.z, pt.windGustDir.x);
      for (let i = 0; i < this.windStreaks.length; i++) {
        const phase = ((animTime * 4.5 + i * 0.27) % 1) - 0.5;
        this.windStreaks[i].position.x = phase * 3.4;
      }
    }
  }
}
