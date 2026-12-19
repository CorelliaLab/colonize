import { createScenarioBlueprint } from './blueprints.ts';
import type {
  BlueprintPart,
  ConcreteStateSnapshot,
  EoatToolId,
  ExcavationStateSnapshot,
  FaultMode,
  FluidParticle,
  PartRuntimeState,
  PartSnapshot,
  QaGateSnapshot,
  RobotRole,
  RobotSnapshot,
  RobotStateMode,
  ScenarioBlueprint,
  ScenarioId,
  SiteEventLogEntry,
  SiteSnapshot,
  Vec3,
  WorkOrder,
  WorkOrderSnapshot,
  WorkOrderStatus,
} from './types.ts';

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * Math.max(0, Math.min(1, t));
}

function lerpVec3(a: Vec3, b: Vec3, t: number): Vec3 {
  const c = Math.max(0, Math.min(1, t));
  return {
    x: a.x + (b.x - a.x) * c,
    y: a.y + (b.y - a.y) * c,
    z: a.z + (b.z - a.z) * c,
  };
}

function distXZ(a: Vec3, b: Vec3): number {
  return Math.hypot(a.x - b.x, a.z - b.z);
}

function samplePolyline(points: Vec3[], t: number): Vec3 {
  if (points.length === 0) return { x: 0, y: 0, z: 0 };
  if (points.length === 1) return { ...points[0] };
  const clamped = Math.max(0, Math.min(1, t));
  const segLens: number[] = [];
  let total = 0;
  for (let i = 0; i < points.length - 1; i++) {
    const d = Math.hypot(
      points[i + 1].x - points[i].x,
      points[i + 1].y - points[i].y,
      points[i + 1].z - points[i].z,
    );
    segLens.push(d);
    total += d;
  }
  if (total <= 1e-6) return { ...points[0] };
  let targetDist = clamped * total;
  for (let i = 0; i < segLens.length; i++) {
    if (targetDist <= segLens[i] || i === segLens.length - 1) {
      const localT = segLens[i] > 1e-6 ? targetDist / segLens[i] : 0;
      return lerpVec3(points[i], points[i + 1], localT);
    }
    targetDist -= segLens[i];
  }
  return { ...points[points.length - 1] };
}

interface InternalRobot {
  id: string;
  role: RobotRole;
  callsign: string;
  homePos: Vec3;
  pos: Vec3;
  yaw: number;
  speed: number;
  state: RobotStateMode;
  activeEoat: EoatToolId;
  activeOrderId: string | null;
  activeOrderLabel: string;
  outriggersDeployed: boolean;
  effectorTarget: Vec3;
  secondaryEffectorTarget?: Vec3;
  carryingPartIds: string[];
  wrenchTimeSec: number;
  totalTimeSec: number;
  zoneLock: string | null;
  laserBeamTarget: Vec3 | null;
}

interface InternalPart {
  spec: BlueprintPart;
  state: PartRuntimeState;
  installProgress: number;
  pos: Vec3;
  rot: Vec3;
  carriedByRobotId: string | null;
  energized: boolean;
  articulationAngle: number;
  faultFlagged: boolean;
}

interface InternalOrder {
  spec: WorkOrder;
  status: WorkOrderStatus;
  elapsed: number;
  progress: number;
  reworkInjected: boolean;
  reworkTimer: number;
}

interface InternalFluid {
  pathIdx: number;
  u: number;
  speed: number;
  pooled: boolean;
}

const DEFAULT_ROLES: {
  id: string;
  role: RobotRole;
  callsign: string;
  eoat: EoatToolId;
  speed: number;
}[] = [
  { id: 'ATLAS-01', role: 'ATLAS_CRANE', callsign: 'ATLAS-CRANE', eoat: 'RIGGING_HOOK', speed: 1.9 },
  { id: 'TERRA-01', role: 'TERRA_CIV', callsign: 'TERRA-CIV', eoat: 'EXCAVATOR_BUCKET', speed: 2.1 },
  { id: 'FRAME-01', role: 'FRAME_MAC', callsign: 'FRAME-MAC', eoat: 'TIMBER_CLAMP', speed: 2.6 },
  { id: 'DEX-01', role: 'DEX_MEP', callsign: 'DEX-MEP', eoat: 'BIMANUAL_GRIPPER', speed: 2.9 },
  { id: 'SURVEY-01', role: 'SURVEY_KIT', callsign: 'SURVEY-KIT', eoat: 'LIDAR_PRISM', speed: 3.6 },
];

function homePositionsForScenario(scenario: ScenarioId): Record<RobotRole, Vec3> {
  switch (scenario) {
    case 'FLAT_PACK':
      return {
        ATLAS_CRANE: { x: -4.2, y: 0, z: -2.6 },
        TERRA_CIV: { x: -4.6, y: 0, z: 2.4 },
        FRAME_MAC: { x: -2.1, y: 0, z: 0.4 },
        DEX_MEP: { x: 0.0, y: 0, z: 1.55 },
        SURVEY_KIT: { x: 2.2, y: 0, z: 1.4 },
      };
    case 'WET_WALL':
      return {
        ATLAS_CRANE: { x: -0.2, y: 0, z: -3.2 },
        TERRA_CIV: { x: -6.2, y: 0, z: 3.1 },
        FRAME_MAC: { x: -3.6, y: 0, z: 2.3 },
        DEX_MEP: { x: -2.4, y: 0, z: 2.1 },
        SURVEY_KIT: { x: 0.4, y: 0, z: 2.8 },
      };
    case 'POWER_DROP':
      return {
        ATLAS_CRANE: { x: -3.5, y: 0, z: -2.9 },
        TERRA_CIV: { x: -5.8, y: 0, z: 3.2 },
        FRAME_MAC: { x: 0.4, y: 0, z: 2.4 },
        DEX_MEP: { x: 2.4, y: 0, z: 2.8 },
        SURVEY_KIT: { x: -0.6, y: 0, z: 3.1 },
      };
    case 'SEWAGE_UTILITY':
      return {
        ATLAS_CRANE: { x: 3.8, y: 0, z: -3.4 },
        TERRA_CIV: { x: -0.4, y: 0, z: -2.8 },
        FRAME_MAC: { x: -2.2, y: 0, z: 2.5 },
        DEX_MEP: { x: 0.4, y: 0, z: 2.6 },
        SURVEY_KIT: { x: -0.8, y: 0, z: 3.1 },
      };
    case 'BATHROOM':
    default:
      return {
        ATLAS_CRANE: { x: 3.8, y: 0, z: -2.9 },
        TERRA_CIV: { x: -3.6, y: 0, z: -0.4 },
        FRAME_MAC: { x: 3.4, y: 0, z: 0.8 },
        DEX_MEP: { x: 2.5, y: 0, z: 2.4 },
        SURVEY_KIT: { x: -2.4, y: 0, z: 2.3 },
      };
  }
}

/**
 * Deterministic SiteOS & Multi-Physics Construction Collective Simulator.
 * Completely headless and renderer-agnostic for Vitest verification & 60Hz WebGL sync.
 */
export class CollectiveSimulation {
  private scenarioId: ScenarioId;
  private faultMode: FaultMode;
  private blueprint!: ScenarioBlueprint;
  private timeSec = 0;

  private robots: InternalRobot[] = [];
  private parts = new Map<string, InternalPart>();
  private orders: InternalOrder[] = [];
  private qaGates: QaGateSnapshot[] = [];
  private zoneLocks = new Map<string, string>(); // zoneId -> orderId

  private concrete!: ConcreteStateSnapshot;
  private excavation!: ExcavationStateSnapshot;
  private fluids: InternalFluid[] = [];
  private wirePullProgress: Record<string, number> = {};
  private powerEnergized = false;
  private scanProgress = 0;
  private marriageProgress = 0;
  private faultsTriggered = 0;
  private reworkCycles = 0;
  private eventLog: SiteEventLogEntry[] = [];

  constructor(scenarioId: ScenarioId = 'BATHROOM', faultMode: FaultMode = 'NONE') {
    this.scenarioId = scenarioId;
    this.faultMode = faultMode;
    this.reset(scenarioId, faultMode);
  }

  public reset(scenarioId: ScenarioId = this.scenarioId, faultMode: FaultMode = this.faultMode): void {
    this.scenarioId = scenarioId;
    this.faultMode = faultMode;
    this.blueprint = createScenarioBlueprint(scenarioId);
    this.timeSec = 0;
    this.zoneLocks.clear();
    this.parts.clear();
    this.fluids = [];
    this.wirePullProgress = {};
    this.powerEnergized = false;
    this.scanProgress = 0;
    this.marriageProgress = 0;
    this.faultsTriggered = 0;
    this.reworkCycles = 0;
    this.eventLog = [];

    const homes = homePositionsForScenario(scenarioId);
    const activeRoles = new Set<RobotRole>();
    for (const o of this.blueprint.orders) {
      activeRoles.add(o.primaryRole);
      if (o.helperRole) activeRoles.add(o.helperRole);
    }

    // Spawn only the collective archetypes participating in this scenario (clean visual clarity!)
    this.robots = DEFAULT_ROLES.filter((d) => activeRoles.has(d.role)).map((def) => {
      const h = homes[def.role];
      return {
        id: def.id,
        role: def.role,
        callsign: def.callsign,
        homePos: { ...h },
        pos: { ...h },
        yaw: Math.atan2(-h.x, -h.z),
        speed: def.speed,
        state: 'IDLE',
        activeEoat: def.eoat,
        activeOrderId: null,
        activeOrderLabel: 'Standby at Staging Bay',
        outriggersDeployed: false,
        effectorTarget: { x: h.x, y: 1.15, z: h.z },
        secondaryEffectorTarget: def.role === 'DEX_MEP' ? { x: h.x + 0.35, y: 1.1, z: h.z } : undefined,
        carryingPartIds: [],
        wrenchTimeSec: 0,
        totalTimeSec: 0,
        zoneLock: null,
        laserBeamTarget: null,
      };
    });

    for (const p of this.blueprint.parts) {
      const initialPos = p.preExisting ? { ...p.pos } : { ...(p.stagingPos ?? { x: 6.0, y: 0.35, z: 0 }) };
      this.parts.set(p.id, {
        spec: p,
        state: p.preExisting ? 'INSTALLED' : 'STAGED',
        installProgress: p.preExisting ? 1 : 0,
        pos: initialPos,
        rot: { ...(p.rot ?? { x: 0, y: 0, z: 0 }) },
        carriedByRobotId: null,
        energized: false,
        articulationAngle: 0,
        faultFlagged: false,
      });
    }

    this.orders = this.blueprint.orders.map((spec) => ({
      spec,
      status: spec.requires.length === 0 ? 'READY' : 'BLOCKED',
      elapsed: 0,
      progress: 0,
      reworkInjected: false,
      reworkTimer: 0,
    }));

    this.concrete = {
      active: Boolean(this.blueprint.concreteBay),
      pourProgress: 0,
      screedProgress: 0,
      cureProgress: 0,
      flatnessMm: 18.0,
      formsStripped: false,
      bimFloorPrinted: false,
      pouringNow: false,
      screedingNow: false,
      screedX: this.blueprint.concreteBay
        ? this.blueprint.concreteBay.center.x - this.blueprint.concreteBay.sizeX / 2
        : 0,
    };

    this.excavation = {
      active: Boolean(this.blueprint.excavationSpec),
      digProgress: 0,
      beddingProgress: 0,
      spoilVolumeM3: 0,
      measuredSlopePct: 0,
      gradeLaserActive: false,
      diggingNow: false,
    };

    if (this.blueprint.electricalPaths) {
      for (const ep of this.blueprint.electricalPaths) {
        this.wirePullProgress[ep.id] = 0;
      }
    }

    this.qaGates = this.buildInitialQaGates();
    this.log('INFO', 'SiteOS', `Compiled ${this.orders.length}-step DAG for ${this.blueprint.meta.title}.`);
    if (this.faultMode !== 'NONE') {
      this.log('WARN', 'Ablation', `Fault injection armed: ${this.faultMode}. SiteOS QA gates monitoring.`);
    }
  }

  private buildInitialQaGates(): QaGateSnapshot[] {
    switch (this.scenarioId) {
      case 'FLAT_PACK':
        return [
          {
            id: 'qa-fp-square',
            label: 'Carcass Squareness & Torque',
            standard: 'DFAA ±0.5 mm / 4.2 N·m',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: 'Δ ≤ 0.5 mm',
          },
          {
            id: 'qa-fp-hinge',
            label: 'Cabinet Door Hinge Swing',
            standard: 'Zero Bind 0°–75°',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '75° Smooth',
          },
        ];
      case 'BATHROOM':
        return [
          {
            id: 'qa-ba-slab',
            label: 'Concrete Slab Flatness',
            standard: 'ACI 117 Slab Grade',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '≤ 3.0 mm',
          },
          {
            id: 'qa-ba-dwv',
            label: 'DWV Gravity Flow & Slope',
            standard: 'IPC §704.1',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '≥ 2.08% Flow',
          },
          {
            id: 'qa-ba-gfci',
            label: '20A GFCI Circuit & Loads',
            standard: 'NEC §210.11(C)(3)',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '120V / PASS',
          },
          {
            id: 'qa-ba-door',
            label: 'Pre-Hung Door Plumb & Swing',
            standard: 'AWI ±1.5 mm Reveal',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '82° Zero Bind',
          },
        ];
      case 'WET_WALL':
        return [
          {
            id: 'qa-ww-bench',
            label: 'Factory Bench Hydro & Continuity',
            standard: 'Test-Before-Integrate',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '80 psi / 0 Ω',
          },
          {
            id: 'qa-ww-dock',
            label: 'Field Marriage Datum Alignment',
            standard: 'NAAMS ±2.0 mm',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '≤ 2.0 mm',
          },
          {
            id: 'qa-ww-live',
            label: 'Field 200A & Utility Commissioning',
            standard: 'Live Bay Handover',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '240V Live',
          },
        ];
      case 'POWER_DROP':
        return [
          {
            id: 'qa-pw-scan',
            label: 'As-Built Concrete Shell Scan',
            standard: '3D LiDAR Fit ±1.5 mm',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: 'Registered',
          },
          {
            id: 'qa-pw-pull',
            label: 'EMT Conduit & THHN Pull',
            standard: 'NEC Fill ≤ 40%',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '100% Pulled',
          },
          {
            id: 'qa-pw-live',
            label: 'Generator ATS & Live Load',
            standard: '240V / Ground < 0.1 Ω',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: 'Energized',
          },
        ];
      case 'SEWAGE_UTILITY':
        return [
          {
            id: 'qa-sw-pit',
            label: 'Pit Depth & Gravel Compaction',
            standard: '95% Proctor / -1.15m',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: 'Verified',
          },
          {
            id: 'qa-sw-grade',
            label: 'Gravity Sewer Pipe Grade',
            standard: 'IPC §704.1 Continuous',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: '2.08% Slope',
          },
          {
            id: 'qa-sw-flow',
            label: 'Hydraulic Flush & Lift Pump',
            standard: 'Zero Pooling / Active Lift',
            status: 'PENDING',
            measuredValue: '—',
            targetValue: 'Flowing OK',
          },
        ];
    }
  }

  public getBlueprint(): ScenarioBlueprint {
    return this.blueprint;
  }

  public getScenarioId(): ScenarioId {
    return this.scenarioId;
  }

  public getFaultMode(): FaultMode {
    return this.faultMode;
  }

  private log(level: SiteEventLogEntry['level'], source: string, message: string): void {
    this.eventLog.unshift({
      timeSec: Number(this.timeSec.toFixed(1)),
      level,
      source,
      message,
    });
    if (this.eventLog.length > 36) {
      this.eventLog.length = 36;
    }
  }

  private findRobot(role: RobotRole): InternalRobot | undefined {
    return this.robots.find((r) => r.role === role);
  }

  private setQa(id: string, patch: Partial<QaGateSnapshot>): void {
    const g = this.qaGates.find((q) => q.id === id);
    if (g) Object.assign(g, patch);
  }

  /** Advance deterministic SiteOS simulation by dt seconds */
  public step(dt: number): void {
    const safeDt = Math.max(0.001, Math.min(0.1, dt));
    this.timeSec += safeDt;

    this.concrete.pouringNow = false;
    this.concrete.screedingNow = false;
    this.excavation.diggingNow = false;

    for (const r of this.robots) {
      r.totalTimeSec += safeDt;
      r.laserBeamTarget = null;
    }

    // 1. Refresh DAG readiness
    const doneSet = new Set(this.orders.filter((o) => o.status === 'DONE').map((o) => o.spec.id));
    for (const o of this.orders) {
      if (o.status === 'BLOCKED' && o.spec.requires.every((req) => doneSet.has(req))) {
        o.status = 'READY';
      }
    }

    // 2. Dispatch READY orders whose primary (+ optional helper) robots and spatial zone are free
    for (const o of this.orders) {
      if (o.status !== 'READY') continue;
      if (this.zoneLocks.has(o.spec.zoneId)) continue;

      const primary = this.findRobot(o.spec.primaryRole);
      if (!primary || primary.activeOrderId !== null) continue;

      const helper = o.spec.helperRole ? this.findRobot(o.spec.helperRole) : undefined;
      if (o.spec.helperRole && (!helper || helper.activeOrderId !== null)) continue;

      // Acquire spatial zone lock & dispatch!
      o.status = 'ACTIVE';
      this.zoneLocks.set(o.spec.zoneId, o.spec.id);
      primary.activeOrderId = o.spec.id;
      primary.activeOrderLabel = o.spec.label;
      primary.activeEoat = o.spec.eoatTool;
      primary.zoneLock = o.spec.zoneId;
      primary.state = 'MOVING_TO_ZONE';
      primary.outriggersDeployed = false;

      if (helper) {
        helper.activeOrderId = o.spec.id;
        helper.activeOrderLabel = `Assist Hold: ${o.spec.label}`;
        helper.zoneLock = o.spec.zoneId;
        helper.state = 'MOVING_TO_ZONE';
        helper.outriggersDeployed = false;
      }

      this.log(
        'INFO',
        primary.callsign,
        `Dispatched ${o.spec.id}: ${o.spec.label} [EOAT: ${o.spec.eoatTool}, Zone: ${o.spec.zoneId}]`,
      );
    }

    // 3. Execute ACTIVE and FAULT_REWORK orders
    for (const o of this.orders) {
      if (o.status !== 'ACTIVE' && o.status !== 'FAULT_REWORK') continue;
      this.stepOrder(o, safeDt);
    }

    // 4. Return idle robots smoothly toward home staging bays
    for (const r of this.robots) {
      if (r.activeOrderId === null) {
        r.outriggersDeployed = false;
        r.carryingPartIds = [];
        const d = distXZ(r.pos, r.homePos);
        if (d > 0.08) {
          this.moveRobotToward(r, r.homePos, safeDt);
          r.state = 'IDLE';
        } else {
          r.state = 'IDLE';
          r.activeOrderLabel = 'Standby at Staging Bay';
          r.effectorTarget = { x: r.pos.x, y: 1.15, z: r.pos.z };
        }
      }
    }

    // 5. Continuous background animations (cured concrete timer, active hydraulic flow, energized indicators)
    if (this.concrete.active && this.concrete.screedProgress >= 0.99 && this.concrete.cureProgress < 1) {
      this.concrete.cureProgress = Math.min(1, this.concrete.cureProgress + safeDt * 0.45);
    }
    this.stepHydraulicParticles(safeDt);
  }

  private moveRobotToward(r: InternalRobot, target: Vec3, dt: number): boolean {
    const dx = target.x - r.pos.x;
    const dz = target.z - r.pos.z;
    const dist = Math.hypot(dx, dz);
    if (dist <= 0.08) {
      r.pos.x = target.x;
      r.pos.z = target.z;
      return true;
    }
    const desiredYaw = Math.atan2(dx, dz);
    let diff = desiredYaw - r.yaw;
    while (diff > Math.PI) diff -= Math.PI * 2;
    while (diff < -Math.PI) diff += Math.PI * 2;
    r.yaw += diff * Math.min(1, dt * 6.5);

    const stepDist = Math.min(dist, r.speed * dt);
    r.pos.x += (dx / dist) * stepDist;
    r.pos.z += (dz / dist) * stepDist;
    return dist - stepDist <= 0.08;
  }

  private faceRobotToward(r: InternalRobot, target: Vec3, dt: number): void {
    const dx = target.x - r.pos.x;
    const dz = target.z - r.pos.z;
    if (Math.hypot(dx, dz) < 0.05) return;
    const desiredYaw = Math.atan2(dx, dz);
    let diff = desiredYaw - r.yaw;
    while (diff > Math.PI) diff -= Math.PI * 2;
    while (diff < -Math.PI) diff += Math.PI * 2;
    r.yaw += diff * Math.min(1, dt * 6.0);
  }

  private stepOrder(o: InternalOrder, dt: number): void {
    const primary = this.findRobot(o.spec.primaryRole)!;
    const helper = o.spec.helperRole ? this.findRobot(o.spec.helperRole) : undefined;

    // Move robots to their assigned work positions before starting active execution
    const primaryAtWork = this.moveRobotToward(primary, o.spec.workPos, dt);
    const helperAtWork = helper && o.spec.helperPos ? this.moveRobotToward(helper, o.spec.helperPos, dt) : true;

    if (!primaryAtWork || !helperAtWork) {
      primary.state = primaryAtWork ? 'TOOL_SWAP' : 'MOVING_TO_ZONE';
      if (helper) helper.state = helperAtWork ? 'ASSISTING_HOLD' : 'MOVING_TO_ZONE';
      return;
    }

    // Outriggers lock down for stiffness!
    primary.outriggersDeployed = primary.role !== 'SURVEY_KIT';
    primary.wrenchTimeSec += dt;
    if (helper) {
      helper.outriggersDeployed = helper.role !== 'SURVEY_KIT';
      helper.wrenchTimeSec += dt;
      helper.state = 'ASSISTING_HOLD';
    }

    // Handle active fault rework pause/recovery cleanly
    if (o.status === 'FAULT_REWORK') {
      o.reworkTimer += dt;
      primary.state = 'REWORKING';
      if (o.reworkTimer >= 2.8) {
        // Rework complete — clear fault flags and resume normal certification!
        for (const p of this.parts.values()) p.faultFlagged = false;
        this.reworkCycles++;
        o.status = 'ACTIVE';
        this.log(
          'PASS',
          'SiteOS',
          `Rework complete on ${o.spec.id} — tolerance restored within specification. Re-running QA gate.`,
        );
      }
      return;
    }

    // Trigger scripted realistic fault ablation once when applicable!
    if (!o.reworkInjected && this.shouldTriggerFault(o)) {
      o.reworkInjected = true;
      o.status = 'FAULT_REWORK';
      o.reworkTimer = 0;
      this.faultsTriggered++;
      this.applyFaultEffects(o);
      return;
    }

    primary.state = o.spec.phase === 'QA_GATE' || o.spec.phase === 'METROLOGY' ? 'QA_SCANNING' : 'EXECUTING';
    o.elapsed += dt;
    o.progress = Math.min(1, o.elapsed / o.spec.durationSec);

    // Execute domain-specific physics & articulated part motions
    this.executeOrderPhysics(o, primary, helper, dt);

    if (o.progress >= 1) {
      this.completeOrder(o, primary, helper);
    }
  }

  private shouldTriggerFault(o: InternalOrder): boolean {
    if (this.faultMode === 'NONE') return false;
    if (this.faultMode === 'GRADE_FAULT') {
      if (this.scenarioId === 'BATHROOM' && o.spec.id === 'BA-13' && o.progress > 0.35) return true;
      if (this.scenarioId === 'SEWAGE_UTILITY' && o.spec.id === 'SW-06' && o.progress > 0.35) return true;
    }
    if (this.faultMode === 'SHIM_FAULT') {
      if (this.scenarioId === 'BATHROOM' && o.spec.id === 'BA-13' && o.progress > 0.45) return true;
      if (this.scenarioId === 'FLAT_PACK' && o.spec.id === 'FP-08' && o.progress > 0.4) return true;
    }
    if (this.faultMode === 'UNSCANNED_RETROFIT') {
      if (this.scenarioId === 'POWER_DROP' && o.spec.id === 'PW-04' && o.progress > 0.3) return true;
      if (this.scenarioId === 'WET_WALL' && o.spec.id === 'WW-06' && o.progress > 0.45) return true;
    }
    return false;
  }

  private applyFaultEffects(o: InternalOrder): void {
    if (this.faultMode === 'GRADE_FAULT') {
      const pipe =
        this.parts.get('sw-pipe-sewer') ?? this.parts.get('bath-dwv-main');
      if (pipe) pipe.faultFlagged = true;
      this.excavation.measuredSlopePct = 0.05;
      this.setQa(this.scenarioId === 'SEWAGE_UTILITY' ? 'qa-sw-grade' : 'qa-ba-dwv', {
        status: 'FAIL_REWORK',
        measuredValue: '0.05% BELLY!',
      });
      if (this.scenarioId === 'SEWAGE_UTILITY') {
        this.setQa('qa-sw-flow', { status: 'FAIL_REWORK', measuredValue: 'CLOG / POOLING' });
      }
      this.log(
        'FAULT',
        'QA-GATE',
        `IPC §704.1 FAIL on ${o.spec.id}: Measured DWV slope 0.05% (< 2.08% min). Water pooling detected — dispatching DEX-MEP re-grade rework!`,
      );
    } else if (this.faultMode === 'SHIM_FAULT') {
      const door = this.parts.get('bath-door-unit') ?? this.parts.get('fp-door-l');
      if (door) {
        door.faultFlagged = true;
        door.articulationAngle = 0.31; // 18 deg jammed!
      }
      this.setQa(this.scenarioId === 'BATHROOM' ? 'qa-ba-door' : 'qa-fp-hinge', {
        status: 'FAIL_REWORK',
        measuredValue: 'BOUND @ 18°!',
      });
      this.log(
        'FAULT',
        'QA-GATE',
        `Millwork Jam on ${o.spec.id}: Jamb out-of-plumb (+4.8mm), door bound at 18°. Dispatching DEX-MEP shim adjustment!`,
      );
    } else if (this.faultMode === 'UNSCANNED_RETROFIT') {
      this.setQa(this.scenarioId === 'POWER_DROP' ? 'qa-pw-scan' : 'qa-ww-dock', {
        status: 'FAIL_REWORK',
        measuredValue: 'Δ 35 mm MISS!',
      });
      this.log(
        'FAULT',
        'SiteOS',
        `As-Built Alignment Halt on ${o.spec.id}: 35 mm offset against weathered field structure. Halting crane/conduit & triggering SURVEY-KIT rescan!`,
      );
    }
  }

  private executeOrderPhysics(
    o: InternalOrder,
    primary: InternalRobot,
    helper: InternalRobot | undefined,
    dt: number,
  ): void {
    const p = o.progress;
    const spec = o.spec;

    // A. Staggered physical pickup & installation of parts in this order
    if (spec.partIds.length > 0) {
      const count = spec.partIds.length;
      const slice = 1 / count;
      primary.carryingPartIds = [];

      for (let i = 0; i < count; i++) {
        const part = this.parts.get(spec.partIds[i]);
        if (!part) continue;
        const startT = i * slice;
        const localT = (p - startT) / slice;
        const pickupPos = part.spec.stagingPos ?? spec.stagingPos;

        if (localT <= 0) {
          part.state = 'STAGED';
          part.installProgress = 0;
        } else if (localT < 1) {
          // Physically interpolate part along a smooth lifted crane/arm arc from staging -> final pose!
          const liftH = primary.role === 'ATLAS_CRANE' ? 1.8 : 0.45;
          const arcY = Math.sin(localT * Math.PI) * liftH;
          const interp = lerpVec3(pickupPos, part.spec.pos, localT);
          interp.y += arcY;
          part.pos = interp;
          part.state = localT < 0.72 ? 'CARRIED' : 'INSTALLING';
          part.installProgress = localT;
          part.carriedByRobotId = primary.id;
          primary.carryingPartIds = [part.spec.id];
          primary.effectorTarget = { ...interp };
          this.faceRobotToward(primary, interp, dt);
          if (helper) {
            helper.effectorTarget = { ...part.spec.pos };
            this.faceRobotToward(helper, part.spec.pos, dt);
          }
        } else {
          part.pos = { ...part.spec.pos };
          part.state = 'INSTALLED';
          part.installProgress = 1;
          part.carriedByRobotId = null;
        }
      }
    }

    // B. Wet Concrete Pour & Vibratory Screed (Messy Continuum Physics — Build 2)
    if (this.blueprint.concreteBay) {
      const bay = this.blueprint.concreteBay;
      if (spec.physicsMode === 'CONCRETE_POUR' && spec.id === bay.pourOrderId) {
        this.concrete.pourProgress = p;
        this.concrete.pouringNow = true;
        // Sweep chute smoothly across the slab bay in a serpentine pass
        const sweepX = bay.center.x + Math.sin(p * Math.PI * 5) * (bay.sizeX * 0.42);
        const sweepZ = bay.center.z + lerp(-bay.sizeZ * 0.4, bay.sizeZ * 0.4, p);
        primary.effectorTarget = { x: sweepX, y: bay.thickness + 0.45, z: sweepZ };
        this.faceRobotToward(primary, primary.effectorTarget, dt);
        this.setQa('qa-ba-slab', { status: 'TESTING', measuredValue: `Pour ${(p * 100).toFixed(0)}%` });
      } else if (spec.physicsMode === 'CONCRETE_SCREED' && spec.id === bay.screedOrderId) {
        this.concrete.screedProgress = p;
        this.concrete.screedingNow = true;
        this.concrete.screedX = lerp(bay.center.x - bay.sizeX * 0.48, bay.center.x + bay.sizeX * 0.48, p);
        this.concrete.flatnessMm = Number(lerp(18.0, 2.1, p).toFixed(1));
        this.concrete.cureProgress = p * 0.65;
        primary.effectorTarget = { x: this.concrete.screedX, y: bay.thickness + 0.14, z: bay.center.z };
        this.faceRobotToward(primary, primary.effectorTarget, dt);
        this.setQa('qa-ba-slab', {
          status: 'TESTING',
          measuredValue: `±${this.concrete.flatnessMm.toFixed(1)} mm`,
        });
      }
    }

    // C. Deformable Earthwork Excavation & Gravel Bedding (Messy Granular Physics — Build 5)
    if (this.blueprint.excavationSpec) {
      const ex = this.blueprint.excavationSpec;
      if (spec.id === ex.excavateOrderId) {
        this.excavation.digProgress = p;
        this.excavation.spoilVolumeM3 = Number((p * 11.4).toFixed(1));
        this.excavation.diggingNow = true;
        // Oscillate excavator bucket between pit/trench and spoil pile!
        const cycle = (p * 7) % 1;
        const digX = lerp(ex.trenchStart.x, ex.pitCenter.x + 0.9, p);
        const digPt = { x: digX, y: -0.95 * p, z: 0 };
        const dumpPt = { x: ex.spoilCenter.x, y: 0.95 * p + 0.4, z: ex.spoilCenter.z };
        const bucketTarget = cycle < 0.55 ? lerpVec3(digPt, dumpPt, cycle / 0.55) : lerpVec3(dumpPt, digPt, (cycle - 0.55) / 0.45);
        primary.effectorTarget = bucketTarget;
        this.faceRobotToward(primary, bucketTarget, dt);
        this.setQa('qa-sw-pit', { status: 'TESTING', measuredValue: `${this.excavation.spoilVolumeM3} m³ dug` });
      } else if (spec.id === ex.beddingOrderId) {
        this.excavation.beddingProgress = p;
        const bedPt = { x: lerp(ex.trenchStart.x, ex.pitCenter.x + 1.0, p), y: -0.85, z: 0 };
        primary.effectorTarget = bedPt;
        this.faceRobotToward(primary, bedPt, dt);
        this.setQa('qa-sw-pit', { status: 'TESTING', measuredValue: `Gravel ${(p * 100).toFixed(0)}%` });
      }
    }

    // D. Factory-to-Field Compound Wet-Wall Marriage Lift (Build 3)
    if (this.blueprint.marriageSpec && spec.id === this.blueprint.marriageSpec.orderId) {
      const ms = this.blueprint.marriageSpec;
      this.marriageProgress = p;
      // 3-segment crane path: 0..0.28 vertical lift -> 0.28..0.74 horizontal swing -> 0.74..1.0 precision lower onto NAAMS pins
      let offset: Vec3;
      const dx = ms.targetCenter.x - ms.originCenter.x;
      const dy = ms.targetCenter.y - ms.originCenter.y;
      const dz = ms.targetCenter.z - ms.originCenter.z;
      const liftDeltaY = ms.liftHeight - ms.originCenter.y;

      if (p < 0.28) {
        const u = p / 0.28;
        offset = { x: 0, y: liftDeltaY * u, z: 0 };
      } else if (p < 0.74) {
        const u = (p - 0.28) / 0.46;
        offset = { x: dx * u, y: liftDeltaY, z: dz * u };
      } else {
        const u = (p - 0.74) / 0.26;
        offset = { x: dx, y: lerp(liftDeltaY, dy, u), z: dz };
      }

      for (const part of this.parts.values()) {
        if (part.spec.prefabGroupId === ms.groupId) {
          part.pos = {
            x: part.spec.pos.x + offset.x,
            y: part.spec.pos.y + offset.y,
            z: part.spec.pos.z + offset.z,
          };
          part.state = p < 0.98 ? 'CARRIED' : 'INSTALLED';
        }
      }
      const hookPt = {
        x: ms.originCenter.x + offset.x,
        y: ms.originCenter.y + offset.y + 1.35,
        z: ms.originCenter.z + offset.z,
      };
      primary.effectorTarget = hookPt;
      this.faceRobotToward(primary, hookPt, dt);
      if (helper) {
        helper.laserBeamTarget = { ...ms.targetCenter };
        this.faceRobotToward(helper, ms.targetCenter, dt);
      }
      this.setQa('qa-ww-dock', { status: 'TESTING', measuredValue: `Crane ${(p * 100).toFixed(0)}%` });
    }

    // E. Laser Scanning & Metrology Sweeps
    if (spec.physicsMode === 'LASER_SCAN') {
      this.scanProgress = Math.max(this.scanProgress, p);
      if (this.blueprint.excavationSpec) this.excavation.gradeLaserActive = true;
      const tgt = this.blueprint.scanTarget?.center ?? { x: 0, y: 1.0, z: 0 };
      const span = this.blueprint.scanTarget?.size.x ?? 3.0;
      const sweep = {
        x: tgt.x + Math.sin(p * Math.PI * 6) * (span * 0.45),
        y: tgt.y + Math.cos(p * Math.PI * 4) * 0.45,
        z: tgt.z + Math.cos(p * Math.PI * 5) * 0.65,
      };
      primary.laserBeamTarget = sweep;
      primary.effectorTarget = sweep;
      this.faceRobotToward(primary, sweep, dt);
      if (this.scenarioId === 'POWER_DROP') {
        this.setQa('qa-pw-scan', { status: 'TESTING', measuredValue: `${(p * 100).toFixed(0)}% Cloud` });
      }
    }

    // F. Cable / Wire Pulling Progress
    if (spec.physicsMode === 'CABLE_PULL' && this.blueprint.electricalPaths) {
      for (const ep of this.blueprint.electricalPaths) {
        if (ep.pullOrderId === spec.id) {
          this.wirePullProgress[ep.id] = p;
          const tip = samplePolyline(ep.points, p);
          primary.effectorTarget = tip;
          this.faceRobotToward(primary, tip, dt);
          if (this.scenarioId === 'POWER_DROP') {
            this.setQa('qa-pw-pull', { status: 'TESTING', measuredValue: `${(p * 100).toFixed(0)}% Pulled` });
          }
        }
      }
    }

    // G. Hydraulic Gravity Test, Electrical Energization & Door Swing QA
    if (spec.physicsMode === 'HYDRAULIC_TEST' || spec.physicsMode === 'ELECTRICAL_TEST' || spec.physicsMode === 'SWING_TEST') {
      if (this.blueprint.hydraulicPaths) {
        const hasPath = this.blueprint.hydraulicPaths.some((hp) => hp.testOrderId === spec.id);
        if (hasPath) {
          this.ensureFluidParticles();
          if (this.scenarioId === 'SEWAGE_UTILITY') {
            this.excavation.measuredSlopePct = 2.09;
            this.setQa('qa-sw-grade', { status: 'TESTING', measuredValue: '2.09% OK' });
            this.setQa('qa-sw-flow', { status: 'TESTING', measuredValue: 'Flushing...' });
          } else if (this.scenarioId === 'BATHROOM') {
            this.setQa('qa-ba-dwv', { status: 'TESTING', measuredValue: '2.1% Flowing' });
          } else if (this.scenarioId === 'WET_WALL') {
            this.setQa('qa-ww-bench', { status: 'TESTING', measuredValue: '80 psi Hold' });
          }
        }
      }

      if (this.blueprint.electricalPaths?.some((ep) => ep.energizeOrderId === spec.id) && p > 0.3) {
        this.powerEnergized = true;
        for (const part of this.parts.values()) {
          if (
            part.spec.kind === 'WORK_LIGHT' ||
            part.spec.kind === 'EXHAUST_FAN' ||
            part.spec.kind === 'GENERATOR_UNIT' ||
            part.spec.kind === 'BREAKER_PANEL'
          ) {
            part.energized = true;
          }
        }
      }

      if (this.blueprint.swingSpec && this.blueprint.swingSpec.testOrderId === spec.id) {
        const door = this.parts.get(this.blueprint.swingSpec.partId);
        if (door) {
          door.articulationAngle = Math.sin(p * Math.PI) * this.blueprint.swingSpec.maxAngleRad;
          if (helper) {
            helper.effectorTarget = { ...door.spec.pos };
            this.faceRobotToward(helper, door.spec.pos, dt);
          }
        }
      }

      primary.laserBeamTarget = this.blueprint.scanTarget?.center ?? { x: 0, y: 1.0, z: 0 };
      this.faceRobotToward(primary, primary.laserBeamTarget, dt);
    }
  }

  private completeOrder(o: InternalOrder, primary: InternalRobot, helper: InternalRobot | undefined): void {
    o.status = 'DONE';
    o.progress = 1;
    this.zoneLocks.delete(o.spec.zoneId);

    primary.activeOrderId = null;
    primary.zoneLock = null;
    primary.carryingPartIds = [];
    if (helper) {
      helper.activeOrderId = null;
      helper.zoneLock = null;
      helper.carryingPartIds = [];
    }

    // Ensure all parts in this order are cleanly snapped into INSTALLED state
    for (const pid of o.spec.partIds) {
      const part = this.parts.get(pid);
      if (part) {
        part.pos = { ...part.spec.pos };
        part.state = 'INSTALLED';
        part.installProgress = 1;
        part.carriedByRobotId = null;
      }
    }

    // Strip temporary formwork if triggered by this order
    for (const part of this.parts.values()) {
      if (part.spec.stripOnOrderId === o.spec.id) {
        part.state = 'STRIPPED';
      }
    }
    if (this.blueprint.concreteBay) {
      if (o.spec.id === this.blueprint.concreteBay.screedOrderId) {
        this.concrete.flatnessMm = 2.1;
        this.concrete.cureProgress = 1;
        this.setQa('qa-ba-slab', { status: 'PASS', measuredValue: '±2.1 mm PASS' });
      }
      if (o.spec.id === this.blueprint.concreteBay.stripOrderId) {
        this.concrete.formsStripped = true;
        this.concrete.bimFloorPrinted = true;
      }
    }

    // Finalize marriage coordinates permanently
    if (this.blueprint.marriageSpec && o.spec.id === this.blueprint.marriageSpec.orderId) {
      const ms = this.blueprint.marriageSpec;
      const dx = ms.targetCenter.x - ms.originCenter.x;
      const dy = ms.targetCenter.y - ms.originCenter.y;
      const dz = ms.targetCenter.z - ms.originCenter.z;
      for (const part of this.parts.values()) {
        if (part.spec.prefabGroupId === ms.groupId) {
          part.pos = {
            x: part.spec.pos.x + dx,
            y: part.spec.pos.y + dy,
            z: part.spec.pos.z + dz,
          };
          part.state = 'INSTALLED';
        }
      }
      this.marriageProgress = 1;
      this.setQa('qa-ww-dock', { status: 'PASS', measuredValue: '±1.2 mm LOCK' });
    }

    // Certify QA gates tied to completed milestones
    this.certifyQaForOrder(o.spec.id);
    this.log('PASS', primary.callsign, `Completed ${o.spec.id}: ${o.spec.label} (${o.spec.toleranceSpec}).`);
  }

  private certifyQaForOrder(orderId: string): void {
    switch (orderId) {
      case 'FP-08':
        this.setQa('qa-fp-square', { status: 'PASS', measuredValue: 'Δ 0.28 mm' });
        this.setQa('qa-fp-hinge', { status: 'PASS', measuredValue: '75° Smooth' });
        break;
      case 'BA-13':
        this.setQa('qa-ba-dwv', { status: 'PASS', measuredValue: '2.10% Clear' });
        this.setQa('qa-ba-gfci', { status: 'PASS', measuredValue: '120V GFCI OK' });
        this.setQa('qa-ba-door', { status: 'PASS', measuredValue: '82° Zero Bind' });
        break;
      case 'WW-04':
        this.setQa('qa-ww-bench', { status: 'PASS', measuredValue: '80 psi / 0 Ω' });
        break;
      case 'WW-08':
        this.setQa('qa-ww-live', { status: 'PASS', measuredValue: '240V Live OK' });
        break;
      case 'PW-01':
        this.setQa('qa-pw-scan', { status: 'PASS', measuredValue: '±1.1 mm Fit' });
        break;
      case 'PW-05':
        this.setQa('qa-pw-pull', { status: 'PASS', measuredValue: '34% Fill OK' });
        break;
      case 'PW-06':
        this.setQa('qa-pw-live', { status: 'PASS', measuredValue: '240V / 0.04 Ω' });
        break;
      case 'SW-03':
        this.setQa('qa-sw-pit', { status: 'PASS', measuredValue: '-1.15m / 96%' });
        break;
      case 'SW-06':
        this.setQa('qa-sw-grade', { status: 'PASS', measuredValue: '2.09% PASS' });
        this.setQa('qa-sw-flow', { status: 'PASS', measuredValue: 'Flow + Pump OK' });
        break;
    }
  }

  private ensureFluidParticles(): void {
    if (this.fluids.length > 0 || !this.blueprint.hydraulicPaths) return;
    this.blueprint.hydraulicPaths.forEach((_hp, pathIdx) => {
      for (let i = 0; i < 16; i++) {
        this.fluids.push({
          pathIdx,
          u: i / 16,
          speed: 0.24,
          pooled: false,
        });
      }
    });
  }

  private stepHydraulicParticles(dt: number): void {
    if (this.fluids.length === 0 || !this.blueprint.hydraulicPaths) return;
    const isGradeFaultActive = this.orders.some(
      (o) => o.status === 'FAULT_REWORK' && this.faultMode === 'GRADE_FAULT',
    );
    for (const fp of this.fluids) {
      if (isGradeFaultActive && fp.u > 0.38 && fp.u < 0.62) {
        // Visibly pool and stall at mid-trench zero-slope belly!
        fp.u += dt * 0.015;
        fp.pooled = true;
      } else {
        fp.u = (fp.u + dt * fp.speed) % 1;
        fp.pooled = false;
      }
    }
  }

  public getSnapshot(): SiteSnapshot {
    const ordersSnap: WorkOrderSnapshot[] = this.orders.map((o) => ({
      id: o.spec.id,
      phase: o.spec.phase,
      label: o.spec.label,
      trade: o.spec.trade,
      detail: o.spec.detail,
      primaryRole: o.spec.primaryRole,
      helperRole: o.spec.helperRole,
      eoatTool: o.spec.eoatTool,
      zoneId: o.spec.zoneId,
      status: o.status,
      progress: o.progress,
      toleranceSpec: o.spec.toleranceSpec,
      requires: o.spec.requires,
    }));

    const partsSnap: PartSnapshot[] = [];
    let installedMassKg = 0;
    let totalMassKg = 0;
    for (const p of this.parts.values()) {
      if (!p.spec.preExisting && !p.spec.stripOnOrderId) {
        totalMassKg += p.spec.massKg;
        if (
          p.state === 'INSTALLED' ||
          (p.spec.prefabGroupId && p.state === 'CARRIED' && this.marriageProgress > 0)
        ) {
          installedMassKg += p.spec.massKg;
        }
      }
      partsSnap.push({
        id: p.spec.id,
        label: p.spec.label,
        category: p.spec.category,
        kind: p.spec.kind,
        material: p.spec.material,
        state: p.state,
        installProgress: p.installProgress,
        pos: { ...p.pos },
        rot: { ...p.rot },
        size: { ...p.spec.size },
        path: p.spec.path,
        radius: p.spec.radius,
        massKg: p.spec.massKg,
        carriedByRobotId: p.carriedByRobotId,
        energized: p.energized,
        articulationAngle: p.articulationAngle,
        faultFlagged: p.faultFlagged,
      });
    }

    const robotsSnap: RobotSnapshot[] = this.robots.map((r) => ({
      id: r.id,
      role: r.role,
      callsign: r.callsign,
      pos: { ...r.pos },
      yaw: r.yaw,
      state: r.state,
      activeEoat: r.activeEoat,
      activeOrderId: r.activeOrderId,
      activeOrderLabel: r.activeOrderLabel,
      outriggersDeployed: r.outriggersDeployed,
      effectorTarget: { ...r.effectorTarget },
      secondaryEffectorTarget: r.secondaryEffectorTarget ? { ...r.secondaryEffectorTarget } : undefined,
      carryingPartIds: [...r.carryingPartIds],
      wrenchTimeSec: r.wrenchTimeSec,
      totalTimeSec: r.totalTimeSec,
      zoneLock: r.zoneLock,
      laserBeamTarget: r.laserBeamTarget ? { ...r.laserBeamTarget } : null,
    }));

    const fluidParticles: FluidParticle[] = [];
    if (this.blueprint.hydraulicPaths) {
      for (const fp of this.fluids) {
        const hp = this.blueprint.hydraulicPaths[fp.pathIdx];
        if (!hp) continue;
        // If Wet-Wall moved to field, shift bench hydro preview if marriage completed
        const pt = samplePolyline(hp.points, fp.u);
        fluidParticles.push({
          x: pt.x,
          y: pt.y,
          z: pt.z,
          speed: fp.speed,
          pooled: fp.pooled,
        });
      }
    }

    const ordersDone = this.orders.filter((o) => o.status === 'DONE').length;
    const progressSum = this.orders.reduce((acc, o) => acc + o.progress, 0);
    const completionPct = this.orders.length > 0 ? (progressSum / this.orders.length) * 100 : 100;

    const totalWrench = this.robots.reduce((s, r) => s + r.wrenchTimeSec, 0);
    const totalRobotT = this.robots.reduce((s, r) => s + r.totalTimeSec, 0);
    // Active crew wrench time normalized to working duty cycle
    const wrenchTimePct = totalRobotT > 0.1 ? Math.min(92, (totalWrench / Math.max(0.1, this.timeSec)) * 42) : 0;

    const qaPassed = this.qaGates.filter((q) => q.status === 'PASS').length;
    const missionComplete = ordersDone === this.orders.length && qaPassed === this.qaGates.length;

    return {
      timeSec: this.timeSec,
      scenario: this.blueprint.meta,
      faultMode: this.faultMode,
      parts: partsSnap,
      robots: robotsSnap,
      orders: ordersSnap,
      qaGates: this.qaGates.map((q) => ({ ...q })),
      concrete: { ...this.concrete },
      excavation: { ...this.excavation },
      fluidParticles,
      wirePullProgress: { ...this.wirePullProgress },
      powerEnergized: this.powerEnergized,
      scanProgress: this.scanProgress,
      marriageProgress: this.marriageProgress,
      metrics: {
        completionPct,
        ordersDone,
        ordersTotal: this.orders.length,
        wrenchTimePct,
        activeZoneLocks: this.zoneLocks.size,
        installedMassKg,
        totalMassKg,
        qaPassed,
        qaTotal: this.qaGates.length,
        faultsTriggered: this.faultsTriggered,
        reworkCycles: this.reworkCycles,
        missionComplete,
      },
      eventLog: [...this.eventLog],
    };
  }
}
