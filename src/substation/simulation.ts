import { evaluateSubstationSafety } from './collision.ts';
import { computeJointMicroOhms, SubstationElectricalEngine } from './electricalPhysics.ts';
import {
  computeAtlasSubFK,
  computeDexArmFK,
  computeVoltArmFK,
  computeVoltStickFK,
  DEX_MAST_MAX_Y,
  DEX_MAST_MIN_Y,
  getDexBaseCapsules,
  getVoltBaseCapsules,
  solveAtlasSubIK,
  solveDexArmIK,
  solveVoltArmIK,
  solveVoltStickIK,
  wrapPi,
  type DexBasePose,
} from './kinematics.ts';
import { buildSubstationYardObstacles, planSubstationPath, type YardRectObstacle } from './pathPlanner.ts';
import { ensureSubstationRapierReady, SubstationPhysicsWorld } from './physics.ts';
import {
  ATLAS_RETREAT_POS,
  COMPONENT_MAP,
  DETC_TAP_LABELS,
  DEX_RETREAT_POS,
  EAST_F1_BREAKER_POS,
  EAST_F2_BREAKER_POS,
  EAST_MAIN_BREAKER_POS,
  evaluateAcsrCatenaryPoint,
  GANTRY_CROSSARM_Y,
  GANTRY_X,
  GOAB_HANDLE_POS,
  GROUND_ROD_POSITIONS,
  HV_PHASE_Z,
  KITTING_D,
  KITTING_SKID_CENTER,
  KITTING_W,
  PPG_GROUND_STUD_POS,
  PPG_LINE_CLAMP_POSITIONS,
  Q_IDENTITY,
  quatFromAxisAngle,
  SUBSTATION_COMPONENTS,
  SUBSTATION_JOINTS,
  TANK_GROUND_PADS,
  TX_HV_BUSHING_X,
  TX_HV_BUSHING_Z,
  TX_HV_CAP_Y,
  TX_LV_BUSHING_Z,
  TX_LV_THROAT_Y,
  TX_ROOF_Y,
  TX_TURRET_TOP_Y,
  WEST_GEN_BREAKER_POS,
  WEST_GEN_EMCP_POS,
} from './substationSpec.ts';
import type {
  AtlasSubSnapshot,
  CameraFocusId,
  CoarseSubToolId,
  CollisionAndBoundaryReport,
  DexArmSnapshot,
  DexMechSnapshot,
  ElectricalTelemetry,
  FineSubToolId,
  JointThermalState,
  NetaGateRecord,
  PhaseId,
  Quat,
  StationId,
  SubstationMetrics,
  SubstationSimMode,
  SubstationSnapshot,
  SwitchgearAndLotoState,
  Vec3,
  VoltHotStickToolId,
  VoltLotoToolId,
  VoltTechSnapshot,
} from './types.ts';

export const SUBSTATION_FIXED_DT = 1 / 60;

/** Closed-loop, goal-gated robotic task: returns true ONLY when physical goal/contact sensors confirm completion. */
interface RoboticTask {
  phase: PhaseId;
  station: StationId;
  focus: CameraFocusId;
  plainTitle: string;
  plainSub: string;
  eeDetail: string;
  onEnter?: (sim: SubstationAssemblySimulation) => void;
  /** Runs at 60 Hz; returns true when physical goal/contact condition is achieved! */
  step: (sim: SubstationAssemblySimulation, dt: number, elapsed: number) => boolean;
  onExit?: (sim: SubstationAssemblySimulation) => void;
}

const ATLAS_CRANE_PAD: Vec3 = { x: -4.15, y: 0, z: -2.65 };
const ATLAS_CRANE_YAW = 0.52;
const DETC_WHEEL_POS: Vec3 = { x: -1.14, y: 1.88, z: 0.45 };

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

function moveTowardVec3(cur: Vec3, dst: Vec3, maxStep: number): Vec3 {
  const dx = dst.x - cur.x;
  const dy = dst.y - cur.y;
  const dz = dst.z - cur.z;
  const d = Math.hypot(dx, dy, dz);
  if (d <= maxStep || d < 1e-6) return { ...dst };
  const s = maxStep / d;
  return { x: cur.x + dx * s, y: cur.y + dy * s, z: cur.z + dz * s };
}

function moveTowardScalar(cur: number, dst: number, maxStep: number): number {
  const d = dst - cur;
  if (Math.abs(d) <= maxStep) return dst;
  return cur + Math.sign(d) * maxStep;
}

function moveTowardAngle(cur: number, dst: number, maxStep: number): number {
  const diff = wrapPi(dst - cur);
  if (Math.abs(diff) <= maxStep) return dst;
  return wrapPi(cur + Math.sign(diff) * maxStep);
}

function slerpQuat(a: Quat, b: Quat, t: number): Quat {
  const u = clamp(t, 0, 1);
  let bx = b.x;
  let by = b.y;
  let bz = b.z;
  let bw = b.w;
  if (a.x * bx + a.y * by + a.z * bz + a.w * bw < 0) {
    bx = -bx;
    by = -by;
    bz = -bz;
    bw = -bw;
  }
  const rx = a.x + (bx - a.x) * u;
  const ry = a.y + (by - a.y) * u;
  const rz = a.z + (bz - a.z) * u;
  const rw = a.w + (bw - a.w) * u;
  const len = Math.hypot(rx, ry, rz, rw) || 1;
  return { x: rx / len, y: ry / len, z: rz / len, w: rw / len };
}

function quatAngleRad(a: Quat, b: Quat): number {
  const dot = Math.min(1, Math.abs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w));
  return 2 * Math.acos(dot);
}

function stepQuatToward(cur: Quat, dst: Quat, maxAngleRad: number): Quat {
  const ang = quatAngleRad(cur, dst);
  if (ang <= maxAngleRad || ang < 1e-4) return { ...dst };
  return slerpQuat(cur, dst, maxAngleRad / ang);
}

interface PathTrackerState {
  path: Vec3[];
  wpIdx: number;
  goalKey: string;
  obsVersion: number;
}

function advanceAlongPath(
  cur: Vec3,
  dst: Vec3,
  maxStep: number,
  margin: number,
  tracker: PathTrackerState,
  obstacles: YardRectObstacle[],
  obsVersion: number,
  onReroute?: () => void,
): { nextPos: Vec3; plannedPath: Vec3[] } {
  const rem = Math.hypot(dst.x - cur.x, dst.z - cur.z);
  if (rem <= maxStep || rem < 1e-4) {
    tracker.path = [{ x: dst.x, y: 0, z: dst.z }];
    tracker.wpIdx = 0;
    return { nextPos: { x: dst.x, y: cur.y, z: dst.z }, plannedPath: [] };
  }

  const key = `${dst.x.toFixed(2)},${dst.z.toFixed(2)},${margin.toFixed(2)}`;
  const obstacleChanged = tracker.obsVersion !== obsVersion;
  if (tracker.goalKey !== key || obstacleChanged || tracker.path.length === 0) {
    const res = planSubstationPath(cur, dst, margin, obstacles);
    if (obstacleChanged && res.usedAStar) {
      onReroute?.();
    }
    tracker.path = res.path;
    tracker.wpIdx = res.path.length > 1 ? 1 : 0;
    tracker.goalKey = key;
    tracker.obsVersion = obsVersion;
  }

  // Advance waypoint index when reached
  while (tracker.wpIdx < tracker.path.length - 1) {
    const wp = tracker.path[tracker.wpIdx];
    if (Math.hypot(wp.x - cur.x, wp.z - cur.z) < 0.09) {
      tracker.wpIdx++;
    } else {
      break;
    }
  }

  const targetWp = tracker.path[Math.min(tracker.wpIdx, tracker.path.length - 1)] ?? dst;
  const nextPos = moveTowardVec3(cur, { x: targetWp.x, y: cur.y, z: targetWp.z }, maxStep);
  const remainingPath: Vec3[] = [{ x: nextPos.x, y: 0.04, z: nextPos.z }];
  for (let i = tracker.wpIdx; i < tracker.path.length; i++) {
    remainingPath.push({ x: tracker.path[i].x, y: 0.04, z: tracker.path[i].z });
  }
  return { nextPos, plannedPath: remainingPath };
}

/**
 * Deterministic 60 Hz Closed-Loop Physics + Online-Planning Robotics Simulation for Series IV HV Substation.
 *
 * Principles enforced on every 60 Hz tick:
 * 1. REAL RAPIER3D RIGID-BODY DYNAMICS: Every rigid module runs as a dynamic Rapier3D body with true mass,
 *    -9.81 m/s² gravity, gravity-compensated PD hoist/gripper servos, and real freefall drop behavior.
 * 2. REAL 2-DOF PENDULUM HOIST & ACTIVE ANTI-SWAY: Suspended crane loads swing physically under crane
 *    acceleration and lateral wind gusts; ATLAS actively counter-slews to damp sway before lowering.
 * 3. ONLINE A* PATH PLANNING & DYNAMIC OBSTACLES: All mobile robots plan collision-free detours around
 *    static gear, growing transformer modules, parked peers, and live user-dropped Rapier3D barricades.
 * 4. LIVE PERCEPTION OF PERTURBED LAYDOWN: Pick poses are read live from Rapier3D dynamic bodies at
 *    runtime — never hardcoded — adapting automatically to randomized laydown shifts and rotations.
 * 5. GOAL-GATED CONTACT & OSHA SAFETY: Zero teleports, zero IK fallbacks, <25 mm verified tool contact,
 *    and OSHA-safe breaker lockout before dispatching DEX-MECH on interactive thermal hotspot repairs.
 */
export class SubstationAssemblySimulation {
  public readonly mode: SubstationSimMode;
  private physics: SubstationPhysicsWorld;
  private electrical: SubstationElectricalEngine;

  private simTimeSec = 0;
  private accumulator = 0;

  private tasks: RoboticTask[] = [];
  private taskIdx = 0;
  private taskElapsed = 0;
  private taskEntered = false;

  // Online A* path-planner state & dynamic obstacle revision counter
  private obstacleVersion = 0;
  private onlineReroutes = 0;
  private atlasPathTracker: PathTrackerState = { path: [], wpIdx: 0, goalKey: '', obsVersion: -1 };
  private dexPathTracker: PathTrackerState = { path: [], wpIdx: 0, goalKey: '', obsVersion: -1 };
  private voltPathTracker: PathTrackerState = { path: [], wpIdx: 0, goalKey: '', obsVersion: -1 };

  // =========================================================================
  // ATLAS-SUB 6-DOF Mobile Crane State (Continuous FK-Tracked TCP + Real Pendulum)
  // =========================================================================
  private atlasBasePos: Vec3 = { ...ATLAS_RETREAT_POS };
  private atlasBaseYaw = Math.PI;
  private atlasTargetBasePos: Vec3 = { ...ATLAS_RETREAT_POS };
  private atlasTargetBaseYaw = Math.PI;
  private atlasTool: CoarseSubToolId = 'RADIATOR_SPREADER';
  private atlasCurTcp: Vec3 = { x: ATLAS_RETREAT_POS.x, y: 3.15, z: ATLAS_RETREAT_POS.z - 1.15 };
  private atlasCmdTcp: Vec3 = { x: ATLAS_RETREAT_POS.x, y: 3.15, z: ATLAS_RETREAT_POS.z - 1.15 };
  private atlasTcpSpeed = 3.6;
  private atlasTargetYaw = 0;
  private atlasTargetTilt = 0;
  private atlasHoldingId: string | null = null;
  private atlasReleasingId: string | null = null;
  private atlasGraspDropY = 0.0;
  private atlasTargetGraspDropY = 0.0;
  private atlasCarriedQuat: Quat = { ...Q_IDENTITY };
  private atlasTargetCarriedQuat: Quat = { ...Q_IDENTITY };
  private atlasHoistTiltDeg = 0;
  private atlasPeakTiltDeg = 0;
  private atlasAntiSwayActive = false;
  private atlasAntiSwayOffset: Vec3 = { x: 0, y: 0, z: 0 };
  private atlasHoistLoadForceN = 0;
  private atlasAction = 'Standby outside Arc-Flash Boundary';
  private atlasState!: AtlasSubSnapshot;

  // Live Wind Gust & Perturbation Telemetry
  private windGustCount = 0;
  private windGustTimer = 0;
  private windGustPos: Vec3 = { x: 0, y: 2.5, z: 0 };
  private windGustDir: Vec3 = { x: 1, y: 0, z: 0 };
  private pendingWindGust = false;
  private laydownPerturbed = false;
  private perturbSeed = 1337;
  private liveContactForceN = 0;
  private physicalRepairDispatches = 0;
  private repairDispatchActive = false;

  // =========================================================================
  // DEX-MECH Mobile-Mast Dual 7-DOF SRS State (Continuous FK TCP + Bimanual Grasp)
  // =========================================================================
  private dexBase: DexBasePose = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
  private dexTargetBase: DexBasePose = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
  private dexToolL: FineSubToolId = 'PARALLEL_GRIPPER';
  private dexToolR: FineSubToolId = 'M16_TORQUE_WRENCH';
  private dexCurTcpL: Vec3 | null = null;
  private dexCmdTcpL: Vec3 | null = null;
  private dexCmdAxisL: Vec3 = { x: 0, y: 0, z: 1 };
  private dexCurTcpR: Vec3 | null = null;
  private dexCmdTcpR: Vec3 | null = null;
  private dexCmdAxisR: Vec3 = { x: 0, y: 0, z: 1 };
  private dexHoldL: string | null = null;
  private dexHoldLQuat: Quat = { ...Q_IDENTITY };
  private dexHoldLOffset: Vec3 = { x: 0, y: 0, z: 0 };
  private dexHoldR: string | null = null;
  private dexStatusL: DexArmSnapshot['driverStatus'] = 'OFF';
  private dexStatusR: DexArmSnapshot['driverStatus'] = 'OFF';
  private dexActionL = 'Standby outside Arc-Flash Boundary';
  private dexActionR = 'Standby outside Arc-Flash Boundary';
  private dexActiveCompId: string | null = null;
  private cadweldFlashActive = false;
  private cadweldFlashPos: Vec3 = { x: 0, y: 0.15, z: 0 };
  private dexState!: DexMechSnapshot;

  // =========================================================================
  // VOLT-TECH Insulated HV Switching & NETA Rover State
  // =========================================================================
  private voltBasePos: Vec3 = { x: -6.8, y: 0, z: 2.6 };
  private voltBaseYaw = -Math.PI / 2;
  private voltTargetBasePos: Vec3 = { x: -6.8, y: 0, z: 2.6 };
  private voltTargetBaseYaw = -Math.PI / 2;
  private voltStickTool: VoltHotStickToolId = 'STOWED';
  private voltCurStickTip: Vec3 | null = null;
  private voltCmdStickTip: Vec3 | null = null;
  private voltArmTool: VoltLotoToolId = 'LOTO_HAND';
  private voltCurArmTip: Vec3 | null = null;
  private voltCmdArmTip: Vec3 | null = null;
  private voltFlirMastH = 1.35;
  private voltFlirTarget: Vec3 = { x: 0, y: 1.8, z: 0 };
  private voltFlirScanning = false;
  private voltLdlState: VoltTechSnapshot['liveDeadLiveState'] = 'IDLE';
  private voltCarryWestLock = true;
  private voltCarryEastLock = true;
  private voltCarryPpg = true;
  private voltNetaLeads = false;
  private voltAction = 'Dispatching to West 13.8 kV Generator for LOTO';
  private voltState!: VoltTechSnapshot;

  // =========================================================================
  // Switchgear, LOTO, Joints, NETA & Real-Time Robotics Contact Audit State
  // =========================================================================
  public switchgear: SwitchgearAndLotoState;
  public joints: Record<string, JointThermalState> = {};
  public netaGates: NetaGateRecord[] = [];
  private latestElec!: ElectricalTelemetry;
  private latestCollision!: CollisionAndBoundaryReport;
  private totalCollisionViolations = 0;
  private totalElecViolations = 0;
  private faultsRecovered = 0;
  private ikFallbacks = 0;
  private maxGraspErrorMm = 0;
  private maxContactErrorMm = 0;
  private teleportViolations = 0;
  private prevRigidCompPos = new Map<string, Vec3>();
  private prevDynamicObsPos = new Map<string, { x: number; z: number }>();

  private liveSwitchingWindow = false;
  private swappedPhaseWiring = false;
  private missionComplete = false;
  private missionHaltedReason: string | null = null;
  private currentPhase: PhaseId = 'PHASE_1_LOTO_PPG';
  private currentStation: StationId = 'WEST_GEN';
  private currentFocus: CameraFocusId = 'FOCUS_WEST_GEN';
  private plainTitle = 'Initializing 3-Robot Substation Crew';
  private plainSub = 'VOLT-TECH moving to isolate West 13.8 kV Prime Generator';
  private eeDetail = 'OSHA 1910.269 / NFPA 70E Pre-Work Isolation';
  private eventLog: { timeSec: number; tag: string; text: string; severity: 'info' | 'ok' | 'warn' | 'fault' }[] = [];

  private constructor(mode: SubstationSimMode) {
    this.mode = mode;
    this.physics = new SubstationPhysicsWorld();
    this.electrical = new SubstationElectricalEngine();
    this.swappedPhaseWiring = mode === 'SWAPPED_PHASE_ROTATION';

    const startLive = mode === 'LOTO_VIOLATION_ARC';
    this.switchgear = {
      genEngineRunning: startLive,
      genRpm: startLive ? 1800 : 0,
      genFrequencyHz: startLive ? 60.0 : 0,
      westBreakerClosed: startLive,
      westBreakerRackedIn: true,
      westLotoLocked: false,
      goabBladeClosedFrac: startLive ? 1 : 0,
      ppgGroundClampAttached: false,
      ppgPhaseClampsAttached: [false, false, false],
      ppgOrderViolations: 0,
      arrestersConnected: false,
      x0NeutralBonded: false,
      radiatorValvesOpenFrac: 0,
      vacuumPressureTorr: 760,
      vacuumHoldPassed: false,
      oilFillFrac: 0,
      airBleedDone: false,
      detcTapIndex: mode === 'FULL_RECOVERY' ? 3 : 2,
      eastMainLotoLocked: false,
      eastMainBreakerClosed: false,
      feederF1LightsClosed: false,
      feederF2PumpClosed: false,
      eswcVerified: false,
    };

    for (const j of SUBSTATION_JOINTS) {
      this.joints[j.id] = {
        id: j.id,
        label: j.label,
        worldPos: { ...j.worldPos },
        seated: false,
        torqueNm: 0,
        targetTorqueNm: j.targetTorqueNm,
        contactMicroOhm: 9500,
        tempC: 24.0,
        hotspotFault: false,
      };
    }

    this.netaGates = [
      { gate: 1, code: 'NETA 7.13', name: 'Visual & Ground Grid R_g', status: 'PENDING', measuredText: '—', criterionText: '≤ 5.0 Ω' },
      { gate: 2, code: 'NETA 7.2.2', name: '2.5 kV Megger IR & PI', status: 'PENDING', measuredText: '—', criterionText: '≥ 1,000 MΩ · PI ≥ 2.0' },
      { gate: 3, code: 'NETA 7.2.2', name: '10 A DLRO Winding & Bus', status: 'PENDING', measuredText: '—', criterionText: '≤ 50 µΩ bus · ≤ 2% Δ' },
      { gate: 4, code: 'NETA 7.2.2', name: '3-Phase TTR (5 Taps)', status: 'PENDING', measuredText: '—', criterionText: '±0.5% of 49.80' },
      { gate: 5, code: 'ASTM D877', name: 'Oil Dielectric & PF', status: 'PENDING', measuredText: '—', criterionText: '≥ 30 kV · PF ≤ 0.5%' },
      { gate: 6, code: 'IEEE C37.91', name: '87T & Buchholz Trip', status: 'PENDING', measuredText: '—', criterionText: '< 65 ms trip' },
    ];

    for (const c of SUBSTATION_COMPONENTS) {
      this.prevRigidCompPos.set(c.id, { ...c.stagedPose.pos });
    }

    this.buildGuidedMissionPlan();
    this.updateRobotKinematics(SUBSTATION_FIXED_DT);
    this.refreshElectricalAndSafety(SUBSTATION_FIXED_DT);
    this.logEvent('INIT', `Closed-loop 3-robot substation crew initialized (${mode} mode).`, 'info');
  }

  public static async create(mode: SubstationSimMode = 'FULL_RECOVERY'): Promise<SubstationAssemblySimulation> {
    await ensureSubstationRapierReady();
    return new SubstationAssemblySimulation(mode);
  }

  public logEvent(tag: string, text: string, severity: 'info' | 'ok' | 'warn' | 'fault'): void {
    this.eventLog.unshift({ timeSec: Number(this.simTimeSec.toFixed(1)), tag, text, severity });
    if (this.eventLog.length > 48) this.eventLog.pop();
  }

  // =========================================================================
  // Closed-Loop Motion & Contact Helper Predicates (Sensor-Gated!)
  // =========================================================================
  private isAtlasBaseAt(pos: Vec3, yaw: number): boolean {
    return (
      Math.hypot(this.atlasBasePos.x - pos.x, this.atlasBasePos.z - pos.z) < 0.035 &&
      Math.abs(wrapPi(this.atlasBaseYaw - yaw)) < 0.06
    );
  }

  private isDexBaseAt(base: DexBasePose): boolean {
    return (
      Math.hypot(this.dexBase.pos.x - base.pos.x, this.dexBase.pos.z - base.pos.z) < 0.035 &&
      Math.abs(wrapPi(this.dexBase.yaw - base.yaw)) < 0.06 &&
      Math.abs(this.dexBase.mastHeightM - base.mastHeightM) < 0.025
    );
  }

  private isVoltBaseAt(pos: Vec3, yaw: number): boolean {
    return (
      Math.hypot(this.voltBasePos.x - pos.x, this.voltBasePos.z - pos.z) < 0.035 &&
      Math.abs(wrapPi(this.voltBaseYaw - yaw)) < 0.06
    );
  }

  private commandAtlasTcp(target: Vec3, speed = 3.8): boolean {
    this.atlasCmdTcp = { ...target };
    this.atlasTcpSpeed = speed;
    return dist3(this.atlasState.tcpPose.pos, target) < 0.025;
  }

  private commandDexArm(arm: 'LEFT' | 'RIGHT', target: Vec3, axis: Vec3): boolean {
    if (arm === 'LEFT') {
      this.dexCmdTcpL = { ...target };
      this.dexCmdAxisL = { ...axis };
      return dist3(this.dexState.arms.LEFT.tcpPose.pos, target) < 0.02;
    }
    this.dexCmdTcpR = { ...target };
    this.dexCmdAxisR = { ...axis };
    return dist3(this.dexState.arms.RIGHT.tcpPose.pos, target) < 0.02;
  }

  private releaseDexArm(arm: 'LEFT' | 'RIGHT'): void {
    if (arm === 'LEFT') {
      this.dexCmdTcpL = null;
      this.dexCurTcpL = null;
      this.dexStatusL = 'OFF';
    } else {
      this.dexCmdTcpR = null;
      this.dexCurTcpR = null;
      this.dexStatusR = 'OFF';
    }
  }

  private commandVoltArm(target: Vec3): boolean {
    this.voltCmdArmTip = { ...target };
    return dist3(this.voltState.armTipPos, target) < 0.025;
  }

  private releaseVoltArm(): void {
    this.voltCmdArmTip = null;
    this.voltCurArmTip = null;
  }

  private commandVoltStick(target: Vec3): boolean {
    this.voltCmdStickTip = { ...target };
    return dist3(this.voltState.stickTipPos, target) < 0.025;
  }

  private releaseVoltStick(): void {
    this.voltCmdStickTip = null;
    this.voltCurStickTip = null;
  }

  /** Record actual verified FK contact distance at the exact instant an operation executes! */
  private recordVerifiedContact(actualTcp: Vec3, targetPos: Vec3): void {
    const errMm = dist3(actualTcp, targetPos) * 1000;
    if (errMm > this.maxContactErrorMm) {
      this.maxContactErrorMm = Number(errMm.toFixed(2));
    }
  }

  /** Compute a clean compact chest-carry target in front of DEX-MECH's LEFT shoulder while driving! */
  private getDexLeftCarryTcp(): Vec3 {
    const fwdX = Math.sin(this.dexBase.yaw);
    const fwdZ = Math.cos(this.dexBase.yaw);
    const leftX = Math.cos(this.dexBase.yaw);
    const leftZ = -Math.sin(this.dexBase.yaw);
    return {
      x: this.dexBase.pos.x + fwdX * 0.68 + leftX * 0.28,
      y: this.dexBase.pos.y + this.dexBase.mastHeightM - 0.12,
      z: this.dexBase.pos.z + fwdZ * 0.68 + leftZ * 0.28,
    };
  }

  /** Strict ASTM F855 PPG ordering helpers */
  private attachPpgGround(): void {
    this.switchgear.ppgGroundClampAttached = true;
    this.logEvent('PPG', 'ASTM F855 master ground clamp secured to substation ground stud FIRST.', 'ok');
  }

  private attachPpgPhase(idx: 0 | 1 | 2): void {
    if (!this.switchgear.ppgGroundClampAttached) {
      this.switchgear.ppgOrderViolations++;
      this.haltMission('PPG_ORDER_VIOLATION: Attempted line clamp before ground clamp!');
      return;
    }
    this.switchgear.ppgPhaseClampsAttached[idx] = true;
  }

  private removePpgPhase(idx: 0 | 1 | 2): void {
    this.switchgear.ppgPhaseClampsAttached[idx] = false;
  }

  private removePpgGround(): void {
    if (
      this.switchgear.ppgPhaseClampsAttached[0] ||
      this.switchgear.ppgPhaseClampsAttached[1] ||
      this.switchgear.ppgPhaseClampsAttached[2]
    ) {
      this.switchgear.ppgOrderViolations++;
      this.haltMission('PPG_ORDER_VIOLATION: Attempted ground removal while phase clamps still attached!');
      return;
    }
    this.switchgear.ppgGroundClampAttached = false;
    this.logEvent('PPG', 'ASTM F855 PPG cluster removed cleanly (Line-End First → Ground-End Last).', 'ok');
  }

  public haltMission(reason: string): void {
    if (this.missionHaltedReason) return;
    this.missionHaltedReason = reason;
    this.currentPhase = 'MISSION_HALTED';
    this.plainTitle = 'Safety / Commissioning Interlock Halt';
    this.plainSub = reason;
    this.eeDetail = reason;
    this.logEvent('HALT', reason, 'fault');
  }

  /** Live interactive EE fault injection: loosen Phase-B Belleville busbar bolt to create a live FLIR hotspot! */
  public injectLooseBusBoltHotspot(): void {
    const j = this.joints['belleville_lv_b'];
    if (!j) return;
    j.seated = true;
    j.torqueNm = 11.5;
    j.contactMicroOhm = computeJointMicroOhms(11.5, j.targetTorqueNm, true);
    j.hotspotFault = true;
    this.physics.setFaultHighlighted('lv_shunt_b', true);
    this.plainTitle = 'FLIR Thermal Alert: Loose Phase-B Copper Busbar Bolt!';
    this.plainSub =
      'Under-torqued Belleville washer (11.5 N·m) spiked joint resistance to ~2,200 µΩ — click Dispatch Repair Crew to lock out & re-torque physically.';
    this.eeDetail = 'NEC 110.14(D) / NETA 9.1 THERMAL FAULT: Phase-B I²R Joule heating > 135 °C!';
    this.logEvent('FAULT', 'Injected loose Phase-B Belleville bus bolt (11.5 N·m → ~2,200 µΩ) — watch FLIR thermal rise!', 'warn');
  }

  /**
   * Real physical OSHA-compliant repair crew dispatch (NOT a software toggle!):
   * 1. VOLT-TECH drives via online A* and trips East Main + West 15 kV VCB open (dead-bus clearance!).
   * 2. DEX-MECH drives out via online A* (detouring around any dropped barricades!), physically reaches its
   *    Belleville torque wrench onto Phase-B busbar bolt, spins to 54 N·m, and retreats outside 3.5 m AFB.
   * 3. VOLT-TECH physically re-closes West 15 kV VCB & East Main Breaker to restore 640 kW online!
   */
  public repairHotspotBolt(): void {
    const j = this.joints['belleville_lv_b'];
    if (!j || this.missionHaltedReason) return;
    if (this.repairDispatchActive) return;

    // If substation is not yet energized/completed, let DEX physically re-torque inline or queue after current task
    this.repairDispatchActive = true;
    this.physicalRepairDispatches++;
    const wasOnline = this.missionComplete || this.switchgear.westBreakerClosed || this.switchgear.eastMainBreakerClosed;

    if (this.missionComplete) {
      this.missionComplete = false;
      this.taskIdx = this.tasks.length;
      this.taskEntered = false;
      this.taskElapsed = 0;
    }

    const repairTasks: RoboticTask[] = [];
    const pushArmTask = (
      basePos: Vec3,
      baseYaw: number,
      targetPos: Vec3,
      plainTitle: string,
      plainSub: string,
      eeDetail: string,
      actionLabel: string,
      station: StationId,
      focus: CameraFocusId,
      onDone: (s: SubstationAssemblySimulation) => void,
    ) => {
      let sub: 'DRIVE' | 'APPROACH' | 'ACT' | 'DONE' = 'DRIVE';
      let dwell = 0;
      repairTasks.push({
        phase: 'PHASE_10_FACILITY_ENERGIZE_FLIR',
        station,
        focus,
        plainTitle,
        plainSub,
        eeDetail,
        onEnter: (s) => {
          sub = 'DRIVE';
          dwell = 0;
          s.voltTargetBasePos = { ...basePos };
          s.voltTargetBaseYaw = baseYaw;
          s.voltArmTool = 'LOTO_HAND';
          s.voltStickTool = 'STOWED';
          s.releaseVoltStick();
          s.voltAction = actionLabel;
        },
        step: (s, dt) => {
          if (sub === 'DRIVE') {
            s.releaseVoltArm();
            if (s.isVoltBaseAt(basePos, baseYaw)) sub = 'APPROACH';
            return false;
          }
          if (sub === 'APPROACH') {
            if (s.commandVoltArm(targetPos)) {
              s.recordVerifiedContact(s.voltState.armTipPos, targetPos);
              sub = 'ACT';
            }
            return false;
          }
          if (sub === 'ACT') {
            s.commandVoltArm(targetPos);
            dwell += dt;
            if (dwell >= 0.55) {
              onDone(s);
              s.releaseVoltArm();
              sub = 'DONE';
              return true;
            }
            return false;
          }
          return true;
        },
      });
    };

    if (wasOnline) {
      pushArmTask(
        { x: 4.52, y: 0, z: 0.62 },
        Math.PI / 2,
        EAST_MAIN_BREAKER_POS,
        'Emergency Dispatch (1/4): VOLT-TECH Shedding East 480 V Load',
        'OSHA 1910.269 requires zero energy before DEX approaches — VOLT-TECH drives to open the 480 V Main Breaker.',
        'OSHA 1910.269 Live Maintenance Dispatch: Trip East 480 V Main Breaker OPEN first',
        'Opening East 480 V Main Breaker for dead-bus bolt repair',
        'EAST_FACILITY',
        'FOCUS_EAST_FACILITY',
        (s) => {
          s.switchgear.eastMainBreakerClosed = false;
          s.logEvent('DISPATCH', 'VOLT-TECH opened East 480 V Main Breaker to shed facility load.', 'info');
        },
      );
      pushArmTask(
        { x: -7.12, y: 0, z: 1.35 },
        -Math.PI / 2,
        WEST_GEN_BREAKER_POS,
        'Emergency Dispatch (2/4): VOLT-TECH Isolating 13.8 kV Primary',
        'VOLT-TECH trips the West 15 kV VCB open so conductive DEX-MECH can safely enter the 3.5 m Arc-Flash ring.',
        'OSHA 1910.269 Dead-Bus Clearance: West 15 kV VCB OPEN → ESWC for mechanical re-torque',
        'Tripping West 15 kV VCB OPEN to clear 3.5 m Arc-Flash Boundary',
        'WEST_GEN',
        'FOCUS_WEST_GEN',
        (s) => {
          s.switchgear.westBreakerClosed = false;
          s.liveSwitchingWindow = false;
          s.logEvent('DISPATCH', 'West 15 kV VCB tripped OPEN — clearing DEX-MECH into center bay.', 'ok');
        },
      );
    }

    // Physical DEX-MECH A* Drive -> <20 mm Contact -> Spin Torque 54 N·m -> Retreat Outside 3.5 m AFB!
    {
      let sub: 'DRIVE' | 'REACH' | 'TORQUE' | 'RETREAT' = 'DRIVE';
      let dwell = 0;
      const dexFixBase: DexBasePose = { pos: { x: 1.98, y: 0, z: -1.24 }, yaw: -0.38, mastHeightM: 1.66 };
      const fixPos: Vec3 = { x: 1.38, y: TX_LV_THROAT_Y + 0.02, z: TX_LV_BUSHING_Z[1] };
      const fixAxis: Vec3 = { x: -0.45, y: -0.18, z: 0.87 };
      repairTasks.push({
        phase: 'PHASE_10_FACILITY_ENERGIZE_FLIR',
        station: 'CENTER_TX',
        focus: 'FOCUS_LV_BUSWAY',
        plainTitle: 'Emergency Dispatch (3/4): DEX-MECH Physically Re-Torquing Phase-B Bus Bolt',
        plainSub: 'DEX drives via online A* to the East LV busway, engages its Belleville driver on Phase B, and torques to 54 N·m.',
        eeDetail: 'NEC 110.14(D) Physical Remediation: Re-torquing Phase-B NEMA 4-Hole Belleville Bolt 11.5 → 54.0 N·m',
        onEnter: (s) => {
          sub = 'DRIVE';
          dwell = 0;
          s.dexToolR = 'BELLEVILLE_DRIVER';
          s.dexTargetBase = { ...dexFixBase };
          s.dexActionR = 'DISPATCH: Driving via A* to Phase-B LV shunt to re-torque 54 N·m';
          s.dexActiveCompId = 'lv_shunt_b';
        },
        step: (s, dt) => {
          if (sub === 'DRIVE') {
            s.releaseDexArm('RIGHT');
            if (s.isDexBaseAt(dexFixBase)) sub = 'REACH';
            return false;
          }
          if (sub === 'REACH') {
            if (s.commandDexArm('RIGHT', fixPos, fixAxis)) {
              s.recordVerifiedContact(s.dexState.arms.RIGHT.tcpPose.pos, fixPos);
              dwell = 0;
              sub = 'TORQUE';
            }
            return false;
          }
          if (sub === 'TORQUE') {
            s.commandDexArm('RIGHT', fixPos, fixAxis);
            s.dexStatusR = 'DRIVING';
            s.liveContactForceN = 410;
            dwell += dt;
            const u = clamp(dwell / 0.85, 0, 1);
            const curTau = 11.5 + (54.0 - 11.5) * u;
            s.joints['belleville_lv_b'].torqueNm = Number(curTau.toFixed(1));
            s.joints['belleville_lv_b'].contactMicroOhm = computeJointMicroOhms(curTau, 54.0, true);
            if (dwell >= 0.85) {
              s.joints['belleville_lv_b'].torqueNm = 54.0;
              s.joints['belleville_lv_b'].contactMicroOhm = computeJointMicroOhms(54.0, 54.0, true);
              s.joints['belleville_lv_b'].hotspotFault = false;
              s.physics.setFaultHighlighted('lv_shunt_b', false);
              s.faultsRecovered++;
              s.releaseDexArm('RIGHT');
              s.dexActiveCompId = null;
              s.dexTargetBase = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
              s.dexActionR = 'Retreating outside 3.5 m Arc-Flash Boundary';
              s.logEvent('RECOVER', 'DEX-MECH physically re-torqued Phase-B Belleville bolt to 54.0 N·m (16 µΩ)!', 'ok');
              sub = 'RETREAT';
            }
            return false;
          }
          return Math.hypot(s.dexBase.pos.x, s.dexBase.pos.z) >= 4.2;
        },
      });
    }

    if (wasOnline) {
      pushArmTask(
        { x: -7.12, y: 0, z: 1.35 },
        -Math.PI / 2,
        WEST_GEN_BREAKER_POS,
        'Emergency Dispatch (4/4): Restoring 13.8 kV Primary & 640 kW Facility Load',
        'With DEX confirmed outside the 3.5 m Arc-Flash ring, VOLT-TECH re-closes the West 15 kV VCB.',
        'Re-Energize Step 1: Close West 15 kV VCB (DEX ≥ 4.2 m clear)',
        'Closing West 15 kV VCB after physical repair',
        'WEST_GEN',
        'FOCUS_WEST_GEN',
        (s) => {
          s.liveSwitchingWindow = true;
          s.switchgear.westBreakerClosed = true;
        },
      );
      pushArmTask(
        { x: 4.52, y: 0, z: 0.62 },
        Math.PI / 2,
        EAST_MAIN_BREAKER_POS,
        'Emergency Dispatch (4/4): Re-Closing East 480 V Main Breaker — FLIR Nominal!',
        'VOLT-TECH re-closes the East 480 V Main Breaker — 640 kW back online with cool 16 µΩ Phase-B joint!',
        'ONLINE RESTORED: 13.80 kV → 480Y/277 V · 640 kW · Phase-B FLIR cooling < 35 °C',
        'Re-closing East 480 V Main Breaker & confirming cool FLIR',
        'EAST_FACILITY',
        'FOCUS_LV_BUSWAY',
        (s) => {
          s.switchgear.eastMainBreakerClosed = true;
          s.repairDispatchActive = false;
          s.missionComplete = true;
          s.currentPhase = 'MISSION_COMPLETE';
          s.currentStation = 'YARD_WIDE';
          s.currentFocus = 'FOCUS_LV_BUSWAY';
          s.plainTitle = 'Substation Online — DEX-MECH Physically Re-Torqued Phase-B (54 N·m)!';
          s.plainSub = 'OSHA lockout → physical A* dispatch → 54 N·m torque → re-energized cleanly at 640 kW (< 35 °C FLIR).';
          s.eeDetail = `ONLINE: 13.80 kV (${s.latestElec.iHvAmps} A) → ${s.latestElec.vLvLLVolts}Y/${s.latestElec.vLvLNVolts} V · ${s.latestElec.activePowerKw} kW · FLIR NOMINAL`;
          s.logEvent('COMPLETE', 'Physical emergency re-torque dispatch complete — 640 kW restored, FLIR cool.', 'ok');
        },
      );
    } else {
      repairTasks[repairTasks.length - 1].onExit = (s) => {
        s.repairDispatchActive = false;
      };
    }

    if (this.taskIdx >= this.tasks.length) {
      this.tasks.push(...repairTasks);
    } else {
      this.tasks.splice(this.taskIdx + 1, 0, ...repairTasks);
    }
    this.logEvent('DISPATCH', 'Dispatched VOLT-TECH + DEX-MECH for physical OSHA-safe Phase-B re-torque!', 'info');
  }

  /**
   * Interactive Perturbation #1: Physically perturb all still-STAGED Rapier3D modules on the laydown deck
   * so ATLAS-SUB & DEX-MECH perceive live shifted/rotated poses and solve brand-new IK grasps!
   */
  public perturbLaydownYard(seed?: number): number {
    this.perturbSeed = seed ?? ((this.perturbSeed * 1664525 + 1013904223) >>> 0);
    const moved = this.physics.perturbStagedComponents(this.perturbSeed);
    // Sync prevRigidCompPos for intentionally perturbed STAGED modules so teleport audit stays truthful
    const states = this.physics.getComponentStates();
    for (const c of SUBSTATION_COMPONENTS) {
      if (states[c.id].status === 'STAGED') {
        this.prevRigidCompPos.set(c.id, { ...states[c.id].pose.pos });
      }
    }
    this.laydownPerturbed = true;
    this.logEvent(
      'PERTURB',
      `Physically randomized ${moved} staged Rapier3D modules on laydown deck (±14 cm, ±14°) — robots will adapt live!`,
      'warn',
    );
    return moved;
  }

  /**
   * Interactive Perturbation #2: Blast a REAL lateral Wind Gust impulse into ATLAS-SUB's suspended pendulum load!
   * Triggers genuine 2-DOF spherical pendulum swing + live active anti-sway boom counter-slewing!
   */
  public triggerWindGust(dirX = 0.88, dirZ = 0.47): boolean {
    const mag = Math.hypot(dirX, dirZ) || 1;
    this.windGustDir = { x: dirX / mag, y: 0, z: dirZ / mag };
    this.windGustCount++;
    if (this.atlasHoldingId) {
      const spec = COMPONENT_MAP[this.atlasHoldingId];
      // Scale impulse to mass * effLen so both 45 kg bushings and 480 kg skids receive a vivid real swing!
      const effL = this.atlasGraspDropY + 0.35;
      const impulseMag = spec.massKg * effL * (spec.fragilePorcelain ? 0.26 : 0.48);
      this.physics.applyHoistWindImpulse(
        this.windGustDir.x * impulseMag,
        this.windGustDir.z * impulseMag,
        spec.massKg,
        effL,
      );
      this.windGustTimer = 1.4;
      this.windGustPos = { ...this.physics.getComponentPose(this.atlasHoldingId).pos };
      this.logEvent(
        'WIND',
        `Lateral wind gust hit hoisted ${spec.id.toUpperCase()} (${spec.massKg} kg) — real pendulum swing & active anti-sway engaged!`,
        'warn',
      );
      return true;
    }
    // Arm pending wind gust so the very next ATLAS hoist receives it right after lift-off!
    this.pendingWindGust = true;
    this.windGustTimer = 1.0;
    this.windGustPos = { ...this.atlasState.tcpPose.pos };
    this.logEvent('WIND', 'Wind gust armed — will strike ATLAS-SUB load mid-hoist to test active anti-sway damping!', 'warn');
    return false;
  }

  /**
   * Interactive Perturbation #3: Drop a REAL 85 kg Rapier3D dynamic construction barricade into the yard
   * at a specific XZ coordinate and force immediate online A* replanning!
   */
  public dropBarricadeAt(posXZ: Vec3, yawRad = 0.28): void {
    const obs = this.physics.spawnDynamicBarricade(posXZ, yawRad);
    this.obstacleVersion++;
    this.logEvent(
      'OBSTACLE',
      `Dropped 85 kg Rapier3D ${obs.label} at (${posXZ.x.toFixed(1)}, ${posXZ.z.toFixed(1)}) — online A* rerouting active!`,
      'warn',
    );
  }

  /**
   * Drop a real 85 kg Rapier3D barricade directly ahead of whichever wheeled robot (DEX or VOLT) is currently driving!
   */
  public dropBarricadeInActivePath(): Vec3 {
    const dexDist = Math.hypot(this.dexBase.pos.x - this.dexTargetBase.pos.x, this.dexBase.pos.z - this.dexTargetBase.pos.z);
    const voltDist = Math.hypot(this.voltBasePos.x - this.voltTargetBasePos.x, this.voltBasePos.z - this.voltTargetBasePos.z);

    let candidate: Vec3 = { x: 3.75, y: 0, z: -1.15 };
    const isClearAisleSpot = (px: number, pz: number): boolean => {
      // Keep off the concrete oil-containment pad & curb lip (|x| <= 3.45, |z| <= 2.85) so barricade lands flat on gravel
      if (Math.abs(px) < 3.45 && Math.abs(pz) < 2.85) return false;
      // Keep clear of North kitting laydown deck & DEX front-shelf pick docking strip
      if (px > -3.45 && px < 3.35 && pz < -2.65) return false;
      // Keep clear of West generator & East switchboard footprints
      if (px < -7.5 || px > 4.65) return false;
      return true;
    };
    const pickAhead = (cur: Vec3, path: Vec3[], goal: Vec3): Vec3 | null => {
      const target = path.length > 1 ? path[1] : goal;
      const dx = target.x - cur.x;
      const dz = target.z - cur.z;
      const d = Math.hypot(dx, dz);
      if (d < 2.2) return null;
      const step = Math.min(2.1, d * 0.52);
      const px = cur.x + (dx / d) * step;
      const pz = cur.z + (dz / d) * step;
      if (Math.hypot(px - goal.x, pz - goal.z) < 1.55) return null;
      if (!isClearAisleSpot(px, pz)) return null;
      return { x: clamp(px, -7.2, 4.4), y: 0, z: clamp(pz, -2.5, 4.5) };
    };

    if (dexDist >= voltDist && dexDist > 2.2) {
      const p = pickAhead(this.dexBase.pos, this.dexState.plannedPath, this.dexTargetBase.pos);
      if (p) candidate = p;
    } else if (voltDist > 2.2) {
      const p = pickAhead(this.voltBasePos, this.voltState.plannedPath, this.voltTargetBasePos);
      if (p) candidate = p;
    } else {
      // Open flat crushed-gravel service aisles directly on primary DEX/VOLT transit routes!
      const spots: Vec3[] = [
        { x: 3.75, y: 0, z: -1.15 },
        { x: -3.85, y: 0, z: 1.45 },
        { x: 0.45, y: 0, z: 3.45 },
        { x: 3.75, y: 0, z: 1.85 },
      ];
      candidate = spots[this.physics.getDynamicObstacleSnapshots().length % spots.length];
    }

    this.dropBarricadeAt(candidate, 0.25 * (this.physics.getDynamicObstacleSnapshots().length + 1));
    return candidate;
  }

  /**
   * Interactive Perturbation #4 (Real Gravity Proof!):
   * Physically releases whatever dynamic Rapier3D load ATLAS or DEX is currently holding (or drops H2 porcelain)
   * so it plummets under -9.81 m/s² gravity, slams onto the concrete slab/gravel with a real bounce, and halts safely!
   */
  public dropActiveLoadGravityTest(): string {
    const heldId = this.atlasHoldingId ?? this.dexHoldL ?? 'hv_bushing_h2';
    const spec = COMPONENT_MAP[heldId];
    if (this.atlasHoldingId === heldId) {
      this.atlasHoldingId = null;
      this.atlasReleasingId = null;
      this.atlasAntiSwayActive = false;
      this.atlasAction = `EMERGENCY E-STOP: Grasp lost on ${spec.id.toUpperCase()}!`;
    }
    if (this.dexHoldL === heldId) {
      this.dexHoldL = null;
      this.dexActionL = `EMERGENCY E-STOP: Grasp lost on ${spec.id.toUpperCase()}!`;
    }
    // If H2 was still staged/installed, lift slightly above turret so its freefall & tumble is unmistakably visible
    const curPose = this.physics.getComponentPose(heldId);
    if (curPose.pos.y < 1.2) {
      this.physics.setComponentPose(heldId, { pos: { x: curPose.pos.x, y: 2.4, z: curPose.pos.z }, quat: curPose.quat }, 'DROPPED');
    }
    this.physics.releaseToFreefall(heldId, { x: 0.55, y: -0.25, z: 0.45 });
    if (spec.fragilePorcelain) {
      this.atlasHoistTiltDeg = 4.2;
      this.physics.auditPorcelainTilt(heldId, 4.2, true);
      this.haltMission(`PORCELAIN_FRACTURE: ${spec.id.toUpperCase()} exceeded 2.5° cantilever tilt & dropped under -9.81 m/s² gravity!`);
    } else {
      this.haltMission(`GRASP_LOSS_FREEFALL: ${spec.label} released mid-air — Rapier3D -9.81 m/s² gravity drop & safety E-stop!`);
    }
    return heldId;
  }

  /** Legacy alias kept for HUD / external test compatibility */
  public injectPorcelainTiltFracture(): void {
    this.dropActiveLoadGravityTest();
  }

  // =========================================================================
  // REUSABLE CLOSED-LOOP ROBOTIC TASK PRIMITIVES (REAL CONTACT + FK CARRY!)
  // =========================================================================

  /** VOLT-TECH drives to panel, reaches 6-DOF LOTO arm into physical <25 mm contact, holds & actuates! */
  private enqueueVoltArmOp(opts: {
    phase: PhaseId;
    station: StationId;
    focus: CameraFocusId;
    plainTitle: string;
    plainSub: string;
    eeDetail: string;
    basePos: Vec3;
    baseYaw: number;
    armTool: VoltLotoToolId;
    targetPos: Vec3;
    dwellSec: number;
    actionLabel: string;
    onContact?: (sim: SubstationAssemblySimulation, dwellU: number) => void;
    onDone?: (sim: SubstationAssemblySimulation) => void;
  }): void {
    let sub: 'DRIVE' | 'APPROACH' | 'ACT' | 'RETRACT' = 'DRIVE';
    let dwell = 0;
    let verified = false;
    this.tasks.push({
      phase: opts.phase,
      station: opts.station,
      focus: opts.focus,
      plainTitle: opts.plainTitle,
      plainSub: opts.plainSub,
      eeDetail: opts.eeDetail,
      onEnter: (s) => {
        sub = 'DRIVE';
        dwell = 0;
        verified = false;
        s.voltTargetBasePos = { ...opts.basePos };
        s.voltTargetBaseYaw = opts.baseYaw;
        s.voltStickTool = 'STOWED';
        s.releaseVoltStick();
        s.voltArmTool = opts.armTool;
        s.voltAction = opts.actionLabel;
      },
      step: (s, dt) => {
        if (sub === 'DRIVE') {
          s.releaseVoltArm();
          if (s.isVoltBaseAt(opts.basePos, opts.baseYaw)) {
            sub = 'APPROACH';
          }
          return false;
        }
        if (sub === 'APPROACH') {
          if (s.commandVoltArm(opts.targetPos)) {
            s.recordVerifiedContact(s.voltState.armTipPos, opts.targetPos);
            verified = true;
            sub = 'ACT';
          }
          return false;
        }
        if (sub === 'ACT') {
          s.commandVoltArm(opts.targetPos);
          dwell += dt;
          const u = clamp(dwell / Math.max(0.1, opts.dwellSec), 0, 1);
          opts.onContact?.(s, u);
          if (dwell >= opts.dwellSec) {
            if (!verified) s.recordVerifiedContact(s.voltState.armTipPos, opts.targetPos);
            opts.onDone?.(s);
            sub = 'RETRACT';
          }
          return false;
        }
        s.releaseVoltArm();
        return true;
      },
    });
  }

  /** VOLT-TECH drives to safe standoff, telescopes orange ASTM F711 FRP hot-stick into physical <25 mm contact! */
  private enqueueVoltStickOp(opts: {
    phase: PhaseId;
    station: StationId;
    focus: CameraFocusId;
    plainTitle: string;
    plainSub: string;
    eeDetail: string;
    basePos: Vec3;
    baseYaw: number;
    stickTool: VoltHotStickToolId;
    targetPos: Vec3;
    dwellSec: number;
    actionLabel: string;
    ldlState?: VoltTechSnapshot['liveDeadLiveState'];
    onContact?: (sim: SubstationAssemblySimulation, dwellU: number) => void;
    onDone?: (sim: SubstationAssemblySimulation) => void;
    keepStickExtended?: boolean;
  }): void {
    let sub: 'DRIVE' | 'REACH' | 'ACT' | 'DONE' = 'DRIVE';
    let dwell = 0;
    this.tasks.push({
      phase: opts.phase,
      station: opts.station,
      focus: opts.focus,
      plainTitle: opts.plainTitle,
      plainSub: opts.plainSub,
      eeDetail: opts.eeDetail,
      onEnter: (s) => {
        sub = 'DRIVE';
        dwell = 0;
        s.voltTargetBasePos = { ...opts.basePos };
        s.voltTargetBaseYaw = opts.baseYaw;
        s.voltStickTool = opts.stickTool;
        s.voltAction = opts.actionLabel;
        if (opts.ldlState) s.voltLdlState = opts.ldlState;
      },
      step: (s, dt) => {
        if (sub === 'DRIVE') {
          if (!opts.keepStickExtended) s.releaseVoltStick();
          if (s.isVoltBaseAt(opts.basePos, opts.baseYaw)) {
            sub = 'REACH';
          }
          return false;
        }
        if (sub === 'REACH') {
          if (s.commandVoltStick(opts.targetPos)) {
            s.recordVerifiedContact(s.voltState.stickTipPos, opts.targetPos);
            sub = 'ACT';
          }
          return false;
        }
        if (sub === 'ACT') {
          s.commandVoltStick(opts.targetPos);
          dwell += dt;
          const u = clamp(dwell / Math.max(0.08, opts.dwellSec), 0, 1);
          opts.onContact?.(s, u);
          if (dwell >= opts.dwellSec) {
            opts.onDone?.(s);
            if (!opts.keepStickExtended) {
              s.releaseVoltStick();
              s.voltStickTool = 'STOWED';
            }
            sub = 'DONE';
            return true;
          }
          return false;
        }
        return true;
      },
    });
  }

  /**
   * Closed-loop ATLAS-SUB Heavy Pick → Rigid FK Carry → Seat → Optional Cooperative DEX Hold-Until-Bolted → Unclamp!
   * Component NEVER leaves its staged pose until ATLAS's spreader physically contacts the pick point (<25 mm),
   * and rides strictly glued to ATLAS's solved FK tcpPose until DEX physically contacts & torques every bolt!
   */
  private enqueueAtlasPickAndPlace(opts: {
    compId: string;
    phase: PhaseId;
    focus: CameraFocusId;
    plainTitle: string;
    plainSub: string;
    eeDetail: string;
    tool: CoarseSubToolId;
    stagedPickDropY: number;
    installedPickDropY: number;
    transitY: number;
    /** Optional cooperative DEX bolting steps while ATLAS physically holds the part seated! */
    dexBolts?: {
      base: DexBasePose;
      tool: FineSubToolId;
      targetPos: Vec3;
      axis: Vec3;
      jointId?: string;
      torqueNm?: number;
      dwellSec?: number;
      actionLabel: string;
      statusMode?: DexArmSnapshot['driverStatus'];
      onSeated?: (sim: SubstationAssemblySimulation) => void;
    }[];
    /** Optional H2 porcelain sway-recovery event (FULL_RECOVERY Fault #1) */
    h2SwayRecovery?: boolean;
    /** Optional simultaneous DEX LEFT draw-lead pull during HV porcelain vertical lowering */
    drawLeadDexBase?: DexBasePose;
    onSeated?: (sim: SubstationAssemblySimulation) => void;
  }): void {
    const spec = COMPONENT_MAP[opts.compId];
    let sub:
      | 'DRIVE_CRANE'
      | 'ABOVE_PICK'
      | 'DESCEND_PICK'
      | 'LIFT_PICK'
      | 'SLEW_HOVER'
      | 'SWAY_RECOVER'
      | 'DESCEND_SEAT'
      | 'COOP_BOLT_DRIVE'
      | 'COOP_BOLT_REACH'
      | 'COOP_BOLT_TORQUE'
      | 'UNCLAMP_RETRACT' = 'DRIVE_CRANE';
    let boltIdx = 0;
    let dwell = 0;
    let swayRecoveredThisHoist = false;
    let pickAnchor: Vec3 = {
      x: spec.stagedPose.pos.x,
      y: spec.stagedPose.pos.y + opts.stagedPickDropY,
      z: spec.stagedPose.pos.z,
    };
    let abovePick: Vec3 = {
      x: pickAnchor.x,
      y: Math.min(opts.transitY, Math.max(2.25, pickAnchor.y + 0.65)),
      z: pickAnchor.z,
    };
    let pickedQuat: Quat = { ...spec.stagedPose.quat };
    const seatAnchor: Vec3 = {
      x: spec.installedPose.pos.x,
      y: spec.installedPose.pos.y + opts.installedPickDropY,
      z: spec.installedPose.pos.z,
    };
    const aboveSeat: Vec3 = { x: seatAnchor.x, y: Math.max(opts.transitY, seatAnchor.y + 0.85), z: seatAnchor.z };
    const clearUp: Vec3 = { x: seatAnchor.x, y: seatAnchor.y + 0.95, z: seatAnchor.z };

    const refreshLivePickFromRapier = (s: SubstationAssemblySimulation): void => {
      const livePose = s.physics.getComponentPose(opts.compId);
      pickAnchor = {
        x: livePose.pos.x,
        y: livePose.pos.y + opts.stagedPickDropY,
        z: livePose.pos.z,
      };
      abovePick = {
        x: pickAnchor.x,
        y: Math.min(opts.transitY, Math.max(2.25, pickAnchor.y + 0.65)),
        z: pickAnchor.z,
      };
      pickedQuat = { ...livePose.quat };
    };

    this.tasks.push({
      phase: opts.phase,
      station: 'CENTER_TX',
      focus: opts.focus,
      plainTitle: opts.plainTitle,
      plainSub: opts.plainSub,
      eeDetail: opts.eeDetail,
      onEnter: (s) => {
        sub = 'DRIVE_CRANE';
        boltIdx = 0;
        dwell = 0;
        swayRecoveredThisHoist = false;
        s.atlasReleasingId = null;
        s.atlasAntiSwayActive = false;
        s.atlasTool = opts.tool;
        s.atlasTargetBasePos = { ...ATLAS_CRANE_PAD };
        s.atlasTargetBaseYaw = ATLAS_CRANE_YAW;
        refreshLivePickFromRapier(s);
        s.atlasAction = `Moving spreader to perceived Rapier3D pose of ${spec.label}`;
        // Pre-position DEX concurrently to first bolt station (or draw-lead station) so robots truly work in parallel!
        if (opts.drawLeadDexBase) {
          s.dexTargetBase = { ...opts.drawLeadDexBase };
          s.dexToolL = 'PARALLEL_GRIPPER';
          s.dexActionL = `Positioning beside turret to pull ${opts.compId.toUpperCase()} copper draw-lead`;
        } else if (opts.dexBolts && opts.dexBolts.length > 0) {
          s.dexTargetBase = { ...opts.dexBolts[0].base };
          s.dexToolR = opts.dexBolts[0].tool;
          s.dexActionR = opts.dexBolts[0].actionLabel;
        }
      },
      step: (s, dt) => {
        if (sub === 'DRIVE_CRANE') {
          refreshLivePickFromRapier(s);
          if (s.isAtlasBaseAt(ATLAS_CRANE_PAD, ATLAS_CRANE_YAW)) {
            sub = 'ABOVE_PICK';
          }
          return false;
        }
        if (sub === 'ABOVE_PICK') {
          refreshLivePickFromRapier(s);
          if (s.commandAtlasTcp(abovePick, 4.4)) {
            sub = 'DESCEND_PICK';
          }
          return false;
        }
        if (sub === 'DESCEND_PICK') {
          refreshLivePickFromRapier(s);
          if (s.commandAtlasTcp(pickAnchor, 3.0)) {
            s.recordVerifiedContact(s.atlasState.tcpPose.pos, pickAnchor);
            // Physical Latch onto live dynamic Rapier3D RigidBody & initialize 2-DOF spherical pendulum!
            s.atlasHoldingId = opts.compId;
            s.atlasGraspDropY = opts.stagedPickDropY;
            s.atlasTargetGraspDropY = opts.stagedPickDropY;
            s.atlasCarriedQuat = { ...pickedQuat };
            s.atlasTargetCarriedQuat = { ...pickedQuat };
            s.physics.resetHoistPendulum(s.atlasState.tcpPose.pos);
            s.atlasAction = `Hoisting ${spec.label} (${spec.massKg} kg)`;
            sub = 'LIFT_PICK';
          }
          return false;
        }
        if (sub === 'LIFT_PICK') {
          if (s.commandAtlasTcp(abovePick, 2.8)) {
            s.atlasTargetCarriedQuat = { ...spec.installedPose.quat };
            s.atlasTargetGraspDropY = opts.installedPickDropY;
            if (s.pendingWindGust) {
              s.pendingWindGust = false;
              s.triggerWindGust(s.windGustDir.x, s.windGustDir.z);
            }
            sub = 'SLEW_HOVER';
          }
          return false;
        }
        if (sub === 'SLEW_HOVER') {
          const hoverCmd: Vec3 = s.atlasAntiSwayActive
            ? {
                x: aboveSeat.x + s.atlasAntiSwayOffset.x,
                y: aboveSeat.y,
                z: aboveSeat.z + s.atlasAntiSwayOffset.z,
              }
            : aboveSeat;
          const arrived = s.commandAtlasTcp(hoverCmd, 3.2);
          const rotDone = quatAngleRad(s.atlasCarriedQuat, spec.installedPose.quat) < 0.03;
          if (arrived && rotDone) {
            if (opts.h2SwayRecovery && !swayRecoveredThisHoist) {
              // Inject REAL physical lateral disturbance impulse into H2's 2-DOF pendulum!
              const effL = opts.installedPickDropY + 0.35;
              const jImp = spec.massKg * effL * 0.27;
              s.physics.applyHoistWindImpulse(jImp, jImp * 0.25, spec.massKg, effL);
              s.atlasAntiSwayActive = true;
              s.physics.setFaultHighlighted(opts.compId, true);
              s.plainTitle = 'Fault Caught: H2 Porcelain Pendulum Sway — Active Anti-Sway Damping!';
              s.plainSub = 'Live IMU detected >1.35° tilt on the suspended porcelain bushing — boom counter-slews until vertical.';
              s.atlasAction = 'ACTIVE ANTI-SWAY: Counter-slewing boom to damp real pendulum swing!';
              sub = 'SWAY_RECOVER';
            } else if (s.atlasAntiSwayActive || s.atlasHoistTiltDeg > 1.0) {
              s.atlasAntiSwayActive = true;
              s.physics.setFaultHighlighted(opts.compId, true);
              s.atlasAction = `ACTIVE ANTI-SWAY: Damping ${s.atlasHoistTiltDeg.toFixed(1)}° wind swing before lowering!`;
              sub = 'SWAY_RECOVER';
            } else {
              sub = 'DESCEND_SEAT';
            }
          }
          return false;
        }
        if (sub === 'SWAY_RECOVER') {
          // Real closed-loop velocity-feedback boom counter-slewing until live pendulum settles < 0.32°!
          const dampCmd: Vec3 = {
            x: aboveSeat.x + s.atlasAntiSwayOffset.x,
            y: aboveSeat.y,
            z: aboveSeat.z + s.atlasAntiSwayOffset.z,
          };
          s.commandAtlasTcp(dampCmd, 3.4);
          s.atlasAntiSwayActive = true;
          s.atlasAction = `ACTIVE ANTI-SWAY: Damping live pendulum (${s.atlasHoistTiltDeg.toFixed(1)}° → <0.3°)`;
          if (s.atlasHoistTiltDeg < 0.32 && dist3(s.atlasState.tcpPose.pos, aboveSeat) < 0.08) {
            s.atlasAntiSwayActive = false;
            s.physics.setFaultHighlighted(opts.compId, false);
            if (opts.h2SwayRecovery && !swayRecoveredThisHoist) {
              swayRecoveredThisHoist = true;
              s.faultsRecovered++;
              s.logEvent(
                'RECOVER',
                `H2 porcelain real pendulum sway (peak ${s.atlasPeakTiltDeg.toFixed(1)}°) actively damped to ${s.atlasHoistTiltDeg.toFixed(2)}° before seating.`,
                'ok',
              );
            } else {
              s.logEvent(
                'ANTI-SWAY',
                `Active boom anti-sway damped wind-induced swing on ${spec.id.toUpperCase()} to ${s.atlasHoistTiltDeg.toFixed(2)}°.`,
                'ok',
              );
            }
            sub = 'DESCEND_SEAT';
          }
          return false;
        }
        if (sub === 'DESCEND_SEAT') {
          // If a user wind gust hits MID-DESCENT, immediately abort lowering and damp sway above seat!
          if (s.atlasHoistTiltDeg > 1.35) {
            s.atlasAntiSwayActive = true;
            s.physics.setFaultHighlighted(opts.compId, true);
            sub = 'SWAY_RECOVER';
            return false;
          }
          // If HV porcelain bushing, DEX LEFT gripper physically pulls copper draw-lead clear of ATLAS vertical sling!
          if (opts.drawLeadDexBase && s.isDexBaseAt(opts.drawLeadDexBase)) {
            const capPos: Vec3 = {
              x: s.atlasState.tcpPose.pos.x - 0.18,
              y: Math.min(3.88, s.atlasState.tcpPose.pos.y - 0.04),
              z: s.atlasState.tcpPose.pos.z,
            };
            s.dexActiveCompId = opts.compId;
            s.commandDexArm('LEFT', capPos, { x: 0.94, y: 0.25, z: 0.22 });
            const frac = clamp(1 - (s.atlasState.tcpPose.pos.y - seatAnchor.y) / Math.max(0.1, aboveSeat.y - seatAnchor.y), 0.1, 1);
            s.physics.setDrawLeadProgress(opts.compId, frac);
          }
          if (s.commandAtlasTcp(seatAnchor, 1.9)) {
            s.recordVerifiedContact(s.atlasState.tcpPose.pos, seatAnchor);
            s.liveContactForceN = Math.round(spec.massKg * 9.81);
            s.physics.setComponentPose(opts.compId, spec.installedPose, 'INSTALLED');
            if (opts.drawLeadDexBase) {
              s.physics.setDrawLeadProgress(opts.compId, 1.0);
              s.releaseDexArm('LEFT');
            }
            if (opts.dexBolts && opts.dexBolts.length > 0) {
              boltIdx = 0;
              s.atlasAction = `Holding ${spec.id.toUpperCase()} steady while DEX-MECH torques bolts`;
              sub = 'COOP_BOLT_DRIVE';
            } else {
              s.physics.setComponentStatus(opts.compId, 'TORQUED');
              opts.onSeated?.(s);
              s.atlasReleasingId = opts.compId;
              s.atlasHoldingId = null;
              s.atlasHoistTiltDeg = 0;
              s.atlasAntiSwayActive = false;
              sub = 'UNCLAMP_RETRACT';
            }
          }
          return false;
        }

        // Cooperative Hold-Until-Bolted: ATLAS stays latched at seatAnchor while DEX physically contacts & torques every bolt!
        if (sub === 'COOP_BOLT_DRIVE') {
          const b = opts.dexBolts![boltIdx];
          s.commandAtlasTcp(seatAnchor, 2.0);
          s.dexToolR = b.tool;
          s.dexTargetBase = { ...b.base };
          s.dexActionR = b.actionLabel;
          s.dexActiveCompId = opts.compId;
          if (s.isDexBaseAt(b.base)) {
            sub = 'COOP_BOLT_REACH';
          }
          return false;
        }
        if (sub === 'COOP_BOLT_REACH') {
          const b = opts.dexBolts![boltIdx];
          s.commandAtlasTcp(seatAnchor, 2.0);
          if (s.commandDexArm('RIGHT', b.targetPos, b.axis)) {
            s.recordVerifiedContact(s.dexState.arms.RIGHT.tcpPose.pos, b.targetPos);
            dwell = 0;
            sub = 'COOP_BOLT_TORQUE';
          }
          return false;
        }
        if (sub === 'COOP_BOLT_TORQUE') {
          const b = opts.dexBolts![boltIdx];
          s.commandAtlasTcp(seatAnchor, 2.0);
          s.commandDexArm('RIGHT', b.targetPos, b.axis);
          s.dexStatusR = b.statusMode ?? 'DRIVING';
          s.liveContactForceN = Math.round((b.torqueNm ?? 65) * 6.5);
          dwell += dt;
          if (dwell >= (b.dwellSec ?? 0.42)) {
            if (b.jointId && s.joints[b.jointId]) {
              s.joints[b.jointId].seated = true;
              s.joints[b.jointId].torqueNm = b.torqueNm ?? s.joints[b.jointId].targetTorqueNm;
            }
            b.onSeated?.(s);
            s.releaseDexArm('RIGHT');
            boltIdx++;
            if (boltIdx < opts.dexBolts!.length) {
              sub = 'COOP_BOLT_DRIVE';
            } else {
              // All bolts physically verified -> safe for ATLAS to unclamp & retract!
              s.physics.setComponentStatus(opts.compId, 'TORQUED');
              opts.onSeated?.(s);
              s.dexActiveCompId = null;
              s.atlasReleasingId = opts.compId;
              s.atlasHoldingId = null;
              s.atlasHoistTiltDeg = 0;
              s.atlasAntiSwayActive = false;
              s.atlasAction = `Unclamped ${spec.id.toUpperCase()} — retracting spreader vertically`;
              sub = 'UNCLAMP_RETRACT';
            }
          }
          return false;
        }

        // Unclamped vertical spreader lift-off clear of newly-installed OBB!
        if (s.commandAtlasTcp(clearUp, 3.8)) {
          s.atlasReleasingId = null;
          return true;
        }
        return false;
      },
    });
  }

  /**
   * Closed-loop DEX-MECH Bimanual Pick (from LIVE Rapier3D pose!) → Carry → Place & Hold → RIGHT Fasten → Release!
   */
  private enqueueDexBimanualInstall(opts: {
    compId: string;
    phase: PhaseId;
    focus: CameraFocusId;
    plainTitle: string;
    plainSub: string;
    eeDetail: string;
    workBase: DexBasePose;
    /** Offset from component center to LEFT parallel gripper grasp point (in world frame at installedPose) */
    leftGripOffset?: Vec3;
    rightTool: FineSubToolId;
    rightTarget: Vec3;
    rightAxis: Vec3;
    rightStatus: DexArmSnapshot['driverStatus'];
    jointId?: string;
    torqueNm?: number;
    cadweldFlash?: boolean;
    dwellSec?: number;
    actionLabel: string;
    dropBoltAtMid?: boolean;
    onSeated?: (sim: SubstationAssemblySimulation) => void;
  }): void {
    const spec = COMPONENT_MAP[opts.compId];
    const gripOff: Vec3 = opts.leftGripOffset ?? { x: 0, y: 0, z: 0 };
    const installedLeftTarget: Vec3 = {
      x: spec.installedPose.pos.x + gripOff.x,
      y: spec.installedPose.pos.y + gripOff.y,
      z: spec.installedPose.pos.z + gripOff.z,
    };
    let livePickPos: Vec3 = { ...spec.stagedPose.pos };
    let pickBase: DexBasePose = {
      pos: { x: spec.stagedPose.pos.x + 0.2, y: 0, z: -3.14 },
      yaw: Math.PI,
      mastHeightM: clamp(spec.stagedPose.pos.y + 0.56, DEX_MAST_MIN_Y, DEX_MAST_MAX_Y),
    };
    const pickAxis: Vec3 = { x: 0, y: -0.7, z: -0.71 };
    const leftApproachYaw = opts.workBase.yaw - 0.28;
    const placeAxis: Vec3 = {
      x: Math.sin(leftApproachYaw) * 0.82,
      y: -0.57,
      z: Math.cos(leftApproachYaw) * 0.82,
    };

    const refreshDexPickFromRapier = (s: SubstationAssemblySimulation): void => {
      const livePose = s.physics.getComponentPose(opts.compId);
      livePickPos = { ...livePose.pos };
      pickBase = {
        pos: { x: livePickPos.x + 0.2, y: 0, z: Math.max(-3.14, livePickPos.z + 0.88) },
        yaw: Math.PI,
        mastHeightM: clamp(livePickPos.y + 0.56, DEX_MAST_MIN_Y, DEX_MAST_MAX_Y),
      };
    };

    let sub: 'DRIVE_PICK' | 'REACH_PICK' | 'DRIVE_PLACE' | 'PLACE_HOLD' | 'RIGHT_REACH' | 'FASTEN' | 'DONE' = 'DRIVE_PICK';
    let dwell = 0;
    let boltDropped = false;

    this.tasks.push({
      phase: opts.phase,
      station: 'CENTER_TX',
      focus: opts.focus,
      plainTitle: opts.plainTitle,
      plainSub: opts.plainSub,
      eeDetail: opts.eeDetail,
      onEnter: (s) => {
        sub = 'DRIVE_PICK';
        dwell = 0;
        boltDropped = false;
        refreshDexPickFromRapier(s);
        s.dexToolL = 'PARALLEL_GRIPPER';
        s.dexToolR = opts.rightTool;
        s.dexTargetBase = { ...pickBase };
        s.dexActionL = `Driving via A* to perceived pose of ${spec.label}`;
        s.dexActionR = opts.actionLabel;
      },
      step: (s, dt) => {
        if (sub === 'DRIVE_PICK') {
          s.releaseDexArm('LEFT');
          s.releaseDexArm('RIGHT');
          refreshDexPickFromRapier(s);
          s.dexTargetBase = { ...pickBase };
          if (s.isDexBaseAt(pickBase)) {
            sub = 'REACH_PICK';
          }
          return false;
        }
        if (sub === 'REACH_PICK') {
          refreshDexPickFromRapier(s);
          if (s.commandDexArm('LEFT', livePickPos, pickAxis)) {
            s.recordVerifiedContact(s.dexState.arms.LEFT.tcpPose.pos, livePickPos);
            // Physical Bimanual Grasp Latch onto dynamic Rapier3D RigidBody!
            s.dexHoldL = opts.compId;
            s.dexHoldLQuat = { ...spec.installedPose.quat };
            s.dexHoldLOffset = { x: 0, y: 0, z: 0 };
            s.dexTargetBase = { ...opts.workBase };
            s.dexActionL = `Carrying ${spec.id.toUpperCase()} in left parallel gripper`;
            sub = 'DRIVE_PLACE';
          }
          return false;
        }
        if (sub === 'DRIVE_PLACE') {
          // Hold carried component cleanly in compact chest-carry pose in front of DEX while driving!
          const carryPt = s.getDexLeftCarryTcp();
          const carryAxis: Vec3 = { x: Math.sin(s.dexBase.yaw), y: -0.2, z: Math.cos(s.dexBase.yaw) };
          s.dexHoldLOffset = moveTowardVec3(s.dexHoldLOffset, gripOff, 1.5 * dt);
          s.commandDexArm('LEFT', carryPt, carryAxis);
          if (s.isDexBaseAt(opts.workBase)) {
            sub = 'PLACE_HOLD';
          }
          return false;
        }
        if (sub === 'PLACE_HOLD') {
          s.dexActiveCompId = opts.compId;
          s.dexHoldLOffset = moveTowardVec3(s.dexHoldLOffset, gripOff, 1.8 * dt);
          if (s.commandDexArm('LEFT', installedLeftTarget, placeAxis) && dist3(s.dexHoldLOffset, gripOff) < 0.005) {
            s.recordVerifiedContact(s.dexState.arms.LEFT.tcpPose.pos, installedLeftTarget);
            s.dexActionL = `Holding ${spec.id.toUpperCase()} seated while right arm fastens`;
            sub = 'RIGHT_REACH';
          }
          return false;
        }
        if (sub === 'RIGHT_REACH') {
          // Keep LEFT arm holding component firmly on seat while RIGHT arm moves into physical contact!
          s.commandDexArm('LEFT', installedLeftTarget, placeAxis);
          if (s.commandDexArm('RIGHT', opts.rightTarget, opts.rightAxis)) {
            s.recordVerifiedContact(s.dexState.arms.RIGHT.tcpPose.pos, opts.rightTarget);
            dwell = 0;
            sub = 'FASTEN';
          }
          return false;
        }
        if (sub === 'FASTEN') {
          s.commandDexArm('LEFT', installedLeftTarget, placeAxis);
          s.commandDexArm('RIGHT', opts.rightTarget, opts.rightAxis);
          s.dexStatusR = opts.rightStatus;
          s.liveContactForceN = opts.cadweldFlash ? 160 : Math.round((opts.torqueNm ?? 45) * 6.2);
          if (opts.cadweldFlash) {
            s.cadweldFlashActive = true;
            s.cadweldFlashPos = { ...opts.rightTarget };
          }
          dwell += dt;
          const dur = opts.dwellSec ?? 0.42;
          if (opts.dropBoltAtMid && !boltDropped && dwell > dur * 0.45) {
            boltDropped = true;
            s.physics.spawnDroppedBolt(
              { x: opts.rightTarget.x + 0.04, y: opts.rightTarget.y - 0.05, z: opts.rightTarget.z },
              { x: 0.45, y: 0.4, z: 0.65 },
            );
            s.logEvent('WARN', 'Bolt slipped during Phase-B LV shunt rundown — bounced onto concrete slab (latent high-R joint).', 'warn');
          }
          if (dwell >= dur) {
            s.cadweldFlashActive = false;
            s.dexHoldL = null;
            s.dexHoldLOffset = { x: 0, y: 0, z: 0 };
            s.physics.setComponentPose(opts.compId, spec.installedPose, 'TORQUED');
            if (opts.jointId && s.joints[opts.jointId]) {
              s.joints[opts.jointId].seated = true;
              s.joints[opts.jointId].torqueNm = opts.torqueNm ?? s.joints[opts.jointId].targetTorqueNm;
            }
            opts.onSeated?.(s);
            s.releaseDexArm('LEFT');
            s.releaseDexArm('RIGHT');
            s.dexActiveCompId = null;
            sub = 'DONE';
            return true;
          }
          return false;
        }
        return true;
      },
    });
  }

  /** Closed-loop DEX-MECH single-point physical contact operation (Cadweld, crimp, re-torque, vacuum hose coupler!) */
  private enqueueDexContactOp(opts: {
    phase: PhaseId;
    focus: CameraFocusId;
    plainTitle: string;
    plainSub: string;
    eeDetail: string;
    workBase: DexBasePose;
    tool: FineSubToolId;
    targetPos: Vec3;
    axis: Vec3;
    statusMode: DexArmSnapshot['driverStatus'];
    dwellSec: number;
    actionLabel: string;
    activeCompId?: string;
    cadweldFlash?: boolean;
    onContactTick?: (sim: SubstationAssemblySimulation, u: number) => void;
    onDone?: (sim: SubstationAssemblySimulation) => void;
  }): void {
    let sub: 'DRIVE' | 'REACH' | 'ACT' | 'DONE' = 'DRIVE';
    let dwell = 0;
    this.tasks.push({
      phase: opts.phase,
      station: 'CENTER_TX',
      focus: opts.focus,
      plainTitle: opts.plainTitle,
      plainSub: opts.plainSub,
      eeDetail: opts.eeDetail,
      onEnter: (s) => {
        sub = 'DRIVE';
        dwell = 0;
        s.dexToolR = opts.tool;
        s.dexTargetBase = { ...opts.workBase };
        s.dexActionR = opts.actionLabel;
        s.dexActiveCompId = opts.activeCompId ?? null;
      },
      step: (s, dt) => {
        if (sub === 'DRIVE') {
          s.releaseDexArm('RIGHT');
          if (s.isDexBaseAt(opts.workBase)) {
            sub = 'REACH';
          }
          return false;
        }
        if (sub === 'REACH') {
          if (s.commandDexArm('RIGHT', opts.targetPos, opts.axis)) {
            s.recordVerifiedContact(s.dexState.arms.RIGHT.tcpPose.pos, opts.targetPos);
            dwell = 0;
            sub = 'ACT';
          }
          return false;
        }
        if (sub === 'ACT') {
          s.commandDexArm('RIGHT', opts.targetPos, opts.axis);
          s.dexStatusR = opts.statusMode;
          if (opts.cadweldFlash) {
            s.cadweldFlashActive = true;
            s.cadweldFlashPos = { ...opts.targetPos };
          }
          dwell += dt;
          const u = clamp(dwell / Math.max(0.08, opts.dwellSec), 0, 1);
          opts.onContactTick?.(s, u);
          if (dwell >= opts.dwellSec) {
            s.cadweldFlashActive = false;
            opts.onDone?.(s);
            s.releaseDexArm('RIGHT');
            s.dexActiveCompId = null;
            sub = 'DONE';
            return true;
          }
          return false;
        }
        return true;
      },
    });
  }

  // =========================================================================
  // FULL GUIDED MISSION PLAN (BARE SLAB -> CORE -> PANELS -> DRESS -> 640 kW)
  // =========================================================================
  private buildGuidedMissionPlan(): void {
    // -----------------------------------------------------------------------
    // ABLATION: LOTO_VIOLATION_ARC (Fast Arc-Flash Boundary Interlock Proof!)
    // -----------------------------------------------------------------------
    if (this.mode === 'LOTO_VIOLATION_ARC') {
      this.tasks.push(
        {
          phase: 'PHASE_1_LOTO_PPG',
          station: 'WEST_GEN',
          focus: 'FOCUS_WEST_GEN',
          plainTitle: 'Ablation: LOTO Skipped — 13.8 kV Generator Still Live!',
          plainSub: 'West generator 15 kV breaker & GOAB left CLOSED without LOTO or Live-Dead-Live check.',
          eeDetail: 'UNSAFE CONDITION: 13.8 kV energized on HV gantry while mechanical crew approaches!',
          onEnter: (s) => {
            s.liveSwitchingWindow = true;
            for (const id of ['gantry_col_n', 'gantry_col_s', 'gantry_crossarm_goab', 'hv_acsr_span_a', 'hv_acsr_span_b', 'hv_acsr_span_c']) {
              s.physics.setComponentPose(id, COMPONENT_MAP[id].installedPose, 'INSTALLED');
              s.prevRigidCompPos.set(id, { ...COMPONENT_MAP[id].installedPose.pos });
            }
            s.voltTargetBasePos = { x: -6.8, y: 0, z: 3.4 };
            s.voltAction = 'LOTO BYPASSED (Ablation Mode)';
          },
          step: (_s, _dt, elapsed) => elapsed >= 1.8,
        },
        {
          phase: 'PHASE_2_GROUND_GRID',
          station: 'CENTER_TX',
          focus: 'FOCUS_CENTER_PAD',
          plainTitle: 'Conductive Mechanical Robot Enters Live 13.8 kV Zone!',
          plainSub: 'DEX-MECH crosses inside the 3.5 m Arc-Flash Boundary — safety guard halts immediately.',
          eeDetail: 'OSHA 1910.269 MAD (0.69 m) / IEEE 1584 AFB (3.5 m) violation triggered!',
          onEnter: (s) => {
            s.dexTargetBase = { pos: { x: -1.8, y: 0, z: 1.5 }, yaw: Math.PI, mastHeightM: 1.65 };
            s.dexActionR = 'Approaching energized HV bus (UNSAFE!)';
          },
          step: (s) => {
            if (Math.hypot(s.dexBase.pos.x, s.dexBase.pos.z) < 3.45 && !s.missionHaltedReason) {
              s.electrical.triggerArcFlash({ x: -1.9, y: 2.1, z: 0.4 });
              s.totalElecViolations = Math.max(1, s.totalElecViolations + 1);
              s.haltMission('ARC_FLASH_BOUNDARY_FAULT: Conductive DEX-MECH entered live 13.8 kV zone without LOTO/ESWC!');
              return true;
            }
            return false;
          },
        },
      );
      return;
    }

    // -----------------------------------------------------------------------
    // PHASE 1: DUAL-END LOTO & LIVE-DEAD-LIVE (VOLT-TECH PHYSICAL CONTACT!)
    // -----------------------------------------------------------------------
    this.enqueueVoltArmOp({
      phase: 'PHASE_1_LOTO_PPG',
      station: 'WEST_GEN',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Locking Out the 13.8 kV Power Generator',
      plainSub: 'VOLT-TECH drives to the switchgear, racks open the 15 kV breaker, and clamps red LOTO lock #1.',
      eeDetail: 'NFPA 70E 120.5 Upstream Isolation: Rack out 15 kV VCB → Apply Personal LOTO Lock #1',
      basePos: { x: -7.12, y: 0, z: 1.35 },
      baseYaw: -Math.PI / 2,
      armTool: 'LOTO_HAND',
      targetPos: WEST_GEN_BREAKER_POS,
      dwellSec: 0.9,
      actionLabel: 'Racking out West 15 kV VCB & clamping LOTO padlock #1',
      onContact: (s, u) => {
        if (u > 0.35) {
          s.switchgear.westBreakerClosed = false;
          s.switchgear.westBreakerRackedIn = false;
        }
        if (u > 0.72 && !s.switchgear.westLotoLocked) {
          s.switchgear.westLotoLocked = true;
          s.voltCarryWestLock = false;
          s.logEvent('LOTO', 'West 13.8 kV Generator VCB racked out, locked & tagged by VOLT-TECH.', 'ok');
        }
      },
    });

    this.enqueueVoltArmOp({
      phase: 'PHASE_1_LOTO_PPG',
      station: 'EAST_FACILITY',
      focus: 'FOCUS_EAST_FACILITY',
      plainTitle: 'Locking Out the East Building to Stop Backfeed',
      plainSub: 'A transformer works both ways — VOLT-TECH drives East and locks the 480 V main breaker against reverse step-up.',
      eeDetail: 'NFPA 70E Dual-End LOTO: Isolate East 480 V 2,000 A Main Breaker (zero backfeed hazard)',
      basePos: { x: 4.52, y: 0, z: 0.62 },
      baseYaw: Math.PI / 2,
      armTool: 'LOTO_HAND',
      targetPos: EAST_MAIN_BREAKER_POS,
      dwellSec: 0.85,
      actionLabel: 'Clamping East 480 V Main Breaker LOTO padlock #2',
      onContact: (s, u) => {
        if (u > 0.65 && !s.switchgear.eastMainLotoLocked) {
          s.switchgear.eastMainLotoLocked = true;
          s.voltCarryEastLock = false;
          s.logEvent('LOTO', 'East 480 V Main Breaker locked & tagged (zero backfeed guaranteed).', 'ok');
        }
      },
    });

    // Live-Dead-Live: Prove Live -> Test All 3 West Takeoff Phases Dead -> Re-Prove Live!
    this.enqueueVoltStickOp({
      phase: 'PHASE_1_LOTO_PPG',
      station: 'WEST_GEN',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Live-Dead-Live Check (1/3): Proving Voltage Detector Live',
      plainSub: 'VOLT-TECH tests its orange fiberglass detector against a known live proving source first.',
      eeDetail: 'NFPA 70E 120.5(7) Step 1: PROVE LIVE on calibrated proving unit (ASTM F711 FRP Hot-Stick)',
      basePos: { x: -6.1, y: 0, z: 0.9 },
      baseYaw: -Math.PI / 2,
      stickTool: 'LIVE_DEAD_LIVE_PROBE',
      targetPos: { x: -7.65, y: 2.3, z: 0.9 },
      dwellSec: 0.45,
      ldlState: 'PROVE_LIVE_1',
      actionLabel: 'Live-Dead-Live: Proving detector on known live source',
      keepStickExtended: true,
    });
    ([0, 1, 2] as const).forEach((ph) => {
      const phLbl = ['A', 'B', 'C'][ph];
      this.enqueueVoltStickOp({
        phase: 'PHASE_1_LOTO_PPG',
        station: 'WEST_GEN',
        focus: 'FOCUS_WEST_GEN',
        plainTitle: `Live-Dead-Live Check (2/3): Verifying Phase ${phLbl} Dead (0.0 V)`,
        plainSub: `VOLT-TECH touches its insulated fiberglass hot-stick directly onto West 13.8 kV takeoff Phase ${phLbl}.`,
        eeDetail: `NFPA 70E 120.5(7) Step 2: TEST DEAD Phase ${phLbl} at West Portal = 0.0 V`,
        basePos: { x: -6.2, y: 0, z: HV_PHASE_Z[ph] },
        baseYaw: -Math.PI / 2,
        stickTool: 'LIVE_DEAD_LIVE_PROBE',
        targetPos: { x: -8.0, y: 4.15, z: HV_PHASE_Z[ph] },
        dwellSec: 0.32,
        ldlState: 'TEST_DEAD',
        actionLabel: `Testing Phase ${phLbl} takeoff = 0.0 V (DEAD)`,
        keepStickExtended: true,
      });
    });
    this.enqueueVoltStickOp({
      phase: 'PHASE_1_LOTO_PPG',
      station: 'CENTER_TX',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Live-Dead-Live Check (3/3): Re-Proving Detector → Safe Clearance!',
      plainSub: 'VOLT-TECH re-proves the detector live, confirms Electrically Safe Work Condition, and clears the crew.',
      eeDetail: 'NFPA 70E 120.5(7) Step 3: RE-PROVE LIVE → ESWC = TRUE; clearing mechanical crew onto bare slab',
      basePos: { x: -6.1, y: 0, z: 0.9 },
      baseYaw: -Math.PI / 2,
      stickTool: 'LIVE_DEAD_LIVE_PROBE',
      targetPos: { x: -7.65, y: 2.3, z: 0.9 },
      dwellSec: 0.45,
      ldlState: 'PROVE_LIVE_2',
      actionLabel: 'Re-proving detector → ESWC Verified!',
      onDone: (s) => {
        s.voltLdlState = 'VERIFIED_DEAD';
        s.switchgear.eswcVerified = true;
        s.voltTargetBasePos = { x: -5.6, y: 0, z: 3.4 };
        s.voltTargetBaseYaw = 0.6;
        s.voltAction = 'ESWC Verified — Monitoring perimeter while mechanical crew builds';
        s.logEvent('ESWC', 'Live-Dead-Live PASS (0.0 V). Mechanical crew cleared onto bare concrete slab.', 'ok');
      },
    });

    // -----------------------------------------------------------------------
    // PHASE 2: BARE SLAB GROUNDING GRID (BIMANUAL PICK & CADWELD) + BASE SKID
    // -----------------------------------------------------------------------
    if (this.mode !== 'MISSING_GROUND_GRID') {
      GROUND_ROD_POSITIONS.forEach((wp, idx) => {
        const sx = wp.x < 0 ? -1 : 1;
        const sz = wp.z < 0 ? -1 : 1;
        const standX = wp.x + sx * 0.58;
        const standZ = wp.z + sz * 0.54;
        const yaw = Math.atan2(wp.x - standX, wp.z - standZ);
        this.enqueueDexBimanualInstall({
          compId: `ground_rod_${idx + 1}`,
          phase: 'PHASE_2_GROUND_GRID',
          focus: 'FOCUS_CENTER_PAD',
          plainTitle: `Bare Slab Grounding: Driving & Cadwelding Copper Rod ${idx + 1} of 4`,
          plainSub: 'DEX picks the copper rod from the laydown deck, seats it at the bare slab corner, and fires an exothermic Cadweld.',
          eeDetail: `IEEE 80 / IEEE 837: Bimanual pick & Cadweld Ground Rod #${idx + 1} onto #4/0 Cu perimeter loop`,
          workBase: {
            pos: { x: standX, y: 0, z: standZ },
            yaw,
            mastHeightM: 0.9,
          },
          leftGripOffset: { x: 0, y: 0.28, z: 0 },
          rightTool: 'CADWELD_IGNITER',
          rightTarget: { x: wp.x, y: 0.12, z: wp.z },
          rightAxis: { x: Math.sin(yaw + 0.34) * 0.82, y: -0.57, z: Math.cos(yaw + 0.34) * 0.82 },
          rightStatus: 'WELDING',
          jointId: `cadweld_rod_${idx + 1}`,
          torqueNm: 100,
          cadweldFlash: true,
          dwellSec: 0.42,
          actionLabel: `Firing Cadweld copper fusion at Ground Rod #${idx + 1}`,
          onSeated: (s) => {
            if (idx === 0) {
              s.physics.setComponentPose('ground_grid_loop', COMPONENT_MAP['ground_grid_loop'].installedPose, 'INSTALLED');
            }
            if (idx === 3) {
              s.logEvent('GROUND', 'Bare slab perimeter #4/0 Cu loop & 4 corner Cadweld rods bonded.', 'ok');
            }
          },
        });
      });
    } else {
      this.tasks.push({
        phase: 'PHASE_2_GROUND_GRID',
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_PAD',
        plainTitle: 'Ablation: Grounding Grid Omitted!',
        plainSub: 'Skipping copper ground rods & Cadweld bonding to test NETA Gate 1 ground fault detection.',
        eeDetail: 'MISSING_GROUND_GRID Ablation: R_g left unbonded at ~68 Ω (unsafe touch voltage!)',
        onEnter: (s) => {
          s.logEvent('WARN', 'Ablation: Skipping IEEE 80 ground grid installation.', 'warn');
        },
        step: (_s, _dt, elapsed) => elapsed >= 1.5,
      });
    }

    // 2B: ATLAS hoists 480 kg Steel Tank Base Skid onto bare slab; DEX bolts seismic anchors while ATLAS holds!
    this.enqueueAtlasPickAndPlace({
      compId: 'tx_base_skid',
      phase: 'PHASE_2_GROUND_GRID',
      focus: 'FOCUS_CENTER_PAD',
      plainTitle: 'Setting Steel Tank Base Skid & Anchoring to Bare Concrete Slab',
      plainSub: 'ATLAS grips the 480 kg floor plate on the deck, seats it on the yellow chalk lines, and holds it while DEX anchors it.',
      eeDetail: 'Site-Assembled Transformer (SAT): Steel I-Beam Skid + White-Epoxy Floor + Seismic Anchor Bolts (95 N·m)',
      tool: 'RADIATOR_SPREADER',
      stagedPickDropY: 0.12,
      installedPickDropY: 0.12,
      transitY: 2.35,
      dexBolts: [
        {
          base: { pos: { x: 1.88, y: 0, z: 0.56 }, yaw: -Math.PI / 2, mastHeightM: 0.92 },
          tool: 'M16_TORQUE_WRENCH',
          targetPos: { x: 1.06, y: 0.34, z: 0.54 },
          axis: { x: -0.6, y: -0.8, z: 0 },
          jointId: 'tx_base_anchors',
          torqueNm: 95,
          dwellSec: 0.45,
          actionLabel: 'Torquing seismic hold-down anchors (95 N·m)',
        },
      ],
    });

    // 2C: DEX physically contacts & fires the 2 diagonal Exothermic Cadwelds on the seated base skid!
    if (this.mode !== 'MISSING_GROUND_GRID') {
      [
        { padIdx: 1, jId: 'cadweld_tank_2', base: { pos: { x: 1.88, y: 0, z: 0.68 }, yaw: -Math.PI / 2, mastHeightM: 0.9 }, axis: { x: -0.7, y: -0.71, z: 0 } },
        { padIdx: 0, jId: 'cadweld_tank_1', base: { pos: { x: -1.88, y: 0, z: -0.68 }, yaw: Math.PI / 2, mastHeightM: 0.9 }, axis: { x: 0.7, y: -0.71, z: 0 } },
      ].forEach((tPad, n) => {
        const wp = TANK_GROUND_PADS[tPad.padIdx];
        this.enqueueDexContactOp({
          phase: 'PHASE_2_GROUND_GRID',
          focus: 'FOCUS_CENTER_PAD',
          plainTitle: `Bonding Tank Base Ground Pad ${n + 1} of 2 (Exothermic Cadweld)`,
          plainSub: 'DEX brings its Cadweld igniter directly onto the copper NEMA ground pad on the base skid.',
          eeDetail: `IEEE 80 Dual-Diagonal Tank Grounding: Cadweld #4/0 Cu riser to tank base pad #${n + 1}`,
          workBase: tPad.base,
          tool: 'CADWELD_IGNITER',
          targetPos: { x: wp.x, y: wp.y + 0.04, z: wp.z },
          axis: tPad.axis,
          statusMode: 'WELDING',
          dwellSec: 0.42,
          actionLabel: `Cadwelding diagonal tank ground pad #${n + 1}`,
          activeCompId: 'tx_base_skid',
          cadweldFlash: true,
          onDone: (s) => {
            s.joints[tPad.jId].seated = true;
            s.joints[tPad.jId].torqueNm = 100;
            if (n === 1) {
              s.logEvent('BASE', 'Steel tank base skid anchored & grounded (6/6 Cadweld joints, R_g ≈ 2.8 Ω).', 'ok');
            }
          },
        });
      });
    }

    // -----------------------------------------------------------------------
    // PHASE 2B: 3-PHASE CRGO LAMINATED CORE, COPPER COILS & INTERNAL BUS
    // -----------------------------------------------------------------------
    this.enqueueAtlasPickAndPlace({
      compId: 'tx_core_bottom_yoke',
      phase: 'PHASE_2B_CORE_COILS',
      focus: 'FOCUS_CENTER_CORE',
      plainTitle: 'Building the Transformer Core: Bottom Laminated Silicon-Steel Yoke',
      plainSub: 'ATLAS grips the 320 kg CRGO core yoke from the laydown yard and sets it onto the white-epoxy floor plate.',
      eeDetail: 'IEEE C57.12.00 Active Part: Step-Lap CRGO Bottom Core Yoke (320 kg) on Kraft Pressboard Feet',
      tool: 'RADIATOR_SPREADER',
      stagedPickDropY: 0.16,
      installedPickDropY: 0.16,
      transitY: 2.45,
      onSeated: (s) => {
        s.logEvent('CORE', 'Bottom CRGO laminated silicon-steel core yoke seated on Kraft pressboard feet.', 'ok');
      },
    });

    (['a', 'b', 'c'] as const).forEach((ph, idx) => {
      const id = `tx_phase_${ph}_coil`;
      const phLbl = ph.toUpperCase();
      this.enqueueAtlasPickAndPlace({
        compId: id,
        phase: 'PHASE_2B_CORE_COILS',
        focus: 'FOCUS_CENTER_CORE',
        plainTitle: `Stacking Phase ${phLbl} Concentric Copper Winding Module (${idx + 1} of 3)`,
        plainSub: 'ATLAS lifts each 265 kg LV/HV copper coil stack vertically by its spreader and seats it onto the iron core yoke.',
        eeDetail: `Phase ${phLbl} Core-Coil (265 kg): Inner 480 V Helical LV + Kraft Barrier + Outer 13.8 kV Stacked Disc HV`,
        tool: 'RADIATOR_SPREADER',
        stagedPickDropY: 0.62,
        installedPickDropY: 0.62,
        transitY: 2.75,
        onSeated: (s) => {
          if (idx === 2) {
            s.logEvent('CORE', 'All 3 concentric 480 V / 13.8 kV copper coil stacks (Phase A, B, C) seated!', 'ok');
          }
        },
      });
    });

    this.enqueueAtlasPickAndPlace({
      compId: 'tx_core_top_yoke',
      phase: 'PHASE_2B_CORE_COILS',
      focus: 'FOCUS_CENTER_CORE',
      plainTitle: 'Closing the Magnetic Core: Top Laminated Yoke & Tie-Clamps',
      plainSub: 'ATLAS seats the 310 kg top yoke across all three coil limbs and holds it while DEX torques the clamping tie-bolts.',
      eeDetail: 'CRGO Top Yoke (310 kg) + Axial Coil Press-Rings & Structural Tie-Clamps (85 N·m short-circuit bracing)',
      tool: 'RADIATOR_SPREADER',
      stagedPickDropY: 0.16,
      installedPickDropY: 0.16,
      transitY: 2.95,
      dexBolts: [
        {
          base: { pos: { x: 0.22, y: 0, z: 1.44 }, yaw: Math.PI, mastHeightM: 2.22 },
          tool: 'M16_TORQUE_WRENCH',
          targetPos: { x: 0.0, y: 2.08, z: 0.22 },
          axis: { x: 0, y: -0.45, z: -0.89 },
          jointId: 'tx_core_tie_bolts',
          torqueNm: 85,
          dwellSec: 0.45,
          actionLabel: 'Torquing CRGO core-clamp tie-bolts (85 N·m)',
        },
      ],
      onSeated: (s) => {
        s.logEvent('CORE', 'Closed 3-phase magnetic core clamped to 85 N·m (short-circuit braced).', 'ok');
      },
    });

    this.enqueueAtlasPickAndPlace({
      compId: 'tx_internal_bus_detc',
      phase: 'PHASE_2B_CORE_COILS',
      focus: 'FOCUS_CENTER_CORE',
      plainTitle: 'Installing Internal 13.8 kV Δ & 480Y/277 V Copper Bus + 5-Tap DETC Bar',
      plainSub: 'ATLAS lowers the 48 kg internal copper bus assembly atop the coils while DEX physically bolts the Delta/Wye connections.',
      eeDetail: 'Dyn1 Internal Buswork: 13.8 kV Δ Rail + 5-Tap DETC Brass Contacts + 480Y/277 V Star-Point (X0) Bar',
      tool: 'RADIATOR_SPREADER',
      stagedPickDropY: 0.14,
      installedPickDropY: 0.14,
      transitY: 3.05,
      dexBolts: [
        {
          base: { pos: { x: 0.22, y: 0, z: 1.44 }, yaw: Math.PI, mastHeightM: 2.32 },
          tool: 'M16_TORQUE_WRENCH',
          targetPos: { x: 0.0, y: 2.16, z: 0.26 },
          axis: { x: 0, y: -0.42, z: -0.91 },
          jointId: 'tx_internal_delta_wye_bus',
          torqueNm: 45,
          dwellSec: 0.45,
          actionLabel: 'Torquing internal Dyn1 copper bus leads (45 N·m)',
        },
      ],
      onSeated: (s) => {
        s.logEvent('CORE', 'Internal Dyn1 Delta/Wye copper buswork & 5-tap DETC bar torqued (45 N·m).', 'ok');
      },
    });

    // -----------------------------------------------------------------------
    // PHASE 2C: 4 BOLTED MODULAR STEEL TANK WALL PANELS & BOLTED TOP COVER
    // -----------------------------------------------------------------------
    const panelQueue: {
      id: string;
      name: string;
      sub: string;
      dexBase: DexBasePose;
      boltPos: Vec3;
      boltAxis: Vec3;
    }[] = [
      {
        id: 'tx_panel_north',
        name: 'North Tank Wall Panel (1 of 4)',
        sub: 'ATLAS lifts the panel from the vertical stillage and holds it on the Viton gasket while DEX bolts the flange.',
        dexBase: { pos: { x: -0.22, y: 0, z: -1.62 }, yaw: 0, mastHeightM: 1.35 },
        boltPos: { x: 0.0, y: 1.25, z: -0.79 },
        boltAxis: { x: 0, y: 0, z: 1 },
      },
      {
        id: 'tx_panel_west',
        name: 'West HV Tank Wall Panel (2 of 4)',
        sub: 'Carries the marshalling cabinet, external yellow DETC wheel, and surge-arrester brackets — held steady until bolted.',
        dexBase: { pos: { x: -1.92, y: 0, z: 0.22 }, yaw: Math.PI / 2, mastHeightM: 1.35 },
        boltPos: { x: -1.09, y: 1.25, z: 0.0 },
        boltAxis: { x: 1, y: 0, z: 0 },
      },
      {
        id: 'tx_panel_east',
        name: 'East LV Tank Wall Panel (3 of 4)',
        sub: 'Carries the 2,000 A low-voltage throat facing the East copper bus duct — bolted flush to the corner gaskets.',
        dexBase: { pos: { x: 1.92, y: 0, z: -0.22 }, yaw: -Math.PI / 2, mastHeightM: 1.35 },
        boltPos: { x: 1.09, y: 1.25, z: 0.0 },
        boltAxis: { x: -1, y: 0, z: 0 },
      },
      {
        id: 'tx_panel_south',
        name: 'South Front Tank Wall Panel (4 of 4)',
        sub: 'Closing the front steel wall seals the gleaming 3-phase copper windings inside the modular oil-tight tank.',
        dexBase: { pos: { x: 0.22, y: 0, z: 1.62 }, yaw: Math.PI, mastHeightM: 1.35 },
        boltPos: { x: 0.0, y: 1.25, z: 0.79 },
        boltAxis: { x: 0, y: 0, z: -1 },
      },
    ];

    for (const p of panelQueue) {
      const spec = COMPONENT_MAP[p.id];
      this.enqueueAtlasPickAndPlace({
        compId: p.id,
        phase: 'PHASE_2C_TANK_PANELS',
        focus: 'FOCUS_CENTER_CORE',
        plainTitle: `Bolting Modular Steel ${p.name}`,
        plainSub: p.sub,
        eeDetail: `Site-Assembled Tank Enclosure: ${spec.label} → Viton Gasket Flange Bolts @ 65 N·m`,
        tool: 'RADIATOR_SPREADER',
        stagedPickDropY: 1.0,
        installedPickDropY: 1.0,
        transitY: 3.55,
        dexBolts: [
          {
            base: p.dexBase,
            tool: 'M16_TORQUE_WRENCH',
            targetPos: p.boltPos,
            axis: p.boltAxis,
            jointId: `${p.id}_flange`,
            torqueNm: 65,
            dwellSec: 0.42,
            actionLabel: `Torquing ${p.name} Viton gasket flange (65 N·m)`,
          },
        ],
      });
    }

    this.enqueueAtlasPickAndPlace({
      compId: 'tx_top_cover',
      phase: 'PHASE_2C_TANK_PANELS',
      focus: 'FOCUS_CENTER_PAD',
      plainTitle: 'Sealing the Tank: Bolted Top Cover, HV Turrets & A-Frames',
      plainSub: 'ATLAS lifts the 260 kg cover out of the rack, rotates it flat atop the walls, and holds it while DEX bolts the perimeter.',
      eeDetail: 'Bolted Tank Top Cover Plate (36× M16 @ 65 N·m) + 3 Raised HV Turrets + Twin Conservator A-Frames',
      tool: 'RADIATOR_SPREADER',
      stagedPickDropY: 0.84,
      installedPickDropY: 0.26,
      transitY: 3.65,
      dexBolts: [
        {
          base: { pos: { x: 0.22, y: 0, z: 1.56 }, yaw: Math.PI, mastHeightM: 2.52 },
          tool: 'M16_TORQUE_WRENCH',
          targetPos: { x: 0.0, y: TX_ROOF_Y + 0.04, z: 0.78 },
          axis: { x: 0, y: -0.58, z: -0.81 },
          jointId: 'tx_top_cover_flange',
          torqueNm: 65,
          dwellSec: 0.45,
          actionLabel: 'Star-torquing 36× M16 Viton cover flange bolts (65 N·m)',
        },
      ],
      onSeated: (s) => {
        s.logEvent('TANK', 'Modular transformer tank enclosure sealed (4 walls + bolted top cover @ 65 N·m)!', 'ok');
      },
    });

    // -----------------------------------------------------------------------
    // PHASE 3: CONSERVATOR, 5° BUCHHOLZ, BREATHER & 4× FINNED OIL RADIATORS
    // (Real substation sequence: mount roof conservator/Buchholz/breather before hanging side radiator banks for unobstructed wall access!)
    // -----------------------------------------------------------------------
    this.enqueueAtlasPickAndPlace({
      compId: 'conservator_tank',
      phase: 'PHASE_3_RADIATORS_CONSERVATOR',
      focus: 'FOCUS_CENTER_CLOSE',
      plainTitle: 'Hoisting Overhead Conservator Oil Expansion Tank (115 kg)',
      plainSub: 'ATLAS lifts the expansion drum from the laydown deck and seats it squarely onto the twin roof A-frame brackets.',
      eeDetail: 'IEEE C57.93: 115 kg Overhead Conservator Tank w/ Magnetic Oil-Level Gauge (MOG)',
      tool: 'RADIATOR_SPREADER',
      stagedPickDropY: 0.32,
      installedPickDropY: 0.32,
      transitY: 4.05,
    });

    this.enqueueDexBimanualInstall({
      compId: 'buchholz_relay',
      phase: 'PHASE_3_RADIATORS_CONSERVATOR',
      focus: 'FOCUS_CENTER_CLOSE',
      plainTitle: 'Installing 5°-Sloped Buchholz Gas Relay (Bimanual Pick & Bolt)',
      plainSub: 'DEX carries the Buchholz relay in its left gripper, elevates its aerial mast, and bolts the 5° gas-trapping pipe.',
      eeDetail: 'IEEE C57.93: 5° Upward-Sloped Buchholz Relay (arrow → conservator) @ 45 N·m',
      workBase: { pos: { x: 0.16, y: 0, z: -1.56 }, yaw: 0, mastHeightM: 3.12 },
      leftGripOffset: { x: 0.18, y: 0.04, z: 0.0 },
      rightTool: 'M16_TORQUE_WRENCH',
      rightTarget: { x: -0.02, y: 2.68, z: -0.04 },
      rightAxis: { x: 0.22, y: -0.55, z: 0.8 },
      rightStatus: 'DRIVING',
      jointId: 'buchholz_flange',
      torqueNm: 45,
      dwellSec: 0.42,
      actionLabel: 'Bolting 5° Buchholz gas relay pipe flange (45 N·m)',
    });

    this.enqueueDexBimanualInstall({
      compId: 'silica_breather',
      phase: 'PHASE_3_RADIATORS_CONSERVATOR',
      focus: 'FOCUS_CENTER_CLOSE',
      plainTitle: 'Mounting Indicating Silica-Gel Desiccant Breather',
      plainSub: 'DEX carries the desiccant breather from the laydown shelf and mounts it onto the conservator vent pipe.',
      eeDetail: 'IEEE C57.93: Indicating Silica-Gel Breather keeping headspace dry during thermal breathing',
      workBase: { pos: { x: 1.66, y: 0, z: -1.56 }, yaw: -0.58, mastHeightM: 2.18 },
      leftGripOffset: { x: 0.04, y: -0.1, z: 0.0 },
      rightTool: 'M16_TORQUE_WRENCH',
      rightTarget: { x: 0.96, y: 2.1, z: -0.66 },
      rightAxis: { x: -0.55, y: -0.25, z: 0.8 },
      rightStatus: 'DRIVING',
      dwellSec: 0.35,
      actionLabel: 'Securing silica-gel desiccant breather coupling',
      onSeated: (s) => {
        s.logEvent('DRESS', 'Conservator, 5°-sloped Buchholz relay & silica breather seated.', 'ok');
      },
    });

    (['rad_nw', 'rad_ne', 'rad_sw', 'rad_se'] as const).forEach((radId, rIdx) => {
      const spec = COMPONENT_MAP[radId];
      const isNorth = rIdx < 2;
      const signZ = isNorth ? -1 : 1;
      // Offset DEX base so its RIGHT shoulder (offset -0.27*signZ in X) aligns directly in front of the flange!
      const standX = spec.installedPose.pos.x + (isNorth ? 0.24 : -0.24);
      const standZ = signZ * 1.78;
      const topJ = this.joints[`${radId}_flange_top`];
      const botJ = this.joints[`${radId}_flange_bot`];
      const yawToFlange = isNorth ? 0 : Math.PI;
      this.enqueueAtlasPickAndPlace({
        compId: radId,
        phase: 'PHASE_3_RADIATORS_CONSERVATOR',
        focus: 'FOCUS_CENTER_PAD',
        plainTitle: `Mounting External Oil Radiator ${rIdx + 1} of 4 (140 kg)`,
        plainSub: 'ATLAS hoists & holds the finned cooler flush against the wall flanges while DEX star-torques upper & lower M16 bolts.',
        eeDetail: `IEEE C57.93 Dress-Out: ${spec.label} → 16× M16 Class 8.8 @ 65 N·m (DN80 butterfly valves)`,
        tool: 'RADIATOR_SPREADER',
        stagedPickDropY: 0.92,
        installedPickDropY: 0.92,
        transitY: 3.45,
        dexBolts: [
          {
            base: { pos: { x: standX, y: 0, z: standZ }, yaw: yawToFlange, mastHeightM: 2.02 },
            tool: 'M16_TORQUE_WRENCH',
            targetPos: { x: topJ.worldPos.x, y: topJ.worldPos.y, z: topJ.worldPos.z + signZ * 0.14 },
            axis: { x: 0, y: 0, z: -signZ },
            jointId: topJ.id,
            torqueNm: 65,
            dwellSec: 0.34,
            actionLabel: `Torquing ${radId.toUpperCase()} upper DN80 flange (65 N·m)`,
          },
          {
            base: { pos: { x: standX, y: 0, z: standZ }, yaw: yawToFlange, mastHeightM: 0.84 },
            tool: 'M16_TORQUE_WRENCH',
            targetPos: { x: botJ.worldPos.x, y: botJ.worldPos.y, z: botJ.worldPos.z + signZ * 0.14 },
            axis: { x: 0, y: 0, z: -signZ },
            jointId: botJ.id,
            torqueNm: 65,
            dwellSec: 0.34,
            actionLabel: `Torquing ${radId.toUpperCase()} lower DN80 flange (65 N·m)`,
          },
        ],
        onSeated: (s) => {
          if (rIdx === 3) {
            s.switchgear.radiatorValvesOpenFrac = 1.0;
            s.logEvent('DRESS', 'All 4×140 kg oil radiators mounted & DN80 butterfly valves rotated OPEN.', 'ok');
          }
        },
      });
    });

    // -----------------------------------------------------------------------
    // PHASE 4: ZERO-CANTILEVER 15 kV PORCELAIN HV BUSHINGS + LV + ARRESTERS
    // -----------------------------------------------------------------------
    (['hv_bushing_h1', 'hv_bushing_h2', 'hv_bushing_h3'] as const).forEach((bId, bIdx) => {
      const spec = COMPONENT_MAP[bId];
      const bZ = TX_HV_BUSHING_Z[bIdx];
      const isRecoveryTilt = this.mode === 'FULL_RECOVERY' && bId === 'hv_bushing_h2';
      this.enqueueAtlasPickAndPlace({
        compId: bId,
        phase: 'PHASE_4_BUSHINGS_ARRESTERS',
        focus: 'FOCUS_CENTER_CLOSE',
        plainTitle: `Setting 15 kV Porcelain Bushing H${bIdx + 1} & Pulling Copper Draw-Lead`,
        plainSub: 'Glazed porcelain cracks if tilted — ATLAS lowers it dead-vertical while DEX pulls the draw-lead & bolts the turret.',
        eeDetail: `IEEE C57.93: ${spec.label} · Zero-Cantilever Hoist (≤ 2.0°) + Hollow-Stem Draw-Lead + 6× M12 @ 35 N·m`,
        tool: 'BUSHING_VERTICAL_SLING',
        stagedPickDropY: 0.58,
        installedPickDropY: 0.58,
        transitY: 4.35,
        h2SwayRecovery: isRecoveryTilt,
        drawLeadDexBase: { pos: { x: -1.86, y: 0, z: bZ + 0.12 }, yaw: Math.PI / 2, mastHeightM: 3.22 },
        dexBolts: [
          {
            base: { pos: { x: -1.86, y: 0, z: bZ + 0.12 }, yaw: Math.PI / 2, mastHeightM: 3.06 },
            tool: 'M16_TORQUE_WRENCH',
            targetPos: { x: TX_HV_BUSHING_X - 0.12, y: TX_TURRET_TOP_Y + 0.05, z: bZ },
            axis: { x: 0.65, y: -0.76, z: 0 },
            jointId: `${bId}_flange`,
            torqueNm: 35,
            dwellSec: 0.4,
            actionLabel: `Torquing H${bIdx + 1} turret flange (6×M12 @ 35 N·m)`,
          },
        ],
      });
    });

    // 4B: 4× 2,000 A LV Copper-Spade Bushings (DEX Bimanual Pick & Bolt — shoulder-level mast clear of roof overhang!)
    (['lv_bushing_x1', 'lv_bushing_x2', 'lv_bushing_x3', 'lv_bushing_x0'] as const).forEach((id, i) => {
      const zVal = TX_LV_BUSHING_Z[i];
      const isNorthSide = i < 2;
      const workBase: DexBasePose = isNorthSide
        ? { pos: { x: 1.98, y: 0, z: -1.24 }, yaw: -0.45, mastHeightM: 1.66 }
        : { pos: { x: 1.98, y: 0, z: 1.24 }, yaw: Math.PI + 0.45, mastHeightM: 1.66 };
      this.enqueueDexBimanualInstall({
        compId: id,
        phase: 'PHASE_4_BUSHINGS_ARRESTERS',
        focus: 'FOCUS_LV_BUSWAY',
        plainTitle: `Mounting 2,000 A Copper LV Bushing ${id.slice(-2).toUpperCase()} (${i + 1} of 4)`,
        plainSub: 'DEX carries the heavy copper spade bushing from the laydown shelf, seats it in the LV throat, and torques the flange.',
        eeDetail: `NEC 250.30 LV Secondary Throat: Bimanual pick & mount ${id.slice(-2).toUpperCase()} (2,000 A @ 35 N·m)`,
        workBase,
        leftGripOffset: isNorthSide ? { x: 0.16, y: 0.0, z: 0.0 } : { x: -0.02, y: 0.0, z: 0.0 },
        rightTool: 'M16_TORQUE_WRENCH',
        rightTarget: isNorthSide
          ? { x: 1.18, y: TX_LV_THROAT_Y, z: zVal }
          : { x: 1.4, y: TX_LV_THROAT_Y, z: zVal },
        rightAxis: isNorthSide
          ? { x: -0.55, y: -0.18, z: 0.81 }
          : { x: -0.58, y: -0.18, z: -0.79 },
        rightStatus: 'DRIVING',
        dwellSec: 0.34,
        actionLabel: `Mounting & bolting LV bushing ${id.slice(-2).toUpperCase()}`,
        onSeated: (s) => {
          if (i === 3) {
            s.switchgear.x0NeutralBonded = true;
          }
        },
      });
    });

    // 4C: 3× 12 kV MCOV Station Surge Arresters (DEX Bimanual Pick & Bolt onto West Wall Brackets!)
    (['arrester_a', 'arrester_b', 'arrester_c'] as const).forEach((id, i) => {
      const zVal = TX_HV_BUSHING_Z[i];
      this.enqueueDexBimanualInstall({
        compId: id,
        phase: 'PHASE_4_BUSHINGS_ARRESTERS',
        focus: 'FOCUS_CENTER_CLOSE',
        plainTitle: `Mounting Phase ${['A', 'B', 'C'][i]} 12 kV Surge Arrester (${i + 1} of 3)`,
        plainSub: 'DEX carries the polymer surge arrester from the shelf and bolts it onto the cantilevered West tank bracket.',
        eeDetail: `IEEE C62.11 Lightning Protection: Phase ${['A', 'B', 'C'][i]} 12 kV MCOV Station Surge Arrester`,
        workBase: { pos: { x: -2.08, y: 0, z: zVal }, yaw: Math.PI / 2, mastHeightM: 2.94 },
        leftGripOffset: { x: 0.0, y: 0.2, z: -0.04 },
        rightTool: 'M16_TORQUE_WRENCH',
        rightTarget: { x: -1.28, y: 2.34, z: zVal + 0.02 },
        rightAxis: { x: 0.82, y: -0.5, z: -0.28 },
        rightStatus: 'DRIVING',
        dwellSec: 0.32,
        actionLabel: `Bolting Phase ${['A', 'B', 'C'][i]} surge arrester to West bracket`,
        onSeated: (s) => {
          if (i === 2) {
            s.switchgear.arrestersConnected = true;
            s.logEvent('DRESS', '3× 15 kV HV bushings, 4× 2,000 A LV bushings, X0 neutral & 3 surge arresters installed.', 'ok');
          }
        },
      });
    });

    // -----------------------------------------------------------------------
    // PHASE 5: H-FRAME GANTRY, OVERHEAD ACSR, PPGs (GROUND-FIRST!) & LV BUSWAY
    // -----------------------------------------------------------------------
    this.enqueueAtlasPickAndPlace({
      compId: 'gantry_col_n',
      phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Erecting North 4.5 m Galvanized Steel HV Gantry Column',
      plainSub: 'ATLAS hoists the 105 kg steel column off the rear pipe rack, rotates it vertical, and seats it on the anchor pier.',
      eeDetail: 'RUS 1724E-300 / NESC Rule 232: 4.50 m North H-Frame Gantry Column on concrete curb pier',
      tool: 'GANTRY_CLAMP',
      stagedPickDropY: 0.14,
      installedPickDropY: 1.45,
      transitY: 4.45,
    });
    this.enqueueAtlasPickAndPlace({
      compId: 'gantry_col_s',
      phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Erecting South 4.5 m Galvanized Steel HV Gantry Column',
      plainSub: 'ATLAS lifts the second 4.5 m steel column vertical and seats it squarely onto the South anchor pier.',
      eeDetail: 'RUS 1724E-300 / NESC Rule 232: 4.50 m South H-Frame Gantry Column',
      tool: 'GANTRY_CLAMP',
      stagedPickDropY: 0.14,
      installedPickDropY: 1.45,
      transitY: 4.45,
    });
    this.enqueueAtlasPickAndPlace({
      compId: 'gantry_crossarm_goab',
      phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Setting H-Frame Crossarm & 3-Pole 15 kV GOAB Air-Break Switch',
      plainSub: 'ATLAS lifts the 100 kg crossarm & 3-pole copper knife switch atop the columns with blades locked wide OPEN.',
      eeDetail: 'RUS 1724E-300: 750 mm Phase-Phase spacing · 15 kV 3-Pole Gang-Operated Air-Break Switch (OPEN)',
      tool: 'GANTRY_CLAMP',
      stagedPickDropY: 0.25,
      installedPickDropY: 0.25,
      transitY: 5.15,
      onSeated: (s) => {
        s.switchgear.goabBladeClosedFrac = 0;
        s.logEvent('GANTRY', '4.5 m steel H-frame & 3-pole 15 kV GOAB erected (blades locked OPEN).', 'ok');
      },
    });

    // 5B: ATLAS strings the 3 Overhead 1/0 AWG ACSR Catenary Spans from West Portal -> Gantry!
    (['a', 'b', 'c'] as const).forEach((ph, idx) => {
      const pIdx = idx as 0 | 1 | 2;
      const spanId = `hv_acsr_span_${ph}`;
      const startPt = evaluateAcsrCatenaryPoint(pIdx, 0.18);
      const endPt = evaluateAcsrCatenaryPoint(pIdx, 0.96);
      let stage: 'TO_WEST' | 'PULL_EAST' = 'TO_WEST';
      this.tasks.push({
        phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
        station: 'CENTER_TX',
        focus: 'FOCUS_GANTRY_HV',
        plainTitle: `Stringing Overhead 13.8 kV Phase ${ph.toUpperCase()} Conductor (1/0 ACSR)`,
        plainSub: 'ATLAS pulls the overhead aluminum-steel wire from the West portal to the gantry strain insulator (15.7 cm sag).',
        eeDetail: `RUS 1724E-300: Stringing 1/0 AWG ACSR Phase ${ph.toUpperCase()} span across 5.75 m bay`,
        onEnter: (s) => {
          stage = 'TO_WEST';
          s.atlasTool = 'GANTRY_CLAMP';
          s.atlasAction = `Stringing 1/0 AWG ACSR Phase ${ph.toUpperCase()} overhead span`;
        },
        step: (s) => {
          if (stage === 'TO_WEST') {
            if (s.commandAtlasTcp(startPt, 4.2)) stage = 'PULL_EAST';
            return false;
          }
          if (s.commandAtlasTcp(endPt, 3.8)) {
            s.recordVerifiedContact(s.atlasState.tcpPose.pos, endPt);
            s.physics.setComponentPose(spanId, COMPONENT_MAP[spanId].installedPose, 'TORQUED');
            return true;
          }
          return false;
        },
      });
    });

    // 5C: VOLT-TECH installs ASTM F855 Personal Protective Grounds via orange FRP Shotgun Stick (GROUND-FIRST, THEN A->B->C!)
    this.enqueueVoltStickOp({
      phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
      station: 'CENTER_TX',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Hanging Personal Protective Grounds (1/4): Master Ground Stud FIRST!',
      plainSub: 'ASTM F855 golden rule: VOLT-TECH clamps the master ground stud onto the earth grid before touching any wire.',
      eeDetail: 'ASTM F855 PPG Sequence Step 1: Master Ground Stud Clamp FIRST (zero induction hazard)',
      basePos: { x: -4.15, y: 0, z: -0.95 },
      baseYaw: Math.PI / 2,
      stickTool: 'PPG_SHOTGUN_STICK',
      targetPos: PPG_GROUND_STUD_POS,
      dwellSec: 0.42,
      actionLabel: 'Clamping ASTM F855 master ground stud FIRST',
      onDone: (s) => s.attachPpgGround(),
      keepStickExtended: true,
    });
    ([0, 1, 2] as const).forEach((p) => {
      const phLbl = ['A', 'B', 'C'][p];
      this.enqueueVoltStickOp({
        phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
        station: 'CENTER_TX',
        focus: 'FOCUS_GANTRY_HV',
        plainTitle: `Hanging Personal Protective Grounds (${p + 2}/4): Clamping Phase ${phLbl}`,
        plainSub: `VOLT-TECH telescopes its orange fiberglass shotgun stick right onto overhead Phase ${phLbl} and locks the safety clamp.`,
        eeDetail: `ASTM F855 PPG Sequence Step ${p + 2}: Clamp overhead Phase ${phLbl} conductor to ground grid`,
        basePos: { x: -3.55, y: 0, z: HV_PHASE_Z[p] + 0.55 },
        baseYaw: 0,
        stickTool: 'PPG_SHOTGUN_STICK',
        targetPos: PPG_LINE_CLAMP_POSITIONS[p],
        dwellSec: 0.36,
        actionLabel: `Clamping PPG jumper onto overhead Phase ${phLbl}`,
        keepStickExtended: p < 2,
        onDone: (s) => {
          s.attachPpgPhase(p);
          if (p === 2) s.voltCarryPpg = false;
        },
      });
    });

    // 5D: DEX elevates its 3-stage mast to 3.25 m and physically 12-Ton Crimps all 3 HV Droppers horizontally at cap height!
    (['a', 'b', 'c'] as const).forEach((ph, i) => {
      const bZ = TX_HV_BUSHING_Z[i];
      const capPt: Vec3 = { x: TX_HV_BUSHING_X - 0.04, y: TX_HV_CAP_Y + 0.06, z: bZ };
      this.enqueueDexContactOp({
        phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
        focus: 'FOCUS_CENTER_CLOSE',
        plainTitle: `12-Ton Hydraulic Crimping Phase ${ph.toUpperCase()} Dropper onto H${i + 1}`,
        plainSub: 'No solder on real high-voltage lines! DEX elevates its mast and crushes the compression lug directly on the brass cap.',
        eeDetail: `NEC 110.14: 12-Ton Hex-Die Hydraulic Crimp on H${i + 1} NEMA 4-Hole Terminal Pad`,
        workBase: { pos: { x: -1.82, y: 0, z: bZ + 0.24 }, yaw: Math.PI / 2, mastHeightM: 3.25 },
        tool: 'HYDRAULIC_12T_CRIMPER',
        targetPos: capPt,
        axis: { x: 0.99, y: 0.14, z: 0 },
        statusMode: 'CRIMPING',
        dwellSec: 0.44,
        actionLabel: `12-ton hydraulic crimping H${i + 1} terminal lug`,
        activeCompId: `hv_bushing_h${i + 1}`,
        onDone: (s) => {
          const dId = `hv_dropper_${ph}`;
          s.physics.setComponentPose(dId, COMPONENT_MAP[dId].installedPose, 'TORQUED');
          s.joints[`hv_crimp_lug_${ph}`].seated = true;
          s.joints[`hv_crimp_lug_${ph}`].torqueNm = 45;
          if (i === 2) {
            s.logEvent('HV-WIRE', '13.8 kV 1/0 ACSR spans strung, PPGs clamped (Ground→A,B,C), 12-ton lugs crimped.', 'ok');
          }
        },
      });
    });

    // 5E: DEX Bimanually Picks, Places & Torques all 4× 2,000 A Copper Expansion Shunts (shoulder-level mast clear of roof!)
    (['a', 'b', 'c', 'n'] as const).forEach((ph, idx) => {
      const zVal = TX_LV_BUSHING_Z[idx];
      const isNorthSide = idx < 2;
      const workBase: DexBasePose = isNorthSide
        ? { pos: { x: 1.98, y: 0, z: -1.24 }, yaw: -0.38, mastHeightM: 1.66 }
        : { pos: { x: 1.98, y: 0, z: 1.24 }, yaw: Math.PI + 0.38, mastHeightM: 1.66 };
      const isBadPhaseB = this.mode === 'FULL_RECOVERY' && ph === 'b';
      this.enqueueDexBimanualInstall({
        compId: `lv_shunt_${ph}`,
        phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
        focus: 'FOCUS_LV_BUSWAY',
        plainTitle: `Bolting 2,000 A Copper Bus Shunt Phase ${ph.toUpperCase()} (Belleville Washers)`,
        plainSub: 'DEX carries the laminated copper shunt from the shelf, holds it across the bus gap, and torques Belleville bolts to 54 N·m.',
        eeDetail: `NEC 110.14(D) / NEMA 4-Hole Belleville Bus Joint Phase ${ph.toUpperCase()} (54 N·m)`,
        workBase,
        leftGripOffset: isNorthSide ? { x: 0.16, y: 0.0, z: 0.0 } : { x: -0.06, y: 0.0, z: 0.0 },
        rightTool: 'BELLEVILLE_DRIVER',
        rightTarget: isNorthSide
          ? { x: 1.38, y: TX_LV_THROAT_Y + 0.02, z: zVal }
          : { x: 1.62, y: TX_LV_THROAT_Y + 0.02, z: zVal },
        rightAxis: isNorthSide
          ? { x: -0.45, y: -0.18, z: 0.87 }
          : { x: -0.42, y: -0.18, z: -0.89 },
        rightStatus: 'DRIVING',
        jointId: `belleville_lv_${ph}`,
        torqueNm: isBadPhaseB ? 13.5 : 54.0,
        dwellSec: 0.42,
        dropBoltAtMid: isBadPhaseB,
        actionLabel: `Torquing LV Phase ${ph.toUpperCase()} Belleville bus joint (54 N·m)`,
        onSeated: (s) => {
          if (idx === 3) {
            if (s.swappedPhaseWiring) {
              s.logEvent('WARN', 'Ablation: LV Phase X1 / X2 bus shunts deliberately transposed (C-B-A reverse sequence)!', 'warn');
            } else {
              s.logEvent('LV-BUS', '2,000 A 480Y/277 V laminated copper bus shunts bolted with Belleville washers.', 'ok');
            }
          }
        },
      });
    });

    // -----------------------------------------------------------------------
    // PHASE 6: ATLAS RETREATS + DEX COUPLES VACUUM/OIL RIG (< 1 TORR -> 100% MOG)
    // -----------------------------------------------------------------------
    this.enqueueDexContactOp({
      phase: 'PHASE_6_VACUUM_OIL_FILL',
      focus: 'FOCUS_CENTER_PAD',
      plainTitle:
        this.mode === 'SKIPPED_VACUUM_OIL_FAIL'
          ? 'Ablation: Pouring Oil Without Vacuum (Trapping Air Bubbles!)'
          : 'Pulling Deep Vacuum (< 1 Torr) & Bottom-Filling 1,350 L Mineral Oil',
      plainSub:
        this.mode === 'SKIPPED_VACUUM_OIL_FAIL'
          ? 'Skipping vacuum traps air bubbles inside paper insulation — oil dielectric strength will collapse!'
          : 'ATLAS parks outside the Arc-Flash ring while DEX couples the vacuum rig — watch the MOG needle sweep to 100%!',
      eeDetail:
        this.mode === 'SKIPPED_VACUUM_OIL_FAIL'
          ? 'SKIPPED_VACUUM Ablation: Atmospheric fill (760 Torr) → ASTM D877 will drop to ~16 kV!'
          : 'IEEE C57.93 §4.7: Evacuate ≤ 1.0 Torr (hold) → Bottom-Up ASTM D3487 Oil Fill → Bleed Turrets',
      workBase: { pos: { x: 1.88, y: 0, z: -0.78 }, yaw: -Math.PI / 2, mastHeightM: 0.88 },
      tool: 'VACUUM_OIL_COUPLER',
      targetPos: { x: 1.08, y: 0.72, z: -0.58 },
      axis: { x: -0.95, y: -0.25, z: 0.2 },
      statusMode: 'DRIVING',
      dwellSec: 4.8,
      actionLabel:
        this.mode === 'SKIPPED_VACUUM_OIL_FAIL'
          ? 'Atmospheric oil pour (NO VACUUM!)'
          : 'Pulling 0.62 Torr vacuum & bottom-filling 1,350 L mineral oil',
      activeCompId: 'tx_panel_east',
      onContactTick: (s, u) => {
        // Simultaneously stow & retreat ATLAS outside the 3.5 m Arc-Flash Boundary!
        s.atlasTargetBasePos = { ...ATLAS_RETREAT_POS };
        s.atlasTargetBaseYaw = Math.PI;
        s.atlasCmdTcp = { x: ATLAS_RETREAT_POS.x, y: 3.05, z: ATLAS_RETREAT_POS.z - 1.15 };
        s.atlasAction = 'Retreated outside 3.5 m Arc-Flash Boundary';
        if (s.mode === 'SKIPPED_VACUUM_OIL_FAIL') {
          s.switchgear.vacuumPressureTorr = 760;
          s.switchgear.vacuumHoldPassed = false;
          s.switchgear.oilFillFrac = clamp(u / 0.88, 0, 1);
          s.switchgear.airBleedDone = false;
        } else if (u < 0.36) {
          const k = u / 0.36;
          s.switchgear.vacuumPressureTorr = Number((760 * Math.pow(0.0008, k)).toFixed(2));
        } else if (u < 0.48) {
          s.switchgear.vacuumPressureTorr = 0.62;
          s.switchgear.vacuumHoldPassed = true;
        } else {
          s.switchgear.vacuumPressureTorr = 0.62;
          s.switchgear.vacuumHoldPassed = true;
          s.switchgear.oilFillFrac = clamp((u - 0.48) / 0.45, 0, 1);
          if (u > 0.92) s.switchgear.airBleedDone = true;
        }
      },
      onDone: (s) => {
        s.switchgear.oilFillFrac = 1.0;
        if (s.mode !== 'SKIPPED_VACUUM_OIL_FAIL') {
          s.switchgear.vacuumPressureTorr = 0.62;
          s.switchgear.vacuumHoldPassed = true;
          s.switchgear.airBleedDone = true;
          s.logEvent('OIL-FILL', '0.62 Torr vacuum leak hold PASS; 1,350 L ASTM D3487 oil filled & turrets bled.', 'ok');
        } else {
          s.logEvent('WARN', 'Ablation: Oil filled atmospherically at 760 Torr without vacuum degassing.', 'warn');
        }
        s.dexTargetBase = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
        s.dexActionR = 'Retreating outside 3.5 m Arc-Flash Boundary';
        s.dexActionL = 'Standby outside Arc-Flash Boundary';
      },
    });

    // -----------------------------------------------------------------------
    // PHASE 7: 6-GATE ANSI/NETA ATS-2025 COMMISSIONING (PHYSICAL PROBES + RECOVERY!)
    // -----------------------------------------------------------------------
    {
      let sub:
        | 'DRIVE_VOLT'
        | 'CLIP_PROBE'
        | 'G1'
        | 'G2'
        | 'G3'
        | 'G3_DEX_DRIVE'
        | 'G3_DEX_REACH'
        | 'G3_DEX_TORQUE'
        | 'G3_DEX_RETREAT'
        | 'G4'
        | 'G4_DETC_TURN'
        | 'G5'
        | 'G6' = 'DRIVE_VOLT';
      let timer = 0;
      const voltNetaBase: Vec3 = { x: -2.05, y: 0, z: 0.45 };
      const voltNetaYaw = Math.PI / 2;
      const dexFixBase: DexBasePose = { pos: { x: 1.98, y: 0, z: -1.24 }, yaw: -0.38, mastHeightM: 1.66 };
      const fixPos: Vec3 = { x: 1.38, y: TX_LV_THROAT_Y + 0.02, z: TX_LV_BUSHING_Z[1] };
      const fixAxis: Vec3 = { x: -0.45, y: -0.18, z: 0.87 };

      this.tasks.push({
        phase: 'PHASE_7_NETA_COMMISSIONING',
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_NETA',
        plainTitle: 'Running 6 Electrical Safety & Quality Tests Before Power-On',
        plainSub: 'VOLT-TECH clips NETA leads onto the transformer and tests grounding, 2.5 kV insulation, DLRO, TTR, oil & relays.',
        eeDetail: 'ANSI/NETA ATS-2025 §7.2.2: Arresters lifted for 2.5 kV Megger/TTR, then restored!',
        onEnter: (s) => {
          sub = 'DRIVE_VOLT';
          timer = 0;
          s.voltTargetBasePos = { ...voltNetaBase };
          s.voltTargetBaseYaw = voltNetaYaw;
          s.voltArmTool = 'NETA_PROBE_CLAMP';
          s.switchgear.arrestersConnected = false;
          s.voltAction = 'Driving to West panel for 6-Gate ANSI/NETA ATS-2025 test suite';
        },
        step: (s, dt) => {
          const el = s.latestElec;
          if (sub === 'DRIVE_VOLT') {
            s.releaseVoltArm();
            if (s.isVoltBaseAt(voltNetaBase, voltNetaYaw)) sub = 'CLIP_PROBE';
            return false;
          }
          if (sub === 'CLIP_PROBE') {
            if (s.commandVoltArm(DETC_WHEEL_POS)) {
              s.recordVerifiedContact(s.voltState.armTipPos, DETC_WHEEL_POS);
              s.voltNetaLeads = true;
              s.netaGates[0].status = 'RUNNING';
              timer = 0;
              sub = 'G1';
            }
            return false;
          }
          if (sub === 'G1') {
            s.commandVoltArm(DETC_WHEEL_POS);
            timer += dt;
            if (timer >= 0.75) {
              const ok = el.groundResistanceOhm <= 5.0;
              s.netaGates[0].measuredText = `${el.groundResistanceOhm.toFixed(1)} Ω (${el.projectedTouchVolts} V touch)`;
              s.netaGates[0].status = ok ? 'PASS' : 'FAIL';
              if (!ok) {
                s.haltMission(`GROUND_GRID_FAIL: R_g = ${el.groundResistanceOhm} Ω (> 5.0 Ω limit) — lethal ${el.projectedTouchVolts} V touch hazard!`);
                return true;
              }
              s.logEvent('NETA-1', `Gate 1 PASS: IEEE 80 ground resistance R_g = ${el.groundResistanceOhm} Ω.`, 'ok');
              s.netaGates[1].status = 'RUNNING';
              timer = 0;
              sub = 'G2';
            }
            return false;
          }
          if (sub === 'G2') {
            timer += dt;
            if (timer >= 0.75) {
              const ok = el.insulationResistanceMohm >= 1000 && el.polarizationIndex >= 2.0;
              s.netaGates[1].measuredText = `${el.insulationResistanceMohm} MΩ · PI ${el.polarizationIndex.toFixed(2)}`;
              s.netaGates[1].status = ok ? 'PASS' : 'FAIL';
              if (!ok) {
                s.netaGates[4].measuredText = `${el.oilDielectricKv.toFixed(1)} kV · PF ${el.oilPowerFactorPct.toFixed(2)}%`;
                s.netaGates[4].status = 'FAIL';
                s.haltMission(`OIL_DIELECTRIC_FAIL: Wet/aerated oil! PI = ${el.polarizationIndex.toFixed(2)} (< 2.0) & ASTM D877 = ${el.oilDielectricKv.toFixed(1)} kV (< 30 kV)!`);
                return true;
              }
              s.logEvent('NETA-2', `Gate 2 PASS: 2,500 V Megger IR = ${el.insulationResistanceMohm} MΩ, PI = ${el.polarizationIndex}.`, 'ok');
              s.netaGates[2].status = 'RUNNING';
              timer = 0;
              sub = 'G3';
            }
            return false;
          }
          if (sub === 'G3') {
            timer += dt;
            if (timer >= 0.75) {
              const badBolt = s.joints['belleville_lv_b'];
              if (badBolt.contactMicroOhm > 50 && s.mode === 'FULL_RECOVERY') {
                s.netaGates[2].status = 'RECOVERING';
                s.netaGates[2].measuredText = `${Math.round(badBolt.contactMicroOhm)} µΩ (Phase B loose!)`;
                s.physics.setFaultHighlighted('lv_shunt_b', true);
                s.currentFocus = 'FOCUS_LV_BUSWAY';
                s.plainTitle = 'Fault Caught by NETA Gate 3: Loose Phase-B Copper Bus Bolt!';
                s.plainSub = 'DLRO measured ~1,950 µΩ on Phase B — DEX drives back to physically re-torque the Belleville bolt to 54 N·m.';
                s.dexToolR = 'BELLEVILLE_DRIVER';
                s.dexTargetBase = { ...dexFixBase };
                s.dexActionR = 'FAULT RECOVERY: Driving to Phase-B LV shunt to re-torque 54 N·m';
                s.logEvent('RECOVER', `NETA Gate 3 DLRO caught loose Phase-B bus joint (${Math.round(badBolt.contactMicroOhm)} µΩ) — dispatching DEX-MECH.`, 'warn');
                sub = 'G3_DEX_DRIVE';
              } else {
                s.netaGates[2].measuredText = `${Math.round(el.dlroMaxMicroOhm)} µΩ max · 0.4% Δ`;
                s.netaGates[2].status = 'PASS';
                s.logEvent('NETA-3', `Gate 3 PASS: 10 A DLRO max bus joint ${Math.round(el.dlroMaxMicroOhm)} µΩ.`, 'ok');
                s.netaGates[3].status = 'RUNNING';
                timer = 0;
                sub = 'G4';
              }
            }
            return false;
          }
          if (sub === 'G3_DEX_DRIVE') {
            if (s.isDexBaseAt(dexFixBase)) sub = 'G3_DEX_REACH';
            return false;
          }
          if (sub === 'G3_DEX_REACH') {
            if (s.commandDexArm('RIGHT', fixPos, fixAxis)) {
              s.recordVerifiedContact(s.dexState.arms.RIGHT.tcpPose.pos, fixPos);
              timer = 0;
              sub = 'G3_DEX_TORQUE';
            }
            return false;
          }
          if (sub === 'G3_DEX_TORQUE') {
            s.commandDexArm('RIGHT', fixPos, fixAxis);
            s.dexStatusR = 'DRIVING';
            timer += dt;
            if (timer >= 0.6) {
              s.joints['belleville_lv_b'].torqueNm = 54.0;
              s.joints['belleville_lv_b'].contactMicroOhm = 16;
              s.physics.setFaultHighlighted('lv_shunt_b', false);
              s.netaGates[2].measuredText = '16 µΩ max (Re-torqued!)';
              s.netaGates[2].status = 'PASS';
              s.faultsRecovered++;
              s.releaseDexArm('RIGHT');
              s.dexTargetBase = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
              s.dexActionR = 'Retreating outside 3.5 m Arc-Flash Boundary';
              s.currentFocus = 'FOCUS_CENTER_NETA';
              s.logEvent('RECOVER', 'Phase-B Belleville bolt physically re-torqued to 54 N·m (16 µΩ) → NETA Gate 3 PASS!', 'ok');
              sub = 'G3_DEX_RETREAT';
            }
            return false;
          }
          if (sub === 'G3_DEX_RETREAT') {
            if (Math.hypot(s.dexBase.pos.x, s.dexBase.pos.z) >= 4.0) {
              s.netaGates[3].status = 'RUNNING';
              timer = 0;
              sub = 'G4';
            }
            return false;
          }
          if (sub === 'G4') {
            timer += dt;
            if (timer >= 0.7) {
              if (Math.abs(el.ttrErrorPct) > 0.5 && s.mode === 'FULL_RECOVERY') {
                s.netaGates[3].status = 'RECOVERING';
                s.netaGates[3].measuredText = `${el.ttrMeasuredRatio} (${el.ttrErrorPct > 0 ? '+' : ''}${el.ttrErrorPct}% Tap!)`;
                s.plainTitle = 'Fault Caught by NETA Gate 4: Wrong Tap Position (+2.5%)!';
                s.plainSub = 'Turns Ratio meter caught DETC tap off nominal — VOLT-TECH physically turns the yellow DETC wheel back to NOM (0%).';
                s.logEvent('RECOVER', `NETA Gate 4 TTR caught DETC tap at ${DETC_TAP_LABELS[s.switchgear.detcTapIndex]} (${el.ttrErrorPct}% err) — indexing to NOM.`, 'warn');
                timer = 0;
                sub = 'G4_DETC_TURN';
              } else {
                s.netaGates[3].measuredText = `${el.ttrMeasuredRatio} (${el.ttrErrorPct}% err)`;
                s.netaGates[3].status = 'PASS';
                s.logEvent('NETA-4', `Gate 4 PASS: 3-Phase TTR = ${el.ttrMeasuredRatio} (±0.00% vs nameplate).`, 'ok');
                s.netaGates[4].status = 'RUNNING';
                timer = 0;
                sub = 'G5';
              }
            }
            return false;
          }
          if (sub === 'G4_DETC_TURN') {
            s.commandVoltArm(DETC_WHEEL_POS);
            timer += dt;
            if (timer >= 0.65) {
              s.recordVerifiedContact(s.voltState.armTipPos, DETC_WHEEL_POS);
              s.switchgear.detcTapIndex = 2;
              s.netaGates[3].measuredText = '49.796 (0.00% · NOM Tap)';
              s.netaGates[3].status = 'PASS';
              s.faultsRecovered++;
              s.logEvent('RECOVER', 'DETC wheel physically indexed to NOM (0%) → TTR 49.796 (0.00% err) PASS!', 'ok');
              s.netaGates[4].status = 'RUNNING';
              timer = 0;
              sub = 'G5';
            }
            return false;
          }
          if (sub === 'G5') {
            timer += dt;
            if (timer >= 0.65) {
              const ok = el.oilDielectricKv >= 30.0 && el.oilPowerFactorPct <= 0.5;
              s.netaGates[4].measuredText = `${el.oilDielectricKv.toFixed(1)} kV · PF ${el.oilPowerFactorPct.toFixed(2)}%`;
              s.netaGates[4].status = ok ? 'PASS' : 'FAIL';
              if (!ok) {
                s.haltMission(`OIL_DIELECTRIC_FAIL: ASTM D877 breakdown ${el.oilDielectricKv.toFixed(1)} kV (< 30 kV limit)!`);
                return true;
              }
              s.logEvent('NETA-5', `Gate 5 PASS: Oil ASTM D877 = ${el.oilDielectricKv.toFixed(1)} kV, PF = ${el.oilPowerFactorPct.toFixed(2)}%.`, 'ok');
              s.netaGates[5].status = 'RUNNING';
              timer = 0;
              sub = 'G6';
            }
            return false;
          }
          timer += dt;
          if (timer >= 0.65) {
            s.netaGates[5].measuredText = '42 ms trip · 87T + Buchholz OK';
            s.netaGates[5].status = 'PASS';
            s.logEvent('NETA-6', 'Gate 6 PASS: 87T differential & Buchholz trip circuits verified (42 ms).', 'ok');
            s.voltNetaLeads = false;
            s.releaseVoltArm();
            s.switchgear.arrestersConnected = true;
            return true;
          }
          return false;
        },
      });
    }

    // -----------------------------------------------------------------------
    // PHASE 8: VERIFY CREW OUTSIDE 3.5 m AFB, REMOVE PPGs (LINE-FIRST!) & GEN START
    // -----------------------------------------------------------------------
    this.tasks.push({
      phase: 'PHASE_8_CLEAR_PPG_GEN_START',
      station: 'CENTER_TX',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Verifying Conductive Crew Parked Outside 3.5 m Arc-Flash Ring',
      plainSub: 'No switching begins until both ATLAS-SUB and DEX-MECH are confirmed clear of the IEEE 1584 Arc-Flash Boundary.',
      eeDetail: 'IEEE 1584 Perimeter Gate: ATLAS & DEX radial distance ≥ 4.0 m prior to PPG removal & energization',
      onEnter: (s) => {
        s.atlasTargetBasePos = { ...ATLAS_RETREAT_POS };
        s.atlasTargetBaseYaw = Math.PI;
        s.dexTargetBase = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
      },
      step: (s) =>
        Math.hypot(s.atlasBasePos.x, s.atlasBasePos.z) >= 4.2 &&
        Math.hypot(s.dexBase.pos.x, s.dexBase.pos.z) >= 4.2,
    });

    // Remove PPG Phase Clamps C -> B -> A FIRST, then Ground Stud LAST!
    ([2, 1, 0] as const).forEach((p, idx) => {
      const phLbl = ['A', 'B', 'C'][p];
      this.enqueueVoltStickOp({
        phase: 'PHASE_8_CLEAR_PPG_GEN_START',
        station: 'CENTER_TX',
        focus: 'FOCUS_GANTRY_HV',
        plainTitle: `Removing Protective Grounds (${idx + 1}/4): Pulling Phase ${phLbl} Clamp First`,
        plainSub: `ASTM F855 removal rule: VOLT-TECH pulls overhead Phase ${phLbl} off with its fiberglass shotgun stick before touching ground.`,
        eeDetail: `ASTM F855 Removal Step ${idx + 1}: Line-End Phase ${phLbl} detached while master ground remains bonded`,
        basePos: { x: -3.55, y: 0, z: HV_PHASE_Z[p] + 0.55 },
        baseYaw: 0,
        stickTool: 'PPG_SHOTGUN_STICK',
        targetPos: PPG_LINE_CLAMP_POSITIONS[p],
        dwellSec: 0.34,
        actionLabel: `Removing PPG line clamp from Phase ${phLbl}`,
        keepStickExtended: true,
        onDone: (s) => s.removePpgPhase(p),
      });
    });

    this.enqueueVoltStickOp({
      phase: 'PHASE_8_CLEAR_PPG_GEN_START',
      station: 'CENTER_TX',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Removing Protective Grounds (4/4): Master Ground Stud LAST',
      plainSub: 'With all three overhead wires clear, VOLT-TECH disconnects the master ground stud last.',
      eeDetail: 'ASTM F855 Removal Step 4: Ground-End Master Stud detached LAST → 0 order violations',
      basePos: { x: -4.15, y: 0, z: -0.95 },
      baseYaw: Math.PI / 2,
      stickTool: 'PPG_SHOTGUN_STICK',
      targetPos: PPG_GROUND_STUD_POS,
      dwellSec: 0.38,
      actionLabel: 'Removing master ground stud LAST',
      onDone: (s) => {
        s.removePpgGround();
        s.voltCarryPpg = true;
      },
    });

    // 8B: Remove West LOTO Padlock & Start West 13.8 kV Prime Diesel Generator!
    this.enqueueVoltArmOp({
      phase: 'PHASE_8_CLEAR_PPG_GEN_START',
      station: 'WEST_GEN',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Unlocking West 15 kV Breaker & Racking In (OPEN)',
      plainSub: 'VOLT-TECH drives to the West generator, removes red LOTO lock #1, and racks the 15 kV breaker in (still OPEN).',
      eeDetail: 'Live Switching Window OPEN: Remove West LOTO #1 → Rack In 15 kV VCB (OPEN)',
      basePos: { x: -7.12, y: 0, z: 1.35 },
      baseYaw: -Math.PI / 2,
      armTool: 'LOTO_HAND',
      targetPos: WEST_GEN_BREAKER_POS,
      dwellSec: 0.75,
      actionLabel: 'Removing West LOTO lock & racking in 15 kV VCB',
      onContact: (s, u) => {
        s.liveSwitchingWindow = true;
        if (u > 0.55 && s.switchgear.westLotoLocked) {
          s.switchgear.westLotoLocked = false;
          s.voltCarryWestLock = true;
          s.switchgear.westBreakerRackedIn = true;
          s.logEvent('LOTO', 'West Generator LOTO padlock removed; 15 kV VCB racked in (still OPEN).', 'info');
        }
      },
    });

    this.enqueueVoltArmOp({
      phase: 'PHASE_8_CLEAR_PPG_GEN_START',
      station: 'WEST_GEN',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Cranking 13.8 kV Prime Diesel Generator to 1,800 RPM / 60 Hz',
      plainSub: 'VOLT-TECH presses START on the EMCP control panel and ramps the prime diesel generator to 13.80 kV.',
      eeDetail: 'EMCP Start: Ramp Cat/Cummins MV Genset 0 → 1,800 RPM · 60.00 Hz · 13.80 kV (VCB OPEN)',
      basePos: { x: -7.12, y: 0, z: 0.35 },
      baseYaw: -Math.PI / 2,
      armTool: 'LOTO_HAND',
      targetPos: WEST_GEN_EMCP_POS,
      dwellSec: 1.6,
      actionLabel: 'Starting 13.8 kV Prime Diesel Generator via EMCP panel',
      onContact: (s, u) => {
        s.switchgear.genEngineRunning = true;
        s.switchgear.genRpm = Math.round(1800 * u);
        s.switchgear.genFrequencyHz = Number((60.0 * u).toFixed(2));
      },
      onDone: (s) => {
        s.switchgear.genRpm = 1800;
        s.switchgear.genFrequencyHz = 60.0;
        s.logEvent('GEN', 'West 13.8 kV Prime Generator online at 1,800 RPM · 60.00 Hz · 13.80 kV.', 'ok');
      },
    });

    // -----------------------------------------------------------------------
    // PHASE 9: CLOSE GOAB (PHYSICAL HOT-STICK!) + PRIMARY NO-LOAD INRUSH SOAK
    // -----------------------------------------------------------------------
    this.enqueueVoltStickOp({
      phase: 'PHASE_9_NOLOAD_INRUSH_SOAK',
      station: 'CENTER_TX',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Closing 15 kV Overhead Air-Break Switch (GOAB) via Hot-Stick',
      plainSub: 'VOLT-TECH hooks its orange fiberglass stick onto the GOAB operating handle and swings all 3 copper knife blades shut.',
      eeDetail: 'Never make/break load on GOAB — physically throw 3-pole blades at zero voltage before VCB closure',
      basePos: { x: -3.55, y: 0, z: 2.35 },
      baseYaw: Math.PI / 2 + 0.55,
      stickTool: 'GOAB_HOOK',
      targetPos: GOAB_HANDLE_POS,
      dwellSec: 1.1,
      actionLabel: 'Swinging 3-pole 15 kV GOAB disconnect handle CLOSED',
      onContact: (s, u) => {
        s.switchgear.goabBladeClosedFrac = u;
      },
      onDone: (s) => {
        s.switchgear.goabBladeClosedFrac = 1.0;
        s.logEvent('SWITCH', '15 kV 3-pole GOAB air-break blades fully closed.', 'ok');
      },
    });

    this.enqueueVoltArmOp({
      phase: 'PHASE_9_NOLOAD_INRUSH_SOAK',
      station: 'WEST_GEN',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Closing West 15 kV Vacuum Circuit Breaker — Energizing Primary!',
      plainSub: 'VOLT-TECH closes the 15 kV breaker — 13.8 kV surges into the coils with a 7.8× magnetizing inrush spike!',
      eeDetail: 'IEEE C57.93 §5.2 Primary No-Load Energization: 87T 2nd-Harmonic Restraint · East 480 V Main OPEN',
      basePos: { x: -7.12, y: 0, z: 1.35 },
      baseYaw: -Math.PI / 2,
      armTool: 'LOTO_HAND',
      targetPos: WEST_GEN_BREAKER_POS,
      dwellSec: 0.65,
      actionLabel: 'Closing West 15 kV VCB — Energizing Transformer No-Load!',
      onContact: (s, u) => {
        if (u > 0.45 && !s.switchgear.westBreakerClosed) {
          s.switchgear.westBreakerClosed = true;
          s.logEvent('LIVE', '13.8 kV Primary ENERGIZED at zero load! Magnetizing inrush peak ~490 A (2nd harmonic 26%).', 'ok');
        }
      },
    });

    // 9C: No-Load Core Soak & Acoustic/FLIR Check!
    this.tasks.push({
      phase: 'PHASE_9_NOLOAD_INRUSH_SOAK',
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_PAD',
      plainTitle: 'Transformer No-Load Soak: Verifying 120 Hz Core Hum & 480Y/277 V Output',
      plainSub: 'Inrush settles into a clean 120 Hz hum with zero Buchholz fault gas — confirming steady 480.0Y/277.1 V secondary!',
      eeDetail: 'IEEE C57.93 No-Load Soak: Primary 13.80 kV → Secondary 480.0Y/277.1 V · Buchholz 0 cm³',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: -1.85, y: 0, z: 3.1 };
        s.voltTargetBaseYaw = Math.PI - 0.5;
        s.voltFlirScanning = true;
        s.voltFlirTarget = { x: 0.0, y: 2.2, z: 0.0 };
        s.voltAction = 'No-load soak: verifying 120 Hz core hum, 0 cm³ Buchholz gas & 480Y/277 V output';
      },
      step: (_s, _dt, elapsed) => elapsed >= 2.6,
      onExit: (s) => {
        s.voltFlirScanning = false;
        s.logEvent(
          'SOAK',
          `No-load soak clean: 480.0Y/277.1 V steady, Buchholz 0 cm³, phase sequence ${s.latestElec.phaseSequence}.`,
          s.latestElec.phaseSequence === 'A-B-C' ? 'ok' : 'warn',
        );
      },
    });

    // -----------------------------------------------------------------------
    // PHASE 10: EAST FACILITY STAGED ENERGIZATION (MAIN -> F1 -> F2 -> FLIR)
    // -----------------------------------------------------------------------
    this.enqueueVoltArmOp({
      phase: 'PHASE_10_FACILITY_ENERGIZE_FLIR',
      station: 'EAST_FACILITY',
      focus: 'FOCUS_EAST_FACILITY',
      plainTitle: 'Unlocking & Closing East 480Y/277 V Main Breaker',
      plainSub: 'VOLT-TECH removes East LOTO lock #2 and throws the 2,000 A Main Breaker — bringing the Power-Quality Marquee live!',
      eeDetail: 'East NEMA 3R 2,000 A Main Breaker CLOSED → 480Y/277 V Switchboard Bus Energized',
      basePos: { x: 4.52, y: 0, z: 0.62 },
      baseYaw: Math.PI / 2,
      armTool: 'LOTO_HAND',
      targetPos: EAST_MAIN_BREAKER_POS,
      dwellSec: 0.75,
      actionLabel: 'Removing East LOTO lock & closing 480 V Main Breaker',
      onContact: (s, u) => {
        if (u > 0.5 && s.switchgear.eastMainLotoLocked) {
          s.switchgear.eastMainLotoLocked = false;
          s.voltCarryEastLock = true;
          s.switchgear.eastMainBreakerClosed = true;
          s.logEvent('LIVE', 'East 480Y/277 V Main Breaker CLOSED — Switchboard Power-Quality Marquee online!', 'ok');
        }
      },
    });

    this.enqueueVoltArmOp({
      phase: 'PHASE_10_FACILITY_ENERGIZE_FLIR',
      station: 'EAST_FACILITY',
      focus: 'FOCUS_EAST_FACILITY',
      plainTitle: 'Closing Feeder F1 — Snapping On 277 V Operations Cabin & Yard Floodlights!',
      plainSub: 'VOLT-TECH shifts cleanly to Feeder F1 and flips it closed — lighting the cabin windows and twin 6 m floodlight masts.',
      eeDetail: 'Feeder F1 CLOSED: 277 V L-N Operations Cabin Lighting & Twin 6 m Floodlights (~85 kW, PF 0.98)',
      basePos: { x: 4.52, y: 0, z: -0.05 },
      baseYaw: Math.PI / 2,
      armTool: 'LOTO_HAND',
      targetPos: EAST_F1_BREAKER_POS,
      dwellSec: 0.65,
      actionLabel: 'Throwing Feeder F1 (277 V Lighting) CLOSED',
      onContact: (s, u) => {
        if (u > 0.5 && !s.switchgear.feederF1LightsClosed) {
          s.switchgear.feederF1LightsClosed = true;
          s.logEvent('LOAD-1', 'Feeder F1 CLOSED: 277 V Operations Cabin windows & twin 6 m floodlight masts ON (85 kW).', 'ok');
        }
      },
    });

    this.enqueueVoltArmOp({
      phase: 'PHASE_10_FACILITY_ENERGIZE_FLIR',
      station: 'EAST_FACILITY',
      focus: 'FOCUS_EAST_FACILITY',
      plainTitle: 'Closing Feeder F2 — Starting 480 V 3-Phase Dewatering Pump & Fan Skid!',
      plainSub: 'VOLT-TECH throws Feeder F2 closed — ramping the twin 250 HP pumps & axial fans to 1,800 RPM (640 kW)!',
      eeDetail: 'Feeder F2 Soft-Start (480 V 3-Ph A-B-C, 0 → 1,800 RPM, ~640 kW / 848 A LV / 30 A HV)',
      basePos: { x: 4.52, y: 0, z: -0.68 },
      baseYaw: Math.PI / 2,
      armTool: 'LOTO_HAND',
      targetPos: EAST_F2_BREAKER_POS,
      dwellSec: 0.65,
      actionLabel: 'Throwing Feeder F2 (480 V 3-Phase Pump Skid) CLOSED',
      onContact: (s, u) => {
        if (u > 0.5 && !s.switchgear.feederF2PumpClosed) {
          s.switchgear.feederF2PumpClosed = true;
          s.logEvent('LOAD-2', 'Feeder F2 CLOSED: 480 V 3-phase Dewatering Pump & Cooling Fan Skid ramping 0 → 1,800 RPM.', 'ok');
        }
      },
    });

    // 10D: Pump Ramp Verification + Live NETA 9.1 FLIR Thermography Scan -> Mission Complete!
    this.tasks.push({
      phase: 'PHASE_10_FACILITY_ENERGIZE_FLIR',
      station: 'EAST_FACILITY',
      focus: 'FOCUS_EAST_FACILITY',
      plainTitle: 'Verifying 1,800 RPM Pump Spin & Running Live FLIR Thermal Scan',
      plainSub: 'VOLT-TECH checks forward A-B-C pump spin and sweeps its FLIR camera across the live 2,000 A copper busway joints.',
      eeDetail: 'NETA 9.1 Live Loaded FLIR Thermography Scan (ΔT ≤ 10 °C across all Belleville bus joints)',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: 3.1, y: 0, z: 2.8 };
        s.voltTargetBaseYaw = Math.PI - 0.55;
        s.voltFlirScanning = true;
        s.voltFlirTarget = { x: 1.48, y: TX_LV_THROAT_Y, z: 0.0 };
        s.voltAction = 'NETA 9.1 FLIR Thermography Scan: All copper bus joints cool (ΔT ≤ 10 °C)';
      },
      step: (s, _dt, elapsed) => {
        if (s.electrical.isReversePhaseTripped() && !s.missionHaltedReason) {
          s.haltMission('REVERSE_PHASE_FAULT: Swapped X1/X2 leads drove 480 V pump backward (C-B-A) — reverse-phase relay tripped!');
          return true;
        }
        return elapsed >= 4.0 && s.latestElec.pumpRpm >= 1740;
      },
      onExit: (s) => {
        if (s.missionHaltedReason) return;
        s.voltFlirScanning = false;
        s.missionComplete = true;
        s.currentPhase = 'MISSION_COMPLETE';
        s.currentStation = 'YARD_WIDE';
        s.currentFocus = 'FOCUS_YARD_WIDE';
        s.plainTitle = 'Substation Online — 13.8 kV → 480Y/277 V Delivering 640 kW!';
        s.plainSub = 'All 6 NETA gates passed, cabin & yard illuminated, 3-phase pumps at 1,800 RPM, zero thermal hotspots.';
        s.eeDetail = `ONLINE: 13.80 kV (${s.latestElec.iHvAmps} A) → ${s.latestElec.vLvLLVolts}Y/${s.latestElec.vLvLNVolts} V (${s.latestElec.iLvAmps} A) · ${s.latestElec.activePowerKw} kW · PF ${s.latestElec.powerFactor}`;
        s.logEvent('COMPLETE', 'Substation commissioning & microgrid energization COMPLETE (640 kW online, FLIR clean).', 'ok');
      },
    });
  }

  // =========================================================================
  // KINEMATICS UPDATE, ONLINE A* NAVIGATION & REAL RAPIER3D DYNAMICS (60 Hz)
  // =========================================================================
  private updateRobotKinematics(dt: number): void {
    const dynObbs = this.physics.getDynamicObstacleObbs();
    let obsMoved = false;
    for (const o of dynObbs) {
      const prev = this.prevDynamicObsPos.get(o.id);
      if (!prev || Math.hypot(o.center.x - prev.x, o.center.z - prev.z) > 0.06) {
        this.prevDynamicObsPos.set(o.id, { x: o.center.x, z: o.center.z });
        obsMoved = true;
      }
    }
    if (obsMoved) this.obstacleVersion++;
    const baseYardObs = buildSubstationYardObstacles(dynObbs);

    if (this.windGustTimer > 0) {
      this.windGustTimer = Math.max(0, this.windGustTimer - dt);
    }
    this.liveContactForceN = Math.max(0, this.liveContactForceN - 900 * dt);

    // 1. ATLAS-SUB online A* perimeter drive + continuous crane TCP trajectory + exact 6-DOF IK
    const atlasMove = advanceAlongPath(
      this.atlasBasePos,
      this.atlasTargetBasePos,
      3.2 * dt,
      1.05,
      this.atlasPathTracker,
      baseYardObs,
      this.obstacleVersion,
      () => this.onlineReroutes++,
    );
    this.atlasBasePos = atlasMove.nextPos;
    this.atlasBaseYaw = moveTowardAngle(this.atlasBaseYaw, this.atlasTargetBaseYaw, 2.4 * dt);

    const atlasInTransit =
      Math.hypot(this.atlasBasePos.x - this.atlasTargetBasePos.x, this.atlasBasePos.z - this.atlasTargetBasePos.z) > 0.08;
    const atlasGoalTcp: Vec3 = atlasInTransit
      ? {
          x: this.atlasBasePos.x + Math.sin(this.atlasBaseYaw) * 1.15,
          y: 3.45,
          z: this.atlasBasePos.z + Math.cos(this.atlasBaseYaw) * 1.15,
        }
      : this.atlasCmdTcp;

    this.atlasCurTcp = moveTowardVec3(this.atlasCurTcp, atlasGoalTcp, this.atlasTcpSpeed * dt);
    this.atlasCarriedQuat = stepQuatToward(this.atlasCarriedQuat, this.atlasTargetCarriedQuat, 2.8 * dt);
    this.atlasGraspDropY = moveTowardScalar(this.atlasGraspDropY, this.atlasTargetGraspDropY, 2.4 * dt);

    const atlasIkSolved = solveAtlasSubIK(
      this.atlasBasePos,
      this.atlasBaseYaw,
      this.atlasCurTcp,
      this.atlasTargetYaw,
      this.atlasTargetTilt,
      this.atlasTool,
    );
    if (!atlasIkSolved && !atlasInTransit) {
      this.ikFallbacks++;
    }
    const atlasIk =
      atlasIkSolved ??
      computeAtlasSubFK(this.atlasBasePos, this.atlasBaseYaw, [0, 1.15, -1.55, 0.2, 0, 0], this.atlasTool);

    // REAL 2-DOF SPHERICAL PENDULUM + RAPIER3D DYNAMIC PD HOIST SERVO FOR ATLAS CARGO!
    if (this.atlasHoldingId) {
      const heldSpec = COMPONENT_MAP[this.atlasHoldingId];
      const pend = this.physics.stepHoistPendulum(
        atlasIk.tcpPose.pos,
        this.atlasCarriedQuat,
        this.atlasGraspDropY,
        heldSpec.massKg,
        dt,
        this.atlasAntiSwayActive,
      );
      this.atlasHoistTiltDeg = pend.tiltDeg;
      if (pend.tiltDeg > this.atlasPeakTiltDeg) this.atlasPeakTiltDeg = pend.tiltDeg;
      this.atlasHoistLoadForceN = pend.loadForceN;
      // Velocity-feedback anti-sway boom counter-slew command
      this.atlasAntiSwayOffset = {
        x: clamp(pend.omegaZRadS * 0.16, -0.22, 0.22),
        y: 0,
        z: clamp(-pend.omegaXRadS * 0.16, -0.22, 0.22),
      };
      if (pend.tiltDeg > 1.35 && !this.atlasAntiSwayActive) {
        this.atlasAntiSwayActive = true;
      }
      const gErrMm = this.physics.driveCarriedDynamicBody(
        this.atlasHoldingId,
        pend.swungCenterPos,
        pend.swungQuat,
        'CARRIED_ATLAS',
        dt,
      );
      // Record steady-state PD grasp tracking error (excluding first latch tick)
      if (gErrMm < 40 && gErrMm > this.maxGraspErrorMm) {
        this.maxGraspErrorMm = Number(gErrMm.toFixed(3));
      }
    } else {
      this.atlasHoistLoadForceN = 0;
      this.atlasAntiSwayOffset = { x: 0, y: 0, z: 0 };
    }

    const atlasDistCenter = Math.hypot(this.atlasBasePos.x, this.atlasBasePos.z);
    this.atlasState = {
      basePos: { ...this.atlasBasePos },
      baseYaw: this.atlasBaseYaw,
      outriggersDeployed: !atlasInTransit,
      q: atlasIk.q,
      activeTool: this.atlasTool,
      turretPos: atlasIk.turretPos,
      elbowPos: atlasIk.elbowPos,
      wristPos: atlasIk.wristPos,
      tcpPose: atlasIk.tcpPose,
      holdingComponentId: this.atlasHoldingId,
      hoistTiltDeg: this.atlasHoistTiltDeg,
      activeAntiSway: this.atlasAntiSwayActive,
      hoistLoadForceN: this.atlasHoistLoadForceN,
      retreatedOutsideAfb: atlasDistCenter >= 4.2,
      actionLabel: this.atlasAction,
      plannedPath: atlasMove.plannedPath,
      capsules: atlasIk.capsules,
    };

    // 2. DEX-MECH online A* perimeter drive + 3-stage telescoping mast + continuous dual 7-DOF SRS IK
    const prevDexPos = { ...this.dexBase.pos };
    const prevDexYaw = this.dexBase.yaw;
    const prevDexMast = this.dexBase.mastHeightM;
    const dexLinSpeed = this.dexHoldL !== null ? 2.6 : 3.2;
    const dexYawSpeed = this.dexHoldL !== null ? 1.85 : 3.4;
    const dexObsMargin = this.dexHoldL !== null ? 0.96 : 0.66;
    const dexPeerDist = Math.hypot(
      this.dexTargetBase.pos.x - this.voltBasePos.x,
      this.dexTargetBase.pos.z - this.voltBasePos.z,
    );
    const dexObs =
      dexPeerDist > 1.55
        ? [
            ...baseYardObs,
            {
              id: 'peer_volt',
              minX: this.voltBasePos.x - 0.88,
              maxX: this.voltBasePos.x + 0.88,
              minZ: this.voltBasePos.z - 0.88,
              maxZ: this.voltBasePos.z + 0.88,
            },
          ]
        : baseYardObs;
    const dexMove = advanceAlongPath(
      this.dexBase.pos,
      this.dexTargetBase.pos,
      dexLinSpeed * dt,
      dexObsMargin,
      this.dexPathTracker,
      dexObs,
      this.obstacleVersion,
      () => this.onlineReroutes++,
    );
    const nextDexPos = dexMove.nextPos;
    const stepDx = nextDexPos.x - prevDexPos.x;
    const stepDz = nextDexPos.z - prevDexPos.z;
    const remDist = Math.hypot(this.dexTargetBase.pos.x - nextDexPos.x, this.dexTargetBase.pos.z - nextDexPos.z);
    // While carrying a part in transit, face forward along the aisle instead of turning sideways into tank walls!
    const desiredDexYaw =
      this.dexHoldL !== null && remDist > 0.65 && Math.hypot(stepDx, stepDz) > 1e-4
        ? Math.atan2(stepDx, stepDz)
        : this.dexTargetBase.yaw;
    this.dexBase = {
      pos: nextDexPos,
      yaw: moveTowardAngle(this.dexBase.yaw, desiredDexYaw, dexYawSpeed * dt),
      mastHeightM: moveTowardScalar(this.dexBase.mastHeightM, clamp(this.dexTargetBase.mastHeightM, DEX_MAST_MIN_Y, DEX_MAST_MAX_Y), 2.2 * dt),
    };
    const dexDeltaYaw = wrapPi(this.dexBase.yaw - prevDexYaw);
    const dexDeltaMast = this.dexBase.mastHeightM - prevDexMast;

    const dexInTransit =
      Math.hypot(this.dexBase.pos.x - this.dexTargetBase.pos.x, this.dexBase.pos.z - this.dexTargetBase.pos.z) > 0.08;

    // Compact tucked idle arms alongside torso so idle elbows never brush walls during perimeter transit!
    const restQL: [number, number, number, number, number, number, number] = [
      this.dexBase.yaw + 0.14,
      1.52,
      0.0,
      -2.68,
      0,
      0.4,
      0,
    ];
    const restQR: [number, number, number, number, number, number, number] = [
      this.dexBase.yaw - 0.14,
      1.52,
      0.0,
      -2.68,
      0,
      0.4,
      0,
    ];

    // Solve DEX LEFT arm (advects rigidly in torso SE(2)+Z frame when carrying so arm NEVER leaves workspace!)
    let fkL = computeDexArmFK(this.dexBase, 'LEFT', restQL, this.dexToolL, 0.92);
    if (this.dexCmdTcpL && (!dexInTransit || this.dexHoldL !== null)) {
      if (!this.dexCurTcpL) {
        this.dexCurTcpL = { ...fkL.tcpPose.pos };
      } else if (this.dexHoldL !== null && dexInTransit) {
        const relX = this.dexCurTcpL.x - prevDexPos.x;
        const relZ = this.dexCurTcpL.z - prevDexPos.z;
        const c = Math.cos(dexDeltaYaw);
        const s = Math.sin(dexDeltaYaw);
        this.dexCurTcpL = {
          x: this.dexBase.pos.x + relX * c + relZ * s,
          y: this.dexCurTcpL.y + dexDeltaMast,
          z: this.dexBase.pos.z - relX * s + relZ * c,
        };
      }
      const pullRateL = this.dexHoldL !== null && dexInTransit ? 1.6 : 2.8;
      this.dexCurTcpL = moveTowardVec3(this.dexCurTcpL, this.dexCmdTcpL, pullRateL * dt);
      const solL =
        solveDexArmIK(this.dexBase, 'LEFT', this.dexCurTcpL, this.dexCmdAxisL, this.dexToolL, 0.92) ??
        solveDexArmIK(this.dexBase, 'LEFT', this.dexCurTcpL, this.dexCmdAxisL, this.dexToolL, 0.52) ??
        solveDexArmIK(this.dexBase, 'LEFT', this.dexCurTcpL, this.dexCmdAxisL, this.dexToolL, 0.15);
      if (solL) {
        fkL = solL;
      } else {
        this.ikFallbacks++;
      }
    }

    // Solve DEX RIGHT arm
    let fkR = computeDexArmFK(this.dexBase, 'RIGHT', restQR, this.dexToolR, 0.92);
    if (this.dexCmdTcpR && !dexInTransit) {
      if (!this.dexCurTcpR) this.dexCurTcpR = { ...fkR.tcpPose.pos };
      this.dexCurTcpR = moveTowardVec3(this.dexCurTcpR, this.dexCmdTcpR, 2.8 * dt);
      const solR =
        solveDexArmIK(this.dexBase, 'RIGHT', this.dexCurTcpR, this.dexCmdAxisR, this.dexToolR, 0.92) ??
        solveDexArmIK(this.dexBase, 'RIGHT', this.dexCurTcpR, this.dexCmdAxisR, this.dexToolR, 0.52) ??
        solveDexArmIK(this.dexBase, 'RIGHT', this.dexCurTcpR, this.dexCmdAxisR, this.dexToolR, 0.15);
      if (solR) {
        fkR = solR;
      } else {
        this.ikFallbacks++;
      }
    }

    // REAL RAPIER3D DYNAMIC PD GRIPPER SERVO FOR DEX LEFT BIMANUAL CARGO!
    if (this.dexHoldL) {
      const carryPos: Vec3 = {
        x: fkL.tcpPose.pos.x - this.dexHoldLOffset.x,
        y: fkL.tcpPose.pos.y - this.dexHoldLOffset.y,
        z: fkL.tcpPose.pos.z - this.dexHoldLOffset.z,
      };
      const gErrMm = this.physics.driveCarriedDynamicBody(
        this.dexHoldL,
        carryPos,
        this.dexHoldLQuat,
        'CARRIED_DEX',
        dt,
      );
      if (gErrMm < 40 && gErrMm > this.maxGraspErrorMm) {
        this.maxGraspErrorMm = Number(gErrMm.toFixed(3));
      }
    }

    const dexDistCenter = Math.hypot(this.dexBase.pos.x, this.dexBase.pos.z);
    const torsoPos: Vec3 = { x: this.dexBase.pos.x, y: this.dexBase.pos.y + this.dexBase.mastHeightM - 0.14, z: this.dexBase.pos.z };
    const headPos: Vec3 = { x: this.dexBase.pos.x, y: this.dexBase.pos.y + this.dexBase.mastHeightM + 0.24, z: this.dexBase.pos.z };
    this.dexState = {
      basePos: { ...this.dexBase.pos },
      baseYaw: this.dexBase.yaw,
      mastHeightM: this.dexBase.mastHeightM,
      outriggersDeployed: !dexInTransit,
      torsoPos,
      headPos,
      headLookTarget: this.dexCmdTcpR ?? this.dexCmdTcpL ?? { x: 0, y: 1.4, z: 0 },
      retreatedOutsideAfb: dexDistCenter >= 4.2,
      cadweldFlashActive: this.cadweldFlashActive,
      cadweldFlashPos: { ...this.cadweldFlashPos },
      plannedPath: dexMove.plannedPath,
      arms: {
        LEFT: {
          armId: 'LEFT',
          activeTool: this.dexToolL,
          q: fkL.q,
          swivelPsi: fkL.swivelPsi,
          shoulderPos: fkL.shoulderPos,
          elbowPos: fkL.elbowPos,
          wristPos: fkL.wristPos,
          flangePose: fkL.flangePose,
          tcpPose: fkL.tcpPose,
          holdingComponentId: this.dexHoldL,
          spindleRpm: this.dexStatusL === 'DRIVING' ? 280 : 0,
          driverStatus: this.dexStatusL,
          actionLabel: this.dexActionL,
          capsules: fkL.capsules,
        },
        RIGHT: {
          armId: 'RIGHT',
          activeTool: this.dexToolR,
          q: fkR.q,
          swivelPsi: fkR.swivelPsi,
          shoulderPos: fkR.shoulderPos,
          elbowPos: fkR.elbowPos,
          wristPos: fkR.wristPos,
          flangePose: fkR.flangePose,
          tcpPose: fkR.tcpPose,
          holdingComponentId: this.dexHoldR,
          spindleRpm: this.dexStatusR === 'DRIVING' ? 320 : 0,
          driverStatus: this.dexStatusR,
          actionLabel: this.dexActionR,
          capsules: fkR.capsules,
        },
      },
      baseCapsules: getDexBaseCapsules(this.dexBase),
    };

    // 3. VOLT-TECH online A* crushed-rock rover + continuous 4-DOF FRP Hot-Stick + 6-DOF LOTO Arm
    const voltPeerDist = Math.hypot(
      this.voltTargetBasePos.x - this.dexBase.pos.x,
      this.voltTargetBasePos.z - this.dexBase.pos.z,
    );
    const voltObs =
      voltPeerDist > 1.55
        ? [
            ...baseYardObs,
            {
              id: 'peer_dex',
              minX: this.dexBase.pos.x - 0.88,
              maxX: this.dexBase.pos.x + 0.88,
              minZ: this.dexBase.pos.z - 0.88,
              maxZ: this.dexBase.pos.z + 0.88,
            },
          ]
        : baseYardObs;
    const voltMove = advanceAlongPath(
      this.voltBasePos,
      this.voltTargetBasePos,
      5.2 * dt,
      0.85,
      this.voltPathTracker,
      voltObs,
      this.obstacleVersion,
      () => this.onlineReroutes++,
    );
    this.voltBasePos = voltMove.nextPos;
    this.voltBaseYaw = moveTowardAngle(this.voltBaseYaw, this.voltTargetBaseYaw, 4.2 * dt);

    const voltInTransit =
      Math.hypot(this.voltBasePos.x - this.voltTargetBasePos.x, this.voltBasePos.z - this.voltTargetBasePos.z) > 0.08;

    let stickFk = computeVoltStickFK(this.voltBasePos, this.voltBaseYaw, [0, 1.18, 1.35, 0], this.voltStickTool);
    if (this.voltCmdStickTip && !voltInTransit) {
      if (!this.voltCurStickTip) this.voltCurStickTip = { ...stickFk.tipPos };
      this.voltCurStickTip = moveTowardVec3(this.voltCurStickTip, this.voltCmdStickTip, 4.5 * dt);
      // Keep telescoping fiberglass hot-stick chord strictly outside its 1.15 m minimum retracted length during slew!
      const piv = stickFk.pivotPos;
      const sx = this.voltCurStickTip.x - piv.x;
      const sy = this.voltCurStickTip.y - piv.y;
      const sz = this.voltCurStickTip.z - piv.z;
      const sDist = Math.hypot(sx, sy, sz);
      if (sDist < 1.22 && sDist > 1e-4) {
        const sc = 1.22 / sDist;
        this.voltCurStickTip = { x: piv.x + sx * sc, y: piv.y + sy * sc, z: piv.z + sz * sc };
      }
      const solS = solveVoltStickIK(this.voltBasePos, this.voltBaseYaw, this.voltCurStickTip, this.voltStickTool);
      if (solS) {
        stickFk = solS;
      } else {
        this.ikFallbacks++;
      }
    }

    let armFk = computeVoltArmFK(this.voltBasePos, this.voltBaseYaw, [0, 0.85, -1.65, 0.8, 0, 0], this.voltArmTool);
    if (this.voltCmdArmTip && !voltInTransit) {
      if (!this.voltCurArmTip) this.voltCurArmTip = { ...armFk.tipPos };
      this.voltCurArmTip = moveTowardVec3(this.voltCurArmTip, this.voltCmdArmTip, 3.2 * dt);
      const solA = solveVoltArmIK(this.voltBasePos, this.voltBaseYaw, this.voltCurArmTip, this.voltArmTool);
      if (solA) {
        armFk = solA;
      } else {
        this.ikFallbacks++;
      }
    }

    this.voltState = {
      basePos: { ...this.voltBasePos },
      baseYaw: this.voltBaseYaw,
      stickQ: stickFk.q,
      stickTool: this.voltStickTool,
      stickPivotPos: stickFk.pivotPos,
      stickMidPos: stickFk.midPos,
      stickTipPos: stickFk.tipPos,
      armQ: armFk.q,
      armTool: this.voltArmTool,
      armShoulderPos: armFk.shoulderPos,
      armElbowPos: armFk.elbowPos,
      armTipPos: armFk.tipPos,
      flirMastHeightM: this.voltFlirMastH,
      flirTarget: { ...this.voltFlirTarget },
      flirScanning: this.voltFlirScanning,
      liveDeadLiveState: this.voltLdlState,
      carryingWestLock: this.voltCarryWestLock,
      carryingEastLock: this.voltCarryEastLock,
      carryingPpgCluster: this.voltCarryPpg,
      netaLeadsConnected: this.voltNetaLeads,
      actionLabel: this.voltAction,
      plannedPath: voltMove.plannedPath,
      capsules: [...getVoltBaseCapsules(this.voltBasePos, this.voltBaseYaw), ...stickFk.capsules, ...armFk.capsules],
    };
  }

  /** Audit every rigid physical Rapier3D body post-step so NO module teleports > 0.14 m/tick */
  private auditRigidTeleports(): void {
    const compStates = this.physics.getComponentStates();
    for (const c of SUBSTATION_COMPONENTS) {
      if (c.role === 'GROUND_LOOP' || c.role === 'HV_ACSR_SPAN' || c.role === 'HV_DROPPER') continue;
      const st = compStates[c.id];
      const curPos = st.pose.pos;
      const prev = this.prevRigidCompPos.get(c.id);
      if (st.status !== 'DROPPED' && st.status !== 'FRACTURED' && prev && dist3(curPos, prev) > 0.14) {
        this.teleportViolations++;
      }
      this.prevRigidCompPos.set(c.id, { ...curPos });
    }
  }

  private refreshElectricalAndSafety(dt: number): void {
    const compStates = this.physics.getComponentStates();
    const cadweldsDone = Object.values(this.joints).filter((j) => j.id.startsWith('cadweld_') && j.seated).length;
    const hvSpansInstalled =
      compStates['hv_acsr_span_a'].status !== 'STAGED' &&
      compStates['hv_acsr_span_b'].status !== 'STAGED' &&
      compStates['hv_acsr_span_c'].status !== 'STAGED';
    const hvDroppersInstalled =
      compStates['hv_dropper_a'].status !== 'STAGED' &&
      compStates['hv_dropper_b'].status !== 'STAGED' &&
      compStates['hv_dropper_c'].status !== 'STAGED';
    const lvShuntsInstalled =
      compStates['lv_shunt_a'].status !== 'STAGED' &&
      compStates['lv_shunt_b'].status !== 'STAGED' &&
      compStates['lv_shunt_c'].status !== 'STAGED' &&
      compStates['lv_shunt_n'].status !== 'STAGED';

    this.latestElec = this.electrical.step({
      dt,
      simTimeSec: this.simTimeSec,
      sw: this.switchgear,
      joints: this.joints,
      cadweldsDone,
      hvSpansInstalled,
      hvDroppersInstalled,
      lvShuntsInstalled,
      swappedPhaseWiring: this.swappedPhaseWiring,
      porcelainFractured: this.physics.fracturedPorcelainId !== null,
    });

    const dexCaps = [...this.dexState.baseCapsules, ...this.dexState.arms.LEFT.capsules, ...this.dexState.arms.RIGHT.capsules];
    this.latestCollision = evaluateSubstationSafety(
      this.atlasState.capsules,
      dexCaps,
      this.voltState.capsules,
      [
        ...this.physics.getPorcelainObbs(),
        ...this.physics.getInstalledStructureObbs(),
        ...this.physics.getDynamicObstacleObbs(),
      ],
      {
        dexActiveComponentId: this.dexActiveCompId,
        atlasActiveComponentId: this.atlasHoldingId ?? this.atlasReleasingId,
        hvEnergized: this.latestElec.hvBusEnergized || this.latestElec.txPrimaryEnergized,
        lvEnergized: this.latestElec.eastBusEnergized,
        liveSwitchingWindow: this.liveSwitchingWindow,
        porcelainFracturedId: this.physics.fracturedPorcelainId,
      },
      this.totalCollisionViolations,
      this.totalElecViolations,
    );
    this.totalCollisionViolations = this.latestCollision.totalViolations;
    this.totalElecViolations = this.latestCollision.electricalBoundaryViolations;
  }

  public stepFixed(): void {
    const dt = SUBSTATION_FIXED_DT;
    this.simTimeSec += dt;

    if (!this.missionComplete && !this.missionHaltedReason && this.taskIdx < this.tasks.length) {
      const cur = this.tasks[this.taskIdx];
      if (!this.taskEntered) {
        this.taskEntered = true;
        this.taskElapsed = 0;
        this.currentPhase = cur.phase;
        this.currentStation = cur.station;
        this.currentFocus = cur.focus;
        this.plainTitle = cur.plainTitle;
        this.plainSub = cur.plainSub;
        this.eeDetail = cur.eeDetail;
        cur.onEnter?.(this);
      }
      this.taskElapsed += dt;
      const done = cur.step(this, dt, this.taskElapsed);
      if (done && !this.missionHaltedReason) {
        cur.onExit?.(this);
        this.taskIdx++;
        this.taskEntered = false;
        this.taskElapsed = 0;
      }
    }

    this.updateRobotKinematics(dt);
    this.physics.stepFixed();
    this.auditRigidTeleports();
    this.refreshElectricalAndSafety(dt);
  }

  /** Strict 60 Hz Fixed-Timestep Accumulator (bit-identical determinism across frame-rate jitter!) */
  public update(frameDtSec: number, speedMultiplier = 1): void {
    const clamped = Math.min(0.12, Math.max(0, frameDtSec)) * Math.max(0, speedMultiplier);
    this.accumulator += clamped;
    let steps = 0;
    while (this.accumulator >= SUBSTATION_FIXED_DT && steps < 18) {
      this.stepFixed();
      this.accumulator -= SUBSTATION_FIXED_DT;
      steps++;
    }
  }

  public stepUntilComplete(maxSimSec = 420): SubstationSnapshot {
    const maxTicks = Math.ceil(maxSimSec / SUBSTATION_FIXED_DT);
    for (let i = 0; i < maxTicks; i++) {
      this.stepFixed();
      if (this.missionComplete || this.missionHaltedReason) {
        for (let k = 0; k < 20; k++) this.stepFixed();
        break;
      }
    }
    return this.getSnapshot();
  }

  public getSnapshot(): SubstationSnapshot {
    const comps = this.physics.getComponentStates();
    const jointsCopy: Record<string, JointThermalState> = {};
    for (const [k, v] of Object.entries(this.joints)) {
      jointsCopy[k] = { ...v, worldPos: { ...v.worldPos } };
    }

    const cadweldsDone = Object.values(this.joints).filter((j) => j.id.startsWith('cadweld_') && j.seated).length;
    const coreModulesMounted = [
      'tx_core_bottom_yoke',
      'tx_phase_a_coil',
      'tx_phase_b_coil',
      'tx_phase_c_coil',
      'tx_core_top_yoke',
      'tx_internal_bus_detc',
    ].filter((id) => comps[id]?.status === 'TORQUED').length;
    const tankPanelsMounted = [
      'tx_panel_north',
      'tx_panel_west',
      'tx_panel_east',
      'tx_panel_south',
      'tx_top_cover',
    ].filter((id) => comps[id]?.status === 'TORQUED').length;
    const radiatorsMounted = ['rad_nw', 'rad_ne', 'rad_sw', 'rad_se'].filter((id) => comps[id].status === 'TORQUED').length;
    const hvBushingsMounted = ['hv_bushing_h1', 'hv_bushing_h2', 'hv_bushing_h3'].filter((id) => comps[id].status === 'TORQUED').length;
    const lvBushingsMounted = ['lv_bushing_x1', 'lv_bushing_x2', 'lv_bushing_x3', 'lv_bushing_x0'].filter((id) => comps[id].status === 'TORQUED').length;
    const jointsTorqued = Object.values(this.joints).filter((j) => j.seated).length;
    const netaGatesPassed = this.netaGates.filter((g) => g.status === 'PASS').length;

    const metrics: SubstationMetrics = {
      cadweldsDone,
      cadweldsTotal: 6,
      coreModulesMounted,
      tankPanelsMounted,
      radiatorsMounted,
      hvBushingsMounted,
      lvBushingsMounted,
      jointsTorqued,
      jointsTotal: SUBSTATION_JOINTS.length,
      netaGatesPassed,
      faultsRecovered: this.faultsRecovered,
      collisionViolations: this.totalCollisionViolations,
      electricalBoundaryViolations: this.totalElecViolations,
      ppgOrderViolations: this.switchgear.ppgOrderViolations,
      ikFallbacks: this.ikFallbacks,
      maxGraspErrorMm: this.maxGraspErrorMm,
      maxContactErrorMm: this.maxContactErrorMm,
      teleportViolations: this.teleportViolations,
      onlineReroutes: this.onlineReroutes,
      missionComplete: this.missionComplete,
      missionHaltedReason: this.missionHaltedReason,
    };

    const totalTasks = Math.max(1, this.tasks.length);
    const phaseProgress = this.missionComplete ? 1 : Math.min(0.99, this.taskIdx / totalTasks);

    return {
      timeSec: Number(this.simTimeSec.toFixed(2)),
      mode: this.mode,
      phase: this.currentPhase,
      phaseProgress: Number(phaseProgress.toFixed(3)),
      activeStation: this.currentStation,
      recommendedFocus: this.currentFocus,
      plainStatusTitle: this.plainTitle,
      plainStatusSubtitle: this.plainSub,
      eeStatusDetail: this.eeDetail,
      atlas: this.atlasState,
      dex: this.dexState,
      volt: this.voltState,
      components: comps,
      joints: jointsCopy,
      switchgear: {
        ...this.switchgear,
        ppgPhaseClampsAttached: [...this.switchgear.ppgPhaseClampsAttached] as [boolean, boolean, boolean],
      },
      electrical: this.latestElec,
      netaGates: this.netaGates.map((g) => ({ ...g })),
      collision: this.latestCollision,
      droppedHardware: this.physics.getDroppedSnapshots(),
      dynamicObstacles: this.physics.getDynamicObstacleSnapshots(),
      physicsTelemetry: {
        dynamicBodiesCount: this.physics.dynamicBodyCount,
        onlineReroutes: this.onlineReroutes,
        windGustCount: this.windGustCount,
        windGustActive: this.windGustTimer > 0,
        windGustPos: { ...this.windGustPos },
        windGustDir: { ...this.windGustDir },
        laydownPerturbed: this.laydownPerturbed,
        slingTiltDeg: this.atlasHoistTiltDeg,
        slingPeakTiltDeg: this.atlasPeakTiltDeg,
        activeAntiSway: this.atlasAntiSwayActive,
        contactForceN: Math.round(this.liveContactForceN),
        physicalRepairDispatches: this.physicalRepairDispatches,
      },
      metrics,
      eventLog: this.eventLog.slice(),
    };
  }

  public dispose(): void {
    this.physics.dispose();
  }
}
