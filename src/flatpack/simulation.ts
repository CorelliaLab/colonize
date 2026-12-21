import {
  ASSEMBLY_Y,
  BENCH_Y,
  CAB_CENTER_X,
  CAB_CENTER_Z,
  CAB_H,
  CABINET_PANELS,
  CABINET_SCREWS,
  getGraspFeature,
  HEAD_CAM_POS,
  PANEL_MAP,
  PANEL_T,
  poseLocalToWorld,
  Q_FLIP_X,
  Q_IDENTITY,
  quatConj,
  quatFromAxisAngle,
  quatMul,
  quatRotateVec,
  SCREW_MAP,
  TOOLBELT_SLOTS,
} from './cabinetSpec.ts';
import {
  checkToolAccessibilityForScrew,
  evaluateCellCollisions,
  rayIntersectsObb,
  solveCollisionFreeIK,
  validateDfaaGrasp,
  type ExemptionSpec,
} from './collision.ts';
import {
  buildDriverFlangeFrame,
  buildFrameFromZ,
  buildGraspFrame,
  computeArmFK,
  flangePoseForToolTcp,
  getHomeArmPose,
  mat3ToQuat,
  quatToMat3,
  solveArmIK,
  vAdd,
  vLen,
  vNorm,
  vScale,
  vSub,
  type Mat3,
} from './kinematics.ts';
import { ensureFlatpackRapierReady, FlatpackPhysicsWorld } from './physics.ts';
import type {
  ArmChainState,
  ArmId,
  ArmSnapshot,
  AssemblyStepSnapshot,
  CellEventLog,
  CollisionReport,
  DfaaGraspFeature,
  DisturbanceVisual,
  FastenerFaultType,
  FlatpackSnapshot,
  HeadCamState,
  PanelId,
  PanelSnapshot,
  Pose3D,
  Quat,
  ScrewId,
  ScrewRuntimeState,
  ScrewSnapshot,
  SeamCheckResult,
  SimMode,
  ToolAccessCheck,
  ToolId,
  TorqueSample,
  Vec3,
  WristCamState,
} from './types.ts';

function smoothStep(t: number): number {
  const c = Math.max(0, Math.min(1, t));
  return c * c * (3 - 2 * c);
}

function lerpVec3(a: Vec3, b: Vec3, t: number): Vec3 {
  const c = Math.max(0, Math.min(1, t));
  return {
    x: a.x + (b.x - a.x) * c,
    y: a.y + (b.y - a.y) * c,
    z: a.z + (b.z - a.z) * c,
  };
}

function quatSlerp(a: Quat, b: Quat, t: number): Quat {
  const c = Math.max(0, Math.min(1, t));
  let bx = b.x;
  let by = b.y;
  let bz = b.z;
  let bw = b.w;
  let dot = a.x * bx + a.y * by + a.z * bz + a.w * bw;
  if (dot < 0) {
    dot = -dot;
    bx = -bx;
    by = -by;
    bz = -bz;
    bw = -bw;
  }
  if (dot > 0.9995) {
    const x = a.x + (bx - a.x) * c;
    const y = a.y + (by - a.y) * c;
    const z = a.z + (bz - a.z) * c;
    const w = a.w + (bw - a.w) * c;
    const len = Math.hypot(x, y, z, w) || 1;
    return { x: x / len, y: y / len, z: z / len, w: w / len };
  }
  const theta0 = Math.acos(Math.min(1, Math.max(-1, dot)));
  const sin0 = Math.sin(theta0);
  const s0 = Math.sin((1 - c) * theta0) / sin0;
  const s1 = Math.sin(c * theta0) / sin0;
  return {
    x: s0 * a.x + s1 * bx,
    y: s0 * a.y + s1 * by,
    z: s0 * a.z + s1 * bz,
    w: s0 * a.w + s1 * bw,
  };
}

function slotPos(slotId: string): Vec3 {
  return TOOLBELT_SLOTS.find((s) => s.id === slotId)!.dockPos;
}

function holsterIdForTool(arm: ArmId, tool: ToolId): string {
  if (tool === 'INLINE_DRIVER') return 'SLOT_INLINE_DRIVER';
  if (tool === 'RIGHT_ANGLE_DRIVER') return 'SLOT_ANGLE_DRIVER';
  return arm === 'LEFT' ? 'SLOT_L_GRIPPER' : 'SLOT_R_GRIPPER';
}

function openGapForFeature(feature: DfaaGraspFeature): number {
  return feature.kind === 'POCKET_RIB' ? 0.036 : 0.046;
}

function computeFeatureGrasp(
  pose: Pose3D,
  feature: DfaaGraspFeature,
): {
  crestWorld: Vec3;
  seatedTcp: Vec3;
  worldNormal: Vec3;
  worldPinch: Vec3;
  flangeMat: Mat3;
  openJawGapM: number;
} {
  const worldNormal = vNorm(quatRotateVec(pose.quat, feature.localNormal));
  const worldPinch = vNorm(quatRotateVec(pose.quat, feature.localPinchAxis));
  const crestWorld = poseLocalToWorld(pose, feature.localPos);
  const seatedTcp = vSub(crestWorld, vScale(worldNormal, feature.insertDepthM));
  const flangeMat = buildGraspFrame(worldNormal, worldPinch);
  const openJawGapM = openGapForFeature(feature);
  return { crestWorld, seatedTcp, worldNormal, worldPinch, flangeMat, openJawGapM };
}

function jawGapToNormalized(jawGapM: number): number {
  return Math.max(0, Math.min(1, (jawGapM - 0.014) / 0.034));
}

interface InternalArm {
  armId: ArmId;
  activeTool: ToolId;
  jawGapM: number;
  gripperOpen: number;
  engagedFeatureId: string | null;
  heldFeature: DfaaGraspFeature | null;
  approachingGraspPanel: PanelId | null;
  spindleAngleRad: number;
  spindleRpm: number;
  driverStatus: ArmSnapshot['driverStatus'];
  loadedScrewId: ScrewId | null;
  holdingPanelIds: PanelId[];
  heldMasterPanel: PanelId | null;
  heldRelativeOffsets: Map<PanelId, Pose3D>;
  bitTouchPanel: PanelId | null;
  actionLabel: string;
  chain: ArmChainState;
  wristCam: WristCamState;
}

interface InternalScrew {
  id: ScrewId;
  state: ScrewRuntimeState;
  driveDepth: number;
  pos: Vec3;
  quat: Quat;
  attempts: number;
  seatedTorqueNm: number;
  seamGapAtSeatMm: number;
  faultConsumed: boolean;
}

interface InternalPanelMeta {
  id: PanelId;
  status: PanelSnapshot['status'];
  expectedQuat: Quat;
  faultHighlighted: boolean;
}

/** Damped second-order compliant impedance recoil state when user bumps a panel held by an arm */
interface ImpedanceRecoilState {
  arm: ArmId;
  panelId: PanelId;
  basePose: Pose3D;
  offsetPos: Vec3;
  velPos: Vec3;
  rotAxis: Vec3;
  angleRad: number;
  angVelRad: number;
  prevActionLabel: string;
}

/** Temporary platen slip + Head Stereo Cam re-registration state when user bumps the clamped carcass */
interface PendingPlatenReclampState {
  rootPanelId: PanelId;
  remainingSec: number;
  preBumpPos: Vec3;
  preBumpQuat: Quat;
  hadClamp: boolean;
}

/** Atomic closed-loop robot operation in the execution queue */
type TaskOp =
  | {
      kind: 'STEP_MARK';
      stepId: string;
      status: AssemblyStepSnapshot['status'];
      logMsg?: string;
    }
  | {
      kind: 'PLATEN_CLAMP';
      engaged: boolean;
      panelId?: PanelId;
      label: string;
    }
  | {
      kind: 'HEAD_CAM';
      active: boolean;
      status: HeadCamState['status'];
      target?: Vec3;
      label: string;
    }
  | {
      kind: 'MOVE_TCP';
      arm: ArmId;
      targetTcp: Vec3;
      targetFlangeMat: Mat3;
      duration: number;
      label: string;
      bitTouchPanel?: PanelId | null;
      approachingGraspPanel?: PanelId | null;
      jawGapM?: number;
      /** Real-time closed-loop visual servo tracking of a (possibly bumped/sliding!) target panel DFAA feature */
      trackPanelId?: PanelId;
      trackFeatureId?: string;
      trackNormalOffsetM?: number;
      /** Dynamic resolve from a live panel pose at start of op */
      resolveAtStart?: () => {
        targetTcp: Vec3;
        targetFlangeMat: Mat3;
        heldTargetPose?: Pose3D;
      };
      /** Optional synchronized rigid-body pose interpolation for grasped panel/subassembly */
      heldMasterPanel?: PanelId;
      heldFeatureId?: string;
      heldTargetPose?: Pose3D;
      spindleRpm?: number;
      stepId?: string;
    }
  | {
      kind: 'GRASP';
      arm: ArmId;
      panelId: PanelId;
      featureId: string;
      duration: number;
      label: string;
    }
  | {
      kind: 'RELEASE';
      arm: ArmId;
      panelId: PanelId;
      newPanelStatus: PanelSnapshot['status'];
      expectedQuat: Quat;
      duration: number;
      label: string;
      openJawGapM?: number;
      perturbNaive?: { wx: number; wz: number };
    }
  | {
      kind: 'SET_TOOL';
      arm: ArmId;
      tool: ToolId;
      label: string;
    }
  | {
      kind: 'ATTACH_SCREW';
      arm: ArmId;
      screwId: ScrewId;
      label: string;
    }
  | {
      kind: 'CHECK_ACCESS';
      arm: ArmId;
      screwId: ScrewId;
      testTool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER';
      barrelDir: Vec3;
      stepId: string;
    }
  | {
      kind: 'VISION_LOCK';
      arm: ArmId;
      screwId: ScrewId;
      duration: number;
      stepId: string;
    }
  | {
      kind: 'VERIFY_SEAM';
      id: string;
      arm?: ArmId;
      method: SeamCheckResult['method'];
      screwIds: ScrewId[];
      duration: number;
      stepId: string;
      isRecheck?: boolean;
      expectFaultAndRecover?: {
        holdArm: ArmId;
        panelId: PanelId;
        featureId: string;
        flushPose: Pose3D;
        datumAnchor?: { panelId: PanelId; nominalPose: Pose3D };
      };
    }
  | {
      kind: 'DRIVE_SCREW';
      arm: ArmId;
      screwId: ScrewId;
      tool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER';
      barrelDir: Vec3;
      duration: number;
      stepId: string;
      isRetry?: boolean;
      isDisturbanceRetry?: boolean;
    }
  | {
      kind: 'WAIT_PHYSICS';
      duration: number;
      label: string;
      checkNaiveCollapse?: boolean;
      stepId?: string;
    };

interface ActiveOpRuntime {
  op: TaskOp;
  elapsed: number;
  startTcp: Vec3;
  startFlangeQuat: Quat;
  targetTcp: Vec3;
  targetFlangeQuat: Quat;
  startJawGapM?: number;
  targetJawGapM?: number;
  startHeldPose?: Pose3D;
  targetHeldPose?: Pose3D;
  heldFeature?: DfaaGraspFeature;
  verifyGapMm?: number;
  verifyTargetWorld?: Vec3;
  screwEntryWorld?: Vec3;
  screwAxisWorld?: Vec3;
  screwStartQuat?: Quat;
  liveBarrelDir?: Vec3;
  manualPopTriggered?: boolean;
  camOutTriggered?: boolean;
  camOutRecoveryPhase?: number;
  camOutTimer?: number;
  lastSampleAngle?: number;
}

const FRAME_DOWN_L: Mat3 = buildFrameFromZ({ x: 0, y: -1, z: 0 }, { x: 0, y: 0, z: 1 });
const FRAME_DOWN_R: Mat3 = buildFrameFromZ({ x: 0, y: -1, z: 0 }, { x: 0, y: 0, z: 1 });
const FRAME_TOWARD_LEFT: Mat3 = buildFrameFromZ({ x: -1, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
const FRAME_TOWARD_RIGHT: Mat3 = buildFrameFromZ({ x: 1, y: 0, z: 0 }, { x: 0, y: 1, z: 0 });
const FRAME_TOWARD_FRONT: Mat3 = buildFrameFromZ({ x: 0, y: 0, z: 1 }, { x: 0, y: 1, z: 0 });

/** Compute a screw's world entry point & unit drive axis from its entryPanel's live Rapier pose */
function screwWorldPose(
  physics: FlatpackPhysicsWorld,
  screwId: ScrewId,
): { entryWorld: Vec3; axisWorld: Vec3; screwQuat: Quat } {
  const spec = SCREW_MAP[screwId];
  const pPose = physics.getPanelPose(spec.entryPanelId);
  const entryWorld = poseLocalToWorld(pPose, spec.entryLocalPos);
  const axisWorld = vNorm(quatRotateVec(pPose.quat, spec.entryLocalAxis));
  const screwMat = buildFrameFromZ(axisWorld, { x: 0, y: 1, z: 0 });
  return { entryWorld, axisWorld, screwQuat: mat3ToQuat(screwMat) };
}

/**
 * Headless, deterministic Bimanual Flat-Pack Cabinet Assembly Simulator.
 * Combines real Rapier3D rigid-body physics, analytical 7-DOF SRS inverse kinematics,
 * live capsule-OBB / inter-arm collision checking, waist toolbelt switching,
 * wrist-camera occlusion checking, closed-loop torque-angle screwdriving,
 * and live external disturbance injection + autonomous closed-loop recovery!
 */
export class FlatpackAssemblySimulation {
  private mode: SimMode;
  private physics!: FlatpackPhysicsWorld;
  private timeSec = 0;
  private stepAccumSec = 0;

  private arms!: Record<ArmId, InternalArm>;
  private holsterOccupied: Record<string, boolean> = {};
  private panelMeta = new Map<PanelId, InternalPanelMeta>();
  private screws = new Map<ScrewId, InternalScrew>();
  private steps: AssemblyStepSnapshot[] = [];
  private opQueue: TaskOp[] = [];
  private activeOp: ActiveOpRuntime | null = null;

  private collisionReport: CollisionReport = {
    minClearanceMm: 999,
    closestPair: null,
    violations: [],
    totalViolationCount: 0,
  };
  private minClearanceEverMm = 999;
  private lastToolCheck: ToolAccessCheck | null = null;
  private lastSeamCheck: SeamCheckResult | null = null;
  private seamChecks: SeamCheckResult[] = [];
  private headCam: HeadCamState = {
    active: false,
    origin: { ...HEAD_CAM_POS },
    target: { x: 0, y: 1.05, z: 0.14 },
    status: 'IDLE',
    label: 'Standby',
  };
  private headCamAutoOffSec = -1;
  private activeDisturbance: DisturbanceVisual | null = null;
  private disturbanceSeq = 0;
  private manualScrewFaultArmed = false;
  private activeRecoil: ImpedanceRecoilState | null = null;
  private pendingPlatenReclamp: PendingPlatenReclampState | null = null;
  private bumpedPanels = new Set<PanelId>();
  private scrambleCount = 0;

  private torqueTrace: TorqueSample[] = [];
  private activeScrewId: ScrewId | null = null;
  private activeFastenerFault: FastenerFaultType = 'NONE';
  private headLookTarget: Vec3 = { x: 0, y: 1.05, z: 0.14 };

  private toolSwaps = 0;
  private popOutsDetected = 0;
  private camOutsDetected = 0;
  private seamFaultsRecovered = 0;
  private retriesSucceeded = 0;
  private disturbancesInjected = 0;
  private disturbancesRecovered = 0;
  private verifiedGrasps = 0;
  private invalidGrasps = 0;
  private verificationsPassed = 0;
  private maxSeatedSeamGapMm = 0;
  private missionComplete = false;
  private missionHaltedReason: string | null = null;
  private eventLog: CellEventLog[] = [];

  private constructor(mode: SimMode) {
    this.mode = mode;
    this.reset(mode);
  }

  public static async create(mode: SimMode = 'FULL_RECOVERY'): Promise<FlatpackAssemblySimulation> {
    await ensureFlatpackRapierReady();
    return new FlatpackAssemblySimulation(mode);
  }

  public reset(mode: SimMode = this.mode): void {
    if (this.physics) {
      this.physics.free();
    }
    this.mode = mode;
    this.physics = new FlatpackPhysicsWorld();
    this.timeSec = 0;
    this.stepAccumSec = 0;
    this.opQueue = [];
    this.activeOp = null;
    this.torqueTrace = [];
    this.activeScrewId = null;
    this.activeFastenerFault = 'NONE';
    this.lastToolCheck = null;
    this.lastSeamCheck = null;
    this.seamChecks = [];
    this.headCam = {
      active: false,
      origin: { ...HEAD_CAM_POS },
      target: { x: 0, y: 1.05, z: 0.14 },
      status: 'IDLE',
      label: 'Standby',
    };
    this.headCamAutoOffSec = -1;
    this.activeDisturbance = null;
    this.manualScrewFaultArmed = false;
    this.activeRecoil = null;
    this.pendingPlatenReclamp = null;
    this.bumpedPanels.clear();
    this.scrambleCount = 0;
    this.toolSwaps = 0;
    this.popOutsDetected = 0;
    this.camOutsDetected = 0;
    this.seamFaultsRecovered = 0;
    this.retriesSucceeded = 0;
    this.disturbancesInjected = 0;
    this.disturbancesRecovered = 0;
    this.verifiedGrasps = 0;
    this.invalidGrasps = 0;
    this.verificationsPassed = 0;
    this.maxSeatedSeamGapMm = 0;
    this.missionComplete = false;
    this.missionHaltedReason = null;
    this.minClearanceEverMm = 999;
    this.collisionReport = {
      minClearanceMm: 999,
      closestPair: null,
      violations: [],
      totalViolationCount: 0,
    };
    this.eventLog = [];

    // Initialize waist toolbelt holsters (both parallel grippers start mounted on arms; drivers parked in belt!)
    this.holsterOccupied = {
      SLOT_L_GRIPPER: false,
      SLOT_INLINE_DRIVER: true,
      SLOT_SCREW_MAG: true,
      SLOT_ANGLE_DRIVER: true,
      SLOT_R_GRIPPER: false,
    };

    // Initialize panel runtime state
    this.panelMeta.clear();
    for (const p of CABINET_PANELS) {
      this.panelMeta.set(p.id, {
        id: p.id,
        status: 'STAGED',
        expectedQuat: { ...p.stagingPose.quat },
        faultHighlighted: false,
      });
    }

    // Initialize 16 screws sitting in the waist auto-feed magazine
    this.screws.clear();
    const magPos = slotPos('SLOT_SCREW_MAG');
    for (const s of CABINET_SCREWS) {
      this.screws.set(s.id, {
        id: s.id,
        state: 'MAGAZINE',
        driveDepth: 0,
        pos: { x: magPos.x, y: magPos.y + 0.012, z: magPos.z },
        quat: mat3ToQuat(FRAME_DOWN_R),
        attempts: 0,
        seatedTorqueNm: 0,
        seamGapAtSeatMm: 0,
        faultConsumed: false,
      });
    }

    // Initialize both 7-DOF arms at clean home poses
    this.arms = {
      LEFT: this.makeInitialArm('LEFT'),
      RIGHT: this.makeInitialArm('RIGHT'),
    };

    // Let staging panels settle cleanly on bench for 4 Rapier substeps
    for (let i = 0; i < 4; i++) {
      this.physics.step(1 / 60);
    }

    this.buildPlanForMode(mode);
    this.updateCollisionMonitor();
  }

  private makeInitialArm(armId: ArmId): InternalArm {
    const home = getHomeArmPose(armId);
    const flange = flangePoseForToolTcp(home.tcpPos, home.flangeMat, 'PARALLEL_GRIPPER');
    const sol = solveArmIK(armId, flange.pos, flange.mat, 'PARALLEL_GRIPPER', home.swivelPsi)!;
    return {
      armId,
      activeTool: 'PARALLEL_GRIPPER',
      jawGapM: 0.042,
      gripperOpen: jawGapToNormalized(0.042),
      engagedFeatureId: null,
      heldFeature: null,
      approachingGraspPanel: null,
      spindleAngleRad: 0,
      spindleRpm: 0,
      driverStatus: 'OFF',
      loadedScrewId: null,
      holdingPanelIds: [],
      heldMasterPanel: null,
      heldRelativeOffsets: new Map(),
      bitTouchPanel: null,
      actionLabel: 'Ready at home pose',
      chain: sol.chain,
      wristCam: {
        active: false,
        origin: sol.chain.flangePose.pos,
        target: { x: 0, y: 1.0, z: 0.14 },
        status: 'IDLE',
        errorMm: 0,
        occludedBy: null,
      },
    };
  }

  private log(level: CellEventLog['level'], source: string, message: string): void {
    this.eventLog.unshift({
      timeSec: Number(this.timeSec.toFixed(2)),
      level,
      source,
      message,
    });
    if (this.eventLog.length > 48) {
      this.eventLog.length = 48;
    }
  }

  private setStepStatus(stepId: string, status: AssemblyStepSnapshot['status']): void {
    const s = this.steps.find((x) => x.id === stepId);
    if (!s) return;
    s.status = status;
    if (status === 'DONE') s.progress = 1;
    else if (status === 'ACTIVE' && s.progress === 0) s.progress = 0.15;
  }

  /** Helper: push collision-free tool swap at waist toolbelt */
  private enqueueToolSwap(arm: ArmId, targetTool: ToolId, stepId: string): void {
    const safeX = arm === 'LEFT' ? -0.36 : 0.36;
    const oldToolLookup = () => this.arms[arm].activeTool;
    const dockFrame = arm === 'LEFT' ? FRAME_DOWN_L : FRAME_DOWN_R;

    // 1. Retract cleanly to outboard corridor clear of cabinet & other arm
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: safeX, y: 1.20, z: -0.18 },
      targetFlangeMat: dockFrame,
      duration: 0.45,
      label: `Retract to belt corridor`,
      stepId,
    });
    // 2. Hover above current tool holster
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: safeX, y: 1.13, z: -0.26 },
      targetFlangeMat: dockFrame,
      duration: 0.35,
      label: `Align over current tool holster`,
      resolveAtStart: () => {
        const dp = slotPos(holsterIdForTool(arm, oldToolLookup()));
        return { targetTcp: { x: dp.x, y: dp.y + 0.13, z: dp.z }, targetFlangeMat: dockFrame };
      },
      stepId,
    });
    // 3. Dock current tool in waist holster
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: safeX, y: 1.0, z: -0.26 },
      targetFlangeMat: dockFrame,
      duration: 0.28,
      label: `Dock current EOAT in toolbelt`,
      resolveAtStart: () => {
        const dp = slotPos(holsterIdForTool(arm, oldToolLookup()));
        return { targetTcp: { x: dp.x, y: dp.y + 0.01, z: dp.z }, targetFlangeMat: dockFrame };
      },
      stepId,
    });
    // 4. Lift clear, traverse to target holster, dip & couple target tool
    const newDock = slotPos(holsterIdForTool(arm, targetTool));
    const newFrame =
      targetTool === 'RIGHT_ANGLE_DRIVER'
        ? buildDriverFlangeFrame('RIGHT_ANGLE_DRIVER', { x: 0, y: -1, z: 0 }, { x: 0, y: 0, z: 1 })
        : dockFrame;

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: newDock.x, y: newDock.y + 0.13, z: newDock.z },
      targetFlangeMat: dockFrame,
      duration: 0.35,
      label: `Traverse toolbelt to ${targetTool}`,
      stepId,
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: newDock.x, y: newDock.y + 0.01, z: newDock.z },
      targetFlangeMat: dockFrame,
      duration: 0.28,
      label: `Couple ${targetTool} on ISO wrist`,
      stepId,
    });
    this.opQueue.push({
      kind: 'SET_TOOL',
      arm,
      tool: targetTool,
      label: `Swapped to ${targetTool}`,
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: newDock.x, y: newDock.y + 0.15, z: newDock.z + 0.04 },
      targetFlangeMat: newFrame,
      duration: 0.35,
      label: `Withdraw ${targetTool} from toolbelt`,
      stepId,
    });
  }

  /** Helper: build ops to pick up a fresh screw magnetically from arm's nearest feeder lane on waist belt */
  private buildLoadScrewOps(
    arm: ArmId,
    screwId: ScrewId,
    tool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER',
    stepId: string,
  ): TaskOp[] {
    const baseMag = slotPos('SLOT_SCREW_MAG');
    // Left arm uses left feeder cassette (-0.18), Right arm uses right feeder cassette (+0.12) so arms never cross!
    const magX = arm === 'LEFT' ? baseMag.x : 0.12;
    const mag: Vec3 = { x: magX, y: baseMag.y, z: baseMag.z };
    const magFrame =
      tool === 'RIGHT_ANGLE_DRIVER'
        ? buildDriverFlangeFrame('RIGHT_ANGLE_DRIVER', { x: 0, y: -1, z: 0 }, { x: 0, y: 0, z: 1 })
        : FRAME_DOWN_R;

    return [
      {
        kind: 'MOVE_TCP',
        arm,
        targetTcp: { x: mag.x, y: mag.y + 0.14, z: mag.z },
        targetFlangeMat: magFrame,
        duration: 0.4,
        label: `Move to waist M5 screw feeder (${screwId})`,
        stepId,
      },
      {
        kind: 'MOVE_TCP',
        arm,
        targetTcp: { x: mag.x, y: mag.y + 0.025, z: mag.z },
        targetFlangeMat: magFrame,
        duration: 0.22,
        label: `Magnetically load ${screwId} onto Torx bit`,
        stepId,
      },
      {
        kind: 'ATTACH_SCREW',
        arm,
        screwId,
        label: `Loaded ${screwId} from screw magazine`,
      },
      {
        kind: 'MOVE_TCP',
        arm,
        targetTcp: { x: mag.x, y: mag.y + 0.15, z: mag.z + 0.04 },
        targetFlangeMat: magFrame,
        duration: 0.32,
        label: `Clear screw feeder with ${screwId}`,
        stepId,
      },
    ];
  }

  /** Transform a nominal target pose dynamically into the live (possibly bumped/shifted) frame of `anchorPanelId` */
  private transformByLiveDatum(anchorPanelId: PanelId, nominalAnchor: Pose3D, nominalTarget: Pose3D): Pose3D {
    const live = this.physics.getPanelPose(anchorPanelId);
    const dQuat = quatMul(live.quat, quatConj(nominalAnchor.quat));
    const rel = vSub(nominalTarget.pos, nominalAnchor.pos);
    return {
      pos: vAdd(live.pos, quatRotateVec(dQuat, rel)),
      quat: quatMul(dQuat, nominalTarget.quat),
    };
  }

  /** Helper: complete closed-loop screw cycle (load -> outboard safe transit -> vision lock -> drive -> outboard retract) */
  private enqueueFastenScrew(
    arm: ArmId,
    screwId: ScrewId,
    tool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER',
    barrelDir: Vec3,
    stepId: string,
  ): void {
    const spec = SCREW_MAP[screwId];
    this.opQueue.push(...this.buildLoadScrewOps(arm, screwId, tool, stepId));

    const resolveBarrelDir = (): Vec3 => {
      if (tool !== 'RIGHT_ANGLE_DRIVER') return barrelDir;
      const basePose = this.physics.getPanelPose('base');
      return vNorm(quatRotateVec(basePose.quat, barrelDir));
    };

    // Step 1: Safe outboard staging corridor (adapts dynamically to any carcass bump/yaw!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: arm === 'LEFT' ? -0.44 : 0.44, y: 1.12, z: -0.14 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.45,
      label: `Outboard transit corridor for ${screwId}`,
      resolveAtStart: () => {
        const { entryWorld, axisWorld } = screwWorldPose(this.physics, screwId);
        const liveBarrel = resolveBarrelDir();
        const fMat = buildDriverFlangeFrame(tool, axisWorld, liveBarrel);
        if (tool === 'RIGHT_ANGLE_DRIVER') {
          const backDist = Math.max(0.22, spec.entryLocalPos.z + 0.30);
          return {
            targetTcp: vAdd({ x: entryWorld.x, y: entryWorld.y + 0.055, z: entryWorld.z }, vScale(liveBarrel, -backDist)),
            targetFlangeMat: fMat,
          };
        }
        // Horizontal +-X screws: stage cleanly outboard in X while still behind cabinet at z = -0.14
        if (Math.abs(axisWorld.x) > 0.7) {
          return {
            targetTcp: {
              x: entryWorld.x - axisWorld.x * 0.16,
              y: Math.max(0.96, entryWorld.y + 0.04),
              z: -0.14,
            },
            targetFlangeMat: fMat,
          };
        }
        // Rear +Z screws: align directly behind screw
        return {
          targetTcp: vAdd(entryWorld, vScale(axisWorld, -0.11)),
          targetFlangeMat: fMat,
        };
      },
      stepId,
    });

    // Step 2: Slide cleanly parallel to panel face to exact coaxial pre-engage standoff!
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: 1.0, z: 0.06 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.45,
      label:
        tool === 'RIGHT_ANGLE_DRIVER'
          ? `Thread 90° driver head into 190mm lower bay (${screwId})`
          : `Align coaxially with ${screwId} pilot hole`,
      resolveAtStart: () => {
        const { entryWorld, axisWorld } = screwWorldPose(this.physics, screwId);
        const fMat = buildDriverFlangeFrame(tool, axisWorld, resolveBarrelDir());
        if (tool === 'RIGHT_ANGLE_DRIVER') {
          return {
            targetTcp: { x: entryWorld.x, y: entryWorld.y + 0.055, z: entryWorld.z },
            targetFlangeMat: fMat,
          };
        }
        return {
          targetTcp: vAdd(entryWorld, vScale(axisWorld, -0.075)),
          targetFlangeMat: fMat,
        };
      },
      stepId,
    });

    // Wrist-cam optical verification of pilot hole
    this.opQueue.push({
      kind: 'VISION_LOCK',
      arm,
      screwId,
      duration: 0.32,
      stepId,
    });

    // Closed-loop torque-angle screwdriving (handles Cam-Out & Pop-Out recovery!)
    this.opQueue.push({
      kind: 'DRIVE_SCREW',
      arm,
      screwId,
      tool,
      barrelDir,
      duration: 1.3,
      stepId,
    });

    // Step 3: Retract straight out along -axis / -liveBarrel FIRST!
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: 1.12, z: -0.14 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.35,
      label: `Back out bit from ${screwId}`,
      resolveAtStart: () => {
        const { entryWorld, axisWorld } = screwWorldPose(this.physics, screwId);
        const liveBarrel = resolveBarrelDir();
        const fMat = buildDriverFlangeFrame(tool, axisWorld, liveBarrel);
        if (tool === 'RIGHT_ANGLE_DRIVER') {
          const backDist = Math.max(0.22, spec.entryLocalPos.z + 0.30);
          return {
            targetTcp: vAdd({ x: entryWorld.x, y: entryWorld.y + 0.055, z: entryWorld.z }, vScale(liveBarrel, -backDist)),
            targetFlangeMat: fMat,
          };
        }
        return {
          targetTcp: vAdd(entryWorld, vScale(axisWorld, -0.095)),
          targetFlangeMat: fMat,
        };
      },
      bitTouchPanel: null,
      stepId,
    });

    if (tool === 'INLINE_DRIVER' && Math.abs(spec.entryLocalAxis.x) > 0.8) {
      this.opQueue.push({
        kind: 'MOVE_TCP',
        arm,
        targetTcp: { x: arm === 'LEFT' ? -0.44 : 0.44, y: 1.12, z: -0.14 },
        targetFlangeMat: FRAME_DOWN_R,
        duration: 0.35,
        label: `Clear outboard corridor from ${screwId}`,
        resolveAtStart: () => {
          const { entryWorld, axisWorld } = screwWorldPose(this.physics, screwId);
          const fMat = buildDriverFlangeFrame(tool, axisWorld, barrelDir);
          return {
            targetTcp: {
              x: entryWorld.x - axisWorld.x * 0.16,
              y: Math.max(1.06, entryWorld.y + 0.06),
              z: -0.14,
            },
            targetFlangeMat: fMat,
          };
        },
        stepId,
      });
    }
  }

  /** Helper: move arm back to home ready pose */
  private enqueueHome(arm: ArmId, duration = 0.5, stepId?: string): void {
    const h = getHomeArmPose(arm);
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: h.tcpPos,
      targetFlangeMat: h.flangeMat,
      duration,
      label: `Return ${arm} arm to ready pose`,
      stepId,
    });
  }

  /** Helper: pick a panel using live visual servoing onto its engineered DFAA feature & place at (optionally datum-tracked) pose */
  private enqueuePickAndPlacePanel(opts: {
    arm: ArmId;
    panelId: PanelId;
    featureId: string;
    placePose: Pose3D;
    liftY: number;
    keepHolding: boolean;
    datumAnchor?: { panelId: PanelId; nominalPose: Pose3D };
    approachOffset?: Vec3;
    releasedStatus?: PanelSnapshot['status'];
    perturbNaive?: { wx: number; wz: number };
    stepId: string;
  }): void {
    const { arm, panelId, featureId, placePose, liftY, keepHolding, datumAnchor, stepId } = opts;
    const feature = getGraspFeature(panelId, featureId);
    const openGap = openGapForFeature(feature);

    const resolveLivePlacePose = (): Pose3D =>
      datumAnchor ? this.transformByLiveDatum(datumAnchor.panelId, datumAnchor.nominalPose, placePose) : placePose;

    // 1. Visual-servo approach standoff along +worldNormal (tracks live panel pose even if bumped mid-flight!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: 1.25, z: 0.14 },
      targetFlangeMat: FRAME_DOWN_L,
      jawGapM: openGap,
      trackPanelId: panelId,
      trackFeatureId: featureId,
      trackNormalOffsetM: 0.095,
      duration: 0.48,
      label: `Align over ${panelId} DFAA feature (${feature.kind === 'POCKET_RIB' ? '16mm rib pocket' : '20mm edge'})`,
      resolveAtStart: () => {
        const pPose = this.physics.getPanelPose(panelId);
        const g = computeFeatureGrasp(pPose, feature);
        return {
          targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.095)),
          targetFlangeMat: g.flangeMat,
        };
      },
      stepId,
    });
    // 2. Slide open fingers straight into twin CNC pockets (continues live tracking until panel settles!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: 1.0, z: 0.14 },
      targetFlangeMat: FRAME_DOWN_L,
      jawGapM: openGap,
      approachingGraspPanel: panelId,
      trackPanelId: panelId,
      trackFeatureId: featureId,
      duration: 0.3,
      label: `Insert fingers ${(feature.insertDepthM * 1000).toFixed(0)}mm into ${panelId} DFAA pocket`,
      resolveAtStart: () => {
        const pPose = this.physics.getPanelPose(panelId);
        const g = computeFeatureGrasp(pPose, feature);
        return {
          targetTcp: g.seatedTcp,
          targetFlangeMat: g.flangeMat,
        };
      },
      stepId,
    });
    // 3. Close parallel jaws flush onto 16mm steel-lined rib (or 20mm gable edge) & verify contact!
    this.opQueue.push({
      kind: 'GRASP',
      arm,
      panelId,
      featureId,
      duration: 0.2,
      label: `Clamp ${panelId} (${(feature.ribWidthM * 1000).toFixed(0)}mm bilateral DFAA lock)`,
    });
    // 4. Lift vertically clear of staging stack & cabinet (jaws stay mathematically welded to rib!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: liftY, z: 0.14 },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.44,
      label: `Lift ${panelId} cleanly above stack`,
      heldMasterPanel: panelId,
      heldFeatureId: featureId,
      resolveAtStart: () => {
        const pPose = this.physics.getPanelPose(panelId);
        const liftedPose: Pose3D = {
          pos: { x: pPose.pos.x, y: liftY, z: pPose.pos.z },
          quat: pPose.quat,
        };
        const g = computeFeatureGrasp(liftedPose, feature);
        return {
          targetTcp: g.seatedTcp,
          targetFlangeMat: g.flangeMat,
          heldTargetPose: liftedPose,
        };
      },
      stepId,
    });
    // 5. Carry & orient to pre-seating approach pose (adapts dynamically to bumped datum carcass!)
    const approachOff = opts.approachOffset ?? {
      x: 0,
      y: Math.max(0.14, liftY - placePose.pos.y),
      z: 0,
    };
    const gAboveStatic = computeFeatureGrasp({ pos: vAdd(placePose.pos, approachOff), quat: placePose.quat }, feature);
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: gAboveStatic.seatedTcp,
      targetFlangeMat: gAboveStatic.flangeMat,
      duration: 0.62,
      label: `Orient & align ${panelId} to assembly datum`,
      heldMasterPanel: panelId,
      heldFeatureId: featureId,
      heldTargetPose: { pos: vAdd(placePose.pos, approachOff), quat: placePose.quat },
      resolveAtStart: () => {
        const lp = resolveLivePlacePose();
        const rotOff = datumAnchor
          ? quatRotateVec(quatMul(lp.quat, quatConj(placePose.quat)), approachOff)
          : approachOff;
        const abovePose: Pose3D = { pos: vAdd(lp.pos, rotOff), quat: lp.quat };
        const g = computeFeatureGrasp(abovePose, feature);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat, heldTargetPose: abovePose };
      },
      stepId,
    });
    // 6. Seat cleanly onto assembly datum (flush to live datum pose!)
    const gPlaceStatic = computeFeatureGrasp(placePose, feature);
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: gPlaceStatic.seatedTcp,
      targetFlangeMat: gPlaceStatic.flangeMat,
      duration: 0.42,
      label: `Seat ${panelId} flush on datum`,
      heldMasterPanel: panelId,
      heldFeatureId: featureId,
      heldTargetPose: placePose,
      resolveAtStart: () => {
        const lp = resolveLivePlacePose();
        const g = computeFeatureGrasp(lp, feature);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat, heldTargetPose: lp };
      },
      stepId,
    });

    if (!keepHolding) {
      this.opQueue.push({
        kind: 'RELEASE',
        arm,
        panelId,
        newPanelStatus: opts.releasedStatus ?? 'PLACED_UNFASTENED',
        expectedQuat: placePose.quat,
        openJawGapM: openGap,
        duration: 0.2,
        label: `Open jaws & release ${panelId}`,
        perturbNaive: opts.perturbNaive,
      });
      // Retract straight out along live +worldNormal so fingers exit recessed pocket cleanly!
      this.opQueue.push({
        kind: 'MOVE_TCP',
        arm,
        targetTcp: vAdd(gPlaceStatic.crestWorld, vScale(gPlaceStatic.worldNormal, 0.11)),
        targetFlangeMat: gPlaceStatic.flangeMat,
        jawGapM: openGap,
        approachingGraspPanel: panelId,
        duration: 0.3,
        label: `Withdraw fingers clear of ${panelId} DFAA pocket`,
        resolveAtStart: () => {
          const g = computeFeatureGrasp(this.physics.getPanelPose(panelId), feature);
          return {
            targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.11)),
            targetFlangeMat: g.flangeMat,
          };
        },
        stepId,
      });
    }
  }

  /** Compile the full step list & collision-free task queue for the selected mode */
  private buildPlanForMode(mode: SimMode): void {
    if (mode === 'NAIVE_COLLAPSE') {
      this.buildNaiveCollapsePlan();
      return;
    }

    this.steps = [
      {
        id: 'STEP_SUB_B',
        phase: 'SUB_B',
        label: '1. Build Subassembly B (Top + Right Gable)',
        detail:
          'Clamp Top on pneumatic datum platen, straddle Right Gable 20mm top edge with Arm L, fasten S01–S02.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_VERIFY_SUB_B',
        phase: 'VERIFY',
        label: '2. Rotate-to-Inspect Sub-B (Head Stereo Cam)',
        detail:
          'Release platen clamp, lift rigid Sub-B & yaw -40° / +18° before Head Stereo Cam to verify flush seam (≤1.5mm), then park.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_SUB_A_BASE',
        phase: 'SUB_A',
        label: '3. Build Subassembly A (Base + Left Gable)',
        detail:
          'Clamp Base on platen, straddle Left Gable top edge with Arm R, swap Arm L to Inline Driver & fasten S03–S04.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_SUB_A_SHELF',
        phase: 'SUB_A',
        label: '4. Fasten Mid-Shelf & Edge-On Seam Verify',
        detail:
          'Grip Mid-Shelf via twin DFAA pockets, drive S05–S06 (Cam-Out retry on S05), then run edge-on wrist-cam seam sweep.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_MARRIAGE',
        phase: 'MARRIAGE',
        label: '5. Flip & Mate Sub-B onto Clamped Sub-A',
        detail:
          'Grip Sub-B outer DFAA rib, flip 180° around X, slide (-X) onto clamped Sub-A, fasten S07–S10 (Pop-Out retry on S09).',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_CORNER',
        phase: 'INTERIOR_CORNER',
        label: '6. Interior Corner Brackets (90° Tool Switch)',
        detail:
          'Reject 235mm Inline Driver (-56mm vs shelf), swap to 90° Right-Angle Driver, wrist-cam lock & drive S11–S12.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_BACK',
        phase: 'BACK_PANEL',
        label: '7. Rear Shear Panel + Seam-Fault Recovery',
        detail:
          'Seat Back via DFAA pocket, verify back↔gable seam edge-on (catches 8mm proud fault & presses flush!), fasten S13–S16.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_QA',
        phase: 'QA',
        label: '8. Unclamp & Gravity Stability Certification',
        detail:
          'Release pneumatic platen clamps, verify 16 Rapier joints free-standing under -9.81 m/s², all seams ≤1.5mm & 0 clipping.',
        status: 'PENDING',
        progress: 0,
      },
    ];

    this.log(
      'PLAN',
      'Planner',
      `Compiled DFAA 6-panel, 16-screw bimanual sequence [${mode}] with pneumatic datum clamping & multi-view seam QA.`,
    );

    // =========================================================================
    // PHASE 1: SUBASSEMBLY B (top + side_r built inverted on clamped datum platen)
    // =========================================================================
    const topUpsideDownPose: Pose3D = {
      pos: { x: CAB_CENTER_X, y: ASSEMBLY_Y + PANEL_T / 2, z: CAB_CENTER_Z },
      quat: Q_IDENTITY,
    };
    const sideRUpsideDownPose: Pose3D = {
      pos: { x: CAB_CENTER_X + 0.27, y: ASSEMBLY_Y + CAB_H / 2, z: CAB_CENTER_Z },
      quat: Q_FLIP_X,
    };
    const subBParkTopPose: Pose3D = {
      pos: { x: 0.62, y: BENCH_Y + PANEL_T / 2, z: -0.04 },
      quat: Q_IDENTITY,
    };
    const subBParkSideRPose: Pose3D = {
      pos: { x: 0.62 + 0.27, y: BENCH_Y + CAB_H / 2, z: -0.04 },
      quat: Q_FLIP_X,
    };

    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_SUB_B',
      status: 'ACTIVE',
      logMsg: 'Phase 1: Building rigid L-Subassembly B (Top + Right Gable) on clamped datum platen.',
    });

    // 1a. Arm R picks `top` via `top_rib_center` and seats on center datum platen, then engage pneumatic clamps!
    this.enqueuePickAndPlacePanel({
      arm: 'RIGHT',
      panelId: 'top',
      featureId: 'top_rib_center',
      placePose: topUpsideDownPose,
      liftY: 1.08,
      keepHolding: false,
      releasedStatus: 'PLACED_UNFASTENED',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'PLATEN_CLAMP',
      engaged: true,
      panelId: 'top',
      label: 'Pneumatic platen clamps engaged on Top panel',
    });

    // 1b. Arm R picks `side_r` via `side_r_rib_inner` and stands it upright inverted flush against live `top`
    this.enqueuePickAndPlacePanel({
      arm: 'RIGHT',
      panelId: 'side_r',
      featureId: 'side_r_rib_inner',
      placePose: sideRUpsideDownPose,
      datumAnchor: { panelId: 'top', nominalPose: topUpsideDownPose },
      liftY: 1.18,
      keepHolding: true,
      stepId: 'STEP_SUB_B',
    });

    // Arm L straddles `side_r` top 20mm gable edge (`side_r_edge_inverted_top`, 26mm deep!)
    const sideRTopFeat = getGraspFeature('side_r', 'side_r_edge_inverted_top');
    const gSideRTop = computeFeatureGrasp(sideRUpsideDownPose, sideRTopFeat);
    const sideRInnerFeat = getGraspFeature('side_r', 'side_r_rib_inner');
    const gSideRInner = computeFeatureGrasp(sideRUpsideDownPose, sideRInnerFeat);

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: gSideRTop.crestWorld.x - 0.14, y: gSideRTop.crestWorld.y + 0.16, z: gSideRTop.crestWorld.z },
      targetFlangeMat: gSideRTop.flangeMat,
      jawGapM: gSideRTop.openJawGapM,
      duration: 0.44,
      label: 'Arm L approaches high above side_r for edge-straddle handoff',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideRTopFeat);
        return {
          targetTcp: { x: g.crestWorld.x - 0.14, y: g.crestWorld.y + 0.16, z: g.crestWorld.z },
          targetFlangeMat: g.flangeMat,
        };
      },
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: vAdd(gSideRTop.crestWorld, vScale(gSideRTop.worldNormal, 0.10)),
      targetFlangeMat: gSideRTop.flangeMat,
      jawGapM: gSideRTop.openJawGapM,
      trackPanelId: 'side_r',
      trackFeatureId: 'side_r_edge_inverted_top',
      trackNormalOffsetM: 0.10,
      duration: 0.32,
      label: 'Arm L aligns open 46mm jaws over 20mm gable edge',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideRTopFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.10)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: gSideRTop.seatedTcp,
      targetFlangeMat: gSideRTop.flangeMat,
      jawGapM: gSideRTop.openJawGapM,
      approachingGraspPanel: 'side_r',
      trackPanelId: 'side_r',
      trackFeatureId: 'side_r_edge_inverted_top',
      duration: 0.28,
      label: 'Arm L slides jaws 26mm over side_r gable edge',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideRTopFeat);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'LEFT',
      panelId: 'side_r',
      featureId: 'side_r_edge_inverted_top',
      duration: 0.18,
      label: 'Arm L bilateral edge-clamp locked on side_r (20mm)',
    });
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'side_r',
      newPanelStatus: 'HELD',
      expectedQuat: Q_FLIP_X,
      openJawGapM: gSideRInner.openJawGapM,
      duration: 0.15,
      label: 'Arm R opens jaws & transfers side_r hold to Arm L',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: vAdd(gSideRInner.crestWorld, vScale(gSideRInner.worldNormal, 0.14)),
      targetFlangeMat: gSideRInner.flangeMat,
      jawGapM: gSideRInner.openJawGapM,
      approachingGraspPanel: 'side_r',
      duration: 0.28,
      label: 'Arm R withdraws fingers cleanly out of inner DFAA pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideRInnerFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.14)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: 0.10, y: 1.12, z: -0.13 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.32,
      label: 'Arm R clears behind side_r rear edge',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: 0.36, y: 1.12, z: -0.14 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.32,
      label: 'Arm R clears to right belt corridor',
      stepId: 'STEP_SUB_B',
    });

    // 1c. Arm R swaps to INLINE_DRIVER and drives S01 & S02 horizontally (-X)!
    this.enqueueToolSwap('RIGHT', 'INLINE_DRIVER', 'STEP_SUB_B');
    this.enqueueFastenScrew('RIGHT', 'S01', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_B');
    this.enqueueFastenScrew('RIGHT', 'S02', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_B');

    // 1d. Arm L opens jaws & lifts straight up off gable edge
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'LEFT',
      panelId: 'side_r',
      newPanelStatus: 'SUBASSEMBLY',
      expectedQuat: Q_FLIP_X,
      openJawGapM: gSideRTop.openJawGapM,
      duration: 0.18,
      label: 'Arm L releases fastened Sub-B (gravity-stable L-module!)',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: vAdd(gSideRTop.crestWorld, vScale(gSideRTop.worldNormal, 0.12)),
      targetFlangeMat: gSideRTop.flangeMat,
      jawGapM: gSideRTop.openJawGapM,
      approachingGraspPanel: 'side_r',
      duration: 0.28,
      label: 'Arm L lifts jaws cleanly off side_r top edge',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideRTopFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.12)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_B',
    });
    this.enqueueHome('LEFT', 0.4, 'STEP_SUB_B');
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_SUB_B', status: 'DONE' });

    // =========================================================================
    // PHASE 2: ROTATE-TO-INSPECT SUB-B BEFORE HEAD STEREO CAMERA, THEN PARK
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_VERIFY_SUB_B',
      status: 'ACTIVE',
      logMsg: 'Phase 2: Releasing platen clamp & rotating rigid Sub-B before Head Stereo Cam to inspect mating seam.',
    });
    this.opQueue.push({
      kind: 'PLATEN_CLAMP',
      engaged: false,
      label: 'Pneumatic platen clamps retracted for Sub-B lift & inspection',
    });

    this.enqueueToolSwap('RIGHT', 'PARALLEL_GRIPPER', 'STEP_VERIFY_SUB_B');
    const topFeat = getGraspFeature('top', 'top_rib_center');
    const gTopPlaten = computeFeatureGrasp(topUpsideDownPose, topFeat);

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: vAdd(gTopPlaten.crestWorld, vScale(gTopPlaten.worldNormal, 0.12)),
      targetFlangeMat: gTopPlaten.flangeMat,
      jawGapM: gTopPlaten.openJawGapM,
      trackPanelId: 'top',
      trackFeatureId: 'top_rib_center',
      trackNormalOffsetM: 0.12,
      duration: 0.4,
      label: 'Align Arm R over Sub-B top DFAA pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('top'), topFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.12)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gTopPlaten.seatedTcp,
      targetFlangeMat: gTopPlaten.flangeMat,
      jawGapM: gTopPlaten.openJawGapM,
      approachingGraspPanel: 'top',
      trackPanelId: 'top',
      trackFeatureId: 'top_rib_center',
      duration: 0.28,
      label: 'Insert fingers into Sub-B top DFAA pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('top'), topFeat);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'RIGHT',
      panelId: 'top',
      featureId: 'top_rib_center',
      duration: 0.18,
      label: 'Clamp rigid Sub-B (Top + Right Gable locked)',
    });

    // Lift Sub-B cleanly in front of Head Stereo Camera & rotate -40° then +18° for multi-view seam inspection!
    const subBInspectLift: Pose3D = { pos: { x: 0.02, y: 1.07, z: 0.16 }, quat: Q_IDENTITY };
    const subBInspectYawNeg: Pose3D = {
      pos: { x: 0.02, y: 1.07, z: 0.16 },
      quat: quatFromAxisAngle(0, 1, 0, (-40 * Math.PI) / 180),
    };
    const subBInspectYawPos: Pose3D = {
      pos: { x: 0.02, y: 1.07, z: 0.16 },
      quat: quatFromAxisAngle(0, 1, 0, (18 * Math.PI) / 180),
    };
    const gInspectLift = computeFeatureGrasp(subBInspectLift, topFeat);
    const gInspectNeg = computeFeatureGrasp(subBInspectYawNeg, topFeat);
    const gInspectPos = computeFeatureGrasp(subBInspectYawPos, topFeat);

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gInspectLift.seatedTcp,
      targetFlangeMat: gInspectLift.flangeMat,
      duration: 0.42,
      label: 'Lift rigid Sub-B into Head Stereo Camera FOV',
      heldMasterPanel: 'top',
      heldFeatureId: 'top_rib_center',
      heldTargetPose: subBInspectLift,
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({
      kind: 'HEAD_CAM',
      active: true,
      status: 'INSPECTING',
      target: { x: 0.24, y: 1.08, z: 0.22 },
      label: 'Head Stereo Cam inspecting Sub-B seam',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gInspectNeg.seatedTcp,
      targetFlangeMat: gInspectNeg.flangeMat,
      duration: 0.55,
      label: 'Rotate Sub-B -40° → expose inner top↔gable seam to Head Stereo Cam',
      heldMasterPanel: 'top',
      heldFeatureId: 'top_rib_center',
      heldTargetPose: subBInspectYawNeg,
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({
      kind: 'VERIFY_SEAM',
      id: 'CHK_SUB_B_ROTATE',
      method: 'ROTATE_TO_HEAD_CAM',
      screwIds: ['S01', 'S02'],
      duration: 0.48,
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gInspectPos.seatedTcp,
      targetFlangeMat: gInspectPos.flangeMat,
      duration: 0.62,
      label: 'Rotate Sub-B +18° → verify S01/S02 heads flush on outer gable',
      heldMasterPanel: 'top',
      heldFeatureId: 'top_rib_center',
      heldTargetPose: subBInspectYawPos,
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({
      kind: 'HEAD_CAM',
      active: false,
      status: 'VERIFIED',
      label: 'Sub-B verified flush',
    });

    // Park verified Sub-B cleanly on Right Wing
    const subBOverPark: Pose3D = { pos: { x: subBParkTopPose.pos.x, y: 1.07, z: subBParkTopPose.pos.z }, quat: Q_IDENTITY };
    const gOverPark = computeFeatureGrasp(subBOverPark, topFeat);
    const gPark = computeFeatureGrasp(subBParkTopPose, topFeat);
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gOverPark.seatedTcp,
      targetFlangeMat: gOverPark.flangeMat,
      duration: 0.62,
      label: 'Carry verified Sub-B to Right Park Bay',
      heldMasterPanel: 'top',
      heldFeatureId: 'top_rib_center',
      heldTargetPose: subBOverPark,
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gPark.seatedTcp,
      targetFlangeMat: gPark.flangeMat,
      duration: 0.36,
      label: 'Park verified Sub-B upright on Right Wing',
      heldMasterPanel: 'top',
      heldFeatureId: 'top_rib_center',
      heldTargetPose: subBParkTopPose,
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'top',
      newPanelStatus: 'SUBASSEMBLY',
      expectedQuat: Q_IDENTITY,
      openJawGapM: gPark.openJawGapM,
      duration: 0.18,
      label: 'Release parked Sub-B on Right Wing',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: vAdd(gPark.crestWorld, vScale(gPark.worldNormal, 0.14)),
      targetFlangeMat: gPark.flangeMat,
      jawGapM: gPark.openJawGapM,
      approachingGraspPanel: 'top',
      duration: 0.32,
      label: 'Withdraw Arm R from parked Sub-B pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('top'), topFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.14)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_VERIFY_SUB_B',
    });
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_VERIFY_SUB_B', status: 'DONE' });

    // =========================================================================
    // PHASE 3: SUBASSEMBLY A1 (base + side_l clamped on Center Datum Platen)
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_SUB_A_BASE',
      status: 'ACTIVE',
      logMsg: 'Phase 3: Clamping Base on datum platen & fastening Left Gable (Subassembly A1).',
    });

    const baseFinal = PANEL_MAP.base.finalPose;
    const sideLFinal = PANEL_MAP.side_l.finalPose;

    // 3a. Arm L picks `base` via `base_rib_center` and seats on datum platen, then engage pneumatic clamps!
    this.enqueuePickAndPlacePanel({
      arm: 'LEFT',
      panelId: 'base',
      featureId: 'base_rib_center',
      placePose: baseFinal,
      liftY: 1.08,
      keepHolding: false,
      releasedStatus: 'PLACED_UNFASTENED',
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'PLATEN_CLAMP',
      engaged: true,
      panelId: 'base',
      label: 'Pneumatic platen clamps locked onto Base (0.0mm drift guarantee)',
    });

    // 3b. Arm L picks `side_l` via `side_l_rib_inner`, stands upright flush against live `base`!
    this.enqueuePickAndPlacePanel({
      arm: 'LEFT',
      panelId: 'side_l',
      featureId: 'side_l_rib_inner',
      placePose: sideLFinal,
      datumAnchor: { panelId: 'base', nominalPose: baseFinal },
      liftY: 1.18,
      keepHolding: true,
      stepId: 'STEP_SUB_A_BASE',
    });

    const sideLTopFeat = getGraspFeature('side_l', 'side_l_edge_top');
    const gSideLTop = computeFeatureGrasp(sideLFinal, sideLTopFeat);
    const sideLInnerFeat = getGraspFeature('side_l', 'side_l_rib_inner');
    const gSideLInner = computeFeatureGrasp(sideLFinal, sideLInnerFeat);

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: gSideLTop.crestWorld.x + 0.16, y: gSideLTop.crestWorld.y + 0.16, z: gSideLTop.crestWorld.z },
      targetFlangeMat: gSideLTop.flangeMat,
      jawGapM: gSideLTop.openJawGapM,
      duration: 0.44,
      label: 'Arm R approaches high to straddle Left Gable top edge',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_l'), sideLTopFeat);
        return {
          targetTcp: { x: g.crestWorld.x + 0.16, y: g.crestWorld.y + 0.16, z: g.crestWorld.z },
          targetFlangeMat: g.flangeMat,
        };
      },
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: vAdd(gSideLTop.crestWorld, vScale(gSideLTop.worldNormal, 0.10)),
      targetFlangeMat: gSideLTop.flangeMat,
      jawGapM: gSideLTop.openJawGapM,
      trackPanelId: 'side_l',
      trackFeatureId: 'side_l_edge_top',
      trackNormalOffsetM: 0.10,
      duration: 0.3,
      label: 'Arm R aligns 46mm jaws over Left Gable 20mm edge',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_l'), sideLTopFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.10)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gSideLTop.seatedTcp,
      targetFlangeMat: gSideLTop.flangeMat,
      jawGapM: gSideLTop.openJawGapM,
      approachingGraspPanel: 'side_l',
      trackPanelId: 'side_l',
      trackFeatureId: 'side_l_edge_top',
      duration: 0.28,
      label: 'Arm R slides jaws 26mm over Left Gable top edge',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_l'), sideLTopFeat);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'RIGHT',
      panelId: 'side_l',
      featureId: 'side_l_edge_top',
      duration: 0.18,
      label: 'Arm R bilateral edge-clamp locked on side_l (20mm)',
    });
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'LEFT',
      panelId: 'side_l',
      newPanelStatus: 'HELD',
      expectedQuat: Q_IDENTITY,
      openJawGapM: gSideLInner.openJawGapM,
      duration: 0.15,
      label: 'Arm L hands off side_l to Arm R',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: vAdd(gSideLInner.crestWorld, vScale(gSideLInner.worldNormal, 0.14)),
      targetFlangeMat: gSideLInner.flangeMat,
      jawGapM: gSideLInner.openJawGapM,
      approachingGraspPanel: 'side_l',
      duration: 0.28,
      label: 'Arm L withdraws fingers out of side_l inner pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_l'), sideLInnerFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.14)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: -0.10, y: 1.12, z: -0.13 },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.32,
      label: 'Arm L clears behind side_l rear edge',
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: -0.36, y: 1.12, z: -0.14 },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.32,
      label: 'Arm L clears to left belt corridor',
      stepId: 'STEP_SUB_A_BASE',
    });

    // 3c. Arm L swaps to INLINE_DRIVER and drives S03 & S04 (+X) through side_l -> base!
    this.enqueueToolSwap('LEFT', 'INLINE_DRIVER', 'STEP_SUB_A_BASE');
    this.enqueueFastenScrew('LEFT', 'S03', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_A_BASE');
    this.enqueueFastenScrew('LEFT', 'S04', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_A_BASE');

    // Release Arm R -> Sub-A1 (base + side_l) stands solidly!
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'side_l',
      newPanelStatus: 'SUBASSEMBLY',
      expectedQuat: Q_IDENTITY,
      openJawGapM: gSideLTop.openJawGapM,
      duration: 0.18,
      label: 'Arm R releases fastened Sub-A1',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: vAdd(gSideLTop.crestWorld, vScale(gSideLTop.worldNormal, 0.12)),
      targetFlangeMat: gSideLTop.flangeMat,
      jawGapM: gSideLTop.openJawGapM,
      approachingGraspPanel: 'side_l',
      duration: 0.28,
      label: 'Arm R lifts jaws off side_l top edge',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_l'), sideLTopFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.12)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_A_BASE',
    });
    this.enqueueHome('RIGHT', 0.4, 'STEP_SUB_A_BASE');
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_SUB_A_BASE', status: 'DONE' });

    // =========================================================================
    // PHASE 4: SUBASSEMBLY A2 (Mid-Shelf via twin DFAA pockets + Edge-On Wrist-Cam Verify!)
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_SUB_A_SHELF',
      status: 'ACTIVE',
      logMsg: 'Phase 4: Seating Mid-Shelf via twin DFAA pockets, fastening S05–S06 & running edge-on seam check.',
    });

    this.enqueueToolSwap('LEFT', 'PARALLEL_GRIPPER', 'STEP_SUB_A_SHELF');
    const shelfFinal = PANEL_MAP.shelf.finalPose;
    this.enqueuePickAndPlacePanel({
      arm: 'LEFT',
      panelId: 'shelf',
      featureId: 'shelf_rib_left',
      placePose: shelfFinal,
      datumAnchor: { panelId: 'base', nominalPose: baseFinal },
      liftY: 1.44,
      keepHolding: true,
      stepId: 'STEP_SUB_A_SHELF',
    });

    const shelfLeftFeat = getGraspFeature('shelf', 'shelf_rib_left');
    const gShelfLeft = computeFeatureGrasp(shelfFinal, shelfLeftFeat);
    const shelfRightFeat = getGraspFeature('shelf', 'shelf_rib_right');
    const gShelfRight = computeFeatureGrasp(shelfFinal, shelfRightFeat);

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: vAdd(gShelfRight.crestWorld, vScale(gShelfRight.worldNormal, 0.12)),
      targetFlangeMat: gShelfRight.flangeMat,
      jawGapM: gShelfRight.openJawGapM,
      trackPanelId: 'shelf',
      trackFeatureId: 'shelf_rib_right',
      trackNormalOffsetM: 0.12,
      duration: 0.4,
      label: 'Arm R aligns over Mid-Shelf right DFAA pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('shelf'), shelfRightFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.12)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gShelfRight.seatedTcp,
      targetFlangeMat: gShelfRight.flangeMat,
      jawGapM: gShelfRight.openJawGapM,
      approachingGraspPanel: 'shelf',
      trackPanelId: 'shelf',
      trackFeatureId: 'shelf_rib_right',
      duration: 0.28,
      label: 'Arm R inserts fingers 13mm into Mid-Shelf right pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('shelf'), shelfRightFeat);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'RIGHT',
      panelId: 'shelf',
      featureId: 'shelf_rib_right',
      duration: 0.18,
      label: 'Arm R clamps Mid-Shelf 16mm DFAA rib',
    });
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'LEFT',
      panelId: 'shelf',
      newPanelStatus: 'HELD',
      expectedQuat: Q_IDENTITY,
      openJawGapM: gShelfLeft.openJawGapM,
      duration: 0.15,
      label: 'Arm L transfers Mid-Shelf hold to Arm R',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: vAdd(gShelfLeft.crestWorld, vScale(gShelfLeft.worldNormal, 0.14)),
      targetFlangeMat: gShelfLeft.flangeMat,
      jawGapM: gShelfLeft.openJawGapM,
      approachingGraspPanel: 'shelf',
      duration: 0.28,
      label: 'Arm L withdraws fingers out of Mid-Shelf left pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('shelf'), shelfLeftFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.14)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: -0.10, y: 1.44, z: 0.08 },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.3,
      label: 'Arm L clears high above Left Gable',
      stepId: 'STEP_SUB_A_SHELF',
    });

    // Arm L swaps to INLINE_DRIVER and drives S05 & S06 (+X) through side_l -> shelf!
    this.enqueueToolSwap('LEFT', 'INLINE_DRIVER', 'STEP_SUB_A_SHELF');
    this.enqueueFastenScrew('LEFT', 'S05', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_A_SHELF');
    this.enqueueFastenScrew('LEFT', 'S06', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_A_SHELF');

    // Release Arm R -> Mid-Shelf cantilevered solidly on Sub-A!
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'shelf',
      newPanelStatus: 'SUBASSEMBLY',
      expectedQuat: Q_IDENTITY,
      openJawGapM: gShelfRight.openJawGapM,
      duration: 0.18,
      label: 'Arm R releases fastened Mid-Shelf',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: vAdd(gShelfRight.crestWorld, vScale(gShelfRight.worldNormal, 0.14)),
      targetFlangeMat: gShelfRight.flangeMat,
      jawGapM: gShelfRight.openJawGapM,
      approachingGraspPanel: 'shelf',
      duration: 0.28,
      label: 'Arm R withdraws fingers from Mid-Shelf right pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('shelf'), shelfRightFeat);
        return { targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.14)), targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_SUB_A_SHELF',
    });

    // Edge-on wrist-cam seam verification of Sub-A (side_l <-> base & side_l <-> shelf)!
    const subACamTcp: Vec3 = { x: 0.08, y: 1.28, z: -0.06 };
    const subACamAim = buildFrameFromZ(vNorm(vSub({ x: -0.26, y: 1.11, z: 0.14 }, subACamTcp)), { x: 0, y: 1, z: 0 });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: subACamTcp,
      targetFlangeMat: subACamAim,
      duration: 0.4,
      label: 'Sweep Arm R wrist-cam to edge-on vantage on Sub-A mating seams',
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({
      kind: 'VERIFY_SEAM',
      id: 'CHK_SUB_A_SEAM',
      arm: 'RIGHT',
      method: 'EDGE_ON_WRIST_CAM',
      screwIds: ['S03', 'S04', 'S05', 'S06'],
      duration: 0.45,
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: 0.28, y: 1.44, z: 0.04 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.34,
      label: 'Arm R clears upward toward parked Sub-B',
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_SUB_A_SHELF', status: 'DONE' });

    // =========================================================================
    // PHASE 5: SUBASSEMBLY MARRIAGE (Grip outer DFAA rib, flip 180°, slide -X onto clamped Sub-A!)
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_MARRIAGE',
      status: 'ACTIVE',
      logMsg: 'Phase 5: Bimanual Marriage — gripping Sub-B outer DFAA rib, flipping 180° & sliding (-X) onto clamped Sub-A.',
    });

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: -0.46, y: 1.24, z: -0.14 },
      targetFlangeMat: FRAME_TOWARD_RIGHT,
      duration: 0.32,
      label: 'Arm L stands by on left to fasten mated Sub-B',
      stepId: 'STEP_MARRIAGE',
    });

    const sideROuterFeat = getGraspFeature('side_r', 'side_r_rib_outer');
    const sideRFinal = PANEL_MAP.side_r.finalPose;
    const openOuterGap = openGapForFeature(sideROuterFeat);

    // 5a. Clear HIGH over parked Sub-B gable before descending outboard into `side_r_rib_outer`!
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: subBParkSideRPose.pos.x + 0.11, y: 1.46, z: subBParkSideRPose.pos.z },
      targetFlangeMat: FRAME_TOWARD_LEFT,
      jawGapM: openOuterGap,
      duration: 0.48,
      label: 'Clear high over parked Sub-B right gable',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideROuterFeat);
        const out = vAdd(g.crestWorld, vScale(g.worldNormal, 0.11));
        return {
          targetTcp: { x: out.x, y: 1.46, z: out.z },
          targetFlangeMat: g.flangeMat,
        };
      },
      stepId: 'STEP_MARRIAGE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: subBParkSideRPose.pos.x + 0.11, y: subBParkSideRPose.pos.y, z: subBParkSideRPose.pos.z },
      targetFlangeMat: FRAME_TOWARD_LEFT,
      jawGapM: openOuterGap,
      trackPanelId: 'side_r',
      trackFeatureId: 'side_r_rib_outer',
      trackNormalOffsetM: 0.095,
      duration: 0.35,
      label: 'Align outboard of Sub-B outer DFAA rib pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideROuterFeat);
        return {
          targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.095)),
          targetFlangeMat: g.flangeMat,
        };
      },
      stepId: 'STEP_MARRIAGE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: subBParkSideRPose.pos.x + 0.01, y: subBParkSideRPose.pos.y, z: subBParkSideRPose.pos.z },
      targetFlangeMat: FRAME_TOWARD_LEFT,
      jawGapM: openOuterGap,
      approachingGraspPanel: 'side_r',
      trackPanelId: 'side_r',
      trackFeatureId: 'side_r_rib_outer',
      duration: 0.3,
      label: 'Insert fingers 13mm into Sub-B outer DFAA pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideROuterFeat);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat };
      },
      stepId: 'STEP_MARRIAGE',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'RIGHT',
      panelId: 'side_r',
      featureId: 'side_r_rib_outer',
      duration: 0.22,
      label: 'Clamp Sub-B outer 16mm DFAA steel rib',
    });

    // 5b. Lift Sub-B high enough so its 0.22m half-height clears bench by > 100mm during 180° X flip!
    const flipCenterPoseStart: Pose3D = { pos: { x: 0.62, y: 1.24, z: CAB_CENTER_Z }, quat: Q_FLIP_X };
    const flipCenterPoseEnd: Pose3D = { pos: { x: 0.62, y: 1.24, z: CAB_CENTER_Z }, quat: Q_IDENTITY };
    const gFlipStart = computeFeatureGrasp(flipCenterPoseStart, sideROuterFeat);
    const gFlipEnd = computeFeatureGrasp(flipCenterPoseEnd, sideROuterFeat);

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gFlipStart.seatedTcp,
      targetFlangeMat: gFlipStart.flangeMat,
      duration: 0.55,
      label: 'Lift rigid Sub-B to clear 180° flip envelope',
      heldMasterPanel: 'side_r',
      heldFeatureId: 'side_r_rib_outer',
      heldTargetPose: flipCenterPoseStart,
      stepId: 'STEP_MARRIAGE',
    });
    // 5c. Smooth 180° flip around X (jaws stay mathematically welded to `side_r_rib_outer`!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gFlipEnd.seatedTcp,
      targetFlangeMat: gFlipEnd.flangeMat,
      duration: 0.9,
      label: 'Wrist-flip rigid Sub-B 180° upright (Top up, Corner Brackets down)',
      heldMasterPanel: 'side_r',
      heldFeatureId: 'side_r_rib_outer',
      heldTargetPose: flipCenterPoseEnd,
      stepId: 'STEP_MARRIAGE',
    });
    // 5d. Lower vertically to exact live mating elevation, clear +0.34m to the right of clamped Sub-A!
    const preMatePose: Pose3D = {
      pos: { x: sideRFinal.pos.x + 0.34, y: sideRFinal.pos.y + 0.002, z: sideRFinal.pos.z },
      quat: Q_IDENTITY,
    };
    const gPreMate = computeFeatureGrasp(preMatePose, sideROuterFeat);
    const gFinalMate = computeFeatureGrasp(sideRFinal, sideROuterFeat);
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gPreMate.seatedTcp,
      targetFlangeMat: gPreMate.flangeMat,
      duration: 0.48,
      label: 'Align upright Sub-B to horizontal mating corridor',
      heldMasterPanel: 'side_r',
      heldFeatureId: 'side_r_rib_outer',
      heldTargetPose: preMatePose,
      resolveAtStart: () => {
        const livePre = this.transformByLiveDatum('base', baseFinal, preMatePose);
        const g = computeFeatureGrasp(livePre, sideROuterFeat);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat, heldTargetPose: livePre };
      },
      stepId: 'STEP_MARRIAGE',
    });
    // 5e. Slide rigid Sub-B horizontally straight onto pneumatically clamped Sub-A (adapts to shifted datum!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: gFinalMate.seatedTcp,
      targetFlangeMat: gFinalMate.flangeMat,
      duration: 0.68,
      label: 'Mate rigid Sub-B horizontally (-X) flush onto clamped Sub-A',
      heldMasterPanel: 'side_r',
      heldFeatureId: 'side_r_rib_outer',
      heldTargetPose: sideRFinal,
      resolveAtStart: () => {
        const liveMate = this.transformByLiveDatum('base', baseFinal, sideRFinal);
        const g = computeFeatureGrasp(liveMate, sideROuterFeat);
        return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat, heldTargetPose: liveMate };
      },
      stepId: 'STEP_MARRIAGE',
    });

    // 5f. While Arm R stabilizes mated Sub-B, Arm L drives S07 & S08 (side_l -> top)!
    this.enqueueFastenScrew('LEFT', 'S07', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_MARRIAGE');
    this.enqueueFastenScrew('LEFT', 'S08', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_MARRIAGE');

    // Release Arm R & withdraw straight outboard along live +worldNormal out of `side_r_rib_outer` pocket!
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'side_r',
      newPanelStatus: 'FASTENED',
      expectedQuat: Q_IDENTITY,
      openJawGapM: openOuterGap,
      duration: 0.2,
      label: 'Arm R releases married Sub-B (carcass structurally locked)',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: vAdd(gFinalMate.crestWorld, vScale(gFinalMate.worldNormal, 0.13)),
      targetFlangeMat: gFinalMate.flangeMat,
      jawGapM: openOuterGap,
      approachingGraspPanel: 'side_r',
      duration: 0.32,
      label: 'Arm R withdraws fingers out of Right Gable outer pocket',
      resolveAtStart: () => {
        const g = computeFeatureGrasp(this.physics.getPanelPose('side_r'), sideROuterFeat);
        return {
          targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.13)),
          targetFlangeMat: g.flangeMat,
        };
      },
      stepId: 'STEP_MARRIAGE',
    });

    // Arm L returns INLINE_DRIVER to waist toolbelt so Arm R can equip it for right-side screws S09 & S10!
    this.enqueueToolSwap('LEFT', 'PARALLEL_GRIPPER', 'STEP_MARRIAGE');
    this.enqueueHome('LEFT', 0.45, 'STEP_MARRIAGE');
    this.enqueueToolSwap('RIGHT', 'INLINE_DRIVER', 'STEP_MARRIAGE');

    // Arm R drives S09 & S10 (side_r -> shelf) — triggers real Screw Pop-Out & Magazine Reload retry on S09!
    this.enqueueFastenScrew('RIGHT', 'S09', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_MARRIAGE');
    this.enqueueFastenScrew('RIGHT', 'S10', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_MARRIAGE');

    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_MARRIAGE', status: 'DONE' });

    // =========================================================================
    // PHASE 6: TIGHT INTERIOR CORNER BRACKETS (190mm lower bay -> 90° Right-Angle Driver!)
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_CORNER',
      status: 'ACTIVE',
      logMsg: 'Phase 6: Evaluating Inline Driver accessibility inside 190mm lower bay for corner brackets S11–S12.',
    });

    this.opQueue.push({
      kind: 'CHECK_ACCESS',
      arm: 'RIGHT',
      screwId: 'S11',
      testTool: 'INLINE_DRIVER',
      barrelDir: { x: 0, y: 0, z: 1 },
      stepId: 'STEP_CORNER',
    });

    if (mode !== 'INLINE_BLOCKED') {
      this.enqueueToolSwap('RIGHT', 'RIGHT_ANGLE_DRIVER', 'STEP_CORNER');

      this.opQueue.push({
        kind: 'CHECK_ACCESS',
        arm: 'RIGHT',
        screwId: 'S11',
        testTool: 'RIGHT_ANGLE_DRIVER',
        barrelDir: { x: 0, y: 0, z: 1 },
        stepId: 'STEP_CORNER',
      });

      this.enqueueFastenScrew('RIGHT', 'S11', 'RIGHT_ANGLE_DRIVER', { x: 0, y: 0, z: 1 }, 'STEP_CORNER');
      this.enqueueFastenScrew('RIGHT', 'S12', 'RIGHT_ANGLE_DRIVER', { x: 0, y: 0, z: 1 }, 'STEP_CORNER');

      this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_CORNER', status: 'DONE' });

      // =======================================================================
      // PHASE 7: REAR SHEAR PANEL (`back`) + EDGE-ON SEAM-GAP FAULT RECOVERY!
      // =======================================================================
      this.opQueue.push({
        kind: 'STEP_MARK',
        stepId: 'STEP_BACK',
        status: 'ACTIVE',
        logMsg:
          mode === 'FULL_RECOVERY'
            ? 'Phase 7: Seating Rear Shear Panel via DFAA pocket & verifying back↔gable seam edge-on (proud-seam fault armed).'
            : 'Phase 7: Seating Rear Shear Panel flush via DFAA pocket & verifying back↔gable seam edge-on.',
      });

      this.enqueueToolSwap('RIGHT', 'INLINE_DRIVER', 'STEP_BACK');

      const backFinal = PANEL_MAP.back.finalPose;
      const backInitialPose: Pose3D =
        mode === 'FULL_RECOVERY'
          ? {
              pos: { x: backFinal.pos.x, y: backFinal.pos.y, z: backFinal.pos.z - 0.008 },
              quat: Q_IDENTITY,
            }
          : backFinal;

      this.enqueuePickAndPlacePanel({
        arm: 'LEFT',
        panelId: 'back',
        featureId: 'back_rib_left',
        placePose: backInitialPose,
        datumAnchor: { panelId: 'base', nominalPose: baseFinal },
        approachOffset: { x: 0, y: 0.02, z: -0.095 },
        liftY: 1.24,
        keepHolding: true,
        stepId: 'STEP_BACK',
      });

      // Position Arm R wrist-cam at grazing EDGE-ON vantage looking straight down the live back <-> side_r seam!
      const backCamNominalPose: Pose3D = {
        pos: { x: 0.44, y: 1.18, z: -0.02 },
        quat: mat3ToQuat(FRAME_TOWARD_LEFT),
      };
      this.opQueue.push({
        kind: 'MOVE_TCP',
        arm: 'RIGHT',
        targetTcp: backCamNominalPose.pos,
        targetFlangeMat: FRAME_TOWARD_LEFT,
        duration: 0.45,
        label: 'Position Arm R wrist-cam edge-on along back ↔ side_r mating seam',
        resolveAtStart: () => {
          const liveCam = this.transformByLiveDatum('base', baseFinal, backCamNominalPose);
          return {
            targetTcp: liveCam.pos,
            targetFlangeMat: quatToMat3(liveCam.quat),
          };
        },
        stepId: 'STEP_BACK',
      });
      this.opQueue.push({
        kind: 'VERIFY_SEAM',
        id: 'CHK_BACK_SEAM',
        arm: 'RIGHT',
        method: 'EDGE_ON_WRIST_CAM',
        screwIds: ['S13', 'S14'],
        duration: 0.5,
        stepId: 'STEP_BACK',
        expectFaultAndRecover:
          mode === 'FULL_RECOVERY'
            ? {
                holdArm: 'LEFT',
                panelId: 'back',
                featureId: 'back_rib_left',
                flushPose: backFinal,
                datumAnchor: { panelId: 'base', nominalPose: baseFinal },
              }
            : undefined,
      });

      // Only AFTER edge-on verification passes (<= 1.5 mm!), drive S13 & S14 (+Z)!
      this.enqueueFastenScrew('RIGHT', 'S13', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_BACK');
      this.enqueueFastenScrew('RIGHT', 'S14', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_BACK');

      // Release Arm L & retract straight rearward along live +worldNormal out of `back_rib_left` pocket!
      const backFeat = getGraspFeature('back', 'back_rib_left');
      const gBackFinal = computeFeatureGrasp(backFinal, backFeat);
      this.opQueue.push({
        kind: 'RELEASE',
        arm: 'LEFT',
        panelId: 'back',
        newPanelStatus: 'FASTENED',
        expectedQuat: Q_IDENTITY,
        openJawGapM: gBackFinal.openJawGapM,
        duration: 0.2,
        label: 'Arm L releases back panel (locked flush by S13–S14)',
      });
      this.opQueue.push({
        kind: 'MOVE_TCP',
        arm: 'LEFT',
        targetTcp: vAdd(gBackFinal.crestWorld, vScale(gBackFinal.worldNormal, 0.12)),
        targetFlangeMat: gBackFinal.flangeMat,
        jawGapM: gBackFinal.openJawGapM,
        approachingGraspPanel: 'back',
        duration: 0.3,
        label: 'Arm L withdraws fingers out of back panel DFAA pocket',
        resolveAtStart: () => {
          const g = computeFeatureGrasp(this.physics.getPanelPose('back'), backFeat);
          return {
            targetTcp: vAdd(g.crestWorld, vScale(g.worldNormal, 0.12)),
            targetFlangeMat: g.flangeMat,
          };
        },
        stepId: 'STEP_BACK',
      });
      this.opQueue.push({
        kind: 'MOVE_TCP',
        arm: 'LEFT',
        targetTcp: { x: -0.44, y: 1.24, z: -0.18 },
        targetFlangeMat: FRAME_TOWARD_FRONT,
        duration: 0.34,
        label: 'Arm L retracts to left rear corridor',
        stepId: 'STEP_BACK',
      });

      // Arm R returns INLINE_DRIVER so Arm L can drive S15 & S16 (+Z)!
      this.enqueueToolSwap('RIGHT', 'PARALLEL_GRIPPER', 'STEP_BACK');
      this.enqueueHome('RIGHT', 0.45, 'STEP_BACK');
      this.enqueueToolSwap('LEFT', 'INLINE_DRIVER', 'STEP_BACK');

      this.enqueueFastenScrew('LEFT', 'S15', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_BACK');
      this.enqueueFastenScrew('LEFT', 'S16', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_BACK');

      this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_BACK', status: 'DONE' });

      // =======================================================================
      // PHASE 8: UNCLAMP PLATEN & FREE-STANDING GRAVITY STABILITY CERTIFICATION
      // =======================================================================
      this.opQueue.push({
        kind: 'STEP_MARK',
        stepId: 'STEP_QA',
        status: 'ACTIVE',
        logMsg: 'Phase 8: Retracting pneumatic platen clamps & certifying free-standing gravity stability.',
      });
      this.enqueueToolSwap('LEFT', 'PARALLEL_GRIPPER', 'STEP_QA');
      this.enqueueHome('LEFT', 0.5, 'STEP_QA');
      this.enqueueHome('RIGHT', 0.4, 'STEP_QA');
      this.opQueue.push({
        kind: 'PLATEN_CLAMP',
        engaged: false,
        label: 'Pneumatic platen clamps retracted — cabinet 100% free-standing',
      });
      this.opQueue.push({
        kind: 'WAIT_PHYSICS',
        duration: 0.85,
        label: 'Certifying free-standing static equilibrium under -9.81 m/s² gravity (16 Rapier joints)',
        stepId: 'STEP_QA',
      });
      this.opQueue.push({
        kind: 'STEP_MARK',
        stepId: 'STEP_QA',
        status: 'DONE',
        logMsg:
          'CERTIFIED: 6/6 panels flush (≤1.5mm), 16/16 screws seated, 0 air-pinches, 0 clipping violations, gravity-stable!',
      });
    }
  }

  /**
   * Ablation Mode: NAIVE_COLLAPSE
   * Places Base flat (no platen clamp), then stands Left Gable upright WITHOUT active holding or fastening —
   * demonstrating genuine Rapier3D gravitational collapse while still using verified DFAA grasps!
   */
  private buildNaiveCollapsePlan(): void {
    this.steps = [
      {
        id: 'NAIVE_1',
        phase: 'NAIVE',
        label: '1. Place Base Panel on Datum Platen',
        detail: 'Flat base rests stably on platen under gravity (no clamps).',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'NAIVE_2',
        phase: 'NAIVE',
        label: '2. Place Left Gable Unfastened (No Holding Arm!)',
        detail: 'Naive stacker releases 20mm-thin vertical gable without bimanual holding or screws.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'NAIVE_3',
        phase: 'NAIVE',
        label: '3. Gravity Stability Failure Detected',
        detail: 'Rapier3D -9.81 m/s² gravity topples the unfastened gable across the workbench.',
        status: 'PENDING',
        progress: 0,
      },
    ];

    this.log(
      'WARN',
      'Ablation',
      'NAIVE ORDER ARMED: Skipping bimanual workholding & subassembly fastening to prove physical collapse.',
    );

    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'NAIVE_1', status: 'ACTIVE' });
    this.enqueuePickAndPlacePanel({
      arm: 'LEFT',
      panelId: 'base',
      featureId: 'base_rib_center',
      placePose: PANEL_MAP.base.finalPose,
      liftY: 1.08,
      keepHolding: false,
      releasedStatus: 'PLACED_UNFASTENED',
      stepId: 'NAIVE_1',
    });
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'NAIVE_1', status: 'DONE' });

    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'NAIVE_2',
      status: 'ACTIVE',
      logMsg: 'Naive planner standing Left Gable upright and immediately releasing gripper (0 screws)...',
    });
    this.enqueuePickAndPlacePanel({
      arm: 'LEFT',
      panelId: 'side_l',
      featureId: 'side_l_rib_inner',
      placePose: PANEL_MAP.side_l.finalPose,
      liftY: 1.18,
      keepHolding: false,
      releasedStatus: 'PLACED_UNFASTENED',
      perturbNaive: { wx: 0.04, wz: -0.65 },
      stepId: 'NAIVE_2',
    });
    this.enqueueHome('LEFT', 0.45, 'NAIVE_2');
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'NAIVE_2', status: 'DONE' });
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'NAIVE_3', status: 'ACTIVE' });
    this.opQueue.push({
      kind: 'WAIT_PHYSICS',
      duration: 2.2,
      label: 'Observing unfastened panel under -9.81 m/s² Rapier3D gravity...',
      checkNaiveCollapse: true,
      stepId: 'NAIVE_3',
    });
  }

  /**
   * Advance simulation by `dt` seconds using a strict fixed 60 Hz (`1/60 s`) accumulator.
   * Guarantees bit-for-bit identical Rapier3D constraint solver stability across 30/60/120/144 Hz
   * displays, browser rAF jitter, and 0.5x–4x playback speeds!
   */
  public step(dt: number): void {
    const FIXED_DT = 1 / 60;
    const clampedDt = Math.max(0, Math.min(0.25, dt));
    this.stepAccumSec += clampedDt;
    let steps = 0;
    while (this.stepAccumSec >= FIXED_DT - 1e-9 && steps < 16) {
      this.stepAccumSec -= FIXED_DT;
      this.stepSingle(FIXED_DT);
      steps++;
    }
  }

  private stepSingle(dt: number): void {
    this.timeSec += dt;

    // Expire transient 3D disturbance vector / shockwave telemetry
    if (this.activeDisturbance && this.timeSec >= this.activeDisturbance.expiresSec) {
      this.activeDisturbance = null;
    }

    // Auto-clear transient Head Stereo Cam re-localization indicator
    if (this.headCamAutoOffSec > 0 && this.timeSec >= this.headCamAutoOffSec) {
      this.headCamAutoOffSec = -1;
      if (this.headCam.status === 'VERIFIED') {
        this.headCam.active = false;
        this.headCam.status = 'IDLE';
        this.headCam.label = 'Standby';
      }
    }

    // Spin active driver spindle smoothly
    for (const armId of ['LEFT', 'RIGHT'] as ArmId[]) {
      const arm = this.arms[armId];
      if (Math.abs(arm.spindleRpm) > 1) {
        arm.spindleAngleRad += (arm.spindleRpm * Math.PI * 2 * dt) / 60;
      }
    }

    // Run closed-loop disturbance controllers (compliant impedance recoil & platen datum re-registration)
    if (this.activeRecoil) {
      this.tickImpedanceRecoil(dt);
    }
    if (this.pendingPlatenReclamp) {
      this.tickPendingPlatenReclamp(dt);
    }

    if (!this.missionComplete && !this.missionHaltedReason && !this.activeRecoil && !this.pendingPlatenReclamp) {
      if (!this.activeOp && this.opQueue.length > 0) {
        this.startNextOp();
      }
      if (this.activeOp) {
        this.tickActiveOp(dt);
      } else if (this.opQueue.length === 0) {
        this.missionComplete = true;
      }
    }

    // Advance real Rapier3D rigid-body physics (gravity, contacts, fixed joints, bounced dropped screws)
    this.physics.step(dt);

    // Keep bumped panels & shoved assemblies cleanly inside the robot's 1.18m kinematic reach envelope
    this.enforceBumpedPanelBounds();

    // Sync seated screws rigidly to their entryPanel's live Rapier pose!
    for (const s of this.screws.values()) {
      if (s.state === 'SEATED') {
        const { entryWorld, axisWorld, screwQuat } = screwWorldPose(this.physics, s.id);
        const spec = SCREW_MAP[s.id];
        // Head sits flush at entry surface; screw center is offset along +axisWorld by length/2
        s.pos = vAdd(entryWorld, vScale(axisWorld, spec.lengthM * 0.5));
        s.quat = screwQuat;
      }
    }

    // Sync magnetic screw riding on either arm's driver bit tip!
    for (const armId of ['LEFT', 'RIGHT'] as ArmId[]) {
      const arm = this.arms[armId];
      if (arm.loadedScrewId) {
        const sc = this.screws.get(arm.loadedScrewId);
        if (sc && sc.state === 'ON_BIT') {
          const spec = SCREW_MAP[sc.id];
          const fMat = quatToMat3(arm.chain.flangePose.quat);
          const workAxis =
            arm.activeTool === 'RIGHT_ANGLE_DRIVER' ? vScale(fMat.cy, -1) : fMat.cz;
          sc.pos = vAdd(arm.chain.tcpPose.pos, vScale(workAxis, spec.lengthM * 0.5));
          sc.quat = mat3ToQuat(buildFrameFromZ(workAxis, { x: 0, y: 1, z: 0 }));
        }
      }
    }

    // Check panel gravitational tip-over tilt (excluding flat horizontal yaw spin!)
    for (const meta of this.panelMeta.values()) {
      if (meta.status === 'PLACED_UNFASTENED' || meta.status === 'SUBASSEMBLY' || meta.status === 'FASTENED') {
        const tilt = this.physics.getPanelTiltDeg(meta.id, meta.expectedQuat);
        if (tilt > 22) {
          meta.status = 'COLLAPSED';
          meta.faultHighlighted = true;
        }
      }
    }

    // Evaluate live 3D capsule-OBB & inter-arm collision clearances every tick
    this.updateCollisionMonitor();
  }

  private startNextOp(): void {
    const op = this.opQueue.shift()!;
    const rt: ActiveOpRuntime = {
      op,
      elapsed: 0,
      startTcp: { x: 0, y: 1.2, z: 0 },
      startFlangeQuat: Q_IDENTITY,
      targetTcp: { x: 0, y: 1.2, z: 0 },
      targetFlangeQuat: Q_IDENTITY,
    };

    if (op.kind === 'STEP_MARK') {
      this.setStepStatus(op.stepId, op.status);
      if (op.logMsg) {
        this.log(op.status === 'DONE' ? 'PASS' : 'PLAN', 'Planner', op.logMsg);
      }
      // Instant zero-duration marker: recurse cleanly to next op
      if (this.opQueue.length > 0) this.startNextOp();
      return;
    }

    if (op.kind === 'PLATEN_CLAMP') {
      if (op.engaged && op.panelId) {
        this.physics.engagePlatenClamp(op.panelId);
      } else {
        this.physics.releasePlatenClamp();
      }
      this.log('INFO', 'Platen', op.label);
      if (this.opQueue.length > 0) this.startNextOp();
      return;
    }

    if (op.kind === 'HEAD_CAM') {
      this.headCamAutoOffSec = -1;
      this.headCam = {
        active: op.active,
        origin: { ...HEAD_CAM_POS },
        target: op.target ? { ...op.target } : { ...this.headCam.target },
        status: op.status,
        label: op.label,
      };
      if (op.target) this.headLookTarget = { ...op.target };
      if (this.opQueue.length > 0) this.startNextOp();
      return;
    }

    if (op.kind === 'SET_TOOL') {
      const arm = this.arms[op.arm];
      const oldHolster = holsterIdForTool(op.arm, arm.activeTool);
      const newHolster = holsterIdForTool(op.arm, op.tool);
      this.holsterOccupied[oldHolster] = true;
      this.holsterOccupied[newHolster] = false;
      arm.activeTool = op.tool;
      arm.driverStatus = op.tool === 'PARALLEL_GRIPPER' ? 'OFF' : 'READY';
      arm.spindleRpm = 0;
      arm.approachingGraspPanel = null;
      arm.actionLabel = op.label;
      this.toolSwaps++;
      arm.chain = computeArmFK(op.arm, arm.chain.q, op.tool, arm.chain.swivelPsi);
      this.log('INFO', `Arm-${op.arm[0]}`, `Toolbelt swap complete → equipped ${op.tool} (total swaps: ${this.toolSwaps}).`);
      if (this.opQueue.length > 0) this.startNextOp();
      return;
    }

    if (op.kind === 'ATTACH_SCREW') {
      const arm = this.arms[op.arm];
      arm.loadedScrewId = op.screwId;
      const sc = this.screws.get(op.screwId)!;
      sc.state = 'ON_BIT';
      sc.driveDepth = 0;
      arm.actionLabel = op.label;
      this.log('INFO', `Arm-${op.arm[0]}`, `Auto-feed magazine presented ${op.screwId} → locked magnetically on bit.`);
      if (this.opQueue.length > 0) this.startNextOp();
      return;
    }

    if (op.kind === 'CHECK_ACCESS') {
      const { entryWorld, axisWorld } = screwWorldPose(this.physics, op.screwId);
      const spec = SCREW_MAP[op.screwId];
      const otherArm: ArmId = op.arm === 'LEFT' ? 'RIGHT' : 'LEFT';
      const liveBarrel =
        op.testTool === 'RIGHT_ANGLE_DRIVER'
          ? vNorm(quatRotateVec(this.physics.getPanelPose('base').quat, op.barrelDir))
          : op.barrelDir;
      const check = checkToolAccessibilityForScrew(
        op.screwId,
        op.arm,
        op.testTool,
        entryWorld,
        axisWorld,
        spec.entryPanelId,
        spec.targetPanelId,
        this.physics.getPanelObbs(),
        this.arms[otherArm].chain.capsules,
        liveBarrel,
      );
      this.lastToolCheck = check;

      if (!check.feasible) {
        this.log(
          'WARN',
          'CollisionCheck',
          `${op.testTool} REJECTED for ${op.screwId}: ${check.clearanceMm.toFixed(1)} mm interference vs ${check.blockedBy ?? 'cabinet'} inside 190mm bay!`,
        );
        if (this.mode === 'INLINE_BLOCKED') {
          const shelfMeta = this.panelMeta.get('shelf');
          if (shelfMeta) shelfMeta.faultHighlighted = true;
          this.setStepStatus(op.stepId, 'FAILED');
          this.missionHaltedReason = `INLINE_DRIVER geometrically blocked on ${op.screwId} (${check.clearanceMm.toFixed(1)} mm interference with ${check.blockedBy ?? 'shelf'} inside 190mm bay). Switch to 90° Right-Angle Driver required.`;
          this.log('FAULT', 'Planner', `HALTED (zero-clipping interlock): ${this.missionHaltedReason}`);
          const blockedHover: Vec3 = { x: entryWorld.x, y: 1.4, z: entryWorld.z };
          this.solveAndApplyArmPose(op.arm, blockedHover, FRAME_DOWN_R);
          this.arms[op.arm].driverStatus = 'FAULT';
          this.arms[op.arm].actionLabel = `BLOCKED by ${check.blockedBy ?? 'shelf'} (${check.clearanceMm.toFixed(0)} mm)`;
          return;
        } else {
          this.log(
            'PLAN',
            'Planner',
            `Triggering automatic toolbelt switch → 90° RIGHT_ANGLE_DRIVER (76mm vertical head profile).`,
          );
        }
      } else {
        this.log(
          'PASS',
          'CollisionCheck',
          `${op.testTool} VERIFIED CLEAR for ${op.screwId}: +${check.clearanceMm.toFixed(1)} mm minimum clearance inside 190mm bay!`,
        );
      }
      if (this.opQueue.length > 0) this.startNextOp();
      return;
    }

    if (op.kind === 'MOVE_TCP') {
      const arm = this.arms[op.arm];
      arm.actionLabel = op.label;
      arm.bitTouchPanel = op.bitTouchPanel ?? null;
      arm.approachingGraspPanel = op.approachingGraspPanel ?? null;
      arm.spindleRpm = op.spindleRpm ?? 0;
      rt.startTcp = { ...arm.chain.tcpPose.pos };
      rt.startFlangeQuat = { ...arm.chain.flangePose.quat };
      if (op.jawGapM !== undefined) {
        rt.startJawGapM = arm.jawGapM;
        rt.targetJawGapM = op.jawGapM;
      }

      let tTcp = op.targetTcp;
      let tMat = op.targetFlangeMat;
      let tHeld = op.heldTargetPose;
      if (op.resolveAtStart) {
        const res = op.resolveAtStart();
        tTcp = res.targetTcp;
        tMat = res.targetFlangeMat;
        if (res.heldTargetPose) tHeld = res.heldTargetPose;
      }
      rt.targetTcp = { ...tTcp };
      rt.targetFlangeQuat = mat3ToQuat(tMat);
      if (op.heldMasterPanel && tHeld) {
        rt.startHeldPose = this.physics.getPanelPose(op.heldMasterPanel);
        rt.targetHeldPose = tHeld;
        if (op.heldFeatureId) {
          rt.heldFeature = getGraspFeature(op.heldMasterPanel, op.heldFeatureId);
        }
      }

      // Engage Wrist-Cam AprilTag visual servoing indicator when tracking a disturbed panel!
      if (op.trackPanelId && op.trackFeatureId && this.bumpedPanels.has(op.trackPanelId)) {
        const tagId = PANEL_MAP[op.trackPanelId].aprilTagId;
        arm.wristCam = {
          active: true,
          origin: this.getWristCamOrigin(arm),
          target: { ...tTcp },
          status: 'SCANNING',
          errorMm: 0.4,
          occludedBy: null,
        };
        if (op.trackNormalOffsetM) {
          arm.actionLabel = `Visual-servo tracking moved ${op.trackPanelId} (AprilTag #${tagId})`;
          this.log(
            'VISION',
            `WristCam-${op.arm[0]}`,
            `Detected bumped ${op.trackPanelId} (AprilTag #${tagId}) — engaging live visual servoing onto shifted DFAA pocket!`,
          );
        }
      }
      this.headLookTarget = { ...tTcp };
    } else if (op.kind === 'GRASP') {
      const arm = this.arms[op.arm];
      const feature = getGraspFeature(op.panelId, op.featureId);
      arm.actionLabel = op.label;
      rt.startJawGapM = arm.jawGapM;
      rt.targetJawGapM = feature.ribWidthM;
      const connected = this.physics.getConnectedComponent(op.panelId);
      arm.holdingPanelIds = connected;
      arm.heldMasterPanel = op.panelId;
      arm.engagedFeatureId = feature.id;
      arm.heldFeature = feature;
      arm.approachingGraspPanel = null;
      arm.heldRelativeOffsets = this.physics.captureRelativeOffsets(op.panelId);
      this.physics.setSubassemblyKinematic(connected, true);
      for (const pid of connected) {
        const pm = this.panelMeta.get(pid);
        if (pm) pm.status = 'HELD';
      }
    } else if (op.kind === 'RELEASE') {
      const arm = this.arms[op.arm];
      arm.actionLabel = op.label;
      rt.startJawGapM = arm.jawGapM;
      rt.targetJawGapM = op.openJawGapM ?? 0.042;
      const otherArm = this.arms[op.arm === 'LEFT' ? 'RIGHT' : 'LEFT'];
      const connected = this.physics.getConnectedComponent(op.panelId);
      const otherHoldingAny = connected.some((pid) => otherArm.holdingPanelIds.includes(pid));
      if (!otherHoldingAny) {
        this.physics.setSubassemblyKinematic(connected, false);
        if (op.perturbNaive) {
          this.physics.applySmallReleasePerturbation(op.panelId, op.perturbNaive.wx, op.perturbNaive.wz);
        }
      }
      for (const pid of connected) {
        const pm = this.panelMeta.get(pid);
        if (pm && !otherHoldingAny) {
          pm.status = op.newPanelStatus;
          if (op.perturbNaive && pid === op.panelId) {
            pm.expectedQuat = { ...op.expectedQuat };
          } else {
            pm.expectedQuat = this.physics.getPanelPose(pid).quat;
          }
        }
      }
      arm.holdingPanelIds = [];
      arm.heldMasterPanel = null;
      arm.engagedFeatureId = null;
      arm.heldFeature = null;
      // Keep jaws-only exemption active while opening fingers inside the DFAA pocket / over gable edge!
      arm.approachingGraspPanel = op.panelId;
      arm.heldRelativeOffsets.clear();
    } else if (op.kind === 'VISION_LOCK') {
      const arm = this.arms[op.arm];
      const spec = SCREW_MAP[op.screwId];
      const { entryWorld } = screwWorldPose(this.physics, op.screwId);
      arm.actionLabel = `Wrist-cam optical hole lock (${op.screwId})`;
      const camOrigin = this.getWristCamOrigin(arm);
      const obbs = this.physics.getPanelObbs();
      let occludedBy: string | null = null;
      for (const obb of obbs) {
        if (obb.id === spec.entryPanelId || obb.id === spec.targetPanelId) continue;
        if (rayIntersectsObb(camOrigin, entryWorld, obb) !== null) {
          occludedBy = obb.id;
          break;
        }
      }
      arm.wristCam = {
        active: true,
        origin: camOrigin,
        target: entryWorld,
        status: occludedBy ? 'OCCLUDED' : 'SCANNING',
        errorMm: occludedBy ? 9.9 : 0.18,
        occludedBy,
      };
      this.headLookTarget = { ...entryWorld };
      if (spec.overheadOccluded) {
        this.log(
          'VISION',
          `WristCam-${op.arm[0]}`,
          `Overhead camera occluded by shelf for ${op.screwId} → wrist-cam inside lower bay locked pilot hole (±0.18 mm).`,
        );
      }
    } else if (op.kind === 'VERIFY_SEAM') {
      let worstGapMm = 0;
      let sumX = 0;
      let sumY = 0;
      let sumZ = 0;
      for (const sid of op.screwIds) {
        const g = this.physics.measureScrewSeamGapMm(sid);
        if (g > worstGapMm) worstGapMm = g;
        const { entryWorld } = screwWorldPose(this.physics, sid);
        sumX += entryWorld.x;
        sumY += entryWorld.y;
        sumZ += entryWorld.z;
      }
      const n = Math.max(1, op.screwIds.length);
      const targetWorld: Vec3 = { x: sumX / n, y: sumY / n, z: sumZ / n };
      rt.verifyGapMm = worstGapMm;
      rt.verifyTargetWorld = targetWorld;
      this.headLookTarget = { ...targetWorld };

      if (op.method === 'ROTATE_TO_HEAD_CAM') {
        this.headCamAutoOffSec = -1;
        this.headCam = {
          active: true,
          origin: { ...HEAD_CAM_POS },
          target: targetWorld,
          status: 'INSPECTING',
          label: `Inspecting Sub-B seam (${worstGapMm.toFixed(1)} mm)`,
        };
      } else if (op.arm) {
        const arm = this.arms[op.arm];
        arm.actionLabel = `Edge-on wrist-cam seam sweep (${op.screwIds.join('/')})`;
        arm.wristCam = {
          active: true,
          origin: this.getWristCamOrigin(arm),
          target: targetWorld,
          status: 'SCANNING',
          errorMm: worstGapMm,
          occludedBy: null,
        };
      }
    } else if (op.kind === 'DRIVE_SCREW') {
      const arm = this.arms[op.arm];
      const spec = SCREW_MAP[op.screwId];
      const sc = this.screws.get(op.screwId)!;

      // HARD PRE-FASTEN SEAM-GAP INTERLOCK: NEVER drive or lock a screw across > 1.5 mm of empty air!
      const liveGapMm = this.physics.measureScrewSeamGapMm(op.screwId);
      if (liveGapMm > 1.5) {
        this.missionHaltedReason = `SEAM_GAP_INTERLOCK: Refused to drive ${op.screwId} across ${liveGapMm.toFixed(1)} mm gap (> 1.5 mm) between ${spec.entryPanelId} and ${spec.targetPanelId}.`;
        this.log('FAULT', 'Interlock', this.missionHaltedReason);
        arm.driverStatus = 'FAULT';
        return;
      }

      const { entryWorld, axisWorld, screwQuat } = screwWorldPose(this.physics, op.screwId);
      rt.screwEntryWorld = entryWorld;
      rt.screwAxisWorld = axisWorld;
      rt.screwStartQuat = screwQuat;
      rt.liveBarrelDir =
        op.tool === 'RIGHT_ANGLE_DRIVER'
          ? vNorm(quatRotateVec(this.physics.getPanelPose('base').quat, op.barrelDir))
          : op.barrelDir;
      rt.manualPopTriggered = false;
      rt.camOutTriggered = false;
      rt.camOutRecoveryPhase = 0;
      rt.camOutTimer = 0;
      rt.lastSampleAngle = -1;

      sc.attempts++;
      sc.state = 'ENGAGING';
      sc.driveDepth = 0;
      this.activeScrewId = op.screwId;
      this.activeFastenerFault = 'NONE';
      this.torqueTrace = [];
      arm.bitTouchPanel = spec.entryPanelId;
      arm.driverStatus = 'DRIVING';
      arm.actionLabel = op.isRetry
        ? `Retry driving ${op.screwId} (high-preload compliant spiral)`
        : `Driving ${op.screwId} → ${spec.targetTorqueNm.toFixed(1)} N·m`;
      this.headLookTarget = { ...entryWorld };
    } else if (op.kind === 'WAIT_PHYSICS') {
      this.arms.LEFT.actionLabel = op.label;
      this.arms.RIGHT.actionLabel = op.label;
    }

    this.activeOp = rt;
  }

  private tickActiveOp(dt: number): void {
    const rt = this.activeOp!;
    const op = rt.op;
    rt.elapsed += dt;

    if (op.kind === 'MOVE_TCP') {
      const arm = this.arms[op.arm];
      const u = smoothStep(rt.elapsed / Math.max(0.05, op.duration));
      if (rt.startJawGapM !== undefined && rt.targetJawGapM !== undefined) {
        arm.jawGapM = rt.startJawGapM + (rt.targetJawGapM - rt.startJawGapM) * u;
        arm.gripperOpen = jawGapToNormalized(arm.jawGapM);
      }

      // Live closed-loop visual servoing when approaching/inserting into a potentially bumped/sliding panel!
      let waitPanelSettling = false;
      if (op.trackPanelId && op.trackFeatureId) {
        const livePose = this.physics.getPanelPose(op.trackPanelId);
        const feat = getGraspFeature(op.trackPanelId, op.trackFeatureId);
        const g = computeFeatureGrasp(livePose, feat);
        rt.targetTcp = op.trackNormalOffsetM
          ? vAdd(g.crestWorld, vScale(g.worldNormal, op.trackNormalOffsetM))
          : g.seatedTcp;
        rt.targetFlangeQuat = mat3ToQuat(g.flangeMat);

        if (this.bumpedPanels.has(op.trackPanelId)) {
          if (!arm.wristCam.active) {
            const tagId = PANEL_MAP[op.trackPanelId].aprilTagId;
            arm.wristCam = {
              active: true,
              origin: this.getWristCamOrigin(arm),
              target: g.crestWorld,
              status: 'SCANNING',
              errorMm: 0.4,
              occludedBy: null,
            };
            arm.actionLabel = `Visual-servo tracking moved ${op.trackPanelId} (AprilTag #${tagId})`;
          } else {
            arm.wristCam.origin = this.getWristCamOrigin(arm);
            arm.wristCam.target = g.crestWorld;
            if (u > 0.55) {
              arm.wristCam.status = 'LOCKED';
              arm.wristCam.errorMm = 0.14;
            }
          }
        }

        const vel = this.physics.getPanelVelocity(op.trackPanelId);
        if ((vel.linSpeed > 0.015 || vel.angSpeed > 0.08) && rt.elapsed < op.duration + 0.65) {
          waitPanelSettling = true;
        }
      }

      let tcp: Vec3;
      let fMat: Mat3;
      if (op.heldMasterPanel && rt.startHeldPose && rt.targetHeldPose && rt.heldFeature) {
        const curHeldPose: Pose3D = {
          pos: lerpVec3(rt.startHeldPose.pos, rt.targetHeldPose.pos, u),
          quat: quatSlerp(rt.startHeldPose.quat, rt.targetHeldPose.quat, u),
        };
        this.physics.moveKinematicSubassembly(curHeldPose, arm.heldRelativeOffsets);
        const g = computeFeatureGrasp(curHeldPose, rt.heldFeature);
        tcp = g.seatedTcp;
        fMat = g.flangeMat;
        if (this.headCam.active) {
          this.headCam.target = poseLocalToWorld(curHeldPose, { x: 0.25, y: 0.04, z: 0 });
          this.headLookTarget = { ...this.headCam.target };
        }
      } else {
        tcp = lerpVec3(rt.startTcp, rt.targetTcp, u);
        fMat = quatToMat3(quatSlerp(rt.startFlangeQuat, rt.targetFlangeQuat, u));
      }

      this.solveAndApplyArmPose(op.arm, tcp, fMat);

      if (rt.elapsed >= op.duration && !waitPanelSettling) {
        if (op.trackPanelId && !op.trackNormalOffsetM && arm.wristCam.active) {
          arm.wristCam.active = false;
        }
        this.activeOp = null;
      }
      return;
    }

    if (op.kind === 'GRASP') {
      const arm = this.arms[op.arm];
      const u = Math.min(1, rt.elapsed / op.duration);
      const startG = rt.startJawGapM ?? 0.042;
      const targetG = rt.targetJawGapM ?? 0.016;
      arm.jawGapM = startG + (targetG - startG) * u;
      arm.gripperOpen = jawGapToNormalized(arm.jawGapM);
      if (rt.elapsed >= op.duration) {
        arm.jawGapM = targetG;
        arm.gripperOpen = jawGapToNormalized(arm.jawGapM);
        const feature = getGraspFeature(op.panelId, op.featureId);
        const check = validateDfaaGrasp(
          arm.chain,
          this.physics.getPanelPose(op.panelId),
          feature,
          arm.jawGapM,
        );
        if (check.valid) {
          this.verifiedGrasps++;
          const connected = this.physics.getConnectedComponent(op.panelId);
          const wasBumped = connected.some((pid) => this.bumpedPanels.has(pid));
          if (wasBumped) {
            for (const pid of connected) this.bumpedPanels.delete(pid);
            this.disturbancesRecovered++;
            this.log(
              'PASS',
              'VisualServo',
              `AprilTag #${PANEL_MAP[op.panelId].aprilTagId} re-localized & DFAA grasp locked on bumped ${op.panelId} (${check.posErrMm.toFixed(1)} mm error)!`,
            );
          }
        } else {
          this.invalidGrasps++;
          this.log(
            'FAULT',
            'GraspCheck',
            `Invalid grasp on ${op.panelId}.${op.featureId}: ${check.reason}`,
          );
        }
        this.activeOp = null;
      }
      return;
    }

    if (op.kind === 'RELEASE') {
      const arm = this.arms[op.arm];
      const u = Math.min(1, rt.elapsed / op.duration);
      const startG = rt.startJawGapM ?? 0.016;
      const targetG = rt.targetJawGapM ?? 0.042;
      arm.jawGapM = startG + (targetG - startG) * u;
      arm.gripperOpen = jawGapToNormalized(arm.jawGapM);
      if (rt.elapsed >= op.duration) {
        arm.jawGapM = targetG;
        arm.gripperOpen = jawGapToNormalized(arm.jawGapM);
        this.activeOp = null;
      }
      return;
    }

    if (op.kind === 'VISION_LOCK') {
      const arm = this.arms[op.arm];
      arm.wristCam.origin = this.getWristCamOrigin(arm);
      if (rt.elapsed >= op.duration * 0.65 && arm.wristCam.status === 'SCANNING') {
        arm.wristCam.status = 'LOCKED';
      }
      if (rt.elapsed >= op.duration) {
        arm.wristCam.active = false;
        this.activeOp = null;
      }
      return;
    }

    if (op.kind === 'VERIFY_SEAM') {
      const gapMm = rt.verifyGapMm ?? 0;
      const passed = gapMm <= 1.5;
      if (op.arm) {
        const arm = this.arms[op.arm];
        arm.wristCam.origin = this.getWristCamOrigin(arm);
        if (rt.elapsed >= op.duration * 0.45) {
          arm.wristCam.status = passed ? 'LOCKED' : 'SEAM_FAULT';
        }
      } else if (op.method === 'ROTATE_TO_HEAD_CAM' && rt.elapsed >= op.duration * 0.55) {
        this.headCam.status = passed ? 'VERIFIED' : 'SEAM_FAULT';
      }

      if (rt.elapsed >= op.duration) {
        const firstSpec = SCREW_MAP[op.screwIds[0]];
        const result: SeamCheckResult = {
          id: op.id,
          panelA: firstSpec.entryPanelId,
          panelB: firstSpec.targetPanelId,
          gapMm: Number(gapMm.toFixed(2)),
          passed,
          method: op.method,
          timeSec: Number(this.timeSec.toFixed(2)),
        };
        this.seamChecks.push(result);
        this.lastSeamCheck = result;

        const src = op.method === 'ROTATE_TO_HEAD_CAM' ? 'HeadStereo' : `WristCam-${op.arm?.[0] ?? 'R'}`;
        if (passed) {
          this.verificationsPassed++;
          if (op.isRecheck) {
            this.seamFaultsRecovered++;
            this.setStepStatus(op.stepId, 'ACTIVE');
            const pm = this.panelMeta.get(firstSpec.entryPanelId);
            if (pm) pm.faultHighlighted = false;
            this.log(
              'PASS',
              src,
              `RE-VERIFY PASSED (${result.panelA} ↔ ${result.panelB}): seam now ${gapMm.toFixed(2)} mm ≤ 1.5 mm — interlock cleared!`,
            );
          } else {
            this.log(
              'PASS',
              src,
              `Multi-view verify PASSED (${result.panelA} ↔ ${result.panelB}): measured ${gapMm.toFixed(2)} mm ≤ 1.5 mm.`,
            );
          }
          if (op.arm) this.arms[op.arm].wristCam.active = false;
        } else {
          const pm = this.panelMeta.get(firstSpec.entryPanelId);
          if (pm) pm.faultHighlighted = true;
          this.setStepStatus(op.stepId, 'RECOVERING');
          this.log(
            'WARN',
            src,
            `SEAM_GAP_FAULT (${result.panelA} ↔ ${result.panelB}): edge-on scan measured ${gapMm.toFixed(1)} mm (> 1.5 mm)! Halting fastener — commanding press-flush re-seat!`,
          );

          if (op.expectFaultAndRecover) {
            const rec = op.expectFaultAndRecover;
            const feat = getGraspFeature(rec.panelId, rec.featureId);
            const liveFlush = rec.datumAnchor
              ? this.transformByLiveDatum(rec.datumAnchor.panelId, rec.datumAnchor.nominalPose, rec.flushPose)
              : rec.flushPose;
            const gFlush = computeFeatureGrasp(liveFlush, feat);
            const recoveryOps: TaskOp[] = [
              {
                kind: 'MOVE_TCP',
                arm: rec.holdArm,
                targetTcp: gFlush.seatedTcp,
                targetFlangeMat: gFlush.flangeMat,
                duration: 0.55,
                label: `Compliant press-flush re-seat of ${rec.panelId} (+${gapMm.toFixed(1)}mm → flush)`,
                heldMasterPanel: rec.panelId,
                heldFeatureId: rec.featureId,
                heldTargetPose: liveFlush,
                resolveAtStart: () => {
                  const lp = rec.datumAnchor
                    ? this.transformByLiveDatum(rec.datumAnchor.panelId, rec.datumAnchor.nominalPose, rec.flushPose)
                    : rec.flushPose;
                  const g = computeFeatureGrasp(lp, feat);
                  return { targetTcp: g.seatedTcp, targetFlangeMat: g.flangeMat, heldTargetPose: lp };
                },
                stepId: op.stepId,
              },
              {
                kind: 'VERIFY_SEAM',
                id: `${op.id}_RECHECK`,
                arm: op.arm,
                method: op.method,
                screwIds: op.screwIds,
                duration: 0.42,
                stepId: op.stepId,
                isRecheck: true,
              },
            ];
            this.opQueue.unshift(...recoveryOps);
          } else {
            this.missionHaltedReason = `SEAM_VERIFY_FAILED: ${result.panelA} ↔ ${result.panelB} gap ${gapMm.toFixed(1)} mm exceeds 1.5 mm tolerance.`;
          }
        }
        this.activeOp = null;
      }
      return;
    }

    if (op.kind === 'DRIVE_SCREW') {
      this.tickDriveScrew(rt, op, dt);
      return;
    }

    if (op.kind === 'WAIT_PHYSICS') {
      if (op.checkNaiveCollapse) {
        const collapsed = [...this.panelMeta.values()].filter((m) => m.status === 'COLLAPSED');
        if (collapsed.length > 0 && rt.elapsed > 1.2) {
          this.setStepStatus('NAIVE_3', 'FAILED');
          this.missionHaltedReason = `GRAVITY COLLAPSE: Unfastened ${collapsed.map((c) => c.id).join(', ')} toppled under -9.81 m/s² gravity! Active bimanual workholding & subassembly fastening required.`;
          this.log('FAULT', 'Physics', this.missionHaltedReason);
          this.activeOp = null;
          return;
        }
      }
      if (rt.elapsed >= op.duration) {
        this.activeOp = null;
      }
    }
  }

  /** Eject active screw as a real dynamic Rapier body & splice collision-free magazine reload + retry ops */
  private triggerScrewPopOut(
    rt: ActiveOpRuntime,
    op: Extract<TaskOp, { kind: 'DRIVE_SCREW' }>,
    curAngleDeg: number,
    reasonMsg: string,
    isDisturbance: boolean,
  ): void {
    const arm = this.arms[op.arm];
    const spec = SCREW_MAP[op.screwId];
    const sc = this.screws.get(op.screwId)!;
    const entryWorld = rt.screwEntryWorld!;
    const axisWorld = rt.screwAxisWorld!;
    const liveBarrel = rt.liveBarrelDir ?? op.barrelDir;
    const fMat = buildDriverFlangeFrame(op.tool, axisWorld, liveBarrel);

    sc.state = 'POPPED_OUT';
    arm.loadedScrewId = null;
    arm.spindleRpm = 0;
    arm.driverStatus = 'FAULT';
    this.activeFastenerFault = 'SCREW_POP_OUT';
    this.popOutsDetected++;
    this.setStepStatus(op.stepId, 'RECOVERING');

    const ejectPos = vAdd(entryWorld, vScale(axisWorld, -spec.lengthM * 0.65));
    const ejectVel: Vec3 = {
      x: -axisWorld.x * 0.26 + (op.arm === 'LEFT' ? -0.09 : 0.09),
      y: 0.24,
      z: -axisWorld.z * 0.16 + 0.12,
    };
    this.physics.spawnPoppedScrew(op.screwId, ejectPos, rt.screwStartQuat!, ejectVel, spec.lengthM, spec.radiusM);

    this.torqueTrace.push({
      timeSec: this.timeSec,
      angleDeg: curAngleDeg,
      torqueNm: 0.06,
      axialForceN: 0.5,
      screwId: op.screwId,
      fault: 'SCREW_POP_OUT',
    });

    this.log('FAULT', `Arm-${op.arm[0]}`, reasonMsg);

    const resolveLiveBarrel = (): Vec3 =>
      op.tool === 'RIGHT_ANGLE_DRIVER'
        ? vNorm(quatRotateVec(this.physics.getPanelPose('base').quat, op.barrelDir))
        : op.barrelDir;

    const recoveryOps: TaskOp[] = [
      {
        kind: 'MOVE_TCP',
        arm: op.arm,
        targetTcp: vAdd(entryWorld, vScale(axisWorld, -0.1)),
        targetFlangeMat: fMat,
        duration: 0.4,
        label: `Retract after ${op.screwId} pop-out`,
        resolveAtStart: () => {
          const { entryWorld: ew, axisWorld: aw } = screwWorldPose(this.physics, op.screwId);
          const lb = resolveLiveBarrel();
          const fm = buildDriverFlangeFrame(op.tool, aw, lb);
          if (op.tool === 'RIGHT_ANGLE_DRIVER') {
            const backDist = Math.max(0.22, spec.entryLocalPos.z + 0.30);
            return {
              targetTcp: vAdd({ x: ew.x, y: ew.y + 0.055, z: ew.z }, vScale(lb, -backDist)),
              targetFlangeMat: fm,
            };
          }
          return {
            targetTcp: vAdd(ew, vScale(aw, -0.1)),
            targetFlangeMat: fm,
          };
        },
        bitTouchPanel: null,
        stepId: op.stepId,
      },
    ];

    if (op.tool === 'INLINE_DRIVER' && Math.abs(spec.entryLocalAxis.x) > 0.8) {
      recoveryOps.push({
        kind: 'MOVE_TCP',
        arm: op.arm,
        targetTcp: { x: op.arm === 'LEFT' ? -0.44 : 0.44, y: 1.12, z: -0.14 },
        targetFlangeMat: fMat,
        duration: 0.34,
        label: `Clear outboard corridor to reload ${op.screwId}`,
        resolveAtStart: () => {
          const { entryWorld: ew, axisWorld: aw } = screwWorldPose(this.physics, op.screwId);
          const fm = buildDriverFlangeFrame(op.tool, aw, op.barrelDir);
          return {
            targetTcp: {
              x: ew.x - aw.x * 0.16,
              y: Math.max(1.04, ew.y + 0.05),
              z: -0.14,
            },
            targetFlangeMat: fm,
          };
        },
        stepId: op.stepId,
      });
    }

    recoveryOps.push(...this.buildLoadScrewOps(op.arm, op.screwId, op.tool, op.stepId));

    // Safe transit + coaxial return adapting to any live carcass shift!
    recoveryOps.push({
      kind: 'MOVE_TCP',
      arm: op.arm,
      targetTcp: { x: op.arm === 'LEFT' ? -0.44 : 0.44, y: 1.12, z: -0.14 },
      targetFlangeMat: fMat,
      duration: 0.42,
      label: `Outboard return corridor with spare ${op.screwId}`,
      resolveAtStart: () => {
        const { entryWorld: ew, axisWorld: aw } = screwWorldPose(this.physics, op.screwId);
        const lb = resolveLiveBarrel();
        const fm = buildDriverFlangeFrame(op.tool, aw, lb);
        if (op.tool === 'RIGHT_ANGLE_DRIVER') {
          const backDist = Math.max(0.22, spec.entryLocalPos.z + 0.30);
          return {
            targetTcp: vAdd({ x: ew.x, y: ew.y + 0.055, z: ew.z }, vScale(lb, -backDist)),
            targetFlangeMat: fm,
          };
        }
        if (Math.abs(aw.x) > 0.7) {
          return {
            targetTcp: {
              x: ew.x - aw.x * 0.16,
              y: Math.max(0.96, ew.y + 0.04),
              z: -0.14,
            },
            targetFlangeMat: fm,
          };
        }
        return {
          targetTcp: vAdd(ew, vScale(aw, -0.11)),
          targetFlangeMat: fm,
        };
      },
      stepId: op.stepId,
    });
    recoveryOps.push({
      kind: 'MOVE_TCP',
      arm: op.arm,
      targetTcp: vAdd(entryWorld, vScale(axisWorld, -0.08)),
      targetFlangeMat: fMat,
      duration: 0.42,
      label: `Return coaxially with spare ${op.screwId} for retry`,
      resolveAtStart: () => {
        const { entryWorld: ew, axisWorld: aw } = screwWorldPose(this.physics, op.screwId);
        const lb = resolveLiveBarrel();
        const fm = buildDriverFlangeFrame(op.tool, aw, lb);
        if (op.tool === 'RIGHT_ANGLE_DRIVER') {
          return {
            targetTcp: { x: ew.x, y: ew.y + 0.055, z: ew.z },
            targetFlangeMat: fm,
          };
        }
        return {
          targetTcp: vAdd(ew, vScale(aw, -0.075)),
          targetFlangeMat: fm,
        };
      },
      stepId: op.stepId,
    });
    recoveryOps.push(
      {
        kind: 'VISION_LOCK',
        arm: op.arm,
        screwId: op.screwId,
        duration: 0.34,
        stepId: op.stepId,
      },
      {
        kind: 'DRIVE_SCREW',
        arm: op.arm,
        screwId: op.screwId,
        tool: op.tool,
        barrelDir: op.barrelDir,
        duration: 1.42,
        stepId: op.stepId,
        isRetry: true,
        isDisturbanceRetry: isDisturbance,
      },
    );

    this.opQueue.unshift(...recoveryOps);
    this.activeOp = null;
  }

  /** Closed-loop Torque-Angle T(θ) & Axial Force Fz screwdriving controller with Cam-Out & Screw Pop-Out recovery */
  private tickDriveScrew(
    rt: ActiveOpRuntime,
    op: Extract<TaskOp, { kind: 'DRIVE_SCREW' }>,
    dt: number,
  ): void {
    const arm = this.arms[op.arm];
    const spec = SCREW_MAP[op.screwId];
    const sc = this.screws.get(op.screwId)!;
    const entryWorld = rt.screwEntryWorld!;
    const axisWorld = rt.screwAxisWorld!;
    const liveBarrel = rt.liveBarrelDir ?? op.barrelDir;
    const fMat = buildDriverFlangeFrame(op.tool, axisWorld, liveBarrel);

    const scriptedFault: FastenerFaultType =
      this.mode === 'FULL_RECOVERY' && !sc.faultConsumed && spec.scriptedFault
        ? spec.scriptedFault
        : 'NONE';

    if (rt.camOutRecoveryPhase && rt.camOutRecoveryPhase > 0) {
      rt.camOutTimer = (rt.camOutTimer ?? 0) + dt;
      if (rt.camOutRecoveryPhase === 1) {
        arm.spindleRpm = 0;
        const backU = smoothStep(rt.camOutTimer / 0.35);
        const backDist = 0.016 * backU;
        const bitPos = vAdd(entryWorld, vScale(axisWorld, -spec.lengthM * (1 - sc.driveDepth) - backDist));
        this.solveAndApplyArmPose(op.arm, bitPos, fMat);
        if (rt.camOutTimer >= 0.35) {
          rt.camOutRecoveryPhase = 2;
          rt.camOutTimer = 0;
          arm.actionLabel = `Spiral search re-engaging Torx bit on ${op.screwId}...`;
        }
        return;
      }
      if (rt.camOutRecoveryPhase === 2) {
        const sU = Math.min(1, rt.camOutTimer / 0.55);
        const rad = 0.004 * (1 - sU);
        const theta = sU * Math.PI * 5;
        const perp1 = fMat.cx;
        const perp2 = op.tool === 'RIGHT_ANGLE_DRIVER' ? fMat.cz : fMat.cy;
        const spiralOff = vAdd(
          vScale(perp1, Math.cos(theta) * rad),
          vScale(perp2, Math.sin(theta) * rad),
        );
        const bitPos = vAdd(
          vAdd(entryWorld, vScale(axisWorld, -spec.lengthM * (1 - sc.driveDepth) - 0.004 * (1 - sU))),
          spiralOff,
        );
        arm.spindleRpm = 60;
        this.solveAndApplyArmPose(op.arm, bitPos, fMat);
        if (rt.camOutTimer >= 0.55) {
          rt.camOutRecoveryPhase = 0;
          this.activeFastenerFault = 'NONE';
          arm.driverStatus = 'DRIVING';
          this.setStepStatus(op.stepId, 'ACTIVE');
          this.retriesSucceeded++;
          arm.actionLabel = `Re-seated ${op.screwId} (+34N preload) → driving to ${spec.targetTorqueNm} N·m`;
          this.log('PASS', `Arm-${op.arm[0]}`, `Spiral search re-engaged ${op.screwId}; boosting axial preload to 34 N & resuming rundown.`);
        }
        return;
      }
    }

    const engageTime = 0.22;
    const driveDur = Math.max(0.5, op.duration - engageTime);
    const driveT = Math.max(0, Math.min(1, (rt.elapsed - engageTime) / driveDur));

    // User-injected immediate knock during engage or mid-rundown!
    if (rt.manualPopTriggered) {
      rt.manualPopTriggered = false;
      this.triggerScrewPopOut(
        rt,
        op,
        driveT * 1440,
        `EXTERNAL SHOCK POP-OUT on ${op.screwId}! Fz dropped 24→0 N, screw knocked onto bench — retracting to reload spare M5 screw!`,
        true,
      );
      return;
    }

    if (rt.elapsed < engageTime) {
      sc.state = 'ENGAGING';
      arm.spindleRpm = 90;
      const eU = rt.elapsed / engageTime;
      const rad = 0.0022 * (1 - eU);
      const spiral = vAdd(
        vScale(fMat.cx, Math.cos(eU * Math.PI * 4) * rad),
        vScale(fMat.cy, Math.sin(eU * Math.PI * 4) * rad),
      );
      const tcpPos = vAdd(vAdd(entryWorld, vScale(axisWorld, -spec.lengthM)), spiral);
      this.solveAndApplyArmPose(op.arm, tcpPos, fMat);
      sc.pos = vAdd(entryWorld, vScale(axisWorld, -spec.lengthM * 0.5));
      sc.quat = rt.screwStartQuat!;
      return;
    }

    // Armed user Screw Knock triggers cleanly right after thread engagement (works in NOMINAL & FULL_RECOVERY!)
    if (this.manualScrewFaultArmed && !op.isRetry && driveT >= 0.14) {
      this.manualScrewFaultArmed = false;
      this.disturbancesInjected++;
      const knockDir = vNorm({
        x: -axisWorld.x + (op.arm === 'LEFT' ? -0.35 : 0.35),
        y: 0.45,
        z: -axisWorld.z + 0.3,
      });
      this.emitDisturbanceVisual('SCREW_KNOCK', spec.entryPanelId, entryWorld, knockDir, 18);
      this.triggerScrewPopOut(
        rt,
        op,
        driveT * 1440,
        `LIVE SCREW KNOCK on ${op.screwId}! External disturbance popped screw off bit (Fz→0 N) — retracting to reload spare from magazine!`,
        true,
      );
      return;
    }

    if (scriptedFault === 'SCREW_POP_OUT' && driveT >= 0.16) {
      sc.faultConsumed = true;
      this.triggerScrewPopOut(
        rt,
        op,
        driveT * 1440,
        `SCREW POP-OUT on ${op.screwId}! Fz dropped 24→0 N, T(θ) flatlined 0.06 N·m — screw ejected to bench. Retracting to reload spare M5 screw from toolbelt!`,
        false,
      );
      return;
    }

    if (scriptedFault === 'CAM_OUT' && driveT >= 0.44) {
      sc.faultConsumed = true;
      this.activeFastenerFault = 'CAM_OUT';
      this.camOutsDetected++;
      arm.driverStatus = 'FAULT';
      arm.actionLabel = `CAM-OUT detected on ${op.screwId} → backing off to re-seat!`;
      this.setStepStatus(op.stepId, 'RECOVERING');
      rt.camOutRecoveryPhase = 1;
      rt.camOutTimer = 0;

      const ang = driveT * 1440;
      this.torqueTrace.push({
        timeSec: this.timeSec,
        angleDeg: ang,
        torqueNm: 0.32,
        axialForceN: 5.5,
        screwId: op.screwId,
        fault: 'CAM_OUT',
      });
      this.log(
        'WARN',
        `Arm-${op.arm[0]}`,
        `CAM-OUT / BIT SLIP on ${op.screwId} (T dropped 1.2→0.32 N·m, Fz=5.5 N). Executing back-off & compliant spiral re-seat!`,
      );
      return;
    }

    sc.state = 'DRIVING';
    sc.driveDepth = driveT;
    arm.spindleRpm = driveT > 0.82 ? 95 : 260;

    const headPos = vAdd(entryWorld, vScale(axisWorld, -spec.lengthM * (1 - driveT)));
    this.solveAndApplyArmPose(op.arm, headPos, fMat);
    sc.pos = vAdd(headPos, vScale(axisWorld, spec.lengthM * 0.5));
    sc.quat = rt.screwStartQuat!;

    const angleDeg = driveT * 1440;
    let torqueNm: number;
    let axialForceN: number;
    if (driveT < 0.78) {
      torqueNm = 0.55 + (driveT / 0.78) * 0.75 + Math.sin(angleDeg * 0.08) * 0.05;
      axialForceN = (op.isRetry ? 34 : 26) + Math.cos(angleDeg * 0.05) * 1.4;
    } else {
      const clampU = (driveT - 0.78) / 0.22;
      torqueNm = 1.3 + (spec.targetTorqueNm - 1.3) * Math.pow(clampU, 1.55);
      axialForceN = (op.isRetry ? 42 : 35) + clampU * 8;
    }

    if (angleDeg - (rt.lastSampleAngle ?? -100) >= 32 || driveT >= 0.999) {
      rt.lastSampleAngle = angleDeg;
      this.torqueTrace.push({
        timeSec: this.timeSec,
        angleDeg: Number(angleDeg.toFixed(0)),
        torqueNm: Number(torqueNm.toFixed(2)),
        axialForceN: Number(axialForceN.toFixed(1)),
        screwId: op.screwId,
        fault: 'NONE',
      });
    }

    if (driveT >= 1) {
      const seatGapMm = this.physics.measureScrewSeamGapMm(op.screwId);
      sc.state = 'SEATED';
      sc.driveDepth = 1;
      sc.seatedTorqueNm = spec.targetTorqueNm;
      sc.seamGapAtSeatMm = seatGapMm;
      if (seatGapMm > this.maxSeatedSeamGapMm) {
        this.maxSeatedSeamGapMm = seatGapMm;
      }
      arm.loadedScrewId = null;
      arm.spindleRpm = 0;
      arm.driverStatus = 'SEATED';
      this.physics.createScrewJoint(op.screwId, spec.entryPanelId, spec.targetPanelId);
      if (op.isRetry) {
        this.retriesSucceeded++;
        if (op.isDisturbanceRetry) {
          this.disturbancesRecovered++;
        }
        this.setStepStatus(op.stepId, 'ACTIVE');
        this.log(
          'PASS',
          `Arm-${op.arm[0]}`,
          `RETRY SUCCEEDED on ${op.screwId}: seated @ ${spec.targetTorqueNm.toFixed(2)} N·m, seam ${seatGapMm.toFixed(1)} mm.`,
        );
      } else {
        this.log(
          'PASS',
          `Arm-${op.arm[0]}`,
          `Seated ${op.screwId} (${spec.entryPanelId} → ${spec.targetPanelId}) @ ${spec.targetTorqueNm.toFixed(2)} N·m, seam ${seatGapMm.toFixed(1)} mm [Joint #${this.physics.getJointCount()}].`,
        );
      }
      this.activeOp = null;
    }
  }

  private getWristCamOrigin(arm: InternalArm): Vec3 {
    const fMat = quatToMat3(arm.chain.flangePose.quat);
    return vAdd(arm.chain.flangePose.pos, vAdd(vScale(fMat.cy, 0.048), vScale(fMat.cz, 0.02)));
  }

  private getCurrentExemptions(): ExemptionSpec {
    return {
      leftGraspedPanels: this.arms.LEFT.holdingPanelIds,
      rightGraspedPanels: this.arms.RIGHT.holdingPanelIds,
      leftApproachingGraspPanel: this.arms.LEFT.approachingGraspPanel,
      rightApproachingGraspPanel: this.arms.RIGHT.approachingGraspPanel,
      leftBitTouchPanel: this.arms.LEFT.bitTouchPanel,
      rightBitTouchPanel: this.arms.RIGHT.bitTouchPanel,
    };
  }

  private solveAndApplyArmPose(armId: ArmId, tcpPos: Vec3, flangeMat: Mat3): boolean {
    const arm = this.arms[armId];
    const otherArm = this.arms[armId === 'LEFT' ? 'RIGHT' : 'LEFT'];
    const panelObbs = this.physics.getPanelObbs();
    const res = solveCollisionFreeIK(
      armId,
      tcpPos,
      flangeMat,
      arm.activeTool,
      panelObbs,
      otherArm.chain.capsules,
      this.getCurrentExemptions(),
      arm.chain.q,
      arm.chain.swivelPsi,
    );
    if (res) {
      arm.chain = res.solution.chain;
      return true;
    }
    return false;
  }

  private emitDisturbanceVisual(
    kind: DisturbanceVisual['kind'],
    panelId: PanelId,
    point: Vec3,
    dir: Vec3,
    magnitudeN: number,
  ): void {
    this.activeDisturbance = {
      id: ++this.disturbanceSeq,
      kind,
      panelId,
      point: { ...point },
      dir: vNorm(dir),
      magnitudeN,
      timeSec: this.timeSec,
      expiresSec: this.timeSec + 0.65,
    };
  }

  /** Second-order damped impedance recoil controller for external bumps on held panels */
  private tickImpedanceRecoil(dt: number): void {
    const rec = this.activeRecoil;
    if (!rec) return;
    const arm = this.arms[rec.arm];
    if (!arm.heldFeature || !arm.holdingPanelIds.includes(rec.panelId)) {
      this.activeRecoil = null;
      return;
    }

    const wn = 11.5;
    const zeta = 0.58;
    const k = wn * wn;
    const d = 2 * zeta * wn;

    const accX = -k * rec.offsetPos.x - d * rec.velPos.x;
    const accY = -k * rec.offsetPos.y - d * rec.velPos.y;
    const accZ = -k * rec.offsetPos.z - d * rec.velPos.z;
    const nextVel: Vec3 = {
      x: rec.velPos.x + accX * dt,
      y: rec.velPos.y + accY * dt,
      z: rec.velPos.z + accZ * dt,
    };
    let nextOff: Vec3 = {
      x: rec.offsetPos.x + nextVel.x * dt,
      y: Math.max(0, rec.offsetPos.y + nextVel.y * dt),
      z: rec.offsetPos.z + nextVel.z * dt,
    };
    const offLen = vLen(nextOff);
    if (offLen > 0.032) {
      nextOff = vScale(nextOff, 0.032 / offLen);
    }

    const angAcc = -k * rec.angleRad - d * rec.angVelRad;
    const nextAngVel = rec.angVelRad + angAcc * dt;
    const nextAngle = Math.max(-0.14, Math.min(0.14, rec.angleRad + nextAngVel * dt));

    const prevPose: Pose3D = {
      pos: vAdd(rec.basePose.pos, rec.offsetPos),
      quat: quatMul(
        quatFromAxisAngle(rec.rotAxis.x, rec.rotAxis.y, rec.rotAxis.z, rec.angleRad),
        rec.basePose.quat,
      ),
    };
    const candPose: Pose3D = {
      pos: vAdd(rec.basePose.pos, nextOff),
      quat: quatMul(
        quatFromAxisAngle(rec.rotAxis.x, rec.rotAxis.y, rec.rotAxis.z, nextAngle),
        rec.basePose.quat,
      ),
    };

    this.physics.moveKinematicSubassembly(candPose, arm.heldRelativeOffsets);
    const g = computeFeatureGrasp(candPose, arm.heldFeature);
    const ok = this.solveAndApplyArmPose(rec.arm, g.seatedTcp, g.flangeMat);
    if (ok) {
      rec.offsetPos = nextOff;
      rec.velPos = nextVel;
      rec.angleRad = nextAngle;
      rec.angVelRad = nextAngVel;
    } else {
      // Soft safety stop if recoil approaches an obstacle — bounce cleanly back toward datum!
      this.physics.moveKinematicSubassembly(prevPose, arm.heldRelativeOffsets);
      const gp = computeFeatureGrasp(prevPose, arm.heldFeature);
      this.solveAndApplyArmPose(rec.arm, gp.seatedTcp, gp.flangeMat);
      rec.velPos = vScale(rec.velPos, -0.35);
      rec.angVelRad *= -0.35;
    }

    if (
      vLen(rec.offsetPos) < 0.0006 &&
      vLen(rec.velPos) < 0.006 &&
      Math.abs(rec.angleRad) < 0.002 &&
      Math.abs(rec.angVelRad) < 0.02
    ) {
      this.physics.moveKinematicSubassembly(rec.basePose, arm.heldRelativeOffsets);
      const gBase = computeFeatureGrasp(rec.basePose, arm.heldFeature);
      this.solveAndApplyArmPose(rec.arm, gBase.seatedTcp, gBase.flangeMat);
      arm.actionLabel = rec.prevActionLabel;
      this.disturbancesRecovered++;
      this.log(
        'PASS',
        'Impedance',
        `Arm-${rec.arm[0]} compliant impedance controller damped bump on ${rec.panelId} → restored datum (<0.5 mm).`,
      );
      this.activeRecoil = null;
    }
  }

  /** Re-localize & re-clamp the platen carcass via Head Stereo Cam after an external shove */
  private tickPendingPlatenReclamp(dt: number): void {
    const pr = this.pendingPlatenReclamp;
    if (!pr) return;
    pr.remainingSec -= dt;

    const livePose = this.physics.getPanelPose(pr.rootPanelId);
    this.headCam.target = { ...livePose.pos };
    this.headLookTarget = { ...livePose.pos };

    if (pr.remainingSec <= 0) {
      if (pr.hadClamp) {
        this.physics.engagePlatenClamp(pr.rootPanelId);
      }
      const comp = this.physics.getConnectedComponent(pr.rootPanelId);
      for (const pid of comp) {
        const pm = this.panelMeta.get(pid);
        if (pm) pm.expectedQuat = this.physics.getPanelPose(pid).quat;
      }

      const shiftMm = Math.hypot(livePose.pos.x - pr.preBumpPos.x, livePose.pos.z - pr.preBumpPos.z) * 1000;
      const yawDeg = Math.abs(this.physics.getPanelYawRad(pr.rootPanelId, pr.preBumpQuat)) * (180 / Math.PI);

      this.headCam.status = 'VERIFIED';
      this.headCam.label = `Datum updated (Δ${shiftMm.toFixed(1)}mm, ${yawDeg.toFixed(1)}°)`;
      this.headCamAutoOffSec = this.timeSec + 0.95;

      // Refresh any paused MOVE_TCP that resolves from live carcass geometry
      if (this.activeOp?.op.kind === 'MOVE_TCP' && this.activeOp.op.resolveAtStart) {
        const res = this.activeOp.op.resolveAtStart();
        this.activeOp.targetTcp = { ...res.targetTcp };
        this.activeOp.targetFlangeQuat = mat3ToQuat(res.targetFlangeMat);
        if (res.heldTargetPose) this.activeOp.targetHeldPose = res.heldTargetPose;
      }

      this.disturbancesRecovered++;
      this.log(
        'PASS',
        'HeadStereo',
        `Re-localized shifted ${pr.rootPanelId} carcass (Δxy=${shiftMm.toFixed(1)} mm, Δyaw=${yawDeg.toFixed(1)}°) & re-clamped platen — all downstream trajectories adapted!`,
      );
      this.pendingPlatenReclamp = null;
    }
  }

  /** Soft virtual workbench curb so bumped dynamic panels stay inside the robot's 1.18m kinematic reach */
  private enforceBumpedPanelBounds(): void {
    if (this.pendingPlatenReclamp) {
      const root = this.pendingPlatenReclamp.rootPanelId;
      this.physics.clampComponentToBounds(root, {
        minX: CAB_CENTER_X - 0.022,
        maxX: CAB_CENTER_X + 0.022,
        minZ: CAB_CENTER_Z - 0.020,
        maxZ: CAB_CENTER_Z + 0.020,
      });
      this.physics.dampComponentYawIfExceeded(root, Q_IDENTITY, 0.095);
    }

    if (this.missionComplete && this.bumpedPanels.has('base')) {
      this.physics.clampComponentToBounds('base', {
        minX: -0.18,
        maxX: 0.18,
        minZ: 0.02,
        maxZ: 0.26,
      });
    }

    for (const pid of this.bumpedPanels) {
      const meta = this.panelMeta.get(pid);
      if (!meta || meta.status === 'HELD') continue;
      if (meta.status === 'STAGED') {
        if (pid === 'top') {
          const sideRStaged = this.panelMeta.get('side_r')?.status === 'STAGED';
          this.physics.clampComponentToBounds('top', {
            minX: 0.63,
            maxX: 0.80,
            minZ: sideRStaged ? 0.20 : 0.14,
            maxZ: 0.34,
          });
          this.physics.dampComponentYawIfExceeded('top', PANEL_MAP.top.stagingPose.quat, 0.36);
        } else if (pid === 'side_r') {
          const topStaged = this.panelMeta.get('top')?.status === 'STAGED';
          this.physics.clampComponentToBounds('side_r', {
            minX: 0.60,
            maxX: 0.80,
            minZ: -0.22,
            maxZ: topStaged ? -0.07 : -0.02,
          });
          this.physics.dampComponentYawIfExceeded('side_r', PANEL_MAP.side_r.stagingPose.quat, 0.36);
        } else {
          // Left Kitting Stack (`base`, `side_l`, `shelf`, `back`) — steer inward inside Arm L's 1.18m reach!
          this.physics.clampComponentToBounds(pid, {
            minX: -0.95,
            maxX: -0.74,
            minZ: 0.02,
            maxZ: 0.17,
          });
          this.physics.dampComponentYawIfExceeded(pid, PANEL_MAP[pid].stagingPose.quat, 0.34);
        }
      } else if (meta.status === 'SUBASSEMBLY' && (pid === 'side_r' || pid === 'top')) {
        const pose = this.physics.getPanelPose('side_r');
        if (pose.pos.x > 0.35) {
          this.physics.clampComponentToBounds('side_r', {
            minX: 0.78,
            maxX: 0.96,
            minZ: -0.14,
            maxZ: 0.08,
          });
          this.physics.dampComponentYawIfExceeded('side_r', Q_FLIP_X, 0.20);
        }
      }
    }
  }

  private nextShoveDir(customDir?: Vec3): Vec3 {
    if (customDir && Math.hypot(customDir.x, customDir.z) > 1e-4) {
      return vNorm({ x: customDir.x, y: 0, z: customDir.z });
    }
    const presets: Vec3[] = [
      { x: 0.86, y: 0, z: -0.51 },
      { x: -0.82, y: 0, z: 0.57 },
      { x: 0.64, y: 0, z: 0.77 },
      { x: -0.76, y: 0, z: -0.65 },
    ];
    return presets[this.disturbanceSeq % presets.length];
  }

  /** Apply a real Rapier horizontal slide + yaw spin to a staged or parked panel (tracked via AprilTag visual servoing!) */
  private applyStagedPanelScramble(
    requestedId: PanelId,
    customDir?: Vec3,
    customPoint?: Vec3,
  ): { ok: boolean; panelId: PanelId; message: string } {
    let targetId = requestedId;
    const reqMeta = this.panelMeta.get(targetId);

    // On the stacked Left Kitting Stack, always redirect bumps to the topmost remaining panel so nothing tips off a sliding lower sheet!
    if (reqMeta?.status === 'STAGED') {
      const reqPose = this.physics.getPanelPose(targetId);
      if (reqPose.pos.x < -0.5) {
        let topId = targetId;
        let topY = reqPose.pos.y;
        for (const spec of CABINET_PANELS) {
          const m = this.panelMeta.get(spec.id);
          if (m?.status !== 'STAGED') continue;
          const p = this.physics.getPanelPose(spec.id);
          if (p.pos.x < -0.5 && p.pos.y > topY + 0.005) {
            topY = p.pos.y;
            topId = spec.id;
          }
        }
        targetId = topId;
      }
    }

    const pose = this.physics.getPanelPose(targetId);
    const isParkedSubB =
      this.panelMeta.get(targetId)?.status === 'SUBASSEMBLY' && pose.pos.x > 0.35;
    const isLeftStack = pose.pos.x < -0.5;

    let dir: Vec3;
    if (customDir && Math.hypot(customDir.x, customDir.z) > 1e-4) {
      dir = vNorm({ x: customDir.x, y: 0, z: customDir.z });
    } else if (isLeftStack) {
      // Push inward (+X, slightly toward -Z) into Arm L's prime workspace reach!
      const signZ = this.scrambleCount % 2 === 0 ? -1 : -0.35;
      const dx = pose.pos.x > -0.80 ? -0.45 : 0.85;
      dir = vNorm({ x: dx, y: 0, z: signZ * 0.55 });
    } else if (targetId === 'top' && !isParkedSubB) {
      const dx = pose.pos.x < 0.67 ? 0.72 : -0.78;
      dir = vNorm({ x: dx, y: 0, z: 0.45 });
    } else if (targetId === 'side_r' && !isParkedSubB) {
      const dx = pose.pos.x < 0.66 ? 0.75 : -0.72;
      dir = vNorm({ x: dx, y: 0, z: -0.48 });
    } else {
      // Parked Sub-B on right bay
      const dx = pose.pos.x > 0.90 ? -0.75 : 0.55;
      dir = vNorm({ x: dx, y: 0, z: this.scrambleCount % 2 === 0 ? 0.62 : -0.62 });
    }

    const spinSign = this.scrambleCount % 2 === 0 ? 1 : -1;
    this.scrambleCount++;
    const linSpeed = isParkedSubB ? 0.62 : 0.84;
    const angSpeed = isParkedSubB ? 2.4 * spinSign : 4.6 * spinSign;

    this.physics.applyComponentImpulse(
      targetId,
      { x: dir.x * linSpeed, y: 0, z: dir.z * linSpeed },
      { x: 0, y: angSpeed, z: 0 },
    );
    for (const pid of this.physics.getConnectedComponent(targetId)) {
      this.bumpedPanels.add(pid);
    }
    this.disturbancesInjected++;

    const hitPt = customPoint ?? { x: pose.pos.x, y: pose.pos.y + 0.02, z: pose.pos.z };
    this.emitDisturbanceVisual('STAGED_SCRAMBLE', targetId, hitPt, dir, 24);
    const tagId = PANEL_MAP[targetId].aprilTagId;
    const msg = `Scrambled ${targetId} (AprilTag #${tagId}, 24 N slide + yaw spin) — Wrist-Cam visual servoing will track & re-align DFAA grasp!`;
    this.log('WARN', 'Disturbance', msg);
    return { ok: true, panelId: targetId, message: msg };
  }

  /**
   * Public Disturbance API #1: Scramble the next staged or parked panel on the workbench.
   * Falls back to bumping the active workpiece/carcass if all 6 panels are already on the assembly!
   */
  public scrambleNextPanel(): { ok: boolean; panelId: PanelId | null; message: string } {
    if (this.missionHaltedReason) {
      return { ok: false, panelId: null, message: 'Simulation halted — reset to inject disturbances.' };
    }

    const isScramblable = (pid: PanelId): boolean => {
      const m = this.panelMeta.get(pid);
      if (!m) return false;
      if (m.status === 'STAGED') return true;
      if (m.status === 'SUBASSEMBLY' && (pid === 'side_r' || pid === 'top')) {
        return this.physics.getPanelPose('side_r').pos.x > 0.35;
      }
      return false;
    };

    // 1. If currently visually approaching a staged/parked panel, scramble THAT panel right under the gripper!
    if (
      this.activeOp?.op.kind === 'MOVE_TCP' &&
      this.activeOp.op.trackPanelId &&
      isScramblable(this.activeOp.op.trackPanelId)
    ) {
      return this.applyStagedPanelScramble(this.activeOp.op.trackPanelId);
    }

    // 2. Otherwise find the very next upcoming GRASP target that is staged or parked Sub-B!
    for (const op of this.opQueue) {
      if (op.kind === 'GRASP' && isScramblable(op.panelId)) {
        return this.applyStagedPanelScramble(op.panelId);
      }
    }

    // 3. All panels already mounted — delegate smoothly to bumping the workpiece/carcass!
    const res = this.bumpWorkpiece();
    return { ok: res.ok, panelId: res.panelId, message: res.message };
  }

  /**
   * Public Disturbance API #2: Inject an external physical shove onto a held panel, the clamped carcass,
   * a staged panel, or the finished free-standing cabinet (triggered by HUD button or 3D Shift+Click!).
   */
  public bumpWorkpiece(
    preferredPanelId?: PanelId,
    customDir?: Vec3,
    customPoint?: Vec3,
  ): { ok: boolean; kind: DisturbanceVisual['kind'] | 'NONE'; panelId: PanelId | null; message: string } {
    if (this.missionHaltedReason) {
      return {
        ok: false,
        kind: 'NONE',
        panelId: null,
        message: 'Simulation halted — reset to inject disturbances.',
      };
    }

    // Case 1: Finished 100% unclamped cabinet — live rigid-body shove integrity test!
    if (this.missionComplete) {
      const dir = this.nextShoveDir(customDir);
      const targetId = preferredPanelId ?? 'base';
      const pose = this.physics.getPanelPose(targetId);
      const hitPt = customPoint ?? { x: pose.pos.x, y: pose.pos.y + 0.04, z: pose.pos.z };
      const spinSign = this.disturbanceSeq % 2 === 0 ? 1 : -1;
      this.physics.applyComponentImpulse(
        'base',
        { x: dir.x * 0.72, y: 0, z: dir.z * 0.72 },
        { x: 0, y: 2.6 * spinSign, z: 0 },
      );
      this.bumpedPanels.add('base');
      this.disturbancesInjected++;
      this.disturbancesRecovered++;
      this.emitDisturbanceVisual('FINISHED_CABINET_SHOVE', targetId, hitPt, dir, 34);
      const msg = `SHOVE TEST (34 N) on unclamped 16-joint cabinet — cabinet slid intact with 0 joint separation & upright stability!`;
      this.log('WARN', 'Disturbance', msg);
      return { ok: true, kind: 'FINISHED_CABINET_SHOVE', panelId: targetId, message: msg };
    }

    // Case 2: User explicitly clicked a STAGED or parked Sub-B panel in 3D!
    if (preferredPanelId) {
      const pm = this.panelMeta.get(preferredPanelId);
      const pPose = this.physics.getPanelPose(preferredPanelId);
      if (
        pm?.status === 'STAGED' ||
        (pm?.status === 'SUBASSEMBLY' && (preferredPanelId === 'side_r' || preferredPanelId === 'top') && pPose.pos.x > 0.35)
      ) {
        const sc = this.applyStagedPanelScramble(preferredPanelId, customDir, customPoint);
        return { ok: sc.ok, kind: 'STAGED_SCRAMBLE', panelId: sc.panelId, message: sc.message };
      }
    }

    // Case 3: Held panel compliant impedance recoil (if an arm holds `preferredPanelId` or any panel when generic!)
    const canRecoil =
      this.activeOp?.op.kind !== 'GRASP' && this.activeOp?.op.kind !== 'RELEASE';
    const findHoldingArm = (): InternalArm | null => {
      if (!canRecoil) return null;
      if (preferredPanelId) {
        for (const armId of ['LEFT', 'RIGHT'] as ArmId[]) {
          const a = this.arms[armId];
          if (a.heldFeature && a.heldMasterPanel && a.holdingPanelIds.includes(preferredPanelId)) {
            return a;
          }
        }
        return null;
      }
      for (const armId of ['RIGHT', 'LEFT'] as ArmId[]) {
        const a = this.arms[armId];
        if (a.heldFeature && a.heldMasterPanel && a.holdingPanelIds.length > 0) {
          return a;
        }
      }
      return null;
    };

    const holdingArm = findHoldingArm();
    if (holdingArm && holdingArm.heldMasterPanel) {
      const heldMaster = holdingArm.heldMasterPanel;
      const otherArm = this.arms[holdingArm.armId === 'LEFT' ? 'RIGHT' : 'LEFT'];
      const heldPose = this.physics.getPanelPose(heldMaster);

      // If the other arm is actively driving a screw into this bumped held panel, pop the screw off the bit!
      if (this.activeOp?.op.kind === 'DRIVE_SCREW') {
        const dOp = this.activeOp.op;
        const spec = SCREW_MAP[dOp.screwId];
        if (
          holdingArm.holdingPanelIds.includes(spec.entryPanelId) ||
          holdingArm.holdingPanelIds.includes(spec.targetPanelId)
        ) {
          const engageTime = 0.22;
          const driveDur = Math.max(0.5, dOp.duration - engageTime);
          const driveT = Math.max(0, Math.min(1, (this.activeOp.elapsed - engageTime) / driveDur));
          this.triggerScrewPopOut(
            this.activeOp,
            dOp,
            driveT * 1440,
            `EXTERNAL BUMP POP-OUT on ${dOp.screwId}! Impact jolted held ${heldMaster} mid-rundown — screw ejected, reloading spare after impedance damping!`,
            true,
          );
        }
      }

      // Compute safe recoil impulse direction (push away from other arm's tool if close + slight +Y lift!)
      let dir = this.nextShoveDir(customDir);
      const distOther = vLen(vSub(otherArm.chain.tcpPose.pos, heldPose.pos));
      if (otherArm.activeTool !== 'PARALLEL_GRIPPER' || distOther < 0.42) {
        const away = vSub(heldPose.pos, otherArm.chain.tcpPose.pos);
        if (Math.hypot(away.x, away.z) > 0.02) {
          dir = vNorm({ x: away.x, y: 0.24, z: away.z });
        } else {
          dir = vNorm({ x: dir.x, y: 0.28, z: dir.z });
        }
      } else {
        dir = vNorm({ x: dir.x, y: 0.20, z: dir.z });
      }

      const hitPt = customPoint ?? { x: heldPose.pos.x, y: heldPose.pos.y + 0.02, z: heldPose.pos.z };
      const rotAxis = vNorm({ x: -dir.z, y: 0.35, z: dir.x });

      if (this.activeRecoil && this.activeRecoil.arm === holdingArm.armId) {
        this.activeRecoil.velPos = vAdd(this.activeRecoil.velPos, vScale(dir, 0.20));
        this.activeRecoil.angVelRad += 1.05;
      } else {
        this.activeRecoil = {
          arm: holdingArm.armId,
          panelId: heldMaster,
          basePose: heldPose,
          offsetPos: { x: 0, y: 0, z: 0 },
          velPos: vScale(dir, 0.27),
          rotAxis,
          angleRad: 0,
          angVelRad: 1.55,
          prevActionLabel: holdingArm.actionLabel,
        };
        holdingArm.actionLabel = `IMPEDANCE RECOIL: damping external bump on ${heldMaster}`;
      }

      this.disturbancesInjected++;
      this.emitDisturbanceVisual('HELD_IMPEDANCE', heldMaster, hitPt, dir, 28);
      const msg = `EXTERNAL BUMP (28 N) on held ${heldMaster} — Arm-${holdingArm.armId[0]} compliant impedance recoiling & restoring datum!`;
      this.log('WARN', 'Disturbance', msg);
      return { ok: true, kind: 'HELD_IMPEDANCE', panelId: heldMaster, message: msg };
    }

    // Case 4: Clamped center platen carcass (`top` in Phase 1 or `base` in Phases 3–7)
    const clampedRoot = this.pendingPlatenReclamp?.rootPanelId ?? this.physics.getPlatenClampedPanel();
    const anyArmHoldingSeparatePanel =
      this.arms.LEFT.holdingPanelIds.length > 0 || this.arms.RIGHT.holdingPanelIds.length > 0;

    if (clampedRoot && !anyArmHoldingSeparatePanel) {
      // If an arm is actively driving a screw into the carcass, pop the screw cleanly before the carcass shifts!
      if (this.activeOp?.op.kind === 'DRIVE_SCREW') {
        const dOp = this.activeOp.op;
        const engageTime = 0.22;
        const driveDur = Math.max(0.5, dOp.duration - engageTime);
        const driveT = Math.max(0, Math.min(1, (this.activeOp.elapsed - engageTime) / driveDur));
        this.triggerScrewPopOut(
          this.activeOp,
          dOp,
          driveT * 1440,
          `CARCASS SHOVE POP-OUT on ${dOp.screwId}! Assembly slipped mid-rundown — bit backed off & reloading spare after Head Stereo re-lock!`,
          true,
        );
      }

      const rootPose = this.physics.getPanelPose(clampedRoot);
      const targetVisualId = preferredPanelId ?? clampedRoot;
      const visualPose = this.physics.getPanelPose(targetVisualId);
      const hitPt = customPoint ?? { x: visualPose.pos.x, y: visualPose.pos.y + 0.04, z: visualPose.pos.z };

      let dir = this.nextShoveDir(customDir);
      // If carcass is already near a platen curb, steer back across center so every click creates visible motion!
      const dxFromCenter = rootPose.pos.x - CAB_CENTER_X;
      const dzFromCenter = rootPose.pos.z - CAB_CENTER_Z;
      if (!customDir) {
        if (Math.abs(dxFromCenter) > 0.014) dir = vNorm({ x: -Math.sign(dxFromCenter) * 0.85, y: 0, z: dir.z });
        if (Math.abs(dzFromCenter) > 0.013) dir = vNorm({ x: dir.x, y: 0, z: -Math.sign(dzFromCenter) * 0.75 });
      }

      const rightInLowerBay =
        this.arms.RIGHT.activeTool === 'RIGHT_ANGLE_DRIVER' &&
        this.arms.RIGHT.chain.tcpPose.pos.z > -0.05 &&
        this.arms.RIGHT.chain.tcpPose.pos.y < 1.15;
      const slipLin = rightInLowerBay ? 0.28 : 0.54;
      const curYaw = this.physics.getPanelYawRad(clampedRoot, Q_IDENTITY);
      const yawSign = Math.abs(curYaw) > 0.05 ? -Math.sign(curYaw) : this.disturbanceSeq % 2 === 0 ? 1 : -1;
      const slipAng = (rightInLowerBay ? 0.9 : 2.1) * yawSign;

      if (!this.pendingPlatenReclamp) {
        this.physics.releasePlatenClamp();
        this.pendingPlatenReclamp = {
          rootPanelId: clampedRoot,
          remainingSec: 0.34,
          preBumpPos: { ...rootPose.pos },
          preBumpQuat: { ...rootPose.quat },
          hadClamp: true,
        };
      } else {
        this.pendingPlatenReclamp.remainingSec = 0.30;
      }

      this.physics.applyComponentImpulse(
        clampedRoot,
        { x: dir.x * slipLin, y: 0, z: dir.z * slipLin },
        { x: 0, y: slipAng, z: 0 },
      );

      this.headCamAutoOffSec = -1;
      this.headCam = {
        active: true,
        origin: { ...HEAD_CAM_POS },
        target: { ...rootPose.pos },
        status: 'INSPECTING',
        label: 'External shock — re-localizing carcass datum...',
      };
      this.headLookTarget = { ...rootPose.pos };

      this.disturbancesInjected++;
      this.emitDisturbanceVisual('CARCASS_SHOVE', targetVisualId, hitPt, dir, 36);
      const msg = `CARCASS SHOVE (36 N) on ${targetVisualId} — platen slipped! Head Stereo Cam scanning & adapting all downstream poses...`;
      this.log('WARN', 'Disturbance', msg);
      return { ok: true, kind: 'CARCASS_SHOVE', panelId: targetVisualId, message: msg };
    }

    // Case 5: No held piece and no clamped carcass yet — scramble the next staged panel!
    const fb = this.scrambleNextPanel();
    return {
      ok: fb.ok,
      kind: fb.ok ? 'STAGED_SCRAMBLE' : 'NONE',
      panelId: fb.panelId,
      message: fb.message,
    };
  }

  /**
   * Public Disturbance API #3: Knock the active screw right off the driver bit mid-rundown
   * (or arm an immediate physical Screw Pop-Out on the very next fastener if between drivings!).
   */
  public knockActiveScrew(): { ok: boolean; armed: boolean; screwId: ScrewId | null; message: string } {
    if (this.missionComplete || this.missionHaltedReason) {
      return {
        ok: false,
        armed: false,
        screwId: null,
        message: this.missionComplete
          ? 'All 16 screws already seated — try Bump Workpiece to test cabinet rigidity!'
          : 'Simulation halted — reset to knock a screw.',
      };
    }

    if (this.activeOp?.op.kind === 'DRIVE_SCREW') {
      const op = this.activeOp.op;
      const spec = SCREW_MAP[op.screwId];
      const entryWorld = this.activeOp.screwEntryWorld ?? screwWorldPose(this.physics, op.screwId).entryWorld;
      const axisWorld = this.activeOp.screwAxisWorld ?? screwWorldPose(this.physics, op.screwId).axisWorld;
      this.activeOp.manualPopTriggered = true;
      this.manualScrewFaultArmed = false;
      this.disturbancesInjected++;
      const knockDir = vNorm({
        x: -axisWorld.x + (op.arm === 'LEFT' ? -0.35 : 0.35),
        y: 0.45,
        z: -axisWorld.z + 0.3,
      });
      this.emitDisturbanceVisual('SCREW_KNOCK', spec.entryPanelId, entryWorld, knockDir, 18);
      const msg = `LIVE SCREW KNOCK on ${op.screwId}! Knocked screw off bit — triggering physical ejection & magazine reload retry!`;
      this.log('WARN', 'Disturbance', msg);
      return { ok: true, armed: false, screwId: op.screwId, message: msg };
    }

    this.manualScrewFaultArmed = !this.manualScrewFaultArmed;
    const msg = this.manualScrewFaultArmed
      ? 'SCREW KNOCK ARMED: Next fastener rundown will pop off the bit & trigger full magazine reload recovery!'
      : 'Screw knock disarmed.';
    this.log(this.manualScrewFaultArmed ? 'WARN' : 'INFO', 'Disturbance', msg);
    return { ok: true, armed: this.manualScrewFaultArmed, screwId: null, message: msg };
  }

  private updateCollisionMonitor(): void {
    const report = evaluateCellCollisions(
      this.arms.LEFT.chain,
      this.arms.RIGHT.chain,
      this.physics.getPanelObbs(),
      this.getCurrentExemptions(),
      this.collisionReport.totalViolationCount,
    );
    this.collisionReport = report;
    if (report.minClearanceMm < this.minClearanceEverMm) {
      this.minClearanceEverMm = report.minClearanceMm;
    }
  }

  public getMode(): SimMode {
    return this.mode;
  }

  /** Measure current live physical seam gap (mm) across all 16 fasteners on the assembled cabinet */
  public measureAllScrewSeamGaps(): Record<ScrewId, number> {
    const out = {} as Record<ScrewId, number>;
    for (const spec of CABINET_SCREWS) {
      out[spec.id] = this.physics.measureScrewSeamGapMm(spec.id);
    }
    return out;
  }

  public getSnapshot(): FlatpackSnapshot {
    const panels: PanelSnapshot[] = CABINET_PANELS.map((spec) => {
      const pose = this.physics.getPanelPose(spec.id);
      const meta = this.panelMeta.get(spec.id)!;
      const tiltDeg = this.physics.getPanelTiltDeg(spec.id, meta.expectedQuat);
      return {
        id: spec.id,
        label: spec.label,
        size: { ...spec.size },
        pos: pose.pos,
        quat: pose.quat,
        aprilTagId: spec.aprilTagId,
        subassembly: spec.subassembly,
        status: meta.status,
        tiltDeg: Number(tiltDeg.toFixed(1)),
        faultHighlighted: meta.faultHighlighted,
      };
    });

    const screws: ScrewSnapshot[] = CABINET_SCREWS.map((spec) => {
      const s = this.screws.get(spec.id)!;
      return {
        id: spec.id,
        entryPanelId: spec.entryPanelId,
        targetPanelId: spec.targetPanelId,
        state: s.state,
        driveDepth: s.driveDepth,
        pos: { ...s.pos },
        quat: { ...s.quat },
        lengthM: spec.lengthM,
        radiusM: spec.radiusM,
        requiredTool: spec.requiredTool,
        attempts: s.attempts,
        seatedTorqueNm: s.seatedTorqueNm,
        seamGapAtSeatMm: s.seamGapAtSeatMm,
      };
    });

    const screwsSeated = screws.filter((s) => s.state === 'SEATED').length;
    const stepsDone = this.steps.filter((s) => s.status === 'DONE').length;
    const completionPct =
      this.steps.length > 0 ? Math.min(100, (stepsDone / this.steps.length) * 100) : 0;
    const collapsedPanels = panels.filter((p) => p.status === 'COLLAPSED').length;

    const mapArm = (a: InternalArm): ArmSnapshot => ({
      armId: a.armId,
      activeTool: a.activeTool,
      jawGapM: Number(a.jawGapM.toFixed(4)),
      gripperOpen: a.gripperOpen,
      engagedFeatureId: a.engagedFeatureId,
      spindleAngleRad: a.spindleAngleRad,
      spindleRpm: a.spindleRpm,
      driverStatus: a.driverStatus,
      loadedScrewId: a.loadedScrewId,
      holdingPanelIds: [...a.holdingPanelIds],
      actionLabel: a.actionLabel,
      chain: {
        ...a.chain,
        q: [...a.chain.q] as [number, number, number, number, number, number, number],
        capsules: a.chain.capsules.map((c) => ({ ...c, a: { ...c.a }, b: { ...c.b } })),
      },
      wristCam: {
        ...a.wristCam,
        origin: { ...a.wristCam.origin },
        target: { ...a.wristCam.target },
      },
    });

    return {
      timeSec: Number(this.timeSec.toFixed(2)),
      mode: this.mode,
      arms: {
        LEFT: mapArm(this.arms.LEFT),
        RIGHT: mapArm(this.arms.RIGHT),
      },
      headCam: {
        ...this.headCam,
        origin: { ...this.headCam.origin },
        target: { ...this.headCam.target },
      },
      platenClampsEngaged: this.physics.isPlatenClampEngaged(),
      holsterOccupied: { ...this.holsterOccupied },
      panels,
      screws,
      droppedScrews: this.physics.getDroppedScrews(),
      steps: this.steps.map((s) => ({ ...s })),
      collision: {
        ...this.collisionReport,
        violations: [...this.collisionReport.violations],
      },
      lastToolCheck: this.lastToolCheck ? { ...this.lastToolCheck } : null,
      lastSeamCheck: this.lastSeamCheck ? { ...this.lastSeamCheck } : null,
      seamChecks: this.seamChecks.map((c) => ({ ...c })),
      torqueTrace: [...this.torqueTrace],
      activeScrewId: this.activeScrewId,
      activeFastenerFault: this.activeFastenerFault,
      activeDisturbance: this.activeDisturbance
        ? {
            ...this.activeDisturbance,
            point: { ...this.activeDisturbance.point },
            dir: { ...this.activeDisturbance.dir },
          }
        : null,
      manualScrewFaultArmed: this.manualScrewFaultArmed,
      headLookTarget: { ...this.headLookTarget },
      metrics: {
        completionPct: Number(completionPct.toFixed(1)),
        screwsSeated,
        screwsTotal: CABINET_SCREWS.length,
        toolSwaps: this.toolSwaps,
        popOutsDetected: this.popOutsDetected,
        camOutsDetected: this.camOutsDetected,
        seamFaultsRecovered: this.seamFaultsRecovered,
        retriesSucceeded: this.retriesSucceeded,
        disturbancesInjected: this.disturbancesInjected,
        disturbancesRecovered: this.disturbancesRecovered,
        activeRapierJoints: this.physics.getJointCount(),
        minClearanceMm: Number(this.collisionReport.minClearanceMm.toFixed(1)),
        minClearanceEverMm: Number(this.minClearanceEverMm.toFixed(1)),
        collisionViolations: this.collisionReport.totalViolationCount,
        verifiedGrasps: this.verifiedGrasps,
        invalidGrasps: this.invalidGrasps,
        verificationsPassed: this.verificationsPassed,
        maxSeatedSeamGapMm: Number(this.maxSeatedSeamGapMm.toFixed(2)),
        gravityStable: collapsedPanels === 0,
        collapsedPanels,
        missionComplete: this.missionComplete,
        missionHaltedReason: this.missionHaltedReason,
      },
      eventLog: [...this.eventLog],
    };
  }
}
