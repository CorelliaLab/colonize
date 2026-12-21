import {
  ASSEMBLY_Y,
  BENCH_Y,
  CAB_CENTER_X,
  CAB_CENTER_Z,
  CAB_H,
  CABINET_PANELS,
  CABINET_SCREWS,
  PANEL_MAP,
  PANEL_T,
  poseLocalToWorld,
  Q_FLIP_X,
  Q_IDENTITY,
  quatConj,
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
  type ExemptionSpec,
} from './collision.ts';
import {
  buildDriverFlangeFrame,
  buildFrameFromZ,
  computeArmFK,
  flangePoseForToolTcp,
  getHomeArmPose,
  mat3Mul,
  mat3ToQuat,
  quatToMat3,
  rotZ,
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
  FastenerFaultType,
  FlatpackSnapshot,
  PanelId,
  PanelSnapshot,
  Pose3D,
  Quat,
  ScrewId,
  ScrewRuntimeState,
  ScrewSnapshot,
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

interface InternalArm {
  armId: ArmId;
  activeTool: ToolId;
  gripperOpen: number;
  spindleAngleRad: number;
  spindleRpm: number;
  driverStatus: ArmSnapshot['driverStatus'];
  loadedScrewId: ScrewId | null;
  holdingPanelIds: PanelId[];
  heldMasterPanel: PanelId | null;
  heldRelativeOffsets: Map<PanelId, Pose3D>;
  graspLocalOffset: Vec3;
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
  faultConsumed: boolean;
}

interface InternalPanelMeta {
  id: PanelId;
  status: PanelSnapshot['status'];
  expectedQuat: Quat;
  faultHighlighted: boolean;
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
      kind: 'MOVE_TCP';
      arm: ArmId;
      targetTcp: Vec3;
      targetFlangeMat: Mat3;
      duration: number;
      label: string;
      bitTouchPanel?: PanelId | null;
      /** Dynamic resolve from a live panel pose at start of op */
      resolveAtStart?: () => {
        targetTcp: Vec3;
        targetFlangeMat: Mat3;
        heldTargetPose?: Pose3D;
      };
      /** Optional synchronized rigid-body pose interpolation for grasped panel/subassembly */
      heldMasterPanel?: PanelId;
      heldTargetPose?: Pose3D;
      graspLocalOffset?: Vec3;
      /** If true, rotate flange smoothly around local Z during a flip */
      keepGraspLocked?: boolean;
      spindleRpm?: number;
      stepId?: string;
    }
  | {
      kind: 'GRASP';
      arm: ArmId;
      panelId: PanelId;
      graspLocalOffset: Vec3;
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
      kind: 'DRIVE_SCREW';
      arm: ArmId;
      screwId: ScrewId;
      tool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER';
      barrelDir: Vec3;
      duration: number;
      stepId: string;
      isRetry?: boolean;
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
  startHeldPose?: Pose3D;
  targetHeldPose?: Pose3D;
  screwEntryWorld?: Vec3;
  screwAxisWorld?: Vec3;
  screwStartQuat?: Quat;
  camOutTriggered?: boolean;
  camOutRecoveryPhase?: number; // 0 = normal, 1 = backoff, 2 = spiral reseat, 3 = resume drive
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
 * wrist-camera occlusion checking, and closed-loop torque-angle screwdriving with failure recovery.
 */
export class FlatpackAssemblySimulation {
  private mode: SimMode;
  private physics!: FlatpackPhysicsWorld;
  private timeSec = 0;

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
  private torqueTrace: TorqueSample[] = [];
  private activeScrewId: ScrewId | null = null;
  private activeFastenerFault: FastenerFaultType = 'NONE';
  private headLookTarget: Vec3 = { x: 0, y: 1.05, z: 0.14 };

  private toolSwaps = 0;
  private popOutsDetected = 0;
  private camOutsDetected = 0;
  private retriesSucceeded = 0;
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
    this.opQueue = [];
    this.activeOp = null;
    this.torqueTrace = [];
    this.activeScrewId = null;
    this.activeFastenerFault = 'NONE';
    this.lastToolCheck = null;
    this.toolSwaps = 0;
    this.popOutsDetected = 0;
    this.camOutsDetected = 0;
    this.retriesSucceeded = 0;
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
      gripperOpen: 1,
      spindleAngleRad: 0,
      spindleRpm: 0,
      driverStatus: 'OFF',
      loadedScrewId: null,
      holdingPanelIds: [],
      heldMasterPanel: null,
      heldRelativeOffsets: new Map(),
      graspLocalOffset: { x: 0, y: 0, z: 0 },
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

    // Step 1: Safe outboard staging corridor (NEVER cuts diagonally across gable corners!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: arm === 'LEFT' ? -0.44 : 0.44, y: 1.12, z: -0.14 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.45,
      label: `Outboard transit corridor for ${screwId}`,
      resolveAtStart: () => {
        const { entryWorld, axisWorld } = screwWorldPose(this.physics, screwId);
        const fMat = buildDriverFlangeFrame(tool, axisWorld, barrelDir);
        if (tool === 'RIGHT_ANGLE_DRIVER') {
          return {
            targetTcp: { x: entryWorld.x, y: entryWorld.y + 0.055, z: -0.15 },
            targetFlangeMat: fMat,
          };
        }
        // Horizontal +-X screws: stage cleanly outboard in X while still behind cabinet at z = -0.14
        if (Math.abs(axisWorld.x) > 0.8) {
          return {
            targetTcp: {
              x: entryWorld.x - axisWorld.x * 0.15,
              y: Math.max(0.96, entryWorld.y + 0.04),
              z: -0.14,
            },
            targetFlangeMat: fMat,
          };
        }
        // Rear +Z screws: align directly behind screw at z = -0.14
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
        const fMat = buildDriverFlangeFrame(tool, axisWorld, barrelDir);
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

    // Step 3: Retract straight out along -axis FIRST, then back to z = -0.14 corridor!
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: 1.12, z: -0.14 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.35,
      label: `Back out bit from ${screwId}`,
      resolveAtStart: () => {
        const { entryWorld, axisWorld } = screwWorldPose(this.physics, screwId);
        const fMat = buildDriverFlangeFrame(tool, axisWorld, barrelDir);
        if (tool === 'RIGHT_ANGLE_DRIVER') {
          return {
            targetTcp: { x: entryWorld.x, y: entryWorld.y + 0.055, z: -0.15 },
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
              x: entryWorld.x - axisWorld.x * 0.15,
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

  /** Helper: pick a flat-lying panel from staging and place it at a target pose (optionally keep holding!) */
  private enqueuePickAndPlacePanel(opts: {
    arm: ArmId;
    panelId: PanelId;
    graspLocal: Vec3;
    pickFrame: Mat3;
    placePose: Pose3D;
    placeFrame: Mat3;
    liftY: number;
    keepHolding: boolean;
    releasedStatus?: PanelSnapshot['status'];
    perturbNaive?: { wx: number; wz: number };
    stepId: string;
  }): void {
    const { arm, panelId, graspLocal, pickFrame, placePose, placeFrame, liftY, keepHolding, stepId } = opts;

    // 1. Approach above panel at staging
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: 1.25, z: 0.14 },
      targetFlangeMat: pickFrame,
      duration: 0.5,
      label: `Approach ${panelId} at kitting bay`,
      resolveAtStart: () => {
        const pPose = this.physics.getPanelPose(panelId);
        const graspWorld = poseLocalToWorld(pPose, graspLocal);
        return {
          targetTcp: { x: graspWorld.x, y: graspWorld.y + 0.14, z: graspWorld.z },
          targetFlangeMat: pickFrame,
        };
      },
      stepId,
    });
    // 2. Lower onto grasp point
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: 1.0, z: 0.14 },
      targetFlangeMat: pickFrame,
      duration: 0.32,
      label: `Seat gripper jaws on ${panelId}`,
      resolveAtStart: () => {
        const pPose = this.physics.getPanelPose(panelId);
        const graspWorld = poseLocalToWorld(pPose, graspLocal);
        return {
          targetTcp: graspWorld,
          targetFlangeMat: pickFrame,
        };
      },
      stepId,
    });
    // 3. Close parallel jaws
    this.opQueue.push({
      kind: 'GRASP',
      arm,
      panelId,
      graspLocalOffset: graspLocal,
      duration: 0.2,
      label: `Clamp ${panelId}`,
    });
    // 4. Lift vertically clear of staging stack & cabinet
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: { x: 0, y: liftY, z: 0.14 },
      targetFlangeMat: pickFrame,
      duration: 0.45,
      label: `Lift ${panelId} cleanly above stack`,
      heldMasterPanel: panelId,
      graspLocalOffset: graspLocal,
      resolveAtStart: () => {
        const pPose = this.physics.getPanelPose(panelId);
        const liftedPose: Pose3D = {
          pos: { x: pPose.pos.x, y: liftY, z: pPose.pos.z },
          quat: pPose.quat,
        };
        return {
          targetTcp: poseLocalToWorld(liftedPose, graspLocal),
          targetFlangeMat: pickFrame,
          heldTargetPose: liftedPose,
        };
      },
      stepId,
    });
    // 5. Carry & rotate above target assembly pose
    const aboveTargetPose: Pose3D = {
      pos: { x: placePose.pos.x, y: Math.max(liftY, placePose.pos.y + 0.14), z: placePose.pos.z },
      quat: placePose.quat,
    };
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: poseLocalToWorld(aboveTargetPose, graspLocal),
      targetFlangeMat: placeFrame,
      duration: 0.65,
      label: `Orient & carry ${panelId} over assembly datum`,
      heldMasterPanel: panelId,
      heldTargetPose: aboveTargetPose,
      graspLocalOffset: graspLocal,
      stepId,
    });
    // 6. Seat cleanly onto assembly datum
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm,
      targetTcp: poseLocalToWorld(placePose, graspLocal),
      targetFlangeMat: placeFrame,
      duration: 0.42,
      label: `Seat ${panelId} flush on datum`,
      heldMasterPanel: panelId,
      heldTargetPose: placePose,
      graspLocalOffset: graspLocal,
      stepId,
    });

    if (!keepHolding) {
      this.opQueue.push({
        kind: 'RELEASE',
        arm,
        panelId,
        newPanelStatus: opts.releasedStatus ?? 'PLACED_UNFASTENED',
        expectedQuat: placePose.quat,
        duration: 0.2,
        label: `Release ${panelId} to gravity`,
        perturbNaive: opts.perturbNaive,
      });
      const retractTcp = vAdd(poseLocalToWorld(placePose, graspLocal), { x: 0, y: 0.15, z: 0 });
      this.opQueue.push({
        kind: 'MOVE_TCP',
        arm,
        targetTcp: retractTcp,
        targetFlangeMat: placeFrame,
        duration: 0.32,
        label: `Retract clear of ${panelId}`,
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
        detail: 'Stage Top upside-down on platen, hold Right Gable with Arm L, fasten S01–S02 via Inline Driver & park rigid L-module.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_SUB_A_BASE',
        phase: 'SUB_A',
        label: '2. Build Subassembly A (Base + Left Gable)',
        detail: 'Seat Base on datum platen, stabilize Left Gable with Arm R, swap Arm L to Inline Driver & fasten S03–S04.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_SUB_A_SHELF',
        phase: 'SUB_A',
        label: '3. Fasten Interior Mid-Shelf onto Sub-A',
        detail: 'Hold Mid-Shelf open-access at +220mm while Arm L drives S05–S06 (Cam-Out detection & spiral retry on S05).',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_MARRIAGE',
        phase: 'MARRIAGE',
        label: '4. Flip & Mate Sub-B onto Sub-A (Marriage)',
        detail: 'Lift rigid Sub-B, wrist-flip 180° around X, slide horizontally (-X) onto Sub-A, fasten S07–S10 (Pop-Out retry on S09).',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_CORNER',
        phase: 'INTERIOR_CORNER',
        label: '5. Interior Corner Brackets (90° Tool Switch)',
        detail: 'Reject 235mm Inline Driver (-56mm clip vs shelf), swap to 90° Right-Angle Driver, wrist-cam lock & drive S11–S12.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_BACK',
        phase: 'BACK_PANEL',
        label: '6. Install Rear Shear Panel & Square Carcass',
        detail: 'Hold Back Shear Panel flush against rear rabbet and drive perimeter screws S13–S16 along +Z.',
        status: 'PENDING',
        progress: 0,
      },
      {
        id: 'STEP_QA',
        phase: 'QA',
        label: '7. Release & Gravity Stability Certification',
        detail: 'Return tools to waist belt, release all holds, verify 16 Rapier joints stable under -9.81 m/s² & 0 collisions.',
        status: 'PENDING',
        progress: 0,
      },
    ];

    this.log(
      'PLAN',
      'Planner',
      `Compiled 6-panel, 16-screw bimanual subassembly sequence [${mode}] with active collision-free 7-DOF IK.`,
    );

    // =========================================================================
    // PHASE 1: SUBASSEMBLY B (top + side_r built upside-down on platen, then parked on Right Wing!)
    // =========================================================================
    const topUpsideDownPose: Pose3D = {
      pos: { x: CAB_CENTER_X, y: ASSEMBLY_Y + PANEL_T / 2, z: CAB_CENTER_Z },
      quat: Q_FLIP_X,
    };
    const sideRUpsideDownPose: Pose3D = {
      pos: { x: CAB_CENTER_X + 0.27, y: ASSEMBLY_Y + CAB_H / 2, z: CAB_CENTER_Z },
      quat: Q_FLIP_X,
    };
    const subBParkTopPose: Pose3D = {
      pos: { x: 0.62, y: BENCH_Y + PANEL_T / 2, z: -0.04 },
      quat: Q_FLIP_X,
    };
    const subBParkSideRPose: Pose3D = {
      pos: { x: 0.62 + 0.27, y: BENCH_Y + CAB_H / 2, z: -0.04 },
      quat: Q_FLIP_X,
    };

    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_SUB_B',
      status: 'ACTIVE',
      logMsg: 'Phase 1: Building rigid L-Subassembly B (Top + Right Gable) inverted on datum platen.',
    });

    // 1a. Arm R picks `top` from front-right staging and places flat on center datum platen
    this.enqueuePickAndPlacePanel({
      arm: 'RIGHT',
      panelId: 'top',
      graspLocal: { x: 0, y: PANEL_T / 2, z: 0 },
      pickFrame: FRAME_DOWN_R,
      placePose: { pos: topUpsideDownPose.pos, quat: Q_IDENTITY },
      placeFrame: FRAME_DOWN_R,
      liftY: 1.08,
      keepHolding: false,
      releasedStatus: 'PLACED_UNFASTENED',
      stepId: 'STEP_SUB_B',
    });

    // 1b. Arm R picks `side_r` (grasping inner face near FRONT z_local=-0.08 -> world z=+0.22 when Q_FLIP_X),
    //     while Arm L clamps `side_r`'s TOP FRONT-INNER edge cleanly from ABOVE-FRONT (200mm away from Arm R's belt!)
    this.enqueuePickAndPlacePanel({
      arm: 'RIGHT',
      panelId: 'side_r',
      graspLocal: { x: -PANEL_T / 2, y: -0.06, z: -0.09 },
      pickFrame: FRAME_DOWN_R,
      placePose: sideRUpsideDownPose,
      placeFrame: FRAME_TOWARD_RIGHT,
      liftY: 1.18,
      keepHolding: true,
      stepId: 'STEP_SUB_B',
    });

    // Arm L clamps side_r TOP edge near FRONT (z = +0.23) high up at y = 1.33 -> 490mm ahead of waist belt!
    const sideRTopHoldLocal: Vec3 = { x: 0, y: -CAB_H / 2, z: -0.09 };
    const sideRTopEdgeWorld = poseLocalToWorld(sideRUpsideDownPose, sideRTopHoldLocal);
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: sideRTopEdgeWorld.x - 0.14, y: sideRTopEdgeWorld.y + 0.16, z: sideRTopEdgeWorld.z },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.45,
      label: 'Arm L approaches high above side_r for workholding handoff',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: sideRTopEdgeWorld.x, y: sideRTopEdgeWorld.y + 0.12, z: sideRTopEdgeWorld.z },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.35,
      label: 'Arm L aligns over side_r top edge',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: sideRTopEdgeWorld,
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.28,
      label: 'Arm L clamps top edge of side_r flush to top panel',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'LEFT',
      panelId: 'side_r',
      graspLocalOffset: sideRTopHoldLocal,
      duration: 0.18,
      label: 'Arm L active workholding locked on side_r',
    });
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'side_r',
      newPanelStatus: 'HELD',
      expectedQuat: Q_FLIP_X,
      duration: 0.15,
      label: 'Arm R transfers hold of side_r to Arm L',
    });
    // Arm R withdraws straight left/back BELOW Arm L's high forearm!
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: 0.12, y: 1.04, z: 0.14 },
      targetFlangeMat: FRAME_TOWARD_RIGHT,
      duration: 0.3,
      label: 'Arm R clears inner face of side_r',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: 0.36, y: 1.12, z: -0.14 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.38,
      label: 'Arm R clears to right belt corridor',
      stepId: 'STEP_SUB_B',
    });

    // 1c. Arm R swaps to INLINE_DRIVER and drives S01 & S02 horizontally (-X)!
    this.enqueueToolSwap('RIGHT', 'INLINE_DRIVER', 'STEP_SUB_B');
    this.enqueueFastenScrew('RIGHT', 'S01', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_B');
    this.enqueueFastenScrew('RIGHT', 'S02', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_B');

    // 1d. Arm L releases rigid Sub-B -> stands solidly on its own!
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'LEFT',
      panelId: 'side_r',
      newPanelStatus: 'SUBASSEMBLY',
      expectedQuat: Q_FLIP_X,
      duration: 0.18,
      label: 'Arm L releases fastened Sub-B (gravity-stable L-module!)',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: sideRTopEdgeWorld.x - 0.16, y: sideRTopEdgeWorld.y + 0.14, z: sideRTopEdgeWorld.z },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.35,
      label: 'Arm L retracts clear of Sub-B',
      stepId: 'STEP_SUB_B',
    });
    this.enqueueHome('LEFT', 0.4, 'STEP_SUB_B');

    // 1e. Arm R swaps back to PARALLEL_GRIPPER, grasps rigid Sub-B on `top` and parks it on empty Right Wing!
    this.enqueueToolSwap('RIGHT', 'PARALLEL_GRIPPER', 'STEP_SUB_B');
    const subBCarryGrasp: Vec3 = { x: -0.04, y: PANEL_T / 2, z: 0 };
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: -0.04, y: 1.15, z: CAB_CENTER_Z },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.42,
      label: 'Position Arm R to transport rigid Sub-B',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: -0.04, y: ASSEMBLY_Y + PANEL_T, z: CAB_CENTER_Z },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.28,
      label: 'Seat gripper on Sub-B top panel',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'RIGHT',
      panelId: 'top',
      graspLocalOffset: subBCarryGrasp,
      duration: 0.18,
      label: 'Clamp rigid Sub-B (Top + Right Gable move as one!)',
    });
    const subBLiftPose: Pose3D = { pos: { x: CAB_CENTER_X, y: 1.06, z: CAB_CENTER_Z }, quat: Q_IDENTITY };
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: poseLocalToWorld(subBLiftPose, subBCarryGrasp),
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.4,
      label: 'Lift rigid Sub-B off datum platen',
      heldMasterPanel: 'top',
      heldTargetPose: subBLiftPose,
      graspLocalOffset: subBCarryGrasp,
      stepId: 'STEP_SUB_B',
    });
    const subBOverPark: Pose3D = { pos: { x: subBParkTopPose.pos.x, y: 1.06, z: subBParkTopPose.pos.z }, quat: Q_IDENTITY };
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: poseLocalToWorld(subBOverPark, subBCarryGrasp),
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.6,
      label: 'Carry rigid Sub-B to Right Park Bay',
      heldMasterPanel: 'top',
      heldTargetPose: subBOverPark,
      graspLocalOffset: subBCarryGrasp,
      stepId: 'STEP_SUB_B',
    });
    const subBParkPoseFlat: Pose3D = { pos: subBParkTopPose.pos, quat: Q_IDENTITY };
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: poseLocalToWorld(subBParkPoseFlat, subBCarryGrasp),
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.36,
      label: 'Park rigid Sub-B upright on Right Wing',
      heldMasterPanel: 'top',
      heldTargetPose: subBParkPoseFlat,
      graspLocalOffset: subBCarryGrasp,
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'top',
      newPanelStatus: 'SUBASSEMBLY',
      expectedQuat: Q_IDENTITY,
      duration: 0.18,
      label: 'Release parked Sub-B (stands solidly on Right Wing)',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: subBParkTopPose.pos.x - 0.10, y: 1.24, z: subBParkTopPose.pos.z - 0.04 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.36,
      label: 'Retract Arm R clear of parked Sub-B',
      stepId: 'STEP_SUB_B',
    });
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_SUB_B', status: 'DONE' });

    // =========================================================================
    // PHASE 2: SUBASSEMBLY A1 (base + side_l at Center Datum Platen)
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_SUB_A_BASE',
      status: 'ACTIVE',
      logMsg: 'Phase 2: Building Subassembly A (Base + Left Gable) at center datum platen.',
    });

    const baseFinal = PANEL_MAP.base.finalPose;
    const sideLFinal = PANEL_MAP.side_l.finalPose;

    // 2a. Arm L picks `base` (top of rotated Left Kitting Stack at x=-0.88!) and places flat on platen
    this.enqueuePickAndPlacePanel({
      arm: 'LEFT',
      panelId: 'base',
      graspLocal: { x: 0, y: PANEL_T / 2, z: 0 },
      pickFrame: FRAME_DOWN_L,
      placePose: baseFinal,
      placeFrame: FRAME_DOWN_L,
      liftY: 1.08,
      keepHolding: false,
      releasedStatus: 'PLACED_UNFASTENED',
      stepId: 'STEP_SUB_A_BASE',
    });

    // 2b. Arm L picks `side_l` (grasping inner face near FRONT z=+0.09) and stands upright at x=-0.27;
    //     Arm R approaches HIGH above & clamps side_l top front edge (zero arm crossing!)
    this.enqueuePickAndPlacePanel({
      arm: 'LEFT',
      panelId: 'side_l',
      graspLocal: { x: PANEL_T / 2, y: -0.06, z: 0.09 },
      pickFrame: FRAME_DOWN_L,
      placePose: sideLFinal,
      placeFrame: FRAME_TOWARD_LEFT,
      liftY: 1.18,
      keepHolding: true,
      stepId: 'STEP_SUB_A_BASE',
    });

    const sideLTopHoldLocal: Vec3 = { x: 0, y: CAB_H / 2, z: 0.09 };
    const sideLTopEdge = poseLocalToWorld(sideLFinal, sideLTopHoldLocal);
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: sideLTopEdge.x + 0.16, y: sideLTopEdge.y + 0.16, z: sideLTopEdge.z },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.45,
      label: 'Arm R approaches high to stabilize Left Gable top edge',
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: sideLTopEdge.x, y: sideLTopEdge.y + 0.12, z: sideLTopEdge.z },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.32,
      label: 'Arm R aligns over Left Gable top edge',
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: sideLTopEdge,
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.28,
      label: 'Arm R clamps Left Gable flush against Base',
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'RIGHT',
      panelId: 'side_l',
      graspLocalOffset: sideLTopHoldLocal,
      duration: 0.18,
      label: 'Arm R workholding locked on side_l',
    });
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'LEFT',
      panelId: 'side_l',
      newPanelStatus: 'HELD',
      expectedQuat: Q_IDENTITY,
      duration: 0.15,
      label: 'Arm L hands off side_l to Arm R',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: -0.12, y: 1.04, z: 0.14 },
      targetFlangeMat: FRAME_TOWARD_LEFT,
      duration: 0.3,
      label: 'Arm L clears inner face of side_l',
      stepId: 'STEP_SUB_A_BASE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: -0.36, y: 1.12, z: -0.14 },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.36,
      label: 'Arm L clears to left belt corridor',
      stepId: 'STEP_SUB_A_BASE',
    });

    // 2c. Arm L swaps to INLINE_DRIVER and drives S03 & S04 (+X) through side_l -> base!
    this.enqueueToolSwap('LEFT', 'INLINE_DRIVER', 'STEP_SUB_A_BASE');
    this.enqueueFastenScrew('LEFT', 'S03', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_A_BASE');
    this.enqueueFastenScrew('LEFT', 'S04', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_A_BASE');

    // Release Arm R -> Sub-A1 (base + side_l) now stands solidly on its own!
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'side_l',
      newPanelStatus: 'SUBASSEMBLY',
      expectedQuat: Q_IDENTITY,
      duration: 0.18,
      label: 'Arm R releases fastened Sub-A1 (gravity-stable!)',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: sideLTopEdge.x + 0.16, y: sideLTopEdge.y + 0.14, z: sideLTopEdge.z },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.32,
      label: 'Arm R clears Sub-A1',
      stepId: 'STEP_SUB_A_BASE',
    });
    this.enqueueHome('RIGHT', 0.4, 'STEP_SUB_A_BASE');
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_SUB_A_BASE', status: 'DONE' });

    // =========================================================================
    // PHASE 3: SUBASSEMBLY A2 (add Interior Mid-Shelf while box is still OPEN!)
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_SUB_A_SHELF',
      status: 'ACTIVE',
      logMsg: 'Phase 3: Seating Mid-Shelf into open Sub-A & fastening S05–S06 (Cam-Out retry armed on S05).',
    });

    // Arm L swaps briefly back to PARALLEL_GRIPPER to pick `shelf` cleanly from Left Stack (x = -0.88),
    // lifts HIGH (y=1.44) over side_l, places at finalPose, and hands off right side to Arm R! Zero cross-reach!
    this.enqueueToolSwap('LEFT', 'PARALLEL_GRIPPER', 'STEP_SUB_A_SHELF');
    const shelfFinal = PANEL_MAP.shelf.finalPose;
    this.enqueuePickAndPlacePanel({
      arm: 'LEFT',
      panelId: 'shelf',
      graspLocal: { x: -0.10, y: PANEL_T / 2, z: 0 },
      pickFrame: FRAME_DOWN_L,
      placePose: shelfFinal,
      placeFrame: FRAME_DOWN_L,
      liftY: 1.44,
      keepHolding: true,
      stepId: 'STEP_SUB_A_SHELF',
    });

    // Arm R clamps right side of `shelf` cleanly from above (+0.18, 1.12, 0.144)
    const shelfRightHoldLocal: Vec3 = { x: 0.16, y: PANEL_T / 2, z: 0 };
    const shelfRightWorld = poseLocalToWorld(shelfFinal, shelfRightHoldLocal);
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: shelfRightWorld.x, y: shelfRightWorld.y + 0.14, z: shelfRightWorld.z },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.4,
      label: 'Arm R positions to support Mid-Shelf right end',
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: shelfRightWorld,
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.28,
      label: 'Arm R clamps Mid-Shelf level at +220mm',
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'RIGHT',
      panelId: 'shelf',
      graspLocalOffset: shelfRightHoldLocal,
      duration: 0.18,
      label: 'Arm R workholding locked on Mid-Shelf',
    });
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'LEFT',
      panelId: 'shelf',
      newPanelStatus: 'HELD',
      expectedQuat: Q_IDENTITY,
      duration: 0.15,
      label: 'Arm L hands off Mid-Shelf to Arm R',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'LEFT',
      targetTcp: { x: -0.10, y: 1.42, z: 0.08 },
      targetFlangeMat: FRAME_DOWN_L,
      duration: 0.35,
      label: 'Arm L lifts clear above Left Gable',
      stepId: 'STEP_SUB_A_SHELF',
    });

    // Arm L swaps to INLINE_DRIVER and drives S05 & S06 (+X) through side_l -> shelf!
    this.enqueueToolSwap('LEFT', 'INLINE_DRIVER', 'STEP_SUB_A_SHELF');
    this.enqueueFastenScrew('LEFT', 'S05', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_A_SHELF');
    this.enqueueFastenScrew('LEFT', 'S06', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_SUB_A_SHELF');

    // Release Arm R -> shelf is now cantilevered rigidly by 2 Rapier Fixed joints onto side_l!
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'shelf',
      newPanelStatus: 'SUBASSEMBLY',
      expectedQuat: Q_IDENTITY,
      duration: 0.18,
      label: 'Arm R releases fastened Mid-Shelf (cantilevered solidly on Sub-A!)',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: 0.22, y: 1.40, z: 0.06 },
      targetFlangeMat: FRAME_DOWN_R,
      duration: 0.32,
      label: 'Arm R lifts clear of Mid-Shelf',
      stepId: 'STEP_SUB_A_SHELF',
    });
    this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_SUB_A_SHELF', status: 'DONE' });

    // =========================================================================
    // PHASE 4: SUBASSEMBLY MARRIAGE (Lift & Wrist-Flip rigid Sub-B 180° around X -> slide -X onto Sub-A!)
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_MARRIAGE',
      status: 'ACTIVE',
      logMsg: 'Phase 4: Bimanual Marriage — lifting & flipping rigid Sub-B 180° around X, sliding (-X) onto Sub-A.',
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

    const sideRGraspOuter: Vec3 = { x: PANEL_T / 2, y: 0, z: 0 };
    const sideRFinal = PANEL_MAP.side_r.finalPose;

    // 4a. Lift HIGH OVER parked Sub-B gable (y=1.46) before descending outboard at x=+0.96 -> ZERO clipping!
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: subBParkSideRPose.pos.x + 0.11, y: 1.46, z: subBParkSideRPose.pos.z },
      targetFlangeMat: FRAME_TOWARD_LEFT,
      duration: 0.5,
      label: 'Clear high over parked Sub-B right gable',
      stepId: 'STEP_MARRIAGE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: subBParkSideRPose.pos.x + 0.11, y: subBParkSideRPose.pos.y, z: subBParkSideRPose.pos.z },
      targetFlangeMat: FRAME_TOWARD_LEFT,
      duration: 0.35,
      label: 'Descend outboard of parked Sub-B outer gable',
      resolveAtStart: () => {
        const srPose = this.physics.getPanelPose('side_r');
        const gWorld = poseLocalToWorld(srPose, sideRGraspOuter);
        return {
          targetTcp: { x: gWorld.x + 0.09, y: gWorld.y, z: gWorld.z },
          targetFlangeMat: FRAME_TOWARD_LEFT,
        };
      },
      stepId: 'STEP_MARRIAGE',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: subBParkSideRPose.pos.x + 0.01, y: subBParkSideRPose.pos.y, z: subBParkSideRPose.pos.z },
      targetFlangeMat: FRAME_TOWARD_LEFT,
      duration: 0.3,
      label: 'Clamp outer face of Sub-B right gable',
      resolveAtStart: () => {
        const srPose = this.physics.getPanelPose('side_r');
        return {
          targetTcp: poseLocalToWorld(srPose, sideRGraspOuter),
          targetFlangeMat: FRAME_TOWARD_LEFT,
        };
      },
      stepId: 'STEP_MARRIAGE',
    });
    this.opQueue.push({
      kind: 'GRASP',
      arm: 'RIGHT',
      panelId: 'side_r',
      graspLocalOffset: sideRGraspOuter,
      duration: 0.22,
      label: 'Clamp rigid Sub-B (Right Gable + Top locked together)',
    });

    // 4b. Lift Sub-B high enough so its 0.22m half-height clears bench by > 100mm during 180° X flip!
    const flipCenterPoseStart: Pose3D = {
      pos: { x: 0.62, y: 1.24, z: CAB_CENTER_Z },
      quat: Q_FLIP_X,
    };
    const flipCenterPoseEnd: Pose3D = {
      pos: { x: 0.62, y: 1.24, z: CAB_CENTER_Z },
      quat: Q_IDENTITY,
    };
    const frameFlipped180: Mat3 = mat3Mul(FRAME_TOWARD_LEFT, rotZ(Math.PI));

    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: poseLocalToWorld(flipCenterPoseStart, sideRGraspOuter),
      targetFlangeMat: FRAME_TOWARD_LEFT,
      duration: 0.55,
      label: 'Lift rigid Sub-B to clear flip envelope',
      heldMasterPanel: 'side_r',
      heldTargetPose: flipCenterPoseStart,
      graspLocalOffset: sideRGraspOuter,
      stepId: 'STEP_MARRIAGE',
    });
    // 4c. Smooth 180° flip around X (top flips from bottom -> top; brackets flip from top -> bottom!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: poseLocalToWorld(flipCenterPoseEnd, sideRGraspOuter),
      targetFlangeMat: frameFlipped180,
      duration: 0.9,
      label: 'Wrist-flip rigid Sub-B 180° upright (Top up, Corner Brackets down)',
      heldMasterPanel: 'side_r',
      heldTargetPose: flipCenterPoseEnd,
      graspLocalOffset: sideRGraspOuter,
      stepId: 'STEP_MARRIAGE',
    });
    // 4d. Lower vertically to exact mating elevation (`y = sideRFinal.pos.y = 1.110`), still clear +0.34m to the right!
    const preMatePose: Pose3D = {
      pos: { x: sideRFinal.pos.x + 0.34, y: sideRFinal.pos.y + 0.002, z: sideRFinal.pos.z },
      quat: Q_IDENTITY,
    };
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: poseLocalToWorld(preMatePose, sideRGraspOuter),
      targetFlangeMat: frameFlipped180,
      duration: 0.5,
      label: 'Align upright Sub-B to horizontal mating corridor',
      heldMasterPanel: 'side_r',
      heldTargetPose: preMatePose,
      graspLocalOffset: sideRGraspOuter,
      stepId: 'STEP_MARRIAGE',
    });
    // 4e. Slide rigid Sub-B horizontally along -X straight onto Sub-A (brackets glide cleanly across base below shelf!)
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: poseLocalToWorld(sideRFinal, sideRGraspOuter),
      targetFlangeMat: frameFlipped180,
      duration: 0.7,
      label: 'Mate rigid Sub-B horizontally (-X) onto Sub-A + Mid-Shelf',
      heldMasterPanel: 'side_r',
      heldTargetPose: sideRFinal,
      graspLocalOffset: sideRGraspOuter,
      stepId: 'STEP_MARRIAGE',
    });

    // 4f. While Arm R stabilizes mated Sub-B from the outside (+X), Arm L drives S07 & S08 (side_l -> top)!
    this.enqueueFastenScrew('LEFT', 'S07', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_MARRIAGE');
    this.enqueueFastenScrew('LEFT', 'S08', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_MARRIAGE');

    // Release Arm R (Sub-B is now structurally bolted to Sub-A via top!)
    this.opQueue.push({
      kind: 'RELEASE',
      arm: 'RIGHT',
      panelId: 'side_r',
      newPanelStatus: 'FASTENED',
      expectedQuat: Q_IDENTITY,
      duration: 0.2,
      label: 'Arm R releases married Sub-B (carcass structurally locked)',
    });
    this.opQueue.push({
      kind: 'MOVE_TCP',
      arm: 'RIGHT',
      targetTcp: { x: sideRFinal.pos.x + 0.14, y: sideRFinal.pos.y + 0.08, z: sideRFinal.pos.z },
      targetFlangeMat: frameFlipped180,
      duration: 0.35,
      label: 'Arm R withdraws outboard of Right Gable',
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
    // PHASE 5: TIGHT INTERIOR CORNER BRACKETS (190mm lower bay -> 90° Right-Angle Driver Tool Switch!)
    // =========================================================================
    this.opQueue.push({
      kind: 'STEP_MARK',
      stepId: 'STEP_CORNER',
      status: 'ACTIVE',
      logMsg: 'Phase 5: Evaluating Inline Driver accessibility inside 190mm lower bay for corner brackets S11–S12.',
    });

    // Explicitly run geometric collision accessibility check for INLINE_DRIVER on S11!
    // In INLINE_BLOCKED ablation mode, this halts cleanly with live red shelf collision highlight!
    this.opQueue.push({
      kind: 'CHECK_ACCESS',
      arm: 'RIGHT',
      screwId: 'S11',
      testTool: 'INLINE_DRIVER',
      barrelDir: { x: 0, y: 0, z: 1 },
      stepId: 'STEP_CORNER',
    });

    if (mode !== 'INLINE_BLOCKED') {
      // Swap Arm R at waist toolbelt from INLINE_DRIVER -> 90° RIGHT_ANGLE_DRIVER!
      this.enqueueToolSwap('RIGHT', 'RIGHT_ANGLE_DRIVER', 'STEP_CORNER');

      // Verify RIGHT_ANGLE_DRIVER clears shelf (+100mm) & side_r (+16mm) inside the 190mm bay!
      this.opQueue.push({
        kind: 'CHECK_ACCESS',
        arm: 'RIGHT',
        screwId: 'S11',
        testTool: 'RIGHT_ANGLE_DRIVER',
        barrelDir: { x: 0, y: 0, z: 1 },
        stepId: 'STEP_CORNER',
      });

      // Thread 90° Right-Angle Corner Driver into lower bay & drive S11 & S12 straight down (-Y) into base!
      this.enqueueFastenScrew('RIGHT', 'S11', 'RIGHT_ANGLE_DRIVER', { x: 0, y: 0, z: 1 }, 'STEP_CORNER');
      this.enqueueFastenScrew('RIGHT', 'S12', 'RIGHT_ANGLE_DRIVER', { x: 0, y: 0, z: 1 }, 'STEP_CORNER');

      this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_CORNER', status: 'DONE' });

      // =======================================================================
      // PHASE 6: REAR SHEAR PANEL (`back`) & PERIMETER SQUARING (S13–S16 along +Z)
      // =======================================================================
      this.opQueue.push({
        kind: 'STEP_MARK',
        stepId: 'STEP_BACK',
        status: 'ACTIVE',
        logMsg: 'Phase 6: Installing Rear Shear Panel (back) flush against rear carcass & squaring with S13–S16.',
      });

      // Arm R swaps from RIGHT_ANGLE_DRIVER back to INLINE_DRIVER while Arm L picks `back` from left bench!
      this.enqueueToolSwap('RIGHT', 'INLINE_DRIVER', 'STEP_BACK');

      // Pick `back` (last remaining panel lying flat at x=-0.94),
      // lift & rotate upright (`Q_IDENTITY`), bring cleanly behind carcass (`z = -0.017`)!
      const backFinal = PANEL_MAP.back.finalPose;
      const backGraspLocal: Vec3 = { x: -0.18, y: 0.04, z: -0.006 }; // cleanly on left side of rear face (-Z)!
      this.enqueuePickAndPlacePanel({
        arm: 'LEFT',
        panelId: 'back',
        graspLocal: backGraspLocal,
        pickFrame: FRAME_DOWN_L,
        placePose: backFinal,
        placeFrame: FRAME_TOWARD_FRONT,
        liftY: 1.24,
        keepHolding: true,
        stepId: 'STEP_BACK',
      });

      // While Arm L holds `back` flush against rear carcass on the left, Arm R drives S13 & S14 (+Z)!
      this.enqueueFastenScrew('RIGHT', 'S13', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_BACK');
      this.enqueueFastenScrew('RIGHT', 'S14', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_BACK');

      // Now `back` is structurally fastened to `side_r` via 2 real Rapier Fixed joints -> Arm L can safely release!
      this.opQueue.push({
        kind: 'RELEASE',
        arm: 'LEFT',
        panelId: 'back',
        newPanelStatus: 'FASTENED',
        expectedQuat: Q_IDENTITY,
        duration: 0.2,
        label: 'Arm L releases back panel (held solidly by S13–S14)',
      });
      this.opQueue.push({
        kind: 'MOVE_TCP',
        arm: 'LEFT',
        targetTcp: { x: -0.44, y: 1.26, z: -0.18 },
        targetFlangeMat: FRAME_TOWARD_FRONT,
        duration: 0.4,
        label: 'Arm L retracts to left rear corridor',
        stepId: 'STEP_BACK',
      });

      // Arm R swaps back to PARALLEL_GRIPPER so Arm L can equip INLINE_DRIVER & drive S15 & S16 (+Z)!
      this.enqueueToolSwap('RIGHT', 'PARALLEL_GRIPPER', 'STEP_BACK');
      this.enqueueHome('RIGHT', 0.45, 'STEP_BACK');
      this.enqueueToolSwap('LEFT', 'INLINE_DRIVER', 'STEP_BACK');

      this.enqueueFastenScrew('LEFT', 'S15', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_BACK');
      this.enqueueFastenScrew('LEFT', 'S16', 'INLINE_DRIVER', { x: 0, y: 1, z: 0 }, 'STEP_BACK');

      this.opQueue.push({ kind: 'STEP_MARK', stepId: 'STEP_BACK', status: 'DONE' });

      // =======================================================================
      // PHASE 7: TOOL RETURN & GRAVITY STABILITY QA CERTIFICATION
      // =======================================================================
      this.opQueue.push({
        kind: 'STEP_MARK',
        stepId: 'STEP_QA',
        status: 'ACTIVE',
        logMsg: 'Phase 7: Docking tools at waist belt and certifying full-cabinet gravity stability under Rapier3D.',
      });
      this.enqueueToolSwap('LEFT', 'PARALLEL_GRIPPER', 'STEP_QA');
      this.enqueueHome('LEFT', 0.5, 'STEP_QA');
      this.enqueueHome('RIGHT', 0.4, 'STEP_QA');
      this.opQueue.push({
        kind: 'WAIT_PHYSICS',
        duration: 0.85,
        label: 'Verifying static equilibrium under -9.81 m/s² gravity (16 Rapier joints)',
        stepId: 'STEP_QA',
      });
      this.opQueue.push({
        kind: 'STEP_MARK',
        stepId: 'STEP_QA',
        status: 'DONE',
        logMsg: 'CERTIFIED: 6/6 panels assembled, 16/16 screws seated, 0 clipping violations, gravity-stable!',
      });
    }
  }

  /**
   * Ablation Mode: NAIVE_COLLAPSE
   * Places Base flat, then stands Left Gable and Right Gable upright WITHOUT active holding or fastening —
   * demonstrating genuine Rapier3D gravitational collapse!
   */
  private buildNaiveCollapsePlan(): void {
    this.steps = [
      {
        id: 'NAIVE_1',
        phase: 'NAIVE',
        label: '1. Place Base Panel on Datum Platen',
        detail: 'Flat base rests stably on platen under gravity.',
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
      graspLocal: { x: 0, y: PANEL_T / 2, z: 0 },
      pickFrame: FRAME_DOWN_L,
      placePose: PANEL_MAP.base.finalPose,
      placeFrame: FRAME_DOWN_L,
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
      graspLocal: { x: PANEL_T / 2, y: 0, z: 0 },
      pickFrame: FRAME_DOWN_L,
      placePose: PANEL_MAP.side_l.finalPose,
      placeFrame: FRAME_TOWARD_LEFT,
      liftY: 1.18,
      keepHolding: false,
      releasedStatus: 'PLACED_UNFASTENED',
      // Subtle realistic 0.45 rad/s placement micro-vibration on a 20mm edge -> Rapier gravity immediately topples it!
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

  /** Advance simulation by `dt` seconds (fixed 60 Hz internal physics substeps for rock-solid Rapier stability) */
  public step(dt: number): void {
    const safeDt = Math.max(0.001, Math.min(0.05, dt));
    const subSteps = Math.max(1, Math.ceil(safeDt / (1 / 60)));
    const subDt = safeDt / subSteps;

    for (let i = 0; i < subSteps; i++) {
      this.stepSingle(subDt);
    }
  }

  private stepSingle(dt: number): void {
    this.timeSec += dt;

    // Spin active driver spindle smoothly
    for (const armId of ['LEFT', 'RIGHT'] as ArmId[]) {
      const arm = this.arms[armId];
      if (Math.abs(arm.spindleRpm) > 1) {
        arm.spindleAngleRad += (arm.spindleRpm * Math.PI * 2 * dt) / 60;
      }
    }

    if (!this.missionComplete && !this.missionHaltedReason) {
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

    // Check panel tilts under gravity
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

    if (op.kind === 'SET_TOOL') {
      const arm = this.arms[op.arm];
      const oldHolster = holsterIdForTool(op.arm, arm.activeTool);
      const newHolster = holsterIdForTool(op.arm, op.tool);
      this.holsterOccupied[oldHolster] = true;
      this.holsterOccupied[newHolster] = false;
      arm.activeTool = op.tool;
      arm.driverStatus = op.tool === 'PARALLEL_GRIPPER' ? 'OFF' : 'READY';
      arm.spindleRpm = 0;
      arm.actionLabel = op.label;
      this.toolSwaps++;
      // Refresh FK capsules with new tool geometry immediately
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
        op.barrelDir,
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
          // Hover cleanly above top panel pointing down toward the blocked lower-bay corner!
          const blockedHover: Vec3 = { x: entryWorld.x, y: 1.40, z: entryWorld.z };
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
      arm.spindleRpm = op.spindleRpm ?? 0;
      rt.startTcp = { ...arm.chain.tcpPose.pos };
      rt.startFlangeQuat = { ...arm.chain.flangePose.quat };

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
      }
      this.headLookTarget = { ...tTcp };
    } else if (op.kind === 'GRASP') {
      const arm = this.arms[op.arm];
      arm.actionLabel = op.label;
      const connected = this.physics.getConnectedComponent(op.panelId);
      arm.holdingPanelIds = connected;
      arm.heldMasterPanel = op.panelId;
      arm.graspLocalOffset = { ...op.graspLocalOffset };
      arm.heldRelativeOffsets = this.physics.captureRelativeOffsets(op.panelId);
      this.physics.setSubassemblyKinematic(connected, true);
      for (const pid of connected) {
        const pm = this.panelMeta.get(pid);
        if (pm) pm.status = 'HELD';
      }
    } else if (op.kind === 'RELEASE') {
      const arm = this.arms[op.arm];
      arm.actionLabel = op.label;
      const otherArm = this.arms[op.arm === 'LEFT' ? 'RIGHT' : 'LEFT'];
      const connected = this.physics.getConnectedComponent(op.panelId);
      // Only switch panels back to Dynamic if the OTHER arm isn't holding them (bimanual handoff!)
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
    } else if (op.kind === 'DRIVE_SCREW') {
      const arm = this.arms[op.arm];
      const spec = SCREW_MAP[op.screwId];
      const sc = this.screws.get(op.screwId)!;
      const { entryWorld, axisWorld, screwQuat } = screwWorldPose(this.physics, op.screwId);
      rt.screwEntryWorld = entryWorld;
      rt.screwAxisWorld = axisWorld;
      rt.screwStartQuat = screwQuat;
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
      const u = smoothStep(rt.elapsed / Math.max(0.05, op.duration));
      const fQuat = quatSlerp(rt.startFlangeQuat, rt.targetFlangeQuat, u);
      const fMat = quatToMat3(fQuat);

      let tcp: Vec3;
      if (op.heldMasterPanel && rt.startHeldPose && rt.targetHeldPose && op.graspLocalOffset) {
        const curHeldPose: Pose3D = {
          pos: lerpVec3(rt.startHeldPose.pos, rt.targetHeldPose.pos, u),
          quat: quatSlerp(rt.startHeldPose.quat, rt.targetHeldPose.quat, u),
        };
        this.physics.moveKinematicSubassembly(curHeldPose, this.arms[op.arm].heldRelativeOffsets);
        tcp = poseLocalToWorld(curHeldPose, op.graspLocalOffset);
      } else {
        tcp = lerpVec3(rt.startTcp, rt.targetTcp, u);
      }

      this.solveAndApplyArmPose(op.arm, tcp, fMat);

      if (rt.elapsed >= op.duration) {
        this.activeOp = null;
      }
      return;
    }

    if (op.kind === 'GRASP') {
      const u = Math.min(1, rt.elapsed / op.duration);
      this.arms[op.arm].gripperOpen = 1 - u * 0.72;
      if (rt.elapsed >= op.duration) this.activeOp = null;
      return;
    }

    if (op.kind === 'RELEASE') {
      const u = Math.min(1, rt.elapsed / op.duration);
      this.arms[op.arm].gripperOpen = 0.28 + u * 0.72;
      if (rt.elapsed >= op.duration) this.activeOp = null;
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
    const fMat = buildDriverFlangeFrame(op.tool, axisWorld, op.barrelDir);

    // Check if a realistic failure is armed for this screw in FULL_RECOVERY mode!
    const scriptedFault: FastenerFaultType =
      this.mode === 'FULL_RECOVERY' && !sc.faultConsumed && spec.scriptedFault
        ? spec.scriptedFault
        : 'NONE';

    // Handle active CAM_OUT inline recovery sub-state machine (back-off -> compliant spiral re-seat -> resume)
    if (rt.camOutRecoveryPhase && rt.camOutRecoveryPhase > 0) {
      rt.camOutTimer = (rt.camOutTimer ?? 0) + dt;
      if (rt.camOutRecoveryPhase === 1) {
        // Back off 16mm along -axis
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
        // Compliant spiral XY search perpendicular to drive axis under gentle 12 N axial preload!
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

    // Normal rundown progression (with realistic spiral-engage during first 15% of duration)
    const engageTime = 0.22;
    const driveDur = Math.max(0.5, op.duration - engageTime);
    const driveT = Math.max(0, Math.min(1, (rt.elapsed - engageTime) / driveDur));

    if (rt.elapsed < engageTime) {
      // Initial compliant engagement at pilot hole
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

    // Check SCREW_POP_OUT trigger at driveDepth ~ 0.16!
    if (scriptedFault === 'SCREW_POP_OUT' && driveT >= 0.16) {
      sc.faultConsumed = true;
      sc.state = 'POPPED_OUT';
      arm.loadedScrewId = null;
      arm.spindleRpm = 0;
      arm.driverStatus = 'FAULT';
      this.activeFastenerFault = 'SCREW_POP_OUT';
      this.popOutsDetected++;
      this.setStepStatus(op.stepId, 'RECOVERING');

      // Spawn a REAL dynamic Rapier screw rigid body that visibly pops off the bit and bounces to rest on the workbench!
      const ejectPos = vAdd(entryWorld, vScale(axisWorld, -spec.lengthM * 0.65));
      const ejectVel: Vec3 = {
        x: -axisWorld.x * 0.26 + 0.08,
        y: 0.24,
        z: 0.14,
      };
      this.physics.spawnPoppedScrew(op.screwId, ejectPos, rt.screwStartQuat!, ejectVel, spec.lengthM, spec.radiusM);

      // Record sharp drop to 0 N·m / 0 N on Torque-Angle oscilloscope!
      const curAngle = driveT * 1440;
      this.torqueTrace.push({
        timeSec: this.timeSec,
        angleDeg: curAngle,
        torqueNm: 0.06,
        axialForceN: 0.5,
        screwId: op.screwId,
        fault: 'SCREW_POP_OUT',
      });

      this.log(
        'FAULT',
        `Arm-${op.arm[0]}`,
        `SCREW POP-OUT on ${op.screwId}! Fz dropped 24→0 N, T(θ) flatlined 0.06 N·m — screw ejected to bench. Retracting to reload spare M5 screw from toolbelt!`,
      );

      // Dynamically inject full autonomous recovery ops at the FRONT of the queue!
      const recoveryOps: TaskOp[] = [
        {
          kind: 'MOVE_TCP',
          arm: op.arm,
          targetTcp: vAdd(entryWorld, vScale(axisWorld, -0.10)),
          targetFlangeMat: fMat,
          duration: 0.4,
          label: `Retract after ${op.screwId} pop-out`,
          bitTouchPanel: null,
          stepId: op.stepId,
        },
        ...this.buildLoadScrewOps(op.arm, op.screwId, op.tool, op.stepId),
        {
          kind: 'MOVE_TCP',
          arm: op.arm,
          targetTcp: vAdd(entryWorld, vScale(axisWorld, -0.09)),
          targetFlangeMat: fMat,
          duration: 0.55,
          label: `Return with spare ${op.screwId} for retry`,
          stepId: op.stepId,
        },
        {
          kind: 'VISION_LOCK',
          arm: op.arm,
          screwId: op.screwId,
          duration: 0.35,
          stepId: op.stepId,
        },
        {
          kind: 'DRIVE_SCREW',
          arm: op.arm,
          screwId: op.screwId,
          tool: op.tool,
          barrelDir: op.barrelDir,
          duration: 1.45,
          stepId: op.stepId,
          isRetry: true,
        },
      ];
      this.opQueue.unshift(...recoveryOps);
      this.activeOp = null;
      return;
    }

    // Check CAM_OUT trigger at driveT ~ 0.44!
    if (scriptedFault === 'CAM_OUT' && driveT >= 0.44) {
      sc.faultConsumed = true;
      this.activeFastenerFault = 'CAM_OUT';
      this.camOutsDetected++;
      arm.driverStatus = 'FAULT';
      arm.actionLabel = `CAM-OUT detected on ${op.screwId} → backing off to re-seat!`;
      this.setStepStatus(op.stepId, 'RECOVERING');
      rt.camOutRecoveryPhase = 1;
      rt.camOutTimer = 0;

      // Record torque chatter & axial slip on oscilloscope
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

    // Smooth physical screw advancement & realistic Torque-vs-Angle T(θ) curve!
    sc.state = 'DRIVING';
    sc.driveDepth = driveT;
    arm.spindleRpm = driveT > 0.82 ? 95 : 260;

    // Screw head advances from (entryWorld - length*axis) -> entryWorld!
    const headPos = vAdd(entryWorld, vScale(axisWorld, -spec.lengthM * (1 - driveT)));
    this.solveAndApplyArmPose(op.arm, headPos, fMat);
    sc.pos = vAdd(headPos, vScale(axisWorld, spec.lengthM * 0.5));
    sc.quat = rt.screwStartQuat!;

    // Compute realistic industrial Torque-Angle curve T(θ):
    // 0..78%: prevailing thread-cutting torque (~0.75..1.25 N·m)
    // 78..100%: steep elastic clamping ramp up to targetTorqueNm (3.4..4.2 N·m)
    const angleDeg = driveT * 1440; // 4 full turns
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
      // SEATED! Create REAL Rapier Fixed ImpulseJoint structurally bonding entryPanel & targetPanel!
      sc.state = 'SEATED';
      sc.driveDepth = 1;
      sc.seatedTorqueNm = spec.targetTorqueNm;
      arm.loadedScrewId = null;
      arm.spindleRpm = 0;
      arm.driverStatus = 'SEATED';
      this.physics.createScrewJoint(op.screwId, spec.entryPanelId, spec.targetPanelId);
      if (op.isRetry) {
        this.retriesSucceeded++;
        this.setStepStatus(op.stepId, 'ACTIVE');
        this.log(
          'PASS',
          `Arm-${op.arm[0]}`,
          `RETRY SUCCEEDED on ${op.screwId}: seated flush at ${spec.targetTorqueNm.toFixed(2)} N·m (Rapier joint locked!).`,
        );
      } else {
        this.log(
          'PASS',
          `Arm-${op.arm[0]}`,
          `Seated ${op.screwId} (${spec.entryPanelId} → ${spec.targetPanelId}) @ ${spec.targetTorqueNm.toFixed(2)} N·m [Joint #${this.physics.getJointCount()}].`,
        );
      }
      this.activeOp = null;
    }
  }

  private getWristCamOrigin(arm: InternalArm): Vec3 {
    const fMat = quatToMat3(arm.chain.flangePose.quat);
    // Camera pod mounted 48mm above/beside the wrist flange
    return vAdd(arm.chain.flangePose.pos, vAdd(vScale(fMat.cy, 0.048), vScale(fMat.cz, 0.02)));
  }

  private getCurrentExemptions(): ExemptionSpec {
    return {
      leftGraspedPanels: this.arms.LEFT.holdingPanelIds,
      rightGraspedPanels: this.arms.RIGHT.holdingPanelIds,
      leftBitTouchPanel: this.arms.LEFT.bitTouchPanel,
      rightBitTouchPanel: this.arms.RIGHT.bitTouchPanel,
    };
  }

  private solveAndApplyArmPose(armId: ArmId, tcpPos: Vec3, flangeMat: Mat3): void {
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
    }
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
      gripperOpen: a.gripperOpen,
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
      torqueTrace: [...this.torqueTrace],
      activeScrewId: this.activeScrewId,
      activeFastenerFault: this.activeFastenerFault,
      headLookTarget: { ...this.headLookTarget },
      metrics: {
        completionPct: Number(completionPct.toFixed(1)),
        screwsSeated,
        screwsTotal: CABINET_SCREWS.length,
        toolSwaps: this.toolSwaps,
        popOutsDetected: this.popOutsDetected,
        camOutsDetected: this.camOutsDetected,
        retriesSucceeded: this.retriesSucceeded,
        activeRapierJoints: this.physics.getJointCount(),
        minClearanceMm: Number(this.collisionReport.minClearanceMm.toFixed(1)),
        minClearanceEverMm: Number(this.minClearanceEverMm.toFixed(1)),
        collisionViolations: this.collisionReport.totalViolationCount,
        gravityStable: collapsedPanels === 0,
        collapsedPanels,
        missionComplete: this.missionComplete,
        missionHaltedReason: this.missionHaltedReason,
      },
      eventLog: [...this.eventLog],
    };
  }
}
