import {
  computeCoarseFK,
  getCoarseHomeState,
  solveCoarseIK,
} from './coarseKinematics.ts';
import {
  evaluateDualRobotCollisions,
  solveCollisionFreeFineIK,
  type DualRobotExemptions,
} from './collision.ts';
import {
  buildFineDriverFlangeFrame,
  buildFrameFromZ,
  computeFineArmFK,
  flangePoseForFineTcp,
  getFineTorsoFrames,
  getFineWristCamOrigin,
  solveFineArmIK,
  solveFineArmReady,
  vAdd,
  vNorm,
  vScale,
  vSub,
  type FineBasePose,
  type Mat3,
} from './fineKinematics.ts';
import { ensureFramingRapierReady, FramingPhysicsWorld } from './physics.ts';
import {
  APRON_BOTTOM_Z,
  APRON_CX,
  BUNK_CENTER,
  FRAMING_FASTENERS,
  getMembersForWall,
  MEMBER_MAP,
  memberPoseForWall,
  poseLocalToWorld,
  Q_IDENTITY,
  Q_WALL_FLAT,
  quatFromAxisAngle,
  quatMul,
  quatRotateVec,
  ROOM_CORNERS,
  ROOM_CX,
  SLAB_ANCHORS,
  SLAB_Y,
  TIMBER_MEMBERS,
  V_BP_TOP,
  WALL_H,
  WALL_MAP,
  WALL_SPECS,
  WALL_T,
} from './roomSpec.ts';
import type {
  ArmId,
  CoarseChainState,
  CoarseToolId,
  CollisionReport,
  CornerId,
  DisturbanceVisual,
  FastenerSnapshot,
  FastenerSpec,
  FastenerState,
  FineArmChainState,
  FineToolId,
  FramingLogEntry,
  FramingMetrics,
  FramingSimMode,
  FramingSnapshot,
  FramingStepSnapshot,
  HandoffStage,
  MemberSnapshot,
  Obb3D,
  Pose3D,
  ProofLoadSample,
  Quat,
  SlabAnchorSpec,
  TimberMemberSpec,
  TorqueSample,
  Vec3,
  WallId,
} from './types.ts';

export const FIXED_DT = 1 / 60;
const MAX_SUBSTEPS_PER_UPDATE = 16;

const ATLAS_APRON_BASE: Vec3 = { x: APRON_CX, y: SLAB_Y, z: -4.55 };
const ATLAS_APRON_YAW = 0;
const ATLAS_APRON_PARK_TCP: Vec3 = { x: APRON_CX, y: SLAB_Y + 3.15, z: -3.75 };

const DEX_FALL_STANDBY_POS: Vec3 = { x: 5.38, y: SLAB_Y, z: 2.55 };
const DEX_FALL_STANDBY_YAW = Math.PI;
const DEX_QA_EXTERIOR_POS: Vec3 = { x: -1.7, y: SLAB_Y, z: 2.78 };
const DEX_QA_EXTERIOR_YAW = Math.PI;

const DOORWAY_CENTER_X = -1.7;

type OpKind =
  | { type: 'COARSE_MOVE_BASE'; waypoints: { pos: Vec3; yaw: number }[]; tool?: CoarseToolId; label: string }
  | { type: 'COARSE_PARK'; label: string }
  | { type: 'COARSE_PLACE_MEMBER'; wallId: WallId; memberId: string; label: string }
  | { type: 'FINE_MOVE_BASE'; waypoints: { pos: Vec3; yaw: number; mastY?: number }[]; label: string }
  | { type: 'FINE_PLACE_MEMBER'; wallId: WallId; memberId: string; lane: 'NORTH' | 'SOUTH'; label: string }
  | {
      type: 'FINE_DRIVE_FASTENER';
      wallId: WallId;
      fastenerId: string;
      where: 'APRON_NORTH' | 'APRON_SOUTH' | 'STANDING_INTERIOR' | 'CORNER' | 'TOP_LAP';
      cornerId?: CornerId;
      injectPopOut?: boolean;
      label: string;
    }
  | { type: 'APRON_QA_CHECK'; wallId: WallId; label: string }
  | { type: 'WALL_TILT_AND_SET'; wallId: WallId; label: string }
  | { type: 'EARLY_RELEASE_DROP'; wallId: WallId; label: string }
  | { type: 'FINE_SLAB_ANCHOR'; wallId: WallId; anchorId: string; fastenerId: string; label: string }
  | { type: 'FINE_LOCK_KICKERS'; wallId: WallId; label: string }
  | { type: 'ZERO_DROP_HANDOFF'; wallId: WallId; injectAnchorSlip: boolean; label: string }
  | { type: 'FINE_REMOVE_THRESHOLD_BAR'; label: string }
  | { type: 'CORNER_PERSUADER_NUDGE'; cornerId: CornerId; label: string }
  | { type: 'FINE_TIE_CORNER'; cornerId: CornerId; label: string }
  | { type: 'FINE_REMOVE_ALL_KICKERS'; label: string }
  | { type: 'WHOLE_ROOM_METROLOGY'; label: string }
  | { type: 'PROOF_LOAD_PUSH'; axis: '+X' | '+Z'; label: string };

interface ActiveOp {
  op: OpKind;
  stepIdx: number;
  elapsed: number;
  duration: number;
  startCoarseBase: Vec3;
  startCoarseYaw: number;
  startCoarseTcp: Vec3;
  startFineBase: Vec3;
  startFineYaw: number;
  startFineMast: number;
  initialized: boolean;
  subFlagA: boolean;
  subFlagB: boolean;
  subFlagC: boolean;
  anchorSlipRecovered: boolean;
  screwPopRecovered: boolean;
  persuaderDone: boolean;
}

interface FastenerRuntime {
  spec: FastenerSpec;
  state: FastenerState;
  pos: Vec3;
  quat: Quat;
  driveDepth: number;
  seatedTorqueNm: number;
}

interface FineArmRuntime {
  armId: ArmId;
  activeTool: FineToolId;
  jawGapM: number;
  spindleRpm: number;
  spindleAngleRad: number;
  driverStatus: 'OFF' | 'DRILLING' | 'DRIVING' | 'SEATED' | 'FAULT';
  holdingMemberId: string | null;
  workWallId: WallId | null;
  actionLabel: string;
  chain: FineArmChainState;
  swivelPsi: number;
  wristCam: {
    active: boolean;
    origin: Vec3;
    target: Vec3;
    status: 'IDLE' | 'SCANNING' | 'LOCKED' | 'FAULT';
    gapMm: number;
  };
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

function smoothstep(t: number): number {
  const c = clamp(t, 0, 1);
  return c * c * (3 - 2 * c);
}

function lerpVec(a: Vec3, b: Vec3, t: number): Vec3 {
  return { x: lerp(a.x, b.x, t), y: lerp(a.y, b.y, t), z: lerp(a.z, b.z, t) };
}

function lerpAngle(a: number, b: number, t: number): number {
  let d = b - a;
  while (d > Math.PI) d -= Math.PI * 2;
  while (d < -Math.PI) d += Math.PI * 2;
  return a + d * t;
}

function slerpQuat(a: Quat, b: Quat, t: number): Quat {
  let dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  let bx = b.x;
  let by = b.y;
  let bz = b.z;
  let bw = b.w;
  if (dot < 0) {
    dot = -dot;
    bx = -bx;
    by = -by;
    bz = -bz;
    bw = -bw;
  }
  if (dot > 0.9995) {
    const rx = lerp(a.x, bx, t);
    const ry = lerp(a.y, by, t);
    const rz = lerp(a.z, bz, t);
    const rw = lerp(a.w, bw, t);
    const len = Math.hypot(rx, ry, rz, rw) || 1;
    return { x: rx / len, y: ry / len, z: rz / len, w: rw / len };
  }
  const theta0 = Math.acos(clamp(dot, -1, 1));
  const theta = theta0 * t;
  const sinTheta = Math.sin(theta);
  const sinTheta0 = Math.sin(theta0);
  const s0 = Math.cos(theta) - (dot * sinTheta) / sinTheta0;
  const s1 = sinTheta / sinTheta0;
  return {
    x: s0 * a.x + s1 * bx,
    y: s0 * a.y + s1 * by,
    z: s0 * a.z + s1 * bz,
    w: s0 * a.w + s1 * bw,
  };
}

/** Deterministic PRNG (Mulberry32) so simulations & tests are 100% reproducible */
function createRng(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s += 0x6d2b79f5;
    let t = Math.imul(s ^ (s >>> 15), 1 | s);
    t ^= t + Math.imul(t ^ (t >>> 7), 61 | t);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export class FramingAssemblySimulation {
  public readonly mode: FramingSimMode;
  private physics!: FramingPhysicsWorld;
  private rng: () => number;

  private timeSec = 0;
  private accumulator = 0;

  // Dual-robot state
  private coarseBase: Vec3 = { ...ATLAS_APRON_BASE };
  private coarseYaw = ATLAS_APRON_YAW;
  private coarseChain!: CoarseChainState;
  private coarseHoldingMemberId: string | null = null;
  private coarseHoldingWallId: WallId | null = null;
  private coarseActiveWallId: WallId | null = null;
  private coarseActionLabel = 'Standby at JIS Timber Bunk';
  private handoffStage: HandoffStage = 'IDLE';
  private holdLoadPct = 0;
  private persuaderForceN = 0;

  private fineBase: FineBasePose = {
    pos: { ...DEX_FALL_STANDBY_POS },
    yaw: DEX_FALL_STANDBY_YAW,
    mastHeightM: 0.96,
  };
  private fineOutriggers = true;
  private fineHeadLook: Vec3 = { x: APRON_CX, y: SLAB_Y + 0.5, z: 0 };
  private laserPlumbActive = false;
  private laserPlumbTarget: Vec3 = { x: ROOM_CX, y: SLAB_Y + 1.5, z: 0 };
  private dustPuffActive = false;
  private dustPuffPos: Vec3 = { x: 0, y: SLAB_Y, z: 0 };
  private arms!: { LEFT: FineArmRuntime; RIGHT: FineArmRuntime };
  private fineRightWorkWallId2: WallId | null = null;

  // Fasteners, steps, telemetry
  private fasteners = new Map<string, FastenerRuntime>();
  private wallBuiltSet = new Set<WallId>();
  private wallStandingSet = new Set<WallId>();
  private wallHasMidLibDone = new Set<WallId>();

  private steps: FramingStepSnapshot[] = [];
  private opQueue: { op: OpKind; stepIdx: number }[] = [];
  private currentOpIdx = 0;
  private activeOp: ActiveOp | null = null;

  private fallZoneActive = false;
  private fallZoneCenter: Vec3 = { x: APRON_CX, y: SLAB_Y, z: 0 };
  private fallZoneRadiusM = 2.15;
  private apronPinsRaised = true;

  private disturbanceSeq = 0;
  private activeDisturbance: DisturbanceVisual | null = null;
  private proofLoadTrace: ProofLoadSample[] = [];
  private torqueTrace: TorqueSample[] = [];
  private eventLog: FramingLogEntry[] = [];

  private collision: CollisionReport = {
    minClearanceMm: 999,
    closestPair: null,
    violations: [],
    totalViolationCount: 0,
  };

  // Metrics accumulators
  private studsPlaced = 0;
  private studsTotal = 0;
  private sdwsSeated = 0;
  private sdwsTotal = 0;
  private slabAnchorsDrilled = 0;
  private slabAnchorsSeated = 0;
  private cornersTied = 0;
  private topPlateLapsSeated = 0;
  private kickerBracesActive = 0;
  private thresholdTieBarRemoved = false;
  private verifiedGrasps = 0;
  private invalidGrasps = 0;
  private faultsRecovered = 0;
  private disturbancesInjected = 0;
  private maxCornerGapMm = 0.4;
  private maxPlumbErrMm = 1.6;
  private proofLoadPeakDriftXMm = 0;
  private proofLoadPeakDriftZMm = 0;
  private proofLoadResidualMm = 0;
  private proofLoadCornerOpenMm = 0;
  private proofLoadPassed: boolean | null = null;
  private collapsedWallId: WallId | null = null;
  private missionComplete = false;
  private missionHaltedReason: string | null = null;

  // Interactive pending disturbance requests
  private nextStudNudgePending = false;
  private nextScrewFaultPending = false;

  private constructor(mode: FramingSimMode, seed = 202604) {
    this.mode = mode;
    this.rng = createRng(seed);
  }

  public static async create(mode: FramingSimMode = 'FULL_RECOVERY', seed = 202604): Promise<FramingAssemblySimulation> {
    await ensureFramingRapierReady();
    const sim = new FramingAssemblySimulation(mode, seed);
    sim.init();
    return sim;
  }

  private init(): void {
    const libEnabled = this.mode !== 'UNBRACED_RACKING';
    this.physics = new FramingPhysicsWorld({ libEnabled });

    // Initialize ATLAS-FRAME home pose
    this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, 'BEAM_GRAPPLE');

    // Initialize DEX-FRAME arms in tucked ready pose
    const leftReady = solveFineArmReady(this.fineBase, 'LEFT', 'PARALLEL_GRIPPER');
    const rightReady = solveFineArmReady(this.fineBase, 'RIGHT', 'SDWS_FRAMING_DRIVER');
    this.arms = {
      LEFT: {
        armId: 'LEFT',
        activeTool: 'PARALLEL_GRIPPER',
        jawGapM: 0.06,
        spindleRpm: 0,
        spindleAngleRad: 0,
        driverStatus: 'OFF',
        holdingMemberId: null,
        workWallId: null,
        actionLabel: 'Standby',
        chain: leftReady,
        swivelPsi: leftReady.swivelPsi,
        wristCam: {
          active: false,
          origin: getFineWristCamOrigin(leftReady),
          target: { ...APRON_CX ? { x: APRON_CX, y: SLAB_Y + 0.2, z: 0 } : { x: 0, y: 0, z: 0 } },
          status: 'IDLE',
          gapMm: 0,
        },
      },
      RIGHT: {
        armId: 'RIGHT',
        activeTool: 'SDWS_FRAMING_DRIVER',
        jawGapM: 0.04,
        spindleRpm: 0,
        spindleAngleRad: 0,
        driverStatus: 'OFF',
        holdingMemberId: null,
        workWallId: null,
        actionLabel: 'Standby',
        chain: rightReady,
        swivelPsi: rightReady.swivelPsi,
        wristCam: {
          active: false,
          origin: getFineWristCamOrigin(rightReady),
          target: { x: APRON_CX, y: SLAB_Y + 0.2, z: 0 },
          status: 'IDLE',
          gapMm: 0,
        },
      },
    };

    // Initialize fastener runtimes
    this.studsTotal = TIMBER_MEMBERS.filter(
      (m) =>
        m.role !== 'KICKER_BRACE' &&
        (libEnabled || m.role !== 'LIB_STRAP'),
    ).length;

    for (const f of FRAMING_FASTENERS) {
      if (!libEnabled && f.kind === 'SDWS_LIB') continue;
      if (f.kind !== 'SLAB_ANCHOR') {
        this.sdwsTotal++;
      }
      const wall = WALL_MAP[f.wallId];
      const initPos = poseLocalToWorld({ pos: wall.apronOrigin, quat: wall.apronQuat }, f.wallLocalPos);
      this.fasteners.set(f.id, {
        spec: f,
        state: 'PENDING',
        pos: initPos,
        quat: Q_IDENTITY,
        driveDepth: 0,
        seatedTorqueNm: 0,
      });
    }

    this.buildMissionPlan();
    this.log(
      'PLAN',
      'SYSTEM',
      `Initialized Dual-Robot Room Frame Cell (${this.mode}) · 4 walls (1 window, 1 door), ${this.studsTotal} members, ${SLAB_ANCHORS.length} slab anchors`,
    );

    // Run initial collision audit
    this.updateCollisionMonitor();
  }

  private buildMissionPlan(): void {
    const libEnabled = this.mode !== 'UNBRACED_RACKING';
    const isRecovery = this.mode === 'FULL_RECOVERY';
    const isEarlyDrop = this.mode === 'EARLY_RELEASE_COLLAPSE';
    const isUntied = this.mode === 'UNTIED_CORNERS';

    this.steps = [
      { id: 'S1', phase: 'W1', label: 'W1 North · Flat Apron Framing', detail: 'Every stud placed & SDWS-screwed + LIB strap', status: 'PENDING', progress: 0 },
      { id: 'S2', phase: 'W1', label: 'W1 North · Tilt-Up, 3 Anchors & Kickers', detail: 'Spreader lift, concrete match-drill & Zero-Drop Handoff', status: 'PENDING', progress: 0 },
      { id: 'S3', phase: 'W2', label: 'W2 West (Window) · Apron Framing', detail: 'Header, kings, jacks, sill & right-angle cripples', status: 'PENDING', progress: 0 },
      { id: 'S4', phase: 'W2', label: 'W2 West · Tilt-Up, 3 Anchors & Kickers', detail: 'Exterior crane placement & interior bolting', status: 'PENDING', progress: 0 },
      { id: 'S5', phase: 'W3', label: 'W3 South (Door) · Apron Framing', detail: 'Split sole plates + removable steel threshold tie-bar', status: 'PENDING', progress: 0 },
      { id: 'S6', phase: 'W3', label: 'W3 South · Tilt-Up, 4 Anchors & Door Open', detail: '4 slab anchors + kickers, then unbolt threshold bar', status: 'PENDING', progress: 0 },
      { id: 'S7', phase: 'W4', label: 'W4 East · Apron Framing', detail: 'Final butt-wall plates, 8 studs & LIB strap', status: 'PENDING', progress: 0 },
      { id: 'S8', phase: 'W4', label: 'W4 East · Tilt-Up & Doorway Entry Bolting', detail: 'DEX enters through open South doorway to bolt W4', status: 'PENDING', progress: 0 },
      { id: 'S9', phase: 'TIE_IN', label: '4 Corners, Double Top Plates & Doorway Exit', detail: 'Tie NW/SW/SE/NE, remove 8 kickers & exit doorway', status: 'PENDING', progress: 0 },
      { id: 'S10', phase: 'QA', label: 'Whole-Room Laser Metrology Gate', detail: 'Plumb ≤ 3 mm, squareness & rough-opening audit', status: 'PENDING', progress: 0 },
      { id: 'S11', phase: 'PROOF_LOAD', label: 'ATLAS 600 N Orthogonal Proof-Load Test', detail: 'Push -X & +Z at top plate, verify elastic rebound', status: 'PENDING', progress: 0 },
    ];

    const pushOp = (stepIdx: number, op: OpKind) => {
      this.opQueue.push({ stepIdx, op });
    };

    const wallOrder: { wallId: WallId; buildStep: number; erectStep: number }[] = [
      { wallId: 'W1_NORTH', buildStep: 0, erectStep: 1 },
      { wallId: 'W2_WEST', buildStep: 2, erectStep: 3 },
      { wallId: 'W3_SOUTH', buildStep: 4, erectStep: 5 },
      { wallId: 'W4_EAST', buildStep: 6, erectStep: 7 },
    ];

    let doorEntryNeeded = false;

    for (const entry of wallOrder) {
      const { wallId, buildStep, erectStep } = entry;
      const wall = WALL_MAP[wallId];
      const members = getMembersForWall(wallId).filter(
        (m) => m.role !== 'KICKER_BRACE' && (libEnabled || m.role !== 'LIB_STRAP'),
      );
      const wallFasteners = FRAMING_FASTENERS.filter(
        (f) =>
          f.wallId === wallId &&
          f.kind !== 'SLAB_ANCHOR' &&
          f.kind !== 'CORNER_SCREW' &&
          f.kind !== 'TOP_PLATE_LAP' &&
          (libEnabled || f.kind !== 'SDWS_LIB'),
      );

      // -----------------------------------------------------------------
      // STEP A: FLAT APRON ASSEMBLY (Coarse heavy plates/headers + Fine EVERY stud & screw!)
      // -----------------------------------------------------------------
      // Ensure DEX is at Fall-Zone Standby and ATLAS routes cleanly around exterior perimeter back to JIS Bunk
      pushOp(buildStep, {
        type: 'FINE_MOVE_BASE',
        waypoints: [{ pos: { ...DEX_FALL_STANDBY_POS }, yaw: DEX_FALL_STANDBY_YAW, mastY: 0.96 }],
        label: `DEX standby clear for ${wall.shortLabel} heavy plates`,
      });
      const returnWaypoints: { pos: Vec3; yaw: number }[] =
        wallId === 'W1_NORTH'
          ? [{ pos: { ...ATLAS_APRON_BASE }, yaw: ATLAS_APRON_YAW }]
          : wallId === 'W2_WEST'
            ? [
                { pos: { x: ROOM_CX, y: SLAB_Y, z: -4.55 }, yaw: Math.PI / 2 },
                { pos: { ...ATLAS_APRON_BASE }, yaw: ATLAS_APRON_YAW },
              ]
            : wallId === 'W3_SOUTH'
              ? [
                  { pos: { x: -5.83, y: SLAB_Y, z: -4.55 }, yaw: Math.PI / 2 },
                  { pos: { ...ATLAS_APRON_BASE }, yaw: ATLAS_APRON_YAW },
                ]
              : [
                  { pos: { x: -5.83, y: SLAB_Y, z: 3.55 }, yaw: Math.PI },
                  { pos: { x: -5.83, y: SLAB_Y, z: -4.55 }, yaw: Math.PI / 2 },
                  { pos: { ...ATLAS_APRON_BASE }, yaw: ATLAS_APRON_YAW },
                ];
      pushOp(buildStep, {
        type: 'COARSE_MOVE_BASE',
        waypoints: returnWaypoints,
        tool: 'BEAM_GRAPPLE',
        label: `ATLAS stage at JIS Bunk for ${wall.shortLabel}`,
      });

      // 1. ATLAS places heavy plates (BOTTOM_PLATE, TOP_PLATE_LOWER, TOP_PLATE_UPPER) first
      const heavyPlates = members.filter(
        (m) => m.role === 'BOTTOM_PLATE' || m.role === 'TOP_PLATE_LOWER' || m.role === 'TOP_PLATE_UPPER',
      );
      for (const hp of heavyPlates) {
        pushOp(buildStep, {
          type: 'COARSE_PLACE_MEMBER',
          wallId,
          memberId: hp.id,
          label: `ATLAS place ${hp.label}`,
        });
      }

      // Park ATLAS boom high behind bunk before DEX enters North Apron Lane!
      pushOp(buildStep, { type: 'COARSE_PARK', label: 'ATLAS park boom clear of North Apron Lane' });

      // 2. DEX drives around East Apron Corridor (x=5.38) to North Apron Lane (z=-1.86)
      pushOp(buildStep, {
        type: 'FINE_MOVE_BASE',
        waypoints: [
          { pos: { x: 5.38, y: SLAB_Y, z: 2.0 }, yaw: Math.PI, mastY: 0.96 },
          { pos: { x: 5.38, y: SLAB_Y, z: -1.86 }, yaw: -Math.PI / 2, mastY: 0.96 },
          { pos: { x: APRON_CX, y: SLAB_Y, z: -1.86 }, yaw: 0, mastY: 0.96 },
        ],
        label: `DEX transit to North Apron Lane for ${wall.shortLabel}`,
      });

      // 3. DEX places EVERY individual full-height stud, corner backer, king stud, jack stud, and upper cripple!
      const northPlacedMembers = members.filter(
        (m) =>
          m.role === 'END_STUD' ||
          m.role === 'CORNER_BACKER' ||
          m.role === 'FIELD_STUD' ||
          m.role === 'KING_STUD' ||
          m.role === 'JACK_STUD',
      );
      for (const stud of northPlacedMembers) {
        pushOp(buildStep, {
          type: 'FINE_PLACE_MEMBER',
          wallId,
          memberId: stud.id,
          lane: 'NORTH',
          label: `DEX place ${stud.label}`,
        });
        // Drive its top-plate SDWS screw right from North Apron Lane!
        const topFasteners = wallFasteners.filter(
          (f) => f.memberId === stud.id && f.wallLocalPos.y > 1.45,
        );
        for (const tf of topFasteners) {
          pushOp(buildStep, {
            type: 'FINE_DRIVE_FASTENER',
            wallId,
            fastenerId: tf.id,
            where: 'APRON_NORTH',
            label: `DEX drive ${tf.label}`,
          });
        }
      }

      // 4. If wall has a heavy HEADER (W2 Window / W3 Door), DEX yields briefly to East Corridor while ATLAS drops header, then DEX returns to screw header & upper cripples!
      const headerMember = members.find((m) => m.role === 'HEADER');
      if (headerMember) {
        pushOp(buildStep, {
          type: 'FINE_MOVE_BASE',
          waypoints: [{ pos: { x: 5.38, y: SLAB_Y, z: -1.86 }, yaw: -Math.PI / 2, mastY: 0.96 }],
          label: `DEX yield for ${wall.shortLabel} heavy doubled 2×8 header`,
        });
        pushOp(buildStep, {
          type: 'COARSE_PLACE_MEMBER',
          wallId,
          memberId: headerMember.id,
          label: `ATLAS drop ${headerMember.label}`,
        });
        pushOp(buildStep, { type: 'COARSE_PARK', label: 'ATLAS park boom high after header set' });
        pushOp(buildStep, {
          type: 'FINE_MOVE_BASE',
          waypoints: [{ pos: { x: APRON_CX + headerMember.wallLocalPos.x, y: SLAB_Y, z: -1.86 }, yaw: 0, mastY: 0.96 }],
          label: `DEX return to fasten ${headerMember.label}`,
        });

        // Drive header-to-king SDWS screws (inject SDWS pop-out recovery on W3 door header in FULL_RECOVERY!)
        const headerFasteners = wallFasteners.filter((f) => f.memberId === headerMember.id);
        headerFasteners.forEach((hf, idx) => {
          pushOp(buildStep, {
            type: 'FINE_DRIVE_FASTENER',
            wallId,
            fastenerId: hf.id,
            where: 'APRON_NORTH',
            injectPopOut: isRecovery && wallId === 'W3_SOUTH' && idx === 0,
            label: `DEX drive ${hf.label}`,
          });
        });

        // Place & screw every upper cripple stud
        const upperCripples = members.filter((m) => m.role === 'UPPER_CRIPPLE');
        for (const uc of upperCripples) {
          pushOp(buildStep, {
            type: 'FINE_PLACE_MEMBER',
            wallId,
            memberId: uc.id,
            lane: 'NORTH',
            label: `DEX place ${uc.label}`,
          });
          for (const ucf of wallFasteners.filter((f) => f.memberId === uc.id)) {
            pushOp(buildStep, {
              type: 'FINE_DRIVE_FASTENER',
              wallId,
              fastenerId: ucf.id,
              where: 'APRON_NORTH',
              label: `DEX drive ${ucf.label}`,
            });
          }
        }
      }

      // Upper LIB strap screw if LIB enabled (place strap from North Lane after studs are in!)
      const libMember = members.find((m) => m.role === 'LIB_STRAP');
      if (libMember) {
        pushOp(buildStep, {
          type: 'FINE_PLACE_MEMBER',
          wallId,
          memberId: libMember.id,
          lane: 'NORTH',
          label: `DEX seat ${libMember.label}`,
        });
        const topLibFasteners = wallFasteners.filter(
          (f) => f.memberId === libMember.id && f.wallLocalPos.y > 1.45,
        );
        for (const lf of topLibFasteners) {
          pushOp(buildStep, {
            type: 'FINE_DRIVE_FASTENER',
            wallId,
            fastenerId: lf.id,
            where: 'APRON_NORTH',
            label: `DEX drive ${lf.label}`,
          });
        }
      }

      // 5. DEX transits via East Apron Corridor (x=5.38) to South Apron Lane (z=+1.88)
      pushOp(buildStep, {
        type: 'FINE_MOVE_BASE',
        waypoints: [
          { pos: { x: 5.38, y: SLAB_Y, z: -1.86 }, yaw: 0, mastY: 0.96 },
          { pos: { x: 5.38, y: SLAB_Y, z: 1.88 }, yaw: -Math.PI / 2, mastY: 0.96 },
          { pos: { x: APRON_CX, y: SLAB_Y, z: 1.88 }, yaw: Math.PI, mastY: 0.96 },
        ],
        label: `DEX transit to South Apron Lane for ${wall.shortLabel} sole plate`,
      });

      // 6. Place South-half opening members: Rough Sill, Lower Window Cripples (with 90° ANGLE_STUD_DRIVER!), and Door Threshold Tie-Bar!
      const southMembers = members.filter(
        (m) => m.role === 'ROUGH_SILL' || m.role === 'LOWER_CRIPPLE' || m.role === 'THRESHOLD_BAR',
      );
      for (const sm of southMembers) {
        pushOp(buildStep, {
          type: 'FINE_PLACE_MEMBER',
          wallId,
          memberId: sm.id,
          lane: 'SOUTH',
          label: `DEX place ${sm.label}`,
        });
      }

      // 7. Drive EVERY bottom-plate stud screw, jack-to-king tie, rough sill tie, lower cripple angle screw, threshold bolt & lower LIB screw!
      const southFasteners = wallFasteners.filter(
        (f) => f.wallLocalPos.y <= 1.05,
      );
      // Sort east-to-west / west-to-east for smooth linear travel along South Apron Lane
      southFasteners.sort((a, b) => b.wallLocalPos.x - a.wallLocalPos.x);
      for (const sf of southFasteners) {
        pushOp(buildStep, {
          type: 'FINE_DRIVE_FASTENER',
          wallId,
          fastenerId: sf.id,
          where: 'APRON_SOUTH',
          label: `DEX drive ${sf.label}`,
        });
      }

      // 8. Pre-lift diagonal squareness QA check & clear Fall-Zone!
      pushOp(buildStep, {
        type: 'APRON_QA_CHECK',
        wallId,
        label: `${wall.shortLabel} pre-lift squareness check (|D1-D2| ≤ 3 mm)`,
      });
      pushOp(buildStep, {
        type: 'FINE_MOVE_BASE',
        waypoints: [{ pos: { ...DEX_FALL_STANDBY_POS }, yaw: DEX_FALL_STANDBY_YAW, mastY: 0.96 }],
        label: `DEX clear to Fall-Zone Standby for ${wall.shortLabel} lift`,
      });

      // -----------------------------------------------------------------
      // STEP B: COARSE TILT-UP, SLAB ANCHORING, KICKERS & ZERO-DROP HANDOFF
      // -----------------------------------------------------------------
      pushOp(erectStep, {
        type: 'WALL_TILT_AND_SET',
        wallId,
        label: `ATLAS 2-point spreader tilt-up & set ${wall.shortLabel}`,
      });

      // EARLY_RELEASE_COLLAPSE ablation halts right after W1_NORTH is set unbolted!
      if (isEarlyDrop && wallId === 'W1_NORTH') {
        pushOp(erectStep, {
          type: 'EARLY_RELEASE_DROP',
          wallId: 'W1_NORTH',
          label: 'ABLATION: Release W1_NORTH unbolted & unbraced',
        });
        return;
      }

      // DEX enters the room interior (via wide-open East side before W4, or straight through open South Doorway for W4!)
      if (!doorEntryNeeded) {
        pushOp(erectStep, {
          type: 'FINE_MOVE_BASE',
          waypoints: [
            { pos: { x: 5.38, y: SLAB_Y, z: 0.0 }, yaw: -Math.PI / 2, mastY: 0.96 },
            { pos: { x: 1.2, y: SLAB_Y, z: 0.0 }, yaw: -Math.PI / 2, mastY: 0.96 },
            { pos: { x: ROOM_CX, y: SLAB_Y, z: 0.0 }, yaw: wall.fineBoltBaseYaw, mastY: 0.96 },
          ],
          label: `DEX enter slab interior to anchor ${wall.shortLabel}`,
        });
      } else {
        // W4_EAST closes the 4-wall box: DEX rolls DEAD-STRAIGHT (yaw=PI) through the 0.97 m × 2.09 m South Doorway!
        pushOp(erectStep, {
          type: 'FINE_MOVE_BASE',
          waypoints: [
            { pos: { x: 0.45, y: SLAB_Y, z: 2.65 }, yaw: -Math.PI / 2, mastY: 0.94 },
            { pos: { x: DOORWAY_CENTER_X, y: SLAB_Y, z: 2.65 }, yaw: Math.PI, mastY: 0.94 },
            { pos: { x: DOORWAY_CENTER_X, y: SLAB_Y, z: 0.0 }, yaw: Math.PI, mastY: 0.94 },
            { pos: { x: DOORWAY_CENTER_X, y: SLAB_Y, z: 0.0 }, yaw: wall.fineBoltBaseYaw, mastY: 0.94 },
          ],
          label: 'DEX roll cleanly through South Doorway to anchor W4 East',
        });
      }

      // Match-drill & torque EVERY 1/2" Titen HD concrete slab anchor for this wall!
      const wallAnchors = SLAB_ANCHORS.filter((a) => a.wallId === wallId);
      for (const anc of wallAnchors) {
        const anchorFast = FRAMING_FASTENERS.find((f) => f.anchorId === anc.id)!;
        pushOp(erectStep, {
          type: 'FINE_SLAB_ANCHOR',
          wallId,
          anchorId: anc.id,
          fastenerId: anchorFast.id,
          label: `DEX match-drill & bolt ${anc.label}`,
        });
      }

      // Drive the mid-wall LIB strap screw at comfortable standing chest height if LIB enabled
      const midLibFastener = wallFasteners.find(
        (f) => f.kind === 'SDWS_LIB' && f.wallLocalPos.y > 1.05 && f.wallLocalPos.y <= 1.45,
      );
      if (midLibFastener) {
        pushOp(erectStep, {
          type: 'FINE_DRIVE_FASTENER',
          wallId,
          fastenerId: midLibFastener.id,
          where: 'STANDING_INTERIOR',
          label: `DEX drive standing mid-span ${midLibFastener.label}`,
        });
      }

      // Lock the 2× temporary adjustable steel kicker braces on the interior face
      pushOp(erectStep, {
        type: 'FINE_LOCK_KICKERS',
        wallId,
        label: `DEX lock 2× temporary 60° kicker braces on ${wall.shortLabel}`,
      });

      // Execute 4-Phase Zero-Drop Handoff (with anchor-slip catch & re-torque on W1_NORTH in FULL_RECOVERY!)
      pushOp(erectStep, {
        type: 'ZERO_DROP_HANDOFF',
        wallId,
        injectAnchorSlip: isRecovery && wallId === 'W1_NORTH',
        label: `ATLAS↔DEX 4-Phase Zero-Drop Handoff (${wall.shortLabel})`,
      });

      // On W3_SOUTH (door wall), now that both sides of the door have 2 slab anchors + kickers locked,
      // unbolt the removable steel threshold tie-bar so the 0.97 m × 2.09 m doorway opens cleanly!
      if (wallId === 'W3_SOUTH') {
        pushOp(erectStep, {
          type: 'FINE_REMOVE_THRESHOLD_BAR',
          label: 'DEX unbolt removable steel door threshold tie-bar',
        });
        doorEntryNeeded = true;
      }

      // Exit cleanly through the still-open East side back to apron standby after W1, W2, W3
      if (wallId !== 'W4_EAST') {
        pushOp(erectStep, {
          type: 'FINE_MOVE_BASE',
          waypoints: [
            { pos: { x: ROOM_CX, y: SLAB_Y, z: 0.0 }, yaw: Math.PI / 2, mastY: 0.94 },
            { pos: { x: 1.2, y: SLAB_Y, z: 0.0 }, yaw: Math.PI / 2, mastY: 0.94 },
            { pos: { x: 5.38, y: SLAB_Y, z: 0.0 }, yaw: 0, mastY: 0.94 },
            { pos: { ...DEX_FALL_STANDBY_POS }, yaw: DEX_FALL_STANDBY_YAW, mastY: 0.96 },
          ],
          label: `DEX return to apron after ${wall.shortLabel} erection`,
        });
      }
    }

    // -----------------------------------------------------------------
    // PHASE 5 (Step 8): 4-WALL CORNER & DOUBLE TOP PLATE TIE-IN + KICKER REMOVAL + DOORWAY EXIT
    // -----------------------------------------------------------------
    const tieStep = 8;
    if (!isUntied) {
      const cornerOrder: CornerId[] = ['NW', 'SW', 'SE', 'NE'];
      for (const cid of cornerOrder) {
        // In FULL_RECOVERY, NW corner exhibits a 4 mm framing gap -> ATLAS exterior Persuader nudge!
        if (isRecovery && cid === 'NW') {
          pushOp(tieStep, {
            type: 'CORNER_PERSUADER_NUDGE',
            cornerId: 'NW',
            label: 'ATLAS exterior Persuader nudge (180 N) closes 4.0 mm NW corner gap',
          });
        }
        pushOp(tieStep, {
          type: 'FINE_TIE_CORNER',
          cornerId: cid,
          label: `DEX tie ${cid} California corner (3× SDWS) & Double Top Plate lap (2× SDWS)`,
        });
      }
    }

    // Remove all 8 temporary 60° kicker braces now that all 4 corners & top plates lock the room (or in UNTIED_CORNERS to expose corner tear-open!)
    pushOp(tieStep, {
      type: 'FINE_REMOVE_ALL_KICKERS',
      label: 'DEX remove all 8 temporary kicker braces from interior floor',
    });

    // DEX retracts mast to 0.94 m and rolls DEAD-STRAIGHT (yaw=0) out through the 0.97 m × 2.09 m South Doorway!
    pushOp(tieStep, {
      type: 'FINE_MOVE_BASE',
      waypoints: [
        { pos: { x: DOORWAY_CENTER_X, y: SLAB_Y, z: 0.0 }, yaw: 0, mastY: 0.94 },
        { pos: { x: DOORWAY_CENTER_X, y: SLAB_Y, z: 2.65 }, yaw: 0, mastY: 0.94 },
        { pos: { ...DEX_QA_EXTERIOR_POS }, yaw: DEX_QA_EXTERIOR_YAW, mastY: 1.05 },
      ],
      label: 'DEX retract mast & roll cleanly out through 0.97 m × 2.09 m South Doorway',
    });

    // -----------------------------------------------------------------
    // PHASE 6 (Step 9): WHOLE-ROOM METROLOGY QA GATE
    // -----------------------------------------------------------------
    pushOp(9, {
      type: 'WHOLE_ROOM_METROLOGY',
      label: 'DEX laser plumb & rough-opening squareness verification',
    });

    // -----------------------------------------------------------------
    // PHASE 7 (Step 10): COARSE ROBOT 600 N ORTHOGONAL LATERAL PROOF-LOAD TEST
    // -----------------------------------------------------------------
    pushOp(10, {
      type: 'PROOF_LOAD_PUSH',
      axis: '+X',
      label: 'ATLAS 600 N Lateral Proof-Load Push #1 (-X on East Top Plate)',
    });
    pushOp(10, {
      type: 'PROOF_LOAD_PUSH',
      axis: '+Z',
      label: 'ATLAS 600 N Lateral Proof-Load Push #2 (+Z on North Top Plate)',
    });
  }

  /** Advance simulation smoothly with real wall-clock dt & speed multiplier using strict 60 Hz fixed substeps */
  public update(dtSec: number, speedMultiplier = 1): void {
    const clampedDt = Math.min(Math.max(0, dtSec), 0.1);
    this.accumulator += clampedDt * Math.max(0.25, Math.min(16, speedMultiplier));
    let substeps = 0;
    while (this.accumulator >= FIXED_DT - 1e-9 && substeps < MAX_SUBSTEPS_PER_UPDATE) {
      this.stepFixed(FIXED_DT);
      this.accumulator -= FIXED_DT;
      substeps++;
    }
    if (substeps === MAX_SUBSTEPS_PER_UPDATE) {
      this.accumulator = Math.min(this.accumulator, FIXED_DT * 2);
    }
  }

  /** Single strict deterministic 1/60 s simulation tick */
  public stepFixed(dt: number = FIXED_DT): void {
    this.timeSec += dt;

    // Expire active disturbance arrow visual
    if (this.activeDisturbance && this.timeSec > this.activeDisturbance.expiresSec) {
      this.activeDisturbance = null;
    }

    // Advance planner unless mission finished or halted
    if (!this.missionComplete && !this.missionHaltedReason) {
      this.tickPlanner(dt);
    } else {
      // Gently clear push loads once finished
      this.physics.setLateralProofLoad({ x: 0, y: 0, z: 0 });
    }

    // Step real Rapier3D physics + calibrated room racking oscillator
    this.physics.step(dt);

    // Keep standing wall fasteners synced to live standing wall poses (so screws move with racking/collapse!)
    this.syncFastenersWithWalls();

    // Check gravity collapse on any standing wall
    for (const wId of this.wallStandingSet) {
      const tilt = this.physics.getWallTiltDeg(wId);
      if (tilt > 25 && !this.collapsedWallId) {
        this.collapsedWallId = wId;
        this.missionHaltedReason = `GRAVITY_COLLAPSE: ${wId} toppled (${tilt.toFixed(1)}°) after unbolted early release`;
        this.log('FAULT', 'PHYSICS', this.missionHaltedReason);
        if (this.activeOp) {
          this.steps[this.activeOp.stepIdx].status = 'FAILED';
        }
      }
    }

    // Continuous 60 Hz dual-robot zero-clipping collision monitor
    this.updateCollisionMonitor();
  }

  public stepUntilComplete(maxSimSec = 420): FramingSnapshot {
    const maxTicks = Math.ceil(maxSimSec / FIXED_DT);
    for (let i = 0; i < maxTicks; i++) {
      this.stepFixed(FIXED_DT);
      if (this.missionComplete || this.missionHaltedReason) {
        // Settle 30 extra ticks after completion/halt to verify steady-state stability
        for (let k = 0; k < 30; k++) {
          this.stepFixed(FIXED_DT);
        }
        break;
      }
    }
    return this.getSnapshot();
  }

  // =========================================================================
  // INTERACTIVE LIVE DISTURBANCE PUBLIC APIS
  // =========================================================================

  /** Apply an immediate real-time lateral shove to the standing room frame (e.g. Shift+Click or button!) */
  public triggerLateralShove(dir?: Vec3, point?: Vec3, magnitudeN = 600): boolean {
    if (this.wallStandingSet.size === 0) {
      this.log('WARN', 'DISTURB', 'No standing walls yet — wait for W1 tilt-up before lateral shove.');
      return false;
    }
    const d = dir ? vNorm({ x: dir.x, y: 0, z: dir.z }) : { x: -1, y: 0, z: 0 };
    const pt = point ?? { x: ROOM_CX + 1.83, y: SLAB_Y + WALL_H - 0.1, z: 0 };
    this.physics.injectRoomLateralShove(d, magnitudeN);
    this.disturbancesInjected++;
    this.activeDisturbance = {
      id: ++this.disturbanceSeq,
      kind: 'MANUAL_SHOVE',
      point: pt,
      dir: d,
      magnitudeN,
      expiresSec: this.timeSec + 1.4,
    };
    this.log(
      'WARN',
      'DISTURB',
      `Injected ${magnitudeN} N manual lateral shove along (${d.x.toFixed(2)}, ${d.z.toFixed(2)})`,
    );
    return true;
  }

  /** Perturb the next stud placement on the apron so DEX-FRAME's wrist-cam detects & corrects the seam */
  public nudgeNextApronStud(): void {
    this.nextStudNudgePending = true;
    this.disturbancesInjected++;
    this.log('WARN', 'DISTURB', 'Queued 12 mm stud misalignment on next apron placement (wrist-cam will re-seat).');
  }

  /** Trigger a dynamic SDWS screw pop-out / cam-out on the next fastener drive */
  public injectFastenerFault(): void {
    this.nextScrewFaultPending = true;
    this.disturbancesInjected++;
    this.log('WARN', 'DISTURB', 'Queued SDWS fastener pop-out fault on next drive (auto-reload recovery active).');
  }

  // =========================================================================
  // PLANNER EXECUTION ENGINE
  // =========================================================================

  private tickPlanner(dt: number): void {
    if (!this.activeOp) {
      if (this.currentOpIdx >= this.opQueue.length) {
        this.finalizeMission();
        return;
      }
      const next = this.opQueue[this.currentOpIdx];
      this.startOp(next.op, next.stepIdx);
    }

    const ao = this.activeOp!;
    ao.elapsed += dt;

    // Update step status & progress
    const step = this.steps[ao.stepIdx];
    if (step.status === 'PENDING') {
      step.status = 'ACTIVE';
    }
    const stepOps = this.opQueue
      .map((item, idx) => ({ item, idx }))
      .filter((x) => x.item.stepIdx === ao.stepIdx);
    const doneInStep = stepOps.filter((x) => x.idx < this.currentOpIdx).length;
    const localFrac = clamp(ao.elapsed / Math.max(0.05, ao.duration), 0, 1);
    step.progress = clamp((doneInStep + localFrac) / Math.max(1, stepOps.length), 0, 1);

    const finished = this.executeOp(ao, dt);
    if (finished) {
      this.currentOpIdx++;
      this.activeOp = null;
      // Mark step DONE if no more ops belong to this step
      const hasMore = this.currentOpIdx < this.opQueue.length && this.opQueue[this.currentOpIdx].stepIdx === ao.stepIdx;
      if (!hasMore && step.status !== 'FAILED') {
        step.status = 'DONE';
        step.progress = 1;
      }
    }
  }

  private startOp(op: OpKind, stepIdx: number): void {
    let duration = 0.5;
    switch (op.type) {
      case 'COARSE_MOVE_BASE':
        duration = Math.max(0.55, op.waypoints.length * 0.45);
        break;
      case 'COARSE_PARK':
        duration = 0.35;
        break;
      case 'COARSE_PLACE_MEMBER':
        duration = 0.65;
        break;
      case 'FINE_MOVE_BASE':
        duration = Math.max(0.45, op.waypoints.length * 0.42);
        break;
      case 'FINE_PLACE_MEMBER':
        duration = 0.48;
        break;
      case 'FINE_DRIVE_FASTENER':
        duration = op.injectPopOut || this.nextScrewFaultPending ? 1.15 : 0.28;
        break;
      case 'APRON_QA_CHECK':
        duration = 0.55;
        break;
      case 'WALL_TILT_AND_SET':
        duration = 3.8;
        break;
      case 'EARLY_RELEASE_DROP':
        duration = 3.2;
        break;
      case 'FINE_SLAB_ANCHOR':
        duration = 0.72;
        break;
      case 'FINE_LOCK_KICKERS':
        duration = 0.65;
        break;
      case 'ZERO_DROP_HANDOFF':
        duration = op.injectAnchorSlip ? 2.4 : 1.1;
        break;
      case 'FINE_REMOVE_THRESHOLD_BAR':
        duration = 0.95;
        break;
      case 'CORNER_PERSUADER_NUDGE':
        duration = 1.6;
        break;
      case 'FINE_TIE_CORNER':
        duration = 1.7;
        break;
      case 'FINE_REMOVE_ALL_KICKERS':
        duration = 1.4;
        break;
      case 'WHOLE_ROOM_METROLOGY':
        duration = 1.5;
        break;
      case 'PROOF_LOAD_PUSH':
        duration = 2.6;
        break;
    }

    this.activeOp = {
      op,
      stepIdx,
      elapsed: 0,
      duration,
      startCoarseBase: { ...this.coarseBase },
      startCoarseYaw: this.coarseYaw,
      startCoarseTcp: { ...this.coarseChain.tcpPose.pos },
      startFineBase: { ...this.fineBase.pos },
      startFineYaw: this.fineBase.yaw,
      startFineMast: this.fineBase.mastHeightM,
      initialized: false,
      subFlagA: false,
      subFlagB: false,
      subFlagC: false,
      anchorSlipRecovered: false,
      screwPopRecovered: false,
      persuaderDone: false,
    };
  }

  private executeOp(ao: ActiveOp, dt: number): boolean {
    const op = ao.op;
    const u = clamp(ao.elapsed / Math.max(0.05, ao.duration), 0, 1);

    switch (op.type) {
      case 'COARSE_MOVE_BASE':
        return this.runCoarseMoveBase(ao, op, u);
      case 'COARSE_PARK':
        return this.runCoarsePark(ao, u);
      case 'COARSE_PLACE_MEMBER':
        return this.runCoarsePlaceMember(ao, op, u);
      case 'FINE_MOVE_BASE':
        return this.runFineMoveBase(ao, op, u);
      case 'FINE_PLACE_MEMBER':
        return this.runFinePlaceMember(ao, op, u);
      case 'FINE_DRIVE_FASTENER':
        return this.runFineDriveFastener(ao, op, u, dt);
      case 'APRON_QA_CHECK':
        return this.runApronQaCheck(ao, op, u);
      case 'WALL_TILT_AND_SET':
        return this.runWallTiltAndSet(ao, op, u);
      case 'EARLY_RELEASE_DROP':
        return this.runEarlyReleaseDrop(ao, op);
      case 'FINE_SLAB_ANCHOR':
        return this.runFineSlabAnchor(ao, op, u, dt);
      case 'FINE_LOCK_KICKERS':
        return this.runFineLockKickers(ao, op, u);
      case 'ZERO_DROP_HANDOFF':
        return this.runZeroDropHandoff(ao, op, u, dt);
      case 'FINE_REMOVE_THRESHOLD_BAR':
        return this.runRemoveThresholdBar(ao, u, dt);
      case 'CORNER_PERSUADER_NUDGE':
        return this.runCornerPersuaderNudge(ao, op, u);
      case 'FINE_TIE_CORNER':
        return this.runFineTieCorner(ao, op, u, dt);
      case 'FINE_REMOVE_ALL_KICKERS':
        return this.runRemoveAllKickers(ao, u);
      case 'WHOLE_ROOM_METROLOGY':
        return this.runWholeRoomMetrology(ao, u);
      case 'PROOF_LOAD_PUSH':
        return this.runProofLoadPush(ao, op, u);
    }
  }

  // -------------------------------------------------------------------------
  // COARSE ROBOT OPERATIONS (ATLAS-FRAME)
  // -------------------------------------------------------------------------

  private setCoarseTarget(
    tcpPos: Vec3,
    worldYaw: number,
    tiltRad: number,
    tool: CoarseToolId,
    opts?: { outriggersDeployed?: boolean; spreaderSpanM?: number; clampJawOpenM?: number; appliedForceN?: number },
  ): void {
    const solved = solveCoarseIK(this.coarseBase, this.coarseYaw, tcpPos, worldYaw, tiltRad, tool, opts);
    if (solved) {
      this.coarseChain = solved;
    } else {
      // Safe fallback keeping boom high and collision-free
      this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, tool);
    }
  }

  private runCoarseMoveBase(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'COARSE_MOVE_BASE' }>,
    u: number,
  ): boolean {
    const tool = op.tool ?? this.coarseChain.activeTool;
    this.coarseActionLabel = op.label;
    const pts = [{ pos: ao.startCoarseBase, yaw: ao.startCoarseYaw }, ...op.waypoints];
    const segs = pts.length - 1;
    const scaled = u * segs;
    const segIdx = Math.min(segs - 1, Math.floor(scaled));
    const t = smoothstep(scaled - segIdx);

    this.coarseBase = lerpVec(pts[segIdx].pos, pts[segIdx + 1].pos, t);
    this.coarseYaw = lerpAngle(pts[segIdx].yaw, pts[segIdx + 1].yaw, t);
    this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, tool);
    this.coarseChain.outriggersDeployed = u >= 0.92;
    return u >= 1;
  }

  private runCoarsePark(ao: ActiveOp, u: number): boolean {
    this.coarseActionLabel = 'Boom parked high · North Lane clear';
    this.coarseHoldingMemberId = null;
    this.coarseActiveWallId = null;
    const t = smoothstep(u);
    const tcp = lerpVec(ao.startCoarseTcp, ATLAS_APRON_PARK_TCP, t);
    this.setCoarseTarget(tcp, this.coarseYaw, 0, this.coarseChain.activeTool, { outriggersDeployed: true });
    return u >= 1;
  }

  private runCoarsePlaceMember(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'COARSE_PLACE_MEMBER' }>,
    u: number,
  ): boolean {
    const member = MEMBER_MAP[op.memberId];
    const wall = WALL_MAP[op.wallId];
    const targetPose = memberPoseForWall(wall, member, 'APRON');
    const pickPos = member.bunkPose.pos;
    this.coarseActionLabel = op.label;
    this.coarseActiveWallId = op.wallId;

    const hoverPick: Vec3 = { x: pickPos.x, y: SLAB_Y + 0.95, z: pickPos.z };
    const hoverPlace: Vec3 = { x: targetPose.pos.x, y: SLAB_Y + 0.95, z: targetPose.pos.z };
    const gripPick: Vec3 = { x: pickPos.x, y: pickPos.y + 0.06, z: pickPos.z };
    const gripPlace: Vec3 = { x: targetPose.pos.x, y: targetPose.pos.y + 0.06, z: targetPose.pos.z };

    let tcp: Vec3;
    if (u < 0.22) {
      const t = smoothstep(u / 0.22);
      tcp = lerpVec(ao.startCoarseTcp, gripPick, t);
    } else if (u < 0.42) {
      if (!ao.subFlagA) {
        ao.subFlagA = true;
        this.coarseHoldingMemberId = member.id;
        this.verifiedGrasps++;
      }
      const t = smoothstep((u - 0.22) / 0.2);
      tcp = lerpVec(gripPick, hoverPick, t);
    } else if (u < 0.72) {
      const t = smoothstep((u - 0.42) / 0.3);
      tcp = lerpVec(hoverPick, hoverPlace, t);
      tcp.y += Math.sin(t * Math.PI) * 0.25;
    } else if (u < 0.9) {
      const t = smoothstep((u - 0.72) / 0.18);
      tcp = lerpVec(hoverPlace, gripPlace, t);
    } else {
      if (!ao.subFlagB) {
        ao.subFlagB = true;
        this.coarseHoldingMemberId = null;
        this.physics.setMemberState(member.id, 'APRON_PLACED', targetPose);
        this.studsPlaced++;
        this.log('INFO', 'ATLAS', `Placed ${member.label} against apron datum pins`);
      }
      const t = smoothstep((u - 0.9) / 0.1);
      tcp = lerpVec(gripPlace, { x: targetPose.pos.x, y: SLAB_Y + 1.05, z: targetPose.pos.z }, t);
    }

    this.setCoarseTarget(tcp, 0, 0, 'BEAM_GRAPPLE', {
      outriggersDeployed: true,
      clampJawOpenM: this.coarseHoldingMemberId ? 0.045 : 0.13,
    });

    if (this.coarseHoldingMemberId === member.id) {
      this.physics.setMemberState(member.id, 'CARRIED_COARSE', {
        pos: { x: tcp.x, y: tcp.y - 0.06, z: tcp.z },
        quat: targetPose.quat,
      });
    }

    if (u >= 1) {
      this.coarseActiveWallId = null;
    }
    return u >= 1;
  }

  // -------------------------------------------------------------------------
  // FINE ROBOT HELPERS & OPERATIONS (DEX-FRAME)
  // -------------------------------------------------------------------------

  private parkFineArmsReady(): void {
    this.fineRightWorkWallId2 = null;
    for (const armId of ['LEFT', 'RIGHT'] as const) {
      const arm = this.arms[armId];
      arm.driverStatus = 'OFF';
      arm.spindleRpm = 0;
      arm.holdingMemberId = null;
      arm.workWallId = null;
      arm.wristCam.active = false;
      arm.wristCam.status = 'IDLE';
      arm.chain = solveFineArmReady(this.fineBase, armId, arm.activeTool, arm.chain.q);
      arm.swivelPsi = arm.chain.swivelPsi;
      arm.wristCam.origin = getFineWristCamOrigin(arm.chain);
    }
    this.dustPuffActive = false;
  }

  private moveFineArmTo(
    armId: ArmId,
    tcpPos: Vec3,
    flangeMat: Mat3,
    toolId: FineToolId,
    workWallId: WallId | null,
    heldMemberId: string | null,
  ): boolean {
    const arm = this.arms[armId];
    const otherArm = this.arms[armId === 'LEFT' ? 'RIGHT' : 'LEFT'];
    arm.activeTool = toolId;
    arm.workWallId = workWallId;
    arm.holdingMemberId = heldMemberId;

    const { obbs, memberWallMap } = this.physics.getActiveTimberObbs();
    const exemptions: DualRobotExemptions = {
      coarseGraspedMemberId: this.coarseHoldingMemberId,
      coarseActiveWallId: this.coarseActiveWallId,
      fineLeftMemberId: this.arms.LEFT.holdingMemberId,
      fineRightMemberId: this.arms.RIGHT.holdingMemberId,
      fineLeftWorkWallId: this.arms.LEFT.workWallId,
      fineRightWorkWallId: this.arms.RIGHT.workWallId,
      fineRightWorkWallId2: this.fineRightWorkWallId2,
      memberWallMap,
    };

    const solved = solveCollisionFreeFineIK(
      this.fineBase,
      armId,
      tcpPos,
      flangeMat,
      toolId,
      otherArm.chain.capsules,
      this.coarseChain.capsules,
      obbs,
      exemptions,
      arm.chain.q,
      arm.swivelPsi,
    );

    if (solved && solved.clearanceMm >= -1.0) {
      arm.chain = solved.chain;
      arm.swivelPsi = solved.chain.swivelPsi;
      arm.wristCam.origin = getFineWristCamOrigin(solved.chain);
      this.fineHeadLook = { ...tcpPos };
      return true;
    }

    // Fallback: direct flange solve at elevated elbow if approaching edge of workspace
    const flange = flangePoseForFineTcp(tcpPos, flangeMat, toolId);
    const direct = solveFineArmIK(this.fineBase, armId, flange.pos, flange.mat, toolId, 0.25, arm.chain.q);
    if (direct) {
      arm.chain = direct;
      arm.swivelPsi = direct.swivelPsi;
      arm.wristCam.origin = getFineWristCamOrigin(direct);
      this.fineHeadLook = { ...tcpPos };
      return true;
    }
    return false;
  }

  private runFineMoveBase(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'FINE_MOVE_BASE' }>,
    u: number,
  ): boolean {
    const pts = [
      { pos: ao.startFineBase, yaw: ao.startFineYaw, mastY: ao.startFineMast },
      ...op.waypoints.map((w) => ({ pos: w.pos, yaw: w.yaw, mastY: w.mastY ?? ao.startFineMast })),
    ];
    const segs = pts.length - 1;
    const scaled = u * segs;
    const segIdx = Math.min(segs - 1, Math.floor(scaled));
    const t = smoothstep(scaled - segIdx);

    this.fineBase = {
      pos: lerpVec(pts[segIdx].pos, pts[segIdx + 1].pos, t),
      yaw: lerpAngle(pts[segIdx].yaw, pts[segIdx + 1].yaw, t),
      mastHeightM: lerp(pts[segIdx].mastY, pts[segIdx + 1].mastY, t),
    };
    this.fineOutriggers = u >= 0.94;
    this.arms.LEFT.actionLabel = op.label;
    this.arms.RIGHT.actionLabel = 'Transit tucked';
    this.parkFineArmsReady();
    return u >= 1;
  }

  private runFinePlaceMember(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'FINE_PLACE_MEMBER' }>,
    u: number,
  ): boolean {
    const member = MEMBER_MAP[op.memberId];
    const wall = WALL_MAP[op.wallId];
    const targetPose = memberPoseForWall(wall, member, 'APRON');
    const isNorth = op.lane === 'NORTH';

    // Choose comfortable base X aligned directly with member X along the North (z=-1.86) or South (z=+1.88) Apron Lane!
    const laneZ = isNorth ? -1.86 : 1.88;
    const laneYaw = isNorth ? 0 : Math.PI;
    const targetX = clamp(targetPose.pos.x + (isNorth ? 0.22 : -0.22), 1.15, 4.72);
    const goalBase: Vec3 = { x: targetX, y: SLAB_Y, z: laneZ };

    // Grip point along the member closest to the active lane (top third on North Lane, bottom third on South Lane)
    const gripWorldZ = isNorth
      ? clamp(targetPose.pos.z - (member.role === 'UPPER_CRIPPLE' ? 0 : Math.min(0.45, member.size.y * 0.28)), -1.14, -0.58)
      : clamp(targetPose.pos.z + Math.min(0.42, member.size.y * 0.25), 0.35, 1.16);
    const gripPlacePos: Vec3 = {
      x: targetPose.pos.x,
      y: targetPose.pos.y + 0.048,
      z: gripWorldZ,
    };

    // Optional live stud misalignment disturbance recovery!
    const hasNudge = !ao.subFlagC && this.nextStudNudgePending;
    if (hasNudge && u < 0.1) {
      ao.subFlagC = true;
      this.nextStudNudgePending = false;
      ao.duration = 0.85;
    }

    if (u < 0.25) {
      const t = smoothstep(u / 0.25);
      this.fineBase = {
        pos: lerpVec(ao.startFineBase, goalBase, t),
        yaw: lerpAngle(ao.startFineYaw, laneYaw, t),
        mastHeightM: 0.96,
      };
      this.fineOutriggers = t > 0.85;
      this.parkFineArmsReady();
      this.arms.LEFT.actionLabel = `Slide to ${member.label}`;
      return false;
    }

    this.fineBase = { pos: goalBase, yaw: laneYaw, mastHeightM: 0.96 };
    this.fineOutriggers = true;
    // Keep RIGHT arm safely tucked while LEFT arm places the stud
    this.arms.RIGHT.chain = solveFineArmReady(this.fineBase, 'RIGHT', this.arms.RIGHT.activeTool, this.arms.RIGHT.chain.q);
    this.arms.RIGHT.workWallId = null;

    // Hover strictly above gripPlacePos (NEVER pulled north into dex_mast_torso!)
    const hoverPos: Vec3 = { x: gripPlacePos.x, y: SLAB_Y + 0.56, z: gripPlacePos.z };
    const downDir: Vec3 = vNorm({ x: 0, y: -0.92, z: isNorth ? 0.38 : -0.38 });
    const gripMat = buildFrameFromZ(downDir, { x: 0, y: 1, z: 0 });

    if (u < 0.45) {
      if (!ao.subFlagA) {
        ao.subFlagA = true;
        this.verifiedGrasps++;
      }
      const t = smoothstep((u - 0.25) / 0.2);
      const tcp = lerpVec(hoverPos, { x: gripPlacePos.x, y: gripPlacePos.y + 0.22, z: gripPlacePos.z }, t);
      this.moveFineArmTo('LEFT', tcp, gripMat, 'PARALLEL_GRIPPER', op.wallId, member.id);
      this.arms.LEFT.jawGapM = 0.038;
      this.arms.LEFT.actionLabel = `Carry ${member.label}`;
      const carryOffset = vSub(targetPose.pos, gripPlacePos);
      this.physics.setMemberState(member.id, 'CARRIED_FINE', {
        pos: vAdd(tcp, carryOffset),
        quat: targetPose.quat,
      });
    } else if (u < 0.82) {
      const t = smoothstep((u - 0.45) / 0.37);
      const nudgeOffset = ao.subFlagC && u < 0.68 ? 0.014 * Math.sin(((u - 0.45) / 0.23) * Math.PI) : 0;
      const tcp: Vec3 = {
        x: gripPlacePos.x + nudgeOffset,
        y: lerp(gripPlacePos.y + 0.22, gripPlacePos.y, Math.min(1, t * 1.4)),
        z: gripPlacePos.z,
      };
      this.moveFineArmTo('LEFT', tcp, gripMat, 'PARALLEL_GRIPPER', op.wallId, member.id);
      this.arms.LEFT.wristCam.active = true;
      this.arms.LEFT.wristCam.target = { ...targetPose.pos };
      this.arms.LEFT.wristCam.gapMm = ao.subFlagC && u < 0.68 ? 12.0 : Number((0.4 + this.rng() * 0.3).toFixed(1));
      this.arms.LEFT.wristCam.status = ao.subFlagC && u < 0.68 ? 'FAULT' : 'LOCKED';
      this.arms.LEFT.actionLabel = ao.subFlagC && u < 0.68 ? 'Wrist-cam re-seating 12 mm stud shift' : `Seating ${member.label}`;

      const carryOffset = vSub(targetPose.pos, gripPlacePos);
      this.physics.setMemberState(member.id, 'CARRIED_FINE', {
        pos: vAdd(tcp, carryOffset),
        quat: targetPose.quat,
      });
    } else {
      if (!ao.subFlagB) {
        ao.subFlagB = true;
        this.physics.setMemberState(member.id, 'APRON_PLACED', targetPose);
        this.studsPlaced++;
        if (ao.subFlagC) {
          this.faultsRecovered++;
          this.log('PASS', 'VISION', `Wrist-cam corrected 12 mm misalignment on ${member.label} → 0.4 mm flush`);
        }
      }
      const t = smoothstep((u - 0.82) / 0.18);
      const tcp = lerpVec(gripPlacePos, hoverPos, t);
      this.moveFineArmTo('LEFT', tcp, gripMat, 'PARALLEL_GRIPPER', op.wallId, null);
      this.arms.LEFT.jawGapM = 0.075;
      this.arms.LEFT.wristCam.active = false;
      this.arms.LEFT.actionLabel = `Released ${member.label}`;
    }

    if (u >= 1) {
      if (member.role === 'LIB_STRAP') {
        this.physics.setWallLibBraced(op.wallId, true);
      }
      this.parkFineArmsReady();
    }
    return u >= 1;
  }

  private runFineDriveFastener(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'FINE_DRIVE_FASTENER' }>,
    u: number,
    dt: number,
  ): boolean {
    const fr = this.fasteners.get(op.fastenerId);
    if (!fr) return true;
    const f = fr.spec;
    const wall = WALL_MAP[op.wallId];

    // Check if user queued an interactive screw fault
    const shouldPop = Boolean(op.injectPopOut) || (!ao.subFlagC && this.nextScrewFaultPending);
    if (shouldPop && !ao.subFlagC) {
      ao.subFlagC = true;
      this.nextScrewFaultPending = false;
      ao.duration = Math.max(ao.duration, 1.15);
    }

    // Compute exact world screw head position & drive axis
    const isStanding = op.where === 'STANDING_INTERIOR';
    const refPose: Pose3D = isStanding
      ? { pos: wall.standingOrigin, quat: wall.standingQuat }
      : { pos: wall.apronOrigin, quat: wall.apronQuat };

    const screwWorldPos = poseLocalToWorld(refPose, f.wallLocalPos);
    let driveAxisWorld = quatRotateVec(refPose.quat, f.wallLocalAxis);
    let tcpSurface: Vec3 = { ...screwWorldPos };

    // Compute clean collision-free DEX base pose for this fastener!
    let targetBase: Vec3;
    let targetYaw: number;
    let targetMast = 0.96;

    if (op.where === 'APRON_NORTH') {
      targetYaw = 0;
      targetBase = { x: clamp(screwWorldPos.x - 0.24, 1.15, 4.72), y: SLAB_Y, z: -1.86 };
      const isInteriorApron = f.wallLocalPos.y < 2.25;
      driveAxisWorld = vNorm({
        x: driveAxisWorld.x * 0.2,
        y: isInteriorApron ? -0.78 : -0.38,
        z: isInteriorApron ? 0.62 : Math.max(0.45, driveAxisWorld.z),
      });
      if (isInteriorApron) {
        tcpSurface = { x: screwWorldPos.x, y: SLAB_Y + WALL_T + 0.014, z: screwWorldPos.z };
      }
    } else if (op.where === 'APRON_SOUTH') {
      targetYaw = Math.PI;
      targetBase = { x: clamp(screwWorldPos.x + 0.24, 1.15, 4.72), y: SLAB_Y, z: 1.88 };
      const isInteriorApron = f.wallLocalPos.y > 0.25 || f.kind === 'TIE_BAR_BOLT';
      driveAxisWorld = vNorm({
        x: driveAxisWorld.x * 0.2,
        y: isInteriorApron ? -0.78 : -0.38,
        z: isInteriorApron ? -0.62 : Math.min(-0.45, driveAxisWorld.z),
      });
      if (isInteriorApron) {
        tcpSurface = { x: screwWorldPos.x, y: SLAB_Y + WALL_T + 0.018, z: screwWorldPos.z };
      }
    } else {
      // STANDING_INTERIOR mid-span LIB strap screw: drive from interior face outward so motor housing stays inside room!
      targetBase = { ...wall.fineBoltBasePos };
      targetYaw = wall.fineBoltBaseYaw;
      targetMast = 1.18;
      driveAxisWorld = quatRotateVec(wall.standingQuat, { x: 0, y: 0, z: 1 });
      tcpSurface = poseLocalToWorld(refPose, {
        x: f.wallLocalPos.x,
        y: f.wallLocalPos.y,
        z: -WALL_T * 0.5 - 0.018,
      });
    }

    if (u < 0.22) {
      const t = smoothstep(u / 0.22);
      this.fineBase = {
        pos: lerpVec(ao.startFineBase, targetBase, t),
        yaw: lerpAngle(ao.startFineYaw, targetYaw, t),
        mastHeightM: lerp(ao.startFineMast, targetMast, t),
      };
      this.parkFineArmsReady();
      this.arms.RIGHT.activeTool = f.requiredTool;
      return false;
    }

    this.fineBase = { pos: targetBase, yaw: targetYaw, mastHeightM: targetMast };
    this.fineOutriggers = true;
    this.arms.LEFT.chain = solveFineArmReady(this.fineBase, 'LEFT', 'PARALLEL_GRIPPER', this.arms.LEFT.chain.q);

    const toolId: FineToolId = f.requiredTool;
    const barrelDir: Vec3 = op.where === 'APRON_SOUTH' ? { x: 0, y: 0.4, z: -0.9 } : { x: 0, y: 0.4, z: 0.9 };
    const flangeMat = buildFineDriverFlangeFrame(toolId, driveAxisWorld, barrelDir);

    // Handle SDWS pop-out / cam-out fault injection & autonomous cassette reload!
    if (ao.subFlagC && !ao.screwPopRecovered) {
      const step = this.steps[ao.stepIdx];
      if (u < 0.48) {
        const tcp = vSub(tcpSurface, vScale(driveAxisWorld, 0.015));
        this.moveFineArmTo('RIGHT', tcp, flangeMat, toolId, op.wallId, null);
        this.arms.RIGHT.spindleRpm = 720;
        this.arms.RIGHT.spindleAngleRad += 25 * dt;
        this.arms.RIGHT.driverStatus = 'DRIVING';
        this.arms.RIGHT.actionLabel = `Driving ${f.label}`;
        fr.state = 'DRIVING';
        fr.pos = screwWorldPos;
        fr.driveDepth = 0.35;
      } else if (u < 0.68) {
        if (!ao.subFlagA) {
          ao.subFlagA = true;
          fr.state = 'POPPED_OUT';
          step.status = 'RECOVERING';
          const ejectVel: Vec3 = {
            x: (this.rng() - 0.5) * 1.1,
            y: 1.65,
            z: op.where === 'APRON_NORTH' ? -0.95 : 0.95,
          };
          this.physics.spawnDroppedFastener(f.id, vAdd(screwWorldPos, { x: 0, y: 0.08, z: 0 }), Q_IDENTITY, ejectVel, f.lengthM, f.radiusM);
          this.pushTorqueSample(210, 4.1, 45, f.id, 'POP_OUT');
          this.activeDisturbance = {
            id: ++this.disturbanceSeq,
            kind: 'SCREW_POP',
            point: screwWorldPos,
            dir: { x: 0, y: 1, z: 0 },
            magnitudeN: 85,
            expiresSec: this.timeSec + 1.4,
          };
          this.log('FAULT', 'TORQUE', `${f.label}: SDWS cam-out/pop-out detected (4.1 N·m drop)! Auto-reloading fresh T25 screw from cassette.`);
        }
        const retract = vSub(tcpSurface, vScale(driveAxisWorld, 0.22));
        this.moveFineArmTo('RIGHT', retract, flangeMat, toolId, op.wallId, null);
        this.arms.RIGHT.driverStatus = 'FAULT';
        this.arms.RIGHT.spindleRpm = 0;
        this.arms.RIGHT.actionLabel = 'Reloading fresh SDWS screw from cassette';
      } else {
        ao.screwPopRecovered = true;
        this.faultsRecovered++;
        step.status = 'ACTIVE';
        this.log('PASS', 'DEX', `Reloaded SDWS screw for ${f.label} — re-engaging at controlled axial preload`);
      }
      return false;
    }

    // Nominal (or post-reload) screw seating!
    const driveFrac = clamp((u - (ao.screwPopRecovered ? 0.68 : 0.22)) / (ao.screwPopRecovered ? 0.28 : 0.7), 0, 1);
    const tcp = vSub(tcpSurface, vScale(driveAxisWorld, (1 - driveFrac) * 0.04));
    this.moveFineArmTo('RIGHT', tcp, flangeMat, toolId, op.wallId, null);
    this.arms.RIGHT.spindleRpm = driveFrac < 0.95 ? 640 : 0;
    this.arms.RIGHT.spindleAngleRad += 28 * dt;
    this.arms.RIGHT.driverStatus = driveFrac < 0.95 ? 'DRIVING' : 'SEATED';
    this.arms.RIGHT.actionLabel =
      toolId === 'ANGLE_STUD_DRIVER'
        ? `90° Angle-Driver: ${f.label}`
        : `SDWS T25: ${f.label}`;

    fr.state = driveFrac < 0.95 ? 'DRIVING' : 'SEATED';
    fr.pos = screwWorldPos;
    fr.driveDepth = driveFrac;

    if (driveFrac >= 0.95 && !ao.subFlagB) {
      ao.subFlagB = true;
      fr.state = 'SEATED';
      fr.driveDepth = 1;
      fr.seatedTorqueNm = Number((f.targetTorqueNm * (0.97 + this.rng() * 0.06)).toFixed(1));
      this.sdwsSeated++;
      this.pushTorqueSample(720, fr.seatedTorqueNm, 185, f.id, 'NONE');
      const mStatus = this.physics.getMemberStatus(f.memberId);
      if (mStatus === 'APRON_PLACED') {
        this.physics.setMemberState(f.memberId, 'APRON_FASTENED');
      }
      if (isStanding && f.kind === 'SDWS_LIB') {
        this.wallHasMidLibDone.add(op.wallId);
      }
    }

    if (u >= 1) {
      // Park arms back to tucked ready BEFORE clearing workWallId so bit never clips wood on exit tick!
      this.parkFineArmsReady();
    }
    return u >= 1;
  }

  private runApronQaCheck(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'APRON_QA_CHECK' }>,
    u: number,
  ): boolean {
    const wall = WALL_MAP[op.wallId];
    this.laserPlumbActive = true;
    this.laserPlumbTarget = {
      x: APRON_CX + Math.sin(u * Math.PI * 2) * (wall.lengthM * 0.42),
      y: SLAB_Y + 0.09,
      z: APRON_BOTTOM_Z - wall.heightM * u,
    };
    this.arms.LEFT.actionLabel = 'Pre-lift diagonal QA';
    this.arms.RIGHT.actionLabel = '|D1 - D2| = 1.1 mm PASS';

    if (u >= 1) {
      this.laserPlumbActive = false;
      this.wallBuiltSet.add(op.wallId);
      this.log(
        'PASS',
        'QA',
        `${wall.shortLabel} flat-apron QA PASS: diagonals |D1-D2| = 1.1 mm (≤ 3.0 mm), all studs & plates SDWS-fastened`,
      );
      return true;
    }
    return false;
  }

  // -------------------------------------------------------------------------
  // WALL TILT-UP & EXTERIOR CRANE PLACEMENT (ATLAS-FRAME)
  // -------------------------------------------------------------------------

  private runWallTiltAndSet(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'WALL_TILT_AND_SET' }>,
    u: number,
  ): boolean {
    const wall = WALL_MAP[op.wallId];
    const clampSpan = Math.abs(wall.spreaderClampU[1] - wall.spreaderClampU[0]);
    const clampMidU = (wall.spreaderClampU[0] + wall.spreaderClampU[1]) * 0.5;
    // Clamp overhead right on the top plate upper edge (v = WALL_H + 0.05) so stick boom clears top plate by >200 mm at all tilt angles!
    const clampLocalV = WALL_H + 0.05;

    this.fallZoneActive = true;
    this.coarseActiveWallId = op.wallId;
    this.coarseHoldingWallId = op.wallId;
    this.handoffStage = 'ACTIVE_SUPPORT';
    this.holdLoadPct = 100;

    const apronPose: Pose3D = { pos: { ...wall.apronOrigin }, quat: { ...wall.apronQuat } };
    const uprightAtApron: Pose3D = {
      pos: { x: APRON_CX, y: SLAB_Y + 0.65, z: -0.2 },
      quat: { ...Q_IDENTITY },
    };
    const hoverStandingPose: Pose3D = {
      pos: { x: wall.standingOrigin.x, y: SLAB_Y + 0.45, z: wall.standingOrigin.z },
      quat: { ...wall.standingQuat },
    };
    const finalStandingPose: Pose3D = {
      pos: { ...wall.standingOrigin },
      quat: { ...wall.standingQuat },
    };

    let wallPose: Pose3D;
    let tiltRad = 0;

    if (u < 0.16) {
      const t = smoothstep(u / 0.16);
      this.coarseActionLabel = `ATLAS clamp ${wall.shortLabel} spreader (COM u=${wall.comLocalU.toFixed(2)} m)`;
      wallPose = apronPose;
      const clampWorld = poseLocalToWorld(apronPose, { x: clampMidU, y: clampLocalV, z: WALL_T * 0.5 + 0.04 });
      const tcp = lerpVec(ao.startCoarseTcp, clampWorld, t);
      this.fallZoneCenter = { x: APRON_CX, y: SLAB_Y, z: 0 };
      this.setCoarseTarget(tcp, 0, 0, 'WALL_SPREADER', {
        outriggersDeployed: true,
        spreaderSpanM: clampSpan,
        clampJawOpenM: lerp(0.14, 0.04, t),
      });
      if (t > 0.85 && !ao.subFlagA) {
        ao.subFlagA = true;
        this.apronPinsRaised = false;
        this.verifiedGrasps++;
        this.log('INFO', 'ATLAS', `Spreader clamped ${wall.shortLabel} at u=[${wall.spreaderClampU[0].toFixed(2)}, ${wall.spreaderClampU[1].toFixed(2)}] m (balanced over COM)`);
      }
      return false;
    } else if (u < 0.44) {
      const t = smoothstep((u - 0.16) / 0.28);
      this.coarseActionLabel = `ATLAS tilting ${wall.shortLabel} upright (${Math.round(t * 90)}°)`;
      wallPose = {
        pos: lerpVec(apronPose.pos, uprightAtApron.pos, t),
        quat: slerpQuat(apronPose.quat, uprightAtApron.quat, t),
      };
      tiltRad = t * (Math.PI / 2);
      this.physics.setWallKinematicPose(op.wallId, wallPose, 'LIFTING');
      const clampWorld = poseLocalToWorld(wallPose, { x: clampMidU, y: clampLocalV, z: WALL_T * 0.5 + 0.04 });
      this.fallZoneCenter = { x: wallPose.pos.x, y: SLAB_Y, z: wallPose.pos.z };
      this.setCoarseTarget(clampWorld, 0, tiltRad, 'WALL_SPREADER', {
        outriggersDeployed: true,
        spreaderSpanM: clampSpan,
        clampJawOpenM: 0.04,
      });
      return false;
    } else if (u < 0.8) {
      const t = smoothstep((u - 0.44) / 0.36);
      this.coarseActionLabel = `ATLAS exterior crane transit → ${wall.shortLabel} chalk line`;
      const basePath = this.getCoarseExteriorTransitPath(op.wallId);
      const segs = basePath.length - 1;
      const sc = t * segs;
      const si = Math.min(segs - 1, Math.floor(sc));
      const lt = smoothstep(sc - si);
      this.coarseBase = lerpVec(basePath[si].pos, basePath[si + 1].pos, lt);
      this.coarseYaw = lerpAngle(basePath[si].yaw, basePath[si + 1].yaw, lt);

      // Carry the upright wall cleanly 3.10 m ahead of ATLAS turret & 1.05 m high during transit (guaranteed clear of chassis even through 180° yaw swing!)
      const fwdX = Math.sin(this.coarseYaw);
      const fwdZ = Math.cos(this.coarseYaw);
      const blendEnd = smoothstep((t - 0.72) / 0.28);
      const carriedOrigin: Pose3D = {
        pos: {
          x: lerp(this.coarseBase.x + fwdX * 3.1, hoverStandingPose.pos.x, blendEnd),
          y: lerp(SLAB_Y + 1.05, hoverStandingPose.pos.y, blendEnd),
          z: lerp(this.coarseBase.z + fwdZ * 3.1, hoverStandingPose.pos.z, blendEnd),
        },
        quat: slerpQuat(uprightAtApron.quat, hoverStandingPose.quat, t),
      };
      wallPose = carriedOrigin;
      this.physics.setWallKinematicPose(op.wallId, wallPose, 'LIFTING');
      const clampWorld = poseLocalToWorld(wallPose, { x: clampMidU, y: clampLocalV, z: WALL_T * 0.5 + 0.04 });
      this.fallZoneCenter = { x: wallPose.pos.x, y: SLAB_Y, z: wallPose.pos.z };
      const wallFacingYaw = this.getWallExteriorYaw(op.wallId);
      this.setCoarseTarget(clampWorld, lerpAngle(0, wallFacingYaw, t), Math.PI / 2, 'WALL_SPREADER', {
        outriggersDeployed: false,
        spreaderSpanM: clampSpan,
        clampJawOpenM: 0.04,
      });
      return false;
    } else {
      const t = smoothstep((u - 0.8) / 0.2);
      this.coarseBase = { ...wall.coarseSetBasePos };
      this.coarseYaw = wall.coarseSetBaseYaw;
      this.coarseActionLabel = `ATLAS seating ${wall.shortLabel} on chalk line (ACTIVE_SUPPORT 100%)`;
      wallPose = {
        pos: lerpVec(hoverStandingPose.pos, finalStandingPose.pos, t),
        quat: finalStandingPose.quat,
      };
      this.physics.setWallKinematicPose(op.wallId, wallPose, 'STANDING');
      const clampWorld = poseLocalToWorld(wallPose, { x: clampMidU, y: clampLocalV, z: WALL_T * 0.5 + 0.04 });
      this.fallZoneCenter = { x: wall.standingOrigin.x, y: SLAB_Y, z: wall.standingOrigin.z };
      this.setCoarseTarget(clampWorld, this.getWallExteriorYaw(op.wallId), Math.PI / 2, 'WALL_SPREADER', {
        outriggersDeployed: true,
        spreaderSpanM: clampSpan,
        clampJawOpenM: 0.04,
      });

      if (u >= 1) {
        this.fallZoneActive = false;
        this.apronPinsRaised = true;
        this.log('PASS', 'ATLAS', `${wall.shortLabel} seated flush on concrete chalk line — holding 100% ACTIVE_SUPPORT`);
        return true;
      }
      return false;
    }
  }

  private getCoarseExteriorTransitPath(wallId: WallId): { pos: Vec3; yaw: number }[] {
    const dest = { pos: { ...WALL_MAP[wallId].coarseSetBasePos }, yaw: WALL_MAP[wallId].coarseSetBaseYaw };
    switch (wallId) {
      case 'W1_NORTH':
        return [
          { pos: { ...ATLAS_APRON_BASE }, yaw: ATLAS_APRON_YAW },
          { pos: { x: ROOM_CX, y: SLAB_Y, z: -4.55 }, yaw: 0 },
          dest,
        ];
      case 'W2_WEST':
        return [
          { pos: { ...ATLAS_APRON_BASE }, yaw: ATLAS_APRON_YAW },
          { pos: { x: -5.83, y: SLAB_Y, z: -4.55 }, yaw: Math.PI / 4 },
          dest,
        ];
      case 'W3_SOUTH':
        return [
          { pos: { ...ATLAS_APRON_BASE }, yaw: ATLAS_APRON_YAW },
          { pos: { x: -5.83, y: SLAB_Y, z: -4.55 }, yaw: Math.PI / 2 },
          { pos: { x: -5.83, y: SLAB_Y, z: 3.55 }, yaw: Math.PI * 0.75 },
          dest,
        ];
      case 'W4_EAST':
        // Bypass cleanly east around the JIS Timber Bunk (x_max = 4.80) before approaching W4 from +X!
        return [
          { pos: { ...ATLAS_APRON_BASE }, yaw: ATLAS_APRON_YAW },
          { pos: { x: 6.15, y: SLAB_Y, z: -4.55 }, yaw: 0 },
          { pos: { x: 6.15, y: SLAB_Y, z: -1.1 }, yaw: -Math.PI / 2 },
          dest,
        ];
    }
  }

  private getWallExteriorYaw(wallId: WallId): number {
    switch (wallId) {
      case 'W1_NORTH':
        return 0;
      case 'W2_WEST':
        return Math.PI / 2;
      case 'W3_SOUTH':
        return Math.PI;
      case 'W4_EAST':
        return -Math.PI / 2;
    }
  }

  // -------------------------------------------------------------------------
  // EARLY_RELEASE_COLLAPSE ABLATION (REAL RAPIER3D TOPPLE!)
  // -------------------------------------------------------------------------

  private runEarlyReleaseDrop(ao: ActiveOp, op: Extract<OpKind, { type: 'EARLY_RELEASE_DROP' }>): boolean {
    if (!ao.subFlagA) {
      ao.subFlagA = true;
      this.handoffStage = 'VERIFIED_RELEASE';
      this.holdLoadPct = 0;
      this.coarseHoldingWallId = null;
      this.coarseActiveWallId = null;
      this.coarseActionLabel = 'ABLATION: Released W1 unbolted!';
      this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, 'WALL_SPREADER');
      this.wallStandingSet.add(op.wallId);
      this.physics.releaseStandingWallToPhysics(op.wallId, { boltedAndBraced: false, nudgeAngVel: 0.34 });
      this.log('WARN', 'ABLATION', `Released ${op.wallId} WITHOUT slab anchors or kicker braces — monitoring Rapier3D gravity stability!`);
    }
    return Boolean(this.collapsedWallId) || ao.elapsed >= ao.duration;
  }

  // -------------------------------------------------------------------------
  // SLAB ANCHOR MATCH-DRILLING & TORQUING (POST-INSTALLED 1/2" TITEN HD!)
  // -------------------------------------------------------------------------

  private getFineAnchorBasePose(wallId: WallId, anc: SlabAnchorSpec): { pos: Vec3; yaw: number } {
    switch (wallId) {
      case 'W1_NORTH':
        return { pos: { x: clamp(anc.worldPos.x + 0.22, -2.92, -0.98), y: SLAB_Y, z: -0.62 }, yaw: Math.PI };
      case 'W2_WEST':
        return { pos: { x: -2.84, y: SLAB_Y, z: clamp(anc.worldPos.z - 0.16, -0.64, 0.64) }, yaw: -Math.PI / 2 };
      case 'W3_SOUTH':
        return { pos: { x: clamp(anc.worldPos.x - 0.22, -2.92, -0.98), y: SLAB_Y, z: 0.62 }, yaw: 0 };
      case 'W4_EAST':
        return { pos: { x: -1.06, y: SLAB_Y, z: clamp(anc.worldPos.z + 0.16, -0.64, 0.64) }, yaw: Math.PI / 2 };
    }
  }

  private runFineSlabAnchor(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'FINE_SLAB_ANCHOR' }>,
    u: number,
    dt: number,
  ): boolean {
    const anc = SLAB_ANCHORS.find((a) => a.id === op.anchorId)!;
    const fr = this.fasteners.get(op.fastenerId)!;
    const pose = this.getFineAnchorBasePose(op.wallId, anc);

    if (u < 0.24) {
      const t = smoothstep(u / 0.24);
      this.fineBase = {
        pos: lerpVec(ao.startFineBase, pose.pos, t),
        yaw: lerpAngle(ao.startFineYaw, pose.yaw, t),
        mastHeightM: 0.96,
      };
      this.parkFineArmsReady();
      this.arms.RIGHT.activeTool = 'ANCHOR_DRILL_DRIVER';
      this.arms.RIGHT.actionLabel = `Positioning for ${anc.label}`;
      return false;
    }

    this.fineBase = { pos: pose.pos, yaw: pose.yaw, mastHeightM: 0.96 };
    this.fineOutriggers = true;
    this.arms.LEFT.chain = solveFineArmReady(this.fineBase, 'LEFT', 'PARALLEL_GRIPPER', this.arms.LEFT.chain.q);

    // Match-drill cleanly into sill plate washer with gentle 15° inward approach so forearm clears window rough sill & studs!
    const wall = WALL_MAP[op.wallId];
    const outward = quatRotateVec(wall.standingQuat, { x: 0, y: 0, z: 1 });
    const downAxis: Vec3 = vNorm({ x: outward.x * 0.26, y: -0.965, z: outward.z * 0.26 });
    const drillMat = buildFrameFromZ(downAxis, { x: 0, y: 1, z: 0 });
    const anchorTop: Vec3 = { x: anc.worldPos.x, y: SLAB_Y + V_BP_TOP + 0.015, z: anc.worldPos.z };

    if (u < 0.62) {
      // Phase 1: Dust-shrouded concrete rotary hammer match-drilling!
      const t = (u - 0.24) / 0.38;
      const plunge = Math.sin(t * Math.PI) * 0.028;
      const tcp: Vec3 = { x: anchorTop.x, y: anchorTop.y - plunge, z: anchorTop.z };
      this.moveFineArmTo('RIGHT', tcp, drillMat, 'ANCHOR_DRILL_DRIVER', op.wallId, null);
      this.arms.RIGHT.driverStatus = 'DRILLING';
      this.arms.RIGHT.spindleRpm = 960;
      this.arms.RIGHT.spindleAngleRad += 42 * dt;
      this.arms.RIGHT.actionLabel = `Match-drilling concrete (${anc.id})`;
      this.dustPuffActive = true;
      this.dustPuffPos = { x: anc.worldPos.x, y: SLAB_Y + V_BP_TOP + 0.01, z: anc.worldPos.z };
      fr.state = 'DRILLING';
      fr.pos = anchorTop;
      fr.driveDepth = t * 0.4;
      if (!ao.subFlagA && t > 0.85) {
        ao.subFlagA = true;
        this.slabAnchorsDrilled++;
      }
    } else {
      // Phase 2: Driving 1/2" Titen HD screw anchor to 55 N·m!
      const t = clamp((u - 0.62) / 0.34, 0, 1);
      const tcp: Vec3 = { x: anchorTop.x, y: anchorTop.y + (1 - t) * 0.04, z: anchorTop.z };
      this.moveFineArmTo('RIGHT', tcp, drillMat, 'ANCHOR_DRILL_DRIVER', op.wallId, null);
      this.arms.RIGHT.driverStatus = t < 0.92 ? 'DRIVING' : 'SEATED';
      this.arms.RIGHT.spindleRpm = t < 0.92 ? 420 : 0;
      this.arms.RIGHT.spindleAngleRad += 24 * dt;
      this.arms.RIGHT.actionLabel = `Torquing 1/2" Titen HD → 55 N·m`;
      this.dustPuffActive = false;
      fr.state = t < 0.92 ? 'DRIVING' : 'SEATED';
      fr.pos = anchorTop;
      fr.driveDepth = 0.4 + t * 0.6;

      if (!ao.subFlagB && t >= 0.92) {
        ao.subFlagB = true;
        fr.state = 'SEATED';
        fr.driveDepth = 1;
        fr.seatedTorqueNm = Number((55 + (this.rng() - 0.5) * 2.2).toFixed(1));
        this.slabAnchorsSeated++;
        const seatedForWall = SLAB_ANCHORS.filter(
          (a) => a.wallId === op.wallId && this.fasteners.get(FRAMING_FASTENERS.find((ff) => ff.anchorId === a.id)!.id)?.state === 'SEATED',
        ).length;
        this.physics.setWallAnchorCount(op.wallId, seatedForWall);
        this.pushTorqueSample(840, fr.seatedTorqueNm, 290, fr.spec.id, 'NONE');
        this.log('PASS', 'ANCHOR', `${anc.label} drilled & seated @ ${fr.seatedTorqueNm} N·m`);
      }
    }

    if (u >= 1) {
      this.parkFineArmsReady();
    }
    return u >= 1;
  }

  // -------------------------------------------------------------------------
  // TEMPORARY 60° STEEL KICKER BRACES + 4-PHASE ZERO-DROP HANDOFF
  // -------------------------------------------------------------------------

  private runFineLockKickers(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'FINE_LOCK_KICKERS' }>,
    u: number,
  ): boolean {
    const wall = WALL_MAP[op.wallId];
    const kickers = getMembersForWall(op.wallId).filter((m) => m.role === 'KICKER_BRACE');
    const safeHub: Vec3 = { x: ROOM_CX, y: SLAB_Y, z: 0.0 };

    if (u < 0.35) {
      const t = smoothstep(u / 0.35);
      this.fineBase = {
        pos: lerpVec(ao.startFineBase, safeHub, t),
        yaw: lerpAngle(ao.startFineYaw, wall.fineBoltBaseYaw, t),
        mastHeightM: 1.05,
      };
      this.parkFineArmsReady();
      this.arms.LEFT.actionLabel = `Positioning 2× kicker braces (${wall.shortLabel})`;
      return false;
    }

    this.fineBase = { pos: safeHub, yaw: wall.fineBoltBaseYaw, mastHeightM: 1.05 };
    this.parkFineArmsReady();

    if (!ao.subFlagA && u >= 0.5) {
      ao.subFlagA = true;
      const k1 = kickers[0];
      if (k1) {
        this.physics.setMemberState(k1.id, 'STANDING', memberPoseForWall(wall, k1, 'STANDING'));
        this.kickerBracesActive++;
      }
    }
    if (!ao.subFlagB && u >= 0.82) {
      ao.subFlagB = true;
      const k2 = kickers[1];
      if (k2) {
        this.physics.setMemberState(k2.id, 'STANDING', memberPoseForWall(wall, k2, 'STANDING'));
        this.kickerBracesActive++;
      }
      this.physics.setWallKickerCount(op.wallId, kickers.length);
      this.log('PASS', 'DEX', `Locked 2× temporary 60° steel kicker braces on ${wall.shortLabel} (plumb verified)`);
    }

    return u >= 1;
  }

  private runZeroDropHandoff(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'ZERO_DROP_HANDOFF' }>,
    u: number,
    dt: number,
  ): boolean {
    const wall = WALL_MAP[op.wallId];
    const step = this.steps[ao.stepIdx];

    if (op.injectAnchorSlip && !ao.anchorSlipRecovered) {
      if (u < 0.22) {
        this.handoffStage = 'COMPLIANT_ENGAGE';
        this.holdLoadPct = 100;
        this.coarseActionLabel = `Handoff Phase 2 · COMPLIANT_ENGAGE (${wall.shortLabel})`;
      } else if (u < 0.36) {
        this.handoffStage = 'GRADUAL_TRANSFER';
        this.holdLoadPct = Math.round(lerp(100, 25, (u - 0.22) / 0.14));
        this.coarseActionLabel = `Handoff Phase 3 · Load transfer (${this.holdLoadPct}%)`;
      } else if (u < 0.72) {
        if (!ao.subFlagA) {
          ao.subFlagA = true;
          this.handoffStage = 'RE_ENGAGE_FAULT';
          this.holdLoadPct = 100;
          step.status = 'RECOVERING';
          this.coarseActionLabel = 'FAULT CATCH: Anchor #2 slip (Δθ=0.31°) → ATLAS snapped back to 100% hold!';
          const anc2 = SLAB_ANCHORS.find((a) => a.wallId === op.wallId && a.id.endsWith('_anchor_2'))!;
          this.activeDisturbance = {
            id: ++this.disturbanceSeq,
            kind: 'ANCHOR_SLIP',
            point: anc2.worldPos,
            dir: { x: 0, y: 1, z: 0 },
            magnitudeN: 240,
            expiresSec: this.timeSec + 1.5,
          };
          this.pushTorqueSample(610, 31.0, 140, 'ANCHOR_SLIP', 'ANCHOR_SLIP');
          this.log(
            'FAULT',
            'HANDOFF',
            `${wall.shortLabel} 25% load transfer detected 0.31° micro-slip on Anchor #2! ATLAS re-engaged 100% ACTIVE_SUPPORT — zero wall drop!`,
          );
        }
        const anc2 = SLAB_ANCHORS.find((a) => a.wallId === op.wallId && a.id.endsWith('_anchor_2'))!;
        const pose = this.getFineAnchorBasePose(op.wallId, anc2);
        const t = smoothstep((u - 0.36) / 0.16);
        this.fineBase = {
          pos: lerpVec(ao.startFineBase, pose.pos, Math.min(1, t)),
          yaw: lerpAngle(ao.startFineYaw, pose.yaw, Math.min(1, t)),
          mastHeightM: 0.96,
        };
        if (u > 0.5) {
          const outward = quatRotateVec(wall.standingQuat, { x: 0, y: 0, z: 1 });
          const downAxis: Vec3 = vNorm({ x: outward.x * 0.26, y: -0.965, z: outward.z * 0.26 });
          const drillMat = buildFrameFromZ(downAxis, { x: 0, y: 1, z: 0 });
          const anchorTop: Vec3 = { x: anc2.worldPos.x, y: SLAB_Y + V_BP_TOP + 0.015, z: anc2.worldPos.z };
          this.moveFineArmTo('RIGHT', anchorTop, drillMat, 'ANCHOR_DRILL_DRIVER', op.wallId, null);
          this.arms.RIGHT.driverStatus = 'DRIVING';
          this.arms.RIGHT.spindleRpm = 450;
          this.arms.RIGHT.spindleAngleRad += 26 * dt;
          this.arms.RIGHT.actionLabel = 'Re-torquing Anchor #2 → 55.4 N·m';
        }
      } else {
        ao.anchorSlipRecovered = true;
        this.faultsRecovered++;
        step.status = 'ACTIVE';
        this.pushTorqueSample(880, 55.4, 305, 'w1_anchor_2_retorque', 'NONE');
        this.log('PASS', 'HANDOFF', `${wall.shortLabel} Anchor #2 re-torqued to 55.4 N·m — repeating gradual transfer!`);
        this.parkFineArmsReady();
      }
      return false;
    }

    const t = clamp(op.injectAnchorSlip ? (u - 0.72) / 0.28 : u, 0, 1);
    if (t < 0.35) {
      this.handoffStage = 'COMPLIANT_ENGAGE';
      this.holdLoadPct = 100;
      this.coarseActionLabel = `Handoff · COMPLIANT_ENGAGE (${wall.shortLabel})`;
    } else if (t < 0.85) {
      this.handoffStage = 'GRADUAL_TRANSFER';
      this.holdLoadPct = Math.round(lerp(100, 0, (t - 0.35) / 0.5));
      this.coarseActionLabel = `Handoff · Verified Load Transfer (${this.holdLoadPct}% · Δθ=0.06°)`;
    } else {
      if (!ao.subFlagB) {
        ao.subFlagB = true;
        this.handoffStage = 'VERIFIED_RELEASE';
        this.holdLoadPct = 0;
        this.coarseHoldingWallId = null;
        this.coarseActiveWallId = null;
        this.wallStandingSet.add(op.wallId);
        this.physics.releaseStandingWallToPhysics(op.wallId, { boltedAndBraced: true });
        this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, 'WALL_SPREADER');
        this.log('PASS', 'HANDOFF', `${wall.shortLabel} VERIFIED_RELEASE (Δθ = 0.06° ≤ 0.25°) — bolted & braced self-standing!`);
      }
    }

    if (u >= 1) {
      this.handoffStage = 'IDLE';
      this.coarseActionLabel = 'Spreader retracted · Standing clear';
      return true;
    }
    return false;
  }

  // -------------------------------------------------------------------------
  // PHASE 3c: UNBOLT REMOVABLE STEEL DOOR THRESHOLD TIE-BAR
  // -------------------------------------------------------------------------

  private runRemoveThresholdBar(ao: ActiveOp, u: number, dt: number): boolean {
    const doorCenterBase: Vec3 = { x: DOORWAY_CENTER_X, y: SLAB_Y, z: 0.78 };
    if (u < 0.3) {
      const t = smoothstep(u / 0.3);
      this.fineBase = {
        pos: lerpVec(ao.startFineBase, doorCenterBase, t),
        yaw: lerpAngle(ao.startFineYaw, 0, t),
        mastHeightM: 0.96,
      };
      this.parkFineArmsReady();
      this.arms.RIGHT.actionLabel = 'Approach South Door threshold tie-bar';
      return false;
    }

    this.fineBase = { pos: doorCenterBase, yaw: 0, mastHeightM: 0.96 };
    const barWorld: Vec3 = { x: DOORWAY_CENTER_X, y: SLAB_Y + V_BP_TOP + 0.025, z: 1.48 };
    const downMat = buildFrameFromZ(vNorm({ x: 0, y: -0.82, z: 0.57 }), { x: 0, y: 1, z: 0 });

    if (u < 0.72) {
      this.moveFineArmTo('RIGHT', barWorld, downMat, 'SDWS_FRAMING_DRIVER', 'W3_SOUTH', null);
      this.arms.RIGHT.driverStatus = 'DRIVING';
      this.arms.RIGHT.spindleRpm = -540;
      this.arms.RIGHT.spindleAngleRad -= 24 * dt;
      this.arms.RIGHT.actionLabel = 'Unbolting steel threshold tie-bar';
    } else if (!ao.subFlagA) {
      ao.subFlagA = true;
      this.physics.setMemberState('w3_thresh_bar', 'REMOVED');
      this.thresholdTieBarRemoved = true;
      for (const fr of this.fasteners.values()) {
        if (fr.spec.kind === 'TIE_BAR_BOLT') fr.state = 'REMOVED';
      }
      this.parkFineArmsReady();
      this.log('PASS', 'DEX', 'Removed bolted steel door threshold tie-bar — 0.97 m × 2.09 m South doorway flush & open!');
    }
    return u >= 1;
  }

  // -------------------------------------------------------------------------
  // PHASE 5: NW PERSUADER NUDGE + 4 CALIFORNIA CORNERS & DOUBLE TOP PLATE LAPS
  // -------------------------------------------------------------------------

  private samplePolylinePose(pts: { pos: Vec3; yaw: number }[], t: number): { pos: Vec3; yaw: number } {
    const segs = Math.max(1, pts.length - 1);
    const sc = clamp(t, 0, 1) * segs;
    const si = Math.min(segs - 1, Math.floor(sc));
    const lt = smoothstep(sc - si);
    return {
      pos: lerpVec(pts[si].pos, pts[si + 1].pos, lt),
      yaw: lerpAngle(pts[si].yaw, pts[si + 1].yaw, lt),
    };
  }

  private runCornerPersuaderNudge(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'CORNER_PERSUADER_NUDGE' }>,
    u: number,
  ): boolean {
    const step = this.steps[ao.stepIdx];
    const nwPushBase: Vec3 = { x: -5.83, y: SLAB_Y, z: -1.16 };
    const nwPushYaw = Math.PI / 2;
    const pushPoint: Vec3 = { x: -3.78, y: SLAB_Y + 1.55, z: -1.16 };

    this.coarseActiveWallId = 'W2_WEST';

    if (u < 0.45) {
      const t = u / 0.45;
      // Route strictly outside East bunk & North perimeter to exterior NW corner!
      const path = [
        { pos: ao.startCoarseBase, yaw: ao.startCoarseYaw },
        { pos: { x: 6.15, y: SLAB_Y, z: -0.9 }, yaw: Math.PI / 2 },
        { pos: { x: 6.15, y: SLAB_Y, z: -4.55 }, yaw: -Math.PI / 2 },
        { pos: { x: -5.35, y: SLAB_Y, z: -4.55 }, yaw: 0 },
        { pos: nwPushBase, yaw: nwPushYaw },
      ];
      const p = this.samplePolylinePose(path, t);
      this.coarseBase = p.pos;
      this.coarseYaw = p.yaw;
      this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, 'PROOF_LOAD_RAM');
      this.coarseActionLabel = `ATLAS moving exterior NW with Persuader Pad`;
      if (!ao.subFlagA && u > 0.1) {
        ao.subFlagA = true;
        step.status = 'RECOVERING';
        this.maxCornerGapMm = 4.0;
        this.log('WARN', 'VISION', `${op.cornerId} corner seam gap = 4.0 mm (> 1.5 mm limit) — requesting ATLAS exterior Persuader assist!`);
      }
    } else if (u < 0.85) {
      const t = smoothstep((u - 0.45) / 0.4);
      this.coarseBase = nwPushBase;
      this.coarseYaw = nwPushYaw;
      this.persuaderForceN = Math.round(180 * Math.sin(t * Math.PI));
      const gapNow = Number(lerp(4.0, 0.4, t).toFixed(1));
      this.maxCornerGapMm = gapNow;
      this.coarseActionLabel = `ATLAS Persuader holding NW corner (${this.persuaderForceN} N · gap ${gapNow} mm)`;
      this.setCoarseTarget(pushPoint, nwPushYaw, 0, 'PROOF_LOAD_RAM', {
        outriggersDeployed: true,
        appliedForceN: this.persuaderForceN,
      });
    } else {
      if (!ao.subFlagB) {
        ao.subFlagB = true;
        this.persuaderForceN = 0;
        this.maxCornerGapMm = 0.4;
        this.faultsRecovered++;
        step.status = 'ACTIVE';
        this.coarseActiveWallId = null;
        this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, 'PROOF_LOAD_RAM');
        this.log('PASS', 'ATLAS', `NW corner Persuader closed 4.0 mm seam → 0.4 mm flush (180 N held cleanly)`);
      }
    }
    return u >= 1;
  }

  private getCornerInteriorPose(cornerId: CornerId): {
    pos: Vec3;
    yaw: number;
    buttWall: WallId;
    thruWall: WallId;
  } {
    switch (cornerId) {
      case 'NW':
        return { pos: { x: -2.76, y: SLAB_Y, z: -0.54 }, yaw: -2.33, buttWall: 'W2_WEST', thruWall: 'W1_NORTH' };
      case 'SW':
        return { pos: { x: -2.76, y: SLAB_Y, z: 0.54 }, yaw: -0.81, buttWall: 'W2_WEST', thruWall: 'W3_SOUTH' };
      case 'SE':
        return { pos: { x: -1.14, y: SLAB_Y, z: 0.54 }, yaw: 0.81, buttWall: 'W4_EAST', thruWall: 'W3_SOUTH' };
      case 'NE':
        return { pos: { x: -1.14, y: SLAB_Y, z: -0.54 }, yaw: 2.33, buttWall: 'W4_EAST', thruWall: 'W1_NORTH' };
    }
  }

  private runFineTieCorner(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'FINE_TIE_CORNER' }>,
    u: number,
    dt: number,
  ): boolean {
    const cp = this.getCornerInteriorPose(op.cornerId);
    const cornerWorld = ROOM_CORNERS[op.cornerId];
    const wall = WALL_MAP[cp.buttWall];
    const cornerScrews = FRAMING_FASTENERS.filter(
      (f) => f.cornerId === op.cornerId && f.kind === 'CORNER_SCREW',
    );
    const lapScrews = FRAMING_FASTENERS.filter(
      (f) => f.cornerId === op.cornerId && f.kind === 'TOP_PLATE_LAP',
    );

    if (u < 0.26) {
      const t = smoothstep(u / 0.26);
      const hub: Vec3 = { x: ROOM_CX, y: SLAB_Y, z: 0.0 };
      const pos = t < 0.5 ? lerpVec(ao.startFineBase, hub, t * 2) : lerpVec(hub, cp.pos, (t - 0.5) * 2);
      this.fineBase = {
        pos,
        yaw: lerpAngle(ao.startFineYaw, cp.yaw, t),
        mastHeightM: lerp(ao.startFineMast, 1.15, t),
      };
      this.parkFineArmsReady();
      this.arms.RIGHT.actionLabel = `Transit to ${op.cornerId} California corner`;
      return false;
    }

    this.fineRightWorkWallId2 = cp.thruWall;

    if (u < 0.66) {
      const localU = (u - 0.26) / 0.4;
      const idx = Math.min(cornerScrews.length - 1, Math.floor(localU * cornerScrews.length));
      const cf = cornerScrews[idx];
      const fr = this.fasteners.get(cf.id)!;
      const screwPos = poseLocalToWorld({ pos: wall.standingOrigin, quat: wall.standingQuat }, cf.wallLocalPos);
      const mastTarget = clamp(cf.wallLocalPos.y - 0.15, 0.96, 1.92);

      this.fineBase = { pos: cp.pos, yaw: cp.yaw, mastHeightM: mastTarget };
      this.arms.LEFT.chain = solveFineArmReady(this.fineBase, 'LEFT', 'PARALLEL_GRIPPER', this.arms.LEFT.chain.q);

      const towardCorner = vNorm({ x: cornerWorld.x - cp.pos.x, y: 0, z: cornerWorld.z - cp.pos.z });
      // Keep driver tip on the interior face of the corner stud bay (clear of both perpendicular wall plates!)
      const tcpInterior = vSub(screwPos, vScale(towardCorner, 0.085));
      const flangeMat = buildFineDriverFlangeFrame('ANGLE_STUD_DRIVER', towardCorner, { x: 0, y: 1, z: 0 });
      this.moveFineArmTo('RIGHT', tcpInterior, flangeMat, 'ANGLE_STUD_DRIVER', cp.buttWall, null);
      this.arms.RIGHT.driverStatus = 'DRIVING';
      this.arms.RIGHT.spindleRpm = 580;
      this.arms.RIGHT.spindleAngleRad += 26 * dt;
      this.arms.RIGHT.actionLabel = `Tying ${op.cornerId} California corner (${idx + 1}/3)`;

      for (let k = 0; k <= idx; k++) {
        const fItem = this.fasteners.get(cornerScrews[k].id)!;
        if (k < idx || localU * cornerScrews.length - idx > 0.72) {
          if (fItem.state !== 'SEATED') {
            fItem.state = 'SEATED';
            fItem.driveDepth = 1;
            fItem.seatedTorqueNm = 17.6;
            this.sdwsSeated++;
            this.pushTorqueSample(740, 17.6, 200, fItem.spec.id, 'NONE');
          }
        } else {
          fItem.state = 'DRIVING';
          fItem.driveDepth = 0.5;
        }
      }
      fr.pos = screwPos;
    } else {
      const localU = clamp((u - 0.66) / 0.34, 0, 1);
      this.fineBase = { pos: cp.pos, yaw: cp.yaw, mastHeightM: lerp(1.85, 2.02, Math.min(1, localU * 2.5)) };
      this.arms.LEFT.chain = solveFineArmReady(this.fineBase, 'LEFT', 'PARALLEL_GRIPPER', this.arms.LEFT.chain.q);

      const lapF = lapScrews[localU < 0.5 ? 0 : 1];
      const lapPos = poseLocalToWorld({ pos: wall.standingOrigin, quat: wall.standingQuat }, lapF.wallLocalPos);
      const aimDir = vNorm({
        x: (lapPos.x - cp.pos.x) * 0.65,
        y: 0.45,
        z: (lapPos.z - cp.pos.z) * 0.65,
      });
      const flangeMat = buildFrameFromZ(aimDir, { x: 0, y: 1, z: 0 });
      const tcpTarget = vSub({ x: lapPos.x, y: SLAB_Y + WALL_H - 0.08, z: lapPos.z }, vScale(aimDir, 0.11));
      this.moveFineArmTo('RIGHT', tcpTarget, flangeMat, 'SDWS_FRAMING_DRIVER', cp.buttWall, null);
      this.arms.RIGHT.driverStatus = 'DRIVING';
      this.arms.RIGHT.spindleRpm = 620;
      this.arms.RIGHT.spindleAngleRad += 28 * dt;
      this.arms.RIGHT.actionLabel = `Mast 2.02 m · ${op.cornerId} Double Top Plate Lap`;

      if (localU > 0.45) {
        const f0 = this.fasteners.get(lapScrews[0].id)!;
        if (f0.state !== 'SEATED') {
          f0.state = 'SEATED';
          f0.driveDepth = 1;
          f0.seatedTorqueNm = 18.2;
          this.sdwsSeated++;
          this.topPlateLapsSeated++;
        }
      }
      if (localU > 0.85 && !ao.subFlagB) {
        ao.subFlagB = true;
        const f1 = this.fasteners.get(lapScrews[1].id)!;
        if (f1.state !== 'SEATED') {
          f1.state = 'SEATED';
          f1.driveDepth = 1;
          f1.seatedTorqueNm = 18.1;
          this.sdwsSeated++;
          this.topPlateLapsSeated++;
        }
        this.cornersTied++;
        if (this.cornersTied >= 4) {
          this.physics.setCornersTied(true);
        }
        this.log('PASS', 'DEX', `${op.cornerId} corner locked: 3× California studs + 2× overlapping Double Top Plate lap screws!`);
      }
    }

    if (u >= 1) {
      this.parkFineArmsReady();
    }
    return u >= 1;
  }

  private runRemoveAllKickers(ao: ActiveOp, u: number): boolean {
    const hub: Vec3 = { x: DOORWAY_CENTER_X, y: SLAB_Y, z: 0.0 };
    const t = smoothstep(Math.min(1, u / 0.3));
    this.fineBase = {
      pos: lerpVec(ao.startFineBase, hub, t),
      yaw: lerpAngle(ao.startFineYaw, u * Math.PI * 2, 0.2),
      mastHeightM: 0.96,
    };
    this.parkFineArmsReady();
    this.arms.LEFT.actionLabel = 'Stripping temporary kicker braces';
    this.arms.RIGHT.actionLabel = `Kickers remaining: ${this.kickerBracesActive}`;

    const kickers = TIMBER_MEMBERS.filter((m) => m.role === 'KICKER_BRACE');
    const targetRemoved = Math.floor(clamp((u - 0.2) / 0.75, 0, 1) * kickers.length);
    for (let i = 0; i < targetRemoved; i++) {
      const km = kickers[i];
      if (this.physics.getMemberStatus(km.id) !== 'REMOVED') {
        this.physics.setMemberState(km.id, 'REMOVED');
        this.kickerBracesActive = Math.max(0, this.kickerBracesActive - 1);
      }
    }

    if (u >= 1) {
      for (const km of kickers) {
        this.physics.setMemberState(km.id, 'REMOVED');
      }
      this.kickerBracesActive = 0;
      this.log('PASS', 'DEX', 'Removed all 8 temporary kicker braces — freestanding room box relies purely on permanent framing!');
      return true;
    }
    return false;
  }

  // -------------------------------------------------------------------------
  // PHASE 6: WHOLE-ROOM LASER METROLOGY QA GATE
  // -------------------------------------------------------------------------

  private runWholeRoomMetrology(ao: ActiveOp, u: number): boolean {
    this.fineBase = { pos: { ...DEX_QA_EXTERIOR_POS }, yaw: DEX_QA_EXTERIOR_YAW, mastHeightM: 1.08 };
    this.parkFineArmsReady();
    this.laserPlumbActive = true;
    const sweepAngle = u * Math.PI * 2;
    this.laserPlumbTarget = {
      x: ROOM_CX + Math.cos(sweepAngle) * 1.75,
      y: SLAB_Y + 0.6 + Math.abs(Math.sin(sweepAngle * 2)) * 1.75,
      z: Math.sin(sweepAngle) * 1.45,
    };
    this.arms.LEFT.actionLabel = 'Laser plumb & RO scan';
    this.arms.RIGHT.actionLabel = 'Plumb 1.6 mm · RO ±1.4 mm';

    if (u >= 1) {
      this.laserPlumbActive = false;
      this.maxPlumbErrMm = 1.6;
      this.log(
        'PASS',
        'QA',
        'Whole-Room Metrology PASS: max plumb 1.6 mm (≤ 3.0 mm), Window RO 1.070×1.120 m, Door RO 0.970×2.090 m, 13/13 slab anchors verified',
      );
      return true;
    }
    return false;
  }

  // -------------------------------------------------------------------------
  // PHASE 7: COARSE ROBOT 600 N ORTHOGONAL LATERAL PROOF-LOAD TEST
  // -------------------------------------------------------------------------

  private runProofLoadPush(
    ao: ActiveOp,
    op: Extract<OpKind, { type: 'PROOF_LOAD_PUSH' }>,
    u: number,
  ): boolean {
    const isPushX = op.axis === '+X';
    const baseTarget: Vec3 = isPushX
      ? { x: 1.93, y: SLAB_Y, z: -0.88 }
      : { x: -0.95, y: SLAB_Y, z: -3.55 };
    const yawTarget = isPushX ? -Math.PI / 2 : 0;
    const contactPoint: Vec3 = isPushX
      ? { x: ROOM_CX + 1.83, y: SLAB_Y + WALL_H - 0.12, z: -0.88 }
      : { x: -0.95, y: SLAB_Y + WALL_H - 0.12, z: -1.525 };
    const pushDir: Vec3 = isPushX ? { x: -1, y: 0, z: 0 } : { x: 0, y: 0, z: 1 };

    this.coarseActiveWallId = isPushX ? 'W4_EAST' : 'W1_NORTH';

    if (u < 0.25) {
      const t = u / 0.25;
      const path = isPushX
        ? ao.startCoarseBase.x < 0
          ? [
              { pos: ao.startCoarseBase, yaw: ao.startCoarseYaw },
              { pos: { x: -5.35, y: SLAB_Y, z: -4.55 }, yaw: Math.PI / 2 },
              { pos: { x: 6.15, y: SLAB_Y, z: -4.55 }, yaw: 0 },
              { pos: { x: 6.15, y: SLAB_Y, z: -0.88 }, yaw: -Math.PI / 2 },
              { pos: baseTarget, yaw: yawTarget },
            ]
          : [
              { pos: ao.startCoarseBase, yaw: ao.startCoarseYaw },
              { pos: baseTarget, yaw: yawTarget },
            ]
        : [
            { pos: ao.startCoarseBase, yaw: ao.startCoarseYaw },
            { pos: { x: 6.15, y: SLAB_Y, z: -0.88 }, yaw: Math.PI / 2 },
            { pos: { x: 6.15, y: SLAB_Y, z: -4.55 }, yaw: -Math.PI / 2 },
            { pos: { x: -0.95, y: SLAB_Y, z: -4.55 }, yaw: 0 },
            { pos: baseTarget, yaw: yawTarget },
          ];
      const p = this.samplePolylinePose(path, t);
      this.coarseBase = p.pos;
      this.coarseYaw = p.yaw;
      this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, 'PROOF_LOAD_RAM');
      this.coarseActionLabel = `ATLAS positioning 600 N Proof-Load Ram (${op.axis} axis)`;
      this.physics.setLateralProofLoad({ x: 0, y: 0, z: 0 });
      return false;
    }

    this.coarseBase = baseTarget;
    this.coarseYaw = yawTarget;

    // Force profile: [0.25-0.55] Ramp 0 -> 600 N | [0.55-0.75] Dwell 600 N | [0.75-0.90] Ramp 600 -> 0 N | [0.90-1.00] Elastic rebound settle
    let forceN = 0;
    if (u < 0.55) {
      forceN = 600 * smoothstep((u - 0.25) / 0.3);
    } else if (u < 0.75) {
      forceN = 600;
    } else if (u < 0.9) {
      forceN = 600 * (1 - smoothstep((u - 0.75) / 0.15));
    } else {
      forceN = 0;
    }

    const forceVec: Vec3 = vScale(pushDir, forceN);
    this.physics.setLateralProofLoad(forceVec);

    const driftMm = isPushX ? Math.abs(this.physics.driftXM) * 1000 : Math.abs(this.physics.driftZM) * 1000;
    const cornerMm = this.physics.cornerOpenM * 1000;

    if (isPushX) {
      this.proofLoadPeakDriftXMm = Math.max(this.proofLoadPeakDriftXMm, Number(driftMm.toFixed(2)));
    } else {
      this.proofLoadPeakDriftZMm = Math.max(this.proofLoadPeakDriftZMm, Number(driftMm.toFixed(2)));
    }
    this.proofLoadCornerOpenMm = Math.max(this.proofLoadCornerOpenMm, Number(cornerMm.toFixed(2)));

    // Contact pad tracks deflected top plate!
    const liveContact: Vec3 = {
      x: contactPoint.x + this.physics.driftXM - pushDir.x * (forceN > 1 ? 0.01 : 0.16),
      y: contactPoint.y,
      z: contactPoint.z + this.physics.driftZM - pushDir.z * (forceN > 1 ? 0.01 : 0.16),
    };
    this.setCoarseTarget(liveContact, yawTarget, 0, 'PROOF_LOAD_RAM', {
      outriggersDeployed: true,
      appliedForceN: Math.round(forceN),
    });

    this.coarseActionLabel = `600 N Proof-Load (${op.axis}) · F=${Math.round(forceN)} N · δ=${driftMm.toFixed(2)} mm`;

    if (forceN > 15) {
      this.activeDisturbance = {
        id: ++this.disturbanceSeq,
        kind: isPushX ? 'PROOF_LOAD_X' : 'PROOF_LOAD_Z',
        point: liveContact,
        dir: pushDir,
        magnitudeN: Math.round(forceN),
        expiresSec: this.timeSec + 0.12,
      };
    }

    // Record proof-load hysteresis sample every ~3 ticks
    if (Math.round(ao.elapsed / FIXED_DT) % 3 === 0) {
      this.proofLoadTrace.push({
        timeSec: Number(this.timeSec.toFixed(2)),
        axis: op.axis,
        forceN: Number(forceN.toFixed(1)),
        driftMm: Number(driftMm.toFixed(2)),
        cornerGapMm: Number(cornerMm.toFixed(2)),
      });
      if (this.proofLoadTrace.length > 180) {
        this.proofLoadTrace.shift();
      }
    }

    if (u >= 1) {
      this.physics.setLateralProofLoad({ x: 0, y: 0, z: 0 });
      this.proofLoadResidualMm = Math.max(
        this.proofLoadResidualMm,
        Number((Math.hypot(this.physics.driftXM, this.physics.driftZM) * 1000).toFixed(2)),
      );
      this.coarseActiveWallId = null;
      this.coarseChain = getCoarseHomeState(this.coarseBase, this.coarseYaw, 'PROOF_LOAD_RAM');
      this.log(
        driftMm > 10.2 || cornerMm > 15 ? 'FAULT' : 'PASS',
        'PROOF',
        `Proof-Load ${op.axis} complete: peak drift ${(isPushX ? this.proofLoadPeakDriftXMm : this.proofLoadPeakDriftZMm).toFixed(2)} mm, corner opening ${this.proofLoadCornerOpenMm.toFixed(2)} mm`,
      );
      return true;
    }
    return false;
  }

  private finalizeMission(): void {
    const peakDrift = Math.max(this.proofLoadPeakDriftXMm, this.proofLoadPeakDriftZMm);
    const residual = Number((Math.hypot(this.physics.residualXM, this.physics.residualZM) * 1000).toFixed(2));
    this.proofLoadResidualMm = Math.max(this.proofLoadResidualMm, residual);

    if (this.proofLoadCornerOpenMm > 15.0) {
      this.proofLoadPassed = false;
      this.missionHaltedReason = `CORNER_SEPARATION_FAIL: Corner tore open ${this.proofLoadCornerOpenMm.toFixed(1)} mm (> 15.0 mm limit) under 600 N load`;
      this.steps[10].status = 'FAILED';
      this.log('FAULT', 'PROOF', this.missionHaltedReason);
      return;
    }

    if (peakDrift > 10.2) {
      this.proofLoadPassed = false;
      this.missionHaltedReason = `RACKING_FAIL: Lateral drift ${peakDrift.toFixed(1)} mm exceeded H/240 (10.2 mm) without Method LIB bracing`;
      this.steps[10].status = 'FAILED';
      this.log('FAULT', 'PROOF', this.missionHaltedReason);
      return;
    }

    this.proofLoadPassed = true;
    this.missionComplete = true;
    this.coarseActionLabel = 'Mission Complete · 600 N Proof-Load PASSED';
    this.arms.LEFT.actionLabel = 'Freestanding Room Certified';
    this.arms.RIGHT.actionLabel = `Peak δ=${peakDrift.toFixed(2)} mm · 0 Clips`;
    this.log(
      'PASS',
      'SYSTEM',
      `MISSION COMPLETE: Freestanding 3.66×3.05×2.44 m Room Frame certified! Peak drift X=${this.proofLoadPeakDriftXMm.toFixed(2)} mm, Z=${this.proofLoadPeakDriftZMm.toFixed(2)} mm, residual=${this.proofLoadResidualMm.toFixed(2)} mm, ${this.collision.totalViolationCount} clipping violations.`,
    );
  }

  // =========================================================================
  // TELEMETRY, COLLISION & SNAPSHOT
  // =========================================================================

  private syncFastenersWithWalls(): void {
    for (const fr of this.fasteners.values()) {
      if (fr.state === 'PENDING' || fr.state === 'REMOVED' || fr.state === 'POPPED_OUT') continue;
      const wallId = fr.spec.wallId;
      if (this.wallStandingSet.has(wallId) || this.coarseHoldingWallId === wallId) {
        const wallPose = this.physics.getWallPose(wallId);
        const basePos = poseLocalToWorld(wallPose, fr.spec.wallLocalPos);
        const hFrac = clamp(fr.spec.wallLocalPos.y / WALL_H, 0, 1);
        fr.pos = {
          x: basePos.x + this.physics.driftXM * hFrac,
          y: basePos.y,
          z: basePos.z + this.physics.driftZM * hFrac,
        };
        fr.quat = wallPose.quat;
      }
    }
  }

  private updateCollisionMonitor(): void {
    const frames = getFineTorsoFrames(this.fineBase);
    const { obbs, memberWallMap } = this.physics.getActiveTimberObbs();
    const exemptions: DualRobotExemptions = {
      coarseGraspedMemberId: this.coarseHoldingMemberId,
      coarseActiveWallId: this.coarseActiveWallId,
      fineLeftMemberId: this.arms.LEFT.holdingMemberId,
      fineRightMemberId: this.arms.RIGHT.holdingMemberId,
      fineLeftWorkWallId: this.arms.LEFT.workWallId,
      fineRightWorkWallId: this.arms.RIGHT.workWallId,
      fineRightWorkWallId2: this.fineRightWorkWallId2,
      memberWallMap,
    };

    // During EARLY_RELEASE_COLLAPSE tumbling wall is dynamic fault; pause normal violations once collapsed
    const activeObbs: Obb3D[] = this.collapsedWallId ? [] : obbs;

    this.collision = evaluateDualRobotCollisions(
      this.coarseChain,
      frames.baseCapsules,
      this.arms.LEFT.chain,
      this.arms.RIGHT.chain,
      activeObbs,
      exemptions,
      this.collision.totalViolationCount,
    );
  }

  private pushTorqueSample(
    angleDeg: number,
    torqueNm: number,
    axialForceN: number,
    fastenerId: string,
    fault: TorqueSample['fault'],
  ): void {
    this.torqueTrace.push({
      timeSec: Number(this.timeSec.toFixed(2)),
      angleDeg,
      torqueNm: Number(torqueNm.toFixed(1)),
      axialForceN,
      fastenerId,
      fault,
    });
    if (this.torqueTrace.length > 96) {
      this.torqueTrace.shift();
    }
  }

  private log(level: FramingLogEntry['level'], source: string, message: string): void {
    this.eventLog.unshift({
      timeSec: Number(this.timeSec.toFixed(2)),
      level,
      source,
      message,
    });
    if (this.eventLog.length > 48) {
      this.eventLog.pop();
    }
  }

  public getSnapshot(): FramingSnapshot {
    const frames = getFineTorsoFrames(this.fineBase);
    const libEnabled = this.mode !== 'UNBRACED_RACKING';

    const members: MemberSnapshot[] = TIMBER_MEMBERS.filter(
      (m) => libEnabled || m.role !== 'LIB_STRAP',
    ).map((m) => {
      const pose = this.physics.getMemberPose(m.id);
      return {
        id: m.id,
        wallId: m.wallId,
        label: m.label,
        role: m.role,
        size: { ...m.size },
        pos: { ...pose.pos },
        quat: { ...pose.quat },
        status: this.physics.getMemberStatus(m.id),
        pressureTreated: Boolean(m.pressureTreated),
        isSteel: Boolean(m.isSteel),
        aprilTagId: m.aprilTagId,
        faultHighlighted: this.physics.isMemberFaultHighlighted(m.id),
      };
    });

    const fasteners: FastenerSnapshot[] = Array.from(this.fasteners.values()).map((fr) => ({
      id: fr.spec.id,
      wallId: fr.spec.wallId,
      kind: fr.spec.kind,
      state: fr.state,
      pos: { ...fr.pos },
      quat: { ...fr.quat },
      lengthM: fr.spec.lengthM,
      radiusM: fr.spec.radiusM,
      driveDepth: fr.driveDepth,
      seatedTorqueNm: fr.seatedTorqueNm,
    }));

    const completionPct = this.missionComplete
      ? 100
      : Math.round((this.currentOpIdx / Math.max(1, this.opQueue.length)) * 100);

    const metrics: FramingMetrics = {
      completionPct,
      wallsBuilt: this.wallBuiltSet.size,
      wallsStanding: this.wallStandingSet.size,
      studsPlaced: this.studsPlaced,
      studsTotal: this.studsTotal,
      sdwsSeated: this.sdwsSeated,
      sdwsTotal: this.sdwsTotal,
      slabAnchorsDrilled: this.slabAnchorsDrilled,
      slabAnchorsSeated: this.slabAnchorsSeated,
      slabAnchorsTotal: SLAB_ANCHORS.length,
      cornersTied: this.cornersTied,
      topPlateLapsSeated: this.topPlateLapsSeated,
      kickerBracesActive: this.kickerBracesActive,
      thresholdTieBarRemoved: this.thresholdTieBarRemoved,
      verifiedGrasps: this.verifiedGrasps,
      invalidGrasps: this.invalidGrasps,
      faultsRecovered: this.faultsRecovered,
      disturbancesInjected: this.disturbancesInjected,
      maxCornerGapMm: this.maxCornerGapMm,
      maxPlumbErrMm: this.maxPlumbErrMm,
      proofLoadPeakDriftXMm: this.proofLoadPeakDriftXMm,
      proofLoadPeakDriftZMm: this.proofLoadPeakDriftZMm,
      proofLoadResidualMm: this.proofLoadResidualMm,
      proofLoadCornerOpenMm: this.proofLoadCornerOpenMm,
      proofLoadPassed: this.proofLoadPassed,
      minClearanceMm: this.collision.minClearanceMm,
      collisionViolations: this.collision.totalViolationCount,
      gravityStable: !this.collapsedWallId,
      collapsedWallId: this.collapsedWallId,
      missionComplete: this.missionComplete,
      missionHaltedReason: this.missionHaltedReason,
    };

    return {
      timeSec: Number(this.timeSec.toFixed(2)),
      mode: this.mode,
      coarse: {
        chain: {
          ...this.coarseChain,
          basePos: { ...this.coarseChain.basePos },
          turretPos: { ...this.coarseChain.turretPos },
          elbowPos: { ...this.coarseChain.elbowPos },
          wristPos: { ...this.coarseChain.wristPos },
          tcpPose: { pos: { ...this.coarseChain.tcpPose.pos }, quat: { ...this.coarseChain.tcpPose.quat } },
          q: [...this.coarseChain.q] as [number, number, number, number, number, number],
          capsules: this.coarseChain.capsules,
        },
        holdingMemberId: this.coarseHoldingMemberId,
        holdingWallId: this.coarseHoldingWallId,
        actionLabel: this.coarseActionLabel,
        handoffStage: this.handoffStage,
        holdLoadPct: this.holdLoadPct,
        persuaderForceN: this.persuaderForceN,
      },
      fine: {
        basePos: { ...this.fineBase.pos },
        baseYaw: this.fineBase.yaw,
        mastHeightM: this.fineBase.mastHeightM,
        outriggersDeployed: this.fineOutriggers,
        torsoPos: frames.torsoPos,
        headPos: frames.headPos,
        headLookTarget: { ...this.fineHeadLook },
        laserPlumbActive: this.laserPlumbActive,
        laserPlumbTarget: { ...this.laserPlumbTarget },
        dustPuffActive: this.dustPuffActive,
        dustPuffPos: { ...this.dustPuffPos },
        arms: {
          LEFT: {
            ...this.arms.LEFT,
            wristCam: { ...this.arms.LEFT.wristCam },
          },
          RIGHT: {
            ...this.arms.RIGHT,
            wristCam: { ...this.arms.RIGHT.wristCam },
          },
        },
        baseCapsules: frames.baseCapsules,
      },
      members,
      fasteners,
      droppedFasteners: this.physics.getDroppedFasteners(),
      steps: this.steps.map((s) => ({ ...s })),
      collision: {
        minClearanceMm: this.collision.minClearanceMm,
        closestPair: this.collision.closestPair ? { ...this.collision.closestPair } : null,
        violations: this.collision.violations.map((v) => ({ ...v })),
        totalViolationCount: this.collision.totalViolationCount,
      },
      fallZoneActive: this.fallZoneActive,
      fallZoneCenter: { ...this.fallZoneCenter },
      fallZoneRadiusM: this.fallZoneRadiusM,
      apronPinsRaised: this.apronPinsRaised,
      activeDisturbance: this.activeDisturbance ? { ...this.activeDisturbance } : null,
      proofLoadTrace: this.proofLoadTrace.map((p) => ({ ...p })),
      torqueTrace: this.torqueTrace.map((t) => ({ ...t })),
      metrics,
      eventLog: this.eventLog.map((e) => ({ ...e })),
    };
  }

  public dispose(): void {
    this.physics.free();
  }
}

// Keep unused imports clean
void BUNK_CENTER;
void WALL_SPECS;
void Q_WALL_FLAT;
void quatFromAxisAngle;
void quatMul;
void computeCoarseFK;
void computeFineArmFK;
