export type FramingSimMode =
  | 'FULL_RECOVERY'
  | 'NOMINAL'
  | 'UNBRACED_RACKING'
  | 'UNTIED_CORNERS'
  | 'EARLY_RELEASE_COLLAPSE';

export type WallId = 'W1_NORTH' | 'W2_WEST' | 'W3_SOUTH' | 'W4_EAST';

export type CornerId = 'NW' | 'SW' | 'SE' | 'NE';

export type ArmId = 'LEFT' | 'RIGHT';

export type CoarseToolId = 'BEAM_GRAPPLE' | 'WALL_SPREADER' | 'PROOF_LOAD_RAM';

export type FineToolId =
  | 'PARALLEL_GRIPPER'
  | 'SDWS_FRAMING_DRIVER'
  | 'ANGLE_STUD_DRIVER'
  | 'ANCHOR_DRILL_DRIVER';

export type MemberRole =
  | 'BOTTOM_PLATE'
  | 'TOP_PLATE_LOWER'
  | 'TOP_PLATE_UPPER'
  | 'FIELD_STUD'
  | 'END_STUD'
  | 'CORNER_BACKER'
  | 'KING_STUD'
  | 'JACK_STUD'
  | 'HEADER'
  | 'ROUGH_SILL'
  | 'UPPER_CRIPPLE'
  | 'LOWER_CRIPPLE'
  | 'THRESHOLD_BAR'
  | 'LIB_STRAP'
  | 'KICKER_BRACE';

export type MemberStatus =
  | 'STAGED'
  | 'CARRIED_COARSE'
  | 'CARRIED_FINE'
  | 'APRON_PLACED'
  | 'APRON_FASTENED'
  | 'LIFTING'
  | 'STANDING'
  | 'REMOVED'
  | 'COLLAPSED';

export type FastenerKind =
  | 'SDWS_STUD'
  | 'SDWS_OPENING'
  | 'SDWS_LIB'
  | 'SLAB_ANCHOR'
  | 'CORNER_SCREW'
  | 'TOP_PLATE_LAP'
  | 'TIE_BAR_BOLT';

export type FastenerState =
  | 'PENDING'
  | 'DRILLING'
  | 'DRIVING'
  | 'SEATED'
  | 'POPPED_OUT'
  | 'REMOVED';

export type HandoffStage =
  | 'IDLE'
  | 'ACTIVE_SUPPORT'
  | 'COMPLIANT_ENGAGE'
  | 'GRADUAL_TRANSFER'
  | 'RE_ENGAGE_FAULT'
  | 'VERIFIED_RELEASE';

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export interface Quat {
  x: number;
  y: number;
  z: number;
  w: number;
}

export interface Pose3D {
  pos: Vec3;
  quat: Quat;
}

export interface Capsule3D {
  id: string;
  owner: 'ATLAS' | 'DEX_BASE' | 'DEX_L' | 'DEX_R';
  a: Vec3;
  b: Vec3;
  radius: number;
}

export interface Obb3D {
  id: string;
  owner: 'WORLD' | 'TIMBER';
  center: Vec3;
  halfExtents: Vec3;
  quat: Quat;
}

export interface TimberMemberSpec {
  id: string;
  wallId: WallId;
  label: string;
  role: MemberRole;
  /** Local dimensions [u length, v height, w depth] in wall-local frame */
  size: Vec3;
  /** Center position in wall-local coordinates (u along wall, v from slab top 0..2.44, w outward normal) */
  wallLocalPos: Vec3;
  /** Optional extra local rotation (e.g. 45° diagonal LIB strap or kicker brace) */
  wallLocalQuat: Quat;
  /** Staging pose on JIS Timber Bunk before assembly */
  bunkPose: Pose3D;
  massKg: number;
  aprilTagId: number;
  /** Whether Coarse robot places this heavy element vs. Fine robot */
  handledBy: 'COARSE' | 'FINE';
  /** Requires 90° right-angle driver due to stud-bay/cripple clearance */
  requiresAngleDriver?: boolean;
  /** True for pressure-treated lumber resting on concrete */
  pressureTreated?: boolean;
  /** True for galvanized steel hardware (LIB strap, threshold bar, kicker brace) */
  isSteel?: boolean;
}

export interface SlabAnchorSpec {
  id: string;
  wallId: WallId;
  label: string;
  /** Offset along wall local u axis */
  wallLocalU: number;
  /** Standing world XZ coordinate on concrete slab */
  worldPos: Vec3;
  targetTorqueNm: number;
}

export interface WallSpec {
  id: WallId;
  label: string;
  shortLabel: string;
  lengthM: number;
  heightM: number;
  isThroughWall: boolean;
  hasWindow: boolean;
  hasDoor: boolean;
  /** Standing wall origin (u=0, v=0 at SLAB_Y, w=0 wall center) in world space */
  standingOrigin: Vec3;
  /** Standing orientation quaternion (local +u along wall, +v=+Y, +w=outward normal) */
  standingQuat: Quat;
  /** Flat assembly origin on the East Apron (local +u=+X, +v=-Z, +w=+Y) */
  apronOrigin: Vec3;
  apronQuat: Quat;
  /** True horizontal center-of-mass u-coordinate for balanced 2-point spreader clamp placement */
  comLocalU: number;
  /** Exact two spreader clamp u-coordinates straddling COM_x over full-height studs */
  spreaderClampU: [number, number];
  /** Coarse exterior park pose when setting & holding this wall */
  coarseSetBasePos: Vec3;
  coarseSetBaseYaw: number;
  /** Fine interior park poses while drilling/bolting slab anchors and locking kickers */
  fineBoltBasePos: Vec3;
  fineBoltBaseYaw: number;
  /** Rough opening bounds (if window or door) in wall-local (u, v) */
  roughOpening?: {
    kind: 'WINDOW' | 'DOOR';
    uMin: number;
    uMax: number;
    vMin: number;
    vMax: number;
  };
}

export interface FastenerSpec {
  id: string;
  wallId: WallId;
  memberId: string;
  kind: FastenerKind;
  label: string;
  /** Position in wall-local coordinates (for wall fasteners) or world coordinates (for corner/lap/anchor) */
  wallLocalPos: Vec3;
  /** Drive direction in wall-local frame */
  wallLocalAxis: Vec3;
  requiredTool: 'SDWS_FRAMING_DRIVER' | 'ANGLE_STUD_DRIVER' | 'ANCHOR_DRILL_DRIVER';
  targetTorqueNm: number;
  lengthM: number;
  radiusM: number;
  cornerId?: CornerId;
  anchorId?: string;
}

export interface CoarseChainState {
  basePos: Vec3;
  baseYaw: number;
  outriggersDeployed: boolean;
  /** [turretYaw, boomPitch, stickPitch, teleExtM, wristYaw, tiltAngleRad] */
  q: [number, number, number, number, number, number];
  activeTool: CoarseToolId;
  spreaderSpanM: number;
  turretPos: Vec3;
  elbowPos: Vec3;
  wristPos: Vec3;
  tcpPose: Pose3D;
  clampJawOpenM: number;
  appliedForceN: number;
  capsules: Capsule3D[];
}

export interface FineArmChainState {
  armId: ArmId;
  q: [number, number, number, number, number, number, number];
  swivelPsi: number;
  shoulderPos: Vec3;
  elbowPos: Vec3;
  wristPos: Vec3;
  flangePose: Pose3D;
  tcpPose: Pose3D;
  capsules: Capsule3D[];
}

export interface FineArmSnapshot {
  armId: ArmId;
  activeTool: FineToolId;
  jawGapM: number;
  spindleRpm: number;
  spindleAngleRad: number;
  driverStatus: 'OFF' | 'DRILLING' | 'DRIVING' | 'SEATED' | 'FAULT';
  holdingMemberId: string | null;
  actionLabel: string;
  chain: FineArmChainState;
  wristCam: {
    active: boolean;
    origin: Vec3;
    target: Vec3;
    status: 'IDLE' | 'SCANNING' | 'LOCKED' | 'FAULT';
    gapMm: number;
  };
}

export interface FineRobotSnapshot {
  basePos: Vec3;
  baseYaw: number;
  mastHeightM: number;
  outriggersDeployed: boolean;
  torsoPos: Vec3;
  headPos: Vec3;
  headLookTarget: Vec3;
  laserPlumbActive: boolean;
  laserPlumbTarget: Vec3;
  dustPuffActive: boolean;
  dustPuffPos: Vec3;
  arms: {
    LEFT: FineArmSnapshot;
    RIGHT: FineArmSnapshot;
  };
  baseCapsules: Capsule3D[];
}

export interface CoarseRobotSnapshot {
  chain: CoarseChainState;
  holdingMemberId: string | null;
  holdingWallId: WallId | null;
  actionLabel: string;
  handoffStage: HandoffStage;
  holdLoadPct: number;
  persuaderForceN: number;
}

export interface MemberSnapshot {
  id: string;
  wallId: WallId;
  label: string;
  role: MemberRole;
  size: Vec3;
  pos: Vec3;
  quat: Quat;
  status: MemberStatus;
  pressureTreated: boolean;
  isSteel: boolean;
  aprilTagId: number;
  faultHighlighted: boolean;
}

export interface FastenerSnapshot {
  id: string;
  wallId: WallId;
  kind: FastenerKind;
  state: FastenerState;
  pos: Vec3;
  quat: Quat;
  lengthM: number;
  radiusM: number;
  driveDepth: number;
  seatedTorqueNm: number;
}

export interface DroppedFastenerSnapshot {
  id: string;
  sourceId: string;
  pos: Vec3;
  quat: Quat;
  lengthM: number;
  radiusM: number;
}

export interface ProofLoadSample {
  timeSec: number;
  axis: '+X' | '+Z';
  forceN: number;
  driftMm: number;
  cornerGapMm: number;
}

export interface TorqueSample {
  timeSec: number;
  angleDeg: number;
  torqueNm: number;
  axialForceN: number;
  fastenerId: string;
  fault: 'NONE' | 'CAM_OUT' | 'POP_OUT' | 'ANCHOR_SLIP';
}

export interface CollisionPair {
  aId: string;
  bId: string;
  clearanceMm: number;
  point: Vec3;
}

export interface CollisionReport {
  minClearanceMm: number;
  closestPair: CollisionPair | null;
  violations: CollisionPair[];
  totalViolationCount: number;
}

export interface FramingStepSnapshot {
  id: string;
  phase: 'W1' | 'W2' | 'W3' | 'W4' | 'TIE_IN' | 'QA' | 'PROOF_LOAD';
  label: string;
  detail: string;
  status: 'PENDING' | 'ACTIVE' | 'DONE' | 'RECOVERING' | 'FAILED';
  progress: number;
}

export interface FramingLogEntry {
  timeSec: number;
  level: 'INFO' | 'PLAN' | 'VISION' | 'PASS' | 'WARN' | 'FAULT';
  source: string;
  message: string;
}

export interface DisturbanceVisual {
  id: number;
  kind: 'PROOF_LOAD_X' | 'PROOF_LOAD_Z' | 'MANUAL_SHOVE' | 'STUD_NUDGE' | 'ANCHOR_SLIP' | 'SCREW_POP';
  point: Vec3;
  dir: Vec3;
  magnitudeN: number;
  expiresSec: number;
}

export interface CameraPreset {
  id: string;
  label: string;
  pos: Vec3;
  target: Vec3;
}

export interface FramingMetrics {
  completionPct: number;
  wallsBuilt: number;
  wallsStanding: number;
  studsPlaced: number;
  studsTotal: number;
  sdwsSeated: number;
  sdwsTotal: number;
  slabAnchorsDrilled: number;
  slabAnchorsSeated: number;
  slabAnchorsTotal: number;
  cornersTied: number;
  topPlateLapsSeated: number;
  kickerBracesActive: number;
  thresholdTieBarRemoved: boolean;
  verifiedGrasps: number;
  invalidGrasps: number;
  faultsRecovered: number;
  disturbancesInjected: number;
  maxCornerGapMm: number;
  maxPlumbErrMm: number;
  proofLoadPeakDriftXMm: number;
  proofLoadPeakDriftZMm: number;
  proofLoadResidualMm: number;
  proofLoadCornerOpenMm: number;
  proofLoadPassed: boolean | null;
  minClearanceMm: number;
  collisionViolations: number;
  gravityStable: boolean;
  collapsedWallId: WallId | null;
  missionComplete: boolean;
  missionHaltedReason: string | null;
}

export interface FramingSnapshot {
  timeSec: number;
  mode: FramingSimMode;
  coarse: CoarseRobotSnapshot;
  fine: FineRobotSnapshot;
  members: MemberSnapshot[];
  fasteners: FastenerSnapshot[];
  droppedFasteners: DroppedFastenerSnapshot[];
  steps: FramingStepSnapshot[];
  collision: CollisionReport;
  fallZoneActive: boolean;
  fallZoneCenter: Vec3;
  fallZoneRadiusM: number;
  apronPinsRaised: boolean;
  activeDisturbance: DisturbanceVisual | null;
  proofLoadTrace: ProofLoadSample[];
  torqueTrace: TorqueSample[];
  metrics: FramingMetrics;
  eventLog: FramingLogEntry[];
}
