export type SimMode = 'FULL_RECOVERY' | 'NOMINAL' | 'NAIVE_COLLAPSE' | 'INLINE_BLOCKED';

export type ArmId = 'LEFT' | 'RIGHT';

export type ToolId = 'PARALLEL_GRIPPER' | 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER';

export type PanelId = 'base' | 'side_l' | 'side_r' | 'shelf' | 'top' | 'back';

export type ScrewId =
  | 'S01'
  | 'S02'
  | 'S03'
  | 'S04'
  | 'S05'
  | 'S06'
  | 'S07'
  | 'S08'
  | 'S09'
  | 'S10'
  | 'S11'
  | 'S12'
  | 'S13'
  | 'S14'
  | 'S15'
  | 'S16';

export type FastenerFaultType = 'NONE' | 'SCREW_POP_OUT' | 'CAM_OUT';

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

/** 3D bounding capsule from point a to point b with radius r */
export interface Capsule3D {
  id: string;
  owner: string;
  a: Vec3;
  b: Vec3;
  radius: number;
}

/** Oriented bounding box in world space */
export interface Obb3D {
  id: string;
  owner: string;
  center: Vec3;
  /** Half-extents along local X, Y, Z axes */
  halfExtents: Vec3;
  /** Orthonormal local-to-world rotation quaternion */
  quat: Quat;
}

/**
 * Standardized DFAA (Design for Automated Assembly / Constructability) Grasp Feature
 * machined directly into flat-pack panels so parallel 2-finger grippers ALWAYS make
 * genuine bilateral mechanical contact (never pinching empty air on flat slabs!).
 */
export interface DfaaGraspFeature {
  id: string;
  kind: 'POCKET_RIB' | 'EDGE_STRADDLE';
  /** Surface crest center in panel local coordinates */
  localPos: Vec3;
  /** Outward surface normal (gripper approaches along -localNormal) */
  localNormal: Vec3;
  /** Axis along which the two parallel gripper jaws squeeze the rib or panel edge */
  localPinchAxis: Vec3;
  /** Exact thickness gripped between orange jaw pads (0.016m CNC bridge rib or 0.020m board edge) */
  ribWidthM: number;
  /** Depth jaws insert past the surface crest into flanking finger pockets or over board edge */
  insertDepthM: number;
}

export interface PanelSpec {
  id: PanelId;
  label: string;
  /** Dimensions [width X, height Y, depth Z] in panel's own local frame */
  size: Vec3;
  massKg: number;
  /** Initial pose sitting on the staging rack before assembly starts */
  stagingPose: Pose3D;
  /** Final installed pose in finished upright cabinet at workbench center */
  finalPose: Pose3D;
  /** AprilTag ID printed on panel for wrist-cam localization */
  aprilTagId: number;
  /** Subassembly label */
  subassembly: 'SUB_A' | 'SUB_B' | 'CARCASS';
  /** Engineered DFAA grasp features on this panel */
  graspFeatures: DfaaGraspFeature[];
}

export interface BracketSpec {
  id: string;
  label: string;
  /** Attached to this panel (moves rigidly with it) */
  hostPanelId: PanelId;
  /** Center offset in hostPanel local frame */
  localPos: Vec3;
  /** Bracket dimensions [x, y, z] */
  size: Vec3;
}

export interface ScrewSpec {
  id: ScrewId;
  label: string;
  /** Panel through which the screw head enters */
  entryPanelId: PanelId;
  /** Panel into which the screw threads */
  targetPanelId: PanelId;
  /** Screw head entry point in entryPanel local frame */
  entryLocalPos: Vec3;
  /** Unit drive direction (from head toward tip) in entryPanel local frame */
  entryLocalAxis: Vec3;
  /** Screw length in meters */
  lengthM: number;
  /** Shaft radius in meters */
  radiusM: number;
  /** Required EOAT tool based on local clearance geometry */
  requiredTool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER';
  /** Target final seating torque in N*m */
  targetTorqueNm: number;
  /** Assembly phase name */
  phase: 'SUB_B' | 'SUB_A' | 'MARRIAGE' | 'INTERIOR_CORNER' | 'BACK_PANEL';
  /** True when an overhead camera cannot see this hole (requires wrist-cam line of sight) */
  overheadOccluded: boolean;
  /** Optional fault scripted for FULL_RECOVERY mode */
  scriptedFault?: FastenerFaultType;
}

export interface ToolbeltSlotSpec {
  id: string;
  toolId: ToolId | 'SCREW_MAGAZINE';
  label: string;
  /** World pose where the tool docks on the waist toolbelt */
  dockPos: Vec3;
  /** Which arm owns this slot ('BOTH' for shared drivers/magazine) */
  owner: ArmId | 'BOTH';
}

export interface ArmChainState {
  armId: ArmId;
  /** 7 joint angles in radians */
  q: [number, number, number, number, number, number, number];
  /** Current elbow swivel angle in radians */
  swivelPsi: number;
  shoulderPos: Vec3;
  elbowPos: Vec3;
  wristPos: Vec3;
  flangePose: Pose3D;
  tcpPose: Pose3D;
  /** Exact collision capsules for upper arm, forearm, wrist, and mounted tool */
  capsules: Capsule3D[];
}

export interface ArmSnapshot {
  armId: ArmId;
  activeTool: ToolId;
  /** Clear inner gap between orange silicone jaw pads in meters (0.016m rib / 0.020m edge / 0.048m open) */
  jawGapM: number;
  /** Normalized 0..1 opening for legacy compatibility */
  gripperOpen: number;
  /** Active DFAA grasp feature ID when clamped (null when free) */
  engagedFeatureId: string | null;
  /** Power driver spindle angle (rad) & RPM */
  spindleAngleRad: number;
  spindleRpm: number;
  /** Driver collar LED status */
  driverStatus: 'OFF' | 'READY' | 'DRIVING' | 'SEATED' | 'FAULT';
  /** Screw currently held magnetically on bit tip (if any) */
  loadedScrewId: ScrewId | null;
  /** Panel IDs currently gripped rigidly by this arm */
  holdingPanelIds: PanelId[];
  /** Human-readable current arm action */
  actionLabel: string;
  /** Full 7-DOF kinematic chain & world poses */
  chain: ArmChainState;
  /** Wrist-mounted RGB-D camera state */
  wristCam: WristCamState;
}

export interface WristCamState {
  active: boolean;
  origin: Vec3;
  target: Vec3;
  status: 'IDLE' | 'SCANNING' | 'LOCKED' | 'OCCLUDED' | 'SEAM_FAULT';
  /** Measured localization residual or seam gap in mm */
  errorMm: number;
  occludedBy: string | null;
}

export interface HeadCamState {
  active: boolean;
  origin: Vec3;
  target: Vec3;
  status: 'IDLE' | 'INSPECTING' | 'VERIFIED' | 'SEAM_FAULT';
  label: string;
}

export interface SeamCheckResult {
  id: string;
  panelA: PanelId;
  panelB: PanelId;
  gapMm: number;
  passed: boolean;
  method: 'ROTATE_TO_HEAD_CAM' | 'EDGE_ON_WRIST_CAM' | 'PRE_FASTEN_INTERLOCK';
  timeSec: number;
}

export interface PanelSnapshot {
  id: PanelId;
  label: string;
  size: Vec3;
  pos: Vec3;
  quat: Quat;
  aprilTagId: number;
  subassembly: 'SUB_A' | 'SUB_B' | 'CARCASS';
  /** Physical state: resting on staging, carried, held, fastened, or collapsed */
  status: 'STAGED' | 'HELD' | 'PLACED_UNFASTENED' | 'SUBASSEMBLY' | 'FASTENED' | 'COLLAPSED';
  /** Tilt error relative to intended pose (deg) */
  tiltDeg: number;
  /** Highlighted when part of a collision/collapse ablation */
  faultHighlighted: boolean;
}

export type ScrewRuntimeState =
  | 'MAGAZINE'
  | 'ON_BIT'
  | 'ENGAGING'
  | 'DRIVING'
  | 'SEATED'
  | 'POPPED_OUT';

export interface ScrewSnapshot {
  id: ScrewId;
  entryPanelId: PanelId;
  targetPanelId: PanelId;
  state: ScrewRuntimeState;
  /** 0 = tip at surface, 1 = driven fully flush */
  driveDepth: number;
  pos: Vec3;
  quat: Quat;
  lengthM: number;
  radiusM: number;
  requiredTool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER';
  attempts: number;
  seatedTorqueNm: number;
  /** Live physical gap between entryPanel and targetPanel when seated (mm) */
  seamGapAtSeatMm: number;
}

export interface DroppedScrewSnapshot {
  id: string;
  sourceScrewId: ScrewId;
  pos: Vec3;
  quat: Quat;
  lengthM: number;
  radiusM: number;
}

export interface CollisionPair {
  aId: string;
  bId: string;
  /** Negative means penetration (clipping), positive means clearance */
  clearanceMm: number;
  point: Vec3;
}

export interface CollisionReport {
  /** Minimum clearance across all checked non-exempt arm/tool/panel/world pairs (mm) */
  minClearanceMm: number;
  closestPair: CollisionPair | null;
  /** Any pair with clearance < -2.0 mm (illegal clipping!) */
  violations: CollisionPair[];
  /** Cumulative illegal collision frames observed in this run */
  totalViolationCount: number;
}

export interface TorqueSample {
  timeSec: number;
  angleDeg: number;
  torqueNm: number;
  axialForceN: number;
  screwId: ScrewId;
  fault: FastenerFaultType;
}

export interface ToolAccessCheck {
  screwId: ScrewId;
  testedTool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER';
  feasible: boolean;
  clearanceMm: number;
  blockedBy: string | null;
  chosenTool: 'INLINE_DRIVER' | 'RIGHT_ANGLE_DRIVER';
}

export type StepStatus = 'PENDING' | 'ACTIVE' | 'DONE' | 'RECOVERING' | 'FAILED';

export interface AssemblyStepSnapshot {
  id: string;
  phase: 'SUB_B' | 'SUB_A' | 'MARRIAGE' | 'INTERIOR_CORNER' | 'BACK_PANEL' | 'VERIFY' | 'QA' | 'NAIVE';
  label: string;
  detail: string;
  status: StepStatus;
  progress: number;
}

export interface CellEventLog {
  timeSec: number;
  level: 'INFO' | 'PLAN' | 'VISION' | 'PASS' | 'WARN' | 'FAULT';
  source: string;
  message: string;
}

export interface CameraPreset {
  id: string;
  label: string;
  pos: Vec3;
  target: Vec3;
}

export interface DisturbanceVisual {
  id: number;
  kind:
    | 'STAGED_SCRAMBLE'
    | 'CARCASS_SHOVE'
    | 'HELD_IMPEDANCE'
    | 'SCREW_KNOCK'
    | 'FINISHED_CABINET_SHOVE';
  panelId: PanelId;
  point: Vec3;
  dir: Vec3;
  magnitudeN: number;
  timeSec: number;
  expiresSec: number;
}

export interface FlatpackMetrics {
  completionPct: number;
  screwsSeated: number;
  screwsTotal: number;
  toolSwaps: number;
  popOutsDetected: number;
  camOutsDetected: number;
  seamFaultsRecovered: number;
  retriesSucceeded: number;
  /** User-injected external disturbances & autonomous recoveries completed */
  disturbancesInjected: number;
  disturbancesRecovered: number;
  activeRapierJoints: number;
  minClearanceMm: number;
  minClearanceEverMm: number;
  collisionViolations: number;
  /** Verified bilateral DFAA grasps executed (and zero invalid air-pinches!) */
  verifiedGrasps: number;
  invalidGrasps: number;
  /** Post-subassembly multi-view verification passes passed */
  verificationsPassed: number;
  /** Worst measured mating-seam gap across all seated joints (mm) */
  maxSeatedSeamGapMm: number;
  gravityStable: boolean;
  collapsedPanels: number;
  missionComplete: boolean;
  missionHaltedReason: string | null;
}

export interface FlatpackSnapshot {
  timeSec: number;
  mode: SimMode;
  arms: {
    LEFT: ArmSnapshot;
    RIGHT: ArmSnapshot;
  };
  /** Head stereo camera state (active during Rotate-to-Verify & disturbance re-localization!) */
  headCam: HeadCamState;
  /** True when pneumatic datum clamps on the center platen are actively locking the workpiece */
  platenClampsEngaged: boolean;
  /** Which tools are currently parked in their waist toolbelt holsters */
  holsterOccupied: Record<string, boolean>;
  panels: PanelSnapshot[];
  screws: ScrewSnapshot[];
  droppedScrews: DroppedScrewSnapshot[];
  steps: AssemblyStepSnapshot[];
  collision: CollisionReport;
  lastToolCheck: ToolAccessCheck | null;
  lastSeamCheck: SeamCheckResult | null;
  seamChecks: SeamCheckResult[];
  /** Most recent user-injected external disturbance for crisp 3D force-vector telemetry */
  activeDisturbance: DisturbanceVisual | null;
  /** True when a user-triggered screw pop-out is armed for the next rundown */
  manualScrewFaultArmed: boolean;
  /** Rolling torque-angle curve for the active / most recent screwdriving cycle */
  torqueTrace: TorqueSample[];
  activeScrewId: ScrewId | null;
  activeFastenerFault: FastenerFaultType;
  /** Head gaze target in world space */
  headLookTarget: Vec3;
  metrics: FlatpackMetrics;
  eventLog: CellEventLog[];
}
