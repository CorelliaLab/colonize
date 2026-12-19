export type ScenarioId = 'BATHROOM' | 'WET_WALL' | 'POWER_DROP' | 'SEWAGE_UTILITY' | 'FLAT_PACK';

export type RobotRole = 'ATLAS_CRANE' | 'TERRA_CIV' | 'FRAME_MAC' | 'DEX_MEP' | 'SURVEY_KIT';

export type EoatToolId =
  | 'ISO_SPREADER'
  | 'RIGGING_HOOK'
  | 'EXCAVATOR_BUCKET'
  | 'CONCRETE_CHUTE'
  | 'VIBRATORY_SCREED'
  | 'TIMBER_CLAMP'
  | 'NAIL_DRIVER'
  | 'MASONRY_DRILL'
  | 'CONDUIT_BENDER'
  | 'BIMANUAL_GRIPPER'
  | 'TORQUE_DRIVER'
  | 'PEX_CRIMPER'
  | 'WIRE_PULLER'
  | 'SHIM_INSERTER'
  | 'LIDAR_PRISM'
  | 'QA_PROBE';

export type WorkPhase =
  | 'METROLOGY'
  | 'CIVIL'
  | 'FRAMING'
  | 'PREFAB'
  | 'PLUMBING'
  | 'ELECTRICAL'
  | 'MILLWORK'
  | 'MARRIAGE'
  | 'QA_GATE';

export type PhysicsMode =
  | 'RIGID'
  | 'CONCRETE_POUR'
  | 'CONCRETE_SCREED'
  | 'EARTHWORK'
  | 'CABLE_PULL'
  | 'HYDRAULIC_TEST'
  | 'ELECTRICAL_TEST'
  | 'SWING_TEST'
  | 'MARRIAGE_LIFT'
  | 'LASER_SCAN';

export type FaultMode = 'NONE' | 'GRADE_FAULT' | 'SHIM_FAULT' | 'UNSCANNED_RETROFIT';

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

export type MaterialTag =
  | 'WOOD_STUD'
  | 'WOOD_PLATE'
  | 'WOOD_FORM'
  | 'WOOD_PANEL'
  | 'WOOD_DOOR'
  | 'REBAR'
  | 'CONCRETE_WET'
  | 'CONCRETE_CURED'
  | 'CONCRETE_AGED'
  | 'STEEL_GALV'
  | 'STEEL_DARK'
  | 'STEEL_YELLOW'
  | 'PVC_WHITE'
  | 'PEX_RED'
  | 'PEX_BLUE'
  | 'COPPER'
  | 'EMT_CONDUIT'
  | 'WIRE_YELLOW'
  | 'WIRE_BLACK'
  | 'PORCELAIN'
  | 'GLASS'
  | 'CHROME'
  | 'BRASS'
  | 'GRAVEL'
  | 'SEPTIC_GREEN'
  | 'SHIM_OAK'
  | 'ELECTRICAL_BOX'
  | 'RUBBER_PAD';

export type PartGeometryKind =
  | 'BOX'
  | 'CYLINDER'
  | 'TUBE_PATH'
  | 'DOOR_UNIT'
  | 'WINDOW_UNIT'
  | 'TOILET_UNIT'
  | 'VANITY_UNIT'
  | 'SHOWER_UNIT'
  | 'GENERATOR_UNIT'
  | 'SEPTIC_TANK'
  | 'PUMP_CHAMBER'
  | 'WATER_HEATER'
  | 'BREAKER_PANEL'
  | 'HVAC_UNIT'
  | 'WORK_LIGHT'
  | 'EXHAUST_FAN';

export interface BlueprintPart {
  id: string;
  label: string;
  category: WorkPhase;
  kind: PartGeometryKind;
  material: MaterialTag;
  /** Final installed center position in world space (meters, Y-up) */
  pos: Vec3;
  /** Size [width X, height Y, depth Z] for BOX / complex units, or [radius, length, 0] for CYLINDER */
  size: Vec3;
  /** Euler rotation in radians */
  rot?: Vec3;
  /** Spline control points for TUBE_PATH (pipes, bent conduits, pulled wires) */
  path?: Vec3[];
  /** Tube radius for TUBE_PATH */
  radius?: number;
  /** Mass in kg (drives payload telemetry & crane rigging behavior) */
  massKg: number;
  /** Already exists before build starts (e.g., existing concrete shell, factory jig, worktable) */
  preExisting?: boolean;
  /** Temporary workholding/formwork stripped once stripOrderId completes */
  stripOnOrderId?: string;
  /** Prefab group id moved together during Factory-to-Field Marriage */
  prefabGroupId?: string;
  /** Target offset applied when prefab group is married into field foundation */
  marriageDelta?: Vec3;
  /** Optional yard staging pickup position before installation */
  stagingPos?: Vec3;
}

export interface WorkOrder {
  id: string;
  phase: WorkPhase;
  label: string;
  trade: string;
  detail: string;
  requires: string[];
  primaryRole: RobotRole;
  helperRole?: RobotRole;
  eoatTool: EoatToolId;
  zoneId: string;
  partIds: string[];
  workPos: Vec3;
  helperPos?: Vec3;
  stagingPos: Vec3;
  physicsMode: PhysicsMode;
  toleranceSpec: string;
  durationSec: number;
}

export interface ScenarioMeta {
  id: ScenarioId;
  code: string;
  shortTitle: string;
  title: string;
  subtitle: string;
  dynamicRangeTag: string;
  payloadSpanLabel: string;
  toleranceLabel: string;
  physicsLabel: string;
  environmentKind: 'OUTDOOR_SITE' | 'FACTORY_CELL' | 'DUAL_HYBRID';
  supportedFaults: { mode: FaultMode; label: string; desc: string }[];
  defaultCamera: { pos: Vec3; target: Vec3 };
  cameraPresets: { id: string; label: string; pos: Vec3; target: Vec3 }[];
}

export interface ScenarioBlueprint {
  meta: ScenarioMeta;
  parts: BlueprintPart[];
  orders: WorkOrder[];
  /** Optional wet concrete bay bounds */
  concreteBay?: {
    center: Vec3;
    sizeX: number;
    sizeZ: number;
    thickness: number;
    pourOrderId: string;
    screedOrderId: string;
    stripOrderId: string;
  };
  /** Optional deformable earthwork pit & trench spec */
  excavationSpec?: {
    pitCenter: Vec3;
    pitSize: Vec3; // width, depth, length
    trenchStart: Vec3;
    trenchEnd: Vec3;
    trenchWidth: number;
    spoilCenter: Vec3;
    excavateOrderId: string;
    beddingOrderId: string;
    pipeOrderId: string;
  };
  /** Optional hydraulic gravity test paths */
  hydraulicPaths?: {
    id: string;
    points: Vec3[];
    nominalSlopePct: number;
    testOrderId: string;
  }[];
  /** Optional wire pulling & live electrical paths */
  electricalPaths?: {
    id: string;
    points: Vec3[];
    pullOrderId: string;
    energizeOrderId: string;
  }[];
  /** Optional factory-to-field marriage spec */
  marriageSpec?: {
    groupId: string;
    originCenter: Vec3;
    targetCenter: Vec3;
    liftHeight: number;
    orderId: string;
  };
  /** Optional door/cabinet swing test spec */
  swingSpec?: {
    partId: string;
    maxAngleRad: number;
    testOrderId: string;
  };
  /** Optional as-built laser scan target box */
  scanTarget?: {
    center: Vec3;
    size: Vec3;
    scanOrderId: string;
  };
}

export type PartRuntimeState = 'STAGED' | 'CARRIED' | 'INSTALLING' | 'INSTALLED' | 'STRIPPED';

export interface PartSnapshot {
  id: string;
  label: string;
  category: WorkPhase;
  kind: PartGeometryKind;
  material: MaterialTag;
  state: PartRuntimeState;
  installProgress: number; // 0..1
  pos: Vec3;
  rot: Vec3;
  size: Vec3;
  path?: Vec3[];
  radius?: number;
  massKg: number;
  carriedByRobotId: string | null;
  energized: boolean;
  /** Current hinge swing angle in radians (doors / cabinet leaves) */
  articulationAngle: number;
  /** True if currently violating tolerance (fault ablation visual highlight) */
  faultFlagged: boolean;
}

export type RobotStateMode =
  | 'IDLE'
  | 'TOOL_SWAP'
  | 'FETCHING_KIT'
  | 'MOVING_TO_ZONE'
  | 'EXECUTING'
  | 'ASSISTING_HOLD'
  | 'QA_SCANNING'
  | 'REWORKING';

export interface RobotSnapshot {
  id: string;
  role: RobotRole;
  callsign: string;
  pos: Vec3;
  yaw: number;
  state: RobotStateMode;
  activeEoat: EoatToolId;
  activeOrderId: string | null;
  activeOrderLabel: string;
  outriggersDeployed: boolean;
  /** World-space target for articulated arm end-effector / hook / bucket */
  effectorTarget: Vec3;
  /** Secondary arm effector target for bimanual DEX-MEP */
  secondaryEffectorTarget?: Vec3;
  carryingPartIds: string[];
  wrenchTimeSec: number;
  totalTimeSec: number;
  zoneLock: string | null;
  laserBeamTarget: Vec3 | null;
}

export type WorkOrderStatus = 'BLOCKED' | 'READY' | 'ACTIVE' | 'DONE' | 'FAULT_REWORK';

export interface WorkOrderSnapshot {
  id: string;
  phase: WorkPhase;
  label: string;
  trade: string;
  detail: string;
  primaryRole: RobotRole;
  helperRole?: RobotRole;
  eoatTool: EoatToolId;
  zoneId: string;
  status: WorkOrderStatus;
  progress: number; // 0..1
  toleranceSpec: string;
  requires: string[];
}

export interface QaGateSnapshot {
  id: string;
  label: string;
  standard: string;
  status: 'PENDING' | 'TESTING' | 'PASS' | 'FAIL_REWORK';
  measuredValue: string;
  targetValue: string;
}

export interface FluidParticle {
  x: number;
  y: number;
  z: number;
  speed: number;
  pooled: boolean;
}

export interface ConcreteStateSnapshot {
  active: boolean;
  pourProgress: number; // 0..1
  screedProgress: number; // 0..1
  cureProgress: number; // 0..1
  flatnessMm: number; // starts ~18mm -> drops to 2.1mm after screed
  formsStripped: boolean;
  bimFloorPrinted: boolean;
  pouringNow: boolean;
  screedingNow: boolean;
  screedX: number;
}

export interface ExcavationStateSnapshot {
  active: boolean;
  digProgress: number; // 0..1
  beddingProgress: number; // 0..1
  spoilVolumeM3: number;
  measuredSlopePct: number;
  gradeLaserActive: boolean;
  diggingNow: boolean;
}

export interface SiteEventLogEntry {
  timeSec: number;
  level: 'INFO' | 'PASS' | 'WARN' | 'FAULT';
  source: string;
  message: string;
}

export interface SiteMetrics {
  completionPct: number;
  ordersDone: number;
  ordersTotal: number;
  wrenchTimePct: number;
  activeZoneLocks: number;
  installedMassKg: number;
  totalMassKg: number;
  qaPassed: number;
  qaTotal: number;
  faultsTriggered: number;
  reworkCycles: number;
  /** True once every work order and QA gate has passed */
  missionComplete: boolean;
}

export interface SiteSnapshot {
  timeSec: number;
  scenario: ScenarioMeta;
  faultMode: FaultMode;
  parts: PartSnapshot[];
  robots: RobotSnapshot[];
  orders: WorkOrderSnapshot[];
  qaGates: QaGateSnapshot[];
  concrete: ConcreteStateSnapshot;
  excavation: ExcavationStateSnapshot;
  fluidParticles: FluidParticle[];
  /** Wire pull progress per electrical path id (0..1) */
  wirePullProgress: Record<string, number>;
  powerEnergized: boolean;
  scanProgress: number; // 0..1
  marriageProgress: number; // 0..1
  metrics: SiteMetrics;
  eventLog: SiteEventLogEntry[];
}
