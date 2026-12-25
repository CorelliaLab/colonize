export type SubstationSimMode =
  | 'FULL_RECOVERY'
  | 'NOMINAL'
  | 'LOTO_VIOLATION_ARC'
  | 'SKIPPED_VACUUM_OIL_FAIL'
  | 'MISSING_GROUND_GRID'
  | 'SWAPPED_PHASE_ROTATION';

export type StationId = 'WEST_GEN' | 'CENTER_TX' | 'EAST_FACILITY' | 'YARD_WIDE';

export type CameraFocusId =
  | 'FOCUS_YARD_WIDE'
  | 'FOCUS_WEST_GEN'
  | 'FOCUS_CENTER_PAD'
  | 'FOCUS_CENTER_CORE'
  | 'FOCUS_CENTER_CLOSE'
  | 'FOCUS_CENTER_NETA'
  | 'FOCUS_EAST_FACILITY'
  | 'FOCUS_LV_BUSWAY'
  | 'FOCUS_GANTRY_HV';

export type PhaseId =
  | 'PHASE_1_LOTO_PPG'
  | 'PHASE_2_GROUND_GRID'
  | 'PHASE_2B_CORE_COILS'
  | 'PHASE_2C_TANK_PANELS'
  | 'PHASE_3_RADIATORS_CONSERVATOR'
  | 'PHASE_4_BUSHINGS_ARRESTERS'
  | 'PHASE_5_GANTRY_WIRING_BUSWAY'
  | 'PHASE_6_VACUUM_OIL_FILL'
  | 'PHASE_7_NETA_COMMISSIONING'
  | 'PHASE_8_CLEAR_PPG_GEN_START'
  | 'PHASE_9_NOLOAD_INRUSH_SOAK'
  | 'PHASE_10_FACILITY_ENERGIZE_FLIR'
  | 'MISSION_COMPLETE'
  | 'MISSION_HALTED';

export type CoarseSubToolId = 'RADIATOR_SPREADER' | 'BUSHING_VERTICAL_SLING' | 'GANTRY_CLAMP';

export type FineSubToolId =
  | 'PARALLEL_GRIPPER'
  | 'M16_TORQUE_WRENCH'
  | 'CADWELD_IGNITER'
  | 'HYDRAULIC_12T_CRIMPER'
  | 'BELLEVILLE_DRIVER'
  | 'VACUUM_OIL_COUPLER';

export type VoltHotStickToolId = 'STOWED' | 'GOAB_HOOK' | 'LIVE_DEAD_LIVE_PROBE' | 'PPG_SHOTGUN_STICK';

export type VoltLotoToolId = 'LOTO_HAND' | 'NETA_PROBE_CLAMP';

export type ComponentRole =
  | 'GROUND_ROD'
  | 'GROUND_LOOP'
  | 'TX_BASE_SKID'
  | 'TX_CORE_YOKE'
  | 'TX_CORE_COIL'
  | 'TX_INTERNAL_BUS'
  | 'TX_TANK_PANEL'
  | 'TX_TOP_COVER'
  | 'RADIATOR_BANK'
  | 'CONSERVATOR_BRACKET'
  | 'CONSERVATOR_TANK'
  | 'BUCHHOLZ_RELAY'
  | 'SILICA_BREATHER'
  | 'HV_BUSHING'
  | 'LV_BUSHING'
  | 'SURGE_ARRESTER'
  | 'GANTRY_COLUMN'
  | 'GANTRY_CROSSARM'
  | 'GOAB_SWITCH'
  | 'HV_ACSR_SPAN'
  | 'HV_DROPPER'
  | 'LV_BUS_SHUNT'
  | 'VACUUM_HOSE';

export type ComponentStatus =
  | 'STAGED'
  | 'CARRIED_ATLAS'
  | 'CARRIED_DEX'
  | 'INSTALLED'
  | 'TORQUED'
  | 'DROPPED'
  | 'FRACTURED'
  | 'FAULT';

export type NetaGateStatus = 'PENDING' | 'RUNNING' | 'PASS' | 'FAIL' | 'RECOVERING';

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
  owner: 'ATLAS' | 'DEX_BASE' | 'DEX_L' | 'DEX_R' | 'VOLT_BASE' | 'VOLT_STICK' | 'VOLT_ARM';
  a: Vec3;
  b: Vec3;
  radius: number;
  /** True only for ASTM F711 fiberglass insulated sections & FRP tool tips */
  insulated?: boolean;
}

export interface Obb3D {
  id: string;
  owner: 'WORLD' | 'EQUIPMENT' | 'PORCELAIN' | 'TANK_PART' | 'DYNAMIC_OBSTACLE';
  center: Vec3;
  halfExtents: Vec3;
  quat: Quat;
}

export interface DynamicObstacleSnapshot {
  id: string;
  label: string;
  pos: Vec3;
  quat: Quat;
  size: Vec3;
}

export interface CameraPresetSpec {
  id: CameraFocusId;
  label: string;
  station: StationId;
  pos: Vec3;
  target: Vec3;
}

export interface SubstationComponentSpec {
  id: string;
  label: string;
  role: ComponentRole;
  size: Vec3;
  stagedPose: Pose3D;
  installedPose: Pose3D;
  massKg: number;
  handledBy: 'ATLAS' | 'DEX' | 'COOP';
  targetTorqueNm?: number;
  phaseIndex?: 0 | 1 | 2 | 3; // 0=A, 1=B, 2=C, 3=N
  fragilePorcelain?: boolean;
}

export interface BoltedJointSpec {
  id: string;
  componentId: string;
  label: string;
  kind: 'CADWELD' | 'CORE_CLAMP' | 'TANK_FLANGE' | 'M16_FLANGE' | 'BUSHING_M12' | 'ACSR_CRIMP' | 'BELLEVILLE_BUS';
  worldPos: Vec3;
  driveAxis: Vec3;
  targetTorqueNm: number;
  phaseIndex?: 0 | 1 | 2 | 3;
}

export interface JointThermalState {
  id: string;
  label: string;
  worldPos: Vec3;
  seated: boolean;
  torqueNm: number;
  targetTorqueNm: number;
  contactMicroOhm: number;
  tempC: number;
  hotspotFault: boolean;
}

export interface AtlasSubSnapshot {
  basePos: Vec3;
  baseYaw: number;
  outriggersDeployed: boolean;
  q: [number, number, number, number, number, number];
  activeTool: CoarseSubToolId;
  turretPos: Vec3;
  elbowPos: Vec3;
  wristPos: Vec3;
  tcpPose: Pose3D;
  holdingComponentId: string | null;
  hoistTiltDeg: number;
  activeAntiSway: boolean;
  hoistLoadForceN: number;
  retreatedOutsideAfb: boolean;
  actionLabel: string;
  plannedPath: Vec3[];
  capsules: Capsule3D[];
}

export interface DexArmSnapshot {
  armId: 'LEFT' | 'RIGHT';
  activeTool: FineSubToolId;
  q: [number, number, number, number, number, number, number];
  swivelPsi: number;
  shoulderPos: Vec3;
  elbowPos: Vec3;
  wristPos: Vec3;
  flangePose: Pose3D;
  tcpPose: Pose3D;
  holdingComponentId: string | null;
  spindleRpm: number;
  driverStatus: 'OFF' | 'DRIVING' | 'CRIMPING' | 'WELDING' | 'SEATED' | 'FAULT';
  actionLabel: string;
  capsules: Capsule3D[];
}

export interface DexMechSnapshot {
  basePos: Vec3;
  baseYaw: number;
  mastHeightM: number;
  outriggersDeployed: boolean;
  torsoPos: Vec3;
  headPos: Vec3;
  headLookTarget: Vec3;
  retreatedOutsideAfb: boolean;
  cadweldFlashActive: boolean;
  cadweldFlashPos: Vec3;
  plannedPath: Vec3[];
  arms: {
    LEFT: DexArmSnapshot;
    RIGHT: DexArmSnapshot;
  };
  baseCapsules: Capsule3D[];
}

export interface VoltTechSnapshot {
  basePos: Vec3;
  baseYaw: number;
  /** 4-DOF ASTM F711 fiberglass hot-stick boom: [turretYaw, pitch, extM, toolSpin] */
  stickQ: [number, number, number, number];
  stickTool: VoltHotStickToolId;
  stickPivotPos: Vec3;
  stickMidPos: Vec3;
  stickTipPos: Vec3;
  /** 6-DOF FRP-jacketed LOTO & breaker arm */
  armQ: [number, number, number, number, number, number];
  armTool: VoltLotoToolId;
  armShoulderPos: Vec3;
  armElbowPos: Vec3;
  armTipPos: Vec3;
  flirMastHeightM: number;
  flirTarget: Vec3;
  flirScanning: boolean;
  liveDeadLiveState: 'IDLE' | 'PROVE_LIVE_1' | 'TEST_DEAD' | 'PROVE_LIVE_2' | 'VERIFIED_DEAD';
  carryingWestLock: boolean;
  carryingEastLock: boolean;
  carryingPpgCluster: boolean;
  netaLeadsConnected: boolean;
  actionLabel: string;
  plannedPath: Vec3[];
  capsules: Capsule3D[];
}

export interface NetaGateRecord {
  gate: 1 | 2 | 3 | 4 | 5 | 6;
  code: string;
  name: string;
  status: NetaGateStatus;
  measuredText: string;
  criterionText: string;
}

export interface SwitchgearAndLotoState {
  genEngineRunning: boolean;
  genRpm: number;
  genFrequencyHz: number;
  westBreakerClosed: boolean;
  westBreakerRackedIn: boolean;
  westLotoLocked: boolean;
  /** 0 = fully open (60° blade gap), 1 = fully closed */
  goabBladeClosedFrac: number;
  ppgGroundClampAttached: boolean;
  ppgPhaseClampsAttached: [boolean, boolean, boolean];
  ppgOrderViolations: number;
  arrestersConnected: boolean;
  x0NeutralBonded: boolean;
  /** 0 = closed, 1 = open */
  radiatorValvesOpenFrac: number;
  vacuumPressureTorr: number;
  vacuumHoldPassed: boolean;
  oilFillFrac: number; // 0..1 drives MOG dial!
  airBleedDone: boolean;
  detcTapIndex: number; // 0=-5%, 1=-2.5%, 2=Nom(0%), 3=+2.5%, 4=+5%
  eastMainLotoLocked: boolean;
  eastMainBreakerClosed: boolean;
  feederF1LightsClosed: boolean;
  feederF2PumpClosed: boolean;
  eswcVerified: boolean;
}

export interface ElectricalTelemetry {
  hvBusEnergized: boolean;
  txPrimaryEnergized: boolean;
  txSecondaryEnergized: boolean;
  eastBusEnergized: boolean;
  vHvKv: number;
  iHvAmps: number;
  vLvLLVolts: number;
  vLvLNVolts: number;
  iLvAmps: number;
  activePowerKw: number;
  apparentPowerKva: number;
  powerFactor: number;
  loadPct: number;
  inrushPeakAmps: number;
  inrushActive: boolean;
  inrush2ndHarmonicPct: number;
  inrushWaveSample: number;
  /** Ring buffer of recent instantaneous primary current waveform samples for HUD oscillograph */
  inrushTrace: { t: number; iAmps: number; h2Pct: number }[];
  groundResistanceOhm: number;
  projectedTouchVolts: number;
  insulationResistanceMohm: number;
  polarizationIndex: number;
  oilDielectricKv: number;
  oilPowerFactorPct: number;
  dlroMaxMicroOhm: number;
  ttrMeasuredRatio: number;
  ttrErrorPct: number;
  buchholzGasCm3: number;
  buchholzTripLatched: boolean;
  relay87TTripLatched: boolean;
  phaseSequence: 'A-B-C' | 'C-B-A' | 'DEAD';
  /** Positive = forward CW A-B-C, negative = reverse CCW C-B-A */
  pumpRpm: number;
  pumpPressurePsi: number;
  lightsIntensityFrac: number;
  arcFlashActive: boolean;
  arcFlashPos: Vec3;
  maxJointTempC: number;
  txCoreHumIntensity: number;
}

export interface CollisionPair {
  aId: string;
  bId: string;
  clearanceMm: number;
  point: Vec3;
}

export interface CollisionAndBoundaryReport {
  minClearanceMm: number;
  closestPair: CollisionPair | null;
  violations: CollisionPair[];
  totalViolations: number;
  electricalBoundaryViolations: number;
  porcelainFracturedId: string | null;
  minAfbClearanceM: number;
}

export interface DroppedHardwareSnapshot {
  id: string;
  pos: Vec3;
  quat: Quat;
  lengthM: number;
  radiusM: number;
}

export interface SubstationPhysicsTelemetry {
  dynamicBodiesCount: number;
  onlineReroutes: number;
  windGustCount: number;
  windGustActive: boolean;
  windGustPos: Vec3;
  windGustDir: Vec3;
  laydownPerturbed: boolean;
  slingTiltDeg: number;
  slingPeakTiltDeg: number;
  activeAntiSway: boolean;
  contactForceN: number;
  physicalRepairDispatches: number;
}

export interface SubstationMetrics {
  cadweldsDone: number;
  cadweldsTotal: number;
  coreModulesMounted: number;
  tankPanelsMounted: number;
  radiatorsMounted: number;
  hvBushingsMounted: number;
  lvBushingsMounted: number;
  jointsTorqued: number;
  jointsTotal: number;
  netaGatesPassed: number;
  faultsRecovered: number;
  collisionViolations: number;
  electricalBoundaryViolations: number;
  ppgOrderViolations: number;
  /** Real-time closed-loop robotics audit metrics (all must stay strictly compliant!) */
  ikFallbacks: number;
  maxGraspErrorMm: number;
  maxContactErrorMm: number;
  teleportViolations: number;
  onlineReroutes: number;
  missionComplete: boolean;
  missionHaltedReason: string | null;
}

export interface SubstationSnapshot {
  timeSec: number;
  mode: SubstationSimMode;
  phase: PhaseId;
  phaseProgress: number;
  activeStation: StationId;
  recommendedFocus: CameraFocusId;
  plainStatusTitle: string;
  plainStatusSubtitle: string;
  eeStatusDetail: string;
  atlas: AtlasSubSnapshot;
  dex: DexMechSnapshot;
  volt: VoltTechSnapshot;
  components: Record<
    string,
    {
      id: string;
      status: ComponentStatus;
      pose: Pose3D;
      drawLeadProgress: number; // 0..1 for HV bushings!
      faultHighlighted: boolean;
    }
  >;
  joints: Record<string, JointThermalState>;
  switchgear: SwitchgearAndLotoState;
  electrical: ElectricalTelemetry;
  netaGates: NetaGateRecord[];
  collision: CollisionAndBoundaryReport;
  droppedHardware: DroppedHardwareSnapshot[];
  dynamicObstacles: DynamicObstacleSnapshot[];
  physicsTelemetry: SubstationPhysicsTelemetry;
  metrics: SubstationMetrics;
  eventLog: { timeSec: number; tag: string; text: string; severity: 'info' | 'ok' | 'warn' | 'fault' }[];
}
