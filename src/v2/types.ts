export type BrickRole = 'FOUNDATION' | 'BUTTRESS' | 'CORBEL' | 'KEYSTONE';

export type ElevationModeId = 'LSMS_CRANE' | 'HANGING_CDPR';

export type PolicyMode = 'SAFE_COUNTERWEIGHT' | 'NAIVE_GREEDY';

export type EnvironmentTheme = 'LUNAR_SOUTH_POLE' | 'TABLETOP_LAB';

export type GravityPreset = 'LUNAR' | 'EARTH';

export type InteractionTool = 'INSPECT' | 'KNOCK_OUT' | 'FAULT_ROVER';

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

export interface BrickSlot {
  id: string;
  index: number;
  tier: number;
  bay: number;
  side: -1 | 0 | 1;
  role: BrickRole;
  /** Target world-space center (Y-up, meters) */
  pos: Vec3;
  /** Full box dimensions (meters) */
  size: Vec3;
  /** Mass in kg (sintered regolith baseline) */
  massKg: number;
  /** Safe counterweight DAG prerequisites (slot IDs that MUST be seated & stable first) */
  safePrereqs: string[];
  /** Minimal naive prerequisites (vertical support only — omits outer counterweight!) */
  naivePrereqs: string[];
  /** Priority order hint for deterministic scheduling */
  safeOrder: number;
  naiveOrder: number;
}

export type SlotState = 'EMPTY' | 'RESERVED' | 'PLACED' | 'COLLAPSED';

export interface DynamicBrickState {
  slotId: string;
  role: BrickRole;
  size: Vec3;
  pos: Vec3;
  quat: Quat;
  tiltDeg: number;
  displacementM: number;
  collapsed: boolean;
  sleeping: boolean;
  /** Unique physical brick instance ID (increments on replacement after knockout) */
  instanceId: number;
}

export interface GuardCheck {
  label: string;
  passed: boolean;
}

export interface DecisionTrace {
  tick: number;
  agentId: string;
  agentKind: 'ROVER' | 'LIFTER';
  fsmState: string;
  ledColorHex: number;
  matchedRuleId: string;
  guardChecks: GuardCheck[];
  summary: string;
}

export type RoverFsmState =
  | 'IDLE_SCAN'
  | 'TO_QUARRY'
  | 'LOADING'
  | 'TO_PAD'
  | 'UNLOADING'
  | 'WAIT_PAD'
  | 'VICTORY_DRIVE'
  | 'FAULT';

export interface RoverLocalObservation {
  pos: Vec3;
  headingRad: number;
  carryingBrick: boolean;
  padOccupancy: number;
  padCapacity: number;
  demandStimulus: number;
  responseThreshold: number;
  frontObstacleDistM: number;
  blockedByAgentId: string | null;
}

export interface ShuttleRoverState {
  id: string;
  index: number;
  pos: Vec3;
  headingRad: number;
  speedMps: number;
  wheelSpinRad: number;
  forkHeightM: number;
  carryingBrick: boolean;
  carriedRole: BrickRole | null;
  targetPos: Vec3 | null;
  targetPadSlot: number | null;
  fsmState: RoverFsmState;
  faulted: boolean;
  ledColorHex: number;
  responseThreshold: number;
  deliveredCount: number;
  obs: RoverLocalObservation;
  trace: DecisionTrace;
}

export interface TransferPadSlotState {
  index: number;
  pos: Vec3;
  occupied: boolean;
  reservedByRoverId: string | null;
  reservedByLifter: boolean;
  brickRole: BrickRole | null;
}

export type LifterFsmState =
  | 'IDLE_WATCH_PAD'
  | 'SLEW_TO_PAD'
  | 'LOWER_PICK'
  | 'GRIP_LIFT'
  | 'SLEW_TO_SLOT'
  | 'SETTLE_SWAY'
  | 'LOWER_PLACE'
  | 'RELEASE_RETRACT'
  | 'COMPLETE';

export interface CraneVisualState {
  basePos: Vec3;
  mastHeightM: number;
  slewYawRad: number;
  trolleyRadiusM: number;
  hoistLengthM: number;
  hookPos: Vec3;
  payloadPos: Vec3;
  swingAngleXRad: number;
  swingAngleZRad: number;
  swingMagDeg: number;
  counterweightMassKg: number;
  tipSafetyFactor: number;
}

export interface CdprCableState {
  index: number;
  anchorPos: Vec3;
  attachPos: Vec3;
  lengthM: number;
  tensionN: number;
  maxTensionN: number;
  slack: boolean;
}

export interface CdprVisualState {
  frameHalfSpanX: number;
  frameHalfSpanZ: number;
  mastHeightM: number;
  carriagePos: Vec3;
  cables: CdprCableState[];
  minTensionN: number;
  maxTensionN: number;
  wrenchResidualN: number;
  wrenchFeasible: boolean;
}

export interface LifterState {
  id: string;
  mode: ElevationModeId;
  fsmState: LifterFsmState;
  carryingBrick: boolean;
  carriedRole: BrickRole | null;
  carriedSize: Vec3 | null;
  targetSlotId: string | null;
  targetPadSlot: number | null;
  ledColorHex: number;
  antiSwayEnabled: boolean;
  crane: CraneVisualState;
  cdpr: CdprVisualState;
  trace: DecisionTrace;
}

export interface TelemetrySample {
  timeSec: number;
  placedCount: number;
  collapsedCount: number;
  throughputBpm: number;
  payloadSwingDeg: number;
  maxCableTensionN: number;
  padOccupancy: number;
  activeRovers: number;
}

export interface SimMetrics {
  simTimeSec: number;
  tick: number;
  totalSlots: number;
  placedCount: number;
  stableCount: number;
  collapsedCount: number;
  totalCollapseEvents: number;
  repairsCompleted: number;
  maxBrickTiltDeg: number;
  throughputBpm: number;
  peakPayloadSwingDeg: number;
  currentPayloadSwingDeg: number;
  minCableTensionN: number;
  maxCableTensionN: number;
  driveThroughVerified: boolean;
  completed: boolean;
}

export interface SimConfig {
  elevationMode: ElevationModeId;
  policyMode: PolicyMode;
  antiSwayEnabled: boolean;
  gravityPreset: GravityPreset;
  roverCount: number;
  seed: number;
}

export interface SimSnapshot {
  config: SimConfig;
  slots: BrickSlot[];
  slotStates: Record<string, SlotState>;
  bricks: DynamicBrickState[];
  rovers: ShuttleRoverState[];
  padSlots: TransferPadSlotState[];
  quarryPos: Vec3;
  lifter: LifterState;
  metrics: SimMetrics;
  history: TelemetrySample[];
}
