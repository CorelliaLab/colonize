import { evaluateSubstationSafety } from './collision.ts';
import { computeJointMicroOhms, SubstationElectricalEngine } from './electricalPhysics.ts';
import {
  computeAtlasSubFK,
  computeDexArmFK,
  computeVoltArmFK,
  computeVoltStickFK,
  getDexBaseCapsules,
  getVoltBaseCapsules,
  solveAtlasSubIK,
  solveDexArmIK,
  solveVoltArmIK,
  solveVoltStickIK,
  wrapPi,
  type DexBasePose,
} from './kinematics.ts';
import { ensureSubstationRapierReady, SubstationPhysicsWorld } from './physics.ts';
import {
  ATLAS_RETREAT_POS,
  COMPONENT_MAP,
  DETC_TAP_LABELS,
  DEX_RETREAT_POS,
  EAST_F1_BREAKER_POS,
  EAST_F2_BREAKER_POS,
  EAST_MAIN_BREAKER_POS,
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
  SUBSTATION_JOINTS,
  TANK_GROUND_PADS,
  TX_HV_BUSHING_X,
  TX_HV_BUSHING_Z,
  TX_HV_CAP_Y,
  TX_LV_BUSHING_Z,
  TX_LV_THROAT_Y,
  TX_ROOF_Y,
  TX_TURRET_TOP_Y,
  VACUUM_RIG_POS,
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
  Pose3D,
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

interface SubStep {
  phase: PhaseId;
  durationSec: number;
  station: StationId;
  focus: CameraFocusId;
  plainTitle: string;
  plainSub: string;
  eeDetail: string;
  onEnter?: (sim: SubstationAssemblySimulation) => void;
  onTick?: (sim: SubstationAssemblySimulation, u: number) => void;
  onExit?: (sim: SubstationAssemblySimulation) => void;
}

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * Math.max(0, Math.min(1, t));
}

function smoothstep(t: number): number {
  const c = Math.max(0, Math.min(1, t));
  return c * c * (3 - 2 * c);
}

function lerpVec3(a: Vec3, b: Vec3, t: number): Vec3 {
  const u = Math.max(0, Math.min(1, t));
  return { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u, z: a.z + (b.z - a.z) * u };
}

function slerpQuat(a: Quat, b: Quat, t: number): Quat {
  const u = Math.max(0, Math.min(1, t));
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
  const rx = a.x + (bx - a.x) * u;
  const ry = a.y + (by - a.y) * u;
  const rz = a.z + (bz - a.z) * u;
  const rw = a.w + (bw - a.w) * u;
  const len = Math.hypot(rx, ry, rz, rw) || 1;
  return { x: rx / len, y: ry / len, z: rz / len, w: rw / len };
}

function lerpAngle(a: number, b: number, t: number): number {
  return a + wrapPi(b - a) * Math.max(0, Math.min(1, t));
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

function segmentIntersectsRectXZ(
  ax: number,
  az: number,
  bx: number,
  bz: number,
  minX: number,
  maxX: number,
  minZ: number,
  maxZ: number,
): boolean {
  for (let i = 0; i <= 12; i++) {
    const t = i / 12;
    const px = ax + (bx - ax) * t;
    const pz = az + (bz - az) * t;
    if (px > minX && px < maxX && pz > minZ && pz < maxZ) return true;
  }
  return false;
}

/**
 * Obstacle-aware substation yard router:
 * Prevents wheeled robots from cutting diagonally through the center transformer footprint
 * or North modular laydown deck, automatically steering along the perimeter service aisles!
 */
function driveAroundObstacles(cur: Vec3, dst: Vec3, maxStep: number, margin: number): Vec3 {
  if (maxStep >= 50) return { ...dst };
  const txMinX = -1.05 - margin;
  const txMaxX = 1.05 + margin;
  const txMinZ = -0.75 - margin;
  const txMaxZ = 0.75 + margin;

  const skidMinX = KITTING_SKID_CENTER.x - KITTING_W / 2 - margin;
  const skidMaxX = KITTING_SKID_CENTER.x + KITTING_W / 2 + margin;
  const skidMinZ = KITTING_SKID_CENTER.z - KITTING_D / 2 - margin;
  const skidMaxZ = KITTING_SKID_CENTER.z + KITTING_D / 2 + margin;

  let waypoint: Vec3 = dst;

  // 1. Avoid cutting through the North Modular Laydown Deck (route cleanly south of deck along Z = -2.6 walkway!)
  if (segmentIntersectsRectXZ(cur.x, cur.z, dst.x, dst.z, skidMinX, skidMaxX, skidMinZ, skidMaxZ)) {
    const safeSouthZ = skidMaxZ + 0.35;
    const safeSideX = cur.x >= 0 ? skidMaxX + 0.35 : skidMinX - 0.35;
    if (cur.x > skidMinX && cur.x < skidMaxX && cur.z < safeSouthZ) {
      waypoint = { x: safeSideX, y: cur.y, z: cur.z };
    } else if (cur.z < safeSouthZ - 0.15) {
      waypoint = { x: cur.x, y: cur.y, z: safeSouthZ };
    } else {
      waypoint = { x: dst.x, y: cur.y, z: safeSouthZ };
    }
    return moveTowardVec3(cur, waypoint, maxStep);
  }

  // 2. Avoid cutting through the central Transformer Footprint
  if (segmentIntersectsRectXZ(cur.x, cur.z, dst.x, dst.z, txMinX, txMaxX, txMinZ, txMaxZ)) {
    const crossZ = Math.sign(cur.z) !== Math.sign(dst.z) && Math.abs(cur.z) > 0.9 && Math.abs(dst.z) > 0.9;
    const crossX = !crossZ && Math.sign(cur.x) !== Math.sign(dst.x) && Math.abs(cur.x) > 1.2 && Math.abs(dst.x) > 1.2;
    if (crossX) {
      const corridorZ = cur.z + dst.z >= -0.2 ? txMaxZ + 0.28 : txMinZ - 0.28;
      if (Math.abs(cur.z - corridorZ) > 0.25) {
        waypoint = { x: cur.x, y: cur.y, z: corridorZ };
      } else {
        waypoint = { x: dst.x, y: cur.y, z: corridorZ };
      }
    } else {
      const corridorX = cur.x + dst.x >= 0 ? txMaxX + 0.32 : txMinX - 0.32;
      if (Math.abs(cur.x - corridorX) > 0.25) {
        waypoint = { x: corridorX, y: cur.y, z: cur.z };
      } else {
        waypoint = { x: corridorX, y: cur.y, z: dst.z };
      }
    }
  }

  return moveTowardVec3(cur, waypoint, maxStep);
}

/**
 * Deterministic 60 Hz 3-Robot HV Substation Construction, LOTO Commissioning & Energization Simulator.
 * Coordinates ATLAS-SUB (Heavy Rigger), DEX-MECH (Mechanical Dress-Out), and VOLT-TECH (HV Sparky/NETA).
 */
export class SubstationAssemblySimulation {
  public readonly mode: SubstationSimMode;
  private physics: SubstationPhysicsWorld;
  private electrical: SubstationElectricalEngine;

  private simTimeSec = 0;
  private accumulator = 0;

  private steps: SubStep[] = [];
  private stepIdx = 0;
  private stepElapsed = 0;

  // Robot kinetic states
  private atlasBasePos: Vec3 = { ...ATLAS_RETREAT_POS };
  private atlasBaseYaw = Math.PI;
  private atlasTargetBasePos: Vec3 = { ...ATLAS_RETREAT_POS };
  private atlasTargetBaseYaw = Math.PI;
  private atlasTool: CoarseSubToolId = 'RADIATOR_SPREADER';
  private atlasTargetTcp: Vec3 = { x: ATLAS_RETREAT_POS.x, y: 3.1, z: ATLAS_RETREAT_POS.z - 1.1 };
  private atlasTargetYaw = 0;
  private atlasTargetTilt = 0;
  private atlasHoldingId: string | null = null;
  private atlasHoistTiltDeg = 0;
  private atlasAction = 'Standby outside Arc-Flash Boundary';
  private atlasState!: AtlasSubSnapshot;

  private dexBase: DexBasePose = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.2 };
  private dexTargetBase: DexBasePose = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.2 };
  private dexToolL: FineSubToolId = 'PARALLEL_GRIPPER';
  private dexToolR: FineSubToolId = 'M16_TORQUE_WRENCH';
  private dexTargetTcpL: Vec3 | null = null;
  private dexTargetAxisL: Vec3 = { x: 0, y: 0, z: 1 };
  private dexTargetTcpR: Vec3 | null = null;
  private dexTargetAxisR: Vec3 = { x: 0, y: 0, z: 1 };
  private dexHoldL: string | null = null;
  private dexHoldR: string | null = null;
  private dexStatusL: DexArmSnapshot['driverStatus'] = 'OFF';
  private dexStatusR: DexArmSnapshot['driverStatus'] = 'OFF';
  private dexActionL = 'Standby outside Arc-Flash Boundary';
  private dexActionR = 'Standby outside Arc-Flash Boundary';
  private dexActiveCompId: string | null = null;
  private cadweldFlashActive = false;
  private cadweldFlashPos: Vec3 = { x: 0, y: 0.15, z: 0 };
  private dexState!: DexMechSnapshot;

  private voltBasePos: Vec3 = { x: -6.8, y: 0, z: 2.6 };
  private voltBaseYaw = -Math.PI / 2;
  private voltTargetBasePos: Vec3 = { x: -6.8, y: 0, z: 2.6 };
  private voltTargetBaseYaw = -Math.PI / 2;
  private voltStickTool: VoltHotStickToolId = 'STOWED';
  private voltStickTarget: Vec3 | null = null;
  private voltArmTool: VoltLotoToolId = 'LOTO_HAND';
  private voltArmTarget: Vec3 | null = null;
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

  // Switchgear, LOTO, joints, NETA scorecard & telemetry
  public switchgear: SwitchgearAndLotoState;
  public joints: Record<string, JointThermalState> = {};
  public netaGates: NetaGateRecord[] = [];
  private latestElec!: ElectricalTelemetry;
  private latestCollision!: CollisionAndBoundaryReport;
  private totalCollisionViolations = 0;
  private totalElecViolations = 0;
  private faultsRecovered = 0;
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

    // Initialize Switchgear:
    // In LOTO_VIOLATION_ARC mode, West Generator starts LIVE & CLOSED to prove the OSHA 1910.269 boundary halt!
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
      // In FULL_RECOVERY, DETC tap starts one step off (+2.5%) so NETA Gate 4 TTR catches & fixes it!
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

    this.buildMissionPlan();
    this.updateRobotKinematics(1);
    this.refreshElectricalAndSafety(SUBSTATION_FIXED_DT);
    this.logEvent('INIT', `Substation crew initialized in ${mode} mode (1,500 kVA 13.8 kV → 480Y/277 V).`, 'info');
  }

  public static async create(mode: SubstationSimMode = 'FULL_RECOVERY'): Promise<SubstationAssemblySimulation> {
    await ensureSubstationRapierReady();
    return new SubstationAssemblySimulation(mode);
  }

  public logEvent(tag: string, text: string, severity: 'info' | 'ok' | 'warn' | 'fault'): void {
    this.eventLog.unshift({ timeSec: Number(this.simTimeSec.toFixed(1)), tag, text, severity });
    if (this.eventLog.length > 48) this.eventLog.pop();
  }

  /** Strict ASTM F855 PPG ordering helper: Ground-End MUST be installed BEFORE any phase clamp! */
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

  /** Strict ASTM F855 removal ordering: ALL phase clamps MUST be removed BEFORE ground-end clamp! */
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
    this.plainSub = 'Under-torqued Belleville washer (11.5 N·m) spiked joint resistance to ~2,200 µΩ — click Re-Torque 54 N·m to fix.';
    this.eeDetail = 'NEC 110.14(D) / NETA 9.1 THERMAL FAULT: Phase-B I²R Joule heating > 135 °C!';
    this.logEvent('FAULT', 'Injected loose Phase-B Belleville bus bolt (11.5 N·m → ~2,200 µΩ) — watch FLIR thermal rise!', 'warn');
  }

  /** Live interactive repair: re-torque Phase-B Belleville busbar bolt back to 54 N·m! */
  public repairHotspotBolt(): void {
    const j = this.joints['belleville_lv_b'];
    if (!j) return;
    j.seated = true;
    j.torqueNm = 54.0;
    j.contactMicroOhm = computeJointMicroOhms(54.0, j.targetTorqueNm, true);
    j.hotspotFault = false;
    this.physics.setFaultHighlighted('lv_shunt_b', false);
    this.faultsRecovered++;
    if (this.missionComplete) {
      this.plainTitle = 'Substation Online — Phase-B Bus Bolt Re-Torqued (54 N·m)!';
      this.plainSub = 'Contact resistance restored to 16 µΩ; FLIR thermal map cooling back to nominal (< 35 °C).';
      this.eeDetail = `ONLINE: 13.80 kV (${this.latestElec.iHvAmps} A) → ${this.latestElec.vLvLLVolts}Y/${this.latestElec.vLvLNVolts} V · ${this.latestElec.activePowerKw} kW · FLIR NOMINAL`;
    }
    this.logEvent('RECOVER', 'Re-torqued Phase-B NEMA 4-hole Belleville bolt to 54 N·m (16 µΩ) — hotspot cooling.', 'ok');
  }

  /** Live interactive brittle porcelain cantilever tilt test (> 2.5 deg cracks H2 porcelain bushing!) */
  public injectPorcelainTiltFracture(): void {
    this.atlasHoistTiltDeg = 4.2;
    this.physics.auditPorcelainTilt('hv_bushing_h2', 4.2, true);
    this.haltMission('PORCELAIN_FRACTURE: H2 15 kV glazed porcelain exceeded 2.5° cantilever tilt limit!');
  }

  private buildMissionPlan(): void {
    const add = (step: SubStep) => this.steps.push(step);

    // =========================================================================
    // PHASE 1: DUAL-END LOTO, LIVE-DEAD-LIVE & ASTM F855 PPG GROUNDING
    // =========================================================================
    if (this.mode === 'LOTO_VIOLATION_ARC') {
      // Ablation: Skip LOTO while West 13.8 kV Generator is LIVE!
      // Pre-install gantry & spans so HV bus is physically live right over the center pad!
      add({
        phase: 'PHASE_1_LOTO_PPG',
        durationSec: 2.2,
        station: 'WEST_GEN',
        focus: 'FOCUS_WEST_GEN',
        plainTitle: 'Ablation: LOTO Skipped — 13.8 kV Generator Still Live!',
        plainSub: 'West generator 15 kV breaker & GOAB left CLOSED without LOTO or Live-Dead-Live check.',
        eeDetail: 'UNSAFE CONDITION: 13.8 kV energized on HV gantry while mechanical crew approaches!',
        onEnter: (s) => {
          s.liveSwitchingWindow = true;
          for (const id of ['gantry_col_n', 'gantry_col_s', 'gantry_crossarm_goab', 'hv_acsr_span_a', 'hv_acsr_span_b', 'hv_acsr_span_c']) {
            s.physics.setComponentPose(id, COMPONENT_MAP[id].installedPose, 'INSTALLED');
          }
          s.voltTargetBasePos = { x: -6.8, y: 0, z: 3.4 };
          s.voltAction = 'LOTO BYPASSED (Ablation Mode)';
        },
      });
      add({
        phase: 'PHASE_2_GROUND_GRID',
        durationSec: 3.0,
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_PAD',
        plainTitle: 'Conductive Mechanical Robot Enters Live 13.8 kV Zone!',
        plainSub: 'DEX-MECH crosses inside the 3.5 m Arc-Flash Boundary — safety guard halts immediately.',
        eeDetail: 'OSHA 1910.269 MAD (0.69 m) / IEEE 1584 AFB (3.5 m) violation triggered!',
        onEnter: (s) => {
          s.dexTargetBase = { pos: { x: -1.8, y: 0, z: 1.5 }, yaw: Math.PI, mastHeightM: 1.65 };
          s.dexActionR = 'Approaching energized HV bus (UNSAFE!)';
        },
        onTick: (s, u) => {
          if (u > 0.35 && !s.missionHaltedReason) {
            s.electrical.triggerArcFlash({ x: -1.9, y: 2.1, z: 0.4 });
            s.totalElecViolations = Math.max(1, s.totalElecViolations + 1);
            s.haltMission('ARC_FLASH_BOUNDARY_FAULT: Conductive DEX-MECH entered live 13.8 kV zone without LOTO/ESWC!');
          }
        },
      });
      return;
    }

    // 1A: VOLT-TECH locks out West 13.8 kV Prime Generator
    add({
      phase: 'PHASE_1_LOTO_PPG',
      durationSec: 4.0,
      station: 'WEST_GEN',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Locking Out the 13.8 kV Power Generator',
      plainSub: 'VOLT-TECH racks open the 15 kV breaker and clamps a red LOTO padlock so power cannot turn on.',
      eeDetail: 'NFPA 70E 120.5 Upstream Isolation: Rack out 15 kV VCB → Apply Personal LOTO Lock #1',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: -6.95, y: 0, z: 1.35 };
        s.voltTargetBaseYaw = -Math.PI / 2;
        s.voltStickTool = 'STOWED';
        s.voltStickTarget = null;
        s.voltArmTool = 'LOTO_HAND';
        s.voltAction = 'Racking out West 15 kV breaker & applying LOTO lock';
      },
      onTick: (s, u) => {
        s.voltArmTarget = u > 0.35 ? WEST_GEN_BREAKER_POS : WEST_GEN_EMCP_POS;
        if (u > 0.55) {
          s.switchgear.westBreakerClosed = false;
          s.switchgear.westBreakerRackedIn = false;
        }
        if (u > 0.78 && !s.switchgear.westLotoLocked) {
          s.switchgear.westLotoLocked = true;
          s.voltCarryWestLock = false;
          s.logEvent('LOTO', 'West 13.8 kV Generator VCB racked out, locked & tagged by VOLT-TECH.', 'ok');
        }
      },
      onExit: (s) => {
        s.voltArmTarget = null;
      },
    });

    // 1B: VOLT-TECH travels to East Switchboard to lock out 480 V Main (backfeed prevention!)
    add({
      phase: 'PHASE_1_LOTO_PPG',
      durationSec: 4.8,
      station: 'EAST_FACILITY',
      focus: 'FOCUS_EAST_FACILITY',
      plainTitle: 'Locking Out the East Building to Stop Backfeed',
      plainSub: 'A transformer works both ways — locking the 480 V main prevents backward voltage from hitting 13.8 kV.',
      eeDetail: 'NFPA 70E Dual-End LOTO: Isolate East 480 V 2,000 A Main Breaker (zero reverse step-up hazard)',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: 4.45, y: 0, z: 0.62 };
        s.voltTargetBaseYaw = Math.PI / 2;
        s.voltAction = 'Transiting to East 480 V Switchboard for backfeed LOTO';
      },
      onTick: (s, u) => {
        if (u > 0.55) {
          s.voltArmTarget = EAST_MAIN_BREAKER_POS;
          s.voltAction = 'Applying East 480 V Main Breaker LOTO padlock #2';
        }
        if (u > 0.82 && !s.switchgear.eastMainLotoLocked) {
          s.switchgear.eastMainLotoLocked = true;
          s.voltCarryEastLock = false;
          s.logEvent('LOTO', 'East 480 V Main Breaker locked & tagged (zero backfeed guaranteed).', 'ok');
        }
      },
      onExit: (s) => {
        s.voltArmTarget = null;
      },
    });

    // 1C: VOLT-TECH performs Live-Dead-Live check at West takeoff & Center pad -> ESWC Verified!
    add({
      phase: 'PHASE_1_LOTO_PPG',
      durationSec: 4.5,
      station: 'CENTER_TX',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Live-Dead-Live Voltage Proof & Safety Clearance',
      plainSub: 'VOLT-TECH tests its detector on a live proving source, confirms 0 V on all phases, then re-proves.',
      eeDetail: 'NFPA 70E 120.5(7) Live-Dead-Live (ASTM F711 FRP Hot-Stick) → ESWC = TRUE',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: -5.4, y: 0, z: 1.45 };
        s.voltTargetBaseYaw = -Math.PI / 2;
        s.voltStickTool = 'LIVE_DEAD_LIVE_PROBE';
        s.voltAction = 'Live-Dead-Live verification via ASTM F711 fiberglass hot-stick';
      },
      onTick: (s, u) => {
        if (u < 0.28) {
          s.voltLdlState = 'PROVE_LIVE_1';
          s.voltStickTarget = { x: -6.4, y: 2.1, z: 1.45 };
        } else if (u < 0.72) {
          s.voltLdlState = 'TEST_DEAD';
          const ph = Math.min(2, Math.floor(((u - 0.28) / 0.44) * 3));
          s.voltStickTarget = { x: -7.9, y: 3.9, z: HV_PHASE_Z[ph] };
        } else if (u < 0.92) {
          s.voltLdlState = 'PROVE_LIVE_2';
          s.voltStickTarget = { x: -6.4, y: 2.1, z: 1.45 };
        } else {
          s.voltLdlState = 'VERIFIED_DEAD';
        }
      },
      onExit: (s) => {
        s.switchgear.eswcVerified = true;
        s.voltStickTool = 'STOWED';
        s.voltStickTarget = null;
        s.voltTargetBasePos = { x: -5.6, y: 0, z: 3.4 };
        s.voltTargetBaseYaw = 0.6;
        s.voltAction = 'ESWC Verified — Monitoring perimeter while mechanical crew builds';
        s.logEvent('ESWC', 'Live-Dead-Live PASS (0.0 V). Mechanical crew cleared onto concrete pad.', 'ok');
      },
    });

    // =========================================================================
    // PHASE 2: BARE SLAB GROUNDING GRID & STEEL TANK BASE SKID ANCHORING
    // =========================================================================
    if (this.mode !== 'MISSING_GROUND_GRID') {
      add({
        phase: 'PHASE_2_GROUND_GRID',
        durationSec: 4.5,
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_PAD',
        plainTitle: 'Bare Concrete Slab: Laying Copper Ground Grid & Rods',
        plainSub: 'Starting on an empty containment slab, DEX-MECH Cadwelds 4 corner ground rods and the perimeter copper loop.',
        eeDetail: 'IEEE 80 / IEEE 837: #4/0 AWG Cu perimeter loop + 4 corner Cadweld rods around bare slab',
        onEnter: (s) => {
          s.dexToolR = 'CADWELD_IGNITER';
          s.dexActionL = 'Holding graphite Cadweld mold';
          s.dexActionR = 'Firing exothermic Cadweld ground-rod welds';
        },
        onTick: (s, u) => {
          if (u > 0.14) {
            s.physics.setComponentPose('ground_grid_loop', COMPONENT_MAP['ground_grid_loop'].installedPose, 'INSTALLED');
          }
          const idx = Math.min(3, Math.floor(u * 4));
          const subU = u * 4 - idx;
          const wp = GROUND_ROD_POSITIONS[idx];
          const standOffX = wp.x < 0 ? wp.x - 1.1 : wp.x + 1.1;
          const standOffZ = wp.z < 0 ? wp.z - 0.7 : wp.z + 0.7;
          s.dexTargetBase = {
            pos: { x: standOffX, y: 0, z: standOffZ },
            yaw: Math.atan2(wp.x - standOffX, wp.z - standOffZ),
            mastHeightM: 0.98,
          };
          s.dexTargetTcpR = { x: wp.x, y: wp.y + 0.14, z: wp.z };
          s.dexTargetAxisR = { x: 0, y: -1, z: 0 };
          s.dexStatusR = subU > 0.42 && subU < 0.82 ? 'WELDING' : 'DRIVING';
          s.cadweldFlashActive = subU > 0.48 && subU < 0.76;
          s.cadweldFlashPos = { x: wp.x, y: wp.y + 0.16, z: wp.z };

          if (subU > 0.7) {
            const rId = `ground_rod_${idx + 1}`;
            s.physics.setComponentPose(rId, COMPONENT_MAP[rId].installedPose, 'TORQUED');
            const jId = `cadweld_rod_${idx + 1}`;
            if (!s.joints[jId].seated) {
              s.joints[jId].seated = true;
              s.joints[jId].torqueNm = 100;
            }
          }
        },
        onExit: (s) => {
          s.cadweldFlashActive = false;
          s.dexStatusR = 'OFF';
          s.dexTargetTcpR = null;
          s.physics.setComponentPose('ground_grid_loop', COMPONENT_MAP['ground_grid_loop'].installedPose, 'INSTALLED');
          for (let i = 1; i <= 4; i++) {
            s.physics.setComponentPose(`ground_rod_${i}`, COMPONENT_MAP[`ground_rod_${i}`].installedPose, 'TORQUED');
            s.joints[`cadweld_rod_${i}`].seated = true;
            s.joints[`cadweld_rod_${i}`].torqueNm = 100;
          }
          s.logEvent('GROUND', 'Bare slab perimeter #4/0 Cu loop & 4 corner Cadweld ground rods complete.', 'ok');
        },
      });
    } else {
      add({
        phase: 'PHASE_2_GROUND_GRID',
        durationSec: 2.0,
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_PAD',
        plainTitle: 'Ablation: Grounding Grid Omitted!',
        plainSub: 'Skipping copper ground rods & Cadweld bonding to test NETA Gate 1 ground fault detection.',
        eeDetail: 'MISSING_GROUND_GRID Ablation: R_g left unbonded at ~68 Ω (unsafe touch voltage!)',
        onEnter: (s) => {
          s.logEvent('WARN', 'Ablation: Skipping IEEE 80 ground grid installation.', 'warn');
        },
      });
    }

    // 2B: Set Heavy Steel Tank Base Skid onto Bare Concrete Pedestal, Bolt Seismic Anchors & Cadweld Diagonal Tank Pads!
    add({
      phase: 'PHASE_2_GROUND_GRID',
      durationSec: 5.0,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_PAD',
      plainTitle: 'Setting Steel Tank Base Skid & Anchoring to Bare Concrete Slab',
      plainSub: 'ATLAS hoists the 480 kg steel floor plate onto the yellow layout marks while DEX anchors & grounds it.',
      eeDetail: 'Site-Assembled Transformer (SAT): Steel I-Beam Skid + White-Epoxy Floor + Seismic Bolts + 2 Diagonal Cadwelds',
      onEnter: (s) => {
        s.atlasTool = 'RADIATOR_SPREADER';
        s.atlasTargetBasePos = { x: -3.55, y: 0, z: -3.25 };
        s.atlasTargetBaseYaw = 0.45;
        s.dexToolR = 'M16_TORQUE_WRENCH';
        s.dexTargetBase = { pos: { x: 1.85, y: 0, z: 2.15 }, yaw: -2.45, mastHeightM: 1.05 };
        s.atlasAction = 'Hoisting 480 kg steel tank base skid onto bare concrete slab';
        s.dexActionR = 'Bolting seismic anchors & Cadwelding diagonal tank pads';
      },
      onTick: (s, u) => {
        const spec = COMPONENT_MAP['tx_base_skid'];
        const pStart = spec.stagedPose.pos;
        const pMid: Vec3 = { x: 0.5, y: 2.65, z: -2.6 };
        const pEnd = spec.installedPose.pos;
        if (u < 0.46) {
          const k = smoothstep(u / 0.46);
          const cur = k < 0.5 ? lerpVec3(pStart, pMid, k * 2) : lerpVec3(pMid, pEnd, (k - 0.5) * 2);
          s.atlasHoldingId = 'tx_base_skid';
          s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.45, z: cur.z };
          s.physics.setComponentPose('tx_base_skid', { pos: cur, quat: Q_IDENTITY }, 'CARRIED_ATLAS');
        } else {
          s.physics.setComponentPose('tx_base_skid', spec.installedPose, 'INSTALLED');
          // Retract ATLAS spreader cleanly UP before clearing hold
          s.atlasTargetTcp = { x: pEnd.x, y: pEnd.y + 1.55, z: pEnd.z };
          if (u > 0.54) s.atlasHoldingId = null;

          if (u < 0.68) {
            s.dexToolR = 'M16_TORQUE_WRENCH';
            s.dexTargetTcpR = { x: 1.06, y: 0.34, z: 0.54 };
            s.dexTargetAxisR = { x: 0, y: -1, z: 0 };
            s.dexStatusR = 'DRIVING';
            if (u > 0.64) {
              s.joints['tx_base_anchors'].seated = true;
              s.joints['tx_base_anchors'].torqueNm = 95;
            }
          } else if (s.mode !== 'MISSING_GROUND_GRID') {
            s.dexToolR = 'CADWELD_IGNITER';
            const padIdx = u < 0.84 ? 1 : 0;
            const wp = TANK_GROUND_PADS[padIdx];
            s.dexTargetBase =
              padIdx === 1
                ? { pos: { x: 2.05, y: 0, z: 1.85 }, yaw: -2.3, mastHeightM: 1.0 }
                : { pos: { x: -2.15, y: 0, z: -2.05 }, yaw: 0.72, mastHeightM: 1.0 };
            s.dexTargetTcpR = { x: wp.x, y: wp.y + 0.08, z: wp.z };
            s.dexTargetAxisR = { x: 0, y: -1, z: 0 };
            const subW = padIdx === 1 ? (u - 0.68) / 0.16 : (u - 0.84) / 0.16;
            s.dexStatusR = subW > 0.35 && subW < 0.8 ? 'WELDING' : 'DRIVING';
            s.cadweldFlashActive = subW > 0.42 && subW < 0.76;
            s.cadweldFlashPos = { x: wp.x, y: wp.y + 0.1, z: wp.z };
            if (subW > 0.7) {
              const jId = padIdx === 1 ? 'cadweld_tank_2' : 'cadweld_tank_1';
              s.joints[jId].seated = true;
              s.joints[jId].torqueNm = 100;
            }
          }
        }
      },
      onExit: (s) => {
        s.atlasHoldingId = null;
        s.cadweldFlashActive = false;
        s.dexStatusR = 'OFF';
        s.dexTargetTcpR = null;
        s.physics.setComponentPose('tx_base_skid', COMPONENT_MAP['tx_base_skid'].installedPose, 'TORQUED');
        s.joints['tx_base_anchors'].seated = true;
        s.joints['tx_base_anchors'].torqueNm = 95;
        if (s.mode !== 'MISSING_GROUND_GRID') {
          s.joints['cadweld_tank_1'].seated = true;
          s.joints['cadweld_tank_1'].torqueNm = 100;
          s.joints['cadweld_tank_2'].seated = true;
          s.joints['cadweld_tank_2'].torqueNm = 100;
          s.logEvent('BASE', 'Steel tank base skid anchored to concrete slab & bonded (6/6 Cadweld joints, R_g ≈ 2.8 Ω).', 'ok');
        } else {
          s.logEvent('BASE', 'Steel tank base skid anchored to concrete slab (ground grid omitted!).', 'warn');
        }
      },
    });

    // =========================================================================
    // PHASE 2B: MODULAR 3-PHASE CRGO IRON CORE & CONCENTRIC COPPER COIL ACTIVE PART
    // =========================================================================
    // 2B-1: Set Bottom CRGO Silicon-Steel Core Yoke
    add({
      phase: 'PHASE_2B_CORE_COILS',
      durationSec: 3.4,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_CORE',
      plainTitle: 'Building the Transformer Core: Bottom Laminated Steel Yoke',
      plainSub: 'ATLAS seats the grain-oriented silicon-steel bottom yoke on insulating pressboard blocks inside the floor plate.',
      eeDetail: 'IEEE C57.12.00 Active Part: Step-Lap CRGO Bottom Core Yoke (320 kg) on Kraft Pressboard Feet',
      onEnter: (s) => {
        s.atlasTool = 'RADIATOR_SPREADER';
        s.atlasTargetBasePos = { x: -3.55, y: 0, z: -3.25 };
        s.atlasTargetBaseYaw = 0.45;
        s.dexTargetBase = { pos: { x: 1.05, y: 0, z: 2.15 }, yaw: Math.PI - 0.35, mastHeightM: 1.15 };
        s.atlasAction = 'Hoisting 320 kg CRGO bottom core yoke onto base skid';
        s.dexActionR = 'Verifying bottom yoke alignment & pressboard insulation blocks';
      },
      onTick: (s, u) => {
        const spec = COMPONENT_MAP['tx_core_bottom_yoke'];
        const pStart = spec.stagedPose.pos;
        const pMid: Vec3 = { x: -0.95, y: 2.45, z: -2.5 };
        const pEnd = spec.installedPose.pos;
        if (u < 0.65) {
          const k = smoothstep(u / 0.65);
          const cur = k < 0.5 ? lerpVec3(pStart, pMid, k * 2) : lerpVec3(pMid, pEnd, (k - 0.5) * 2);
          s.atlasHoldingId = 'tx_core_bottom_yoke';
          s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.36, z: cur.z };
          s.physics.setComponentPose('tx_core_bottom_yoke', { pos: cur, quat: Q_IDENTITY }, 'CARRIED_ATLAS');
        } else {
          s.physics.setComponentPose('tx_core_bottom_yoke', spec.installedPose, 'TORQUED');
          s.atlasTargetTcp = { x: pEnd.x, y: pEnd.y + 1.55, z: pEnd.z };
          if (u > 0.76) s.atlasHoldingId = null;
        }
      },
      onExit: (s) => {
        s.atlasHoldingId = null;
        s.physics.setComponentPose('tx_core_bottom_yoke', COMPONENT_MAP['tx_core_bottom_yoke'].installedPose, 'TORQUED');
        s.logEvent('CORE', 'Bottom CRGO laminated silicon-steel core yoke seated on Kraft pressboard blocks.', 'ok');
      },
    });

    // 2B-2..4: Stack Phase A, Phase B, Phase C Concentric LV/HV Copper Coil Modules!
    (['a', 'b', 'c'] as const).forEach((ph, idx) => {
      const id = `tx_phase_${ph}_coil`;
      const phLabel = ph.toUpperCase();
      const spec = COMPONENT_MAP[id];
      add({
        phase: 'PHASE_2B_CORE_COILS',
        durationSec: 3.3,
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_CORE',
        plainTitle: `Stacking Phase ${phLabel} Copper Winding Module (${idx + 1} of 3)`,
        plainSub: 'Each phase packs a 480 V inner coil, pressboard barrier, and stacked 13.8 kV copper disc windings on an iron leg.',
        eeDetail: `Phase ${phLabel} Concentric Core-Coil (265 kg): Inner 480 V Helical LV + Kraft Duct + Outer 13.8 kV Disc HV`,
        onEnter: (s) => {
          s.atlasTool = 'RADIATOR_SPREADER';
          s.atlasTargetBasePos = { x: -3.55, y: 0, z: -3.25 };
          s.atlasTargetBaseYaw = 0.45;
          s.dexTargetBase = { pos: { x: spec.installedPose.pos.x + 0.65, y: 0, z: 2.15 }, yaw: Math.PI - 0.25, mastHeightM: 1.45 };
          s.atlasAction = `Hoisting Phase ${phLabel} concentric LV/HV copper coil (265 kg)`;
          s.dexActionR = `Guiding Phase ${phLabel} coil stack onto CRGO bottom yoke`;
        },
        onTick: (s, u) => {
          const pStart = spec.stagedPose.pos;
          const pHover: Vec3 = { x: spec.installedPose.pos.x, y: 2.65, z: spec.installedPose.pos.z };
          const pEnd = spec.installedPose.pos;
          if (u < 0.72) {
            const k = smoothstep(u / 0.72);
            const cur = k < 0.55 ? lerpVec3(pStart, pHover, k / 0.55) : lerpVec3(pHover, pEnd, (k - 0.55) / 0.45);
            if (k < 0.55) cur.y += Math.sin((k / 0.55) * Math.PI) * 0.45;
            s.atlasHoldingId = id;
            s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.72, z: cur.z };
            s.physics.setComponentPose(id, { pos: cur, quat: Q_IDENTITY }, 'CARRIED_ATLAS');
          } else {
            s.physics.setComponentPose(id, spec.installedPose, 'TORQUED');
            s.atlasTargetTcp = { x: pEnd.x, y: pEnd.y + 1.55, z: pEnd.z };
            if (u > 0.82) s.atlasHoldingId = null;
          }
        },
        onExit: (s) => {
          s.atlasHoldingId = null;
          s.physics.setComponentPose(id, spec.installedPose, 'TORQUED');
          if (idx === 2) {
            s.logEvent('CORE', 'All 3 concentric 480 V / 13.8 kV copper coil stacks (Phase A, B, C) seated!', 'ok');
          }
        },
      });
    });

    // 2B-5: Lock Top CRGO Core Yoke & Torque Core-Clamp Tie-Rods
    add({
      phase: 'PHASE_2B_CORE_COILS',
      durationSec: 3.5,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_CORE',
      plainTitle: 'Closing the Magnetic Core: Top Laminated Yoke & Tie-Clamps',
      plainSub: 'ATLAS bridges all three coil legs with the top iron yoke while DEX torques the axial coil clamping bolts.',
      eeDetail: 'CRGO Top Yoke (310 kg) + Axial Press-Rings & Structural Tie-Clamps (85 N·m short-circuit bracing)',
      onEnter: (s) => {
        s.atlasTool = 'RADIATOR_SPREADER';
        s.atlasTargetBasePos = { x: -3.55, y: 0, z: -3.25 };
        s.atlasTargetBaseYaw = 0.45;
        s.dexToolR = 'M16_TORQUE_WRENCH';
        s.dexTargetBase = { pos: { x: 0.75, y: 0, z: 2.05 }, yaw: Math.PI - 0.35, mastHeightM: 1.88 };
        s.atlasAction = 'Lowering 310 kg CRGO top yoke across all 3 core limbs';
        s.dexActionR = 'Torquing core-clamp tie-bolts to 85 N·m';
      },
      onTick: (s, u) => {
        const spec = COMPONENT_MAP['tx_core_top_yoke'];
        const pStart = spec.stagedPose.pos;
        const pHover: Vec3 = { x: 0.0, y: 2.95, z: 0.0 };
        const pEnd = spec.installedPose.pos;
        if (u < 0.56) {
          const k = smoothstep(u / 0.56);
          const cur = k < 0.55 ? lerpVec3(pStart, pHover, k / 0.55) : lerpVec3(pHover, pEnd, (k - 0.55) / 0.45);
          s.atlasHoldingId = 'tx_core_top_yoke';
          s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.34, z: cur.z };
          s.physics.setComponentPose('tx_core_top_yoke', { pos: cur, quat: Q_IDENTITY }, 'CARRIED_ATLAS');
        } else {
          s.physics.setComponentPose('tx_core_top_yoke', spec.installedPose, 'INSTALLED');
          s.atlasTargetTcp = { x: pEnd.x, y: pEnd.y + 1.15, z: pEnd.z };
          if (u > 0.65) s.atlasHoldingId = null;
          s.dexTargetTcpR = { x: 0.0, y: 2.12, z: 0.28 };
          s.dexTargetAxisR = { x: -0.35, y: -0.45, z: -0.82 };
          s.dexStatusR = 'DRIVING';
          if (u > 0.88) {
            s.joints['tx_core_tie_bolts'].seated = true;
            s.joints['tx_core_tie_bolts'].torqueNm = 85;
            s.physics.setComponentStatus('tx_core_top_yoke', 'TORQUED');
          }
        }
      },
      onExit: (s) => {
        s.atlasHoldingId = null;
        s.dexStatusR = 'OFF';
        s.dexTargetTcpR = null;
        s.physics.setComponentPose('tx_core_top_yoke', COMPONENT_MAP['tx_core_top_yoke'].installedPose, 'TORQUED');
        s.joints['tx_core_tie_bolts'].seated = true;
        s.joints['tx_core_tie_bolts'].torqueNm = 85;
        s.logEvent('CORE', 'Closed 3-phase magnetic core clamped to 85 N·m (short-circuit braced).', 'ok');
      },
    });

    // 2B-6: Bolt Internal 13.8 kV Delta & 480Y/277 V Wye Copper Buswork + 5-Tap DETC Selector Bar!
    add({
      phase: 'PHASE_2B_CORE_COILS',
      durationSec: 3.2,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_CORE',
      plainTitle: 'Wiring Internal Delta/Wye Copper Leads & 5-Tap Selector Bar',
      plainSub: 'Before closing the steel tank, DEX ties the 3 coils into a 13.8 kV Delta primary and 480Y/277 V Wye secondary.',
      eeDetail: 'Dyn1 Internal Connections: 13.8 kV Δ Rail + 5-Tap DETC Contacts + 480Y/277 V Star-Point (X0) Bar',
      onEnter: (s) => {
        s.dexToolR = 'M16_TORQUE_WRENCH';
        s.dexTargetBase = { pos: { x: 0.65, y: 0, z: 2.05 }, yaw: Math.PI - 0.3, mastHeightM: 2.02 };
        s.atlasAction = 'Staging North tank wall panel from vertical stillage';
        s.dexActionR = 'Bolting internal Dyn1 copper bus leads & 5-tap DETC bar';
      },
      onTick: (s, u) => {
        const spec = COMPONENT_MAP['tx_internal_bus_detc'];
        if (u < 0.42) {
          const cur = lerpVec3(spec.stagedPose.pos, spec.installedPose.pos, smoothstep(u / 0.42));
          cur.y += Math.sin(smoothstep(u / 0.42) * Math.PI) * 0.65;
          s.physics.setComponentPose('tx_internal_bus_detc', { pos: cur, quat: Q_IDENTITY }, 'CARRIED_DEX');
        } else {
          s.physics.setComponentPose('tx_internal_bus_detc', spec.installedPose, 'INSTALLED');
          s.dexTargetTcpR = { x: 0.0, y: 2.2, z: 0.32 };
          s.dexTargetAxisR = { x: -0.25, y: -0.35, z: -0.9 };
          s.dexStatusR = 'DRIVING';
          if (u > 0.84) {
            s.joints['tx_internal_delta_wye_bus'].seated = true;
            s.joints['tx_internal_delta_wye_bus'].torqueNm = 45;
            s.physics.setComponentStatus('tx_internal_bus_detc', 'TORQUED');
          }
        }
      },
      onExit: (s) => {
        s.dexStatusR = 'OFF';
        s.dexTargetTcpR = null;
        s.physics.setComponentPose('tx_internal_bus_detc', COMPONENT_MAP['tx_internal_bus_detc'].installedPose, 'TORQUED');
        s.joints['tx_internal_delta_wye_bus'].seated = true;
        s.joints['tx_internal_delta_wye_bus'].torqueNm = 45;
        s.logEvent('CORE', 'Internal Dyn1 Delta/Wye copper buswork & 5-tap DETC bar torqued (45 N·m).', 'ok');
      },
    });

    // =========================================================================
    // PHASE 2C: BOLTED MODULAR STEEL TANK WALL PANELS (4) & BOLTED TOP COVER PLATE
    // =========================================================================
    // Install North -> West -> East -> South LAST so viewer watches the gleaming copper coils right up until the front panel closes!
    const panelSequence: {
      id: string;
      name: string;
      sub: string;
      dexPos: Vec3;
      dexYaw: number;
      atlasPos: Vec3;
      atlasYaw: number;
      hoverOff: Vec3;
    }[] = [
      {
        id: 'tx_panel_north',
        name: 'North Tank Wall Panel (1 of 4)',
        sub: 'White-epoxy interior, ANSI 70 exterior, and pre-welded DN80 radiator valves seat onto the Viton base gasket.',
        dexPos: { x: 0.95, y: 0, z: -2.25 },
        dexYaw: 0,
        atlasPos: { x: -3.55, y: 0, z: -3.25 },
        atlasYaw: 0.45,
        hoverOff: { x: 0, y: 1.5, z: -0.45 },
      },
      {
        id: 'tx_panel_west',
        name: 'West HV Tank Wall Panel (2 of 4)',
        sub: 'Carries the marshalling relay cabinet, external yellow DETC tap wheel, and cantilevered surge-arrester brackets.',
        dexPos: { x: -2.35, y: 0, z: 1.55 },
        dexYaw: Math.PI - 0.72,
        atlasPos: { x: -3.55, y: 0, z: -3.25 },
        atlasYaw: 0.45,
        hoverOff: { x: -0.55, y: 1.45, z: 0 },
      },
      {
        id: 'tx_panel_east',
        name: 'East LV Tank Wall Panel (3 of 4)',
        sub: 'Carries the heavy 2,000 A low-voltage busway throat facing the East copper bus duct and switchboard.',
        dexPos: { x: 2.35, y: 0, z: 1.55 },
        dexYaw: -Math.PI + 0.72,
        atlasPos: { x: -3.55, y: 0, z: -3.25 },
        atlasYaw: 0.45,
        hoverOff: { x: 0.55, y: 1.45, z: 0 },
      },
      {
        id: 'tx_panel_south',
        name: 'South Front Tank Wall Panel (4 of 4)',
        sub: 'Closing the front steel wall seals the 3-phase copper windings inside the oil-tight modular tank enclosure.',
        dexPos: { x: 0.95, y: 0, z: 2.25 },
        dexYaw: Math.PI,
        atlasPos: { x: -3.55, y: 0, z: 3.45 },
        atlasYaw: Math.PI - 0.45,
        hoverOff: { x: 0, y: 1.5, z: 0.45 },
      },
    ];

    for (const pInfo of panelSequence) {
      const spec = COMPONENT_MAP[pInfo.id];
      const jId = `${pInfo.id}_flange`;
      add({
        phase: 'PHASE_2C_TANK_PANELS',
        durationSec: 3.4,
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_CORE',
        plainTitle: `Bolting Modular Steel ${pInfo.name}`,
        plainSub: pInfo.sub,
        eeDetail: `Site-Assembled Tank Enclosure: ${spec.label} → Viton Gasket Flange Bolts @ 65 N·m`,
        onEnter: (s) => {
          s.atlasTool = 'RADIATOR_SPREADER';
          s.atlasTargetBasePos = { ...pInfo.atlasPos };
          s.atlasTargetBaseYaw = pInfo.atlasYaw;
          s.dexToolR = 'M16_TORQUE_WRENCH';
          s.dexTargetBase = { pos: { ...pInfo.dexPos }, yaw: pInfo.dexYaw, mastHeightM: 1.45 };
          s.atlasAction = `Hoisting ${pInfo.name} (${spec.massKg} kg)`;
          s.dexActionR = `Sealing & bolting ${pInfo.name} Viton flange (65 N·m)`;
        },
        onTick: (s, u) => {
          const pStart = spec.stagedPose.pos;
          const pHover: Vec3 = {
            x: spec.installedPose.pos.x + pInfo.hoverOff.x,
            y: spec.installedPose.pos.y + pInfo.hoverOff.y,
            z: spec.installedPose.pos.z + pInfo.hoverOff.z,
          };
          const pEnd = spec.installedPose.pos;
          if (u < 0.56) {
            const k = smoothstep(u / 0.56);
            const cur = k < 0.55 ? lerpVec3(pStart, pHover, k / 0.55) : lerpVec3(pHover, pEnd, (k - 0.55) / 0.45);
            const curQ = slerpQuat(spec.stagedPose.quat, spec.installedPose.quat, Math.min(1, k * 1.4));
            s.atlasHoldingId = pInfo.id;
            s.atlasTargetTcp = { x: cur.x, y: cur.y + 1.05, z: cur.z };
            s.physics.setComponentPose(pInfo.id, { pos: cur, quat: curQ }, 'CARRIED_ATLAS');
          } else {
            s.physics.setComponentPose(pInfo.id, spec.installedPose, 'INSTALLED');
            // Lift spreader cleanly above wall top before releasing!
            s.atlasTargetTcp = { x: pEnd.x, y: TX_ROOF_Y + 1.15, z: pEnd.z };
            if (u > 0.66) s.atlasHoldingId = null;
            const fj = s.joints[jId];
            s.dexTargetTcpR = { x: fj.worldPos.x, y: fj.worldPos.y, z: fj.worldPos.z };
            s.dexTargetAxisR = { x: -fj.worldPos.x * 0.4, y: 0, z: -fj.worldPos.z * 0.4 };
            s.dexStatusR = 'DRIVING';
            if (u > 0.88) {
              fj.seated = true;
              fj.torqueNm = 65;
              s.physics.setComponentStatus(pInfo.id, 'TORQUED');
            }
          }
        },
        onExit: (s) => {
          s.atlasHoldingId = null;
          s.dexStatusR = 'OFF';
          s.dexTargetTcpR = null;
          s.physics.setComponentPose(pInfo.id, spec.installedPose, 'TORQUED');
          s.joints[jId].seated = true;
          s.joints[jId].torqueNm = 65;
        },
      });
    }

    // 2C-5: Lower & Bolt the Top Tank Cover Plate (with 3 HV Turrets & Twin Conservator A-Frames!)
    add({
      phase: 'PHASE_2C_TANK_PANELS',
      durationSec: 4.0,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_PAD',
      plainTitle: 'Sealing the Tank: Bolted Top Cover, HV Turrets & A-Frames',
      plainSub: 'ATLAS rotates the 260 kg steel lid horizontal and seats it atop all four walls while DEX seals the perimeter.',
      eeDetail: 'Bolted Tank Top Cover Plate (36× M16 @ 65 N·m) + 3 Raised HV Turrets + Twin Conservator A-Frames',
      onEnter: (s) => {
        s.atlasTool = 'RADIATOR_SPREADER';
        s.atlasTargetBasePos = { x: -3.55, y: 0, z: -3.25 };
        s.atlasTargetBaseYaw = 0.45;
        s.dexToolR = 'M16_TORQUE_WRENCH';
        s.dexTargetBase = { pos: { x: 1.05, y: 0, z: 2.15 }, yaw: Math.PI - 0.3, mastHeightM: 2.18 };
        s.atlasAction = 'Hoisting & rotating 260 kg bolted tank top cover horizontal';
        s.dexActionR = 'Star-torquing 36× M16 Viton cover flange bolts (65 N·m)';
      },
      onTick: (s, u) => {
        const spec = COMPONENT_MAP['tx_top_cover'];
        const pStart = spec.stagedPose.pos;
        const pHover: Vec3 = { x: 0.0, y: TX_ROOF_Y + 1.25, z: 0.0 };
        const pEnd = spec.installedPose.pos;
        if (u < 0.56) {
          const k = smoothstep(u / 0.56);
          const cur = k < 0.58 ? lerpVec3(pStart, pHover, k / 0.58) : lerpVec3(pHover, pEnd, (k - 0.58) / 0.42);
          const curQ = slerpQuat(spec.stagedPose.quat, spec.installedPose.quat, Math.min(1, k * 1.35));
          s.atlasHoldingId = 'tx_top_cover';
          s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.65, z: cur.z };
          s.physics.setComponentPose('tx_top_cover', { pos: cur, quat: curQ }, 'CARRIED_ATLAS');
        } else {
          s.physics.setComponentPose('tx_top_cover', spec.installedPose, 'INSTALLED');
          s.atlasTargetTcp = { x: pEnd.x, y: TX_ROOF_Y + 1.65, z: pEnd.z };
          if (u > 0.66) s.atlasHoldingId = null;
          s.dexTargetTcpR = { x: 0.0, y: TX_ROOF_Y + 0.1, z: 0.78 };
          s.dexTargetAxisR = { x: -0.3, y: -0.65, z: -0.7 };
          s.dexStatusR = 'DRIVING';
          if (u > 0.88) {
            s.joints['tx_top_cover_flange'].seated = true;
            s.joints['tx_top_cover_flange'].torqueNm = 65;
            s.physics.setComponentStatus('tx_top_cover', 'TORQUED');
          }
        }
      },
      onExit: (s) => {
        s.atlasHoldingId = null;
        s.dexStatusR = 'OFF';
        s.dexTargetTcpR = null;
        s.physics.setComponentPose('tx_top_cover', COMPONENT_MAP['tx_top_cover'].installedPose, 'TORQUED');
        s.joints['tx_top_cover_flange'].seated = true;
        s.joints['tx_top_cover_flange'].torqueNm = 65;
        s.logEvent('TANK', 'Modular transformer tank enclosure sealed (4 walls + bolted top cover @ 65 N·m)!', 'ok');
      },
    });

    // =========================================================================
    // PHASE 3: 4× FINNED OIL RADIATORS, CONSERVATOR, 5° BUCHHOLZ & BREATHER
    // =========================================================================
    const radList = ['rad_nw', 'rad_ne', 'rad_sw', 'rad_se'];
    radList.forEach((radId, rIdx) => {
      const spec = COMPONENT_MAP[radId];
      const isNorth = rIdx < 2;
      const signZ = isNorth ? -1 : 1;
      add({
        phase: 'PHASE_3_RADIATORS_CONSERVATOR',
        durationSec: 4.0,
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_PAD',
        plainTitle: `Mounting External Oil Radiator ${rIdx + 1} of 4 (140 kg)`,
        plainSub: 'ATLAS hoists the finned cooler onto the wall panel flanges while DEX seals gaskets & star-torques M16 bolts.',
        eeDetail: `IEEE C57.93 Dress-Out: ${spec.label} → 16× M16 Class 8.8 @ 65 N·m (DN80 butterfly valves)`,
        onEnter: (s) => {
          s.atlasTool = 'RADIATOR_SPREADER';
          s.atlasTargetBasePos = isNorth ? { x: -3.55, y: 0, z: -3.25 } : { x: -3.45, y: 0, z: 3.55 };
          s.atlasTargetBaseYaw = isNorth ? 0.35 : Math.PI - 0.35;
          s.dexToolR = 'M16_TORQUE_WRENCH';
          s.dexTargetBase = {
            pos: { x: spec.installedPose.pos.x + (rIdx % 2 === 0 ? -0.95 : 0.95), y: 0, z: signZ * 2.25 },
            yaw: isNorth ? 0 : Math.PI,
            mastHeightM: 1.55,
          };
          s.atlasAction = `Hoisting ${spec.id.toUpperCase()} (140 kg) onto DN80 flanges`;
          s.dexActionR = `Cross-torquing ${spec.id.toUpperCase()} M16 flanges (65 N·m)`;
        },
        onTick: (s, u) => {
          const pStart = spec.stagedPose.pos;
          const pMid: Vec3 = { x: (pStart.x + spec.installedPose.pos.x) * 0.5, y: 3.25, z: isNorth ? -2.9 : 2.35 };
          const pEnd = spec.installedPose.pos;
          if (u < 0.52) {
            const k = smoothstep(u / 0.52);
            const cur = k < 0.5 ? lerpVec3(pStart, pMid, k * 2) : lerpVec3(pMid, pEnd, (k - 0.5) * 2);
            const curQ = slerpQuat(spec.stagedPose.quat, spec.installedPose.quat, k);
            s.atlasHoldingId = radId;
            s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.85, z: cur.z };
            s.physics.setComponentPose(radId, { pos: cur, quat: curQ }, 'CARRIED_ATLAS');
            s.dexStatusR = 'OFF';
          } else {
            s.physics.setComponentPose(radId, spec.installedPose, 'INSTALLED');
            s.atlasTargetTcp = { x: pEnd.x, y: pEnd.y + 0.92, z: pEnd.z };
            s.dexActiveCompId = radId;
            const flangeTop = s.joints[`${radId}_flange_top`];
            const flangeBot = s.joints[`${radId}_flange_bot`];
            const isBot = u > 0.75;
            const fj = isBot ? flangeBot : flangeTop;
            s.dexTargetTcpR = { x: fj.worldPos.x, y: fj.worldPos.y, z: fj.worldPos.z + signZ * 0.14 };
            s.dexTargetAxisR = { x: 0, y: 0, z: -signZ };
            s.dexStatusR = 'DRIVING';
            if (u > 0.72) {
              flangeTop.seated = true;
              flangeTop.torqueNm = 65;
            }
            if (u > 0.92) {
              flangeBot.seated = true;
              flangeBot.torqueNm = 65;
              s.atlasHoldingId = null;
              s.physics.setComponentStatus(radId, 'TORQUED');
            }
          }
        },
        onExit: (s) => {
          s.atlasHoldingId = null;
          s.dexStatusR = 'OFF';
          s.dexTargetTcpR = null;
          s.dexActiveCompId = null;
          s.physics.setComponentPose(radId, spec.installedPose, 'TORQUED');
          s.joints[`${radId}_flange_top`].seated = true;
          s.joints[`${radId}_flange_top`].torqueNm = 65;
          s.joints[`${radId}_flange_bot`].seated = true;
          s.joints[`${radId}_flange_bot`].torqueNm = 65;
          if (rIdx === 3) {
            s.switchgear.radiatorValvesOpenFrac = 1.0;
            s.logEvent('DRESS', 'All 4×140 kg oil radiators mounted & DN80 butterfly valves rotated OPEN.', 'ok');
          }
        },
      });
    });

    // 3B: Conservator Tank, 5° Buchholz Gas Relay & Silica-Gel Breather
    add({
      phase: 'PHASE_3_RADIATORS_CONSERVATOR',
      durationSec: 5.2,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_CLOSE',
      plainTitle: 'Installing Conservator Tank & 5° Buchholz Gas Relay',
      plainSub: 'The overhead expansion tank lets oil breathe; the sloped Buchholz pipe catches any internal fault gas.',
      eeDetail: 'IEEE C57.93: 115 kg Conservator + 5° Upward Buchholz Relay (arrow → conservator) + Silica Breather',
      onEnter: (s) => {
        s.atlasTool = 'RADIATOR_SPREADER';
        s.atlasTargetBasePos = { x: -3.55, y: 0, z: -3.25 };
        s.atlasTargetBaseYaw = 0.45;
        s.dexTargetBase = { pos: { x: 2.15, y: 0, z: -2.05 }, yaw: -0.75, mastHeightM: 2.35 };
        s.dexToolR = 'M16_TORQUE_WRENCH';
        s.atlasAction = 'Hoisting 115 kg Conservator onto twin roof A-frames';
        s.dexActionR = 'Bolting 5° Buchholz relay & silica-gel breather';
      },
      onTick: (s, u) => {
        const cons = COMPONENT_MAP['conservator_tank'];
        const buch = COMPONENT_MAP['buchholz_relay'];
        const brth = COMPONENT_MAP['silica_breather'];
        if (u < 0.48) {
          const k = smoothstep(u / 0.48);
          const cur = lerpVec3(cons.stagedPose.pos, cons.installedPose.pos, k);
          cur.y += Math.sin(k * Math.PI) * 1.1;
          const curQ = slerpQuat(cons.stagedPose.quat, cons.installedPose.quat, k);
          s.atlasHoldingId = 'conservator_tank';
          s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.42, z: cur.z };
          s.physics.setComponentPose('conservator_tank', { pos: cur, quat: curQ }, 'CARRIED_ATLAS');
        } else {
          s.atlasHoldingId = null;
          s.physics.setComponentPose('conservator_tank', cons.installedPose, 'TORQUED');
          s.atlasTargetTcp = { x: -1.2, y: 4.1, z: -2.2 };
          if (u > 0.56) {
            s.physics.setComponentPose('buchholz_relay', buch.installedPose, 'INSTALLED');
            s.dexTargetTcpR = { x: 0.42, y: 2.66, z: -0.25 };
            s.dexTargetAxisR = { x: -0.8, y: -0.2, z: 0.55 };
            s.dexStatusR = 'DRIVING';
          }
          if (u > 0.78) {
            s.physics.setComponentStatus('buchholz_relay', 'TORQUED');
            s.joints['buchholz_flange'].seated = true;
            s.joints['buchholz_flange'].torqueNm = 45;
            s.physics.setComponentPose('silica_breather', brth.installedPose, 'TORQUED');
          }
        }
      },
      onExit: (s) => {
        s.dexStatusR = 'OFF';
        s.dexTargetTcpR = null;
        s.physics.setComponentPose('conservator_tank', COMPONENT_MAP['conservator_tank'].installedPose, 'TORQUED');
        s.physics.setComponentPose('buchholz_relay', COMPONENT_MAP['buchholz_relay'].installedPose, 'TORQUED');
        s.physics.setComponentPose('silica_breather', COMPONENT_MAP['silica_breather'].installedPose, 'TORQUED');
        s.joints['buchholz_flange'].seated = true;
        s.joints['buchholz_flange'].torqueNm = 45;
        s.logEvent('DRESS', 'Conservator, 5°-sloped Buchholz relay & silica breather seated.', 'ok');
      },
    });

    // =========================================================================
    // PHASE 4: ZERO-CANTILEVER 15 kV PORCELAIN HV BUSHINGS + DRAW-LEADS + LV + ARRESTERS
    // =========================================================================
    (['hv_bushing_h1', 'hv_bushing_h2', 'hv_bushing_h3'] as const).forEach((bId, bIdx) => {
      const spec = COMPONENT_MAP[bId];
      const isRecoveryTilt = this.mode === 'FULL_RECOVERY' && bId === 'hv_bushing_h2';
      add({
        phase: 'PHASE_4_BUSHINGS_ARRESTERS',
        durationSec: isRecoveryTilt ? 6.2 : 4.6,
        station: 'CENTER_TX',
        focus: 'FOCUS_CENTER_CLOSE',
        plainTitle: `Setting 15 kV Porcelain Bushing H${bIdx + 1} & Pulling Copper Draw-Lead`,
        plainSub: 'Glazed porcelain cracks if tilted — ATLAS lowers it dead-vertical while DEX pulls the internal winding lead.',
        eeDetail: `IEEE C57.93: ${spec.label} · Zero-Cantilever Hoist (≤ 2.0°) + Hollow-Stem Draw-Lead + 6× M12 @ 35 N·m`,
        onEnter: (s) => {
          s.atlasTool = 'BUSHING_VERTICAL_SLING';
          s.atlasTargetBasePos = { x: -3.55, y: 0, z: -3.25 };
          s.atlasTargetBaseYaw = 0.5;
          s.dexTargetBase = { pos: { x: -1.75, y: 0, z: spec.installedPose.pos.z + 1.45 }, yaw: 2.35, mastHeightM: 2.4 };
          s.dexToolL = 'PARALLEL_GRIPPER';
          s.dexToolR = 'M16_TORQUE_WRENCH';
          s.atlasAction = `Zero-cantilever vertical hoist: H${bIdx + 1} (45 kg porcelain)`;
          s.dexActionL = `Pulling internal braided copper draw-lead up H${bIdx + 1}`;
          s.dexActionR = `Torquing H${bIdx + 1} turret flange (35 N·m)`;
        },
        onTick: (s, u) => {
          const pStaged = spec.stagedPose.pos;
          const pHover: Vec3 = { x: spec.installedPose.pos.x, y: spec.installedPose.pos.y + 1.15, z: spec.installedPose.pos.z };
          const pSeat = spec.installedPose.pos;
          s.atlasHoldingId = bId;
          s.dexActiveCompId = bId;

          if (u < 0.34) {
            const k = smoothstep(u / 0.34);
            const cur = lerpVec3(pStaged, pHover, k);
            cur.y += Math.sin(k * Math.PI) * 0.55;
            s.atlasHoistTiltDeg = 0.3;
            s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.62, z: cur.z };
            s.physics.setComponentPose(bId, { pos: cur, quat: Q_IDENTITY }, 'CARRIED_ATLAS');
          } else if (isRecoveryTilt && u >= 0.34 && u < 0.58) {
            // FULL_RECOVERY Fault #1: Wind/sway induces 1.9° tilt -> verticality guard halts descent & re-centers!
            const phaseK = (u - 0.34) / 0.24;
            const swayDeg = phaseK < 0.45 ? lerp(0.3, 1.9, phaseK / 0.45) : lerp(1.9, 0.1, (phaseK - 0.45) / 0.55);
            s.atlasHoistTiltDeg = Number(swayDeg.toFixed(1));
            s.physics.setFaultHighlighted(bId, phaseK < 0.72);
            const qTilt = quatFromAxisAngle(0, 0, 1, (swayDeg * Math.PI) / 180);
            const cur = { x: pHover.x, y: pHover.y - 0.25, z: pHover.z };
            s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.62, z: cur.z };
            s.physics.setComponentPose(bId, { pos: cur, quat: qTilt }, 'CARRIED_ATLAS');
            s.plainTitle = 'Fault Caught: H2 Porcelain Sway (1.9°) — Re-Centering Vertical!';
            s.plainSub = 'Self-leveling sling pauses descent before turret contact to prevent cracking the porcelain skirt.';
            s.atlasAction = 'FAULT RECOVERY: Self-leveling H2 back to 0.1° vertical!';
            if (phaseK > 0.7 && phaseK < 0.78 && s.faultsRecovered === 0) {
              s.faultsRecovered++;
              s.logEvent('RECOVER', 'H2 porcelain tilt excursion (1.9°) arrested & re-leveled to 0.1° before seating.', 'ok');
            }
          } else {
            const seatStart = isRecoveryTilt ? 0.58 : 0.34;
            const seatU = (u - seatStart) / (1 - seatStart);
            s.physics.setFaultHighlighted(bId, false);
            s.atlasHoistTiltDeg = 0.15;
            if (seatU < 0.55) {
              const cur = lerpVec3(pHover, pSeat, smoothstep(seatU / 0.55));
              s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.62, z: cur.z };
              s.physics.setComponentPose(bId, { pos: cur, quat: Q_IDENTITY }, 'CARRIED_ATLAS');
              s.physics.setDrawLeadProgress(bId, smoothstep(seatU / 0.55));
              s.dexTargetTcpL = { x: cur.x - 0.12, y: cur.y + 0.58, z: cur.z + 0.14 };
              s.dexTargetAxisL = { x: 0.6, y: 0.2, z: -0.75 };
            } else {
              s.physics.setComponentPose(bId, spec.installedPose, 'INSTALLED');
              s.physics.setDrawLeadProgress(bId, 1.0);
              // Lift ATLAS vertical sling straight UP clear of the porcelain bushing top cap before releasing!
              s.atlasTargetTcp = { x: pSeat.x, y: pSeat.y + 1.15, z: pSeat.z };
              if (seatU > 0.62) s.atlasHoldingId = null;
              s.dexTargetTcpL = null;
              s.dexTargetTcpR = { x: pSeat.x - 0.14, y: TX_TURRET_TOP_Y + 0.08, z: pSeat.z + 0.12 };
              s.dexTargetAxisR = { x: 0.5, y: -0.7, z: -0.5 };
              s.dexStatusR = 'DRIVING';
              if (seatU > 0.86) {
                s.joints[`${bId}_flange`].seated = true;
                s.joints[`${bId}_flange`].torqueNm = 35;
                s.physics.setComponentStatus(bId, 'TORQUED');
              }
            }
          }
        },
        onExit: (s) => {
          s.atlasHoldingId = null;
          s.atlasHoistTiltDeg = 0;
          s.dexTargetTcpL = null;
          s.dexTargetTcpR = null;
          s.dexStatusR = 'OFF';
          s.dexActiveCompId = null;
          s.physics.setFaultHighlighted(bId, false);
          s.physics.setComponentPose(bId, spec.installedPose, 'TORQUED');
          s.physics.setDrawLeadProgress(bId, 1.0);
          s.joints[`${bId}_flange`].seated = true;
          s.joints[`${bId}_flange`].torqueNm = 35;
        },
      });
    });

    // 4B: 4× 600 V LV Bushings (X1, X2, X3, X0) + Neutral Bond + 3× 12 kV Surge Arresters
    add({
      phase: 'PHASE_4_BUSHINGS_ARRESTERS',
      durationSec: 4.5,
      station: 'CENTER_TX',
      focus: 'FOCUS_LV_BUSWAY',
      plainTitle: 'Mounting 2,000 A Copper LV Bushings & 12 kV Surge Arresters',
      plainSub: 'DEX bolts heavy copper low-voltage spades (X1–X3, X0 neutral) and mounts lightning surge arresters.',
      eeDetail: 'NEC 250.30 X0 Neutral Ground Bond + 3× 12 kV MCOV Station Surge Arresters on HV Brackets',
      onEnter: (s) => {
        s.dexTargetBase = { pos: { x: 2.1, y: 0, z: 1.35 }, yaw: -2.4, mastHeightM: 1.55 };
        s.dexToolR = 'M16_TORQUE_WRENCH';
        s.dexActionR = 'Seating 2,000 A LV bushings X1–X3, X0 & surge arresters';
      },
      onTick: (s, u) => {
        const lvIds = ['lv_bushing_x1', 'lv_bushing_x2', 'lv_bushing_x3', 'lv_bushing_x0'];
        lvIds.forEach((id, i) => {
          if (u > (i + 1) * 0.14) {
            s.physics.setComponentPose(id, COMPONENT_MAP[id].installedPose, 'TORQUED');
          }
        });
        if (u < 0.62) {
          const i = Math.min(3, Math.floor((u / 0.62) * 4));
          s.dexTargetTcpR = { x: 1.4, y: TX_LV_THROAT_Y, z: TX_LV_BUSHING_Z[i] };
          s.dexTargetAxisR = { x: -1, y: 0, z: 0 };
          s.dexStatusR = 'DRIVING';
        } else {
          s.switchgear.x0NeutralBonded = true;
          s.dexTargetBase = { pos: { x: -1.95, y: 0, z: 1.55 }, yaw: 2.75, mastHeightM: 2.2 };
          const arrIds = ['arrester_a', 'arrester_b', 'arrester_c'];
          arrIds.forEach((id, i) => {
            if (u > 0.68 + i * 0.09) {
              s.physics.setComponentPose(id, COMPONENT_MAP[id].installedPose, 'TORQUED');
            }
          });
          s.switchgear.arrestersConnected = u > 0.92;
        }
      },
      onExit: (s) => {
        s.dexStatusR = 'OFF';
        s.dexTargetTcpR = null;
        for (const id of ['lv_bushing_x1', 'lv_bushing_x2', 'lv_bushing_x3', 'lv_bushing_x0', 'arrester_a', 'arrester_b', 'arrester_c']) {
          s.physics.setComponentPose(id, COMPONENT_MAP[id].installedPose, 'TORQUED');
        }
        s.switchgear.x0NeutralBonded = true;
        s.switchgear.arrestersConnected = true;
        s.logEvent('DRESS', '3× 15 kV HV bushings, 4× 2,000 A LV bushings, X0 neutral & 3 surge arresters installed.', 'ok');
      },
    });

    // =========================================================================
    // PHASE 5: H-FRAME GANTRY, 13.8 kV OVERHEAD SPANS (PPG PROTECTED!) & 480 V BELLEVILLE BUSWAY
    // =========================================================================
    // 5A: ATLAS erects 4.5 m Galvanized Steel H-Frame Gantry & 3-pole 15 kV GOAB Switch
    add({
      phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
      durationSec: 5.5,
      station: 'CENTER_TX',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Erecting 4.5 m Steel HV Gantry & 15 kV Air-Break Switch',
      plainSub: 'ATLAS sets the galvanized H-frame portal and 3-pole GOAB switch keeping high-voltage lines safely overhead.',
      eeDetail: 'RUS 1724E-300 / NESC Rule 232: 4.50 m gantry height, 750 mm Ph-Ph, 420 mm Ph-G clearances',
      onEnter: (s) => {
        s.atlasTool = 'GANTRY_CLAMP';
        s.atlasTargetBasePos = { x: -3.55, y: 0, z: -3.25 };
        s.atlasTargetBaseYaw = 0.25;
        s.atlasAction = 'Erecting 4.5 m galvanized H-frame gantry & 15 kV GOAB';
      },
      onTick: (s, u) => {
        const colN = COMPONENT_MAP['gantry_col_n'];
        const colS = COMPONENT_MAP['gantry_col_s'];
        const arm = COMPONENT_MAP['gantry_crossarm_goab'];
        if (u < 0.34) {
          const cur = lerpVec3(colN.stagedPose.pos, colN.installedPose.pos, smoothstep(u / 0.34));
          s.atlasTargetTcp = { x: cur.x, y: Math.min(4.8, cur.y + 1.2), z: cur.z };
          s.physics.setComponentPose('gantry_col_n', { pos: cur, quat: colN.installedPose.quat }, 'CARRIED_ATLAS');
        } else if (u < 0.66) {
          s.physics.setComponentPose('gantry_col_n', colN.installedPose, 'TORQUED');
          const cur = lerpVec3(colS.stagedPose.pos, colS.installedPose.pos, smoothstep((u - 0.34) / 0.32));
          s.atlasTargetTcp = { x: cur.x, y: Math.min(4.8, cur.y + 1.2), z: cur.z };
          s.physics.setComponentPose('gantry_col_s', { pos: cur, quat: colS.installedPose.quat }, 'CARRIED_ATLAS');
        } else {
          s.physics.setComponentPose('gantry_col_s', colS.installedPose, 'TORQUED');
          const cur = lerpVec3(arm.stagedPose.pos, arm.installedPose.pos, smoothstep((u - 0.66) / 0.34));
          s.atlasTargetTcp = { x: cur.x, y: cur.y + 0.35, z: cur.z };
          s.physics.setComponentPose('gantry_crossarm_goab', { pos: cur, quat: arm.installedPose.quat }, 'CARRIED_ATLAS');
        }
      },
      onExit: (s) => {
        for (const id of ['gantry_col_n', 'gantry_col_s', 'gantry_crossarm_goab']) {
          s.physics.setComponentPose(id, COMPONENT_MAP[id].installedPose, 'TORQUED');
        }
        s.switchgear.goabBladeClosedFrac = 0; // visibly OPEN air gap!
        s.logEvent('GANTRY', '4.5 m steel H-frame & 3-pole 15 kV GOAB erected (blades locked OPEN).', 'ok');
      },
    });

    // 5B: String Overhead 1/0 AWG ACSR Spans, Attach ASTM F855 PPGs (Ground-First!) & 12-Ton Crimped HV Droppers
    add({
      phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
      durationSec: 6.8,
      station: 'CENTER_TX',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Stringing 13.8 kV Overhead Spans & Hanging Protective Grounds',
      plainSub: 'VOLT-TECH clips safety ground jumpers (Ground-First!) while DEX crimps 12-ton compression lugs — no solder!',
      eeDetail: 'ASTM F855 PPGs (Ground → A,B,C) + 1/0 ACSR (15.7 cm sag) + NEC 110.14 12-Ton Hex-Die Crimps',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: -3.55, y: 0, z: 0.85 };
        s.voltTargetBaseYaw = 0;
        s.voltStickTool = 'PPG_SHOTGUN_STICK';
        s.dexTargetBase = { pos: { x: -1.85, y: 0, z: 1.55 }, yaw: 2.5, mastHeightM: 2.45 };
        s.dexToolR = 'HYDRAULIC_12T_CRIMPER';
        s.voltAction = 'Installing ASTM F855 Personal Protective Grounds (Ground-End FIRST!)';
        s.dexActionR = '12-ton hydraulic hex-die crimping H1–H3 lugs (no solder!)';
      },
      onTick: (s, u) => {
        // String the 3 overhead 1/0 ACSR catenary spans
        (['hv_acsr_span_a', 'hv_acsr_span_b', 'hv_acsr_span_c'] as const).forEach((id, i) => {
          if (u > 0.08 + i * 0.1) {
            s.physics.setComponentPose(id, COMPONENT_MAP[id].installedPose, 'TORQUED');
          }
        });
        // VOLT-TECH installs PPG Ground-End FIRST, then Phases A, B, C via fiberglass hot-stick!
        if (u > 0.25 && u < 0.38) {
          s.voltStickTarget = PPG_GROUND_STUD_POS;
          if (!s.switchgear.ppgGroundClampAttached && u > 0.34) s.attachPpgGround();
        } else if (u >= 0.38 && u < 0.72) {
          const p = Math.min(2, Math.floor(((u - 0.38) / 0.34) * 3)) as 0 | 1 | 2;
          s.voltTargetBasePos = { x: -3.55, y: 0, z: HV_PHASE_Z[p] + 0.55 };
          s.voltStickTarget = PPG_LINE_CLAMP_POSITIONS[p];
          if (!s.switchgear.ppgPhaseClampsAttached[p] && (u - 0.38) / 0.34 > (p + 0.72) / 3) {
            s.attachPpgPhase(p);
          }
        } else if (u >= 0.72) {
          s.voltCarryPpg = false;
          s.voltStickTool = 'STOWED';
          s.voltStickTarget = null;
        }
        // DEX-MECH crimps 1/0 ACSR jumper droppers onto H1, H2, H3
        if (u > 0.45) {
          const p = Math.min(2, Math.floor(((u - 0.45) / 0.55) * 3)) as 0 | 1 | 2;
          const ph = (['a', 'b', 'c'] as const)[p];
          s.dexActiveCompId = `hv_bushing_h${p + 1}`;
          s.dexTargetTcpR = { x: TX_HV_BUSHING_X - 0.14, y: TX_HV_CAP_Y, z: TX_HV_BUSHING_Z[p] };
          s.dexTargetAxisR = { x: 0.8, y: 0.2, z: -0.5 };
          s.dexStatusR = 'CRIMPING';
          if ((u - 0.45) / 0.55 > (p + 0.65) / 3) {
            const dId = `hv_dropper_${ph}`;
            s.physics.setComponentPose(dId, COMPONENT_MAP[dId].installedPose, 'TORQUED');
            const lug = s.joints[`hv_crimp_lug_${ph}`];
            lug.seated = true;
            lug.torqueNm = 45;
          }
        }
      },
      onExit: (s) => {
        if (!s.switchgear.ppgGroundClampAttached) s.attachPpgGround();
        for (const p of [0, 1, 2] as const) {
          s.attachPpgPhase(p);
          const ph = (['a', 'b', 'c'] as const)[p];
          s.physics.setComponentPose(`hv_acsr_span_${ph}`, COMPONENT_MAP[`hv_acsr_span_${ph}`].installedPose, 'TORQUED');
          s.physics.setComponentPose(`hv_dropper_${ph}`, COMPONENT_MAP[`hv_dropper_${ph}`].installedPose, 'TORQUED');
          s.joints[`hv_crimp_lug_${ph}`].seated = true;
          s.joints[`hv_crimp_lug_${ph}`].torqueNm = 45;
        }
        s.voltCarryPpg = false;
        s.voltStickTool = 'STOWED';
        s.voltStickTarget = null;
        s.dexStatusR = 'OFF';
        s.dexTargetTcpR = null;
        s.dexActiveCompId = null;
        s.logEvent('HV-WIRE', '13.8 kV 1/0 ACSR spans strung, PPGs clamped (Ground→A,B,C), 12-ton lugs crimped.', 'ok');
      },
    });

    // 5C: Bolted 480Y/277 V 2,000 A Copper Busway Throat with Belleville Spring Washers
    add({
      phase: 'PHASE_5_GANTRY_WIRING_BUSWAY',
      durationSec: 5.4,
      station: 'CENTER_TX',
      focus: 'FOCUS_LV_BUSWAY',
      plainTitle: 'Bolting 2,000 A Copper Busbars (Belleville Spring Washers)',
      plainSub: 'Stepping down voltage raises current 28.75× — requiring massive solid copper bars torqued to 54 N·m.',
      eeDetail: 'NEC 110.14(D) / NEMA 4-Hole Bolted Copper Shunts + Belleville Conical Washers (54 N·m)',
      onEnter: (s) => {
        s.dexTargetBase = { pos: { x: 2.05, y: 0, z: 1.52 }, yaw: -2.65, mastHeightM: 1.62 };
        s.dexToolR = 'BELLEVILLE_DRIVER';
        s.dexActionR = 'Torquing 480Y/277 V NEMA 4-hole Belleville bus joints (54 N·m)';
      },
      onTick: (s, u) => {
        const phases = ['a', 'b', 'c', 'n'] as const;
        const idx = Math.min(3, Math.floor(u * 4));
        const subU = u * 4 - idx;
        const ph = phases[idx];
        const jId = `belleville_lv_${ph}`;
        const shId = `lv_shunt_${ph}`;
        s.dexTargetTcpR = { x: 1.56, y: TX_LV_THROAT_Y + 0.06, z: TX_LV_BUSHING_Z[idx] };
        s.dexTargetAxisR = { x: -0.7, y: -0.45, z: -0.55 };
        s.dexStatusR = 'DRIVING';

        // In FULL_RECOVERY, Phase B suffers a dropped bolt & under-torqued joint (caught later by NETA Gate 3 DLRO!)
        if (s.mode === 'FULL_RECOVERY' && ph === 'b' && subU > 0.45 && subU < 0.56 && s.physics.getDroppedSnapshots().length === 0) {
          s.physics.spawnDroppedBolt({ x: 1.52, y: TX_LV_THROAT_Y - 0.05, z: TX_LV_BUSHING_Z[1] }, { x: 0.45, y: 0.4, z: 0.65 });
          s.logEvent('WARN', 'Bolt slipped during Phase-B LV shunt rundown — bounced onto concrete slab (latent high-R joint).', 'warn');
        }

        if (subU > 0.72) {
          s.physics.setComponentPose(shId, COMPONENT_MAP[shId].installedPose, 'TORQUED');
          const j = s.joints[jId];
          j.seated = true;
          j.torqueNm = s.mode === 'FULL_RECOVERY' && ph === 'b' ? 13.5 : 54.0;
        }
      },
      onExit: (s) => {
        s.dexStatusR = 'OFF';
        s.dexTargetTcpR = null;
        for (const ph of ['a', 'b', 'c', 'n'] as const) {
          s.physics.setComponentPose(`lv_shunt_${ph}`, COMPONENT_MAP[`lv_shunt_${ph}`].installedPose, 'TORQUED');
          const j = s.joints[`belleville_lv_${ph}`];
          j.seated = true;
          j.torqueNm = s.mode === 'FULL_RECOVERY' && ph === 'b' ? 13.5 : 54.0;
        }
        if (s.swappedPhaseWiring) {
          s.logEvent('WARN', 'Ablation: LV Phase X1 / X2 bus shunts deliberately transposed (C-B-A reverse sequence)!', 'warn');
        } else {
          s.logEvent('LV-BUS', '2,000 A 480Y/277 V laminated copper bus shunts bolted with Belleville washers.', 'ok');
        }
      },
    });

    // =========================================================================
    // PHASE 6: VACUUM PULL (< 1 TORR) & BOTTOM-UP ASTM D3487 MINERAL OIL FILL
    // =========================================================================
    add({
      phase: 'PHASE_6_VACUUM_OIL_FILL',
      durationSec: 6.2,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_PAD',
      plainTitle:
        this.mode === 'SKIPPED_VACUUM_OIL_FAIL'
          ? 'Ablation: Pouring Oil Without Vacuum (Trapping Air Bubbles!)'
          : 'Pulling Deep Vacuum (< 1 Torr) & Filling Insulating Mineral Oil',
      plainSub:
        this.mode === 'SKIPPED_VACUUM_OIL_FAIL'
          ? 'Skipping vacuum traps air bubbles inside paper insulation — oil dielectric strength will collapse!'
          : 'Deep vacuum clears air bubbles so 1,350 L of mineral oil fills from the bottom up — watch the MOG gauge rise!',
      eeDetail:
        this.mode === 'SKIPPED_VACUUM_OIL_FAIL'
          ? 'SKIPPED_VACUUM Ablation: Atmospheric fill (760 Torr) → ASTM D877 will drop to ~16 kV!'
          : 'IEEE C57.93 §4.7: Evacuate ≤ 1.0 Torr (10-min hold) → Bottom-Up ASTM D3487 Oil Fill → Bleed Turrets',
      onEnter: (s) => {
        s.atlasTargetBasePos = { ...ATLAS_RETREAT_POS };
        s.atlasTargetBaseYaw = Math.PI;
        s.atlasTargetTcp = { x: ATLAS_RETREAT_POS.x, y: 2.95, z: ATLAS_RETREAT_POS.z - 1.1 };
        s.atlasAction = 'Retreating outside Arc-Flash Boundary for commissioning';
        s.dexTargetBase = { pos: { x: 1.95, y: 0, z: -2.05 }, yaw: -0.5, mastHeightM: 1.15 };
        s.dexToolR = 'VACUUM_OIL_COUPLER';
        s.dexActionR =
          s.mode === 'SKIPPED_VACUUM_OIL_FAIL'
            ? 'Atmospheric oil pour (NO VACUUM!)'
            : 'Pulling 0.6 Torr vacuum & bottom-filling 1,350 L ASTM D3487 oil';
      },
      onTick: (s, u) => {
        s.dexTargetTcpR = { x: 1.08, y: 0.72, z: -0.58 };
        s.dexTargetAxisR = { x: -0.85, y: 0, z: 0.52 };
        if (s.mode === 'SKIPPED_VACUUM_OIL_FAIL') {
          s.switchgear.vacuumPressureTorr = 760;
          s.switchgear.vacuumHoldPassed = false;
          s.switchgear.oilFillFrac = smoothstep(u / 0.85);
          s.switchgear.airBleedDone = false;
        } else {
          if (u < 0.35) {
            const k = smoothstep(u / 0.35);
            s.switchgear.vacuumPressureTorr = Number((760 * Math.pow(0.0008, k)).toFixed(2));
          } else if (u < 0.46) {
            s.switchgear.vacuumPressureTorr = 0.62;
            s.switchgear.vacuumHoldPassed = true;
          } else {
            s.switchgear.vacuumPressureTorr = 0.62;
            s.switchgear.vacuumHoldPassed = true;
            s.switchgear.oilFillFrac = smoothstep((u - 0.46) / 0.44);
            if (u > 0.9) s.switchgear.airBleedDone = true;
          }
        }
      },
      onExit: (s) => {
        s.dexTargetTcpR = null;
        s.switchgear.oilFillFrac = 1.0;
        if (s.mode !== 'SKIPPED_VACUUM_OIL_FAIL') {
          s.switchgear.vacuumPressureTorr = 0.62;
          s.switchgear.vacuumHoldPassed = true;
          s.switchgear.airBleedDone = true;
          s.logEvent('OIL-FILL', '0.62 Torr vacuum leak hold PASS; 1,350 L ASTM D3487 oil filled & turrets bled.', 'ok');
        } else {
          s.logEvent('WARN', 'Ablation: Oil filled atmospherically at 760 Torr without vacuum degassing.', 'warn');
        }
        // DEX retreats cleanly while VOLT-TECH steps in for Phase 7 NETA commissioning
        s.dexTargetBase = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
        s.dexActionR = 'Retreated outside Arc-Flash Boundary for NETA testing';
        s.dexActionL = 'Standby outside Arc-Flash Boundary';
      },
    });

    // =========================================================================
    // PHASE 7: 6-GATE ANSI/NETA ATS-2025 DE-ENERGIZED ACCEPTANCE TESTING
    // =========================================================================
    add({
      phase: 'PHASE_7_NETA_COMMISSIONING',
      durationSec: this.mode === 'FULL_RECOVERY' ? 11.5 : 8.5,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_NETA',
      plainTitle: 'Running 6 Electrical Safety & Quality Tests Before Power-On',
      plainSub: 'VOLT-TECH tests grounding, 2,500 V insulation, lug resistance, turns ratio, oil strength & relay trips.',
      eeDetail: 'ANSI/NETA ATS-2025 §7.2.2: Arresters/PPGs briefly lifted for Megger/TTR, then restored!',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: -1.85, y: 0, z: 2.35 };
        s.voltTargetBaseYaw = Math.PI - 0.55;
        s.voltArmTool = 'NETA_PROBE_CLAMP';
        s.voltNetaLeads = true;
        s.switchgear.arrestersConnected = false; // Authentic NETA practice: lift arresters during 2.5 kV Megger!
        s.voltAction = 'Executing 6-Gate ANSI/NETA ATS-2025 Acceptance Suite';
      },
      onTick: (s, u) => {
        s.voltArmTarget = { x: -0.78, y: 2.25, z: 0.65 };
        const el = s.latestElec;

        // Gate 1: Visual & Ground Grid R_g <= 5.0 Ohm
        if (u >= 0.05 && s.netaGates[0].status === 'PENDING') {
          s.netaGates[0].status = 'RUNNING';
        }
        if (u >= 0.16 && s.netaGates[0].status === 'RUNNING') {
          const ok = el.groundResistanceOhm <= 5.0;
          s.netaGates[0].measuredText = `${el.groundResistanceOhm.toFixed(1)} Ω (${el.projectedTouchVolts} V touch)`;
          s.netaGates[0].status = ok ? 'PASS' : 'FAIL';
          if (!ok) {
            s.haltMission(`GROUND_GRID_FAIL: R_g = ${el.groundResistanceOhm} Ω (> 5.0 Ω limit) — lethal ${el.projectedTouchVolts} V touch hazard!`);
            return;
          }
          s.logEvent('NETA-1', `Gate 1 PASS: IEEE 80 ground resistance R_g = ${el.groundResistanceOhm} Ω.`, 'ok');
        }

        // Gate 2: 2,500 V Megger IR & Polarization Index (PI >= 2.0)
        if (u >= 0.2 && s.netaGates[1].status === 'PENDING') s.netaGates[1].status = 'RUNNING';
        if (u >= 0.32 && s.netaGates[1].status === 'RUNNING') {
          const ok = el.insulationResistanceMohm >= 1000 && el.polarizationIndex >= 2.0;
          s.netaGates[1].measuredText = `${el.insulationResistanceMohm} MΩ · PI ${el.polarizationIndex.toFixed(2)}`;
          s.netaGates[1].status = ok ? 'PASS' : 'FAIL';
          if (!ok) {
            s.netaGates[4].measuredText = `${el.oilDielectricKv.toFixed(1)} kV · PF ${el.oilPowerFactorPct.toFixed(2)}%`;
            s.netaGates[4].status = 'FAIL';
            s.haltMission(`OIL_DIELECTRIC_FAIL: Wet/aerated oil! PI = ${el.polarizationIndex.toFixed(2)} (< 2.0) & ASTM D877 = ${el.oilDielectricKv.toFixed(1)} kV (< 30 kV)!`);
            return;
          }
          s.logEvent('NETA-2', `Gate 2 PASS: 2,500 V Megger IR = ${el.insulationResistanceMohm} MΩ, PI = ${el.polarizationIndex}.`, 'ok');
        }

        // Gate 3: 10 A DLRO Winding & Belleville Busbar Resistance (<= 50 uOhm)
        if (u >= 0.36 && s.netaGates[2].status === 'PENDING') s.netaGates[2].status = 'RUNNING';
        if (u >= 0.45 && s.netaGates[2].status === 'RUNNING') {
          const badBolt = s.joints['belleville_lv_b'];
          if (badBolt.contactMicroOhm > 50 && s.mode === 'FULL_RECOVERY') {
            s.netaGates[2].status = 'RECOVERING';
            s.netaGates[2].measuredText = `${Math.round(badBolt.contactMicroOhm)} µΩ (Phase B loose!)`;
            s.physics.setFaultHighlighted('lv_shunt_b', true);
            s.plainTitle = 'Fault Caught by NETA Gate 3: Loose Phase-B Copper Bus Bolt!';
            s.plainSub = 'DLRO measured ~1,950 µΩ on Phase B — DEX returns to re-torque Belleville bolt to 54 N·m.';
            s.dexTargetBase = { pos: { x: 2.05, y: 0, z: 1.52 }, yaw: -2.65, mastHeightM: 1.62 };
            s.dexActionR = 'FAULT RECOVERY: Re-torquing Phase-B Belleville bolt to 54 N·m!';
            s.logEvent('RECOVER', `NETA Gate 3 DLRO caught loose Phase-B bus joint (${Math.round(badBolt.contactMicroOhm)} µΩ) — dispatching DEX-MECH.`, 'warn');
          } else {
            s.netaGates[2].measuredText = `${Math.round(el.dlroMaxMicroOhm)} µΩ max · 0.4% Δ`;
            s.netaGates[2].status = 'PASS';
            s.logEvent('NETA-3', `Gate 3 PASS: 10 A DLRO max bus joint ${Math.round(el.dlroMaxMicroOhm)} µΩ.`, 'ok');
          }
        }
        if (s.netaGates[2].status === 'RECOVERING' && u >= 0.56) {
          s.joints['belleville_lv_b'].torqueNm = 54.0;
          s.joints['belleville_lv_b'].contactMicroOhm = 16;
          s.physics.setFaultHighlighted('lv_shunt_b', false);
          s.netaGates[2].measuredText = '16 µΩ max (Re-torqued!)';
          s.netaGates[2].status = 'PASS';
          s.faultsRecovered++;
          s.dexTargetBase = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
          s.dexActionR = 'Retreated outside Arc-Flash Boundary';
          s.logEvent('RECOVER', 'Phase-B Belleville bolt re-torqued to 54 N·m (16 µΩ) → NETA Gate 3 PASS!', 'ok');
        }

        // Gate 4: 3-Phase Turns Ratio (TTR <= +/-0.5%)
        if (u >= 0.6 && s.netaGates[3].status === 'PENDING') s.netaGates[3].status = 'RUNNING';
        if (u >= 0.68 && s.netaGates[3].status === 'RUNNING') {
          if (Math.abs(el.ttrErrorPct) > 0.5 && s.mode === 'FULL_RECOVERY') {
            s.netaGates[3].status = 'RECOVERING';
            s.netaGates[3].measuredText = `${el.ttrMeasuredRatio} (${el.ttrErrorPct > 0 ? '+' : ''}${el.ttrErrorPct}% Tap!)`;
            s.plainTitle = 'Fault Caught by NETA Gate 4: Wrong Tap Position (+2.5%)!';
            s.plainSub = 'Turns Ratio meter caught DETC tap off nominal — VOLT-TECH indexes handwheel back to NOM (0%).';
            s.logEvent('RECOVER', `NETA Gate 4 TTR caught DETC tap at ${DETC_TAP_LABELS[s.switchgear.detcTapIndex]} (${el.ttrErrorPct}% err) — resetting to NOM.`, 'warn');
          } else {
            s.netaGates[3].measuredText = `${el.ttrMeasuredRatio} (${el.ttrErrorPct}% err)`;
            s.netaGates[3].status = 'PASS';
            s.logEvent('NETA-4', `Gate 4 PASS: 3-Phase TTR = ${el.ttrMeasuredRatio} (±0.00% vs nameplate).`, 'ok');
          }
        }
        if (s.netaGates[3].status === 'RECOVERING' && u >= 0.78) {
          s.switchgear.detcTapIndex = 2; // NOM 0%!
          s.netaGates[3].measuredText = '49.796 (0.00% · NOM Tap)';
          s.netaGates[3].status = 'PASS';
          s.faultsRecovered++;
          s.logEvent('RECOVER', 'DETC tap re-indexed to NOM (0%) → TTR 49.796 (0.00% err) PASS!', 'ok');
        }

        // Gate 5: ASTM D877 Oil Dielectric & Power Factor
        if (u >= 0.8 && s.netaGates[4].status === 'PENDING') s.netaGates[4].status = 'RUNNING';
        if (u >= 0.88 && s.netaGates[4].status === 'RUNNING') {
          const ok = el.oilDielectricKv >= 30.0 && el.oilPowerFactorPct <= 0.5;
          s.netaGates[4].measuredText = `${el.oilDielectricKv.toFixed(1)} kV · PF ${el.oilPowerFactorPct.toFixed(2)}%`;
          s.netaGates[4].status = ok ? 'PASS' : 'FAIL';
          if (!ok) {
            s.haltMission(`OIL_DIELECTRIC_FAIL: ASTM D877 breakdown ${el.oilDielectricKv.toFixed(1)} kV (< 30 kV limit)!`);
            return;
          }
          s.logEvent('NETA-5', `Gate 5 PASS: Oil ASTM D877 = ${el.oilDielectricKv.toFixed(1)} kV, PF = ${el.oilPowerFactorPct.toFixed(2)}%.`, 'ok');
        }

        // Gate 6: 87T Differential & Buchholz Trip Functional Proof
        if (u >= 0.9 && s.netaGates[5].status === 'PENDING') s.netaGates[5].status = 'RUNNING';
        if (u >= 0.96 && s.netaGates[5].status === 'RUNNING') {
          s.netaGates[5].measuredText = '42 ms trip · 87T + Buchholz OK';
          s.netaGates[5].status = 'PASS';
          s.logEvent('NETA-6', 'Gate 6 PASS: 87T differential & Buchholz trip circuits verified (42 ms).', 'ok');
        }
      },
      onExit: (s) => {
        s.voltNetaLeads = false;
        s.voltArmTarget = null;
        s.switchgear.arrestersConnected = true; // Restore arresters before energization!
        s.dexTargetBase = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
      },
    });

    // =========================================================================
    // PHASE 8: CLEAR PERIMETER (> 3.5 m AFB), REMOVE PPGs (LINE-FIRST!) & WEST GEN START
    // =========================================================================
    add({
      phase: 'PHASE_8_CLEAR_PPG_GEN_START',
      durationSec: 5.5,
      station: 'CENTER_TX',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Clearing Crew Outside Arc-Flash Ring & Removing Safety Grounds',
      plainSub: 'ATLAS & DEX park safely back; VOLT-TECH pulls overhead ground clamps Line-First, Ground-Last!',
      eeDetail: 'IEEE 1584 AFB Clear (> 3.5 m) + ASTM F855 PPG Removal (Phases C → B → A FIRST, Ground Stud LAST!)',
      onEnter: (s) => {
        s.atlasTargetBasePos = { ...ATLAS_RETREAT_POS };
        s.dexTargetBase = { pos: { ...DEX_RETREAT_POS }, yaw: Math.PI, mastHeightM: 1.25 };
        s.voltTargetBasePos = { x: -3.55, y: 0, z: 0.75 };
        s.voltTargetBaseYaw = 0;
        s.voltStickTool = 'PPG_SHOTGUN_STICK';
        s.voltAction = 'Removing ASTM F855 PPGs (Line-End C→B→A FIRST, Ground LAST!)';
      },
      onTick: (s, u) => {
        if (u < 0.66) {
          const step = Math.min(2, Math.floor((u / 0.66) * 3));
          const p = (2 - step) as 0 | 1 | 2; // C -> B -> A!
          s.voltTargetBasePos = { x: -3.55, y: 0, z: HV_PHASE_Z[p] + 0.55 };
          s.voltStickTarget = PPG_LINE_CLAMP_POSITIONS[p];
          if ((u / 0.66) > (step + 0.68) / 3 && s.switchgear.ppgPhaseClampsAttached[p]) {
            s.removePpgPhase(p);
          }
        } else {
          // Ensure all 3 phase clamps are off before touching ground stud!
          s.removePpgPhase(2);
          s.removePpgPhase(1);
          s.removePpgPhase(0);
          s.voltTargetBasePos = { x: -3.55, y: 0, z: -0.95 };
          s.voltStickTarget = PPG_GROUND_STUD_POS;
          if (u > 0.86 && s.switchgear.ppgGroundClampAttached) {
            s.removePpgGround();
            s.voltCarryPpg = true;
          }
        }
      },
      onExit: (s) => {
        s.removePpgPhase(2);
        s.removePpgPhase(1);
        s.removePpgPhase(0);
        if (s.switchgear.ppgGroundClampAttached) s.removePpgGround();
        s.voltStickTool = 'STOWED';
        s.voltStickTarget = null;
        s.voltCarryPpg = true;
      },
    });

    // 8B: VOLT-TECH travels to West Generator, removes LOTO #1 & cranks diesel prime mover to 13.80 kV!
    add({
      phase: 'PHASE_8_CLEAR_PPG_GEN_START',
      durationSec: 5.4,
      station: 'WEST_GEN',
      focus: 'FOCUS_WEST_GEN',
      plainTitle: 'Unlocking & Starting the 13.8 kV Prime Generator',
      plainSub: 'With the East building still locked open, VOLT-TECH removes the West padlock and cranks the generator.',
      eeDetail: 'Remove West LOTO → Rack In 15 kV VCB (OPEN) → Crank Cat/Cummins MV Genset to 1,800 RPM / 13.80 kV',
      onEnter: (s) => {
        s.liveSwitchingWindow = true;
        s.voltTargetBasePos = { x: -6.95, y: 0, z: 1.35 };
        s.voltTargetBaseYaw = -Math.PI / 2;
        s.voltArmTool = 'LOTO_HAND';
        s.voltAction = 'Removing West LOTO lock & starting 13.8 kV Prime Generator';
      },
      onTick: (s, u) => {
        if (u < 0.4) {
          s.voltArmTarget = WEST_GEN_BREAKER_POS;
          if (u > 0.25 && s.switchgear.westLotoLocked) {
            s.switchgear.westLotoLocked = false;
            s.voltCarryWestLock = true;
            s.switchgear.westBreakerRackedIn = true;
            s.logEvent('LOTO', 'West Generator LOTO padlock removed; 15 kV VCB racked in (still OPEN).', 'info');
          }
        } else {
          s.voltArmTarget = WEST_GEN_EMCP_POS;
          s.switchgear.genEngineRunning = true;
          const ramp = smoothstep((u - 0.42) / 0.55);
          s.switchgear.genRpm = Math.round(1800 * ramp);
          s.switchgear.genFrequencyHz = Number((60.0 * ramp).toFixed(2));
        }
      },
      onExit: (s) => {
        s.voltArmTarget = null;
        s.switchgear.genEngineRunning = true;
        s.switchgear.genRpm = 1800;
        s.switchgear.genFrequencyHz = 60.0;
        s.logEvent('GEN', 'West 13.8 kV Prime Generator online at 1,800 RPM · 60.00 Hz · 13.80 kV.', 'ok');
      },
    });

    // =========================================================================
    // PHASE 9: PRIMARY NO-LOAD ENERGIZATION, MAGNETIZING INRUSH (6-10x) & SOAK
    // =========================================================================
    // 9A: Close Gantry 15 kV GOAB Air-Break Blades (dead no-load!)
    add({
      phase: 'PHASE_9_NOLOAD_INRUSH_SOAK',
      durationSec: 4.0,
      station: 'CENTER_TX',
      focus: 'FOCUS_GANTRY_HV',
      plainTitle: 'Closing the 15 kV Overhead Air-Break Switch (GOAB)',
      plainSub: 'VOLT-TECH swings all three overhead copper knife blades shut together before closing the main breaker.',
      eeDetail: 'Never make/break load on GOAB — close 3-pole blades at zero voltage prior to VCB closure',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: -3.55, y: 0, z: 1.75 };
        s.voltTargetBaseYaw = Math.PI / 2 - 0.2;
        s.voltStickTool = 'GOAB_HOOK';
        s.voltAction = 'Closing 3-pole 15 kV GOAB disconnect switch';
      },
      onTick: (s, u) => {
        s.voltStickTarget = u < 0.45 ? GOAB_HANDLE_POS : { x: GANTRY_X, y: GANTRY_CROSSARM_Y, z: 0.75 };
        if (u > 0.3) {
          s.switchgear.goabBladeClosedFrac = smoothstep((u - 0.3) / 0.58);
        }
      },
      onExit: (s) => {
        s.switchgear.goabBladeClosedFrac = 1.0;
        s.voltStickTool = 'STOWED';
        s.voltStickTarget = null;
        s.logEvent('SWITCH', '15 kV 3-pole GOAB air-break blades fully closed.', 'ok');
      },
    });

    // 9B: Close West 15 kV VCB -> Primary No-Load Energization, Magnetizing Inrush & Soak!
    add({
      phase: 'PHASE_9_NOLOAD_INRUSH_SOAK',
      durationSec: 6.2,
      station: 'CENTER_TX',
      focus: 'FOCUS_CENTER_PAD',
      plainTitle: 'Energizing Transformer at Zero Load (Inrush & Core Soak)',
      plainSub: '13.8 kV surges into the coils (7.8× inrush spike) then settles to a steady hum — confirming 480Y/277 V output!',
      eeDetail: 'IEEE C57.93 §5.2 Primary No-Load Soak: East 480 V Main OPEN · 87T 2nd-Harmonic Restraint · Phase Check',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: -6.95, y: 0, z: 1.35 };
        s.voltTargetBaseYaw = -Math.PI / 2;
        s.voltArmTool = 'LOTO_HAND';
        s.voltAction = 'Closing West 15 kV Vacuum Breaker — Energizing Transformer No-Load!';
      },
      onTick: (s, u) => {
        if (u < 0.28) {
          s.voltArmTarget = WEST_GEN_BREAKER_POS;
          if (u > 0.2 && !s.switchgear.westBreakerClosed) {
            s.switchgear.westBreakerClosed = true;
            s.logEvent('LIVE', '13.8 kV Primary ENERGIZED at zero load! Magnetizing inrush peak ~490 A (2nd harmonic 26%).', 'ok');
          }
        } else {
          s.voltArmTarget = null;
          s.voltTargetBasePos = { x: -1.85, y: 0, z: 3.1 };
          s.voltTargetBaseYaw = Math.PI - 0.5;
          s.voltFlirScanning = true;
          s.voltFlirTarget = { x: 0.0, y: 2.2, z: 0.0 };
          s.voltAction = 'No-load soak: verifying 120 Hz core hum, 0 cm³ Buchholz gas & 480Y/277 V output';
        }
      },
      onExit: (s) => {
        s.voltFlirScanning = false;
        s.logEvent(
          'SOAK',
          `No-load soak clean: 480.0Y/277.1 V steady, Buchholz 0 cm³, phase sequence ${s.latestElec.phaseSequence}.`,
          s.latestElec.phaseSequence === 'A-B-C' ? 'ok' : 'warn',
        );
      },
    });

    // =========================================================================
    // PHASE 10: EAST FACILITY STAGED ENERGIZATION (277 V LIGHTS -> 480 V PUMP) & FLIR SCAN
    // =========================================================================
    add({
      phase: 'PHASE_10_FACILITY_ENERGIZE_FLIR',
      durationSec: 4.5,
      station: 'EAST_FACILITY',
      focus: 'FOCUS_EAST_FACILITY',
      plainTitle: 'Unlocking East Switchboard & Snapping On 277 V Facility Lights',
      plainSub: 'VOLT-TECH removes the East LOTO lock, closes the 480 V Main, and throws Feeder F1 — cabin & yard light up!',
      eeDetail: 'East NEMA 3R 2,000 A Main Breaker CLOSED → Feeder F1 (277 V L-N Lighting ~85 kW, PF 0.98)',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: 4.45, y: 0, z: 0.35 };
        s.voltTargetBaseYaw = Math.PI / 2;
        s.voltArmTool = 'LOTO_HAND';
        s.voltAction = 'Removing East LOTO lock & closing 480 V Main + F1 Lighting';
      },
      onTick: (s, u) => {
        if (u < 0.45) {
          s.voltArmTarget = EAST_MAIN_BREAKER_POS;
          if (u > 0.28 && s.switchgear.eastMainLotoLocked) {
            s.switchgear.eastMainLotoLocked = false;
            s.voltCarryEastLock = true;
            s.switchgear.eastMainBreakerClosed = true;
            s.logEvent('LIVE', 'East 480Y/277 V Main Breaker CLOSED — Switchboard Power-Quality Marquee online!', 'ok');
          }
        } else {
          s.voltArmTarget = EAST_F1_BREAKER_POS;
          if (u > 0.65 && !s.switchgear.feederF1LightsClosed) {
            s.switchgear.feederF1LightsClosed = true;
            s.logEvent('LOAD-1', 'Feeder F1 CLOSED: 277 V Operations Cabin windows & twin 6 m floodlight masts ON (85 kW).', 'ok');
          }
        }
      },
    });

    // 10B: Stage 2 — Close F2 (480 V 3-Phase Dewatering Pump & Axial Fan Skid) + FLIR Thermal Scan!
    add({
      phase: 'PHASE_10_FACILITY_ENERGIZE_FLIR',
      durationSec: 7.5,
      station: 'EAST_FACILITY',
      focus: 'FOCUS_EAST_FACILITY',
      plainTitle: 'Spinning Up the 480 V 3-Phase Dewatering Pump & FLIR Scan',
      plainSub: 'Feeder F2 ramps the twin pumps & fans to 1,800 RPM (640 kW) while VOLT-TECH scans joints with FLIR!',
      eeDetail: 'Feeder F2 Soft-Start (480 V 3-Ph A-B-C, 0→1,800 RPM, ~640 kW / 835 A LV / 29 A HV) + NETA 9.1 FLIR',
      onEnter: (s) => {
        s.voltTargetBasePos = { x: 4.45, y: 0, z: -0.55 };
        s.voltTargetBaseYaw = Math.PI / 2;
        s.voltAction = 'Closing Feeder F2 (480 V 3-Phase Dewatering Pump Skid)';
      },
      onTick: (s, u) => {
        if (u < 0.24) {
          s.voltArmTarget = EAST_F2_BREAKER_POS;
          if (u > 0.14 && !s.switchgear.feederF2PumpClosed) {
            s.switchgear.feederF2PumpClosed = true;
            s.logEvent('LOAD-2', 'Feeder F2 CLOSED: 480 V 3-phase Dewatering Pump & Cooling Fan Skid ramping 0 → 1,800 RPM.', 'ok');
          }
        } else {
          s.voltArmTarget = null;
          // Check reverse-phase trip in SWAPPED_PHASE_ROTATION ablation!
          if (s.electrical.isReversePhaseTripped() && !s.missionHaltedReason) {
            s.haltMission('REVERSE_PHASE_FAULT: Swapped X1/X2 leads drove 480 V pump backward (C-B-A) — reverse-phase relay tripped!');
            return;
          }
          // VOLT-TECH glides back slightly to sweep FLIR across the LV copper busway throat & HV caps!
          if (u > 0.56) {
            s.voltTargetBasePos = { x: 3.1, y: 0, z: 2.8 };
            s.voltTargetBaseYaw = Math.PI - 0.55;
            s.voltFlirScanning = true;
            s.voltFlirTarget = { x: 1.48, y: TX_LV_THROAT_Y, z: 0.0 };
            s.voltAction = 'NETA 9.1 FLIR Thermography Scan: All copper bus joints cool (ΔT ≤ 10 °C)';
          }
        }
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

  private updateRobotKinematics(dt: number): void {
    // 1. ATLAS-SUB smooth perimeter drive + analytical 6-DOF crane IK
    const atlasMove = dt >= 0.99 ? 100 : 3.4 * dt;
    this.atlasBasePos = driveAroundObstacles(this.atlasBasePos, this.atlasTargetBasePos, atlasMove, 1.35);
    this.atlasBaseYaw = lerpAngle(this.atlasBaseYaw, this.atlasTargetBaseYaw, Math.min(1, dt * 5.0));

    const atlasInTransit =
      Math.hypot(this.atlasBasePos.x - this.atlasTargetBasePos.x, this.atlasBasePos.z - this.atlasTargetBasePos.z) > 0.35;
    const effectiveAtlasTcp: Vec3 = atlasInTransit
      ? {
          x: this.atlasBasePos.x + Math.sin(this.atlasBaseYaw) * 1.15,
          y: 3.65,
          z: this.atlasBasePos.z + Math.cos(this.atlasBaseYaw) * 1.15,
        }
      : this.atlasTargetTcp;

    const atlasIk =
      solveAtlasSubIK(
        this.atlasBasePos,
        this.atlasBaseYaw,
        effectiveAtlasTcp,
        this.atlasTargetYaw,
        this.atlasTargetTilt,
        this.atlasTool,
      ) ??
      computeAtlasSubFK(this.atlasBasePos, this.atlasBaseYaw, [0, 1.15, -1.55, 0.2, 0, 0], this.atlasTool);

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
      retreatedOutsideAfb: atlasDistCenter >= 4.2,
      actionLabel: this.atlasAction,
      capsules: atlasIk.capsules,
    };

    // 2. DEX-MECH smooth perimeter drive + mast + dual 7-DOF analytical SRS IK
    const dexMove = dt >= 0.99 ? 100 : 3.2 * dt;
    this.dexBase = {
      pos: driveAroundObstacles(this.dexBase.pos, this.dexTargetBase.pos, dexMove, 0.85),
      yaw: lerpAngle(this.dexBase.yaw, this.dexTargetBase.yaw, Math.min(1, dt * 5.5)),
      mastHeightM: lerp(this.dexBase.mastHeightM, this.dexTargetBase.mastHeightM, Math.min(1, dt * 4.5)),
    };

    const dexInTransit =
      Math.hypot(this.dexBase.pos.x - this.dexTargetBase.pos.x, this.dexBase.pos.z - this.dexTargetBase.pos.z) > 0.25;

    // Compact industrial stowed/ready posture (< 0.28 m forward projection from shoulder!)
    const restQL: [number, number, number, number, number, number, number] = [
      this.dexBase.yaw + 0.65,
      1.32,
      0.0,
      -2.38,
      0,
      0.55,
      0,
    ];
    const restQR: [number, number, number, number, number, number, number] = [
      this.dexBase.yaw - 0.65,
      1.32,
      0.0,
      -2.38,
      0,
      0.55,
      0,
    ];

    const fkL =
      (!dexInTransit && this.dexTargetTcpL
        ? solveDexArmIK(this.dexBase, 'LEFT', this.dexTargetTcpL, this.dexTargetAxisL, this.dexToolL, 0.48)
        : null) ?? computeDexArmFK(this.dexBase, 'LEFT', restQL, this.dexToolL, 0.48);

    const fkR =
      (!dexInTransit && this.dexTargetTcpR
        ? solveDexArmIK(this.dexBase, 'RIGHT', this.dexTargetTcpR, this.dexTargetAxisR, this.dexToolR, 0.48)
        : null) ?? computeDexArmFK(this.dexBase, 'RIGHT', restQR, this.dexToolR, 0.48);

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
      headLookTarget: this.dexTargetTcpR ?? { x: 0, y: 1.4, z: 0 },
      retreatedOutsideAfb: dexDistCenter >= 4.2,
      cadweldFlashActive: this.cadweldFlashActive,
      cadweldFlashPos: { ...this.cadweldFlashPos },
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

    // 3. VOLT-TECH fast crushed-rock rover + 4-DOF FRP Hot-Stick + 6-DOF LOTO Arm
    const voltMove = dt >= 0.99 ? 100 : 5.4 * dt; // fast yard rover across 19 m West-to-East corridor!
    this.voltBasePos = driveAroundObstacles(this.voltBasePos, this.voltTargetBasePos, voltMove, 0.85);
    this.voltBaseYaw = lerpAngle(this.voltBaseYaw, this.voltTargetBaseYaw, Math.min(1, dt * 6.5));

    const stickFk =
      (this.voltStickTarget
        ? solveVoltStickIK(this.voltBasePos, this.voltBaseYaw, this.voltStickTarget, this.voltStickTool)
        : null) ?? computeVoltStickFK(this.voltBasePos, this.voltBaseYaw, [0, 1.18, 1.35, 0], this.voltStickTool);

    const armFk =
      (this.voltArmTarget
        ? solveVoltArmIK(this.voltBasePos, this.voltBaseYaw, this.voltArmTarget, this.voltArmTool)
        : null) ?? computeVoltArmFK(this.voltBasePos, this.voltBaseYaw, [0, 0.85, -1.65, 0.8, 0, 0], this.voltArmTool);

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
      capsules: [...getVoltBaseCapsules(this.voltBasePos, this.voltBaseYaw), ...stickFk.capsules, ...armFk.capsules],
    };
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
      [...this.physics.getPorcelainObbs(), ...this.physics.getInstalledStructureObbs()],
      {
        dexActiveComponentId: this.dexActiveCompId,
        atlasActiveComponentId: this.atlasHoldingId,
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

    if (!this.missionComplete && !this.missionHaltedReason && this.stepIdx < this.steps.length) {
      const cur = this.steps[this.stepIdx];
      if (this.stepElapsed === 0) {
        this.currentPhase = cur.phase;
        this.currentStation = cur.station;
        this.currentFocus = cur.focus;
        this.plainTitle = cur.plainTitle;
        this.plainSub = cur.plainSub;
        this.eeDetail = cur.eeDetail;
        cur.onEnter?.(this);
      }
      this.stepElapsed += dt;
      const u = Math.min(1, this.stepElapsed / Math.max(0.05, cur.durationSec));
      cur.onTick?.(this, u);
      if (this.stepElapsed >= cur.durationSec && !this.missionHaltedReason) {
        cur.onExit?.(this);
        this.stepIdx++;
        this.stepElapsed = 0;
      }
    }

    this.updateRobotKinematics(dt);
    this.physics.stepFixed();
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

  public stepUntilComplete(maxSimSec = 260): SubstationSnapshot {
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
      missionComplete: this.missionComplete,
      missionHaltedReason: this.missionHaltedReason,
    };

    const totalSteps = Math.max(1, this.steps.length);
    const phaseProgress = this.missionComplete ? 1 : Math.min(0.99, (this.stepIdx + Math.min(1, this.stepElapsed / Math.max(0.1, this.steps[this.stepIdx]?.durationSec ?? 1))) / totalSteps);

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
      metrics,
      eventLog: this.eventLog.slice(),
    };
  }

  public dispose(): void {
    this.physics.dispose();
  }
}
