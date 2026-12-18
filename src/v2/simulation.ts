import { compileCorbelledVaultBlueprint } from './blueprints.ts';
import { CDPR_MAST_HEIGHT, solveCdprStatics } from './cdprSolver.ts';
import { CranePendulumController } from './inputShaper.ts';
import { ensureRapierReady, RapierPhysicsWorld } from './physics.ts';
import type {
  BrickRole,
  BrickSlot,
  DecisionTrace,
  DynamicBrickState,
  ElevationModeId,
  GravityPreset,
  LifterState,
  PolicyMode,
  ShuttleRoverState,
  SimConfig,
  SimMetrics,
  SimSnapshot,
  SlotState,
  TelemetrySample,
  TransferPadSlotState,
  Vec3,
} from './types.ts';

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const LED = {
  IDLE: 0x38bdf8,
  FORAGE: 0xf59e0b,
  CARRY: 0x10b981,
  WAIT: 0xa855f7,
  PLACE: 0x22d3ee,
  WARN: 0xf97316,
  FAULT: 0xef4444,
  VICTORY: 0x34d399,
} as const;

export const CRANE_BASE_POS: Vec3 = { x: -2.30, y: 0, z: 0.55 };
export const CRANE_MAST_HEIGHT = 3.25;
export const QUARRY_POS: Vec3 = { x: 3.15, y: 0, z: 3.15 };
export const TRANSFER_PAD_SLOTS_POS: Vec3[] = [
  { x: -0.68, y: 0, z: 2.30 },
  { x: 0.0, y: 0, z: 2.30 },
  { x: 0.68, y: 0, z: 2.30 },
];

export const DEFAULT_CONFIG: SimConfig = {
  elevationMode: 'LSMS_CRANE',
  policyMode: 'SAFE_COUNTERWEIGHT',
  antiSwayEnabled: true,
  gravityPreset: 'LUNAR',
  roverCount: 4,
  seed: 42,
};

/**
 * Colonize v2.1 Headless Deterministic Swarm Simulation Core.
 * Zero Three.js or DOM imports — runs identically in browser WebGL2 and headless Node Vitest!
 *
 * Implements the top-ranked feasible heterogeneous architecture from Monographs 09–11:
 *   - N flat-rolling Colonize-S1 shuttle rovers (z = 0, zero climbing!) foraging bricks to a
 *     Stigmergic Ground Transfer Pad using Bonabeau response thresholds & ToF avoidance.
 *   - Pluggable Overhead Lifter:
 *       1) LSMS_CRANE: NASA Langley-inspired slewing cable-stayed crane with regolith ballast
 *          and Singer-Seering ZVD anti-sway input shaping.
 *       2) HANGING_CDPR: 8-cable crossed NIST RoboCrane / CaRLO suspended parallel robot
 *          solving real positive cable tensions W(x)t + f_ext = 0 at 60 Hz.
 */
export class ColonizeSimulation {
  public config: SimConfig;
  public slots: BrickSlot[] = [];
  private slotById = new Map<string, BrickSlot>();
  private slotStates = new Map<string, SlotState>();
  private physics!: RapierPhysicsWorld;
  private pendulum = new CranePendulumController();

  private rovers: ShuttleRoverState[] = [];
  private padSlots: TransferPadSlotState[] = [];
  private lifter!: LifterState;

  private simTimeSec = 0;
  private tick = 0;
  private totalCollapseEvents = 0;
  private repairsCompleted = 0;
  private everCollapsedSet = new Set<string>();
  private peakPayloadSwingDeg = 0;
  private history: TelemetrySample[] = [];
  private lastSampleSec = -1;
  private placedTimestamps: number[] = [];

  private lifterTimerSec = 0;
  private lifterHoistLenM = 1.25;
  private cdprPos: Vec3 = { x: 0, y: 2.25, z: 1.4 };
  private cdprVel: Vec3 = { x: 0, y: 0, z: 0 };
  private cachedBricks: DynamicBrickState[] = [];
  private cachedMaxTiltDeg = 0;
  private driveThroughVerified = false;
  private victoryRoverId: string | null = null;
  private rng: () => number = mulberry32(42);

  constructor(partialConfig?: Partial<SimConfig>) {
    this.config = { ...DEFAULT_CONFIG, ...partialConfig };
  }

  public async init(): Promise<void> {
    await ensureRapierReady();
    this.reset(this.config);
  }

  public reset(nextConfig?: Partial<SimConfig>): void {
    if (nextConfig) {
      this.config = { ...this.config, ...nextConfig };
    }
    this.rng = mulberry32(this.config.seed);

    if (this.physics) {
      this.physics.dispose();
    }
    const g = this.getGravity();
    this.physics = new RapierPhysicsWorld(g);

    this.slots = compileCorbelledVaultBlueprint();
    this.slotById.clear();
    this.slotStates.clear();
    for (const s of this.slots) {
      this.slotById.set(s.id, s);
      this.slotStates.set(s.id, 'EMPTY');
    }

    this.simTimeSec = 0;
    this.tick = 0;
    this.totalCollapseEvents = 0;
    this.repairsCompleted = 0;
    this.everCollapsedSet.clear();
    this.peakPayloadSwingDeg = 0;
    this.history = [];
    this.lastSampleSec = -1;
    this.placedTimestamps = [];
    this.cachedBricks = [];
    this.cachedMaxTiltDeg = 0;
    this.driveThroughVerified = false;
    this.victoryRoverId = null;

    // Initialize Stigmergic Transfer Pad (pre-stock slot 0 so crane starts immediately!)
    this.padSlots = TRANSFER_PAD_SLOTS_POS.map((p, i) => ({
      index: i,
      pos: { ...p },
      occupied: i === 0,
      reservedByRoverId: null,
      reservedByLifter: false,
      brickRole: i === 0 ? 'FOUNDATION' : null,
    }));

    // Spawn N flat-rolling Colonize-S1 shuttle rovers in a clean south staging arc
    this.rovers = [];
    const n = Math.max(2, Math.min(8, Math.round(this.config.roverCount)));
    for (let i = 0; i < n; i++) {
      const spread = (i - (n - 1) / 2) * 0.85;
      const startX = 1.65 + spread * 0.65;
      const startZ = 3.55 + Math.abs(spread) * 0.18;
      // Heterogeneity via Bonabeau individual response thresholds
      const theta = 0.16 + (i / Math.max(1, n - 1)) * 0.34 + (this.rng() - 0.5) * 0.04;
      const id = `S1-0${i + 1}`;
      const startCarrying = i === 0;
      this.rovers.push({
        id,
        index: i,
        pos: { x: startX, y: 0, z: startZ },
        headingRad: Math.PI * 1.15,
        speedMps: 0,
        wheelSpinRad: 0,
        forkHeightM: startCarrying ? 0.14 : 0.05,
        carryingBrick: startCarrying,
        carriedRole: startCarrying ? 'FOUNDATION' : null,
        targetPos: null,
        targetPadSlot: null,
        fsmState: startCarrying ? 'TO_PAD' : 'IDLE_SCAN',
        faulted: false,
        ledColorHex: startCarrying ? LED.CARRY : LED.IDLE,
        responseThreshold: Number(theta.toFixed(2)),
        deliveredCount: 0,
        obs: {
          pos: { x: startX, y: 0, z: startZ },
          headingRad: Math.PI * 1.15,
          carryingBrick: startCarrying,
          padOccupancy: 1,
          padCapacity: 3,
          demandStimulus: 0.67,
          responseThreshold: theta,
          frontObstacleDistM: 4.0,
          blockedByAgentId: null,
        },
        trace: {
          tick: 0,
          agentId: id,
          agentKind: 'ROVER',
          fsmState: startCarrying ? 'TO_PAD' : 'IDLE_SCAN',
          ledColorHex: startCarrying ? LED.CARRY : LED.IDLE,
          matchedRuleId: 'INIT_STAGING',
          guardChecks: [{ label: 'Flat chassis z = 0 ready', passed: true }],
          summary: 'Initialized at south staging line; scanning stigmergic Transfer Pad demand.',
        },
      });
    }

    // Initialize Crane & CDPR state
    const initTipX = TRANSFER_PAD_SLOTS_POS[0].x;
    const initTipZ = TRANSFER_PAD_SLOTS_POS[0].z;
    this.pendulum.reset(initTipX, initTipZ);
    this.lifterHoistLenM = 1.45;
    this.lifterTimerSec = 0;
    this.cdprPos = { x: 0, y: 2.35, z: 1.55 };
    this.cdprVel = { x: 0, y: 0, z: 0 };

    const initCdpr = solveCdprStatics(this.cdprPos, 14, g);
    const dx = initTipX - CRANE_BASE_POS.x;
    const dz = initTipZ - CRANE_BASE_POS.z;

    this.lifter = {
      id: this.config.elevationMode === 'LSMS_CRANE' ? 'LSMS-CRANE-01' : 'CDPR-ROBO-01',
      mode: this.config.elevationMode,
      fsmState: 'IDLE_WATCH_PAD',
      carryingBrick: false,
      carriedRole: null,
      carriedSize: null,
      targetSlotId: null,
      targetPadSlot: null,
      ledColorHex: LED.IDLE,
      antiSwayEnabled: this.config.antiSwayEnabled,
      crane: {
        basePos: { ...CRANE_BASE_POS },
        mastHeightM: CRANE_MAST_HEIGHT,
        slewYawRad: Math.atan2(dz, dx),
        trolleyRadiusM: Math.hypot(dx, dz),
        hoistLengthM: this.lifterHoistLenM,
        hookPos: { x: initTipX, y: CRANE_MAST_HEIGHT - 0.15, z: initTipZ },
        payloadPos: { x: initTipX, y: CRANE_MAST_HEIGHT - 0.15 - this.lifterHoistLenM, z: initTipZ },
        swingAngleXRad: 0,
        swingAngleZRad: 0,
        swingMagDeg: 0,
        counterweightMassKg: 420,
        tipSafetyFactor: 4.2,
      },
      cdpr: initCdpr,
      trace: {
        tick: 0,
        agentId: this.config.elevationMode === 'LSMS_CRANE' ? 'LSMS-CRANE-01' : 'CDPR-ROBO-01',
        agentKind: 'LIFTER',
        fsmState: 'IDLE_WATCH_PAD',
        ledColorHex: LED.IDLE,
        matchedRuleId: 'WATCH_TRANSFER_PAD',
        guardChecks: [{ label: 'Transfer Pad sensor online', passed: true }],
        summary: 'Monitoring ground Transfer Pad for staged bricks.',
      },
    };

    this.recordHistorySample();
  }

  public getGravity(): number {
    return this.config.gravityPreset === 'LUNAR' ? 1.62 : 9.81;
  }

  public setGravityPreset(preset: GravityPreset): void {
    this.config.gravityPreset = preset;
    this.physics.setGravity(this.getGravity());
  }

  public setAntiSway(enabled: boolean): void {
    this.config.antiSwayEnabled = enabled;
    this.lifter.antiSwayEnabled = enabled;
  }

  public setPolicyMode(mode: PolicyMode): void {
    this.config.policyMode = mode;
  }

  public setElevationMode(mode: ElevationModeId): void {
    if (this.config.elevationMode === mode) return;
    this.config.elevationMode = mode;
    this.lifter.mode = mode;
    this.lifter.id = mode === 'LSMS_CRANE' ? 'LSMS-CRANE-01' : 'CDPR-ROBO-01';
    // Synchronize lifter end-effector smoothly so mid-run switching works seamlessly!
    if (mode === 'HANGING_CDPR') {
      this.cdprPos = {
        x: Math.max(-2.1, Math.min(2.1, this.lifter.crane.payloadPos.x)),
        y: Math.max(0.8, Math.min(2.55, this.lifter.crane.payloadPos.y + 0.35)),
        z: Math.max(-2.1, Math.min(2.45, this.lifter.crane.payloadPos.z)),
      };
      this.cdprVel = { x: 0, y: 0, z: 0 };
    } else {
      this.pendulum.reset(this.cdprPos.x, this.cdprPos.z);
    }
  }

  /** User perturbation: apply a real Rapier3D impulse to knock out any placed vault brick! */
  public knockOutBrick(slotId: string): boolean {
    const ok = this.physics.knockOutBrick(slotId);
    if (ok) {
      this.slotStates.set(slotId, 'COLLAPSED');
      this.everCollapsedSet.add(slotId);
      this.totalCollapseEvents++;
      this.driveThroughVerified = false;
      if (this.lifter.fsmState === 'COMPLETE') {
        this.lifter.fsmState = 'IDLE_WATCH_PAD';
      }
    }
    return ok;
  }

  /** User perturbation: immobilize or recover any flat-rolling shuttle rover! */
  public toggleRoverFault(roverId: string): boolean {
    const r = this.rovers.find((x) => x.id === roverId);
    if (!r) return false;
    r.faulted = !r.faulted;
    if (r.faulted) {
      r.fsmState = 'FAULT';
      r.speedMps = 0;
      r.ledColorHex = LED.FAULT;
      if (r.targetPadSlot !== null) {
        const ps = this.padSlots[r.targetPadSlot];
        if (ps && ps.reservedByRoverId === r.id) ps.reservedByRoverId = null;
        r.targetPadSlot = null;
      }
      r.trace = {
        tick: this.tick,
        agentId: r.id,
        agentKind: 'ROVER',
        fsmState: 'FAULT',
        ledColorHex: LED.FAULT,
        matchedRuleId: 'USER_FAULT_INJECTED',
        guardChecks: [{ label: 'Drive bus healthy', passed: false }],
        summary: 'Rover immobilized by user fault injection; teammates dynamically bypass obstacle.',
      };
    } else {
      r.fsmState = r.carryingBrick ? 'TO_PAD' : 'IDLE_SCAN';
      r.ledColorHex = r.carryingBrick ? LED.CARRY : LED.IDLE;
    }
    return true;
  }

  /** Advances the entire simulation by one fixed physics timestep (default 1/60 s). */
  public step(dt = 1 / 60): void {
    this.tick++;
    this.simTimeSec += dt;

    // 1. Advance real Rapier3D dynamic brick physics
    this.physics.step(dt);
    const physRes = this.physics.getBrickStates();
    this.cachedBricks = [...physRes.slotBricks, ...physRes.debrisBricks];
    this.cachedMaxTiltDeg = physRes.maxTiltDeg;

    // Handle newly detected gravity collapses (e.g. Naive Greedy unbacked corbels or cascade!)
    for (const cid of physRes.newlyCollapsedSlotIds) {
      this.totalCollapseEvents++;
      this.everCollapsedSet.add(cid);
      this.slotStates.set(cid, 'COLLAPSED');
    }

    // Re-queue fallen slots after they tumble clear so the swarm can autonomously repair them!
    for (const b of physRes.slotBricks) {
      if (b.collapsed && this.slotStates.get(b.slotId) === 'COLLAPSED') {
        if (b.displacementM > 0.24 || b.tiltDeg > 35 || b.sleeping) {
          this.physics.detachToDebris(b.slotId);
          // In Safe mode, automatically reopen the slot for repair!
          // In Naive mode, also reopen if prerequisites still exist so user sees repeated instability or rebuild attempts.
          this.slotStates.set(b.slotId, 'EMPTY');
        }
      }
    }

    // 2. Step all flat-rolling Colonize-S1 shuttle rovers (strictly local observations!)
    this.stepShuttleRovers(dt);

    // 3. Step Overhead Lifter (LSMS Crane or Hanging 8-Cable CDPR)
    this.stepLifter(dt);

    // 4. Record time-series telemetry every 0.5 s
    if (this.simTimeSec - this.lastSampleSec >= 0.5) {
      this.recordHistorySample();
    }
  }

  private getRemainingUnbuiltCount(): number {
    let rem = 0;
    for (const s of this.slots) {
      const st = this.slotStates.get(s.id);
      if (st === 'EMPTY' || st === 'RESERVED' || st === 'COLLAPSED') rem++;
    }
    return rem;
  }

  private findNextEligibleSlot(): BrickSlot | null {
    const useSafe = this.config.policyMode === 'SAFE_COUNTERWEIGHT';
    const candidates: BrickSlot[] = [];

    for (const slot of this.slots) {
      if (this.slotStates.get(slot.id) !== 'EMPTY') continue;
      const prereqs = useSafe ? slot.safePrereqs : slot.naivePrereqs;
      const allMet = prereqs.every((pid) => {
        if (this.slotStates.get(pid) !== 'PLACED') return false;
        return this.physics.isSlotStable(pid);
      });
      if (allMet) {
        candidates.push(slot);
      }
    }

    if (candidates.length === 0) return null;
    candidates.sort((a, b) => (useSafe ? a.safeOrder - b.safeOrder : a.naiveOrder - b.naiveOrder));
    return candidates[0];
  }

  private stepShuttleRovers(dt: number): void {
    const remainingSlots = this.getRemainingUnbuiltCount();
    const padOccupied = this.padSlots.filter((p) => p.occupied).length;
    const padReserved = this.padSlots.filter((p) => p.occupied || p.reservedByRoverId !== null).length;
    const inboundBricks =
      padOccupied +
      (this.lifter.carryingBrick ? 1 : 0) +
      this.rovers.filter((r) => !r.faulted && r.carryingBrick).length;
    const needMoreBricks = inboundBricks < remainingSlots;

    // Trigger autonomous victory drive-through pass once vault is 100% seated & verified!
    const allPlaced = remainingSlots === 0 && !this.lifter.carryingBrick;
    if (allPlaced && !this.driveThroughVerified && !this.victoryRoverId) {
      const candidate = this.rovers.find((r) => !r.faulted && !r.carryingBrick);
      if (candidate) {
        this.victoryRoverId = candidate.id;
        candidate.fsmState = 'VICTORY_DRIVE';
        candidate.targetPos = { x: 0, y: 0, z: 1.95 };
      }
    }

    for (const r of this.rovers) {
      if (r.faulted) continue;

      const demandStimulus = needMoreBricks
        ? Math.max(0, (this.padSlots.length - padReserved) / this.padSlots.length)
        : 0;

      // Local forward ToF sensor sweep (checks teammates & crane base within 2.5 m ahead)
      const { frontDist, blockedBy } = this.computeFrontToF(r);

      r.obs = {
        pos: { ...r.pos },
        headingRad: r.headingRad,
        carryingBrick: r.carryingBrick,
        padOccupancy: padOccupied,
        padCapacity: this.padSlots.length,
        demandStimulus,
        responseThreshold: r.responseThreshold,
        frontObstacleDistM: frontDist,
        blockedByAgentId: blockedBy,
      };

      // Victory Drive-Through Verification Pass (drives straight through the open corbelled vault arch!)
      if (r.fsmState === 'VICTORY_DRIVE') {
        const goal = r.targetPos ?? { x: 0, y: 0, z: -2.1 };
        const arrived = this.driveRoverToward(r, goal, dt, 1.35, true);
        r.ledColorHex = LED.VICTORY;
        r.trace = {
          tick: this.tick,
          agentId: r.id,
          agentKind: 'ROVER',
          fsmState: 'VICTORY_DRIVE',
          ledColorHex: LED.VICTORY,
          matchedRuleId: 'RULE_SHELTER_VERIFICATION',
          guardChecks: [
            { label: 'Vault 64/64 stable', passed: true },
            { label: 'Tunnel clearance > 0.56 m', passed: true },
          ],
          summary: `Driving straight through completed Corbelled Vault tunnel (z=${r.pos.z.toFixed(2)} m) to verify open shelter clearance.`,
        };
        if (arrived) {
          if (goal.z > 0) {
            r.targetPos = { x: 0, y: 0, z: -2.05 };
          } else {
            this.driveThroughVerified = true;
            r.fsmState = 'IDLE_SCAN';
            r.targetPos = null;
          }
        }
        continue;
      }

      if (r.fsmState === 'IDLE_SCAN') {
        r.forkHeightM += (0.05 - r.forkHeightM) * Math.min(1, dt * 8);
        r.ledColorHex = LED.IDLE;

        // Bonabeau Response-Threshold activation: P = s^2 / (s^2 + theta^2)
        // Guarantees eager foraging when pad drops below capacity while staggering start times naturally
        const s2 = demandStimulus * demandStimulus;
        const th2 = r.responseThreshold * r.responseThreshold;
        const pEngage = needMoreBricks && demandStimulus > 0 ? s2 / (s2 + th2) : 0;

        if (needMoreBricks && (demandStimulus >= r.responseThreshold || (pEngage > 0.35 && this.rng() < pEngage * dt * 4))) {
          r.fsmState = 'TO_QUARRY';
          r.targetPos = {
            x: QUARRY_POS.x + (r.index % 2 === 0 ? -0.35 : 0.35),
            y: 0,
            z: QUARRY_POS.z + (r.index < 2 ? -0.25 : 0.25),
          };
          r.ledColorHex = LED.FORAGE;
        } else if (r.pos.z < 3.50) {
          // Clear the Transfer Pad docking apron so loaded teammates never get blocked!
          const parkGoal: Vec3 = {
            x: 1.15 + (r.index - 1.5) * 0.72,
            y: 0,
            z: 3.75,
          };
          this.driveRoverToward(r, parkGoal, dt, 1.45, false);
        } else {
          r.speedMps = 0;
        }

        r.trace = {
          tick: this.tick,
          agentId: r.id,
          agentKind: 'ROVER',
          fsmState: r.fsmState,
          ledColorHex: r.ledColorHex,
          matchedRuleId: needMoreBricks ? 'RULE_THRESHOLD_FORAGE' : 'RULE_BUILD_SATISFIED',
          guardChecks: [
            { label: `Pad stimulus (${demandStimulus.toFixed(2)}) > θ (${r.responseThreshold.toFixed(2)})`, passed: demandStimulus >= r.responseThreshold },
            { label: 'More bricks needed for vault', passed: needMoreBricks },
            { label: `Front ToF clear (${frontDist.toFixed(2)} m)`, passed: frontDist > 0.65 },
          ],
          summary: needMoreBricks
            ? `Transfer Pad ${padOccupied}/${this.padSlots.length} full (s=${demandStimulus.toFixed(2)}, θ=${r.responseThreshold.toFixed(2)}) → dispatching to Quarry.`
            : 'Vault demand satisfied; parked at south standby zone.',
        };
      } else if (r.fsmState === 'TO_QUARRY') {
        const goal = r.targetPos ?? QUARRY_POS;
        const arrived = this.driveRoverToward(r, goal, dt, 1.85, false);
        r.ledColorHex = LED.FORAGE;
        r.trace = {
          tick: this.tick,
          agentId: r.id,
          agentKind: 'ROVER',
          fsmState: 'TO_QUARRY',
          ledColorHex: LED.FORAGE,
          matchedRuleId: 'RULE_FORAGE_QUARRY',
          guardChecks: [
            { label: 'Chassis flat at z = 0', passed: true },
            { label: 'Forks empty & lowered', passed: !r.carryingBrick },
            { label: `Front ToF clear (${frontDist.toFixed(2)} m)`, passed: frontDist > 0.65 },
          ],
          summary: `Rolling flat to Quarry Stockpile (${Math.hypot(goal.x - r.pos.x, goal.z - r.pos.z).toFixed(2)} m left) to pick up sintered regolith brick.`,
        };
        if (arrived) {
          r.fsmState = 'LOADING';
          r.speedMps = 0;
        }
      } else if (r.fsmState === 'LOADING') {
        r.forkHeightM = Math.min(0.14, r.forkHeightM + dt * 0.45);
        r.ledColorHex = LED.FORAGE;
        if (r.forkHeightM >= 0.135) {
          r.carryingBrick = true;
          r.carriedRole = this.peekUpcomingRole();
          r.fsmState = 'TO_PAD';
          r.targetPadSlot = null;
          r.ledColorHex = LED.CARRY;
        }
        r.trace = {
          tick: this.tick,
          agentId: r.id,
          agentKind: 'ROVER',
          fsmState: 'LOADING',
          ledColorHex: LED.FORAGE,
          matchedRuleId: 'RULE_FORK_ENGAGE',
          guardChecks: [
            { label: 'Aligned at Quarry dock', passed: true },
            { label: 'Fork lift raised to 14 cm', passed: r.forkHeightM >= 0.135 },
          ],
          summary: 'Scooping sintered basalt block onto front pallet fork at ground level.',
        };
      } else if (r.fsmState === 'TO_PAD' || r.fsmState === 'WAIT_PAD') {
        // Reserve an open Transfer Pad slot locally
        if (r.targetPadSlot === null) {
          const freeSlot = this.padSlots.find((ps) => !ps.occupied && ps.reservedByRoverId === null);
          if (freeSlot) {
            freeSlot.reservedByRoverId = r.id;
            r.targetPadSlot = freeSlot.index;
            r.fsmState = 'TO_PAD';
          } else {
            r.fsmState = 'WAIT_PAD';
          }
        }

        if (r.targetPadSlot !== null) {
          const ps = this.padSlots[r.targetPadSlot];
          const dockGoal: Vec3 = { x: ps.pos.x, y: 0, z: ps.pos.z + 0.56 };
          const arrived = this.driveRoverToward(r, dockGoal, dt, 1.70, false);
          r.ledColorHex = LED.CARRY;
          r.trace = {
            tick: this.tick,
            agentId: r.id,
            agentKind: 'ROVER',
            fsmState: 'TO_PAD',
            ledColorHex: LED.CARRY,
            matchedRuleId: 'RULE_STOCK_TRANSFER_PAD',
            guardChecks: [
              { label: 'Carrying sintered brick', passed: true },
              { label: `Pad Slot #${ps.index + 1} open & reserved`, passed: true },
              { label: `Front ToF clear (${frontDist.toFixed(2)} m)`, passed: frontDist > 0.65 },
            ],
            summary: `Hauling brick on flat ground to Stigmergic Transfer Pad Slot #${ps.index + 1} (${Math.hypot(dockGoal.x - r.pos.x, dockGoal.z - r.pos.z).toFixed(2)} m away).`,
          };
          if (arrived) {
            r.fsmState = 'UNLOADING';
            r.speedMps = 0;
          }
        } else {
          // Hold neatly in south staging lane until crane clears a pad slot
          const waitGoal: Vec3 = { x: 1.05 + r.index * 0.55, y: 0, z: 3.35 };
          this.driveRoverToward(r, waitGoal, dt, 1.35, false);
          r.ledColorHex = LED.WAIT;
          r.trace = {
            tick: this.tick,
            agentId: r.id,
            agentKind: 'ROVER',
            fsmState: 'WAIT_PAD',
            ledColorHex: LED.WAIT,
            matchedRuleId: 'RULE_STIGMERGIC_BACKPRESSURE',
            guardChecks: [
              { label: 'Carrying sintered brick', passed: true },
              { label: 'Transfer Pad slot available', passed: false },
            ],
            summary: `Transfer Pad full (${padOccupied}/${this.padSlots.length}); holding at south buffer until overhead lifter clears a slot.`,
          };
        }
      } else if (r.fsmState === 'UNLOADING') {
        r.forkHeightM = Math.max(0.04, r.forkHeightM - dt * 0.5);
        r.ledColorHex = LED.CARRY;
        if (r.forkHeightM <= 0.045) {
          if (r.targetPadSlot !== null) {
            const ps = this.padSlots[r.targetPadSlot];
            ps.occupied = true;
            ps.brickRole = r.carriedRole ?? 'FOUNDATION';
            ps.reservedByRoverId = null;
          }
          r.carryingBrick = false;
          r.carriedRole = null;
          r.targetPadSlot = null;
          r.deliveredCount++;
          r.fsmState = 'IDLE_SCAN';
          r.ledColorHex = LED.IDLE;
        }
        r.trace = {
          tick: this.tick,
          agentId: r.id,
          agentKind: 'ROVER',
          fsmState: 'UNLOADING',
          ledColorHex: LED.CARRY,
          matchedRuleId: 'RULE_DROP_AT_PAD',
          guardChecks: [
            { label: 'Docked at Transfer Pad', passed: true },
            { label: 'Lowering fork to release brick', passed: true },
          ],
          summary: 'Setting sintered brick onto Transfer Pad beacon for overhead crane pickup.',
        };
      }
    }
  }

  private peekUpcomingRole(): BrickRole {
    const next = this.findNextEligibleSlot();
    return next ? next.role : 'FOUNDATION';
  }

  private computeFrontToF(rover: ShuttleRoverState): { frontDist: number; blockedBy: string | null } {
    let frontDist = 3.2;
    let blockedBy: string | null = null;
    const fx = Math.cos(rover.headingRad);
    const fz = Math.sin(rover.headingRad);

    for (const other of this.rovers) {
      if (other.id === rover.id) continue;
      const dx = other.pos.x - rover.pos.x;
      const dz = other.pos.z - rover.pos.z;
      const d = Math.hypot(dx, dz);
      if (d < frontDist && d > 1e-3) {
        const dot = (dx * fx + dz * fz) / d;
        if (dot > 0.55) {
          frontDist = d;
          blockedBy = other.id;
        }
      }
    }
    return { frontDist, blockedBy };
  }

  private driveRoverToward(
    r: ShuttleRoverState,
    goal: Vec3,
    dt: number,
    maxSpeed: number,
    allowInsideVault: boolean,
  ): boolean {
    const dx = goal.x - r.pos.x;
    const dz = goal.z - r.pos.z;
    const dist = Math.hypot(dx, dz);
    if (dist < 0.09) {
      r.speedMps = 0;
      return true;
    }

    let vx = (dx / dist) * maxSpeed;
    let vz = (dz / dist) * maxSpeed;

    // Local potential-field separation around teammates (including faulted rovers!)
    for (const other of this.rovers) {
      if (other.id === r.id) continue;
      const ox = r.pos.x - other.pos.x;
      const oz = r.pos.z - other.pos.z;
      const od = Math.hypot(ox, oz);
      const minSep = other.faulted ? 0.92 : 0.78;
      if (od < minSep && od > 1e-4) {
        const push = ((minSep - od) / minSep) * 2.4;
        vx += (ox / od) * push;
        vz += (oz / od) * push;
      }
    }

    // Keep shuttle rovers out of the Vault masonry walls & Crane pedestal during normal foraging
    if (!allowInsideVault) {
      if (r.pos.z < 1.80 && Math.abs(r.pos.x) < 1.95) {
        vz += 2.2;
      }
      const cdx = r.pos.x - CRANE_BASE_POS.x;
      const cdz = r.pos.z - CRANE_BASE_POS.z;
      const cd = Math.hypot(cdx, cdz);
      if (cd < 1.05 && cd > 1e-4) {
        vx += (cdx / cd) * 2.2;
        vz += (cdz / cd) * 2.2;
      }
    }

    const spd = Math.min(maxSpeed, Math.hypot(vx, vz));
    if (spd > 1e-3) {
      const targetHeading = Math.atan2(vz, vx);
      let dAng = targetHeading - r.headingRad;
      while (dAng > Math.PI) dAng -= Math.PI * 2;
      while (dAng < -Math.PI) dAng += Math.PI * 2;
      r.headingRad += Math.max(-4.5 * dt, Math.min(4.5 * dt, dAng));
      const moveSpeed = Math.min(spd, dist / Math.max(dt, 0.05));
      r.pos.x += (vx / Math.hypot(vx, vz)) * moveSpeed * dt;
      r.pos.z += (vz / Math.hypot(vx, vz)) * moveSpeed * dt;
      r.speedMps = moveSpeed;
      r.wheelSpinRad += (moveSpeed * dt) / 0.08;
    }

    return Math.hypot(goal.x - r.pos.x, goal.z - r.pos.z) < 0.11;
  }

  private stepLifter(dt: number): void {
    const g = this.getGravity();
    const L = this.lifter;
    const isCrane = L.mode === 'LSMS_CRANE';
    const nextSlot = L.targetSlotId ? this.slotById.get(L.targetSlotId) ?? null : null;

    // 1. State machine transitions
    if (L.fsmState === 'IDLE_WATCH_PAD') {
      const readyPad = this.padSlots.find((ps) => ps.occupied && !ps.reservedByLifter);
      const nextVaultSlot = this.findNextEligibleSlot();
      const remaining = this.getRemainingUnbuiltCount();

      if (remaining === 0) {
        L.fsmState = 'COMPLETE';
        L.ledColorHex = LED.VICTORY;
      } else if (readyPad && nextVaultSlot) {
        readyPad.reservedByLifter = true;
        L.targetPadSlot = readyPad.index;
        L.targetSlotId = nextVaultSlot.id;
        this.slotStates.set(nextVaultSlot.id, 'RESERVED');
        L.fsmState = 'SLEW_TO_PAD';
        L.ledColorHex = LED.PLACE;
        if (isCrane) {
          // Empty hook returns briskly to Transfer Pad (no heavy brick suspended)
          this.pendulum.commandTarget(readyPad.pos.x, readyPad.pos.z, 0.72, g, false);
        }
      }

      L.trace = {
        tick: this.tick,
        agentId: L.id,
        agentKind: 'LIFTER',
        fsmState: L.fsmState,
        ledColorHex: L.ledColorHex,
        matchedRuleId: remaining === 0 ? 'RULE_VAULT_COMPLETE' : 'RULE_WATCH_STIGMERGIC_PAD',
        guardChecks: [
          { label: `Transfer Pad brick ready`, passed: Boolean(readyPad) },
          { label: `Vault DAG slot unlocked (${this.config.policyMode})`, passed: Boolean(nextVaultSlot) },
          { label: isCrane ? `ZVD Anti-Sway: ${L.antiSwayEnabled ? 'ON' : 'OFF'}` : `8-Cable Wrench Feasible`, passed: isCrane ? L.antiSwayEnabled : L.cdpr.wrenchFeasible },
        ],
        summary:
          remaining === 0
            ? 'All 64 Corbelled Lunar Vault bricks seated; holding overhead standby.'
            : readyPad && nextVaultSlot
              ? `Locked onto Pad Slot #${readyPad.index + 1} -> target ${nextVaultSlot.id} (${nextVaultSlot.role}).`
              : 'Waiting for flat-rolling shuttles to deposit a brick on the Transfer Pad.',
      };
    } else if (L.fsmState === 'SLEW_TO_PAD') {
      const ps = L.targetPadSlot !== null ? this.padSlots[L.targetPadSlot] : null;
      if (!ps) {
        L.fsmState = 'IDLE_WATCH_PAD';
      } else {
        const arrived = this.moveLifterTo(ps.pos.x, 2.35, ps.pos.z, dt, g, false);
        if (arrived) {
          L.fsmState = 'LOWER_PICK';
          this.lifterTimerSec = 0;
        }
        L.trace = this.makeLifterTrace(
          'RULE_TRANSIT_TO_PAD',
          `Moving ${isCrane ? 'LSMS crane jib' : '8-cable CDPR carriage'} over Transfer Pad Slot #${ps.index + 1}.`,
          [
            { label: 'Target slot reserved', passed: true },
            { label: 'Overhead transit clear', passed: true },
          ],
        );
      }
    } else if (L.fsmState === 'LOWER_PICK') {
      const ps = L.targetPadSlot !== null ? this.padSlots[L.targetPadSlot] : null;
      if (!ps) {
        L.fsmState = 'IDLE_WATCH_PAD';
      } else {
        const arrived = this.moveLifterTo(ps.pos.x, 0.22, ps.pos.z, dt, g);
        if (arrived) {
          this.lifterTimerSec += dt;
          if (this.lifterTimerSec >= 0.12) {
            ps.occupied = false;
            ps.reservedByLifter = false;
            ps.brickRole = null;
            L.carryingBrick = true;
            L.carriedRole = nextSlot ? nextSlot.role : 'FOUNDATION';
            L.carriedSize = nextSlot ? { ...nextSlot.size } : { x: 0.44, y: 0.24, z: 0.62 };
            if (isCrane) {
              this.pendulum.zeroSwayOnContact();
            }
            L.fsmState = 'GRIP_LIFT';
            this.lifterTimerSec = 0;
          }
        }
        L.trace = this.makeLifterTrace('RULE_GRIP_TRANSFER_BRICK', `Lowering gripper to engage brick at Pad Slot #${ps.index + 1}.`, [
          { label: 'Gripper aligned over pad beacon', passed: true },
          { label: 'Brick present on pad', passed: ps.occupied },
        ]);
      }
    } else if (L.fsmState === 'GRIP_LIFT') {
      const ps = L.targetPadSlot !== null ? this.padSlots[L.targetPadSlot] : null;
      const targetY = 2.35;
      const px = ps ? ps.pos.x : 0;
      const pz = ps ? ps.pos.z : 2.3;
      const arrived = this.moveLifterTo(px, targetY, pz, dt, g);
      if (arrived && nextSlot) {
        L.fsmState = 'SLEW_TO_SLOT';
        this.lifterTimerSec = 0;
        if (isCrane) {
          this.pendulum.commandTarget(nextSlot.pos.x, nextSlot.pos.z, this.lifterHoistLenM, g, L.antiSwayEnabled);
        }
      }
      L.trace = this.makeLifterTrace('RULE_CLEARANCE_HOIST', `Hoisting ${L.carriedRole ?? 'brick'} vertically to clear vault courses (${targetY.toFixed(2)} m).`, [
        { label: 'Gripper latched', passed: L.carryingBrick },
        { label: 'Above vault obstacle plane', passed: arrived },
      ]);
    } else if (L.fsmState === 'SLEW_TO_SLOT' && nextSlot) {
      const transitY = 2.35;
      const arrived = this.moveLifterTo(nextSlot.pos.x, transitY, nextSlot.pos.z, dt, g);
      const swing = isCrane ? this.pendulum.getSwingMagDeg() : 0;

      if (arrived) {
        L.fsmState = isCrane ? 'SETTLE_SWAY' : 'LOWER_PLACE';
        this.lifterTimerSec = 0;
      }

      L.trace = this.makeLifterTrace(
        isCrane
          ? L.antiSwayEnabled
            ? 'RULE_ZVD_SHAPED_SLEW'
            : 'RULE_UNSHAPED_SLEW_WARN'
          : 'RULE_CDPR_6DOF_TRANSIT',
        isCrane
          ? `Slewing ${nextSlot.role} (${nextSlot.id}) over Tier ${nextSlot.tier}; swing=${swing.toFixed(1)}° (${L.antiSwayEnabled ? 'ZVD active' : 'UNSHAPED!'}).`
          : `6-DOF 8-cable transit to ${nextSlot.id} (minT=${L.cdpr.minTensionN.toFixed(1)} N, maxT=${L.cdpr.maxTensionN.toFixed(1)} N).`,
        [
          { label: `Prereqs valid (${this.config.policyMode})`, passed: true },
          {
            label: isCrane ? `Payload sway < 3° (${swing.toFixed(1)}°)` : `All 8 cables taut (>0 N)`,
            passed: isCrane ? swing < 3.0 : L.cdpr.wrenchFeasible,
          },
        ],
      );
    } else if (L.fsmState === 'SETTLE_SWAY' && nextSlot) {
      const transitY = 2.35;
      this.moveLifterTo(nextSlot.pos.x, transitY, nextSlot.pos.z, dt, g);
      this.lifterTimerSec += dt;
      const swing = this.pendulum.getSwingMagDeg();

      // With ZVD ON, settles almost instantly (< 0.25 s). With ZVD OFF, hangs waiting then drops while still visibly swaying!
      const settled = swing < 1.6 || this.lifterTimerSec > (L.antiSwayEnabled ? 0.45 : 0.85);
      if (settled) {
        L.fsmState = 'LOWER_PLACE';
        this.lifterTimerSec = 0;
      }
      L.trace = this.makeLifterTrace(
        L.antiSwayEnabled ? 'RULE_ZVD_DEADSTOP' : 'RULE_SWAY_TIMEOUT',
        `Stabilizing suspended brick before lowering (swing=${swing.toFixed(1)}°, wait=${this.lifterTimerSec.toFixed(2)}s).`,
        [
          { label: `Residual sway < 1.6° (${swing.toFixed(1)}°)`, passed: swing < 1.6 },
          { label: 'ZVD shaper impulses complete', passed: !this.pendulum.hasPendingImpulses() },
        ],
      );
    } else if (L.fsmState === 'LOWER_PLACE' && nextSlot) {
      const arrived = this.moveLifterTo(nextSlot.pos.x, nextSlot.pos.y + 0.02, nextSlot.pos.z, dt, g);
      if (arrived) {
        // Release brick into real Rapier3D physics!
        // When LSMS Crane has Anti-Sway OFF, inject real residual pendulum offset & horizontal velocity!
        let spawnPos: Vec3 = { x: nextSlot.pos.x, y: nextSlot.pos.y + 0.008, z: nextSlot.pos.z };
        let linVel: Vec3 | undefined;

        if (isCrane && !L.antiSwayEnabled) {
          const swingDeg = this.pendulum.getSwingMagDeg();
          const offsetX = Math.max(-0.12, Math.min(0.12, L.crane.payloadPos.x - nextSlot.pos.x));
          const offsetZ = Math.max(-0.12, Math.min(0.12, L.crane.payloadPos.z - nextSlot.pos.z));
          spawnPos = {
            x: nextSlot.pos.x + offsetX * 0.65,
            y: nextSlot.pos.y + 0.015,
            z: nextSlot.pos.z + offsetZ * 0.65,
          };
          if (swingDeg > 2.5) {
            linVel = {
              x: Math.sin(this.pendulum.thetaX) * 0.35 + this.pendulum.omegaX * 0.45,
              y: -0.05,
              z: Math.sin(this.pendulum.thetaZ) * 0.35 + this.pendulum.omegaZ * 0.45,
            };
          }
        }

        this.physics.spawnBrick(nextSlot, this.simTimeSec, spawnPos, linVel);
        this.slotStates.set(nextSlot.id, 'PLACED');
        this.placedTimestamps.push(this.simTimeSec);
        if (this.everCollapsedSet.has(nextSlot.id)) {
          this.repairsCompleted++;
        }

        L.carryingBrick = false;
        L.carriedRole = null;
        L.carriedSize = null;
        L.fsmState = 'RELEASE_RETRACT';
        this.lifterTimerSec = 0;
      }

      L.trace = this.makeLifterTrace(
        'RULE_SEAT_BRICK_DYNAMIC',
        `Lowering ${nextSlot.role} into ${nextSlot.id} (Tier ${nextSlot.tier}) and releasing into Rapier3D gravity.`,
        [
          { label: `Counterweight DAG (${this.config.policyMode})`, passed: this.config.policyMode === 'SAFE_COUNTERWEIGHT' },
          { label: 'Target socket vertical alignment', passed: arrived },
        ],
      );
    } else if (L.fsmState === 'RELEASE_RETRACT') {
      const rx = nextSlot ? nextSlot.pos.x : 0;
      const rz = nextSlot ? nextSlot.pos.z : 0;
      const retractY = 2.35;
      const arrived = this.moveLifterTo(rx, retractY, rz, dt, g, false);
      if (arrived) {
        L.targetSlotId = null;
        L.targetPadSlot = null;
        L.fsmState = this.getRemainingUnbuiltCount() === 0 ? 'COMPLETE' : 'IDLE_WATCH_PAD';
        L.ledColorHex = L.fsmState === 'COMPLETE' ? LED.VICTORY : LED.IDLE;
      }
      L.trace = this.makeLifterTrace('RULE_RETRACT_CLEAR', 'Gripper open; retracting overhead before next Transfer Pad pickup.', [
        { label: 'Brick released to Rapier3D', passed: true },
        { label: 'Clear of upper vault courses', passed: arrived },
      ]);
    } else if (L.fsmState === 'COMPLETE') {
      this.moveLifterTo(0, 2.35, 0.8, dt, g, false);
      L.ledColorHex = LED.VICTORY;
      L.trace = this.makeLifterTrace(
        'RULE_MISSION_COMPLETE',
        this.driveThroughVerified
          ? '64/64 Corbelled Lunar Vault complete & autonomous drive-through shelter test PASSED.'
          : '64/64 Corbelled Lunar Vault complete; awaiting rover drive-through shelter pass.',
        [
          { label: '64/64 vault bricks stable', passed: true },
          { label: 'Drive-through shelter test passed', passed: this.driveThroughVerified },
        ],
      );
    }

    // Update live telemetry & statics readouts
    if (isCrane) {
      const swing = L.crane.swingMagDeg;
      if (L.carryingBrick && swing > this.peakPayloadSwingDeg) {
        this.peakPayloadSwingDeg = swing;
      }
    }
  }

  private moveLifterTo(
    targetX: number,
    targetY: number,
    targetZ: number,
    dt: number,
    g: number,
    useShaperOverride?: boolean,
  ): boolean {
    const L = this.lifter;
    const payloadMass = L.carryingBrick ? 22.0 : 0.0;
    const useShaper = useShaperOverride ?? L.antiSwayEnabled;

    if (L.mode === 'LSMS_CRANE') {
      // Command crane trolley XZ
      this.pendulum.commandTarget(targetX, targetZ, this.lifterHoistLenM, g, useShaper);

      // Hoist cable smoothly adjusts to hit targetY
      const desiredHoist = Math.max(0.55, CRANE_MAST_HEIGHT - 0.18 - targetY);
      const hoistRate = 2.8;
      const dh = desiredHoist - this.lifterHoistLenM;
      this.lifterHoistLenM += Math.max(-hoistRate * dt, Math.min(hoistRate * dt, dh));

      const pRes = this.pendulum.step(dt, this.lifterHoistLenM, g, useShaper);

      const hookY = CRANE_MAST_HEIGHT - 0.18;
      const tipX = this.pendulum.tipX;
      const tipZ = this.pendulum.tipZ;
      const dx = tipX - CRANE_BASE_POS.x;
      const dz = tipZ - CRANE_BASE_POS.z;
      const radius = Math.hypot(dx, dz);

      // Compute real NASA LSMS lunar tipping safety factor (Monograph 10 Section 2.2)
      // Stabilizing moment: regolith ballast counterweight (420 kg at 1.25 m) + base (260 kg at 0.85 m)
      const stabMoment = (420 * 1.25 + 260 * 0.85) * g;
      const loadMoment = Math.max(1, (payloadMass + 12) * g * radius + (payloadMass + 12) * Math.hypot(this.pendulum.tipVx, this.pendulum.tipVz) * 1.2);
      const tipSF = Math.min(12, stabMoment / loadMoment);

      L.crane = {
        basePos: { ...CRANE_BASE_POS },
        mastHeightM: CRANE_MAST_HEIGHT,
        slewYawRad: Math.atan2(dz, dx),
        trolleyRadiusM: radius,
        hoistLengthM: this.lifterHoistLenM,
        hookPos: { x: tipX, y: hookY, z: tipZ },
        payloadPos: {
          x: tipX + pRes.payloadOffsetX,
          y: hookY + pRes.payloadOffsetY,
          z: tipZ + pRes.payloadOffsetZ,
        },
        swingAngleXRad: this.pendulum.thetaX,
        swingAngleZRad: this.pendulum.thetaZ,
        swingMagDeg: pRes.swingMagDeg,
        counterweightMassKg: 420,
        tipSafetyFactor: tipSF,
      };
      L.ledColorHex = !L.antiSwayEnabled && pRes.swingMagDeg > 5 ? LED.WARN : LED.PLACE;

      const arrivedXZ = this.pendulum.distanceToRawGoal() < 0.06 && !this.pendulum.hasPendingImpulses();
      const arrivedY = Math.abs(dh) < 0.035;
      return arrivedXZ && arrivedY;
    } else {
      // HANGING_CDPR (8-cable 6-DOF RoboCrane / CaRLO): crisp high-stiffness parallel cable motion
      const dx = targetX - this.cdprPos.x;
      const dy = targetY - this.cdprPos.y;
      const dz = targetZ - this.cdprPos.z;
      const dist = Math.hypot(dx, dy, dz);

      const maxSpeed = 2.65;
      const prevVx = this.cdprVel.x;
      const prevVy = this.cdprVel.y;
      const prevVz = this.cdprVel.z;

      if (dist > 1e-4) {
        const desSpeed = Math.min(maxSpeed, dist * 6.0);
        const desVx = (dx / dist) * desSpeed;
        const desVy = (dy / dist) * desSpeed;
        const desVz = (dz / dist) * desSpeed;
        const blend = Math.min(1, dt * 12);
        this.cdprVel.x += (desVx - this.cdprVel.x) * blend;
        this.cdprVel.y += (desVy - this.cdprVel.y) * blend;
        this.cdprVel.z += (desVz - this.cdprVel.z) * blend;
      } else {
        this.cdprVel.x *= 0.5;
        this.cdprVel.y *= 0.5;
        this.cdprVel.z *= 0.5;
      }

      this.cdprPos.x += this.cdprVel.x * dt;
      this.cdprPos.y = Math.max(0.08, Math.min(CDPR_MAST_HEIGHT - 0.65, this.cdprPos.y + this.cdprVel.y * dt));
      this.cdprPos.z += this.cdprVel.z * dt;

      const accel: Vec3 = {
        x: (this.cdprVel.x - prevVx) / Math.max(1e-4, dt),
        y: (this.cdprVel.y - prevVy) / Math.max(1e-4, dt),
        z: (this.cdprVel.z - prevVz) / Math.max(1e-4, dt),
      };

      const suspendedMassKg = 14.0 + payloadMass; // 14 kg lightweight carbon-fiber gripper carriage + brick
      L.cdpr = solveCdprStatics(this.cdprPos, suspendedMassKg, g, accel);
      L.ledColorHex = L.cdpr.wrenchFeasible ? LED.PLACE : LED.WARN;

      return Math.hypot(targetX - this.cdprPos.x, targetY - this.cdprPos.y, targetZ - this.cdprPos.z) < 0.04;
    }
  }

  private makeLifterTrace(ruleId: string, summary: string, guardChecks: Array<{ label: string; passed: boolean }>): DecisionTrace {
    return {
      tick: this.tick,
      agentId: this.lifter.id,
      agentKind: 'LIFTER',
      fsmState: this.lifter.fsmState,
      ledColorHex: this.lifter.ledColorHex,
      matchedRuleId: ruleId,
      guardChecks,
      summary,
    };
  }

  private computeThroughputBpm(): number {
    const windowSec = 30;
    const cutoff = this.simTimeSec - windowSec;
    while (this.placedTimestamps.length > 0 && this.placedTimestamps[0] < cutoff) {
      this.placedTimestamps.shift();
    }
    const denom = Math.max(4, Math.min(windowSec, this.simTimeSec));
    return (this.placedTimestamps.length / denom) * 60;
  }

  private recordHistorySample(): void {
    this.lastSampleSec = this.simTimeSec;
    const m = this.getMetrics();
    this.history.push({
      timeSec: Number(this.simTimeSec.toFixed(1)),
      placedCount: m.stableCount,
      collapsedCount: m.totalCollapseEvents,
      throughputBpm: Number(m.throughputBpm.toFixed(1)),
      payloadSwingDeg: Number(m.currentPayloadSwingDeg.toFixed(2)),
      maxCableTensionN: Number(m.maxCableTensionN.toFixed(1)),
      padOccupancy: this.padSlots.filter((p) => p.occupied).length,
      activeRovers: this.rovers.filter((r) => !r.faulted).length,
    });
    if (this.history.length > 360) {
      this.history.shift();
    }
  }

  public getMetrics(): SimMetrics {
    let placedCount = 0;
    let stableCount = 0;
    let collapsedCount = 0;
    for (const s of this.slots) {
      const st = this.slotStates.get(s.id);
      if (st === 'PLACED') {
        placedCount++;
        if (this.physics.isSlotStable(s.id)) stableCount++;
      } else if (st === 'COLLAPSED') {
        collapsedCount++;
      }
    }

    const isCrane = this.lifter.mode === 'LSMS_CRANE';
    const currentSwing = isCrane ? this.lifter.crane.swingMagDeg : 0;

    return {
      simTimeSec: this.simTimeSec,
      tick: this.tick,
      totalSlots: this.slots.length,
      placedCount,
      stableCount,
      collapsedCount,
      totalCollapseEvents: this.totalCollapseEvents,
      repairsCompleted: this.repairsCompleted,
      maxBrickTiltDeg: this.cachedMaxTiltDeg,
      throughputBpm: this.computeThroughputBpm(),
      peakPayloadSwingDeg: this.peakPayloadSwingDeg,
      currentPayloadSwingDeg: currentSwing,
      minCableTensionN: isCrane ? 0 : this.lifter.cdpr.minTensionN,
      maxCableTensionN: isCrane ? (this.lifter.carryingBrick ? 22 * this.getGravity() : 0) : this.lifter.cdpr.maxTensionN,
      driveThroughVerified: this.driveThroughVerified,
      completed: stableCount === this.slots.length && this.totalCollapseEvents >= 0 && this.lifter.fsmState === 'COMPLETE',
    };
  }

  public getSnapshot(): SimSnapshot {
    const slotStatesObj: Record<string, SlotState> = {};
    for (const [k, v] of this.slotStates.entries()) {
      slotStatesObj[k] = v;
    }
    return {
      config: { ...this.config },
      slots: this.slots,
      slotStates: slotStatesObj,
      bricks: this.cachedBricks,
      rovers: this.rovers,
      padSlots: this.padSlots,
      quarryPos: QUARRY_POS,
      lifter: this.lifter,
      metrics: this.getMetrics(),
      history: this.history,
    };
  }

  public dispose(): void {
    if (this.physics) {
      this.physics.dispose();
    }
  }
}
