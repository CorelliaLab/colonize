import RAPIER from '@dimforge/rapier3d-compat';
import type { BrickSlot, DynamicBrickState, Quat, Vec3 } from './types.ts';

let rapierInitPromise: Promise<void> | null = null;

export async function ensureRapierReady(): Promise<void> {
  if (!rapierInitPromise) {
    rapierInitPromise = RAPIER.init();
  }
  await rapierInitPromise;
}

interface TrackedBody {
  slot: BrickSlot;
  body: RAPIER.RigidBody;
  collider: RAPIER.Collider;
  instanceId: number;
  placedAtSec: number;
  everCollapsed: boolean;
}

/**
 * Deterministic Rapier3D WASM physics wrapper for Colonize v2.1.
 * Every placed brick is a true Dynamic rigid body subject to lunar (1.62 m/s^2)
 * or Earth (9.81 m/s^2) gravity, dry masonry friction, and counterweight torque.
 */
export class RapierPhysicsWorld {
  private world: RAPIER.World;
  private tracked = new Map<string, TrackedBody>();
  private debris: Array<{ body: RAPIER.RigidBody; state: DynamicBrickState }> = [];
  private nextInstanceId = 1;
  private gravityY: number;

  constructor(gravityMps2: number) {
    this.gravityY = -Math.abs(gravityMps2);
    this.world = new RAPIER.World({ x: 0, y: this.gravityY, z: 0 });
    this.world.integrationParameters.dt = 1 / 60;
    this.world.integrationParameters.numSolverIterations = 8;

    // Flat leveled regolith pad collider (top surface at y = 0)
    const groundBody = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.5, 0));
    const groundCol = RAPIER.ColliderDesc.cuboid(25, 0.5, 25)
      .setFriction(0.85)
      .setRestitution(0.03);
    this.world.createCollider(groundCol, groundBody);
  }

  public setGravity(gravityMps2: number): void {
    this.gravityY = -Math.abs(gravityMps2);
    this.world.gravity = { x: 0, y: this.gravityY, z: 0 };
    // Wake bodies so gravity changes immediately propagate
    for (const item of this.tracked.values()) {
      item.body.wakeUp();
    }
  }

  public getGravityMag(): number {
    return Math.abs(this.gravityY);
  }

  /**
   * Releases a brick as a real Dynamic rigid body at its placed pose (optionally with
   * residual swing linear velocity when anti-sway is OFF!).
   */
  public spawnBrick(
    slot: BrickSlot,
    simTimeSec: number,
    spawnPos?: Vec3,
    linVel?: Vec3,
  ): number {
    // If an old body still occupies this slot ID, move it to debris first
    if (this.tracked.has(slot.id)) {
      this.detachToDebris(slot.id);
    }

    const p = spawnPos ?? { x: slot.pos.x, y: slot.pos.y + 0.004, z: slot.pos.z };
    const bodyDesc = RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(p.x, p.y, p.z)
      .setLinearDamping(0.28)
      .setAngularDamping(0.55)
      .setCanSleep(true);

    const body = this.world.createRigidBody(bodyDesc);
    if (linVel) {
      body.setLinvel({ x: linVel.x, y: linVel.y, z: linVel.z }, true);
    }

    // Small 1.5 mm chamfer tolerance avoids artificial lateral edge snagging on adjacent stacks
    const hx = Math.max(0.02, slot.size.x * 0.5 - 0.0015);
    const hy = Math.max(0.02, slot.size.y * 0.5 - 0.0005);
    const hz = Math.max(0.02, slot.size.z * 0.5 - 0.0015);

    const volume = slot.size.x * slot.size.y * slot.size.z;
    const density = slot.massKg / Math.max(0.001, volume);

    const colDesc = RAPIER.ColliderDesc.cuboid(hx, hy, hz)
      .setDensity(density)
      .setFriction(0.76)
      .setRestitution(0.02);

    const collider = this.world.createCollider(colDesc, body);
    const instanceId = this.nextInstanceId++;

    this.tracked.set(slot.id, {
      slot,
      body,
      collider,
      instanceId,
      placedAtSec: simTimeSec,
      everCollapsed: false,
    });

    // Wake nearby bricks so support & counterweight reactions recompute instantly
    for (const other of this.tracked.values()) {
      const op = other.body.translation();
      const dx = op.x - p.x;
      const dz = op.z - p.z;
      if (dx * dx + dz * dz < 1.6) {
        other.body.wakeUp();
      }
    }

    return instanceId;
  }

  /**
   * Interactive perturbation: knocks out a placed brick with a sharp horizontal impulse,
   * waking all neighbors so real Rapier3D gravity cascades naturally if load-bearing.
   */
  public knockOutBrick(slotId: string, dirX?: number): boolean {
    const item = this.tracked.get(slotId);
    if (!item) return false;

    const sign = dirX !== undefined && Math.abs(dirX) > 0.01
      ? Math.sign(dirX)
      : item.slot.side !== 0
        ? item.slot.side
        : 1;

    // Wake the whole vault so downstream corbels/keystones react genuinely to removed support
    for (const other of this.tracked.values()) {
      other.body.wakeUp();
    }

    // Apply decisive lateral ejection impulse (scaled with mass)
    const imp = item.slot.massKg * 4.8;
    item.body.applyImpulse({ x: sign * imp, y: item.slot.massKg * 1.4, z: 0 }, true);
    item.body.applyTorqueImpulse({ x: 0, y: 0, z: -sign * item.slot.massKg * 0.35 }, true);
    item.everCollapsed = true;
    return true;
  }

  /** Moves a fallen brick out of its slot registry so the swarm can deliver a replacement. */
  public detachToDebris(slotId: string): void {
    const item = this.tracked.get(slotId);
    if (!item) return;
    this.tracked.delete(slotId);
    // Keep up to 16 fallen debris bricks visibly lying on the lunar floor!
    const snap = this.readBodyState(item);
    this.debris.push({ body: item.body, state: { ...snap, collapsed: true } });
    if (this.debris.length > 16) {
      const oldest = this.debris.shift();
      if (oldest) {
        this.world.removeRigidBody(oldest.body);
      }
    }
  }

  public step(dt: number): void {
    this.world.integrationParameters.dt = dt;
    this.world.step();
  }

  public getBrickStates(): {
    slotBricks: DynamicBrickState[];
    debrisBricks: DynamicBrickState[];
    newlyCollapsedSlotIds: string[];
    maxTiltDeg: number;
  } {
    const slotBricks: DynamicBrickState[] = [];
    const newlyCollapsedSlotIds: string[] = [];
    let maxTiltDeg = 0;

    for (const item of this.tracked.values()) {
      const st = this.readBodyState(item);
      if (st.tiltDeg > maxTiltDeg) {
        maxTiltDeg = st.tiltDeg;
      }
      if (st.collapsed && !item.everCollapsed) {
        item.everCollapsed = true;
        newlyCollapsedSlotIds.push(item.slot.id);
      }
      slotBricks.push(st);
    }

    const debrisBricks: DynamicBrickState[] = [];
    for (const d of this.debris) {
      const t = d.body.translation();
      const r = d.body.rotation();
      d.state.pos = { x: t.x, y: t.y, z: t.z };
      d.state.quat = { x: r.x, y: r.y, z: r.z, w: r.w };
      d.state.sleeping = d.body.isSleeping();
      debrisBricks.push(d.state);
    }

    return { slotBricks, debrisBricks, newlyCollapsedSlotIds, maxTiltDeg };
  }

  public isSlotStable(slotId: string): boolean {
    const item = this.tracked.get(slotId);
    if (!item) return false;
    const st = this.readBodyState(item);
    return !st.collapsed && st.tiltDeg < 12 && st.displacementM < 0.14;
  }

  public hasSlotBody(slotId: string): boolean {
    return this.tracked.has(slotId);
  }

  public dispose(): void {
    this.world.free();
    this.tracked.clear();
    this.debris = [];
  }

  private readBodyState(item: TrackedBody): DynamicBrickState {
    const t = item.body.translation();
    const r = item.body.rotation();
    const q: Quat = { x: r.x, y: r.y, z: r.z, w: r.w };

    // Up-vector of rotated brick: local (0, 1, 0) rotated by quaternion q
    const upY = 1 - 2 * (q.x * q.x + q.z * q.z);
    const clampedUpY = Math.max(-1, Math.min(1, upY));
    const tiltDeg = (Math.acos(clampedUpY) * 180) / Math.PI;

    const dx = t.x - item.slot.pos.x;
    const dy = t.y - item.slot.pos.y;
    const dz = t.z - item.slot.pos.z;
    const displacementM = Math.hypot(dx, dy, dz);

    const collapsed = tiltDeg > 20 || displacementM > 0.18 || t.y < item.slot.pos.y - 0.14;

    return {
      slotId: item.slot.id,
      role: item.slot.role,
      size: item.slot.size,
      pos: { x: t.x, y: t.y, z: t.z },
      quat: q,
      tiltDeg,
      displacementM,
      collapsed,
      sleeping: item.body.isSleeping(),
      instanceId: item.instanceId,
    };
  }
}
