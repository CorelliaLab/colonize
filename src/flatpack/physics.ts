import RAPIER from '@dimforge/rapier3d-compat';
import {
  BENCH_CENTER,
  BENCH_DEPTH,
  BENCH_THICKNESS,
  BENCH_WIDTH,
  CABINET_PANELS,
  PANEL_MAP,
  PLATEN_CENTER,
  PLATEN_DEPTH,
  PLATEN_HEIGHT,
  PLATEN_WIDTH,
  poseLocalToWorld,
  Q_IDENTITY,
  quatConj,
  quatMul,
  quatRotateVec,
  SCREW_MAP,
} from './cabinetSpec.ts';
import type { DroppedScrewSnapshot, Obb3D, PanelId, Pose3D, Quat, ScrewId, Vec3 } from './types.ts';

let rapierReadyPromise: Promise<void> | null = null;

export async function ensureFlatpackRapierReady(): Promise<void> {
  if (!rapierReadyPromise) {
    rapierReadyPromise = RAPIER.init();
  }
  await rapierReadyPromise;
}

interface RigidPanelBody {
  id: PanelId;
  body: RAPIER.RigidBody;
  collider: RAPIER.Collider;
  size: Vec3;
  isHeld: boolean;
}

interface RigidScrewJoint {
  screwId: ScrewId;
  panelA: PanelId;
  panelB: PanelId;
  joint: RAPIER.ImpulseJoint;
}

interface DynamicDroppedScrew {
  id: string;
  sourceScrewId: ScrewId;
  body: RAPIER.RigidBody;
  lengthM: number;
  radiusM: number;
}

/**
 * Real Rapier3D WASM Rigid-Body Physics World for the Flat-Pack Cabinet Cell.
 * - Real -9.81 m/s^2 gravity, wood-on-steel & wood-on-wood friction, and contact resolution.
 * - Fastened screws create real Rapier Fixed ImpulseJoints binding panels into rigid subassemblies.
 * - Unfastened vertical panels released without active workholding genuinely topple under gravity!
 * - Popped-out screws spawn as real Dynamic rigid bodies that bounce & roll across the workbench!
 */
export class FlatpackPhysicsWorld {
  private world: RAPIER.World;
  private platenBody: RAPIER.RigidBody;
  private platenClampJoint: RAPIER.ImpulseJoint | null = null;
  private platenClampedPanel: PanelId | null = null;
  private panels = new Map<PanelId, RigidPanelBody>();
  private joints: RigidScrewJoint[] = [];
  private droppedScrews: DynamicDroppedScrew[] = [];
  private adjacency = new Map<PanelId, Set<PanelId>>();
  private dropSeq = 0;

  constructor() {
    this.world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    this.world.integrationParameters.dt = 1 / 60;
    this.world.integrationParameters.numSolverIterations = 14;
    this.world.integrationParameters.numInternalPgsIterations = 2;

    // Static workbench tabletop collider (top face strictly at BENCH_Y = 0.850)
    const benchBody = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(BENCH_CENTER.x, BENCH_CENTER.y, BENCH_CENTER.z),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(BENCH_WIDTH / 2, BENCH_THICKNESS / 2, BENCH_DEPTH / 2)
        .setFriction(0.72)
        .setRestitution(0.05),
      benchBody,
    );

    // Raised 40mm center datum platen collider (top face strictly at ASSEMBLY_Y = 0.890)
    this.platenBody = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(PLATEN_CENTER.x, PLATEN_CENTER.y, PLATEN_CENTER.z),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(PLATEN_WIDTH / 2, PLATEN_HEIGHT / 2, PLATEN_DEPTH / 2)
        .setFriction(0.78)
        .setRestitution(0.03),
      this.platenBody,
    );

    // Floor safety plane at y = 0 so anything falling off the bench lands on the workshop floor
    const floorBody = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.2, 0));
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(6, 0.2, 6).setFriction(0.7).setRestitution(0.08),
      floorBody,
    );

    for (const spec of CABINET_PANELS) {
      this.adjacency.set(spec.id, new Set());
      const bodyDesc = RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(spec.stagingPose.pos.x, spec.stagingPose.pos.y, spec.stagingPose.pos.z)
        .setRotation(spec.stagingPose.quat)
        .setLinearDamping(0.35)
        .setAngularDamping(0.45)
        .setCanSleep(false);
      const body = this.world.createRigidBody(bodyDesc);

      // Tiny 0.4 mm chamfer margin prevents artificial edge snagging between flush panels
      const hx = Math.max(0.004, spec.size.x * 0.5 - 0.0004);
      const hy = Math.max(0.004, spec.size.y * 0.5 - 0.0004);
      const hz = Math.max(0.004, spec.size.z * 0.5 - 0.0004);
      const volume = Math.max(1e-5, spec.size.x * spec.size.y * spec.size.z);
      const density = spec.massKg / volume;

      const collider = this.world.createCollider(
        RAPIER.ColliderDesc.cuboid(hx, hy, hz)
          .setDensity(density)
          .setFriction(0.65)
          .setRestitution(0.04),
        body,
      );

      this.panels.set(spec.id, {
        id: spec.id,
        body,
        collider,
        size: { ...spec.size },
        isHeld: false,
      });
    }
  }

  public step(dt: number): void {
    this.world.integrationParameters.dt = Math.max(1 / 240, Math.min(1 / 30, dt));
    this.world.step();
  }

  /** Return all panel IDs currently structurally bonded via Rapier Fixed screw joints to `rootId` */
  public getConnectedComponent(rootId: PanelId): PanelId[] {
    const visited = new Set<PanelId>();
    const queue: PanelId[] = [rootId];
    visited.add(rootId);
    while (queue.length > 0) {
      const curr = queue.shift()!;
      const nbrs = this.adjacency.get(curr);
      if (!nbrs) continue;
      for (const n of nbrs) {
        if (!visited.has(n)) {
          visited.add(n);
          queue.push(n);
        }
      }
    }
    return [...visited];
  }

  public getPanelPose(id: PanelId): Pose3D {
    const p = this.panels.get(id)!;
    const t = p.body.translation();
    const r = p.body.rotation();
    return {
      pos: { x: t.x, y: t.y, z: t.z },
      quat: { x: r.x, y: r.y, z: r.z, w: r.w },
    };
  }

  /** Capture current rigid offsets of all connected panels relative to a master panel before kinematic carry */
  public captureRelativeOffsets(masterId: PanelId): Map<PanelId, Pose3D> {
    const masterPose = this.getPanelPose(masterId);
    const invMasterQ = quatConj(masterPose.quat);
    const offsets = new Map<PanelId, Pose3D>();
    for (const pid of this.getConnectedComponent(masterId)) {
      const cp = this.getPanelPose(pid);
      const relPos = quatRotateVec(invMasterQ, {
        x: cp.pos.x - masterPose.pos.x,
        y: cp.pos.y - masterPose.pos.y,
        z: cp.pos.z - masterPose.pos.z,
      });
      const relQuat = quatMul(invMasterQ, cp.quat);
      offsets.set(pid, { pos: relPos, quat: relQuat });
    }
    return offsets;
  }

  /** Switch a panel (and its fastened subassembly partners) to kinematic robot-grasped control */
  public setSubassemblyKinematic(panelIds: PanelId[], kinematic: boolean): void {
    if (kinematic && this.platenClampedPanel && panelIds.includes(this.platenClampedPanel)) {
      this.releasePlatenClamp();
    }
    for (const pid of panelIds) {
      const p = this.panels.get(pid);
      if (!p) continue;
      p.isHeld = kinematic;
      if (kinematic) {
        p.body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
        p.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
        p.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
      } else {
        p.body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
        p.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
        p.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
        p.body.wakeUp();
      }
    }
  }

  /**
   * Engage retractable pneumatic datum clamps on the center assembly platen to prevent
   * workpiece slip during horizontal subassembly mating & rear panel seating.
   * Creates a real Rapier Fixed ImpulseJoint between `platenBody` and `panelId`.
   */
  public engagePlatenClamp(panelId: PanelId): void {
    this.releasePlatenClamp();
    const p = this.panels.get(panelId);
    if (!p) return;
    p.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
    p.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    const pose = this.getPanelPose(panelId);
    const anchorOnPlaten: Vec3 = {
      x: pose.pos.x - PLATEN_CENTER.x,
      y: pose.pos.y - PLATEN_CENTER.y,
      z: pose.pos.z - PLATEN_CENTER.z,
    };
    const jointData = RAPIER.JointData.fixed(
      anchorOnPlaten,
      Q_IDENTITY,
      { x: 0, y: 0, z: 0 },
      quatConj(pose.quat),
    );
    this.platenClampJoint = this.world.createImpulseJoint(jointData, this.platenBody, p.body, true);
    this.platenClampedPanel = panelId;
  }

  /** Retract pneumatic datum clamps so the subassembly or finished cabinet is 100% free-standing */
  public releasePlatenClamp(): void {
    if (this.platenClampJoint) {
      this.world.removeImpulseJoint(this.platenClampJoint, true);
      this.platenClampJoint = null;
    }
    this.platenClampedPanel = null;
  }

  public isPlatenClampEngaged(): boolean {
    return this.platenClampJoint !== null;
  }

  /**
   * Measure the live 3D physical seam gap (in millimeters) between `entryPanel` and `targetPanel`
   * right along a screw's real drive axis, using live Rapier3D panel poses!
   * Returns 0.0 when touching/slightly compressed, > 0.0 for daylight gap (e.g., 8.3 mm proud back panel).
   */
  public measureScrewSeamGapMm(screwId: ScrewId): number {
    const spec = SCREW_MAP[screwId];
    const entryBody = this.panels.get(spec.entryPanelId);
    const targetBody = this.panels.get(spec.targetPanelId);
    if (!entryBody || !targetBody) return 999;

    const entryPose = this.getPanelPose(spec.entryPanelId);
    const targetPose = this.getPanelPose(spec.targetPanelId);

    const entryWorld = poseLocalToWorld(entryPose, spec.entryLocalPos);
    const rawAxis = quatRotateVec(entryPose.quat, spec.entryLocalAxis);
    const axLen = Math.hypot(rawAxis.x, rawAxis.y, rawAxis.z) || 1;
    const axisWorld = { x: rawAxis.x / axLen, y: rawAxis.y / axLen, z: rawAxis.z / axLen };

    // For interior L-bracket screws (S11/S12), screw exits a 4mm steel flange; for wood panels, exits full panel thickness!
    const entryThickM =
      spec.requiredTool === 'RIGHT_ANGLE_DRIVER'
        ? 0.004
        : Math.abs(spec.entryLocalAxis.x) * entryBody.size.x +
          Math.abs(spec.entryLocalAxis.y) * entryBody.size.y +
          Math.abs(spec.entryLocalAxis.z) * entryBody.size.z;

    const exitWorld: Vec3 = {
      x: entryWorld.x + axisWorld.x * entryThickM,
      y: entryWorld.y + axisWorld.y * entryThickM,
      z: entryWorld.z + axisWorld.z * entryThickM,
    };

    // Transform exit point into targetPanel local frame & compute unsigned distance to target OBB surface
    const localExit = quatRotateVec(quatConj(targetPose.quat), {
      x: exitWorld.x - targetPose.pos.x,
      y: exitWorld.y - targetPose.pos.y,
      z: exitWorld.z - targetPose.pos.z,
    });
    const hx = targetBody.size.x * 0.5;
    const hy = targetBody.size.y * 0.5;
    const hz = targetBody.size.z * 0.5;
    const dx = Math.max(0, Math.abs(localExit.x) - hx);
    const dy = Math.max(0, Math.abs(localExit.y) - hy);
    const dz = Math.max(0, Math.abs(localExit.z) - hz);
    const distMm = Math.hypot(dx, dy, dz) * 1000;
    return Number(distMm.toFixed(2));
  }

  /** Move a grasped panel (or rigid multi-panel subassembly) cleanly to target pose */
  public moveKinematicSubassembly(
    masterPose: Pose3D,
    relativeOffsets: Map<PanelId, Pose3D>,
  ): void {
    for (const [pid, rel] of relativeOffsets.entries()) {
      const p = this.panels.get(pid);
      if (!p) continue;
      const worldOff = quatRotateVec(masterPose.quat, rel.pos);
      const worldPos = {
        x: masterPose.pos.x + worldOff.x,
        y: masterPose.pos.y + worldOff.y,
        z: masterPose.pos.z + worldOff.z,
      };
      const worldQuat = quatMul(masterPose.quat, rel.quat);
      p.body.setNextKinematicTranslation(worldPos);
      p.body.setNextKinematicRotation(worldQuat);
      // Sync immediate translation/rotation too so collision queries in the same tick see exact pose
      p.body.setTranslation(worldPos, true);
      p.body.setRotation(worldQuat, true);
    }
  }

  /** Apply a subtle realistic angular disturbance when releasing an unfastened vertical panel (Naive ablation!) */
  public applySmallReleasePerturbation(panelId: PanelId, angVelX: number, angVelZ: number): void {
    const p = this.panels.get(panelId);
    if (!p) return;
    p.body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
    p.body.setAngvel({ x: angVelX, y: 0, z: angVelZ }, true);
    p.body.wakeUp();
  }

  /**
   * Structurally bind two panels with a REAL Rapier Fixed ImpulseJoint when a screw seats to target torque!
   */
  public createScrewJoint(screwId: ScrewId, panelA: PanelId, panelB: PanelId): void {
    const a = this.panels.get(panelA);
    const b = this.panels.get(panelB);
    if (!a || !b) return;

    const poseA = this.getPanelPose(panelA);
    const poseB = this.getPanelPose(panelB);
    const invA = quatConj(poseA.quat);
    const invB = quatConj(poseB.quat);

    // Midpoint anchor in world space transformed into each body's local frame
    const midWorld: Vec3 = {
      x: (poseA.pos.x + poseB.pos.x) * 0.5,
      y: (poseA.pos.y + poseB.pos.y) * 0.5,
      z: (poseA.pos.z + poseB.pos.z) * 0.5,
    };
    const anchor1 = quatRotateVec(invA, {
      x: midWorld.x - poseA.pos.x,
      y: midWorld.y - poseA.pos.y,
      z: midWorld.z - poseA.pos.z,
    });
    const anchor2 = quatRotateVec(invB, {
      x: midWorld.x - poseB.pos.x,
      y: midWorld.y - poseB.pos.y,
      z: midWorld.z - poseB.pos.z,
    });

    const frame1 = invA;
    const frame2 = invB;

    const jointData = RAPIER.JointData.fixed(anchor1, frame1, anchor2, frame2);
    const joint = this.world.createImpulseJoint(jointData, a.body, b.body, true);

    this.joints.push({ screwId, panelA, panelB, joint });
    this.adjacency.get(panelA)!.add(panelB);
    this.adjacency.get(panelB)!.add(panelA);
  }

  /**
   * Spawn a REAL Dynamic screw rigid body when a Screw Pop-Out fault occurs —
   * it physically pops off the driver bit, hits the workbench, and bounces/rolls to rest!
   */
  public spawnPoppedScrew(
    sourceScrewId: ScrewId,
    pos: Vec3,
    quat: Quat,
    ejectVel: Vec3,
    lengthM: number,
    radiusM: number,
  ): string {
    const id = `dropped_${sourceScrewId}_${++this.dropSeq}`;
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(pos.x, pos.y, pos.z)
        .setRotation(quat)
        .setLinvel(ejectVel.x, ejectVel.y, ejectVel.z)
        .setAngvel({ x: 9.5, y: -14.0, z: 11.0 })
        .setLinearDamping(0.16)
        .setAngularDamping(0.22),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.capsule(lengthM * 0.45, Math.max(0.0045, radiusM))
        .setDensity(7850) // steel!
        .setFriction(0.42)
        .setRestitution(0.36),
      body,
    );
    this.droppedScrews.push({ id, sourceScrewId, body, lengthM, radiusM });
    return id;
  }

  public getDroppedScrews(): DroppedScrewSnapshot[] {
    return this.droppedScrews.map((ds) => {
      const t = ds.body.translation();
      const r = ds.body.rotation();
      return {
        id: ds.id,
        sourceScrewId: ds.sourceScrewId,
        pos: { x: t.x, y: t.y, z: t.z },
        quat: { x: r.x, y: r.y, z: r.z, w: r.w },
        lengthM: ds.lengthM,
        radiusM: ds.radiusM,
      };
    });
  }

  public getPanelObbs(): Obb3D[] {
    const out: Obb3D[] = [];
    for (const [id, p] of this.panels.entries()) {
      const pose = this.getPanelPose(id);
      out.push({
        id,
        owner: 'PANEL',
        center: pose.pos,
        halfExtents: {
          x: p.size.x * 0.5,
          y: p.size.y * 0.5,
          z: p.size.z * 0.5,
        },
        quat: pose.quat,
      });
    }
    return out;
  }

  /** Compute gravitational tip-over tilt (degrees) of a panel relative to its expected upright orientation (invariant to flat horizontal yaw spin!) */
  public getPanelTiltDeg(id: PanelId, refQuat: Quat): number {
    const q = this.getPanelPose(id).quat;
    const expectedLocalUp = quatRotateVec(quatConj(refQuat), { x: 0, y: 1, z: 0 });
    const liveUp = quatRotateVec(q, expectedLocalUp);
    const cosAngle = Math.min(1, Math.max(-1, liveUp.y));
    return (Math.acos(cosAngle) * 180) / Math.PI;
  }

  /** Extract horizontal world-Y yaw angle (radians) of a panel relative to `refQuat` */
  public getPanelYawRad(id: PanelId, refQuat: Quat): number {
    const q = this.getPanelPose(id).quat;
    const dQuat = quatMul(q, quatConj(refQuat));
    const fwd = quatRotateVec(dQuat, { x: 0, y: 0, z: 1 });
    return Math.atan2(fwd.x, fwd.z);
  }

  /** Dampen angular velocity of a connected component if its yaw exceeds `maxAbsYawRad` */
  public dampComponentYawIfExceeded(rootId: PanelId, refQuat: Quat, maxAbsYawRad: number): void {
    const yaw = this.getPanelYawRad(rootId, refQuat);
    if (Math.abs(yaw) < maxAbsYawRad) return;
    const comp = this.getConnectedComponent(rootId);
    for (const pid of comp) {
      const bp = this.panels.get(pid);
      if (!bp || bp.isHeld) continue;
      const av = bp.body.angvel();
      if ((yaw > 0 && av.y > 0) || (yaw < 0 && av.y < 0)) {
        bp.body.setAngvel({ x: av.x * 0.5, y: -av.y * 0.1, z: av.z * 0.5 }, true);
      }
    }
  }

  public getPlatenClampedPanel(): PanelId | null {
    return this.platenClampedPanel;
  }

  public getPanelVelocity(id: PanelId): { linSpeed: number; angSpeed: number } {
    const p = this.panels.get(id);
    if (!p) return { linSpeed: 0, angSpeed: 0 };
    const lv = p.body.linvel();
    const av = p.body.angvel();
    return {
      linSpeed: Math.hypot(lv.x, lv.y, lv.z),
      angSpeed: Math.hypot(av.x, av.y, av.z),
    };
  }

  /**
   * Apply a physically consistent rigid-body impulse to `panelId` and all panels structurally
   * bolted to it via Rapier Fixed joints so multi-panel assemblies slide & yaw as one solid unit!
   */
  public applyComponentImpulse(panelId: PanelId, velDelta: Vec3, angVelDelta: Vec3): void {
    const comp = this.getConnectedComponent(panelId);
    const bodies = comp
      .map((pid) => this.panels.get(pid))
      .filter((p): p is RigidPanelBody => Boolean(p && !p.isHeld));
    if (bodies.length === 0) return;

    // Compute rigid-body centroid so angular impulse rotates cleanly without straining Fixed joints!
    let cx = 0;
    let cy = 0;
    let cz = 0;
    for (const b of bodies) {
      const t = b.body.translation();
      cx += t.x;
      cy += t.y;
      cz += t.z;
    }
    cx /= bodies.length;
    cy /= bodies.length;
    cz /= bodies.length;

    for (const b of bodies) {
      b.body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
      const t = b.body.translation();
      const rx = t.x - cx;
      const ry = t.y - cy;
      const rz = t.z - cz;
      // v_i = velDelta + angVelDelta x r_i
      const lv = b.body.linvel();
      const av = b.body.angvel();
      const vx = lv.x + velDelta.x + (angVelDelta.y * rz - angVelDelta.z * ry);
      const vy = lv.y + velDelta.y + (angVelDelta.z * rx - angVelDelta.x * rz);
      const vz = lv.z + velDelta.z + (angVelDelta.x * ry - angVelDelta.y * rx);
      b.body.setLinvel({ x: vx, y: vy, z: vz }, true);
      b.body.setAngvel(
        {
          x: av.x + angVelDelta.x,
          y: av.y + angVelDelta.y,
          z: av.z + angVelDelta.z,
        },
        true,
      );
      b.body.wakeUp();
    }
  }

  /**
   * Soft virtual workbench curb for bumped dynamic panels so repeated user shoves slide & spin
   * realistically inside the robot's 1.18m kinematic reach envelope rather than falling off the table.
   */
  public clampComponentToBounds(
    rootId: PanelId,
    bounds: { minX: number; maxX: number; minZ: number; maxZ: number },
  ): void {
    const p = this.panels.get(rootId);
    if (!p || p.isHeld) return;
    const t = p.body.translation();
    const clampedX = Math.max(bounds.minX, Math.min(bounds.maxX, t.x));
    const clampedZ = Math.max(bounds.minZ, Math.min(bounds.maxZ, t.z));
    const dx = clampedX - t.x;
    const dz = clampedZ - t.z;
    if (Math.abs(dx) < 1e-5 && Math.abs(dz) < 1e-5) return;

    const comp = this.getConnectedComponent(rootId);
    for (const pid of comp) {
      const bp = this.panels.get(pid);
      if (!bp) continue;
      const bt = bp.body.translation();
      const lv = bp.body.linvel();
      bp.body.setTranslation({ x: bt.x + dx, y: bt.y, z: bt.z + dz }, true);
      bp.body.setLinvel(
        {
          x: dx !== 0 ? -lv.x * 0.15 : lv.x,
          y: lv.y,
          z: dz !== 0 ? -lv.z * 0.15 : lv.z,
        },
        true,
      );
    }
  }

  public getJointCount(): number {
    return this.joints.length;
  }

  public isConnected(a: PanelId, b: PanelId): boolean {
    return this.getConnectedComponent(a).includes(b);
  }

  public getPanelMass(id: PanelId): number {
    return PANEL_MAP[id].massKg;
  }

  public free(): void {
    this.world.free();
  }
}
