import RAPIER from '@dimforge/rapier3d-compat';
import {
  COMPONENT_MAP,
  KITTING_D,
  KITTING_DECK_Y,
  KITTING_SKID_CENTER,
  KITTING_W,
  PAD_D,
  PAD_FLOOR_Y,
  PAD_PEDESTAL_D,
  PAD_PEDESTAL_W,
  PAD_PEDESTAL_Y,
  PAD_W,
  PORCELAIN_MAX_TILT_DEG,
  SUBSTATION_COMPONENTS,
  YARD_D,
  YARD_W,
} from './substationSpec.ts';
import type { ComponentStatus, DroppedHardwareSnapshot, Obb3D, Pose3D, Vec3 } from './types.ts';

let subRapierPromise: Promise<void> | null = null;

export async function ensureSubstationRapierReady(): Promise<void> {
  if (!subRapierPromise) {
    subRapierPromise = RAPIER.init();
  }
  await subRapierPromise;
}

interface ComponentRuntime {
  id: string;
  status: ComponentStatus;
  pose: Pose3D;
  drawLeadProgress: number;
  faultHighlighted: boolean;
}

interface DroppedBody {
  id: string;
  body: RAPIER.RigidBody;
  lengthM: number;
  radiusM: number;
}

/**
 * 60 Hz Rapier3D Rigid-Body Physics World for Series IV Substation Construction.
 * - Real -9.81 m/s² gravity & contact physics for concrete containment pad, crushed stone yard,
 *   modular laydown deck, dropped M16/Belleville steel hardware, and brittle porcelain tilt monitoring.
 */
export class SubstationPhysicsWorld {
  private world: RAPIER.World;
  private components = new Map<string, ComponentRuntime>();
  private dropped: DroppedBody[] = [];
  private dropSeq = 0;
  public fracturedPorcelainId: string | null = null;

  constructor() {
    this.world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    this.world.integrationParameters.dt = 1 / 60;
    this.world.integrationParameters.numSolverIterations = 14;
    this.world.integrationParameters.numInternalPgsIterations = 2;

    // Crushed-granite yard plane at y = 0
    const yard = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.25, 0));
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(YARD_W / 2 + 4, 0.25, YARD_D / 2 + 4).setFriction(0.78).setRestitution(0.05),
      yard,
    );

    // Concrete oil-containment pad floor & central pedestal
    const pad = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, PAD_FLOOR_Y / 2, 0));
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(PAD_W / 2, PAD_FLOOR_Y / 2, PAD_D / 2).setFriction(0.65).setRestitution(0.05),
      pad,
    );
    const ped = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, PAD_PEDESTAL_Y / 2, 0));
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(PAD_PEDESTAL_W / 2, PAD_PEDESTAL_Y / 2, PAD_PEDESTAL_D / 2)
        .setFriction(0.65)
        .setRestitution(0.04),
      ped,
    );

    // North modular laydown & kitting deck
    const skid = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(KITTING_SKID_CENTER.x, KITTING_DECK_Y / 2, KITTING_SKID_CENTER.z),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(KITTING_W / 2, KITTING_DECK_Y / 2, KITTING_D / 2).setFriction(0.62),
      skid,
    );

    // Initialize all components neatly staged on the North laydown deck
    for (const c of SUBSTATION_COMPONENTS) {
      this.components.set(c.id, {
        id: c.id,
        status: 'STAGED',
        pose: { pos: { ...c.stagedPose.pos }, quat: { ...c.stagedPose.quat } },
        drawLeadProgress: 0,
        faultHighlighted: false,
      });
    }
  }

  public setComponentPose(id: string, pose: Pose3D, status?: ComponentStatus): void {
    const rt = this.components.get(id);
    if (!rt) return;
    rt.pose = { pos: { ...pose.pos }, quat: { ...pose.quat } };
    if (status) rt.status = status;
  }

  public setComponentStatus(id: string, status: ComponentStatus): void {
    const rt = this.components.get(id);
    if (rt) rt.status = status;
  }

  public setDrawLeadProgress(id: string, frac: number): void {
    const rt = this.components.get(id);
    if (rt) rt.drawLeadProgress = Math.max(0, Math.min(1, frac));
  }

  public setFaultHighlighted(id: string, on: boolean): void {
    const rt = this.components.get(id);
    if (rt) rt.faultHighlighted = on;
  }

  /** Audit glazed porcelain HV bushing verticality during turret seating (brittle fracture > 2.5 deg!) */
  public auditPorcelainTilt(id: string, tiltDeg: number, nearTurret: boolean): boolean {
    const spec = COMPONENT_MAP[id];
    if (!spec?.fragilePorcelain || !nearTurret) return true;
    if (Math.abs(tiltDeg) > PORCELAIN_MAX_TILT_DEG) {
      this.fracturedPorcelainId = id;
      const rt = this.components.get(id);
      if (rt) {
        rt.status = 'FRACTURED';
        rt.faultHighlighted = true;
      }
      return false;
    }
    return true;
  }

  /** Spawn a real Rapier3D dynamic M16/Belleville steel bolt bouncing onto the concrete slab! */
  public spawnDroppedBolt(origin: Vec3, vel: Vec3): void {
    const id = `dropped_bolt_${++this.dropSeq}`;
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(origin.x, origin.y, origin.z)
        .setLinvel(vel.x, vel.y, vel.z)
        .setAngvel({ x: 6.5, y: 2.2, z: -4.8 }),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cylinder(0.045, 0.012).setDensity(7850).setFriction(0.45).setRestitution(0.32),
      body,
    );
    this.dropped.push({ id, body, lengthM: 0.09, radiusM: 0.012 });
  }

  public stepFixed(): void {
    this.world.step();
  }

  public getComponentStates(): Record<
    string,
    { id: string; status: ComponentStatus; pose: Pose3D; drawLeadProgress: number; faultHighlighted: boolean }
  > {
    const out: Record<
      string,
      { id: string; status: ComponentStatus; pose: Pose3D; drawLeadProgress: number; faultHighlighted: boolean }
    > = {};
    for (const [id, rt] of this.components) {
      out[id] = {
        id,
        status: rt.status,
        pose: { pos: { ...rt.pose.pos }, quat: { ...rt.pose.quat } },
        drawLeadProgress: rt.drawLeadProgress,
        faultHighlighted: rt.faultHighlighted,
      };
    }
    return out;
  }

  /** Export OBBs of installed fragile porcelain bushings for tightened clearance checks */
  public getPorcelainObbs(): Obb3D[] {
    const out: Obb3D[] = [];
    for (const [id, rt] of this.components) {
      const spec = COMPONENT_MAP[id];
      if (!spec?.fragilePorcelain) continue;
      if (rt.status === 'INSTALLED' || rt.status === 'TORQUED') {
        out.push({
          id,
          owner: 'PORCELAIN',
          center: { ...rt.pose.pos },
          halfExtents: { x: spec.size.x * 0.5, y: spec.size.y * 0.5, z: spec.size.z * 0.5 },
          quat: { ...rt.pose.quat },
        });
      }
    }
    return out;
  }

  /** Export dynamic OBBs of all installed site-assembled transformer modules (base skid, core, coils, tank panels & cover) */
  public getInstalledStructureObbs(): Obb3D[] {
    const out: Obb3D[] = [];
    for (const [id, rt] of this.components) {
      const spec = COMPONENT_MAP[id];
      if (
        spec.role !== 'TX_BASE_SKID' &&
        spec.role !== 'TX_CORE_YOKE' &&
        spec.role !== 'TX_CORE_COIL' &&
        spec.role !== 'TX_INTERNAL_BUS' &&
        spec.role !== 'TX_TANK_PANEL' &&
        spec.role !== 'TX_TOP_COVER'
      ) {
        continue;
      }
      if (rt.status === 'INSTALLED' || rt.status === 'TORQUED') {
        out.push({
          id,
          owner: 'TANK_PART',
          center: { ...rt.pose.pos },
          halfExtents: { x: spec.size.x * 0.5, y: spec.size.y * 0.5, z: spec.size.z * 0.5 },
          quat: { ...rt.pose.quat },
        });
      }
    }
    return out;
  }

  public getDroppedSnapshots(): DroppedHardwareSnapshot[] {
    return this.dropped.map((d) => {
      const t = d.body.translation();
      const r = d.body.rotation();
      return {
        id: d.id,
        pos: { x: t.x, y: t.y, z: t.z },
        quat: { x: r.x, y: r.y, z: r.z, w: r.w },
        lengthM: d.lengthM,
        radiusM: d.radiusM,
      };
    });
  }

  public dispose(): void {
    this.world.free();
  }
}
