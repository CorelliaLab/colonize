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
  quatFromAxisAngle,
  quatMul,
  SUBSTATION_COMPONENTS,
  YARD_D,
  YARD_W,
} from './substationSpec.ts';
import type {
  ComponentRole,
  ComponentStatus,
  DroppedHardwareSnapshot,
  DynamicObstacleSnapshot,
  Obb3D,
  Pose3D,
  Quat,
  Vec3,
} from './types.ts';

let subRapierPromise: Promise<void> | null = null;

export async function ensureSubstationRapierReady(): Promise<void> {
  if (!subRapierPromise) {
    subRapierPromise = RAPIER.init();
  }
  await subRapierPromise;
}

// Rapier3D 32-bit interaction groups: upper 16 bits = membership, lower 16 bits = filter
const GROUP_WORLD = 0x0001;
const GROUP_MODULE = 0x0002;
const GROUP_OBSTACLE = 0x0004;
const GROUP_BOLT = 0x0008;
const GROUP_STACK = 0x0010;

function makeGroups(membership: number, filter: number): number {
  return ((membership & 0xffff) << 16) | (filter & 0xffff);
}

function isFlexibleCableRole(role: ComponentRole): boolean {
  return role === 'GROUND_LOOP' || role === 'HV_ACSR_SPAN' || role === 'HV_DROPPER' || role === 'VACUUM_HOSE';
}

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

function quatConj(q: Quat): Quat {
  return { x: -q.x, y: -q.y, z: -q.z, w: q.w };
}

function quatNormalize(q: Quat): Quat {
  const len = Math.hypot(q.x, q.y, q.z, q.w) || 1;
  return { x: q.x / len, y: q.y / len, z: q.z / len, w: q.w / len };
}

interface ComponentRuntime {
  id: string;
  status: ComponentStatus;
  pose: Pose3D;
  body: RAPIER.RigidBody | null;
  collider: RAPIER.Collider | null;
  prevTargetPos: Vec3 | null;
  massKg: number;
  drawLeadProgress: number;
  faultHighlighted: boolean;
}

interface DroppedBody {
  id: string;
  body: RAPIER.RigidBody;
  lengthM: number;
  radiusM: number;
}

interface DynamicObstacleRuntime {
  id: string;
  label: string;
  body: RAPIER.RigidBody;
  size: Vec3;
}

export interface HoistPendulumResult {
  swungCenterPos: Vec3;
  swungQuat: Quat;
  tiltDeg: number;
  tiltXRad: number;
  tiltZRad: number;
  omegaXRadS: number;
  omegaZRadS: number;
  loadForceN: number;
}

/**
 * 60 Hz Real Rapier3D Rigid-Body Physics World for Series IV Substation Construction.
 *
 * Every rigid substation module (30+ components: base skid, core yokes, 3 copper coils,
 * internal bus, 4 steel tank panels, top cover, 4 radiators, conservator, Buchholz relay,
 * silica breather, 3 HV porcelain bushings, 4 LV bushings, 3 arresters, gantry columns,
 * crossarm, 4 ground rods, 4 LV shunts) is simulated as a genuine Rapier3D dynamic RigidBody
 * with real mass, gravity (-9.81 m/s²), friction, and critically-damped PD hoist/gripper servos!
 *
 * Also integrates:
 * - Real 2-DOF spherical pendulum sling dynamics coupled to ATLAS crane acceleration & wind gusts.
 * - Real dynamic Rapier3D construction barricades dropped into the yard for live A* obstacle avoidance.
 * - Real Rapier3D gravity freefall when a grasp releases or porcelain fractures.
 * - Live seeded physical laydown perturbation on staged dynamic bodies.
 */
export class SubstationPhysicsWorld {
  private world: RAPIER.World;
  private components = new Map<string, ComponentRuntime>();
  private dropped: DroppedBody[] = [];
  private dynamicObstacles: DynamicObstacleRuntime[] = [];
  private dropSeq = 0;
  private obsSeq = 0;
  public fracturedPorcelainId: string | null = null;
  public dynamicBodyCount = 0;

  // Real 2-DOF spherical pendulum state for ATLAS suspended load
  private pendThetaX = 0; // roll about X (swings along Z)
  private pendThetaZ = 0; // roll about Z (swings along X)
  private pendOmegaX = 0;
  private pendOmegaZ = 0;
  private prevHookPos: Vec3 | null = null;
  private prevHookVel: Vec3 = { x: 0, y: 0, z: 0 };

  constructor() {
    this.world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    this.world.integrationParameters.dt = 1 / 60;
    this.world.integrationParameters.numSolverIterations = 14;
    this.world.integrationParameters.numInternalPgsIterations = 2;

    const worldGroups = makeGroups(GROUP_WORLD, GROUP_MODULE | GROUP_OBSTACLE | GROUP_BOLT);

    // Crushed-granite yard plane at y = 0
    const yard = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.25, 0));
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(YARD_W / 2 + 4, 0.25, YARD_D / 2 + 4)
        .setFriction(0.82)
        .setRestitution(0.06)
        .setCollisionGroups(worldGroups),
      yard,
    );

    // Concrete oil-containment pad floor & central pedestal
    const pad = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, PAD_FLOOR_Y / 2, 0));
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(PAD_W / 2, PAD_FLOOR_Y / 2, PAD_D / 2)
        .setFriction(0.7)
        .setRestitution(0.06)
        .setCollisionGroups(worldGroups),
      pad,
    );
    const ped = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, PAD_PEDESTAL_Y / 2, 0));
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(PAD_PEDESTAL_W / 2, PAD_PEDESTAL_Y / 2, PAD_PEDESTAL_D / 2)
        .setFriction(0.7)
        .setRestitution(0.05)
        .setCollisionGroups(worldGroups),
      ped,
    );

    // North modular laydown & kitting deck
    const skid = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(KITTING_SKID_CENTER.x, KITTING_DECK_Y / 2, KITTING_SKID_CENTER.z),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(KITTING_W / 2, KITTING_DECK_Y / 2, KITTING_D / 2)
        .setFriction(0.78)
        .setRestitution(0.04)
        .setCollisionGroups(worldGroups),
      skid,
    );

    const modGroups = makeGroups(GROUP_MODULE, GROUP_WORLD);
    const stackGroups = makeGroups(GROUP_MODULE | GROUP_STACK, GROUP_WORLD | GROUP_STACK);

    // Initialize every rigid substation module as a REAL Rapier3D dynamic RigidBody resting on the laydown deck!
    for (const c of SUBSTATION_COMPONENTS) {
      let body: RAPIER.RigidBody | null = null;
      let collider: RAPIER.Collider | null = null;

      if (!isFlexibleCableRole(c.role)) {
        const desc = RAPIER.RigidBodyDesc.dynamic()
          .setTranslation(c.stagedPose.pos.x, c.stagedPose.pos.y, c.stagedPose.pos.z)
          .setRotation(c.stagedPose.quat)
          .setLinearDamping(1.2)
          .setAngularDamping(2.4);
        body = this.world.createRigidBody(desc);
        const hx = Math.max(0.02, c.size.x * 0.5);
        const hy = Math.max(0.02, c.size.y * 0.5);
        const hz = Math.max(0.02, c.size.z * 0.5);
        const vol = Math.max(1e-4, 8 * hx * hy * hz);
        const density = Math.max(100, c.massKg / vol);
        collider = this.world.createCollider(
          RAPIER.ColliderDesc.cuboid(hx, hy, hz)
            .setDensity(density)
            .setFriction(0.78)
            .setRestitution(0.08)
            .setCollisionGroups(c.role === 'GANTRY_COLUMN' ? stackGroups : modGroups),
          body,
        );
        // Lock upright orientation softly while racked in vertical stillages so vertical panels don't tip over on spawn
        if (
          c.role === 'TX_TANK_PANEL' ||
          c.role === 'TX_TOP_COVER' ||
          c.role === 'RADIATOR_BANK' ||
          c.role === 'HV_BUSHING' ||
          c.role === 'SURGE_ARRESTER'
        ) {
          body.setEnabledRotations(false, true, false, true);
        }
        this.dynamicBodyCount++;
      }

      this.components.set(c.id, {
        id: c.id,
        status: 'STAGED',
        pose: { pos: { ...c.stagedPose.pos }, quat: { ...c.stagedPose.quat } },
        body,
        collider,
        prevTargetPos: null,
        massKg: c.massKg,
        drawLeadProgress: 0,
        faultHighlighted: false,
      });
    }
  }

  /** Read the live physical Rapier3D pose of any component (reflects real gravity, settling & laydown perturbations!) */
  public getComponentPose(id: string): Pose3D {
    const rt = this.components.get(id);
    if (!rt) return { pos: { x: 0, y: 0, z: 0 }, quat: { x: 0, y: 0, z: 0, w: 1 } };
    if (rt.body) {
      const t = rt.body.translation();
      const r = rt.body.rotation();
      return {
        pos: { x: t.x, y: t.y, z: t.z },
        quat: { x: r.x, y: r.y, z: r.z, w: r.w },
      };
    }
    return { pos: { ...rt.pose.pos }, quat: { ...rt.pose.quat } };
  }

  public getComponentStatus(id: string): ComponentStatus {
    return this.components.get(id)?.status ?? 'STAGED';
  }

  /** Reset pendulum angles cleanly when ATLAS latches onto a fresh staged component */
  public resetHoistPendulum(hookPos: Vec3): void {
    this.pendThetaX = 0;
    this.pendThetaZ = 0;
    this.pendOmegaX = 0;
    this.pendOmegaZ = 0;
    this.prevHookPos = { ...hookPos };
    this.prevHookVel = { x: 0, y: 0, z: 0 };
  }

  /** Inject a genuine physical lateral impulse (Wind Gust / Crane Shove) into ATLAS's suspended pendulum load! */
  public applyHoistWindImpulse(impulseXNs: number, impulseZNs: number, massKg: number, effLenM: number): void {
    const m = Math.max(15, massKg);
    const L = Math.max(0.55, effLenM);
    // Impulse J -> tangential delta-v = J/m -> angular velocity delta-omega = delta-v / L
    this.pendOmegaZ += -(impulseXNs / (m * L));
    this.pendOmegaX += impulseZNs / (m * L);
  }

  /**
   * Integrate real 2-DOF damped spherical pendulum dynamics for ATLAS's suspended load:
   * - Driven by true crane hook acceleration a_tcp = d²p_hook/dt²!
   * - Restoring gravity torque (-g / L) * sin(theta)!
   * - Active anti-sway damping boost when ATLAS engages velocity-feedback boom damping!
   */
  public stepHoistPendulum(
    hookPos: Vec3,
    nominalQuat: Quat,
    graspDropY: number,
    massKg: number,
    dt: number,
    antiSwayActive: boolean,
  ): HoistPendulumResult {
    const L = Math.max(0.6, graspDropY + 0.35);
    const g = 9.81;

    // Measure true crane hook acceleration from previous 60 Hz frame
    let ax = 0;
    let az = 0;
    if (this.prevHookPos) {
      const vx = (hookPos.x - this.prevHookPos.x) / dt;
      const vz = (hookPos.z - this.prevHookPos.z) / dt;
      ax = Math.max(-14, Math.min(14, (vx - this.prevHookVel.x) / dt));
      az = Math.max(-14, Math.min(14, (vz - this.prevHookVel.z) / dt));
      this.prevHookVel = { x: vx, y: 0, z: vz };
    }
    this.prevHookPos = { ...hookPos };

    // Passive cable/air damping + active velocity-feedback boom anti-sway damping
    const damping = antiSwayActive ? 5.6 : 1.85;
    const alphaX = -(g / L) * Math.sin(this.pendThetaX) - damping * this.pendOmegaX + (az / L) * 0.24;
    const alphaZ = -(g / L) * Math.sin(this.pendThetaZ) - damping * this.pendOmegaZ - (ax / L) * 0.24;

    // Semi-implicit Euler integration (symplectic, energy-stable!)
    this.pendOmegaX += alphaX * dt;
    this.pendOmegaZ += alphaZ * dt;
    this.pendThetaX = Math.max(-0.42, Math.min(0.42, this.pendThetaX + this.pendOmegaX * dt));
    this.pendThetaZ = Math.max(-0.42, Math.min(0.42, this.pendThetaZ + this.pendOmegaZ * dt));

    // Tiny deadband snap only when deeply settled so resting loads are quiet
    if (Math.abs(this.pendThetaX) < 1e-4 && Math.abs(this.pendOmegaX) < 1e-4) {
      this.pendThetaX = 0;
      this.pendOmegaX = 0;
    }
    if (Math.abs(this.pendThetaZ) < 1e-4 && Math.abs(this.pendOmegaZ) < 1e-4) {
      this.pendThetaZ = 0;
      this.pendOmegaZ = 0;
    }

    // Swung CoM offset beneath spreader hook at radius graspDropY
    const swayOffX = Math.sin(this.pendThetaZ) * graspDropY;
    const swayOffZ = -Math.sin(this.pendThetaX) * graspDropY;
    const cosTilt = Math.cos(Math.hypot(this.pendThetaX, this.pendThetaZ));
    const swungCenterPos: Vec3 = {
      x: hookPos.x + swayOffX,
      y: hookPos.y - graspDropY * cosTilt,
      z: hookPos.z + swayOffZ,
    };

    const qPendX = quatFromAxisAngle(1, 0, 0, this.pendThetaX);
    const qPendZ = quatFromAxisAngle(0, 0, 1, this.pendThetaZ);
    const swungQuat = quatNormalize(quatMul(quatMul(qPendX, qPendZ), nominalQuat));
    const tiltDeg = Number(((Math.hypot(this.pendThetaX, this.pendThetaZ) * 180) / Math.PI).toFixed(2));
    const loadForceN = Number((massKg * Math.hypot(ax * 0.25, g, az * 0.25)).toFixed(1));

    return {
      swungCenterPos,
      swungQuat,
      tiltDeg,
      tiltXRad: this.pendThetaX,
      tiltZRad: this.pendThetaZ,
      omegaXRadS: this.pendOmegaX,
      omegaZRadS: this.pendOmegaZ,
      loadForceN,
    };
  }

  /**
   * Drive a carried component's REAL Rapier3D dynamic RigidBody using a critically-damped
   * gravity-compensated PD servo (so mass, inertia, and physical compliance are genuinely simulated!).
   * Returns the live tracking error in mm between the Rapier3D body and the target grasp pose.
   */
  public driveCarriedDynamicBody(
    id: string,
    targetPos: Vec3,
    targetQuat: Quat,
    status: 'CARRIED_ATLAS' | 'CARRIED_DEX',
    dt: number,
  ): number {
    const rt = this.components.get(id);
    if (!rt) return 0;
    rt.status = status;

    if (!rt.body) {
      rt.pose = { pos: { ...targetPos }, quat: { ...targetQuat } };
      return 0;
    }

    // Ensure dynamic full 6-DOF motion with light air drag while carried!
    if (rt.body.bodyType() !== RAPIER.RigidBodyType.Dynamic) {
      rt.body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
    }
    rt.body.setEnabledRotations(true, true, true, true);
    rt.body.setLinearDamping(0.08);
    rt.body.setAngularDamping(0.25);
    rt.body.wakeUp();
    // Temporarily disable deck collision while lifted so crane smoothly clears low lip without snagging
    if (rt.collider) {
      rt.collider.setCollisionGroups(makeGroups(GROUP_MODULE, 0));
    }

    const cur = rt.body.translation();
    const curQ = rt.body.rotation();

    // True physical tracking error at time t: compare live Rapier3D body pose x(t) against x_ref(t)!
    // (Using prevTargetPos avoids the false 1-frame v*dt lookahead offset before world.step() runs.)
    let realErrMm = 0;
    let ffVx = 0;
    let ffVy = 0;
    let ffVz = 0;
    let errX = 0;
    let errY = 0;
    let errZ = 0;

    if (rt.prevTargetPos) {
      errX = rt.prevTargetPos.x - cur.x;
      errY = rt.prevTargetPos.y - cur.y;
      errZ = rt.prevTargetPos.z - cur.z;
      realErrMm = Math.hypot(errX, errY, errZ) * 1000;
      ffVx = (targetPos.x - rt.prevTargetPos.x) / dt;
      ffVy = (targetPos.y - rt.prevTargetPos.y) / dt;
      ffVz = (targetPos.z - rt.prevTargetPos.z) / dt;
    } else {
      // Initial latch tick: pull smoothly from resting deck pose into spreader grasp
      errX = targetPos.x - cur.x;
      errY = targetPos.y - cur.y;
      errZ = targetPos.z - cur.z;
    }
    rt.prevTargetPos = { ...targetPos };

    // Semi-implicit Euler gravity compensation (+9.81 * dt cancels Rapier's -9.81 * dt step)
    // plus crisp proportional feedback k_p = 32 s^-1 on true error e(t)!
    const kPos = 32.0;
    let vx = ffVx + kPos * errX;
    let vy = ffVy + kPos * errY + 9.81 * dt;
    let vz = ffVz + kPos * errZ;

    const vMag = Math.hypot(vx, vy, vz);
    if (vMag > 8.5) {
      const s = 8.5 / vMag;
      vx *= s;
      vy *= s;
      vz *= s;
    }
    rt.body.setLinvel({ x: vx, y: vy, z: vz }, true);

    // Quaternion shortest-arc proportional angular velocity servo
    let tq = targetQuat;
    if (curQ.x * tq.x + curQ.y * tq.y + curQ.z * tq.z + curQ.w * tq.w < 0) {
      tq = { x: -tq.x, y: -tq.y, z: -tq.z, w: -tq.w };
    }
    const qErr = quatMul(tq, quatConj({ x: curQ.x, y: curQ.y, z: curQ.z, w: curQ.w }));
    const kw = 32.0;
    let wx = 2 * qErr.x * kw;
    let wy = 2 * qErr.y * kw;
    let wz = 2 * qErr.z * kw;
    const wMag = Math.hypot(wx, wy, wz);
    if (wMag > 16.0) {
      const s = 16.0 / wMag;
      wx *= s;
      wy *= s;
      wz *= s;
    }
    rt.body.setAngvel({ x: wx, y: wy, z: wz }, true);

    return realErrMm;
  }

  /**
   * Release a component into TRUE Rapier3D freefall under -9.81 m/s² gravity!
   * Re-enables full collision with the concrete containment pad and gravel yard so it slams,
   * bounces, tips, and rolls realistically.
   */
  public releaseToFreefall(id: string, extraVel: Vec3 = { x: 0.35, y: -0.2, z: 0.25 }): boolean {
    const rt = this.components.get(id);
    if (!rt || !rt.body) return false;
    rt.status = 'DROPPED';
    rt.prevTargetPos = null;
    rt.faultHighlighted = true;
    rt.body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
    rt.body.setEnabledRotations(true, true, true, true);
    rt.body.setLinearDamping(0.25);
    rt.body.setAngularDamping(0.45);
    if (rt.collider) {
      rt.collider.setCollisionGroups(makeGroups(GROUP_MODULE, GROUP_WORLD | GROUP_OBSTACLE));
      rt.collider.setRestitution(0.22);
      rt.collider.setFriction(0.68);
    }
    const curV = rt.body.linvel();
    rt.body.setLinvel(
      { x: curV.x + extraVel.x, y: Math.min(curV.y, 0) + extraVel.y, z: curV.z + extraVel.z },
      true,
    );
    rt.body.setAngvel({ x: 1.4, y: 0.5, z: -1.8 }, true);
    rt.body.wakeUp();
    return true;
  }

  /** Lock a seated component cleanly at its bolted pose (or update flexible cable poses) */
  public setComponentPose(id: string, pose: Pose3D, status?: ComponentStatus): void {
    const rt = this.components.get(id);
    if (!rt) return;
    rt.pose = { pos: { ...pose.pos }, quat: { ...pose.quat } };
    rt.prevTargetPos = null;
    if (status) rt.status = status;

    if (rt.body) {
      if (status === 'INSTALLED' || status === 'TORQUED') {
        rt.body.setBodyType(RAPIER.RigidBodyType.Fixed, true);
        rt.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
        rt.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
        rt.body.setTranslation(pose.pos, true);
        rt.body.setRotation(pose.quat, true);
        if (rt.collider) {
          rt.collider.setCollisionGroups(makeGroups(GROUP_MODULE, GROUP_WORLD));
        }
      } else {
        rt.body.setTranslation(pose.pos, true);
        rt.body.setRotation(pose.quat, true);
      }
    }
  }

  public setComponentStatus(id: string, status: ComponentStatus): void {
    const rt = this.components.get(id);
    if (!rt) return;
    rt.status = status;
    if (rt.body && (status === 'INSTALLED' || status === 'TORQUED')) {
      rt.body.setBodyType(RAPIER.RigidBodyType.Fixed, true);
      rt.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
      rt.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    }
  }

  public setDrawLeadProgress(id: string, frac: number): void {
    const rt = this.components.get(id);
    if (rt) rt.drawLeadProgress = Math.max(0, Math.min(1, frac));
  }

  public setFaultHighlighted(id: string, on: boolean): void {
    const rt = this.components.get(id);
    if (rt) rt.faultHighlighted = on;
  }

  /**
   * Physically perturb all still-STAGED rigid components on the North laydown deck (XZ + yaw + gentle drop)
   * so ATLAS-SUB and DEX-MECH must perceive live Rapier3D poses and compute fresh non-hardcoded IK grasps!
   */
  public perturbStagedComponents(seed: number): number {
    const rng = mulberry32(seed);
    let count = 0;
    const gantryStackShift = {
      dx: (rng() * 2 - 1) * 0.14,
      dz: (rng() * 2 - 1) * 0.04,
      dYaw: (rng() * 2 - 1) * 0.06,
    };
    for (const c of SUBSTATION_COMPONENTS) {
      const rt = this.components.get(c.id);
      if (!rt || !rt.body || rt.status !== 'STAGED') continue;

      let dx = 0;
      let dz = 0;
      let dYaw = 0;

      if (c.role === 'TX_TANK_PANEL' || c.role === 'TX_TOP_COVER') {
        // Vertical steel stillage: slide along slot X (±12 cm) + slight skew (±3°)
        dx = (rng() * 2 - 1) * 0.12;
        dz = (rng() * 2 - 1) * 0.025;
        dYaw = (rng() * 2 - 1) * 0.05;
      } else if (c.role === 'RADIATOR_BANK') {
        // Side-by-side radiator bay: slide along Z (±14 cm) + slight skew (±3°)
        dx = (rng() * 2 - 1) * 0.03;
        dz = (rng() * 2 - 1) * 0.14;
        dYaw = (rng() * 2 - 1) * 0.05;
      } else if (
        c.role === 'GROUND_ROD' ||
        c.role === 'LV_BUSHING' ||
        c.role === 'SURGE_ARRESTER' ||
        c.role === 'LV_BUS_SHUNT' ||
        c.role === 'BUCHHOLZ_RELAY' ||
        c.role === 'SILICA_BREATHER' ||
        c.role === 'HV_BUSHING'
      ) {
        // Front kitting shelf: shift X/Z & twist yaw so DEX/ATLAS must adapt pick positions!
        dx = (rng() * 2 - 1) * 0.06;
        dz = (rng() * 2 - 1) * 0.05;
        dYaw = (rng() * 2 - 1) * 0.24;
      } else if (c.role === 'GANTRY_COLUMN') {
        dx = gantryStackShift.dx;
        dz = gantryStackShift.dz;
        dYaw = gantryStackShift.dYaw;
      } else if (c.role === 'GOAB_SWITCH') {
        dx = (rng() * 2 - 1) * 0.14;
        dz = (rng() * 2 - 1) * 0.06;
        dYaw = (rng() * 2 - 1) * 0.08;
      } else {
        // Open-deck heavy core/coil/base/conservator modules: big visible shift (±14 cm, ±14°)
        dx = (rng() * 2 - 1) * 0.14;
        dz = (rng() * 2 - 1) * 0.12;
        dYaw = (rng() * 2 - 1) * 0.24;
      }

      const newPos: Vec3 = {
        x: Math.max(-2.82, Math.min(2.65, c.stagedPose.pos.x + dx)),
        y: c.stagedPose.pos.y + 0.035, // small real drop onto deck so gravity settles it visibly!
        z: Math.max(-7.32, Math.min(-3.92, c.stagedPose.pos.z + dz)),
      };
      const newQuat = quatNormalize(quatMul(quatFromAxisAngle(0, 1, 0, dYaw), c.stagedPose.quat));
      rt.body.setTranslation(newPos, true);
      rt.body.setRotation(newQuat, true);
      rt.body.setLinvel({ x: 0, y: -0.15, z: 0 }, true);
      rt.body.wakeUp();
      rt.pose = { pos: newPos, quat: newQuat };
      count++;
    }
    return count;
  }

  /**
   * Drop a REAL 85 kg Rapier3D dynamic orange/white construction barricade into the substation yard!
   * Falls under -9.81 m/s² gravity, bounces on the gravel, and registers live for collision & A* planning.
   */
  public spawnDynamicBarricade(dropXZ: Vec3, yawRad = 0.25): DynamicObstacleSnapshot {
    const id = `barricade_${++this.obsSeq}`;
    const size: Vec3 = { x: 0.92, y: 0.84, z: 0.48 };
    const startY = 1.35;
    const quat = quatFromAxisAngle(0, 1, 0, yawRad);
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(dropXZ.x, startY, dropXZ.z)
        .setRotation(quat)
        .setLinvel(0, -1.2, 0)
        .setAngvel({ x: 0.14, y: 0.22, z: -0.12 })
        .setLinearDamping(0.4)
        .setAngularDamping(1.3),
    );
    const vol = size.x * size.y * size.z;
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(size.x / 2, size.y / 2, size.z / 2)
        .setDensity(85 / vol)
        .setFriction(0.86)
        .setRestitution(0.18)
        .setCollisionGroups(makeGroups(GROUP_OBSTACLE, GROUP_WORLD | GROUP_OBSTACLE | GROUP_MODULE)),
      body,
    );
    this.dynamicBodyCount++;
    const rt: DynamicObstacleRuntime = {
      id,
      label: `Construction Barricade #${this.obsSeq}`,
      body,
      size,
    };
    this.dynamicObstacles.push(rt);
    return {
      id,
      label: rt.label,
      pos: { x: dropXZ.x, y: startY, z: dropXZ.z },
      quat,
      size,
    };
  }

  public getDynamicObstacleSnapshots(): DynamicObstacleSnapshot[] {
    return this.dynamicObstacles.map((o) => {
      const t = o.body.translation();
      const r = o.body.rotation();
      return {
        id: o.id,
        label: o.label,
        pos: { x: t.x, y: t.y, z: t.z },
        quat: { x: r.x, y: r.y, z: r.z, w: r.w },
        size: { ...o.size },
      };
    });
  }

  public getDynamicObstacleObbs(): Obb3D[] {
    return this.dynamicObstacles.map((o) => {
      const t = o.body.translation();
      const r = o.body.rotation();
      return {
        id: o.id,
        owner: 'DYNAMIC_OBSTACLE',
        center: { x: t.x, y: t.y, z: t.z },
        halfExtents: { x: o.size.x * 0.5, y: o.size.y * 0.5, z: o.size.z * 0.5 },
        quat: { x: r.x, y: r.y, z: r.z, w: r.w },
      };
    });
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
      RAPIER.ColliderDesc.cylinder(0.045, 0.012)
        .setDensity(7850)
        .setFriction(0.45)
        .setRestitution(0.32)
        .setCollisionGroups(makeGroups(GROUP_BOLT, GROUP_WORLD | GROUP_OBSTACLE)),
      body,
    );
    this.dynamicBodyCount++;
    this.dropped.push({ id, body, lengthM: 0.09, radiusM: 0.012 });
  }

  public stepFixed(): void {
    this.world.step();
    // Sync live Rapier3D rigid-body translations & rotations back into component snapshots every 60 Hz tick!
    for (const rt of this.components.values()) {
      if (rt.body) {
        const t = rt.body.translation();
        const r = rt.body.rotation();
        rt.pose = {
          pos: { x: t.x, y: t.y, z: t.z },
          quat: { x: r.x, y: r.y, z: r.z, w: r.w },
        };
      }
    }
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
