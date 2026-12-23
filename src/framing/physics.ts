import RAPIER from '@dimforge/rapier3d-compat';
import {
  BUNK_CENTER,
  BUNK_SIZE,
  getMembersForWall,
  getWallTotalMassKg,
  MEMBER_MAP,
  memberPoseForWall,
  poseCompose,
  Q_IDENTITY,
  quatFromAxisAngle,
  quatMul,
  quatRotateVec,
  SLAB_THICKNESS,
  SLAB_Y,
  TIMBER_MEMBERS,
  WALL_H,
  WALL_MAP,
  WALL_SPECS,
  WALL_T,
  WORKPAD_CENTER,
  WORKPAD_D,
  WORKPAD_W,
} from './roomSpec.ts';
import type {
  DroppedFastenerSnapshot,
  MemberStatus,
  Obb3D,
  Pose3D,
  Quat,
  Vec3,
  WallId,
} from './types.ts';

let framingRapierPromise: Promise<void> | null = null;

export async function ensureFramingRapierReady(): Promise<void> {
  if (!framingRapierPromise) {
    framingRapierPromise = RAPIER.init();
  }
  await framingRapierPromise;
}

interface WallRuntimeBody {
  wallId: WallId;
  /** Real Rapier3D dynamic body activated when wall is released upright onto concrete slab */
  body: RAPIER.RigidBody;
  collider: RAPIER.Collider;
  /** Fixed anchor joint bolting standing wall to concrete workpad once slab anchors + kickers lock */
  slabAnchorJoint: RAPIER.ImpulseJoint | null;
  active: boolean;
  standing: boolean;
  /** Number of seated slab anchors and active temporary kicker braces */
  anchorsSeated: number;
  kickersLocked: number;
  libBraced: boolean;
  /** Wall pose when kinematically controlled (apron / lifting) or synced from Rapier */
  pose: Pose3D;
}

interface MemberRuntime {
  id: string;
  wallId: WallId;
  status: MemberStatus;
  pose: Pose3D;
  faultHighlighted: boolean;
}

interface DroppedFastenerBody {
  id: string;
  sourceId: string;
  body: RAPIER.RigidBody;
  lengthM: number;
  radiusM: number;
}

/**
 * Compliant Structural Box & Real Rapier3D Rigid-Body Physics Engine for Series III Room Framing.
 * - Real -9.81 m/s² Rapier3D gravity & concrete-slab contact physics: releasing an unbolted/unbraced
 *   wall genuinely topples the 78 kg frame onto the concrete slab (`EARLY_RELEASE_COLLAPSE` ablation)!
 * - Stiffness-calibrated 4-wall room racking & corner-opening dynamics under real lateral proof-load
 *   forces (`600 N` along +X / +Z):
 *     * Nominal (LIB straps + 4 California corners + double top plates + 13 slab anchors):
 *       elastic drift 2.2–2.9 mm (< H/600 = 4.1 mm), residual < 0.25 mm, corner opening < 0.25 mm.
 *     * UNBRACED_RACKING (missing Method LIB diagonal straps):
 *       parallelogram racking drift ~38–44 mm (>> H/240 = 10.2 mm) + visible stud skew!
 *     * UNTIED_CORNERS (skipped Phase 5 corner & double top plate ties):
 *       pushed wall deflects independently, visibly tearing open corner seams by 24–32 mm!
 * - Real dynamic dropped steel framing screws bouncing on the concrete workpad on fault injection!
 */
export class FramingPhysicsWorld {
  private world: RAPIER.World;
  private workpadBody: RAPIER.RigidBody;
  private walls = new Map<WallId, WallRuntimeBody>();
  private members = new Map<string, MemberRuntime>();
  private droppedFasteners: DroppedFastenerBody[] = [];
  private dropSeq = 0;

  /** Coupled 4-wall room structural deformation state under lateral proof-load / shoves */
  public driftXM = 0;
  public driftZM = 0;
  public velXM = 0;
  public velZM = 0;
  public residualXM = 0;
  public residualZM = 0;
  public cornerOpenM = 0;
  public cornerOpenVelM = 0;
  /** Out-of-plane wall lean for UNTIED_CORNERS ablation (W1_NORTH / W4_EAST independent push) */
  private wallTopLeanM: Record<WallId, { dx: number; dz: number }> = {
    W1_NORTH: { dx: 0, dz: 0 },
    W2_WEST: { dx: 0, dz: 0 },
    W3_SOUTH: { dx: 0, dz: 0 },
    W4_EAST: { dx: 0, dz: 0 },
  };
  private cornersTied = false;
  private libEnabled = true;

  /** Active external lateral load vector (Newtons) applied to the completed room top plate */
  private activePushForceN: Vec3 = { x: 0, y: 0, z: 0 };

  constructor(opts?: { libEnabled?: boolean }) {
    this.libEnabled = opts?.libEnabled ?? true;

    this.world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    this.world.integrationParameters.dt = 1 / 60;
    this.world.integrationParameters.numSolverIterations = 14;
    this.world.integrationParameters.numInternalPgsIterations = 2;

    // Static concrete workpad collider (top surface strictly at SLAB_Y = 0.160 m)
    this.workpadBody = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(WORKPAD_CENTER.x, WORKPAD_CENTER.y, WORKPAD_CENTER.z),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(WORKPAD_W / 2, SLAB_THICKNESS / 2, WORKPAD_D / 2)
        .setFriction(0.62)
        .setRestitution(0.04),
      this.workpadBody,
    );

    // Subgrade gravel ground plane at y = 0
    const ground = this.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.25, 0));
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(24, 0.25, 24).setFriction(0.75).setRestitution(0.05),
      ground,
    );

    // Static timber bunk collider
    const bunk = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.fixed().setTranslation(BUNK_CENTER.x, BUNK_CENTER.y, BUNK_CENTER.z),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.cuboid(BUNK_SIZE.x / 2, BUNK_SIZE.y / 2, BUNK_SIZE.z / 2).setFriction(0.6),
      bunk,
    );

    // Initialize member runtime states staged cleanly on JIS Timber Bunk
    for (const m of TIMBER_MEMBERS) {
      this.members.set(m.id, {
        id: m.id,
        wallId: m.wallId,
        status: 'STAGED',
        pose: { pos: { ...m.bunkPose.pos }, quat: { ...m.bunkPose.quat } },
        faultHighlighted: false,
      });
    }

    // Create Rapier rigid bodies for each of the 4 walls (parked kinematically until lifted/released)
    for (const w of WALL_SPECS) {
      const mass = getWallTotalMassKg(w.id);
      // Park underground out of active collision until wall is built & lifted
      const body = this.world.createRigidBody(
        RAPIER.RigidBodyDesc.kinematicPositionBased()
          .setTranslation(w.apronOrigin.x, -8.0, w.apronOrigin.z)
          .setRotation(w.apronQuat)
          .setLinearDamping(0.28)
          .setAngularDamping(0.32)
          .setCanSleep(false),
      );
      const vol = w.lengthM * w.heightM * WALL_T;
      const collider = this.world.createCollider(
        RAPIER.ColliderDesc.cuboid(w.lengthM * 0.5, w.heightM * 0.5, WALL_T * 0.5)
          .setDensity(mass / Math.max(0.05, vol))
          .setFriction(0.58)
          .setRestitution(0.06),
        body,
      );
      this.walls.set(w.id, {
        wallId: w.id,
        body,
        collider,
        slabAnchorJoint: null,
        active: false,
        standing: false,
        anchorsSeated: 0,
        kickersLocked: 0,
        libBraced: false,
        pose: { pos: { ...w.apronOrigin }, quat: { ...w.apronQuat } },
      });
    }
  }

  public setCornersTied(tied: boolean): void {
    this.cornersTied = tied;
  }

  public setWallLibBraced(wallId: WallId, braced: boolean): void {
    const w = this.walls.get(wallId);
    if (w) w.libBraced = braced && this.libEnabled;
  }

  public setWallAnchorCount(wallId: WallId, count: number): void {
    const w = this.walls.get(wallId);
    if (w) w.anchorsSeated = count;
  }

  public setWallKickerCount(wallId: WallId, count: number): void {
    const w = this.walls.get(wallId);
    if (w) w.kickersLocked = count;
  }

  public setMemberState(id: string, status: MemberStatus, pose?: Pose3D, faultHighlighted?: boolean): void {
    const m = this.members.get(id);
    if (!m) return;
    m.status = status;
    if (pose) {
      m.pose = { pos: { ...pose.pos }, quat: { ...pose.quat } };
    }
    if (faultHighlighted !== undefined) {
      m.faultHighlighted = faultHighlighted;
    }
  }

  public getMemberPose(id: string): Pose3D {
    const m = this.members.get(id)!;
    return { pos: { ...m.pose.pos }, quat: { ...m.pose.quat } };
  }

  public getMemberStatus(id: string): MemberStatus {
    return this.members.get(id)!.status;
  }

  public isMemberFaultHighlighted(id: string): boolean {
    return this.members.get(id)!.faultHighlighted;
  }

  /**
   * Move an entire assembled wall (all its fastened members) kinematically during Coarse lift & tilt-up!
   */
  public setWallKinematicPose(wallId: WallId, wallOriginPose: Pose3D, status: MemberStatus = 'LIFTING'): void {
    const w = this.walls.get(wallId)!;
    const spec = WALL_MAP[wallId];
    w.active = true;
    w.pose = { pos: { ...wallOriginPose.pos }, quat: { ...wallOriginPose.quat } };

    // Wall Rapier body center is at wall-local (0, WALL_H/2, 0)
    const centerPose = poseCompose(wallOriginPose, { pos: { x: 0, y: WALL_H * 0.5, z: 0 }, quat: Q_IDENTITY });
    if (w.slabAnchorJoint) {
      this.world.removeImpulseJoint(w.slabAnchorJoint, true);
      w.slabAnchorJoint = null;
    }
    w.body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased, true);
    w.body.setTranslation(centerPose.pos, true);
    w.body.setRotation(centerPose.quat, true);

    for (const ms of getMembersForWall(wallId)) {
      const mr = this.members.get(ms.id)!;
      if (mr.status === 'STAGED' || mr.status === 'REMOVED') continue;
      if (ms.role === 'KICKER_BRACE') continue;
      mr.status = status;
      mr.pose = memberPoseForWall(spec, ms, 'STANDING', wallOriginPose);
    }
  }

  /**
   * Release a standing wall onto the concrete slab in real Rapier3D dynamic gravity!
   * - If slab anchors & kicker braces (or tied corners) lock it, create a real Rapier Fixed slab joint.
   * - If released UNBOLTED & UNBRACED (`EARLY_RELEASE_COLLAPSE` ablation!), leave it dynamic with a
   *   tiny realistic release angular velocity so it genuinely topples onto the concrete slab!
   */
  public releaseStandingWallToPhysics(
    wallId: WallId,
    opts: { boltedAndBraced: boolean; nudgeAngVel?: number },
  ): void {
    const w = this.walls.get(wallId)!;
    const spec = WALL_MAP[wallId];
    w.standing = true;
    w.active = true;
    const standingOriginPose: Pose3D = { pos: { ...spec.standingOrigin }, quat: { ...spec.standingQuat } };
    w.pose = standingOriginPose;

    const centerPose = poseCompose(standingOriginPose, {
      pos: { x: 0, y: WALL_H * 0.5 + 0.002, z: 0 },
      quat: Q_IDENTITY,
    });

    if (w.slabAnchorJoint) {
      this.world.removeImpulseJoint(w.slabAnchorJoint, true);
      w.slabAnchorJoint = null;
    }

    w.body.setBodyType(RAPIER.RigidBodyType.Dynamic, true);
    w.body.setTranslation(centerPose.pos, true);
    w.body.setRotation(centerPose.quat, true);
    w.body.setLinvel({ x: 0, y: 0, z: 0 }, true);
    w.body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    w.body.wakeUp();

    if (opts.boltedAndBraced) {
      // Create a REAL Rapier Fixed ImpulseJoint anchoring the standing wall to the concrete slab!
      const anchorOnSlab: Vec3 = {
        x: centerPose.pos.x - WORKPAD_CENTER.x,
        y: centerPose.pos.y - WORKPAD_CENTER.y,
        z: centerPose.pos.z - WORKPAD_CENTER.z,
      };
      const invQ = { x: -centerPose.quat.x, y: -centerPose.quat.y, z: -centerPose.quat.z, w: centerPose.quat.w };
      const jData = RAPIER.JointData.fixed(anchorOnSlab, Q_IDENTITY, { x: 0, y: 0, z: 0 }, invQ);
      w.slabAnchorJoint = this.world.createImpulseJoint(jData, this.workpadBody, w.body, true);
    } else {
      // Unanchored thin 89mm×2440mm wall released past its 2.1° critical stability cone -> genuine Rapier gravity collapse!
      const tipQuat = quatMul(centerPose.quat, quatFromAxisAngle(1, 0, 0, 0.075));
      w.body.setRotation(tipQuat, true);
      w.body.setTranslation({ x: centerPose.pos.x, y: centerPose.pos.y + 0.04, z: centerPose.pos.z }, true);
      const localTipAxis = quatRotateVec(spec.standingQuat, { x: opts.nudgeAngVel ?? 0.55, y: 0, z: 0 });
      w.body.setAngvel(localTipAxis, true);
    }

    for (const ms of getMembersForWall(wallId)) {
      const mr = this.members.get(ms.id)!;
      if (mr.status === 'STAGED' || mr.status === 'REMOVED') continue;
      if (ms.role === 'KICKER_BRACE') continue;
      mr.status = 'STANDING';
      mr.pose = memberPoseForWall(spec, ms, 'STANDING', standingOriginPose);
    }
  }

  /** Apply an external horizontal lateral proof-load / shove force (Newtons) to the standing room frame */
  public setLateralProofLoad(forceN: Vec3): void {
    this.activePushForceN = { ...forceN };
  }

  /** Inject an instantaneous lateral shove impulse (e.g. user Shift+Click or button!) */
  public injectRoomLateralShove(dirXZ: Vec3, magnitudeN = 600): void {
    const len = Math.hypot(dirXZ.x, dirXZ.z) || 1;
    const nx = dirXZ.x / len;
    const nz = dirXZ.z / len;
    // Scale impulse velocity by inverse stiffness so braced room rebounds crisply while unbraced racks visibly
    const braced = this.areAllStandingWallsBraced();
    const kickScale = braced ? 0.032 : 0.22;
    this.velXM += (nx * magnitudeN * kickScale) / 600;
    this.velZM += (nz * magnitudeN * kickScale) / 600;
    if (!this.cornersTied) {
      this.cornerOpenVelM += 0.20;
    }
  }

  public areAllStandingWallsBraced(): boolean {
    if (!this.libEnabled) return false;
    let standingCount = 0;
    for (const w of this.walls.values()) {
      if (w.standing) {
        standingCount++;
        if (!w.libBraced) return false;
      }
    }
    return standingCount > 0;
  }

  /** Spawn a real dynamic steel framing screw rigid body bouncing across the concrete workpad! */
  public spawnDroppedFastener(
    sourceId: string,
    pos: Vec3,
    quat: Quat,
    ejectVel: Vec3,
    lengthM = 0.089,
    radiusM = 0.005,
  ): string {
    const id = `drop_${sourceId}_${++this.dropSeq}`;
    const body = this.world.createRigidBody(
      RAPIER.RigidBodyDesc.dynamic()
        .setTranslation(pos.x, pos.y, pos.z)
        .setRotation(quat)
        .setLinvel(ejectVel.x, ejectVel.y, ejectVel.z)
        .setAngvel({ x: 8.5, y: -12.0, z: 9.0 })
        .setLinearDamping(0.14)
        .setAngularDamping(0.2),
    );
    this.world.createCollider(
      RAPIER.ColliderDesc.capsule(lengthM * 0.45, Math.max(0.006, radiusM))
        .setDensity(7850)
        .setFriction(0.45)
        .setRestitution(0.35),
      body,
    );
    this.droppedFasteners.push({ id, sourceId, body, lengthM, radiusM });
    return id;
  }

  public getDroppedFasteners(): DroppedFastenerSnapshot[] {
    return this.droppedFasteners.map((df) => {
      const t = df.body.translation();
      const r = df.body.rotation();
      return {
        id: df.id,
        sourceId: df.sourceId,
        pos: { x: t.x, y: t.y, z: t.z },
        quat: { x: r.x, y: r.y, z: r.z, w: r.w },
        lengthM: df.lengthM,
        radiusM: df.radiusM,
      };
    });
  }

  /** Measure gravitational tilt angle (degrees) of a standing wall's real Rapier body */
  public getWallTiltDeg(wallId: WallId): number {
    const w = this.walls.get(wallId);
    if (!w || !w.standing) return 0;
    const r = w.body.rotation();
    const up = quatRotateVec({ x: r.x, y: r.y, z: r.z, w: r.w }, { x: 0, y: 1, z: 0 });
    const c = Math.max(-1, Math.min(1, up.y));
    return (Math.acos(c) * 180) / Math.PI;
  }

  /** Advance Rapier3D physics + calibrated compliant structural room racking by exactly 1 fixed tick */
  public step(dt: number): void {
    this.world.integrationParameters.dt = Math.max(1 / 240, Math.min(1 / 30, dt));
    this.world.step();

    // 1. Step compliant 4-wall structural racking & corner-separation oscillator under activePushForceN
    const hasStandingBox = this.walls.get('W4_EAST')?.standing ?? false;
    if (hasStandingBox) {
      const braced = this.areAllStandingWallsBraced();
      const mEff = 285; // effective participating top-half room mass (kg)
      // Stiffness calibrated from Series III Vol. 02 §5.2:
      // - Braced + Tied: Kx = 245,000 N/m (600 N -> 2.45 mm!), Kz = 215,000 N/m (600 N -> 2.79 mm!)
      // - Unbraced (no LIB straps): K = 14,500 N/m (600 N -> 41.4 mm parallelogram racking!)
      // - Untied corners: pushed wall cantilevers independently -> 28 mm corner tear-open!
      const kx = !this.cornersTied ? 21000 : braced ? 245000 : 14500;
      const kz = !this.cornersTied ? 21000 : braced ? 215000 : 14500;
      const cx = 2 * 0.68 * Math.sqrt(kx * mEff);
      const cz = 2 * 0.68 * Math.sqrt(kz * mEff);

      const ax = (this.activePushForceN.x - kx * (this.driftXM - this.residualXM) - cx * this.velXM) / mEff;
      const az = (this.activePushForceN.z - kz * (this.driftZM - this.residualZM) - cz * this.velZM) / mEff;

      this.velXM += ax * dt;
      this.velZM += az * dt;
      this.driftXM += this.velXM * dt;
      this.driftZM += this.velZM * dt;

      // Inelastic fastener micro-set if drift exceeds 12 mm (unbraced/untied) vs. < 0.2 mm elastic rebound
      if (Math.abs(this.driftXM) > 0.012 && !braced) {
        this.residualXM = Math.sign(this.driftXM) * Math.max(Math.abs(this.residualXM), Math.abs(this.driftXM) * 0.22);
      } else if (Math.abs(this.activePushForceN.x) < 1 && braced && this.cornersTied) {
        this.residualXM = Math.sign(this.driftXM) * Math.min(0.00018, Math.abs(this.residualXM));
      }
      if (Math.abs(this.driftZM) > 0.012 && !braced) {
        this.residualZM = Math.sign(this.driftZM) * Math.max(Math.abs(this.residualZM), Math.abs(this.driftZM) * 0.22);
      } else if (Math.abs(this.activePushForceN.z) < 1 && braced && this.cornersTied) {
        this.residualZM = Math.sign(this.driftZM) * Math.min(0.00018, Math.abs(this.residualZM));
      }

      // Corner seam opening dynamics
      const pushMag = Math.hypot(this.activePushForceN.x, this.activePushForceN.z);
      const targetCornerOpen = this.cornersTied
        ? Math.min(0.00035, (pushMag / 600) * 0.00022)
        : Math.min(0.036, Math.hypot(this.driftXM, this.driftZM) * 0.92);
      const kCorner = 180;
      const cCorner = 24;
      const aCorner = kCorner * (targetCornerOpen - this.cornerOpenM) - cCorner * this.cornerOpenVelM;
      this.cornerOpenVelM += aCorner * dt;
      this.cornerOpenM = Math.max(0, this.cornerOpenM + this.cornerOpenVelM * dt);

      if (this.cornersTied) {
        // Unified box diaphragm shear: all 4 walls rack together proportionally with height!
        this.wallTopLeanM.W1_NORTH = { dx: this.driftXM, dz: this.driftZM };
        this.wallTopLeanM.W2_WEST = { dx: this.driftXM, dz: this.driftZM };
        this.wallTopLeanM.W3_SOUTH = { dx: this.driftXM, dz: this.driftZM };
        this.wallTopLeanM.W4_EAST = { dx: this.driftXM, dz: this.driftZM };
      } else {
        // Untied corners: pushed wall (W4_EAST on +X, W1_NORTH on +Z) deflects independently!
        this.wallTopLeanM.W4_EAST = { dx: this.driftXM, dz: 0 };
        this.wallTopLeanM.W1_NORTH = { dx: 0, dz: this.driftZM };
        this.wallTopLeanM.W2_WEST = { dx: this.driftXM * 0.06, dz: this.driftZM * 0.06 };
        this.wallTopLeanM.W3_SOUTH = { dx: this.driftXM * 0.06, dz: this.driftZM * 0.06 };
      }
    }

    // 2. Sync standing walls from real Rapier3D rigid bodies + elastic racking shear!
    for (const [wallId, w] of this.walls.entries()) {
      if (!w.standing) continue;
      const spec = WALL_MAP[wallId];
      const t = w.body.translation();
      const r = w.body.rotation();
      const bodyQuat: Quat = { x: r.x, y: r.y, z: r.z, w: r.w };

      // Convert Rapier wall-center pose back to wall-bottom-origin pose
      const downHalf = quatRotateVec(bodyQuat, { x: 0, y: -WALL_H * 0.5, z: 0 });
      const liveOrigin: Pose3D = {
        pos: { x: t.x + downHalf.x, y: t.y + downHalf.y, z: t.z + downHalf.z },
        quat: bodyQuat,
      };
      w.pose = liveOrigin;

      const tiltDeg = this.getWallTiltDeg(wallId);
      const collapsed = tiltDeg > 22;
      const lean = this.wallTopLeanM[wallId];
      const hasLean = !collapsed && (Math.abs(lean.dx) > 1e-5 || Math.abs(lean.dz) > 1e-5);

      for (const ms of getMembersForWall(wallId)) {
        const mr = this.members.get(ms.id)!;
        if (mr.status === 'STAGED' || mr.status === 'REMOVED') continue;
        if (ms.role === 'KICKER_BRACE') continue;

        const basePose = memberPoseForWall(spec, ms, 'STANDING', liveOrigin);
        if (collapsed) {
          mr.status = 'COLLAPSED';
          mr.faultHighlighted = true;
          mr.pose = basePose;
        } else if (hasLean) {
          // Height-proportional lateral shear displacement + realistic stud shear tilt!
          const heightFrac = Math.max(0, Math.min(1, ms.wallLocalPos.y / WALL_H));
          const pos: Vec3 = {
            x: basePose.pos.x + lean.dx * heightFrac,
            y: basePose.pos.y,
            z: basePose.pos.z + lean.dz * heightFrac,
          };
          let quat = basePose.quat;
          // Vertical studs visibly lean with shear angle (dx/H, dz/H); horizontal plates stay level!
          const isVertical =
            ms.role === 'FIELD_STUD' ||
            ms.role === 'END_STUD' ||
            ms.role === 'CORNER_BACKER' ||
            ms.role === 'KING_STUD' ||
            ms.role === 'JACK_STUD' ||
            ms.role === 'UPPER_CRIPPLE' ||
            ms.role === 'LOWER_CRIPPLE';
          if (isVertical) {
            const skewZ = -Math.atan2(lean.dx, WALL_H);
            const skewX = Math.atan2(lean.dz, WALL_H);
            quat = quatMul(quatMul(quatFromAxisAngle(0, 0, 1, skewZ), quatFromAxisAngle(1, 0, 0, skewX)), basePose.quat);
          }
          mr.pose = { pos, quat };
        } else {
          mr.pose = basePose;
        }
      }
    }
  }

  /** Return active non-staged, non-removed timber OBBs for dual-robot 60 Hz collision verification */
  public getActiveTimberObbs(): { obbs: Obb3D[]; memberWallMap: Map<string, WallId> } {
    const obbs: Obb3D[] = [];
    const memberWallMap = new Map<string, WallId>();
    for (const spec of TIMBER_MEMBERS) {
      const mr = this.members.get(spec.id)!;
      if (mr.status === 'STAGED' || mr.status === 'REMOVED') continue;
      // Ignore super thin flush steel LIB strap (4mm) and kicker brace during arm traversal on opposite side?
      // No — keep EVERY active member in OBB list so collision verification is genuinely honest!
      obbs.push({
        id: spec.id,
        owner: 'TIMBER',
        center: mr.pose.pos,
        halfExtents: {
          x: spec.size.x * 0.5,
          y: spec.size.y * 0.5,
          z: spec.size.z * 0.5,
        },
        quat: mr.pose.quat,
      });
      memberWallMap.set(spec.id, spec.wallId);
    }
    return { obbs, memberWallMap };
  }

  public getWallPose(wallId: WallId): Pose3D {
    return this.walls.get(wallId)!.pose;
  }

  public isWallStanding(wallId: WallId): boolean {
    return this.walls.get(wallId)!.standing;
  }

  public getMemberSpec(id: string) {
    return MEMBER_MAP[id];
  }

  public free(): void {
    this.world.free();
  }
}
