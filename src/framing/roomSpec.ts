import type {
  CameraPreset,
  CornerId,
  FastenerSpec,
  Obb3D,
  Pose3D,
  Quat,
  SlabAnchorSpec,
  TimberMemberSpec,
  Vec3,
  WallId,
  WallSpec,
} from './types.ts';

/** Monolithic Concrete Workpad (Room Footprint + Adjacent Flat Assembly Apron + Bunk) */
export const SLAB_Y = 0.16;
export const SLAB_THICKNESS = 0.16;
export const WORKPAD_W = 11.6; // X: [-5.8, +5.8]
export const WORKPAD_D = 7.6; // Z: [-3.8, +3.8]
export const WORKPAD_CENTER: Vec3 = { x: 0.0, y: SLAB_Y / 2, z: 0.0 };

/** Room Footprint Zone on West half of workpad: 3.660 m (12 ft) × 3.050 m (10 ft) */
export const ROOM_CX = -1.95;
export const ROOM_CZ = 0.0;
export const ROOM_W = 3.66; // X exterior span (through-walls: x in [-3.78, -0.12])
export const ROOM_D = 3.05; // Z exterior span (z in [-1.525, +1.525])
export const WALL_H = 2.44; // 8 ft finished framing height above SLAB_Y
export const WALL_T = 0.089; // 3.5" nominal 2x4 depth
export const LUMBER_T = 0.038; // 1.5" nominal 2x4 thickness
export const SILL_SEAL_T = 0.006; // 6 mm closed-cell foam sill sealer
export const STUD_LEN = 2.32; // 6mm seal + 38mm BP + 2320mm stud + 2*38mm DTP = 2440mm exact!
export const HEADER_H = 0.184; // Double 2x8 structural header height (7.25")
export const BUTT_WALL_L = ROOM_D - 2 * WALL_T - 0.001; // 2.871 m exact butt fit between N & S walls

/** Flat Assembly Apron Zone on East half of workpad: 4.00 m × 2.80 m (1.14 m clear corridor from East Room Wall!) */
export const APRON_CX = 2.85;
export const APRON_BOTTOM_Z = 1.22; // Wall local v=0 lies along z = +1.22; top plate v=2.44 lies at z = -1.22!
export const APRON_W = 4.0;
export const APRON_D = 2.8;

/** JIS Timber Kitting Bunk along north-east edge of workpad (0.90 m north of North Apron Lane!) */
export const BUNK_CENTER: Vec3 = { x: 2.85, y: SLAB_Y + 0.06, z: -2.92 };
export const BUNK_SIZE: Vec3 = { x: 3.9, y: 0.12, z: 0.68 };

export const Q_IDENTITY: Quat = { x: 0, y: 0, z: 0, w: 1 };

export function quatFromAxisAngle(ax: number, ay: number, az: number, rad: number): Quat {
  const len = Math.hypot(ax, ay, az) || 1;
  const h = rad * 0.5;
  const s = Math.sin(h) / len;
  return { x: ax * s, y: ay * s, z: az * s, w: Math.cos(h) };
}

export function quatMul(a: Quat, b: Quat): Quat {
  return {
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
  };
}

export function quatConj(q: Quat): Quat {
  return { x: -q.x, y: -q.y, z: -q.z, w: q.w };
}

export function quatRotateVec(q: Quat, v: Vec3): Vec3 {
  const tx = 2 * (q.y * v.z - q.z * v.y);
  const ty = 2 * (q.z * v.x - q.x * v.z);
  const tz = 2 * (q.x * v.y - q.y * v.x);
  return {
    x: v.x + q.w * tx + (q.y * tz - q.z * ty),
    y: v.y + q.w * ty + (q.z * tx - q.x * tz),
    z: v.z + q.w * tz + (q.x * ty - q.y * tx),
  };
}

export function poseCompose(parent: Pose3D, local: Pose3D): Pose3D {
  const r = quatRotateVec(parent.quat, local.pos);
  return {
    pos: { x: parent.pos.x + r.x, y: parent.pos.y + r.y, z: parent.pos.z + r.z },
    quat: quatMul(parent.quat, local.quat),
  };
}

export function poseLocalToWorld(pose: Pose3D, localPt: Vec3): Vec3 {
  const r = quatRotateVec(pose.quat, localPt);
  return { x: pose.pos.x + r.x, y: pose.pos.y + r.y, z: pose.pos.z + r.z };
}

/** Flat-on-apron orientation: wall +u -> +X, wall +v -> -Z, wall +w -> +Y (exact right-handed!) */
export const Q_WALL_FLAT: Quat = quatFromAxisAngle(1, 0, 0, -Math.PI / 2);

/** Vertical Y positions of wall horizontal planes in wall-local v (meters above SLAB_Y) */
export const V_BP_CENTER = SILL_SEAL_T + LUMBER_T * 0.5; // 0.025
export const V_BP_TOP = SILL_SEAL_T + LUMBER_T; // 0.044
export const V_STUD_CENTER = V_BP_TOP + STUD_LEN * 0.5; // 1.204
export const V_TP1_BOTTOM = V_BP_TOP + STUD_LEN; // 2.364
export const V_TP1_CENTER = V_TP1_BOTTOM + LUMBER_T * 0.5; // 2.383
export const V_TP2_CENTER = V_TP1_BOTTOM + LUMBER_T * 1.5; // 2.421

/** Four walls forming the freestanding 3.66 m × 3.05 m × 2.44 m room frame */
export const WALL_SPECS: WallSpec[] = [
  {
    id: 'W1_NORTH',
    label: 'Wall 1 · North Solid Through-Wall (3.66 m)',
    shortLabel: 'W1 North (Solid)',
    lengthM: ROOM_W,
    heightM: WALL_H,
    isThroughWall: true,
    hasWindow: false,
    hasDoor: false,
    standingOrigin: { x: ROOM_CX, y: SLAB_Y, z: ROOM_CZ - ROOM_D / 2 + WALL_T / 2 },
    standingQuat: quatFromAxisAngle(0, 1, 0, Math.PI),
    apronOrigin: { x: APRON_CX, y: SLAB_Y + WALL_T / 2, z: APRON_BOTTOM_Z },
    apronQuat: Q_WALL_FLAT,
    comLocalU: 0.0,
    spreaderClampU: [-1.02, 1.02],
    coarseSetBasePos: { x: ROOM_CX, y: SLAB_Y, z: -3.55 },
    coarseSetBaseYaw: 0,
    fineBoltBasePos: { x: ROOM_CX, y: SLAB_Y, z: -0.78 },
    fineBoltBaseYaw: Math.PI,
  },
  {
    id: 'W2_WEST',
    label: 'Wall 2 · West Window Butt-Wall (2.87 m)',
    shortLabel: 'W2 West (Window)',
    lengthM: BUTT_WALL_L,
    heightM: WALL_H,
    isThroughWall: false,
    hasWindow: true,
    hasDoor: false,
    standingOrigin: { x: ROOM_CX - ROOM_W / 2 + WALL_T / 2, y: SLAB_Y, z: ROOM_CZ },
    standingQuat: quatFromAxisAngle(0, 1, 0, -Math.PI / 2),
    apronOrigin: { x: APRON_CX, y: SLAB_Y + WALL_T / 2, z: APRON_BOTTOM_Z },
    apronQuat: Q_WALL_FLAT,
    comLocalU: 0.0,
    spreaderClampU: [-1.01, 1.01],
    coarseSetBasePos: { x: ROOM_CX - ROOM_W / 2 - 2.05, y: SLAB_Y, z: 0.0 },
    coarseSetBaseYaw: Math.PI / 2,
    fineBoltBasePos: { x: ROOM_CX - 1.08, y: SLAB_Y, z: 0.0 },
    fineBoltBaseYaw: -Math.PI / 2,
    roughOpening: {
      kind: 'WINDOW',
      uMin: -0.535,
      uMax: 0.535,
      vMin: 0.98,
      vMax: 2.1,
    },
  },
  {
    id: 'W3_SOUTH',
    label: 'Wall 3 · South Door Through-Wall (3.66 m)',
    shortLabel: 'W3 South (Door)',
    lengthM: ROOM_W,
    heightM: WALL_H,
    isThroughWall: true,
    hasWindow: false,
    hasDoor: true,
    standingOrigin: { x: ROOM_CX, y: SLAB_Y, z: ROOM_CZ + ROOM_D / 2 - WALL_T / 2 },
    standingQuat: Q_IDENTITY,
    apronOrigin: { x: APRON_CX, y: SLAB_Y + WALL_T / 2, z: APRON_BOTTOM_Z },
    apronQuat: Q_WALL_FLAT,
    comLocalU: -0.18, // Shifted west because 0.97m door opening sits at u=+0.25m!
    spreaderClampU: [-1.02, 0.79], // Directly over full-height field stud & right door king stud!
    coarseSetBasePos: { x: ROOM_CX, y: SLAB_Y, z: 3.55 },
    coarseSetBaseYaw: Math.PI,
    fineBoltBasePos: { x: ROOM_CX, y: SLAB_Y, z: 0.78 },
    fineBoltBaseYaw: 0,
    roughOpening: {
      kind: 'DOOR',
      uMin: -0.235,
      uMax: 0.735,
      vMin: 0.0,
      vMax: 2.09,
    },
  },
  {
    id: 'W4_EAST',
    label: 'Wall 4 · East Solid Butt-Wall (2.87 m)',
    shortLabel: 'W4 East (Solid)',
    lengthM: BUTT_WALL_L,
    heightM: WALL_H,
    isThroughWall: false,
    hasWindow: false,
    hasDoor: false,
    standingOrigin: { x: ROOM_CX + ROOM_W / 2 - WALL_T / 2, y: SLAB_Y, z: ROOM_CZ },
    standingQuat: quatFromAxisAngle(0, 1, 0, Math.PI / 2),
    apronOrigin: { x: APRON_CX, y: SLAB_Y + WALL_T / 2, z: APRON_BOTTOM_Z },
    apronQuat: Q_WALL_FLAT,
    comLocalU: 0.0,
    spreaderClampU: [-1.01, 1.01],
    coarseSetBasePos: { x: ROOM_CX + ROOM_W / 2 + 2.05, y: SLAB_Y, z: 0.0 },
    coarseSetBaseYaw: -Math.PI / 2,
    fineBoltBasePos: { x: ROOM_CX + 1.08, y: SLAB_Y, z: 0.0 },
    fineBoltBaseYaw: Math.PI / 2,
  },
];

export const WALL_MAP: Record<WallId, WallSpec> = Object.fromEntries(
  WALL_SPECS.map((w) => [w.id, w]),
) as Record<WallId, WallSpec>;

/** Helper: convert a wall-local member into world space on the Flat Apron or Standing on the Room Slab */
export function memberPoseForWall(
  wall: WallSpec,
  member: TimberMemberSpec,
  where: 'APRON' | 'STANDING',
  wallPoseOverride?: Pose3D,
): Pose3D {
  const base: Pose3D =
    wallPoseOverride ??
    (where === 'APRON'
      ? { pos: wall.apronOrigin, quat: wall.apronQuat }
      : { pos: wall.standingOrigin, quat: wall.standingQuat });
  return poseCompose(base, { pos: member.wallLocalPos, quat: member.wallLocalQuat });
}

/** Generate complete member-by-member timber + steel BOM across all 4 walls */
function buildAllMembersAndFasteners(): {
  members: TimberMemberSpec[];
  fasteners: FastenerSpec[];
  anchors: SlabAnchorSpec[];
} {
  const members: TimberMemberSpec[] = [];
  const fasteners: FastenerSpec[] = [];
  const anchors: SlabAnchorSpec[] = [];

  let tagSeq = 201;
  let fSeq = 1;
  let bunkSlot = 0;

  const makeBunkPose = (lenU: number, isHeavyPlate: boolean): Pose3D => {
    const col = bunkSlot % 4;
    const layer = Math.floor(bunkSlot / 4);
    bunkSlot++;
    const bx = BUNK_CENTER.x + (isHeavyPlate ? 0 : (col - 1.5) * 0.42);
    const bz = BUNK_CENTER.z + (isHeavyPlate ? -0.18 : 0.14);
    const by = SLAB_Y + 0.14 + Math.min(layer, 10) * 0.022 + (lenU > 3 ? 0.02 : 0);
    return {
      pos: { x: bx, y: by, z: bz },
      quat: Q_WALL_FLAT,
    };
  };

  const addMember = (
    wallId: WallId,
    id: string,
    label: string,
    role: TimberMemberSpec['role'],
    size: Vec3,
    wallLocalPos: Vec3,
    opts?: {
      wallLocalQuat?: Quat;
      handledBy?: 'COARSE' | 'FINE';
      pressureTreated?: boolean;
      isSteel?: boolean;
      requiresAngleDriver?: boolean;
      massKg?: number;
    },
  ) => {
    const vol = size.x * size.y * size.z;
    const density = opts?.isSteel ? 7850 : opts?.pressureTreated ? 610 : 540;
    const massKg = opts?.massKg ?? Number(Math.max(0.4, vol * density).toFixed(2));
    const isHeavy =
      opts?.handledBy ??
      (role === 'BOTTOM_PLATE' ||
      role === 'TOP_PLATE_LOWER' ||
      role === 'TOP_PLATE_UPPER' ||
      role === 'HEADER'
        ? 'COARSE'
        : 'FINE');
    members.push({
      id,
      wallId,
      label,
      role,
      size,
      wallLocalPos,
      wallLocalQuat: opts?.wallLocalQuat ?? Q_IDENTITY,
      bunkPose: makeBunkPose(size.x, isHeavy === 'COARSE'),
      massKg,
      aprilTagId: tagSeq++,
      handledBy: isHeavy,
      pressureTreated: Boolean(opts?.pressureTreated),
      isSteel: Boolean(opts?.isSteel),
      requiresAngleDriver: Boolean(opts?.requiresAngleDriver),
    });
  };

  const addSdws = (
    wallId: WallId,
    memberId: string,
    kind: FastenerSpec['kind'],
    label: string,
    wallLocalPos: Vec3,
    wallLocalAxis: Vec3,
    tool: FastenerSpec['requiredTool'] = 'SDWS_FRAMING_DRIVER',
    extra?: { cornerId?: CornerId; anchorId?: string; torque?: number; len?: number; rad?: number },
  ) => {
    fasteners.push({
      id: `F${String(fSeq++).padStart(3, '0')}`,
      wallId,
      memberId,
      kind,
      label,
      wallLocalPos,
      wallLocalAxis,
      requiredTool: tool,
      targetTorqueNm: extra?.torque ?? (kind === 'SLAB_ANCHOR' ? 55 : 15.5),
      lengthM: extra?.len ?? (kind === 'SLAB_ANCHOR' ? 0.14 : 0.089),
      radiusM: extra?.rad ?? (kind === 'SLAB_ANCHOR' ? 0.0075 : 0.0045),
      cornerId: extra?.cornerId,
      anchorId: extra?.anchorId,
    });
  };

  const addStudPairFasteners = (
    wallId: WallId,
    studId: string,
    u: number,
    vBottom: number,
    vTop: number,
    tool: FastenerSpec['requiredTool'] = 'SDWS_FRAMING_DRIVER',
  ) => {
    // Bottom end-screw driven through sole plate upward into stud end grain (+v)
    addSdws(
      wallId,
      studId,
      tool === 'ANGLE_STUD_DRIVER' ? 'SDWS_OPENING' : 'SDWS_STUD',
      `${studId} bottom plate end-screw`,
      { x: u, y: Math.max(SILL_SEAL_T, vBottom - LUMBER_T), z: 0 },
      { x: 0, y: 1, z: 0 },
      tool,
    );
    // Top end-screw driven through lower top plate downward into stud end grain (-v)
    addSdws(
      wallId,
      studId,
      tool === 'ANGLE_STUD_DRIVER' ? 'SDWS_OPENING' : 'SDWS_STUD',
      `${studId} top plate end-screw`,
      { x: u, y: Math.min(V_TP1_BOTTOM + LUMBER_T, vTop + LUMBER_T), z: 0 },
      { x: 0, y: -1, z: 0 },
      tool,
    );
  };

  const addLibStrap = (wallId: WallId, u0: number, v0: number, u1: number, v1: number) => {
    const du = u1 - u0;
    const dv = v1 - v0;
    const len = Math.hypot(du, dv);
    const angle = Math.atan2(dv, du);
    const id = `${wallId.toLowerCase()}_lib_strap`;
    addMember(
      wallId,
      id,
      `${wallId} Flush Steel Method LIB Diagonal Strap`,
      'LIB_STRAP',
      { x: len, y: 0.044, z: 0.004 },
      { x: (u0 + u1) * 0.5, y: (v0 + v1) * 0.5, z: WALL_T * 0.5 + 0.0025 },
      {
        wallLocalQuat: quatFromAxisAngle(0, 0, 1, angle),
        handledBy: 'FINE',
        isSteel: true,
        massKg: 2.6,
      },
    );
    // Representative structural strap screws at lower, mid, and upper ends
    for (const [idx, frac] of [
      [1, 0.08],
      [2, 0.5],
      [3, 0.92],
    ] as const) {
      addSdws(
        wallId,
        id,
        'SDWS_LIB',
        `${wallId} LIB strap screw #${idx}`,
        { x: u0 + du * frac, y: v0 + dv * frac, z: WALL_T * 0.5 + 0.004 },
        { x: 0, y: 0, z: -1 },
        'SDWS_FRAMING_DRIVER',
        { torque: 10.5, len: 0.042, rad: 0.004 },
      );
    }
  };

  const addKickerBraces = (wallId: WallId, uPositions: [number, number]) => {
    // Compact 68° adjustable steel turnbuckle wall shore on INTERIOR (-w) side from slab (v=0.05, w=-0.49) to stud (v=1.15, w=-0.05)
    const dw = 0.44;
    const dv = 1.10;
    const len = Math.hypot(dw, dv);
    const pitch = Math.atan2(dv, dw); // tilt from -w upward toward wall (+w)
    uPositions.forEach((u, i) => {
      const id = `${wallId.toLowerCase()}_kicker_${i + 1}`;
      addMember(
        wallId,
        id,
        `${wallId} Temporary 68° Adjustable Kicker Brace #${i + 1}`,
        'KICKER_BRACE',
        { x: 0.042, y: 0.042, z: len },
        { x: u, y: 0.05 + dv * 0.5, z: -(0.05 + dw * 0.5) },
        {
          wallLocalQuat: quatFromAxisAngle(1, 0, 0, -pitch),
          handledBy: 'FINE',
          isSteel: true,
          massKg: 4.8,
        },
      );
    });
  };

  const registerSlabAnchors = (wall: WallSpec, uCoords: number[]) => {
    uCoords.forEach((u, i) => {
      const aid = `${wall.id.toLowerCase()}_anchor_${i + 1}`;
      const worldPos = poseLocalToWorld(
        { pos: wall.standingOrigin, quat: wall.standingQuat },
        { x: u, y: V_BP_TOP, z: 0 },
      );
      anchors.push({
        id: aid,
        wallId: wall.id,
        label: `${wall.shortLabel} 1/2" Concrete Screw Anchor #${i + 1}`,
        wallLocalU: u,
        worldPos,
        targetTorqueNm: 55,
      });
      addSdws(
        wall.id,
        `${wall.id.toLowerCase()}_bp${wall.hasDoor ? (u < 0 ? '_l' : '_r') : ''}`,
        'SLAB_ANCHOR',
        `${wall.id} 1/2" Titen HD Slab Anchor #${i + 1}`,
        { x: u, y: V_BP_TOP + 0.004, z: 0 },
        { x: 0, y: -1, z: 0 },
        'ANCHOR_DRILL_DRIVER',
        { anchorId: aid, torque: 55, len: 0.145, rad: 0.0075 },
      );
    });
  };

  // =========================================================================
  // WALL 1: NORTH SOLID THROUGH-WALL (3.660 m)
  // =========================================================================
  const w1 = WALL_MAP.W1_NORTH;
  addMember('W1_NORTH', 'w1_bp', 'W1 PT Bottom Sole Plate', 'BOTTOM_PLATE', { x: ROOM_W, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_BP_CENTER, z: 0 }, { pressureTreated: true });
  addMember('W1_NORTH', 'w1_tp1', 'W1 Lower Top Plate', 'TOP_PLATE_LOWER', { x: ROOM_W, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_TP1_CENTER, z: 0 });
  addMember('W1_NORTH', 'w1_tp2', 'W1 Double Top Plate (Recessed Ends)', 'TOP_PLATE_UPPER', { x: ROOM_W - 2 * WALL_T, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_TP2_CENTER, z: 0 });

  const w1Studs: { id: string; u: number; role: TimberMemberSpec['role']; flatBacker?: boolean }[] = [
    { id: 'w1_stud_end_l', u: -1.811, role: 'END_STUD' },
    { id: 'w1_corner_back_l', u: -1.747, role: 'CORNER_BACKER', flatBacker: true },
    { id: 'w1_stud_1', u: -1.424, role: 'FIELD_STUD' },
    { id: 'w1_stud_2', u: -1.018, role: 'FIELD_STUD' },
    { id: 'w1_stud_3', u: -0.612, role: 'FIELD_STUD' },
    { id: 'w1_stud_4', u: -0.206, role: 'FIELD_STUD' },
    { id: 'w1_stud_5', u: 0.2, role: 'FIELD_STUD' },
    { id: 'w1_stud_6', u: 0.606, role: 'FIELD_STUD' },
    { id: 'w1_stud_7', u: 1.012, role: 'FIELD_STUD' },
    { id: 'w1_stud_8', u: 1.418, role: 'FIELD_STUD' },
    { id: 'w1_corner_back_r', u: 1.747, role: 'CORNER_BACKER', flatBacker: true },
    { id: 'w1_stud_end_r', u: 1.811, role: 'END_STUD' },
  ];
  for (const s of w1Studs) {
    if (s.flatBacker) {
      // California corner flat backing stud (89mm along u, 38mm along w, flush to interior -w face!)
      addMember(
        'W1_NORTH',
        s.id,
        `W1 California Corner Backer (${s.u < 0 ? 'NE' : 'NW'})`,
        s.role,
        { x: WALL_T, y: STUD_LEN, z: LUMBER_T },
        { x: s.u, y: V_STUD_CENTER, z: -WALL_T * 0.5 + LUMBER_T * 0.5 },
      );
    } else {
      addMember('W1_NORTH', s.id, `W1 Stud @ u=${s.u.toFixed(2)}m`, s.role, { x: LUMBER_T, y: STUD_LEN, z: WALL_T }, { x: s.u, y: V_STUD_CENTER, z: 0 });
    }
    addStudPairFasteners('W1_NORTH', s.id, s.u, V_BP_TOP, V_TP1_BOTTOM);
  }
  addLibStrap('W1_NORTH', -1.424, V_BP_CENTER, 0.606, V_TP1_CENTER);
  registerSlabAnchors(w1, [-1.56, 0.0, 1.56]);
  addKickerBraces('W1_NORTH', [-0.612, 0.606]);

  // =========================================================================
  // WALL 2: WEST WINDOW BUTT-WALL (2.871 m, Window RO 1.07 × 1.12 m)
  // =========================================================================
  const w2 = WALL_MAP.W2_WEST;
  addMember('W2_WEST', 'w2_bp', 'W2 PT Bottom Sole Plate', 'BOTTOM_PLATE', { x: BUTT_WALL_L, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_BP_CENTER, z: 0 }, { pressureTreated: true });
  addMember('W2_WEST', 'w2_tp1', 'W2 Lower Top Plate', 'TOP_PLATE_LOWER', { x: BUTT_WALL_L, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_TP1_CENTER, z: 0 });
  addMember('W2_WEST', 'w2_tp2', 'W2 Cantilevered Double Top Plate (Corner Laps)', 'TOP_PLATE_UPPER', { x: ROOM_D, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_TP2_CENTER, z: 0 });

  const w2FullStuds: { id: string; u: number; role: TimberMemberSpec['role'] }[] = [
    { id: 'w2_stud_end_l', u: -1.416, role: 'END_STUD' },
    { id: 'w2_stud_1', u: -1.01, role: 'FIELD_STUD' },
    { id: 'w2_king_l', u: -0.592, role: 'KING_STUD' },
    { id: 'w2_king_r', u: 0.592, role: 'KING_STUD' },
    { id: 'w2_stud_2', u: 1.01, role: 'FIELD_STUD' },
    { id: 'w2_stud_end_r', u: 1.416, role: 'END_STUD' },
  ];
  for (const s of w2FullStuds) {
    addMember('W2_WEST', s.id, `W2 ${s.role} @ u=${s.u.toFixed(2)}m`, s.role, { x: LUMBER_T, y: STUD_LEN, z: WALL_T }, { x: s.u, y: V_STUD_CENTER, z: 0 });
    addStudPairFasteners('W2_WEST', s.id, s.u, V_BP_TOP, V_TP1_BOTTOM);
  }
  // Window Jack studs supporting doubled 2x8 header at v = 2.100
  const w2JackLen = 2.1 - V_BP_TOP; // 2.056 m
  for (const [id, u] of [
    ['w2_jack_l', -0.554],
    ['w2_jack_r', 0.554],
  ] as const) {
    addMember('W2_WEST', id, `W2 Window Jack Stud (${u < 0 ? 'N' : 'S'})`, 'JACK_STUD', { x: LUMBER_T, y: w2JackLen, z: WALL_T }, { x: u, y: V_BP_TOP + w2JackLen * 0.5, z: 0 });
    addSdws('W2_WEST', id, 'SDWS_OPENING', `${id} → king stud tie`, { x: u, y: 0.68, z: 0 }, { x: u < 0 ? -1 : 1, y: 0, z: 0 });
  }
  // Doubled 2x8 Window Header bearing squarely on jack studs (v in [2.100, 2.284])
  addMember('W2_WEST', 'w2_header', 'W2 Doubled 2×8 Window Header (1.15 m)', 'HEADER', { x: 1.146, y: HEADER_H, z: WALL_T }, { x: 0, y: 2.1 + HEADER_H * 0.5, z: 0 }, { massKg: 11.4 });
  addSdws('W2_WEST', 'w2_header', 'SDWS_OPENING', 'W2 header → left king stud', { x: -0.611, y: 2.192, z: 0 }, { x: 1, y: 0, z: 0 });
  addSdws('W2_WEST', 'w2_header', 'SDWS_OPENING', 'W2 header → right king stud', { x: 0.611, y: 2.192, z: 0 }, { x: -1, y: 0, z: 0 });

  // Doubled 2x4 Rough Sill (v in [0.904, 0.980])
  addMember('W2_WEST', 'w2_sill', 'W2 Doubled 2×4 Window Rough Sill (1.07 m)', 'ROUGH_SILL', { x: 1.069, y: LUMBER_T * 2, z: WALL_T }, { x: 0, y: 0.98 - LUMBER_T, z: 0 });
  addSdws('W2_WEST', 'w2_sill', 'SDWS_OPENING', 'W2 rough sill → left jack', { x: -0.573, y: 0.942, z: 0 }, { x: 1, y: 0, z: 0 });
  addSdws('W2_WEST', 'w2_sill', 'SDWS_OPENING', 'W2 rough sill → right jack', { x: 0.573, y: 0.942, z: 0 }, { x: -1, y: 0, z: 0 });

  // Upper & Lower Cripples (Lower cripples use 90° ANGLE_STUD_DRIVER under the rough sill!)
  const w2UpCripLen = V_TP1_BOTTOM - (2.1 + HEADER_H); // 0.080 m
  for (const [id, u] of [
    ['w2_crip_u1', -0.2],
    ['w2_crip_u2', 0.2],
  ] as const) {
    addMember('W2_WEST', id, `W2 Upper Window Cripple @ u=${u}`, 'UPPER_CRIPPLE', { x: LUMBER_T, y: w2UpCripLen, z: WALL_T }, { x: u, y: 2.1 + HEADER_H + w2UpCripLen * 0.5, z: 0 });
    addSdws('W2_WEST', id, 'SDWS_OPENING', `${id} top plate screw`, { x: u, y: V_TP1_BOTTOM + LUMBER_T, z: 0 }, { x: 0, y: -1, z: 0 });
  }
  const w2LowCripLen = 0.904 - V_BP_TOP; // 0.860 m
  for (const [id, u] of [
    ['w2_crip_l1', -0.2],
    ['w2_crip_l2', 0.2],
  ] as const) {
    addMember('W2_WEST', id, `W2 Lower Window Cripple @ u=${u}`, 'LOWER_CRIPPLE', { x: LUMBER_T, y: w2LowCripLen, z: WALL_T }, { x: u, y: V_BP_TOP + w2LowCripLen * 0.5, z: 0 }, { requiresAngleDriver: true });
    addStudPairFasteners('W2_WEST', id, u, V_BP_TOP, 0.904, 'ANGLE_STUD_DRIVER');
  }
  addLibStrap('W2_WEST', 0.592, V_BP_CENTER, 1.416, V_TP1_CENTER);
  registerSlabAnchors(w2, [-1.16, 0.0, 1.16]);
  addKickerBraces('W2_WEST', [-0.592, 0.592]);

  // =========================================================================
  // WALL 3: SOUTH DOOR THROUGH-WALL (3.660 m, Door RO 0.97 × 2.09 m @ u=+0.25)
  // =========================================================================
  const w3 = WALL_MAP.W3_SOUTH;
  // Split PT bottom plates bridged by bolted removable steel threshold tie-bar!
  addMember('W3_SOUTH', 'w3_bp_l', 'W3 PT Bottom Sole Plate Left (1.60 m)', 'BOTTOM_PLATE', { x: 1.595, y: LUMBER_T, z: WALL_T }, { x: -1.83 + 1.595 * 0.5, y: V_BP_CENTER, z: 0 }, { pressureTreated: true });
  addMember('W3_SOUTH', 'w3_bp_r', 'W3 PT Bottom Sole Plate Right (1.10 m)', 'BOTTOM_PLATE', { x: 1.095, y: LUMBER_T, z: WALL_T }, { x: 0.735 + 1.095 * 0.5, y: V_BP_CENTER, z: 0 }, { pressureTreated: true });
  addMember(
    'W3_SOUTH',
    'w3_thresh_bar',
    'W3 Removable Steel Threshold Tie-Bar (Continuous Base Trick)',
    'THRESHOLD_BAR',
    { x: 1.15, y: 0.022, z: WALL_T },
    { x: 0.25, y: V_BP_TOP + 0.011, z: 0 },
    { handledBy: 'FINE', isSteel: true, massKg: 6.2 },
  );
  addSdws('W3_SOUTH', 'w3_thresh_bar', 'TIE_BAR_BOLT', 'W3 threshold tie-bar left clamp bolt', { x: -0.29, y: V_BP_TOP + 0.022, z: 0 }, { x: 0, y: -1, z: 0 });
  addSdws('W3_SOUTH', 'w3_thresh_bar', 'TIE_BAR_BOLT', 'W3 threshold tie-bar right clamp bolt', { x: 0.79, y: V_BP_TOP + 0.022, z: 0 }, { x: 0, y: -1, z: 0 });

  addMember('W3_SOUTH', 'w3_tp1', 'W3 Lower Top Plate', 'TOP_PLATE_LOWER', { x: ROOM_W, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_TP1_CENTER, z: 0 });
  addMember('W3_SOUTH', 'w3_tp2', 'W3 Double Top Plate (Recessed Ends)', 'TOP_PLATE_UPPER', { x: ROOM_W - 2 * WALL_T, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_TP2_CENTER, z: 0 });

  const w3FullStuds: { id: string; u: number; role: TimberMemberSpec['role']; flatBacker?: boolean }[] = [
    { id: 'w3_stud_end_l', u: -1.811, role: 'END_STUD' },
    { id: 'w3_corner_back_l', u: -1.747, role: 'CORNER_BACKER', flatBacker: true },
    { id: 'w3_stud_1', u: -1.424, role: 'FIELD_STUD' },
    { id: 'w3_stud_2', u: -1.018, role: 'FIELD_STUD' },
    { id: 'w3_stud_3', u: -0.612, role: 'FIELD_STUD' },
    { id: 'w3_king_l', u: -0.292, role: 'KING_STUD' },
    { id: 'w3_king_r', u: 0.792, role: 'KING_STUD' },
    { id: 'w3_stud_4', u: 1.22, role: 'FIELD_STUD' },
    { id: 'w3_corner_back_r', u: 1.747, role: 'CORNER_BACKER', flatBacker: true },
    { id: 'w3_stud_end_r', u: 1.811, role: 'END_STUD' },
  ];
  for (const s of w3FullStuds) {
    if (s.flatBacker) {
      addMember(
        'W3_SOUTH',
        s.id,
        `W3 California Corner Backer (${s.u < 0 ? 'SW' : 'SE'})`,
        s.role,
        { x: WALL_T, y: STUD_LEN, z: LUMBER_T },
        { x: s.u, y: V_STUD_CENTER, z: -WALL_T * 0.5 + LUMBER_T * 0.5 },
      );
    } else {
      addMember('W3_SOUTH', s.id, `W3 ${s.role} @ u=${s.u.toFixed(2)}m`, s.role, { x: LUMBER_T, y: STUD_LEN, z: WALL_T }, { x: s.u, y: V_STUD_CENTER, z: 0 });
    }
    addStudPairFasteners('W3_SOUTH', s.id, s.u, V_BP_TOP, V_TP1_BOTTOM);
  }
  const w3JackLen = 2.09 - V_BP_TOP; // 2.046 m
  for (const [id, u] of [
    ['w3_jack_l', -0.254],
    ['w3_jack_r', 0.754],
  ] as const) {
    addMember('W3_SOUTH', id, `W3 Door Jack Stud (${u < 0 ? 'W' : 'E'})`, 'JACK_STUD', { x: LUMBER_T, y: w3JackLen, z: WALL_T }, { x: u, y: V_BP_TOP + w3JackLen * 0.5, z: 0 });
    addSdws('W3_SOUTH', id, 'SDWS_OPENING', `${id} → king stud tie`, { x: u, y: 0.68, z: 0 }, { x: u < 0 ? -1 : 1, y: 0, z: 0 });
  }
  addMember('W3_SOUTH', 'w3_header', 'W3 Doubled 2×8 Door Header (1.05 m)', 'HEADER', { x: 1.046, y: HEADER_H, z: WALL_T }, { x: 0.25, y: 2.09 + HEADER_H * 0.5, z: 0 }, { massKg: 10.6 });
  addSdws('W3_SOUTH', 'w3_header', 'SDWS_OPENING', 'W3 door header → left king', { x: -0.311, y: 2.182, z: 0 }, { x: 1, y: 0, z: 0 });
  addSdws('W3_SOUTH', 'w3_header', 'SDWS_OPENING', 'W3 door header → right king', { x: 0.811, y: 2.182, z: 0 }, { x: -1, y: 0, z: 0 });

  const w3UpCripLen = V_TP1_BOTTOM - (2.09 + HEADER_H); // 0.090 m
  for (const [id, u] of [
    ['w3_crip_u1', 0.05],
    ['w3_crip_u2', 0.45],
  ] as const) {
    addMember('W3_SOUTH', id, `W3 Upper Door Cripple @ u=${u}`, 'UPPER_CRIPPLE', { x: LUMBER_T, y: w3UpCripLen, z: WALL_T }, { x: u, y: 2.09 + HEADER_H + w3UpCripLen * 0.5, z: 0 });
    addSdws('W3_SOUTH', id, 'SDWS_OPENING', `${id} top plate screw`, { x: u, y: V_TP1_BOTTOM + LUMBER_T, z: 0 }, { x: 0, y: -1, z: 0 });
  }
  addLibStrap('W3_SOUTH', -1.811, V_BP_CENTER, -0.292, V_TP1_CENTER);
  // 4 concrete slab anchors (2 on each plate segment flanking the doorway — IRC R403.1.6!)
  registerSlabAnchors(w3, [-1.56, -0.46, 0.96, 1.56]);
  addKickerBraces('W3_SOUTH', [-0.612, 0.792]);

  // =========================================================================
  // WALL 4: EAST SOLID BUTT-WALL (2.871 m)
  // =========================================================================
  const w4 = WALL_MAP.W4_EAST;
  addMember('W4_EAST', 'w4_bp', 'W4 PT Bottom Sole Plate', 'BOTTOM_PLATE', { x: BUTT_WALL_L, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_BP_CENTER, z: 0 }, { pressureTreated: true });
  addMember('W4_EAST', 'w4_tp1', 'W4 Lower Top Plate', 'TOP_PLATE_LOWER', { x: BUTT_WALL_L, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_TP1_CENTER, z: 0 });
  addMember('W4_EAST', 'w4_tp2', 'W4 Cantilevered Double Top Plate (Corner Laps)', 'TOP_PLATE_UPPER', { x: ROOM_D, y: LUMBER_T, z: WALL_T }, { x: 0, y: V_TP2_CENTER, z: 0 });

  const w4Studs: { id: string; u: number; role: TimberMemberSpec['role'] }[] = [
    { id: 'w4_stud_end_l', u: -1.416, role: 'END_STUD' },
    { id: 'w4_stud_1', u: -1.01, role: 'FIELD_STUD' },
    { id: 'w4_stud_2', u: -0.604, role: 'FIELD_STUD' },
    { id: 'w4_stud_3', u: -0.198, role: 'FIELD_STUD' },
    { id: 'w4_stud_4', u: 0.208, role: 'FIELD_STUD' },
    { id: 'w4_stud_5', u: 0.614, role: 'FIELD_STUD' },
    { id: 'w4_stud_6', u: 1.02, role: 'FIELD_STUD' },
    { id: 'w4_stud_end_r', u: 1.416, role: 'END_STUD' },
  ];
  for (const s of w4Studs) {
    addMember('W4_EAST', s.id, `W4 Stud @ u=${s.u.toFixed(2)}m`, s.role, { x: LUMBER_T, y: STUD_LEN, z: WALL_T }, { x: s.u, y: V_STUD_CENTER, z: 0 });
    addStudPairFasteners('W4_EAST', s.id, s.u, V_BP_TOP, V_TP1_BOTTOM);
  }
  addLibStrap('W4_EAST', -1.01, V_BP_CENTER, 1.02, V_TP1_CENTER);
  registerSlabAnchors(w4, [-1.16, 0.0, 1.16]);
  addKickerBraces('W4_EAST', [-0.198, 0.208]);

  // =========================================================================
  // INTER-WALL TIE-IN FASTENERS (4 California Corners + 4 Double Top Plate Laps)
  // =========================================================================
  const corners: {
    id: CornerId;
    buttWall: WallId;
    buttEndU: number;
    buttEndStudId: string;
    lapU: number;
  }[] = [
    { id: 'NW', buttWall: 'W2_WEST', buttEndU: -1.416, buttEndStudId: 'w2_stud_end_l', lapU: -1.48 },
    { id: 'SW', buttWall: 'W2_WEST', buttEndU: 1.416, buttEndStudId: 'w2_stud_end_r', lapU: 1.48 },
    { id: 'SE', buttWall: 'W4_EAST', buttEndU: -1.416, buttEndStudId: 'w4_stud_end_l', lapU: -1.48 },
    { id: 'NE', buttWall: 'W4_EAST', buttEndU: 1.416, buttEndStudId: 'w4_stud_end_r', lapU: 1.48 },
  ];
  for (const c of corners) {
    // 3 vertical California corner structural screws (low, mid, high — representing 16" OC continuous tie)
    for (const [idx, v] of [
      [1, 0.55],
      [2, 1.32],
      [3, 2.08],
    ] as const) {
      addSdws(
        c.buttWall,
        c.buttEndStudId,
        'CORNER_SCREW',
        `${c.id} California Corner SDWS #${idx}`,
        { x: c.buttEndU, y: v, z: 0 },
        { x: c.buttEndU < 0 ? -1 : 1, y: 0, z: 0 },
        'ANGLE_STUD_DRIVER',
        { cornerId: c.id, torque: 17.5 },
      );
    }
    // 2 vertical Double Top Plate Lap screws down through cantilevered upper cap into perpendicular lower plate
    for (const [idx, wOff] of [
      [1, -0.02],
      [2, 0.02],
    ] as const) {
      addSdws(
        c.buttWall,
        `${c.buttWall.toLowerCase()}_tp2`,
        'TOP_PLATE_LAP',
        `${c.id} Double Top Plate Corner Lap #${idx}`,
        { x: c.lapU, y: WALL_H, z: wOff },
        { x: 0, y: -1, z: 0 },
        'SDWS_FRAMING_DRIVER',
        { cornerId: c.id, torque: 18.0 },
      );
    }
  }

  return { members, fasteners, anchors };
}

const BUILT = buildAllMembersAndFasteners();

export const TIMBER_MEMBERS: TimberMemberSpec[] = BUILT.members;
export const FRAMING_FASTENERS: FastenerSpec[] = BUILT.fasteners;
export const SLAB_ANCHORS: SlabAnchorSpec[] = BUILT.anchors;

export const MEMBER_MAP: Record<string, TimberMemberSpec> = Object.fromEntries(
  TIMBER_MEMBERS.map((m) => [m.id, m]),
);

export const FASTENER_MAP: Record<string, FastenerSpec> = Object.fromEntries(
  FRAMING_FASTENERS.map((f) => [f.id, f]),
);

export function getMembersForWall(wallId: WallId): TimberMemberSpec[] {
  return TIMBER_MEMBERS.filter((m) => m.wallId === wallId);
}

export function getWallTotalMassKg(wallId: WallId): number {
  return Number(
    TIMBER_MEMBERS.filter((m) => m.wallId === wallId && m.role !== 'KICKER_BRACE')
      .reduce((acc, m) => acc + m.massKg, 0)
      .toFixed(1),
  );
}

/** Static workpad & bunk obstacles checked by dual-robot collision guard */
export const STATIC_WORLD_OBBS: Obb3D[] = [
  {
    id: 'concrete_workpad',
    owner: 'WORLD',
    center: { ...WORKPAD_CENTER },
    halfExtents: { x: WORKPAD_W / 2, y: SLAB_THICKNESS / 2, z: WORKPAD_D / 2 },
    quat: Q_IDENTITY,
  },
  {
    id: 'timber_kitting_bunk',
    owner: 'WORLD',
    center: { ...BUNK_CENTER },
    halfExtents: { x: BUNK_SIZE.x / 2, y: BUNK_SIZE.y / 2, z: BUNK_SIZE.z / 2 },
    quat: Q_IDENTITY,
  },
];

/** Exact 4 interior/exterior standing room corner coordinates (world XZ at mid-height) */
export const ROOM_CORNERS: Record<CornerId, Vec3> = {
  NW: { x: ROOM_CX - ROOM_W / 2 + WALL_T / 2, y: SLAB_Y + WALL_H * 0.5, z: ROOM_CZ - ROOM_D / 2 + WALL_T / 2 },
  SW: { x: ROOM_CX - ROOM_W / 2 + WALL_T / 2, y: SLAB_Y + WALL_H * 0.5, z: ROOM_CZ + ROOM_D / 2 - WALL_T / 2 },
  SE: { x: ROOM_CX + ROOM_W / 2 - WALL_T / 2, y: SLAB_Y + WALL_H * 0.5, z: ROOM_CZ + ROOM_D / 2 - WALL_T / 2 },
  NE: { x: ROOM_CX + ROOM_W / 2 - WALL_T / 2, y: SLAB_Y + WALL_H * 0.5, z: ROOM_CZ - ROOM_D / 2 + WALL_T / 2 },
};

/** 7 curated camera presets covering the entire dual-robot framing workflow */
export const FRAMING_CAMERA_PRESETS: CameraPreset[] = [
  {
    id: 'HERO',
    label: 'Hero Site',
    pos: { x: 2.8, y: 8.8, z: 16.0 },
    target: { x: 1.25, y: 0.9, z: -0.9 },
  },
  {
    id: 'APRON',
    label: 'Flat Apron',
    pos: { x: 5.1, y: 3.4, z: 3.9 },
    target: { x: 2.35, y: 0.55, z: 0.15 },
  },
  {
    id: 'TILTUP',
    label: 'Tilt-Up Lift',
    pos: { x: 1.8, y: 3.8, z: 5.8 },
    target: { x: -0.6, y: 1.55, z: 0.0 },
  },
  {
    id: 'ANCHOR',
    label: 'Slab Bolting',
    pos: { x: -0.2, y: 1.85, z: 2.55 },
    target: { x: -1.75, y: 0.55, z: -0.75 },
  },
  {
    id: 'OPENINGS',
    label: 'Window & Door',
    pos: { x: -4.9, y: 2.55, z: 4.15 },
    target: { x: -2.0, y: 1.35, z: 0.55 },
  },
  {
    id: 'CORNERS',
    label: 'Corner Tie-In',
    pos: { x: 1.45, y: 3.15, z: -3.2 },
    target: { x: -1.75, y: 1.95, z: -0.55 },
  },
  {
    id: 'PROOF',
    label: '600 N Proof Test',
    pos: { x: 3.6, y: 2.85, z: -4.35 },
    target: { x: -1.05, y: 1.75, z: -0.65 },
  },
];
