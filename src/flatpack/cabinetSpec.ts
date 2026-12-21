import type {
  BracketSpec,
  CameraPreset,
  Obb3D,
  PanelId,
  PanelSpec,
  Pose3D,
  Quat,
  ScrewId,
  ScrewSpec,
  ToolbeltSlotSpec,
  Vec3,
} from './types.ts';

export const BENCH_Y = 0.85;
export const BENCH_THICKNESS = 0.05;
export const BENCH_WIDTH = 2.32;
export const BENCH_DEPTH = 0.88;
export const BENCH_CENTER: Vec3 = { x: 0, y: BENCH_Y - BENCH_THICKNESS / 2, z: 0.06 };

/**
 * Raised CNC-anodized assembly datum platen (40mm tall, 440mm wide — narrower than the 560mm cabinet
 * so the left/right gables overhang cleanly and the 52mm-diameter inline nutrunner clears the workbench
 * by > 24mm when driving horizontal bottom-edge screws!).
 */
export const PLATEN_HEIGHT = 0.04;
export const PLATEN_WIDTH = 0.44;
export const PLATEN_DEPTH = 0.28;
export const ASSEMBLY_Y = BENCH_Y + PLATEN_HEIGHT; // 0.890 m

/** Bimanual torso geometry behind workbench (robot faces +Z, 600mm workspace corridor behind cabinet!) */
export const TORSO_BASE_POS: Vec3 = { x: 0, y: 0, z: -0.68 };
export const LEFT_SHOULDER_POS: Vec3 = { x: -0.26, y: 1.44, z: -0.60 };
export const RIGHT_SHOULDER_POS: Vec3 = { x: 0.26, y: 1.44, z: -0.60 };

/** 7-DOF SRS industrial torso arm link lengths (UR10e / 1.20m reach class) */
export const ARM_L_UPPER = 0.62;
export const ARM_L_FORE = 0.58;
export const ARM_L_WRIST = 0.08;

/** Cabinet finished assembly origin (bottom resting cleanly on platen at ASSEMBLY_Y = 0.890) */
export const CAB_CENTER_X = 0.0;
export const CAB_CENTER_Z = 0.14;
export const PANEL_T = 0.02;
export const BACK_T = 0.012;
export const CAB_INNER_W = 0.518; // 1 mm clearance per side inside gables at ±0.260
export const CAB_H = 0.44;
export const CAB_D = 0.30;

export const PLATEN_CENTER: Vec3 = {
  x: CAB_CENTER_X,
  y: BENCH_Y + PLATEN_HEIGHT / 2,
  z: CAB_CENTER_Z,
};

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

export function quatConj(q: Quat): Quat {
  return { x: -q.x, y: -q.y, z: -q.z, w: q.w };
}

export function poseLocalToWorld(pose: Pose3D, localPt: Vec3): Vec3 {
  const r = quatRotateVec(pose.quat, localPt);
  return { x: pose.pos.x + r.x, y: pose.pos.y + r.y, z: pose.pos.z + r.z };
}

/**
 * Waist Toolbelt + Auto-Feed Screw Magazine right in front of the robot torso hips.
 * At z = -0.26, y = 0.99 — 350mm in front of torso chest (-0.61) AND 250mm behind cabinet rear (-0.01)!
 * Inline Driver sits at center-right (+0.08) and Screw Feeder at (+0.00 / -0.08) so neither arm crosses the other!
 */
export const TOOLBELT_SLOTS: ToolbeltSlotSpec[] = [
  {
    id: 'SLOT_L_GRIPPER',
    toolId: 'PARALLEL_GRIPPER',
    label: 'L-Gripper Holster',
    dockPos: { x: -0.40, y: 0.99, z: -0.26 },
    owner: 'LEFT',
  },
  {
    id: 'SLOT_INLINE_DRIVER',
    toolId: 'INLINE_DRIVER',
    label: 'Inline DC Nutrunner',
    dockPos: { x: 0.0, y: 0.99, z: -0.26 },
    owner: 'BOTH',
  },
  {
    id: 'SLOT_SCREW_MAG',
    toolId: 'SCREW_MAGAZINE',
    label: 'M5 Screw Feeder',
    dockPos: { x: -0.18, y: 0.96, z: -0.26 },
    owner: 'BOTH',
  },
  {
    id: 'SLOT_ANGLE_DRIVER',
    toolId: 'RIGHT_ANGLE_DRIVER',
    label: '90° Corner Driver',
    dockPos: { x: 0.20, y: 0.99, z: -0.26 },
    owner: 'BOTH',
  },
  {
    id: 'SLOT_R_GRIPPER',
    toolId: 'PARALLEL_GRIPPER',
    label: 'R-Gripper Holster',
    dockPos: { x: 0.40, y: 0.99, z: -0.26 },
    owner: 'RIGHT',
  },
];

/** Static cell obstacles checked by the collision-avoidance planner */
export const STATIC_OBSTACLES: Obb3D[] = [
  {
    id: 'workbench',
    owner: 'WORLD',
    center: { ...BENCH_CENTER },
    halfExtents: { x: BENCH_WIDTH / 2, y: BENCH_THICKNESS / 2, z: BENCH_DEPTH / 2 },
    quat: Q_IDENTITY,
  },
  {
    id: 'datum_platen',
    owner: 'WORLD',
    center: { ...PLATEN_CENTER },
    halfExtents: { x: PLATEN_WIDTH / 2, y: PLATEN_HEIGHT / 2, z: PLATEN_DEPTH / 2 },
    quat: Q_IDENTITY,
  },
  {
    id: 'robot_torso',
    owner: 'TORSO',
    center: { x: 0, y: 1.22, z: -0.71 },
    halfExtents: { x: 0.18, y: 0.34, z: 0.10 },
    quat: Q_IDENTITY,
  },
];

/**
 * 6-Panel Flat-Pack Cabinet Specification.
 * Left Kitting Stack sits rotated 90° around Y at x = -0.88, z = +0.16 (narrow 300mm width in X -> spans [-1.03, -0.73]),
 * leaving a generous 450mm collision-free corridor on the left side of the cabinet for Arm L's inline screwdriver!
 * Packed in exact top-down pick order: base -> side_l -> shelf -> back.
 */
export const Q_Y90 = quatFromAxisAngle(0, 1, 0, Math.PI / 2);
export const Q_FLAT_Z_POS = quatFromAxisAngle(0, 0, 1, Math.PI / 2);
export const Q_FLAT_Z_NEG = quatFromAxisAngle(0, 0, 1, -Math.PI / 2);
export const Q_FLAT_X_POS = quatFromAxisAngle(1, 0, 0, Math.PI / 2);
export const Q_FLIP_X = quatFromAxisAngle(1, 0, 0, Math.PI);

export const CABINET_PANELS: PanelSpec[] = [
  {
    id: 'base',
    label: 'Bottom Base Panel (518×300mm)',
    size: { x: CAB_INNER_W, y: PANEL_T, z: CAB_D },
    massKg: 1.9,
    stagingPose: {
      // Top of Left Kitting Stack (rotated 90° around Y -> x in [-1.09, -0.79])
      pos: { x: -0.94, y: BENCH_Y + BACK_T + PANEL_T * 2.5 + 0.003, z: 0.16 },
      quat: Q_Y90,
    },
    finalPose: {
      pos: { x: CAB_CENTER_X, y: ASSEMBLY_Y + PANEL_T / 2, z: CAB_CENTER_Z },
      quat: Q_IDENTITY,
    },
    aprilTagId: 101,
    subassembly: 'SUB_A',
  },
  {
    id: 'side_l',
    label: 'Left Outer Gable (440×300mm)',
    size: { x: PANEL_T, y: CAB_H, z: CAB_D },
    massKg: 1.7,
    stagingPose: {
      // 2nd from top of Left Stack (flat + rotated 90° around Y -> spans [-1.09, -0.79])
      pos: { x: -0.94, y: BENCH_Y + BACK_T + PANEL_T * 1.5 + 0.002, z: 0.16 },
      quat: quatMul(Q_Y90, Q_FLAT_Z_POS),
    },
    finalPose: {
      pos: { x: CAB_CENTER_X - 0.27, y: ASSEMBLY_Y + CAB_H / 2, z: CAB_CENTER_Z },
      quat: Q_IDENTITY,
    },
    aprilTagId: 102,
    subassembly: 'SUB_A',
  },
  {
    id: 'shelf',
    label: 'Interior Mid-Shelf (518×292mm)',
    size: { x: CAB_INNER_W, y: PANEL_T, z: 0.292 },
    massKg: 1.8,
    stagingPose: {
      // 3rd from top of Left Stack (rotated 90° around Y -> x in [-1.09, -0.79])
      pos: { x: -0.94, y: BENCH_Y + BACK_T + PANEL_T * 0.5 + 0.001, z: 0.16 },
      quat: Q_Y90,
    },
    finalPose: {
      pos: { x: CAB_CENTER_X, y: ASSEMBLY_Y + 0.22, z: CAB_CENTER_Z + 0.004 },
      quat: Q_IDENTITY,
    },
    aprilTagId: 103,
    subassembly: 'SUB_A',
  },
  {
    id: 'top',
    label: 'Top Crown Panel (518×300mm)',
    size: { x: CAB_INNER_W, y: PANEL_T, z: CAB_D },
    massKg: 1.9,
    stagingPose: {
      // Front-right kitting slot (picked 1st in Sub-B)
      pos: { x: 0.72, y: BENCH_Y + PANEL_T / 2, z: 0.24 },
      quat: Q_IDENTITY,
    },
    finalPose: {
      pos: { x: CAB_CENTER_X, y: ASSEMBLY_Y + CAB_H - PANEL_T / 2, z: CAB_CENTER_Z },
      quat: Q_IDENTITY,
    },
    aprilTagId: 104,
    subassembly: 'SUB_B',
  },
  {
    id: 'side_r',
    label: 'Right Outer Gable + Corner Brackets',
    size: { x: PANEL_T, y: CAB_H, z: CAB_D },
    massKg: 1.8,
    stagingPose: {
      // Rear-right kitting slot (picked 2nd in Sub-B; brackets face +Y cleanly clear!)
      pos: { x: 0.72, y: BENCH_Y + PANEL_T / 2, z: -0.10 },
      quat: Q_FLAT_Z_NEG,
    },
    finalPose: {
      pos: { x: CAB_CENTER_X + 0.27, y: ASSEMBLY_Y + CAB_H / 2, z: CAB_CENTER_Z },
      quat: Q_IDENTITY,
    },
    aprilTagId: 105,
    subassembly: 'SUB_B',
  },
  {
    id: 'back',
    label: 'Rear Shear Panel (556×436mm)',
    size: { x: 0.556, y: 0.436, z: BACK_T },
    massKg: 1.3,
    stagingPose: {
      // Bottom of Left Stack (flat + rotated 90° around Y -> x in [-1.16, -0.72])
      pos: { x: -0.94, y: BENCH_Y + BACK_T / 2, z: 0.16 },
      quat: quatMul(Q_Y90, Q_FLAT_X_POS),
    },
    finalPose: {
      pos: {
        x: CAB_CENTER_X,
        y: ASSEMBLY_Y + CAB_H / 2,
        z: CAB_CENTER_Z - CAB_D / 2 - BACK_T / 2 - 0.001,
      },
      quat: Q_IDENTITY,
    },
    aprilTagId: 106,
    subassembly: 'CARCASS',
  },
];

/**
 * Interior steel corner L-brackets pre-mounted to side_r's bottom inner edge.
 * Inside the 190mm lower bay directly beneath `shelf`, forcing a toolbelt swap to
 * the 90° Right-Angle Corner Driver for vertical downward screws S11 & S12!
 */
export const CORNER_BRACKETS: BracketSpec[] = [
  {
    id: 'brk_r_rear',
    label: 'Lower-Right Interior Steel Bracket (Rear)',
    hostPanelId: 'side_r',
    localPos: { x: -0.037, y: -0.184, z: -0.08 },
    size: { x: 0.054, y: 0.032, z: 0.034 },
  },
  {
    id: 'brk_r_front',
    label: 'Lower-Right Interior Steel Bracket (Front)',
    hostPanelId: 'side_r',
    localPos: { x: -0.037, y: -0.184, z: 0.06 },
    size: { x: 0.054, y: 0.032, z: 0.034 },
  },
];

/**
 * 16 Real Flat-Pack Fasteners (Confirmat M5×44 exterior + M5×22 interior bracket screws).
 */
export const CABINET_SCREWS: ScrewSpec[] = [
  // --- SUBASSEMBLY B: side_r -> top (built upside-down on platen first, then parked on Right Wing!) ---
  {
    id: 'S01',
    label: 'Sub-B Right Gable → Top (Rear)',
    entryPanelId: 'side_r',
    targetPanelId: 'top',
    entryLocalPos: { x: 0.01, y: 0.21, z: -0.085 },
    entryLocalAxis: { x: -1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.2,
    phase: 'SUB_B',
    overheadOccluded: false,
  },
  {
    id: 'S02',
    label: 'Sub-B Right Gable → Top (Front)',
    entryPanelId: 'side_r',
    targetPanelId: 'top',
    entryLocalPos: { x: 0.01, y: 0.21, z: 0.085 },
    entryLocalAxis: { x: -1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.2,
    phase: 'SUB_B',
    overheadOccluded: false,
  },

  // --- SUBASSEMBLY A: side_l -> base, then side_l -> shelf ---
  {
    id: 'S03',
    label: 'Sub-A Left Gable → Base (Rear)',
    entryPanelId: 'side_l',
    targetPanelId: 'base',
    entryLocalPos: { x: -0.01, y: -0.21, z: -0.085 },
    entryLocalAxis: { x: 1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.2,
    phase: 'SUB_A',
    overheadOccluded: false,
  },
  {
    id: 'S04',
    label: 'Sub-A Left Gable → Base (Front)',
    entryPanelId: 'side_l',
    targetPanelId: 'base',
    entryLocalPos: { x: -0.01, y: -0.21, z: 0.085 },
    entryLocalAxis: { x: 1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.2,
    phase: 'SUB_A',
    overheadOccluded: false,
  },
  {
    id: 'S05',
    label: 'Sub-A Left Gable → Mid-Shelf (Rear)',
    entryPanelId: 'side_l',
    targetPanelId: 'shelf',
    entryLocalPos: { x: -0.01, y: 0.0, z: -0.085 },
    entryLocalAxis: { x: 1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.0,
    phase: 'SUB_A',
    overheadOccluded: false,
    scriptedFault: 'CAM_OUT',
  },
  {
    id: 'S06',
    label: 'Sub-A Left Gable → Mid-Shelf (Front)',
    entryPanelId: 'side_l',
    targetPanelId: 'shelf',
    entryLocalPos: { x: -0.01, y: 0.0, z: 0.085 },
    entryLocalAxis: { x: 1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.0,
    phase: 'SUB_A',
    overheadOccluded: false,
  },

  // --- SUBASSEMBLY MARRIAGE: lock rigid Sub-B onto Sub-A ---
  {
    id: 'S07',
    label: 'Marriage Left Gable → Top (Rear)',
    entryPanelId: 'side_l',
    targetPanelId: 'top',
    entryLocalPos: { x: -0.01, y: 0.21, z: -0.085 },
    entryLocalAxis: { x: 1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.2,
    phase: 'MARRIAGE',
    overheadOccluded: false,
  },
  {
    id: 'S08',
    label: 'Marriage Left Gable → Top (Front)',
    entryPanelId: 'side_l',
    targetPanelId: 'top',
    entryLocalPos: { x: -0.01, y: 0.21, z: 0.085 },
    entryLocalAxis: { x: 1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.2,
    phase: 'MARRIAGE',
    overheadOccluded: false,
  },
  {
    id: 'S09',
    label: 'Marriage Right Gable → Mid-Shelf (Rear)',
    entryPanelId: 'side_r',
    targetPanelId: 'shelf',
    entryLocalPos: { x: 0.01, y: 0.0, z: -0.085 },
    entryLocalAxis: { x: -1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.0,
    phase: 'MARRIAGE',
    overheadOccluded: false,
    scriptedFault: 'SCREW_POP_OUT',
  },
  {
    id: 'S10',
    label: 'Marriage Right Gable → Mid-Shelf (Front)',
    entryPanelId: 'side_r',
    targetPanelId: 'shelf',
    entryLocalPos: { x: 0.01, y: 0.0, z: 0.085 },
    entryLocalAxis: { x: -1, y: 0, z: 0 },
    lengthM: 0.044,
    radiusM: 0.004,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 4.0,
    phase: 'MARRIAGE',
    overheadOccluded: false,
  },

  // --- TIGHT INTERIOR CORNER (190mm bay under shelf): 90° Right-Angle Driver required! ---
  {
    id: 'S11',
    label: 'Interior Corner Bracket → Base (Rear, 90° Driver)',
    entryPanelId: 'side_r',
    targetPanelId: 'base',
    entryLocalPos: { x: -0.048, y: -0.195, z: -0.08 },
    entryLocalAxis: { x: 0, y: -1, z: 0 },
    lengthM: 0.022,
    radiusM: 0.0038,
    requiredTool: 'RIGHT_ANGLE_DRIVER',
    targetTorqueNm: 3.6,
    phase: 'INTERIOR_CORNER',
    overheadOccluded: true,
  },
  {
    id: 'S12',
    label: 'Interior Corner Bracket → Base (Front, 90° Driver)',
    entryPanelId: 'side_r',
    targetPanelId: 'base',
    entryLocalPos: { x: -0.048, y: -0.195, z: 0.06 },
    entryLocalAxis: { x: 0, y: -1, z: 0 },
    lengthM: 0.022,
    radiusM: 0.0038,
    requiredTool: 'RIGHT_ANGLE_DRIVER',
    targetTorqueNm: 3.6,
    phase: 'INTERIOR_CORNER',
    overheadOccluded: true,
  },

  // --- REAR SHEAR PANEL: squaring the carcass (4 perimeter screws along +Z) ---
  {
    id: 'S13',
    label: 'Back Shear Panel → Right Gable (Top)',
    entryPanelId: 'back',
    targetPanelId: 'side_r',
    entryLocalPos: { x: 0.268, y: 0.16, z: -BACK_T / 2 },
    entryLocalAxis: { x: 0, y: 0, z: 1 },
    lengthM: 0.032,
    radiusM: 0.0036,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 3.4,
    phase: 'BACK_PANEL',
    overheadOccluded: false,
  },
  {
    id: 'S14',
    label: 'Back Shear Panel → Right Gable (Bottom)',
    entryPanelId: 'back',
    targetPanelId: 'side_r',
    entryLocalPos: { x: 0.268, y: -0.16, z: -BACK_T / 2 },
    entryLocalAxis: { x: 0, y: 0, z: 1 },
    lengthM: 0.032,
    radiusM: 0.0036,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 3.4,
    phase: 'BACK_PANEL',
    overheadOccluded: false,
  },
  {
    id: 'S15',
    label: 'Back Shear Panel → Left Gable (Top)',
    entryPanelId: 'back',
    targetPanelId: 'side_l',
    entryLocalPos: { x: -0.268, y: 0.16, z: -BACK_T / 2 },
    entryLocalAxis: { x: 0, y: 0, z: 1 },
    lengthM: 0.032,
    radiusM: 0.0036,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 3.4,
    phase: 'BACK_PANEL',
    overheadOccluded: false,
  },
  {
    id: 'S16',
    label: 'Back Shear Panel → Left Gable (Bottom)',
    entryPanelId: 'back',
    targetPanelId: 'side_l',
    entryLocalPos: { x: -0.268, y: -0.16, z: -BACK_T / 2 },
    entryLocalAxis: { x: 0, y: 0, z: 1 },
    lengthM: 0.032,
    radiusM: 0.0036,
    requiredTool: 'INLINE_DRIVER',
    targetTorqueNm: 3.4,
    phase: 'BACK_PANEL',
    overheadOccluded: false,
  },
];

export const PANEL_MAP: Record<PanelId, PanelSpec> = Object.fromEntries(
  CABINET_PANELS.map((p) => [p.id, p]),
) as Record<PanelId, PanelSpec>;

export const SCREW_MAP: Record<ScrewId, ScrewSpec> = Object.fromEntries(
  CABINET_SCREWS.map((s) => [s.id, s]),
) as Record<ScrewId, ScrewSpec>;

export const CAMERA_PRESETS: CameraPreset[] = [
  {
    id: 'HERO',
    label: 'Hero 3/4',
    pos: { x: 1.24, y: 1.88, z: 1.88 },
    target: { x: 0.0, y: 1.12, z: -0.06 },
  },
  {
    id: 'CORNER',
    label: 'Interior Corner',
    pos: { x: 0.22, y: 1.04, z: 0.78 },
    target: { x: 0.22, y: 0.98, z: 0.12 },
  },
  {
    id: 'TOOLBELT',
    label: 'Waist Toolbelt',
    pos: { x: 0.54, y: 1.40, z: 0.56 },
    target: { x: 0.0, y: 1.04, z: -0.30 },
  },
  {
    id: 'REAR',
    label: 'Rear Fastening',
    pos: { x: 0.94, y: 1.50, z: -0.98 },
    target: { x: 0.0, y: 1.10, z: 0.06 },
  },
  {
    id: 'TOP',
    label: 'Top Plan',
    pos: { x: 0.0, y: 2.60, z: 0.42 },
    target: { x: 0.0, y: 0.96, z: 0.04 },
  },
];
