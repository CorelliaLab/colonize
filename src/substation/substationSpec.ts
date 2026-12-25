import type {
  BoltedJointSpec,
  CameraPresetSpec,
  Obb3D,
  Pose3D,
  Quat,
  SubstationComponentSpec,
  Vec3,
} from './types.ts';

/** Basic Quaternion & Pose helpers (shared math parity with Series III) */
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

/** Site Yard & Concrete Pad Constants (Everything supported squarely on concrete footings/piers!) */
export const YARD_Y = 0.0;
export const YARD_W = 28.0; // X: [-14, +14]
export const YARD_D = 16.0; // Z: [-8.0, +8.0]

/** Center Hero Concrete Oil-Containment Slab (NEC 450.27 / IEEE 980) */
export const PAD_W = 6.4; // X: [-3.2, +3.2]
export const PAD_D = 5.2; // Z: [-2.6, +2.6]
export const PAD_FLOOR_Y = 0.08;
export const PAD_CURB_Y = 0.26;
export const PAD_PEDESTAL_W = 3.6;
export const PAD_PEDESTAL_D = 2.6;
export const PAD_PEDESTAL_Y = 0.22;

/** Hero 1,500 kVA Site-Assembled Modular Transformer (13.8 kV Delta -> 480Y/277 V Dyn1, 5.75% Z, 110 kV BIL) */
export const TX_SKID_TOP_Y = 0.38; // top of welded oil-tight tank floor plate (I-beam skid sits y=0.22..0.32, floor plate y=0.32..0.38)
export const TX_TANK_W = 2.1; // X: [-1.05, +1.05]
export const TX_TANK_D = 1.5; // Z: [-0.75, +0.75]
export const TX_TANK_H = 1.94; // bolted modular wall panels: y: [0.38, 2.32]
export const TX_ROOF_Y = TX_SKID_TOP_Y + TX_TANK_H; // 2.32 m
export const TX_TURRET_TOP_Y = TX_ROOF_Y + 0.22; // 2.54 m
export const TX_HV_BUSHING_H = 1.1; // top brass cap at y = 3.64 m
export const TX_HV_CAP_Y = TX_TURRET_TOP_Y + TX_HV_BUSHING_H; // 3.64 m
export const TX_LV_THROAT_Y = 1.65;
export const TX_COIL_X: [number, number, number] = [-0.56, 0.0, 0.56]; // Phase A, B, C core-coil centerlines

/** Electrical Ratings & Safety Boundaries (IEEE C57.12.00 / NFPA 70E / IEEE 1584 / RUS 1724E-300) */
export const RATED_KVA = 1500;
export const RATED_V_HV_KV = 13.8;
export const RATED_V_LV_LL = 480.0;
export const RATED_V_LV_LN = 277.13;
export const RATED_I_HV_FLA = 62.76; // 1500e3 / (sqrt(3)*13800)
export const RATED_I_LV_FLA = 1804.22; // 1500e3 / (sqrt(3)*480)
export const RATED_Z_PU = 0.0575;
export const NOMINAL_PHASE_TURNS_RATIO = 13800 / 277.128129; // 49.79645 (Delta-Wye phase winding ratio)
export const DETC_TAP_FACTORS = [0.95, 0.975, 1.0, 1.025, 1.05]; // 5 off-circuit taps
export const DETC_TAP_LABELS = ['-5.0%', '-2.5%', 'NOM (0%)', '+2.5%', '+5.0%'];

export const HV_MAD_M = 0.69; // OSHA 1910.269 Minimum Approach Distance @ 13.8 kV
export const ARC_FLASH_BOUNDARY_M = 3.5; // IEEE 1584 Arc-Flash Boundary
export const PORCELAIN_MAX_TILT_DEG = 2.5; // Brittle glazed porcelain cantilever fracture threshold

/** Station Centers */
export const WEST_GEN_CENTER: Vec3 = { x: -9.5, y: 0.16, z: 0.0 }; // sits on concrete strip piers y=0..0.16
export const WEST_GEN_BREAKER_POS: Vec3 = { x: -8.22, y: 1.38, z: 1.35 };
export const WEST_GEN_EMCP_POS: Vec3 = { x: -8.22, y: 1.55, z: 0.35 };
export const WEST_PORTAL_X = -8.4;
export const GANTRY_X = -2.35;
export const GANTRY_CROSSARM_Y = 4.5;
export const HV_PHASE_Z: [number, number, number] = [-0.75, 0.0, 0.75]; // 750 mm spacing (RUS 1724E-300!)
export const TX_HV_BUSHING_X = -0.58;
export const TX_HV_BUSHING_Z: [number, number, number] = [-0.52, 0.0, 0.52];
export const TX_LV_BUSHING_Z: [number, number, number, number] = [-0.45, -0.15, 0.15, 0.45]; // X1, X2, X3, X0
export const GOAB_HANDLE_POS: Vec3 = { x: GANTRY_X, y: 1.35, z: 1.54 };

export const EAST_SWBD_CENTER: Vec3 = { x: 6.15, y: 0.16, z: 0.0 };
export const EAST_MAIN_BREAKER_POS: Vec3 = { x: 5.62, y: 1.38, z: 0.62 };
export const EAST_F1_BREAKER_POS: Vec3 = { x: 5.62, y: 1.38, z: -0.05 };
export const EAST_F2_BREAKER_POS: Vec3 = { x: 5.62, y: 1.38, z: -0.68 };
export const EAST_CABIN_CENTER: Vec3 = { x: 10.2, y: 0.16, z: -2.1 };
export const EAST_PUMP_CENTER: Vec3 = { x: 10.2, y: 0.16, z: 2.1 };

export const KITTING_W = 5.9; // X: [-3.00, +2.90]
export const KITTING_D = 3.62; // Z: [-7.42, -3.80]
export const KITTING_SKID_CENTER: Vec3 = { x: -0.05, y: 0.07, z: -5.61 };
export const KITTING_DECK_Y = 0.14;
export const VACUUM_RIG_POS: Vec3 = { x: 3.78, y: 0.0, z: -4.45 };

/** Safe Retreat Park Zone outside the 3.5 m Arc-Flash Boundary & clear of the North Laydown Yard */
export const ATLAS_RETREAT_POS: Vec3 = { x: -4.95, y: 0.0, z: -4.85 };
export const DEX_RETREAT_POS: Vec3 = { x: 4.85, y: 0.0, z: -4.85 };

/** Four Ground Rod World Coordinates (perimeter of concrete containment pad) */
export const GROUND_ROD_POSITIONS: Vec3[] = [
  { x: -3.35, y: 0.0, z: -2.75 },
  { x: 3.35, y: 0.0, z: -2.75 },
  { x: 3.35, y: 0.0, z: 2.75 },
  { x: -3.35, y: 0.0, z: 2.75 },
];

/** Two diagonally opposite transformer tank grounding pads on the base skid (IEEE 80) */
export const TANK_GROUND_PADS: Vec3[] = [
  { x: -1.06, y: 0.34, z: -0.68 },
  { x: 1.06, y: 0.34, z: 0.68 },
];

/** Overhead 1/0 AWG ACSR Catenary Span evaluation (L = 5.75 m free span, 15.7 cm realistic sag!) */
export function evaluateAcsrCatenaryPoint(phaseIdx: 0 | 1 | 2, u: number): Vec3 {
  const x0 = WEST_PORTAL_X + 0.18;
  const x1 = GANTRY_X - 0.32;
  const x = x0 + (x1 - x0) * u;
  const sagM = 0.157 * 4 * u * (1 - u);
  return {
    x,
    y: GANTRY_CROSSARM_Y + 0.08 - sagM,
    z: HV_PHASE_Z[phaseIdx],
  };
}

/** HV Vertical/Curved Jumper Dropper from GOAB load side down to H1/H2/H3 brass top cap */
export function evaluateHvDropperPoint(phaseIdx: 0 | 1 | 2, u: number): Vec3 {
  const p0: Vec3 = { x: GANTRY_X + 0.28, y: GANTRY_CROSSARM_Y + 0.14, z: HV_PHASE_Z[phaseIdx] };
  const p1: Vec3 = { x: -1.35, y: 4.18, z: (HV_PHASE_Z[phaseIdx] + TX_HV_BUSHING_Z[phaseIdx]) * 0.5 };
  const p2: Vec3 = { x: TX_HV_BUSHING_X, y: TX_HV_CAP_Y + 0.02, z: TX_HV_BUSHING_Z[phaseIdx] };
  const omt = 1 - u;
  return {
    x: omt * omt * p0.x + 2 * omt * u * p1.x + u * u * p2.x,
    y: omt * omt * p0.y + 2 * omt * u * p1.y + u * u * p2.y,
    z: omt * omt * p0.z + 2 * omt * u * p1.z + u * u * p2.z,
  };
}

/** PPG Hot-Stick Attachment Points along overhead phase conductors & pad ground stud */
export const PPG_GROUND_STUD_POS: Vec3 = { x: GANTRY_X, y: 0.42, z: -1.48 };
export const PPG_LINE_CLAMP_POSITIONS: [Vec3, Vec3, Vec3] = [
  evaluateAcsrCatenaryPoint(0, 0.84),
  evaluateAcsrCatenaryPoint(1, 0.84),
  evaluateAcsrCatenaryPoint(2, 0.84),
];

function buildComponentsAndJoints(): {
  components: SubstationComponentSpec[];
  joints: BoltedJointSpec[];
} {
  const components: SubstationComponentSpec[] = [];
  const joints: BoltedJointSpec[] = [];

  // =========================================================================
  // 1. IEEE 80 GROUNDING GRID (4 rods + perimeter loop + 6 Cadweld joints)
  // =========================================================================
  GROUND_ROD_POSITIONS.forEach((p, idx) => {
    const id = `ground_rod_${idx + 1}`;
    components.push({
      id,
      label: `IEEE 80 Copper Ground Rod #${idx + 1}`,
      role: 'GROUND_ROD',
      size: { x: 0.04, y: 0.48, z: 0.04 },
      stagedPose: {
        pos: { x: -2.75 + idx * 0.15, y: KITTING_DECK_Y + 0.04, z: -4.02 },
        quat: quatFromAxisAngle(0, 0, 1, Math.PI / 2),
      },
      installedPose: { pos: { x: p.x, y: 0.1, z: p.z }, quat: Q_IDENTITY },
      massKg: 4.5,
      handledBy: 'DEX',
    });
    joints.push({
      id: `cadweld_rod_${idx + 1}`,
      componentId: id,
      label: `Cadweld Ground Rod #${idx + 1}`,
      kind: 'CADWELD',
      worldPos: { x: p.x, y: 0.12, z: p.z },
      driveAxis: { x: 0, y: -1, z: 0 },
      targetTorqueNm: 100, // represents full exothermic molecular fusion
    });
  });

  components.push({
    id: 'ground_grid_loop',
    label: '#4/0 AWG Bare Copper Perimeter Ground Loop',
    role: 'GROUND_LOOP',
    size: { x: 6.7, y: 0.03, z: 5.5 },
    stagedPose: { pos: { x: -2.15, y: KITTING_DECK_Y + 0.04, z: -4.02 }, quat: Q_IDENTITY },
    installedPose: { pos: { x: 0, y: 0.05, z: 0 }, quat: Q_IDENTITY },
    massKg: 10.0,
    handledBy: 'DEX',
  });

  TANK_GROUND_PADS.forEach((p, idx) => {
    joints.push({
      id: `cadweld_tank_${idx + 1}`,
      componentId: 'tx_base_skid',
      label: `Cadweld Tank Diagonal Ground Pad #${idx + 1}`,
      kind: 'CADWELD',
      worldPos: { ...p },
      driveAxis: { x: idx === 0 ? 1 : -1, y: 0, z: 0 },
      targetTorqueNm: 100,
    });
  });

  // =========================================================================
  // 2. SITE-ASSEMBLED MODULAR TRANSFORMER BASE SKID & ACTIVE PART (CORE + COILS)
  // =========================================================================
  components.push(
    {
      id: 'tx_base_skid',
      label: 'Welded Steel Tank Floor Plate & Twin I-Beam Skid (480 kg)',
      role: 'TX_BASE_SKID',
      size: { x: 2.24, y: 0.16, z: 1.56 },
      stagedPose: { pos: { x: 1.68, y: KITTING_DECK_Y + 0.08, z: -5.12 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: 0.0, y: PAD_PEDESTAL_Y + 0.08, z: 0.0 }, quat: Q_IDENTITY },
      massKg: 480,
      handledBy: 'COOP',
      targetTorqueNm: 95,
    },
    {
      id: 'tx_core_bottom_yoke',
      label: 'Bottom CRGO Laminated Silicon-Steel Core Yoke & Tie-Beams (320 kg)',
      role: 'TX_CORE_YOKE',
      size: { x: 1.58, y: 0.26, z: 0.38 },
      stagedPose: { pos: { x: -1.98, y: KITTING_DECK_Y + 0.13, z: -5.24 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: 0.0, y: TX_SKID_TOP_Y + 0.13, z: 0.0 }, quat: Q_IDENTITY },
      massKg: 320,
      handledBy: 'COOP',
      targetTorqueNm: 85,
    },
  );
  joints.push({
    id: 'tx_base_anchors',
    componentId: 'tx_base_skid',
    label: '4× Seismic Anchor Hold-Down Bolts (Base Skid)',
    kind: 'CORE_CLAMP',
    worldPos: { x: 0.0, y: 0.34, z: 0.74 },
    driveAxis: { x: 0, y: -1, z: 0 },
    targetTorqueNm: 95,
  });

  // Three Concentric LV (480 V) + HV (13.8 kV) Copper Core-Coil Phase Modules (Phase A, B, C)
  (['A', 'B', 'C'] as const).forEach((ph, idx) => {
    const pIdx = idx as 0 | 1 | 2;
    const id = `tx_phase_${ph.toLowerCase()}_coil`;
    components.push({
      id,
      label: `Phase ${ph} Core Limb + Concentric LV/HV Copper Coil Stack (265 kg)`,
      role: 'TX_CORE_COIL',
      size: { x: 0.44, y: 1.2, z: 0.44 },
      stagedPose: { pos: { x: -2.56 + idx * 0.58, y: KITTING_DECK_Y + 0.6, z: -4.66 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: TX_COIL_X[pIdx], y: TX_SKID_TOP_Y + 0.26 + 0.6, z: 0.0 }, quat: Q_IDENTITY },
      massKg: 265,
      handledBy: 'ATLAS',
      phaseIndex: pIdx,
    });
  });

  components.push(
    {
      id: 'tx_core_top_yoke',
      label: 'Top CRGO Laminated Core Yoke & Press-Ring Clamping Frame (310 kg)',
      role: 'TX_CORE_YOKE',
      size: { x: 1.58, y: 0.24, z: 0.38 },
      stagedPose: { pos: { x: -0.26, y: KITTING_DECK_Y + 0.12, z: -4.64 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: 0.0, y: TX_SKID_TOP_Y + 0.26 + 1.2 + 0.12, z: 0.0 }, quat: Q_IDENTITY },
      massKg: 310,
      handledBy: 'COOP',
      targetTorqueNm: 85,
    },
    {
      id: 'tx_internal_bus_detc',
      label: 'Internal 13.8 kV Δ & 480Y/277 V Copper Bus Leads + 5-Tap DETC Bar',
      role: 'TX_INTERNAL_BUS',
      size: { x: 1.5, y: 0.2, z: 0.46 },
      stagedPose: { pos: { x: -0.26, y: KITTING_DECK_Y + 0.1, z: -5.18 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: 0.0, y: TX_SKID_TOP_Y + 0.26 + 1.2 + 0.24 + 0.08, z: 0.0 }, quat: Q_IDENTITY },
      massKg: 48,
      handledBy: 'DEX',
      targetTorqueNm: 45,
    },
  );
  joints.push(
    {
      id: 'tx_core_tie_bolts',
      componentId: 'tx_core_top_yoke',
      label: 'Core Clamping Tie-Rods & Axial Coil Press-Rings (85 N·m)',
      kind: 'CORE_CLAMP',
      worldPos: { x: 0.0, y: 2.08, z: 0.22 },
      driveAxis: { x: 0, y: -1, z: 0 },
      targetTorqueNm: 85,
    },
    {
      id: 'tx_internal_delta_wye_bus',
      componentId: 'tx_internal_bus_detc',
      label: 'Internal 13.8 kV Δ / 480Y Wye Copper Bus & DETC Leads (45 N·m)',
      kind: 'CORE_CLAMP',
      worldPos: { x: 0.0, y: 2.16, z: 0.26 },
      driveAxis: { x: 0, y: -1, z: 0 },
      targetTorqueNm: 45,
    },
  );

  // =========================================================================
  // 3. BOLTED MODULAR STEEL TANK WALL PANELS (4) & BOLTED TOP COVER PLATE
  // =========================================================================
  const panelCenterY = TX_SKID_TOP_Y + TX_TANK_H * 0.5; // 1.35 m
  const panelDefs: {
    id: string;
    label: string;
    size: Vec3;
    stagedPose: Pose3D;
    installedPose: Pose3D;
    jointPos: Vec3;
    jointAxis: Vec3;
    massKg: number;
  }[] = [
    {
      id: 'tx_panel_north',
      label: 'North Flanged ANSI 70 Tank Wall Panel + DN80 Radiator Valves (215 kg)',
      size: { x: TX_TANK_W, y: TX_TANK_H, z: 0.1 },
      stagedPose: { pos: { x: -1.72, y: KITTING_DECK_Y + TX_TANK_H * 0.5, z: -5.66 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: 0.0, y: panelCenterY, z: -TX_TANK_D / 2 + 0.04 }, quat: Q_IDENTITY },
      jointPos: { x: 0.0, y: 1.25, z: -TX_TANK_D / 2 - 0.04 },
      jointAxis: { x: 0, y: 0, z: 1 },
      massKg: 215,
    },
    {
      id: 'tx_panel_south',
      label: 'South Flanged ANSI 70 Tank Wall Panel + DN80 Radiator Valves (215 kg)',
      size: { x: TX_TANK_W, y: TX_TANK_H, z: 0.1 },
      stagedPose: { pos: { x: -1.72, y: KITTING_DECK_Y + TX_TANK_H * 0.5, z: -5.94 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: 0.0, y: panelCenterY, z: TX_TANK_D / 2 - 0.04 }, quat: Q_IDENTITY },
      jointPos: { x: 0.0, y: 1.25, z: TX_TANK_D / 2 + 0.04 },
      jointAxis: { x: 0, y: 0, z: -1 },
      massKg: 215,
    },
    {
      id: 'tx_panel_west',
      label: 'West HV Tank Wall Panel + Marshalling Box, DETC Wheel & Brackets (190 kg)',
      size: { x: 0.1, y: TX_TANK_H, z: TX_TANK_D },
      stagedPose: {
        pos: { x: -1.72, y: KITTING_DECK_Y + TX_TANK_H * 0.5, z: -6.22 },
        quat: quatFromAxisAngle(0, 1, 0, Math.PI / 2),
      },
      installedPose: { pos: { x: -TX_TANK_W / 2 + 0.04, y: panelCenterY, z: 0.0 }, quat: Q_IDENTITY },
      jointPos: { x: -TX_TANK_W / 2 - 0.04, y: 1.25, z: 0.0 },
      jointAxis: { x: 1, y: 0, z: 0 },
      massKg: 190,
    },
    {
      id: 'tx_panel_east',
      label: 'East LV Tank Wall Panel + 2,000 A Busway Throat Flange (185 kg)',
      size: { x: 0.1, y: TX_TANK_H, z: TX_TANK_D },
      stagedPose: {
        pos: { x: -1.72, y: KITTING_DECK_Y + TX_TANK_H * 0.5, z: -6.5 },
        quat: quatFromAxisAngle(0, 1, 0, Math.PI / 2),
      },
      installedPose: { pos: { x: TX_TANK_W / 2 - 0.04, y: panelCenterY, z: 0.0 }, quat: Q_IDENTITY },
      jointPos: { x: TX_TANK_W / 2 + 0.04, y: 1.25, z: 0.0 },
      jointAxis: { x: -1, y: 0, z: 0 },
      massKg: 185,
    },
  ];
  for (const p of panelDefs) {
    components.push({
      id: p.id,
      label: p.label,
      role: 'TX_TANK_PANEL',
      size: p.size,
      stagedPose: p.stagedPose,
      installedPose: p.installedPose,
      massKg: p.massKg,
      handledBy: 'COOP',
      targetTorqueNm: 65,
    });
    joints.push({
      id: `${p.id}_flange`,
      componentId: p.id,
      label: `${p.id.replace('tx_panel_', '').toUpperCase()} Wall Viton Gasket Flange (65 N·m)`,
      kind: 'TANK_FLANGE',
      worldPos: p.jointPos,
      driveAxis: p.jointAxis,
      targetTorqueNm: 65,
    });
  }

  components.push({
    id: 'tx_top_cover',
    label: 'Bolted Tank Top Cover Plate + 3 HV Bushing Turrets & A-Frames (260 kg)',
    role: 'TX_TOP_COVER',
    size: { x: TX_TANK_W + 0.12, y: 0.1, z: TX_TANK_D + 0.12 },
    stagedPose: {
      pos: { x: -1.72, y: KITTING_DECK_Y + 0.82, z: -6.82 },
      quat: quatFromAxisAngle(1, 0, 0, Math.PI / 2),
    },
    installedPose: { pos: { x: 0.0, y: TX_ROOF_Y, z: 0.0 }, quat: Q_IDENTITY },
    massKg: 260,
    handledBy: 'COOP',
    targetTorqueNm: 65,
  });
  joints.push({
    id: 'tx_top_cover_flange',
    componentId: 'tx_top_cover',
    label: 'Top Cover Perimeter Viton Gasket Bolts (36× M16 @ 65 N·m)',
    kind: 'TANK_FLANGE',
    worldPos: { x: 0.0, y: TX_ROOF_Y + 0.04, z: TX_TANK_D / 2 + 0.04 },
    driveAxis: { x: 0, y: -1, z: 0 },
    targetTorqueNm: 65,
  });

  // =========================================================================
  // 4. FOUR 140 kg FINNED OIL RADIATOR COOLING BANKS (North & South Tank Walls)
  // =========================================================================
  const radDefs: { id: string; label: string; x: number; z: number; yaw: number; stageX: number }[] = [
    { id: 'rad_nw', label: 'NW Finned Oil Radiator Bank (140 kg)', x: -0.48, z: -1.02, yaw: 0, stageX: -0.15 },
    { id: 'rad_ne', label: 'NE Finned Oil Radiator Bank (140 kg)', x: 0.48, z: -1.02, yaw: 0, stageX: 0.28 },
    { id: 'rad_sw', label: 'SW Finned Oil Radiator Bank (140 kg)', x: -0.48, z: 1.02, yaw: Math.PI, stageX: 0.71 },
    { id: 'rad_se', label: 'SE Finned Oil Radiator Bank (140 kg)', x: 0.48, z: 1.02, yaw: Math.PI, stageX: 1.14 },
  ];
  for (const r of radDefs) {
    components.push({
      id: r.id,
      label: r.label,
      role: 'RADIATOR_BANK',
      size: { x: 0.78, y: 1.62, z: 0.32 },
      stagedPose: {
        pos: { x: r.stageX, y: KITTING_DECK_Y + 0.81, z: -6.34 },
        quat: quatFromAxisAngle(0, 1, 0, Math.PI / 2),
      },
      installedPose: {
        pos: { x: r.x, y: 1.32, z: r.z },
        quat: quatFromAxisAngle(0, 1, 0, r.yaw),
      },
      massKg: 140,
      handledBy: 'COOP',
      targetTorqueNm: 65,
    });
    const signZ = r.z < 0 ? -1 : 1;
    joints.push(
      {
        id: `${r.id}_flange_top`,
        componentId: r.id,
        label: `${r.id.toUpperCase()} Upper DN80 Flange (8×M16)`,
        kind: 'M16_FLANGE',
        worldPos: { x: r.x, y: 1.98, z: signZ * 0.84 },
        driveAxis: { x: 0, y: 0, z: -signZ },
        targetTorqueNm: 65,
      },
      {
        id: `${r.id}_flange_bot`,
        componentId: r.id,
        label: `${r.id.toUpperCase()} Lower DN80 Flange (8×M16)`,
        kind: 'M16_FLANGE',
        worldPos: { x: r.x, y: 0.66, z: signZ * 0.84 },
        driveAxis: { x: 0, y: 0, z: -signZ },
        targetTorqueNm: 65,
      },
    );
  }

  // =========================================================================
  // 5. CONSERVATOR EXPANSION TANK (115 kg), 5° BUCHHOLZ RELAY & SILICA BREATHER
  // =========================================================================
  components.push(
    {
      id: 'conservator_tank',
      label: 'Conservator Oil Expansion Tank (115 kg)',
      role: 'CONSERVATOR_TANK',
      size: { x: 0.54, y: 0.54, z: 1.48 },
      stagedPose: {
        pos: { x: 2.1, y: KITTING_DECK_Y + 0.28, z: -6.34 },
        quat: quatFromAxisAngle(0, 1, 0, Math.PI / 2),
      },
      installedPose: { pos: { x: 0.52, y: 3.12, z: 0.0 }, quat: Q_IDENTITY },
      massKg: 115,
      handledBy: 'COOP',
      targetTorqueNm: 65,
    },
    {
      id: 'buchholz_relay',
      label: '5° Upward-Sloped Buchholz Gas Relay',
      role: 'BUCHHOLZ_RELAY',
      size: { x: 0.46, y: 0.22, z: 0.18 },
      stagedPose: { pos: { x: 1.42, y: KITTING_DECK_Y + 0.12, z: -4.02 }, quat: Q_IDENTITY },
      installedPose: {
        pos: { x: 0.16, y: 2.66, z: 0.0 },
        quat: quatFromAxisAngle(0, 0, 1, (7 * Math.PI) / 180),
      },
      massKg: 18,
      handledBy: 'DEX',
      targetTorqueNm: 45,
    },
    {
      id: 'silica_breather',
      label: 'Indicating Silica-Gel Desiccant Breather',
      role: 'SILICA_BREATHER',
      size: { x: 0.14, y: 0.34, z: 0.14 },
      stagedPose: { pos: { x: 1.82, y: KITTING_DECK_Y + 0.17, z: -4.02 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: 0.96, y: 1.92, z: -0.66 }, quat: Q_IDENTITY },
      massKg: 6,
      handledBy: 'DEX',
    },
  );
  joints.push({
    id: 'buchholz_flange',
    componentId: 'buchholz_relay',
    label: 'Buchholz 5° Pipe Flange & Trip Wire',
    kind: 'M16_FLANGE',
    worldPos: { x: 0.16, y: 2.66, z: 0.0 },
    driveAxis: { x: 0, y: -1, z: 0 },
    targetTorqueNm: 45,
  });

  // =========================================================================
  // 6. THREE BRITTLE GLAZED PORCELAIN 15 kV HV BUSHINGS (H1, H2, H3)
  // =========================================================================
  (['H1', 'H2', 'H3'] as const).forEach((name, idx) => {
    const id = `hv_bushing_${name.toLowerCase()}`;
    const pIdx = idx as 0 | 1 | 2;
    components.push({
      id,
      label: `${name} 15 kV Glazed Porcelain Condenser Bushing (45 kg)`,
      role: 'HV_BUSHING',
      size: { x: 0.22, y: TX_HV_BUSHING_H, z: 0.22 },
      stagedPose: {
        pos: { x: -1.15 + idx * 0.4, y: KITTING_DECK_Y + 0.56, z: -4.02 },
        quat: Q_IDENTITY,
      },
      installedPose: {
        pos: { x: TX_HV_BUSHING_X, y: TX_TURRET_TOP_Y + TX_HV_BUSHING_H * 0.5, z: TX_HV_BUSHING_Z[pIdx] },
        quat: Q_IDENTITY,
      },
      massKg: 45,
      handledBy: 'COOP',
      targetTorqueNm: 35,
      phaseIndex: pIdx,
      fragilePorcelain: true,
    });
    joints.push({
      id: `${id}_flange`,
      componentId: id,
      label: `${name} Turret Flange (6×M12) & Draw-Lead Cap`,
      kind: 'BUSHING_M12',
      worldPos: { x: TX_HV_BUSHING_X, y: TX_TURRET_TOP_Y + 0.04, z: TX_HV_BUSHING_Z[pIdx] },
      driveAxis: { x: 0, y: -1, z: 0 },
      targetTorqueNm: 35,
      phaseIndex: pIdx,
    });
  });

  // =========================================================================
  // 7. FOUR HEAVY 600 V 2,000 A LV COPPER-SPADE BUSHINGS (X1, X2, X3, X0)
  // =========================================================================
  (['X1', 'X2', 'X3', 'X0'] as const).forEach((name, idx) => {
    const id = `lv_bushing_${name.toLowerCase()}`;
    const pIdx = idx as 0 | 1 | 2 | 3;
    components.push({
      id,
      label: `${name} 600 V 2,000 A Copper-Spade LV Bushing`,
      role: 'LV_BUSHING',
      size: { x: 0.36, y: 0.14, z: 0.14 },
      stagedPose: {
        pos: { x: 0.15 + idx * 0.27, y: KITTING_DECK_Y + 0.12, z: -4.02 },
        quat: Q_IDENTITY,
      },
      installedPose: {
        pos: { x: 1.24, y: TX_LV_THROAT_Y, z: TX_LV_BUSHING_Z[pIdx] },
        quat: Q_IDENTITY,
      },
      massKg: 18,
      handledBy: 'DEX',
      targetTorqueNm: 35,
      phaseIndex: pIdx,
    });
  });

  // =========================================================================
  // 8. THREE 12 kV MCOV STATION-CLASS SURGE ARRESTERS
  // =========================================================================
  (['A', 'B', 'C'] as const).forEach((ph, idx) => {
    const pIdx = idx as 0 | 1 | 2;
    components.push({
      id: `arrester_${ph.toLowerCase()}`,
      label: `Phase ${ph} 12 kV MCOV Station Surge Arrester`,
      role: 'SURGE_ARRESTER',
      size: { x: 0.14, y: 0.68, z: 0.14 },
      stagedPose: {
        pos: { x: -1.95 + idx * 0.2, y: KITTING_DECK_Y + 0.35, z: -4.02 },
        quat: Q_IDENTITY,
      },
      installedPose: {
        pos: { x: -1.24, y: 2.62, z: TX_HV_BUSHING_Z[pIdx] },
        quat: Q_IDENTITY,
      },
      massKg: 14,
      handledBy: 'DEX',
      phaseIndex: pIdx,
    });
  });

  // =========================================================================
  // 9. GALVANIZED STEEL H-FRAME HV GANTRY (4.5 m) + 3-POLE 15 kV GOAB + ACSR
  // =========================================================================
  components.push(
    {
      id: 'gantry_col_n',
      label: 'North 4.5 m Galvanized Steel Gantry Column',
      role: 'GANTRY_COLUMN',
      size: { x: 0.2, y: 4.34, z: 0.2 },
      stagedPose: { pos: { x: -0.65, y: KITTING_DECK_Y + 0.31, z: -7.28 }, quat: quatFromAxisAngle(0, 0, 1, Math.PI / 2) },
      installedPose: { pos: { x: GANTRY_X, y: PAD_CURB_Y + 2.17, z: -1.45 }, quat: Q_IDENTITY },
      massKg: 105,
      handledBy: 'ATLAS',
    },
    {
      id: 'gantry_col_s',
      label: 'South 4.5 m Galvanized Steel Gantry Column',
      role: 'GANTRY_COLUMN',
      size: { x: 0.2, y: 4.34, z: 0.2 },
      stagedPose: { pos: { x: -0.65, y: KITTING_DECK_Y + 0.105, z: -7.28 }, quat: quatFromAxisAngle(0, 0, 1, Math.PI / 2) },
      installedPose: { pos: { x: GANTRY_X, y: PAD_CURB_Y + 2.17, z: 1.45 }, quat: Q_IDENTITY },
      massKg: 105,
      handledBy: 'ATLAS',
    },
    {
      id: 'gantry_crossarm_goab',
      label: 'H-Frame Crossarm + 15 kV 3-Pole GOAB Disconnect',
      role: 'GOAB_SWITCH',
      size: { x: 0.34, y: 0.42, z: 3.16 },
      stagedPose: { pos: { x: 1.25, y: KITTING_DECK_Y + 0.22, z: -6.96 }, quat: quatFromAxisAngle(0, 1, 0, Math.PI / 2) },
      installedPose: { pos: { x: GANTRY_X, y: GANTRY_CROSSARM_Y, z: 0.0 }, quat: Q_IDENTITY },
      massKg: 100,
      handledBy: 'COOP',
    },
  );

  (['A', 'B', 'C'] as const).forEach((ph, idx) => {
    const pIdx = idx as 0 | 1 | 2;
    const spanId = `hv_acsr_span_${ph.toLowerCase()}`;
    const dropId = `hv_dropper_${ph.toLowerCase()}`;
    components.push(
      {
        id: spanId,
        label: `Phase ${ph} 13.8 kV 1/0 AWG ACSR Overhead Span`,
        role: 'HV_ACSR_SPAN',
        size: { x: 5.75, y: 0.16, z: 0.04 },
        stagedPose: { pos: { x: -2.4, y: KITTING_DECK_Y + 0.05, z: -4.2 - idx * 0.06 }, quat: Q_IDENTITY },
        installedPose: { pos: evaluateAcsrCatenaryPoint(pIdx, 0.5), quat: Q_IDENTITY },
        massKg: 4.2,
        handledBy: 'COOP',
        phaseIndex: pIdx,
      },
      {
        id: dropId,
        label: `Phase ${ph} HV Jumper Dropper + 12-Ton Crimped Lug`,
        role: 'HV_DROPPER',
        size: { x: 1.65, y: 0.95, z: 0.04 },
        stagedPose: { pos: { x: -2.0, y: KITTING_DECK_Y + 0.05, z: -4.2 - idx * 0.06 }, quat: Q_IDENTITY },
        installedPose: { pos: evaluateHvDropperPoint(pIdx, 0.5), quat: Q_IDENTITY },
        massKg: 2.1,
        handledBy: 'DEX',
        phaseIndex: pIdx,
      },
    );
    joints.push({
      id: `hv_crimp_lug_${ph.toLowerCase()}`,
      componentId: dropId,
      label: `H${idx + 1} 12-Ton Hydraulic Compression Lug`,
      kind: 'ACSR_CRIMP',
      worldPos: { x: TX_HV_BUSHING_X, y: TX_HV_CAP_Y + 0.04, z: TX_HV_BUSHING_Z[pIdx] },
      driveAxis: { x: -1, y: 0, z: 0 },
      targetTorqueNm: 45,
      phaseIndex: pIdx,
    });
  });

  // =========================================================================
  // 10. FOUR 2,000 A LAMINATED COPPER EXPANSION SHUNTS + BELLEVILLE BUSWAY
  // =========================================================================
  (['A', 'B', 'C', 'N'] as const).forEach((ph, idx) => {
    const pIdx = idx as 0 | 1 | 2 | 3;
    const id = `lv_shunt_${ph.toLowerCase()}`;
    components.push({
      id,
      label: `LV Phase ${ph} Laminated Copper Expansion Shunt (2,000 A)`,
      role: 'LV_BUS_SHUNT',
      size: { x: 0.34, y: 0.1, z: 0.1 },
      stagedPose: { pos: { x: 2.1 + idx * 0.18, y: KITTING_DECK_Y + 0.08, z: -4.02 }, quat: Q_IDENTITY },
      installedPose: { pos: { x: 1.48, y: TX_LV_THROAT_Y, z: TX_LV_BUSHING_Z[pIdx] }, quat: Q_IDENTITY },
      massKg: 11.5,
      handledBy: 'DEX',
      targetTorqueNm: 54,
      phaseIndex: pIdx,
    });
    joints.push({
      id: `belleville_lv_${ph.toLowerCase()}`,
      componentId: id,
      label: `LV Phase ${ph} NEMA 4-Hole Belleville Bus Joint`,
      kind: 'BELLEVILLE_BUS',
      worldPos: { x: 1.48, y: TX_LV_THROAT_Y, z: TX_LV_BUSHING_Z[pIdx] },
      driveAxis: { x: 0, y: -1, z: 0 },
      targetTorqueNm: 54,
      phaseIndex: pIdx,
    });
  });

  return { components, joints };
}

const BUILT = buildComponentsAndJoints();
export const SUBSTATION_COMPONENTS: SubstationComponentSpec[] = BUILT.components;
export const SUBSTATION_JOINTS: BoltedJointSpec[] = BUILT.joints;

export const COMPONENT_MAP: Record<string, SubstationComponentSpec> = Object.fromEntries(
  SUBSTATION_COMPONENTS.map((c) => [c.id, c]),
);
export const JOINT_MAP: Record<string, BoltedJointSpec> = Object.fromEntries(
  SUBSTATION_JOINTS.map((j) => [j.id, j]),
);

/** Static world & perimeter heavy-equipment obstacle OBBs (Center transformer OBBs grow dynamically as modules are installed!) */
export const STATIC_SUBSTATION_OBBS: Obb3D[] = [
  {
    id: 'west_generator_container',
    owner: 'EQUIPMENT',
    center: { x: WEST_GEN_CENTER.x, y: 1.45, z: WEST_GEN_CENTER.z },
    halfExtents: { x: 1.22, y: 1.3, z: 3.05 },
    quat: Q_IDENTITY,
  },
  {
    id: 'east_switchboard',
    owner: 'EQUIPMENT',
    center: { x: EAST_SWBD_CENTER.x, y: 1.24, z: EAST_SWBD_CENTER.z },
    halfExtents: { x: 0.5, y: 1.08, z: 1.2 },
    quat: Q_IDENTITY,
  },
  {
    id: 'east_ops_cabin',
    owner: 'EQUIPMENT',
    center: { x: EAST_CABIN_CENTER.x, y: 1.58, z: EAST_CABIN_CENTER.z },
    halfExtents: { x: 2.1, y: 1.42, z: 1.5 },
    quat: Q_IDENTITY,
  },
  {
    id: 'east_pump_skid',
    owner: 'EQUIPMENT',
    center: { x: EAST_PUMP_CENTER.x, y: 1.05, z: EAST_PUMP_CENTER.z },
    halfExtents: { x: 1.9, y: 0.9, z: 1.1 },
    quat: Q_IDENTITY,
  },
  {
    id: 'kitting_skid_deck',
    owner: 'WORLD',
    center: { x: KITTING_SKID_CENTER.x, y: KITTING_DECK_Y / 2, z: KITTING_SKID_CENTER.z },
    halfExtents: { x: KITTING_W / 2, y: KITTING_DECK_Y / 2, z: KITTING_D / 2 },
    quat: Q_IDENTITY,
  },
];

/** Curated Camera Presets powering Auto-Follow Station Focus & manual EE inspection! */
export const SUBSTATION_CAMERA_PRESETS: CameraPresetSpec[] = [
  {
    id: 'FOCUS_YARD_WIDE',
    label: 'Full 3-Station Yard',
    station: 'YARD_WIDE',
    pos: { x: 4.0, y: 12.6, z: 30.8 },
    target: { x: 2.4, y: 1.55, z: -0.2 },
  },
  {
    id: 'FOCUS_WEST_GEN',
    label: '1 · West 13.8 kV Gen',
    station: 'WEST_GEN',
    pos: { x: -3.8, y: 3.4, z: 6.8 },
    target: { x: -8.15, y: 1.65, z: 0.65 },
  },
  {
    id: 'FOCUS_CENTER_PAD',
    label: '2 · Center Pad',
    station: 'CENTER_TX',
    pos: { x: 4.2, y: 4.7, z: 8.1 },
    target: { x: 0.05, y: 1.65, z: -0.35 },
  },
  {
    id: 'FOCUS_CENTER_CORE',
    label: 'Core & Panels',
    station: 'CENTER_TX',
    pos: { x: 2.95, y: 3.15, z: 5.05 },
    target: { x: 0.0, y: 1.38, z: -0.05 },
  },
  {
    id: 'FOCUS_CENTER_CLOSE',
    label: 'Bushings & Roof',
    station: 'CENTER_TX',
    pos: { x: -2.8, y: 4.35, z: 4.8 },
    target: { x: -0.2, y: 2.55, z: 0.0 },
  },
  {
    id: 'FOCUS_GANTRY_HV',
    label: '15 kV Gantry & GOAB',
    station: 'CENTER_TX',
    pos: { x: -5.1, y: 5.1, z: 6.2 },
    target: { x: -2.8, y: 3.85, z: 0.0 },
  },
  {
    id: 'FOCUS_LV_BUSWAY',
    label: '480 V Copper Busway',
    station: 'CENTER_TX',
    pos: { x: 3.3, y: 2.95, z: 4.5 },
    target: { x: 2.45, y: 1.65, z: 0.0 },
  },
  {
    id: 'FOCUS_EAST_FACILITY',
    label: '3 · East 480 V Facility',
    station: 'EAST_FACILITY',
    pos: { x: 9.8, y: 6.2, z: 13.8 },
    target: { x: 10.6, y: 2.05, z: -0.3 },
  },
];

export const CAMERA_PRESET_MAP: Record<string, CameraPresetSpec> = {
  ...Object.fromEntries(SUBSTATION_CAMERA_PRESETS.map((p) => [p.id, p])),
  FOCUS_CENTER_NETA: {
    id: 'FOCUS_CENTER_NETA',
    label: 'ANSI/NETA Testing',
    station: 'CENTER_TX',
    pos: { x: -2.2, y: 3.5, z: 6.5 },
    target: { x: 0.35, y: 1.85, z: 0.35 },
  },
};
