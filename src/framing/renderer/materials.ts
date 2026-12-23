import * as THREE from 'three';
import { createAprilTagTexture } from '../../flatpack/renderer/materials.ts';
import {
  APRON_BOTTOM_Z,
  APRON_CX,
  APRON_D,
  APRON_W,
  BUNK_CENTER,
  BUNK_SIZE,
  ROOM_CX,
  ROOM_CZ,
  ROOM_D,
  ROOM_W,
  SLAB_ANCHORS,
  WALL_H,
  WALL_T,
  WORKPAD_D,
  WORKPAD_W,
} from '../roomSpec.ts';

export { createAprilTagTexture };

function createDouglasFirTexture(pressureTreated = false): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = pressureTreated ? '#9d9c6c' : '#d6a66c';
  ctx.fillRect(0, 0, 512, 512);

  // Realistic kiln-dried Douglas fir grain bands
  for (let y = 0; y < 512; y += 2) {
    const wave = Math.sin(y * 0.052) * 10 + Math.cos(y * 0.019) * 6;
    const fine = Math.sin(y * 0.27) * 4;
    if (pressureTreated) {
      const r = Math.min(220, Math.max(110, Math.round(150 + wave + fine)));
      const g = Math.min(215, Math.max(115, Math.round(154 + wave * 0.9 + fine)));
      const b = Math.min(165, Math.max(76, Math.round(104 + wave * 0.65)));
      ctx.fillStyle = `rgb(${r},${g},${b})`;
    } else {
      const r = Math.min(242, Math.max(168, Math.round(214 + wave + fine)));
      const g = Math.min(204, Math.max(122, Math.round(166 + wave * 0.85 + fine * 0.7)));
      const b = Math.min(148, Math.max(72, Math.round(108 + wave * 0.65)));
      ctx.fillStyle = `rgb(${r},${g},${b})`;
    }
    ctx.fillRect(0, y, 512, 2);
  }

  // Organic wood fiber lines & occasional tight knot
  ctx.strokeStyle = pressureTreated ? 'rgba(65, 72, 42, 0.16)' : 'rgba(128, 76, 30, 0.14)';
  ctx.lineWidth = 1.1;
  for (let i = 0; i < 72; i++) {
    const y0 = (i * 23.7) % 512;
    ctx.beginPath();
    ctx.moveTo(0, y0);
    ctx.bezierCurveTo(160, y0 + Math.sin(i * 1.4) * 10, 350, y0 - Math.cos(i * 1.1) * 10, 512, y0);
    ctx.stroke();
  }

  // Incising staple marks on pressure-treated sole plates (real construction detail!)
  if (pressureTreated) {
    ctx.fillStyle = 'rgba(54, 62, 34, 0.26)';
    for (let x = 10; x < 512; x += 28) {
      for (let y = 8; y < 512; y += 22) {
        ctx.fillRect(x + ((y / 22) % 2) * 10, y, 9, 2);
      }
    }
  } else {
    // Small warm Douglas fir knots
    for (const [kx, ky, kr] of [
      [148, 174, 12],
      [392, 342, 10],
    ]) {
      const grad = ctx.createRadialGradient(kx, ky, 1, kx, ky, kr);
      grad.addColorStop(0, 'rgba(92, 52, 20, 0.55)');
      grad.addColorStop(0.65, 'rgba(130, 78, 34, 0.24)');
      grad.addColorStop(1, 'rgba(130, 78, 34, 0)');
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.ellipse(kx, ky, kr * 1.6, kr * 0.85, 0.15, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.anisotropy = 4;
  return tex;
}

/** High-resolution monolithic troweled concrete slab texture with 1:1 BIM floor chalk layout */
function createConcreteWorkpadTexture(): THREE.CanvasTexture {
  const W = 2048;
  const H = 1344;
  const canvas = document.createElement('canvas');
  canvas.width = W;
  canvas.height = H;
  const ctx = canvas.getContext('2d')!;

  // Base sunlit troweled cured concrete tone
  ctx.fillStyle = '#b8b4ac';
  ctx.fillRect(0, 0, W, H);

  // Subtle concrete troweling & aggregate mottling (deterministic pseudo-random)
  let seed = 48151623;
  const rnd = () => {
    seed = (seed * 1664525 + 1013904223) >>> 0;
    return seed / 4294967296;
  };
  for (let i = 0; i < 1600; i++) {
    const cx = rnd() * W;
    const cy = rnd() * H;
    const r = 14 + rnd() * 54;
    const light = rnd() > 0.5;
    ctx.fillStyle = light ? 'rgba(235, 232, 224, 0.055)' : 'rgba(130, 126, 118, 0.055)';
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fill();
  }

  // Helper: map world (x, z) on workpad to canvas pixels (u = (x + W/2)/W, v = (z + D/2)/D)
  const px = (wx: number) => ((wx + WORKPAD_W / 2) / WORKPAD_W) * W;
  const pz = (wz: number) => ((wz + WORKPAD_D / 2) / WORKPAD_D) * H;
  const scaleX = W / WORKPAD_W;
  const scaleZ = H / WORKPAD_D;

  // Saw-cut concrete control joints (every 2.9 m × 2.53 m)
  ctx.strokeStyle = 'rgba(84, 80, 74, 0.28)';
  ctx.lineWidth = 2;
  for (let wx = -2.9; wx <= 3.0; wx += 2.9) {
    ctx.beginPath();
    ctx.moveTo(px(wx), 0);
    ctx.lineTo(px(wx), H);
    ctx.stroke();
  }
  for (let wz = -1.9; wz <= 2.0; wz += 1.9) {
    ctx.beginPath();
    ctx.moveTo(0, pz(wz));
    ctx.lineTo(W, pz(wz));
    ctx.stroke();
  }

  // Subtle 1 m architectural survey ticks
  ctx.strokeStyle = 'rgba(71, 85, 105, 0.10)';
  ctx.lineWidth = 1;
  for (let wx = -5; wx <= 5; wx++) {
    ctx.beginPath();
    ctx.moveTo(px(wx), 0);
    ctx.lineTo(px(wx), H);
    ctx.stroke();
  }
  for (let wz = -3; wz <= 3; wz++) {
    ctx.beginPath();
    ctx.moveTo(0, pz(wz));
    ctx.lineTo(W, pz(wz));
    ctx.stroke();
  }

  // 1. WEST ZONE: 1:1 BIM ROBOT-PRINTED ROOM FOOTPRINT CHALK LINES (Dusty-style crisp cyan/blue!)
  const rx0 = ROOM_CX - ROOM_W / 2;
  const rx1 = ROOM_CX + ROOM_W / 2;
  const rz0 = ROOM_CZ - ROOM_D / 2;
  const rz1 = ROOM_CZ + ROOM_D / 2;

  // Subtle interior floor tint
  ctx.fillStyle = 'rgba(14, 165, 233, 0.045)';
  ctx.fillRect(px(rx0), pz(rz0), ROOM_W * scaleX, ROOM_D * scaleZ);

  // Exterior & interior sole-plate chalk lines (89 mm apart)
  ctx.strokeStyle = 'rgba(2, 132, 199, 0.72)';
  ctx.lineWidth = 3;
  ctx.strokeRect(px(rx0), pz(rz0), ROOM_W * scaleX, ROOM_D * scaleZ);
  ctx.lineWidth = 2;
  ctx.setLineDash([12, 8]);
  ctx.strokeRect(
    px(rx0 + WALL_T),
    pz(rz0 + WALL_T),
    (ROOM_W - 2 * WALL_T) * scaleX,
    (ROOM_D - 2 * WALL_T) * scaleZ,
  );
  ctx.setLineDash([]);

  // Door RO floor hatch & clearance arc on South Wall (x in [-2.185, -1.215], z = +1.525)
  ctx.fillStyle = 'rgba(16, 185, 129, 0.16)';
  ctx.fillRect(px(-2.185), pz(rz1 - WALL_T - 0.05), 0.97 * scaleX, (WALL_T + 0.12) * scaleZ);
  ctx.strokeStyle = 'rgba(16, 185, 129, 0.72)';
  ctx.lineWidth = 2.5;
  ctx.setLineDash([8, 6]);
  ctx.beginPath();
  ctx.arc(px(-2.185), pz(rz1), 0.95 * scaleX, -Math.PI / 2, 0);
  ctx.stroke();
  ctx.setLineDash([]);

  // 13 Concrete Slab Anchor drill targets printed directly onto the chalk line!
  for (const a of SLAB_ANCHORS) {
    const ax = px(a.worldPos.x);
    const az = pz(a.worldPos.z);
    ctx.strokeStyle = 'rgba(220, 38, 38, 0.8)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(ax, az, 8, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(ax - 11, az);
    ctx.lineTo(ax + 11, az);
    ctx.moveTo(ax, az - 11);
    ctx.lineTo(ax, az + 11);
    ctx.stroke();
  }

  // Room footprint BIM stencil label
  ctx.fillStyle = 'rgba(15, 23, 42, 0.62)';
  ctx.font = '700 22px JetBrains Mono, monospace';
  ctx.fillText('ROOM SLAB FOOTPRINT · 3.66 m × 3.05 m (12′ × 10′)', px(rx0 + 0.18), pz(ROOM_CZ - 0.12));
  ctx.font = '600 16px JetBrains Mono, monospace';
  ctx.fillStyle = 'rgba(2, 132, 199, 0.78)';
  ctx.fillText('13× 1/2" TITEN HD ANCHOR TARGETS · IRC R403.1.6', px(rx0 + 0.18), pz(ROOM_CZ + 0.16));
  ctx.fillStyle = 'rgba(5, 150, 105, 0.85)';
  ctx.fillText('SOUTH DOORWAY 0.97 m × 2.09 m', px(-2.22), pz(rz1 + 0.28));

  // 2. EAST ZONE: FLAT ASSEMBLY APRON (amber safety border + 16" OC stud layout ticks!)
  const ax0 = APRON_CX - APRON_W / 2;
  const az0 = APRON_BOTTOM_Z - WALL_H - 0.18;
  ctx.fillStyle = 'rgba(245, 158, 11, 0.055)';
  ctx.fillRect(px(ax0), pz(az0), APRON_W * scaleX, APRON_D * scaleZ);
  ctx.strokeStyle = 'rgba(217, 119, 6, 0.75)';
  ctx.lineWidth = 3.5;
  ctx.strokeRect(px(ax0), pz(az0), APRON_W * scaleX, APRON_D * scaleZ);

  // 16" OC (0.406 m) stud registration ticks across Flat Assembly Apron
  ctx.strokeStyle = 'rgba(180, 83, 9, 0.34)';
  ctx.lineWidth = 1.8;
  for (let u = -1.83; u <= 1.84; u += 0.406) {
    const tx = px(APRON_CX + u);
    ctx.beginPath();
    ctx.moveTo(tx, pz(APRON_BOTTOM_Z));
    ctx.lineTo(tx, pz(APRON_BOTTOM_Z - WALL_H));
    ctx.stroke();
  }
  ctx.fillStyle = 'rgba(146, 64, 14, 0.78)';
  ctx.font = '700 21px JetBrains Mono, monospace';
  ctx.fillText('FLAT ASSEMBLY APRON (16" OC DATUM JIG)', px(ax0 + 0.14), pz(APRON_BOTTOM_Z + 0.28));

  // 3. NORTH-EAST ZONE: JIS TIMBER KITTING BUNK PAD
  ctx.strokeStyle = 'rgba(51, 65, 85, 0.65)';
  ctx.lineWidth = 3;
  ctx.strokeRect(
    px(BUNK_CENTER.x - BUNK_SIZE.x / 2),
    pz(BUNK_CENTER.z - BUNK_SIZE.z / 2),
    BUNK_SIZE.x * scaleX,
    BUNK_SIZE.z * scaleZ,
  );
  ctx.fillStyle = 'rgba(30, 41, 59, 0.72)';
  ctx.font = '700 17px JetBrains Mono, monospace';
  ctx.fillText('JIS TIMBER KITTING BUNK · 2×4 / 2×8', px(BUNK_CENTER.x - 1.35), pz(BUNK_CENTER.z - 0.44));

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

function createGravelGroundTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;
  ctx.fillStyle = '#8d887f';
  ctx.fillRect(0, 0, 512, 512);

  let s = 133791;
  const rnd = () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
  for (let i = 0; i < 6500; i++) {
    const x = rnd() * 512;
    const y = rnd() * 512;
    const sz = 1.5 + rnd() * 3.5;
    const v = Math.round(108 + rnd() * 62);
    ctx.fillStyle = `rgb(${v + 5}, ${v + 1}, ${v - 7})`;
    ctx.fillRect(x, y, sz, sz);
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(16, 16);
  tex.anisotropy = 4;
  return tex;
}

export class FramingMaterials {
  public readonly douglasFir: THREE.MeshStandardMaterial;
  public readonly pressureTreated: THREE.MeshStandardMaterial;
  public readonly concreteWorkpad: THREE.MeshStandardMaterial;
  public readonly concreteSide: THREE.MeshStandardMaterial;
  public readonly gravelGround: THREE.MeshStandardMaterial;

  public readonly galvSteel: THREE.MeshStandardMaterial;
  public readonly libStrapSteel: THREE.MeshStandardMaterial;
  public readonly kickerAmberSteel: THREE.MeshStandardMaterial;
  public readonly thresholdBarSteel: THREE.MeshStandardMaterial;
  public readonly bunkFrame: THREE.MeshStandardMaterial;

  // ATLAS-FRAME Coarse Robot Palette
  public readonly atlasAmber: THREE.MeshStandardMaterial;
  public readonly atlasSlate: THREE.MeshStandardMaterial;
  public readonly atlasDark: THREE.MeshStandardMaterial;
  public readonly hydraulicChrome: THREE.MeshStandardMaterial;
  public readonly rubberPad: THREE.MeshStandardMaterial;

  // DEX-FRAME Fine Robot Palette
  public readonly dexShell: THREE.MeshStandardMaterial;
  public readonly dexSlate: THREE.MeshStandardMaterial;
  public readonly dexJoint: THREE.MeshStandardMaterial;
  public readonly dexLeftCyan: THREE.MeshStandardMaterial;
  public readonly dexRightAmber: THREE.MeshStandardMaterial;
  public readonly drillTeal: THREE.MeshStandardMaterial;
  public readonly angleDriverViolet: THREE.MeshStandardMaterial;

  // Hardware & Effects
  public readonly sdwsScrewGold: THREE.MeshStandardMaterial;
  public readonly anchorHexSteel: THREE.MeshStandardMaterial;
  public readonly screwDroppedGlow: THREE.MeshStandardMaterial;
  public readonly faultTimberHighlight: THREE.MeshStandardMaterial;
  public readonly ghostWire: THREE.MeshBasicMaterial;
  public readonly capsuleOverlayMat: THREE.MeshBasicMaterial;
  public readonly dustPuffMat: THREE.MeshBasicMaterial;

  constructor() {
    const firTex = createDouglasFirTexture(false);
    const ptTex = createDouglasFirTexture(true);
    const padTex = createConcreteWorkpadTexture();
    const gravelTex = createGravelGroundTexture();

    this.douglasFir = new THREE.MeshStandardMaterial({
      map: firTex,
      roughness: 0.72,
      metalness: 0.02,
    });
    this.pressureTreated = new THREE.MeshStandardMaterial({
      map: ptTex,
      roughness: 0.78,
      metalness: 0.02,
    });
    this.concreteWorkpad = new THREE.MeshStandardMaterial({
      map: padTex,
      roughness: 0.86,
      metalness: 0.03,
    });
    this.concreteSide = new THREE.MeshStandardMaterial({
      color: '#9e9a92',
      roughness: 0.92,
      metalness: 0.02,
    });
    this.gravelGround = new THREE.MeshStandardMaterial({
      map: gravelTex,
      roughness: 0.96,
      metalness: 0.01,
    });

    this.galvSteel = new THREE.MeshStandardMaterial({
      color: '#cbd5e1',
      roughness: 0.32,
      metalness: 0.82,
    });
    this.libStrapSteel = new THREE.MeshStandardMaterial({
      color: '#e2e8f0',
      roughness: 0.24,
      metalness: 0.88,
    });
    this.kickerAmberSteel = new THREE.MeshStandardMaterial({
      color: '#ea580c',
      roughness: 0.38,
      metalness: 0.56,
    });
    this.thresholdBarSteel = new THREE.MeshStandardMaterial({
      color: '#64748b',
      roughness: 0.34,
      metalness: 0.86,
    });
    this.bunkFrame = new THREE.MeshStandardMaterial({
      color: '#334155',
      roughness: 0.52,
      metalness: 0.68,
    });

    this.atlasAmber = new THREE.MeshStandardMaterial({
      color: '#eab308',
      roughness: 0.34,
      metalness: 0.32,
    });
    this.atlasSlate = new THREE.MeshStandardMaterial({
      color: '#283344',
      roughness: 0.42,
      metalness: 0.62,
    });
    this.atlasDark = new THREE.MeshStandardMaterial({
      color: '#111827',
      roughness: 0.48,
      metalness: 0.55,
    });
    this.hydraulicChrome = new THREE.MeshStandardMaterial({
      color: '#f1f5f9',
      roughness: 0.14,
      metalness: 0.95,
    });
    this.rubberPad = new THREE.MeshStandardMaterial({
      color: '#1f2937',
      roughness: 0.92,
      metalness: 0.05,
    });

    this.dexShell = new THREE.MeshStandardMaterial({
      color: '#edf2f7',
      roughness: 0.28,
      metalness: 0.18,
    });
    this.dexSlate = new THREE.MeshStandardMaterial({
      color: '#1e293b',
      roughness: 0.36,
      metalness: 0.64,
    });
    this.dexJoint = new THREE.MeshStandardMaterial({
      color: '#3b4a62',
      roughness: 0.3,
      metalness: 0.76,
    });
    this.dexLeftCyan = new THREE.MeshStandardMaterial({
      color: '#0ea5e9',
      roughness: 0.3,
      metalness: 0.38,
    });
    this.dexRightAmber = new THREE.MeshStandardMaterial({
      color: '#f59e0b',
      roughness: 0.3,
      metalness: 0.38,
    });
    this.drillTeal = new THREE.MeshStandardMaterial({
      color: '#0d9488',
      roughness: 0.34,
      metalness: 0.35,
    });
    this.angleDriverViolet = new THREE.MeshStandardMaterial({
      color: '#0284c7',
      roughness: 0.32,
      metalness: 0.42,
    });

    this.sdwsScrewGold = new THREE.MeshStandardMaterial({
      color: '#d4a336',
      roughness: 0.26,
      metalness: 0.88,
    });
    this.anchorHexSteel = new THREE.MeshStandardMaterial({
      color: '#94a3b8',
      roughness: 0.24,
      metalness: 0.92,
    });
    this.screwDroppedGlow = new THREE.MeshStandardMaterial({
      color: '#fca5a5',
      emissive: '#ef4444',
      emissiveIntensity: 0.85,
      roughness: 0.24,
      metalness: 0.72,
    });
    this.faultTimberHighlight = new THREE.MeshStandardMaterial({
      color: '#fca5a5',
      emissive: '#ef4444',
      emissiveIntensity: 0.35,
      roughness: 0.55,
      metalness: 0.1,
    });
    this.ghostWire = new THREE.MeshBasicMaterial({
      color: '#0284c7',
      wireframe: true,
      transparent: true,
      opacity: 0.14,
      depthWrite: false,
    });
    this.capsuleOverlayMat = new THREE.MeshBasicMaterial({
      color: '#22c55e',
      wireframe: true,
      transparent: true,
      opacity: 0.38,
      depthWrite: false,
    });
    this.dustPuffMat = new THREE.MeshBasicMaterial({
      color: '#e2e8f0',
      transparent: true,
      opacity: 0.55,
      depthWrite: false,
    });
  }
}
