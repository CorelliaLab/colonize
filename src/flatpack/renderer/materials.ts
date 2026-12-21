import * as THREE from 'three';

function createBirchWoodTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 512;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#dcb98a';
  ctx.fillRect(0, 0, 512, 512);

  // Subtle warm Scandinavian birch plywood grain lines
  for (let y = 0; y < 512; y += 2) {
    const wave = Math.sin(y * 0.045) * 8 + Math.cos(y * 0.017) * 5;
    const tone = Math.floor(196 + wave + (Math.sin(y * 0.31) > 0.4 ? 6 : -4));
    ctx.fillStyle = `rgb(${Math.min(242, tone + 22)}, ${Math.min(218, tone - 6)}, ${Math.min(176, tone - 46)})`;
    ctx.fillRect(0, y, 512, 2);
  }

  // Fine organic wood fiber streaks
  ctx.strokeStyle = 'rgba(130, 88, 46, 0.12)';
  ctx.lineWidth = 1;
  for (let i = 0; i < 65; i++) {
    const y0 = (i * 19.3) % 512;
    ctx.beginPath();
    ctx.moveTo(0, y0);
    ctx.bezierCurveTo(170, y0 + Math.sin(i) * 9, 340, y0 - Math.cos(i) * 9, 512, y0);
    ctx.stroke();
  }

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.anisotropy = 4;
  return tex;
}

function createWorkbenchGridTexture(): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 1024;
  canvas.height = 512;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#1d2633';
  ctx.fillRect(0, 0, 1024, 512);

  // Subtle 50mm & 100mm laser-etched metrology grid lines
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
  ctx.lineWidth = 1;
  for (let x = 0; x <= 1024; x += 24) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, 512);
    ctx.stroke();
  }
  for (let y = 0; y <= 512; y += 24) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(1024, y);
    ctx.stroke();
  }

  ctx.strokeStyle = 'rgba(56, 189, 248, 0.24)';
  ctx.lineWidth = 1.5;
  for (let x = 0; x <= 1024; x += 96) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, 512);
    ctx.stroke();
  }
  for (let y = 0; y <= 512; y += 96) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(1024, y);
    ctx.stroke();
  }

  // Staging bay zone labels painted neatly onto tabletop surface (exact UV match to 2.32m × 0.88m bench!)
  ctx.strokeStyle = 'rgba(245, 158, 11, 0.58)';
  ctx.lineWidth = 3;
  ctx.strokeRect(24, 96, 156, 336); // Left Rotated Kitting Stack (x in [-1.09, -0.79])
  ctx.strokeRect(666, 36, 304, 434); // Right Kitting & Sub-B Park Bay (x in [+0.36, +1.00])

  ctx.fillStyle = 'rgba(245, 158, 11, 0.84)';
  ctx.font = '600 15px JetBrains Mono, monospace';
  ctx.fillText('KIT STACK L', 44, 82);
  ctx.fillText('KITTING / SUB-B PARK R', 706, 26);

  ctx.fillStyle = 'rgba(56, 189, 248, 0.78)';
  ctx.fillText('DATUM ASSEMBLY PLATEN', 404, 482);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}

/** Generate a crisp deterministic AprilTag 36h11-style fiducial sticker texture */
export function createAprilTagTexture(tagId: number): THREE.CanvasTexture {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 128;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(0, 0, 128, 128);
  ctx.fillStyle = '#0f172a';
  ctx.fillRect(10, 10, 108, 108);

  const cell = 14;
  let seed = tagId * 2654435761;
  for (let r = 0; r < 6; r++) {
    for (let c = 0; c < 6; c++) {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      const bit = (seed >>> 24) & 1;
      ctx.fillStyle = bit ? '#f8fafc' : '#0f172a';
      ctx.fillRect(22 + c * cell, 22 + r * cell, cell, cell);
    }
  }

  ctx.fillStyle = '#0f172a';
  ctx.font = '700 10px monospace';
  ctx.fillText(`TAG-${tagId}`, 40, 125);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

export class FlatpackMaterials {
  public readonly birchWood: THREE.MeshStandardMaterial;
  public readonly backBoard: THREE.MeshStandardMaterial;
  public readonly benchTop: THREE.MeshStandardMaterial;
  public readonly benchLeg: THREE.MeshStandardMaterial;
  public readonly platenAnodized: THREE.MeshStandardMaterial;
  public readonly robotShell: THREE.MeshStandardMaterial;
  public readonly robotDark: THREE.MeshStandardMaterial;
  public readonly robotJoint: THREE.MeshStandardMaterial;
  public readonly armAccentLeft: THREE.MeshStandardMaterial;
  public readonly armAccentRight: THREE.MeshStandardMaterial;
  public readonly steelBrushed: THREE.MeshStandardMaterial;
  public readonly chromeBit: THREE.MeshStandardMaterial;
  public readonly driverYellow: THREE.MeshStandardMaterial;
  public readonly angleDriverTeal: THREE.MeshStandardMaterial;
  public readonly gripPadOrange: THREE.MeshStandardMaterial;
  public readonly pilotHoleDark: THREE.MeshStandardMaterial;
  public readonly screwSteel: THREE.MeshStandardMaterial;
  public readonly screwDroppedGlow: THREE.MeshStandardMaterial;
  public readonly faultHighlight: THREE.MeshStandardMaterial;
  public readonly ghostWire: THREE.MeshBasicMaterial;
  public readonly capsuleOverlayMat: THREE.MeshBasicMaterial;
  public readonly floorLab: THREE.MeshStandardMaterial;

  constructor() {
    const woodTex = createBirchWoodTexture();
    const benchTex = createWorkbenchGridTexture();

    this.birchWood = new THREE.MeshStandardMaterial({
      map: woodTex,
      roughness: 0.62,
      metalness: 0.02,
    });
    this.backBoard = new THREE.MeshStandardMaterial({
      color: '#c9a679',
      map: woodTex,
      roughness: 0.72,
      metalness: 0.02,
    });
    this.benchTop = new THREE.MeshStandardMaterial({
      map: benchTex,
      roughness: 0.56,
      metalness: 0.18,
    });
    this.benchLeg = new THREE.MeshStandardMaterial({
      color: '#1e293b',
      roughness: 0.45,
      metalness: 0.65,
    });
    this.platenAnodized = new THREE.MeshStandardMaterial({
      color: '#283548',
      roughness: 0.34,
      metalness: 0.72,
    });
    this.robotShell = new THREE.MeshStandardMaterial({
      color: '#e8eef5',
      roughness: 0.28,
      metalness: 0.18,
    });
    this.robotDark = new THREE.MeshStandardMaterial({
      color: '#1b2432',
      roughness: 0.38,
      metalness: 0.58,
    });
    this.robotJoint = new THREE.MeshStandardMaterial({
      color: '#334155',
      roughness: 0.3,
      metalness: 0.76,
    });
    this.armAccentLeft = new THREE.MeshStandardMaterial({
      color: '#0ea5e9',
      roughness: 0.32,
      metalness: 0.35,
    });
    this.armAccentRight = new THREE.MeshStandardMaterial({
      color: '#f59e0b',
      roughness: 0.32,
      metalness: 0.35,
    });
    this.steelBrushed = new THREE.MeshStandardMaterial({
      color: '#94a3b8',
      roughness: 0.28,
      metalness: 0.85,
    });
    this.chromeBit = new THREE.MeshStandardMaterial({
      color: '#e2e8f0',
      roughness: 0.16,
      metalness: 0.94,
    });
    this.driverYellow = new THREE.MeshStandardMaterial({
      color: '#f59e0b',
      roughness: 0.34,
      metalness: 0.28,
    });
    this.angleDriverTeal = new THREE.MeshStandardMaterial({
      color: '#14b8a6',
      roughness: 0.32,
      metalness: 0.36,
    });
    this.gripPadOrange = new THREE.MeshStandardMaterial({
      color: '#f97316',
      roughness: 0.82,
      metalness: 0.05,
    });
    this.pilotHoleDark = new THREE.MeshStandardMaterial({
      color: '#3b2716',
      roughness: 0.92,
      metalness: 0.05,
    });
    this.screwSteel = new THREE.MeshStandardMaterial({
      color: '#cbd5e1',
      roughness: 0.22,
      metalness: 0.92,
    });
    this.screwDroppedGlow = new THREE.MeshStandardMaterial({
      color: '#fca5a5',
      emissive: '#ef4444',
      emissiveIntensity: 0.65,
      roughness: 0.25,
      metalness: 0.7,
    });
    this.faultHighlight = new THREE.MeshStandardMaterial({
      color: '#ef4444',
      emissive: '#dc2626',
      emissiveIntensity: 0.65,
      roughness: 0.4,
    });
    this.ghostWire = new THREE.MeshBasicMaterial({
      color: '#38bdf8',
      transparent: true,
      opacity: 0.11,
      depthWrite: false,
    });
    this.capsuleOverlayMat = new THREE.MeshBasicMaterial({
      color: '#22d3ee',
      wireframe: true,
      transparent: true,
      opacity: 0.32,
    });
    this.floorLab = new THREE.MeshStandardMaterial({
      color: '#cbd5e1',
      roughness: 0.82,
      metalness: 0.04,
    });
  }
}
