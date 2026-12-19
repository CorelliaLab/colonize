import * as THREE from 'three';
import type { MaterialTag } from '../types.ts';

function makeCanvas(w: number, h: number): [HTMLCanvasElement, CanvasRenderingContext2D] {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  const ctx = c.getContext('2d')!;
  return [c, ctx];
}

function seededRand(seed: number): () => number {
  let s = seed >>> 0;
  return () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
}

function createWoodTexture(baseHex: string, grainHex: string, seed: number): THREE.CanvasTexture {
  const [c, ctx] = makeCanvas(512, 512);
  const rand = seededRand(seed);
  ctx.fillStyle = baseHex;
  ctx.fillRect(0, 0, 512, 512);

  // Layered longitudinal fibers & growth rings
  for (let i = 0; i < 160; i++) {
    const x = rand() * 512;
    const w = 1 + rand() * 4;
    ctx.fillStyle = grainHex;
    ctx.globalAlpha = 0.08 + rand() * 0.16;
    ctx.fillRect(x, 0, w, 512);
  }
  // Subtle organic wave streaks
  ctx.globalAlpha = 0.14;
  ctx.strokeStyle = grainHex;
  for (let i = 0; i < 36; i++) {
    ctx.lineWidth = 1 + rand() * 2.5;
    ctx.beginPath();
    const baseX = rand() * 512;
    for (let y = 0; y <= 512; y += 32) {
      const ox = Math.sin(y * 0.02 + i) * 6;
      if (y === 0) ctx.moveTo(baseX + ox, y);
      else ctx.lineTo(baseX + ox, y);
    }
    ctx.stroke();
  }
  // 2-3 realistic timber knots
  for (let k = 0; k < 3; k++) {
    const kx = 60 + rand() * 392;
    const ky = 60 + rand() * 392;
    const kr = 8 + rand() * 14;
    const g = ctx.createRadialGradient(kx, ky, 1, kx, ky, kr);
    g.addColorStop(0, 'rgba(58,34,16,0.55)');
    g.addColorStop(0.55, 'rgba(92,56,28,0.28)');
    g.addColorStop(1, 'rgba(92,56,28,0)');
    ctx.globalAlpha = 1;
    ctx.fillStyle = g;
    ctx.beginPath();
    ctx.ellipse(kx, ky, kr * 0.7, kr * 1.4, 0, 0, Math.PI * 2);
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.anisotropy = 8;
  return tex;
}

function createConcreteTexture(
  baseRgb: [number, number, number],
  formLines: boolean,
  seed: number,
): THREE.CanvasTexture {
  const [c, ctx] = makeCanvas(512, 512);
  const rand = seededRand(seed);
  ctx.fillStyle = `rgb(${baseRgb[0]},${baseRgb[1]},${baseRgb[2]})`;
  ctx.fillRect(0, 0, 512, 512);

  // Mineral aggregate speckle & trowel mottling
  for (let i = 0; i < 4200; i++) {
    const x = rand() * 512;
    const y = rand() * 512;
    const sz = 1 + rand() * 4;
    const delta = Math.floor((rand() - 0.5) * 34);
    ctx.fillStyle = `rgb(${Math.min(255, Math.max(0, baseRgb[0] + delta))},${Math.min(255, Math.max(0, baseRgb[1] + delta))},${Math.min(255, Math.max(0, baseRgb[2] + delta))})`;
    ctx.globalAlpha = 0.35;
    ctx.fillRect(x, y, sz, sz);
  }
  // Large subtle hydration patches
  for (let i = 0; i < 24; i++) {
    const x = rand() * 512;
    const y = rand() * 512;
    const r = 30 + rand() * 75;
    const g = ctx.createRadialGradient(x, y, 2, x, y, r);
    const dark = rand() > 0.5;
    g.addColorStop(0, dark ? 'rgba(30,36,42,0.14)' : 'rgba(235,238,242,0.12)');
    g.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.globalAlpha = 1;
    ctx.fillStyle = g;
    ctx.fillRect(x - r, y - r, r * 2, r * 2);
  }

  if (formLines) {
    // Architectural cast-in-place board joints & tie holes
    ctx.globalAlpha = 0.25;
    ctx.strokeStyle = '#363c42';
    ctx.lineWidth = 2;
    for (let y = 128; y < 512; y += 128) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(512, y);
      ctx.stroke();
    }
    ctx.fillStyle = '#2d3338';
    for (let y = 64; y < 512; y += 128) {
      for (let x = 64; x < 512; x += 128) {
        ctx.beginPath();
        ctx.arc(x, y, 4, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.anisotropy = 8;
  return tex;
}

function createGroundTexture(kind: 'OUTDOOR_SITE' | 'FACTORY_CELL' | 'DUAL_HYBRID'): THREE.CanvasTexture {
  const [c, ctx] = makeCanvas(1024, 1024);
  const rand = seededRand(kind === 'FACTORY_CELL' ? 99 : 41);

  if (kind === 'FACTORY_CELL') {
    ctx.fillStyle = '#cbd5e1';
    ctx.fillRect(0, 0, 1024, 1024);
    ctx.strokeStyle = 'rgba(71, 85, 105, 0.22)';
    ctx.lineWidth = 2;
    for (let i = 0; i <= 1024; i += 64) {
      ctx.beginPath();
      ctx.moveTo(i, 0);
      ctx.lineTo(i, 1024);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(0, i);
      ctx.lineTo(1024, i);
      ctx.stroke();
    }
    // Subtle epoxy sheen mottling
    for (let i = 0; i < 600; i++) {
      ctx.fillStyle = rand() > 0.5 ? 'rgba(255,255,255,0.08)' : 'rgba(100,116,139,0.08)';
      ctx.fillRect(rand() * 1024, rand() * 1024, 8 + rand() * 24, 8 + rand() * 24);
    }
  } else {
    // Compacted earthy gravel / construction yard soil
    ctx.fillStyle = '#8b7b66';
    ctx.fillRect(0, 0, 1024, 1024);
    for (let i = 0; i < 14000; i++) {
      const x = rand() * 1024;
      const y = rand() * 1024;
      const sz = 1 + rand() * 4.5;
      const v = Math.floor(rand() * 46 - 23);
      ctx.fillStyle = `rgb(${138 + v},${122 + v},${101 + v})`;
      ctx.globalAlpha = 0.5;
      ctx.fillRect(x, y, sz, sz);
    }
    // Subtle tire compaction tracks
    ctx.globalAlpha = 0.08;
    ctx.fillStyle = '#3a3026';
    for (let y = 180; y < 900; y += 220) {
      ctx.fillRect(0, y, 1024, 24);
    }
  }

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(6, 6);
  tex.anisotropy = 8;
  return tex;
}

export function createBimFloorPrintTexture(): THREE.CanvasTexture {
  const [c, ctx] = makeCanvas(1024, 820);
  ctx.clearRect(0, 0, 1024, 820);

  // Dusty Robotics style cyan + chalk white 1:1 BIM floor layout lines
  ctx.strokeStyle = 'rgba(14, 165, 233, 0.92)';
  ctx.lineWidth = 6;
  ctx.strokeRect(32, 32, 960, 756);

  // Wall plate footprints
  ctx.strokeStyle = 'rgba(248, 250, 252, 0.85)';
  ctx.setLineDash([16, 10]);
  ctx.lineWidth = 4;
  ctx.strokeRect(32, 32, 960, 48); // Back wet wall
  ctx.strokeRect(32, 32, 48, 756); // West window wall
  ctx.strokeRect(32, 740, 390, 48); // Front wall left
  ctx.strokeRect(720, 740, 272, 48); // Front wall right
  ctx.setLineDash([]);

  // Door swing arc
  ctx.strokeStyle = 'rgba(14, 165, 233, 0.8)';
  ctx.lineWidth = 4;
  ctx.beginPath();
  ctx.arc(425, 745, 280, -Math.PI * 0.5, 0);
  ctx.stroke();

  // Fixture callouts & crosshairs
  ctx.fillStyle = 'rgba(14, 165, 233, 0.95)';
  ctx.font = 'bold 26px "JetBrains Mono", monospace';
  ctx.fillText('BIM FLOOR PRINT · ACI 117 PASS', 340, 415);
  ctx.font = 'bold 22px "JetBrains Mono", monospace';
  ctx.fillText('SHOWER PAN 920×1020', 95, 210);
  ctx.fillText('WC Ø100', 515, 195);
  ctx.fillText('VANITY 860', 775, 195);
  ctx.fillText('RO 920 DOOR', 470, 720);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

export function createHazardStripeTexture(): THREE.CanvasTexture {
  const [c, ctx] = makeCanvas(256, 256);
  ctx.fillStyle = '#eab308';
  ctx.fillRect(0, 0, 256, 256);
  ctx.fillStyle = '#18181b';
  for (let i = -256; i < 512; i += 48) {
    ctx.beginPath();
    ctx.moveTo(i, 0);
    ctx.lineTo(i + 24, 0);
    ctx.lineTo(i - 232, 256);
    ctx.lineTo(i - 256, 256);
    ctx.closePath();
    ctx.fill();
  }
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  return tex;
}

export class MaterialLibrary {
  private map = new Map<MaterialTag, THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial>();
  public readonly groundOutdoor: THREE.MeshStandardMaterial;
  public readonly groundFactory: THREE.MeshStandardMaterial;
  public readonly hazardMaterial: THREE.MeshStandardMaterial;
  public readonly ghostMaterial: THREE.MeshStandardMaterial;
  public readonly faultMaterial: THREE.MeshStandardMaterial;

  constructor() {
    const texStud = createWoodTexture('#d8a76c', '#9c6630', 11);
    const texPlate = createWoodTexture('#8a9a69', '#4c5b37', 17); // Pressure-treated green-tint lumber
    const texForm = createWoodTexture('#b88952', '#7d5427', 23);
    const texPanel = createWoodTexture('#c79662', '#8f5d32', 31);
    const texDoor = createWoodTexture('#9e683b', '#5d3719', 37);
    const texConcCured = createConcreteTexture([172, 177, 182], false, 43);
    const texConcAged = createConcreteTexture([132, 136, 138], true, 53);
    const texConcWet = createConcreteTexture([78, 86, 94], false, 61);
    const texGravel = createConcreteTexture([118, 114, 108], false, 71);

    this.map.set(
      'WOOD_STUD',
      new THREE.MeshStandardMaterial({ map: texStud, roughness: 0.78, metalness: 0.02 }),
    );
    this.map.set(
      'WOOD_PLATE',
      new THREE.MeshStandardMaterial({ map: texPlate, roughness: 0.84, metalness: 0.02 }),
    );
    this.map.set(
      'WOOD_FORM',
      new THREE.MeshStandardMaterial({ map: texForm, roughness: 0.85, metalness: 0.02 }),
    );
    this.map.set(
      'WOOD_PANEL',
      new THREE.MeshStandardMaterial({ map: texPanel, roughness: 0.48, metalness: 0.04 }),
    );
    this.map.set(
      'WOOD_DOOR',
      new THREE.MeshStandardMaterial({ map: texDoor, roughness: 0.44, metalness: 0.05 }),
    );
    this.map.set(
      'SHIM_OAK',
      new THREE.MeshStandardMaterial({ color: '#e2b678', roughness: 0.72, metalness: 0.0 }),
    );
    this.map.set(
      'REBAR',
      new THREE.MeshStandardMaterial({ color: '#5c463d', roughness: 0.65, metalness: 0.78 }),
    );
    this.map.set(
      'CONCRETE_WET',
      new THREE.MeshStandardMaterial({ map: texConcWet, roughness: 0.16, metalness: 0.08 }),
    );
    this.map.set(
      'CONCRETE_CURED',
      new THREE.MeshStandardMaterial({ map: texConcCured, roughness: 0.88, metalness: 0.03 }),
    );
    this.map.set(
      'CONCRETE_AGED',
      new THREE.MeshStandardMaterial({ map: texConcAged, roughness: 0.92, metalness: 0.04 }),
    );
    this.map.set(
      'STEEL_GALV',
      new THREE.MeshStandardMaterial({ color: '#c4cdd6', roughness: 0.34, metalness: 0.82 }),
    );
    this.map.set(
      'STEEL_DARK',
      new THREE.MeshStandardMaterial({ color: '#27313d', roughness: 0.42, metalness: 0.72 }),
    );
    this.map.set(
      'STEEL_YELLOW',
      new THREE.MeshStandardMaterial({ color: '#eab308', roughness: 0.34, metalness: 0.25 }),
    );
    this.map.set(
      'PVC_WHITE',
      new THREE.MeshStandardMaterial({ color: '#f1f5f9', roughness: 0.26, metalness: 0.04 }),
    );
    this.map.set(
      'PEX_RED',
      new THREE.MeshStandardMaterial({ color: '#dc2626', roughness: 0.32, metalness: 0.06 }),
    );
    this.map.set(
      'PEX_BLUE',
      new THREE.MeshStandardMaterial({ color: '#0284c7', roughness: 0.32, metalness: 0.06 }),
    );
    this.map.set(
      'COPPER',
      new THREE.MeshStandardMaterial({ color: '#c87547', roughness: 0.24, metalness: 0.92 }),
    );
    this.map.set(
      'EMT_CONDUIT',
      new THREE.MeshStandardMaterial({ color: '#a8b4c0', roughness: 0.26, metalness: 0.88 }),
    );
    this.map.set(
      'WIRE_YELLOW',
      new THREE.MeshStandardMaterial({ color: '#facc15', roughness: 0.38, metalness: 0.08 }),
    );
    this.map.set(
      'WIRE_BLACK',
      new THREE.MeshStandardMaterial({ color: '#18181b', roughness: 0.45, metalness: 0.1 }),
    );
    this.map.set(
      'PORCELAIN',
      new THREE.MeshPhysicalMaterial({
        color: '#f8fafc',
        roughness: 0.12,
        metalness: 0.02,
        clearcoat: 0.85,
        clearcoatRoughness: 0.08,
      }),
    );
    this.map.set(
      'GLASS',
      new THREE.MeshPhysicalMaterial({
        color: '#dbeafe',
        roughness: 0.06,
        metalness: 0.05,
        transparent: true,
        opacity: 0.42,
        clearcoat: 1.0,
      }),
    );
    this.map.set(
      'CHROME',
      new THREE.MeshStandardMaterial({ color: '#e2e8f0', roughness: 0.12, metalness: 0.96 }),
    );
    this.map.set(
      'BRASS',
      new THREE.MeshStandardMaterial({ color: '#d4a33a', roughness: 0.25, metalness: 0.88 }),
    );
    this.map.set(
      'GRAVEL',
      new THREE.MeshStandardMaterial({ map: texGravel, roughness: 0.95, metalness: 0.02 }),
    );
    this.map.set(
      'SEPTIC_GREEN',
      new THREE.MeshStandardMaterial({ color: '#15803d', roughness: 0.45, metalness: 0.08 }),
    );
    this.map.set(
      'ELECTRICAL_BOX',
      new THREE.MeshStandardMaterial({ color: '#2563eb', roughness: 0.44, metalness: 0.22 }),
    );
    this.map.set(
      'RUBBER_PAD',
      new THREE.MeshStandardMaterial({ color: '#1f2328', roughness: 0.88, metalness: 0.05 }),
    );

    this.groundOutdoor = new THREE.MeshStandardMaterial({
      map: createGroundTexture('OUTDOOR_SITE'),
      roughness: 0.94,
      metalness: 0.02,
    });
    this.groundFactory = new THREE.MeshStandardMaterial({
      map: createGroundTexture('FACTORY_CELL'),
      roughness: 0.48,
      metalness: 0.08,
    });
    this.hazardMaterial = new THREE.MeshStandardMaterial({
      map: createHazardStripeTexture(),
      roughness: 0.55,
      metalness: 0.15,
    });
    this.ghostMaterial = new THREE.MeshStandardMaterial({
      color: '#38bdf8',
      transparent: true,
      opacity: 0.16,
      roughness: 0.4,
      depthWrite: false,
      wireframe: false,
    });
    this.faultMaterial = new THREE.MeshStandardMaterial({
      color: '#ef4444',
      emissive: '#dc2626',
      emissiveIntensity: 0.9,
      roughness: 0.35,
    });
  }

  public get(tag: MaterialTag): THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial {
    return this.map.get(tag) ?? this.map.get('STEEL_GALV')!;
  }
}
