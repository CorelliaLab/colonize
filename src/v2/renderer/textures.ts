import * as THREE from 'three';
import type { BrickRole } from '../types.ts';

function createCanvas(w: number, h: number): [HTMLCanvasElement, CanvasRenderingContext2D] {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  const ctx = c.getContext('2d')!;
  return [c, ctx];
}

const ROLE_PALETTE: Record<BrickRole, { base: string; accent: string; tagSeed: number }> = {
  FOUNDATION: { base: '#555d69', accent: '#64748b', tagSeed: 11 },
  BUTTRESS: { base: '#6b6357', accent: '#d97706', tagSeed: 29 },
  CORBEL: { base: '#4c5b6e', accent: '#38bdf8', tagSeed: 47 },
  KEYSTONE: { base: '#756852', accent: '#eab308', tagSeed: 73 },
};

/**
 * Generates a tactile sintered lunar basalt PBR top texture complete with a
 * crisp 4x4 AprilTag-style optical registration fiducial and role color stripe.
 */
export function createBrickTopTexture(role: BrickRole): THREE.CanvasTexture {
  const [c, ctx] = createCanvas(256, 256);
  const pal = ROLE_PALETTE[role];

  ctx.fillStyle = pal.base;
  ctx.fillRect(0, 0, 256, 256);

  // Subtle sintered basalt speckle grain
  let s = pal.tagSeed * 997;
  const rand = () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
  for (let i = 0; i < 1400; i++) {
    const x = rand() * 256;
    const y = rand() * 256;
    const r = 1 + rand() * 2.5;
    const v = Math.floor(55 + rand() * 70);
    ctx.fillStyle = `rgba(${v},${v},${v + 4},0.28)`;
    ctx.fillRect(x, y, r, r);
  }

  // Subtle beveled border frame
  ctx.strokeStyle = 'rgba(255,255,255,0.16)';
  ctx.lineWidth = 8;
  ctx.strokeRect(6, 6, 244, 244);

  // Structural role identification stripes on left & right shoulders
  ctx.fillStyle = pal.accent;
  ctx.globalAlpha = 0.85;
  ctx.fillRect(14, 20, 12, 216);
  ctx.fillRect(230, 20, 12, 216);
  ctx.globalAlpha = 1.0;

  // Crisp AprilTag 16h5-style optical registration marker in center (Monograph 05)
  const tagSize = 84;
  const tx = (256 - tagSize) / 2;
  const ty = (256 - tagSize) / 2;
  ctx.fillStyle = '#e2e8f0';
  ctx.fillRect(tx - 6, ty - 6, tagSize + 12, tagSize + 12);
  ctx.fillStyle = '#0b0f17';
  ctx.fillRect(tx, ty, tagSize, tagSize);

  const cell = tagSize / 6;
  for (let gy = 1; gy <= 4; gy++) {
    for (let gx = 1; gx <= 4; gx++) {
      const bit = ((gx * 7 + gy * 13 + pal.tagSeed) & 3) !== 0;
      if (bit) {
        ctx.fillStyle = '#f8fafc';
        ctx.fillRect(tx + gx * cell + 1, ty + gy * cell + 1, cell - 2, cell - 2);
      }
    }
  }

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}

/** Sintered basalt brick side texture with subtle horizontal layering ribs. */
export function createBrickSideTexture(role: BrickRole): THREE.CanvasTexture {
  const [c, ctx] = createCanvas(256, 128);
  const pal = ROLE_PALETTE[role];
  ctx.fillStyle = pal.base;
  ctx.fillRect(0, 0, 256, 128);

  let s = pal.tagSeed * 313;
  const rand = () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
  for (let i = 0; i < 900; i++) {
    const v = Math.floor(45 + rand() * 75);
    ctx.fillStyle = `rgba(${v},${v},${v + 5},0.25)`;
    ctx.fillRect(rand() * 256, rand() * 128, 2 + rand() * 3, 2);
  }

  // Subtle horizontal sintering ridges & chamfer seam
  ctx.fillStyle = 'rgba(0,0,0,0.22)';
  ctx.fillRect(0, 0, 256, 8);
  ctx.fillRect(0, 120, 256, 8);
  ctx.fillStyle = pal.accent;
  ctx.globalAlpha = 0.72;
  ctx.fillRect(0, 56, 256, 10);
  ctx.globalAlpha = 1.0;

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}

/** Lunar regolith ground albedo texture with fine mineral grain & subtle survey grid. */
export function createLunarGroundTexture(): THREE.CanvasTexture {
  const [c, ctx] = createCanvas(512, 512);
  ctx.fillStyle = '#474c56';
  ctx.fillRect(0, 0, 512, 512);

  let s = 1337;
  const rand = () => {
    s = (s * 1664525 + 1013904223) >>> 0;
    return s / 4294967296;
  };
  for (let i = 0; i < 12000; i++) {
    const v = Math.floor(54 + rand() * 48);
    ctx.fillStyle = `rgba(${v},${v + 2},${v + 5},0.35)`;
    const sz = 1 + rand() * 3.2;
    ctx.fillRect(rand() * 512, rand() * 512, sz, sz);
  }

  // Subtle faint crater dust mottling
  for (let i = 0; i < 45; i++) {
    const x = rand() * 512;
    const y = rand() * 512;
    const r = 10 + rand() * 36;
    const g = ctx.createRadialGradient(x, y, 2, x, y, r);
    g.addColorStop(0, 'rgba(30,33,40,0.20)');
    g.addColorStop(0.75, 'rgba(110,115,126,0.12)');
    g.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = g;
    ctx.beginPath();
    ctx.arc(x, y, r, 0, Math.PI * 2);
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(8, 8);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

/** Tabletop Robotics Lab optical cutting-mat ground texture. */
export function createTabletopGridTexture(): THREE.CanvasTexture {
  const [c, ctx] = createCanvas(512, 512);
  ctx.fillStyle = '#cfd8e3';
  ctx.fillRect(0, 0, 512, 512);

  // Minor 0.25m lines
  ctx.strokeStyle = 'rgba(71, 85, 105, 0.22)';
  ctx.lineWidth = 1;
  for (let i = 0; i <= 512; i += 64) {
    ctx.beginPath();
    ctx.moveTo(i, 0);
    ctx.lineTo(i, 512);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(0, i);
    ctx.lineTo(512, i);
    ctx.stroke();
  }

  // Major 1.0m lines
  ctx.strokeStyle = 'rgba(15, 23, 42, 0.36)';
  ctx.lineWidth = 2.5;
  ctx.strokeRect(1, 1, 510, 510);

  // Crosshair ticks
  ctx.fillStyle = 'rgba(14, 165, 233, 0.55)';
  ctx.fillRect(252, 252, 8, 8);

  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(16, 16);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

/** Aerospace yellow/charcoal hazard border stripe texture for Transfer Pad apron. */
export function createHazardStripeTexture(): THREE.CanvasTexture {
  const [c, ctx] = createCanvas(256, 64);
  ctx.fillStyle = '#1e293b';
  ctx.fillRect(0, 0, 256, 64);
  ctx.fillStyle = '#eab308';
  for (let x = -64; x < 320; x += 32) {
    ctx.beginPath();
    ctx.moveTo(x, 64);
    ctx.lineTo(x + 16, 64);
    ctx.lineTo(x + 40, 0);
    ctx.lineTo(x + 24, 0);
    ctx.closePath();
    ctx.fill();
  }
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(4, 1);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

/** Floating crisp text sprite label for rovers and crane/CDPR units. */
export function createAgentLabelSprite(label: string): THREE.Sprite {
  const [c, ctx] = createCanvas(256, 72);
  ctx.clearRect(0, 0, 256, 72);
  ctx.fillStyle = 'rgba(10, 15, 26, 0.84)';
  ctx.strokeStyle = 'rgba(56, 189, 248, 0.72)';
  ctx.lineWidth = 4;
  ctx.beginPath();
  ctx.roundRect(14, 10, 228, 52, 12);
  ctx.fill();
  ctx.stroke();

  ctx.fillStyle = '#f1f5f9';
  ctx.font = '700 30px "JetBrains Mono", monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(label, 128, 37);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true });
  const sp = new THREE.Sprite(mat);
  sp.scale.set(0.68, 0.19, 1);
  return sp;
}
