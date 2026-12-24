import * as THREE from 'three';

function makeCanvasTexture(
  w: number,
  h: number,
  draw: (ctx: CanvasRenderingContext2D, w: number, h: number) => void,
  repeatX = 1,
  repeatY = 1,
): THREE.CanvasTexture {
  const c = document.createElement('canvas');
  c.width = w;
  c.height = h;
  const ctx = c.getContext('2d')!;
  draw(ctx, w, h);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(repeatX, repeatY);
  tex.anisotropy = 4;
  tex.needsUpdate = true;
  return tex;
}

/**
 * Calibrated Architectural Substation PBR Material Library.
 * Designed strictly for our LDR daylight lighting baseline (RoomEnvironment IBL 0.56,
 * sky cap < 0.92, bloom threshold 1.25) so ANSI 70 gray steel, brown porcelain, copper busbars,
 * concrete, and crushed granite retain rich industrial saturation on hardware GPUs.
 */
export class SubstationMaterials {
  public readonly crushedStone: THREE.MeshStandardMaterial;
  public readonly concrete: THREE.MeshStandardMaterial;
  public readonly concreteDark: THREE.MeshStandardMaterial;
  public readonly ansi70Gray: THREE.MeshStandardMaterial;
  public readonly interiorWhiteEpoxy: THREE.MeshStandardMaterial;
  public readonly vitonGasket: THREE.MeshStandardMaterial;
  public readonly siliconSteelLaminated: THREE.MeshStandardMaterial;
  public readonly kraftPressboard: THREE.MeshStandardMaterial;
  public readonly galvanizedSteel: THREE.MeshStandardMaterial;
  public readonly darkSteel: THREE.MeshStandardMaterial;
  public readonly copper: THREE.MeshStandardMaterial;
  public readonly tinCopper: THREE.MeshStandardMaterial;
  public readonly brass: THREE.MeshStandardMaterial;
  public readonly porcelainBrown: THREE.MeshStandardMaterial;
  public readonly arresterPolymer: THREE.MeshStandardMaterial;
  public readonly acsrAluminum: THREE.MeshStandardMaterial;
  public readonly genBody: THREE.MeshStandardMaterial;
  public readonly genAccentYellow: THREE.MeshStandardMaterial;
  public readonly cabinWall: THREE.MeshStandardMaterial;
  public readonly cabinRoof: THREE.MeshStandardMaterial;
  public readonly pumpBlue: THREE.MeshStandardMaterial;
  public readonly safetyOrangeFrp: THREE.MeshStandardMaterial;
  public readonly lotoRed: THREE.MeshStandardMaterial;
  public readonly safetyYellow: THREE.MeshStandardMaterial;
  public readonly silicaOrange: THREE.MeshStandardMaterial;
  public readonly valveBlue: THREE.MeshStandardMaterial;
  public readonly ppgJacketYellow: THREE.MeshStandardMaterial;
  public readonly faultHighlight: THREE.MeshStandardMaterial;
  public readonly atlasYellow: THREE.MeshStandardMaterial;
  public readonly dexCobalt: THREE.MeshStandardMaterial;
  public readonly voltShellWhite: THREE.MeshStandardMaterial;
  public readonly voltAmber: THREE.MeshStandardMaterial;
  public readonly waterStream: THREE.MeshStandardMaterial;

  // Dynamic live-updated emissive & canvas-screen materials
  public readonly cabinWindowMat: THREE.MeshStandardMaterial;
  public readonly floodLensMat: THREE.MeshStandardMaterial;
  public readonly marqueeCanvas: HTMLCanvasElement;
  public readonly marqueeTex: THREE.CanvasTexture;
  public readonly marqueeMat: THREE.MeshStandardMaterial;
  public readonly emcpCanvas: HTMLCanvasElement;
  public readonly emcpTex: THREE.CanvasTexture;
  public readonly emcpMat: THREE.MeshStandardMaterial;

  constructor() {
    // 1. #57 Crushed-Granite Insulating Substation Yard Stone (IEEE 80 high-resistivity surface)
    const stoneTex = makeCanvasTexture(
      512,
      512,
      (ctx, w, h) => {
        ctx.fillStyle = '#5a5f66';
        ctx.fillRect(0, 0, w, h);
        let seed = 4219;
        const rnd = () => {
          seed = (seed * 16807) % 2147483647;
          return (seed - 1) / 2147483646;
        };
        for (let i = 0; i < 6500; i++) {
          const x = rnd() * w;
          const y = rnd() * h;
          const r = 1.4 + rnd() * 3.8;
          const v = Math.floor(66 + rnd() * 58);
          ctx.fillStyle = `rgb(${v},${v + 2},${v + 5})`;
          ctx.beginPath();
          ctx.ellipse(x, y, r, r * (0.55 + rnd() * 0.45), rnd() * Math.PI, 0, Math.PI * 2);
          ctx.fill();
        }
      },
      12,
      7,
    );
    this.crushedStone = new THREE.MeshStandardMaterial({ map: stoneTex, roughness: 0.94, metalness: 0.04 });

    // 2. Architectural Reinforced Concrete Containment Pad & Equipment Footings
    const concTex = makeCanvasTexture(
      512,
      512,
      (ctx, w, h) => {
        ctx.fillStyle = '#adb4bc';
        ctx.fillRect(0, 0, w, h);
        let seed = 8813;
        const rnd = () => {
          seed = (seed * 16807) % 2147483647;
          return (seed - 1) / 2147483646;
        };
        for (let i = 0; i < 3200; i++) {
          const v = Math.floor(156 + rnd() * 34);
          ctx.fillStyle = `rgba(${v},${v + 2},${v + 4},0.35)`;
          ctx.fillRect(rnd() * w, rnd() * h, 2 + rnd() * 5, 2 + rnd() * 5);
        }
        // Subtle expansion saw-cut joints
        ctx.strokeStyle = 'rgba(72,78,86,0.32)';
        ctx.lineWidth = 2;
        ctx.strokeRect(2, 2, w - 4, h - 4);
        ctx.beginPath();
        ctx.moveTo(w / 2, 0);
        ctx.lineTo(w / 2, h);
        ctx.moveTo(0, h / 2);
        ctx.lineTo(w, h / 2);
        ctx.stroke();
      },
      2,
      2,
    );
    this.concrete = new THREE.MeshStandardMaterial({ map: concTex, roughness: 0.86, metalness: 0.03 });
    this.concreteDark = new THREE.MeshStandardMaterial({ color: '#7d8590', roughness: 0.9, metalness: 0.04 });

    // 3. Hot-Dip Galvanized Structural Steel (Gantry, Piers, Conduits, Grating)
    const galvTex = makeCanvasTexture(
      256,
      256,
      (ctx, w, h) => {
        ctx.fillStyle = '#9aa5b1';
        ctx.fillRect(0, 0, w, h);
        let seed = 31337;
        const rnd = () => {
          seed = (seed * 16807) % 2147483647;
          return (seed - 1) / 2147483646;
        };
        for (let i = 0; i < 600; i++) {
          const v = Math.floor(138 + rnd() * 44);
          ctx.fillStyle = `rgba(${v},${v + 4},${v + 8},0.45)`;
          ctx.fillRect(rnd() * w, rnd() * h, 6 + rnd() * 14, 6 + rnd() * 14);
        }
      },
      2,
      2,
    );
    this.galvanizedSteel = new THREE.MeshStandardMaterial({ map: galvTex, roughness: 0.42, metalness: 0.72 });

    // 4. Core Substation Equipment Materials
    this.ansi70Gray = new THREE.MeshStandardMaterial({ color: '#6b7785', roughness: 0.46, metalness: 0.34 });
    this.interiorWhiteEpoxy = new THREE.MeshStandardMaterial({ color: '#dce2e8', roughness: 0.42, metalness: 0.14 });
    this.vitonGasket = new THREE.MeshStandardMaterial({ color: '#181c22', roughness: 0.85, metalness: 0.05 });
    const lamTex = makeCanvasTexture(
      256,
      256,
      (ctx, w, h) => {
        ctx.fillStyle = '#4c5766';
        ctx.fillRect(0, 0, w, h);
        for (let y = 0; y < h; y += 4) {
          ctx.fillStyle = y % 8 === 0 ? '#647285' : '#3d4754';
          ctx.fillRect(0, y, w, 2);
        }
      },
      2,
      3,
    );
    this.siliconSteelLaminated = new THREE.MeshStandardMaterial({ map: lamTex, roughness: 0.34, metalness: 0.78 });
    this.kraftPressboard = new THREE.MeshStandardMaterial({ color: '#d4ba90', roughness: 0.74, metalness: 0.02 });
    this.darkSteel = new THREE.MeshStandardMaterial({ color: '#27303d', roughness: 0.48, metalness: 0.65 });
    this.copper = new THREE.MeshStandardMaterial({ color: '#c86c36', roughness: 0.28, metalness: 0.88 });
    this.tinCopper = new THREE.MeshStandardMaterial({ color: '#d4844c', roughness: 0.24, metalness: 0.9 });
    this.brass = new THREE.MeshStandardMaterial({ color: '#cfa346', roughness: 0.26, metalness: 0.86 });
    this.porcelainBrown = new THREE.MeshStandardMaterial({ color: '#5c2d1e', roughness: 0.14, metalness: 0.08 });
    this.arresterPolymer = new THREE.MeshStandardMaterial({ color: '#8a94a0', roughness: 0.52, metalness: 0.1 });
    this.acsrAluminum = new THREE.MeshStandardMaterial({ color: '#bfc8d2', roughness: 0.34, metalness: 0.84 });

    // West Prime Diesel Container & East Operations Cabin / Pump Skid
    this.genBody = new THREE.MeshStandardMaterial({ color: '#2f3a47', roughness: 0.5, metalness: 0.35 });
    this.genAccentYellow = new THREE.MeshStandardMaterial({ color: '#d99a1e', roughness: 0.4, metalness: 0.22 });
    this.cabinWall = new THREE.MeshStandardMaterial({ color: '#cfd6de', roughness: 0.56, metalness: 0.18 });
    this.cabinRoof = new THREE.MeshStandardMaterial({ color: '#475569', roughness: 0.6, metalness: 0.32 });
    this.pumpBlue = new THREE.MeshStandardMaterial({ color: '#1d4f7a', roughness: 0.38, metalness: 0.48 });

    // Electrical Safety & Hardware Accents
    this.safetyOrangeFrp = new THREE.MeshStandardMaterial({ color: '#ea580c', roughness: 0.28, metalness: 0.05 });
    this.lotoRed = new THREE.MeshStandardMaterial({ color: '#dc2626', roughness: 0.35, metalness: 0.18 });
    this.safetyYellow = new THREE.MeshStandardMaterial({ color: '#eab308', roughness: 0.36, metalness: 0.18 });
    this.silicaOrange = new THREE.MeshStandardMaterial({ color: '#f97316', roughness: 0.26, metalness: 0.04 });
    this.valveBlue = new THREE.MeshStandardMaterial({ color: '#0284c7', roughness: 0.36, metalness: 0.25 });
    this.ppgJacketYellow = new THREE.MeshStandardMaterial({ color: '#facc15', roughness: 0.34, metalness: 0.15 });
    this.faultHighlight = new THREE.MeshStandardMaterial({
      color: '#ef4444',
      emissive: '#ef4444',
      emissiveIntensity: 0.85,
      roughness: 0.3,
    });

    // 3-Robot Brand Palette
    this.atlasYellow = new THREE.MeshStandardMaterial({ color: '#d69518', roughness: 0.36, metalness: 0.3 });
    this.dexCobalt = new THREE.MeshStandardMaterial({ color: '#2563eb', roughness: 0.34, metalness: 0.38 });
    this.voltShellWhite = new THREE.MeshStandardMaterial({ color: '#e2e8f0', roughness: 0.32, metalness: 0.12 });
    this.voltAmber = new THREE.MeshStandardMaterial({ color: '#d97706', roughness: 0.34, metalness: 0.22 });
    this.waterStream = new THREE.MeshStandardMaterial({
      color: '#38bdf8',
      roughness: 0.14,
      metalness: 0.08,
      transparent: true,
      opacity: 0.72,
    });

    // Dynamic glowing windows & floodlights (only bloom when energized!)
    this.cabinWindowMat = new THREE.MeshStandardMaterial({
      color: '#1e293b',
      emissive: '#ffdca8',
      emissiveIntensity: 0.0,
      roughness: 0.14,
      metalness: 0.2,
    });
    this.floodLensMat = new THREE.MeshStandardMaterial({
      color: '#475569',
      emissive: '#fff4d6',
      emissiveIntensity: 0.0,
      roughness: 0.2,
    });

    // East Power-Quality Marquee Canvas
    this.marqueeCanvas = document.createElement('canvas');
    this.marqueeCanvas.width = 768;
    this.marqueeCanvas.height = 256;
    this.marqueeTex = new THREE.CanvasTexture(this.marqueeCanvas);
    this.marqueeTex.colorSpace = THREE.SRGBColorSpace;
    this.marqueeMat = new THREE.MeshStandardMaterial({
      map: this.marqueeTex,
      emissiveMap: this.marqueeTex,
      emissive: '#ffffff',
      emissiveIntensity: 0.9,
      roughness: 0.35,
    });

    // West Generator EMCP Digital Screen Canvas
    this.emcpCanvas = document.createElement('canvas');
    this.emcpCanvas.width = 512;
    this.emcpCanvas.height = 256;
    this.emcpTex = new THREE.CanvasTexture(this.emcpCanvas);
    this.emcpTex.colorSpace = THREE.SRGBColorSpace;
    this.emcpMat = new THREE.MeshStandardMaterial({
      map: this.emcpTex,
      emissiveMap: this.emcpTex,
      emissive: '#ffffff',
      emissiveIntensity: 0.8,
      roughness: 0.3,
    });
  }

  public updateEastMarquee(opts: {
    online: boolean;
    lotoLocked: boolean;
    vHvKv: number;
    vLvLL: number;
    vLvLN: number;
    kw: number;
    iLv: number;
    pf: number;
    phaseSeq: string;
    pumpRpm: number;
  }): void {
    const ctx = this.marqueeCanvas.getContext('2d')!;
    const w = this.marqueeCanvas.width;
    const h = this.marqueeCanvas.height;
    ctx.fillStyle = '#09111d';
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = opts.lotoLocked ? '#ef4444' : opts.online ? '#10b981' : '#334155';
    ctx.lineWidth = 8;
    ctx.strokeRect(8, 8, w - 16, h - 16);

    ctx.font = 'bold 28px "JetBrains Mono", monospace';
    ctx.fillStyle = opts.lotoLocked ? '#f87171' : opts.online ? '#34d399' : '#94a3b8';
    const hdr = opts.lotoLocked
      ? 'LOCKED OUT (LOTO) · 480Y/277 V MAIN OPEN'
      : opts.online
        ? '480Y/277 V FACILITY SWITCHBOARD · ONLINE'
        : '480Y/277 V SWITCHBOARD · STANDBY';
    ctx.fillText(hdr, 28, 52);

    ctx.font = 'bold 46px "JetBrains Mono", monospace';
    ctx.fillStyle = opts.online ? '#f8fafc' : '#64748b';
    ctx.fillText(
      `${opts.vHvKv.toFixed(2)} kV → ${opts.vLvLL.toFixed(1)}Y/${opts.vLvLN.toFixed(1)} V`,
      28,
      122,
    );

    ctx.font = 'bold 34px "JetBrains Mono", monospace';
    ctx.fillStyle = opts.kw > 10 ? '#fbbf24' : '#64748b';
    ctx.fillText(
      `LOAD: ${opts.kw.toFixed(0)} kW · ${opts.iLv.toFixed(0)} A · PF ${opts.pf.toFixed(2)}`,
      28,
      180,
    );

    ctx.font = 'bold 26px "JetBrains Mono", monospace';
    ctx.fillStyle = opts.phaseSeq === 'C-B-A' ? '#ef4444' : '#38bdf8';
    ctx.fillText(
      `PHASE: ${opts.phaseSeq}   |   PUMP: ${opts.pumpRpm} RPM   |   60.00 Hz`,
      28,
      226,
    );
    this.marqueeTex.needsUpdate = true;
  }

  public updateWestEmcp(opts: {
    running: boolean;
    lotoLocked: boolean;
    breakerClosed: boolean;
    rpm: number;
    hz: number;
    vHvKv: number;
    iHv: number;
  }): void {
    const ctx = this.emcpCanvas.getContext('2d')!;
    const w = this.emcpCanvas.width;
    const h = this.emcpCanvas.height;
    ctx.fillStyle = '#081018';
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = opts.lotoLocked ? '#ef4444' : opts.breakerClosed ? '#f59e0b' : '#38bdf8';
    ctx.lineWidth = 8;
    ctx.strokeRect(6, 6, w - 12, h - 12);

    ctx.font = 'bold 24px "JetBrains Mono", monospace';
    ctx.fillStyle = '#94a3b8';
    ctx.fillText('1,500 kW PRIME GENSET · EMCP', 22, 42);

    ctx.font = 'bold 34px "JetBrains Mono", monospace';
    ctx.fillStyle = opts.lotoLocked ? '#f87171' : opts.running ? '#34d399' : '#64748b';
    const stateStr = opts.lotoLocked
      ? 'LOTO LOCKED OUT'
      : opts.breakerClosed
        ? '13.80 kV LIVE BUS'
        : opts.running
          ? 'GEN RUNNING (OPEN)'
          : 'ENGINE STOPPED';
    ctx.fillText(stateStr, 22, 98);

    ctx.font = 'bold 30px "JetBrains Mono", monospace';
    ctx.fillStyle = '#f8fafc';
    ctx.fillText(`${opts.rpm} RPM  ·  ${opts.hz.toFixed(2)} Hz`, 22, 160);
    ctx.fillStyle = '#fbbf24';
    ctx.fillText(`${opts.vHvKv.toFixed(2)} kV  ·  ${opts.iHv.toFixed(1)} A`, 22, 214);
    this.emcpTex.needsUpdate = true;
  }
}

/** Map temperature in °C (24..145 °C) to authentic LWIR FLIR Ironbow RGB color */
export function tempToFlirColor(tempC: number, target = new THREE.Color()): THREE.Color {
  const t = Math.max(0, Math.min(1, (tempC - 22) / 118));
  if (t < 0.25) {
    // Deep blue -> cyan-teal (22..51 °C cool/nominal!)
    const k = t / 0.25;
    return target.setRGB(0.08 + k * 0.05, 0.14 + k * 0.56, 0.55 + k * 0.35);
  }
  if (t < 0.55) {
    // Teal -> warm amber-orange (51..87 °C elevated)
    const k = (t - 0.25) / 0.3;
    return target.setRGB(0.13 + k * 0.85, 0.7 - k * 0.12, 0.9 - k * 0.82);
  }
  // Blazing orange-red -> white-hot (87..140+ °C hotspot fault!)
  const k = (t - 0.55) / 0.45;
  return target.setRGB(1.0, 0.58 + k * 0.4, 0.08 + k * 0.82);
}
