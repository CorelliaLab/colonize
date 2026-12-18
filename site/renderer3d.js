// Zero-dependency WebGL1 3D Voxel Cutaway & Swarm Renderer.
// Renders:
//   - Face-culled 3D voxel mesh with per-vertex Ambient Occlusion, directional lunar sunlight,
//     real 3D voxel lightmap illumination, and glowing emissive utility/fixture blocks
//   - Architectural Cutaway mode (peels away overburden above the underground base while keeping
//     the surrounding cratered lunar surface, Lander, Solar Array, Ramp, and Ore/Ice veins visible)
//   - Live Y-layer slice slider (Y=2 plumbing -> Y=3 rooms -> Y=5 conduits/lights -> Y=14 buried)
//   - Live overlays: Pheromones, Electrical Circuit, Sub-floor Plumbing, Pressurization/O2, Lighting
//   - 3D lunar rover swarm bots with role-colored LED halo rings, cargo packs, and work beams
//   - Projected 2D room callout labels aligned to the WebGL camera

import {
  WORLD_W,
  WORLD_H,
  WORLD_D,
  BLOCK,
  BLOCK_META,
  ROLE_META,
  idx3,
} from '../src/constants.js';

const VERT_SRC = `
attribute vec3 aPos;
attribute vec3 aNormal;
attribute vec3 aColor;
attribute float aEmit;
attribute float aAo;
attribute float aLight;

uniform mat4 uMVP;
uniform vec3 uSunDir;

varying vec3 vColor;
varying float vShade;
varying float vEmit;

void main() {
  gl_Position = uMVP * vec4(aPos, 1.0);
  float ndl = max(dot(aNormal, uSunDir), 0.0);
  // Blend directional lunar sun on surface with indoor voxel lightmap + AO
  float direct = 0.22 + 0.78 * ndl;
  float ambient = mix(0.28, 1.0, aLight);
  vShade = clamp(direct * ambient * aAo, 0.14, 1.25);
  vColor = aColor;
  vEmit = aEmit;
}
`;

const FRAG_SRC = `
precision mediump float;
varying vec3 vColor;
varying float vShade;
varying float vEmit;

void main() {
  vec3 lit = vColor * vShade;
  vec3 glow = vColor * vEmit * 0.92;
  vec3 col = clamp(lit + glow, 0.0, 1.0);
  gl_FragColor = vec4(col, 1.0);
}
`;

// 6 cube faces: normal, 4 quad vertices (CCW), and AO neighbor offsets
const FACES = [
  // +Y (top)
  {
    n: [0, 1, 0],
    v: [[0, 1, 1], [1, 1, 1], [1, 1, 0], [0, 1, 0]],
    ao: [
      [[-1, 1, 0], [0, 1, 1], [-1, 1, 1]],
      [[1, 1, 0], [0, 1, 1], [1, 1, 1]],
      [[1, 1, 0], [0, 1, -1], [1, 1, -1]],
      [[-1, 1, 0], [0, 1, -1], [-1, 1, -1]],
    ],
  },
  // -Y (bottom)
  {
    n: [0, -1, 0],
    v: [[0, 0, 0], [1, 0, 0], [1, 0, 1], [0, 0, 1]],
    ao: null,
  },
  // +X (east)
  {
    n: [1, 0, 0],
    v: [[1, 0, 1], [1, 0, 0], [1, 1, 0], [1, 1, 1]],
    ao: [
      [[1, -1, 0], [1, 0, 1], [1, -1, 1]],
      [[1, -1, 0], [1, 0, -1], [1, -1, -1]],
      [[1, 1, 0], [1, 0, -1], [1, 1, -1]],
      [[1, 1, 0], [1, 0, 1], [1, 1, 1]],
    ],
  },
  // -X (west)
  {
    n: [-1, 0, 0],
    v: [[0, 0, 0], [0, 0, 1], [0, 1, 1], [0, 1, 0]],
    ao: [
      [[-1, -1, 0], [-1, 0, -1], [-1, -1, -1]],
      [[-1, -1, 0], [-1, 0, 1], [-1, -1, 1]],
      [[-1, 1, 0], [-1, 0, 1], [-1, 1, 1]],
      [[-1, 1, 0], [-1, 0, -1], [-1, 1, -1]],
    ],
  },
  // +Z (south)
  {
    n: [0, 0, 1],
    v: [[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]],
    ao: [
      [[0, -1, 1], [-1, 0, 1], [-1, -1, 1]],
      [[0, -1, 1], [1, 0, 1], [1, -1, 1]],
      [[0, 1, 1], [1, 0, 1], [1, 1, 1]],
      [[0, 1, 1], [-1, 0, 1], [-1, 1, 1]],
    ],
  },
  // -Z (north)
  {
    n: [0, 0, -1],
    v: [[1, 0, 0], [0, 0, 0], [0, 1, 0], [1, 1, 0]],
    ao: [
      [[0, -1, -1], [1, 0, -1], [1, -1, -1]],
      [[0, -1, -1], [-1, 0, -1], [-1, -1, -1]],
      [[0, 1, -1], [-1, 0, -1], [-1, 1, -1]],
      [[0, 1, -1], [1, 0, -1], [1, 1, -1]],
    ],
  },
];

const ROOM_LABELS = [
  { text: 'MAIN AIRLOCK', x: 24.5, y: 4.9, z: 31.0, roomKey: 'airlock' },
  { text: 'LOBBY',        x: 24.5, y: 4.9, z: 23.0, roomKey: 'lobby' },
  { text: 'HABITAT',      x: 14.8, y: 4.9, z: 20.5, roomKey: 'habitat' },
  { text: 'BATHROOMS',    x: 8.0,  y: 4.9, z: 20.5, roomKey: 'habitat' },
  { text: 'KITCHEN',      x: 14.5, y: 4.9, z: 28.5, roomKey: 'kitchen' },
  { text: 'STORAGE',      x: 34.5, y: 4.9, z: 28.5, roomKey: 'storage' },
  { text: 'MECHANICS',    x: 35.5, y: 4.9, z: 20.5, roomKey: 'mechanics' },
  { text: 'SCIENCE LAB',  x: 24.5, y: 4.9, z: 12.5, roomKey: 'science_lab' },
  { text: 'LANDER + SOLAR', x: 22.0, y: 13.6, z: 43.0, roomKey: null },
];

// Minimal 4x4 matrix math (column-major for WebGL)
function mat4Perspective(fovRad, aspect, near, far) {
  const f = 1.0 / Math.tan(fovRad / 2);
  const nf = 1 / (near - far);
  return new Float32Array([
    f / aspect, 0, 0, 0,
    0, f, 0, 0,
    0, 0, (far + near) * nf, -1,
    0, 0, 2 * far * near * nf, 0,
  ]);
}

function mat4LookAt(eye, target, up) {
  let zx = eye[0] - target[0], zy = eye[1] - target[1], zz = eye[2] - target[2];
  let len = Math.hypot(zx, zy, zz) || 1;
  zx /= len; zy /= len; zz /= len;
  let xx = up[1] * zz - up[2] * zy;
  let xy = up[2] * zx - up[0] * zz;
  let xz = up[0] * zy - up[1] * zx;
  len = Math.hypot(xx, xy, xz) || 1;
  xx /= len; xy /= len; xz /= len;
  const yx = zy * xz - zz * xy;
  const yy = zz * xx - zx * xz;
  const yz = zx * xy - zy * xx;
  return new Float32Array([
    xx, yx, zx, 0,
    xy, yy, zy, 0,
    xz, yz, zz, 0,
    -(xx * eye[0] + xy * eye[1] + xz * eye[2]),
    -(yx * eye[0] + yy * eye[1] + yz * eye[2]),
    -(zx * eye[0] + zy * eye[1] + zz * eye[2]),
    1,
  ]);
}

function mat4Mul(a, b) {
  const out = new Float32Array(16);
  for (let c = 0; c < 4; c++) {
    for (let r = 0; r < 4; r++) {
      out[c * 4 + r] =
        a[0 * 4 + r] * b[c * 4 + 0] +
        a[1 * 4 + r] * b[c * 4 + 1] +
        a[2 * 4 + r] * b[c * 4 + 2] +
        a[3 * 4 + r] * b[c * 4 + 3];
    }
  }
  return out;
}

function projectPoint(mvp, x, y, z, width, height) {
  const cx = mvp[0] * x + mvp[4] * y + mvp[8] * z + mvp[12];
  const cy = mvp[1] * x + mvp[5] * y + mvp[9] * z + mvp[13];
  const cz = mvp[2] * x + mvp[6] * y + mvp[10] * z + mvp[14];
  const cw = mvp[3] * x + mvp[7] * y + mvp[11] * z + mvp[15];
  if (cw <= 0.1) return null;
  const nx = cx / cw;
  const ny = cy / cw;
  const nz = cz / cw;
  if (nz < -1 || nz > 1) return null;
  return {
    sx: (nx * 0.5 + 0.5) * width,
    sy: (1 - (ny * 0.5 + 0.5)) * height,
  };
}

export class VoxelCutawayRenderer {
  constructor(canvas, labelCanvas) {
    this.canvas = canvas;
    this.labelCanvas = labelCanvas;
    this.labelCtx = labelCanvas ? labelCanvas.getContext('2d') : null;

    const gl = canvas.getContext('webgl', { antialias: true, alpha: false, preserveDrawingBuffer: true });
    this.gl = gl;

    // Camera spherical orbit state centered on the underground moonbase
    this.cam = {
      target: [24.0, 5.0, 24.5],
      yaw: 0.58,
      pitch: 0.72,
      dist: 48.0,
    };

    this.options = {
      cutawayMode: 'architectural', // 'architectural' | 'slice' | 'buried'
      sliceY: 4,                    // Used in 'slice' mode (2..14)
      overlay: 'none',              // 'none' | 'power' | 'plumbing' | 'air' | 'pheromone' | 'light'
      showLabels: true,
      showCeilingConduits: false,
      darkSky: true,
    };

    // Pre-allocated dynamic mesh buffers (floats per vertex = 9: pos3, norm3, col3, emit1, ao1, light1 -> 12? actually 9+3=12)
    this.STRIDE = 12;
    this.staticVerts = new Float32Array(260000 * this.STRIDE);
    this.staticCount = 0;
    this.dynVerts = new Float32Array(24000 * this.STRIDE);
    this.dynCount = 0;
    this.meshDirty = true;

    if (gl) {
      this._initGL();
    }
    this._bindControls();
  }

  _initGL() {
    const gl = this.gl;
    const vs = this._compile(gl.VERTEX_SHADER, VERT_SRC);
    const fs = this._compile(gl.FRAGMENT_SHADER, FRAG_SRC);
    const prog = gl.createProgram();
    gl.attachShader(prog, vs);
    gl.attachShader(prog, fs);
    gl.linkProgram(prog);
    if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
      throw new Error('Shader link failed: ' + gl.getProgramInfoLog(prog));
    }
    this.prog = prog;
    this.loc = {
      aPos: gl.getAttribLocation(prog, 'aPos'),
      aNormal: gl.getAttribLocation(prog, 'aNormal'),
      aColor: gl.getAttribLocation(prog, 'aColor'),
      aEmit: gl.getAttribLocation(prog, 'aEmit'),
      aAo: gl.getAttribLocation(prog, 'aAo'),
      aLight: gl.getAttribLocation(prog, 'aLight'),
      uMVP: gl.getUniformLocation(prog, 'uMVP'),
      uSunDir: gl.getUniformLocation(prog, 'uSunDir'),
    };
    this.staticBuf = gl.createBuffer();
    this.dynBuf = gl.createBuffer();
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
  }

  _compile(type, src) {
    const gl = this.gl;
    const sh = gl.createShader(type);
    gl.shaderSource(sh, src);
    gl.compileShader(sh);
    if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
      throw new Error('Shader compile failed: ' + gl.getShaderInfoLog(sh));
    }
    return sh;
  }

  _bindControls() {
    const el = this.canvas;
    let dragging = false;
    let panMode = false;
    let lastX = 0;
    let lastY = 0;

    el.addEventListener('pointerdown', (e) => {
      dragging = true;
      panMode = e.button === 2 || e.shiftKey;
      lastX = e.clientX;
      lastY = e.clientY;
      el.setPointerCapture?.(e.pointerId);
    });
    el.addEventListener('contextmenu', (e) => e.preventDefault());
    window.addEventListener('pointerup', () => { dragging = false; });
    window.addEventListener('pointermove', (e) => {
      if (!dragging) return;
      const dx = e.clientX - lastX;
      const dy = e.clientY - lastY;
      lastX = e.clientX;
      lastY = e.clientY;
      if (panMode) {
        const s = this.cam.dist * 0.0018;
        const cosY = Math.cos(this.cam.yaw);
        const sinY = Math.sin(this.cam.yaw);
        this.cam.target[0] -= (dx * cosY - dy * sinY) * s;
        this.cam.target[2] -= (dx * sinY + dy * cosY) * s;
        this.cam.target[0] = Math.max(4, Math.min(WORLD_W - 4, this.cam.target[0]));
        this.cam.target[2] = Math.max(4, Math.min(WORLD_D - 4, this.cam.target[2]));
      } else {
        this.cam.yaw -= dx * 0.007;
        this.cam.pitch = Math.max(0.16, Math.min(1.52, this.cam.pitch + dy * 0.006));
      }
    });
    el.addEventListener('wheel', (e) => {
      e.preventDefault();
      this.cam.dist = Math.max(14, Math.min(92, this.cam.dist * (1 + e.deltaY * 0.001)));
    }, { passive: false });
  }

  setCameraPreset(name) {
    if (name === 'cutaway') {
      this.cam.target = [24.0, 5.0, 24.5];
      this.cam.yaw = 0.58;
      this.cam.pitch = 0.72;
      this.cam.dist = 48.0;
    } else if (name === 'top') {
      this.cam.target = [23.5, 4.0, 23.0];
      this.cam.yaw = 0.001;
      this.cam.pitch = 1.48;
      this.cam.dist = 45.0;
    } else if (name === 'surface') {
      this.cam.target = [24.0, 10.5, 36.0];
      this.cam.yaw = -0.55;
      this.cam.pitch = 0.56;
      this.cam.dist = 36.0;
    } else if (name === 'mechanics') {
      this.cam.target = [34.5, 4.0, 20.5];
      this.cam.yaw = -0.65;
      this.cam.pitch = 0.68;
      this.cam.dist = 20.0;
    } else if (name === 'habitat') {
      this.cam.target = [12.0, 4.0, 20.5];
      this.cam.yaw = 0.65;
      this.cam.pitch = 0.68;
      this.cam.dist = 20.0;
    }
  }

  // Decide whether voxel (x,y,z) is visible under the current cutaway / overlay mode
  _isVisible(b, x, y, z) {
    if (b === BLOCK.AIR) return false;
    const { cutawayMode, sliceY, overlay, showCeilingConduits } = this.options;

    // In plumbing focus mode, strip upper layers to expose Y=2 pipes & Y=3 wet fixtures cleanly
    if (overlay === 'plumbing') {
      if (y > 3) return false;
      if (y === 3 && (b === BLOCK.REGOLITH || b === BLOCK.WALL || b === BLOCK.PARTITION)) return false;
      return true;
    }

    if (cutawayMode === 'slice') {
      return y <= sliceY;
    }

    if (cutawayMode === 'buried') {
      return true;
    }

    // Default 'architectural' cutaway: peel away overburden above the underground base footprint
    // while preserving the cratered lunar surface rim, Lander, Solar Array, and Ore/Ice veins!
    const overBase = x >= 4 && x <= 42 && z >= 7 && z <= 34;
    if (overBase) {
      if (y >= 6) return false; // Hide solid overburden above ceiling Y=5
      if (y === 5) {
        if (overlay === 'power' || overlay === 'light') {
          return b === BLOCK.CONDUIT || b === BLOCK.LIGHT;
        }
        if (showCeilingConduits && (b === BLOCK.CONDUIT || b === BLOCK.LIGHT)) {
          return true;
        }
        return false; // Hide solid ceiling slabs so rooms are open to view from above!
      }
      if (y === 4 && b === BLOCK.REGOLITH) {
        return false; // Slight bevel so walls pop cleanly
      }
      if (y === 4 && b === BLOCK.CONDUIT && overlay !== 'power' && !showCeilingConduits) {
        return false; // Keep Y=3 Generators, Scrubbers, Waste Unit & Benches unobstructed in Standard cutaway
      }
    }
    return true;
  }

  _pushQuad(buf, offset, x, y, z, face, r, g, b, emit, aos, light) {
    const [nx, ny, nz] = face.n;
    const v = face.v;
    // Two triangles: (0,1,2) and (0,2,3)
    const tris = [0, 1, 2, 0, 2, 3];
    for (let k = 0; k < 6; k++) {
      const vi = tris[k];
      const p = v[vi];
      buf[offset++] = x + p[0];
      buf[offset++] = y + p[1];
      buf[offset++] = z + p[2];
      buf[offset++] = nx;
      buf[offset++] = ny;
      buf[offset++] = nz;
      buf[offset++] = r;
      buf[offset++] = g;
      buf[offset++] = b;
      buf[offset++] = emit;
      buf[offset++] = aos[vi];
      buf[offset++] = light;
    }
    return offset;
  }

  _pushBox(buf, offset, cx, cy, cz, sx, sy, sz, r, g, b, emit, light = 1.0) {
    const x0 = cx - sx * 0.5, y0 = cy, z0 = cz - sz * 0.5;
    for (let f = 0; f < 6; f++) {
      const face = FACES[f];
      const [nx, ny, nz] = face.n;
      const v = face.v;
      const tris = [0, 1, 2, 0, 2, 3];
      for (let k = 0; k < 6; k++) {
        const p = v[tris[k]];
        buf[offset++] = x0 + p[0] * sx;
        buf[offset++] = y0 + p[1] * sy;
        buf[offset++] = z0 + p[2] * sz;
        buf[offset++] = nx;
        buf[offset++] = ny;
        buf[offset++] = nz;
        buf[offset++] = r;
        buf[offset++] = g;
        buf[offset++] = b;
        buf[offset++] = emit;
        buf[offset++] = 1.0;
        buf[offset++] = light;
      }
    }
    return offset;
  }

  rebuildStaticMesh(sim) {
    if (!this.gl) return;
    const { voxels, systems, pheromones, surfaceY, plan } = sim;
    const { overlay } = this.options;
    const buf = this.staticVerts;
    const maxFloats = buf.length - 80 * this.STRIDE;
    let off = 0;

    const isVisAt = (x, y, z) => {
      if (x < 0 || x >= WORLD_W || y < 0 || y >= WORLD_H || z < 0 || z >= WORLD_D) return false;
      return this._isVisible(voxels[idx3(x, y, z)], x, y, z);
    };

    const isOpaqueVis = (x, y, z) => {
      if (x < 0 || x >= WORLD_W || y < 0 || y >= WORLD_H || z < 0 || z >= WORLD_D) return false;
      const b = voxels[idx3(x, y, z)];
      if (!BLOCK_META[b].opaque) return false;
      return this._isVisible(b, x, y, z);
    };

    for (let y = 0; y < WORLD_H; y++) {
      for (let z = 0; z < WORLD_D; z++) {
        for (let x = 0; x < WORLD_W; x++) {
          if (off >= maxFloats) break;
          const i = idx3(x, y, z);
          const b = voxels[i];
          if (!this._isVisible(b, x, y, z)) continue;

          const meta = BLOCK_META[b];
          let [r, g, bl] = meta.color;
          let emit = meta.emissive;

          // Subtle deterministic lunar regolith/floor grain variation so surfaces have tactile depth
          const grain = (((x * 37 + y * 17 + z * 53) & 15) / 15 - 0.5) * 0.055;
          r = Math.max(0, Math.min(1, r + grain));
          g = Math.max(0, Math.min(1, g + grain));
          bl = Math.max(0, Math.min(1, bl + grain));

          // Overlay color modulation
          if (overlay === 'power') {
            const isElec =
              b === BLOCK.GENERATOR || b === BLOCK.SOLAR || b === BLOCK.CONDUIT ||
              b === BLOCK.LIGHT || b === BLOCK.SCRUBBER || b === BLOCK.WASTE_UNIT ||
              b === BLOCK.AIRLOCK_DOOR || b === BLOCK.KITCHEN_UNIT || b === BLOCK.LAB_BENCH || b === BLOCK.WORKBENCH;
            if (isElec) {
              if (systems.poweredMask[i]) {
                r = 1.0; g = 0.84; bl = 0.14; emit = 0.95;
              } else {
                r = 0.94; g = 0.25; bl = 0.25; emit = 0.72; // Unpowered alarm red
              }
            } else {
              r *= 0.42; g *= 0.44; bl *= 0.48; emit = 0;
            }
          } else if (overlay === 'plumbing') {
            const isPlumb =
              b === BLOCK.PIPE || b === BLOCK.WASTE_UNIT || b === BLOCK.BATH_FIXTURE ||
              b === BLOCK.KITCHEN_UNIT || b === BLOCK.LAB_BENCH;
            if (isPlumb) {
              if (systems.plumbedMask[i]) {
                r = 0.16; g = 0.78; bl = 0.98; emit = 0.95;
              } else {
                r = 0.95; g = 0.48; bl = 0.18; emit = 0.7;
              }
            } else {
              r *= 0.42; g *= 0.44; bl *= 0.48; emit = 0;
            }
          } else if (overlay === 'air') {
            // Color room floors by pressurization/O2 status!
            if (y === 2 && (b === BLOCK.FLOOR || b === BLOCK.PIPE)) {
              const roomAbove = plan.roomMap[idx3(x, 3, z)];
              if (roomAbove > 0) {
                const o2 = systems.roomO2[roomAbove] || 0;
                const leak = systems.vacuumMask[idx3(x, 3, z)];
                if (leak) {
                  r = 0.92; g = 0.26; bl = 0.26; emit = 0.45; // Vacuum breach!
                } else if (o2 >= 0.9) {
                  r = 0.16; g = 0.85; bl = 0.62; emit = 0.55; // Sealed & breathable!
                } else {
                  r = 0.92; g = 0.72; bl = 0.22; emit = 0.35; // Sealed, pressurizing
                }
              }
            } else if (b === BLOCK.SCRUBBER && systems.poweredMask[i]) {
              r = 0.22; g = 0.96; bl = 0.72; emit = 0.95;
            }
          } else if (overlay === 'pheromone') {
            if (y === surfaceY[z * WORLD_W + x]) {
              const pOre = pheromones.ore[z * WORLD_W + x];
              const pIce = pheromones.ice[z * WORLD_W + x];
              if (pOre > 0.08 || pIce > 0.08) {
                const tO = Math.min(1, pOre * 0.45);
                const tI = Math.min(1, pIce * 0.45);
                r = Math.min(1, r * (1 - tO * 0.5) + 0.98 * tO);
                g = Math.min(1, g * (1 - tI * 0.5) + 0.45 * tO + 0.82 * tI);
                bl = Math.min(1, bl + 0.98 * tI);
                emit = Math.max(emit, Math.max(tO, tI) * 0.85);
              }
            }
          } else if (overlay === 'light') {
            if (b === BLOCK.LIGHT && systems.poweredMask[i]) {
              r = 1.0; g = 0.97; bl = 0.72; emit = 1.0;
            }
          } else {
            // Standard mode: show live powered state on lights/generators/scrubbers/conduits/pipes
            // plus subtle room-coded floor tinting so each isolated module reads clearly!
            if (y === 2 && (b === BLOCK.FLOOR || b === BLOCK.PIPE)) {
              const rAbove = plan.roomMap[idx3(x, 3, z)];
              if (rAbove === 1) { r = 0.62; g = 0.56; bl = 0.52; }      // Airlock warm hazard deck
              else if (rAbove === 2) { r = 0.60; g = 0.64; bl = 0.69; } // Lobby neutral slate tile
              else if (rAbove === 3) { r = 0.54; g = 0.60; bl = 0.68; } // Habitat calm slate-blue floor
              else if (rAbove === 4) { r = 0.72; g = 0.80; bl = 0.84; } // Bathroom bright ceramic tile
              else if (rAbove === 5) { r = 0.66; g = 0.60; bl = 0.56; } // Kitchen warm galley tile
              else if (rAbove === 6) { r = 0.58; g = 0.57; bl = 0.52; } // Storage utility deck
              else if (rAbove === 7) { r = 0.50; g = 0.52; bl = 0.55; } // Mechanics dark industrial deck
              else if (rAbove === 8) { r = 0.68; g = 0.76; bl = 0.75; } // Science Lab cleanroom floor
              if (b === BLOCK.PIPE && systems.plumbedMask[i]) {
                r = r * 0.65 + 0.14; g = g * 0.65 + 0.28; bl = bl * 0.65 + 0.36;
                emit = 0.18;
              }
            } else if (b === BLOCK.REGOLITH && y <= 5) {
              // Slightly darken excavated underground rock around base so sintered white/grey hull walls pop
              r *= 0.76; g *= 0.76; bl *= 0.78;
            } else if (b === BLOCK.LIGHT) {
              if (systems.poweredMask[i]) { emit = 0.98; }
              else { r = 0.35; g = 0.36; bl = 0.38; emit = 0.05; }
            } else if (b === BLOCK.CONDUIT) {
              emit = systems.poweredMask[i] ? 0.65 : 0.1;
            } else if (b === BLOCK.SCRUBBER) {
              emit = systems.poweredMask[i] ? 0.72 : 0.08;
            } else if (b === BLOCK.PIPE && systems.plumbedMask[i]) {
              emit = 0.45;
            }
          }

          // Emit visible faces only
          for (let f = 0; f < 6; f++) {
            const face = FACES[f];
            const nx = x + face.n[0];
            const ny = y + face.n[1];
            const nz = z + face.n[2];
            if (isOpaqueVis(nx, ny, nz)) continue;

            // Sample real 3D voxel lightmap on the air cell adjacent to this face!
            let lv = 15;
            if (nx >= 0 && nx < WORLD_W && ny >= 0 && ny < WORLD_H && nz >= 0 && nz < WORLD_D) {
              lv = systems.lightMap[idx3(nx, ny, nz)];
              // In architectural cutaway, keep unlit excavated rooms readable (soft floor fill) unless in 'light' overlay
              if (overlay !== 'light' && ny < 6 && lv < 6) {
                lv = 6 + lv * 0.5;
              }
            }
            const lightNorm = Math.min(1, lv / 15);

            // Compute per-vertex Ambient Occlusion (Minecraft smooth corner shading!)
            let aos = [1, 1, 1, 1];
            if (face.ao) {
              aos = [0, 0, 0, 0];
              for (let vi = 0; vi < 4; vi++) {
                const [s1, s2, cr] = face.ao[vi];
                const o1 = isVisAt(x + s1[0], y + s1[1], z + s1[2]) ? 1 : 0;
                const o2 = isVisAt(x + s2[0], y + s2[1], z + s2[2]) ? 1 : 0;
                const oc = isVisAt(x + cr[0], y + cr[1], z + cr[2]) ? 1 : 0;
                const occ = (o1 && o2) ? 3 : (o1 + o2 + oc);
                aos[vi] = 1.0 - occ * 0.16;
              }
            }

            off = this._pushQuad(buf, off, x, y, z, face, r, g, bl, emit, aos, lightNorm);
          }
        }
      }
    }

    this.staticCount = off / this.STRIDE;
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.staticBuf);
    gl.bufferData(gl.ARRAY_BUFFER, buf.subarray(0, off), gl.STATIC_DRAW);
    this.meshDirty = false;
  }

  _buildDynamicAgentMesh(sim) {
    const buf = this.dynVerts;
    let off = 0;
    const maxFloats = buf.length - 120 * this.STRIDE;
    const { cutawayMode, sliceY } = this.options;

    for (let i = 0; i < sim.agents.length; i++) {
      if (off >= maxFloats) break;
      const a = sim.agents[i];
      if (cutawayMode === 'slice' && a.y > sliceY + 1.5) continue;

      const roleRgb = ROLE_META[a.role]?.rgb || [0.9, 0.9, 0.9];

      // Rover lower chassis (metallic dark titanium body)
      off = this._pushBox(buf, off, a.x, a.y + 0.04, a.z, 0.58, 0.24, 0.58, 0.24, 0.28, 0.34, 0.08, 1.0);
      // Top role-colored LED halo ring (inspired by Slugbot's WS2812B LED ring!)
      off = this._pushBox(buf, off, a.x, a.y + 0.28, a.z, 0.46, 0.14, 0.46, roleRgb[0], roleRgb[1], roleRgb[2], 0.95, 1.0);

      // Cargo indicator block on top when hauling foraged metal / ice / regolith
      if (a.carryType) {
        const cr = a.carryType === 'metal' ? [0.92, 0.60, 0.24]
          : a.carryType === 'ice' ? [0.46, 0.88, 1.0]
          : [0.68, 0.68, 0.72];
        off = this._pushBox(buf, off, a.x, a.y + 0.44, a.z, 0.26, 0.22, 0.26, cr[0], cr[1], cr[2], 0.55, 1.0);
      }

      // Active sintering/excavation pulse indicator when working on a block
      if (a.state === 'work' && a.targetTask) {
        const t = a.targetTask;
        const pulse = a.role === 'excavate' ? [1.0, 0.65, 0.15] : [0.35, 0.95, 0.85];
        off = this._pushBox(buf, off, t.x + 0.5, t.y + 0.25, t.z + 0.5, 0.42, 0.42, 0.42, pulse[0], pulse[1], pulse[2], 0.92, 1.0);
      }
    }

    this.dynCount = off / this.STRIDE;
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.dynBuf);
    gl.bufferData(gl.ARRAY_BUFFER, buf.subarray(0, off), gl.DYNAMIC_DRAW);
  }

  _bindVertexAttribs(buffer) {
    const gl = this.gl;
    const strideBytes = this.STRIDE * 4;
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    gl.enableVertexAttribArray(this.loc.aPos);
    gl.vertexAttribPointer(this.loc.aPos, 3, gl.FLOAT, false, strideBytes, 0);
    gl.enableVertexAttribArray(this.loc.aNormal);
    gl.vertexAttribPointer(this.loc.aNormal, 3, gl.FLOAT, false, strideBytes, 12);
    gl.enableVertexAttribArray(this.loc.aColor);
    gl.vertexAttribPointer(this.loc.aColor, 3, gl.FLOAT, false, strideBytes, 24);
    gl.enableVertexAttribArray(this.loc.aEmit);
    gl.vertexAttribPointer(this.loc.aEmit, 1, gl.FLOAT, false, strideBytes, 36);
    gl.enableVertexAttribArray(this.loc.aAo);
    gl.vertexAttribPointer(this.loc.aAo, 1, gl.FLOAT, false, strideBytes, 40);
    gl.enableVertexAttribArray(this.loc.aLight);
    gl.vertexAttribPointer(this.loc.aLight, 1, gl.FLOAT, false, strideBytes, 44);
  }

  render(sim) {
    const gl = this.gl;
    if (!gl) return;

    // Resize canvas cleanly to match device pixel ratio
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = Math.max(1, Math.floor(this.canvas.clientWidth * dpr));
    const h = Math.max(1, Math.floor(this.canvas.clientHeight * dpr));
    if (this.canvas.width !== w || this.canvas.height !== h) {
      this.canvas.width = w;
      this.canvas.height = h;
      if (this.labelCanvas) {
        this.labelCanvas.width = w;
        this.labelCanvas.height = h;
      }
    }

    if (this.meshDirty || sim.voxelsDirty || (this.options.overlay === 'pheromone' && sim.tick % 4 === 0)) {
      this.rebuildStaticMesh(sim);
      sim.voxelsDirty = false;
    }

    this._buildDynamicAgentMesh(sim);

    gl.viewport(0, 0, w, h);
    if (this.options.darkSky) {
      gl.clearColor(0.055, 0.070, 0.102, 1.0); // Deep lunar space sky
    } else {
      gl.clearColor(0.89, 0.91, 0.94, 1.0);    // Clean studio light backdrop
    }
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    const { target, yaw, pitch, dist } = this.cam;
    const cp = Math.cos(pitch);
    const eye = [
      target[0] + Math.sin(yaw) * cp * dist,
      target[1] + Math.sin(pitch) * dist,
      target[2] + Math.cos(yaw) * cp * dist,
    ];
    const proj = mat4Perspective((42 * Math.PI) / 180, w / h, 0.5, 220.0);
    const view = mat4LookAt(eye, target, [0, 1, 0]);
    const mvp = mat4Mul(proj, view);

    gl.useProgram(this.prog);
    gl.uniformMatrix4fv(this.loc.uMVP, false, mvp);
    gl.uniform3f(this.loc.uSunDir, 0.45, 0.80, 0.39);

    if (this.staticCount > 0) {
      this._bindVertexAttribs(this.staticBuf);
      gl.drawArrays(gl.TRIANGLES, 0, this.staticCount);
    }
    if (this.dynCount > 0) {
      this._bindVertexAttribs(this.dynBuf);
      gl.drawArrays(gl.TRIANGLES, 0, this.dynCount);
    }

    this._renderLabels(sim, mvp, w, h, dpr);
  }

  _renderLabels(sim, mvp, w, h, dpr) {
    if (!this.labelCtx) return;
    const ctx = this.labelCtx;
    ctx.clearRect(0, 0, w, h);
    if (!this.options.showLabels) return;

    const roomMapByKey = {};
    if (sim.systemsSummary?.air?.rooms) {
      for (const r of sim.systemsSummary.air.rooms) roomMapByKey[r.key] = r;
    }

    ctx.save();
    ctx.font = `600 ${Math.round(11 * dpr)}px ui-monospace, SFMono-Regular, Menlo, monospace`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';

    for (const lbl of ROOM_LABELS) {
      if (this.options.cutawayMode === 'buried' && lbl.roomKey !== null) continue;
      const p = projectPoint(mvp, lbl.x, lbl.y, lbl.z, w, h);
      if (!p) continue;

      const rm = lbl.roomKey ? roomMapByKey[lbl.roomKey] : null;
      let statusDot = null;
      if (rm) {
        statusDot = rm.breathable ? '#34d399' : rm.sealed ? '#facc15' : '#94a3b8';
      }

      const textW = ctx.measureText(lbl.text).width;
      const padX = 7 * dpr + (statusDot ? 9 * dpr : 0);
      const boxW = textW + padX * 2 - (statusDot ? 4 * dpr : 0);
      const boxH = 19 * dpr;
      const bx = p.sx - boxW / 2;
      const by = p.sy - boxH / 2;

      ctx.fillStyle = this.options.darkSky ? 'rgba(13, 18, 28, 0.82)' : 'rgba(255, 255, 255, 0.88)';
      ctx.strokeStyle = this.options.darkSky ? 'rgba(148, 163, 184, 0.35)' : 'rgba(30, 41, 59, 0.25)';
      ctx.lineWidth = 1 * dpr;
      ctx.beginPath();
      ctx.roundRect ? ctx.roundRect(bx, by, boxW, boxH, 4 * dpr) : ctx.rect(bx, by, boxW, boxH);
      ctx.fill();
      ctx.stroke();

      if (statusDot) {
        ctx.fillStyle = statusDot;
        ctx.beginPath();
        ctx.arc(bx + 8 * dpr, p.sy, 3.2 * dpr, 0, Math.PI * 2);
        ctx.fill();
      }

      ctx.fillStyle = this.options.darkSky ? '#e2e8f0' : '#0f172a';
      ctx.fillText(lbl.text, p.sx + (statusDot ? 4 * dpr : 0), p.sy + 0.5 * dpr);
    }
    ctx.restore();
  }
}
