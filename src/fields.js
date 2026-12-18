// Stigmergic pheromone fields (evaporating surface foraging trails) and
// 3D morphogen / utility stimulus overlays for visualization and agent sensing.

import { WORLD_W, WORLD_D } from './constants.js';

export class SurfacePheromoneGrid {
  constructor() {
    this.w = WORLD_W;
    this.d = WORLD_D;
    // Separate evaporating chemical trails for metal ore & water ice (inspired by swarm_intelligence)
    this.ore = new Float32Array(WORLD_W * WORLD_D);
    this.ice = new Float32Array(WORLD_W * WORLD_D);
    this.traffic = new Float32Array(WORLD_W * WORLD_D);
  }

  idx(x, z) {
    const cx = Math.max(0, Math.min(this.w - 1, x | 0));
    const cz = Math.max(0, Math.min(this.d - 1, z | 0));
    return cz * this.w + cx;
  }

  deposit(channel, x, z, amount) {
    const arr = this[channel];
    if (!arr) return;
    const i = this.idx(x, z);
    arr[i] = Math.min(6.0, arr[i] + amount);
  }

  at(channel, x, z) {
    const arr = this[channel];
    if (!arr) return 0;
    return arr[this.idx(x, z)];
  }

  // Sense gradient vector [dx, dz] over an 8-direction ring
  grad(channel, x, z, radius = 2.5) {
    const arr = this[channel];
    if (!arr) return [0, 0];
    let gx = 0;
    let gz = 0;
    let sum = 0;
    for (let k = 0; k < 8; k++) {
      const a = (k / 8) * Math.PI * 2;
      const cx = Math.cos(a);
      const cz = Math.sin(a);
      const sx = Math.round(x + cx * radius);
      const sz = Math.round(z + cz * radius);
      if (sx < 0 || sx >= this.w || sz < 0 || sz >= this.d) continue;
      const v = arr[sz * this.w + sx];
      gx += cx * v;
      gz += cz * v;
      sum += v;
    }
    if (sum < 0.05) return [0, 0];
    const m = Math.hypot(gx, gz);
    return m > 1e-6 ? [gx / m, gz / m] : [0, 0];
  }

  evaporate(rate = 0.015) {
    const keep = 1 - rate;
    const keepTraffic = 1 - rate * 0.6;
    for (let i = 0; i < this.ore.length; i++) {
      this.ore[i] *= keep;
      if (this.ore[i] < 0.005) this.ore[i] = 0;
      this.ice[i] *= keep;
      if (this.ice[i] < 0.005) this.ice[i] = 0;
      this.traffic[i] *= keepTraffic;
      if (this.traffic[i] < 0.005) this.traffic[i] = 0;
    }
  }
}
