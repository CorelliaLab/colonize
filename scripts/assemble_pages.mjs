#!/usr/bin/env node
// Assembles dist_site/ for GitHub Pages deployment with clean version compartmentalization:
//   - index.html      <- Bimanual 7-DOF Flat-Pack Cabinet Assembly Cell (Rapier3D + Toolbelt + Zero-Clipping)
//   - collective.html <- Colonize v2.0 Industrialized Robotic Construction Collective (5 Dynamic-Range Builds)
//   - monographs.html <- Dual-Series Research Monograph Reader (Series II v2 Collective + Series I v1 Swarm Archive)
//   - v1/vault.html   <- Colonize v1.1 Archive (Stigmergic Corbelled Lunar Vault + LSMS Crane / 8-Cable CDPR)
//   - v1/voxel.html   <- Colonize v1.0 Archive (Underground Voxel Moonbase standalone demo)
//   - legacy.html     <- Backward-compatible mirror of v1/voxel.html
//   - assets/         <- Vite bundled CSS/JS/WASM/fonts
//   - exports/        <- WarpCraft JSON / ASCII / Python exports

import fs from 'node:fs';
import path from 'node:path';

const outDir = path.resolve('dist_site');
const v1Dir = path.join(outDir, 'v1');
fs.mkdirSync(v1Dir, { recursive: true });

if (fs.existsSync(path.resolve('dist/colonize_standalone.html'))) {
  const rawStandalone = fs.readFileSync(path.resolve('dist/colonize_standalone.html'), 'utf8');
  const v1Banner = `<div style="position:fixed;bottom:10px;right:12px;z-index:9999;display:flex;gap:6px;font-family:Inter,system-ui,sans-serif;font-size:12px;">
    <a href="../index.html" style="background:#38bdf8;color:#06101c;font-weight:600;padding:6px 10px;border-radius:6px;text-decoration:none;box-shadow:0 4px 16px rgba(0,0,0,0.4);">← Flat-Pack 7-DOF Cell</a>
    <a href="../collective.html" style="background:#1e293b;color:#e2e8f0;border:1px solid #334155;padding:6px 10px;border-radius:6px;text-decoration:none;">v2 Site Overview</a>
    <a href="./vault.html" style="background:#1e293b;color:#e2e8f0;border:1px solid #334155;padding:6px 10px;border-radius:6px;text-decoration:none;">v1.1 Corbelled Vault</a>
    <a href="../monographs.html#v1/00-index" style="background:#1e293b;color:#e2e8f0;border:1px solid #334155;padding:6px 10px;border-radius:6px;text-decoration:none;">v1 Monographs</a>
  </div>`;
  const v1VoxelHtml = rawStandalone.replace('</body>', `${v1Banner}\n</body>`);
  fs.writeFileSync(path.join(v1Dir, 'voxel.html'), v1VoxelHtml);

  const legacyBanner = v1Banner
    .replaceAll('../index.html', './index.html')
    .replaceAll('../collective.html', './collective.html')
    .replaceAll('./vault.html', './v1/vault.html')
    .replaceAll('../monographs.html', './monographs.html');
  fs.writeFileSync(path.join(outDir, 'legacy.html'), rawStandalone.replace('</body>', `${legacyBanner}\n</body>`));
}

if (fs.existsSync(path.resolve('exports'))) {
  fs.cpSync(path.resolve('exports'), path.join(outDir, 'exports'), { recursive: true });
}

console.log(
  'Assembled GitHub Pages site in dist_site/ (index.html [Flat-Pack 7-DOF Cell] + collective.html [v2 Site Overview] + monographs.html + v1/vault.html + v1/voxel.html)',
);
