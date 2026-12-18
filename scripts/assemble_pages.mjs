#!/usr/bin/env node
// Assembles dist_site/ for GitHub Pages deployment:
//   - index.html      <- Vite-built Colonize v2.1 3D Simulator (Three.js + Rapier3D)
//   - monographs.html <- Vite-built Research Monograph Reader (KaTeX + Mermaid)
//   - legacy.html     <- Iteration 1 standalone underground moonbase demo (archived)
//   - assets/         <- Vite bundled CSS/JS/WASM/fonts
//   - exports/        <- WarpCraft JSON / ASCII / Python exports

import fs from 'node:fs';
import path from 'node:path';

const outDir = path.resolve('dist_site');
fs.mkdirSync(outDir, { recursive: true });
if (fs.existsSync(path.resolve('dist/colonize_standalone.html'))) {
  fs.copyFileSync(path.resolve('dist/colonize_standalone.html'), path.join(outDir, 'legacy.html'));
}
if (fs.existsSync(path.resolve('exports'))) {
  fs.cpSync(path.resolve('exports'), path.join(outDir, 'exports'), { recursive: true });
}
console.log('Assembled GitHub Pages site in dist_site/ (index.html [v2.1] + monographs.html + legacy.html + exports/)');
