#!/usr/bin/env node
// Assembles dist_site/ for GitHub Pages deployment:
//   - index.html      <- dist/colonize_standalone.html (3D WebGL simulator)
//   - monographs.html <- Vite-built Research Monograph Reader (with KaTeX + Mermaid)
//   - assets/         <- Vite bundled CSS/JS/fonts
//   - exports/        <- WarpCraft JSON / ASCII / Python exports

import fs from 'node:fs';
import path from 'node:path';

const outDir = path.resolve('dist_site');
fs.mkdirSync(outDir, { recursive: true });
fs.copyFileSync(path.resolve('dist/colonize_standalone.html'), path.join(outDir, 'index.html'));
fs.cpSync(path.resolve('exports'), path.join(outDir, 'exports'), { recursive: true });
console.log('Assembled GitHub Pages site in dist_site/ (index.html + monographs.html + exports/)');
