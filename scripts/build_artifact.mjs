#!/usr/bin/env node
// Bundles the modular ES modules under src/ and site/ into a single zero-dependency standalone HTML file
// at dist/colonize_standalone.html (works offline and on GitHub Pages with zero external CDNs).

import fs from 'node:fs';
import path from 'node:path';

const files = [
  'src/constants.js',
  'src/terrain.js',
  'src/fields.js',
  'src/grammar.js',
  'src/systems.js',
  'src/swarm.js',
  'src/sim.js',
  'src/warpcraft_export.js',
  'site/renderer3d.js',
  'site/ui.js',
];

function stripModuleSyntax(src, filename) {
  let out = src;
  // Remove single-line and multi-line import statements
  out = out.replace(/^\s*import\s+[\s\S]*?from\s+['"][^'"]+['"];\s*$/gm, '');
  // Replace `export ` keywords
  out = out.replace(/^\s*export\s+(const|let|var|function|class)\s+/gm, '$1 ');
  return `\n// === ${filename} ===\n${out.trim()}\n`;
}

const bundleParts = files.map((f) => stripModuleSyntax(fs.readFileSync(path.resolve(f), 'utf8'), f));
const bundleJs = `(function(){\n'use strict';\n${bundleParts.join('\n')}\nmountColonizeApp(document);\n})();`;

const indexHtml = fs.readFileSync(path.resolve('site/index.html'), 'utf8');
const standaloneHtml = indexHtml.replace(
  /<script type="module">[\s\S]*?<\/script>/,
  `<script>\n${bundleJs}\n</script>`
);

fs.mkdirSync(path.resolve('dist'), { recursive: true });
fs.writeFileSync(path.resolve('dist/colonize_standalone.html'), standaloneHtml);
console.log(`Built dist/colonize_standalone.html (${standaloneHtml.length} bytes, bundleJs=${bundleJs.length} bytes)`);
