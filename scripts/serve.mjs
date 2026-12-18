#!/usr/bin/env node
// Tiny static HTTP server for local browser previewing & automated browser verification.

import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';

const root = path.resolve('.');
const port = Number(process.argv[2] ?? 8090);

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.js':   'application/javascript; charset=utf-8',
  '.mjs':  'application/javascript; charset=utf-8',
  '.css':  'text/css; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.txt':  'text/plain; charset=utf-8',
  '.svg':  'image/svg+xml',
  '.png':  'image/png',
};

const server = http.createServer((req, res) => {
  const urlPath = (req.url || '/').split('?')[0];
  if (urlPath === '/' || urlPath === '/site') {
    res.writeHead(302, { Location: '/site/' });
    res.end();
    return;
  }
  const rel = urlPath === '/site/' ? '/site/index.html' : urlPath;
  const full = path.resolve(root, '.' + rel);
  if (!full.startsWith(root) || !fs.existsSync(full) || fs.statSync(full).isDirectory()) {
    res.writeHead(404);
    res.end('Not found');
    return;
  }
  const ext = path.extname(full);
  res.writeHead(200, { 'Content-Type': MIME[ext] || 'application/octet-stream' });
  fs.createReadStream(full).pipe(res);
});

server.listen(port, '127.0.0.1', () => {
  console.log(`Colonize preview server listening on http://127.0.0.1:${port}`);
});
