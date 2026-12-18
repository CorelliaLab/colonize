import { resolve } from 'node:path';
import { defineConfig } from 'vite';

export default defineConfig({
  base: './',
  build: {
    outDir: 'dist_site',
    emptyOutDir: false,
    sourcemap: false,
    target: 'es2022',
    rollupOptions: {
      input: {
        monographs: resolve(__dirname, 'monographs.html'),
      },
      output: {
        inlineDynamicImports: true,
      },
    },
  },
});
