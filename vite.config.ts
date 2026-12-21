import { resolve } from 'node:path';
import { defineConfig } from 'vite';

export default defineConfig({
  base: './',
  build: {
    outDir: 'dist_site',
    emptyOutDir: true,
    sourcemap: false,
    target: 'es2022',
    rollupOptions: {
      input: {
        main: resolve(__dirname, 'index.html'),
        collective: resolve(__dirname, 'collective.html'),
        v1Vault: resolve(__dirname, 'v1/vault.html'),
      },
    },
  },
});
