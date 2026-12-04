import { defineConfig } from 'vite';

// COOP/COEP make the page cross-origin isolated, which SharedArrayBuffer needs (sim worker -> render pose buffer).
const isolation = { 'Cross-Origin-Opener-Policy': 'same-origin', 'Cross-Origin-Embedder-Policy': 'require-corp' };

export default defineConfig({
  base: './',
  server: { host: '127.0.0.1', port: 5174, strictPort: true, headers: isolation },
  preview: { host: '127.0.0.1', port: 4174, strictPort: true, headers: isolation },
  worker: { format: 'es' },
  build: { target: 'es2022', chunkSizeWarningLimit: 4000 },
});
