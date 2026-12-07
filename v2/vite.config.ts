import { createHash } from 'node:crypto';
import { readFileSync, statSync } from 'node:fs';
import { defineConfig, type Plugin } from 'vite';

// COOP/COEP make the page cross-origin isolated, which SharedArrayBuffer needs (sim worker -> render pose buffer).
const isolation = { 'Cross-Origin-Opener-Policy': 'same-origin', 'Cross-Origin-Embedder-Policy': 'require-corp' };

// The repo lives in iCloud Drive, which rewrites file metadata (extended attributes, ctime) when it syncs or when
// another process (tsc, git, the tests) reads a file. The watcher reported that as an edit, so the page reloaded at
// random (restarting the sim) and the server sometimes restarted twice and lost its port. A change is passed on only
// when the file's content differs from the last content seen (the first time: when it was modified after the start).
function ignoreMetadataChanges(): Plugin {
  return {
    name: 'ignore-metadata-changes',
    configureServer(server) {
      const start = Date.now(), seen = new Map<string, string>();
      const w = server.watcher as unknown as { emit(event: string | symbol, ...args: unknown[]): boolean };
      const emit = w.emit.bind(w);
      w.emit = (event, ...args) => {
        const file = args[0];
        if (event === 'change' && typeof file === 'string') {
          let m: number, h: string;
          try { m = statSync(file).mtimeMs; h = createHash('sha1').update(readFileSync(file)).digest('hex'); } catch { return emit(event, ...args); }
          const prev = seen.get(file);
          seen.set(file, h);
          if (prev === undefined ? m < start - 1000 : h === prev) return false;
        }
        return emit(event, ...args);
      };
    },
  };
}

export default defineConfig({
  base: './',
  plugins: [ignoreMetadataChanges()],
  server: { host: '127.0.0.1', port: 5174, strictPort: true, headers: isolation },
  preview: { host: '127.0.0.1', port: 4174, strictPort: true, headers: isolation },
  worker: { format: 'es' },
  build: { target: 'es2022', chunkSizeWarningLimit: 4000 },
});
