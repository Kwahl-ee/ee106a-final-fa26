import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import { portfolioEditorPlugin } from './dev/portfolio-editor-plugin';

// `base: './'` makes every asset path relative, so the same build works at
// https://<user>.github.io/<repo>/ and when opened from any other folder.
export default defineConfig({
  base: './',
  plugins: [
    react(),
    // Local Developer Mode save/upload endpoints. `apply: 'serve'` inside the
    // plugin keeps it out of `vite build` entirely.
    portfolioEditorPlugin(),
  ],
  server: {
    host: 'localhost',
    port: 5173,
    strictPort: false,
  },
  build: {
    outDir: 'dist',
    assetsInlineLimit: 0,
    chunkSizeWarningLimit: 900,
  },
});
