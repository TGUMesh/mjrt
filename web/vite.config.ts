// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import { defineConfig } from 'vite';

// During development the API comes from host/mock_mjrt.py (or a real mjweb: MJRT_API=http://<qnx-ip>:8080).
export default defineConfig({
  base: './',
  server: {
    port: 5173,
    strictPort: true,
    proxy: { '/api': { target: process.env.MJRT_API ?? 'http://127.0.0.1:8091', changeOrigin: true } },
    fs: { allow: ['..'] },          // the Playground's examples live in ../models/play
  },
  build: { outDir: 'dist', target: 'es2022', chunkSizeWarningLimit: 1500 },
});
