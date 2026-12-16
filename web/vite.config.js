import { defineConfig } from 'vite';

export default defineConfig({
  // Relative asset URLs so the built site works from any folder or subpath.
  base: './',
  server: {
    // The Code tab imports the sketch from ../selfBalance/selfBalance.ino.
    fs: { allow: ['..'] },
  },
  build: {
    target: 'es2022',
    chunkSizeWarningLimit: 900,
  },
});
