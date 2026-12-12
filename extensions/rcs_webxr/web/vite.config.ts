import { fileURLToPath } from "node:url";
import { defineConfig } from "vite";

// The bundle is written into the Python package so that it ships in the wheel.
const outDir = fileURLToPath(new URL("../src/rcs_webxr/web_dist", import.meta.url));

export default defineConfig({
  // relative asset paths: the Python server may mount the app under any path
  base: "./",
  build: {
    outDir,
    emptyOutDir: true,
  },
  preview: {
    port: 4173,
    strictPort: true,
  },
});
