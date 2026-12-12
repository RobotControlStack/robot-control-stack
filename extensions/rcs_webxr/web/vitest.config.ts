import { defineConfig } from "vitest/config";

export default defineConfig({
  test: {
    include: ["tests/unit/**/*.test.ts"],
    environment: "node",
    coverage: {
      provider: "v8",
      include: ["src/**/*.ts"],
      // The DOM and rendering layer is thin glue over the pure modules and is covered by the Playwright
      // end-to-end tests; the 90% line target applies to everything else.
      exclude: ["src/main.ts", "src/ui/**", "src/render/**", "src/xr/session.ts", "src/camera/peer-webrtc.ts"],
      thresholds: { lines: 90 },
      reporter: ["text", "html"],
    },
  },
});
