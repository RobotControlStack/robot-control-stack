import { defineConfig, devices } from "@playwright/test";

// Port of the static server for the built app; override with RCS_WEBXR_E2E_PORT when 4173 is taken.
const port = Number(process.env.RCS_WEBXR_E2E_PORT ?? 4173);
const baseURL = `http://localhost:${String(port)}`;

export default defineConfig({
  testDir: "tests/e2e",
  // generates the FR3 scene fixture (not committed) with the Python exporter, see tests/README.md
  globalSetup: "./tests/e2e/global-setup.ts",
  forbidOnly: !!process.env.CI,
  retries: process.env.CI ? 1 : 0,
  // each test starts its own mock WebSocket server on a free port, so tests run in parallel
  workers: 2,
  reporter: process.env.CI ? "list" : [["list"], ["html", { open: "never" }]],
  use: {
    baseURL,
    headless: true,
    trace: "retain-on-failure",
  },
  projects: [
    {
      name: "chromium",
      use: {
        ...devices["Desktop Chrome"],
        launchOptions: {
          // camera windows over real WebRTC between two pages of this browser (tests/README.md):
          // - host candidates with real addresses instead of mDNS names, which need multicast to resolve
          // - videos play without a user gesture, as muted autoplay does in the Quest browser
          args: ["--disable-features=WebRtcHideLocalIpsWithMdns", "--autoplay-policy=no-user-gesture-required"],
        },
      },
    },
  ],
  webServer: {
    // serve the built bundle, as the Python package does
    command: `npm run build && npm run preview -- --port ${String(port)}`,
    url: baseURL,
    // never test against a server some other checkout left running on the port
    reuseExistingServer: false,
    timeout: 120_000,
  },
});
