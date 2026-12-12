// Fixtures and helpers of the end-to-end tests against the real Python server (tests/e2e/real/*.spec.ts).
//
// `backend` starts `tests/e2e_backend/backend.py` for the test (see backend.ts) and stops it afterwards; its
// log is attached to the test result. The page is the bundle served by the Python server itself, opened at
// the server's own origin, so the WebSocket URL comes from `location` exactly as in the headset.

import { mkdirSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import path from "node:path";

import type { Page, TestInfo } from "@playwright/test";

import { Backend, MESH_CACHE, backendPython, sleep } from "./backend";
import type { BackendOptions, ServerInput } from "./backend";
import { test as base, expect } from "./fixtures";

export interface RealFixtures {
  /** options of the per-test backend; override with `test.use({ backendOptions: ... })` */
  backendOptions: BackendOptions;
  /** the real Python server for this test */
  backend: Backend;
}

/** Directory of the machine-wide backend locks (in the ignored generated fixtures directory). */
const LOCKS = path.join(path.dirname(MESH_CACHE), "locks");
const held = new Map<Backend, string>();

function alive(pid: number): boolean {
  try {
    process.kill(pid, 0);
    return true;
  } catch {
    return false;
  }
}

/** Takes the lock `name` (a directory created atomically), waiting for its holder; frees locks of dead holders. */
async function acquire(name: string, timeoutMs = 300_000): Promise<string> {
  mkdirSync(LOCKS, { recursive: true });
  const lock = path.join(LOCKS, name);
  const end = Date.now() + timeoutMs;
  for (;;) {
    try {
      mkdirSync(lock);
      writeFileSync(path.join(lock, "pid"), String(process.pid));
      return lock;
    } catch {
      let owner = 0;
      try {
        owner = Number(readFileSync(path.join(lock, "pid"), "utf-8"));
      } catch {
        // being created or removed right now
      }
      if (owner > 0 && !alive(owner)) rmSync(lock, { recursive: true, force: true });
      if (Date.now() > end) throw new Error(`lock ${name} not free within ${String(timeoutMs)} ms`);
      await sleep(200);
    }
  }
}

/** Starts a backend for a test, skipping (locally) or failing (CI) if there is no usable Python. */
export async function startBackend(options: BackendOptions, testInfo: TestInfo, name = "backend"): Promise<Backend> {
  const { python, reason } = backendPython();
  if (python === null) {
    if (process.env.CI !== undefined && process.env.CI !== "") throw new Error(`real-backend tests cannot run: ${reason}`);
    testInfo.skip(true, `real-backend tests skipped: ${reason}`);
  }
  const lock = options.exclusive === undefined ? null : await acquire(options.exclusive);
  try {
    const backend = await Backend.start(options, testInfo.outputPath(`${name}.log`), testInfo.outputPath(`${name}-scratch`));
    if (lock !== null) held.set(backend, lock);
    return backend;
  } catch (err) {
    if (lock !== null) rmSync(lock, { recursive: true, force: true });
    throw err;
  }
}

export async function stopBackend(backend: Backend, testInfo: TestInfo, name = "backend"): Promise<void> {
  const code = await backend.stop();
  const lock = held.get(backend);
  if (lock !== undefined) {
    held.delete(backend);
    rmSync(lock, { recursive: true, force: true });
  }
  if (testInfo.status !== testInfo.expectedStatus) {
    await testInfo.attach(`${name}.log`, { path: testInfo.outputPath(`${name}.log`), contentType: "text/plain" });
  }
  // a backend that did not shut down cleanly is a bug of the server (e.g. a thread that does not stop)
  expect(code, `${name} exit code (see ${name}.log)`).toBe(0);
}

export const test = base.extend<RealFixtures>({
  backendOptions: [{}, { option: true }],
  backend: async ({ backendOptions }, use, testInfo) => {
    const backend = await startBackend(backendOptions, testInfo);
    try {
      await use(backend);
    } finally {
      await stopBackend(backend, testInfo);
    }
  },
});

export { expect };

/** Opens the app as served by the Python server (debug hook on) and waits for the handshake. */
export async function openReal(page: Page, backend: Backend, params: Record<string, string> = {}): Promise<void> {
  const query = new URLSearchParams({ debug: "1", ...params });
  await page.goto(`${backend.url}?${query.toString()}`);
  await expect(page.getByTestId("connection")).toHaveText("connected");
}

/** Presses "Enter AR" and waits until the server has seen `xr_entered` and an input after it. */
export async function enterXrReal(page: Page, backend: Backend): Promise<void> {
  const before = (await backend.events()).sessions.length;
  await page.getByTestId("enter-xr").click();
  await backend.waitForSession("xr_entered", before);
  await backend.nextInput();
}

/** The newest input the server received after everything set on the emulated Quest so far took effect. */
export async function settled(backend: Backend, predicate?: (m: ServerInput) => boolean): Promise<ServerInput> {
  return backend.settledInput(predicate);
}

/**
 * Stops the page's frame loop (IWER schedules every XR frame with window.requestAnimationFrame): while frozen,
 * no XR frame runs and no `input` is sent, but the WebSocket stays open and keeps answering pings.
 */
export async function freezeFrames(page: Page): Promise<void> {
  await page.evaluate(() => {
    const w = window as unknown as { __frozen?: boolean; __held?: FrameRequestCallback[]; __raf?: typeof requestAnimationFrame };
    if (w.__raf === undefined) {
      const raf = window.requestAnimationFrame.bind(window);
      w.__raf = raf;
      w.__held = [];
      window.requestAnimationFrame = (cb: FrameRequestCallback) => {
        if (w.__frozen === true) {
          w.__held?.push(cb);
          return 0;
        }
        return raf(cb);
      };
    }
    w.__frozen = true;
  });
}

export async function unfreezeFrames(page: Page): Promise<void> {
  await page.evaluate(() => {
    const w = window as unknown as { __frozen?: boolean; __held?: FrameRequestCallback[]; __raf?: typeof requestAnimationFrame };
    w.__frozen = false;
    const held = w.__held ?? [];
    w.__held = [];
    for (const cb of held) w.__raf?.(cb);
  });
}
