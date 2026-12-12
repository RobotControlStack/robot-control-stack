// Playwright fixtures shared by the end-to-end tests: a mock server per test, the emulated Quest, and small
// helpers to open the app against a server and to operate it.

import { test as base, expect } from "@playwright/test";
import type { Page } from "@playwright/test";

import type { Input } from "../../../src/protocol/codec";
import { MockServer } from "./mock-server";
import type { MockConnection, MockServerOptions } from "./mock-server";
import { Quest, installQuest } from "./quest";
import type { QuestOptions } from "./quest";

export interface Fixtures {
  /** options of the per-test mock server; override with `test.use({ serverOptions: ... })` */
  serverOptions: MockServerOptions;
  /** a mock server started for the test and closed after it */
  server: MockServer;
  /** options of the emulated Quest; override with `test.use({ questOptions: ... })` */
  questOptions: QuestOptions;
  /** the emulated Quest 3, installed into the page before the app loads */
  quest: Quest;
}

export const test = base.extend<Fixtures>({
  serverOptions: [{}, { option: true }],
  questOptions: [{}, { option: true }],
  server: async ({ serverOptions }, use) => {
    const server = await MockServer.start(serverOptions);
    await use(server);
    await server.close();
  },
  quest: async ({ page, questOptions }, use) => {
    await installQuest(page, questOptions);
    await use(new Quest(page));
  },
});

export { expect };

/**
 * App URL with the WebSocket URL of `server` (or any other server, e.g. a real Python server) and further
 * query parameters such as `device` and `role`.
 */
export function appUrl(wsUrl: string, params: Record<string, string> = {}): string {
  const query = new URLSearchParams({ ws: wsUrl, ...params });
  return `/?${query.toString()}`;
}

/** Opens the app against `server` and waits until the handshake is done. */
export async function openApp(page: Page, server: MockServer, params: Record<string, string> = {}): Promise<MockConnection> {
  const index = server.connections.length;
  await page.goto(appUrl(server.url, params));
  const conn = await server.connection(index);
  await expect(page.getByTestId("connection")).toHaveText("connected");
  return conn;
}

/**
 * Clicks a page button while the emulated session runs (IWER's canvas covers the page then, so a real
 * pointer click would hit the canvas).
 */
export async function clickButton(page: Page, testId: string): Promise<void> {
  await page.getByTestId(testId).dispatchEvent("click");
}

/** Presses "Enter AR" and waits for `xr_entered` and the first input. */
export async function enterXr(page: Page, conn: MockConnection): Promise<void> {
  await page.getByTestId("enter-xr").click();
  await conn.waitForSession("xr_entered");
  await conn.nextInput();
}

/** The input of a frame that started after everything set so far took effect (two frames later). */
export async function settledInput(conn: MockConnection, predicate: (m: Input) => boolean = () => true): Promise<Input> {
  await conn.nextInput();
  return conn.nextInput(predicate);
}
