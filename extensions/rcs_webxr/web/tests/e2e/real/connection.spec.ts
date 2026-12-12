// End to end against the real Python server: the bundle as the server serves it, the handshake, roles,
// takeover, the `?ws=` override, ping/pong and reconnects. See tests/README.md, "Against the real Python server".

import type { Response } from "@playwright/test";

import { poll } from "../helpers/backend";
import { enterXrReal, expect, openReal, test } from "../helpers/real";

interface ClientInfo {
  client_id: number;
  role: string;
  device_name: string;
  rtt: number | null;
}

interface Info {
  port: number;
  mode: string;
  device_name: string | null;
  operator: ClientInfo | null;
  clients: ClientInfo[];
}

test.describe("the page served by the Python server", () => {
  test("loads every file of the built bundle with the right content type", async ({ page, backend }) => {
    const responses: Response[] = [];
    const failed: string[] = [];
    page.on("response", (r) => responses.push(r));
    page.on("requestfailed", (r) => failed.push(`${r.url()}: ${r.failure()?.errorText ?? "?"}`));
    const errors: string[] = [];
    page.on("pageerror", (e) => errors.push(e.message));
    await openReal(page, backend);
    await expect(page).toHaveTitle("RCS WebXR");
    expect(failed).toEqual([]);
    expect(errors).toEqual([]);
    const byType = new Map<string, string>();
    for (const r of responses) {
      const url = new URL(r.url());
      if (url.origin !== new URL(backend.url).origin) continue;
      expect(r.status(), url.pathname).toBe(200);
      byType.set(url.pathname.split(".").pop() ?? "", r.headers()["content-type"] ?? "");
      expect(r.headers()["x-content-type-options"]).toBe("nosniff");
    }
    // index.html refers to its assets with relative paths (vite base "./"), which the server resolves
    expect(byType.get("js")).toBe("text/javascript; charset=utf-8");
    expect(byType.get("css")).toBe("text/css; charset=utf-8");
    // unknown paths are 404, not the app; paths out of the bundle are refused
    for (const p of ["/missing.js", "/../setup.py", "/%2e%2e/setup.py", "/assets/../../__init__.py"]) {
      const r = await page.request.get(new URL(p, backend.url).toString(), { maxRedirects: 0 });
      expect(r.status(), p).toBe(404);
    }
    // a plain GET of the WebSocket endpoint is not served as a file
    const ws = await page.request.get(new URL("/ws", backend.url).toString());
    expect(ws.status()).not.toBe(200);
  });

  test("connects to /ws on its own origin, gets the operator role and shows the server version", async ({ page, backend }) => {
    await openReal(page, backend);
    const info = await backend.request<Info>("info");
    expect(info.clients).toHaveLength(1);
    expect(info.operator?.device_name).toBe("RCSNode");
    await expect(page.getByTestId("role")).toHaveText("operator");
    await expect(page.getByTestId("mode")).toHaveText("hardware"); // no scene published
    await expect(page.getByTestId("server")).toHaveText(new RegExp(`^\\d+\\.\\d+\\.\\d+.* \\(client ${String(info.operator?.client_id)}\\)$`));
    const reading = await backend.controller();
    expect(reading.connected).toBe(true);
    expect(reading.data).toBeNull(); // connected, but no XR session yet: no input
    expect(reading.hold).toBe("no XR session");
    // ping/pong in both directions with the real server's clock
    await expect(page.getByTestId("rtt")).toHaveText(/^\d+ ms$/, { timeout: 5000 });
    const rtt = await poll(async () => (await backend.request<Info>("info")).operator?.rtt ?? undefined, 5000, "the server's rtt");
    expect(rtt).toBeGreaterThanOrEqual(0);
    expect(rtt).toBeLessThan(1);
  });

  test("a second page asking for the viewer role is a viewer and its input is ignored", async ({ page, backend, context }) => {
    await openReal(page, backend);
    const viewer = await context.newPage();
    await openReal(viewer, backend, { role: "viewer" });
    await expect(viewer.getByTestId("role")).toHaveText("viewer");
    await expect(viewer.getByTestId("enter-xr")).toBeDisabled();
    const info = await backend.request<Info>("info");
    expect(info.clients.map((c) => c.role).sort()).toEqual(["operator", "viewer"]);
    await expect(page.getByTestId("role")).toHaveText("operator");
    await viewer.close();
  });

  test("a page with another device name is a viewer", async ({ page, backend }) => {
    await openReal(page, backend, { device: "Quest2" });
    await expect(page.getByTestId("role")).toHaveText("viewer (requested operator)");
    await expect(page.getByTestId("device")).toHaveText("Quest2");
    const info = await backend.request<Info>("info");
    expect(info.operator).toBeNull();
    expect((await backend.controller()).connected).toBe(false);
  });

  test("a second operator page of the same device takes over; the first is closed with 4002", async ({ page, backend, context, quest }) => {
    await openReal(page, backend);
    await enterXrReal(page, backend);
    const first = (await backend.request<Info>("info")).operator?.client_id;
    const second = await context.newPage();
    await openReal(second, backend);
    await expect(second.getByTestId("role")).toHaveText("operator");
    await expect(page.getByTestId("connection")).toHaveText("replaced by another page with the same device name");
    const info = await backend.request<Info>("info");
    expect(info.operator?.client_id).not.toBe(first);
    await expect(page.getByTestId("close")).toHaveText(`4002 replaced by client ${String(info.operator?.client_id)}`);
    // the old page's XR frames no longer reach Python, and the new page has no session: no data
    const reading = await backend.controller();
    expect(reading.connected).toBe(true);
    expect(reading.data).toBeNull();
    expect(quest).toBeDefined();
    await second.close();
  });

  test("a reloaded page takes over the operator role of its earlier connection", async ({ page, backend }) => {
    await openReal(page, backend);
    const first = (await backend.request<Info>("info")).operator?.client_id;
    await page.reload();
    await expect(page.getByTestId("connection")).toHaveText("connected");
    await expect(page.getByTestId("role")).toHaveText("operator");
    const info = await poll(async () => {
      const i = await backend.request<Info>("info");
      return i.clients.length === 1 ? i : undefined;
    });
    expect(info.operator?.client_id).not.toBe(first);
    expect((await backend.controller()).connected).toBe(true);
  });

  test("reconnects after the server closes the socket (1001) and after a cut connection (1006)", async ({ page, backend }) => {
    await openReal(page, backend);
    await backend.request("drop_operator", { mode: "close", code: 1001 });
    await expect(page.getByTestId("close")).toHaveText("1001 closed by the test");
    await expect(page.getByTestId("connection")).toHaveText("connected", { timeout: 5000 });
    await expect(page.getByTestId("role")).toHaveText("operator");
    await backend.request("drop_operator", { mode: "abort" });
    await expect(page.getByTestId("close")).toHaveText(/^1006/);
    await expect(page.getByTestId("connection")).toHaveText("connected", { timeout: 5000 });
    expect((await backend.controller()).connected).toBe(true);
  });
});

test.describe("the vite preview page pointed at the Python server with ?ws=", () => {
  test("connects cross-origin to the real server", async ({ page, backend }) => {
    const ws = `ws://127.0.0.1:${String(backend.port)}/ws`;
    await page.goto(`/?${new URLSearchParams({ ws }).toString()}`);
    await expect(page.getByTestId("connection")).toHaveText("connected");
    await expect(page.getByTestId("warning")).toBeHidden();
    const info = await backend.request<Info>("info");
    expect(info.operator).not.toBeNull();
  });
});
