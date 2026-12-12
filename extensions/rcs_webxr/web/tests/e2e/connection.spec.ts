// End to end: connection handling of the built app against the mock server: handshake, roles, version
// mismatch, takeover (4002), protocol errors, reconnect and ping/pong.

import { CLOSE_REPLACED, CLOSE_VERSION_MISMATCH, PROTOCOL_VERSION } from "../../src/protocol/codec";
import { appUrl, enterXr, expect, openApp, settledInput, test } from "./helpers/fixtures";
import { waitUntil } from "./helpers/mock-server";

test.describe("handshake and roles", () => {
  test("sends hello and shows the granted operator role, mode and device", async ({ page, server, quest }) => {
    expect(quest).toBeDefined();
    const conn = await openApp(page, server);
    expect(conn.hello).toEqual({
      type: "hello",
      protocol_version: PROTOCOL_VERSION,
      device_name: "RCSNode",
      role: "operator",
      xr_available: true,
      cached_assets: [],
    });
    expect(conn.received[0]?.type).toBe("hello");
    await expect(page.getByTestId("role")).toHaveText("operator");
    await expect(page.getByTestId("mode")).toHaveText("simulation");
    await expect(page.getByTestId("device")).toHaveText("RCSNode");
    await expect(page.getByTestId("server")).toHaveText("0.0.0-mock (client 0)");
    await expect(page.getByTestId("enter-xr")).toBeEnabled();
  });

  test("requests the viewer role and a device name from the URL", async ({ page, server, quest }) => {
    expect(quest).toBeDefined();
    const conn = await openApp(page, server, { device: "Quest2", role: "viewer" });
    expect(conn.hello).toMatchObject({ device_name: "Quest2", role: "viewer" });
    await expect(page.getByTestId("role")).toHaveText("viewer");
    await expect(page.getByTestId("device")).toHaveText("Quest2");
    await expect(page.getByTestId("enter-xr")).toBeDisabled();
  });

  test.describe("when the server grants only the viewer role", () => {
    test.use({ serverOptions: { welcome: { role: "viewer", mode: "hardware" } } });

    test("shows the difference and does not offer AR", async ({ page, server, quest }) => {
      expect(quest).toBeDefined();
      await openApp(page, server);
      await expect(page.getByTestId("role")).toHaveText("viewer (requested operator)");
      await expect(page.getByTestId("mode")).toHaveText("hardware");
      await expect(page.getByTestId("enter-xr")).toBeDisabled();
    });
  });

  test("works as a viewer shell in a desktop browser without WebXR", async ({ page, server }) => {
    const conn = await openApp(page, server);
    expect(conn.hello?.xr_available).toBe(false);
    await expect(page.getByTestId("xr-note")).toContainText("does not support immersive AR");
    await expect(page.getByTestId("enter-xr")).toBeDisabled();
    await expect(page.getByRole("heading", { level: 1 })).toHaveText("RCS WebXR");
  });
});

test.describe("version mismatch", () => {
  test.describe("server closes with 4001", () => {
    test.use({
      serverOptions: {
        onHello: (conn) => {
          conn.closeWith(CLOSE_VERSION_MISMATCH, `protocol version mismatch: server 99, client ${String(PROTOCOL_VERSION)}`);
          return false;
        },
      },
    });

    test("tells the user to reload and does not reconnect", async ({ page, server }) => {
      await page.goto(appUrl(server.url));
      await expect(page.getByTestId("connection")).toHaveText("version mismatch: reload the page");
      await expect(page.getByTestId("close")).toHaveText("4001 protocol version mismatch: server 99, client 1");
      await page.waitForTimeout(2500);
      expect(server.connections).toHaveLength(1);
    });
  });

  test.describe("welcome with another version", () => {
    test.use({
      serverOptions: {
        onHello: (conn, hello) => {
          conn.sendRaw(JSON.stringify({ ...conn.welcome(hello), protocol_version: PROTOCOL_VERSION + 1 }));
          return false;
        },
      },
    });

    test("closes with 4001 and the standard reason and does not reconnect", async ({ page, server }) => {
      await page.goto(appUrl(server.url));
      const close = await (await server.connection(0)).waitForClose();
      expect(close).toEqual({ code: CLOSE_VERSION_MISMATCH, reason: "protocol version mismatch: server 2, client 1" });
      await expect(page.getByTestId("connection")).toHaveText("version mismatch: reload the page");
      await page.waitForTimeout(2500);
      expect(server.connections).toHaveLength(1);
    });
  });
});

test.describe("close codes and reconnect", () => {
  test("stays disconnected after 4002 until Reconnect is pressed", async ({ page, server }) => {
    const conn = await openApp(page, server);
    await expect(page.getByTestId("reconnect")).toBeHidden();
    conn.closeWith(CLOSE_REPLACED, "replaced by a new connection");
    await expect(page.getByTestId("connection")).toHaveText("replaced by another page with the same device name");
    await expect(page.getByTestId("close")).toHaveText("4002 replaced by a new connection");
    await page.waitForTimeout(2500);
    expect(server.connections).toHaveLength(1);
    await page.getByTestId("reconnect").click();
    await server.connection(1);
    await expect(page.getByTestId("connection")).toHaveText("connected");
  });

  test("reconnects after the server goes away and restores the AR session state", async ({ page, server, quest }) => {
    const conn = await openApp(page, server);
    await enterXr(page, conn);
    await quest.setButton("left", 7, 1);
    await conn.waitForSession("menu_opened");
    await settledInput(conn);
    expect(conn.inputs.length).toBeGreaterThan(1);

    conn.closeWith(1001, "server restart");
    await expect(page.getByTestId("close")).toHaveText("1001 server restart");
    const next = await server.connection(1, 5000);
    // the new connection learns the running session first, then gets inputs counted from 0 again
    await next.waitForSession("menu_opened");
    expect(next.sessionEvents).toEqual(["xr_entered", "menu_opened"]);
    const first = await next.nextInput();
    expect(next.inputs[0]?.seq).toBe(0);
    expect(first.right.index_trigger).toBe(0);
    await expect(page.getByTestId("connection")).toHaveText("connected");
  });

  test.describe("a frame that does not decode", () => {
    test.use({
      serverOptions: {
        onHello: (conn, hello) => {
          conn.send(conn.welcome(hello));
          if (conn.index === 0) conn.sendRaw('{"type":"status","status":{}}');
          return false;
        },
      },
    });

    test("closes with 4000 and reconnects", async ({ page, server }) => {
      await page.goto(appUrl(server.url));
      const close = await (await server.connection(0)).waitForClose();
      expect(close.code).toBe(4000);
      expect(close.reason).toMatch(/^missing_field: status\.status/);
      await server.connection(1, 5000);
      await expect(page.getByTestId("connection")).toHaveText("connected");
    });
  });
});

test.describe("ping and pong", () => {
  test("measures the round-trip time and answers the server's pings", async ({ page, server }) => {
    const conn = await openApp(page, server);
    await expect(page.getByTestId("rtt")).toHaveText(/^\d+ ms$/, { timeout: 5000 });
    expect(conn.of("ping").length).toBeGreaterThan(0);
    conn.send({ type: "ping", seq: 41, time: 12.5 });
    const pong = await waitUntil(() => conn.of("pong").find((p) => p.seq === 41));
    expect(pong.ping_time).toBe(12.5);
  });
});

test.describe("the ?ws= override", () => {
  test("is honoured on a page served from localhost", async ({ page, server }) => {
    await openApp(page, server);
    await expect(page.getByTestId("warning")).toBeHidden();
  });

  test("is ignored with a warning on a page served from another host", async ({ page, server, baseURL }) => {
    // serve the built app under a non-local host name: Playwright answers the page's HTTP requests from the
    // preview server, so no DNS entry is needed; the WebSocket is not routed
    const origin = baseURL ?? "";
    await page.route("http://robot-pc.test/**", async (route) => {
      const url = new URL(route.request().url());
      const response = await route.fetch({ url: `${origin}${url.pathname}${url.search}` });
      await route.fulfill({ response });
    });
    const messages: string[] = [];
    page.on("console", (msg) => messages.push(msg.text()));
    await page.goto(`http://robot-pc.test${appUrl(server.url)}`);
    await expect(page.getByTestId("warning")).toBeVisible();
    await expect(page.getByTestId("warning")).toHaveText(
      "Ignored the ws parameter: 127.0.0.1:" + new URL(server.url).port + " is not the host of this page; connecting to robot-pc.test instead.",
    );
    await expect(page.getByTestId("connection")).not.toHaveText("connected");
    await page.waitForTimeout(1500);
    expect(server.connections).toHaveLength(0);
    expect(messages.some((m) => m.includes("Ignored the ws parameter"))).toBe(true);
  });
});
