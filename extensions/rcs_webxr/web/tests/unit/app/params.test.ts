import { describe, expect, it } from "vitest";

import { DEFAULT_DEVICE_NAME, originWsUrl, parseParams, wsOverrideAllowed } from "../../../src/app/params";

const HTTPS = { protocol: "https:", host: "10.0.0.2:8443" };

describe("parseParams", () => {
  it("defaults to RCSNode, operator and /ws on the origin", () => {
    expect(parseParams({ ...HTTPS, search: "" })).toEqual({
      deviceName: DEFAULT_DEVICE_NAME,
      role: "operator",
      wsUrl: "wss://10.0.0.2:8443/ws",
      wsWarning: null,
      showFloorInXr: false,
      debug: false,
    });
  });

  it("uses ws:// for an http origin", () => {
    expect(originWsUrl({ protocol: "http:", host: "localhost:8443" })).toBe("ws://localhost:8443/ws");
  });

  it("reads device and role", () => {
    const p = parseParams({ ...HTTPS, search: "?device=Quest2&role=viewer" });
    expect(p.deviceName).toBe("Quest2");
    expect(p.role).toBe("viewer");
  });

  it("requests operator for any other role value", () => {
    expect(parseParams({ ...HTTPS, search: "?role=admin" }).role).toBe("operator");
  });

  it("falls back to the default device for an empty name and limits it to 64 code points", () => {
    expect(parseParams({ ...HTTPS, search: "?device=%20%20" }).deviceName).toBe(DEFAULT_DEVICE_NAME);
    const long = "ä".repeat(70);
    expect(Array.from(parseParams({ ...HTTPS, search: `?device=${encodeURIComponent(long)}` }).deviceName)).toHaveLength(64);
  });

  it("overrides the WebSocket URL from a page served on localhost", () => {
    const local = { protocol: "http:", host: "localhost:4173" };
    expect(parseParams({ ...local, search: "?ws=ws://127.0.0.1:9000/ws" }).wsUrl).toBe("ws://127.0.0.1:9000/ws");
    expect(parseParams({ ...local, search: "?ws=http://127.0.0.1:9000/x" }).wsUrl).toBe("ws://127.0.0.1:9000/x");
    expect(parseParams({ ...local, search: "?ws=https://h/ws" }).wsUrl).toBe("wss://h/ws");
    expect(parseParams({ ...local, search: "?ws=https://h/ws" }).wsWarning).toBeNull();
    const loopback = { protocol: "https:", host: "127.0.0.1:8443" };
    expect(parseParams({ ...loopback, search: "?ws=wss://10.1.1.1/ws" }).wsUrl).toBe("wss://10.1.1.1/ws");
    const v6 = { protocol: "https:", host: "[::1]:8443" };
    expect(parseParams({ ...v6, search: "?ws=wss://10.1.1.1/ws" }).wsUrl).toBe("wss://10.1.1.1/ws");
  });

  it("overrides the WebSocket URL on the page's own host", () => {
    expect(parseParams({ ...HTTPS, search: "?ws=/other" }).wsUrl).toBe("wss://10.0.0.2:8443/other");
    expect(parseParams({ ...HTTPS, search: "?ws=ws://10.0.0.2:9000/ws" }).wsUrl).toBe("ws://10.0.0.2:9000/ws");
    expect(parseParams({ ...HTTPS, search: "?ws=ws://10.0.0.2:9000/ws" }).wsWarning).toBeNull();
    expect(parseParams({ ...HTTPS, search: "?ws=" }).wsUrl).toBe("wss://10.0.0.2:8443/ws");
  });

  it("ignores an override to another host when the page is not served from localhost", () => {
    for (const target of ["ws://127.0.0.1:9000/ws", "wss://evil.example/ws", "ws://10.0.0.3:8443/ws", "ws://localhost/ws"]) {
      const p = parseParams({ ...HTTPS, search: `?ws=${encodeURIComponent(target)}` });
      expect(p.wsUrl).toBe("wss://10.0.0.2:8443/ws");
      expect(p.wsWarning).toMatch(/^Ignored the ws parameter: .* is not the host of this page; connecting to 10\.0\.0\.2:8443/);
    }
  });

  it("compares host names, not ports", () => {
    const page = { protocol: "https:", host: "robot-pc:8443" };
    expect(wsOverrideAllowed(new URL("ws://robot-pc:9000/ws"), page)).toBe(true);
    expect(wsOverrideAllowed(new URL("ws://robot-pc.evil:8443/ws"), page)).toBe(false);
    expect(wsOverrideAllowed(new URL("ws://ROBOT-PC/ws"), page)).toBe(true);
  });

  it("reads the debug flag", () => {
    expect(parseParams({ ...HTTPS, search: "?debug=1" }).debug).toBe(true);
    expect(parseParams({ ...HTTPS, search: "?debug=no" }).debug).toBe(false);
  });

  it("reads the AR floor flag", () => {
    expect(parseParams({ ...HTTPS, search: "?ar_floor=1" }).showFloorInXr).toBe(true);
    expect(parseParams({ ...HTTPS, search: "?ar_floor=Show" }).showFloorInXr).toBe(true);
    expect(parseParams({ ...HTTPS, search: "?ar_floor=0" }).showFloorInXr).toBe(false);
    expect(parseParams({ ...HTTPS, search: "?ar_floor" }).showFloorInXr).toBe(false);
  });

  it("rejects a non-WebSocket URL", () => {
    expect(() => parseParams({ ...HTTPS, search: "?ws=ftp://h/ws" })).toThrow(RangeError);
  });
});
