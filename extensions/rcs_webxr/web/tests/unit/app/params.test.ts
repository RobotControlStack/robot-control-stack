import { describe, expect, it } from "vitest";

import { DEFAULT_DEVICE_NAME, originWsUrl, parseParams } from "../../../src/app/params";

const HTTPS = { protocol: "https:", host: "10.0.0.2:8443" };

describe("parseParams", () => {
  it("defaults to RCSNode, operator and /ws on the origin", () => {
    expect(parseParams({ ...HTTPS, search: "" })).toEqual({
      deviceName: DEFAULT_DEVICE_NAME,
      role: "operator",
      wsUrl: "wss://10.0.0.2:8443/ws",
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

  it("overrides the WebSocket URL", () => {
    expect(parseParams({ ...HTTPS, search: "?ws=ws://127.0.0.1:9000/ws" }).wsUrl).toBe("ws://127.0.0.1:9000/ws");
    expect(parseParams({ ...HTTPS, search: "?ws=http://127.0.0.1:9000/x" }).wsUrl).toBe("ws://127.0.0.1:9000/x");
    expect(parseParams({ ...HTTPS, search: "?ws=https://h/ws" }).wsUrl).toBe("wss://h/ws");
    expect(parseParams({ ...HTTPS, search: "?ws=/other" }).wsUrl).toBe("wss://10.0.0.2:8443/other");
    expect(parseParams({ ...HTTPS, search: "?ws=" }).wsUrl).toBe("wss://10.0.0.2:8443/ws");
  });

  it("rejects a non-WebSocket URL", () => {
    expect(() => parseParams({ ...HTTPS, search: "?ws=ftp://h/ws" })).toThrow(RangeError);
  });
});
