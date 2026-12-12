import { describe, expect, it } from "vitest";

import {
  canEnterXr,
  canReconnect,
  closeText,
  connectionText,
  inputRateText,
  roleText,
  rttText,
  serverText,
  videoText,
  xrText,
} from "../../../src/app/model";
import type { ShellModel } from "../../../src/app/model";

const BASE: ShellModel = {
  deviceName: "RCSNode",
  requestedRole: "operator",
  xrSupported: true,
  connection: "connected",
  role: "operator",
  mode: "simulation",
  serverVersion: "0.7.4",
  clientId: 1,
  rtt: null,
  lastClose: null,
  xr: "none",
  menuOpen: false,
  resetPending: false,
  menuPresses: 0,
  inputRate: null,
  status: null,
  video: "off",
  cameras: { windows: 0, noSignal: 0 },
};

describe("shell model", () => {
  it("enables Enter AR only with XR support, a connection and the operator role", () => {
    expect(canEnterXr(BASE)).toBe(true);
    expect(canEnterXr({ ...BASE, xrSupported: false })).toBe(false);
    expect(canEnterXr({ ...BASE, role: "viewer" })).toBe(false);
    expect(canEnterXr({ ...BASE, role: null, connection: "waiting" })).toBe(false);
    expect(canEnterXr({ ...BASE, xr: "visible" })).toBe(false);
  });

  it("offers a manual reconnect only where no automatic one follows", () => {
    expect(canReconnect({ connection: "replaced" })).toBe(true);
    expect(canReconnect({ connection: "version_mismatch" })).toBe(true);
    expect(canReconnect({ connection: "waiting" })).toBe(false);
    expect(canReconnect({ connection: "connected" })).toBe(false);
  });

  it("describes states, roles, rtt and closes", () => {
    expect(connectionText({ connection: "version_mismatch" })).toMatch(/reload/);
    expect(connectionText({ connection: "replaced" })).toMatch(/replaced/);
    expect(roleText(BASE)).toBe("operator");
    expect(roleText({ ...BASE, role: "viewer" })).toBe("viewer (requested operator)");
    expect(roleText({ ...BASE, role: null })).toBe("-");
    expect(serverText({ serverVersion: null, clientId: null })).toBe("-");
    expect(serverText({ serverVersion: "0.7.4", clientId: 3 })).toBe("0.7.4 (client 3)");
    // disconnected: the last server's version, no "client null"
    expect(serverText({ serverVersion: "0.7.4", clientId: null })).toBe("0.7.4");
    expect(rttText(BASE)).toBe("-");
    expect(inputRateText(BASE)).toBe("-");
    expect(inputRateText({ inputRate: 71.6 })).toBe("72 Hz");
    expect(rttText({ rtt: { rtt: 0.0234, offset: 3 } })).toBe("23 ms");
    expect(closeText(4002, "replaced")).toBe("4002 replaced");
    expect(closeText(1006, "")).toBe("1006");
    expect(xrText(BASE)).toBe("not in AR");
    expect(xrText({ xr: "visible", menuOpen: false, resetPending: false })).toBe("in AR");
    expect(xrText({ xr: "hidden", menuOpen: true, resetPending: true })).toBe(
      "in AR, hidden, menu open, tracking reset pending",
    );
  });

  it("names the video link state", () => {
    expect(videoText({ video: "off" })).toBe("-");
    expect(videoText({ video: "connecting" })).toBe("connecting");
    expect(videoText({ video: "connected" })).toBe("ok");
    expect(videoText({ video: "interrupted" })).toBe("interrupted");
    expect(videoText({ video: "failed" })).toBe("failed");
  });
});
