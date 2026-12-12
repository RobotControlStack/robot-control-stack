import { describe, expect, it } from "vitest";

import { webxrAnchorApi } from "../../../src/xr/anchors-webxr";

class Rigid {
  constructor(
    readonly position: DOMPointInit,
    readonly orientation: DOMPointInit,
  ) {}
}

function fakeAnchor(persist = true) {
  return {
    anchorSpace: { name: "anchor-space" },
    deleted: false,
    delete() {
      this.deleted = true;
    },
    ...(persist ? { requestPersistentHandle: () => Promise.resolve("uuid-7") } : {}),
  };
}

const GLOBALS = {
  XRRigidTransform: Rigid,
  XRFrame: { prototype: { createAnchor: () => undefined } },
};

function session(features: string[] | undefined, persistent = true) {
  const deleted: string[] = [];
  const anchor = fakeAnchor();
  return {
    deleted,
    anchor,
    enabledFeatures: features,
    ...(persistent
      ? {
          restorePersistentAnchor: (uuid: string) => (uuid === "ok" ? Promise.resolve(anchor) : Promise.reject(new Error("unknown"))),
          deletePersistentAnchor: (uuid: string) => {
            deleted.push(uuid);
            return Promise.resolve();
          },
        }
      : {}),
  };
}

describe("webxrAnchorApi", () => {
  it("detects anchors and persistence from the session and the globals", () => {
    const api = (s: object, g: object = GLOBALS) => webxrAnchorApi(s as XRSession, g);
    expect(api(session(["local-floor", "anchors"]))).toMatchObject({ anchors: true, persistence: true });
    expect(api(session(["local-floor"]))).toMatchObject({ anchors: false, persistence: false });
    expect(api(session(["anchors"], false))).toMatchObject({ anchors: true, persistence: false });
    // without enabledFeatures, XRFrame.createAnchor decides
    expect(api(session(undefined))).toMatchObject({ anchors: true });
    expect(api(session(undefined), { ...GLOBALS, XRFrame: { prototype: {} } })).toMatchObject({ anchors: false });
    expect(api(session(["anchors"]), { ...GLOBALS, XRRigidTransform: undefined })).toMatchObject({ anchors: false });
  });

  it("creates anchors at a pose, reads their pose, persists, restores and erases them", async () => {
    const s = session(["anchors"]);
    const api = webxrAnchorApi(s as unknown as XRSession, GLOBALS);
    const created = fakeAnchor();
    const calls: unknown[] = [];
    const frame = {
      createAnchor: (pose: Rigid, space: object) => {
        calls.push([pose, space]);
        return Promise.resolve(created);
      },
      getPose: (space: object, base: object) =>
        space === created.anchorSpace && base === REF
          ? { transform: { position: { x: 1, y: 2, z: 3 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } }
          : null,
    };
    const REF = { name: "local-floor" };
    const handle = await api.create(frame, REF, { position: [1, 2, 3], quaternion: [0, 0.6, 0, 0.8] });
    expect(calls).toEqual([[new Rigid({ x: 1, y: 2, z: 3 }, { x: 0, y: 0.6, z: 0, w: 0.8 }), REF]]);
    expect(handle.pose(frame, REF)).toEqual({ position: [1, 2, 3], quaternion: [0, 0, 0, 1] });
    expect(handle.pose(frame, {})).toBeNull();
    expect(handle.pose({ getPose: () => undefined }, REF)).toBeNull();
    expect(
      handle.pose(
        {
          getPose: () => {
            throw new DOMException("deleted", "InvalidStateError");
          },
        },
        REF,
      ),
    ).toBeNull();
    expect(await handle.persist()).toBe("uuid-7");
    handle.delete();
    expect(created.deleted).toBe(true);

    expect(await api.restore("ok")).toBeDefined();
    await expect(api.restore("missing")).rejects.toThrow("unknown");
    await api.erase("uuid-7");
    expect(s.deleted).toEqual(["uuid-7"]);
  });

  it("rejects what the session cannot do", async () => {
    const none = webxrAnchorApi(session([], false) as unknown as XRSession, GLOBALS);
    await expect(none.create({ createAnchor: () => Promise.resolve(fakeAnchor()) }, {}, { position: [0, 0, 0], quaternion: [0, 0, 0, 1] })).rejects.toThrow(
      /not available/,
    );
    await expect(none.restore("x")).rejects.toThrow(/not available/);
    await expect(none.erase("x")).rejects.toThrow(/not available/);
    const api = webxrAnchorApi(session(["anchors"]) as unknown as XRSession, GLOBALS);
    const noPersist = fakeAnchor(false);
    const handle = await api.create({ createAnchor: () => Promise.resolve(noPersist) }, {}, { position: [0, 0, 0], quaternion: [0, 0, 0, 1] });
    await expect(handle.persist()).rejects.toThrow(/not supported/);
  });
});
