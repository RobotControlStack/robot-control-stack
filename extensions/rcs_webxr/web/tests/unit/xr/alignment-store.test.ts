import { describe, expect, it } from "vitest";

import { AlignmentStore, DEFAULT_STORED, parseStored, serverKey, storageKey } from "../../../src/xr/alignment-store";
import { ZERO_OFFSET } from "../../../src/xr/offset";
import { MemoryStore } from "./anchors-fake";

describe("AlignmentStore", () => {
  it("keys records by the server's host and port", () => {
    expect(serverKey("wss://robot-pc.local:8443/ws")).toBe("robot-pc.local:8443");
    expect(serverKey("not a url")).toBe("not a url");
    expect(storageKey("a:1")).toBe("rcs_webxr.alignment.a:1");
  });

  it("starts with defaults, stores partial updates and reads them back", () => {
    const mem = new MemoryStore();
    const store = new AlignmentStore(mem, "pc:8443");
    expect(store.load()).toEqual(DEFAULT_STORED);
    store.update({ handle: "uuid-1" });
    store.update({ offset: { ...ZERO_OFFSET, x: 3 }, keepLevel: false });
    expect(store.load()).toEqual({ handle: "uuid-1", offset: { ...ZERO_OFFSET, x: 3 }, keepLevel: false });
    expect(new AlignmentStore(mem, "other:1").load()).toEqual(DEFAULT_STORED);
    store.clear();
    expect(store.load()).toEqual(DEFAULT_STORED);
  });

  it("survives missing or failing storage", () => {
    const none = new AlignmentStore(null, "pc");
    none.update({ handle: "x" });
    none.clear();
    expect(none.load()).toEqual(DEFAULT_STORED);
    const mem = new MemoryStore();
    mem.failWrites = true;
    const store = new AlignmentStore(mem, "pc");
    store.update({ handle: "x" });
    expect(store.load()).toEqual(DEFAULT_STORED);
    const throwing = {
      getItem: () => {
        throw new Error("denied");
      },
      setItem: () => undefined,
      removeItem: () => {
        throw new Error("denied");
      },
    };
    const broken = new AlignmentStore(throwing, "pc");
    expect(broken.load()).toEqual(DEFAULT_STORED);
    broken.clear();
  });

  it("ignores records that are not ours", () => {
    const ok = { version: 1, handle: null, offset: ZERO_OFFSET, keepLevel: true };
    expect(parseStored(JSON.stringify(ok))).toEqual({ handle: null, offset: ZERO_OFFSET, keepLevel: true });
    expect(parseStored(null)).toBeNull();
    expect(parseStored("{")).toBeNull();
    expect(parseStored("3")).toBeNull();
    expect(parseStored(JSON.stringify({ ...ok, version: 2 }))).toBeNull();
    expect(parseStored(JSON.stringify({ ...ok, handle: 5 }))).toBeNull();
    expect(parseStored(JSON.stringify({ ...ok, handle: "" }))).toBeNull();
    expect(parseStored(JSON.stringify({ ...ok, offset: { x: 1 } }))).toBeNull();
    expect(parseStored(JSON.stringify({ ...ok, keepLevel: "yes" }))).toBeNull();
  });
});
