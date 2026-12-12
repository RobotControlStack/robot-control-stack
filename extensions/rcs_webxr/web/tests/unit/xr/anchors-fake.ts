// In-memory stand-ins for the anchor adapter (src/xr/anchors.ts) and for localStorage.

import type { AnchorApi, AnchorHandle } from "../../../src/xr/anchors";
import type { KeyValueStore } from "../../../src/xr/alignment-store";
import type { ThreeTransform } from "../../../src/xr/frame-maths";

export class FakeAnchor implements AnchorHandle {
  deleted = false;
  /** the anchor's pose in the reference space; null: not tracked */
  current: ThreeTransform | null;

  constructor(
    readonly api: FakeAnchorApi,
    pose: ThreeTransform,
  ) {
    this.current = pose;
  }

  pose(): ThreeTransform | null {
    return this.deleted ? null : this.current;
  }

  async persist(): Promise<string> {
    if (this.api.persistDelay !== null) await this.api.persistDelay;
    if (this.api.persistFails) throw new DOMException("no", "NotSupportedError");
    const handle = `uuid-${String(this.api.nextHandle++)}`;
    if (this.current !== null) this.api.persistent.set(handle, this.current);
    return handle;
  }

  delete(): void {
    this.deleted = true;
  }
}

export class FakeAnchorApi implements AnchorApi {
  anchors = true;
  persistence = true;
  createFails = false;
  persistFails = false;
  /** persist() waits for this promise when set */
  persistDelay: Promise<void> | null = null;
  nextHandle = 1;
  readonly created: FakeAnchor[] = [];
  readonly restored: FakeAnchor[] = [];
  /** persistent anchors by handle: where they are in the reference space */
  readonly persistent = new Map<string, ThreeTransform>();
  readonly erased: string[] = [];

  create(_frame: object, _space: object, pose: ThreeTransform): Promise<AnchorHandle> {
    if (this.createFails) return Promise.reject(new DOMException("no", "NotSupportedError"));
    const a = new FakeAnchor(this, pose);
    this.created.push(a);
    return Promise.resolve(a);
  }

  restore(handle: string): Promise<AnchorHandle> {
    const pose = this.persistent.get(handle);
    if (pose === undefined) return Promise.reject(new DOMException(`no anchor ${handle}`, "InvalidStateError"));
    const a = new FakeAnchor(this, pose);
    this.restored.push(a);
    return Promise.resolve(a);
  }

  erase(handle: string): Promise<void> {
    this.erased.push(handle);
    if (!this.persistent.delete(handle)) return Promise.reject(new DOMException(`no anchor ${handle}`, "InvalidStateError"));
    return Promise.resolve();
  }
}

export class MemoryStore implements KeyValueStore {
  readonly map = new Map<string, string>();
  failWrites = false;

  getItem(key: string): string | null {
    return this.map.get(key) ?? null;
  }

  setItem(key: string, value: string): void {
    if (this.failWrites) throw new DOMException("full", "QuotaExceededError");
    this.map.set(key, value);
  }

  removeItem(key: string): void {
    this.map.delete(key);
  }
}

/** Lets pending promise callbacks run. */
export async function flush(): Promise<void> {
  for (let i = 0; i < 10; i++) await Promise.resolve();
}
