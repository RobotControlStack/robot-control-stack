// The operator's own layout of the camera windows (SPEC "Layout"): per window name its pose in the robot
// frame and scale (once moved or scaled by hand), whether it is shown, and the convergence of a stereo
// window. Kept in `localStorage` per server (host and port of the WebSocket, like the alignment,
// xr/alignment-store.ts), and restored whenever a window with that name appears again. Storage errors
// (private mode, quota, disabled storage) are swallowed: the layout then holds for the page only. Pure.

import type { KeyValueStore } from "../xr/alignment-store";
import type { WindowPose } from "./geometry";
import { CONVERGENCE, clampConvergence } from "./stereo";

export interface WindowLayout {
  /** pose in the robot frame; null: the server's placement */
  readonly pose: WindowPose | null;
  /** factor on the picture width */
  readonly scale: number;
  readonly visible: boolean;
  /** stereo windows, tenths of a percent (src/camera/stereo.ts) */
  readonly convergence: number;
}

/** Scale limits of a window (thumbstick scaling is clamped to them). */
export const SCALE_LIMITS = { min: 0.25, max: 4 } as const;

export const DEFAULT_LAYOUT: WindowLayout = { pose: null, scale: 1, visible: true, convergence: CONVERGENCE.default };

const VERSION = 1;
/** at most this many windows are remembered per server (the protocol allows 64 at a time) */
export const MAX_STORED = 256;

export function layoutKey(server: string): string {
  return `rcs_webxr.windows.${server}`;
}

function finiteArray(value: unknown, length: number): number[] | null {
  if (!Array.isArray(value) || value.length !== length) return null;
  const out: number[] = [];
  for (const v of value) {
    if (typeof v !== "number" || !Number.isFinite(v)) return null;
    out.push(v);
  }
  return out;
}

/** A stored pose, or null if it is not one (wrong length, not finite, not a unit quaternion). */
export function parsePose(value: unknown): WindowPose | null {
  if (typeof value !== "object" || value === null) return null;
  const r = value as Record<string, unknown>;
  const pos = finiteArray(r.pos, 3);
  const rot = finiteArray(r.rot, 4);
  if (pos === null || rot === null) return null;
  const n = Math.hypot(...rot);
  if (Math.abs(n - 1) > 1e-3) return null;
  return { pos: [pos[0] ?? 0, pos[1] ?? 0, pos[2] ?? 0], rot: [(rot[0] ?? 0) / n, (rot[1] ?? 0) / n, (rot[2] ?? 0) / n, (rot[3] ?? 1) / n] };
}

/** A stored layout entry; invalid fields fall back to their defaults. */
export function parseLayout(value: unknown): WindowLayout {
  if (typeof value !== "object" || value === null) return DEFAULT_LAYOUT;
  const r = value as Record<string, unknown>;
  const scale = typeof r.scale === "number" && r.scale >= SCALE_LIMITS.min && r.scale <= SCALE_LIMITS.max ? r.scale : DEFAULT_LAYOUT.scale;
  const convergence =
    typeof r.convergence === "number" && Number.isInteger(r.convergence) && clampConvergence(r.convergence) === r.convergence
      ? r.convergence
      : DEFAULT_LAYOUT.convergence;
  return {
    pose: parsePose(r.pose),
    scale,
    visible: typeof r.visible === "boolean" ? r.visible : DEFAULT_LAYOUT.visible,
    convergence,
  };
}

function isDefault(l: WindowLayout): boolean {
  return l.pose === null && l.scale === DEFAULT_LAYOUT.scale && l.visible === DEFAULT_LAYOUT.visible && l.convergence === DEFAULT_LAYOUT.convergence;
}

export class LayoutStore {
  readonly #store: KeyValueStore | null;
  readonly #key: string;
  /** the page's copy; the source of truth when storage fails */
  #layouts: Map<string, WindowLayout>;

  /** `store` null: nothing persists. */
  constructor(store: KeyValueStore | null, server: string) {
    this.#store = store;
    this.#key = layoutKey(server);
    this.#layouts = this.#read();
  }

  /** The layout of window `name` (the defaults if none is stored). */
  get(name: string): WindowLayout {
    return this.#layouts.get(name) ?? DEFAULT_LAYOUT;
  }

  /** Changes some fields of window `name`'s layout and stores it. */
  update(name: string, patch: Partial<WindowLayout>): WindowLayout {
    const next = { ...this.get(name), ...patch };
    this.#layouts.delete(name);
    if (!isDefault(next)) this.#layouts.set(name, next);
    // the oldest entries go first when there are too many
    while (this.#layouts.size > MAX_STORED) {
      const oldest = this.#layouts.keys().next().value;
      if (oldest === undefined) break;
      this.#layouts.delete(oldest);
    }
    this.#write();
    return next;
  }

  /** "Reset layout": every window back to the server's placement and scale (shown state and convergence stay). */
  resetPlacements(): void {
    for (const [name, l] of [...this.#layouts]) this.update(name, { ...l, pose: null, scale: DEFAULT_LAYOUT.scale });
  }

  /** Names with a stored layout. */
  names(): string[] {
    return [...this.#layouts.keys()];
  }

  #read(): Map<string, WindowLayout> {
    const out = new Map<string, WindowLayout>();
    let text: string | null;
    try {
      text = this.#store?.getItem(this.#key) ?? null;
    } catch {
      return out;
    }
    if (text === null) return out;
    let value: unknown;
    try {
      value = JSON.parse(text);
    } catch {
      return out;
    }
    if (typeof value !== "object" || value === null) return out;
    const r = value as Record<string, unknown>;
    if (r.version !== VERSION || typeof r.windows !== "object" || r.windows === null) return out;
    for (const [name, entry] of Object.entries(r.windows as Record<string, unknown>)) {
      const layout = parseLayout(entry);
      if (!isDefault(layout)) out.set(name, layout);
    }
    return out;
  }

  #write(): void {
    // fromEntries defines own properties, so any window name (even "__proto__") round-trips
    const windows = Object.fromEntries(this.#layouts);
    try {
      this.#store?.setItem(this.#key, JSON.stringify({ version: VERSION, windows }));
    } catch {
      // storage full or disabled: the layout holds for this page only
    }
  }
}
