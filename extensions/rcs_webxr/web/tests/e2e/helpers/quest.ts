// IWER (Meta's Immersive Web Emulation Runtime) as an emulated Meta Quest 3 in the test page: installed
// before the app loads, and driven from the test through `window.__iwer`.
//
// Poses given to the helpers are in WebXR axes of IWER's global space, which is the `local-floor` reference
// space the app uses (x right, y up, z back; metres; quaternions xyzw).

import { createRequire } from "node:module";

import type { Page } from "@playwright/test";
import { Matrix4, Quaternion, Vector3 } from "three";

const require = createRequire(import.meta.url);
/** UMD build of IWER; it defines the global `IWER`. */
export const IWER_SCRIPT = require.resolve("iwer/build/iwer.min.js");

export type Hand = "left" | "right";
export type V3 = readonly [number, number, number];
export type Q4 = readonly [number, number, number, number];

/** Button ids of IWER's Quest Touch layout, by xr-standard index. */
export const BUTTON_IDS = {
  left: { 0: "trigger", 1: "squeeze", 3: "thumbstick", 4: "x-button", 5: "y-button", 7: "menu" },
  right: { 0: "trigger", 1: "squeeze", 3: "thumbstick", 4: "a-button", 5: "b-button" },
} as const;

export interface QuestOptions {
  /** initial headset position, WebXR axes; IWER's default is (0, 1.6, 0) */
  readonly headsetPosition?: V3;
  /** offer the WebXR `anchors` feature (default true, as the Quest browser does) */
  readonly anchors?: boolean;
  /**
   * offer persistent anchors (`XRSession.restorePersistentAnchor`, `XRAnchor.requestPersistentHandle`;
   * default true). IWER implements them on its own localStorage key, so they survive a reload.
   */
  readonly persistentAnchors?: boolean;
}

/**
 * Installs the emulated Quest 3 into every page of `page`'s context before any app script runs. The left
 * controller gets the menu button at buttons[7], which IWER's Touch layout lacks but the Quest browser has.
 */
export async function installQuest(page: Page, options: QuestOptions = {}): Promise<void> {
  await page.addInitScript({ path: IWER_SCRIPT });
  await page.addInitScript((opts: QuestOptions) => {
    interface ButtonConfig {
      id: string;
      type: string;
    }
    interface IwerGlobal {
      metaQuest3: {
        supportedFeatures: string[];
        controllerConfig: { layout: Record<string, { gamepad: { buttons: (ButtonConfig | null)[] } }> };
      };
      XRDevice: new (config: unknown, options?: unknown) => {
        installRuntime(options?: unknown): void;
        position: { set(x: number, y: number, z: number): void };
      };
    }
    const iwer = (globalThis as unknown as { IWER: IwerGlobal }).IWER;
    const config = structuredClone(iwer.metaQuest3);
    const left = config.controllerConfig.layout.left;
    if (left === undefined) throw new Error("IWER Quest 3 config has no left controller");
    const buttons = left.gamepad.buttons;
    while (buttons.length < 7) buttons.push(null);
    buttons[7] = { id: "menu", type: "binary" };
    if (opts.anchors === false) config.supportedFeatures = config.supportedFeatures.filter((f) => f !== "anchors");
    const device = new iwer.XRDevice(config);
    if (opts.headsetPosition !== undefined) device.position.set(...opts.headsetPosition);
    device.installRuntime({ forceInstall: true });
    if (opts.persistentAnchors === false) {
      // a private window: anchors work, persistent ones do not
      const g = globalThis as unknown as { XRSession: { prototype: Record<string, unknown> } };
      delete g.XRSession.prototype.restorePersistentAnchor;
      delete g.XRSession.prototype.deletePersistentAnchor;
    }
    (globalThis as unknown as { __iwer: unknown }).__iwer = device;
    // IWER marks every space as emulated, so every pose has emulatedPosition = true. A Quest reports false
    // for controllers with positional tracking; the app treats emulatedPosition as "not tracked".
    const anyDevice = device as unknown as { controllers: Record<string, { inputSource: { gripSpace: Record<symbol, { emulated: boolean }> } }> };
    const spaceKey = (iwer as unknown as { P_SPACE: symbol }).P_SPACE;
    for (const hand of ["left", "right"]) {
      const grip = anyDevice.controllers[hand]?.inputSource.gripSpace[spaceKey];
      if (grip !== undefined) grip.emulated = false;
    }
    // record every haptic pulse (IWER's actuator only remembers the last one)
    const pulses: { hand: string; value: number; duration: number; time: number }[] = [];
    (globalThis as unknown as { __hapticPulses: typeof pulses }).__hapticPulses = pulses;
    const inputs = device as unknown as {
      controllers: Record<string, { inputSource: { gamepad: { hapticActuators: { pulse(v: number, d: number): Promise<boolean> }[] } } }>;
    };
    for (const hand of ["left", "right"]) {
      const actuator = inputs.controllers[hand]?.inputSource.gamepad.hapticActuators[0];
      if (actuator === undefined) continue;
      const pulse = actuator.pulse.bind(actuator);
      actuator.pulse = (value, duration) => {
        pulses.push({ hand, value, duration, time: performance.now() });
        return pulse(value, duration);
      };
    }
  }, options);
}

/** Orientation whose -z axis (a controller's pointing direction) points from `from` at `to`, WebXR axes. */
export function lookQuat(from: V3, to: V3): Q4 {
  const m = new Matrix4().lookAt(new Vector3(...from), new Vector3(...to), new Vector3(0, 1, 0));
  const q = new Quaternion().setFromRotationMatrix(m);
  return [q.x, q.y, q.z, q.w];
}

/** Drives the emulated Quest installed by `installQuest`. */
export class Quest {
  constructor(readonly page: Page) {}

  async setControllerPose(hand: Hand, position: V3, quaternion: Q4 = [0, 0, 0, 1]): Promise<void> {
    await this.page.evaluate(
      ([h, p, q]) => {
        const c = (window as unknown as IwerWindow).__iwer.controllers[h];
        c.position.set(p[0], p[1], p[2]);
        c.quaternion.set(q[0], q[1], q[2], q[3]);
      },
      [hand, position, quaternion] as const,
    );
  }

  /** Puts a controller at `position` with its pointing ray (IWER's target ray is the controller pose) aimed at `target`. */
  async aimAt(hand: Hand, position: V3, target: V3): Promise<void> {
    await this.setControllerPose(hand, position, lookQuat(position, target));
  }

  async setHeadsetPose(position: V3, quaternion: Q4 = [0, 0, 0, 1]): Promise<void> {
    await this.page.evaluate(
      ([p, q]) => {
        const d = (window as unknown as IwerWindow).__iwer;
        d.position.set(p[0], p[1], p[2]);
        d.quaternion.set(q[0], q[1], q[2], q[3]);
      },
      [position, quaternion] as const,
    );
  }

  /** Sets a button value (0..1) at once (no gradual press); index is the xr-standard index. */
  async setButton(hand: Hand, index: number, value: number): Promise<void> {
    const ids: Record<number, string> = BUTTON_IDS[hand];
    const id = ids[index];
    if (id === undefined) throw new Error(`no button ${String(index)} on the ${hand} controller`);
    await this.page.evaluate(
      ([h, i, v]) => {
        (window as unknown as IwerWindow).__iwer.controllers[h].setButtonValueImmediate(i, v);
      },
      [hand, id, value] as const,
    );
  }

  async setThumbstick(hand: Hand, x: number, y: number): Promise<void> {
    await this.page.evaluate(
      ([h, ax, ay]) => {
        (window as unknown as IwerWindow).__iwer.controllers[h].updateAxes("thumbstick", ax, ay);
      },
      [hand, x, y] as const,
    );
  }

  async setConnected(hand: Hand, connected: boolean): Promise<void> {
    await this.page.evaluate(
      ([h, c]) => {
        (window as unknown as IwerWindow).__iwer.controllers[h].connected = c;
      },
      [hand, connected] as const,
    );
  }

  /** Sets `emulatedPosition` of a controller's grip pose (true: position estimated, not tracked). */
  async setEmulatedPosition(hand: Hand, emulated: boolean): Promise<void> {
    await this.page.evaluate(
      ([h, e]) => {
        const w = window as unknown as IwerWindow & { IWER: { P_SPACE: symbol } };
        const space = w.__iwer.controllers[h].inputSource.gripSpace[w.IWER.P_SPACE];
        if (space === undefined) throw new Error("no grip space");
        space.emulated = e;
      },
      [hand, emulated] as const,
    );
  }

  /** Recentres the emulated headset; the reference space fires `reset` on the next frame. */
  async recenter(): Promise<void> {
    await this.page.evaluate(() => {
      (window as unknown as IwerWindow).__iwer.recenter();
    });
  }

  async setVisibility(state: "visible" | "visible-blurred" | "hidden"): Promise<void> {
    await this.page.evaluate((s) => {
      (window as unknown as IwerWindow).__iwer.updateVisibilityState(s);
    }, state);
  }

  /** The grip offset matrix (column-major 4x4) of a controller in IWER's configuration. */
  async gripOffset(hand: Hand): Promise<number[]> {
    return this.page.evaluate((h) => {
      const iwer = (window as unknown as { IWER: { metaQuestTouchPlus: { layout: Record<string, { gripOffsetMatrix: number[] }> } } })
        .IWER;
      return Array.from(iwer.metaQuestTouchPlus.layout[h]?.gripOffsetMatrix ?? []);
    }, hand);
  }

  /** Every haptic pulse the page started so far: hand, value, duration (ms) and time (ms, page clock). */
  async hapticPulses(): Promise<{ hand: Hand; value: number; duration: number; time: number }[]> {
    return this.page.evaluate(
      () => (window as unknown as { __hapticPulses: { hand: Hand; value: number; duration: number; time: number }[] }).__hapticPulses,
    );
  }

  async isPresenting(): Promise<boolean> {
    return this.page.evaluate(() => (window as unknown as IwerWindow).__iwer.activeSession !== undefined);
  }
}

interface IwerVector {
  set(...values: number[]): void;
}

interface IwerController {
  position: IwerVector;
  quaternion: IwerVector;
  connected: boolean;
  inputSource: { gripSpace: Record<symbol, { emulated: boolean } | undefined> };
  setButtonValueImmediate(id: string, value: number): void;
  updateAxes(id: string, x: number, y: number): void;
}

interface IwerWindow {
  __iwer: {
    controllers: Record<Hand, IwerController>;
    position: IwerVector;
    quaternion: IwerVector;
    activeSession: unknown;
    recenter(): void;
    updateVisibilityState(state: string): void;
  };
}
