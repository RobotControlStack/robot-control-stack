// The in-headset UI's logic, frame by frame: which panels are shown and where, what each controller ray
// points at, and the panel events its index trigger causes. Pure (plain poses in, plain state out); the
// three.js layer (src/render/xr-ui-view.ts) only draws what this computes.
//
// A panel is placed once, in front of the operator, when it becomes visible, and then stays fixed in the room
// until it is hidden. Both controllers point; while a panel is shown every ray is drawn. The trigger values
// read here are the raw ones: teleop input holds the index triggers while a panel is open (app-state.ts), the
// UI consumes them locally.

import type { Vec3 } from "../protocol/conventions";
import { hitTest, layoutPanel } from "../panel/layout";
import type { PanelItem, PanelLayout, PanelSpec } from "../panel/layout";
import { PointerTracker } from "../panel/pointer";
import type { PointerEvent, TriggerEdge } from "../panel/pointer";
import type { PoseLike } from "./frame-maths";
import type { HandName } from "./gamepad";
import { localToPixel, placeInFront, rayFromPose, rayPanelHit, rayPoint } from "./placement";
import type { Placement, Ray } from "./placement";

/** Length of a ray that hits nothing, m. */
export const DEFAULT_RAY_LENGTH = 1.0;

export interface UiPanel {
  readonly id: string;
  /** world size of one canvas pixel, m */
  readonly metersPerPixel: number;
  /** where it appears: `distance` m in front of the viewer, `drop` m below eye height */
  readonly distance: number;
  readonly drop: number;
  /** the content; the same object while it does not change */
  spec(): PanelSpec;
  handle(event: PointerEvent): void;
}

export interface PanelView {
  readonly id: string;
  readonly visible: boolean;
  /** null until placed (e.g. no viewer pose yet) */
  readonly placement: Placement | null;
  readonly layout: PanelLayout;
  /** world size, m */
  readonly width: number;
  readonly height: number;
  /** items under a ray */
  readonly hover: ReadonlySet<string>;
  /** items held with a trigger */
  readonly pressed: ReadonlySet<string>;
}

export interface HandRay {
  readonly visible: boolean;
  readonly origin: Vec3;
  readonly direction: Vec3;
  /** m: to the hit, or DEFAULT_RAY_LENGTH */
  readonly length: number;
  /** id of the panel the ray hits, or null */
  readonly panel: string | null;
}

export interface UiHandInput {
  /** target-ray pose (WebXR axes, reference space) */
  readonly ray: PoseLike | null;
  /** raw index trigger value */
  readonly trigger: number;
}

export interface UiFrameInput {
  /** s */
  readonly now: number;
  readonly viewer: PoseLike | null;
  readonly left: UiHandInput;
  readonly right: UiHandInput;
  /** which panels should be shown, by id; missing ids are hidden */
  readonly visible: Readonly<Record<string, boolean>>;
  /** draw the rays even with no panel shown (e.g. while aligning by hand) */
  readonly pointing?: boolean;
}

/** What one controller did this frame, for consumers beyond the panels (e.g. grabbing the frame marker). */
export interface HandPointing {
  readonly ray: Ray | null;
  /** the ray hits a shown panel */
  readonly onPanel: boolean;
  readonly edge: TriggerEdge;
  readonly held: boolean;
  /** the current trigger pull started away from every panel item */
  readonly pressedOutside: boolean;
}

interface PanelEntry {
  readonly source: UiPanel;
  visible: boolean;
  placement: Placement | null;
  spec: PanelSpec | null;
  layout: PanelLayout;
}

const HANDS: readonly HandName[] = ["left", "right"];
const NO_RAY: HandRay = { visible: false, origin: [0, 0, 0], direction: [0, 0, -1], length: DEFAULT_RAY_LENGTH, panel: null };
const NO_POINTING: HandPointing = { ray: null, onPanel: false, edge: null, held: false, pressedOutside: false };

export class XrUi {
  readonly #panels: PanelEntry[];
  readonly #pointers: Record<HandName, PointerTracker> = { left: new PointerTracker(), right: new PointerTracker() };
  /** the panel each hand's held item belongs to */
  readonly #pressPanel: Record<HandName, PanelEntry | null> = { left: null, right: null };
  #rays: Record<HandName, HandRay> = { left: NO_RAY, right: NO_RAY };
  #pointing: Record<HandName, HandPointing> = { left: NO_POINTING, right: NO_POINTING };
  #hoverPanel: Record<HandName, PanelEntry | null> = { left: null, right: null };

  constructor(panels: readonly UiPanel[]) {
    const ids = new Set<string>();
    this.#panels = panels.map((source) => {
      if (ids.has(source.id)) throw new Error(`duplicate panel id ${source.id}`);
      ids.add(source.id);
      return { source, visible: false, placement: null, spec: null, layout: { width: 0, height: 0, boxes: [] } };
    });
  }

  /** The state of panel `id`. */
  panel(id: string): PanelView {
    const e = this.#entry(id);
    this.#refreshLayout(e);
    const hover = new Set<string>();
    const pressed = new Set<string>();
    for (const hand of HANDS) {
      const p = this.#pointers[hand];
      if (this.#hoverPanel[hand] === e && p.hover !== null) hover.add(p.hover);
      if (this.#pressPanel[hand] === e && p.pressed !== null) pressed.add(p.pressed);
    }
    const mpp = e.source.metersPerPixel;
    return {
      id,
      visible: e.visible && e.placement !== null,
      placement: e.placement,
      layout: e.layout,
      width: e.layout.width * mpp,
      height: e.layout.height * mpp,
      hover,
      pressed,
    };
  }

  get panelIds(): string[] {
    return this.#panels.map((e) => e.source.id);
  }

  ray(hand: HandName): HandRay {
    return this.#rays[hand];
  }

  pointing(hand: HandName): HandPointing {
    return this.#pointing[hand];
  }

  /** Whether some panel is shown. */
  get anyVisible(): boolean {
    return this.#panels.some((e) => e.visible && e.placement !== null);
  }

  update(input: UiFrameInput): void {
    for (const e of this.#panels) {
      const visible = input.visible[e.source.id] === true;
      if (visible && !e.visible) e.placement = null;
      if (!visible && e.visible) this.#hidden(e);
      e.visible = visible;
      if (visible && e.placement === null && input.viewer !== null) {
        e.placement = placeInFront(input.viewer, e.source.distance, e.source.drop);
      }
      if (visible) this.#refreshLayout(e);
    }
    const shown = this.#panels.filter((e) => e.visible && e.placement !== null);
    for (const hand of HANDS) this.#updateHand(hand, input[hand], input.now, shown, input.pointing === true);
  }

  /** The session ended: hide everything and forget pointer state. */
  reset(): void {
    for (const e of this.#panels) {
      if (e.visible) this.#hidden(e);
      e.visible = false;
      e.placement = null;
    }
    for (const hand of HANDS) {
      this.#pointers[hand] = new PointerTracker();
      this.#pressPanel[hand] = null;
      this.#hoverPanel[hand] = null;
    }
    this.#rays = { left: NO_RAY, right: NO_RAY };
    this.#pointing = { left: NO_POINTING, right: NO_POINTING };
  }

  #updateHand(hand: HandName, input: UiHandInput, now: number, shown: PanelEntry[], pointing: boolean): void {
    const ray = input.ray === null ? null : rayFromPose(input.ray);
    let best: { entry: PanelEntry; distance: number; item: PanelItem | null } | null = null;
    if (ray !== null) {
      for (const e of shown) {
        const placement = e.placement as Placement;
        const mpp = e.source.metersPerPixel;
        const hit = rayPanelHit(ray, placement, e.layout.width * mpp, e.layout.height * mpp);
        if (hit === null || (best !== null && hit.distance >= best.distance)) continue;
        const [px, py] = localToPixel(hit.x, hit.y, e.layout.width, e.layout.height, mpp);
        best = { entry: e, distance: hit.distance, item: hitTest(e.layout, px, py)?.item ?? null };
      }
    }
    const pointer = this.#pointers[hand];
    const { events, edge } = pointer.update(best?.item ?? null, input.trigger, now);
    if (edge === "down" && pointer.pressed !== null) this.#pressPanel[hand] = best?.entry ?? null;
    const target = this.#pressPanel[hand];
    for (const ev of events) target?.source.handle(ev);
    if (pointer.pressed === null) this.#pressPanel[hand] = null;
    this.#hoverPanel[hand] = best?.entry ?? null;
    const visible = ray !== null && (shown.length > 0 || pointing);
    this.#rays[hand] =
      ray === null
        ? NO_RAY
        : {
            visible,
            origin: ray.origin,
            direction: ray.direction,
            length: best?.distance ?? DEFAULT_RAY_LENGTH,
            panel: best?.entry.source.id ?? null,
          };
    this.#pointing[hand] = {
      ray,
      onPanel: best !== null,
      edge,
      held: pointer.trigger.held,
      pressedOutside: pointer.pressedOutside,
    };
  }

  #hidden(e: PanelEntry): void {
    for (const hand of HANDS) {
      if (this.#pressPanel[hand] === e) {
        for (const ev of this.#pointers[hand].cancel()) e.source.handle(ev);
        this.#pressPanel[hand] = null;
      }
      if (this.#hoverPanel[hand] === e) this.#hoverPanel[hand] = null;
    }
  }

  #refreshLayout(e: PanelEntry): void {
    const spec = e.source.spec();
    if (spec !== e.spec) {
      e.spec = spec;
      e.layout = layoutPanel(spec);
    }
  }

  #entry(id: string): PanelEntry {
    const e = this.#panels.find((p) => p.source.id === id);
    if (e === undefined) throw new RangeError(`no panel ${id}`);
    return e;
  }

  /** The world point of a point given along a hand's ray (the cursor), or null without a ray. */
  cursor(hand: HandName): Vec3 | null {
    const r = this.#rays[hand];
    if (!r.visible || r.panel === null) return null;
    return rayPoint({ origin: r.origin, direction: r.direction }, r.length);
  }
}
