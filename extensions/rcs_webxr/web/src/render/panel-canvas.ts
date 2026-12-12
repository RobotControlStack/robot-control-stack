// Draws a laid-out panel (src/panel/layout.ts) onto a 2D canvas, and wraps the canvas as a three.js mesh.
// Thin rendering glue: layout and hit-testing are pure and unit tested.

import * as THREE from "three";

import type { ItemBox, PanelLayout } from "../panel/layout";

const COLORS = {
  background: "rgba(20, 22, 28, 0.92)",
  border: "rgba(255, 255, 255, 0.25)",
  text: "#f0f0f0",
  muted: "#a8a8b0",
  warning: "#ffb020",
  accent: "#4aa3ff",
  button: "#2c3140",
  buttonHover: "#3d4560",
  buttonPressed: "#4aa3ff",
  buttonDisabled: "#22252d",
  toggleOn: "#2e7d4f",
  value: "#101218",
};

export interface DrawState {
  readonly hover: ReadonlySet<string>;
  readonly pressed: ReadonlySet<string>;
}

function roundRect(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, r: number): void {
  ctx.beginPath();
  ctx.roundRect(x, y, w, h, r);
}

function fitText(ctx: CanvasRenderingContext2D, text: string, maxWidth: number): string {
  if (ctx.measureText(text).width <= maxWidth) return text;
  let t = text;
  while (t.length > 1 && ctx.measureText(`${t}…`).width > maxWidth) t = t.slice(0, -1);
  return `${t}…`;
}

function drawBox(ctx: CanvasRenderingContext2D, box: ItemBox, state: DrawState): void {
  const { item, x, y, w, h } = box;
  const cy = y + h / 2;
  const enabled = item.enabled !== false;
  ctx.textBaseline = "middle";
  switch (item.kind) {
    case "heading":
      ctx.font = "bold 30px system-ui, sans-serif";
      ctx.fillStyle = COLORS.accent;
      ctx.textAlign = "left";
      ctx.fillText(fitText(ctx, item.text, w), x, cy);
      return;
    case "text": {
      ctx.font = "26px system-ui, sans-serif";
      const tone = item.tone ?? "normal";
      ctx.fillStyle = tone === "muted" ? COLORS.muted : tone === "warning" ? COLORS.warning : tone === "accent" ? COLORS.accent : COLORS.text;
      ctx.textAlign = "left";
      ctx.fillText(fitText(ctx, item.text, w), x, cy);
      return;
    }
    case "value":
      roundRect(ctx, x, y, w, h, 8);
      ctx.fillStyle = COLORS.value;
      ctx.fill();
      ctx.font = "bold 28px ui-monospace, monospace";
      ctx.fillStyle = COLORS.text;
      ctx.textAlign = "center";
      ctx.fillText(fitText(ctx, item.text, w - 8), x + w / 2, cy);
      return;
    case "button":
    case "toggle": {
      const pressed = state.pressed.has(item.id);
      const hover = state.hover.has(item.id);
      let fill = COLORS.button;
      if (!enabled) fill = COLORS.buttonDisabled;
      else if (pressed) fill = COLORS.buttonPressed;
      else if (item.kind === "toggle" && item.on === true) fill = COLORS.toggleOn;
      else if (hover) fill = COLORS.buttonHover;
      roundRect(ctx, x, y, w, h, 10);
      ctx.fillStyle = fill;
      ctx.fill();
      if (hover && enabled) {
        ctx.lineWidth = 4;
        ctx.strokeStyle = COLORS.accent;
        ctx.stroke();
      }
      ctx.font = "bold 26px system-ui, sans-serif";
      ctx.fillStyle = enabled ? COLORS.text : COLORS.muted;
      ctx.textAlign = "center";
      const label = item.kind === "toggle" ? `${item.on === true ? "■" : "□"} ${item.text}` : item.text;
      ctx.fillText(fitText(ctx, label, w - 12), x + w / 2, cy);
      return;
    }
  }
}

/** Draws `layout` onto `ctx` (the canvas must be layout.width x layout.height). */
export function drawPanel(ctx: CanvasRenderingContext2D, layout: PanelLayout, state: DrawState): void {
  ctx.clearRect(0, 0, layout.width, layout.height);
  roundRect(ctx, 2, 2, layout.width - 4, layout.height - 4, 20);
  ctx.fillStyle = COLORS.background;
  ctx.fill();
  ctx.lineWidth = 3;
  ctx.strokeStyle = COLORS.border;
  ctx.stroke();
  for (const box of layout.boxes) drawBox(ctx, box, state);
}

function stateKey(layout: PanelLayout, state: DrawState): string {
  return `${[...state.hover].sort().join(",")}|${[...state.pressed].sort().join(",")}|${String(layout.height)}`;
}

/**
 * A panel as a textured plane: `update` redraws the canvas only when the layout or the hover / press state
 * changed. The plane is `layout.width * metersPerPixel` wide; it faces +z.
 */
export class PanelMesh {
  readonly mesh: THREE.Mesh<THREE.PlaneGeometry, THREE.MeshBasicMaterial>;
  readonly #canvas: HTMLCanvasElement;
  readonly #texture: THREE.CanvasTexture;
  readonly #metersPerPixel: number;
  #layout: PanelLayout | null = null;
  #key = "";
  /** number of canvas redraws (diagnostics) */
  draws = 0;

  constructor(name: string, metersPerPixel: number) {
    this.#metersPerPixel = metersPerPixel;
    this.#canvas = document.createElement("canvas");
    this.#texture = new THREE.CanvasTexture(this.#canvas);
    this.#texture.colorSpace = THREE.SRGBColorSpace;
    const material = new THREE.MeshBasicMaterial({
      map: this.#texture,
      transparent: true,
      side: THREE.DoubleSide,
      depthTest: false,
      depthWrite: false,
    });
    this.mesh = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), material);
    this.mesh.name = name;
    // UI on top of the scene
    this.mesh.renderOrder = 10;
    this.mesh.visible = false;
  }

  update(layout: PanelLayout, state: DrawState): void {
    const key = stateKey(layout, state);
    if (layout === this.#layout && key === this.#key) return;
    if (layout.width !== this.#canvas.width || layout.height !== this.#canvas.height) {
      this.#canvas.width = layout.width;
      this.#canvas.height = layout.height;
      // a new size needs a new GPU texture
      this.#texture.dispose();
    }
    this.mesh.scale.set(layout.width * this.#metersPerPixel, layout.height * this.#metersPerPixel, 1);
    const ctx = this.#canvas.getContext("2d");
    if (ctx !== null) drawPanel(ctx, layout, state);
    this.#texture.needsUpdate = true;
    this.#layout = layout;
    this.#key = key;
    this.draws += 1;
  }
}
