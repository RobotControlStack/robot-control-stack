// A panel (src/panel/layout.ts) as HTML, for the desktop page: the same content and the same actions as the
// in-headset panel, so the menu can be inspected and operated without a headset. Each item gets the test
// id `${prefix}.${item id}`; buttons and toggles call `activate(id, repeat)` on click.

import type { PanelItem, PanelSpec } from "../panel/layout";

export class PanelDom {
  readonly root: HTMLElement;
  readonly #prefix: string;
  readonly #activate: (id: string, repeat: boolean) => void;

  constructor(root: HTMLElement, prefix: string, activate: (id: string, repeat: boolean) => void) {
    this.root = root;
    this.#prefix = prefix;
    this.#activate = activate;
    root.classList.add("panel-dom");
  }

  render(spec: PanelSpec): void {
    const doc = this.root.ownerDocument;
    const rows = spec.rows.map((row) => {
      const div = doc.createElement("div");
      div.className = "panel-row";
      for (const item of row.items) div.append(this.#item(doc, item));
      return div;
    });
    this.root.replaceChildren(...rows);
  }

  #item(doc: Document, item: PanelItem): HTMLElement {
    let node: HTMLElement;
    if (item.kind === "button" || item.kind === "toggle") {
      const b = doc.createElement("button");
      b.type = "button";
      b.disabled = item.enabled === false;
      if (item.kind === "toggle") b.setAttribute("aria-pressed", String(item.on === true));
      b.textContent = item.text;
      b.addEventListener("click", () => {
        this.#activate(item.id, item.repeat === true);
      });
      node = b;
    } else {
      node = doc.createElement(item.kind === "heading" ? "h2" : "span");
      node.textContent = item.text;
    }
    node.classList.add(`panel-${item.kind}`);
    if (item.tone !== undefined) node.classList.add(`tone-${item.tone}`);
    node.style.flexGrow = String(item.weight ?? 1);
    node.dataset.testid = `${this.#prefix}.${item.id}`;
    return node;
  }
}
