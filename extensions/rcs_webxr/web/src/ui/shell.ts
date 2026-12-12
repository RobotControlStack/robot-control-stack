// DOM layer of the page: status panel and buttons. It only renders ShellModel and forwards clicks; all
// decisions are made in app/model.ts and app/controller.ts.

import { canEnterXr, canReconnect, connectionText, roleText, rttText } from "../app/model";
import type { ShellModel } from "../app/model";
import { APP_TITLE } from "../title";

export interface ShellActions {
  readonly enterXr: () => void;
  readonly reconnect: () => void;
}

function el<K extends keyof HTMLElementTagNameMap>(
  doc: Document,
  tag: K,
  props: { text?: string; testId?: string; className?: string } = {},
): HTMLElementTagNameMap[K] {
  const node = doc.createElement(tag);
  if (props.text !== undefined) node.textContent = props.text;
  if (props.testId !== undefined) node.dataset.testid = props.testId;
  if (props.className !== undefined) node.className = props.className;
  return node;
}

export class ShellView {
  readonly root: HTMLElement;
  readonly #fields = new Map<string, HTMLElement>();
  readonly #enterXr: HTMLButtonElement;
  readonly #reconnect: HTMLButtonElement;
  readonly #xrNote: HTMLElement;
  /** container for the 3D view */
  readonly viewport: HTMLElement;

  constructor(root: HTMLElement, actions: ShellActions) {
    this.root = root;
    const doc = root.ownerDocument;
    const panel = el(doc, "section", { className: "panel" });
    panel.append(el(doc, "h1", { text: APP_TITLE }));
    const table = el(doc, "dl", { className: "status" });
    for (const [key, label] of [
      ["connection", "Connection"],
      ["device", "Device"],
      ["role", "Role"],
      ["mode", "Mode"],
      ["rtt", "Round trip"],
      ["server", "Server"],
      ["close", "Last close"],
    ] as const) {
      const value = el(doc, "dd", { testId: key, text: "-" });
      table.append(el(doc, "dt", { text: label }), value);
      this.#fields.set(key, value);
    }
    panel.append(table);

    const buttons = el(doc, "div", { className: "buttons" });
    this.#enterXr = el(doc, "button", { text: "Enter AR", testId: "enter-xr" });
    this.#enterXr.addEventListener("click", actions.enterXr);
    this.#reconnect = el(doc, "button", { text: "Reconnect", testId: "reconnect" });
    this.#reconnect.addEventListener("click", actions.reconnect);
    buttons.append(this.#enterXr, this.#reconnect);
    panel.append(buttons);
    this.#xrNote = el(doc, "p", { className: "note", testId: "xr-note" });
    panel.append(this.#xrNote);

    this.viewport = el(doc, "div", { className: "viewport", testId: "viewport" });
    root.replaceChildren(panel, this.viewport);
  }

  #set(key: string, text: string): void {
    const node = this.#fields.get(key);
    if (node !== undefined && node.textContent !== text) node.textContent = text;
  }

  render(model: ShellModel): void {
    this.#set("connection", connectionText(model));
    this.root.dataset.connection = model.connection;
    this.#set("device", model.deviceName);
    this.#set("role", roleText(model));
    this.#set("mode", model.mode ?? "-");
    this.#set("rtt", rttText(model));
    this.#set("server", model.serverVersion === null ? "-" : `${model.serverVersion} (client ${String(model.clientId)})`);
    this.#set("close", model.lastClose ?? "-");
    this.#enterXr.disabled = !canEnterXr(model);
    this.#reconnect.hidden = !canReconnect(model);
    this.#xrNote.textContent = model.xrSupported
      ? ""
      : "This browser does not support immersive AR; the page runs as a viewer.";
  }
}
