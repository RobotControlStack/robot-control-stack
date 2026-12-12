// DOM layer of the page: status panel and buttons. It only renders ShellModel and forwards clicks; all
// decisions are made in app/model.ts and app/controller.ts.

import type { ResetAnswer } from "../app/app-state";
import { canEnterXr, canReconnect, connectionText, inputRateText, roleText, rttText, videoText, xrText } from "../app/model";
import type { ShellModel } from "../app/model";
import type { StatusLine } from "../app/status";
import { APP_TITLE } from "../title";

export interface ShellActions {
  readonly enterXr: () => void;
  readonly exitXr: () => void;
  readonly reconnect: () => void;
  /** answers the tracking-reset pop-up (debug copy of the in-headset pop-up) */
  readonly acknowledgeReset: (answer: ResetAnswer) => void;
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
  readonly #exitXr: HTMLButtonElement;
  readonly #reconnect: HTMLButtonElement;
  readonly #ackFrameOk: HTMLButtonElement;
  readonly #ackRealign: HTMLButtonElement;
  readonly #xrNote: HTMLElement;
  readonly #message: HTMLElement;
  readonly #warning: HTMLElement;
  readonly #sceneError: HTMLElement;
  readonly #statusLine: Record<"main" | "detail" | "timing" | "video" | "warning", HTMLElement>;
  readonly #recordingDot: HTMLElement;
  /** the debug section; later commits add rows to it */
  readonly debug: HTMLElement;
  /** container of the HTML copy of the in-headset menu */
  readonly menu: HTMLElement;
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
      ["xr", "AR session"],
      ["input-rate", "Input rate"],
      ["menu-presses", "Menu presses"],
      ["scene", "Scene"],
      ["video", "Video"],
    ] as const) {
      const value = el(doc, "dd", { testId: key, text: "-" });
      table.append(el(doc, "dt", { text: label }), value);
      this.#fields.set(key, value);
    }
    panel.append(table);

    // the status line of the left controller and the recording dot, as in the headset
    const line = el(doc, "div", { className: "status-line", testId: "status-line" });
    this.#recordingDot = el(doc, "span", { className: "recording-dot", testId: "recording-dot" });
    this.#recordingDot.title = "recording";
    this.#recordingDot.hidden = true;
    this.#statusLine = {
      main: el(doc, "span", { testId: "status-line-main" }),
      detail: el(doc, "span", { testId: "status-line-detail", className: "note" }),
      timing: el(doc, "span", { testId: "status-line-timing", className: "note" }),
      video: el(doc, "span", { testId: "status-line-video", className: "note" }),
      warning: el(doc, "span", { testId: "status-line-warning", className: "warning" }),
    };
    this.#statusLine.warning.hidden = true;
    const head = el(doc, "div");
    head.append(this.#recordingDot, this.#statusLine.main);
    this.#statusLine.video.hidden = true;
    line.append(head, this.#statusLine.detail, this.#statusLine.timing, this.#statusLine.video, this.#statusLine.warning);
    panel.append(line);

    const buttons = el(doc, "div", { className: "buttons" });
    this.#enterXr = el(doc, "button", { text: "Enter AR", testId: "enter-xr" });
    this.#enterXr.addEventListener("click", actions.enterXr);
    this.#exitXr = el(doc, "button", { text: "Exit AR", testId: "exit-xr" });
    this.#exitXr.addEventListener("click", actions.exitXr);
    this.#reconnect = el(doc, "button", { text: "Reconnect", testId: "reconnect" });
    this.#reconnect.addEventListener("click", actions.reconnect);
    buttons.append(this.#enterXr, this.#exitXr, this.#reconnect);
    panel.append(buttons);
    this.#xrNote = el(doc, "p", { className: "note", testId: "xr-note" });
    this.#message = el(doc, "p", { className: "note", testId: "message" });
    this.#warning = el(doc, "p", { className: "warning", testId: "warning" });
    this.#warning.hidden = true;
    this.#sceneError = el(doc, "p", { className: "warning", testId: "scene-error" });
    this.#sceneError.hidden = true;
    panel.append(this.#xrNote, this.#message, this.#warning, this.#sceneError);

    // the in-headset menu as HTML, for the desktop viewer and for debugging
    const menu = el(doc, "details", { className: "menu", testId: "menu-panel" });
    menu.open = true;
    menu.append(el(doc, "summary", { text: "Menu" }));
    this.menu = el(doc, "div", { className: "menu-body" });
    menu.append(this.menu);
    panel.append(menu);

    // debug panel: answers to the reset pop-up, for the desktop page and the tests
    const debug = el(doc, "details", { className: "debug", testId: "debug" });
    debug.open = true;
    debug.append(el(doc, "summary", { text: "Debug" }));
    const reset = el(doc, "div", { className: "buttons" });
    this.#ackFrameOk = el(doc, "button", { text: "Reset: frame is still correct", testId: "ack-frame-ok" });
    this.#ackFrameOk.addEventListener("click", () => {
      actions.acknowledgeReset("frame_ok");
    });
    this.#ackRealign = el(doc, "button", { text: "Reset: realign now", testId: "ack-realign" });
    this.#ackRealign.addEventListener("click", () => {
      actions.acknowledgeReset("realign");
    });
    reset.append(this.#ackFrameOk, this.#ackRealign);
    debug.append(reset);
    this.debug = debug;
    panel.append(debug);

    this.viewport = el(doc, "div", { className: "viewport", testId: "viewport" });
    root.replaceChildren(panel, this.viewport);
  }

  #set(key: string, text: string): void {
    const node = this.#fields.get(key);
    if (node !== undefined && node.textContent !== text) node.textContent = text;
  }

  /** Shows a one-line message, e.g. an error from requesting the XR session. */
  showMessage(text: string): void {
    this.#message.textContent = text;
  }

  /** Shows a persistent warning (e.g. an ignored `?ws=` parameter); an empty text hides it. */
  showWarning(text: string): void {
    this.#warning.textContent = text;
    this.#warning.hidden = text === "";
  }

  /** Shows the status line and the recording dot. */
  renderStatusLine(line: StatusLine): void {
    for (const key of ["main", "detail", "timing"] as const) {
      if (this.#statusLine[key].textContent !== line[key]) this.#statusLine[key].textContent = line[key];
    }
    this.#statusLine.video.textContent = line.video ?? "";
    this.#statusLine.video.hidden = line.video === null;
    this.#statusLine.warning.textContent = line.warning ?? "";
    this.#statusLine.warning.hidden = line.warning === null;
    this.#recordingDot.hidden = !line.recording;
    this.root.dataset.recording = String(line.recording);
  }

  /** Shows the scene line and the last scene error (empty: none). */
  renderScene(text: string, error: string | null): void {
    this.#set("scene", text);
    const message = error === null ? "" : `Scene error: ${error}`;
    if (this.#sceneError.textContent !== message) this.#sceneError.textContent = message;
    this.#sceneError.hidden = error === null;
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
    this.#set("xr", xrText(model));
    this.root.dataset.xr = model.xr;
    this.#set("menu-presses", String(model.menuPresses));
    this.#set("input-rate", inputRateText(model));
    this.#set("video", videoText(model));
    this.root.dataset.video = model.video;
    this.#enterXr.disabled = !canEnterXr(model);
    this.#exitXr.disabled = model.xr === "none";
    this.#reconnect.hidden = !canReconnect(model);
    this.#ackFrameOk.disabled = !model.resetPending;
    this.#ackRealign.disabled = !model.resetPending;
    this.#xrNote.textContent = model.xrSupported
      ? ""
      : "This browser does not support immersive AR; the page runs as a viewer.";
  }
}
