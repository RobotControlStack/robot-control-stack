// State of the XR session as the server must know it (protocol/README.md section 8.2): whether a session
// runs and is visible, whether the menu is open and whether a tracking reset waits for acknowledgement.
// Every change is reported as a `session` event. The menu window and the reset pop-up are UI on top of
// this; they only call the methods below.

import type { Session } from "../protocol/codec";
import { Emitter } from "../util/emitter";

export type XrPhase =
  /** no immersive session */
  | "none"
  /** session running and visible */
  | "visible"
  /** session running but hidden or blurred by a system overlay */
  | "hidden";

export type SessionEventName = Session["event"];
export type ResetAnswer = NonNullable<Session["reset_answer"]>;

export interface SessionChange {
  readonly event: SessionEventName;
  readonly resetAnswer: ResetAnswer | null;
}

export interface AppStateSnapshot {
  readonly xr: XrPhase;
  readonly menuOpen: boolean;
  readonly resetPending: boolean;
}

export type AppStateEvents = {
  /** a `session` event for the server */
  session: SessionChange;
  /** the snapshot changed */
  change: AppStateSnapshot;
};

function change(event: SessionEventName, resetAnswer: ResetAnswer | null = null): SessionChange {
  return { event, resetAnswer };
}

export class AppState {
  readonly events = new Emitter<AppStateEvents>();
  #xr: XrPhase = "none";
  #menuOpen = false;
  #resetPending = false;

  get xr(): XrPhase {
    return this.#xr;
  }

  get inXr(): boolean {
    return this.#xr !== "none";
  }

  get menuOpen(): boolean {
    return this.#menuOpen;
  }

  get resetPending(): boolean {
    return this.#resetPending;
  }

  /** Whether the browser must send `index_trigger: 0` for both hands (section 8.3, defence in depth). */
  get holdTriggers(): boolean {
    return this.#menuOpen || this.#resetPending;
  }

  get snapshot(): AppStateSnapshot {
    return { xr: this.#xr, menuOpen: this.#menuOpen, resetPending: this.#resetPending };
  }

  /** The immersive session started and its reference space is ready. A session starts visible. */
  xrEntered(): void {
    if (this.inXr) return;
    this.#xr = "visible";
    this.#menuOpen = false;
    this.#resetPending = false;
    this.#emit(change("xr_entered"));
  }

  /** The session ended; this also closes the menu and drops an unanswered reset pop-up. */
  xrExited(): void {
    if (!this.inXr) return;
    this.#xr = "none";
    this.#menuOpen = false;
    this.#resetPending = false;
    this.#emit(change("xr_exited"));
  }

  /** `XRSession.visibilityState` changed; "visible-blurred" counts as hidden. */
  setVisibility(state: XRVisibilityState): void {
    if (!this.inXr) return;
    const phase: XrPhase = state === "visible" ? "visible" : "hidden";
    if (phase === this.#xr) return;
    this.#xr = phase;
    this.#emit(change(phase));
  }

  openMenu(): void {
    if (!this.inXr || this.#menuOpen) return;
    this.#menuOpen = true;
    this.#emit(change("menu_opened"));
  }

  closeMenu(): void {
    if (!this.#menuOpen) return;
    this.#menuOpen = false;
    this.#emit(change("menu_closed"));
  }

  toggleMenu(): void {
    if (this.#menuOpen) this.closeMenu();
    else this.openMenu();
  }

  /** The reference space fired `reset`: the robot frame may have moved; the robot holds until acknowledged. */
  trackingReset(): void {
    if (!this.inXr) return;
    this.#resetPending = true;
    this.#emit(change("tracking_reset"));
  }

  /**
   * The operator answered the reset pop-up. "realign" also opens the menu (alignment by hand lives there).
   * Returns false if no reset was pending.
   */
  acknowledgeReset(answer: ResetAnswer): boolean {
    if (!this.#resetPending) return false;
    this.#resetPending = false;
    this.#emit(change("reset_acknowledged", answer));
    if (answer === "realign") this.openMenu();
    return true;
  }

  /**
   * The events that bring a server that knows nothing (a new connection) to the current state, in order.
   * Empty outside an XR session.
   */
  replay(): SessionChange[] {
    if (!this.inXr) return [];
    const out = [change("xr_entered")];
    if (this.#xr === "hidden") out.push(change("hidden"));
    if (this.#menuOpen) out.push(change("menu_opened"));
    if (this.#resetPending) out.push(change("tracking_reset"));
    return out;
  }

  #emit(c: SessionChange): void {
    this.events.emit("session", c);
    this.events.emit("change", this.snapshot);
  }
}
